/*
 * NVIDIA contributions: partition-aware MAS direct-store, vector passes and
 * reference fallbacks; cluster-Hessian clears by memset, prepared beside the
 * BCOO conversion; a direct-store, upper-triangle scatter; register-resident
 * cluster inversion by symmetric pivot sweeps, one 96-thread block per cluster
 * in a single wave; skipping of the empty banks; the fused update/apply/dot
 * step with the diagonal fallback; parallel graph branches for the
 * preconditioner segments; and operand-first restriction, Schwarz and
 * prolongation kernels.
 *
 * The NVIDIA notice applies to the contributions described above, not to the
 * pre-existing libuipc or other contributors' code.
 */

/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <finite_element/mas_preconditioner_engine.h>
#include <cuda_tool/cub.h>
#include <cuda_tool/cuda_tool.h>
#include <uipc/common/log.h>
#include <cuda_runtime.h>
#include <cub/warp/warp_reduce.cuh>
#include <fmt/format.h>
#include <uipc/common/json.h>
#include <fstream>
#include <utility>
#include <vector>

namespace uipc::backend::cuda
{
// ============================================================================
// Local constants & type aliases
// ============================================================================
static constexpr int BANKSIZE = MASPreconditionerEngine::BANKSIZE;
static constexpr int DEFAULT_BLOCKSIZE = MASPreconditionerEngine::DEFAULT_BLOCKSIZE;
static constexpr int DEFAULT_WARPNUM = MASPreconditionerEngine::DEFAULT_WARPNUM;
static constexpr int SYM_BLOCK_COUNT = MASPreconditionerEngine::SYM_BLOCK_COUNT;
static_assert(DEFAULT_BLOCKSIZE == BANKSIZE * BANKSIZE);

using ClusterMatrixSym  = MASPreconditionerEngine::ClusterMatrixSym;
using ClusterMatrixSymF = MASPreconditionerEngine::ClusterMatrixSymF;
using LevelTable        = MASPreconditionerEngine::LevelTable;
using Int2              = MASPreconditionerEngine::Int2;

// Device helper: bitmask with bits [0, lane_id) set
UIPC_GENERIC unsigned int lanemask_lt(int lane_id)
{
    return (1U << lane_id) - 1;
}

// MAS uses two independent 16-lane logical groups inside each hardware warp.
// Volta and newer GPUs do not guarantee implicit lockstep execution between
// dependent shared-memory accesses, so every publish/read phase needs an
// explicit synchronization mask for the calling thread's logical group. The
// mask names the lanes that reach the barrier, taken from the launch bounds
// (__activemask() would name the lanes converged at the call, which can miss
// a lane that has not reconverged yet).

// Every lane of the group reaches the barriers.
__device__ __forceinline__ unsigned int mas_logical_group_mask()
{
    constexpr unsigned int GROUP_MASK = (1U << BANKSIZE) - 1U;
    const unsigned int     base = ((threadIdx.x & 31) / BANKSIZE) * BANKSIZE;
    return GROUP_MASK << base;
}

// The lanes whose global index is below n reach the barriers (the others
// returned): a group holds the BANKSIZE consecutive indices from a multiple
// of BANKSIZE (blockDim.x is a multiple of BANKSIZE).
__device__ __forceinline__ unsigned int mas_logical_group_mask(int index, int n)
{
    constexpr unsigned int GROUP_MASK = (1U << BANKSIZE) - 1U;
    const unsigned int     base = ((threadIdx.x & 31) / BANKSIZE) * BANKSIZE;
    const int              live = n - (index - index % BANKSIZE);
    return (live >= BANKSIZE ? GROUP_MASK : (1U << live) - 1U) << base;
}

// Symmetric upper-triangle index for a BANKSIZE x BANKSIZE block
UIPC_GENERIC int sym_index(int row, int col)
{
    return BANKSIZE * row - row * (row + 1) / 2 + col;
}

// Round n up to the nearest multiple of BANKSIZE
constexpr int bank_align(int n)
{
    return (n + BANKSIZE - 1) / BANKSIZE * BANKSIZE;
}

// ============================================================================
// Named kernels (replacements for the former lambda kernel launches)
// ============================================================================
namespace
{
    __global__ void MASPreconditionerEngine_build_connect_mask_L0_kernel(
        cuda_tool::CBufferView<unsigned int> neighbor_start,
        cuda_tool::BufferView<unsigned int>  neighbor_num,
        cuda_tool::BufferView<unsigned int>  neighbor_list,
        cuda_tool::BufferView<unsigned int>  fine_connect_mask,
        cuda_tool::CBufferView<int>          part_to_real,
        cuda_tool::CBufferView<int>          real_to_part,
        int                                  n)
    {
        using namespace cuda_tool;

        int tid = blockIdx.x * blockDim.x + threadIdx.x;
        if(tid >= n)
            return;

        int bank_id = tid / BANKSIZE;
        int lane_id = tid % BANKSIZE;
        int idx     = part_to_real(tid);

        if(idx < 0)
            return;

        int          num_nbr     = neighbor_num(idx);
        unsigned int connect_msk = (1U << lane_id);
        int          nk          = 0;
        int          start_id    = neighbor_start(idx);

        for(int i = 0; i < num_nbr; i++)
        {
            int nbr_id      = neighbor_list(start_id + i);
            int nbr_part_id = real_to_part(nbr_id);
            if(nbr_part_id < 0)
            {
                continue;
            }
            int nbr_bank_id = nbr_part_id / BANKSIZE;
            if(bank_id == nbr_bank_id)
            {
                unsigned int nbr_lane = nbr_part_id % BANKSIZE;
                connect_msk |= (1U << nbr_lane);
            }
            else
            {
                neighbor_list(start_id + nk) = nbr_id;
                nk++;
            }
        }
        neighbor_num(idx)      = nk;
        fine_connect_mask(idx) = connect_msk;
    }

    __global__ void MASPreconditionerEngine_prepare_prefix_sum_L0_kernel(
        cuda_tool::BufferView<unsigned int> fine_connect_mask,
        cuda_tool::BufferView<int>          prefix_orig,
        cuda_tool::CBufferView<int>         part_to_real,
        int                                 N)
    {
        using namespace cuda_tool;

        int tid = blockIdx.x * blockDim.x + threadIdx.x;
        if(tid >= N)
            return;

        int warp_id       = tid / BANKSIZE;
        int local_warp_id = threadIdx.x / BANKSIZE;
        int lane_id       = tid % BANKSIZE;
        int idx           = part_to_real(tid);

        __shared__ unsigned int cache_mask_s[DEFAULT_BLOCKSIZE];
        __shared__ int          prefix_sum_s[DEFAULT_WARPNUM];
        auto                    cache_mask = make_dense_1d(cache_mask_s);
        auto                    prefix_sum = make_dense_1d(prefix_sum_s);

        const unsigned int group_mask  = mas_logical_group_mask(tid, N);
        unsigned int       connect_msk = idx >= 0 ? fine_connect_mask(idx) : 0U;

        if(lane_id == 0)
            prefix_sum(local_warp_id) = 0;
        cache_mask(threadIdx.x) = connect_msk;
        __syncwarp(group_mask);

        if(idx >= 0)
        {
            unsigned int visited = (1U << lane_id);

            while(connect_msk != ~0U)
            {
                unsigned int todo = visited ^ connect_msk;
                if(!todo)
                    break;
                unsigned int next_visit = __ffs(todo) - 1;
                visited |= (1U << next_visit);
                connect_msk |= cache_mask(next_visit + local_warp_id * BANKSIZE);
            }

            fine_connect_mask(idx) = connect_msk;

            unsigned int elected_prefix = __popc(connect_msk & lanemask_lt(lane_id));
            if(elected_prefix == 0)
                atomicAdd(&prefix_sum(local_warp_id), 1);
        }

        __syncwarp(group_mask);
        if(lane_id == 0)
            prefix_orig(warp_id) = prefix_sum(local_warp_id);
    }

    __global__ void MASPreconditionerEngine_build_level1_kernel(
        cuda_tool::BufferView<Int2>          level_size,
        cuda_tool::BufferView<int>           coarse_table,
        cuda_tool::BufferView<int>           going_next_L0,
        cuda_tool::CBufferView<unsigned int> fine_connect_mask,
        cuda_tool::CBufferView<int>          prefix_sum_orig,
        cuda_tool::CBufferView<int>          prefix_orig,
        cuda_tool::CBufferView<int>          part_to_real,
        int                                  N,
        int                                  level1_begin)
    {
        using namespace cuda_tool;

        int tid = blockIdx.x * blockDim.x + threadIdx.x;
        if(tid >= N)
            return;

        int warp_id       = tid / BANKSIZE;
        int local_warp_id = threadIdx.x / BANKSIZE;
        int lane_id       = tid % BANKSIZE;

        __shared__ unsigned int elected_mask_s[BANKSIZE];
        __shared__ unsigned int lane_prefix_s[BANKSIZE * BANKSIZE];
        auto                    elected_mask = make_dense_1d(elected_mask_s);
        auto                    lane_prefix  = make_dense_1d(lane_prefix_s);

        if(lane_id == 0)
            elected_mask(local_warp_id) = 0;
        const unsigned int group_mask = mas_logical_group_mask(tid, N);
        __syncwarp(group_mask);

        if(tid == N - 1)
        {
            level_size(1).x = prefix_sum_orig(warp_id) + prefix_orig(warp_id);
            level_size(1).y = level1_begin;
        }

        int          idx      = part_to_real(tid);
        unsigned int conn_msk = idx >= 0 ? fine_connect_mask(idx) : 0U;
        unsigned int elected_prefix =
            idx >= 0 ? __popc(conn_msk & lanemask_lt(lane_id)) : 1U;
        if(idx >= 0 && elected_prefix == 0)
            atomicOr(&elected_mask(local_warp_id), (1U << lane_id));

        __syncwarp(group_mask);

        if(idx >= 0)
        {
            lane_prefix(threadIdx.x) =
                __popc(elected_mask(local_warp_id) & lanemask_lt(lane_id));
            lane_prefix(threadIdx.x) += prefix_sum_orig(warp_id);
        }

        __syncwarp(group_mask);

        if(idx >= 0)
        {
            unsigned int elected_lane = __ffs(conn_msk) - 1;
            unsigned int the_lane_prefix =
                lane_prefix(elected_lane + BANKSIZE * local_warp_id);

            coarse_table(idx)  = the_lane_prefix;
            going_next_L0(idx) = the_lane_prefix + level1_begin;
        }
    }

    __global__ void MASPreconditionerEngine_build_connect_mask_Lx_kernel(
        cuda_tool::CBufferView<unsigned int> neighbor_start,
        cuda_tool::BufferView<unsigned int>  neighbor_num,
        cuda_tool::BufferView<unsigned int>  neighbor_list,
        cuda_tool::CBufferView<int>          coarse_table,
        cuda_tool::BufferView<unsigned int>  next_connect_mask,
        cuda_tool::CBufferView<unsigned int> fine_connect_mask,
        cuda_tool::CBufferView<int>          part_to_real,
        int                                  level,
        int                                  vert_num,
        int                                  N)
    {
        using namespace cuda_tool;

        int tid = blockIdx.x * blockDim.x + threadIdx.x;
        if(tid >= N)
            return;

        int                local_warp_id = threadIdx.x / BANKSIZE;
        int                lane_id       = tid % BANKSIZE;
        const unsigned int group_mask    = mas_logical_group_mask(tid, N);

        __shared__ int cache_msk_s[DEFAULT_BLOCKSIZE];
        auto           cache_msk = make_dense_1d(cache_msk_s);

        int  idx   = part_to_real(tid);
        bool valid = idx >= 0;

        unsigned int prefix_msk = valid ? fine_connect_mask(idx) : 0U;
        unsigned int conn_msk   = 0;
        int coarse_idx = valid ? coarse_table((level - 1) * vert_num + idx) : -1;
        valid = valid && coarse_idx >= 0 && coarse_idx < N;
        if(valid)
        {
            int kn       = neighbor_num(idx);
            int nk       = 0;
            int start_id = neighbor_start(idx);

            for(int i = 0; i < kn; i++)
            {
                unsigned int connect = neighbor_list(start_id + i);
                int coarse_connect = coarse_table((level - 1) * vert_num + connect);
                if(coarse_connect < 0 || coarse_connect >= N)
                {
                    neighbor_list(start_id + nk) = connect;
                    nk++;
                    continue;
                }
                if(coarse_idx / BANKSIZE == coarse_connect / BANKSIZE)
                {
                    conn_msk |= (1U << (coarse_connect % BANKSIZE));
                }
                else
                {
                    neighbor_list(start_id + nk) = connect;
                    nk++;
                }
            }
            neighbor_num(idx) = nk;
        }

        cache_msk(threadIdx.x) = 0;
        __syncwarp(group_mask);

        int shared_slot = threadIdx.x;
        if(valid && __popc(prefix_msk) == BANKSIZE)
        {
            shared_slot = local_warp_id * BANKSIZE;
            atomicOr(&cache_msk(shared_slot), static_cast<int>(conn_msk));
        }
        else if(valid)
        {
            unsigned int elected_lane = __ffs(prefix_msk) - 1;
            shared_slot               = local_warp_id * BANKSIZE + elected_lane;
            if(conn_msk)
                atomicOr(&cache_msk(shared_slot), static_cast<int>(conn_msk));
        }

        __syncwarp(group_mask);
        if(valid)
            conn_msk = static_cast<unsigned int>(cache_msk(shared_slot));

        unsigned int elected_prefix = __popc(prefix_msk & lanemask_lt(lane_id));
        if(valid && conn_msk && elected_prefix == 0)
            atomicOr(&next_connect_mask(coarse_idx), conn_msk);
    }

    __global__ void MASPreconditionerEngine_next_level_cluster_kernel(
        cuda_tool::BufferView<unsigned int> next_connect_mask,
        cuda_tool::BufferView<unsigned int> next_prefix,
        int                                 N)
    {
        using namespace cuda_tool;

        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= N)
            return;

        int local_warp_id = threadIdx.x / BANKSIZE;
        int lane_id       = idx % BANKSIZE;

        __shared__ int          prefix_sum_raw[DEFAULT_WARPNUM];
        __shared__ unsigned int cached_msk_raw[DEFAULT_BLOCKSIZE];
        auto                    prefix_sum_s = make_dense_1d(prefix_sum_raw);
        auto                    cached_msk   = make_dense_1d(cached_msk_raw);

        if(lane_id == 0)
            prefix_sum_s(local_warp_id) = 0;

        unsigned int conn_msk   = (1U << lane_id) | next_connect_mask(idx);
        cached_msk(threadIdx.x) = conn_msk;
        const unsigned int group_mask = mas_logical_group_mask(idx, N);
        __syncwarp(group_mask);
        unsigned int visited = (1U << lane_id);

        while(true)
        {
            unsigned int todo = visited ^ conn_msk;
            if(!todo)
                break;
            unsigned int next_visit = __ffs(todo) - 1;
            visited |= (1U << next_visit);
            conn_msk |= cached_msk(next_visit + local_warp_id * BANKSIZE);
        }

        next_connect_mask(idx)      = conn_msk;
        unsigned int elected_prefix = __popc(conn_msk & lanemask_lt(lane_id));
        if(elected_prefix == 0)
            atomicAdd(&prefix_sum_s(local_warp_id), 1);
        __syncwarp(group_mask);
        if(lane_id == 0)
            next_prefix(idx / BANKSIZE) = prefix_sum_s(local_warp_id);
    }

    __global__ void MASPreconditionerEngine_prefix_sum_Lx_kernel(
        cuda_tool::BufferView<Int2>          level_size_ptr,
        cuda_tool::CBufferView<unsigned int> next_prefix,
        cuda_tool::CBufferView<unsigned int> next_prefix_sum,
        cuda_tool::BufferView<unsigned int>  next_connect_mask,
        cuda_tool::BufferView<int>           going_next_level,
        int                                  level,
        int                                  next_level_begin,
        int                                  N)
    {
        using namespace cuda_tool;

        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= N)
            return;

        int warp_id       = idx / BANKSIZE;
        int local_warp_id = threadIdx.x / BANKSIZE;
        int lane_id       = idx % BANKSIZE;

        __shared__ unsigned int elected_mask_s[BANKSIZE];
        __shared__ unsigned int lane_prefix_s[BANKSIZE * BANKSIZE];
        auto                    elected_mask = make_dense_1d(elected_mask_s);
        auto                    lane_prefix  = make_dense_1d(lane_prefix_s);

        if(lane_id == 0)
            elected_mask(local_warp_id) = 0;
        const unsigned int group_mask = mas_logical_group_mask(idx, N);
        __syncwarp(group_mask);

        if(idx == N - 1)
        {
            level_size_ptr(level + 1).x = next_prefix_sum(warp_id) + next_prefix(warp_id);
            level_size_ptr(level + 1).y = next_level_begin;
        }

        unsigned int conn_msk       = next_connect_mask(idx);
        unsigned int elected_prefix = __popc(conn_msk & lanemask_lt(lane_id));
        if(elected_prefix == 0)
            atomicOr(&elected_mask(local_warp_id), (1U << lane_id));

        __syncwarp(group_mask);

        lane_prefix(threadIdx.x) =
            __popc(elected_mask(local_warp_id) & lanemask_lt(lane_id));
        lane_prefix(threadIdx.x) += next_prefix_sum(warp_id);

        __syncwarp(group_mask);

        unsigned int elected_lane = __ffs(conn_msk) - 1;
        unsigned int the_lane_prefix = lane_prefix(elected_lane + BANKSIZE * local_warp_id);

        next_connect_mask(idx) = the_lane_prefix;
        going_next_level(idx)  = the_lane_prefix + next_level_begin;
    }

    __global__ void MASPreconditionerEngine_compute_next_level_kernel(
        cuda_tool::BufferView<int>           coarse_table,
        cuda_tool::CBufferView<unsigned int> next_connect_mask,
        int                                  level,
        int                                  N)
    {
        using namespace cuda_tool;

        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= N)
            return;

        int next = coarse_table((level - 1) * N + idx);
        if(next < 0 || next >= N)
        {
            coarse_table(level * N + idx) = -1;
            return;
        }
        coarse_table(level * N + idx) = next_connect_mask(next);
    }

    __global__ void MASPreconditionerEngine_aggregation_kernel_kernel(
        cuda_tool::BufferView<LevelTable> coarse_table,
        cuda_tool::CBufferView<int>       going_next,
        cuda_tool::CBufferView<Int2>      level_size,
        int                               level_num,
        int                               n)
    {
        using namespace cuda_tool;

        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= n)
            return;

        int        current_id = idx;
        LevelTable ctable;

        int first = going_next(current_id);
        if(first >= 0)
        {
            UIPC_KERNEL_ASSERT(first >= level_size(1).y && first < level_size(2).y,
                               "aggregation: going_next[%d]=%d not in level 1 [%d, %d)",
                               current_id,
                               first,
                               level_size(1).y,
                               level_size(2).y);

            current_id      = first;
            ctable.index[0] = first;

            for(int l = 1; l < level_num - 1; l++)
            {
                int next = going_next(current_id);

                UIPC_KERNEL_ASSERT(next >= 0,
                                   "aggregation: partitioned vertex %d has "
                                   "going_next=%d at level %d (expected >= 0)",
                                   idx,
                                   next,
                                   l + 1);

                UIPC_KERNEL_ASSERT(next >= level_size(l + 1).y
                                       && next < level_size(l + 2).y,
                                   "aggregation: going_next[%d]=%d not in level %d [%d, %d)",
                                   current_id,
                                   next,
                                   l + 1,
                                   level_size(l + 1).y,
                                   level_size(l + 2).y);

                current_id      = next;
                ctable.index[l] = next;
            }
        }

        coarse_table(idx) = ctable;
    }

    __global__ void MASPreconditionerEngine_scatter_hessian_to_clusters_k1_kernel(
        int                                     offset,
        int                                     level_num,
        cuda_tool::CBufferView<int>             going_next,
        cuda_tool::CBufferView<Int2>            level_size,
        cuda_tool::BufferView<ClusterMatrixSym> cluster_hess,
        cuda_tool::CBufferView<int>             real_to_part,
        cuda_tool::CBufferView<Eigen::Matrix3d> triplet_values,
        cuda_tool::CBufferView<int>             row_ids,
        cuda_tool::CBufferView<int>             col_ids,
        int                                     total_nodes,
        int                                     n)
    {
        using namespace cuda_tool;

        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        int  row_real = row_ids(I) - offset;
        int  col_real = col_ids(I) - offset;
        auto H        = triplet_values(I);

        if(row_real < 0 || row_real >= total_nodes || col_real < 0 || col_real >= total_nodes)
            return;

        int vert_col = real_to_part(col_real);
        int vert_row = real_to_part(row_real);

        if(vert_col < 0 || vert_row < 0)
            return;

        if(vert_col / BANKSIZE == vert_row / BANKSIZE)
        {
            // The upper BCOO holds one entry per unordered node pair, and
            // real_to_part is a bijection, so this cluster slot receives
            // exactly this entry: store what the atomic addition onto the
            // cleared slot would give (0.0 + h; also turns -0.0 into +0.0).
            int cluster_id = vert_col / BANKSIZE;
            if(vert_col >= vert_row)
            {
                int si = sym_index(vert_row % BANKSIZE, vert_col % BANKSIZE);
                cluster_hess(cluster_id).M[si] = Eigen::Matrix3d::Zero() + H;
            }
            else
            {
                Eigen::Matrix3d Ht = H.transpose();
                int si = sym_index(vert_col % BANKSIZE, vert_row % BANKSIZE);
                cluster_hess(cluster_id).M[si] = Eigen::Matrix3d::Zero() + Ht;
            }
        }
        else
        {
            // Walk up ALL levels and add at every level where both endpoints
            // land in the same bank. This implements Galerkin H_L = R_L H R_L^T
            // independently per level (an entry can contribute to L1, L2, L3, ...
            // wherever its ancestors' banks merge).
            int level = 0;
            while(level < level_num - 1)
            {
                level++;
                if(level == 1)
                {
                    vert_col = going_next(col_real);
                    vert_row = going_next(row_real);
                }
                else
                {
                    vert_col = going_next(vert_col);
                    vert_row = going_next(vert_row);
                }
                if(vert_col < 0 || vert_row < 0)
                    return;

                UIPC_KERNEL_ASSERT(vert_col >= level_size(level).y
                                       && vert_col < level_size(level + 1).y,
                                   "scatter P1: vert_col=%d not in level %d [%d, %d)",
                                   vert_col,
                                   level,
                                   level_size(level).y,
                                   level_size(level + 1).y);
                UIPC_KERNEL_ASSERT(vert_row >= level_size(level).y
                                       && vert_row < level_size(level + 1).y,
                                   "scatter P1: vert_row=%d not in level %d [%d, %d)",
                                   vert_row,
                                   level,
                                   level_size(level).y,
                                   level_size(level + 1).y);

                if(vert_col / BANKSIZE == vert_row / BANKSIZE)
                {
                    int cluster_id = vert_col / BANKSIZE;
                    if(vert_col == vert_row)
                    {
                        // Both nodes merged into one: a diagonal block gets
                        // H + H^T. The inversion reads only the upper
                        // triangle of diagonal blocks, so add just that, the
                        // two terms summed first (6 atomics instead of 18).
                        int si = sym_index(vert_row % BANKSIZE, vert_col % BANKSIZE);
                        for(int i = 0; i < 3; i++)
                            for(int j = i; j < 3; j++)
                                atomicAdd(&(cluster_hess(cluster_id).M[si](i, j)),
                                          H(i, j) + H(j, i));
                    }
                    else if(vert_col > vert_row)
                    {
                        int si = sym_index(vert_row % BANKSIZE, vert_col % BANKSIZE);
                        for(int i = 0; i < 3; i++)
                            for(int j = 0; j < 3; j++)
                                atomicAdd(&(cluster_hess(cluster_id).M[si](i, j)),
                                          H(i, j));
                    }
                    else
                    {
                        int si = sym_index(vert_col % BANKSIZE, vert_row % BANKSIZE);
                        for(int i = 0; i < 3; i++)
                            for(int j = 0; j < 3; j++)
                                atomicAdd(&(cluster_hess(cluster_id).M[si](i, j)),
                                          H(j, i));
                    }
                    // Stop at the first coarse level where both endpoints share
                    // a bank: subsequent level-by-level coarsening propagates
                    // this accumulated block to all coarser levels without
                    // hammering the top levels with fine-level atomics.
                    break;
                }
            }
        }
    }

    // Launched with BANKSIZE * BANKSIZE = 256 threads per block. At most 48
    // registers (5 blocks per SM instead of 4 at the 52 the compiler picks
    // otherwise), so more blocks fit in one wave; only the register
    // allocation changes, not the operations. sm_75 runs at most 1024
    // threads, 4 such blocks, per SM.
#if defined(__CUDA_ARCH__) && __CUDA_ARCH__ < 800
#define UIPC_MAS_SCATTER_K2_MIN_BLOCKS 4
#else
#define UIPC_MAS_SCATTER_K2_MIN_BLOCKS 5
#endif
    __global__ void __launch_bounds__(256, UIPC_MAS_SCATTER_K2_MIN_BLOCKS)
        MASPreconditionerEngine_scatter_hessian_to_clusters_k2_kernel(
            int                                     level_num,
            cuda_tool::CBufferView<int>             going_next,
            cuda_tool::CBufferView<Int2>            level_size,
            cuda_tool::BufferView<ClusterMatrixSym> cluster_hess,
            cuda_tool::CBufferView<int>             part_to_real,
            cuda_tool::CBufferView<unsigned int>    fine_connect,
            cuda_tool::CBufferView<int>             prefix_orig,
            int                                     map_nodes,
            int                                     n)
    {
        using namespace cuda_tool;

        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= n)
            return;

        int cluster_stride = BANKSIZE * BANKSIZE;
        int cluster_id     = idx / cluster_stride;
        int local_row      = (idx % cluster_stride) / BANKSIZE;
        int local_col      = (idx % cluster_stride) % BANKSIZE;

        int global_row = cluster_id * BANKSIZE + local_row;
        int global_col = cluster_id * BANKSIZE + local_col;

        int rdx = global_row < map_nodes ? part_to_real(global_row) : -1;
        int cdx = global_col < map_nodes ? part_to_real(global_col) : -1;

        __shared__ int prefix;
        __shared__ int s_parent_id;
        if(threadIdx.x == 0)
        {
            prefix      = prefix_orig(cluster_id);
            s_parent_id = -1;
        }
        __syncthreads();

        if(prefix == 1)
        {
            // All valid nodes in this L0 cluster map to the same L1 node; elect one lane to write it.
            if(threadIdx.x < BANKSIZE)
            {
                const unsigned valid_mask = __ballot_sync(0x0000ffffu, cdx >= 0);
                if(valid_mask && threadIdx.x == __ffs(valid_mask) - 1)
                    s_parent_id = going_next(cdx);
            }

            bool valid = (rdx >= 0) && (cdx >= 0);
            double v00 = 0.0, v01 = 0.0, v02 = 0.0, v11 = 0.0, v12 = 0.0, v22 = 0.0;
            if(valid)
            {
                if(local_col >= local_row)
                {
                    const auto& m =
                        cluster_hess(cluster_id).M[sym_index(local_row, local_col)];
                    v00 = m(0, 0);
                    v01 = m(0, 1);
                    v02 = m(0, 2);
                    v11 = m(1, 1);
                    v12 = m(1, 2);
                    v22 = m(2, 2);
                }
                else
                {
                    const auto& m =
                        cluster_hess(cluster_id).M[sym_index(local_col, local_row)];
                    v00 = m(0, 0);
                    v01 = m(1, 0);
                    v02 = m(2, 0);
                    v11 = m(1, 1);
                    v12 = m(2, 1);
                    v22 = m(2, 2);
                }
            }

            // Block-wide 256 -> 1 reduction into a single upper-triangle 3x3 block:
            // emits only 6 atomicAdds to level 1 (instead of 8 warps * 6 * levels).
#pragma unroll
            for(int offset = 16; offset > 0; offset >>= 1)
            {
                v00 += __shfl_down_sync(0xffffffffu, v00, offset);
                v01 += __shfl_down_sync(0xffffffffu, v01, offset);
                v02 += __shfl_down_sync(0xffffffffu, v02, offset);
                v11 += __shfl_down_sync(0xffffffffu, v11, offset);
                v12 += __shfl_down_sync(0xffffffffu, v12, offset);
                v22 += __shfl_down_sync(0xffffffffu, v22, offset);
            }

            __shared__ double s_warp[8][6];
            const int         hw_warp = threadIdx.x >> 5;
            const int         lane    = threadIdx.x & 31;
            if(lane == 0)
            {
                s_warp[hw_warp][0] = v00;
                s_warp[hw_warp][1] = v01;
                s_warp[hw_warp][2] = v02;
                s_warp[hw_warp][3] = v11;
                s_warp[hw_warp][4] = v12;
                s_warp[hw_warp][5] = v22;
            }
            __syncthreads();

            if(threadIdx.x == 0 && s_parent_id >= 0 && level_num > 1)
            {
                double sum[6] = {s_warp[0][0],
                                 s_warp[0][1],
                                 s_warp[0][2],
                                 s_warp[0][3],
                                 s_warp[0][4],
                                 s_warp[0][5]};
#pragma unroll
                for(int w = 1; w < 8; ++w)
#pragma unroll
                    for(int k = 0; k < 6; ++k)
                        sum[k] += s_warp[w][k];

                const int next_id = s_parent_id;
                UIPC_KERNEL_ASSERT(next_id >= level_size(1).y
                                       && next_id < level_size(2).y,
                                   "scatter P2 diag: next_id=%d not in level 1 [%d, %d)",
                                   next_id,
                                   level_size(1).y,
                                   level_size(2).y);

                const int cid = next_id / BANKSIZE;
                const int bv  = next_id % BANKSIZE;
                const int si  = sym_index(bv, bv);
                auto&     dst = cluster_hess(cid).M[si];
                atomicAdd(&dst(0, 0), sum[0]);
                atomicAdd(&dst(0, 1), sum[1]);
                atomicAdd(&dst(0, 2), sum[2]);
                atomicAdd(&dst(1, 1), sum[3]);
                atomicAdd(&dst(1, 2), sum[4]);
                atomicAdd(&dst(2, 2), sum[5]);
            }
        }
        else
        {
            if(rdx < 0 || cdx < 0)
                return;

            Eigen::Matrix3d mat3;
            if(local_col >= local_row)
                mat3 = cluster_hess(cluster_id).M[sym_index(local_row, local_col)];
            else
                mat3 =
                    cluster_hess(cluster_id).M[sym_index(local_col, local_row)].transpose();

            int level = 1;
            while(level <= level_num - 1)
            {
                rdx = going_next(rdx);
                cdx = going_next(cdx);
                if(rdx < 0 || cdx < 0)
                    return;

                UIPC_KERNEL_ASSERT(rdx >= level_size(level).y
                                       && rdx < level_size(level + 1).y,
                                   "scatter P2: rdx=%d not in level %d [%d, %d)",
                                   rdx,
                                   level,
                                   level_size(level).y,
                                   level_size(level + 1).y);
                UIPC_KERNEL_ASSERT(cdx >= level_size(level).y
                                       && cdx < level_size(level + 1).y,
                                   "scatter P2: cdx=%d not in level %d [%d, %d)",
                                   cdx,
                                   level,
                                   level_size(level).y,
                                   level_size(level + 1).y);

                if(rdx / BANKSIZE == cdx / BANKSIZE)
                {
                    if(cdx >= rdx)
                    {
                        const int cid = cdx / BANKSIZE;
                        const int si = sym_index(rdx % BANKSIZE, cdx % BANKSIZE);
                        for(int i = 0; i < 3; i++)
                            for(int j = cdx == rdx ? i : 0; j < 3; j++)
                                atomicAdd(&(cluster_hess(cid).M[si](i, j)), mat3(i, j));
                    }
                    // Propagated to coarser levels by coarsen_level_kernel.
                    break;
                }
                level++;
            }
        }
    }

    // Coarsen assembled cluster Hessians from coarse level `src_level` (>= 1)
    // to the first coarser level where each entry's ancestors share a bank.
    // Diagonal 3x3 blocks at coarse levels hold only their upper triangle.
    __global__ void __launch_bounds__(256)
        MASPreconditionerEngine_coarsen_level_kernel(int src_level,
                                                     int level_num,
                                                     int level_begin,
                                                     int level_nodes,
                                                     cuda_tool::CBufferView<int> going_next,
                                                     cuda_tool::CBufferView<Int2> level_size,
                                                     cuda_tool::BufferView<ClusterMatrixSym> cluster_hess)
    {
        const int cluster_id = level_begin / BANKSIZE + blockIdx.x;
        const int local_row  = threadIdx.x / BANKSIZE;
        const int local_col  = threadIdx.x % BANKSIZE;
        const int r_node     = cluster_id * BANKSIZE + local_row;
        const int c_node     = cluster_id * BANKSIZE + local_col;
        const int level_end  = level_begin + level_nodes;

        __shared__ int  s_next[BANKSIZE];
        __shared__ int  s_parent_id;
        __shared__ bool s_same_parent;

        if(threadIdx.x < BANKSIZE)
        {
            const int node      = cluster_id * BANKSIZE + threadIdx.x;
            s_next[threadIdx.x] = node < level_end ? going_next(node) : -1;
        }
        __syncthreads();

        if(threadIdx.x == 0)
        {
            int  parent = -1;
            bool same   = true;
            for(int k = 0; k < BANKSIZE; ++k)
            {
                const int nxt = s_next[k];
                if(nxt >= 0)
                {
                    if(parent < 0)
                        parent = nxt;
                    else if(nxt != parent)
                        same = false;
                }
            }
            s_parent_id   = parent;
            s_same_parent = same && (parent >= 0);
        }
        __syncthreads();

        if(s_same_parent)
        {
            const bool valid = (r_node < level_end) && (c_node < level_end)
                               && (s_next[local_row] >= 0) && (s_next[local_col] >= 0);
            double v00 = 0.0, v01 = 0.0, v02 = 0.0, v11 = 0.0, v12 = 0.0, v22 = 0.0;
            if(valid)
            {
                if(local_col >= local_row)
                {
                    const auto& m =
                        cluster_hess(cluster_id).M[sym_index(local_row, local_col)];
                    v00 = m(0, 0);
                    v01 = m(0, 1);
                    v02 = m(0, 2);
                    v11 = m(1, 1);
                    v12 = m(1, 2);
                    v22 = m(2, 2);
                }
                else
                {
                    const auto& m =
                        cluster_hess(cluster_id).M[sym_index(local_col, local_row)];
                    v00 = m(0, 0);
                    v01 = m(1, 0);
                    v02 = m(2, 0);
                    v11 = m(1, 1);
                    v12 = m(2, 1);
                    v22 = m(2, 2);
                }
            }

#pragma unroll
            for(int offset = 16; offset > 0; offset >>= 1)
            {
                v00 += __shfl_down_sync(0xffffffffu, v00, offset);
                v01 += __shfl_down_sync(0xffffffffu, v01, offset);
                v02 += __shfl_down_sync(0xffffffffu, v02, offset);
                v11 += __shfl_down_sync(0xffffffffu, v11, offset);
                v12 += __shfl_down_sync(0xffffffffu, v12, offset);
                v22 += __shfl_down_sync(0xffffffffu, v22, offset);
            }

            __shared__ double s_warp[8][6];
            const int         hw_warp = threadIdx.x >> 5;
            const int         lane    = threadIdx.x & 31;
            if(lane == 0)
            {
                s_warp[hw_warp][0] = v00;
                s_warp[hw_warp][1] = v01;
                s_warp[hw_warp][2] = v02;
                s_warp[hw_warp][3] = v11;
                s_warp[hw_warp][4] = v12;
                s_warp[hw_warp][5] = v22;
            }
            __syncthreads();

            if(threadIdx.x == 0)
            {
                double sum[6] = {s_warp[0][0],
                                 s_warp[0][1],
                                 s_warp[0][2],
                                 s_warp[0][3],
                                 s_warp[0][4],
                                 s_warp[0][5]};
#pragma unroll
                for(int w = 1; w < 8; ++w)
#pragma unroll
                    for(int k = 0; k < 6; ++k)
                        sum[k] += s_warp[w][k];

                const int next_id = s_parent_id;
                UIPC_KERNEL_ASSERT(next_id >= level_size(src_level + 1).y
                                       && next_id < level_size(src_level + 2).y,
                                   "coarsen diag: next_id=%d not in level %d [%d, %d)",
                                   next_id,
                                   src_level + 1,
                                   level_size(src_level + 1).y,
                                   level_size(src_level + 2).y);
                const int cid = next_id / BANKSIZE;
                const int bv  = next_id % BANKSIZE;
                const int si  = sym_index(bv, bv);
                auto&     dst = cluster_hess(cid).M[si];
                atomicAdd(&dst(0, 0), sum[0]);
                atomicAdd(&dst(0, 1), sum[1]);
                atomicAdd(&dst(0, 2), sum[2]);
                atomicAdd(&dst(1, 1), sum[3]);
                atomicAdd(&dst(1, 2), sum[4]);
                atomicAdd(&dst(2, 2), sum[5]);
            }
        }
        else
        {
            if(r_node >= level_end || c_node >= level_end)
                return;
            int rdx = s_next[local_row];
            int cdx = s_next[local_col];
            if(rdx < 0 || cdx < 0)
                return;

            int level = src_level + 1;
            while(level < level_num)
            {
                UIPC_KERNEL_ASSERT(rdx >= level_size(level).y
                                       && rdx < level_size(level + 1).y,
                                   "coarsen: rdx=%d not in level %d [%d, %d)",
                                   rdx,
                                   level,
                                   level_size(level).y,
                                   level_size(level + 1).y);
                UIPC_KERNEL_ASSERT(cdx >= level_size(level).y
                                       && cdx < level_size(level + 1).y,
                                   "coarsen: cdx=%d not in level %d [%d, %d)",
                                   cdx,
                                   level,
                                   level_size(level).y,
                                   level_size(level + 1).y);

                if(rdx / BANKSIZE == cdx / BANKSIZE)
                {
                    if(cdx >= rdx)
                    {
                        const int cid = cdx / BANKSIZE;
                        const int si = sym_index(rdx % BANKSIZE, cdx % BANKSIZE);
                        auto& dst = cluster_hess(cid).M[si];
                        if(local_col >= local_row)
                        {
                            const auto& m =
                                cluster_hess(cluster_id).M[sym_index(local_row, local_col)];
                            for(int i = 0; i < 3; ++i)
                                for(int j = (cdx == rdx ? i : 0); j < 3; ++j)
                                    atomicAdd(&dst(i, j), m(i, j));
                        }
                        else
                        {
                            const auto& m =
                                cluster_hess(cluster_id).M[sym_index(local_col, local_row)];
                            for(int i = 0; i < 3; ++i)
                                for(int j = (cdx == rdx ? i : 0); j < 3; ++j)
                                    atomicAdd(&dst(i, j), m(j, i));
                        }
                    }
                    break;
                }
                if(level + 1 >= level_num)
                    break;
                rdx = going_next(rdx);
                cdx = going_next(cdx);
                if(rdx < 0 || cdx < 0)
                    break;
                ++level;
            }
        }
    }

    // Inversion of each 48x48 cluster matrix by sweeping its pivots
    // (Goodnight's sweep operator, no pivoting). Sweeping pivot k maps the
    // matrix to a_ij - a_ik a_kj / a_kk (i, j != k), a_ik / a_kk (i != k) and
    // -1 / a_kk; after all pivots it holds -A^{-1}. Every sweep keeps the
    // matrix symmetric, so only its upper triangle is kept, in registers.
    // Like the former Gauss-Jordan elimination it repairs zero diagonal
    // entries (padding nodes) to 1 and reads only the upper triangle of each
    // diagonal 3x3 block, whose lower entries it writes from the upper ones.
    //
    // One 96-thread block per cluster (block g inverts cluster g, or
    // g + skip_count from skip_begin on). The 48 columns are paired (c, 47 - c);
    // a pair's 49 upper-triangle entries form a sequence (slot sg <= c: row sg
    // of column c, else row 48 - sg of column 47 - c), and thread t holds
    // part t % 4 of pair t / 4: slots [0, 13), [13, 25), [25, 37) or [37, 49).
    // Per pivot, with C = column k (= row k) and inv_d = 1 / a_kk:
    //   1. every holder of a column-k entry publishes it to shared memory,
    //      and the holder of a_kk alone computes inv_d;
    //   2. threads 0..47 publish R_j = C_j * inv_d (R_k = -inv_d);
    //   3. every entry is updated: a_ij = fma(-C_i, R_j, a_ij) for i, j != k,
    //      a_kj = R_j (a_kk = -inv_d), and a_ik = C_i * inv_d computed as
    //      fma(-C_i, -inv_d, -0.0), which rounds the exact product once.
    // Each entry thus gets exactly the operations, operands and roundings of
    // the 24-thread sweep this replaced, so the inverse is bitwise the same;
    // with four times the warps per cluster the FP64 pipe stays busy (and
    // the empty level-0 banks are skipped).
    //
    // Launch-bounded to 6 blocks per SM. An SM's registers are split among
    // its 4 warp schedulers: at the 117 registers the kernel takes
    // otherwise (or at 112) 4 warps fit per scheduler, 5 blocks of 3 warps
    // per SM, so a cluster count just above a multiple of that leaves a
    // nearly empty second wave. The bound keeps the kernel at 96 registers
    // (a few values spill: 20 bytes per thread, two reloads per pivot), so 5
    // warps fit per scheduler and 6 blocks per SM. Only the register
    // allocation changes, not the operations.
    constexpr int   MAS_INVERT_THREADS = 96;
    __global__ void __launch_bounds__(MAS_INVERT_THREADS, 6)
        MASPreconditionerEngine_invert_cluster_matrices_kernel(
            cuda_tool::BufferView<ClusterMatrixSymF> cluster_inv,
            cuda_tool::CBufferView<ClusterMatrixSym> cluster_hess,
            int                                      skip_begin,
            int                                      skip_count)
    {
        constexpr int MAT_DIM = BANKSIZE * 3;  // 48
        constexpr int SLOTS   = 13;  // upper-triangle values per thread
        static_assert(MAS_INVERT_THREADS == 2 * MAT_DIM);

        const int g      = blockIdx.x;
        const int mat_id = g < skip_begin ? g : g + skip_count;
        const int t      = threadIdx.x;
        const int part   = t % 4;
        const int p      = t / 4;            // column of the pair's slots 0..p
        const int q      = MAT_DIM - 1 - p;  // column of slots p+1..48
        const int s0     = part == 0 ? 0 : 12 * part + 1;  // first pair slot
        const int len    = part == 0 ? 13 : 12;
        // this thread's slots [0, n_p) are in column p, [n_p, len) in column q
        const int n_p = min(max(p - s0 + 1, 0), len);

        // double-buffered by pivot parity: a pivot's publication cannot
        // overwrite what a slower thread still reads for the previous pivot
        __shared__ double s_c[2][MAT_DIM];  // column k
        __shared__ double s_r[2][MAT_DIM];  // R_j
        __shared__ double s_inv_d[2];

        double a[SLOTS];
#pragma unroll
        for(int s = 0; s < SLOTS; ++s)
        {
            const bool first = s < n_p;
            const int  row   = first ? s0 + s : MAT_DIM - s0 - s;
            const int  col   = first ? p : q;
            double     v     = 0.0;
            if(s < len)
            {
                v = cluster_hess(mat_id).M[sym_index(row / 3, col / 3)](row % 3, col % 3);
                if(row == col && v == 0.0)
                    v = 1.0;
            }
            a[s] = v;
        }

#pragma unroll 1
        for(int k = 0; k < MAT_DIM; ++k)
        {
            const int  buf    = k & 1;
            const bool p_is_k = p == k;
            const bool q_is_k = q == k;
            // publish column k: rows 0..k from the holders of column k, row k
            // of every later column from the holder of that entry
            double a_kk = 0.0;
            bool   own  = false;
#pragma unroll
            for(int s = 0; s < SLOTS; ++s)
            {
                if(s < len)
                {
                    const bool first = s < n_p;
                    const int  row   = first ? s0 + s : MAT_DIM - s0 - s;
                    const bool col_k = first ? p_is_k : q_is_k;
                    const int  dst   = col_k ? row : (first ? p : q);
                    if(col_k || row == k)
                        s_c[buf][dst] = a[s];
                    if(col_k && row == k)
                    {
                        a_kk = a[s];
                        own  = true;
                    }
                }
            }
            if(own)
                s_inv_d[buf] = 1.0 / a_kk;
            __syncthreads();
            const double inv_d = s_inv_d[buf];
            if(t < MAT_DIM)  // -1 * inv_d is exact
                s_r[buf][t] = (t == k ? -1.0 : s_c[buf][t]) * inv_d;
            __syncthreads();
            const double r_p = s_r[buf][p];
            const double r_q = s_r[buf][q];
#pragma unroll
            for(int s = 0; s < SLOTS; ++s)
            {
                if(s < len)
                {
                    const bool   first = s < n_p;
                    const int    row   = first ? s0 + s : MAT_DIM - s0 - s;
                    const bool   col_k = first ? p_is_k : q_is_k;
                    const double r_col = first ? r_p : r_q;
                    const double v = fma(-s_c[buf][row], r_col, col_k ? -0.0 : a[s]);
                    a[s] = row == k ? r_col : v;
                }
            }
        }

        // the sweeps leave -A^{-1}; inside a diagonal 3x3 block the holder of
        // an upper entry also writes the mirrored lower one
#pragma unroll
        for(int s = 0; s < SLOTS; ++s)
        {
            if(s < len)
            {
                const bool  first = s < n_p;
                const int   row   = first ? s0 + s : MAT_DIM - s0 - s;
                const int   col   = first ? p : q;
                const int   si    = sym_index(row / 3, col / 3);
                const float v     = static_cast<float>(-a[s]);
                cluster_inv(mat_id).M[si](row % 3, col % 3) = v;
                if(row / 3 == col / 3 && row < col)
                    cluster_inv(mat_id).M[si](col % 3, row % 3) = v;
            }
        }
    }

    // 128-thread blocks (eight 16-node banks per CTA): maximizes SM occupancy
    // on 170-SM GPUs while reducing coarse-level (l >= 2) residuals across all
    // 8 banks in shared memory / warp shuffles before global atomicAdd.
    constexpr int MAS_RESTRICT_BLOCKSIZE = 128;
    static_assert(MAS_RESTRICT_BLOCKSIZE % BANKSIZE == 0
                  && MAS_RESTRICT_BLOCKSIZE <= DEFAULT_BLOCKSIZE);
    static_assert(MAS_RESTRICT_BLOCKSIZE / BANKSIZE <= 32);

    template <bool UpdateXR>
    __global__ void MASPreconditionerEngine_build_multi_level_R_kernel(
        cuda_tool::DenseVectorView<Float>      X_view,
        cuda_tool::CDenseVectorView<Float>     P_view,
        cuda_tool::DenseVectorView<Float>      R_write_view,
        cuda_tool::CDenseVectorView<Float>     R_view,
        cuda_tool::CDenseVectorView<Float>     Ap_view,
        cuda_tool::CDense<Float>               rz,
        cuda_tool::CDense<Float>               pAp,
        cuda_tool::BufferView<Eigen::Vector3f> multi_lr,
        cuda_tool::CBufferView<int>            going_next,
        cuda_tool::CBufferView<Int2>           level_size,
        cuda_tool::CBufferView<int>            prefix_orig,
        cuda_tool::CBufferView<unsigned int>   fine_conn,
        cuda_tool::CBufferView<int>            part_to_real,
        cuda_tool::CDense<IndexT>              converged,
        int                                    level_num,
        int                                    N)
    {
        using namespace cuda_tool;

        // The flag, the partition index and every operand are loaded before
        // any store: x, r and the r written back may alias across components
        // for the compiler, which otherwise serializes load, update and store
        // per component. Each component keeps its expression.
        int          pdx      = blockIdx.x * blockDim.x + threadIdx.x;
        bool         in_range = (pdx < N);
        const IndexT conv     = *converged;
        int          idx      = in_range ? part_to_real(pdx) : -1;
        if(conv != 0)
            return;
        bool is_valid = (idx >= 0);

        Eigen::Vector3f r = Eigen::Vector3f::Zero();
        if(is_valid)
        {
            auto r_read = R_view.segment<3>(3 * idx);
            if constexpr(UpdateXR)
            {
                auto  x     = X_view.segment<3>(3 * idx);
                auto  p     = P_view.segment<3>(3 * idx);
                auto  r_out = R_write_view.segment<3>(3 * idx);
                auto  Ap    = Ap_view.segment<3>(3 * idx);
                Float xs[3], ps[3], rs[3], aps[3];
#pragma unroll
                for(int component = 0; component < 3; ++component)
                {
                    xs[component]  = x(component);
                    ps[component]  = p(component);
                    rs[component]  = r_read(component);
                    aps[component] = Ap(component);
                }
                const Float alpha = *rz / *pAp;
                Float       xn[3], rn[3];
#pragma unroll
                for(int component = 0; component < 3; ++component)
                {
                    xn[component] = xs[component] + alpha * ps[component];
                    rn[component] = rs[component] - alpha * aps[component];
                    r[component]  = static_cast<float>(rn[component]);
                }
#pragma unroll
                for(int component = 0; component < 3; ++component)
                {
                    x(component)     = xn[component];
                    r_out(component) = rn[component];
                }
            }
            else
            {
                r[0] = static_cast<float>(r_read(0));
                r[1] = static_cast<float>(r_read(1));
                r[2] = static_cast<float>(r_read(2));
            }
        }

        int lane_id       = threadIdx.x % BANKSIZE;
        int local_warp_id = threadIdx.x / BANKSIZE;
        int global_warp   = pdx / BANKSIZE;

        if(in_range)
            multi_lr(pdx) = r;

        if(level_num <= 1)
            return;

        constexpr int MAS_RESTRICT_WARPNUM = MAS_RESTRICT_BLOCKSIZE / BANKSIZE;
        __shared__ float sum_residual_s[MAS_RESTRICT_BLOCKSIZE * 3];
        __shared__ int   s_coarse_node[MAS_RESTRICT_WARPNUM];
        __shared__ float s_coarse_r[MAS_RESTRICT_WARPNUM * 3];
        auto             sum_residual = make_dense_1d(sum_residual_s);

        const unsigned int group_mask = mas_logical_group_mask();
        int                p_orig     = 0;
        if(lane_id == 0)
        {
            p_orig = in_range ? prefix_orig(global_warp) : 0;
            s_coarse_node[local_warp_id] = -1;
        }
        p_orig = __shfl_sync(group_mask, p_orig, 0, BANKSIZE);

        if(p_orig == 1)
        {
#pragma unroll
            for(int offset = BANKSIZE / 2; offset > 0; offset >>= 1)
            {
                r[0] += __shfl_down_sync(group_mask, r[0], offset, BANKSIZE);
                r[1] += __shfl_down_sync(group_mask, r[1], offset, BANKSIZE);
                r[2] += __shfl_down_sync(group_mask, r[2], offset, BANKSIZE);
            }

            if(lane_id == 0 && is_valid)
            {
                const int cur_l1 = going_next(idx);
                UIPC_KERNEL_ASSERT(cur_l1 >= level_size(1).y
                                       && cur_l1 < level_size(2).y,
                                   "build_R: cur=%d not in level 1 [%d, %d)",
                                   cur_l1,
                                   level_size(1).y,
                                   level_size(2).y);
                multi_lr(cur_l1) = r;
                if(level_num > 2)
                {
                    s_coarse_node[local_warp_id] = going_next(cur_l1);
                    s_coarse_r[local_warp_id]    = r[0];
                    s_coarse_r[local_warp_id + MAS_RESTRICT_WARPNUM]     = r[1];
                    s_coarse_r[local_warp_id + 2 * MAS_RESTRICT_WARPNUM] = r[2];
                }
            }
        }
        else
        {
            sum_residual(threadIdx.x)                              = 0;
            sum_residual(threadIdx.x + MAS_RESTRICT_BLOCKSIZE)     = 0;
            sum_residual(threadIdx.x + 2 * MAS_RESTRICT_BLOCKSIZE) = 0;
            __syncwarp(group_mask);

            unsigned int connect_msk  = is_valid ? fine_conn(idx) : 0U;
            int          elected_lane = is_valid ? __ffs(connect_msk) - 1 : 0;

            if(is_valid)
            {
                atomicAdd(&sum_residual(local_warp_id * BANKSIZE + elected_lane), r[0]);
                atomicAdd(&sum_residual(local_warp_id * BANKSIZE + elected_lane + MAS_RESTRICT_BLOCKSIZE),
                          r[1]);
                atomicAdd(&sum_residual(local_warp_id * BANKSIZE + elected_lane
                                        + 2 * MAS_RESTRICT_BLOCKSIZE),
                          r[2]);
            }

            __syncwarp(group_mask);

            unsigned int elected_prefix = __popc(connect_msk & lanemask_lt(lane_id));
            if(is_valid && elected_prefix == 0)
            {
                const Eigen::Vector3f comp_r(
                    sum_residual(threadIdx.x),
                    sum_residual(threadIdx.x + MAS_RESTRICT_BLOCKSIZE),
                    sum_residual(threadIdx.x + MAS_RESTRICT_BLOCKSIZE * 2));
                int cur = idx;
                for(int l = 0; l < level_num - 1; l++)
                {
                    cur = going_next(cur);
                    UIPC_KERNEL_ASSERT(cur >= level_size(l + 1).y
                                           && cur < level_size(l + 2).y,
                                       "build_R: cur=%d not in level %d [%d, %d)",
                                       cur,
                                       l + 1,
                                       level_size(l + 1).y,
                                       level_size(l + 2).y);
                    if(l == 0)
                    {
                        multi_lr(cur) = comp_r;
                    }
                    else
                    {
                        atomicAdd(&(multi_lr(cur)[0]), comp_r[0]);
                        atomicAdd(&(multi_lr(cur)[1]), comp_r[1]);
                        atomicAdd(&(multi_lr(cur)[2]), comp_r[2]);
                    }
                }
            }
        }

        if(level_num <= 2)
            return;

        // Reduce the CTA's single-component L1 bank residuals bottom-up across
        // levels 2 .. level_num-1 inside warp 0 before emitting global atomics.
        __syncthreads();

        constexpr unsigned int coarse_mask = (1u << MAS_RESTRICT_WARPNUM) - 1u;
        if(threadIdx.x < MAS_RESTRICT_WARPNUM)
        {
            const int lane = static_cast<int>(threadIdx.x);
            int       cur  = s_coarse_node[lane];
            float     rx   = (cur >= 0) ? s_coarse_r[lane] : 0.0f;
            float ry = (cur >= 0) ? s_coarse_r[lane + MAS_RESTRICT_WARPNUM] : 0.0f;
            float rz = (cur >= 0) ? s_coarse_r[lane + 2 * MAS_RESTRICT_WARPNUM] : 0.0f;

            for(int l = 1; l < level_num - 1; ++l)
            {
                const unsigned int eq = __match_any_sync(coarse_mask, cur);
                if(eq == coarse_mask && cur >= 0)
                {
                    // All banks in this CTA share the exact same coarse node:
                    // reduce in registers and let lane 0 finish all upper levels.
#pragma unroll
                    for(int offset = MAS_RESTRICT_WARPNUM / 2; offset > 0; offset >>= 1)
                    {
                        rx += __shfl_down_sync(coarse_mask, rx, offset, MAS_RESTRICT_WARPNUM);
                        ry += __shfl_down_sync(coarse_mask, ry, offset, MAS_RESTRICT_WARPNUM);
                        rz += __shfl_down_sync(coarse_mask, rz, offset, MAS_RESTRICT_WARPNUM);
                    }
                    if(lane == 0)
                    {
                        for(int ul = l; ul < level_num - 1; ++ul)
                        {
                            UIPC_KERNEL_ASSERT(cur >= level_size(ul + 1).y
                                                   && cur < level_size(ul + 2).y,
                                               "build_R: cur=%d not in level %d [%d, %d)",
                                               cur,
                                               ul + 1,
                                               level_size(ul + 1).y,
                                               level_size(ul + 2).y);
                            atomicAdd(&(multi_lr(cur)[0]), rx);
                            atomicAdd(&(multi_lr(cur)[1]), ry);
                            atomicAdd(&(multi_lr(cur)[2]), rz);
                            if(ul + 1 < level_num - 1)
                                cur = going_next(cur);
                        }
                    }
                    break;
                }

                s_coarse_r[lane]                            = 0.0f;
                s_coarse_r[lane + MAS_RESTRICT_WARPNUM]     = 0.0f;
                s_coarse_r[lane + 2 * MAS_RESTRICT_WARPNUM] = 0.0f;
                __syncwarp(coarse_mask);

                const int leader = (cur >= 0) ? (__ffs(eq) - 1) : -1;
                if(cur >= 0)
                {
                    atomicAdd(&s_coarse_r[leader], rx);
                    atomicAdd(&s_coarse_r[leader + MAS_RESTRICT_WARPNUM], ry);
                    atomicAdd(&s_coarse_r[leader + 2 * MAS_RESTRICT_WARPNUM], rz);
                }
                __syncwarp(coarse_mask);

                if(cur >= 0 && lane == leader)
                {
                    rx = s_coarse_r[lane];
                    ry = s_coarse_r[lane + MAS_RESTRICT_WARPNUM];
                    rz = s_coarse_r[lane + 2 * MAS_RESTRICT_WARPNUM];
                    UIPC_KERNEL_ASSERT(cur >= level_size(l + 1).y
                                           && cur < level_size(l + 2).y,
                                       "build_R: cur=%d not in level %d [%d, %d)",
                                       cur,
                                       l + 1,
                                       level_size(l + 1).y,
                                       level_size(l + 2).y);
                    atomicAdd(&(multi_lr(cur)[0]), rx);
                    atomicAdd(&(multi_lr(cur)[1]), ry);
                    atomicAdd(&(multi_lr(cur)[2]), rz);
                    if(l + 1 < level_num - 1)
                        cur = going_next(cur);
                }
                else
                {
                    cur = -1;
                    rx  = 0.0f;
                    ry  = 0.0f;
                    rz  = 0.0f;
                }
            }
        }
    }

    // Besides z = M^{-1} r per cluster, the solve clears the coarse residual
    // levels (index >= coarse_begin) once it has read them, so the next
    // restriction, which accumulates into them, needs no separate clear.
    // Block g solves cluster g, or g + skip_count from skip_begin on (the
    // empty banks between level 0 and level 1 are skipped).
    __global__ void MASPreconditionerEngine_schwarz_local_solve_kernel(
        cuda_tool::CBufferView<ClusterMatrixSymF> cluster_inv,
        cuda_tool::BufferView<Eigen::Vector3f>    multi_lr,
        cuda_tool::BufferView<float3>             multi_lz,
        cuda_tool::CDense<IndexT>                 converged,
        int                                       coarse_begin,
        int                                       skip_begin,
        int                                       skip_count,
        int                                       N)
    {
        using namespace cuda_tool;

        if(*converged != 0)
            return;
        constexpr int cluster_stride = BANKSIZE * BANKSIZE;

        const int g = blockIdx.x;
        int       idx =
            (g < skip_begin ? g : g + skip_count) * cluster_stride + threadIdx.x;
        if(idx >= N)
            return;

        int cluster_id = idx / cluster_stride;
        int local_row  = (idx % cluster_stride) / BANKSIZE;
        int local_col  = (idx % cluster_stride) % BANKSIZE;

        int vert_row = cluster_id * BANKSIZE + local_row;
        int vert_col = cluster_id * BANKSIZE + local_col;

        // This thread's inverse block does not depend on the shared residual:
        // read it before the barrier, so the loads overlap.
        const bool            upper = vert_col >= vert_row;
        const Eigen::Matrix3f inv =
            cluster_inv(cluster_id).M[upper ? sym_index(local_row, local_col) : sym_index(local_col, local_row)];

        __shared__ Eigen::Vector3f s_R_raw[BANKSIZE];
        auto                       s_R = make_dense_1d(s_R_raw);
        if(threadIdx.x < BANKSIZE)
            s_R(threadIdx.x) = multi_lr(vert_col);
        __syncthreads();

        // Only the loading threads touch multi_lr, and only this block reads
        // these entries, so they can be cleared right after the barrier.
        if(threadIdx.x < BANKSIZE && vert_col >= coarse_begin)
            multi_lr(vert_col) = Eigen::Vector3f::Zero();

        Eigen::Vector3f result;
        if(upper)
            result = inv * s_R(local_col);
        else
            result = inv.transpose() * s_R(local_col);

        const unsigned int group_mask = mas_logical_group_mask();
#pragma unroll
        for(int offset = BANKSIZE / 2; offset > 0; offset >>= 1)
        {
            result[0] += __shfl_down_sync(group_mask, result[0], offset, BANKSIZE);
            result[1] += __shfl_down_sync(group_mask, result[1], offset, BANKSIZE);
            result[2] += __shfl_down_sync(group_mask, result[2], offset, BANKSIZE);
        }

        if((threadIdx.x % BANKSIZE) == 0)
        {
            // Each cluster row is owned by exactly one logical warp. The
            // reduction completely overwrites its result, including padded
            // rows, so no zero-fill or atomic accumulation is needed.
            multi_lz(vert_row) = make_float3(result[0], result[1], result[2]);
        }
    }

    __global__ void MASPreconditionerEngine_collect_final_Z_kernel(
        cuda_tool::DenseVectorView<Float>  Z_view,
        cuda_tool::CDenseVectorView<Float> R_view,
        cuda_tool::CBufferView<float3>     multi_lz,
        cuda_tool::CBufferView<LevelTable> coarse_table,
        cuda_tool::CBufferView<int>        real_to_part,
        cuda_tool::CBufferView<Matrix3x3>  unpart_diag_inv,
        cuda_tool::CDense<IndexT>          converged,
        int                                level_num,
        int                                n)
    {
        using namespace cuda_tool;

        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= n)
            return;

        if(*converged != 0)
            return;
        int rdx = real_to_part(idx);

        // Unpartitioned vertices: the diagonal fallback when it is given
        // (the expression of FEMMASPreconditioner's former separate pass)
        if(rdx < 0)
        {
            if(unpart_diag_inv.size() != 0)
                Z_view.segment<3>(idx * 3).as_eigen() =
                    unpart_diag_inv(idx) * R_view.segment<3>(idx * 3).as_eigen();
            return;
        }

        // Start with the fine-level solution
        float3 cz = multi_lz(rdx);

        // Pure injection prolongation: sum coarse Z contributions directly,
        // matching StiffGIPC's __collectFinalZ_new (no scaling).
        // The Galerkin coarsening (H_coarse = R H R^T) is consistent with
        // the summation restriction, so no additional scaling is needed.
        LevelTable table = coarse_table(idx);
        for(int l = 1; l < level_num; l++)
        {
            int    node = table.index[l - 1];
            float3 val  = multi_lz(node);
            cz.x += val.x;
            cz.y += val.y;
            cz.z += val.z;
        }

        auto seg = Z_view.segment<3>(3 * idx);
        seg(0)   = static_cast<double>(cz.x);
        seg(1)   = static_cast<double>(cz.y);
        seg(2)   = static_cast<double>(cz.z);
    }

    // Prolongation and r^T z of the fused PCG step. Partitioned vertices hold
    // the r updated by build_multi_level_R<true>. The MAS passes never touch
    // an unpartitioned vertex, so with a diagonal fallback (non-empty
    // unpart_diag_inv) its x/r update and z = D^{-1} r happen here.
    constexpr int MAS_COLLECT_DOT_BLOCKSIZE = 128;

    __global__ void MASPreconditionerEngine_collect_final_Z_dot_kernel(
        cuda_tool::DenseVectorView<Float>  X_view,
        cuda_tool::CDenseVectorView<Float> P_view,
        cuda_tool::DenseVectorView<Float>  Z_view,
        cuda_tool::DenseVectorView<Float>  R_view,
        cuda_tool::CDenseVectorView<Float> Ap_view,
        cuda_tool::CDense<Float>           rz,
        cuda_tool::CDense<Float>           pAp,
        cuda_tool::CBufferView<float3>     multi_lz,
        cuda_tool::CBufferView<LevelTable> coarse_table,
        cuda_tool::CBufferView<int>        real_to_part,
        cuda_tool::CBufferView<Matrix3x3>  unpart_diag_inv,
        cuda_tool::Dense<Float>            rz_new,
        cuda_tool::CDense<IndexT>          converged,
        int                                level_num,
        int                                n)
    {
        using BlockReduce = cub::BlockReduce<Float, MAS_COLLECT_DOT_BLOCKSIZE>;
        __shared__ typename BlockReduce::TempStorage reduce_storage;

        const int idx = blockIdx.x * blockDim.x + threadIdx.x;
        Float     dot = Float{0};

        // The flag, the partition index and every operand are loaded before
        // any store (x, r and z may alias for the compiler, which otherwise
        // serializes load, update and store per component); each value keeps
        // its expression.
        const bool   in_range = idx < n;
        const IndexT conv     = *converged;
        const int    rdx      = in_range ? real_to_part(idx) : -1;
        if(in_range && conv == 0)
        {
            if(rdx < 0 && unpart_diag_inv.size() != 0)
            {
                auto  x  = X_view.segment<3>(3 * idx);
                auto  p  = P_view.segment<3>(3 * idx);
                auto  r  = R_view.segment<3>(3 * idx);
                auto  Ap = Ap_view.segment<3>(3 * idx);
                Float xs[3], ps[3], rs[3], aps[3];
#pragma unroll
                for(int component = 0; component < 3; ++component)
                {
                    xs[component]  = x(component);
                    ps[component]  = p(component);
                    rs[component]  = r(component);
                    aps[component] = Ap(component);
                }
                const Matrix3x3 D     = unpart_diag_inv(idx);
                const Float     alpha = *rz / *pAp;
                Vector3         r_new;
                Float           xn[3];
#pragma unroll
                for(int component = 0; component < 3; ++component)
                {
                    xn[component]    = xs[component] + alpha * ps[component];
                    r_new(component) = rs[component] - alpha * aps[component];
                }
                const Vector3 z_new = D * r_new;
#pragma unroll
                for(int component = 0; component < 3; ++component)
                {
                    x(component) = xn[component];
                    r(component) = r_new(component);
                }
                auto z = Z_view.segment<3>(3 * idx);
                z(0)   = z_new(0);
                z(1)   = z_new(1);
                z(2)   = z_new(2);
                dot = r_new(0) * z_new(0) + r_new(1) * z_new(1) + r_new(2) * z_new(2);
            }
            else if(rdx >= 0)
            {
                auto             r     = R_view.segment<3>(3 * idx);
                const Float      r0    = r(0);
                const Float      r1    = r(1);
                const Float      r2    = r(2);
                float3           cz    = multi_lz(rdx);
                const LevelTable table = coarse_table(idx);
                for(int l = 1; l < level_num; ++l)
                {
                    const float3 val = multi_lz(table.index[l - 1]);
                    cz.x += val.x;
                    cz.y += val.y;
                    cz.z += val.z;
                }

                auto        z  = Z_view.segment<3>(3 * idx);
                const Float z0 = static_cast<Float>(cz.x);
                const Float z1 = static_cast<Float>(cz.y);
                const Float z2 = static_cast<Float>(cz.z);
                z(0)           = z0;
                z(1)           = z1;
                z(2)           = z2;
                dot            = r0 * z0 + r1 * z1 + r2 * z2;
            }
        }

        const Float block_sum = BlockReduce(reduce_storage).Sum(dot);
        if(threadIdx.x == 0 && block_sum != Float{0})
            atomicAdd(rz_new.data(), block_sum);
    }
}  // namespace

// ============================================================================
// Phase 1: Initialization
// ============================================================================

void MASPreconditionerEngine::compute_num_levels(int vert_num)
{
    int n_level  = 1;
    int level_sz = bank_align(vert_num);

    while(level_sz > BANKSIZE)
    {
        level_sz /= BANKSIZE;
        n_level++;
        level_sz = bank_align(level_sz);
    }
    n_level++;
    m_level_num = std::min(n_level, MAX_LEVELS);
    m_active_level_num = 0;  // 0 = use full hierarchy (reset on each init_matrix)
}

void MASPreconditionerEngine::init_neighbor(int vert_num,
                                            int total_neighbor_num,
                                            int part_map_size,
                                            span<const unsigned int> h_neighbor_list,
                                            span<const unsigned int> h_neighbor_start,
                                            span<const unsigned int> h_neighbor_num,
                                            span<const int> h_part_to_real,
                                            span<const int> h_real_to_part)
{
    if(vert_num < 1)
        return;

    int max_nodes    = std::max(part_map_size, vert_num);
    int padded_nodes = bank_align(max_nodes);
    compute_num_levels(max_nodes);

    m_total_map_nodes = part_map_size;
    m_coarse_R_zero   = false;
    m_total_nodes     = vert_num;

    // Hierarchy buffers
    dense_level.resize(vert_num);
    real_to_part.resize(vert_num);
    coarse_tables.resize(vert_num);
    coarse_space_tables.resize(vert_num * m_level_num);
    level_sizes.resize(m_level_num + 1);
    going_next.resize(padded_nodes * m_level_num);
    prefix_original.resize(max_nodes);
    next_prefixes.resize(max_nodes);
    next_prefix_sums.resize(max_nodes);
    prefix_sum_original.resize(max_nodes);
    fine_connect_masks.resize(max_nodes);
    next_connect_masks.resize(max_nodes);

    // Neighbor buffers
    m_neighbor_list_size = total_neighbor_num;
    neighbor_lists.resize(total_neighbor_num);
    neighbor_starts.resize(vert_num);
    neighbor_nums.resize(vert_num);
    neighbor_lists_init.resize(total_neighbor_num);
    neighbor_nums_init.resize(vert_num);

    // Partition mappings
    part_to_real.resize(part_map_size);

    // Upload host data
    neighbor_lists_init.view().copy_from(h_neighbor_list.data());
    neighbor_starts.view().copy_from(h_neighbor_start.data());
    neighbor_nums_init.view().copy_from(h_neighbor_num.data());
    part_to_real.view().copy_from(h_part_to_real.data());
    real_to_part.view().copy_from(h_real_to_part.data());
}

void MASPreconditionerEngine::init_matrix()
{
    if(m_total_nodes < 1)
        return;

    // Restore neighbor data for initial hierarchy build
    neighbor_lists.view().copy_from(neighbor_lists_init.view());
    neighbor_nums.view().copy_from(neighbor_nums_init.view());

    int total_cluster = static_cast<int>(reorder_realtime() * 1.05);
    int num_blocks    = total_cluster / BANKSIZE;

    cluster_hessians.resize(num_blocks);
    cluster_inverses.resize(num_blocks);
    multi_level_R.resize(total_cluster);
    multi_level_Z.resize(total_cluster);
    m_coarse_R_zero = false;

    m_initialized = true;
}

// ============================================================================
// Hierarchy building
// ============================================================================

int MASPreconditionerEngine::reorder_realtime()
{
    level_sizes.fill(Int2{0, 0});
    coarse_space_tables.fill(-1);
    going_next.fill(-1);

    build_connect_mask_L0();
    prepare_prefix_sum_L0();
    build_level1();

    m_h_level_sizes.assign(m_level_num + 1, Int2{0, 0});
    m_h_level_sizes[0] = Int2{m_total_map_nodes, 0};

    for(int level = 1; level < m_level_num; level++)
    {
        next_connect_masks.fill(0u);
        build_connect_mask_Lx(level);

        level_sizes.view(level, 1).copy_to(&m_h_level_size);
        m_h_level_sizes[level] = m_h_level_size;

        next_level_cluster(level);
        prefix_sum_Lx(level);
        compute_next_level(level);
    }

    level_sizes.view(m_level_num, 1).copy_to(&m_h_level_size);
    m_h_level_sizes[m_level_num] = m_h_level_size;

    m_total_num_clusters = m_h_level_size.y;
    m_coarse_R_zero      = false;
    aggregation_kernel();

    return m_total_num_clusters;
}

// ---------------------------------------------------------------------------
// Build connectivity mask at level 0 (fine level)
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::build_connect_mask_L0()
{
    using namespace cuda_tool;
    int N = m_total_map_nodes;
    if(N < 1)
        return;

    auto k = MASPreconditionerEngine_build_connect_mask_L0_kernel;
    k<<<cuda_tool::best_grid_dim(N, k), cuda_tool::best_block_dim(k), 0, nullptr>>>(
        neighbor_starts.cview(),
        neighbor_nums.view(),
        neighbor_lists.view(),
        fine_connect_masks.view(),
        part_to_real.cview(),
        real_to_part.cview(),
        N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Prepare prefix sum at level 0 (uses shared memory)
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::prepare_prefix_sum_L0()
{
    using namespace cuda_tool;
    int N = m_total_map_nodes;
    if(N < 1)
        return;

    int block_size = DEFAULT_BLOCKSIZE;
    int num_blocks = (N + block_size - 1) / block_size;

    MASPreconditionerEngine_prepare_prefix_sum_L0_kernel<<<num_blocks, block_size, 0, nullptr>>>(
        fine_connect_masks.view(), prefix_original.view(), part_to_real.cview(), N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Build coarse level 1 from prefix sums
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::build_level1()
{
    using namespace cuda_tool;
    int N = m_total_map_nodes;
    if(N < 1)
        return;

    int block_size = BANKSIZE * BANKSIZE;
    int num_blocks = (N + block_size - 1) / block_size;
    int warp_num   = (N + BANKSIZE - 1) / BANKSIZE;

    cuda_tool::DeviceScan().ExclusiveSum(
        prefix_original.data(), prefix_sum_original.data(), warp_num);

    // Cluster matrices are indexed by  node_index / BANKSIZE.
    // Level-0 uses partition indices [0, N),  so its cluster IDs occupy
    // [0, ceil(N / BANKSIZE)).
    //
    // padded_N = align(N, BANKSIZE)
    //   — round N up to a BANKSIZE boundary so that every level-0 bank
    //     is a full block; level-1 indices must start no earlier than this
    //     to avoid sharing a cluster ID with any level-0 bank.
    //
    // max(padded_N, m_total_nodes)
    //   — when unpartitioned vertices exist,
    //     m_total_nodes > m_total_map_nodes is possible.  going_next is
    //     read at real-vertex indices [0, m_total_nodes), so level-1
    //     indices must also exceed m_total_nodes.
    //
    // align(..., BANKSIZE)
    //   — the outer align keeps the level-1 region BANKSIZE-aligned,
    //     which is required by the bank-based cluster addressing used
    //     in all subsequent kernels.
    int padded_N     = bank_align(N);
    int level1_begin = bank_align(std::max(padded_N, m_total_nodes));
    m_level1_begin   = level1_begin;

    MASPreconditionerEngine_build_level1_kernel<<<num_blocks, block_size, 0, nullptr>>>(
        level_sizes.view(),
        coarse_space_tables.view(),
        going_next.view(0, level1_begin),
        fine_connect_masks.cview(),
        prefix_sum_original.cview(),
        prefix_original.cview(),
        part_to_real.cview(),
        N,
        level1_begin);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Build connectivity mask at level x (coarsened)
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::build_connect_mask_Lx(int level)
{
    using namespace cuda_tool;
    int N = m_total_map_nodes;
    if(N < 1)
        return;

    int block_size = DEFAULT_BLOCKSIZE;
    int num_blocks = (N + block_size - 1) / block_size;

    MASPreconditionerEngine_build_connect_mask_Lx_kernel<<<num_blocks, block_size, 0, nullptr>>>(
        neighbor_starts.cview(),
        neighbor_nums.view(),
        neighbor_lists.view(),
        coarse_space_tables.cview(),
        next_connect_masks.view(),
        fine_connect_masks.cview(),
        part_to_real.cview(),
        level,
        m_total_nodes,
        N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Cluster connectivity at next level
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::next_level_cluster(int level)
{
    using namespace cuda_tool;
    int N = m_h_level_size.x;
    if(N < 1)
        return;

    int block_size = DEFAULT_BLOCKSIZE;
    int num_blocks = (N + block_size - 1) / block_size;

    MASPreconditionerEngine_next_level_cluster_kernel<<<num_blocks, block_size, 0, nullptr>>>(
        next_connect_masks.view(), next_prefixes.view(), N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Prefix sum at level x
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::prefix_sum_Lx(int level)
{
    using namespace cuda_tool;
    int N = m_h_level_size.x;
    if(N < 1)
        return;

    int level_begin       = m_h_level_size.y;
    int level_region_size = bank_align(N);
    int next_level_begin  = level_begin + level_region_size;
    int block_size        = BANKSIZE * BANKSIZE;
    int num_blocks        = (N + block_size - 1) / block_size;
    int warp_num          = (N + BANKSIZE - 1) / BANKSIZE;

    cuda_tool::DeviceScan().ExclusiveSum(next_prefixes.data(), next_prefix_sums.data(), warp_num);

    MASPreconditionerEngine_prefix_sum_Lx_kernel<<<num_blocks, block_size, 0, nullptr>>>(
        level_sizes.view(),
        next_prefixes.cview(),
        next_prefix_sums.cview(),
        next_connect_masks.view(),
        going_next.view(level_begin, level_region_size),
        level,
        next_level_begin,
        N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Compute next coarsening level
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::compute_next_level(int level)
{
    using namespace cuda_tool;
    int N = m_total_nodes;
    if(N < 1)
        return;

    auto k = MASPreconditionerEngine_compute_next_level_kernel;
    k<<<cuda_tool::best_grid_dim(N, k), cuda_tool::best_block_dim(k), 0, nullptr>>>(
        coarse_space_tables.view(), next_connect_masks.cview(), level, N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Build per-node level traversal table
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::aggregation_kernel()
{
    using namespace cuda_tool;
    int N = m_total_nodes;
    if(N < 1 || m_total_num_clusters < 1)
        return;

    int  level_num = m_level_num;
    auto k         = MASPreconditionerEngine_aggregation_kernel_kernel;
    k<<<cuda_tool::best_grid_dim(N, k), cuda_tool::best_block_dim(k), 0, nullptr>>>(
        coarse_tables.view(),
        going_next.cview(0, m_total_num_clusters),
        level_sizes.cview(),
        level_num,
        N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ============================================================================
// Phase 2: Assemble preconditioner
// ============================================================================

int MASPreconditionerEngine::assembled_cluster_count() const
{
    return m_total_nodes < 1 ? 0 : m_total_num_clusters / BANKSIZE;
}

void MASPreconditionerEngine::clear_cluster_hessians(int num_cluster_blocks, cudaStream_t stream)
{
    // ClusterMatrixSym{} is all +0.0, i.e. all-zero bits: one memset instead of a
    // fill kernel whose threads each write a whole cluster matrix serially. The
    // empty banks between level 0 and level 1 are never written or read, so
    // they keep the zeros of the allocation.
    const int level0_count = std::min(level0_cluster_count(), num_cluster_blocks);
    const int empty_count = empty_cluster_count();
    const int coarse_first = std::min(level0_count + empty_count, num_cluster_blocks);
    if(level0_count > 0)
        CUDA_TOOL_CHECK(cudaMemsetAsync(
            cluster_hessians.data(), 0, sizeof(ClusterMatrixSym) * level0_count, stream));
    if(num_cluster_blocks > coarse_first)
        CUDA_TOOL_CHECK(cudaMemsetAsync(cluster_hessians.data() + coarse_first,
                                        0,
                                        sizeof(ClusterMatrixSym) * (num_cluster_blocks - coarse_first),
                                        stream));
}

void MASPreconditionerEngine::prepare_preconditioner()
{
    // Only once set_preconditioner() has sized the buffers (they keep their
    // size, as the hierarchy is fixed after init_matrix()).
    const int num_cluster_blocks = assembled_cluster_count();
    if(num_cluster_blocks < 1
       || num_cluster_blocks > static_cast<int>(cluster_hessians.size()))
        return;

    // After everything enqueued on the default stream so far: the last
    // inversion (and a debug dump) read the Hessians.
    clear_cluster_hessians(num_cluster_blocks, m_hessian_clear_stream.fork());
    m_hessians_cleared = true;
}

void MASPreconditionerEngine::set_preconditioner(cuda_tool::CBufferView<Eigen::Matrix3d> triplet_values,
                                                 cuda_tool::CBufferView<int> row_ids,
                                                 cuda_tool::CBufferView<int> col_ids,
                                                 int dof_offset)
{
    // The partition adjacency and its multi-level hierarchy are invariant for the
    // lifetime of this engine. init_matrix() builds them once; rebuilding here
    // would repeat scans, kernel launches, and host synchronizations every Newton
    // iteration without changing the result.

    // Resize cluster matrices if needed
    int num_cluster_blocks = assembled_cluster_count();
    if(num_cluster_blocks < 1)
        return;

    // The default stream waits for a clear by prepare_preconditioner(),
    // which covered the buffers as they are sized now.
    bool cleared = std::exchange(m_hessians_cleared, false);
    if(cleared)
        m_hessian_clear_stream.join();

    if(num_cluster_blocks > static_cast<int>(cluster_hessians.size()))
    {
        cluster_hessians.resize(num_cluster_blocks);
        cluster_inverses.resize(num_cluster_blocks);
        cleared = false;
    }

    // Resize multi-level buffers if needed
    if(m_total_num_clusters > static_cast<int>(multi_level_R.size()))
    {
        multi_level_R.resize(m_total_num_clusters);
        multi_level_Z.resize(m_total_num_clusters);
        m_coarse_R_zero = false;
    }

    if(!cleared)
        clear_cluster_hessians(num_cluster_blocks, cuda_tool::default_stream());

    // Scatter BCOO Hessian blocks into cluster matrices
    scatter_hessian_to_clusters(triplet_values, row_ids, col_ids, dof_offset);

    // Invert each cluster matrix (symmetric pivot sweeps)
    invert_cluster_matrices();
}

// ---------------------------------------------------------------------------
// Scatter BCOO Hessian entries into cluster-level dense matrices
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::scatter_hessian_to_clusters(
    cuda_tool::CBufferView<Eigen::Matrix3d> triplet_values,
    cuda_tool::CBufferView<int>             row_ids,
    cuda_tool::CBufferView<int>             col_ids,
    int                                     dof_offset)
{
    using namespace cuda_tool;

    int triplet_num = static_cast<int>(triplet_values.size());

    // --- Pass 1: Place each 3x3 block at the finest level where both
    //             row and col belong to the same cluster. ---

    if(triplet_num > 0)
    {
        constexpr int k1_block = 256;
        const int     k1_grid  = (triplet_num + k1_block - 1) / k1_block;
        MASPreconditionerEngine_scatter_hessian_to_clusters_k1_kernel<<<k1_grid, k1_block, 0, nullptr>>>(
            dof_offset,
            m_level_num,
            going_next.cview(0, m_total_num_clusters),
            level_sizes.cview(),
            cluster_hessians.view(),
            real_to_part.cview(),
            triplet_values,
            row_ids,
            col_ids,
            m_total_nodes,
            triplet_num);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    if(m_level_num <= 1)
        return;

    // --- Pass 2: Coarsen level-0 cluster matrices to the next merging level
    //             (block-wide reduction for prefix==1 -> 6 atomics per cluster). ---

    int total_entries = level0_cluster_count() * BANKSIZE * BANKSIZE;
    if(total_entries < 1)
        return;
    int thread_num = BANKSIZE * BANKSIZE;
    int block_num  = (total_entries + thread_num - 1) / thread_num;
    static_assert(BANKSIZE * BANKSIZE == 256, "the k2 kernel's launch bounds");

    MASPreconditionerEngine_scatter_hessian_to_clusters_k2_kernel<<<block_num, thread_num, 0, nullptr>>>(
        m_level_num,
        going_next.cview(0, m_total_num_clusters),
        level_sizes.cview(),
        cluster_hessians.view(),
        part_to_real.cview(),
        fine_connect_masks.cview(),
        prefix_original.cview(),
        m_total_map_nodes,
        total_entries);
    CUDA_TOOL_CHECK(cudaGetLastError());

    // --- Pass 3: Propagate coarse levels bottom-up (level 1 -> 2 -> ...). ---
    for(int level = 1; level < m_level_num - 1; ++level)
    {
        const int level_nodes  = m_h_level_sizes[level].x;
        const int level_begin  = m_h_level_sizes[level].y;
        const int num_clusters = (level_nodes + BANKSIZE - 1) / BANKSIZE;
        if(num_clusters < 1)
            continue;
        MASPreconditionerEngine_coarsen_level_kernel<<<num_clusters, thread_num, 0, nullptr>>>(
            level,
            m_level_num,
            level_begin,
            level_nodes,
            going_next.cview(0, m_total_num_clusters),
            level_sizes.cview(),
            cluster_hessians.view());
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

// ---------------------------------------------------------------------------
// Inversion of each 48x48 cluster matrix (symmetric pivot sweeps)
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::invert_cluster_matrices()
{
    // m_total_num_clusters counts nodes of bank-aligned levels, BANKSIZE per cluster
    UIPC_ASSERT(m_total_num_clusters % BANKSIZE == 0,
                "MAS cluster node count {} is not bank aligned",
                m_total_num_clusters);
    // The banks between level 0 and level 1 hold no Hessian entry and no
    // pass reads what is computed from their inverses: they are skipped.
    invert_cluster_matrices(cluster_hessians.cview(),
                            cluster_inverses.view(),
                            m_total_num_clusters / BANKSIZE,
                            nullptr,
                            level0_cluster_count(),
                            empty_cluster_count());
}

int MASPreconditionerEngine::level0_cluster_count() const
{
    return bank_align(m_total_map_nodes) / BANKSIZE;
}

int MASPreconditionerEngine::empty_cluster_count() const
{
    return std::max(m_level1_begin / BANKSIZE - level0_cluster_count(), 0);
}

void MASPreconditionerEngine::invert_cluster_matrices(
    cuda_tool::CBufferView<ClusterMatrixSym> cluster_hess,
    cuda_tool::BufferView<ClusterMatrixSymF> cluster_inv,
    int                                      cluster_count,
    cudaStream_t                             stream,
    int                                      skip_begin,
    int                                      skip_count)
{
    using namespace cuda_tool;
    skip_begin = std::clamp(skip_begin, 0, std::max(cluster_count, 0));
    skip_count = std::clamp(skip_count, 0, std::max(cluster_count - skip_begin, 0));
    const int num_blocks = cluster_count - skip_count;  // one block per cluster
    if(num_blocks < 1)
        return;

    MASPreconditionerEngine_invert_cluster_matrices_kernel<<<num_blocks, MAS_INVERT_THREADS, 0, stream>>>(
        cluster_inv, cluster_hess, skip_begin, skip_count);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ============================================================================
// Phase 3: Apply preconditioning  z = M^{-1} r
// ============================================================================

// ---------------------------------------------------------------------------
// Restrict: accumulate residual R from fine to all coarser levels
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::build_multi_level_R(cuda_tool::CDenseVectorView<Float> R,
                                                  cuda_tool::CVarView<IndexT> converged,
                                                  cudaStream_t stream)
{
    using namespace cuda_tool;
    int N = m_total_map_nodes;
    if(N < 1)
        return;

    int block_size = MAS_RESTRICT_BLOCKSIZE;
    int num_blocks = (N + block_size - 1) / block_size;

    MASPreconditionerEngine_build_multi_level_R_kernel<false>
        <<<num_blocks, block_size, 0, stream>>>({},
                                                {},
                                                {},
                                                R,
                                                {},
                                                {},
                                                {},
                                                multi_level_R.view(),
                                                going_next.cview(0, m_total_num_clusters),
                                                level_sizes.cview(),
                                                prefix_original.cview(),
                                                fine_connect_masks.cview(),
                                                part_to_real.cview(),
                                                converged.cviewer(),
                                                m_level_num,
                                                N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Local solve: Z = cluster_inverse * R at each level
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::schwarz_local_solve(cuda_tool::CVarView<IndexT> converged,
                                                  cudaStream_t stream)
{
    using namespace cuda_tool;
    int N = m_total_num_clusters * BANKSIZE;  // one thread per (cluster, node-pair)
    if(N < 1)
        return;

    UIPC_ASSERT(m_total_num_clusters % BANKSIZE == 0,
                "MAS hierarchy size {} must be aligned to BANKSIZE {}",
                m_total_num_clusters,
                BANKSIZE);
    // one block per cluster but the empty banks between level 0 and level 1,
    // whose residuals nothing writes and whose solutions nothing reads
    constexpr int block_size = DEFAULT_BLOCKSIZE;
    const int     skip_begin = level0_cluster_count();
    const int     skip_count = empty_cluster_count();
    const int     num_blocks = m_total_num_clusters / BANKSIZE - skip_count;
    if(num_blocks < 1)
        return;

    MASPreconditionerEngine_schwarz_local_solve_kernel<<<num_blocks, block_size, 0, stream>>>(
        cluster_inverses.cview(),
        multi_level_R.view(),
        multi_level_Z.view(),
        converged.cviewer(),
        m_level1_begin,
        skip_begin,
        skip_count,
        N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ---------------------------------------------------------------------------
// Prolongate: sum Z contributions from all levels for each fine node
// ---------------------------------------------------------------------------
void MASPreconditionerEngine::collect_final_Z(cuda_tool::DenseVectorView<Float> Z,
                                              cuda_tool::CVarView<IndexT> converged,
                                              cudaStream_t stream,
                                              cuda_tool::CDenseVectorView<Float> R,
                                              cuda_tool::CBufferView<Matrix3x3> unpart_diag_inv)
{
    using namespace cuda_tool;
    int N = m_total_nodes;
    if(N < 1)
        return;
    UIPC_ASSERT(unpart_diag_inv.size() == 0
                    || (unpart_diag_inv.size() == (SizeT)N && R.size() == Z.size()),
                "MAS diagonal fallback has {} blocks for {} vertices",
                unpart_diag_inv.size(),
                N);

    int level_num = (m_active_level_num > 0) ? m_active_level_num : m_level_num;
    constexpr int bd   = 128;
    const int     grid = (N + bd - 1) / bd;
    MASPreconditionerEngine_collect_final_Z_kernel<<<grid, bd, 0, stream>>>(
        Z,
        R,
        multi_level_Z.cview(),
        coarse_tables.cview(),
        real_to_part.cview(),
        unpart_diag_inv,
        converged.cviewer(),
        level_num,
        N);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

// ============================================================================
// Apply: full preconditioning pipeline  z = M^{-1} r
// ============================================================================

void MASPreconditionerEngine::apply(cuda_tool::CDenseVectorView<Float> r,
                                    cuda_tool::DenseVectorView<Float>  z,
                                    cuda_tool::CVarView<IndexT> converged,
                                    cudaStream_t                stream,
                                    cuda_tool::CBufferView<Matrix3x3> unpart_diag_inv)
{
    if(m_total_nodes < 1)
        return;

    // Ensure multi-level buffers cover all clusters
    if(m_total_num_clusters > static_cast<int>(multi_level_R.size()))
    {
        multi_level_R.resize(m_total_num_clusters);
        multi_level_Z.resize(m_total_num_clusters);
        m_coarse_R_zero = false;
    }

    if(m_total_num_clusters > m_level1_begin)
    {
        multi_level_R
            .view(m_level1_begin, m_total_num_clusters - m_level1_begin)
            .fill(Eigen::Vector3f::Zero(), stream);
    }
    m_coarse_R_zero = true;

    // 1. Restrict: accumulate residual down through levels
    build_multi_level_R(r, converged, stream);

    // 2. Local solve: Z = cluster_inverse * R at each level
    schwarz_local_solve(converged, stream);

    // 3. Prolongate: sum Z from all levels back to fine nodes (and apply the
    //    diagonal fallback of the unpartitioned vertices)
    collect_final_Z(z, converged, stream, r, unpart_diag_inv);
}

void MASPreconditionerEngine::fused_pcg_update_apply_dot(
    cuda_tool::DenseVectorView<Float>  x,
    cuda_tool::CDenseVectorView<Float> p,
    cuda_tool::DenseVectorView<Float>  r,
    cuda_tool::CDenseVectorView<Float> Ap,
    cuda_tool::DenseVectorView<Float>  z,
    cuda_tool::CVarView<Float>         rz,
    cuda_tool::CVarView<Float>         pAp,
    cuda_tool::VarView<Float>          rz_new,
    cuda_tool::CVarView<IndexT>        converged,
    cudaStream_t                       stream,
    cuda_tool::CBufferView<Matrix3x3>  unpart_diag_inv)
{
    if(m_total_nodes < 1)
        return;

    UIPC_ASSERT(x.size() == 3 * m_total_nodes && p.size() == x.size()
                    && r.size() == x.size() && Ap.size() == x.size()
                    && z.size() == x.size(),
                "MAS fused PCG vectors must contain exactly all FEM degrees of freedom");
    UIPC_ASSERT(unpart_diag_inv.size() == 0 || unpart_diag_inv.size() == (SizeT)m_total_nodes,
                "MAS fused PCG diagonal fallback has {} blocks for {} vertices",
                unpart_diag_inv.size(),
                m_total_nodes);

    if(m_total_num_clusters > static_cast<int>(multi_level_R.size()))
    {
        multi_level_R.resize(m_total_num_clusters);
        multi_level_Z.resize(m_total_num_clusters);
        m_coarse_R_zero = false;
    }

    // The previous local solve left the coarse levels zero; clear them here
    // only before the first use after an allocation.
    if(!m_coarse_R_zero && m_total_num_clusters > m_level1_begin)
    {
        multi_level_R
            .view(m_level1_begin, m_total_num_clusters - m_level1_begin)
            .fill(Eigen::Vector3f::Zero(), stream);
    }
    m_coarse_R_zero = true;

    // every vertex unpartitioned: no hierarchy to restrict into (the
    // diagonal fallback below still serves them)
    if(m_total_map_nodes > 0)
    {
        const int build_blocks =
            (m_total_map_nodes + MAS_RESTRICT_BLOCKSIZE - 1) / MAS_RESTRICT_BLOCKSIZE;
        MASPreconditionerEngine_build_multi_level_R_kernel<true>
            <<<build_blocks, MAS_RESTRICT_BLOCKSIZE, 0, stream>>>(
                x,
                p,
                r,
                r.cviewer(),
                Ap,
                rz.cviewer(),
                pAp.cviewer(),
                multi_level_R.view(),
                going_next.cview(0, m_total_num_clusters),
                level_sizes.cview(),
                prefix_original.cview(),
                fine_connect_masks.cview(),
                part_to_real.cview(),
                converged.cviewer(),
                m_level_num,
                m_total_map_nodes);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    schwarz_local_solve(converged, stream);

    const int level_num = (m_active_level_num > 0) ? m_active_level_num : m_level_num;
    const int collect_blocks =
        (m_total_nodes + MAS_COLLECT_DOT_BLOCKSIZE - 1) / MAS_COLLECT_DOT_BLOCKSIZE;
    MASPreconditionerEngine_collect_final_Z_dot_kernel<<<collect_blocks, MAS_COLLECT_DOT_BLOCKSIZE, 0, stream>>>(
        x,
        p,
        z,
        r,
        Ap,
        rz.cviewer(),
        pAp.cviewer(),
        multi_level_Z.cview(),
        coarse_tables.cview(),
        real_to_part.cview(),
        unpart_diag_inv,
        rz_new.viewer(),
        converged.cviewer(),
        level_num,
        m_total_nodes);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

void MASPreconditionerEngine::dump_cluster_matrices_debug(std::string_view output_dir,
                                                          SizeT frame,
                                                          SizeT newton_iter)
{
    if(!m_initialized || cluster_hessians.size() == 0)
        return;

    cuda_tool::debug_sync_all();

    // Materialize the path once for the lambdas / std::ofstream consumers below.
    const std::filesystem::path output_dir_path{output_dir};

    const size_t                   nb = cluster_hessians.size();
    std::vector<ClusterMatrixSym>  h_hess(nb);
    std::vector<ClusterMatrixSymF> h_inv(nb);

    cluster_hessians.view(0, nb).copy_to(h_hess.data());
    cluster_inverses.view(0, nb).copy_to(h_inv.data());

    // The scatter adds only the upper triangle of the coarse diagonal blocks
    // (all the inversion reads); mirror it so the dump shows whole blocks.
    const size_t coarse_first = static_cast<size_t>(
        std::max(0, level0_cluster_count() + empty_cluster_count()));
    for(size_t c = coarse_first; c < nb; ++c)
        for(int b = 0; b < BANKSIZE; ++b)
        {
            auto& D = h_hess[c].M[sym_index(b, b)];
            for(int i = 0; i < 3; ++i)
                for(int j = 0; j < i; ++j)
                    D(i, j) = D(j, i);
        }

    // Block-upper-triangle dump: coordinate real general, (nb*48) × (nb*48) block-diagonal.
    // Each cluster writes SYM_BLOCK_COUNT full 3×3 blocks at their upper-triangle positions.
    // Diagonal blocks are full 3×3 (not scalar-upper-triangle), matching GPU storage exactly.
    // Uses fmt::memory_buffer + FILE* pattern consistent with utils/matrix_market.h.
    constexpr int DIM       = BANKSIZE * 3;
    const int     mat_size  = static_cast<int>(nb) * DIM;
    const int64_t total_nnz = static_cast<int64_t>(nb) * SYM_BLOCK_COUNT * 9;

    auto write_mtx = [&]<typename Scalar>(const std::vector<ClusterMatrixSymT<Scalar>>& clusters,
                                          std::string_view kind)
    {
        auto path = output_dir_path
                    / fmt::format("mas_cluster_{}.f{}.n{}.mtx", kind, frame, newton_iter);
        auto path_str = path.string();

        auto buf = fmt::memory_buffer();

        fmt::format_to(std::back_inserter(buf),
                       "%%MatrixMarket matrix coordinate real general\n"
                       "% MAS cluster {} block-upper-triangle ({} clusters, banksize={})\n"
                       "{} {} {}\n",
                       kind,
                       nb,
                       BANKSIZE,
                       mat_size,
                       mat_size,
                       total_nnz);

        for(size_t c = 0; c < clusters.size(); c++)
        {
            const int base = static_cast<int>(c) * DIM;

            for(int br = 0; br < BANKSIZE; br++)
            {
                for(int bc = br; bc < BANKSIZE; bc++)
                {
                    int         k   = BANKSIZE * br - br * (br + 1) / 2 + bc;
                    const auto& blk = clusters[c].M[k];

                    for(int i = 0; i < 3; i++)
                        for(int j = 0; j < 3; j++)
                            fmt::format_to(std::back_inserter(buf),
                                           "{} {} {:.17g}\n",
                                           base + br * 3 + i + 1,
                                           base + bc * 3 + j + 1,
                                           static_cast<double>(blk(i, j)));
                }
            }
        }

        FILE* fp = std::fopen(path_str.c_str(), "w");
        if(!fp)
        {
            UIPC_WARN_WITH_LOCATION("MAS dump: open {} failed", path_str);
            return;
        }
        std::fwrite(buf.data(), 1, buf.size(), fp);
        std::fclose(fp);
        logger::info("MAS dump: wrote {}", path_str);
    };

    write_mtx(h_hess, "hess");
    write_mtx(h_inv, "inv");

    // Partition metadata as JSON
    {
        auto path = output_dir_path
                    / fmt::format("mas_cluster_meta.f{}.n{}.json", frame, newton_iter);
        std::ofstream out(path);
        if(!out)
        {
            UIPC_WARN_WITH_LOCATION("MAS dump: open {} failed", path.string());
            return;
        }

        Json j;
        j["total_nodes"]        = m_total_nodes;
        j["total_map_nodes"]    = m_total_map_nodes;
        j["total_clusters"]     = m_total_num_clusters;
        j["num_cluster_blocks"] = nb;
        j["banksize"]           = BANKSIZE;
        j["sym_block_count"]    = SYM_BLOCK_COUNT;
        j["frame"]              = frame;
        j["newton_iter"]        = newton_iter;

        if(m_total_map_nodes > 0)
        {
            std::vector<int> h_part_to_real(static_cast<size_t>(m_total_map_nodes));
            part_to_real.view(0, m_total_map_nodes).copy_to(h_part_to_real.data());
            j["part_to_real"] = h_part_to_real;
        }

        // Hierarchy: level_sizes (start position .y, count .x per level)
        {
            std::vector<Int2> h_lvl(static_cast<size_t>(m_level_num + 1));
            level_sizes.view(0, m_level_num + 1).copy_to(h_lvl.data());
            Json jl = Json::array();
            for(int l = 0; l <= m_level_num; l++)
            {
                Json e;
                e["level"]  = l;
                e["count"]  = h_lvl[l].x;
                e["offset"] = h_lvl[l].y;
                jl.push_back(e);
            }
            j["levels"]    = jl;
            j["level_num"] = m_level_num;
        }

        // going_next: maps each "padded position in level X" -> "padded position in level X+1"
        if(m_total_num_clusters > 0)
        {
            std::vector<int> h_gn(static_cast<size_t>(m_total_num_clusters));
            going_next.view(0, m_total_num_clusters).copy_to(h_gn.data());
            j["going_next"] = h_gn;
        }

        // real_to_part: fine real index -> padded fine position (for restriction)
        if(m_total_nodes > 0)
        {
            std::vector<int> h_r2p(static_cast<size_t>(m_total_nodes));
            real_to_part.view(0, m_total_nodes).copy_to(h_r2p.data());
            j["real_to_part"] = h_r2p;
        }

        out << j.dump(4) << '\n';
        logger::info("MAS dump: wrote {}", path.string());
    }
}

}  // namespace uipc::backend::cuda
