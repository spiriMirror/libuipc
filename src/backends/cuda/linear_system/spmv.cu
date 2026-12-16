/*
 * NVIDIA contributions: fused sparse-matrix/vector multiplication and
 * dot-product launch paths; the device triplet-count guard that skips warps
 * past the live triplets, the unit-scale specialization, one segment analysis
 * per warp with a shared diagonal/off-diagonal dot path, and 128-thread
 * blocks.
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

#include <linear_system/spmv.h>
#include <algorithm/fast_segmental_reduce.h>
#include <cuda_tool/cub.h>
#include <cuda_tool/cuda_tool.h>
#include <cub/warp/warp_reduce.cuh>
#include <cub/warp/warp_scan.cuh>
#include <cub/util_math.cuh>
#include <cuda_device/bit_operation.h>
#include <cuda_device/builtin.h>
#include <Eigen/Sparse>

namespace uipc::backend::cuda
{
__host__ __device__ constexpr int b2i(bool b)
{
    return b ? 1 : 0;
}

struct Flags
{
    union
    {
        struct
        {
            unsigned char is_head;
            unsigned char is_cross_warp;
            unsigned char is_valid;
        };
        unsigned int flags;
    };

    __host__ __device__ void b2i()
    {
        is_head       = is_head ? 1 : 0;
        is_cross_warp = is_cross_warp ? 1 : 0;
        is_valid      = is_valid ? 1 : 0;
    }
};

namespace
{
    // Four warps per block, each still reducing its own 32 triplets: the
    // grid covers the BCOO capacity, so a call with nothing to do (the
    // pipelined no-op slot) schedules a quarter of the blocks; the dot and y
    // atomics keep their addends and only arrive in another order.
    constexpr int RbkSymSpmvDotBlockDim = 128;
    static_assert(RbkSymSpmvDotBlockDim >= 32);
    static_assert(RbkSymSpmvDotBlockDim <= 1024);
    static_assert(RbkSymSpmvDotBlockDim % 32 == 0);

    // y = b * y, shared by sym_spmv / rbk_spmv / rbk_sym_spmv / rbk_sym_spmv_dot
    __global__ void Spmv_scale_y_kernel(Float b, cuda_tool::DenseVectorView<Float> y, int n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        y(i) = b * y(i);
    }

    __global__ void Spmv_sym_spmv_kernel(Float                                a,
                                         cuda_tool::CBCOOMatrixView<Float, 3> A,
                                         cuda_tool::CDenseVectorView<Float>   x,
                                         cuda_tool::DenseVectorView<Float>    y,
                                         int                                  n)
    {
        int index = blockIdx.x * blockDim.x + threadIdx.x;
        if(index >= n)
            return;

        constexpr int N = 3;
        using T         = Float;

        auto&& [i, j, block] = A(index);

        if(i == j)  // diagonal block
        {
            auto seg_x = x.segment<N>(j * N);

            Eigen::Vector<T, N> vec_x  = seg_x.as_eigen();
            auto                result = a * block * vec_x;

            auto seg_y = y.segment<N>(i * N);
            seg_y.atomic_add(result.eval());
        }
        else  // off-diagonal block
        {
            // ij-th block
            {
                auto seg_x = x.segment<N>(j * N);

                Eigen::Vector<T, N> vec_x  = seg_x.as_eigen();
                auto                result = a * block * vec_x;

                auto seg_y = y.segment<N>(i * N);
                seg_y.atomic_add(result.eval());
            }

            // ji-th block
            {
                auto seg_x = x.segment<N>(i * N);

                Eigen::Vector<T, N> vec_x  = seg_x.as_eigen();
                auto                result = a * block.transpose() * vec_x;

                auto seg_y = y.segment<N>(j * N);
                seg_y.atomic_add(result.eval());
            }
        }
    }

    __global__ void Spmv_rbk_spmv_kernel(Float                                a,
                                         cuda_tool::CBCOOMatrixView<Float, 3> A,
                                         cuda_tool::CDenseVectorView<Float>   x,
                                         cuda_tool::DenseVectorView<Float>    y)
    {
        constexpr int          warp_size = 32;
        constexpr unsigned int warp_mask = ~0u;
        constexpr int          block_dim = 128;
        constexpr int          N         = 3;

        using WarpReduceInt   = cub::WarpReduce<int, warp_size>;
        using WarpReduceFloat = cub::WarpReduce<Float, warp_size>;
        using WarpScanInt     = cub::WarpScan<int>;

        auto global_thread_id   = blockDim.x * blockIdx.x + threadIdx.x;
        auto thread_id_in_block = threadIdx.x;
        auto warp_id            = thread_id_in_block / warp_size;
        auto lane_id            = thread_id_in_block & (warp_size - 1);

        __shared__ union
        {
            typename WarpReduceInt::TempStorage temp_storage_int[block_dim / warp_size];
            typename WarpReduceFloat::TempStorage temp_storage_float[block_dim / warp_size];
        };

        int prev_i = -1;
        int next_i = -1;
        int i      = -1;

        Flags   flags;
        Vector3 vec;
        flags.is_cross_warp = 0;


        if(global_thread_id > 0 && global_thread_id < A.triplet_count())
        {
            auto prev_triplet = A(global_thread_id - 1);
            prev_i            = prev_triplet.row_index;
        }

        if(global_thread_id < A.triplet_count() - 1)
        {
            auto next_triplet = A(global_thread_id + 1);
            next_i            = next_triplet.row_index;
        }

        if(global_thread_id < A.triplet_count())
        {
            auto Triplet = A(global_thread_id);
            i            = Triplet.row_index;
            auto j       = Triplet.col_index;

            vec = Triplet.value * x.segment<N>(j * N).as_eigen();

            flags.is_valid = 1;
        }
        else
        {
            i = -1;
            vec.setZero();
            flags.is_valid      = 0;
            flags.is_cross_warp = 0;
        }

        if(lane_id == 0)
        {
            flags.is_head = 1;
            // if this thread is the first thread in the warp
            // check if the previous triplet is in the same row
            // if so, this row crosses the warp boundary, we need use atomic add
            flags.is_cross_warp = b2i(prev_i == i);
        }
        else
        {
            flags.is_head = b2i(prev_i != i);  // must be 1 or 0, or the result is undefined

            if(lane_id == warp_size - 1)
            {
                // if this thread is the last thread in the warp
                // check if the next triplet is in the same row
                // if so, this row crosses the warp boundary, we need use atomic add
                flags.is_cross_warp = b2i(next_i == i);
            }
        }

        flags.flags =
            WarpReduceInt(temp_storage_int[warp_id])
                .HeadSegmentedReduce(flags.flags,
                                     flags.is_head,
                                     [](uint32_t a, uint32_t b) { return a + b; });

        vec.x() = WarpReduceFloat(temp_storage_float[warp_id])
                      .HeadSegmentedReduce(vec.x(),
                                           flags.is_head,
                                           [](Float a, Float b) { return a + b; });

        vec.y() = WarpReduceFloat(temp_storage_float[warp_id])
                      .HeadSegmentedReduce(vec.y(),
                                           flags.is_head,
                                           [](Float a, Float b) { return a + b; });

        vec.z() = WarpReduceFloat(temp_storage_float[warp_id])
                      .HeadSegmentedReduce(vec.z(),
                                           flags.is_head,
                                           [](Float a, Float b) { return a + b; });


        // cub::WARP_SYNC(warp_mask);

        flags.is_head = b2i(flags.is_head && flags.is_valid);

        flags.b2i();
        int is_head_mask = detail::bit_operation::WARP_BALLOT(flags.is_head, warp_mask);
        uint32_t offset = __fns(is_head_mask, 0, lane_id + 1);

        int valid_bit = (offset != ~0u);
        int shuffle_mask = detail::bit_operation::WARP_BALLOT(valid_bit, warp_mask);

        i           = cub::ShuffleIndex<32>(i, offset, shuffle_mask);
        flags.flags = cub::ShuffleIndex<32>(flags.flags, offset, shuffle_mask);
        vec.x()     = cub::ShuffleIndex<32>(vec.x(), offset, shuffle_mask);
        vec.y()     = cub::ShuffleIndex<32>(vec.y(), offset, shuffle_mask);
        vec.z()     = cub::ShuffleIndex<32>(vec.z(), offset, shuffle_mask);

        if(valid_bit && flags.is_head && flags.is_valid)
        {
            auto seg_y  = y.segment<N>(i * N);
            auto result = a * vec;

            if(flags.is_cross_warp)
            {
                seg_y.atomic_add(result.eval());
            }
            else
            {
                seg_y.as_eigen() += result.eval();
            }
        }
    }

    __global__ void Spmv_rbk_sym_spmv_kernel(Float a,
                                             cuda_tool::CBCOOMatrixView<Float, 3> A,
                                             cuda_tool::CDenseVectorView<Float> x,
                                             cuda_tool::DenseVectorView<Float> y,
                                             int n)
    {
        constexpr int warp_size = 32;
        constexpr int block_dim = 256;
        constexpr int N         = 3;

        const int padded_n = (n + warp_size - 1) & ~(warp_size - 1);
        for(int idx = blockIdx.x * blockDim.x + threadIdx.x; idx < padded_n;
            idx += gridDim.x * blockDim.x)
        {
            using WarpReduceInt   = cub::WarpReduce<int, warp_size>;
            using WarpReduceFloat = cub::WarpReduce<Float, warp_size>;
            using WarpScanInt     = cub::WarpScan<int>;

            auto global_thread_id   = idx;
            auto thread_id_in_block = threadIdx.x;
            auto warp_id            = thread_id_in_block / warp_size;
            auto lane_id            = thread_id_in_block & (warp_size - 1);

            __shared__ union
            {
                typename WarpReduceInt::TempStorage temp_storage_int[block_dim / warp_size];
                typename WarpReduceFloat::TempStorage temp_storage_float[block_dim / warp_size];
            };

            int     prev_i = -1;
            int     i      = -1;
            Flags   flags;
            Vector3 vec = Vector3::Zero();

            // In symmtric version, we don't need to check the cross warp
            flags.is_cross_warp = 0;
            flags.is_valid      = 0;

            if(global_thread_id < n)
            {
                // set the previous row index
                if(global_thread_id > 0)
                {
                    auto prev_triplet = A(global_thread_id - 1);
                    prev_i            = prev_triplet.row_index;
                }

                auto Triplet = A(global_thread_id);
                i            = Triplet.row_index;
                auto j       = Triplet.col_index;

                vec = Triplet.value * x.segment<N>(j * N).as_eigen();

                flags.is_valid = 1;

                if(i != j)  // process lower triangle
                {
                    Vector3 vec_ = a * Triplet.value.transpose()
                                   * x.segment<N>(i * N).as_eigen();

                    y.segment<N>(j * N).atomic_add(vec_);
                }
            }

            if(lane_id == 0 || global_thread_id == n)
            {
                flags.is_head = 1;
            }
            else if(flags.is_valid)
            {
                flags.is_head = b2i(prev_i != i);  // must be 1 or 0, or the result is undefined
            }
            else
            {
                flags.is_head = 0;
            }

            // ----------------------------------- warp reduce ----------------------------------------------
            vec.x() =
                WarpReduceFloat(temp_storage_float[warp_id])
                    .HeadSegmentedReduce(vec.x(),
                                         flags.is_head,
                                         [](Float a, Float b) { return a + b; });

            vec.y() =
                WarpReduceFloat(temp_storage_float[warp_id])
                    .HeadSegmentedReduce(vec.y(),
                                         flags.is_head,
                                         [](Float a, Float b) { return a + b; });

            vec.z() =
                WarpReduceFloat(temp_storage_float[warp_id])
                    .HeadSegmentedReduce(vec.z(),
                                         flags.is_head,
                                         [](Float a, Float b) { return a + b; });
            // ----------------------------------- warp reduce -----------------------------------------------

            if(flags.is_valid && flags.is_head)
            {
                auto seg_y  = y.segment<N>(i * N);
                auto result = a * vec;

                // Must use atomic add!
                // Because the same row may be processed by different warps
                seg_y.atomic_add(result.eval());
            }
        }
    }

    // Head-segmented warp sums of the three components of v, each with
    // exactly the additions of CUB's WarpReduce<Float, 32>::HeadSegmentedReduce
    // (shuffle variant): at offsets 1, 2, 4, 8 and 16 a lane adds the value of
    // lane + offset when that lane is in its segment. No lane adds anything at
    // an offset of at least the warp's longest segment, so those steps are
    // skipped (warp-uniformly; rows of the BCOO upper triangle are a few
    // blocks long, so usually the last one or two of the five). One loop
    // serves the three components, so their shuffle-add chains interleave.
    __device__ __forceinline__ void spmv_segmented_sum(Vector3& v,
                                                       const cuda_tool::WarpHeadSegments& seg,
                                                       int lane_id)
    {
#pragma unroll
        for(int offset = 1; offset < 32; offset <<= 1)
        {
            if(offset >= seg.max_len)
                break;
            const Float ox = __shfl_down_sync(0xffffffffu, v.x(), offset);
            const Float oy = __shfl_down_sync(0xffffffffu, v.y(), offset);
            const Float oz = __shfl_down_sync(0xffffffffu, v.z(), offset);
            if(offset + lane_id <= seg.last_lane)
            {
                v.x() = v.x() + ox;
                v.y() = v.y() + oy;
                v.z() = v.z() + oz;
            }
        }
    }

    inline int cached_spmv_sm_count()
    {
        int device = 0;
        CUDA_TOOL_CHECK(cudaGetDevice(&device));
        static thread_local int cached_device = -1;
        static thread_local int cached_count  = 0;
        if(device != cached_device || cached_count <= 0)
        {
            int count = 1;
            CUDA_TOOL_CHECK(cudaDeviceGetAttribute(&count, cudaDevAttrMultiProcessorCount, device));
            cached_count  = std::max(count, 1);
            cached_device = device;
        }
        return cached_count;
    }

    // UnitScale: the caller passes a == 1 (the fused PCG always does). The
    // kernel then skips every multiplication by a (13 of the about 55 FP64
    // instructions of an off-diagonal triplet; GB20x runs FP64 at 1:64 and
    // this kernel is FP64-bound). Uses a warp-stride loop capped to a compact
    // full-occupancy grid (eliminating tens of thousands of empty capacity
    // blocks per PCG iteration) and reduces d_dot per block instead of per warp.
    template <bool Pipelined, bool UnitScale>
    __global__ void Spmv_rbk_sym_spmv_dot_kernel(Float a,
                                                 cuda_tool::CBCOOMatrixView<Float, 3> A,
                                                 cuda_tool::CDenseVectorView<Float> x,
                                                 cuda_tool::DenseVectorView<Float> y,
                                                 cuda_tool::Dense<Float> d_dot,
                                                 cuda_tool::CDense<IndexT> d_triplet_count,
                                                 Float*        next_y,
                                                 int           next_y_size,
                                                 Float*        next_dot,
                                                 const IndexT* converged)
    {
        const int global_thread_id   = blockDim.x * blockIdx.x + threadIdx.x;
        const int thread_id_in_block = threadIdx.x;

        // count lives on device: a graph capturing this kernel then stays
        // valid when the matrix nnz changes within the reserved capacity
        // (read together with the converged flag)
        const int triplet_count = (int)(*d_triplet_count);
        if constexpr(Pipelined)
        {
            // Every thread observes the same stream-ordered scalar. Returning
            // here is therefore uniform across the block and cannot strand a
            // later collective.
            if(*converged != 0)
                return;

            for(int i = global_thread_id; i < next_y_size;
                i += gridDim.x * blockDim.x)
                next_y[i] = Float{0};
            if(global_thread_id == 0)
                *next_dot = Float{0};
        }

        constexpr int warp_size       = 32;
        constexpr int block_dim       = RbkSymSpmvDotBlockDim;
        constexpr int warps_per_block = block_dim / warp_size;
        constexpr int N               = 3;
        using T                       = Float;

        // Block-uniform early exit when this block's first warp is already past
        // the live triplet count.
        if(static_cast<int>(blockIdx.x) * block_dim >= triplet_count)
            return;

        using BlockReduceFloat = cub::BlockReduce<Float, block_dim>;
        __shared__ typename BlockReduceFloat::TempStorage block_reduce_storage;

        const int warp_id = thread_id_in_block / warp_size;
        const int lane_id = thread_id_in_block & (warp_size - 1);
        const int warp_global = static_cast<int>(blockIdx.x) * warps_per_block + warp_id;
        const int total_warps = static_cast<int>(gridDim.x) * warps_per_block;
        const int warp_stride = total_warps * warp_size;

        const int*       rows = A.row_indices().data();
        const int*       cols = A.col_indices().data();
        const Matrix3x3* vals = A.values().data();

        Float dot_acc = Float{0};
        for(int base = warp_global * warp_size; base < triplet_count; base += warp_stride)
        {
            const int gid      = base + lane_id;
            int       i        = -1;
            Vector3   vec      = Vector3::Zero();
            int       is_head  = 0;
            int       is_valid = 0;

            if(gid < triplet_count)
            {
                const int prev_i = gid > 0 ? rows[gid - 1] : -1;
                i                = rows[gid];
                const int j      = cols[gid];

                const Matrix3x3           M   = vals[gid];
                const Eigen::Vector<T, N> x_j = x.segment<N>(j * N).as_eigen();
                const Eigen::Vector<T, N> x_i = x.segment<N>(i * N).as_eigen();
                vec                           = M * x_j;
                is_valid                      = 1;

                if(i != j)
                {
                    Vector3 vec_;
                    if constexpr(UnitScale)
                        vec_ = M.transpose() * x_i;
                    else
                        vec_ = a * (M.transpose() * x_i);
                    y.segment<N>(j * N).atomic_add(vec_);
                }

                if constexpr(UnitScale)
                    dot_acc += (i == j ? T{1} : T{2}) * x_i.dot(vec);
                else
                    dot_acc += (i == j ? a : T{2} * a) * x_i.dot(vec);

                is_head = (lane_id == 0) ? 1 : b2i(prev_i != i);
            }

            const cuda_tool::WarpHeadSegments segments =
                cuda_tool::warp_head_segments(is_head, lane_id);
            spmv_segmented_sum(vec, segments, lane_id);

            if(is_head && is_valid)
            {
                auto seg_y = y.segment<N>(i * N);
                if constexpr(UnitScale)
                    seg_y.atomic_add(vec);
                else
                    seg_y.atomic_add((a * vec).eval());
            }
        }

        const Float block_dot = BlockReduceFloat(block_reduce_storage).Sum(dot_acc);
        if(thread_id_in_block == 0 && block_dot != Float{0})
            atomicAdd(d_dot.data(), block_dot);
    }
}  // namespace

void Spmv::sym_spmv(Float                                a,
                    cuda_tool::CBCOOMatrixView<Float, 3> A,
                    cuda_tool::CDenseVectorView<Float>   x,
                    Float                                b,
                    cuda_tool::DenseVectorView<Float>    y)
{
    if(b != 0)
    {
        int n = y.size();
        if(n > 0)
        {
            Spmv_scale_y_kernel<<<cuda_tool::best_grid_dim(n, Spmv_scale_y_kernel), cuda_tool::best_block_dim(Spmv_scale_y_kernel), 0, nullptr>>>(
                b, y, n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    else
    {
        cuda_tool::BufferLaunch().fill<Float>(y.buffer_view(), 0);
    }

    int triplet_count = A.triplet_count();
    if(triplet_count > 0)
    {
        Spmv_sym_spmv_kernel<<<cuda_tool::best_grid_dim(triplet_count, Spmv_sym_spmv_kernel), cuda_tool::best_block_dim(Spmv_sym_spmv_kernel), 0, nullptr>>>(
            a, A, x, y, triplet_count);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void Spmv::rbk_spmv(Float                                a,
                    cuda_tool::CBCOOMatrixView<Float, 3> A,
                    cuda_tool::CDenseVectorView<Float>   x,
                    Float                                b,
                    cuda_tool::DenseVectorView<Float>    y)
{
    if(b != 0)
    {
        int n = y.size();
        if(n > 0)
        {
            Spmv_scale_y_kernel<<<cuda_tool::best_grid_dim(n, Spmv_scale_y_kernel), cuda_tool::best_block_dim(Spmv_scale_y_kernel), 0, nullptr>>>(
                b, y, n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    else
    {
        cuda_tool::BufferLaunch().fill<Float>(y.buffer_view(), 0);
    }

    constexpr int block_dim   = 128;
    int           block_count = (A.triplet_count() + block_dim - 1) / block_dim;

    if(block_count > 0)
    {
        Spmv_rbk_spmv_kernel<<<block_count, block_dim, 0, nullptr>>>(a, A, x, y);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void Spmv::rbk_sym_spmv(Float                                a,
                        cuda_tool::CBCOOMatrixView<Float, 3> A,
                        cuda_tool::CDenseVectorView<Float>   x,
                        Float                                b,
                        cuda_tool::DenseVectorView<Float>    y)

{
    if(b != 0)
    {
        int n = y.size();
        if(n > 0)
        {
            Spmv_scale_y_kernel<<<cuda_tool::best_grid_dim(n, Spmv_scale_y_kernel), cuda_tool::best_block_dim(Spmv_scale_y_kernel), 0, nullptr>>>(
                b, y, n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    else
    {
        cuda_tool::BufferLaunch().fill<Float>(y.buffer_view(), 0);
    }

    constexpr int block_dim   = 256;
    int           block_count = (A.triplet_count() + block_dim - 1) / block_dim;
    int           triplet_count = A.triplet_count();

    if(triplet_count > 0)
    {
        Spmv_rbk_sym_spmv_kernel<<<block_count, block_dim, 0, nullptr>>>(a, A, x, y, triplet_count);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void Spmv::rbk_sym_spmv_dot(Float                                a,
                            cuda_tool::CBCOOMatrixView<Float, 3> A,
                            cuda_tool::CDenseVectorView<Float>   x,
                            Float                                b,
                            cuda_tool::DenseVectorView<Float>    y,
                            cuda_tool::VarView<Float>            d_dot,
                            cuda_tool::CDense<IndexT> d_triplet_count,
                            SizeT                     triplet_capacity,
                            cudaStream_t              stream)
{
    if(b != 0)
    {
        int n = y.size();
        if(n > 0)
        {
            Spmv_scale_y_kernel<<<cuda_tool::best_grid_dim(n, Spmv_scale_y_kernel), cuda_tool::best_block_dim(Spmv_scale_y_kernel), 0, stream>>>(
                b, y, n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    else
    {
        cuda_tool::BufferLaunch(stream).fill<Float>(y.buffer_view(), 0);
    }

    CUDA_TOOL_CHECK(cudaMemsetAsync(d_dot.data(), 0, sizeof(Float), stream));

    constexpr int block_dim = RbkSymSpmvDotBlockDim;
    const int cap_blocks = (int)((triplet_capacity + block_dim - 1) / block_dim);
    const int max_blocks  = cached_spmv_sm_count() * 4;
    const int block_count = std::min(cap_blocks, max_blocks);

    if(block_count > 0)
    {
        // a == 1 (every fused PCG call) takes the kernel without the scale
        // multiplications; it computes bitwise the same y and dot.
        auto kernel = a == Float{1} ? Spmv_rbk_sym_spmv_dot_kernel<false, true> :
                                      Spmv_rbk_sym_spmv_dot_kernel<false, false>;
        kernel<<<block_count, block_dim, 0, stream>>>(
            a, A, x, y, d_dot.viewer(), d_triplet_count, nullptr, 0, nullptr, nullptr);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void Spmv::rbk_sym_spmv_dot_pipelined(Float                                a,
                                      cuda_tool::CBCOOMatrixView<Float, 3> A,
                                      cuda_tool::CDenseVectorView<Float>   x,
                                      cuda_tool::DenseVectorView<Float>    y,
                                      cuda_tool::VarView<Float>         d_dot,
                                      cuda_tool::DenseVectorView<Float> next_y,
                                      cuda_tool::VarView<Float>   next_dot,
                                      cuda_tool::CVarView<IndexT> converged,
                                      cuda_tool::CDense<IndexT> d_triplet_count,
                                      SizeT        triplet_capacity,
                                      cudaStream_t stream)
{
    constexpr int block_dim = RbkSymSpmvDotBlockDim;
    const int cap_blocks = (int)((triplet_capacity + block_dim - 1) / block_dim);
    const int max_blocks  = cached_spmv_sm_count() * 4;
    int       block_count = std::min(cap_blocks, max_blocks);

    // Keep the clear contract valid for an empty-capacity matrix as well.
    if(block_count == 0)
        block_count = 1;

    if(block_count > 0)
    {
        // a == 1 (every fused PCG call): no scale multiplications, same bits
        auto kernel = a == Float{1} ? Spmv_rbk_sym_spmv_dot_kernel<true, true> :
                                      Spmv_rbk_sym_spmv_dot_kernel<true, false>;
        kernel<<<block_count, block_dim, 0, stream>>>(a,
                                                      A,
                                                      x,
                                                      y,
                                                      d_dot.viewer(),
                                                      d_triplet_count,
                                                      next_y.data(),
                                                      (int)next_y.size(),
                                                      next_dot.data(),
                                                      converged.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void Spmv::cpu_sym_spmv(Float                                a,
                        cuda_tool::CBCOOMatrixView<Float, 3> A_view,
                        cuda_tool::CDenseVectorView<Float>   x,
                        Float                                b,
                        cuda_tool::DenseVectorView<Float>    y)
{
    using BlockMatrix      = Matrix3x3;
    constexpr int BlockDim = 3;

    // Get matrix dimensions
    int total_block_rows  = A_view.total_rows();
    int total_block_cols  = A_view.total_cols();
    int total_scalar_rows = total_block_rows * BlockDim;
    int total_scalar_cols = total_block_cols * BlockDim;

    // Copy triplet data from device to host
    std::vector<int>         row_indices_host(A_view.triplet_count());
    std::vector<int>         col_indices_host(A_view.triplet_count());
    std::vector<BlockMatrix> values_host(A_view.triplet_count());

    A_view.row_indices().copy_to(row_indices_host.data());
    A_view.col_indices().copy_to(col_indices_host.data());
    A_view.values().copy_to(values_host.data());

    // Build Eigen SparseMatrix from symmetric block-sparse representation
    std::vector<Eigen::Triplet<Float>> triplets;
    triplets.reserve(A_view.triplet_count() * BlockDim * BlockDim * 2);  // Reserve for symmetric expansion

    for(size_t t = 0; t < A_view.triplet_count(); ++t)
    {
        int                block_i = row_indices_host[t];
        int                block_j = col_indices_host[t];
        const BlockMatrix& block   = values_host[t];

        // Convert block indices to scalar indices
        int scalar_i_base = block_i * BlockDim;
        int scalar_j_base = block_j * BlockDim;

        // Add all entries from the block (upper triangular part)
        for(int bi = 0; bi < BlockDim; ++bi)
        {
            for(int bj = 0; bj < BlockDim; ++bj)
            {
                Float value    = block(bi, bj);
                int   scalar_i = scalar_i_base + bi;
                int   scalar_j = scalar_j_base + bj;

                triplets.emplace_back(scalar_i, scalar_j, value);
            }
        }

        // Since matrix is symmetric at block level, also add transpose block (lower triangular part)
        if(block_i != block_j)
        {
            BlockMatrix block_transpose = block.transpose();
            for(int bi = 0; bi < BlockDim; ++bi)
            {
                for(int bj = 0; bj < BlockDim; ++bj)
                {
                    Float value  = block_transpose(bi, bj);
                    int scalar_i = scalar_j_base + bi;  // Swapped base indices
                    int scalar_j = scalar_i_base + bj;

                    triplets.emplace_back(scalar_i, scalar_j, value);
                }
            }
        }
    }

    // Build Eigen SparseMatrix
    Eigen::SparseMatrix<Float> A_sparse(total_scalar_rows, total_scalar_cols);
    A_sparse.setFromTriplets(triplets.begin(), triplets.end());
    A_sparse.makeCompressed();

    // Copy vectors from device to host
    Eigen::VectorX<Float> x_host(x.size());
    Eigen::VectorX<Float> y_host(y.size());

    x.buffer_view().copy_to(x_host.data());
    y.buffer_view().copy_to(y_host.data());

    // Compute y = a * A * x + b * y using Eigen sparse matrix-vector multiplication
    y_host = a * A_sparse * x_host + b * y_host;

    // Copy result back to device
    y.buffer_view().copy_from(y_host.data());
}
}  // namespace uipc::backend::cuda
