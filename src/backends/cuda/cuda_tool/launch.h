/*
 * NVIDIA contributions: ELF hidden visibility on kernel launch helpers to
 * prevent cross-module interposition, and the one-warp
 * spread_block_dim/spread_grid_dim launch shapes.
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

#pragma once
#include <cuda_tool/stream.h>
#include <cuda_tool/view.h>
#include <unordered_map>

namespace uipc::backend::cuda_tool
{
namespace details
{
    struct BlockSizeKey
    {
        const void* kernel;
        size_t      shared_mem_size;
        int         device;
        bool        operator==(const BlockSizeKey&) const noexcept = default;
    };

    struct BlockSizeKeyHash
    {
        size_t operator()(const BlockSizeKey& key) const noexcept
        {
            return std::hash<const void*>{}(key.kernel)
                   ^ (std::hash<size_t>{}(key.shared_mem_size) << 1)
                   ^ (std::hash<int>{}(key.device) << 2);
        }
    };
}  // namespace details

// The same host thread can switch devices between launches. Occupancy also
// depends on the actual kernel symbol and dynamic shared memory per block.
template <typename Kernel>
#if defined(__ELF__)
[[gnu::visibility("hidden")]]
#endif
int best_block_dim(Kernel kernel, size_t shared_mem_size = 0)
{
    static thread_local std::unordered_map<details::BlockSizeKey, int, details::BlockSizeKeyHash> cached_block_sizes;
    int device = 0;
    CUDA_TOOL_CHECK(cudaGetDevice(&device));
    const details::BlockSizeKey key{reinterpret_cast<const void*>(kernel), shared_mem_size, device};
    auto it = cached_block_sizes.find(key);
    if(it == cached_block_sizes.end())
    {
        int min_grid_size = -1;
        int block_size    = -1;
        CUDA_TOOL_CHECK(cudaOccupancyMaxPotentialBlockSize(
            &min_grid_size, &block_size, kernel, shared_mem_size));
        if(block_size <= 0)
            throw std::runtime_error{"CUDA occupancy returned no valid block size"};
        it = cached_block_sizes.emplace(key, block_size).first;
    }
    return it->second;
}

// grid dim for launching `kernel` over n items with best_block_dim(kernel)
template <typename Kernel>
#if defined(__ELF__)
[[gnu::visibility("hidden")]]
#endif
int best_grid_dim(int n, Kernel kernel, size_t shared_mem_size = 0)
{
    int bd = best_block_dim(kernel, shared_mem_size);
    return (n + bd - 1) / bd;
}

// One-warp blocks for kernels whose threads each run a long, independent FP64
// computation over a list of a few thousand items or fewer (the CCD and
// active-set filters). GB20x issues FP64 at 1/64 of the FP32 rate per SM, so
// the occupancy-maximizing block of several hundred threads leaves such a
// list on one to a few SMs; one-warp blocks spread it over the SMs. Only the
// launch shape changes: every thread computes exactly what it did before.
constexpr int spread_block_dim = 32;

inline int spread_grid_dim(int n)
{
    return (n + spread_block_dim - 1) / spread_block_dim;
}
}  // namespace uipc::backend::cuda_tool
