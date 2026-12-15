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

// Query each operation's scratch requirement before dispatch and reuse the
// stream's cached workspace whenever it fits.
// DeviceRadixSort::SortPairs sorts by the requested bit range.

#include <app/app.h>
#include <cuda_tool/cub.h>
#include <cuda_tool/cuda_tool.h>

#include <algorithm>
#include <cstdint>
#include <numeric>
#include <vector>

namespace cuda_tool = uipc::backend::cuda_tool;

TEST_CASE("CUB grows the stream workspace before dispatch", "[cuda][cuda_tool][cub][cub_workspace]")
{
    // Reproduce a small operation followed by a larger one on the same stream.
    // A real OneSweep sort may already issue a memset on the undersized path.
    using namespace cuda_tool::details;
    cuda_tool::SideStream owner;
    const auto            stream    = owner.fork();
    auto&                 workspace = cub_workspace(stream);
    // A new stream may reuse a previously destroyed stream's handle.
    workspace.release(stream);
    int executions = 0;
    int undersized = 0;
    for(size_t required : {size_t{16}, size_t{4096}, size_t{0}})
    {
        run_with_temp_storage(
            [&](void* storage, size_t& bytes, cudaStream_t) -> cudaError_t
            {
                if(!storage)
                {
                    bytes = required;
                    return cudaSuccess;
                }
                if(bytes < required)
                {
                    ++undersized;
                    return cudaErrorInvalidValue;
                }
                ++executions;
                return cudaSuccess;
            },
            stream);
    }
    CHECK(undersized == 0);
    CHECK(executions == 3);
    workspace.release(stream);
    owner.join();
}

TEST_CASE("cuda_tool CUB wrappers grow the stream's cached workspace", "[cuda][cuda_tool][cub]")
{
    cudaStream_t s = nullptr;
    CUDA_TOOL_CHECK(cudaStreamCreateWithFlags(&s, cudaStreamNonBlocking));
    const auto& workspace = cuda_tool::details::cub_workspace(s);

    size_t last_capacity = 0;
    for(int n : {16, 1 << 12, 1 << 22, 64})
    {
        std::vector<std::int64_t> h(n);
        std::iota(h.begin(), h.end(), std::int64_t{1});
        cuda_tool::DeviceBuffer<std::int64_t> in;
        in.resize_discard(n, s);
        CUDA_TOOL_CHECK(cudaMemcpyAsync(
            in.data(), h.data(), n * sizeof(std::int64_t), cudaMemcpyHostToDevice, s));

        cuda_tool::DeviceVar<std::int64_t>    sum;
        cuda_tool::DeviceBuffer<std::int64_t> scan;
        scan.resize_discard(n, s);
        cuda_tool::DeviceReduce(s).Sum(in.data(), sum.data(), n);
        cuda_tool::DeviceScan(s).InclusiveSum(in.data(), scan.data(), n);

        std::int64_t h_sum = 0, h_last = 0;
        CUDA_TOOL_CHECK(cudaMemcpyAsync(
            &h_sum, sum.data(), sizeof(h_sum), cudaMemcpyDeviceToHost, s));
        CUDA_TOOL_CHECK(cudaMemcpyAsync(
            &h_last, scan.data() + n - 1, sizeof(h_last), cudaMemcpyDeviceToHost, s));
        CUDA_TOOL_CHECK(cudaStreamSynchronize(s));
        const std::int64_t expect = std::int64_t(n) * (n + 1) / 2;
        REQUIRE(h_sum == expect);
        REQUIRE(h_last == expect);

        // the workspace only grows; the last, small calls fit and keep it
        REQUIRE(workspace.capacity() > 0);
        REQUIRE(workspace.capacity() >= last_capacity);
        if(n == 64)
            REQUIRE(workspace.capacity() == last_capacity);
        last_capacity = workspace.capacity();
    }

    CUDA_TOOL_CHECK(cudaStreamDestroy(s));
}

TEST_CASE("cuda_tool DeviceRadixSort::SortPairs sorts by the given bit range", "[cuda][cuda_tool][cub]")
{
    // keys: high byte descending, low byte ascending; sorting bits [0, 8)
    // orders by the low byte only and keeps the input order of equal ones
    const int                  n = 512;
    std::vector<std::uint32_t> keys(n);
    std::vector<int>           vals(n);
    for(int i = 0; i < n; ++i)
    {
        keys[i] = (std::uint32_t(255 - i % 256) << 8) | std::uint32_t(i % 7);
        vals[i] = i;
    }

    cuda_tool::DeviceBuffer<std::uint32_t> kin, kout;
    cuda_tool::DeviceBuffer<int>           vin, vout;
    kin.copy_from(keys.data(), keys.size());
    vin.copy_from(vals.data(), vals.size());
    kout.resize_discard(n);
    vout.resize_discard(n);
    cuda_tool::DeviceRadixSort().SortPairs(
        kin.data(), kout.data(), vin.data(), vout.data(), n, 0, 8);

    std::vector<std::uint32_t> hk;
    std::vector<int>           hv;
    kout.copy_to(hk);
    vout.copy_to(hv);

    std::vector<int> expect(n);
    std::iota(expect.begin(), expect.end(), 0);
    std::stable_sort(expect.begin(),
                     expect.end(),
                     [&](int a, int b)
                     { return (keys[a] & 0xffu) < (keys[b] & 0xffu); });
    for(int i = 0; i < n; ++i)
    {
        REQUIRE(hv[i] == expect[i]);
        REQUIRE(hk[i] == keys[expect[i]]);
    }
}
