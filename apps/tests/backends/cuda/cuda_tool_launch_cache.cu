#include <app/app.h>
#include <cuda_tool/buffer.h>
#include <cuda_tool/launch.h>

namespace cuda_tool = uipc::backend::cuda_tool;

namespace
{
template <int MaxThreads>
__global__ void __launch_bounds__(MaxThreads) record_block_size(int* result)
{
    if(threadIdx.x == 0)
        *result = static_cast<int>(blockDim.x);
}
}  // namespace

TEST_CASE("CUDA occupancy cache separates devices, kernels and dynamic shared memory",
          "[cuda][cuda_tool][launch_cache]")
{
    // Exercise the device key on single-GPU runners as well.
    using Key = cuda_tool::details::BlockSizeKey;
    static_assert(Key{nullptr, 0, 0} != Key{nullptr, 0, 1});
    static_assert(Key{nullptr, 0, 0} != Key{nullptr, 1, 0});

    cuda_tool::DeviceVar<int> result;
    auto                      check = [&](auto kernel, size_t bytes)
    {
        int min_grid = 0;
        int expected = 0;
        CUDA_TOOL_CHECK(cudaOccupancyMaxPotentialBlockSize(&min_grid, &expected, kernel, bytes));
        REQUIRE(expected > 0);
        const int block = cuda_tool::best_block_dim(kernel, bytes);
        REQUIRE(block == expected);
        CHECK(cuda_tool::best_grid_dim(expected + 1, kernel, bytes) == 2);
        kernel<<<1, block, bytes>>>(result.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
        CHECK(static_cast<int>(result) == expected);
    };

    // Occupancy can favor smaller blocks without the shared memory constraint.
    check(record_block_size<320>, 0);
    check(record_block_size<320>, 32 * 1024);
    check(record_block_size<128>, 0);
    check(record_block_size<320>, 0);
}
