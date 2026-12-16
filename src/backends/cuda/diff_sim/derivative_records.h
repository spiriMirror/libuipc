#pragma once
#include <type_define.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
namespace diff_detail
{
    template <int M, int N>
    __global__ void initialize_derivative_records_kernel(cuda_tool::TripletMatrixView<Float, M, N> records)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= records.triplet_count())
            return;
        if constexpr(M == 1 && N == 1)
            records(i).write(0, 0, Float{0});
        else
            records(i).write(0, 0, Matrix<Float, M, N>::Zero());
    }
}  // namespace diff_detail

template <int M, int N>
void initialize_derivative_records(cuda_tool::DeviceTripletMatrix<Float, M, N>& records)
{
    if(records.triplet_count())
    {
        auto kernel = diff_detail::initialize_derivative_records_kernel<M, N>;
        kernel<<<cuda_tool::best_grid_dim(records.triplet_count(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            records.view());
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}
}  // namespace uipc::backend::cuda
