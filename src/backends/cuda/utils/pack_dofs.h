#pragma once
#include <cuda_tool/cuda_tool.h>
#include <type_define.h>

namespace uipc::backend::cuda
{
namespace detail
{
    template <int N>
    __global__ void pack_dofs_kernel(cuda_tool::CBufferView<Vector<Float, N>> state,
                                     cuda_tool::DenseVectorView<Float> dofs)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= state.size())
            return;
        dofs.template segment<N>(i * N) = state(i);
    }
}  // namespace detail

template <int N>
void pack_dofs(cuda_tool::CBufferView<Vector<Float, N>> state,
               cuda_tool::DenseVectorView<Float>        dofs)
{
    UIPC_ASSERT(dofs.size() == state.size() * N, "State and DoF dimensions differ");
    if(state.size())
    {
        auto kernel = detail::pack_dofs_kernel<N>;
        kernel<<<cuda_tool::best_grid_dim(state.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            state, dofs);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}
}  // namespace uipc::backend::cuda
