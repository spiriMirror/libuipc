#include <catch2/catch_test_macros.hpp>
#include <cuda_tool/cuda_tool.h>
#include <finite_element/constitutions/neo_hookean_shell_2d_function.h>
#include <uipc/common/vector.h>

using namespace uipc;
using namespace uipc::backend::cuda;
namespace ct = uipc::backend::cuda_tool;
namespace nh = sym::neo_hookean_shell_2d;
namespace
{
struct Input
{
    Vector9   x;
    Matrix2x2 inverse_rest_gram;
};
struct Output
{
    Float     energy;
    Vector9   gradient;
    Matrix9x9 hessian;
};
__global__ void nh_translation_probe_kernel(ct::CBufferView<Input> inputs,
                                            ct::BufferView<Output> outputs)
{
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= inputs.size())
        return;
    const auto input = inputs(i);
    Output     result;
    nh::E(result.energy, Float{2e6}, Float{1e6}, input.x, input.inverse_rest_gram);
    nh::dEdX(result.gradient, Float{2e6}, Float{1e6}, input.x, input.inverse_rest_gram);
    nh::ddEddX(result.hessian, Float{2e6}, Float{1e6}, input.x, input.inverse_rest_gram);
    outputs(i) = result;
}
}  // namespace

TEST_CASE("neo_hookean_shell_translation_invariance", "[diff][shell][gpu]")
{
    vector<Input> inputs;
    for(Float scale : {Float{1}, Float{1e-3}})
    {
        Matrix<Float, 3, 2> E;
        E << 1, .2, 0, .9, 0, .1;
        E *= scale;
        const Matrix2x2 gram = E.transpose() * E;
        Matrix3x3       F;
        F << 1.06, .03, 0, -.02, .97, 0, .01, -.02, 1;
        const Matrix<Float, 3, 2> D = F * E;
        for(Vector3 shift : {Vector3::Zero().eval(), Vector3{1.5, .2, -.1}})
        {
            Input input;
            input.inverse_rest_gram = gram.inverse();
            input.x.head<3>()       = shift;
            input.x.segment<3>(3)   = shift + D.col(0);
            input.x.tail<3>()       = shift + D.col(1);
            inputs.push_back(input);
        }
    }
    ct::DeviceBuffer<Input>  d_inputs;
    ct::DeviceBuffer<Output> d_outputs;
    d_inputs.resize(inputs.size());
    d_outputs.resize(inputs.size());
    d_inputs.view().copy_from(inputs.data());
    nh_translation_probe_kernel<<<1, 32>>>(d_inputs.cview(), d_outputs.view());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());
    vector<Output> outputs(inputs.size());
    d_outputs.cview().copy_to(outputs.data());
    for(SizeT i = 0; i < outputs.size(); i += 2)
    {
        INFO("triangle edge scale = " << (i == 0 ? 1.0 : 1e-3));
        const auto& reference  = outputs[i];
        const auto& translated = outputs[i + 1];
        REQUIRE(std::isfinite(translated.energy));
        REQUIRE(translated.gradient.allFinite());
        REQUIRE(translated.hessian.allFinite());
        CHECK(std::abs(translated.energy - reference.energy)
              < 1e-8 * std::max(Float{1}, std::abs(reference.energy)));
        CHECK((translated.gradient - reference.gradient).norm()
              < 1e-8 * reference.gradient.norm());
        CHECK((translated.hessian - reference.hessian).norm()
              < 1e-8 * reference.hessian.norm());
    }
    for(SizeT i = 0; i < inputs.size(); ++i)
    {
        INFO("input index = " << i);
        const auto& input = inputs[i];
        const Float step  = i < 2 ? Float{2e-5} : Float{2e-8};
        Vector9     fd_gradient;
        Matrix9x9   fd_hessian;
        for(int axis = 0; axis < 9; ++axis)
        {
            Float   values[4];
            Vector9 gradients[4];
            int     j = 0;
            for(int sign : {-2, -1, 1, 2})
            {
                Vector9 x = input.x;
                x(axis) += sign * step;
                nh::E(values[j], Float{2e6}, Float{1e6}, x, input.inverse_rest_gram);
                nh::dEdX(gradients[j], Float{2e6}, Float{1e6}, x, input.inverse_rest_gram);
                ++j;
            }
            fd_gradient(axis) =
                (values[0] - 8 * values[1] + 8 * values[2] - values[3]) / (12 * step);
            fd_hessian.col(axis) =
                (gradients[0] - 8 * gradients[1] + 8 * gradients[2] - gradients[3])
                / (12 * step);
        }
        CHECK((outputs[i].gradient - fd_gradient).norm()
              < 2e-6 * outputs[i].gradient.norm());
        CHECK((outputs[i].hessian - fd_hessian).norm()
              < 2e-6 * outputs[i].hessian.norm());
    }
}
