#include <catch2/catch_test_macros.hpp>
#include <cuda_tool/cuda_tool.h>
#include <finite_element/constitutions/shell_parameter_derivatives.h>
#include <uipc/common/vector.h>

using namespace uipc;
using namespace uipc::backend::cuda;
namespace ct = uipc::backend::cuda_tool;
namespace
{
struct Input
{
    Vector9 x, rest;
    Vector4 parameters;
};
struct Output
{
    Vector9   gradient;
    Matrix9x9 hessian, rest_jacobian;
};
__global__ void linear_membrane_probe_kernel(ct::CBufferView<Input> inputs,
                                             ct::BufferView<Output> outputs)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= inputs.size())
        return;
    const auto     p = inputs(i);
    constexpr auto M = shell_diff::Model::LinearElastic;
    Output         result;
    result.gradient = shell_diff::gradient_density<M>(p.x, p.rest, p.parameters);
    result.hessian =
        shell_diff::linear_state_hessian(shell_diff::edges(p.rest),
                                         shell_diff::inverse_rest_basis<M>(p.rest),
                                         p.parameters(0),
                                         p.parameters(1));
    result.rest_jacobian =
        shell_diff::rest_jacobian<M>(p.x, p.rest, p.parameters, .003, .02);
    outputs(i) = result;
}

// Independent orthonormal-frame definition, not the covariant runtime formula.
Float reference_energy(const Vector9& x, const Vector9& rest, const Vector4& p)
{
    const auto          E = shell_diff::edges(rest);
    Matrix<Float, 3, 2> T;
    T.col(0)          = E.col(0).normalized();
    T.col(1)          = E.col(0).cross(E.col(1)).normalized().cross(T.col(0));
    const Matrix2x2 B = T.transpose() * E;
    const Matrix2x2 F = T.transpose() * shell_diff::edges(x) * B.inverse();
    const Matrix2x2 strain = Float{.5} * (F + F.transpose()) - Matrix2x2::Identity();
    return Float{.5} * p(0) * strain.trace() * strain.trace() + p(1) * strain.squaredNorm();
}
}  // namespace

TEST_CASE("linear_membrane_energy_state_and_rest_derivatives", "[diff][fd][shell][gpu]")
{
    vector<Input> inputs;
    for(Float scale : {Float{.1}, Float{1}, Float{2}})
        for(Float lambda : {Float{-400}, Float{1700}})
        {
            Input p;
            p.rest << .1, .2, .3, 1.3, .1, .2, .3, 1.1, .6;
            p.rest *= scale;
            Matrix3x3 A;
            A << 1.1, .12, .03, -.06, .9, .02, .04, .01, 1.;
            for(int v = 0; v < 3; ++v)
                p.x.segment<3>(3 * v) =
                    A * p.rest.segment<3>(3 * v) + Vector3{1., -.3, .5};
            p.parameters = Vector4{lambda, 800, 0, 0};
            inputs.push_back(p);
        }
    ct::DeviceBuffer<Input> device;
    device.copy_from(inputs);
    ct::DeviceBuffer<Output> output(inputs.size());
    linear_membrane_probe_kernel<<<1, 32>>>(device.cview(), output.view());
    vector<Output> results;
    output.copy_to(results);
    for(SizeT i = 0; i < inputs.size(); ++i)
    {
        const auto p      = inputs[i];
        const auto result = results[i];
        const auto E      = shell_diff::edges(p.rest);
        const auto W =
            shell_diff::inverse_rest_basis<shell_diff::Model::LinearElastic>(p.rest);
        CHECK(std::abs(reference_energy(p.x, p.rest, p.parameters)
                       - shell_diff::linear::energy(
                           E, W, shell_diff::edges(p.x), p.parameters(0), p.parameters(1)))
              < 1e-9);
        CHECK((result.hessian - result.hessian.transpose()).norm()
              < 1e-9 * result.hessian.norm());
        for(Float h : {Float{1e-6}, Float{3e-7}})
        {
            Vector9   gradient;
            Matrix9x9 hessian, rest_jacobian;
            auto      g = [&](const Vector9& x, const Vector9& y)
            {
                return shell_diff::gradient_density<shell_diff::Model::LinearElastic>(
                    x, y, p.parameters);
            };
            auto scaled_gradient = [&](const Vector9& y)
            {
                const auto  edges = shell_diff::edges(y);
                const Float volume_dt2 =
                    Float{.5} * edges.col(0).cross(edges.col(1)).norm() * .006 * .02 * .02;
                return Vector9{volume_dt2 * g(p.x, y)};
            };
            for(int k = 0; k < 9; ++k)
            {
                Vector9 a = p.x, b = p.x;
                a(k) += h;
                b(k) -= h;
                gradient(k) = (reference_energy(a, p.rest, p.parameters)
                               - reference_energy(b, p.rest, p.parameters))
                              / (2 * h);
                hessian.col(k) = (g(a, p.rest) - g(b, p.rest)) / (2 * h);
                a              = p.rest;
                b              = p.rest;
                a(k) += h;
                b(k) -= h;
                rest_jacobian.col(k) =
                    (scaled_gradient(a) - scaled_gradient(b)) / (2 * h);
            }
            CHECK((gradient - result.gradient).norm()
                  < 1e-6 * std::max(Float{1}, result.gradient.norm()));
            CHECK((hessian - result.hessian).norm()
                  < 1e-6 * std::max(Float{1}, result.hessian.norm()));
            CHECK((rest_jacobian - result.rest_jacobian).norm()
                  < 1e-8 + 1e-6 * result.rest_jacobian.norm());
        }
    }
}
