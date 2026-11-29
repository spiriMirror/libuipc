#include <catch2/catch_test_macros.hpp>
#include <finite_element/constitutions/tet_parameter_derivatives.h>
#include <vector>
using namespace uipc;
using namespace uipc::backend::cuda;
namespace ct = uipc::backend::cuda_tool;
namespace
{
struct TetProbe
{
    Vector12 current, rest;
    Float    scale;
};
__global__ void check_tet_derivatives(ct::CBufferView<TetProbe> probes,
                                      ct::BufferView<Float>     errors)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= probes.size())
        return;
    const auto  p  = probes(i);
    const Float mu = 15, lambda = 30;
    const Float shifts[] = {-2, -1, 1, 2}, weights[] = {1, -8, 8, -1};
    Float       max_error = 0;
    const auto  material  = tet_diff::material_jacobian(p.current, p.rest);
    for(int kind = 0; kind < 2; ++kind)
    {
        const Float h  = 1e-4;
        Vector12    fd = Vector12::Zero();
        for(int j = 0; j < 4; ++j)
            fd += weights[j]
                  * tet_diff::gradient(p.current,
                                       p.rest,
                                       mu + (kind == 1 ? shifts[j] * h : 0),
                                       lambda + (kind == 0 ? shifts[j] * h : 0));
        fd /= 12 * h;
        max_error =
            std::max(max_error,
                     (fd - material.col(kind)).norm()
                         / std::max(Float{1e-12}, fd.norm() + material.col(kind).norm()));
    }
    for(int col = 0; col < 12; ++col)
    {
        const auto analytic =
            tet_diff::rest_derivative(p.current, p.rest, mu, lambda, col);
        const Float h         = 1e-6 * p.scale;
        Vector12    fd        = Vector12::Zero();
        Float       volume_fd = 0;
        for(int j = 0; j < 4; ++j)
        {
            auto rest = p.rest;
            rest(col) += shifts[j] * h;
            fd += weights[j] * tet_diff::gradient(p.current, rest, mu, lambda);
            volume_fd += weights[j] * std::abs(tet_diff::edges(rest).determinant()) / 6;
        }
        fd /= 12 * h;
        volume_fd /= 12 * h;
        max_error =
            std::max(max_error,
                     (fd - analytic.gradient).norm()
                         / std::max(Float{1e-12}, fd.norm() + analytic.gradient.norm()));
        max_error =
            std::max(max_error,
                     std::abs(volume_fd - analytic.volume)
                         / std::max(Float{1e-12}, Float{1} + std::abs(analytic.volume)));
    }
    const Matrix3x3 F =
        tet_diff::edges(p.current) * ct::eigen::inverse(tet_diff::edges(p.rest));
    const auto  H = tet_diff::exact_hessian(F, mu, lambda);
    Matrix9x9   fdH;
    const Float h = 1e-6;
    for(int col = 0; col < 9; ++col)
    {
        Matrix3x3 dP = Matrix3x3::Zero();
        for(int j = 0; j < 4; ++j)
        {
            auto f = F;
            f(col % 3, col / 3) += shifts[j] * h;
            Matrix3x3 P;
            snk1::dEdF(P, mu, lambda, f);
            dP += weights[j] * P;
        }
        dP /= 12 * h;
        for(int row = 0; row < 9; ++row)
            fdH(row, col) = dP(row % 3, row / 3);
    }
    max_error =
        std::max(max_error,
                 (fdH - H).norm() / std::max(Float{1e-12}, fdH.norm() + H.norm()));
    errors(i) = max_error;
}
}  // namespace
TEST_CASE("native_snk1_material_rest_and_state_derivatives", "[diff][fd][material][gpu]")
{
    std::vector<TetProbe> probes;
    for(Float scale : {0.1, 1.0, 10.0})
        for(Float stretch : {-0.3, 0.0, 0.7, 1.3})
        {
            TetProbe p;
            p.rest << .2, .1, -.1, 1.2, .2, .1, .1, 1.1, .2, .3, .2, 1.2;
            p.rest *= scale;
            p.scale = scale;
            Matrix3x3 F;
            F << stretch, .12, .03, .04, .8, .07, .02, .05, 1.1;
            for(int v = 0; v < 4; ++v)
                p.current.segment<3>(3 * v) =
                    F * p.rest.segment<3>(3 * v) + scale * Vector3{.1, -.2, .3};
            probes.push_back(p);
        }
    ct::DeviceBuffer<TetProbe> input;
    input.copy_from(probes);
    ct::DeviceBuffer<Float> result(probes.size());
    auto                    kernel = check_tet_derivatives;
    kernel<<<ct::best_grid_dim(probes.size(), kernel), ct::best_block_dim(kernel)>>>(
        input.cview(), result.view());
    std::vector<Float> errors;
    result.copy_to(errors);
    for(SizeT i = 0; i < errors.size(); ++i)
    {
        INFO("case=" << i << ", relative error=" << errors[i]);
        REQUIRE(std::isfinite(errors[i]));
        CHECK(errors[i] < 2e-7);
    }
}
