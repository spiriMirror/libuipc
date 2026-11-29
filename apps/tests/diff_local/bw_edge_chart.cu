#include <catch2/catch_test_macros.hpp>
#include <cuda_tool/cuda_tool.h>
#include <finite_element/constitutions/shell_parameter_derivatives.h>
#include <uipc/common/vector.h>

using namespace uipc;
using namespace uipc::backend::cuda;
namespace ct = uipc::backend::cuda_tool;
namespace BW = sym::strainlimiting_baraff_witkin_shell_2d;

namespace
{
struct EdgeInput
{
    Vector9 rest, x;
    Float   scale;
};
struct EdgeOutput
{
    Matrix2x2           map;
    Matrix<Float, 4, 9> map_jacobian, inverse_jacobian;
    Matrix<Float, 6, 9> deformation_rest_jacobian;
    Vector9             gradient;
    Matrix9x9           hessian, rest_jacobian;
    Float               energy;
};

__global__ void bw_edge_chart_kernel(ct::CBufferView<EdgeInput> inputs,
                                     ct::BufferView<EdgeOutput> outputs)
{
    const auto i = blockIdx.x * blockDim.x + threadIdx.x;
    if(i >= inputs.size())
        return;
    const auto p = inputs(i);
    EdgeOutput result;
    result.map =
        BW::Dm2x2(p.rest.segment<3>(0), p.rest.segment<3>(3), p.rest.segment<3>(6));
    result.map_jacobian = BW::Dm2x2_Jacobian_4x9(
        p.rest.segment<3>(0), p.rest.segment<3>(3), p.rest.segment<3>(6));
    result.inverse_jacobian = BW::Dm_inv_Jacobian_4x9(
        p.rest.segment<3>(0), p.rest.segment<3>(3), p.rest.segment<3>(6));
    const auto                 D       = shell_diff::edges(p.x);
    const Matrix2x2            inverse = ct::eigen::inverse(result.map);
    const shell_diff::Matrix32 F       = D * inverse;
    const Vector4              parameters{30, 8, 21, 5};
    result.energy = BW::E(F, Vector2{1, 0}, Vector2{0, 1}, 30, 21, 8, 5);
    result.gradient =
        shell_diff::gradient_density<shell_diff::Model::StrainLimitingBaraffWitkin>(
            p.x, p.rest, parameters);
    const auto J = BW::dFdX(inverse);
    result.hessian =
        J.transpose() * shell_diff::bw_exact_stress_hessian(F, parameters) * J;
    result.rest_jacobian =
        shell_diff::rest_jacobian<shell_diff::Model::StrainLimitingBaraffWitkin>(
            p.x, p.rest, parameters, .003, .02);
    result.deformation_rest_jacobian =
        BW::dFdX_bar(D, p.rest.segment<3>(0), p.rest.segment<3>(3), p.rest.segment<3>(6));
    outputs(i) = result;
}

// Independent geometric construction: project the second edge onto an
// orthonormal frame built from the first edge and its perpendicular remainder.
Matrix2x2 reference_map(const Vector9& rest)
{
    const auto    E             = shell_diff::edges(rest);
    const Vector3 first         = E.col(0).normalized();
    const Float   projection    = first.dot(E.col(1));
    const Vector3 perpendicular = E.col(1) - projection * first;
    Matrix2x2     result;
    result << E.col(0).norm(), projection, 0, perpendicular.norm();
    return result;
}

Float reference_energy(const Vector9& x, const Vector9& rest)
{
    const shell_diff::Matrix32 F = shell_diff::edges(x) * reference_map(rest).inverse();
    const Float a = F.col(0).norm() - 1, b = F.col(1).norm() - 1;
    const Float shear = F.col(0).dot(F.col(1));
    return 30 * (a * a + 5 * std::pow(std::max(Float{0}, a), 3))
           + 21 * (b * b + 5 * std::pow(std::max(Float{0}, b), 3)) + 8 * shear * shear;
}

Vector9 reference_gradient(const Vector9& x, const Vector9& rest)
{
    const Matrix2x2            inverse = reference_map(rest).inverse();
    const shell_diff::Matrix32 F       = shell_diff::edges(x) * inverse;
    shell_diff::Matrix32       P;
    BW::dEdF(P, F, Vector2{1, 0}, Vector2{0, 1}, 30, 21, 8, 5);
    return BW::dFdX(inverse).transpose() * BW::flatten(P);
}

Vector4 flatten_map(const Matrix2x2& value)
{
    return Vector4{value(0, 0), value(1, 0), value(0, 1), value(1, 1)};
}
}  // namespace

TEST_CASE("bw_edge_chart_gpu_state_and_shape_derivatives", "[diff][fd][shell][gpu]")
{
    vector<EdgeInput> inputs;
    for(Float scale : {Float{.001}, Float{1}, Float{10}})
        for(int pose = 0; pose < 4; ++pose)
            for(Float stretch : {Float{.8}, Float{1.2}})
            {
                EdgeInput p;
                p.scale = scale;
                p.rest << 0, 0, 0, 1.1, .2, 0, .1, -.9, 0;
                if(pose == 1)
                    p.rest(8) = 1e-7;
                if(pose == 2)
                    p.rest(7) = .9;
                Matrix3x3 Q = Matrix3x3::Identity();
                if(pose == 3)
                    Q = Eigen::AngleAxis<Float>(.8, Vector3{1, 2, 3}.normalized())
                            .toRotationMatrix();
                Matrix3x3 A;
                A << stretch, .08, .02, -.03, stretch + .03, .06, .01, .04, 1;
                for(int v = 0; v < 3; ++v)
                {
                    const Vector3 r          = scale * p.rest.segment<3>(3 * v);
                    p.x.segment<3>(3 * v)    = Q * A * r + Vector3{.4, -.2, .3};
                    p.rest.segment<3>(3 * v) = Q * r + Vector3{.4, -.2, .3};
                }
                inputs.push_back(p);
            }
    ct::DeviceBuffer<EdgeInput> device;
    device.copy_from(inputs);
    ct::DeviceBuffer<EdgeOutput> output(inputs.size());
    bw_edge_chart_kernel<<<1, 64>>>(device.cview(), output.view());
    vector<EdgeOutput> results;
    output.copy_to(results);
    for(SizeT i = 0; i < inputs.size(); ++i)
    {
        const auto p = inputs[i];
        const auto r = results[i];
        INFO("case=" << i << " scale=" << p.scale);
        CHECK(r.map(1, 0) == 0);
        CHECK(r.map(0, 0) > 0);
        CHECK(r.map(1, 1) > 0);
        CHECK((r.map - reference_map(p.rest)).norm() < 1e-12 * p.scale);
        CHECK(std::abs(r.energy - reference_energy(p.x, p.rest)) < 1e-10);
        CHECK((r.hessian - r.hessian.transpose()).norm() < 1e-12 * r.hessian.norm());
        for(Float h : {Float{1e-5} * p.scale, Float{3e-6} * p.scale})
        {
            Vector9             gradient;
            Matrix9x9           hessian, shape;
            Matrix<Float, 4, 9> map_jacobian, inverse_jacobian;
            Matrix<Float, 6, 9> deformation_jacobian;
            for(int k = 0; k < 9; ++k)
            {
                Vector9 xm2 = p.x, xm1 = p.x, xp1 = p.x, xp2 = p.x;
                xm2(k) -= 2 * h;
                xm1(k) -= h;
                xp1(k) += h;
                xp2(k) += 2 * h;
                gradient(k) =
                    (reference_energy(xm2, p.rest) - 8 * reference_energy(xm1, p.rest)
                     + 8 * reference_energy(xp1, p.rest) - reference_energy(xp2, p.rest))
                    / (12 * h);
                hessian.col(k) = (reference_gradient(xm2, p.rest)
                                  - 8 * reference_gradient(xm1, p.rest)
                                  + 8 * reference_gradient(xp1, p.rest)
                                  - reference_gradient(xp2, p.rest))
                                 / (12 * h);
                Vector4   dm = Vector4::Zero(), di = Vector4::Zero();
                Vector6   df        = Vector6::Zero();
                Vector9   dg        = Vector9::Zero();
                const int shifts[]  = {-2, -1, 1, 2};
                const int weights[] = {1, -8, 8, -1};
                for(int s = 0; s < 4; ++s)
                {
                    Vector9 rest = p.rest;
                    rest(k) += shifts[s] * h;
                    const Matrix2x2 map     = reference_map(rest);
                    const Matrix2x2 inverse = map.inverse();
                    const auto      E       = shell_diff::edges(rest);
                    dm += weights[s] * flatten_map(map);
                    di += weights[s] * flatten_map(inverse);
                    df += weights[s]
                          * BW::flatten(shell_diff::Matrix32{shell_diff::edges(p.x) * inverse});
                    dg += weights[s] * Float{.5} * E.col(0).cross(E.col(1)).norm()
                          * .02 * .02 * reference_gradient(p.x, rest);
                }
                map_jacobian.col(k)         = dm / (12 * h);
                inverse_jacobian.col(k)     = di / (12 * h);
                deformation_jacobian.col(k) = df / (12 * h);
                shape.col(k)                = dg / (12 * h);
            }
            CHECK((gradient - r.gradient).norm()
                  < 2e-6 * std::max(Float{1}, r.gradient.norm()));
            CHECK((hessian - r.hessian).norm()
                  < 2e-6 * std::max(Float{1}, r.hessian.norm()));
            CHECK((shape - r.rest_jacobian).norm()
                  < 2e-8 + 2e-6 * r.rest_jacobian.norm());
            CHECK((map_jacobian - r.map_jacobian).norm() < 2e-7);
            CHECK((inverse_jacobian - r.inverse_jacobian).norm()
                  < 2e-7 * r.inverse_jacobian.norm());
            CHECK((deformation_jacobian - r.deformation_rest_jacobian).norm()
                  < 2e-7 * r.deformation_rest_jacobian.norm());
        }
    }
}
