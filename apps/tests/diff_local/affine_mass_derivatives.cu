#include <catch2/catch_test_macros.hpp>
#include <uipc/common/vector.h>
#include <affine_body/rest_mass_derivatives.h>
#include <affine_body/constitutions/diff_mass_function.h>
#include <affine_body/constraints/soft_transform_constraint_function.h>
#include <cuda_tool/cuda_tool.h>

using namespace uipc;
using namespace uipc::backend::cuda;

namespace
{
rest_mass_diff::Moments native_moments(const Vector9& x, Float rho)
{
    rest_mass_diff::Moments result;
    sym::diff_m::m(result.mass, x, rho);
    sym::diff_m::La(result.first, x, rho);
    sym::diff_m::Lab(result.second, x, rho);
    return result;
}

__global__ void constraint_rest_mass_probe(Vector9             x,
                                           Float               rho,
                                           ABDJacobiDyadicMass base,
                                           Vector12            displacement,
                                           Vector2             strength,
                                           uipc::backend::cuda_tool::BufferView<Vector12> out)
{
    const int k = blockIdx.x * blockDim.x + threadIdx.x;
    if(k < 9)
    {
        const auto derivative = rest_mass_diff::triangle_column(x, rho, k);
        out(k) = rest_mass_diff::constraint_column(base, derivative, displacement, strength);
    }
}
}  // namespace

TEST_CASE("affine_rest_mass_and_center_weighted_control_derivatives", "[diff][fd][mass][gpu]")
{
    namespace ct     = uipc::backend::cuda_tool;
    const Float rho  = 3.5;
    const auto  base = ABDJacobiDyadicMass::from_dyadic_mass(
        10, Vector3{0.3, -0.2, 0.4}, Matrix3x3::Identity());
    const Vector12 q = Vector12::LinSpaced(-0.4, 0.7);
    const Vector2  strength{2.3, 0.7};
    for(Float scale : {Float{0.3}, Float{1}, Float{1.7}})
        for(bool reversed : {false, true})
        {
            Vector9 x;
            x << 0.1, -0.2, 0.3, 0.9, 0.15, 0.2, 0.2, 0.8, -0.1;
            x *= scale;
            if(reversed)
                x.segment<3>(3).swap(x.segment<3>(6));
            const auto initial          = native_moments(x, rho);
            auto       control_gradient = [&](const Vector9& changed)
            {
                const auto now  = native_moments(changed, rho);
                const auto mass = ABDJacobiDyadicMass::from_dyadic_mass(
                    base.mass() + now.mass - initial.mass,
                    base.mass_times_x_bar() + now.first - initial.first,
                    Matrix3x3::Identity() + now.second - initial.second);
                const Matrix12x12 M =
                    compute_constraint_mass(mass, strength(0), strength(1));
                return Vector12{M * q};
            };
            ct::DeviceBuffer<Vector12> device(9);
            constraint_rest_mass_probe<<<1, 32>>>(
                x, rho, base, q, strength, device.view());
            vector<Vector12> gpu;
            device.copy_to(gpu);
            for(int k = 0; k < 9; ++k)
            {
                const auto derivative = rest_mass_diff::triangle_column(x, rho, k);
                const auto analytic =
                    rest_mass_diff::constraint_column(base, derivative, q, strength);
                CHECK((gpu[k] - analytic).norm() < 1e-11);
                for(Float h : {Float{1e-5} * scale, Float{3e-6} * scale})
                {
                    Vector9 xp = x, xm = x;
                    xp(k) += h;
                    xm(k) -= h;
                    const auto mp = native_moments(xp, rho), mm = native_moments(xm, rho);
                    CHECK(std::abs((mp.mass - mm.mass) / (2 * h) - derivative.mass) < 1e-8);
                    CHECK(((mp.first - mm.first) / (2 * h) - derivative.first).norm() < 1e-8);
                    CHECK(
                        ((mp.second - mm.second) / (2 * h) - derivative.second).norm() < 1e-8);
                    const Vector12 fd =
                        (control_gradient(xp) - control_gradient(xm)) / (2 * h);
                    CHECK((fd - analytic).norm() < 1e-8);
                }
            }
        }
}
