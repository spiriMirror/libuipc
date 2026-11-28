#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <finite_element/constitutions/shell_parameter_derivatives.h>
#include <finite_element/constitutions/neo_hookean_shell_2d_function.h>
#include <finite_element/constitutions/bending_parameter_derivatives.h>

using namespace uipc;
using namespace uipc::backend::cuda;
namespace cuda_tool = uipc::backend::cuda_tool;

namespace
{
template <shell_diff::Model M>
Vector9 upstream_gradient(const Vector9& x,
                          const Vector9& rest,
                          const Vector4& parameters,
                          Float          thickness,
                          Float          dt)
{
    Vector9     g;
    const auto  E    = shell_diff::edges(rest);
    const Float area = Float{0.5} * E.col(0).cross(E.col(1)).norm();
    if constexpr(M == shell_diff::Model::NeoHookean)
    {
        namespace NH = sym::neo_hookean_shell_2d;
        Matrix2x2 B;
        NH::A(B, rest);
        const Matrix2x2 IB = cuda_tool::eigen::inverse(B);
        NH::dEdX(g, parameters(0), parameters(1), x, IB);
    }
    else
    {
        namespace BW = sym::strainlimiting_baraff_witkin_shell_2d;
        const Matrix2x2 B =
            BW::Dm2x2(rest.segment<3>(0), rest.segment<3>(3), rest.segment<3>(6));
        const Matrix2x2            IB = cuda_tool::eigen::inverse(B);
        const shell_diff::Matrix32 F  = shell_diff::edges(x) * IB;
        shell_diff::Matrix32       P;
        BW::dEdF(P, F, Vector2{1, 0}, Vector2{0, 1}, parameters(0), parameters(2), parameters(1), parameters(3));
        g = BW::dFdX(IB).transpose() * BW::flatten(P);
    }
    return g * area * shell_diff::integration_scale<M>(thickness, dt);
}

template <shell_diff::Model M>
void check_shell()
{
    const Vector4 parameters{15000, 2200, 7000, 20};
    const Float   thickness = 0.002;
    const Float   dt        = 0.01;
    for(Float scale : {Float{0.3}, Float{1.0}, Float{1.7}})
    {
        for(Float stretch : {Float{0.88}, Float{1.14}})
        {
            Vector9 rest;
            rest << 0.1, -0.2, 0.3, 1.2, 0.05, 0.45, 0.25, 0.9, 0.62;
            rest *= scale;
            Matrix3x3 deformation;
            deformation << stretch, 0.08, 0.02, -0.03, stretch + 0.03, 0.06,
                0.01, 0.04, 1.0;
            Vector9 x;
            for(int i = 0; i < 3; ++i)
                x.segment<3>(3 * i) = deformation * rest.segment<3>(3 * i);
            const auto    E    = shell_diff::edges(rest);
            const Float   area = Float{0.5} * E.col(0).cross(E.col(1)).norm();
            const Vector9 reference =
                upstream_gradient<M>(x, rest, parameters, thickness, dt);
            const Vector9 computed =
                area * shell_diff::integration_scale<M>(thickness, dt)
                * shell_diff::gradient_density<M>(x, rest, parameters);
            REQUIRE((reference - computed).norm() / std::max(Float{1}, reference.norm()) < 1e-10);

            const auto analytic =
                shell_diff::rest_jacobian<M>(x, rest, parameters, thickness, dt);
            for(Float step : {Float{2e-6} * scale, Float{1e-6} * scale})
            {
                Matrix9x9 fd;
                for(int k = 0; k < 9; ++k)
                {
                    Vector9 plus  = rest;
                    Vector9 minus = rest;
                    plus(k) += step;
                    minus(k) -= step;
                    fd.col(k) =
                        (upstream_gradient<M>(x, plus, parameters, thickness, dt)
                         - upstream_gradient<M>(x, minus, parameters, thickness, dt))
                        / (2 * step);
                }
                INFO("scale=" << scale << ", stretch=" << stretch << ", step=" << step);
                REQUIRE((fd - analytic).norm() / std::max(Float{1}, analytic.norm()) < 2e-6);
            }
        }
    }
}
}  // namespace

TEST_CASE("neo_hookean_shell_rest_gradient_matches_upstream", "[diff][fd][shell]")
{
    check_shell<shell_diff::Model::NeoHookean>();
}

TEST_CASE("off_origin_neo_hookean_shell_design_gradients", "[diff][fd][shell]")
{
    constexpr auto  model     = shell_diff::Model::NeoHookean;
    constexpr Float thickness = 0.5, dt = 1;
    const Vector4   material{3, 2, 0, 0};
    Vector9         rest, x;
    rest << 0, 0, 0, 1, 0, 0, 0, 1, 0;
    // This deformed triangle still has positive area, but evaluating
    // det(Ds^T Ds) by subtracting dot products would return zero.
    x << 0, 0, 0, 1, 0, 0, 1, std::ldexp(Float{1}, -27), 0;
    const Vector3 shift{1024, -256, 64};
    for(int i = 0; i < 3; ++i)
    {
        x.segment<3>(3 * i) += shift;
        rest.segment<3>(3 * i) += shift;
    }
    // Observe the y force at vertex 2, the altitude direction of this thin
    // triangle. Perturbations act on material or rest shape, not its altitude.
    auto force = [&](const Vector9& y, const Vector4& p)
    { return upstream_gradient<model>(x, y, p, thickness, dt)(7); };
    const auto J = shell_diff::rest_jacobian<model>(x, rest, material, thickness, dt);
    REQUIRE(J.allFinite());
    for(Float h : {std::ldexp(Float{1}, -12), std::ldexp(Float{1}, -14)})
    {
        Vector9 plus = rest, minus = rest;
        plus(3) += h;
        minus(3) -= h;
        const Float fd_rest = (force(plus, material) - force(minus, material)) / (2 * h);
        REQUIRE(std::abs(fd_rest - J(7, 3)) < 1e-6 * std::abs(fd_rest));
        for(int k = 0; k < 2; ++k)
        {
            Vector4 unit = Vector4::Zero(), a = material, b = material;
            unit(k) = 1;
            a(k) += h;
            b(k) -= h;
            const Float fd = (force(rest, a) - force(rest, b)) / (2 * h);
            const Float analytical =
                Float{0.5} * shell_diff::gradient_density<model>(x, rest, unit)(7);
            REQUIRE(std::abs(fd - analytical) < 1e-8 * std::abs(fd));
        }
    }
}

TEST_CASE("directional_bw_shell_rest_gradient_matches_upstream", "[diff][fd][shell]")
{
    check_shell<shell_diff::Model::StrainLimitingBaraffWitkin>();
}

TEST_CASE("bw_state_derivative_matches_native_gradient", "[diff][fd][shell]")
{
    namespace BW = sym::strainlimiting_baraff_witkin_shell_2d;
    const Vector4 p{30, 8, 21, 5};
    for(Float scale : {Float{0.8}, Float{1.2}, Float{1e-7}})
    {
        shell_diff::Matrix32 F;
        F << 1, 0.2, 0.1, 1.1, 0.05, 0.15;
        F *= scale;
        const Matrix6x6 H = shell_diff::bw_exact_stress_hessian(F, p);
        for(Float h : {scale * 1e-5, scale * 3e-6})
        {
            Matrix6x6 fd;
            for(int k = 0; k < 6; ++k)
            {
                auto a = F, b = F;
                a(k % 3, k / 3) += h;
                b(k % 3, k / 3) -= h;
                shell_diff::Matrix32 pa, pb;
                BW::dEdF(pa, a, Vector2{1, 0}, Vector2{0, 1}, p(0), p(2), p(1), p(3));
                BW::dEdF(pb, b, Vector2{1, 0}, Vector2{0, 1}, p(0), p(2), p(1), p(3));
                fd.col(k) = BW::flatten(shell_diff::Matrix32{(pa - pb) / (2 * h)});
            }
            CHECK((H - fd).norm() < 1e-7 * std::max(Float{1}, H.norm()));
        }
    }
}

TEST_CASE("bending_rest_derivative_matches_native_hinge", "[diff][fd][bending]")
{
    namespace DSB = sym::discrete_shell_bending;
    for(Float scale : {Float{0.1}, Float{1}, Float{2}})
        for(Float fold : {Float{-0.3}, Float{0}, Float{0.4}})
        {
            Vector12 rest, x;
            rest << 0.2, 0.8, fold, 0, 0, 0, 1, 0, 0.1, 0.4, -1.1, 0.2;
            rest *= scale;
            x = rest;
            x(2) += 0.2 * scale;
            x(9) += 0.1 * scale;
            const Float kappa    = 0.7;
            auto        gradient = [&](const Vector12& y)
            {
                Float L, h, theta, weight;
                detail::compute_discrete_shell_bending_reference(L,
                                                                 h,
                                                                 theta,
                                                                 weight,
                                                                 y.segment<3>(0),
                                                                 y.segment<3>(3),
                                                                 y.segment<3>(6),
                                                                 y.segment<3>(9));
                Vector12 g;
                DSB::dEdx(
                    g, x.segment<3>(0), x.segment<3>(3), x.segment<3>(6), x.segment<3>(9), L, h, theta, kappa);
                return g;
            };
            Matrix12x12 analytical;
            for(int k = 0; k < 12; ++k)
                analytical.col(k) =
                    bending_diff::rest_gradient_column(x, rest, kappa, k);
            for(Float step : {Float{1e-5} * scale, Float{3e-6} * scale})
            {
                Matrix12x12 fd;
                for(int k = 0; k < 12; ++k)
                {
                    Vector12 a = rest, b = rest, c = rest, d = rest;
                    a(k) -= 2 * step;
                    b(k) -= step;
                    c(k) += step;
                    d(k) += 2 * step;
                    fd.col(k) =
                        (gradient(a) - 8 * gradient(b) + 8 * gradient(c) - gradient(d))
                        / (12 * step);
                }
                CHECK((analytical - fd).norm()
                      < 1e-7 * std::max(Float{1}, analytical.norm()));
            }
        }
}
