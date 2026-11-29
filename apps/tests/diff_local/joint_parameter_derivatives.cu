#include <catch2/catch_test_macros.hpp>
#include <uipc/common/vector.h>
#include <affine_body/joint_parameter_derivatives.h>
#include <affine_body/constitutions/joint_limit_penalty.h>
#include <affine_body/constitutions/ortho_potential_function.h>

using namespace uipc;
using namespace uipc::backend::cuda;

TEST_CASE("joint_limit_bound_gradient_keeps_width_derivatives", "[diff][fd][joint]")
{
    const Float lower = .13, upper = .36, strength = .8;
    const auto  state_gradient = [&](Float x, Float l, Float u)
    {
        Float gradient, hessian;
        joint_limit::eval_penalty_derivatives<Float>(x, l, u, strength, gradient, hessian);
        return gradient;
    };
    for(Float x : {.07, .2, .47})
    {
        const Vector2 analytic =
            joint_limit::eval_penalty_bound_derivatives(x, lower, upper, strength);
        for(Float h : {1e-5, 3e-6})
        {
            const Float dl = (state_gradient(x, lower + h, upper)
                              - state_gradient(x, lower - h, upper))
                             / (2 * h);
            const Float du = (state_gradient(x, lower, upper + h)
                              - state_gradient(x, lower, upper - h))
                             / (2 * h);
            REQUIRE(std::abs(analytic(0) - dl) < 1e-6);
            REQUIRE(std::abs(analytic(1) - du) < 1e-6);
        }
    }
}

TEST_CASE("revolute_absolute_limit_angle_has_no_spurious_history_derivative", "[diff][fd][joint]")
{
    namespace L = sym::affine_body_revolute_joint_limit;
    const Vector6 left{1, 0, 0, 0, 1, 0}, right{0.9, 0.1, 0, -0.1, 1, 0.1};
    Matrix4x4     ta = Matrix4x4::Identity(), tb = Matrix4x4::Identity();
    ta(0, 1)         = 0.2;
    tb(1, 0)         = 0.3;
    tb(0, 2)         = 0.1;
    const Vector12 a = transform_to_q(ta), b = transform_to_q(tb);
    const auto expected = joint_diff::revolute_coordinate(a, b, left, right);
    auto previous_angle_plus_delta = [&](const Vector12& ap, const Vector12& bp)
    {
        Float delta;
        L::DeltaTheta<Float>(delta, left, a, ap, right, b, bp);
        return joint_diff::revolute_coordinate(ap, bp, left, right).value + delta;
    };
    for(Float step : {Float{1e-5}, Float{3e-6}})
        for(int k = 0; k < 24; ++k)
        {
            Vector12 ap = a, am = a, bp = b, bm = b;
            (k < 12 ? ap : bp)(k % 12) += step;
            (k < 12 ? am : bm)(k % 12) -= step;
            CHECK(std::abs((previous_angle_plus_delta(ap, bp) - previous_angle_plus_delta(am, bm))
                           / (2 * step))
                  < 1e-8);
        }
    joint_diff::Vector24 current_gradient;
    L::dDeltaTheta_dQ<Float>(current_gradient, left, a, a, right, b, b);
    CHECK((current_gradient - expected.gradient).norm() < 1e-12);
}

namespace
{
__global__ void joint_force_derivative_device_probe(
    Vector12 qi, Vector12 qj, Vector6 axes, uipc::backend::cuda_tool::BufferView<joint_diff::Vector24> out)
{
    const int k = blockIdx.x * blockDim.x + threadIdx.x;
    if(k < 24)
        out(k) = joint_diff::force_state_column<true>(0.03, qi, qj, axes, k);
}
}  // namespace

TEST_CASE("joint_force_derivative_device_matches_host", "[diff][fd][joint][gpu]")
{
    namespace ct = uipc::backend::cuda_tool;
    Matrix4x4 ti = Matrix4x4::Identity(), tj = Matrix4x4::Identity();
    tj(0, 2)         = 0.1;
    const auto    qi = transform_to_q(ti), qj = transform_to_q(tj);
    const Vector6 axes{0, 0, 1, -0.1, 0, 1};
    ct::DeviceBuffer<joint_diff::Vector24> result(24);
    joint_force_derivative_device_probe<<<1, 32>>>(qi, qj, axes, result.view());
    vector<joint_diff::Vector24> host_result(24);
    result.copy_to(host_result);
    for(int k = 0; k < 24; ++k)
    {
        const auto expected =
            joint_diff::force_state_column<true>(0.03, qi, qj, axes, k);
        INFO("column=" << k << ", host norm=" << expected.norm()
                       << ", GPU norm=" << host_result[k].norm());
        CHECK((host_result[k] - expected).norm() < 1e-12);
    }
}

TEST_CASE("joint_and_orthogonality_state_hessians_match_gradients", "[diff][fd][joint]")
{
    namespace RJ = sym::affine_body_revolute_joint;
    namespace OP = sym::abd_ortho_potential;
    Matrix4x4 Ti = Matrix4x4::Identity(), Tj = Matrix4x4::Identity();
    Ti(1, 0)         = 0.12;
    Tj(0, 2)         = 0.08;
    Tj(1, 0)         = 0.23;
    const Vector12 a = transform_to_q(Ti), b = transform_to_q(Tj);
    const Vector3 p0 = Vector3::Zero(), p1{0, 0, 1}, p2{0, 0, 0}, p3{-0.1, 0, 1};
    auto gradient = [&](const Vector12& qi, const Vector12& qj)
    {
        Vector6 F, g;
        RJ::Faxis<Float>(F, p0, p1, qi, p2, p3, qj);
        RJ::dEaxisdFaxis<Float>(g, 2.3, F);
        joint_diff::Vector24 result;
        RJ::JaxisT_Gaxis<Float>(result, g, p0, p1, p2, p3);
        Vector9 gi, gj;
        OP::dEdq(gi, Float{1.7}, qi);
        OP::dEdq(gj, Float{1.7}, qj);
        result.segment<9>(3) += gi;
        result.segment<9>(15) += gj;
        return result;
    };
    Vector6 F;
    RJ::Faxis<Float>(F, p0, p1, a, p2, p3, b);
    Matrix6x6 HF;
    RJ::ddEaxisddFaxis<Float>(HF, 2.3, F);
    joint_diff::Matrix24 H;
    RJ::JaxisT_Haxis_Jaxis<Float>(H, HF, p0, p1, p2, p3);
    Matrix9x9 Ha, Hb;
    OP::ddEddq(Ha, Float{1.7}, a);
    OP::ddEddq(Hb, Float{1.7}, b);
    H.block<9, 9>(3, 3) += Ha;
    H.block<9, 9>(15, 15) += Hb;
    for(Float h : {Float{1e-5}, Float{3e-6}})
    {
        joint_diff::Matrix24 fd;
        for(int k = 0; k < 24; ++k)
        {
            Vector12 ap = a, am = a, bp = b, bm = b;
            (k < 12 ? ap : bp)(k % 12) += h;
            (k < 12 ? am : bm)(k % 12) -= h;
            fd.col(k) = (gradient(ap, bp) - gradient(am, bm)) / (2 * h);
        }
        CHECK((fd - H).norm() < 1e-7);
    }
}

TEST_CASE("joint_coordinates_and_predictor_forces_match_native_formulas", "[diff][fd][joint]")
{
    const Vector6 axes{0.2, 0.3, 0.9, -0.1, 0.15, 1.0};
    const Vector6 anchors{0.1, -0.2, 0.3, 0.2, 0.15, -0.1};
    const Vector6 left{1, 0, 0, 0, 1, 0}, right{0.9, 0.1, 0, -0.1, 1, 0.1};
    for(Float deformation : {Float{-0.1}, Float{0}, Float{0.15}})
    {
        Matrix4x4 Ti = Matrix4x4::Identity(), Tj = Matrix4x4::Identity();
        Ti(0, 1) = 0.12 + deformation;
        Ti(1, 2) = -0.1;
        Tj(1, 0) = 0.18;
        Tj(0, 0) += deformation;
        Tj.block<3, 1>(0, 3) = Vector3{0.2, -0.1, 0.3};
        const Vector12 qi = transform_to_q(Ti), qj = transform_to_q(Tj);
        for(bool revolute : {false, true})
        {
            auto coordinate = [&](const Vector12& a, const Vector12& b)
            {
                return revolute ?
                           joint_diff::revolute_coordinate(a, b, left, right) :
                           joint_diff::prismatic_coordinate(a, b, anchors, axes);
            };
            auto force = [&](const Vector12& a, const Vector12& b)
            {
                return revolute ? joint_diff::revolute_force(0.7, a, b, axes) :
                                  joint_diff::prismatic_force(0.7, a, b, axes);
            };
            const auto analytic = coordinate(qi, qj);
            for(Float step : {Float{1e-5}, Float{3e-6}})
            {
                joint_diff::Vector24 dcoordinate;
                joint_diff::Matrix24 dforce, reference;
                for(int k = 0; k < 24; ++k)
                {
                    Vector12 a = qi, b = qj, c = qi, d = qj;
                    (k < 12 ? a : b)(k % 12) += step;
                    (k < 12 ? c : d)(k % 12) -= step;
                    dcoordinate(k) =
                        (coordinate(a, b).value - coordinate(c, d).value) / (2 * step);
                    dforce.col(k) = (force(a, b) - force(c, d)) / (2 * step);
                    reference.col(k) =
                        revolute ?
                            joint_diff::force_state_column<true>(0.7, qi, qj, axes, k) :
                            joint_diff::force_state_column<false>(0.7, qi, qj, axes, k);
                }
                CHECK((dcoordinate - analytic.gradient).norm() < 1e-8);
                CHECK((dforce - reference).norm() < 1e-8);
            }
            // Native revolute driving uses one squared error. Native prismatic
            // driving sums the errors measured along both body axes, whereas
            // its reported coordinate is their average.
            auto target_gradient = [&](Float target)
            {
                joint_diff::Vector24 result;
                if(revolute)
                {
                    namespace R = sym::affine_body_driving_revolute_joint;
                    Vector12 F, g;
                    R::F01_q<Float>(F,
                                    left.head<3>(),
                                    left.tail<3>(),
                                    qi,
                                    right.head<3>(),
                                    right.tail<3>(),
                                    qj);
                    R::dEdF01<Float>(g, 2.3, F, target);
                    R::J01T_G01<Float>(result,
                                       g,
                                       left.head<3>(),
                                       left.tail<3>(),
                                       right.head<3>(),
                                       right.tail<3>());
                }
                else
                {
                    namespace P = sym::affine_body_driving_prismatic_joint;
                    Vector9 F, g;
                    P::F01_q<Float>(F,
                                    anchors.head<3>(),
                                    axes.head<3>(),
                                    qi,
                                    anchors.tail<3>(),
                                    axes.tail<3>(),
                                    qj);
                    P::dE01dF01<Float>(g, 2.3, F, target);
                    P::J01T_G01<Float>(result,
                                       g,
                                       anchors.head<3>(),
                                       axes.head<3>(),
                                       anchors.tail<3>(),
                                       axes.tail<3>());
                }
                return result;
            };
            const joint_diff::Vector24 fd =
                (target_gradient(0.3 + 1e-5) - target_gradient(0.3 - 1e-5)) / 2e-5;
            const joint_diff::Vector24 target_column =
                revolute ? joint_diff::target_column<true>(2.3, analytic) :
                           joint_diff::target_column<false>(2.3, analytic);
            CHECK((fd - target_column).norm() < 1e-8);
        }
    }
}
