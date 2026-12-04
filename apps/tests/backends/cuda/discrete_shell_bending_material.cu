#include <app/app.h>
#include <cuda_tool/linear_system.h>
#include <finite_element/constitutions/discrete_shell_bending_function.h>
#include <uipc/constitution/discrete_shell_bending.h>
#include <utils/material_gradient_hessian_launch.h>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <random>
#include <vector>

using namespace uipc;
using namespace uipc::backend::cuda;

TEST_CASE("discrete_shell_bending_physical_calibration", "[cuda][discrete_shell_bending]")
{
    namespace DSB = sym::discrete_shell_bending;

    const Vector3 x0{0.0, 1.0, 0.0};
    const Vector3 x1{0.0, 0.0, 0.0};
    const Vector3 x2{1.0, 0.0, 0.0};
    const Vector3 x3{1.0, -1.0, 0.0};
    Float         L0, h_bar, theta_bar, outer_weight;
    detail::compute_discrete_shell_bending_reference(
        L0, h_bar, theta_bar, outer_weight, x0, x1, x2, x3);

    // E=288000 Pa, nu=0.2, full h=0.02 m give plate rigidity D=0.2 N*m.
    // This hinge has 3*L0^2/(A1+A2)=3. At delta_theta=0.25 rad, the
    // plate-calibrated energy is (D/2)*3*0.25^2 = 0.01875 J.
    const Float kappa =
        constitution::DiscreteShellBending::bending_stiffness(288000.0, 0.2, 0.01);
    const Float theta = theta_bar + 0.25;
    Float       energy, torque, tangent;
    DSB::E(energy, kappa, theta, theta_bar, L0, h_bar);
    DSB::dEdtheta(torque, kappa, theta, theta_bar, L0, h_bar);
    DSB::ddEddtheta(tangent, kappa, theta, theta_bar, L0, h_bar);
    CHECK(outer_weight * energy == Catch::Approx(0.01875));
    CHECK(outer_weight * torque == Catch::Approx(0.15));
    CHECK(outer_weight * tangent == Catch::Approx(0.6));
}

TEST_CASE("discrete_shell_bending_spatial_derivatives", "[cuda][discrete_shell_bending]")
{
    namespace DSB = sym::discrete_shell_bending;
    for(Float rest_angle : {0.0, 0.35})
    {
        for(Float fold : {-0.6, 0.7})
        {
            CAPTURE(rest_angle, fold);
            const Vector3 x0{0.0, 1.0, 0.0};
            const Vector3 x1{0.0, 0.0, 0.0};
            const Vector3 x2{1.0, 0.0, 0.0};
            const Vector3 x3{1.0, -std::cos(rest_angle), std::sin(rest_angle)};
            Float         L0, h_bar, theta_bar, outer_weight;
            detail::compute_discrete_shell_bending_reference(
                L0, h_bar, theta_bar, outer_weight, x0, x1, x2, x3);
            CHECK(theta_bar == Catch::Approx(-rest_angle).margin(1e-12));
            constexpr Float kappa = 0.1;
            CHECK(DSB::E(x0, x1, x2, x3, L0, h_bar, theta_bar, kappa)
                  == Catch::Approx(0.0).margin(1e-14));
            Vector12 rest_gradient;
            DSB::dEdx(rest_gradient, x0, x1, x2, x3, L0, h_bar, theta_bar, kappa);
            CHECK(rest_gradient.norm() < 1e-12);

            Vector12 x;
            x << 0.12, 1.2, 0.2, -0.03, 0.04, -0.05, 1.1, 0.1, 0.0, 1.0,
                -std::cos(fold), std::sin(fold);
            auto energy = [&](const Vector12& p)
            {
                return DSB::E(p.segment<3>(0),
                              p.segment<3>(3),
                              p.segment<3>(6),
                              p.segment<3>(9),
                              L0,
                              h_bar,
                              theta_bar,
                              kappa);
            };
            auto gradient = [&](const Vector12& p)
            {
                Vector12 result;
                DSB::dEdx(result,
                          p.segment<3>(0),
                          p.segment<3>(3),
                          p.segment<3>(6),
                          p.segment<3>(9),
                          L0,
                          h_bar,
                          theta_bar,
                          kappa);
                return result;
            };

            // Independently compute the signed angle using atan2. The runtime
            // uses acos plus a sign; the two agree away from the branch cut.
            const Vector3 p0 = x.segment<3>(0), p1 = x.segment<3>(3);
            const Vector3 p2 = x.segment<3>(6), p3 = x.segment<3>(9);
            const Vector3 n1 = (p1 - p0).cross(p2 - p0).normalized();
            const Vector3 n2 = (p2 - p3).cross(p1 - p3).normalized();
            const Float   theta =
                std::atan2((p2 - p1).normalized().dot(n1.cross(n2)), n1.dot(n2));
            CHECK(energy(x) == Catch::Approx(3 * kappa * std::pow(theta + rest_angle, 2)));

            Vector12    numerical_gradient;
            Matrix12x12 numerical_hessian, hessian;
            DSB::ddEddx(hessian, p0, p1, p2, p3, L0, h_bar, theta_bar, kappa);
            constexpr Float step = 1e-6;
            for(int i = 0; i < 12; ++i)
            {
                Vector12 plus = x, minus = x;
                plus(i) += step;
                minus(i) -= step;
                numerical_gradient(i) = (energy(plus) - energy(minus)) / (2 * step);
                numerical_hessian.col(i) = (gradient(plus) - gradient(minus)) / (2 * step);
            }
            const Vector12 g = gradient(x);
            CHECK((g - numerical_gradient).norm() < 1e-6 * g.norm());
            CHECK((hessian - numerical_hessian).norm() < 1e-6 * hessian.norm());
            CHECK((hessian - hessian.transpose()).norm() < 1e-12);
            CHECK((g.segment<3>(0) + g.segment<3>(3) + g.segment<3>(6) + g.segment<3>(9))
                      .norm()
                  < 1e-12);

            const Matrix3x3 rotation =
                Eigen::AngleAxis<Float>(0.7, Vector3{1, 2, 3}.normalized()).toRotationMatrix();
            Vector12 moved;
            for(int i = 0; i < 4; ++i)
                moved.segment<3>(3 * i) =
                    rotation * x.segment<3>(3 * i) + Vector3{3, -5, 0.7};
            CHECK(energy(moved) == Catch::Approx(energy(x)));
        }
    }
}

TEST_CASE("discrete_shell_bending 8D local-frame PSD kernel matches full 12x12 Eigen EVD",
          "[cuda][discrete_shell_bending]")
{
    namespace DSB = sym::discrete_shell_bending;
    using namespace uipc::backend::cuda_tool;

    struct Case
    {
        Vector3  x[4];
        Vector4i perm;
        Float    kappa;
        Float    theta_bar;
        Float    h_bar;
        Float    V_bar;
        Float    L0;
    };

    std::vector<Case>               cases;
    std::mt19937_64                 rng(20260412);
    std::normal_distribution<Float> nd(0.0, 1.0);

    auto make_case = [&](const Vector3&  p0,
                         const Vector3&  p1,
                         const Vector3&  p2,
                         const Vector3&  p3,
                         const Vector4i& perm,
                         Float           kappa,
                         Float           theta_bar,
                         Float           h_bar,
                         Float           V_bar,
                         Float           L0)
    {
        Case c;
        c.x[0]      = p0;
        c.x[1]      = p1;
        c.x[2]      = p2;
        c.x[3]      = p3;
        c.perm      = perm;
        c.kappa     = kappa;
        c.theta_bar = theta_bar;
        c.h_bar     = h_bar;
        c.V_bar     = V_bar;
        c.L0        = L0;
        cases.push_back(c);
    };

    // 1) Random 3D hinges with various vertex index orderings (testing transpose/swap)
    const Vector4i perms[4] = {{0, 1, 2, 3}, {3, 2, 1, 0}, {2, 0, 3, 1}, {1, 3, 0, 2}};
    for(int i = 0; i < 32; ++i)
    {
        Vector3 p0(nd(rng), nd(rng), nd(rng));
        Vector3 p1(nd(rng), nd(rng), nd(rng));
        Vector3 p2(nd(rng), nd(rng), nd(rng));
        Vector3 p3(nd(rng), nd(rng), nd(rng));
        // Ensure non-degenerate triangles
        if((p2 - p1).cross(p0 - p1).norm() < 0.1 || (p3 - p1).cross(p2 - p1).norm() < 0.1)
        {
            p0 = Vector3(0.1, 1.2, 0.3);
            p1 = Vector3(-0.2, 0.0, 0.1);
            p2 = Vector3(1.1, 0.2, -0.1);
            p3 = Vector3(0.4, -0.9, 0.5);
        }
        make_case(p0, p1, p2, p3, perms[i % 4], 1.5, 0.4 * nd(rng), 0.7, 0.8, 1.1);
    }

    // 2) Coplanar / flat with zero and nonzero dEdtheta
    make_case({0, 1, 0}, {0, 0, 0}, {1, 0, 0}, {0.5, -1, 0}, {0, 1, 2, 3}, 2.0, 0.0, 0.5, 1.0, 1.0);
    make_case({0, 1, 0}, {0, 0, 0}, {1, 0, 0}, {0.5, -1, 0}, {3, 1, 2, 0}, 2.0, 0.5, 0.5, 1.0, 1.0);
    make_case({0, 1, 0}, {0, 0, 0}, {1, 0, 0}, {0.5, -1, 0}, {2, 3, 0, 1}, 2.0, -0.5, 0.5, 1.0, 1.0);

    // 3) Nearly folded (+pi and -pi)
    make_case({0, 1, 1e-4}, {0, 0, 0}, {1, 0, 0}, {0.2, 0.9, -1e-4}, {0, 1, 2, 3}, 1.0, 0.2, 0.6, 1.0, 1.0);
    make_case({0, 1, -1e-4}, {0, 0, 0}, {1, 0, 0}, {0.2, 0.9, 1e-4}, {3, 0, 2, 1}, 1.0, -0.2, 0.6, 1.0, 1.0);

    // 4) Obtuse sliver triangles
    make_case(
        {10.0, 1e-2, 0.05}, {0, 0, 0}, {1, 0, 0}, {-8.0, -2e-2, 0.03}, {1, 0, 3, 2}, 0.8, 0.3, 0.4, 1.0, 1.0);

    // 5) Tiny and huge coordinate scales
    for(Float scale : {1e-5, 1e5})
    {
        make_case(Vector3(0.1, 1.2, 0.3) * scale,
                  Vector3(-0.2, 0.0, 0.1) * scale,
                  Vector3(1.1, 0.2, -0.1) * scale,
                  Vector3(0.4, -0.9, 0.5) * scale,
                  {2, 0, 3, 1},
                  2.5,
                  -0.35,
                  0.6 * scale,
                  1.2,
                  1.3 * scale);
    }

    const int             n = static_cast<int>(cases.size());
    std::vector<Vector3>  h_xs(4 * n);
    std::vector<Vector4i> h_stencils(n);
    std::vector<Float> h_kappas(n), h_theta_bars(n), h_h_bars(n), h_V_bars(n), h_L0s(n);

    for(int i = 0; i < n; ++i)
    {
        const auto& c = cases[i];
        // Place vertices in permuted slots within [4*i, 4*i+3]
        for(int a = 0; a < 4; ++a)
        {
            const int v_idx  = 4 * i + c.perm[a];
            h_xs[v_idx]      = c.x[a];
            h_stencils[i][a] = v_idx;
        }
        h_kappas[i]     = c.kappa;
        h_theta_bars[i] = c.theta_bar;
        h_h_bars[i]     = c.h_bar;
        h_V_bars[i]     = c.V_bar;
        h_L0s[i]        = c.L0;
    }

    DeviceBuffer<Vector3>  d_xs(h_xs.size());
    DeviceBuffer<Vector4i> d_stencils(n);
    DeviceBuffer<Float> d_kappas(n), d_theta_bars(n), d_h_bars(n), d_V_bars(n), d_L0s(n);
    d_xs.copy_from(h_xs);
    d_stencils.copy_from(h_stencils);
    d_kappas.copy_from(h_kappas);
    d_theta_bars.copy_from(h_theta_bars);
    d_h_bars.copy_from(h_h_bars);
    d_V_bars.copy_from(h_V_bars);
    d_L0s.copy_from(h_L0s);

    DeviceDoubletVector<Float, 3> d_G;
    d_G.reshape(4 * n);
    d_G.resize_doublets(4 * n);
    DeviceTripletMatrix<Float, 3> d_H;
    d_H.reshape(4 * n, 4 * n);
    d_H.resize_triplets(10 * n);

    constexpr Float                  dt = 0.01;
    BendingGradientHessianLaunchInfo info;
    info.stencils        = d_stencils.view();
    info.stiffnesses     = d_kappas.view();
    info.theta_bars      = d_theta_bars.view();
    info.h_bars          = d_h_bars.view();
    info.volumes         = d_V_bars.view();
    info.rest_lengths    = d_L0s.view();
    info.positions       = d_xs.view();
    info.gradients       = d_G.view();
    info.hessians        = d_H.view();
    info.dt              = dt;
    info.gradient_only   = false;
    info.project_hessian = true;

    launch_discrete_shell_bending_gradient_hessian(info);
    REQUIRE(cudaDeviceSynchronize() == cudaSuccess);

    std::vector<int>       h_g_idx(4 * n);
    std::vector<Vector3>   h_g_val(4 * n);
    std::vector<int>       h_rows(10 * n);
    std::vector<int>       h_cols(10 * n);
    std::vector<Matrix3x3> h_vals(10 * n);
    d_G.indices().copy_to(h_g_idx.data());
    d_G.values().copy_to(h_g_val.data());
    d_H.row_indices().copy_to(h_rows.data());
    d_H.col_indices().copy_to(h_cols.data());
    d_H.values().copy_to(h_vals.data());

    for(int i = 0; i < n; ++i)
    {
        CAPTURE(i);
        const auto& c    = cases[i];
        const Float Vdt2 = c.V_bar * dt * dt;

        Vector12    G_ref;
        Matrix12x12 H_raw;
        DSB::d2Edx2(G_ref, H_raw, c.x[0], c.x[1], c.x[2], c.x[3], c.L0, c.h_bar, c.theta_bar, c.kappa);
        G_ref *= Vdt2;
        H_raw *= Vdt2;

        Eigen::SelfAdjointEigenSolver<Matrix12x12> es(H_raw);
        REQUIRE(es.info() == Eigen::Success);
        Vector12    evals_pos = es.eigenvalues().cwiseMax(Float(0));
        Matrix12x12 H_ref     = es.eigenvectors() * evals_pos.asDiagonal()
                            * es.eigenvectors().transpose();

        // Assemble GPU gradient & Hessian in stencil order 0..3
        Vector12 G_gpu = Vector12::Zero();
        for(int a = 0; a < 4; ++a)
        {
            CHECK(h_g_idx[4 * i + a] == h_stencils[i][a]);
            G_gpu.segment<3>(3 * a) = h_g_val[4 * i + a];
        }
        CHECK((G_gpu - G_ref).norm() <= 1e-12 * std::max<Float>(Float(1), G_ref.norm()));

        Matrix12x12 H_gpu = Matrix12x12::Zero();
        for(int s = 0; s < 10; ++s)
        {
            const int r_v = h_rows[10 * i + s];
            const int c_v = h_cols[10 * i + s];
            REQUIRE(r_v <= c_v);
            int a = -1, b = -1;
            for(int k = 0; k < 4; ++k)
            {
                if(h_stencils[i][k] == r_v)
                    a = k;
                if(h_stencils[i][k] == c_v)
                    b = k;
            }
            REQUIRE(a >= 0);
            REQUIRE(b >= 0);
            H_gpu.block<3, 3>(3 * a, 3 * b) = h_vals[10 * i + s];
            if(a != b)
                H_gpu.block<3, 3>(3 * b, 3 * a) = h_vals[10 * i + s].transpose();
        }

        const Float ref_norm = std::max<Float>(Float(1e-30), H_ref.norm());
        const Float rel_err  = (H_gpu - H_ref).norm() / ref_norm;
        CHECK(rel_err < 1e-11);
    }
}

TEST_CASE("DiscreteShellBending subnormal derivatives do not overflow A8 rescale to NaN",
          "[cuda][bending][subnormal]")
{
    using namespace uipc::backend::cuda_tool;

    std::vector<Vector3> h_xs = {
        Vector3(0.0, 1.0, 0.2),
        Vector3(0.0, 0.0, 0.0),
        Vector3(1.0, 0.0, 0.0),
        Vector3(0.5, -1.0, 0.3),
    };
    std::vector<Vector4i> h_stencils = {Vector4i{0, 1, 2, 3}};
    std::vector<Float> h_kappas = {Float(1e-305)};  // Vdt2 * kappa ~ 1e-311 (subnormal)
    std::vector<Float> h_theta_bars = {Float(0.0)};
    std::vector<Float> h_h_bars     = {Float(1.0)};
    std::vector<Float> h_V_bars     = {Float(1e-2)};
    std::vector<Float> h_L0s        = {Float(1.0)};

    DeviceBuffer<Vector3>  d_xs(4);
    DeviceBuffer<Vector4i> d_stencils(1);
    DeviceBuffer<Float> d_kappas(1), d_theta_bars(1), d_h_bars(1), d_V_bars(1), d_L0s(1);
    d_xs.copy_from(h_xs);
    d_stencils.copy_from(h_stencils);
    d_kappas.copy_from(h_kappas);
    d_theta_bars.copy_from(h_theta_bars);
    d_h_bars.copy_from(h_h_bars);
    d_V_bars.copy_from(h_V_bars);
    d_L0s.copy_from(h_L0s);

    DeviceDoubletVector<Float, 3> d_G;
    d_G.reshape(4);
    d_G.resize_doublets(4);
    DeviceTripletMatrix<Float, 3> d_H;
    d_H.reshape(4, 4);
    d_H.resize_triplets(10);

    BendingGradientHessianLaunchInfo info;
    info.stencils        = d_stencils.view();
    info.stiffnesses     = d_kappas.view();
    info.theta_bars      = d_theta_bars.view();
    info.h_bars          = d_h_bars.view();
    info.volumes         = d_V_bars.view();
    info.rest_lengths    = d_L0s.view();
    info.positions       = d_xs.view();
    info.gradients       = d_G.view();
    info.hessians        = d_H.view();
    info.dt              = Float(0.01);
    info.gradient_only   = false;
    info.project_hessian = true;

    launch_discrete_shell_bending_gradient_hessian(info);
    REQUIRE(cudaDeviceSynchronize() == cudaSuccess);

    std::vector<Vector3>   h_g_val(4);
    std::vector<Matrix3x3> h_vals(10);
    d_G.values().copy_to(h_g_val.data());
    d_H.values().copy_to(h_vals.data());

    for(const auto& g : h_g_val)
        REQUIRE(g.allFinite());
    for(const auto& m : h_vals)
        REQUIRE(m.allFinite());
}
