#include <app/app.h>
#include <finite_element/constitutions/stable_neo_hookean_3d_function.h>
#include <uipc/constitution/stable_neo_hookean.h>
#include <uipc/geometry/utils/factory.h>

using namespace uipc;
using namespace uipc::backend::cuda;

TEST_CASE("stable_neo_hookean_physical_calibration", "[cuda][stable_neo_hookean]")
{
    const vector<Vector3> vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const vector<Vector4i>         cells = {{0, 1, 2, 3}};
    auto                           mesh  = geometry::tetmesh(vertices, cells);
    constitution::StableNeoHookean material;

    for(Float young : {1.0e3, 1.0e5, 1.2e5})
    {
        for(Float poisson : {-0.2, 0.0, 0.3, 0.49, 0.499})
        {
            CAPTURE(young, poisson);
            material.apply_to(mesh, constitution::ElasticModuli::youngs_poisson(young, poisson));
            const Float mu = mesh.tetrahedra().find<Float>("mu")->view().front();
            const Float lambda = mesh.tetrahedra().find<Float>("lambda")->view().front();
            const Float physical_mu = young / (2 * (1 + poisson));
            const Float physical_lambda =
                young * poisson / ((1 + poisson) * (1 - 2 * poisson));
            const Matrix3x3 identity = Matrix3x3::Identity();
            Matrix3x3       P;
            snk1::dEdF(P, mu, lambda, identity);
            CHECK(P.norm() < young * 1e-12);

            // Each component of the actual stress derivative must match Hooke's
            // law: dP = mu_L*(dF+dF^T) + lambda_L*trace(dF)*I.
            Matrix9x9 tangent;
            snk1::ddEddF_spd(tangent, mu, lambda, identity);
            for(int column = 0; column < 9; ++column)
            {
                Matrix3x3 direction      = Matrix3x3::Zero();
                direction.data()[column] = 1;
                const Matrix3x3 expected =
                    physical_mu * (direction + direction.transpose())
                    + physical_lambda * direction.trace() * identity;
                constexpr Float step  = 1e-6;
                const Matrix3x3 plus  = identity + step * direction;
                const Matrix3x3 minus = identity - step * direction;
                Matrix3x3       Pplus, Pminus;
                snk1::dEdF(Pplus, mu, lambda, plus);
                snk1::dEdF(Pminus, mu, lambda, minus);
                const Matrix3x3 measured = (Pplus - Pminus) / (2 * step);
                CHECK((measured - expected).norm() < expected.norm() * 1e-7);
                const Eigen::Map<const Vector9> expected_column(expected.data());
                CHECK((tangent.col(column) - expected_column).norm() < expected.norm() * 1e-7);
            }
        }
    }
}

#include <cuda_tool/cuda_tool.h>
#include <finite_element/fem_utils.h>

namespace
{
struct SNK1TetCase
{
    Matrix3x3 F;
    Matrix3x3 Dm_inv;
    Float     mu;
    Float     lambda;
    Float     Vdt2;
};

__global__ void eval_snk1_fast_vs_ref_kernel(const SNK1TetCase* cases,
                                             int                count,
                                             Float*             h_fast,
                                             Float*             h_ref)
{
    const int idx = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(idx >= count)
        return;

    const SNK1TetCase tc = cases[idx];
    const auto        G  = fem::tetrahedron_shape_gradients(tc.Dm_inv);
    const Float       J  = tc.F.determinant();

    Float* hf = h_fast + idx * 144;
    for(int i = 0; i < 144; ++i)
        hf[i] = Float(0);
    auto write_block = [&](int a, int b, const Matrix3x3& H_ab)
    {
        for(int c = 0; c < 3; ++c)
            for(int r = 0; r < 3; ++r)
            {
                hf[(3 * a + r) + (3 * b + c) * 12] = H_ab(r, c);
                if(a != b)
                    hf[(3 * b + c) + (3 * a + r) * 12] = H_ab(r, c);
            }
    };
    snk1::project_tet_hessian_spd(tc.mu, tc.lambda, tc.F, J, tc.Vdt2, G, write_block);

    Matrix9x9 ddEddF;
    snk1::ddEddF_spd(ddEddF, tc.mu, tc.lambda, tc.F);
    ddEddF *= tc.Vdt2;
    Float* hr = h_ref + idx * 144;
    for(int a = 0; a < 4; ++a)
        for(int b = 0; b < 4; ++b)
        {
            Matrix3x3 B = Matrix3x3::Zero();
            for(int i = 0; i < 3; ++i)
                for(int j = 0; j < 3; ++j)
                    for(int k = 0; k < 3; ++k)
                        for(int l = 0; l < 3; ++l)
                            B(i, j) += G(k, a) * ddEddF(3 * k + i, 3 * l + j) * G(l, b);
            for(int c = 0; c < 3; ++c)
                for(int r = 0; r < 3; ++r)
                    hr[(3 * a + r) + (3 * b + c) * 12] = B(r, c);
        }
}
}  // namespace

TEST_CASE("snk1 project_tet_hessian_spd fast SVD matches qr_svd reference on GPU",
          "[cuda][stable_neo_hookean]")
{
    Matrix3x3 Dm;
    Dm << 1.0, 0.2, -0.1, 0.0, 1.1, 0.15, 0.0, 0.0, 0.9;
    const Matrix3x3 Dm_inv = Dm.inverse();

    // Build an arbitrary proper rotation R
    Eigen::AngleAxis<Float> aa(0.73, Vector3(0.3, -0.7, 0.65).normalized());
    const Matrix3x3         R = aa.toRotationMatrix();

    std::vector<SNK1TetCase> cases;
    auto                     add = [&](const Matrix3x3& F, Float mu, Float lam)
    { cases.push_back({F, Dm_inv, mu, lam, 0.0025}); };

    // 0: rest pose
    add(Matrix3x3::Identity(), 3e4, 1.2e5);
    // 1: pure rotation
    add(R, 3e4, 1.2e5);
    // 2: small elastic stretch + rotation
    add(R
            * (Matrix3x3::Identity()
               + 0.01
                     * (Matrix3x3() << 1.2, -0.4, 0.3, 0.5, -0.8, 0.2, -0.1, 0.6, 0.4)
                           .finished()),
        3e4,
        1.2e5);
    // 3: moderate compression (negative twist/flip modes)
    add(R * Vector3(0.75, 0.88, 1.12).asDiagonal(), 5e4, 8e5);
    // 4: large anisotropic shear & stretch
    add(R * (Matrix3x3() << 1.8, 0.5, -0.2, -0.3, 0.65, 0.4, 0.1, -0.25, 1.3).finished(), 1e5, 2e6);
    // 5: repeated singular values (exact degeneracy)
    add(R * Vector3(1.3, 1.3, 0.7).asDiagonal(), 4e4, 3e5);
    // 6: inverted tetrahedron (det < 0, tests smallest singular value sign flip)
    add(R * Vector3(1.2, 0.85, -0.45).asDiagonal(), 3e4, 1.5e5);
    // 7: deeply inverted tetrahedron (triggers stretch EVD fallback too)
    add(R * Vector3(0.9, 0.6, -1.4).asDiagonal(), 3e4, 1.5e5);
    // 8: near-singular F (triggers snk1_qr_svd_fallback)
    add(R * Vector3(1.5, 0.8, 1e-6).asDiagonal(), 3e4, 1.5e5);
    // 9: singular / collapsed F (triggers snk1_qr_svd_fallback)
    add(R * Vector3(1.1, 0.9, 0.0).asDiagonal(), 3e4, 1.5e5);
    // 10: zero moduli
    add(R * Vector3(1.2, 0.9, 0.8).asDiagonal(), 0.0, 0.0);

    const int Count = static_cast<int>(cases.size());
    uipc::backend::cuda_tool::DeviceBuffer<SNK1TetCase> cases_d(Count);
    cases_d.view().copy_from(cases.data());
    uipc::backend::cuda_tool::DeviceBuffer<Float> hf_d(Count * 144), hr_d(Count * 144);
    eval_snk1_fast_vs_ref_kernel<<<1, 32>>>(
        cases_d.cview().data(), Count, hf_d.view().data(), hr_d.view().data());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());

    std::vector<Float> hf(Count * 144), hr(Count * 144);
    hf_d.view().copy_to(hf.data());
    hr_d.view().copy_to(hr.data());

    for(int c = 0; c < Count; ++c)
    {
        Float max_err = 0.0, scale = 0.0;
        for(int i = 0; i < 144; ++i)
        {
            REQUIRE(std::isfinite(hf[c * 144 + i]));
            max_err = std::max(max_err, std::abs(hf[c * 144 + i] - hr[c * 144 + i]));
            scale = std::max(scale, std::abs(hr[c * 144 + i]));
        }
        INFO("snk1 fast SVD case=" << c << " max_err=" << max_err << " scale=" << scale);
        REQUIRE(max_err <= 1e-11 * (1.0 + scale));
    }
}
