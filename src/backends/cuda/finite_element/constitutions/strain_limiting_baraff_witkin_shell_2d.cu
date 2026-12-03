/*
 * NVIDIA contributions: assembly and line-search energy launches on the
 * provided stream.
 *
 * The NVIDIA notice applies to the contributions described above, not to the
 * pre-existing libuipc or other contributors' code.
 */

/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <finite_element/constitutions/shell_diff_reporter.h>
#include <finite_element/codim_2d_constitution.h>
#include <finite_element/constitutions/strain_limiting_baraff_witkin_shell_2d.h>
#include <kernel_cout.h>
#include <cuda_tool/cuda_tool.h>
#include <Eigen/Dense>
#include <utils/codim_thickness.h>
#include <utils/matrix_assembler.h>
#include <utils/make_spd.h>
#include <sim_engine.h>

namespace uipc::backend::cuda
{
namespace
{
    namespace BWS   = sym::strainlimiting_baraff_witkin_shell_2d;
    namespace eigen = cuda_tool::eigen;

    constexpr SizeT StencilSize     = 3;
    constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    __global__ void StrainLimitingBaraffWitkinShell2D_do_init_kernel(
        cuda_tool::CBufferView<Vector3i> indices,
        cuda_tool::CBufferView<Vector3>  x_bars,
        cuda_tool::BufferView<Matrix2x2> inv_Bs,
        int                              n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector3i tri = indices(I);
        Matrix2x2 Dm = BWS::Dm2x2(x_bars(tri(0)), x_bars(tri(1)), x_bars(tri(2)));
        inv_Bs(I) = eigen::inverse(Dm);
    }

    __global__ void StrainLimitingBaraffWitkinShell2D_do_compute_energy_kernel(
        cuda_tool::CBufferView<Float>     mus,
        cuda_tool::CBufferView<Float>     lambdas,
        cuda_tool::CBufferView<Float>     stretch_bs,
        cuda_tool::CBufferView<Float>     strain_rates,
        cuda_tool::CBufferView<Float>     rest_areas,
        cuda_tool::CBufferView<Float>     thicknesses,
        cuda_tool::BufferView<Float>      energies,
        cuda_tool::CBufferView<Vector3i>  indices,
        cuda_tool::CBufferView<Vector3>   xs,
        cuda_tool::CBufferView<Matrix2x2> IBs,
        Float                             dt,
        int                               n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector9  X;
        Vector3i idx = indices(I);
        for(int i = 0; i < 3; ++i)
            X.segment<3>(3 * i) = xs(idx(i));

        const Matrix2x2& IB = IBs(I);

        Float lambda      = lambdas(I);
        Float mu          = mus(I);
        Float strain_rate = strain_rates(I);
        Float rest_area   = rest_areas(I);

        Matrix<Float, 3, 2> Ds =
            BWS::Ds3x2(X.segment<3>(0), X.segment<3>(3), X.segment<3>(6));
        Matrix<Float, 3, 2> F = Ds * IB;

        Vector2 anisotropic_a = Vector2(1, 0);
        Vector2 anisotropic_b = Vector2(0, 1);

        // Membrane element weight is the triangle AREA (not volume): the
        // stiffness attributes carry their own thickness conventions
        // (stretch uses full thickness 2r; shear is thickness-independent).
        Float V = rest_area;

        Float E = BWS::E(F, anisotropic_a, anisotropic_b, lambda, stretch_bs(I), mu, strain_rate);
        energies(I) = E * V * dt * dt;
    }

    template <bool ProjectHessian>
    __global__ void StrainLimitingBaraffWitkinShell2D_do_compute_gradient_hessian_kernel(
        cuda_tool::CBufferView<Float>          mus,
        cuda_tool::CBufferView<Float>          lambdas,
        cuda_tool::CBufferView<Float>          stretch_bs,
        cuda_tool::CBufferView<Float>          strainRates,
        cuda_tool::CBufferView<Vector3i>       indices,
        cuda_tool::CBufferView<Vector3>        xs,
        cuda_tool::CBufferView<Float>          thicknesses,
        cuda_tool::DoubletVectorView<Float, 3> G3s,
        cuda_tool::TripletMatrixView<Float, 3> H3x3s,
        cuda_tool::CBufferView<Float>          rest_areas,
        Float                                  dt,
        cuda_tool::CBufferView<Matrix2x2>      IBs,
        SizeT                                  half_hessian_size,
        bool                                   gradient_only,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        const Vector3i idx = indices(I);
        const Vector3  x0  = xs(idx(0));
        const Vector3  x1  = xs(idx(1));
        const Vector3  x2  = xs(idx(2));

        const Matrix2x2& IB = IBs(I);

        const Float stretchA    = lambdas(I);
        const Float stretchB    = stretch_bs(I);
        const Float shearS      = mus(I);
        const Float strain_rate = strainRates(I);
        const Float Vdt2        = rest_areas(I) * dt * dt;

        const Vector3 e1 = x1 - x0;
        const Vector3 e2 = x2 - x0;
        const Float   d0 = IB(0, 0);
        const Float   d1 = IB(1, 0);
        const Float   d2 = IB(0, 1);
        const Float   d3 = IB(1, 1);
        const Vector3 fu = d0 * e1 + d1 * e2;
        const Vector3 fv = d2 * e1 + d3 * e2;

        const Float bu[3] = {-(d0 + d1), d0, d1};
        const Float bv[3] = {-(d2 + d3), d2, d3};

        const Float fu_sq = fu.squaredNorm();
        const Float fv_sq = fv.squaredNorm();
        const Float I5u   = fu_sq > Float(1e-12) ? fu_sq : Float(1e-12);
        const Float I5v   = fv_sq > Float(1e-12) ? fv_sq : Float(1e-12);
        const Float sqrtU = sqrt(I5u);
        const Float sqrtV = sqrt(I5v);
        const Float invU  = Float(1) / sqrtU;
        const Float invV  = Float(1) / sqrtV;
        const Float I6    = fu.dot(fv);

        Float ucoeff = Float(1) - invU;
        if(I5u > Float(1))
            ucoeff += Float(1.5) * strain_rate * (sqrtU + invU - Float(2));
        Float vcoeff = Float(1) - invV;
        if(I5v > Float(1))
            vcoeff += Float(1.5) * strain_rate * (sqrtV + invV - Float(2));

        const Float shear2I6 = Float(2) * shearS * I6;
        const Vector3 dEdF_u = Vdt2 * (Float(2) * stretchA * ucoeff * fu + shear2I6 * fv);
        const Vector3 dEdF_v = Vdt2 * (Float(2) * stretchB * vcoeff * fv + shear2I6 * fu);

        DoubletVectorAssembler DVA{G3s};
#pragma unroll
        for(int a = 0; a < 3; ++a)
            DVA(I * StencilSize + a).write(idx(a), bu[a] * dEdF_u + bv[a] * dEdF_v);

        if(gradient_only)
            return;

        if constexpr(ProjectHessian)
        {
            // Exploit the Kronecker structure dF/dX = [bu; bv] (x) I3 and the
            // rank-structured 3x3 blocks of ddEddF to avoid materializing
            // Matrix<6,9>, four Matrix6x6s, and Matrix9x9.
            const Float c0 = (sqrtU > Float(1)) ?
                                 ((sqrtU - Float(1))
                                  * (Float(3) * sqrtU * strain_rate
                                     - Float(3) * strain_rate + Float(2)))
                                     * invU :
                                 Float(0);
            const Float c1 = (sqrtV > Float(1)) ?
                                 ((sqrtV - Float(1))
                                  * (Float(3) * sqrtV * strain_rate
                                     - Float(3) * strain_rate + Float(2)))
                                     * invV :
                                 Float(0);

            const Float uCoeff =
                (sqrtU > Float(1)) ?
                    (Float(3) * I5u * strain_rate - Float(3) * strain_rate + Float(2)) * invU :
                    Float(2);
            const Float vCoeff =
                (sqrtV > Float(1)) ?
                    (Float(3) * I5v * strain_rate - Float(3) * strain_rate + Float(2)) * invV :
                    Float(2);

            const Vector3 fu_hat = fu.normalized();
            const Vector3 fv_hat = fv.normalized();

            const Float signI6 = (I6 >= Float(0)) ? Float(1) : Float(-1);
            const Float I2     = fu_sq + fv_sq;
            const Float lambda0 =
                Float(0.5) * (I2 + sqrt(I2 * I2 + Float(12) * I6 * I6));
            Vector3 q0u = I6 * fu + lambda0 * fv;
            Vector3 q0v = I6 * fv + lambda0 * fu;
            const Float inv_q = Float(1) / sqrt(q0u.squaredNorm() + q0v.squaredNorm());
            q0u *= inv_q;
            q0v *= inv_q;

            const Vector3 tv       = Float(0.5) * (q0u + signI6 * q0v);
            const Float   normTq   = Float(2) * tv.squaredNorm();
            const Float   sh_scale = Float(2) * Vdt2 * shearS;
            const Float   alpha    = fabs(I6) * sh_scale;
            const Float   beta     = lambda0 * sh_scale;
            const Float   gamma    = alpha / normTq;

            const Matrix3x3 ttT = tv * tv.transpose();
            const Float     stA = Vdt2 * stretchA;
            const Float     stB = Vdt2 * stretchB;

            Matrix3x3 A00 = (stA * uCoeff) * (fu_hat * fu_hat.transpose())
                            - gamma * ttT + beta * (q0u * q0u.transpose());
            A00.diagonal().array() += stA * c0 + Float(0.5) * alpha;

            Matrix3x3 A11 = (stB * vCoeff) * (fv_hat * fv_hat.transpose())
                            - gamma * ttT + beta * (q0v * q0v.transpose());
            A11.diagonal().array() += stB * c1 + Float(0.5) * alpha;

            Matrix3x3 A01 = -(signI6 * gamma) * ttT + beta * (q0u * q0v.transpose());
            A01.diagonal().array() += Float(0.5) * signI6 * alpha;

            const Matrix3x3 A01T = A01.transpose();

            SizeT slot = I * half_hessian_size;
#pragma unroll
            for(int a = 0; a < 3; ++a)
            {
#pragma unroll
                for(int b = a; b < 3; ++b)
                {
                    const Matrix3x3 Hab =
                        (bu[a] * bu[b]) * A00 + (bv[a] * bv[b]) * A11
                        + (bu[a] * bv[b]) * A01 + (bv[a] * bu[b]) * A01T;
                    const IndexT va = idx(a);
                    const IndexT vb = idx(b);
                    if(va <= vb)
                        H3x3s(slot++).write(va, vb, Hab);
                    else
                        H3x3s(slot++).write(vb, va, Hab.transpose());
                }
            }
            return;
        }

        Matrix<Float, 3, 2> F;
        F.col(0)         = fu;
        F.col(1)         = fv;
        auto      dFdx   = BWS::dFdX(IB);
        Matrix6x6 ddEddF = shell_diff::bw_exact_stress_hessian(
            F, Vector4{stretchA, shearS, stretchB, strain_rate});
        ddEddF *= Vdt2;
        Matrix9x9              H = dFdx.transpose() * ddEddF * dFdx;
        TripletMatrixAssembler TMA{H3x3s};
        TMA.half_block<StencilSize>(I * half_hessian_size).write(idx, H);
    }
}  // namespace

class StrainLimitingBaraffWitkinShell2D final : public Codim2DConstitution
{
  public:
    // Constitution UID by libuipc specification
    static constexpr U64   ConstitutionUID = 819;
    static constexpr SizeT StencilSize     = 3;
    static constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    using Codim2DConstitution::Codim2DConstitution;

    vector<Float> h_mus;
    vector<Float> h_lambdas;
    vector<Float> h_stretch_bs;
    vector<Float> h_strain_rates;

    cuda_tool::DeviceBuffer<Float>     mus;
    cuda_tool::DeviceBuffer<Float>     lambdas;
    cuda_tool::DeviceBuffer<Float>     stretch_bs;
    cuda_tool::DeviceBuffer<Float>     strain_rates;
    cuda_tool::DeviceBuffer<Matrix2x2> inv_B_matrices;

    SimSystemSlot<FiniteElementMethod> fem;


    virtual U64 get_uid() const noexcept override { return ConstitutionUID; }

    virtual void do_build(BuildInfo& info) override
    {
        fem = require<FiniteElementMethod>();
    }

    virtual void do_init(FiniteElementMethod::FilteredInfo& info) override
    {
        using ForEachInfo = FiniteElementMethod::ForEachInfo;

        auto geo_slots = world().scene().geometries();

        auto N = info.primitive_count();

        h_mus.resize(N);
        h_lambdas.resize(N);
        h_stretch_bs.resize(N);
        h_strain_rates.resize(N);

        info.for_each(
            geo_slots,
            [](geometry::SimplicialComplex& sc) -> auto
            {
                auto lambda = sc.triangles().find<Float>("lambda");
                auto mu     = sc.triangles().find<Float>("mu");
                auto stretch_b = sc.triangles().find<Float>("stretch_stiffness_b");
                // Legacy scenes and the shared-stretch API keep following lambda.
                // Do not materialize the fallback as an independent attribute.
                auto stretch_b_view = stretch_b ? stretch_b->view() : lambda->view();

                // strain_rate is user-settable via the constitution's apply_to;
                // scenes saved before it existed default to the legacy 100.
                auto strain_rate = sc.triangles().find<Float>("strain_rate");
                if(!strain_rate)
                {
                    strain_rate = sc.triangles().create<Float>("strain_rate");
                    for(auto& v : geometry::view(*strain_rate))
                        v = 100.0;
                }

                return zip(
                    lambda->view(), stretch_b_view, mu->view(), strain_rate->view());
            },
            [&](const ForEachInfo& I, auto lambda_mu_strain_rate)
            {
                auto vI = I.global_index();

                auto&& [lambda, stretch_b, mu, strain_rate] = lambda_mu_strain_rate;

                h_lambdas[vI]      = lambda;
                h_stretch_bs[vI]   = stretch_b;
                h_mus[vI]          = mu;
                h_strain_rates[vI] = strain_rate;
            });

        mus.resize(N);
        mus.view().copy_from(h_mus.data());

        lambdas.resize(N);
        lambdas.view().copy_from(h_lambdas.data());

        stretch_bs.resize(N);
        stretch_bs.view().copy_from(h_stretch_bs.data());

        strain_rates.resize(N);
        strain_rates.view().copy_from(h_strain_rates.data());

        auto& cinfo       = info.constitution_info();
        auto  prim_offset = cinfo.primitive_offset;
        auto  prim_count  = cinfo.primitive_count;

        auto prims  = fem->codim_2ds().subview(prim_offset, prim_count);
        auto x_bars = fem->x_bars();

        inv_B_matrices.resize(N);

        // Precompute inverse of rest shape matrix for each triangle
        auto k = StrainLimitingBaraffWitkinShell2D_do_init_kernel;
        int  n = (int)prims.size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, nullptr>>>(
                prims.cview(), x_bars.cview(), inv_B_matrices.view(), n);
        }
    }

    virtual void do_report_extent(ReportExtentInfo& info)
    {
        info.energy_count(h_mus.size());
        info.gradient_count(h_mus.size() * StencilSize);

        if(info.gradient_only())
            return;

        info.hessian_count(h_mus.size() * HalfHessianSize);
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        auto k = StrainLimitingBaraffWitkinShell2D_do_compute_energy_kernel;
        int  n = (int)info.indices().size();
        if(n > 0)
        {
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                mus.cview(),
                lambdas.cview(),
                stretch_bs.cview(),
                strain_rates.cview(),
                info.rest_areas(),
                info.thicknesses(),
                info.energies(),
                info.indices(),
                info.xs(),
                inv_B_matrices.cview(),
                info.dt(),
                n);
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        auto k =
            engine().is_backward() ?
                StrainLimitingBaraffWitkinShell2D_do_compute_gradient_hessian_kernel<false> :
                StrainLimitingBaraffWitkinShell2D_do_compute_gradient_hessian_kernel<true>;
        int n = (int)info.indices().size();
        if(n > 0)
        {
            constexpr int BlockSize = 64;
            k<<<(n + BlockSize - 1) / BlockSize, BlockSize, 0, info.stream()>>>(
                mus.cview(),
                lambdas.cview(),
                stretch_bs.cview(),
                strain_rates.cview(),
                info.indices(),
                info.xs(),
                info.thicknesses(),
                info.gradients(),
                info.hessians(),
                info.rest_areas(),
                info.dt(),
                inv_B_matrices.cview(),
                HalfHessianSize,
                info.gradient_only(),
                n);
        }
    }
};

REGISTER_SIM_SYSTEM(StrainLimitingBaraffWitkinShell2D);
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
class DiffStrainLimitingBaraffWitkinShell2D final
    : public ShellDiffReporter<StrainLimitingBaraffWitkinShell2D, shell_diff::Model::StrainLimitingBaraffWitkin>
{
  public:
    using Base =
        ShellDiffReporter<StrainLimitingBaraffWitkinShell2D, shell_diff::Model::StrainLimitingBaraffWitkin>;
    using Base::Base;
};
REGISTER_SIM_SYSTEM(DiffStrainLimitingBaraffWitkinShell2D);
}  // namespace uipc::backend::cuda
