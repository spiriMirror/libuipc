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

#include <algorithm>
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
        Vector9  X;
        Vector3i idx = indices(I);
        for(int i = 0; i < 3; ++i)
            X.segment<3>(3 * i) = xs(idx(i));

        const Matrix2x2& IB = IBs(I);

        Float lambda      = lambdas(I);
        Float mu          = mus(I);
        Float strain_rate = strainRates(I);
        Float rest_area   = rest_areas(I);

        Matrix<Float, 3, 2> Ds =
            BWS::Ds3x2(X.segment<3>(0), X.segment<3>(3), X.segment<3>(6));
        Matrix<Float, 3, 2> F = Ds * IB;

        // Membrane element weight is the triangle AREA (not volume): the
        // stiffness attributes carry their own thickness conventions
        // (stretch uses full thickness 2r; shear is thickness-independent).
        Float Vdt2 = rest_area * dt * dt;

        // Vertex shape gradients: g1 = (IB(0,0), IB(0,1)), g2 = (IB(1,0), IB(1,1)), g0 = -(g1+g2)
        const Float d0     = IB(0, 0);
        const Float d1     = IB(1, 0);
        const Float d2     = IB(0, 1);
        const Float d3     = IB(1, 1);
        const Float g_u[3] = {-(d0 + d1), d0, d1};
        const Float g_v[3] = {-(d2 + d3), d2, d3};

        if constexpr(ProjectHessian)
        {
            Matrix<Float, 3, 2> dEdF;
            Matrix3x3           D00, D11, D01;
            BWS::d2EdF2_canonical(
                dEdF, D00, D11, D01, F, lambda, stretch_bs(I), mu, strain_rate, !gradient_only);

            const Vector3          p0 = dEdF.col(0) * Vdt2;
            const Vector3          p1 = dEdF.col(1) * Vdt2;
            DoubletVectorAssembler DVA{G3s};
#pragma unroll
            for(int v = 0; v < 3; ++v)
                DVA(I * StencilSize + v).write(idx(v), g_u[v] * p0 + g_v[v] * p1);

            if(gradient_only)
                return;

            D00 *= Vdt2;
            D11 *= Vdt2;
            D01 *= Vdt2;
            const Matrix3x3 D10 = D01.transpose();

            // Pick pivot vertex with largest ||g_v||^2 for zero-sum block recovery
            int   pivot   = 0;
            Float max_sqn = g_u[0] * g_u[0] + g_v[0] * g_v[0];
#pragma unroll
            for(int v = 1; v < 3; ++v)
            {
                const Float sqn = g_u[v] * g_u[v] + g_v[v] * g_v[v];
                if(sqn > max_sqn)
                {
                    max_sqn = sqn;
                    pivot   = v;
                }
            }
            const int o0 = (pivot == 0) ? 1 : 0;
            const int o1 = (pivot <= 1) ? 2 : 1;

            auto write_block = [&](int a, int b, const Matrix3x3& H_ab)
            {
                const int lo   = min(a, b);
                const int hi   = max(a, b);
                const int slot = I * half_hessian_size + lo * (5 - lo) / 2 + hi;
                const int ia   = idx(a);
                const int ib   = idx(b);
                if(ia < ib || (ia == ib && a <= b))
                    H3x3s(slot).write(ia, ib, H_ab);
                else
                    H3x3s(slot).write(ib, ia, H_ab.transpose());
            };

            auto eval_block = [&](int r, int s) -> Matrix3x3
            {
                return (g_u[r] * g_u[s]) * D00 + (g_u[r] * g_v[s]) * D01
                       + (g_v[r] * g_u[s]) * D10 + (g_v[r] * g_v[s]) * D11;
            };

            const Matrix3x3 H00 = eval_block(o0, o0);
            const Matrix3x3 H01 = eval_block(o0, o1);
            const Matrix3x3 H11 = eval_block(o1, o1);
            const Matrix3x3 Hp0 = -(H00 + H01.transpose());
            const Matrix3x3 Hp1 = -(H01 + H11);
            const Matrix3x3 Hpp = -(Hp0 + Hp1);

            write_block(o0, o0, H00);
            write_block(o0, o1, H01);
            write_block(o1, o1, H11);
            write_block(pivot, o0, Hp0);
            write_block(pivot, o1, Hp1);
            write_block(pivot, pivot, Hpp);
            return;
        }
        else
        {
            Vector2 anisotropic_a = Vector2(1, 0);
            Vector2 anisotropic_b = Vector2(0, 1);

            auto dFdx = BWS::dFdX(IB);

            Matrix<Float, 3, 2> dEdF;
            BWS::dEdF(dEdF, F, anisotropic_a, anisotropic_b, lambda, stretch_bs(I), mu, strain_rate);

            auto    VecdEdF = BWS::flatten(dEdF);
            Vector9 G       = dFdx.transpose() * VecdEdF;
            G *= Vdt2;
            DoubletVectorAssembler DVA{G3s};
            DVA.segment<StencilSize>(I * StencilSize).write(idx, G);

            if(gradient_only)
                return;

            Matrix6x6 ddEddF = shell_diff::bw_exact_stress_hessian(
                F, Vector4{lambda, mu, stretch_bs(I), strain_rate});
            ddEddF *= Vdt2;

            Matrix9x9 H = dFdx.transpose() * ddEddF * dFdx;

            TripletMatrixAssembler TMA{H3x3s};
            TMA.half_block<StencilSize>(I * half_hessian_size).write(idx, H);
        }
    }

    int cached_bw_sm_count()
    {
        static thread_local int cached_device = -1;
        static thread_local int cached_sms    = 0;
        int                     device        = 0;
        CUDA_TOOL_CHECK(cudaGetDevice(&device));
        if(device != cached_device || cached_sms <= 0)
        {
            CUDA_TOOL_CHECK(cudaDeviceGetAttribute(
                &cached_sms, cudaDevAttrMultiProcessorCount, device));
            cached_device = device;
        }
        return cached_sms;
    }

    int spread_bw_block_dim(int n, int default_block)
    {
        const int target_blocks = 2 * cached_bw_sm_count();
        if(n <= 0 || target_blocks <= 0 || default_block <= 32)
            return default_block;
        if((n + default_block - 1) / default_block >= target_blocks)
            return default_block;
        const int per_block = (n + target_blocks - 1) / target_blocks;
        const int rounded   = ((per_block + 31) / 32) * 32;
        return std::clamp(rounded, 32, default_block);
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
            CUDA_TOOL_CHECK(cudaGetLastError());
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
            const int bd = spread_bw_block_dim(n, cuda_tool::best_block_dim(k));
            const int grid = (n + bd - 1) / bd;
            k<<<grid, bd, 0, info.stream()>>>(mus.cview(),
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
            CUDA_TOOL_CHECK(cudaGetLastError());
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
            const int bd = spread_bw_block_dim(n, cuda_tool::best_block_dim(k));
            const int grid = (n + bd - 1) / bd;
            k<<<grid, bd, 0, info.stream()>>>(mus.cview(),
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
            CUDA_TOOL_CHECK(cudaGetLastError());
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
