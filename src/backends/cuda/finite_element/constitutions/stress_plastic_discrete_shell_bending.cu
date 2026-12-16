/*
 * NVIDIA contributions: shared-workspace PSD projection, material derivative
 * reuse and gradient-only evaluation paths; launches on the provided stream
 * for the prelaunched FEM assembly and the line-search energy.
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

#include <utils/material_gradient_hessian_launch.h>
#include <finite_element/finite_element_extra_constitution.h>
#include <finite_element/finite_element_method.h>
#include <time_integrator/time_integrator.h>
#include <uipc/builtin/attribute_name.h>
#include <finite_element/constitutions/stress_plastic_discrete_shell_bending_function.h>
#include <finite_element/constitutions/plastic_bending_adjoint.h>
#include <sim_engine.h>
#include <utils/fixed_bank_soa_evd.h>
#include <utils/four_vertex_translation_free_spd.h>
#include <utils/matrix_assembler.h>
#include <utils/dump_utils.h>
#include <algorithm>

namespace uipc::backend::cuda
{
namespace
{
    struct Vector2iHash
    {
        size_t operator()(const Vector2i& v) const
        {
            size_t front = v[0];
            size_t end   = v[1];
            return front << 32 | end;
        }
    };

    struct StencilRecord
    {
        Vector4i stencil;
        Float    bending_stiffness = 0.0;
        Float    yield_stress      = 0.0;
        Float    hardening_modulus = 0.0;
        Vector3i diff_parameters   = -Vector3i::Ones();
    };

    bool stencil_less(const Vector4i& a, const Vector4i& b)
    {
        for(int i = 0; i < 4; ++i)
        {
            if(a[i] != b[i])
                return a[i] < b[i];
        }

        return false;
    }

    namespace SPDSB = sym::stress_plastic_discrete_shell_bending;

    constexpr SizeT StencilSize     = 4;
    constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    __global__ void StressPlasticDiscreteShellBending_do_compute_energy_kernel(
        cuda_tool::BufferView<Vector4i> stencils,
        cuda_tool::BufferView<Float>    bending_stiffnesses,
        cuda_tool::BufferView<Float>    theta_bars,
        cuda_tool::BufferView<Float>    yield_stresses,
        cuda_tool::BufferView<Float>    h_bars,
        cuda_tool::BufferView<Float>    V_bars,
        cuda_tool::BufferView<Float>    L0s,
        cuda_tool::CBufferView<Vector3> xs,
        cuda_tool::BufferView<Float>    energies,
        Float                           dt,
        int                             n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector4i stencil      = stencils(I);
        Float    kappa        = bending_stiffnesses(I);
        Float    L0           = L0s(I);
        Float    h_bar        = h_bars(I);
        Float    theta_bar    = theta_bars(I);
        Float    yield_stress = yield_stresses(I);
        Float    V_bar        = V_bars(I);

        Vector3 x0 = xs(stencil[0]);
        Vector3 x1 = xs(stencil[1]);
        Vector3 x2 = xs(stencil[2]);
        Vector3 x3 = xs(stencil[3]);

        Float E = SPDSB::E(x0, x1, x2, x3, L0, h_bar, theta_bar, kappa, yield_stress);
        energies(I) = E * V_bar * dt * dt;
    }

    template <bool GradientOnly, bool ProjectHessian = true>
    __global__ void StressPlasticDiscreteShellBending_do_compute_gradient_hessian_kernel(
        cuda_tool::BufferView<Vector4i>        stencils,
        cuda_tool::BufferView<Float>           bending_stiffnesses,
        cuda_tool::BufferView<Float>           theta_bars,
        cuda_tool::BufferView<Float>           yield_stresses,
        cuda_tool::BufferView<Float>           h_bars,
        cuda_tool::BufferView<Float>           V_bars,
        cuda_tool::BufferView<Float>           L0s,
        cuda_tool::CBufferView<Vector3>        xs,
        cuda_tool::DoubletVectorView<Float, 3> G3s,
        cuda_tool::TripletMatrixView<Float, 3> H3x3s,
        Float                                  dt,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector4i stencil      = stencils(I);
        Float    kappa        = bending_stiffnesses(I);
        Float    L0           = L0s(I);
        Float    h_bar        = h_bars(I);
        Float    theta_bar    = theta_bars(I);
        Float    yield_stress = yield_stresses(I);
        Float    V_bar        = V_bars(I);

        Vector3 x0 = xs(stencil[0]);
        Vector3 x1 = xs(stencil[1]);
        Vector3 x2 = xs(stencil[2]);
        Vector3 x3 = xs(stencil[3]);

        Float Vdt2 = V_bar * dt * dt;

        if constexpr(GradientOnly)
        {
            Vector12 G12;
            SPDSB::dEdx(G12, x0, x1, x2, x3, L0, h_bar, theta_bar, kappa, yield_stress);
            G12 *= Vdt2;
            DoubletVectorAssembler DVA{G3s};
            DVA.segment<StencilSize>(I * StencilSize).write(stencil, G12);
        }
        else
        {
            constexpr int    SharedLanePitch = 32;
            __shared__ Float shared_h[12 * 12 * SharedLanePitch];

            Vector12                             G12;
            FixedBankSoAMap<12, SharedLanePitch> H12x12(shared_h + threadIdx.x);
            SPDSB::d2Edx2(G12, H12x12, x0, x1, x2, x3, L0, h_bar, theta_bar, kappa, yield_stress);

            G12 *= Vdt2;
            DoubletVectorAssembler DVA{G3s};
            DVA.segment<StencilSize>(I * StencilSize).write(stencil, G12);

            H12x12 *= Vdt2;
            TripletMatrixAssembler TMA{H3x3s};
            if constexpr(ProjectHessian)
            {
                Vector12 eigen_values;
                selfadjoint_evd_four_vertex_translation_free_fixed_bank<SharedLanePitch>(
                    H12x12, eigen_values);
                TMA.half_block<StencilSize>(I * HalfHessianSize)
                    .write_psd_from_eigendecomposition<9>(stencil, H12x12, eigen_values);
            }
            else
                TMA.half_block<StencilSize>(I * HalfHessianSize).write_expression(stencil, H12x12);
        }
    }

    __global__ void StressPlasticDiscreteShellBendingTimeIntegrator_do_update_state_kernel(
        cuda_tool::CBufferView<Vector4i> stencils,
        cuda_tool::BufferView<Float>     theta_bars,
        cuda_tool::BufferView<Float>     yield_stresses,
        cuda_tool::CBufferView<Float>    hardening_moduli,
        cuda_tool::CBufferView<Float>    bending_stiffnesses,
        cuda_tool::CBufferView<Float>    rest_lengths,
        cuda_tool::CBufferView<Float>    h_bars,
        cuda_tool::CBufferView<Vector3>  xs,
        int                              n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector4i stencil = stencils(I);

        Vector3 x0 = xs(stencil[0]);
        Vector3 x1 = xs(stencil[1]);
        Vector3 x2 = xs(stencil[2]);
        Vector3 x3 = xs(stencil[3]);

        Float theta = 0.0;
        if(!SPDSB::safe_dihedral_angle(x0, x1, x2, x3, theta))
            return;

        Float theta_bar         = theta_bars(I);
        Float yield_stress      = yield_stresses(I);
        Float hardening         = hardening_moduli(I);
        Float bending_stiffness = bending_stiffnesses(I);
        Float L0                = rest_lengths(I);
        Float h_bar             = h_bars(I);

        if(SPDSB::update_plastic_state<Float>(
               theta, theta_bar, yield_stress, hardening, bending_stiffness, L0, h_bar))
        {
            theta_bars(I)     = theta_bar;
            yield_stresses(I) = yield_stress;
        }
    }
}  // namespace

void launch_stress_plastic_bending_gradient_hessian(const BendingGradientHessianLaunchInfo& info)
{
    int n = (int)info.stencils.size();
    if(n <= 0)
        return;

    if(info.gradient_only)
    {
        auto k = StressPlasticDiscreteShellBending_do_compute_gradient_hessian_kernel<true>;
        k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream>>>(
            info.stencils,
            info.stiffnesses,
            info.theta_bars,
            info.yield_stresses,
            info.h_bars,
            info.volumes,
            info.rest_lengths,
            info.positions,
            info.gradients,
            info.hessians,
            info.dt,
            n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    else
    {
        auto k =
            info.project_hessian ?
                StressPlasticDiscreteShellBending_do_compute_gradient_hessian_kernel<false, true> :
                StressPlasticDiscreteShellBending_do_compute_gradient_hessian_kernel<false, false>;
        constexpr int BlockSize = 32;
        k<<<(n + BlockSize - 1) / BlockSize, BlockSize, 0, info.stream>>>(
            info.stencils,
            info.stiffnesses,
            info.theta_bars,
            info.yield_stresses,
            info.h_bars,
            info.volumes,
            info.rest_lengths,
            info.positions,
            info.gradients,
            info.hessians,
            info.dt,
            n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

class StressPlasticDiscreteShellBending final : public FiniteElementExtraConstitution
{
    static constexpr U64   StressPlasticDiscreteShellBendingUID = 32;
    static constexpr SizeT StencilSize                          = 4;
    static constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;
    using Base = FiniteElementExtraConstitution;

  public:
    using Base::Base;
    U64 get_uid() const noexcept override
    {
        return StressPlasticDiscreteShellBendingUID;
    }

    class InitInfo
    {
      public:
        bool        valid_bending() const { return oppo_verts.size() == 2; }
        IndexT      edge_index = -1;
        set<IndexT> oppo_verts;
    };

    vector<Vector4i> h_stencils;
    vector<Float>    h_bending_stiffness;
    vector<Float>    h_rest_lengths;
    vector<Float>    h_h_bars;
    vector<Float>    h_theta_bars;
    vector<Float>    h_yield_stresses;
    vector<Float>    h_hardening_moduli;
    vector<Float>    h_V_bars;
    vector<Vector3i> h_diff_parameters;

    cuda_tool::DeviceBuffer<Vector4i> stencils;
    cuda_tool::DeviceBuffer<Float>    bending_stiffnesses;
    cuda_tool::DeviceBuffer<Float>    rest_lengths;
    cuda_tool::DeviceBuffer<Float>    h_bars;
    cuda_tool::DeviceBuffer<Float>    theta_bars;
    cuda_tool::DeviceBuffer<Float>    yield_stresses;
    cuda_tool::DeviceBuffer<Float>    hardening_moduli;
    cuda_tool::DeviceBuffer<Float>    V_bars;

    auto& yield_values() noexcept { return yield_stresses; }

    virtual void do_build(BuildInfo& info) override {}

    virtual void do_init(FilteredInfo& info) override
    {
        namespace SPDSB = sym::stress_plastic_discrete_shell_bending;

        using ForEachInfo = FiniteElementMethod::ForEachInfo;
        auto geo_slots    = world().scene().geometries();

        vector<StencilRecord> stencil_records;
        const bool            differentiable = engine().has_diff_system();

        info.for_each(
            geo_slots,
            [&](const ForEachInfo& I, geometry::SimplicialComplex& sc)
            {
                unordered_map<Vector2i, InitInfo, Vector2iHash> stencil_map;

                auto vertex_offset =
                    sc.meta().find<IndexT>(builtin::backend_fem_vertex_offset);
                UIPC_ASSERT(vertex_offset, "Vertex offset not found, why?");
                auto vertex_offset_v = vertex_offset->view().front();

                auto edges = sc.edges().topo().view();
                for(auto&& [i, e] : enumerate(edges))
                {
                    Vector2i E = e;
                    std::sort(E.begin(), E.end());
                    stencil_map[E].edge_index = i;
                }

                auto triangles = sc.triangles().topo().view();
                for(auto&& t : triangles)
                {
                    Vector3i T = t;
                    std::sort(T.begin(), T.end());

                    Vector2i E01 = {T[0], T[1]};
                    Vector2i E02 = {T[0], T[2]};
                    Vector2i E12 = {T[1], T[2]};

                    stencil_map[E01].oppo_verts.insert(T[2]);
                    stencil_map[E02].oppo_verts.insert(T[1]);
                    stencil_map[E12].oppo_verts.insert(T[0]);
                }

                auto bending_stiffnesses = sc.edges().find<Float>("bending_stiffness");
                auto yield_stresses = sc.edges().find<Float>("bending_yield_stress");
                auto hardening_moduli = sc.edges().find<Float>("bending_hardening_modulus");
                UIPC_ASSERT(bending_stiffnesses, "Bending stiffness not found, why?");
                UIPC_ASSERT(yield_stresses, "Yield stress not found, why?");
                UIPC_ASSERT(hardening_moduli, "Hardening modulus not found, why?");

                auto bs_view = bending_stiffnesses->view();
                auto ys_view = yield_stresses->view();
                auto hm_view = hardening_moduli->view();

                for(auto&& [E, stencil_info] : stencil_map)
                {
                    if(!stencil_info.valid_bending())
                        continue;

                    Vector4i stencil{*stencil_info.oppo_verts.begin(),
                                     E(0),
                                     E(1),
                                     *stencil_info.oppo_verts.rbegin()};

                    Vector3i diff_parameters = -Vector3i::Ones();
                    if(differentiable)
                    {
                        constexpr const char* names[] = {"diff/bending_stiffness",
                                                         "diff/bending_yield_stress",
                                                         "diff/bending_hardening_modulus"};
                        for(int p = 0; p < 3; ++p)
                            if(const auto attr = sc.edges().find<IndexT>(names[p]))
                                diff_parameters(p) = attr->view()[stencil_info.edge_index];
                    }
                    stencil_records.push_back(StencilRecord{
                        .stencil           = stencil.array() + vertex_offset_v,
                        .bending_stiffness = bs_view[stencil_info.edge_index],
                        .yield_stress      = ys_view[stencil_info.edge_index],
                        .hardening_modulus = hm_view[stencil_info.edge_index],
                        .diff_parameters   = diff_parameters,
                    });
                }
            });

        std::ranges::sort(stencil_records,
                          [](const StencilRecord& a, const StencilRecord& b)
                          { return stencil_less(a.stencil, b.stencil); });

        h_stencils.resize(stencil_records.size());
        h_bending_stiffness.resize(stencil_records.size());
        h_yield_stresses.resize(stencil_records.size());
        h_hardening_moduli.resize(stencil_records.size());
        if(differentiable)
            h_diff_parameters.resize(stencil_records.size());
        for(auto&& [i, record] : enumerate(stencil_records))
        {
            h_stencils[i]          = record.stencil;
            h_bending_stiffness[i] = record.bending_stiffness;
            h_yield_stresses[i]    = record.yield_stress;
            h_hardening_moduli[i]  = record.hardening_modulus;
            if(differentiable)
                h_diff_parameters[i] = record.diff_parameters;
        }

        auto x_bars      = info.rest_positions();
        auto thicknesses = info.thicknesses();
        h_rest_lengths.resize(h_stencils.size());
        h_h_bars.resize(h_stencils.size());
        h_theta_bars.resize(h_stencils.size());
        h_V_bars.resize(h_stencils.size());

        for(auto&& [i, stencil] : enumerate(h_stencils))
        {
            Vector3 X0         = x_bars[stencil[0]];
            Vector3 X1         = x_bars[stencil[1]];
            Vector3 X2         = x_bars[stencil[2]];
            Vector3 X3         = x_bars[stencil[3]];
            Float   thickness0 = thicknesses[stencil[0]];
            Float   thickness1 = thicknesses[stencil[1]];
            Float   thickness2 = thicknesses[stencil[2]];
            Float   thickness3 = thicknesses[stencil[3]];

            Float L0, V_bar, h_bar, theta_bar;
            SPDSB::compute_constants(
                L0, h_bar, theta_bar, V_bar, X0, X1, X2, X3, thickness0, thickness1, thickness2, thickness3);

            h_rest_lengths[i] = L0;
            h_h_bars[i]       = h_bar;
            h_theta_bars[i]   = theta_bar;
            h_V_bars[i]       = V_bar;
        }

        stencils.resize(h_stencils.size());
        stencils.view().copy_from(h_stencils.data());

        bending_stiffnesses.resize(h_bending_stiffness.size());
        bending_stiffnesses.view().copy_from(h_bending_stiffness.data());

        rest_lengths.resize(h_rest_lengths.size());
        rest_lengths.view().copy_from(h_rest_lengths.data());

        h_bars.resize(h_h_bars.size());
        h_bars.view().copy_from(h_h_bars.data());

        theta_bars.resize(h_theta_bars.size());
        theta_bars.view().copy_from(h_theta_bars.data());

        yield_stresses.resize(h_yield_stresses.size());
        yield_stresses.view().copy_from(h_yield_stresses.data());

        hardening_moduli.resize(h_hardening_moduli.size());
        hardening_moduli.view().copy_from(h_hardening_moduli.data());

        V_bars.resize(h_V_bars.size());
        V_bars.view().copy_from(h_V_bars.data());
    }

    virtual void do_report_extent(ReportExtentInfo& info) override
    {
        info.energy_count(stencils.size());
        info.gradient_count(stencils.size() * StencilSize);

        if(info.gradient_only())
            return;

        info.hessian_count(stencils.size() * HalfHessianSize);
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        auto k = StressPlasticDiscreteShellBending_do_compute_energy_kernel;
        int  n = (int)info.energies().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                stencils.view(),
                bending_stiffnesses.view(),
                theta_bars.view(),
                yield_stresses.view(),
                h_bars.view(),
                V_bars.view(),
                rest_lengths.view(),
                info.xs(),
                info.energies(),
                info.dt(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        launch_stress_plastic_bending_gradient_hessian(
            BendingGradientHessianLaunchInfo{stencils.view(),
                                             bending_stiffnesses.view(),
                                             theta_bars.view(),
                                             h_bars.view(),
                                             V_bars.view(),
                                             rest_lengths.view(),
                                             info.xs(),
                                             info.gradients(),
                                             info.hessians(),
                                             info.dt(),
                                             info.gradient_only(),
                                             yield_stresses.view(),
                                             info.stream(),
                                             !engine().is_backward()});
    }
};
REGISTER_SIM_SYSTEM(StressPlasticDiscreteShellBending);

class StressPlasticBendingReplayer final
    : public plastic_bending_diff::Replayer<StressPlasticDiscreteShellBending, true>
{
  public:
    using Replayer::Replayer;
};
REGISTER_SIM_SYSTEM(StressPlasticBendingReplayer);

class StressPlasticDiscreteShellBendingTimeIntegrator final : public TimeIntegrator
{
  public:
    using TimeIntegrator::TimeIntegrator;

    SimSystemSlot<StressPlasticDiscreteShellBending> spdsb;
    SimSystemSlot<FiniteElementMethod>               fem;
    BufferDump                                       dump_theta_bars;
    BufferDump                                       dump_yield_stresses;

    void do_build(TimeIntegrator::BuildInfo& info) override
    {
        spdsb = require<StressPlasticDiscreteShellBending>();
        fem   = require<FiniteElementMethod>();
    }

    void do_init(TimeIntegrator::InitInfo& info) override {}

    void do_predict_dof(TimeIntegrator::PredictDofInfo& info) override {}

    void do_update_state(TimeIntegrator::UpdateVelocityInfo& info) override
    {
        auto k = StressPlasticDiscreteShellBendingTimeIntegrator_do_update_state_kernel;
        int n = (int)spdsb->stencils.size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, nullptr>>>(
                spdsb->stencils.cview(),
                spdsb->theta_bars.view(),
                spdsb->yield_stresses.view(),
                spdsb->hardening_moduli.cview(),
                spdsb->bending_stiffnesses.cview(),
                spdsb->rest_lengths.cview(),
                spdsb->h_bars.cview(),
                fem->xs().cview(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    bool do_dump(DumpInfo& info) override
    {
        auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
        auto frame = info.frame();

        return dump_theta_bars.dump(fmt::format("{}theta_bar.{}", path, frame),
                                    spdsb->theta_bars)
               && dump_yield_stresses.dump(fmt::format("{}yield_stress.{}", path, frame),
                                           spdsb->yield_stresses);
    }

    bool do_try_recover(RecoverInfo& info) override
    {
        auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
        auto frame = info.frame();

        return dump_theta_bars.load(fmt::format("{}theta_bar.{}", path, frame),
                                    spdsb->theta_bars)
               && dump_yield_stresses.load(fmt::format("{}yield_stress.{}", path, frame),
                                           spdsb->yield_stresses);
    }

    void do_apply_recover(RecoverInfo& info) override
    {
        dump_theta_bars.apply_to(spdsb->theta_bars);
        dump_yield_stresses.apply_to(spdsb->yield_stresses);
    }

    void do_clear_recover(RecoverInfo& info) override
    {
        dump_theta_bars.clean_up();
        dump_yield_stresses.clean_up();
    }
};
REGISTER_SIM_SYSTEM(StressPlasticDiscreteShellBendingTimeIntegrator);
}  // namespace uipc::backend::cuda
