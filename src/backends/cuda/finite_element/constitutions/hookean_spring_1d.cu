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

#include <finite_element/codim_1d_constitution.h>
#include <finite_element/codim_1d_constitution_diff_parm_reporter.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <sim_engine.h>
#include <finite_element/constitutions/hookean_spring_1d_function.h>
#include <kernel_cout.h>
#include <cuda_tool/cuda_tool.h>
#include <Eigen/Dense>
#include <utils/codim_thickness.h>
#include <utils/matrix_assembler.h>
#include <numbers>
#include <cmath>
#include <utils/make_spd.h>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;
    namespace NS = sym::hookean_spring_1d;
    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void HookeanSpring1d_diff_k0_kernel(int      count,
                                                   Capture0 parameters,
                                                   Capture1 edge_indices,
                                                   Capture2 kappas,
                                                   Capture3 diff_parm_indices)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        // Get the data from the parameters and update the kappa
        auto& kappa = kappas(edge_indices(I));
        kappa       = parameters(diff_parm_indices(I));
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10, typename Capture11>
    __global__ void HookeanSpring1d_diff_k1_kernel(int       count,
                                                   Capture0  diff_parm_indices,
                                                   Capture1  edge_indices,
                                                   Capture2  pGpP,
                                                   Capture3  kappas,
                                                   Capture4  rest_lengths,
                                                   Capture5  thicknesses,
                                                   Capture6  indices,
                                                   Capture7  xs,
                                                   Capture8  x_bars,
                                                   Capture9  is_fixed,
                                                   Capture10 dt,
                                                   Capture11 Pi)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto edge_index = edge_indices(I);
        auto parm_index = diff_parm_indices(I);

        Vector6  X;
        Vector2i idx = indices(edge_index);
        for(int k = 0; k < 2; ++k)
            X.template segment<3>(3 * k) = xs(idx(k));

        Float L0 = rest_lengths(edge_index);
        Float r  = edge_thickness(thicknesses(idx(0)), thicknesses(idx(1)));

        Float kappa = kappas(edge_index);

        Float Vdt2 = L0 * r * r * Pi * dt * dt;

        Vector6 pGpk;
        NS::pGpk(pGpk, kappa, X, L0);
        pGpk *= Vdt2;

        Vector2i ignore = {is_fixed(idx(0)), is_fixed(idx(1))};

        zero_out(pGpk, ignore);

        // cout << "pGpk: " << pGpk.transpose().eval() << "\n";

        for(int k = 0; k < 2; ++k)
        {
            auto vI = idx(k);  // 3 dof per vertex
            auto J  = parm_index;

            pGpP(I * 2 + k).write(vI, J, pGpk.template segment<3>(3 * k));
        }
    }

    __global__ void hookean_spring_rest_products(
        cuda_tool::CBufferView<Vector2i>          indices,
        cuda_tool::CBufferView<Float>             kappas,
        cuda_tool::CBufferView<Float>             rest_lengths,
        cuda_tool::CBufferView<Float>             thicknesses,
        cuda_tool::CBufferView<Float>             mass_areas,
        cuda_tool::CBufferView<Float>             density,
        cuda_tool::CBufferView<Vector3>           xs,
        cuda_tool::CBufferView<Vector3>           rest,
        cuda_tool::CBufferView<Vector3>           predicted,
        cuda_tool::CBufferView<Vector3>           external_accelerations,
        cuda_tool::CBufferView<Vector4>           soft_targets,
        cuda_tool::CBufferView<IndexT>            fixed,
        cuda_tool::CBufferView<Vector3i>          param_indices,
        cuda_tool::TripletMatrixView<Float, 3, 1> products,
        Float                                     dt)
    {
        const auto e = blockIdx.x * blockDim.x + threadIdx.x;
        if(e >= indices.size() || mass_areas(e) == 0)
            return;
        const auto    idx    = indices(e);
        const auto    length = rest_lengths(e);
        const Vector3 dL     = (rest(idx(1)) - rest(idx(0))) / length;
        const Float r = edge_thickness(thicknesses(idx(0)), thicknesses(idx(1)));
        // With cross section A, the integrated spring force at its second
        // endpoint is dt^2 A k (|x1-x0|/L-1) times the current unit edge.
        const Vector3 force1 = -dt * dt * std::numbers::pi * r * r * kappas(e)
                               / (length * length) * (xs(idx(1)) - xs(idx(0)));
        for(int v = 0; v < 2; ++v)
        {
            const auto i = idx(v);
            if(fixed(i))
                continue;
            Vector3 dx = xs(i) - predicted(i);
            if(external_accelerations.size())
                dx += dt * dt * external_accelerations(i);
            if(soft_targets.size())
            {
                const auto target = soft_targets(i);
                dx += target(3) * (xs(i) - target.head<3>());
            }
            const Vector3 dG =
                (v == 1 ? force1 : -force1) + (density(i) * mass_areas(e) / 2) * dx;
            for(int p = 0; p < 2; ++p)
                for(int axis = 0; axis < 3; ++axis)
                {
                    const auto parameter = param_indices(idx(p))(axis);
                    if(parameter >= 0)
                        products(12 * e + 6 * v + 3 * p + axis)
                            .write(i,
                                   parameter,
                                   ((p == 1 ? dL(axis) : -dL(axis)) * dG).eval());
                }
        }
    }

}  // namespace

namespace
{
    namespace NS = sym::hookean_spring_1d;

    constexpr SizeT StencilSize     = 2;
    constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    __global__ void HookeanSpring1D_do_compute_energy_kernel(
        cuda_tool::CBufferView<Float>    kappas,
        cuda_tool::CBufferView<Float>    rest_lengths,
        cuda_tool::CBufferView<Float>    thicknesses,
        cuda_tool::BufferView<Float>     energies,
        cuda_tool::CBufferView<Vector2i> indices,
        cuda_tool::CBufferView<Vector3>  xs,
        Float                            dt,
        double                           Pi,
        int                              n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector6  X;
        Vector2i idx = indices(I);
        for(int i = 0; i < 2; ++i)
            X.segment<3>(3 * i) = xs(idx(i));

        Float L0    = rest_lengths(I);
        Float r     = edge_thickness(thicknesses(idx(0)), thicknesses(idx(1)));
        Float kappa = kappas(I);

        Float Vdt2 = L0 * r * r * Pi * dt * dt;

        Float E;
        NS::E(E, kappa, X, L0);
        energies(I) = E * Vdt2;
    }

    __global__ void HookeanSpring1D_do_compute_gradient_hessian_kernel(
        cuda_tool::DoubletVectorView<Float, 3> G3s,
        cuda_tool::TripletMatrixView<Float, 3> H3x3s,
        cuda_tool::CBufferView<Float>          kappas,
        cuda_tool::CBufferView<Float>          rest_lengths,
        cuda_tool::CBufferView<Float>          thicknesses,
        cuda_tool::CBufferView<Vector2i>       indices,
        cuda_tool::CBufferView<Vector3>        xs,
        Float                                  dt,
        double                                 Pi,
        bool                                   gradient_only,
        bool                                   project_hessian,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector6  X;
        Vector2i idx = indices(I);
        for(int i = 0; i < 2; ++i)
            X.segment<3>(3 * i) = xs(idx(i));

        Float L0    = rest_lengths(I);
        Float r     = edge_thickness(thicknesses(idx(0)), thicknesses(idx(1)));
        Float kappa = kappas(I);

        Float Vdt2 = L0 * r * r * Pi * dt * dt;

        Vector6 G;
        NS::dEdX(G, kappa, X, L0);
        G *= Vdt2;
        DoubletVectorAssembler VA{G3s};
        VA.segment<StencilSize>(I * StencilSize).write(idx, G);

        if(!gradient_only)
        {
            Matrix6x6 H;
            NS::ddEddX(H, kappa, X, L0);
            H *= Vdt2;
            if(project_hessian)
                make_spd(H);
            TripletMatrixAssembler MA{H3x3s};
            MA.half_block<StencilSize>(I * HalfHessianSize).write(idx, H);
        }
    }
}  // namespace

class HookeanSpring1D final : public Codim1DConstitution
{
  public:
    // Constitution UID by libuipc specification
    static constexpr U64   ConstitutionUID = 12ull;
    static constexpr SizeT StencilSize     = 2;
    static constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    using Codim1DConstitution::Codim1DConstitution;

    vector<Float>                  h_kappas;
    cuda_tool::DeviceBuffer<Float> kappas;

    virtual U64 get_uid() const noexcept override { return ConstitutionUID; }

    virtual void do_build(BuildInfo& info) override {}

    virtual void do_report_extent(ReportExtentInfo& info) override
    {
        info.energy_count(kappas.size());
        info.gradient_count(kappas.size() * StencilSize);

        if(info.gradient_only())
            return;

        info.hessian_count(kappas.size() * HalfHessianSize);
    }

    virtual void do_init(FiniteElementMethod::FilteredInfo& info) override
    {
        using ForEachInfo = FiniteElementMethod::ForEachInfo;

        auto geo_slots = world().scene().geometries();

        auto N = info.primitive_count();

        h_kappas.resize(N);

        info.for_each(
            geo_slots,
            [](geometry::SimplicialComplex& sc) -> auto
            {
                auto kappa = sc.edges().find<Float>("kappa");
                return kappa->view();
            },
            [&](const ForEachInfo& I, Float kappa)
            {
                auto vI = I.global_index();
                // retrieve material parameters
                h_kappas[vI] = kappa;
            });

        kappas.resize(N);
        kappas.view().copy_from(h_kappas.data());
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        auto k = HookeanSpring1D_do_compute_energy_kernel;
        int  n = (int)info.indices().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                kappas.cview(),
                info.rest_lengths(),
                info.thicknesses(),
                info.energies(),
                info.indices(),
                info.xs(),
                info.dt(),
                std::numbers::pi,
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        auto k = HookeanSpring1D_do_compute_gradient_hessian_kernel;
        int  n = (int)info.indices().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.gradients(),
                info.hessians(),
                kappas.cview(),
                info.rest_lengths(),
                info.thicknesses(),
                info.indices(),
                info.xs(),
                info.dt(),
                std::numbers::pi,
                info.gradient_only(),
                !engine().is_backward(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};

class DiffHookeanSpring1D final : public Codim1DConstitutionDiffParmReporter
{
  public:
    using Base = Codim1DConstitutionDiffParmReporter;
    using Base::Base;

    virtual U64 get_uid() const noexcept override { return 12ull; }

    virtual void do_build(BuildInfo& info) override
    {
        rest_manager = &require<FEMDiffSimManager>();
        fem_method   = &require<FiniteElementMethod>();
    }

    FEMDiffSimManager*   rest_manager = nullptr;
    FiniteElementMethod* fem_method   = nullptr;
    bool                 has_rest     = false;

    vector<IndexT> h_diff_parm_indices;
    vector<IndexT> h_edge_indices;

    cuda_tool::DeviceBuffer<IndexT> diff_parm_indices;  // I -> diff_parm_index
    cuda_tool::DeviceBuffer<IndexT> edge_indices;       // I -> edge_index


    HookeanSpring1D& constitution() noexcept
    {
        return dynamic_cast<HookeanSpring1D&>(Base::constitution());
    }

    virtual void do_init(FiniteElementMethod::FilteredInfo& info) override
    {
        using ForEachInfo = FiniteElementMethod::ForEachInfo;

        auto geo_slots = world().scene().geometries();

        auto prim_count = info.primitive_count();


        h_diff_parm_indices.reserve(prim_count);
        h_edge_indices.reserve(prim_count);

        info.for_each(
            geo_slots,
            [](geometry::SimplicialComplex& sc) -> auto
            {
                auto diff_kappa = sc.edges().find<IndexT>("diff/kappa");
                return diff_kappa ? diff_kappa->view() : span<const IndexT>{};
            },
            [&](const ForEachInfo& I, IndexT diff_kappa)
            {
                if(diff_kappa >= 0)
                {
                    h_diff_parm_indices.push_back(diff_kappa);
                    h_edge_indices.push_back(I.global_index());
                }
            });

        h_diff_parm_indices.shrink_to_fit();
        h_edge_indices.shrink_to_fit();

        diff_parm_indices.resize(h_diff_parm_indices.size());
        diff_parm_indices.view().copy_from(h_diff_parm_indices.data());

        edge_indices.resize(h_edge_indices.size());
        edge_indices.view().copy_from(h_edge_indices.data());

        info.for_each(world().scene().rest_geometries(),
                      [&](const ForEachInfo&, geometry::SimplicialComplex& sc)
                      {
                          if(auto attr = sc.vertices().find<Vector3i>("diff/position"))
                              for(const auto& indices : attr->view())
                                  has_rest |= indices.maxCoeff() >= 0;
                      });
        validate_kappas();
    }

    void validate_kappas()
    {
        const auto p = world().scene().diff_sim().parameters().view();
        for(auto index : h_diff_parm_indices)
            UIPC_ASSERT_THROW(index >= 0 && index < p.size()
                                  && std::isfinite(p[index]) && p[index] >= 0,
                              "Hookean spring stiffness must be finite and nonnegative");
    }

    virtual void do_validate(DiffParmUpdateInfo&) override
    {
        validate_kappas();
    }

    virtual void do_update(DiffParmUpdateInfo& info) override
    {
        using namespace cuda_tool;

        {
            const int task_count = static_cast<int>(diff_parm_indices.size());
            if(task_count > 0)
            {
                auto kernel = HookeanSpring1d_diff_k0_kernel<
                    std::decay_t<decltype(info.parameters().viewer())>,
                    std::decay_t<decltype(edge_indices.cviewer())>,
                    std::decay_t<decltype(constitution().kappas.viewer())>,
                    std::decay_t<decltype(diff_parm_indices.cviewer())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.parameters().viewer(),
                    edge_indices.cviewer(),
                    constitution().kappas.viewer(),
                    diff_parm_indices.cviewer());
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
    }


    virtual void do_report_extent(DiffParmExtentInfo& info) override
    {
        // every kappa related to 2 vertices, pGpkappa is 2 matrix3x3
        auto stencil_dim   = 2;
        auto parm_count    = diff_parm_indices.size();
        auto triplet_count = stencil_dim * parm_count;

        info.triplet_count(triplet_count
                           + (has_rest ? 12 * constitution().kappas.size() : 0));
    }

    virtual void do_assemble(DiffParmInfo& info) override
    {
        using namespace cuda_tool;
        namespace NS = sym::hookean_spring_1d;

        auto pGpP = info.pGpP();

        auto N = diff_parm_indices.size();

        if(has_rest && info.indices().size())
        {
            const auto count  = info.indices().size();
            const auto offset = info.constitution_info().primitive_offset;
            auto       kernel = hookean_spring_rest_products;
            kernel<<<best_grid_dim(count, kernel), best_block_dim(kernel)>>>(
                info.indices(),
                constitution().kappas.cview(),
                info.rest_lengths(),
                info.thicknesses(),
                rest_manager->rod_rest_areas().subview(offset, count),
                rest_manager->rest_mass_density(),
                info.xs(),
                info.x_bars(),
                fem_method->x_tildes(),
                fem_method->vertex_external_force_accs(),
                rest_manager->soft_position_targets(),
                info.is_fixed(),
                rest_manager->rest_parameter_indices(),
                pGpP.subview(2 * N, 12 * count),
                info.dt());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }

        {
            const int task_count = static_cast<int>(N);
            if(task_count > 0)
            {
                auto kernel = HookeanSpring1d_diff_k1_kernel<
                    std::decay_t<decltype(diff_parm_indices.cviewer())>,
                    std::decay_t<decltype(edge_indices.cviewer())>,
                    std::decay_t<decltype(pGpP.viewer())>,
                    std::decay_t<decltype(constitution().kappas.viewer())>,
                    std::decay_t<decltype(info.rest_lengths().viewer())>,
                    std::decay_t<decltype(info.thicknesses().viewer())>,
                    std::decay_t<decltype(info.indices().viewer())>,
                    std::decay_t<decltype(info.xs().viewer())>,
                    std::decay_t<decltype(info.x_bars().viewer())>,
                    std::decay_t<decltype(info.is_fixed().viewer())>,
                    std::decay_t<decltype(info.dt())>,
                    std::decay_t<decltype(std::numbers::pi)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    diff_parm_indices.cviewer(),
                    edge_indices.cviewer(),
                    pGpP.viewer(),
                    constitution().kappas.viewer(),
                    info.rest_lengths().viewer(),
                    info.thicknesses().viewer(),
                    info.indices().viewer(),
                    info.xs().viewer(),
                    info.x_bars().viewer(),
                    info.is_fixed().viewer(),
                    info.dt(),
                    std::numbers::pi);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
    }
};

REGISTER_SIM_SYSTEM(HookeanSpring1D);

REGISTER_SIM_SYSTEM(DiffHookeanSpring1D);
}  // namespace uipc::backend::cuda
