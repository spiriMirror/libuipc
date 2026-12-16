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

#include <finite_element/finite_element_extra_constitution.h>
#include <finite_element/finite_element_extra_constitution_diff_parm_reporter.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <sim_engine.h>
#include <uipc/builtin/attribute_name.h>
#include <finite_element/constitutions/kirchhoff_rod_bending_function.h>
#include <numbers>
#include <utils/make_spd.h>
#include <utils/matrix_assembler.h>

#include <kernel_cout.h>
namespace uipc::backend::cuda
{
namespace
{
    namespace KRB = sym::kirchhoff_rod_bending;

    constexpr SizeT StencilSize     = 3;
    constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    __global__ void KirchhoffRodBending_do_compute_energy_kernel(
        cuda_tool::BufferView<Vector3i> hinges,
        cuda_tool::BufferView<Float>    bending_stiffnesses,
        cuda_tool::CBufferView<Float>   thicknesses,
        cuda_tool::CBufferView<Vector3> xs,
        cuda_tool::CBufferView<Vector3> x_bars,
        cuda_tool::BufferView<Float>    energies,
        Float                           dt,
        Float                           Pi,
        int                             n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector3i hinge = hinges(I);
        Float    k     = bending_stiffnesses(I) * dt * dt;
        // thicknesses is indexed by global vertex id, not hinge id.
        Float r = thicknesses(hinge[1]);

        Vector9 X;
        X.segment<3>(0) = xs(hinge[0]);
        X.segment<3>(3) = xs(hinge[1]);
        X.segment<3>(6) = xs(hinge[2]);

        Vector3 x0_bar = x_bars(hinge[0]);
        Vector3 x1_bar = x_bars(hinge[1]);
        Vector3 x2_bar = x_bars(hinge[2]);

        // Rest length of the two edges
        Float L0 = (x1_bar - x0_bar).norm() + (x2_bar - x1_bar).norm();

        Float E;
        KRB::E(E, k, X, L0, r, Pi);

        energies(I) = E;
    }

    __global__ void KirchhoffRodBending_do_compute_gradient_hessian_kernel(
        cuda_tool::BufferView<Vector3i>        hinges,
        cuda_tool::BufferView<Float>           bending_stiffnesses,
        cuda_tool::CBufferView<Float>          thicknesses,
        cuda_tool::CBufferView<Vector3>        xs,
        cuda_tool::CBufferView<Vector3>        x_bars,
        cuda_tool::DoubletVectorView<Float, 3> G3s,
        cuda_tool::TripletMatrixView<Float, 3> H3x3s,
        Float                                  dt,
        Float                                  Pi,
        bool                                   gradient_only,
        bool                                   project_hessian,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector3i hinge = hinges(I);
        Float    k     = bending_stiffnesses(I);
        // thicknesses is indexed by global vertex id, not hinge id.
        Float r = thicknesses(hinge[1]);

        Vector9 X;
        X.segment<3>(0) = xs(hinge[0]);
        X.segment<3>(3) = xs(hinge[1]);
        X.segment<3>(6) = xs(hinge[2]);

        Vector3 x0_bar = x_bars(hinge[0]);
        Vector3 x1_bar = x_bars(hinge[1]);
        Vector3 x2_bar = x_bars(hinge[2]);

        // Rest length of the two edges
        Float L0 = (x1_bar - x0_bar).norm() + (x2_bar - x1_bar).norm();

        Float dt2 = dt * dt;

        Vector9 G;
        KRB::dEdX(G, k, X, L0, r, Pi);
        G *= dt2;
        DoubletVectorAssembler DVA{G3s};
        DVA.segment<StencilSize>(I * StencilSize).write(hinge, G);

        if(gradient_only)
            return;

        Matrix9x9 H;
        KRB::ddEddX(H, k, X, L0, r, Pi);

        H *= dt2;
        if(project_hessian)
            make_spd(H);
        TripletMatrixAssembler TMA{H3x3s};
        TMA.half_block<StencilSize>(I * HalfHessianSize).write(hinge, H);
    }

    __global__ void kirchhoff_bending_update_parameters(cuda_tool::CBufferView<Vector2i> bindings,
                                                        cuda_tool::CBufferView<Float> parameters,
                                                        cuda_tool::BufferView<Float> stiffness)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i < bindings.size())
        {
            const auto item    = bindings(i);
            stiffness(item(0)) = parameters(item(1));
        }
    }

    template <bool Rest>
    __global__ void kirchhoff_bending_parameter_products(
        cuda_tool::CBufferView<Vector3i>          hinges,
        cuda_tool::CBufferView<Vector2i>          bindings,
        cuda_tool::CBufferView<Float>             stiffness,
        cuda_tool::CBufferView<Float>             thicknesses,
        cuda_tool::CBufferView<Vector3>           current,
        cuda_tool::CBufferView<Vector3>           rest,
        cuda_tool::CBufferView<IndexT>            fixed,
        cuda_tool::CBufferView<Vector3i>          rest_indices,
        cuda_tool::TripletMatrixView<Float, 3, 1> products,
        Float                                     dt)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= (Rest ? hinges.size() : bindings.size()))
            return;
        IndexT hinge = i;
        if constexpr(!Rest)
            hinge = bindings(i)(0);
        const auto vertices = hinges(hinge);
        if constexpr(Rest)
        {
            if(rest_indices(vertices(0)).maxCoeff() < 0
               && rest_indices(vertices(1)).maxCoeff() < 0
               && rest_indices(vertices(2)).maxCoeff() < 0)
                return;
        }
        const Vector3 ea = rest(vertices(1)) - rest(vertices(0));
        const Vector3 eb = rest(vertices(2)) - rest(vertices(1));
        const Float   la = ea.norm(), lb = eb.norm(), rest_length = la + lb;
        Vector9       x, grad;
        for(int v = 0; v < 3; ++v)
            x.segment<3>(3 * v) = current(vertices(v));
        KRB::dEdX(grad,
                  Rest ? stiffness(hinge) : Float{1},
                  x,
                  rest_length,
                  thicknesses(vertices(1)),
                  Float{std::numbers::pi});
        grad *= dt * dt;
        if constexpr(Rest)
        {
            // The forward curvature uses only the sum of the two rest lengths;
            // in particular it has no rest turning angle.
            grad *= -Float{1} / rest_length;
            const Vector3 dL[] = {-ea / la, ea / la - eb / lb, eb / lb};
            for(int v = 0; v < 3; ++v)
                if(!fixed(vertices(v)))
                    for(int p = 0; p < 3; ++p)
                        for(int axis = 0; axis < 3; ++axis)
                        {
                            const auto parameter = rest_indices(vertices(p))(axis);
                            if(parameter >= 0)
                                products(27 * i + 9 * v + 3 * p + axis)
                                    .write(
                                        vertices(v),
                                        parameter,
                                        (grad.segment<3>(3 * v) * dL[p](axis)).eval());
                        }
        }
        else
        {
            const auto parameter = bindings(i)(1);
            for(int v = 0; v < 3; ++v)
                if(!fixed(vertices(v)))
                    products(3 * i + v).write(
                        vertices(v), parameter, grad.segment<3>(3 * v).eval());
        }
    }
}  // namespace

class KirchhoffRodBending final : public FiniteElementExtraConstitution
{
    static constexpr U64   KirchhoffRodBendingUID = 15;
    static constexpr SizeT StencilSize            = 3;
    static constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;
    using Base = FiniteElementExtraConstitution;

  public:
    using Base::Base;
    U64 get_uid() const noexcept override { return KirchhoffRodBendingUID; }

    vector<Vector3i> h_hinges;
    vector<Float>    h_bending_stiffness;

    cuda_tool::DeviceBuffer<Vector3i> hinges;
    cuda_tool::DeviceBuffer<Float>    bending_stiffnesses;


    virtual void do_build(BuildInfo& info) override {}

    virtual void do_init(FilteredInfo& info) override
    {
        using ForEachInfo = FiniteElementMethod::ForEachInfo;
        auto geo_slots    = world().scene().geometries();


        list<Vector3i> hinge_list;  // X0, X1, X2
        list<Float>    bending_stiffness_list;

        info.for_each(  //
            geo_slots,
            [&](const ForEachInfo& I, geometry::SimplicialComplex& sc)
            {
                unordered_map<IndexT, set<IndexT>> hinge_map;  // Vertex -> Connected Vertices

                auto vertex_offset =
                    sc.meta().find<IndexT>(builtin::backend_fem_vertex_offset);
                UIPC_ASSERT(vertex_offset, "Vertex offset not found, why?");
                auto vertex_offset_v = vertex_offset->view().front();

                auto edges = sc.edges().topo().view();

                for(auto e : edges)
                {
                    auto v0 = e[0];
                    auto v1 = e[1];

                    hinge_map[v0].insert(v1);
                    hinge_map[v1].insert(v0);
                }

                auto bending_stiffnesses = sc.vertices().find<Float>("bending_stiffness");
                UIPC_ASSERT(bending_stiffnesses, "Bending stiffness not found, why?");

                auto bs_view = bending_stiffnesses->view();

                for(auto& [v, connected] : hinge_map)
                {
                    auto bs = bs_view[v];

                    if(connected.size() < 2)  // Not a hinge
                        continue;

                    for(auto v1 : connected)
                        for(auto v2 : connected)
                        {
                            if(v1 >= v2)  // Avoid duplicate
                                continue;

                            hinge_list.push_back({vertex_offset_v + v1,
                                                  vertex_offset_v + v,  // center vertex
                                                  vertex_offset_v + v2});
                            bending_stiffness_list.push_back(bs);
                        }
                }
            });

        // Setup data
        h_hinges.resize(hinge_list.size());
        h_bending_stiffness.resize(hinge_list.size());
        std::ranges::move(hinge_list, h_hinges.begin());
        std::ranges::move(bending_stiffness_list, h_bending_stiffness.begin());

        // Copy to device
        hinges.resize(h_hinges.size());
        hinges.view().copy_from(h_hinges.data());

        bending_stiffnesses.resize(h_bending_stiffness.size());
        bending_stiffnesses.view().copy_from(h_bending_stiffness.data());
    }

    virtual void do_report_extent(ReportExtentInfo& info) override
    {
        info.energy_count(hinges.size());  // Each hinge has 1 energy
        info.gradient_count(hinges.size() * StencilSize);  // Each hinge has 3 vertices

        if(info.gradient_only())
            return;

        info.hessian_count(hinges.size() * HalfHessianSize);
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        constexpr Float Pi = std::numbers::pi;

        auto k = KirchhoffRodBending_do_compute_energy_kernel;
        int  n = (int)info.energies().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                hinges.view(),
                bending_stiffnesses.view(),
                info.thicknesses(),
                info.xs(),
                info.x_bars(),
                info.energies(),
                info.dt(),
                Pi,
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        constexpr Float Pi = std::numbers::pi;

        auto k = KirchhoffRodBending_do_compute_gradient_hessian_kernel;
        int  n = (int)hinges.size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                hinges.view(),
                bending_stiffnesses.view(),
                info.thicknesses(),
                info.xs(),
                info.x_bars(),
                info.gradients(),
                info.hessians(),
                info.dt(),
                Pi,
                info.gradient_only(),
                !engine().is_backward(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};


REGISTER_SIM_SYSTEM(KirchhoffRodBending);

class DiffKirchhoffRodBending final : public FiniteElementExtraConstitutionDiffParmReporter
{
  public:
    using Base = FiniteElementExtraConstitutionDiffParmReporter;
    using Base::Base;
    U64 get_uid() const noexcept override { return 15; }

  private:
    FEMDiffSimManager*                m_rest = nullptr;
    vector<Vector2i>                  m_host_bindings;
    cuda_tool::DeviceBuffer<Vector2i> m_bindings;
    bool                              m_has_rest = false;

    auto& model() noexcept
    {
        return static_cast<KirchhoffRodBending&>(constitution());
    }

    void do_build(BuildInfo&) override
    {
        m_rest = &require<FEMDiffSimManager>();
    }

    void do_init(FilteredInfo& info) override
    {
        unordered_map<IndexT, IndexT> center_parameter;
        info.for_each(world().scene().geometries(),
                      [&](const FiniteElementMethod::ForEachInfo& item,
                          geometry::SimplicialComplex&            mesh)
                      {
                          if(auto attr = mesh.vertices().find<IndexT>("diff/bending_stiffness"))
                          {
                              const auto ids = attr->view();
                              for(SizeT v = 0; v < ids.size(); ++v)
                                  if(ids[v] >= 0)
                                      center_parameter.emplace(
                                          item.geo_info().vertex_offset + v, ids[v]);
                          }
                      });
        for(SizeT i = 0; i < model().h_hinges.size(); ++i)
        {
            const auto center = model().h_hinges[i](1);
            if(auto it = center_parameter.find(center); it != center_parameter.end())
                m_host_bindings.push_back(Vector2i{static_cast<IndexT>(i), it->second});
        }
        m_bindings.copy_from(m_host_bindings);
        info.for_each(world().scene().rest_geometries(),
                      [&](const FiniteElementMethod::ForEachInfo&, geometry::SimplicialComplex& mesh)
                      {
                          if(auto attr = mesh.vertices().find<Vector3i>("diff/position"))
                              for(const auto& ids : attr->view())
                                  m_has_rest |= ids.maxCoeff() >= 0;
                      });
    }

    void do_validate(DiffParmUpdateInfo&) override
    {
        const auto values = world().scene().diff_sim().parameters().view();
        for(const auto& binding : m_host_bindings)
            UIPC_ASSERT_THROW(binding(1) >= 0 && binding(1) < values.size()
                                  && std::isfinite(values[binding(1)])
                                  && values[binding(1)] >= 0,
                              "Kirchhoff rod bending stiffness must be finite and nonnegative");
    }

    void do_update(DiffParmUpdateInfo& info) override
    {
        if(m_bindings.size())
        {
            auto k = kirchhoff_bending_update_parameters;
            k<<<cuda_tool::best_grid_dim(m_bindings.size(), k), cuda_tool::best_block_dim(k)>>>(
                m_bindings.cview(),
                info.parameters(),
                model().bending_stiffnesses.view());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    void do_report_extent(DiffParmExtentInfo& info) override
    {
        info.triplet_count(3 * m_bindings.size()
                           + (m_has_rest ? 27 * model().hinges.size() : 0));
    }

    void do_assemble(DiffParmInfo& info) override
    {
        const auto material_count = m_bindings.size();
        const auto hinge_count    = model().hinges.size();
        if(material_count)
        {
            auto k = kirchhoff_bending_parameter_products<false>;
            k<<<cuda_tool::best_grid_dim(material_count, k), cuda_tool::best_block_dim(k)>>>(
                model().hinges.cview(),
                m_bindings.cview(),
                model().bending_stiffnesses.cview(),
                info.thicknesses(),
                info.xs(),
                info.x_bars(),
                info.is_fixed(),
                m_rest->rest_parameter_indices(),
                info.pGpP().subview(0, 3 * material_count),
                info.dt());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
        if(m_has_rest && hinge_count)
        {
            auto k = kirchhoff_bending_parameter_products<true>;
            k<<<cuda_tool::best_grid_dim(hinge_count, k), cuda_tool::best_block_dim(k)>>>(
                model().hinges.cview(),
                m_bindings.cview(),
                model().bending_stiffnesses.cview(),
                info.thicknesses(),
                info.xs(),
                info.x_bars(),
                info.is_fixed(),
                m_rest->rest_parameter_indices(),
                info.pGpP().subview(3 * material_count, 27 * hinge_count),
                info.dt());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};
REGISTER_SIM_SYSTEM(DiffKirchhoffRodBending);
}  // namespace uipc::backend::cuda
