/*
 * NVIDIA contributions: assembly and energy launches on the provided streams.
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

#include <finite_element/finite_element_constraint.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <animator/global_animator.h>
#include <uipc/builtin/attribute_name.h>
#include <cmath>
#include <set>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void soft_position_parameter_products(
        cuda_tool::CBufferView<IndexT>     active,
        cuda_tool::CBufferView<Vector3>    targets,
        cuda_tool::CBufferView<Float>      strengths,
        cuda_tool::CBufferView<Vector4i>   bindings,
        cuda_tool::CBufferView<Vector3>    positions,
        cuda_tool::CBufferView<Float>      masses,
        cuda_tool::CDenseVectorView<Float> adjoint,
        cuda_tool::BufferView<Float>       gradient,
        IndexT                             offset)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= active.size())
            return;
        const auto vertex = active(i);
        const auto bind   = bindings(vertex);
        const auto mass   = masses(vertex);
        const Vector3 lambda = adjoint.segment<3>(offset + 3 * vertex).as_eigen();
        for(int axis = 0; axis < 3; ++axis)
            if(bind(axis) >= 0)
                cuda_tool::atomic_add(&gradient(bind(axis)),
                                      mass * strengths(i) * lambda(axis));
        if(bind(3) >= 0)
            cuda_tool::atomic_add(&gradient(bind(3)),
                                  -mass * lambda.dot(positions(vertex) - targets(i)));
    }

    __global__ void SoftPositionConstraint_do_compute_energy_kernel(
        Float                           substep_ratio,
        cuda_tool::BufferView<IndexT>   indices,
        cuda_tool::CBufferView<Vector3> xs,
        cuda_tool::CBufferView<Vector3> x_prevs,
        cuda_tool::BufferView<Vector3>  aim_positions,
        cuda_tool::BufferView<Float>    strength_ratio,
        cuda_tool::CBufferView<Float>   masses,
        cuda_tool::BufferView<Float>    energies,
        cuda_tool::CBufferView<IndexT>  is_fixed,
        int                             n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        auto  i = indices(I);
        auto& E = energies(I);

        if(is_fixed(i))
        {
            E = 0.0;
        }
        else
        {
            Vector3 x      = xs(i);
            Vector3 x_prev = x_prevs(i);
            Vector3 aim_x  = lerp(x_prev, aim_positions(I), substep_ratio);
            Float   m      = masses(i);
            Float   s      = strength_ratio(I);
            Vector3 dx     = x - aim_x;

            E = 0.5 * s * m * dx.dot(dx);
        }
    }

    __global__ void SoftPositionConstraint_do_compute_gradient_hessian_k1_kernel(
        Float                                  substep_ratio,
        cuda_tool::BufferView<IndexT>          indices,
        cuda_tool::CBufferView<Vector3>        xs,
        cuda_tool::CBufferView<Vector3>        x_prevs,
        cuda_tool::BufferView<Vector3>         aim_positions,
        cuda_tool::BufferView<Float>           strength_ratio,
        cuda_tool::CBufferView<Float>          masses,
        cuda_tool::DoubletVectorView<Float, 3> gradients,
        cuda_tool::CBufferView<IndexT>         is_fixed,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        auto    i = indices(I);
        Vector3 G;
        if(is_fixed(i))
        {
            G = Vector3::Zero();
        }
        else
        {
            Vector3 x      = xs(i);
            Vector3 x_prev = x_prevs(i);
            Vector3 aim_x  = lerp(x_prev, aim_positions(I), substep_ratio);
            Float   m      = masses(i);
            Float   s      = strength_ratio(I);
            Vector3 dx     = x - aim_x;

            G = s * m * dx;
        }

        gradients(I).write(i, G);
    }

    __global__ void SoftPositionConstraint_do_compute_gradient_hessian_k2_kernel(
        cuda_tool::BufferView<IndexT>          indices,
        cuda_tool::BufferView<Float>           strength_ratio,
        cuda_tool::CBufferView<Float>          masses,
        cuda_tool::TripletMatrixView<Float, 3> hessians,
        cuda_tool::CBufferView<IndexT>         is_fixed,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        auto i = indices(I);

        Matrix3x3 H;
        if(is_fixed(i))
        {
            H = Matrix3x3::Zero();
        }
        else
        {
            Float m = masses(i);
            Float s = strength_ratio(I);
            H       = s * m * Matrix3x3::Identity();
        }
        hessians(I).write(i, i, H);
    }
}  // namespace

class SoftPositionConstraint final : public FiniteElementConstraint
{
    static constexpr U64 SoftPositionConstraintUID = 14ull;

  public:
    using FiniteElementConstraint::FiniteElementConstraint;

    vector<IndexT>  h_constrained_vertices;
    vector<Vector3> h_aim_positions;
    vector<Float>   h_strength_ratios;

    cuda_tool::DeviceBuffer<IndexT>  constrained_vertices;
    cuda_tool::DeviceBuffer<Vector3> aim_positions;
    cuda_tool::DeviceBuffer<Float>   strength_ratios;

    void do_build(BuildInfo& info) override {}

    U64 get_uid() const noexcept override { return SoftPositionConstraintUID; }

    void do_init(FiniteElementAnimator::FilteredInfo& info) override
    {
        do_step(info);  // do the same thing as do_step
    }

    void do_step(FiniteElementAnimator::FilteredInfo& info) override
    {
        using ForEachInfo = FiniteElementMethod::ForEachInfo;

        auto geo_slots = world().scene().geometries();

        // clear
        h_constrained_vertices.clear();
        h_aim_positions.clear();
        h_strength_ratios.clear();

        IndexT current_vertex_offset = 0;
        info.for_each(
            geo_slots,
            [&](geometry::SimplicialComplex& sc)
            {
                auto vertex_offset =
                    sc.meta().find<IndexT>(builtin::backend_fem_vertex_offset);
                current_vertex_offset = vertex_offset->view().front();

                auto is_constrained = sc.vertices().find<IndexT>(builtin::is_constrained);
                auto aim_pos = sc.vertices().find<Vector3>(builtin::aim_position);
                auto strength_ratio = sc.vertices().find<Float>("strength_ratio");

                return zip(is_constrained->view(),
                           aim_pos->view(),
                           strength_ratio->view());
            },
            [&](const ForEachInfo& I, auto&& values)
            {
                auto vI = I.local_index() + current_vertex_offset;

                auto&& [is_constrained, aim_pos, strength] = values;

                if(is_constrained)
                {
                    h_constrained_vertices.push_back(vI);
                    h_aim_positions.push_back(aim_pos);
                    h_strength_ratios.push_back(strength);
                }
            });

        constrained_vertices.resize(h_constrained_vertices.size());
        constrained_vertices.view().copy_from(h_constrained_vertices.data());

        aim_positions.resize(h_aim_positions.size());
        aim_positions.view().copy_from(h_aim_positions.data());

        strength_ratios.resize(h_strength_ratios.size());
        strength_ratios.view().copy_from(h_strength_ratios.data());
    }

    void do_report_extent(FiniteElementAnimator::ReportExtentInfo& info) override
    {
        info.energy_count(constrained_vertices.size());
        info.gradient_count(constrained_vertices.size());

        if(info.gradient_only())
            return;

        info.hessian_count(constrained_vertices.size());
    }

    void do_compute_energy(FiniteElementAnimator::ComputeEnergyInfo& info) override
    {
        auto k = SoftPositionConstraint_do_compute_energy_kernel;
        int  n = (int)constrained_vertices.size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.substep_ratio(),
                constrained_vertices.view(),
                info.xs(),
                info.x_prevs(),
                aim_positions.view(),
                strength_ratios.view(),
                info.masses(),
                info.energies(),
                info.is_fixed(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    void do_compute_gradient_hessian(FiniteElementAnimator::ComputeGradientHessianInfo& info) override
    {
        int n = (int)constrained_vertices.size();
        if(n > 0)
        {
            auto k = SoftPositionConstraint_do_compute_gradient_hessian_k1_kernel;
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.substep_ratio(),
                constrained_vertices.view(),
                info.xs(),
                info.x_prevs(),
                aim_positions.view(),
                strength_ratios.view(),
                info.masses(),
                info.gradients(),
                info.is_fixed(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }

        if(info.gradient_only())
            return;

        if(n > 0)
        {
            auto k = SoftPositionConstraint_do_compute_gradient_hessian_k2_kernel;
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                constrained_vertices.view(),
                strength_ratios.view(),
                info.masses(),
                info.hessians(),
                info.is_fixed(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};

REGISTER_SIM_SYSTEM(SoftPositionConstraint);

// The animation callback is not rerun during differentiation. Replay the
// controls actually used by the converged frame, not those of the last frame.
class SoftPositionConstraintReplayer final : public AdjointMethodReplayer
{
  public:
    using AdjointMethodReplayer::AdjointMethodReplayer;

  private:
    void do_build(BuildInfo&) override
    {
        m_owner     = &require<SoftPositionConstraint>();
        m_animator  = &require<FiniteElementAnimator>();
        m_animation = &require<GlobalAnimator>();
        m_rest      = &require<FEMDiffSimManager>();
        m_fem       = &require<FiniteElementMethod>();
        auto& diff  = require<GlobalDiffSimManager>();
        diff.on_initialize(this, [this] { init_bindings(); });
        diff.on_parm_validate(this, [this](const auto&) { validate_strengths(); });
        diff.on_adjoint_product(this,
                                [this](const auto& info) { accumulate(info); });
    }

    void init_bindings()
    {
        vector<Vector4i> bindings;
        m_strength_parameters.clear();
        const auto scene = world().scene();
        for(const auto& slot : scene.geometries())
        {
            const auto* sc = slot->geometry().as<geometry::SimplicialComplex>();
            if(!sc)
                continue;
            auto offset = sc->meta().find<IndexT>(builtin::backend_fem_vertex_offset);
            if(!offset)
                continue;
            auto uids = sc->meta().find<VectorXu64>(builtin::constraint_uids);
            if(!uids || !(uids->view()[0].array() == m_owner->uid()).any())
                continue;
            auto targets   = sc->vertices().find<Vector3i>("diff/aim_position");
            auto strengths = sc->vertices().find<IndexT>("diff/strength_ratio");
            if(!targets && !strengths)
                continue;
            if(bindings.empty())
                bindings.resize(m_fem->xs().size(), -Vector4i::Ones());
            for(SizeT i = 0; i < sc->vertices().size(); ++i)
            {
                auto& ids = bindings[offset->view()[0] + i];
                if(targets)
                    ids.head<3>() = targets->view()[i];
                if(strengths)
                {
                    ids(3) = strengths->view()[i];
                    if(ids(3) >= 0)
                        m_strength_parameters.insert(ids(3));
                }
            }
        }
        validate_strengths();
        m_bindings.copy_from(bindings);
    }

    void validate_strengths()
    {
        if(m_strength_parameters.empty())
            return;
        const auto values = world().scene().diff_sim().parameters().view();
        for(IndexT index : m_strength_parameters)
        {
            UIPC_ASSERT_THROW(index >= 0 && static_cast<SizeT>(index) < values.size(),
                              "FEM soft position strength parameter index out of range");
            UIPC_ASSERT_THROW(std::isfinite(values[index]) && values[index] >= 0,
                              "Differentiable FEM soft position strengths must be finite and nonnegative");
        }
    }

    void accumulate(const GlobalDiffSimManager::AdjointProductInfo& info)
    {
        const auto active = m_owner->constrained_vertices.cview();
        if(!m_bindings.size() || !active.size())
            return;
        auto k = soft_position_parameter_products;
        k<<<cuda_tool::best_grid_dim(active.size(), k), cuda_tool::best_block_dim(k)>>>(
            active,
            m_owner->aim_positions.cview(),
            m_owner->strength_ratios.cview(),
            m_bindings.cview(),
            m_fem->xs(),
            m_fem->masses(),
            info.adjoint,
            info.parameter_gradient,
            m_fem->dof_offset(info.frame));
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    void do_record(RecordInfo& info) override
    {
        UIPC_ASSERT_THROW(m_animation->substep_ratio() == 1,
                          "Differentiable FEM soft positions require completed animation substeps");
        m_vertices.record(info.frame(), m_owner->constrained_vertices.cview());
        m_targets.record(info.frame(), m_owner->aim_positions.cview());
        m_strengths.record(info.frame(), m_owner->strength_ratios.cview());
    }

    void restore(cuda_tool::CBufferView<IndexT>  vertices,
                 cuda_tool::CBufferView<Vector3> targets,
                 cuda_tool::CBufferView<Float>   strengths)
    {
        m_owner->constrained_vertices.resize_discard(vertices.size());
        m_owner->aim_positions.resize_discard(targets.size());
        m_owner->strength_ratios.resize_discard(strengths.size());
        m_owner->constrained_vertices.view().copy_from(vertices);
        m_owner->aim_positions.view().copy_from(targets);
        m_owner->strength_ratios.view().copy_from(strengths);
        m_animator->refresh_extents();
    }

    void do_replay(ReplayInfo& info) override
    {
        restore(m_vertices.at(info.frame()),
                m_targets.at(info.frame()),
                m_strengths.at(info.frame()));
        m_rest->set_soft_position_constraints(m_owner->constrained_vertices.cview(),
                                              m_owner->aim_positions.cview(),
                                              m_owner->strength_ratios.cview());
    }

    void do_capture_live() override
    {
        m_vertices.capture_live(m_owner->constrained_vertices.cview());
        m_targets.capture_live(m_owner->aim_positions.cview());
        m_strengths.capture_live(m_owner->strength_ratios.cview());
    }

    void do_restore_live() override
    {
        restore(m_vertices.live(), m_targets.live(), m_strengths.live());
    }

    void do_clear() override
    {
        m_vertices.clear();
        m_targets.clear();
        m_strengths.clear();
    }

    SoftPositionConstraint*           m_owner     = nullptr;
    FiniteElementAnimator*            m_animator  = nullptr;
    GlobalAnimator*                   m_animation = nullptr;
    FEMDiffSimManager*                m_rest      = nullptr;
    FiniteElementMethod*              m_fem       = nullptr;
    cuda_tool::DeviceBuffer<Vector4i> m_bindings;
    std::set<IndexT>                  m_strength_parameters;
    FrameHistory<IndexT>              m_vertices;
    FrameHistory<Vector3>             m_targets;
    FrameHistory<Float>               m_strengths;
};
REGISTER_SIM_SYSTEM(SoftPositionConstraintReplayer);
}  // namespace uipc::backend::cuda
