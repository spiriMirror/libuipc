/*
 * NVIDIA contributions: side-stream launches.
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

#include <affine_body/affine_body_constraint.h>
#include <affine_body/utils.h>
#include <uipc/builtin/attribute_name.h>
#include <kernel_cout.h>
#include <animator/utils.h>
#include <affine_body/constraints/soft_transform_constraint_function.h>
#include <affine_body/frame_control.h>
#include <sim_engine.h>
#include <affine_body/constraints/soft_transform_adjoint.h>

namespace uipc::backend::cuda
{

namespace
{
    __global__ void soft_transform_constraint_compute_energy_kernel(
        Float                                       substep_ratio,
        cuda_tool::BufferView<IndexT>               indices,
        cuda_tool::CBufferView<Vector12>            qs,
        cuda_tool::CBufferView<Vector12>            q_prevs,
        cuda_tool::BufferView<Vector12>             aim_transforms,
        cuda_tool::BufferView<Vector2>              strength_ratios,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> body_masses,
        cuda_tool::BufferView<Float>                energies,
        cuda_tool::CBufferView<IndexT>              is_fixed,
        int                                         n)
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
            Vector12 q      = qs(i);
            Vector12 q_prev = q_prevs(i);
            Vector12 q_aim  = lerp(q_prev, aim_transforms(I), substep_ratio);
            Vector12 dq     = q - q_aim;
            Vector2  s      = strength_ratios(I);

            Matrix12x12 M = compute_constraint_mass(body_masses(i), s(0), s(1));

            E = 0.5 * dq.transpose() * M * dq;
        }
    }

    __global__ void soft_transform_constraint_compute_gradient_hessian_k1_kernel(
        Float                                       substep_ratio,
        cuda_tool::BufferView<IndexT>               indices,
        cuda_tool::CBufferView<Vector12>            qs,
        cuda_tool::CBufferView<Vector12>            q_prevs,
        cuda_tool::BufferView<Vector12>             aim_transforms,
        cuda_tool::BufferView<Vector2>              strength_ratios,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> body_masses,
        cuda_tool::DoubletVectorView<Float, 12>     gradients,
        cuda_tool::CBufferView<IndexT>              is_fixed,
        int                                         n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        auto i = indices(I);

        Vector12 G;

        if(is_fixed(i))
        {
            G.setZero();
        }
        else
        {
            Vector12 q      = qs(i);
            Vector12 q_prev = q_prevs(i);
            Vector12 q_aim  = lerp(q_prev, aim_transforms(I), substep_ratio);
            Vector12 dq     = q - q_aim;
            Vector2  s      = strength_ratios(I);

            Matrix12x12 M = compute_constraint_mass(body_masses(i), s(0), s(1));
            G             = M * dq;
        }

        gradients(I).write(i, G);
    }

    __global__ void soft_transform_constraint_compute_gradient_hessian_k2_kernel(
        cuda_tool::BufferView<IndexT>               indices,
        cuda_tool::BufferView<Vector2>              strength_ratios,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> body_masses,
        cuda_tool::TripletMatrixView<Float, 12>     hessians,
        cuda_tool::CBufferView<IndexT>              is_fixed,
        int                                         n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        auto i = indices(I);

        Matrix12x12 M;
        if(is_fixed(i))
        {
            M.setZero();
        }
        else
        {
            Vector2 s = strength_ratios(I);
            M         = compute_constraint_mass(body_masses(i), s(0), s(1));
        }

        hessians(I).write(i, i, M);
    }
}  // namespace

class SoftTransformConstraint final : public AffineBodyConstraint
{
    static constexpr U64 SoftTransformConstraintUID = 16ull;

  public:
    using AffineBodyConstraint::AffineBodyConstraint;

    vector<IndexT>       h_constrained_bodies;
    vector<Vector12>     h_aim_transforms;
    vector<Vector2>      h_strength_ratios;
    vector<FrameControl> frame_controls;

    cuda_tool::DeviceBuffer<IndexT>   constrained_bodies;
    cuda_tool::DeviceBuffer<Vector12> aim_transforms;
    cuda_tool::DeviceBuffer<Vector2>  strength_ratios;

    virtual void do_build(BuildInfo& info) override {}

    virtual U64 get_uid() const noexcept override
    {
        return SoftTransformConstraintUID;
    }

    void do_init(AffineBodyAnimator::FilteredInfo& info) override
    {
        info.for_each(
            world().scene().geometries(),
            [&](const AffineBodyDynamics::ForEachInfo&, geometry::SimplicialComplex& sc)
            { frame_controls.emplace_back(sc, "instances", "aim_transform"); });
        do_step(info);  // do the same thing as do_step
    }

    void do_step(AffineBodyAnimator::FilteredInfo& info) override
    {
        using ForEachInfo = AffineBodyDynamics::ForEachInfo;

        auto geo_slots = world().scene().geometries();

        // clear
        h_constrained_bodies.clear();
        h_aim_transforms.clear();
        h_strength_ratios.clear();

        IndexT current_body_offset = 0;
        SizeT  geometry_index      = 0;
        info.for_each(
            geo_slots,
            [&](geometry::SimplicialComplex& sc)
            {
                auto body_offset = sc.meta().find<IndexT>(builtin::backend_abd_body_offset);
                current_body_offset = body_offset->view().front();

                auto is_constrained = sc.instances().find<IndexT>(builtin::is_constrained);
                auto aim_transform = sc.instances().find<Matrix4x4>(builtin::aim_transform);
                auto strength_ratio = sc.instances().find<Vector2>("strength_ratio");

                return zip(is_constrained->view(),
                           frame_controls[geometry_index++].values(
                               engine().frame(), aim_transform->view()),
                           strength_ratio->view());
            },
            [&](const ForEachInfo& I, auto&& values)
            {
                SizeT bI = I.local_index() + current_body_offset;

                auto&& [is_constrained, aim_transform, strength_ratio] = values;

                if(is_constrained)
                {
                    h_constrained_bodies.push_back(bI);
                    Vector12 q = transform_to_q(aim_transform);
                    h_aim_transforms.push_back(q);
                    h_strength_ratios.push_back(strength_ratio);
                    UIPC_ASSERT(strength_ratio(0) >= 0.0 && strength_ratio(1) >= 0.0,
                                "Strength ratios must be non-negative, but got ({}, {})",
                                strength_ratio(0),
                                strength_ratio(1));
                }
            });

        constrained_bodies.resize(h_constrained_bodies.size());
        constrained_bodies.view().copy_from(h_constrained_bodies.data());

        aim_transforms.resize(h_aim_transforms.size());
        aim_transforms.view().copy_from(h_aim_transforms.data());

        strength_ratios.resize(h_strength_ratios.size());
        strength_ratios.view().copy_from(h_strength_ratios.data());
    }

    void do_report_extent(AffineBodyAnimator::ReportExtentInfo& info) override
    {
        info.energy_count(constrained_bodies.size());
        info.gradient_count(constrained_bodies.size());
        if(info.gradient_only())
            return;

        info.hessian_count(constrained_bodies.size());
    }

    void do_compute_energy(AffineBodyAnimator::ComputeEnergyInfo& info) override
    {
        int n = (int)constrained_bodies.size();
        if(n > 0)
        {
            auto k = soft_transform_constraint_compute_energy_kernel;
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.substep_ratio(),
                constrained_bodies.view(),
                info.qs(),
                info.q_prevs(),
                aim_transforms.view(),
                strength_ratios.view(),
                info.body_masses(),
                info.energies(),
                info.is_fixed(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    void do_compute_gradient_hessian(AffineBodyAnimator::ComputeGradientHessianInfo& info) override
    {
        int n = (int)constrained_bodies.size();
        if(n > 0)
        {
            auto k = soft_transform_constraint_compute_gradient_hessian_k1_kernel;
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.substep_ratio(),
                constrained_bodies.view(),
                info.qs(),
                info.q_prevs(),
                aim_transforms.view(),
                strength_ratios.view(),
                info.body_masses(),
                info.gradients(),
                info.is_fixed(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }

        if(info.gradient_only())
            return;

        if(n > 0)
        {
            auto k = soft_transform_constraint_compute_gradient_hessian_k2_kernel;
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                constrained_bodies.view(),
                strength_ratios.view(),
                info.body_masses(),
                info.hessians(),
                info.is_fixed(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};

REGISTER_SIM_SYSTEM(SoftTransformConstraint);

class SoftTransformConstraintAdjoint final : public SoftTransformAdjoint<SoftTransformConstraint>
{
    using Base = SoftTransformAdjoint<SoftTransformConstraint>;

  public:
    using Base::Base;
};
REGISTER_SIM_SYSTEM(SoftTransformConstraintAdjoint);
}  // namespace uipc::backend::cuda
