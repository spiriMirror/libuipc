/*
 * NVIDIA contributions: side-stream and energy-count interfaces of the
 * animator constraints.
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

#pragma once
#include <animator/animator.h>
#include <affine_body/affine_body_dynamics.h>
#include <line_search/line_searcher.h>
#include <cuda_tool/cuda_tool.h>
#include <affine_body/abd_linear_subsystem_reporter.h>
#include <affine_body/abd_line_search_subreporter.h>
#include <affine_body/inter_affine_body_constitution_manager.h>

namespace uipc::backend::cuda
{
class AffineBodyConstraint;
class ABDLineSearchReporter;
class ABDGradientHessianComputer;

class AffineBodyAnimator final : public Animator
{
  public:
    using Animator::Animator;

    class Impl;

    using AnimatedGeoInfo = AffineBodyDynamics::GeoInfo;
    span<const AnimatedGeoInfo> geometries(U64 constraint_uid) const;
    void                        refresh_extents();

    class FilteredInfo
    {
      public:
        FilteredInfo(Impl* impl, SizeT index)
            : m_impl(impl)
            , m_index(index)
        {
        }

        span<const AnimatedGeoInfo> anim_geo_infos() const noexcept;

        template <typename ViewGetterF, typename ForEachF>
        void for_each(span<S<geometry::GeometrySlot>> geo_slots,
                      ViewGetterF&&                   getter,
                      ForEachF&&                      for_each);

        template <typename ForEachGeometry>
        void for_each(span<S<geometry::GeometrySlot>> geo_slots,
                      ForEachGeometry&&               for_every_geometry);

      private:
        Impl* m_impl  = nullptr;
        SizeT m_index = ~0ull;
    };

    class BaseInfo
    {
      public:
        BaseInfo(Impl* impl, SizeT index, Float dt)
            : m_impl(impl)
            , m_index(index)
            , m_dt(dt)
        {
        }

        Float                            substep_ratio() const noexcept;
        Float                            dt() const noexcept;
        cuda_tool::CBufferView<Vector12> qs() const noexcept;
        cuda_tool::CBufferView<Vector12> q_prevs() const noexcept;
        cuda_tool::CBufferView<ABDJacobiDyadicMass> body_masses() const noexcept;
        cuda_tool::CBufferView<IndexT> is_fixed() const noexcept;

      protected:
        Impl* m_impl  = nullptr;
        SizeT m_index = ~0ull;
        Float m_dt    = 0.0;
    };

    class ComputeEnergyInfo : public BaseInfo
    {
      public:
        ComputeEnergyInfo(Impl*                        impl,
                          SizeT                        index,
                          Float                        dt,
                          cuda_tool::BufferView<Float> energy,
                          cuda_tool::SideStreams*      side_streams = nullptr)
            : BaseInfo(impl, index, dt)
            , m_energies(energy)
            , m_stream(side_streams)
        {
        }
        cuda_tool::BufferView<Float> energies() const noexcept;
        // Stream for every launch of this constraint's energy.
        cudaStream_t stream() const noexcept { return m_stream.get(); }

      private:
        friend class AffineBodyAnimator;
        cuda_tool::BufferView<Float> m_energies;
        cuda_tool::LazySideStream    m_stream;
    };

    class ComputeGradientHessianInfo : public BaseInfo
    {
      public:
        ComputeGradientHessianInfo(Impl* impl,
                                   SizeT index,
                                   Float dt,
                                   cuda_tool::DoubletVectorView<Float, 12> gradients,
                                   cuda_tool::TripletMatrixView<Float, 12> hessians,
                                   bool gradient_only,
                                   cuda_tool::SideStreams* side_streams = nullptr)
            : BaseInfo(impl, index, dt)
            , m_gradients(gradients)
            , m_hessians(hessians)
            , m_gradient_only(gradient_only)
            , m_stream(side_streams)
        {
        }
        cuda_tool::DoubletVectorView<Float, 12> gradients() const noexcept;
        cuda_tool::TripletMatrixView<Float, 12> hessians() const noexcept;
        bool                                    gradient_only() const noexcept;
        // Stream for every launch of this constraint's gradient/Hessian.
        cudaStream_t stream() const noexcept { return m_stream.get(); }

      private:
        friend class AffineBodyAnimator;
        cuda_tool::DoubletVectorView<Float, 12> m_gradients;
        cuda_tool::TripletMatrixView<Float, 12> m_hessians;
        bool                                    m_gradient_only = false;
        cuda_tool::LazySideStream               m_stream;
    };

    class ReportExtentInfo
    {
      public:
        void hessian_count(SizeT count) noexcept;
        void gradient_count(SizeT count) noexcept;
        void energy_count(SizeT count) noexcept;
        bool gradient_only() const noexcept
        {
            m_gradient_only_checked = true;
            return m_gradient_only;
        }
        void check(std::string_view name) const;

      private:
        friend class AffineBodyAnimator;
        friend class AffineBodyConstraint;
        SizeT        m_hessian_block_count    = 0;
        SizeT        m_gradient_segment_count = 0;
        SizeT        m_energy_count           = 0;
        bool         m_gradient_only          = false;
        mutable bool m_gradient_only_checked  = false;
    };

    class Impl
    {
      public:
        void init(backend::WorldVisitor& world);
        void step();
        void refresh_extents();

        S<const geometry::AttributeSlot<Float>> dt_attr;

        AffineBodyDynamics* affine_body_dynamics = nullptr;
        GlobalAnimator*     global_animator      = nullptr;
        SimSystemSlotCollection<AffineBodyConstraint> constraints;
        unordered_map<U64, SizeT>                     uid_to_constraint_index;

        vector<AnimatedGeoInfo>       anim_geo_infos;
        OffsetCountCollection<IndexT> constraint_geo_info_offsets_counts;

        OffsetCountCollection<IndexT> constraint_energy_offsets_counts;
        OffsetCountCollection<IndexT> constraint_gradient_offsets_counts;
        OffsetCountCollection<IndexT> constraint_hessian_offsets_counts;
    };

  private:
    friend class AffineBodyConstraint;
    void add_constraint(AffineBodyConstraint* constraint);  // only be called by AffineBodyConstraint

    friend class AffineBodyAnimatorLineSearchSubreporter;
    void compute_energy(ABDLineSearchReporter::ComputeEnergyInfo& info);  // only be called by AffineBodyAnimatorLineSearchSubreporter

    friend class AffineBodyAnimatorLinearSubsystemReporter;
    void compute_gradient_hessian(ABDLinearSubsystem::AssembleInfo& info);  // only be called by AffineBodyAnimatorLinearSubsystemReporter

    Impl m_impl;

    virtual void               do_init() override;
    virtual void               do_step() override;
    virtual void               do_build(BuildInfo& info) override;
    virtual span<const IndexT> do_energy_counts() const noexcept override
    {
        return m_impl.constraint_energy_offsets_counts.counts();
    }
};
}  // namespace uipc::backend::cuda

#include "details/affine_body_animator.inl"
