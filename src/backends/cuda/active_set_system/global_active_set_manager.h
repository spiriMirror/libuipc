#pragma once

#include <string>
#include <sim_system.h>
#include <utils/dump_utils.h>
#include <collision_detection/global_trajectory_filter.h>
#include <collision_detection/simplex_trajectory_filter.h>
#include <collision_detection/vertex_half_plane_trajectory_filter.h>

namespace uipc::backend::cuda
{

class ActiveSetReporter;
class ALStiffnessEstimator;
class GlobalVertexManager;

class GlobalActiveSetManager final : public SimSystem
{
  public:
    using SimSystem::SimSystem;

    class Impl;

    class NonPenetratePositionInfo
    {
      public:
        NonPenetratePositionInfo(Impl* impl, SizeT offset, SizeT count) noexcept;
        cuda_tool::BufferView<Vector3> non_penetrate_positions() const noexcept;

      private:
        friend class GlobalActiveSetManager;
        Impl* m_impl;
        SizeT m_offset;
        SizeT m_count;
    };

    class StiffnessEstimateInfo
    {
      public:
        StiffnessEstimateInfo(Impl* impl) noexcept;
        cuda_tool::BufferView<Float> mu_vertices(SizeT offset, SizeT count) const noexcept;
        Float dt() const noexcept;

      private:
        friend class GlobalActiveSetManager;
        Impl* m_impl;
    };

    class Impl
    {
      public:
        void init(WorldVisitor& world);

        SimSystemSlot<GlobalVertexManager> global_vertex_manager;
        SimSystemSlot<GlobalSimplicialSurfaceManager> global_simplicial_surface_manager;
        SimSystemSlot<GlobalTrajectoryFilter>  global_trajectory_filter;
        SimSystemSlot<SimplexTrajectoryFilter> simplex_trajectory_filter;
        SimSystemSlot<VertexHalfPlaneTrajectoryFilter> vertex_half_plane_trajectory_filter;
        SimSystemSlot<HalfPlane> half_plane;

        SimSystemSlotCollection<ActiveSetReporter>    active_set_reporters;
        SimSystemSlotCollection<ALStiffnessEstimator> stiffness_estimators;

        cuda_tool::DeviceBuffer<Float> mu_vertices;

        cuda_tool::DeviceBuffer<Vector2i> PH_idx;
        cuda_tool::DeviceBuffer<Float>    PH_lambda;
        cuda_tool::DeviceBuffer<int>      PH_cnt;

        cuda_tool::DeviceBuffer<int>     PHs;
        cuda_tool::DeviceBuffer<Float>   PH_d0, PH_slack;
        cuda_tool::DeviceBuffer<Vector3> PH_d_grad;

        cuda_tool::DeviceBuffer<Vector2i> PHs_friction;
        cuda_tool::DeviceBuffer<Float>    PH_lambda_friction;

        cuda_tool::DeviceBuffer<Vector2i> PT_idx;
        cuda_tool::DeviceBuffer<Float>    PT_lambda;
        cuda_tool::DeviceBuffer<int>      PT_cnt;

        cuda_tool::DeviceBuffer<Vector4i> PTs;
        cuda_tool::DeviceBuffer<Float>    PT_d0, PT_slack;
        cuda_tool::DeviceBuffer<Vector12> PT_d_grad;

        cuda_tool::DeviceBuffer<Vector4i> PTs_friction;
        cuda_tool::DeviceBuffer<Float>    PT_lambda_friction;

        cuda_tool::DeviceBuffer<Vector2i> EE_idx;
        cuda_tool::DeviceBuffer<Float>    EE_lambda;
        cuda_tool::DeviceBuffer<int>      EE_cnt;

        cuda_tool::DeviceBuffer<Vector4i> EEs;
        cuda_tool::DeviceBuffer<Float>    EE_d0, EE_slack;
        cuda_tool::DeviceBuffer<Vector12> EE_d_grad;

        cuda_tool::DeviceBuffer<Vector4i> EEs_friction;
        cuda_tool::DeviceBuffer<Float>    EE_lambda_friction;

        cuda_tool::DeviceBuffer<int64_t>  ij_hash_input;
        cuda_tool::DeviceBuffer<int64_t>  ij_hash;
        cuda_tool::DeviceBuffer<int>      sort_index_input;
        cuda_tool::DeviceBuffer<int>      sort_index;
        cuda_tool::DeviceBuffer<int>      offset, unique_flag;
        cuda_tool::DeviceVar<int>         total_count;
        cuda_tool::DeviceBuffer<Vector2i> tmp_idx;
        cuda_tool::DeviceBuffer<Float>    tmp_lambda;
        cuda_tool::DeviceBuffer<int>      tmp_cnt;

        cuda_tool::DeviceBuffer<Vector3> non_penetrate_positions;

        // Persistent scratch for Algorithm 3's per-vertex earliest-collision
        // filter. The pair buffers store max_v(min_i T_i) for each candidate.
        cuda_tool::DeviceBuffer<Float> vertex_min_candidate_toi;
        cuda_tool::DeviceBuffer<Float> PH_max_vertex_min_toi;
        cuda_tool::DeviceBuffer<Float> PT_max_vertex_min_toi;
        cuda_tool::DeviceBuffer<Float> EE_max_vertex_min_toi;

        Float                                   decay_factor;
        int                                     inactive_count_limit = 0;
        S<const geometry::AttributeSlot<Float>> dt_attr;
        Float                                   toi_threshold;
        Float                                   alpha_lower_bound;
        std::string                             mu_scale_mode;
        Float                                   mu_scale_diag_norm = 0.1;
        bool                                    energy_enabled;
        bool should_discard_friction_candidates = false;

        Float m_reserve_ratio = 1.5;

        template <typename U>
        void loose_resize(cuda_tool::DeviceBuffer<U>& buf, size_t new_size)
        {
            if(buf.capacity() < new_size)
                buf.reserve_discard(static_cast<size_t>(new_size * m_reserve_ratio) + 64);
            buf.resize_discard(new_size);
        }

        void init_mu();
        void init_mu_from_scalar(Float mu);
        void filter_active();
        void filter_new_candidates();
        void update_active_set();
        void linearize_constraints();
        void update_slack();
        void update_lambda();
        void update_friction();
        void clear_friction_candidates();
        void snapshot_friction_candidates();

        void record_non_penetrate_positions();
        void recover_non_penetrate_positions();
        void advance_non_penetrate_positions(Float alpha);
        void prepare_ccd();
        void post_ccd();
    };

    cuda_tool::CBufferView<int>      PHs() const;
    cuda_tool::CBufferView<Float>    PH_d0() const;
    cuda_tool::CBufferView<Vector3>  PH_d_grad() const;
    cuda_tool::CBufferView<Float>    PH_lambda() const;
    cuda_tool::CBufferView<int>      PH_cnt() const;
    cuda_tool::CBufferView<Vector2i> PHs_friction() const;
    cuda_tool::CBufferView<Float>    PH_lambda_friction() const;

    cuda_tool::CBufferView<Vector4i> PTs() const;
    cuda_tool::CBufferView<Float>    PT_d0() const;
    cuda_tool::CBufferView<Vector12> PT_d_grad() const;
    cuda_tool::CBufferView<Float>    PT_lambda() const;
    cuda_tool::CBufferView<int>      PT_cnt() const;
    cuda_tool::CBufferView<Vector4i> PTs_friction() const;
    cuda_tool::CBufferView<Float>    PT_lambda_friction() const;

    cuda_tool::CBufferView<Vector4i> EEs() const;
    cuda_tool::CBufferView<Float>    EE_d0() const;
    cuda_tool::CBufferView<Vector12> EE_d_grad() const;
    cuda_tool::CBufferView<Float>    EE_lambda() const;
    cuda_tool::CBufferView<int>      EE_cnt() const;
    cuda_tool::CBufferView<Vector4i> EEs_friction() const;
    cuda_tool::CBufferView<Float>    EE_lambda_friction() const;

    cuda_tool::CBufferView<Vector3> non_penetrate_positions() const;

    cuda_tool::CBufferView<Float> mu_vertices() const;
    //tex: $\Gamma$
    Float              decay_factor() const;
    Float              toi_threshold() const;
    Float              alpha_lower_bound() const;
    bool               is_enabled() const;
    const std::string& mu_scale_mode() const noexcept;
    Float              mu_scale_diag_norm() const noexcept;

  protected:
    void do_build() override;
    bool do_dump(DumpInfo&) override;
    bool do_try_recover(RecoverInfo&) override;
    void do_apply_recover(RecoverInfo&) override;
    void do_clear_recover(RecoverInfo&) override;

  private:
    friend class SimEngine;
    friend class GlobalVertexManager;
    void init();

    void init_mu();
    void init_mu_from_scalar(Float mu);
    void filter_active();
    void update_active_set();
    void linearize_constraints();
    void update_slack();
    void update_lambda();
    void update_friction();
    void clear_friction_candidates();
    void snapshot_friction_candidates();
    void require_discard_friction();
    void record_non_penetrate_positions();
    void recover_non_penetrate_positions();
    void advance_non_penetrate_positions(Float alpha);
    void prepare_ccd();
    void post_ccd();

    void enable();
    void disable();

    friend class ActiveSetReporter;
    void add_reporter(ActiveSetReporter* reporter);
    friend class ALStiffnessEstimator;
    void add_stiffness_estimator(ALStiffnessEstimator* estimator);

    struct ContactHistory
    {
        BufferDump pairs, multipliers, counts;
        bool       valid(SizeT first_limit, SizeT second_limit);
    };
    struct History
    {
        ContactHistory ph, pt, ee;
        BufferDump     positions;
    };
    template <typename Operation>
    bool visit_history(History& history, Operation&& operation);

    History m_recovery;
    Impl    m_impl;
};
}  // namespace uipc::backend::cuda
