/*
 * NVIDIA contributions: frame statistics of active-set and
 * trajectory-candidate reuse.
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
#include <type_define.h>
#include <sstream>
#include <sim_engine_state.h>
#include <backends/common/sim_engine.h>
#include <sim_action_collection.h>

namespace uipc::backend::cuda
{
class GlobalVertexManager;
class GlobalSimplicialSurfaceManager;
class GlobalBodyManager;
class GlobalContactManager;
class GlobalDyTopoEffectManager;
class GlobalTrajectoryFilter;
class GlobalActiveSetManager;

class TimeIntegratorManager;
class LineSearcher;
class GlobalLinearSystem;
class GlobalAnimator;
class GlobalExternalForceManager;
class GlobalDiffSimManager;

class GlobalAdjointMethodReplayer;
class AffineBodyDynamics;
class FiniteElementMethod;
class InterAffineBodyConstitutionManager;
class NewtonToleranceManager;

class SimEngine final : public backend::SimEngine
{
    friend class SimSystem;

  public:
    enum class PipelineType
    {
        Basic,
        AugmentedLagrangian
    };

    SimEngine(EngineCreateInfo*);
    virtual ~SimEngine();

    SimEngine(const SimEngine&)            = delete;
    SimEngine& operator=(const SimEngine&) = delete;

    SimEngineState state() const noexcept;
    bool           is_backward() const noexcept { return m_is_backward; }
    bool           has_diff_system() const noexcept
    {
        return m_global_diff_sim_manager != nullptr;
    }
    bool frame_completed() const noexcept { return m_frame_completed; }

    SizeT newton_iter() const noexcept;
    SizeT line_search_iter() const noexcept;
    void  activate_device() const;

  private:
    bool          try_activate_device();
    virtual void  do_init(InitInfo& info) override;
    virtual void  do_advance() override;
    virtual void  do_sync() override;
    virtual void  do_retrieve() override;
    virtual SizeT get_frame() const override;
    virtual Json  do_frame_stats() const override;


    virtual bool do_dump(DumpInfo&) override;
    virtual bool do_try_recover(RecoverInfo&) override;
    virtual void do_apply_recover(RecoverInfo&) override;
    virtual void do_clear_recover(RecoverInfo&) override;

    void build();
    void init_scene();
    void set_pipeline_type();
    void advance();
    void advance_AL();
    void step_animation_and_external_forces();
    void reset_frame_stats();
    void dump_global_surface();
    void dump_global_surface_pre_ccd(SizeT newton_iter);

    std::stringstream m_string_stream;
    SimEngineState    m_state = SimEngineState::None;

    // Events
    SimActionCollection<void()> m_on_init_scene;
    void                        event_init_scene();
    SimActionCollection<void()> m_on_rebuild_scene;
    void                        event_rebuild_scene();
    SimActionCollection<void()> m_on_write_scene;
    void                        event_write_scene();


  private:
    // Aware Top Systems
    GlobalVertexManager* m_global_vertex_manager = nullptr;
    GlobalSimplicialSurfaceManager* m_global_simplicial_surface_manager = nullptr;
    GlobalBodyManager*         m_global_body_manager          = nullptr;
    GlobalContactManager*      m_global_contact_manager       = nullptr;
    GlobalDyTopoEffectManager* m_global_dytopo_effect_manager = nullptr;
    GlobalTrajectoryFilter*    m_global_trajectory_filter     = nullptr;

    TimeIntegratorManager*  m_time_integrator_manager  = nullptr;
    LineSearcher*           m_line_searcher            = nullptr;
    GlobalLinearSystem*     m_global_linear_system     = nullptr;
    NewtonToleranceManager* m_newton_tolerance_manager = nullptr;

    GlobalAnimator*              m_global_animator                = nullptr;
    GlobalExternalForceManager*  m_global_external_force_manager  = nullptr;
    GlobalDiffSimManager*        m_global_diff_sim_manager        = nullptr;
    GlobalActiveSetManager*      m_global_active_set_manager      = nullptr;
    GlobalAdjointMethodReplayer* m_global_adjoint_method_replayer = nullptr;
    AffineBodyDynamics*          m_affine_body_dynamics           = nullptr;
    InterAffineBodyConstitutionManager* m_inter_affine_body_constitution_manager = nullptr;
    FiniteElementMethod* m_finite_element_method = nullptr;

    SizeT m_current_frame    = 0;
    int   m_device_id        = -1;
    bool  m_is_backward      = false;
    SizeT m_newton_iter      = 0;
    SizeT m_line_search_iter = 0;

    SizeT m_frame_newton_iterations        = 0;
    SizeT m_frame_line_search_trials       = 0;
    SizeT m_frame_linear_solver_iterations = 0;
    bool  m_frame_completed                = false;
    bool  m_frame_converged                = false;
    bool  m_frame_hit_newton_limit         = false;
    bool  m_frame_hit_line_search_limit    = false;
    Float m_frame_last_line_search_alpha   = 1.0;
    Float m_frame_last_ccd_toi             = 1.0;
    Float m_frame_last_cfl_alpha           = 1.0;
    bool  m_frame_active_set_reused        = false;
    SizeT m_frame_trajectory_reuses        = 0;

    bool  m_semi_implicit_enabled  = true;
    Float m_semi_implicit_beta_tol = 1e-3;
    Float m_newton_scene_tol       = 0.01;

    bool         m_friction_enabled    = false;
    bool         m_al_friction_enabled = false;
    PipelineType m_pipeline_type       = PipelineType::Basic;

    template <typename T>
    using CAS = S<const geometry::AttributeSlot<T>>;

    CAS<Float>  m_dt;
    CAS<Float>  m_newton_velocity_tol;
    CAS<IndexT> m_newton_max_iter;
    CAS<IndexT> m_newton_min_iter;
    CAS<IndexT> m_semi_implicit_kmin;
    CAS<IndexT> m_strict_mode;
    CAS<Float>  m_ccd_tol;
    CAS<IndexT> m_dump_surface;

    friend class GlobalAdjointMethodReplayer;
    void record_adjoint_state();
};
}  // namespace uipc::backend::cuda
