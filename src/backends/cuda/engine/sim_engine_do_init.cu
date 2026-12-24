#include <fstream>
#include <sim_engine.h>
#include <uipc/common/log.h>
#include <animator/global_animator.h>
#include <external_force/global_external_force_manager.h>
#include <collision_detection/global_trajectory_filter.h>
#include <dytopo_effect_system/global_dytopo_effect_manager.h>
#include <contact_system/global_contact_manager.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <global_geometry/global_simplicial_surface_manager.h>
#include <global_geometry/global_vertex_manager.h>
#include <line_search/line_searcher.h>
#include <linear_system/global_linear_system.h>
#include <diff_sim/global_adjoint_method_replayer.h>
#include <diff_sim/initial_state_diff.h>
#include <diff_sim/binding_support.h>
#include <affine_body/affine_body_dynamics.h>
#include <finite_element/finite_element_method.h>
#include <global_geometry/global_body_manager.h>
#include <affine_body/inter_affine_body_constitution_manager.h>
#include <newton_tolerance/newton_tolerance_manager.h>
#include <time_integrator/time_integrator_manager.h>
#include <active_set_system/global_active_set_manager.h>
#include <pipeline/ipc_pipeline_flag.h>
#include <pipeline/al_ipc_pipeline_flag.h>

namespace uipc::backend::cuda
{
void SimEngine::build()
{
    // 1) build all systems
    build_systems();

    // 2) find those engine-aware topo systems

    // Basic Pipeline Systems
    m_global_vertex_manager    = &require<GlobalVertexManager>();
    m_global_body_manager      = &require<GlobalBodyManager>();
    m_time_integrator_manager  = &require<TimeIntegratorManager>();
    m_line_searcher            = &require<LineSearcher>();
    m_global_linear_system     = &require<GlobalLinearSystem>();
    m_newton_tolerance_manager = &require<NewtonToleranceManager>();

    m_global_simplicial_surface_manager = find<GlobalSimplicialSurfaceManager>();
    m_global_dytopo_effect_manager   = find<GlobalDyTopoEffectManager>();
    m_global_contact_manager         = find<GlobalContactManager>();
    m_global_trajectory_filter       = find<GlobalTrajectoryFilter>();
    m_global_animator                = find<GlobalAnimator>();
    m_global_external_force_manager  = find<GlobalExternalForceManager>();
    m_global_diff_sim_manager        = find<GlobalDiffSimManager>();
    m_global_adjoint_method_replayer = find<GlobalAdjointMethodReplayer>();

    m_affine_body_dynamics = find<AffineBodyDynamics>();
    m_inter_affine_body_constitution_manager =
        find<InterAffineBodyConstitutionManager>();
    m_finite_element_method = find<FiniteElementMethod>();

    // Augmented Lagrangian Pipeline Systems
    m_global_active_set_manager = find<GlobalActiveSetManager>();


    // 3) dump system info
    dump_system_info();
}

void SimEngine::init_scene()
{
    auto& info     = world().scene().config();
    m_dump_surface = info.find<IndexT>("extras/debug/dump_surface");

    m_dt                  = info.find<Float>("dt");
    m_newton_velocity_tol = info.find<Float>("newton/velocity_tol");
    m_newton_max_iter     = info.find<IndexT>("newton/max_iter");
    m_newton_min_iter     = info.find<IndexT>("newton/min_iter");
    m_ccd_tol             = info.find<Float>("newton/ccd_tol");

    m_semi_implicit_enabled =
        info.find<IndexT>("newton/semi_implicit/enable")->view()[0];
    m_semi_implicit_beta_tol =
        info.find<Float>("newton/semi_implicit/beta_tol")->view()[0];
    m_semi_implicit_kmin = info.find<IndexT>("newton/semi_implicit/K_min");

    m_strict_mode = info.find<IndexT>("extras/strict_mode/enable");

    m_friction_enabled = info.find<IndexT>("contact/friction/enable")->view()[0];
    auto friction_model_attr = info.find<std::string>("contact/friction_model");
    const std::string friction_model = friction_model_attr ?
                                           friction_model_attr->view()[0] :
                                           std::string{"ipc_friction"};
    m_al_friction_enabled = m_global_contact_manager && m_friction_enabled
                            && (friction_model == "al_friction");

    Vector3 gravity = info.find<Vector3>("gravity")->view()[0];

    auto alipc = find<ALIPCPipelineFlag>();
    auto ipc   = find<IPCPipelineFlag>();
    if(alipc)
    {
        logger::info("Pipeline: Augmented Lagrangian IPC");
        m_pipeline_type = PipelineType::AugmentedLagrangian;
    }
    else if(ipc)
    {
        m_pipeline_type = PipelineType::Basic;
    }

    else
    {
        throw SimEngineException("No valid pipeline flag found in the scene!");
    }

    if(m_global_diff_sim_manager && alipc)
    {
        throw SimEngineException("Differentiation of AL-IPC multiplier history is not implemented; use the IPC contact constitution for differentiable simulations.");
    }

    if(m_al_friction_enabled && alipc)
    {
        throw SimEngineException("contact/friction_model = 'al_friction' is only supported with contact/constitution = 'ipc'.");
    }

    if(m_global_diff_sim_manager && m_al_friction_enabled)
    {
        throw SimEngineException("Differentiation of AL friction multiplier history is not implemented; use contact/friction_model = 'ipc_friction' for differentiable simulations.");
    }

    if(m_al_friction_enabled)
    {
        logger::info("Friction Model: Moreau-Yosida Augmented Lagrangian (al_friction)");
    }


    // 1. Before Common Scene Initialization
    {
        if(m_affine_body_dynamics)
            m_affine_body_dynamics->init();
        if(m_inter_affine_body_constitution_manager)
            m_inter_affine_body_constitution_manager->init();
        if(m_finite_element_method)
            m_finite_element_method->init();
        m_global_body_manager->init();
    }

    // 2. Common Scene Initialization Phase
    event_init_scene();

    // 3. After Common Scene Initialization
    // 3.1 Forwards
    {
        m_global_vertex_manager->init();
        m_global_simplicial_surface_manager->init();
        if(m_global_dytopo_effect_manager)
            m_global_dytopo_effect_manager->init();
        if(m_global_contact_manager)
            m_global_contact_manager->init();
        if(m_global_animator)
            m_global_animator->init();
        if(m_global_external_force_manager)
            m_global_external_force_manager->init();
        if(m_global_active_set_manager)
            m_global_active_set_manager->init();

        m_line_searcher->init();
        m_global_linear_system->init();
        m_time_integrator_manager->init();
        m_newton_tolerance_manager->init();
    }

    // 3.2 Backwards (if needed)
    {
        if(m_global_diff_sim_manager)
            m_global_diff_sim_manager->init();
        // Resolve initial-input masks after all forward constraints and native
        // state initialization have established their final motion policies.
        if(auto* initial_states = find<InitialStateDiff>())
            initial_states->init();
    }
}

void SimEngine::do_init(InitInfo& info)
{
    if(!try_activate_device())
        return;
    try
    {
        auto scene = world().scene();
        if(scene.config().find<IndexT>("diff_sim/enable")->view()[0])
            validate_differentiable_bindings(scene);

        // 1. Build all the systems and their dependencies
        m_state = SimEngineState::BuildSystems;
        build();

        // 2. Trigger the init_scene event, systems register their actions will be called here
        m_state = SimEngineState::InitScene;
        init_scene();

        // 3. Any creation and deletion of objects after this point will be pending
        world().scene().begin_pending();
    }
    catch(const SimEngineException& e)
    {
        logger::error("SimEngine init error: {}", e.what());
        status().push_back(core::EngineStatus::error(e.what()));
    }
}
}  // namespace uipc::backend::cuda
