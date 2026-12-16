#include <sim_engine.h>
#include <time_integrator/time_integrator_manager.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <diff_sim/global_adjoint_method_replayer.h>

namespace uipc::backend::cuda
{
void SimEngine::record_adjoint_state()
{
    if(m_global_diff_sim_manager && m_global_adjoint_method_replayer)
    {
        m_global_adjoint_method_replayer->record(
            m_global_diff_sim_manager->is_grad_enabled(), m_current_frame);
    }
}

void SimEngine::do_advance()
{
    if(!try_activate_device())
        return;
    m_time_integrator_manager->validate_time_step();
    if(m_global_diff_sim_manager)
        m_global_diff_sim_manager->validate_configuration();
    switch(m_pipeline_type)
    {
        case SimEngine::PipelineType::Basic:
            advance();
            break;
        case SimEngine::PipelineType::AugmentedLagrangian:
            advance_AL();
            break;
        default:
            UIPC_ERROR_WITH_LOCATION("Unknown pipeline type");
            break;
    }
}
}  // namespace uipc::backend::cuda
