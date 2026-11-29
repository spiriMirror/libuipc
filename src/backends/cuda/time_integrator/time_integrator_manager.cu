#include <time_integrator/time_integrator_manager.h>
#include <time_integrator/time_integrator.h>
#include <time_integrator/bdf2_flag.h>
#include <cmath>

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(TimeIntegratorManager);

void TimeIntegratorManager::do_build()
{
    m_impl.dt_attr = world().scene().config().find<Float>("dt");
    UIPC_ASSERT(m_impl.dt_attr, "Scene config must have a 'dt' attribute.");
    m_impl.uses_bdf2  = find<BDF2Flag>() != nullptr;
    m_impl.initial_dt = m_impl.dt_attr->view()[0];
}

void TimeIntegratorManager::validate_time_step() const
{
    if(m_impl.uses_bdf2)
    {
        const Float dt = m_impl.dt_attr->view()[0];
        UIPC_ASSERT_THROW(std::isfinite(dt) && dt > 0 && dt == m_impl.initial_dt,
                          "BDF2 requires a fixed positive time step throughout the trajectory");
    }
}

bool TimeIntegratorManager::matches_checkpoint(const Json& metadata) const
{
    // Older checkpoints carry no scheme or timestep. Their caller must
    // supply the same simulation configuration as the original world.
    if(!metadata.contains("integrator") && !metadata.contains("dt"))
        return true;
    return metadata.contains("integrator") && metadata.contains("dt")
           && metadata["integrator"] == (m_impl.uses_bdf2 ? "bdf2" : "bdf1")
           && metadata["dt"].is_number()
           && (!m_impl.uses_bdf2 || metadata["dt"].get<Float>() == m_impl.initial_dt);
}

void TimeIntegratorManager::init()
{
    // Initialize the time integrators
    for(auto& integrator : m_impl.time_integrators.view())
    {
        integrator->init();
    }
}
void TimeIntegratorManager::predict_dof()
{
    // Predict the degrees of freedom for each time integrator
    Float dt = m_impl.dt_attr->view()[0];
    for(auto& integrator : m_impl.time_integrators.view())
    {
        PredictDofInfo info;
        info.m_dt = dt;
        integrator->predict_dof(info);
    }
}

void TimeIntegratorManager::update_state()
{
    // Update the state for each time integrator
    Float dt = m_impl.dt_attr->view()[0];
    for(auto& integrator : m_impl.time_integrators.view())
    {
        UpdateVelocityInfo info;
        info.m_dt = dt;
        integrator->update_state(info);
    }
}

void TimeIntegratorManager::add_integrator(TimeIntegrator* integrator)
{
    UIPC_ASSERT(integrator != nullptr, "Integrator cannot be null.");
    check_state(SimEngineState::BuildSystems, "add_integrator()");
    m_impl.time_integrators.register_sim_system(*integrator);
}
}  // namespace uipc::backend::cuda