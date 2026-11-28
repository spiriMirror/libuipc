#include <affine_body/abd_adjoint_method_replayer.h>
#include <affine_body/affine_body_dynamics.h>

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(ABDAdjointMethodReplayer);

void ABDAdjointMethodReplayer::do_build(BuildInfo&)
{
    m_owner = &require<AffineBodyDynamics>();
}

void ABDAdjointMethodReplayer::do_record(RecordInfo& info)
{
    auto& state = m_owner->m_impl;
    m_qs.record(info.frame(), state.body_id_to_q.cview());
    m_predicted.record(info.frame(), state.body_id_to_q_tilde.cview());
    m_previous.record(info.frame(), state.body_id_to_q_prev.cview());
    m_velocities.record(info.frame(), state.body_id_to_q_v.cview());
    m_external_forces.record(info.frame(), state.body_id_to_external_force.cview());
    m_external_accelerations.record(info.frame(),
                                    state.body_id_to_external_force_acc.cview());
}

void ABDAdjointMethodReplayer::do_replay(ReplayInfo& info)
{
    auto& state = m_owner->m_impl;
    m_qs.restore(info.frame(), state.body_id_to_q.view());
    m_predicted.restore(info.frame(), state.body_id_to_q_tilde.view());
    m_previous.restore(info.frame(), state.body_id_to_q_prev.view());
    m_velocities.restore(info.frame(), state.body_id_to_q_v.view());
    m_external_forces.restore(info.frame(), state.body_id_to_external_force.view());
    m_external_accelerations.restore(info.frame(),
                                     state.body_id_to_external_force_acc.view());
}

void ABDAdjointMethodReplayer::do_capture_live()
{
    auto& state = m_owner->m_impl;
    m_qs.capture_live(state.body_id_to_q.cview());
    m_predicted.capture_live(state.body_id_to_q_tilde.cview());
    m_previous.capture_live(state.body_id_to_q_prev.cview());
    m_velocities.capture_live(state.body_id_to_q_v.cview());
    m_external_forces.capture_live(state.body_id_to_external_force.cview());
    m_external_accelerations.capture_live(state.body_id_to_external_force_acc.cview());
}

void ABDAdjointMethodReplayer::do_restore_live()
{
    auto& state = m_owner->m_impl;
    m_qs.restore_live(state.body_id_to_q.view());
    m_predicted.restore_live(state.body_id_to_q_tilde.view());
    m_previous.restore_live(state.body_id_to_q_prev.view());
    m_velocities.restore_live(state.body_id_to_q_v.view());
    m_external_forces.restore_live(state.body_id_to_external_force.view());
    m_external_accelerations.restore_live(state.body_id_to_external_force_acc.view());
}

void ABDAdjointMethodReplayer::do_clear()
{
    m_qs.clear();
    m_predicted.clear();
    m_previous.clear();
    m_velocities.clear();
    m_external_forces.clear();
    m_external_accelerations.clear();
}
}  // namespace uipc::backend::cuda
