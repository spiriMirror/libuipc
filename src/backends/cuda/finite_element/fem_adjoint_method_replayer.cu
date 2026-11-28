#include <finite_element/fem_adjoint_method_replayer.h>
#include <finite_element/finite_element_method.h>

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(FEMAdjointMethodReplayer);

void FEMAdjointMethodReplayer::do_build(BuildInfo&)
{
    m_owner = &require<FiniteElementMethod>();
}

void FEMAdjointMethodReplayer::do_record(RecordInfo& info)
{
    auto& state = m_owner->m_impl;
    m_xs.record(info.frame(), state.xs.cview());
    m_predicted.record(info.frame(), state.x_tildes.cview());
    m_previous.record(info.frame(), state.x_prevs.cview());
    m_velocities.record(info.frame(), state.vs.cview());
    m_external_forces.record(info.frame(), state.vertex_external_forces.cview());
    m_external_accelerations.record(info.frame(),
                                    state.vertex_external_force_accs.cview());
}

void FEMAdjointMethodReplayer::do_replay(ReplayInfo& info)
{
    auto& state = m_owner->m_impl;
    m_xs.restore(info.frame(), state.xs.view());
    m_predicted.restore(info.frame(), state.x_tildes.view());
    m_previous.restore(info.frame(), state.x_prevs.view());
    m_velocities.restore(info.frame(), state.vs.view());
    m_external_forces.restore(info.frame(), state.vertex_external_forces.view());
    m_external_accelerations.restore(info.frame(),
                                     state.vertex_external_force_accs.view());
}

void FEMAdjointMethodReplayer::do_capture_live()
{
    auto& state = m_owner->m_impl;
    m_xs.capture_live(state.xs.cview());
    m_predicted.capture_live(state.x_tildes.cview());
    m_previous.capture_live(state.x_prevs.cview());
    m_velocities.capture_live(state.vs.cview());
    m_external_forces.capture_live(state.vertex_external_forces.cview());
    m_external_accelerations.capture_live(state.vertex_external_force_accs.cview());
}

void FEMAdjointMethodReplayer::do_restore_live()
{
    auto& state = m_owner->m_impl;
    m_xs.restore_live(state.xs.view());
    m_predicted.restore_live(state.x_tildes.view());
    m_previous.restore_live(state.x_prevs.view());
    m_velocities.restore_live(state.vs.view());
    m_external_forces.restore_live(state.vertex_external_forces.view());
    m_external_accelerations.restore_live(state.vertex_external_force_accs.view());
}

void FEMAdjointMethodReplayer::do_clear()
{
    m_xs.clear();
    m_predicted.clear();
    m_previous.clear();
    m_velocities.clear();
    m_external_forces.clear();
    m_external_accelerations.clear();
}
}  // namespace uipc::backend::cuda
