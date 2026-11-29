#include <global_geometry/global_vertex_adjoint_method_replayer.h>
#include <global_geometry/global_vertex_manager.h>

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(GlobalVertexAdjointMethodReplayer);

void GlobalVertexAdjointMethodReplayer::do_build(BuildInfo&)
{
    m_owner = &require<GlobalVertexManager>();
}

void GlobalVertexAdjointMethodReplayer::do_record(RecordInfo& info)
{
    auto& state = m_owner->m_impl;
    m_positions.record(info.frame(), state.positions.cview());
    m_previous.record(info.frame(), state.prev_positions.cview());
    m_displacements.record(info.frame(), state.displacements.cview());
}

void GlobalVertexAdjointMethodReplayer::do_replay(ReplayInfo& info)
{
    auto& state = m_owner->m_impl;
    m_positions.restore(info.frame(), state.positions.view());
    m_previous.restore(info.frame(), state.prev_positions.view());
    m_displacements.restore(info.frame(), state.displacements.view());
}

void GlobalVertexAdjointMethodReplayer::do_capture_live()
{
    auto& state = m_owner->m_impl;
    m_positions.capture_live(state.positions.cview());
    m_previous.capture_live(state.prev_positions.cview());
    m_displacements.capture_live(state.displacements.cview());
}

void GlobalVertexAdjointMethodReplayer::do_restore_live()
{
    auto& state = m_owner->m_impl;
    m_positions.restore_live(state.positions.view());
    m_previous.restore_live(state.prev_positions.view());
    m_displacements.restore_live(state.displacements.view());
}

void GlobalVertexAdjointMethodReplayer::do_clear()
{
    m_positions.clear();
    m_previous.clear();
    m_displacements.clear();
}
}  // namespace uipc::backend::cuda
