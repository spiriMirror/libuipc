#include <diff_sim/global_adjoint_method_replayer.h>
#include <diff_sim/adjoint_index_extent.h>
#include <diff_sim/adjoint_method_replayer.h>
#include <sim_engine.h>
#include <linear_system/global_linear_system.h>
#include <contact_system/contact_exporter_manager.h>

namespace uipc::backend
{
template <>
class backend::SimSystemCreator<cuda::GlobalAdjointMethodReplayer>
{
  public:
    static U<cuda::GlobalAdjointMethodReplayer> create(SimEngine& engine)
    {
        auto scene = dynamic_cast<cuda::SimEngine&>(engine).world().scene();
        if(!scene.config().find<IndexT>("diff_sim/enable")->view()[0])
            return nullptr;
        return uipc::make_unique<cuda::GlobalAdjointMethodReplayer>(engine);
    }
};
}  // namespace uipc::backend

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(GlobalAdjointMethodReplayer);

GlobalAdjointMethodReplayer::BackwardScope::BackwardScope(GlobalAdjointMethodReplayer& owner)
    : m_owner(&owner)
{
    m_owner->begin_backward();
}

GlobalAdjointMethodReplayer::BackwardScope::~BackwardScope()
{
    if(m_owner)
    {
        try
        {
            finish();
        }
        catch(...)
        {
            // finish() has invalidated the trajectory and recorded the
            // restoration failure. Preserve the original backward exception.
        }
    }
}

void GlobalAdjointMethodReplayer::BackwardScope::finish()
{
    if(m_owner)
    {
        auto& owner = *m_owner;
        m_owner     = nullptr;
        try
        {
            owner.end_backward();
        }
        catch(...)
        {
            // A failed device switch or restore leaves the live state
            // incomplete. Do not retry the restore during stack unwinding.
            owner.invalidate();
            owner.m_in_backward          = false;
            owner.engine().m_is_backward = false;
            owner.engine().status().push_back(core::EngineStatus::error(
                "Failed to restore the live simulation state after backward replay"));
            throw;
        }
    }
}

void GlobalAdjointMethodReplayer::begin_backward()
{
    engine().activate_device();
    UIPC_ASSERT_THROW(m_complete_tape && engine().frame() > 0
                          && engine().frame() + 1 == m_impl.frame_dof_counts.size(),
                      "Backward requires a complete, converged recorded trajectory with unchanged parameters. "
                      "Record again from frame 0 after recovery, an unrecorded frame, or an external state write. "
                      "Reapply the physical parameters before recording");
    UIPC_ASSERT(!m_in_backward, "A reverse traversal is already active");
    m_live_frame = engine().frame();
    for(auto& replayer : m_impl.replayers.view())
        replayer->do_capture_live();
    m_in_backward          = true;
    engine().m_is_backward = true;
}

void GlobalAdjointMethodReplayer::end_backward()
{
    engine().activate_device();
    UIPC_ASSERT(m_in_backward, "No reverse traversal is active");
    for(auto& replayer : m_impl.replayers.view())
        replayer->do_restore_live();
    engine().m_current_frame = m_live_frame;
    m_in_backward            = false;
    engine().m_is_backward   = false;
    if(m_impl.contact_exporter_manager)
        m_impl.contact_exporter_manager->invalidate_after_replay();
}

IndexT GlobalAdjointMethodReplayer::dof_offset(SizeT frame) const
{
    UIPC_ASSERT(frame >= 1 && frame < m_impl.frame_dof_offsets.size(),
                "Frame out of range, frame={}, frame_dof_offsets.size={}, why can it happen?",
                frame,
                m_impl.frame_dof_offsets.size());

    return m_impl.frame_dof_offsets[frame];
}

IndexT GlobalAdjointMethodReplayer::dof_count(SizeT frame) const
{
    UIPC_ASSERT(frame >= 1 && frame < m_impl.frame_dof_counts.size(),
                "Frame out of range, frame={}, frame_dof_counts.size={}, why can it happen?",
                frame,
                m_impl.frame_dof_counts.size());

    return m_impl.frame_dof_counts[frame];
}

void GlobalAdjointMethodReplayer::do_build()
{
    m_impl.global_linear_system     = &require<GlobalLinearSystem>();
    m_impl.contact_exporter_manager = find<ContactExporterManager>();

    m_impl.frame_dof_counts.reserve(1024);
    m_impl.frame_dof_offsets.reserve(1024);
}

void GlobalAdjointMethodReplayer::add_replayer(AdjointMethodReplayer* replayer)
{
    check_state(SimEngineState::BuildSystems, "add_replayer()");
    m_impl.replayers.register_sim_system(*replayer);
}

void GlobalAdjointMethodReplayer::do_apply_recover(RecoverInfo& info)
{
    // Checkpoints contain live state, not the full differentiated trajectory.
    invalidate();
    // Frame zero has an empty prefix. With a physical design, its restored
    // motion must first be synchronized with the currently bound parameters.
    m_complete_tape =
        info.frame() == 0 && world().scene().diff_sim().parameters().size() == 0;
    for(auto& replayer : m_impl.replayers.view())
        replayer->clear();
    m_impl.frame_dof_counts.assign(info.frame() + 1, 0);
    m_impl.frame_dof_offsets.assign(info.frame() + 1, 0);
}

void GlobalAdjointMethodReplayer::record(bool enable_grad, SizeT frame)
{
    ++m_trajectory_version;
    // A frame-zero state write can replace a parameter-bound input. Recording
    // frame one cannot restore that binding. Only applying parameters can.
    m_complete_tape = m_complete_tape && enable_grad && engine().m_frame_converged;
    // 1. Update frame dof counts and offsets
    {
        if(frame == 1)  // clear the frame records when frame == 1 (reset)
        {
            m_impl.frame_dof_counts.clear();
            m_impl.frame_dof_offsets.clear();

            m_impl.frame_dof_counts.push_back(0);   // invalid frame 0
            m_impl.frame_dof_offsets.push_back(0);  // invalid frame 0

            for(auto& replayer : m_impl.replayers.view())
            {
                replayer->clear();
            }
        }


        UIPC_ASSERT(m_impl.frame_dof_counts.size() == frame,
                    "Frame mismatch, frame_dof_counts.size={}, frame={}, why can it happen?",
                    m_impl.frame_dof_counts.size(),
                    frame);


        auto dof_count = m_impl.global_linear_system->dof_count();
        UIPC_ASSERT(!m_complete_tape || frame == 1
                        || dof_count == m_impl.frame_dof_counts[1],
                    "The differentiated trajectory requires a fixed DoF layout");

        const SizeT offset = static_cast<SizeT>(m_impl.frame_dof_offsets.back())
                             + static_cast<SizeT>(m_impl.frame_dof_counts.back());
        checked_adjoint_extent(offset, dof_count, "Stacked trajectory DoFs");
        m_impl.frame_dof_offsets.push_back(static_cast<IndexT>(offset));
        m_impl.frame_dof_counts.push_back(static_cast<IndexT>(dof_count));
    }

    // 2. Let AdjointMethodReplayers record themselves
    if(m_complete_tape)
    {
        Timer timer{"Adjoint Method Record State"};
        auto  view = m_impl.replayers.view();
        for(auto& replayer : view)
        {
            RecordInfo info;
            info.m_frame = frame;
            replayer->record(info);
        }
    }
}

void GlobalAdjointMethodReplayer::replay(SizeT frame)
{
    // replay to the frame
    engine().m_current_frame = frame;
    auto view                = m_impl.replayers.view();
    for(auto& replayer : view)
    {
        ReplayInfo info;
        info.m_frame = frame;
        replayer->replay(info);
    }
}
}  // namespace uipc::backend::cuda
