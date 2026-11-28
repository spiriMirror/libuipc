#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>
#include <collision_detection/global_trajectory_filter.h>
#include <collision_detection/simplex_trajectory_filter.h>
#include <collision_detection/vertex_half_plane_trajectory_filter.h>

namespace uipc::backend::cuda
{
class ContactAdjointMethodReplayer final : public AdjointMethodReplayer
{
  public:
    using AdjointMethodReplayer::AdjointMethodReplayer;

  private:
    void do_build(BuildInfo&) override
    {
        m_trajectory = find<GlobalTrajectoryFilter>();
    }

    void resolve_filters()
    {
        if(m_trajectory)
        {
            auto simplex = m_trajectory->find<SimplexTrajectoryFilter>();
            auto plane = m_trajectory->find<VertexHalfPlaneTrajectoryFilter>();
            m_simplex  = simplex ? simplex.view() : nullptr;
            m_plane    = plane ? plane.view() : nullptr;
        }
    }

    void do_record(RecordInfo& info) override
    {
        resolve_filters();
        const auto frame = info.frame();
        if(m_simplex)
        {
            m_pt.record(frame, m_simplex->PTs());
            m_ee.record(frame, m_simplex->EEs());
            m_pe.record(frame, m_simplex->PEs());
            m_pp.record(frame, m_simplex->PPs());
        }
        if(m_plane)
        {
            m_ph.record(frame, m_plane->PHs());
        }
    }

    void do_replay(ReplayInfo& info) override
    {
        const auto frame = info.frame();
        if(m_simplex)
        {
            auto& state = m_simplex->m_impl;
            state.PTs   = m_pt.at(frame);
            state.EEs   = m_ee.at(frame);
            state.PEs   = m_pe.at(frame);
            state.PPs   = m_pp.at(frame);
        }
        if(m_plane)
        {
            m_plane->m_impl.PHs = m_ph.at(frame);
        }
    }

    void do_capture_live() override
    {
        resolve_filters();
        if(m_simplex)
        {
            m_live_pt = m_simplex->PTs();
            m_live_ee = m_simplex->EEs();
            m_live_pe = m_simplex->PEs();
            m_live_pp = m_simplex->PPs();
        }
        if(m_plane)
        {
            m_live_ph = m_plane->PHs();
        }
    }

    void do_restore_live() override
    {
        if(m_simplex)
        {
            auto& state = m_simplex->m_impl;
            state.PTs   = m_live_pt;
            state.EEs   = m_live_ee;
            state.PEs   = m_live_pe;
            state.PPs   = m_live_pp;
        }
        if(m_plane)
        {
            m_plane->m_impl.PHs = m_live_ph;
        }
    }

    void do_clear() override
    {
        m_pt.clear();
        m_ee.clear();
        m_pe.clear();
        m_pp.clear();
        m_ph.clear();
    }

    GlobalTrajectoryFilter*          m_trajectory = nullptr;
    SimplexTrajectoryFilter*         m_simplex    = nullptr;
    VertexHalfPlaneTrajectoryFilter* m_plane      = nullptr;
    FrameHistory<Vector4i>           m_pt, m_ee;
    FrameHistory<Vector3i>           m_pe;
    FrameHistory<Vector2i>           m_pp, m_ph;
    cuda_tool::CBufferView<Vector4i> m_live_pt, m_live_ee;
    cuda_tool::CBufferView<Vector3i> m_live_pe;
    cuda_tool::CBufferView<Vector2i> m_live_pp, m_live_ph;
};
REGISTER_SIM_SYSTEM(ContactAdjointMethodReplayer);
}  // namespace uipc::backend::cuda
