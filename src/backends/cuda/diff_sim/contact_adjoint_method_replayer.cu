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

    template <class T>
    static void copy(cuda_tool::DeviceBuffer<T>& destination, cuda_tool::CBufferView<T> source)
    {
        destination.resize_discard(source.size());
        destination.view().copy_from(source);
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
            m_fpt.record(frame, m_simplex->friction_PTs());
            m_fee.record(frame, m_simplex->friction_EEs());
            m_fpe.record(frame, m_simplex->friction_PEs());
            m_fpp.record(frame, m_simplex->friction_PPs());
        }
        if(m_plane)
        {
            m_ph.record(frame, m_plane->PHs());
            m_fph.record(frame, m_plane->friction_PHs());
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
            copy(state.friction_PT, m_fpt.at(frame));
            copy(state.friction_EE, m_fee.at(frame));
            copy(state.friction_PE, m_fpe.at(frame));
            copy(state.friction_PP, m_fpp.at(frame));
            ++state.friction_candidates_version;
        }
        if(m_plane)
        {
            m_plane->m_impl.PHs = m_ph.at(frame);
            copy(m_plane->m_impl.friction_PHs, m_fph.at(frame));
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
            m_fpt.capture_live(m_simplex->friction_PTs());
            m_fee.capture_live(m_simplex->friction_EEs());
            m_fpe.capture_live(m_simplex->friction_PEs());
            m_fpp.capture_live(m_simplex->friction_PPs());
        }
        if(m_plane)
        {
            m_live_ph = m_plane->PHs();
            m_fph.capture_live(m_plane->friction_PHs());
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
            copy(state.friction_PT, m_fpt.live());
            copy(state.friction_EE, m_fee.live());
            copy(state.friction_PE, m_fpe.live());
            copy(state.friction_PP, m_fpp.live());
            ++state.friction_candidates_version;
        }
        if(m_plane)
        {
            m_plane->m_impl.PHs = m_live_ph;
            copy(m_plane->m_impl.friction_PHs, m_fph.live());
        }
    }

    void do_clear() override
    {
        m_pt.clear();
        m_ee.clear();
        m_pe.clear();
        m_pp.clear();
        m_ph.clear();
        m_fpt.clear();
        m_fee.clear();
        m_fpe.clear();
        m_fpp.clear();
        m_fph.clear();
    }

    GlobalTrajectoryFilter*          m_trajectory = nullptr;
    SimplexTrajectoryFilter*         m_simplex    = nullptr;
    VertexHalfPlaneTrajectoryFilter* m_plane      = nullptr;
    FrameHistory<Vector4i>           m_pt, m_ee, m_fpt, m_fee;
    FrameHistory<Vector3i>           m_pe, m_fpe;
    FrameHistory<Vector2i>           m_pp, m_ph, m_fpp, m_fph;
    cuda_tool::CBufferView<Vector4i> m_live_pt, m_live_ee;
    cuda_tool::CBufferView<Vector3i> m_live_pe;
    cuda_tool::CBufferView<Vector2i> m_live_pp, m_live_ph;
};
REGISTER_SIM_SYSTEM(ContactAdjointMethodReplayer);
}  // namespace uipc::backend::cuda
