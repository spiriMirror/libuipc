#pragma once
#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>

namespace uipc::backend::cuda
{
class AffineBodyDynamics;
class ABDAdjointMethodReplayer final : public AdjointMethodReplayer
{
  public:
    using AdjointMethodReplayer::AdjointMethodReplayer;

  private:
    void                   do_build(BuildInfo& info) override;
    void                   do_record(RecordInfo& info) override;
    void                   do_replay(ReplayInfo& info) override;
    void                   do_clear() override;
    void                   do_capture_live() override;
    void                   do_restore_live() override;
    AffineBodyDynamics*    m_owner = nullptr;
    FrameHistory<Vector12> m_qs;
    FrameHistory<Vector12> m_predicted;
    FrameHistory<Vector12> m_previous;
    FrameHistory<Vector12> m_velocities;
    FrameHistory<Vector12> m_external_forces;
    FrameHistory<Vector12> m_external_accelerations;
};
}  // namespace uipc::backend::cuda
