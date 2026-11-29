#pragma once
#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>

namespace uipc::backend::cuda
{
class GlobalVertexManager;
class GlobalVertexAdjointMethodReplayer final : public AdjointMethodReplayer
{
  public:
    using AdjointMethodReplayer::AdjointMethodReplayer;

  private:
    void                  do_build(BuildInfo& info) override;
    void                  do_record(RecordInfo& info) override;
    void                  do_replay(ReplayInfo& info) override;
    void                  do_clear() override;
    void                  do_capture_live() override;
    void                  do_restore_live() override;
    GlobalVertexManager*  m_owner = nullptr;
    FrameHistory<Vector3> m_positions;
    FrameHistory<Vector3> m_previous;
    FrameHistory<Vector3> m_displacements;
};
}  // namespace uipc::backend::cuda
