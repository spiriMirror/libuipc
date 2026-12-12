#pragma once
#include <sim_system.h>
#include <sim_system_slot.h>

namespace uipc::backend::cuda
{
class AdjointMethodReplayer;
class SimEngine;
class GlobalLinearSystem;
class ContactExporterManager;

class GlobalAdjointMethodReplayer final : public SimSystem
{
  public:
    using SimSystem::SimSystem;

    class Impl;

    class ReplayInfo
    {
      public:
        auto frame() const { return m_frame; }

      private:
        friend class GlobalAdjointMethodReplayer;
        SizeT m_frame;
    };

    class RecordInfo
    {
      public:
        auto frame() const { return m_frame; }

      private:
        friend class GlobalAdjointMethodReplayer;
        SizeT m_frame;
    };

    class Impl
    {
      public:
        SimSystemSlotCollection<AdjointMethodReplayer> replayers;
        GlobalLinearSystem*     global_linear_system     = nullptr;
        ContactExporterManager* contact_exporter_manager = nullptr;

        vector<IndexT> frame_dof_offsets;
        vector<IndexT> frame_dof_counts;
    };

    IndexT dof_offset(SizeT frame) const;
    IndexT dof_count(SizeT frame) const;
    void   invalidate() noexcept
    {
        m_complete_tape = false;
        ++m_trajectory_version;
    }
    void parameters_applied() noexcept { m_complete_tape = true; }
    U64  trajectory_version() const noexcept { return m_trajectory_version; }

    class BackwardScope
    {
      public:
        explicit BackwardScope(GlobalAdjointMethodReplayer& owner);
        ~BackwardScope();
        BackwardScope(const BackwardScope&)            = delete;
        BackwardScope& operator=(const BackwardScope&) = delete;
        void           finish();

      private:
        GlobalAdjointMethodReplayer* m_owner;
    };

  private:
    virtual void do_build() override;
    virtual void do_apply_recover(RecoverInfo& info) override;

    friend class SimEngine;
    /**
     * @brief Trigger a stage to record the current state of the system.
     *
     * only be called by SimEngine::do_advance()
     */
    void record(bool enable_grad, SizeT frame);

    friend class AdjointMethod;
    /**
     * @brief Trigger a stage to replay the recorded state of the system at given frame.
     *
     * only be called by AdjointMethod
     */
    void replay(SizeT frame);
    void begin_backward();
    void end_backward();

    friend class AdjointMethodReplayer;
    // only be called by AdjointMethodReplayer
    void add_replayer(AdjointMethodReplayer* replayer);

    Impl  m_impl;
    SizeT m_live_frame  = 0;
    bool  m_in_backward = false;
    // The initial state is the empty prefix of a recorded trajectory.
    bool m_complete_tape      = true;
    U64  m_trajectory_version = 0;
};
}  // namespace uipc::backend::cuda
