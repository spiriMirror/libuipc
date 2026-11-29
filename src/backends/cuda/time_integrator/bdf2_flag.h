#pragma once
#include <sim_system.h>

namespace uipc::backend::cuda
{
class FEMBDF2State;
class ABDBDF2State;
/*
* @brief FEM/ABD BDF2 Flag
*
* This is a flag class, by `require<BDF2Flag>()` you can easily shutdown your dependent
* systems if the BDF2 integration method is not enabled.
*/
class BDF2Flag final : public SimSystem
{
  public:
    using SimSystem::SimSystem;

    // A state jump in one body invalidates the history of a coupled step.
    void restart_after_state_write();

  private:
    friend class FEMBDF2State;
    friend class ABDBDF2State;
    FEMBDF2State* m_fem = nullptr;
    ABDBDF2State* m_abd = nullptr;

    void do_build() override;
};
}  // namespace uipc::backend::cuda
