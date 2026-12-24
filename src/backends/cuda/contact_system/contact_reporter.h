#pragma once
#include <sim_system.h>
#include <contact_system/global_contact_manager.h>
#include <dytopo_effect_system/dytopo_effect_reporter.h>

namespace uipc::backend::cuda
{
class ContactReporter : public DyTopoEffectReporter
{
  public:
    using DyTopoEffectReporter::DyTopoEffectReporter;

    class BuildInfo
    {
      public:
    };

    class InitInfo
    {
      public:
    };

    class Impl
    {
      public:
        cuda_tool::CBufferView<Float>           energies;
        cuda_tool::CDoubletVectorView<Float, 3> gradients;
        cuda_tool::CTripletMatrixView<Float, 3> hessians;
    };

  protected:
    virtual void  do_build(BuildInfo& info) = 0;
    virtual void  do_init(InitInfo& info);
    virtual void  do_reset_al_friction(bool clear_warm_start);
    virtual Float do_update_al_friction(Float eps_vh);
    virtual void  do_save_al_friction_warm_start();

  private:
    friend class GlobalContactManager;
    void         init();  // only be called by GlobalContactManager
    void         reset_al_friction(bool clear_warm_start);
    Float        update_al_friction(Float eps_vh);
    void         save_al_friction_warm_start();
    virtual void do_build(DyTopoEffectReporter::BuildInfo&) final override;

    virtual EnergyComponentFlags component_flags() final override
    {
        return EnergyComponentFlags::Contact;
    }
    SizeT m_index = ~0ull;
    Impl  m_impl;
};
}  // namespace uipc::backend::cuda
