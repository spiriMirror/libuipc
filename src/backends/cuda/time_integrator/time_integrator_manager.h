#pragma once
#include <sim_system.h>

namespace uipc::backend::cuda
{
class TimeIntegrator;

class TimeIntegratorManager final : public SimSystem
{
  public:
    using SimSystem::SimSystem;

    class PredictDofInfo
    {
      public:
        auto dt() const noexcept { return m_dt; }

      private:
        friend class TimeIntegratorManager;
        Float m_dt;
    };

    class UpdateVelocityInfo
    {
      public:
        auto dt() const noexcept { return m_dt; };

      private:
        friend class TimeIntegratorManager;
        Float m_dt;
    };

    class Impl
    {
      public:
        SimSystemSlotCollection<TimeIntegrator> time_integrators;
        S<const geometry::AttributeSlot<Float>> dt_attr;
        Float                                   initial_dt = 0;
        bool                                    uses_bdf2  = false;
    };

  private:
    friend class SimEngine;
    virtual void do_build() override;
    void         init();

    void validate_time_step() const;
    bool matches_checkpoint(const Json& metadata) const;
    void predict_dof();
    void update_state();

    friend class TimeIntegrator;
    void add_integrator(TimeIntegrator* integrator);

    Impl m_impl;
};
}  // namespace uipc::backend::cuda