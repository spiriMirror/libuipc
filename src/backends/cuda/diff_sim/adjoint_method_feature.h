#pragma once
#include <sim_system.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
class AdjointMethod;
class AdjointMethodFeatureOverrider final : public diff_sim::AdjointMethodFeatureOverrider
{
  public:
    AdjointMethodFeatureOverrider(AdjointMethod& am);

    class Impl
    {
      public:
        cuda_tool::DeviceBuffer<IndexT> local_SDI;
        cuda_tool::DeviceBuffer<IndexT> index_range;
        cuda_tool::DeviceBuffer<Float>  dofs;
        cuda_tool::DeviceBuffer<Float>  dLdP;
        cuda_tool::DeviceBuffer<Float>  dLdX;
    };

  protected:
    virtual void do_select_dofs(SizeT frame, backend::BufferView in_SDI) override;
    virtual void do_receive_dofs(backend::BufferView out_dofs) override;
    U64          do_trajectory_version() const override;
    void do_compute_dLdP(backend::BufferView out, backend::BufferView in) override
    {
        do_compute_dLdP(out, in, false);
    }
    virtual void do_compute_dLdP(backend::BufferView out_dLdP,
                                 backend::BufferView in_dLdx,
                                 bool                static_case) override;

  private:
    AdjointMethod& m_am;
    Impl           m_impl;
};
}  // namespace uipc::backend::cuda
