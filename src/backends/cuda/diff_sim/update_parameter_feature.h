#pragma once
#include <type_define.h>
#include <uipc/diff_sim/update_parameter_feature.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
class GlobalDiffSimManager;

class UpdateParameterFeatureOverrider final : public diff_sim::UpdateParameterFeatureOverrider
{
  public:
    UpdateParameterFeatureOverrider(GlobalDiffSimManager& manager);

    class Impl
    {
      public:
        cuda_tool::DeviceBuffer<Float> aim_P;
    };

  private:
    virtual void do_update(backend::BufferView in_aim_P) override;

    GlobalDiffSimManager& m_manager;
    Impl                  m_impl;
};
}  // namespace uipc::backend::cuda
