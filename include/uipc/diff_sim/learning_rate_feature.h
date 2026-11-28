#pragma once
#include <uipc/core/feature.h>
#include <uipc/common/smart_pointer.h>
#include <uipc/backend/buffer_view.h>

namespace uipc::diff_sim
{
class UIPC_CORE_API LearningRateFeatureOverrider
{
  public:
    virtual ~LearningRateFeatureOverrider() = default;

    virtual Float get_learning_rate(backend::BufferView in_aim_parms) = 0;
};

class UIPC_CORE_API LearningRateFeature final : public core::Feature
{
  public:
    static constexpr std::string_view FeatureName = "diff_sim/learning_rate";

    LearningRateFeature(S<LearningRateFeatureOverrider> overrider);

    /** Return the admissible fraction of the proposed frame-zero parameter update. */
    Float learning_rate(backend::BufferView in_aim_parms);

  private:
    virtual std::string_view        get_name() const override final;
    S<LearningRateFeatureOverrider> m_impl;
};
}  // namespace uipc::diff_sim
