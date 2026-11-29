#pragma once
#include <affine_body/affine_body_diff_parm_reporter.h>

namespace uipc::backend::cuda
{
class AffineBodyKineticDiffParmReporter : public AffineBodyDiffParmReporter
{
  public:
    using AffineBodyDiffParmReporter::AffineBodyDiffParmReporter;

    class BuildInfo
    {
      public:
    };

    class Impl
    {
      public:
        AffineBodyDynamics* affine_body_dynamics = nullptr;
    };

    using DiffParmExtentInfo = AffineBodyDiffParmReporter::DiffParmExtentInfo;

    using DiffParmInfo = AffineBodyDiffParmReporter::DiffParmInfo;

    class DiffParmUpdateInfo
    {
      public:
        DiffParmUpdateInfo(Impl* impl, GlobalDiffSimManager::DiffParmUpdateInfo& info)
            : base_info(info)
            , m_impl(impl)
        {
        }

        cuda_tool::CBufferView<Float>   parameters() const;
        cuda_tool::BufferView<Vector12> q_vs() const;

      private:
        GlobalDiffSimManager::DiffParmUpdateInfo& base_info;
        Impl*                                     m_impl = nullptr;
    };

  protected:
    virtual void do_build(BuildInfo& info)           = 0;
    virtual void do_update(DiffParmUpdateInfo& info) = 0;

  private:
    virtual void do_build(AffineBodyDiffParmReporter::BuildInfo& info) override final;
    virtual void do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info) override final;

    Impl m_impl;
};
}  // namespace uipc::backend::cuda
