#pragma once
#include <contact_system/contact_diff_dof_receiver.h>
#include <affine_body/affine_body_vertex_reporter.h>

namespace uipc::backend::cuda
{
/**
 * @brief ABDContactDiffDofReceiver reports a range of affine body vertices and receives
 * the pGpX(DiffDof) hessian matrix belonging to the affine body vertices.
 */
class ABDContactDiffDofReceiver final : public ContactDiffDofReceiver
{
  public:
    using ContactDiffDofReceiver::ContactDiffDofReceiver;

    class Impl
    {
      public:
        AffineBodyVertexReporter*            vertex_reporter = nullptr;
        cuda_tool::CBCOOMatrixView<Float, 3> H;
    };

    auto H() const { return m_impl.H; }

  private:
    virtual void do_report(ClassifyInfo& info) override;
    virtual void do_receive(ClassifiedDiffDofInfo& info) override;
    virtual void do_build(BuildInfo& info) override;
    virtual void do_init() override;

    Impl m_impl;
};
}  // namespace uipc::backend::cuda