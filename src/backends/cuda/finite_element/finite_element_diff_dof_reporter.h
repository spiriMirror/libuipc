#pragma once
#include <diff_sim/diff_dof_reporter.h>
#include <finite_element/finite_element_method.h>

namespace uipc::backend::cuda
{
class FiniteElementDiffDofReporter : public DiffDofReporter
{
  public:
    using DiffDofReporter::DiffDofReporter;

    class Impl;

    class BuildInfo
    {
      public:
    };

    class DiffDofExtentInfo
    {
      public:
        DiffDofExtentInfo(FiniteElementDiffDofReporter::Impl* impl,
                          GlobalDiffSimManager::DiffDofExtentInfo& global_extent_info)
            : m_impl(impl)
            , m_global_extent_info(global_extent_info)
        {
        }

        SizeT  frame() const;
        IndexT dof_count(SizeT frame) const;
        void   triplet_count(SizeT count);

      private:
        friend class Impl;
        FiniteElementDiffDofReporter::Impl*      m_impl;
        GlobalDiffSimManager::DiffDofExtentInfo& m_global_extent_info;
    };

    class DiffDofInfo
    {
      public:
        DiffDofInfo(FiniteElementDiffDofReporter::Impl* impl,
                    GlobalDiffSimManager::DiffDofInfo&  global_info,
                    Float                               dt)
            : m_impl(impl)
            , m_global_info(global_info)
            , m_dt(dt)
        {
        }

        SizeT  frame() const;
        IndexT dof_offset(SizeT frame) const;
        IndexT dof_count(SizeT frame) const;

        cuda_tool::TripletMatrixView<Float, 3, 3> H() const;
        Float                                     dt() const;

      private:
        friend class Impl;
        FiniteElementDiffDofReporter::Impl* m_impl;
        GlobalDiffSimManager::DiffDofInfo&  m_global_info;
        Float                               m_dt = 0.0;
    };

    class Impl
    {
      public:
        FiniteElementMethod*                    fem = nullptr;
        S<const geometry::AttributeSlot<Float>> dt_attr;
    };

  protected:
    virtual void do_build(BuildInfo& info)                 = 0;
    virtual void do_assemble(DiffDofInfo& info)            = 0;
    virtual void do_report_extent(DiffDofExtentInfo& info) = 0;

    FiniteElementMethod::Impl& fem() const noexcept
    {
        return m_impl.fem->m_impl;
    }

  private:
    virtual void do_build(DiffDofReporter::BuildInfo& info) override final;
    virtual void do_assemble(GlobalDiffSimManager::DiffDofInfo& info) override final;
    virtual void do_report_extent(GlobalDiffSimManager::DiffDofExtentInfo& info) override final;

    Impl m_impl;
};
}  // namespace uipc::backend::cuda