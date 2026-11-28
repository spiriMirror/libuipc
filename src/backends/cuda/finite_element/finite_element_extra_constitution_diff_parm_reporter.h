#pragma once
#include <finite_element/finite_element_diff_parm_reporter.h>
#include <finite_element/finite_element_extra_constitution.h>

namespace uipc::backend::cuda
{
class FiniteElementExtraConstitutionDiffParmReporter : public FiniteElementDiffParmReporter
{
  public:
    using Base = FiniteElementDiffParmReporter;
    using Base::Base;

    U64 uid() const noexcept;

    class BuildInfo
    {
      public:
    };

    class DiffParmInfo
    {
      public:
        DiffParmInfo(FiniteElementExtraConstitutionDiffParmReporter* impl,
                     Base::DiffParmInfo& diff_parm_info)
            : m_impl(impl)
            , m_diff_parm_info(diff_parm_info)
        {
        }

        cuda_tool::CBufferView<Vector3>  xs() const noexcept;
        cuda_tool::CBufferView<Vector3>  x_bars() const noexcept;
        cuda_tool::CBufferView<Vector3i> indices() const noexcept;
        cuda_tool::CBufferView<Float>    thicknesses() const noexcept;
        cuda_tool::CBufferView<IndexT>   is_fixed() const noexcept;

        SizeT  frame() const;
        IndexT dof_offset(SizeT frame) const;
        IndexT dof_count(SizeT frame) const;

        cuda_tool::TripletMatrixView<Float, 3, 1> pGpP() const;
        Float                                     dt() const;

      protected:
        FiniteElementExtraConstitutionDiffParmReporter* m_impl = nullptr;
        Base::DiffParmInfo&                             m_diff_parm_info;
    };

    using DiffParmUpdateInfo = GlobalDiffSimManager::DiffParmUpdateInfo;
    using FilteredInfo       = FiniteElementExtraConstitution::FilteredInfo;

  protected:
    virtual U64 get_uid() const noexcept = 0;

    virtual void do_build(BuildInfo& info)   = 0;
    virtual void do_init(FilteredInfo& info) = 0;

    virtual void do_assemble(DiffParmInfo& info) = 0;

    FiniteElementExtraConstitution& constitution() noexcept;

  private:
    friend class FiniteElementMethod;

    virtual void do_build(FiniteElementDiffParmReporter::BuildInfo& info) override final;

    void connect();  // only be called by FiniteElementMethod

    virtual void do_init() final;

    virtual void do_assemble(Base::DiffParmInfo& info) final;

    FiniteElementExtraConstitution* m_constitution = nullptr;
    FiniteElementMethod*            m_fem          = nullptr;
};
}  // namespace uipc::backend::cuda
