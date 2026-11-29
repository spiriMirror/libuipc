#pragma once
#include <finite_element/finite_element_constitution_diff_parm_reporter.h>
#include <finite_element/finite_element_method.h>

namespace uipc::backend::cuda
{
class Codim2DConstitutionDiffParmReporter : public FiniteElementConstitutionDiffParmReporter
{
  public:
    using Base = FiniteElementConstitutionDiffParmReporter;
    using Base::Base;

    class BuildInfo
    {
      public:
    };

    class DiffParmInfo
    {
      public:
        DiffParmInfo(Codim2DConstitutionDiffParmReporter* impl, Base::DiffParmInfo& diff_parm_info)
            : m_impl(impl)
            , m_diff_parm_info(diff_parm_info)
        {
        }

        cuda_tool::CBufferView<Vector3>  vs() const noexcept;
        cuda_tool::CBufferView<Vector3>  gravities() const noexcept;
        cuda_tool::CBufferView<Vector3>  x_tildes() const noexcept;
        cuda_tool::CBufferView<Vector3>  xs() const noexcept;
        cuda_tool::CBufferView<Vector3>  x_bars() const noexcept;
        cuda_tool::CBufferView<Float>    rest_areas() const noexcept;
        cuda_tool::CBufferView<Vector3i> indices() const noexcept;
        cuda_tool::CBufferView<Float>    thicknesses() const noexcept;
        cuda_tool::CBufferView<IndexT>   is_fixed() const noexcept;
        const FiniteElementMethod::ConstitutionInfo& constitution_info() const noexcept;

        SizeT  frame() const;
        IndexT dof_offset(SizeT frame) const;
        IndexT dof_count(SizeT frame) const;

        cuda_tool::TripletMatrixView<Float, 3, 1> pGpP() const;
        Float                                     dt() const;

      protected:
        Codim2DConstitutionDiffParmReporter* m_impl = nullptr;
        Base::DiffParmInfo&                  m_diff_parm_info;
    };

  protected:
    virtual void do_assemble(DiffParmInfo& info) = 0;
    virtual void do_build(BuildInfo& info)       = 0;

  private:
    virtual void do_assemble(Base::DiffParmInfo& info) final override;
    virtual void do_build(Base::BuildInfo& info) final override;

    IndexT get_dim() const noexcept final override;

    FiniteElementMethod* fem = nullptr;
};
}  // namespace uipc::backend::cuda
