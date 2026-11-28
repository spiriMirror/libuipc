#include <finite_element/codim_2d_constitution_diff_parm_reporter.h>

namespace uipc::backend::cuda
{
void Codim2DConstitutionDiffParmReporter::do_assemble(Base::DiffParmInfo& info)
{
    DiffParmInfo this_info(this, info);
    do_assemble(this_info);
}

void Codim2DConstitutionDiffParmReporter::do_build(Base::BuildInfo& info)
{
    fem = &require<FiniteElementMethod>();
    BuildInfo this_info;
    do_build(this_info);
}

IndexT Codim2DConstitutionDiffParmReporter::get_dim() const noexcept
{
    return 2;
}

cuda_tool::CBufferView<Vector3> Codim2DConstitutionDiffParmReporter::DiffParmInfo::vs() const noexcept
{
    return m_impl->fem->vs();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Vector3> Codim2DConstitutionDiffParmReporter::DiffParmInfo::gravities() const noexcept
{
    return m_impl->fem->gravities();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Vector3> Codim2DConstitutionDiffParmReporter::DiffParmInfo::x_tildes() const noexcept
{
    return m_impl->fem->x_tildes();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Vector3> Codim2DConstitutionDiffParmReporter::DiffParmInfo::xs() const noexcept
{
    return m_impl->fem->xs();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Vector3> Codim2DConstitutionDiffParmReporter::DiffParmInfo::x_bars() const noexcept
{
    return m_impl->fem->x_bars();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Float> Codim2DConstitutionDiffParmReporter::DiffParmInfo::rest_areas() const noexcept
{
    auto& info = constitution_info();
    return m_impl->fem->rest_areas().subview(info.primitive_offset, info.primitive_count);
}

cuda_tool::CBufferView<Float> Codim2DConstitutionDiffParmReporter::DiffParmInfo::thicknesses() const noexcept
{
    return m_impl->fem->thicknesses();
}

cuda_tool::CBufferView<IndexT> Codim2DConstitutionDiffParmReporter::DiffParmInfo::is_fixed() const noexcept
{
    return m_impl->fem->is_fixed();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Vector3i> Codim2DConstitutionDiffParmReporter::DiffParmInfo::indices() const noexcept
{
    auto& info = constitution_info();
    return m_impl->fem->codim_2ds().subview(info.primitive_offset, info.primitive_count);
}

const FiniteElementMethod::ConstitutionInfo& Codim2DConstitutionDiffParmReporter::DiffParmInfo::constitution_info() const noexcept
{
    return m_impl->constitution_info();
}

SizeT Codim2DConstitutionDiffParmReporter::DiffParmInfo::frame() const
{
    return m_diff_parm_info.frame();
}
IndexT Codim2DConstitutionDiffParmReporter::DiffParmInfo::dof_offset(SizeT frame) const
{
    return m_diff_parm_info.dof_offset(frame);
}
IndexT Codim2DConstitutionDiffParmReporter::DiffParmInfo::dof_count(SizeT frame) const
{
    return m_diff_parm_info.dof_count(frame);
}

cuda_tool::TripletMatrixView<Float, 3, 1> Codim2DConstitutionDiffParmReporter::DiffParmInfo::pGpP() const
{
    return m_diff_parm_info.pGpP();
}

Float Codim2DConstitutionDiffParmReporter::DiffParmInfo::dt() const
{
    return m_diff_parm_info.dt();
}
}  // namespace uipc::backend::cuda
