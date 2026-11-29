#include <finite_element/finite_element_diff_dof_reporter.h>

namespace uipc::backend::cuda
{
void FiniteElementDiffDofReporter::do_build(DiffDofReporter::BuildInfo& info)
{
    m_impl.fem     = &require<FiniteElementMethod>();
    m_impl.dt_attr = world().scene().config().find<Float>("dt");
    UIPC_ASSERT(m_impl.dt_attr, "Scene config must have a 'dt' attribute.");
    BuildInfo this_info;
    do_build(this_info);
}

void FiniteElementDiffDofReporter::do_assemble(GlobalDiffSimManager::DiffDofInfo& info)
{
    DiffDofInfo this_info{&m_impl, info, m_impl.dt_attr->view()[0]};
    do_assemble(this_info);
}

void FiniteElementDiffDofReporter::do_report_extent(GlobalDiffSimManager::DiffDofExtentInfo& info)
{
    DiffDofExtentInfo this_info{&m_impl, info};
    do_report_extent(this_info);
}

SizeT FiniteElementDiffDofReporter::DiffDofInfo::frame() const
{
    return m_global_info.frame();
}

IndexT FiniteElementDiffDofReporter::DiffDofInfo::dof_offset(SizeT frame) const
{
    // Frame Dof Offset + FEM Dof Offset => Frame FEM Dof Offset
    return m_global_info.dof_offset(frame) + m_impl->fem->dof_offset(frame);
}

IndexT FiniteElementDiffDofReporter::DiffDofInfo::dof_count(SizeT frame) const
{
    // FEM Dof Count => Frame FEM Dof Count
    return m_impl->fem->dof_count(frame);
}

SizeT FiniteElementDiffDofReporter::DiffDofExtentInfo::frame() const
{
    return m_global_extent_info.frame();
}

IndexT FiniteElementDiffDofReporter::DiffDofExtentInfo::dof_count(SizeT frame) const
{
    // FEM Dof Count => Frame FEM Dof Count
    return m_impl->fem->dof_count(frame);
}

void FiniteElementDiffDofReporter::DiffDofExtentInfo::triplet_count(SizeT count)
{
    m_global_extent_info.triplet_count(count);
}

cuda_tool::TripletMatrixView<Float, 3, 3> FiniteElementDiffDofReporter::DiffDofInfo::H() const
{
    return m_global_info.H();
}

Float FiniteElementDiffDofReporter::DiffDofInfo::dt() const
{
    return m_dt;
}
}  // namespace uipc::backend::cuda