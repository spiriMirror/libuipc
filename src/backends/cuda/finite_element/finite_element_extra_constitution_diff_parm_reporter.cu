#include <finite_element/finite_element_extra_constitution_diff_parm_reporter.h>

namespace uipc::backend::cuda
{
U64 FiniteElementExtraConstitutionDiffParmReporter::uid() const noexcept
{
    return get_uid();
}
FiniteElementExtraConstitution& FiniteElementExtraConstitutionDiffParmReporter::constitution() noexcept
{
    UIPC_ASSERT(m_constitution != nullptr,
                "Extra Constitution ({}) is not connected, why?",
                uid());
    return *m_constitution;
}

void FiniteElementExtraConstitutionDiffParmReporter::do_build(FiniteElementDiffParmReporter::BuildInfo& info)
{
    m_fem = &require<FiniteElementMethod>();

    auto uids = world().scene().constitution_tabular().uids();

    auto this_uid = uid();

    auto find = std::ranges::binary_search(uids, this_uid);
    if(!find)
    {
        throw SimSystemException(fmt::format("UID {} not found in the constitution tabular, shutdown diff parm.",
                                             this_uid));
    }

    m_fem->add_reporter(this);

    BuildInfo this_info;
    do_build(this_info);
}

void FiniteElementExtraConstitutionDiffParmReporter::connect()
{
    auto it = fem().extra_constitution_uid_to_index.find(uid());
    UIPC_ASSERT(it != fem().extra_constitution_uid_to_index.end(),
                "Extra Constitution: {} ({}) is not connected, why?",
                name(),
                uid());

    auto c         = fem().extra_constitutions.view()[it->second];
    m_constitution = c;  // connect
    UIPC_ASSERT(m_constitution != nullptr, "Extra Constitution ({}) is nullptr, why?", uid());
}

void FiniteElementExtraConstitutionDiffParmReporter::do_init()
{
    FilteredInfo info{&m_constitution->m_impl};
    do_init(info);
}

void FiniteElementExtraConstitutionDiffParmReporter::do_assemble(Base::DiffParmInfo& info)
{
    DiffParmInfo this_info{this, info};
    do_assemble(this_info);
}

cuda_tool::CBufferView<Vector3> FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::xs() const noexcept
{
    return m_impl->m_fem->xs();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Vector3> FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::x_bars() const noexcept
{
    return m_impl->m_fem->x_bars();  // must return full buffer, because the indices index into the full buffer
}

cuda_tool::CBufferView<Float> FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::thicknesses() const noexcept
{
    return m_impl->m_fem->thicknesses();
}

cuda_tool::CBufferView<IndexT> FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::is_fixed() const noexcept
{
    return m_impl->m_fem->is_fixed();  // must return full buffer, because the indices index into the full buffer
}

SizeT FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::frame() const
{
    return m_diff_parm_info.frame();
}
IndexT FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::dof_offset(SizeT frame) const
{
    return m_diff_parm_info.dof_offset(frame);
}
IndexT FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::dof_count(SizeT frame) const
{
    return m_diff_parm_info.dof_count(frame);
}

cuda_tool::TripletMatrixView<Float, 3, 1> FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::pGpP() const
{
    return m_diff_parm_info.pGpP();
}

Float FiniteElementExtraConstitutionDiffParmReporter::DiffParmInfo::dt() const
{
    return m_diff_parm_info.dt();
}
}  // namespace uipc::backend::cuda
