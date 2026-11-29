#include <contact_system/vertex_half_plane_frictional_contact_diff_parm.h>
#include <collision_detection/vertex_half_plane_trajectory_filter.h>
#include <cuda_tool/eigen.h>
#include <utils/matrix_assembler.h>

namespace uipc::backend::cuda
{
void VertexHalfPlaneFrictionalContactDiffParm::do_build(ContactDiffParmReporter::BuildInfo&)
{
    bool enable =
        world().scene().config().find<IndexT>("contact/friction/enable")->view()[0];

    if(!enable)
    {
        throw SimSystemException("Frictional contact is disabled");
    }

    m_impl.global_trajectory_filter    = &require<GlobalTrajectoryFilter>();
    m_impl.global_contact_manager      = &require<GlobalContactManager>();
    m_impl.global_vertex_manager       = &require<GlobalVertexManager>();
    m_impl.global_diff_contact_manager = &require<GlobalDiffContactManager>();

    m_impl.dt = world().scene().config().find<Float>("dt")->view()[0];

    BuildInfo info;
    do_build(info);
}

void VertexHalfPlaneFrictionalContactDiffParm::do_report_extent(DiffParmExtentInfo& info)
{
    auto filter = m_impl.veretx_half_plane_trajectory_filter;
    SizeT count = filter->friction_PHs().size();  // pGpmu,pGpkappa -> 2 * Matrix3x1
    info.triplet_count(2 * count);
}

void VertexHalfPlaneFrictionalContactDiffParm::do_assemble(ContactDiffParmReporter::DiffParmInfo& info)
{
    DiffParmInfo this_info{&m_impl, info.pGpP()};
    // let subclass to fill in the data
    do_assemble(this_info);
}

void VertexHalfPlaneFrictionalContactDiffParm::do_init()
{
    // Ensure that VertexHalfPlaneTrajectoryFilter is already registered in GlobalTrajectoryFilter.
    m_impl.veretx_half_plane_trajectory_filter =
        m_impl.global_trajectory_filter->find<VertexHalfPlaneTrajectoryFilter>();

    InitInfo info;
    do_init(info);
}

cuda_tool::CBuffer2DView<ContactCoeff> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::contact_tabular() const
{
    return m_impl->global_contact_manager->contact_tabular();
}

cuda_tool::CBuffer2DView<DiffContactCoeff> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::diff_contact_tabular() const
{
    return m_impl->global_diff_contact_manager->diff_contact_tabular();
}

cuda_tool::CBufferView<Vector2i> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::friction_PHs() const
{
    return m_impl->veretx_half_plane_trajectory_filter->friction_PHs();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::positions() const
{
    return m_impl->global_vertex_manager->positions();
}

cuda_tool::CBufferView<Float> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::thicknesses() const
{
    return m_impl->global_vertex_manager->thicknesses();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::prev_positions() const
{
    return m_impl->global_vertex_manager->prev_positions();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::rest_positions() const
{
    return m_impl->global_vertex_manager->rest_positions();
}

cuda_tool::CBufferView<IndexT> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::contact_element_ids() const
{
    return m_impl->global_vertex_manager->contact_element_ids();
}

cuda_tool::CBufferView<Float> VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::d_hats() const
{
    return m_impl->global_vertex_manager->d_hats();
}

Float VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::d_hat() const
{
    return m_impl->global_contact_manager->d_hat();
}

Float VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::dt() const
{
    return m_impl->dt;
}

Float VertexHalfPlaneFrictionalContactDiffParm::BaseInfo::eps_velocity() const
{
    return m_impl->global_contact_manager->eps_velocity();
}
}  // namespace uipc::backend::cuda
