#include <contact_system/vertex_half_plane_normal_contact_diff_parm.h>
#include <collision_detection/vertex_half_plane_trajectory_filter.h>
#include <cuda_tool/eigen.h>
#include <utils/matrix_assembler.h>

namespace uipc::backend::cuda
{
void VertexHalfPlaneNormalContactDiffParm::do_build(ContactDiffParmReporter::BuildInfo&)
{
    m_impl.global_trajectory_filter    = &require<GlobalTrajectoryFilter>();
    m_impl.global_contact_manager      = &require<GlobalContactManager>();
    m_impl.global_vertex_manager       = &require<GlobalVertexManager>();
    m_impl.global_diff_contact_manager = &require<GlobalDiffContactManager>();

    m_impl.dt = world().scene().config().find<Float>("dt")->view()[0];

    BuildInfo info;
    do_build(info);
}

void VertexHalfPlaneNormalContactDiffParm::do_report_extent(DiffParmExtentInfo& info)
{
    auto  filter = m_impl.veretx_half_plane_trajectory_filter;
    SizeT count  = filter->PHs().size();  // pGpkappa -> 1 * Matrix3x1
    info.triplet_count(1 * count);
}

void VertexHalfPlaneNormalContactDiffParm::do_assemble(ContactDiffParmReporter::DiffParmInfo& info)
{
    DiffParmInfo this_info{&m_impl, info.pGpP()};
    // let subclass to fill in the data
    do_assemble(this_info);
}

void VertexHalfPlaneNormalContactDiffParm::do_init()
{
    // Ensure that VertexHalfPlaneTrajectoryFilter is already registered in GlobalTrajectoryFilter.
    m_impl.veretx_half_plane_trajectory_filter =
        m_impl.global_trajectory_filter->find<VertexHalfPlaneTrajectoryFilter>();

    InitInfo info;
    do_init(info);
}

cuda_tool::CBuffer2DView<ContactCoeff> VertexHalfPlaneNormalContactDiffParm::BaseInfo::contact_tabular() const
{
    return m_impl->global_contact_manager->contact_tabular();
}

cuda_tool::CBuffer2DView<DiffContactCoeff> VertexHalfPlaneNormalContactDiffParm::BaseInfo::diff_contact_tabular() const
{
    return m_impl->global_diff_contact_manager->diff_contact_tabular();
}

cuda_tool::CBufferView<Vector2i> VertexHalfPlaneNormalContactDiffParm::BaseInfo::PHs() const
{
    return m_impl->veretx_half_plane_trajectory_filter->PHs();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneNormalContactDiffParm::BaseInfo::positions() const
{
    return m_impl->global_vertex_manager->positions();
}

cuda_tool::CBufferView<Float> VertexHalfPlaneNormalContactDiffParm::BaseInfo::thicknesses() const
{
    return m_impl->global_vertex_manager->thicknesses();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneNormalContactDiffParm::BaseInfo::prev_positions() const
{
    return m_impl->global_vertex_manager->prev_positions();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneNormalContactDiffParm::BaseInfo::rest_positions() const
{
    return m_impl->global_vertex_manager->rest_positions();
}

cuda_tool::CBufferView<IndexT> VertexHalfPlaneNormalContactDiffParm::BaseInfo::contact_element_ids() const
{
    return m_impl->global_vertex_manager->contact_element_ids();
}

cuda_tool::CBufferView<Float> VertexHalfPlaneNormalContactDiffParm::BaseInfo::d_hats() const
{
    return m_impl->global_vertex_manager->d_hats();
}

Float VertexHalfPlaneNormalContactDiffParm::BaseInfo::d_hat() const
{
    return m_impl->global_contact_manager->d_hat();
}

Float VertexHalfPlaneNormalContactDiffParm::BaseInfo::dt() const
{
    return m_impl->dt;
}

Float VertexHalfPlaneNormalContactDiffParm::BaseInfo::eps_velocity() const
{
    return m_impl->global_contact_manager->eps_velocity();
}
}  // namespace uipc::backend::cuda
