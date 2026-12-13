#include <finite_element/finite_element_state_accessor_feature.h>
#include <finite_element/finite_element_method.h>
#include <sim_engine.h>
#include <utils/auto_device_buffer_utils.h>
#include <finite_element/finite_element_vertex_reporter.h>
#include <uipc/builtin/attribute_name.h>
#include <diff_sim/global_adjoint_method_replayer.h>
#include <time_integrator/bdf2_flag.h>

namespace uipc::backend::cuda
{

void copy_to_buffer_view(cuda_tool::CBufferView<Vector3> src_view,
                         backend::BufferView             buffer_view,
                         IndexT                          vertex_offset,
                         SizeT                           vertex_count)
{
    if(vertex_count == 0)
        return;
    buffer_view = buffer_view.subview(0, vertex_count);
    auto* dst   = detail::arg_buffer_data<Vector3>(buffer_view);
    detail::copy_arg_buffer<Vector3>(dst,
                                     buffer_view.element_stride(),
                                     src_view.data(vertex_offset),
                                     sizeof(Vector3),
                                     vertex_count,
                                     buffer_view.backend() == builtin::cuda ?
                                         cudaMemcpyDeviceToDevice :
                                         cudaMemcpyDeviceToHost);
}

FiniteElementStateAccessorFeatureOverrider::FiniteElementStateAccessorFeatureOverrider(
    FiniteElementMethod&         fem,
    FiniteElementVertexReporter& vertex_reporter,
    GlobalAdjointMethodReplayer* replayer,
    BDF2Flag*                    bdf2)
    : m_fem{fem}
    , m_vertex_reporter{vertex_reporter}
    , m_replayer{replayer}
    , m_bdf2{bdf2}
{
}

SizeT FiniteElementStateAccessorFeatureOverrider::get_vertex_count()
{
    return m_fem.xs().size();
}

void FiniteElementStateAccessorFeatureOverrider::do_copy_from(const geometry::SimplicialComplex& state_geo)
{
    m_fem.engine().activate_device();
    auto v_offset_attr = state_geo.meta().find<IndexT>(builtin::backend_fem_vertex_offset);
    UIPC_ASSERT_THROW(v_offset_attr, "Cannot find `backend_fem_vertex_offset` on State Geometry, why can it happen?");
    auto       v_offset  = v_offset_attr->view()[0];
    auto       v_count   = state_geo.vertices().size();
    const auto available = get_vertex_count();
    UIPC_ASSERT_THROW(v_offset >= 0 && static_cast<SizeT>(v_offset) <= available
                          && v_count <= available - v_offset,
                      "State geometry range exceeds available vertex count");


    // 1. Position
    auto pos = state_geo.vertices().find<Vector3>(builtin::position);
    if(pos)
    {
        auto pos_view  = pos->view();
        auto x_subview = m_fem.m_impl.xs.view(v_offset, v_count);
        x_subview.copy_from(pos_view.data());
    }

    // 2. Velocity
    auto vel = state_geo.vertices().find<Vector3>(builtin::velocity);
    if(vel)
    {
        auto vel_view  = vel->view();
        auto v_subview = m_fem.m_impl.vs.view(v_offset, v_count);
        v_subview.copy_from(vel_view.data());
    }

    if(v_count && (pos || vel))
    {
        if(m_replayer)
            m_replayer->invalidate();
        if(m_bdf2)
            m_bdf2->restart_after_state_write();
        m_vertex_reporter.request_attribute_update();
    }
}

void FiniteElementStateAccessorFeatureOverrider::do_copy_to(geometry::SimplicialComplex& state_geo)
{
    m_fem.engine().activate_device();
    auto v_offset_attr = state_geo.meta().find<IndexT>(builtin::backend_fem_vertex_offset);
    UIPC_ASSERT_THROW(v_offset_attr, "Cannot find `backend_fem_vertex_offset` on State Geometry, why can it happen?");
    auto       v_offset  = v_offset_attr->view()[0];
    auto       v_count   = state_geo.vertices().size();
    const auto available = get_vertex_count();
    UIPC_ASSERT_THROW(v_offset >= 0 && static_cast<SizeT>(v_offset) <= available
                          && v_count <= available - v_offset,
                      "State geometry range exceeds available vertex count");

    // 1. Position
    auto pos = state_geo.vertices().find<Vector3>(builtin::position);
    if(pos)
    {
        auto pos_view  = view(*pos);
        auto x_subview = m_fem.m_impl.xs.view(v_offset, v_count);
        x_subview.copy_to(pos_view.data());
    }

    // 2. Velocity
    auto vel = state_geo.vertices().find<Vector3>(builtin::velocity);
    if(vel)
    {
        auto vel_view  = view(*vel);
        auto v_subview = m_fem.m_impl.vs.view(v_offset, v_count);
        v_subview.copy_to(vel_view.data());
    }
}

void FiniteElementStateAccessorFeatureOverrider::do_copy_position_to(
    backend::BufferView buffer_view, IndexT vertex_offset, SizeT vertex_count)
{
    m_fem.engine().activate_device();
    copy_to_buffer_view(m_fem.xs(), buffer_view, vertex_offset, vertex_count);
}

void FiniteElementStateAccessorFeatureOverrider::do_copy_velocity_to(
    backend::BufferView buffer_view, IndexT vertex_offset, SizeT vertex_count)
{
    m_fem.engine().activate_device();
    copy_to_buffer_view(m_fem.vs(), buffer_view, vertex_offset, vertex_count);
}
}  // namespace uipc::backend::cuda
