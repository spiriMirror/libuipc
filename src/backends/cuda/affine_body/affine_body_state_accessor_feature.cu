#include <affine_body/affine_body_state_accessor_feature.h>
#include <affine_body/affine_body_dynamics.h>
#include <sim_engine.h>
#include <affine_body/affine_body_vertex_reporter.h>
#include <joint_dof_system/global_joint_dof_manager.h>
#include <uipc/builtin/attribute_name.h>
#include <affine_body/utils.h>
#include <utils/auto_device_buffer_utils.h>
#include <cuda_tool/cuda_tool.h>
#include <diff_sim/global_adjoint_method_replayer.h>
#include <time_integrator/bdf2_flag.h>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void affine_body_state_accessor_feature_copy_transform_to_kernel(
        cuda_tool::CBufferView<Vector12> q_in, cuda_tool::BufferView<Matrix4x4> dst, int n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        dst(i) = q_to_transform(q_in(i));
    }

    __global__ void affine_body_state_accessor_feature_copy_velocity_to_kernel(
        cuda_tool::CBufferView<Vector12> q_in, cuda_tool::BufferView<Matrix4x4> dst, int n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        dst(i) = q_v_to_transform_v(q_in(i));
    }
    template <typename Kernel>
    void export_matrices(Kernel                              kernel,
                         cuda_tool::CBufferView<Vector12>    values,
                         backend::BufferView                 destination,
                         cuda_tool::DeviceBuffer<Matrix4x4>& scratch)
    {
        if(values.size() == 0)
            return;
        destination  = destination.subview(0, values.size());
        auto* data   = detail::arg_buffer_data<Matrix4x4>(destination);
        bool  direct = destination.backend() == builtin::cuda
                      && destination.element_stride() == sizeof(Matrix4x4)
                      && reinterpret_cast<uintptr_t>(data) % alignof(Matrix4x4) == 0;
        if(!direct)
            scratch.resize_discard(values.size());
        cuda_tool::BufferView<Matrix4x4> output{
            direct ? reinterpret_cast<Matrix4x4*>(data) : scratch.view().data(),
            values.size()};
        int n = static_cast<int>(values.size());
        kernel<<<cuda_tool::best_grid_dim(n, kernel), cuda_tool::best_block_dim(kernel), 0, nullptr>>>(
            values, output, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
        if(!direct)
            detail::copy_arg_buffer<Matrix4x4>(data,
                                               destination.element_stride(),
                                               output.data(),
                                               sizeof(Matrix4x4),
                                               values.size(),
                                               destination.backend() == builtin::cuda ?
                                                   cudaMemcpyDeviceToDevice :
                                                   cudaMemcpyDeviceToHost);
    }
}  // namespace

AffineBodyStateAccessorFeatureOverrider::AffineBodyStateAccessorFeatureOverrider(
    AffineBodyDynamics&          abd,
    AffineBodyVertexReporter&    vertex_reporter,
    GlobalJointDofManager&       joint_dof_manager,
    GlobalAdjointMethodReplayer* replayer,
    BDF2Flag*                    bdf2)
    : m_abd{abd}
    , m_vertex_reporter{vertex_reporter}
    , m_joint_dof_manager{joint_dof_manager}
    , m_replayer{replayer}
    , m_bdf2{bdf2}
{
}

SizeT AffineBodyStateAccessorFeatureOverrider::get_body_count()
{
    return m_abd.qs().size();
}

void AffineBodyStateAccessorFeatureOverrider::do_copy_from(const geometry::SimplicialComplex& state_geo)
{
    m_abd.engine().activate_device();
    auto q_offset_attr = state_geo.meta().find<IndexT>(builtin::backend_abd_body_offset);
    UIPC_ASSERT_THROW(q_offset_attr, "Cannot find `backend_abd_body_offset` on State Geometry, why can it happen?");
    auto       q_offset  = q_offset_attr->view()[0];
    auto       q_count   = state_geo.instances().size();
    const auto available = get_body_count();
    UIPC_ASSERT_THROW(q_offset >= 0 && static_cast<SizeT>(q_offset) <= available
                          && q_count <= available - q_offset,
                      "State geometry range exceeds available body count");

    // 1. Transform
    auto trans = state_geo.instances().find<Matrix4x4>(builtin::transform);
    m_buffer.resize(q_count);
    if(trans)
    {
        auto trans_view = trans->view();
        std::ranges::transform(trans_view, m_buffer.begin(), transform_to_q);
        auto q_subview = m_abd.m_impl.body_id_to_q.view(q_offset, q_count);
        q_subview.copy_from(m_buffer.data());
    }

    // 2. Velocity
    auto vel = state_geo.instances().find<Matrix4x4>(builtin::velocity);
    if(vel)
    {
        auto vel_view = vel->view();
        std::ranges::transform(vel_view, m_buffer.begin(), transform_v_to_q_v);
        auto q_v_subview = m_abd.m_impl.body_id_to_q_v.view(q_offset, q_count);
        q_v_subview.copy_from(m_buffer.data());
    }

    if(q_count && (trans || vel))
    {
        if(m_replayer)
            m_replayer->invalidate();
        if(m_bdf2)
            m_bdf2->restart_after_state_write();
        m_vertex_reporter.request_attribute_update();
    }
    // re-sync persistent per-joint DOF state (e.g. revolute current_angles)
    // synchronously so it stays consistent with the freshly written body q.
    m_joint_dof_manager.update_dof_attributes();
}

void AffineBodyStateAccessorFeatureOverrider::do_copy_to(geometry::SimplicialComplex& state_geo)
{
    m_abd.engine().activate_device();
    auto q_offset_attr = state_geo.meta().find<IndexT>(builtin::backend_abd_body_offset);
    UIPC_ASSERT_THROW(q_offset_attr, "Cannot find `backend_abd_body_offset` on State Geometry, why can it happen?");
    auto       q_offset  = q_offset_attr->view()[0];
    auto       q_count   = state_geo.instances().size();
    const auto available = get_body_count();
    UIPC_ASSERT_THROW(q_offset >= 0 && static_cast<SizeT>(q_offset) <= available
                          && q_count <= available - q_offset,
                      "State geometry range exceeds available body count");

    // 1. Transform
    auto trans = state_geo.instances().find<Matrix4x4>(builtin::transform);
    m_buffer.resize(q_count);
    if(trans)
    {
        auto trans_view = view(*trans);
        auto q_subview  = m_abd.qs().subview(q_offset, q_count);
        q_subview.copy_to(m_buffer.data());
        std::ranges::transform(m_buffer, trans_view.begin(), q_to_transform);
    }

    // 2. Velocity
    auto vel = state_geo.instances().find<Matrix4x4>(builtin::velocity);
    if(vel)
    {
        auto vel_view    = view(*vel);
        auto q_v_subview = m_abd.q_vs().subview(q_offset, q_count);
        q_v_subview.copy_to(m_buffer.data());
        std::ranges::transform(m_buffer, vel_view.begin(), q_v_to_transform_v);
    }
}


void AffineBodyStateAccessorFeatureOverrider::do_copy_transform_to(
    backend::BufferView buffer_view, IndexT body_offset, SizeT body_count)
{
    m_abd.engine().activate_device();
    export_matrices(affine_body_state_accessor_feature_copy_transform_to_kernel,
                    m_abd.qs().subview(body_offset, body_count),
                    buffer_view,
                    m_export_matrices);
}

void AffineBodyStateAccessorFeatureOverrider::do_copy_velocity_to(backend::BufferView buffer_view,
                                                                  IndexT body_offset,
                                                                  SizeT body_count)
{
    m_abd.engine().activate_device();
    export_matrices(affine_body_state_accessor_feature_copy_velocity_to_kernel,
                    m_abd.q_vs().subview(body_offset, body_count),
                    buffer_view,
                    m_export_matrices);
}
}  // namespace uipc::backend::cuda
