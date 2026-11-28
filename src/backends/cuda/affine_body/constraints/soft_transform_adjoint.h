#pragma once
#include <affine_body/abd_diff_sim_manager.h>
#include <affine_body/affine_body_animator.h>
#include <affine_body/rest_mass_derivatives.h>
#include <affine_body/utils.h>
#include <affine_body/constraints/soft_transform_constraint_function.h>
#include <diff_sim/adjoint_method_replayer.h>
#include <diff_sim/frame_history.h>
#include <animator/global_animator.h>
#include <uipc/builtin/attribute_name.h>
#include <map>
#include <set>

namespace uipc::backend::cuda
{
namespace soft_target_diff
{
    static __global__ void parameter_products_kernel(
        cuda_tool::CBufferView<IndexT>              bodies,
        cuda_tool::CBufferView<Vector2>             strengths,
        cuda_tool::CBufferView<Vector12i>           indices,
        cuda_tool::CBufferView<IndexT>              fixed,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> masses,
        cuda_tool::CDenseVectorView<Float>          adjoint,
        cuda_tool::BufferView<Float>                gradient,
        IndexT                                      dof_offset)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= bodies.size())
            return;
        const auto body = bodies(i);
        if(fixed(body))
            return;
        const Vector12 lambda = adjoint.segment<12>(dof_offset + 12 * body).as_eigen();
        const Vector12 product = apply_constraint_mass(masses(body), strengths(i), lambda);
        const auto p = indices(body);
        for(int k = 0; k < 12; ++k)
            if(p(k) >= 0)
                cuda_tool::atomic_add(&gradient(p(k)), product(k));
    }

    static __global__ void body_control_map_kernel(cuda_tool::CBufferView<IndexT> bodies,
                                                   cuda_tool::BufferView<IndexT> map)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i < bodies.size())
            map(bodies(i)) = i;
    }

    static __global__ void shape_products_kernel(
        cuda_tool::CBufferView<Vector3i>            triangles,
        cuda_tool::CBufferView<Vector3i>            parameters,
        cuda_tool::CBufferView<IndexT>              vertex_to_body,
        cuda_tool::CBufferView<ABDJacobi>           points,
        cuda_tool::CBufferView<Float>               rho,
        cuda_tool::CBufferView<IndexT>              body_to_control,
        cuda_tool::CBufferView<IndexT>              fixed,
        cuda_tool::CBufferView<Vector12>            current,
        cuda_tool::CBufferView<Vector12>            targets,
        cuda_tool::CBufferView<Vector2>             strengths,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> masses,
        cuda_tool::CDenseVectorView<Float>          adjoint,
        cuda_tool::BufferView<Float>                gradient,
        IndexT                                      dof_offset)
    {
        const auto work   = blockIdx.x * blockDim.x + threadIdx.x;
        const auto i      = work / 9;
        const int  column = work % 9;
        if(i >= triangles.size())
            return;
        const auto triangle  = triangles(i);
        const auto parameter = parameters(triangle(column / 3))(column % 3);
        if(parameter < 0)
            return;
        const auto body    = vertex_to_body(triangle(0));
        const auto control = body_to_control(body);
        if(control < 0 || fixed(body))
            return;
        Vector9 x;
        for(int v = 0; v < 3; ++v)
            x.segment<3>(3 * v) = points(triangle(v)).x_bar();
        const auto derivative = rest_mass_diff::triangle_column(x, rho(body), column);
        const Vector12 displacement = current(body) - targets(control);
        const Vector12 product      = rest_mass_diff::constraint_column(
            masses(body), derivative, displacement, strengths(control));
        const Vector12 lambda = adjoint.segment<12>(dof_offset + 12 * body).as_eigen();
        cuda_tool::atomic_add(&gradient(parameter), -lambda.dot(product));
    }
}  // namespace soft_target_diff

template <class Constraint>
class SoftTransformAdjoint : public AdjointMethodReplayer
{
  public:
    using Base = AdjointMethodReplayer;
    using Base::Base;

  private:
    void do_build(typename Base::BuildInfo&) override
    {
        m_owner     = &this->template require<Constraint>();
        m_abd       = &this->template require<AffineBodyDynamics>();
        m_animator  = &this->template require<AffineBodyAnimator>();
        m_animation = &this->template require<GlobalAnimator>();
        m_rest      = &this->template require<ABDDiffSimManager>();
        m_diff      = &this->template require<GlobalDiffSimManager>();
        m_diff->on_initialize(this, [this] { init(); });
        m_diff->on_adjoint_product(this,
                                   [this](const auto& info) { accumulate(info); });
    }

    vector<Vector12i> indices(SizeT frame)
    {
        vector<Vector12i> result(m_abd->qs().size(), -Vector12i::Ones());
        const auto        geometries = this->world().scene().geometries();
        const auto        parameter_count =
            this->world().scene().diff_sim().parameters().size();
        SizeT geometry_index = 0;
        for(const auto& info : m_animator->geometries(m_owner->uid()))
        {
            const auto* sc =
                geometries[info.geo_slot_index]->geometry().template as<geometry::SimplicialComplex>();
            const auto selected = m_owner->frame_controls[geometry_index++].indices(
                frame, sc->instances().template find<Matrix4x4i>("diff/aim_transform"));
            if(!selected)
                continue;
            const auto offset = sc->meta()
                                    .template find<IndexT>(builtin::backend_abd_body_offset)
                                    ->view()[0];
            for(SizeT i = 0; i < selected->size(); ++i)
            {
                const auto& p = selected->view()[i];
                UIPC_ASSERT_THROW(p.row(3).maxCoeff() < 0,
                                  "Affine target parameters cannot select the homogeneous row");
                UIPC_ASSERT_THROW(p.maxCoeff() < static_cast<IndexT>(parameter_count),
                                  "Affine target parameter index out of range");
                result[offset + i] = transform_indices_to_q(p);
            }
        }
        return result;
    }

    void init()
    {
        const auto upload = [](cuda_tool::DeviceBuffer<Vector12i>& device,
                               const vector<Vector12i>&            host)
        {
            device.resize_discard(host.size());
            device.view().copy_from(host.data());
        };
        upload(m_base_indices, indices(0));
        std::set<SizeT> frames;
        for(const auto& control : m_owner->frame_controls)
            for(SizeT frame : control.frames())
                frames.insert(frame);
        for(SizeT frame : frames)
            upload(m_frame_indices[frame], indices(frame));
    }

    void do_record(RecordInfo& info) override
    {
        UIPC_ASSERT_THROW(m_animation->substep_ratio() == 1,
                          "Differentiable affine targets require completed animation substeps");
        m_bodies.record(info.frame(), m_owner->constrained_bodies.cview());
        m_targets.record(info.frame(), m_owner->aim_transforms.cview());
        m_strengths.record(info.frame(), m_owner->strength_ratios.cview());
    }
    void resize_owner(SizeT count)
    {
        m_owner->constrained_bodies.resize_discard(count);
        m_owner->aim_transforms.resize_discard(count);
        m_owner->strength_ratios.resize_discard(count);
    }
    void do_replay(ReplayInfo& info) override
    {
        resize_owner(m_bodies.at(info.frame()).size());
        m_bodies.restore(info.frame(), m_owner->constrained_bodies.view());
        m_targets.restore(info.frame(), m_owner->aim_transforms.view());
        m_strengths.restore(info.frame(), m_owner->strength_ratios.view());
        m_animator->refresh_extents();
    }
    void do_capture_live() override
    {
        m_bodies.capture_live(m_owner->constrained_bodies.cview());
        m_targets.capture_live(m_owner->aim_transforms.cview());
        m_strengths.capture_live(m_owner->strength_ratios.cview());
    }
    void do_restore_live() override
    {
        resize_owner(m_bodies.live().size());
        m_bodies.restore_live(m_owner->constrained_bodies.view());
        m_targets.restore_live(m_owner->aim_transforms.view());
        m_strengths.restore_live(m_owner->strength_ratios.view());
        m_animator->refresh_extents();
    }
    void do_clear() override
    {
        m_bodies.clear();
        m_targets.clear();
        m_strengths.clear();
    }

    void accumulate(const GlobalDiffSimManager::AdjointProductInfo& info)
    {
        const auto count = m_owner->constrained_bodies.size();
        if(!count)
            return;
        auto       found         = m_frame_indices.find(info.frame);
        const auto selected      = found == m_frame_indices.end() ?
                                       m_base_indices.cview() :
                                       found->second.cview();
        const auto offset        = m_abd->dof_offset(info.frame);
        auto       target_kernel = soft_target_diff::parameter_products_kernel;
        target_kernel<<<cuda_tool::best_grid_dim(count, target_kernel), cuda_tool::best_block_dim(target_kernel)>>>(
            m_owner->constrained_bodies.cview(),
            m_owner->strength_ratios.cview(),
            selected,
            m_abd->body_is_fixed(),
            m_abd->body_masses(),
            info.adjoint,
            info.parameter_gradient,
            offset);
        const auto shape_count = 9 * m_rest->diff_triangles().size();
        if(!shape_count)
            return;
        m_body_to_control.resize_discard(m_abd->qs().size());
        m_body_to_control.view().fill(-1);
        auto map_kernel = soft_target_diff::body_control_map_kernel;
        map_kernel<<<cuda_tool::best_grid_dim(count, map_kernel), cuda_tool::best_block_dim(map_kernel)>>>(
            m_owner->constrained_bodies.cview(), m_body_to_control.view());
        auto shape_kernel = soft_target_diff::shape_products_kernel;
        shape_kernel<<<cuda_tool::best_grid_dim(shape_count, shape_kernel), cuda_tool::best_block_dim(shape_kernel)>>>(
            m_rest->diff_triangles(),
            m_rest->diff_rest_positions(),
            m_abd->v2b(),
            m_abd->Js(),
            m_rest->body_mass_density(),
            m_body_to_control.cview(),
            m_abd->body_is_fixed(),
            m_abd->qs(),
            m_owner->aim_transforms.cview(),
            m_owner->strength_ratios.cview(),
            m_abd->body_masses(),
            info.adjoint,
            info.parameter_gradient,
            offset);
    }

    Constraint*                                         m_owner     = nullptr;
    AffineBodyDynamics*                                 m_abd       = nullptr;
    AffineBodyAnimator*                                 m_animator  = nullptr;
    GlobalAnimator*                                     m_animation = nullptr;
    ABDDiffSimManager*                                  m_rest      = nullptr;
    GlobalDiffSimManager*                               m_diff      = nullptr;
    FrameHistory<IndexT>                                m_bodies;
    FrameHistory<Vector12>                              m_targets;
    FrameHistory<Vector2>                               m_strengths;
    cuda_tool::DeviceBuffer<Vector12i>                  m_base_indices;
    std::map<SizeT, cuda_tool::DeviceBuffer<Vector12i>> m_frame_indices;
    cuda_tool::DeviceBuffer<IndexT>                     m_body_to_control;
};
}  // namespace uipc::backend::cuda
