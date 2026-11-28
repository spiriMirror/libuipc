#pragma once
#include <affine_body/joint_mass_products.h>
#include <affine_body/abd_diff_sim_manager.h>
#include <affine_body/affine_body_dynamics.h>
#include <affine_body/constitutions/affine_body_fixed_joint_function.h>
#include <affine_body/constitutions/affine_body_spherical_joint_function.h>
#include <diff_sim/global_diff_sim_manager.h>

namespace uipc::backend::cuda
{
namespace joint_diff
{
    template <bool Fixed>
    static __global__ void static_joint_mass_weights_kernel(
        cuda_tool::CBufferView<Vector2i>   bodies,
        cuda_tool::CBufferView<Vector6>    anchors,
        cuda_tool::CBufferView<Vector6>    axes,
        cuda_tool::CBufferView<Vector6>    normals,
        cuda_tool::CBufferView<Vector6>    binormals,
        cuda_tool::CBufferView<Float>      strength,
        cuda_tool::CBufferView<Vector12>   current,
        cuda_tool::CBufferView<IndexT>     fixed,
        cuda_tool::CDenseVectorView<Float> adjoint,
        IndexT                             offset,
        cuda_tool::BufferView<Float>       weights)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= bodies.size())
            return;
        const auto pair = bodies(i);
        const auto qi = current(pair(0)), qj = current(pair(1));
        const auto c = anchors(i);
        // Both native models use the same quadratic anchor-matching energy.
        namespace S = sym::affine_body_spherical_joint;
        Vector3  f, g;
        Vector24 gradient;
        S::Ft<Float>(f, c.head<3>(), qi, c.tail<3>(), qj);
        S::dEdFt<Float>(g, strength(i), f);
        S::JtT_Gt<Float>(gradient, g, c.head<3>(), c.tail<3>());
        if constexpr(Fixed)
        {
            namespace F  = sym::affine_body_fixed_joint;
            const auto t = axes(i), n = normals(i), b = binormals(i);
            Vector9    fr, gr;
            Vector24   rotation;
            F::Fr<Float>(fr,
                         t.head<3>(),
                         n.head<3>(),
                         b.head<3>(),
                         qi,
                         t.tail<3>(),
                         n.tail<3>(),
                         b.tail<3>(),
                         qj);
            F::dEdFr<Float>(gr, strength(i), fr);
            F::JrT_Gr<Float>(rotation,
                             gr,
                             t.head<3>(),
                             n.head<3>(),
                             b.head<3>(),
                             qi,
                             t.tail<3>(),
                             n.tail<3>(),
                             b.tail<3>(),
                             qj);
            gradient += rotation;
        }
        Float product = 0;
        for(int side = 0; side < 2; ++side)
            if(!fixed(pair(side)))
                product -= gradient.segment<12>(12 * side).dot(
                    adjoint.segment<12>(offset + 12 * pair(side)).as_eigen());
        cuda_tool::atomic_add(&weights(pair(0)), product);
        cuda_tool::atomic_add(&weights(pair(1)), product);
    }
}  // namespace joint_diff

// Fixed/spherical attachment data stay constant along a trajectory. Their only
// explicit rest-surface dependence is the native (mass_i + mass_j) stiffness.
template <class Joint, bool Fixed>
class StaticJointMassProducts : public SimSystem
{
  public:
    using SimSystem::SimSystem;

  private:
    void do_build() override
    {
        m_joint = &this->template require<Joint>();
        m_diff  = &this->template require<GlobalDiffSimManager>();
        m_abd   = &this->template require<AffineBodyDynamics>();
        m_rest  = &this->template require<ABDDiffSimManager>();
        m_diff->on_adjoint_product(this,
                                   [this](const auto& info) { accumulate(info); });
    }

    void accumulate(const GlobalDiffSimManager::AdjointProductInfo& info)
    {
        if(!m_rest->diff_triangles().size() || !m_joint->body_ids.size())
            return;
        m_weights.resize_discard(m_abd->qs().size());
        m_weights.view().fill(0);
        cuda_tool::CBufferView<Vector6> axes, normals, binormals;
        if constexpr(Fixed)
        {
            axes      = m_joint->rest_ts.cview();
            normals   = m_joint->rest_ns.cview();
            binormals = m_joint->rest_bs.cview();
        }
        auto kernel = joint_diff::static_joint_mass_weights_kernel<Fixed>;
        kernel<<<cuda_tool::best_grid_dim(m_joint->body_ids.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_joint->body_ids.cview(),
            m_joint->rest_cs.cview(),
            axes,
            normals,
            binormals,
            m_joint->strength_ratios.cview(),
            m_abd->qs(),
            m_abd->body_is_fixed(),
            info.adjoint,
            m_abd->dof_offset(info.frame),
            m_weights.view());
        auto project = joint_diff::project_mass_weights_kernel;
        project<<<cuda_tool::best_grid_dim(m_rest->diff_triangles().size(), project), cuda_tool::best_block_dim(project)>>>(
            m_rest->diff_triangles(),
            m_rest->diff_rest_positions(),
            m_abd->v2b(),
            m_abd->Js(),
            m_rest->body_mass_density(),
            m_weights.cview(),
            info.parameter_gradient);
    }

    Joint*                         m_joint = nullptr;
    GlobalDiffSimManager*          m_diff  = nullptr;
    AffineBodyDynamics*            m_abd   = nullptr;
    ABDDiffSimManager*             m_rest  = nullptr;
    cuda_tool::DeviceBuffer<Float> m_weights;
};
}  // namespace uipc::backend::cuda
