#pragma once
#include <affine_body/joint_mass_products.h>
#include <affine_body/abd_diff_sim_manager.h>
#include <affine_body/affine_body_dynamics.h>
#include <affine_body/constitutions/affine_body_fixed_joint_function.h>
#include <affine_body/constitutions/affine_body_spherical_joint_function.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <cmath>

namespace uipc::backend::cuda
{
namespace joint_diff
{
    static __global__ void update_static_joint_strengths(cuda_tool::CBufferView<IndexT> indices,
                                                         cuda_tool::CBufferView<Float> parameters,
                                                         cuda_tool::BufferView<Float> strengths)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i < indices.size())
        {
            const auto index = indices(i);
            if(index >= 0)
                strengths(i) = parameters(index);
        }
    }

    template <bool Fixed>
    static __global__ void static_joint_products_kernel(
        cuda_tool::CBufferView<Vector2i>            bodies,
        cuda_tool::CBufferView<Vector6>             anchors,
        cuda_tool::CBufferView<Vector6>             axes,
        cuda_tool::CBufferView<Vector6>             normals,
        cuda_tool::CBufferView<Vector6>             binormals,
        cuda_tool::CBufferView<Float>               strength,
        cuda_tool::CBufferView<IndexT>              strength_indices,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> masses,
        cuda_tool::CBufferView<Vector12>            current,
        cuda_tool::CBufferView<IndexT>              fixed,
        cuda_tool::CDenseVectorView<Float>          adjoint,
        IndexT                                      offset,
        cuda_tool::BufferView<Float>                weights,
        cuda_tool::BufferView<Float>                parameter_gradient)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= bodies.size())
            return;
        const IndexT p = strength_indices.size() ? strength_indices(i) : -1;
        if(p < 0 && !weights.size())
            return;
        const auto pair = bodies(i);
        const auto qi = current(pair(0)), qj = current(pair(1));
        const auto c = anchors(i);
        // Both native models use effective stiffness s*(m_i + m_j).
        // Evaluate the unit-stiffness residual once. Its contraction can be
        // reused for differentiation of either factor, including at s = 0.
        namespace S = sym::affine_body_spherical_joint;
        Vector3  f, g;
        Vector24 gradient;
        S::Ft<Float>(f, c.head<3>(), qi, c.tail<3>(), qj);
        S::dEdFt<Float>(g, Float{1}, f);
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
            F::dEdFr<Float>(gr, Float{1}, fr);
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
        if(p >= 0)
        {
            const Float mass = masses(pair(0)).mass() + masses(pair(1)).mass();
            cuda_tool::atomic_add(&parameter_gradient(p), mass * product);
        }
        if(weights.size())
        {
            const Float weight = strength(i) * product;
            cuda_tool::atomic_add(&weights(pair(0)), weight);
            cuda_tool::atomic_add(&weights(pair(1)), weight);
        }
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
        m_diff->on_initialize(this, [this] { init_strengths(); });
        m_diff->on_parm_validate(this,
                                 [this](const auto&) { validate_strengths(); });
        m_diff->on_parm_update(
            this, [this](const auto& info) { update_strengths(info); });
        m_diff->on_adjoint_product(this,
                                   [this](const auto& info) { accumulate(info); });
    }

    void init_strengths()
    {
        const auto geometries   = this->world().scene().geometries();
        bool       any_selected = false;
        for(const auto& geometry : m_joint->inter_geo_info())
        {
            const auto* mesh =
                geometries[geometry.geo_slot_index]->geometry().template as<geometry::SimplicialComplex>();
            const auto binding =
                mesh->vertices().template find<IndexT>("diff/strength_ratio");
            if(binding)
            {
                for(IndexT index : binding->view())
                {
                    m_host_strength_indices.push_back(index);
                    any_selected = any_selected || index >= 0;
                }
            }
            else
                m_host_strength_indices.insert(
                    m_host_strength_indices.end(), mesh->vertices().size(), -1);
        }
        if(!any_selected)
        {
            m_host_strength_indices.clear();
            return;
        }
        UIPC_ASSERT_THROW(m_host_strength_indices.size() == m_joint->body_ids.size(),
                          "Fixed/spherical joint strength layout mismatch");
        validate_strengths();
        m_strength_indices.copy_from(m_host_strength_indices);
    }

    void validate_strengths()
    {
        if(m_host_strength_indices.empty())
            return;
        const auto values = this->world().scene().diff_sim().parameters().view();
        for(IndexT index : m_host_strength_indices)
        {
            if(index < 0)
                continue;
            UIPC_ASSERT_THROW(static_cast<SizeT>(index) < values.size(),
                              "Joint strength parameter index out of range");
            UIPC_ASSERT_THROW(std::isfinite(values[index]) && values[index] >= 0,
                              "Differentiable joint strengths must be finite and nonnegative");
        }
    }

    void update_strengths(const GlobalDiffSimManager::DiffParmUpdateInfo& info)
    {
        const auto count = m_strength_indices.size();
        if(!count)
            return;
        auto kernel = joint_diff::update_static_joint_strengths;
        kernel<<<cuda_tool::best_grid_dim(count, kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_strength_indices.cview(),
            info.parameters(),
            m_joint->strength_ratios.view());
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    void accumulate(const GlobalDiffSimManager::AdjointProductInfo& info)
    {
        const auto shape_count = m_rest->diff_triangles().size();
        if((!shape_count && !m_strength_indices.size()) || !m_joint->body_ids.size())
            return;
        cuda_tool::BufferView<Float> weights;
        if(shape_count)
        {
            m_weights.resize_discard(m_abd->qs().size());
            m_weights.view().fill(0);
            weights = m_weights.view();
        }
        cuda_tool::CBufferView<Vector6> axes, normals, binormals;
        if constexpr(Fixed)
        {
            axes      = m_joint->rest_ts.cview();
            normals   = m_joint->rest_ns.cview();
            binormals = m_joint->rest_bs.cview();
        }
        auto kernel = joint_diff::static_joint_products_kernel<Fixed>;
        kernel<<<cuda_tool::best_grid_dim(m_joint->body_ids.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_joint->body_ids.cview(),
            m_joint->rest_cs.cview(),
            axes,
            normals,
            binormals,
            m_joint->strength_ratios.cview(),
            m_strength_indices.cview(),
            m_abd->body_masses(),
            m_abd->qs(),
            m_abd->body_is_fixed(),
            info.adjoint,
            m_abd->dof_offset(info.frame),
            weights,
            info.parameter_gradient);
        CUDA_TOOL_CHECK(cudaGetLastError());
        if(!shape_count)
            return;
        auto project = joint_diff::project_mass_weights_kernel;
        project<<<cuda_tool::best_grid_dim(m_rest->diff_triangles().size(), project), cuda_tool::best_block_dim(project)>>>(
            m_rest->diff_triangles(),
            m_rest->diff_rest_positions(),
            m_abd->v2b(),
            m_abd->Js(),
            m_rest->body_mass_density(),
            m_weights.cview(),
            info.parameter_gradient);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    Joint*                          m_joint = nullptr;
    GlobalDiffSimManager*           m_diff  = nullptr;
    AffineBodyDynamics*             m_abd   = nullptr;
    ABDDiffSimManager*              m_rest  = nullptr;
    vector<IndexT>                  m_host_strength_indices;
    cuda_tool::DeviceBuffer<IndexT> m_strength_indices;
    cuda_tool::DeviceBuffer<Float>  m_weights;
};
}  // namespace uipc::backend::cuda
