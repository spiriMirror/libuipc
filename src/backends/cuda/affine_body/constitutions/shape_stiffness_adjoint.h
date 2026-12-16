#pragma once
#include <affine_body/affine_body_dynamics.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <cmath>

namespace uipc::backend::cuda
{
namespace affine_shape_diff
{
    static __global__ void update_stiffness(cuda_tool::CBufferView<Vector2i> entries,
                                            cuda_tool::CBufferView<Float> parameters,
                                            cuda_tool::BufferView<Float> kappas,
                                            IndexT body_base)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i < entries.size())
        {
            const auto entry             = entries(i);
            kappas(entry(0) - body_base) = parameters(entry(1));
        }
    }

    template <class Model>
    __global__ void stiffness_product(cuda_tool::CBufferView<Vector2i> entries,
                                      cuda_tool::CBufferView<Vector12> qs,
                                      cuda_tool::CBufferView<Float>    volumes,
                                      cuda_tool::CBufferView<IndexT>   fixed,
                                      cuda_tool::CDenseVectorView<Float> adjoint,
                                      cuda_tool::BufferView<Float> gradient,
                                      IndexT                       offset,
                                      Float                        dt_squared)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= entries.size())
            return;
        const auto entry = entries(i);
        const auto body  = entry(0);
        if(fixed(body))
            return;
        // The native energy is kappa times a shape energy. Differentiate
        // using the unit-stiffness state gradient, including at kappa = 0.
        Vector9 g;
        Model::gradient(g, qs(body));
        const auto lambda = adjoint.segment<9>(offset + 12 * body + 3).as_eigen();
        cuda_tool::atomic_add(&gradient(entry(1)),
                              -dt_squared * volumes(body) * lambda.dot(g));
    }
}  // namespace affine_shape_diff

template <class Model>
class AffineShapeStiffnessAdjoint
{
  public:
    template <class HostParameters>
    void register_callbacks(GlobalDiffSimManager&           manager,
                            SimSystem&                      owner,
                            AffineBodyDynamics&             abd,
                            cuda_tool::DeviceBuffer<Float>& kappas,
                            Float                           dt,
                            HostParameters                  host_parameters)
    {
        m_enabled = true;
        manager.on_parm_validate(&owner,
                                 [this, host_parameters](const auto&)
                                 { validate(host_parameters()); });
        manager.on_parm_update(
            &owner,
            [this, &kappas](const auto& info)
            {
                const auto count = m_entries.size();
                if(count)
                {
                    auto k = affine_shape_diff::update_stiffness;
                    k<<<cuda_tool::best_grid_dim(count, k), cuda_tool::best_block_dim(k)>>>(
                        m_entries.cview(), info.parameters(), kappas.view(), m_body_base);
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            });
        manager.on_adjoint_product(
            &owner,
            [this, &abd, dt_squared = dt * dt](const auto& info)
            {
                const auto count = m_entries.size();
                if(count)
                {
                    auto k = affine_shape_diff::stiffness_product<Model>;
                    k<<<cuda_tool::best_grid_dim(count, k), cuda_tool::best_block_dim(k)>>>(
                        m_entries.cview(),
                        abd.qs(),
                        abd.body_volumes(),
                        abd.body_is_fixed(),
                        info.adjoint,
                        info.parameter_gradient,
                        abd.dof_offset(info.frame),
                        dt_squared);
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            });
    }

    void init(const AffineBodyDynamics::FilteredInfo& info, WorldVisitor& world)
    {
        if(!m_enabled)
            return;
        const auto scene = world.scene();
        m_body_base      = info.constitution_info().body_offset;
        m_host_entries.clear();
        info.for_each(
            scene.geometries(),
            [&](const AffineBodyDynamics::ForEachInfo& item, geometry::SimplicialComplex& mesh)
            {
                const auto binding = mesh.instances().find<IndexT>("diff/kappa");
                if(!binding)
                    return;
                const auto indices = binding->view();
                for(SizeT i = 0; i < indices.size(); ++i)
                    if(indices[i] >= 0)
                        m_host_entries.emplace_back(
                            static_cast<IndexT>(item.geo_info().body_offset + i),
                            indices[i]);
            });
        validate(scene.diff_sim().parameters().view());
        if(!m_host_entries.empty())
            m_entries.copy_from(m_host_entries);
    }

  private:
    void validate(span<const Float> parameters) const
    {
        for(const auto& entry : m_host_entries)
        {
            const auto index = static_cast<SizeT>(entry(1));
            UIPC_ASSERT_THROW(index < parameters.size(),
                              "Affine shape stiffness parameter index is out of range");
            UIPC_ASSERT_THROW(std::isfinite(parameters[index]) && parameters[index] >= 0,
                              "Differentiable affine shape stiffness must be finite and nonnegative");
        }
    }

    bool                              m_enabled   = false;
    IndexT                            m_body_base = 0;
    vector<Vector2i>                  m_host_entries;
    cuda_tool::DeviceBuffer<Vector2i> m_entries;
};
}  // namespace uipc::backend::cuda
