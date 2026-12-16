#pragma once
#include <finite_element/codim_2d_constitution_diff_parm_reporter.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <finite_element/constitutions/shell_parameter_derivatives.h>

namespace uipc::backend::cuda
{
namespace shell_diff
{
    template <Model M>
    __global__ void update_material_kernel(cuda_tool::CBufferView<Vector4i> indices,
                                           cuda_tool::CBufferView<IndexT> shared_stretch,
                                           cuda_tool::CBufferView<Float> parameters,
                                           cuda_tool::BufferView<Float> lambda,
                                           cuda_tool::BufferView<Float> mu,
                                           cuda_tool::BufferView<Float> stretch_b,
                                           cuda_tool::BufferView<Float> rate)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= indices.size())
            return;
        const auto p = indices(i);
        if(p(0) >= 0)
            lambda(i) = parameters(p(0));
        if(p(1) >= 0)
            mu(i) = parameters(p(1));
        if constexpr(M == Model::StrainLimitingBaraffWitkin)
        {
            if(shared_stretch(i))
                stretch_b(i) = lambda(i);
            else if(p(2) >= 0)
                stretch_b(i) = parameters(p(2));
            if(p(3) >= 0)
                rate(i) = parameters(p(3));
        }
    }

    template <Model M>
    __global__ void refresh_rest_basis_kernel(cuda_tool::CBufferView<Vector3i> triangles,
                                              cuda_tool::CBufferView<Vector3> rest,
                                              cuda_tool::BufferView<Matrix2x2> inverses)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= triangles.size())
            return;
        const auto t = triangles(i);
        Vector9    Y;
        for(int v = 0; v < 3; ++v)
            Y.segment<3>(3 * v) = rest(t(v));
        inverses(i) = inverse_rest_basis<M>(Y);
    }

    template <Model M>
    __global__ void assemble_shell_parameters_kernel(
        cuda_tool::CBufferView<Vector3i>          triangles,
        cuda_tool::CBufferView<Vector4i>          material_indices,
        cuda_tool::CBufferView<IndexT>            shared_stretch,
        cuda_tool::CBufferView<Vector3i>          rest_indices,
        cuda_tool::CBufferView<Float>             rest_mass_density,
        cuda_tool::CBufferView<Float>             lambda,
        cuda_tool::CBufferView<Float>             mu,
        cuda_tool::CBufferView<Float>             stretch_b,
        cuda_tool::CBufferView<Float>             rate,
        cuda_tool::CBufferView<Vector3>           current,
        cuda_tool::CBufferView<Vector3>           rest,
        cuda_tool::CBufferView<Vector3>           predicted,
        cuda_tool::CBufferView<Vector3>           external_accelerations,
        cuda_tool::CBufferView<Vector4>           soft_targets,
        cuda_tool::CBufferView<Float>             thicknesses,
        cuda_tool::CBufferView<IndexT>            fixed,
        cuda_tool::TripletMatrixView<Float, 3, 1> output,
        Float                                     dt,
        bool                                      material,
        bool                                      rest_shape)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= triangles.size())
            return;
        const auto t = triangles(i);
        Vector9    X, Y;
        for(int v = 0; v < 3; ++v)
        {
            X.segment<3>(3 * v) = current(t(v));
            Y.segment<3>(3 * v) = rest(t(v));
        }
        Vector4 coefficients{lambda(i), mu(i), lambda(i), 0};
        if constexpr(M == Model::StrainLimitingBaraffWitkin)
        {
            coefficients(2) = stretch_b(i);
            coefficients(3) = rate(i);
        }
        const Float thickness =
            (thicknesses(t(0)) + thicknesses(t(1)) + thicknesses(t(2))) / 3;
        const auto  E    = edges(Y);
        const Float area = Float{0.5} * E.col(0).cross(E.col(1)).norm();
        if(material)
        {
            for(int kind = 0; kind < 4; ++kind)
            {
                const auto parameter = material_indices(i)(kind);
                Vector9    gradient  = Vector9::Zero();
                if(parameter >= 0)
                {
                    Vector4 unit = Vector4::Zero();
                    unit(kind)   = 1;
                    if(kind != 3)
                    {
                        unit(3) = coefficients(3);
                        if(kind == 0 && shared_stretch(i))
                            unit(2) = 1;
                        gradient = gradient_density<M>(X, Y, unit);
                    }
                    else
                    {
                        Vector4 upper = coefficients, lower = coefficients;
                        upper(3) = 1;
                        lower(3) = 0;
                        gradient = gradient_density<M>(X, Y, upper)
                                   - gradient_density<M>(X, Y, lower);
                    }
                    gradient *= area * integration_scale<M>(thickness, dt);
                }
                for(int v = 0; v < 3; ++v)
                {
                    Vector3 block = gradient.segment<3>(3 * v);
                    if(fixed(t(v)))
                        block.setZero();
                    output(i * 12 + kind * 3 + v).write(t(v), parameter >= 0 ? parameter : 0, block);
                }
            }
        }
        if(rest_shape)
        {
            Matrix9x9 derivative = rest_jacobian<M>(X, Y, coefficients, thickness, dt);
            const Vector9 darea = area_gradient(Y);
            const Float volume_scale = thickness == 0 ? Float{1} : 2 * thickness;
            for(int v = 0; v < 3; ++v)
            {
                Vector3 inertia_displacement = current(t(v)) - predicted(t(v));
                // Prescribed forces are fixed. Their M^{-1} predictor dependence cancels.
                if(external_accelerations.size())
                    inertia_displacement += dt * dt * external_accelerations(t(v));
                if(soft_targets.size())
                {
                    const Vector4 target = soft_targets(t(v));
                    inertia_displacement +=
                        target(3) * (current(t(v)) - target.head<3>());
                }
                derivative.block<3, 9>(3 * v, 0) +=
                    (volume_scale / 3) * rest_mass_density(t(v))
                    * inertia_displacement * darea.transpose();
            }
            const auto offset = (material ? triangles.size() * 12 : 0) + i * 27;
            for(int k = 0; k < 9; ++k)
            {
                const auto parameter = rest_indices(t(k / 3))(k % 3);
                for(int v = 0; v < 3; ++v)
                {
                    Vector3 block = derivative.block<3, 1>(3 * v, k);
                    if(parameter < 0 || fixed(t(v)))
                        block.setZero();
                    output(offset + k * 3 + v).write(t(v), parameter >= 0 ? parameter : 0, block);
                }
            }
        }
    }
}  // namespace shell_diff

template <class Constitution, shell_diff::Model Model>
class ShellDiffReporter : public Codim2DConstitutionDiffParmReporter
{
  public:
    using Base = Codim2DConstitutionDiffParmReporter;
    using Base::Base;

  private:
    U64 get_uid() const noexcept override
    {
        return Constitution::ConstitutionUID;
    }
    void do_build(typename Base::BuildInfo&) override
    {
        m_fem  = &this->template require<FiniteElementMethod>();
        m_rest = &this->template require<FEMDiffSimManager>();
    }
    Constitution& model()
    {
        return static_cast<Constitution&>(this->constitution());
    }
    void do_init(FiniteElementMethod::FilteredInfo& info) override
    {
        m_primitive_count  = info.primitive_count();
        m_primitive_offset = info.constitution_info().primitive_offset;
        vector<Vector4i> indices(m_primitive_count, -Vector4i::Ones());
        vector<IndexT>   shared(m_primitive_count, 0);
        auto             geometries = this->world().scene().geometries();
        info.for_each(
            geometries,
            [](geometry::SimplicialComplex& sc)
            { return sc.triangles().topo().view(); },
            [&](const FiniteElementMethod::ForEachInfo& I, const Vector3i&)
            {
                auto sc =
                    geometries[I.geo_info().geo_slot_index]->geometry().template as<geometry::SimplicialComplex>();
                constexpr const char* names[] = {
                    "diff/lambda", "diff/mu", "diff/stretch_stiffness_b", "diff/strain_rate"};
                for(int k = 0; k < 4; ++k)
                {
                    auto attribute = sc->triangles().template find<IndexT>(names[k]);
                    if(attribute)
                        indices[I.global_index()](k) =
                            attribute->view()[I.local_index()];
                }
                if constexpr(Model != shell_diff::Model::StrainLimitingBaraffWitkin)
                {
                    UIPC_ASSERT(indices[I.global_index()](2) < 0
                                    && indices[I.global_index()](3) < 0,
                                "This shell has no directional stretch or strain-rate parameters");
                }
                else
                {
                    shared[I.global_index()] =
                        !sc->triangles().template find<Float>("stretch_stiffness_b");
                }
                m_has_material |= indices[I.global_index()].maxCoeff() >= 0;
            });
        info.for_each(this->world().scene().rest_geometries(),
                      [&](const FiniteElementMethod::ForEachInfo&, geometry::SimplicialComplex& sc)
                      {
                          auto attribute = sc.vertices().find<Vector3i>("diff/position");
                          if(attribute)
                              for(const auto& entry : attribute->view())
                                  m_has_rest |= entry.maxCoeff() >= 0;
                      });
        m_material_indices.copy_from(indices);
        m_shared_stretch.copy_from(shared);
        m_host_indices = std::move(indices);
        m_host_shared  = std::move(shared);
        validate_material();
    }
    auto triangles()
    {
        return m_fem->codim_2ds().subview(m_primitive_offset, m_primitive_count);
    }
    auto stretch_b()
    {
        if constexpr(Model == shell_diff::Model::StrainLimitingBaraffWitkin)
            return model().stretch_bs.view();
        else
            return cuda_tool::BufferView<Float>{};
    }
    auto strain_rate()
    {
        if constexpr(Model == shell_diff::Model::StrainLimitingBaraffWitkin)
            return model().strain_rates.view();
        else
            return cuda_tool::BufferView<Float>{};
    }
    void validate_material()
    {
        const auto  p = this->world().scene().diff_sim().parameters().view();
        const auto& c = model();
        for(SizeT i = 0; i < m_host_indices.size(); ++i)
        {
            const auto indices = m_host_indices[i];
            UIPC_ASSERT_THROW(indices.maxCoeff() < static_cast<IndexT>(p.size()),
                              "Shell parameter index exceeds parameter count");
            const Float lambda = indices(0) >= 0 ? p[indices(0)] : c.h_lambdas[i];
            const Float mu = indices(1) >= 0 ? p[indices(1)] : c.h_mus[i];
            if constexpr(Model != shell_diff::Model::StrainLimitingBaraffWitkin)
                UIPC_ASSERT_THROW(std::isfinite(lambda) && std::isfinite(mu)
                                      && mu > 0 && lambda + mu > 0,
                                  "The membrane requires mu > 0 and lambda + mu > 0");
            else
            {
                const Float kb = m_host_shared[i] ? lambda :
                                 indices(2) >= 0  ? p[indices(2)] :
                                                    c.h_stretch_bs[i];
                const Float rate = indices(3) >= 0 ? p[indices(3)] : c.h_strain_rates[i];
                UIPC_ASSERT_THROW(std::isfinite(lambda) && lambda >= 0 && std::isfinite(mu)
                                      && mu >= 0 && std::isfinite(kb) && kb >= 0
                                      && std::isfinite(rate) && rate >= 0,
                                  "Baraff-Witkin coefficients must be finite and nonnegative");
            }
        }
    }
    void do_validate(GlobalDiffSimManager::DiffParmUpdateInfo&) override
    {
        validate_material();
    }
    void do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info) override
    {
        if(m_has_material && m_primitive_count)
        {
            auto kernel = shell_diff::update_material_kernel<Model>;
            kernel<<<cuda_tool::best_grid_dim(m_primitive_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                m_material_indices.cview(),
                m_shared_stretch.cview(),
                info.parameters(),
                model().lambdas.view(),
                model().mus.view(),
                stretch_b(),
                strain_rate());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
        if(m_has_rest && m_primitive_count)
        {
            auto kernel = shell_diff::refresh_rest_basis_kernel<Model>;
            kernel<<<cuda_tool::best_grid_dim(m_primitive_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                triangles(), m_fem->x_bars(), model().inv_B_matrices.view());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    void do_report_extent(GlobalDiffSimManager::DiffParmExtentInfo& info) override
    {
        info.triplet_count(m_primitive_count
                           * ((m_has_material ? 12 : 0) + (m_has_rest ? 27 : 0)));
    }
    void do_assemble(typename Base::DiffParmInfo& info) override
    {
        if(!m_primitive_count || (!m_has_material && !m_has_rest))
            return;
        auto kernel = shell_diff::assemble_shell_parameters_kernel<Model>;
        kernel<<<cuda_tool::best_grid_dim(m_primitive_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
            info.indices(),
            m_material_indices.cview(),
            m_shared_stretch.cview(),
            m_rest->rest_parameter_indices(),
            m_rest->rest_mass_density(),
            model().lambdas.cview(),
            model().mus.cview(),
            stretch_b(),
            strain_rate(),
            info.xs(),
            info.x_bars(),
            info.x_tildes(),
            m_fem->vertex_external_force_accs(),
            m_rest->soft_position_targets(),
            info.thicknesses(),
            info.is_fixed(),
            info.pGpP(),
            info.dt(),
            m_has_material,
            m_has_rest);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    FiniteElementMethod*              m_fem              = nullptr;
    FEMDiffSimManager*                m_rest             = nullptr;
    SizeT                             m_primitive_count  = 0;
    SizeT                             m_primitive_offset = 0;
    bool                              m_has_material     = false;
    bool                              m_has_rest         = false;
    cuda_tool::DeviceBuffer<Vector4i> m_material_indices;
    cuda_tool::DeviceBuffer<IndexT>   m_shared_stretch;
    vector<Vector4i>                  m_host_indices;
    vector<IndexT>                    m_host_shared;
};
}  // namespace uipc::backend::cuda
