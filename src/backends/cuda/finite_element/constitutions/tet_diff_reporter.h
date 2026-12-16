#pragma once
#include <finite_element/fem_3d_constitution_diff_parm_reporter.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <finite_element/constitutions/tet_parameter_derivatives.h>

namespace uipc::backend::cuda
{
namespace tet_diff
{
    struct Snk1
    {
        static constexpr int         MaterialCount = 2;
        static constexpr const char* names[]       = {"diff/lambda", "diff/mu"};

        template <class Constitution>
        static auto first_buffer(Constitution& model)
        {
            return model.lambdas.view();
        }
        template <class Constitution>
        static auto second_buffer(Constitution& model)
        {
            return model.mus.view();
        }

        template <class Constitution>
        static void validate(const Constitution& model, SizeT i, Vector2i indices, span<const Float> parameters)
        {
            const Float lambda =
                indices(0) >= 0 ? parameters[indices(0)] : model.h_lambdas[i];
            const Float mu = indices(1) >= 0 ? parameters[indices(1)] : model.h_mus[i];
            if(indices.maxCoeff() < 0 && lambda == 0 && mu == 0)
                return;  // An unselected mass-only tet is not a material design variable.
            UIPC_ASSERT_THROW(std::isfinite(lambda) && lambda > 0
                                  && std::isfinite(mu) && mu >= 0,
                              "Native SNK1 requires finite lambda > 0 and mu >= 0");
        }
        static __device__ Vector12 material_column(const Vector12& X, const Vector12& Y, int column)
        {
            return material_jacobian(X, Y).col(column);
        }
        static __device__ RestDerivative rest_column(
            const Vector12& X, const Vector12& Y, Float lambda, Float mu, int column)
        {
            return rest_derivative(X, Y, mu, lambda, column);
        }
    };

    template <class Law>
    static __global__ void update_material_kernel(cuda_tool::CBufferView<Vector2i> indices,
                                                  cuda_tool::CBufferView<Float> parameters,
                                                  cuda_tool::BufferView<Float> first,
                                                  cuda_tool::BufferView<Float> second)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= indices.size())
            return;
        const auto p = indices(i);
        if(p(0) >= 0)
            first(i) = parameters(p(0));
        if constexpr(Law::MaterialCount == 2)
            if(p(1) >= 0)
                second(i) = parameters(p(1));
    }

    // One local parameter column per task. No dense global parameter Jacobian.
    template <class Law>
    static __global__ void assemble_parameters_kernel(
        cuda_tool::CBufferView<Vector4i>          tets,
        cuda_tool::CBufferView<Vector2i>          material_indices,
        cuda_tool::CBufferView<Vector3i>          rest_indices,
        cuda_tool::CBufferView<Float>             density,
        cuda_tool::CBufferView<Float>             first,
        cuda_tool::CBufferView<Float>             second,
        cuda_tool::CBufferView<Vector3>           current,
        cuda_tool::CBufferView<Vector3>           rest,
        cuda_tool::CBufferView<Vector3>           predicted,
        cuda_tool::CBufferView<Vector3>           external_acceleration,
        cuda_tool::CBufferView<Vector4>           soft_targets,
        cuda_tool::CBufferView<IndexT>            fixed,
        cuda_tool::TripletMatrixView<Float, 3, 1> records,
        Float                                     dt,
        bool                                      material,
        bool                                      shape)
    {
        const auto work             = blockIdx.x * blockDim.x + threadIdx.x;
        const int  material_columns = material ? Law::MaterialCount : 0;
        const int  columns          = material_columns + (shape ? 12 : 0);
        if(work >= columns * tets.size())
            return;
        const auto   e           = work / columns;
        const int    column      = work % columns;
        const auto   t           = tets(e);
        const bool   is_material = column < material_columns;
        const int    rest_column = column - material_columns;
        const IndexT parameter =
            is_material ? material_indices(e)(column) :
                          rest_indices(t(rest_column / 3))(rest_column % 3);
        if(parameter < 0)
            return;  // The owning manager initializes unused slots.
        Vector12 X, Y;
        for(int v = 0; v < 4; ++v)
        {
            X.segment<3>(3 * v) = current(t(v));
            Y.segment<3>(3 * v) = rest(t(v));
        }
        Vector12 result;
        if(is_material)
            result = dt * dt * Law::material_column(X, Y, column);
        else
        {
            Float second_value = 0;
            if constexpr(Law::MaterialCount == 2)
                second_value = second(e);
            const auto derivative =
                Law::rest_column(X, Y, first(e), second_value, rest_column);
            result = dt * dt * derivative.gradient;
            for(int v = 0; v < 4; ++v)
            {
                Vector3 displacement = current(t(v)) - predicted(t(v));
                if(external_acceleration.size())
                    displacement += dt * dt * external_acceleration(t(v));
                if(soft_targets.size())
                {
                    const auto target = soft_targets(t(v));
                    displacement += target(3) * (current(t(v)) - target.head<3>());
                }
                result.segment<3>(3 * v) += density(t(v)) * derivative.volume / 4 * displacement;
            }
        }
        for(int v = 0; v < 4; ++v)
        {
            Vector3 value = result.segment<3>(3 * v);
            if(fixed(t(v)))
                value.setZero();
            records(4 * work + v).write(t(v), parameter, value);
        }
    }
}  // namespace tet_diff

template <class Constitution, class Law = tet_diff::Snk1>
class TetDiffReporter : public FEM3DConstitutionDiffParmReporter
{
  public:
    using Base = FEM3DConstitutionDiffParmReporter;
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
        m_count = info.primitive_count();
        m_host_indices.resize(m_count, -Vector2i::Ones());
        auto geometries = this->world().scene().geometries();
        info.for_each(
            geometries,
            [](geometry::SimplicialComplex& sc)
            { return sc.tetrahedra().topo().view(); },
            [&](const FiniteElementMethod::ForEachInfo& item, const Vector4i&)
            {
                auto* sc = geometries[item.geo_info().geo_slot_index]
                               ->geometry()
                               .template as<geometry::SimplicialComplex>();
                for(int k = 0; k < Law::MaterialCount; ++k)
                    if(auto attribute =
                           sc->tetrahedra().template find<IndexT>(Law::names[k]))
                        m_host_indices[item.global_index()](k) =
                            attribute->view()[item.local_index()];
                m_has_material |= m_host_indices[item.global_index()].maxCoeff() >= 0;
            });
        info.for_each(this->world().scene().rest_geometries(),
                      [&](const FiniteElementMethod::ForEachInfo&, geometry::SimplicialComplex& sc)
                      {
                          if(auto indices = sc.vertices().find<Vector3i>("diff/position"))
                              for(const auto& p : indices->view())
                                  m_has_rest |= p.maxCoeff() >= 0;
                      });
        const auto parameters = this->world().scene().diff_sim().parameters().size();
        for(const auto& p : m_host_indices)
            UIPC_ASSERT_THROW(p.maxCoeff() < static_cast<IndexT>(parameters),
                              "Tetrahedral parameter index out of range");
        validate_material();
        m_indices.copy_from(m_host_indices);
    }
    void validate_material()
    {
        if(!m_has_material || !m_count)
            return;
        const auto parameters = this->world().scene().diff_sim().parameters().view();
        for(SizeT i = 0; i < m_host_indices.size(); ++i)
            Law::validate(model(), i, m_host_indices[i], parameters);
    }
    void do_validate(GlobalDiffSimManager::DiffParmUpdateInfo&) override
    {
        validate_material();
    }
    void do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info) override
    {
        if(!m_has_material || !m_count)
            return;
        auto kernel = tet_diff::update_material_kernel<Law>;
        kernel<<<cuda_tool::best_grid_dim(m_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
            m_indices.cview(),
            info.parameters(),
            Law::first_buffer(model()),
            Law::second_buffer(model()));
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    void do_report_extent(GlobalDiffSimManager::DiffParmExtentInfo& info) override
    {
        info.triplet_count(4 * work_count());
    }
    void do_assemble(typename Base::DiffParmInfo& info) override
    {
        const auto work = work_count();
        if(!work)
            return;
        auto kernel = tet_diff::assemble_parameters_kernel<Law>;
        kernel<<<cuda_tool::best_grid_dim(work, kernel), cuda_tool::best_block_dim(kernel)>>>(
            info.indices(),
            m_indices.cview(),
            m_rest->rest_parameter_indices(),
            m_rest->rest_mass_density(),
            Law::first_buffer(model()),
            Law::second_buffer(model()),
            info.xs(),
            info.x_bars(),
            m_fem->x_tildes(),
            m_fem->vertex_external_force_accs(),
            m_rest->soft_position_targets(),
            info.is_fixed(),
            info.pGpP(),
            info.dt(),
            m_has_material,
            m_has_rest);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    SizeT work_count() const
    {
        return m_count
               * ((m_has_material ? Law::MaterialCount : 0) + (m_has_rest ? 12 : 0));
    }
    FiniteElementMethod* m_fem          = nullptr;
    FEMDiffSimManager*   m_rest         = nullptr;
    SizeT                m_count        = 0;
    bool                 m_has_material = false, m_has_rest = false;
    vector<Vector2i>     m_host_indices;
    cuda_tool::DeviceBuffer<Vector2i> m_indices;
};
}  // namespace uipc::backend::cuda
