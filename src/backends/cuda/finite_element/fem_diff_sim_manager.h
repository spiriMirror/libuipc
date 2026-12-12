#pragma once
#include <sim_system.h>
#include <cuda_tool/cuda_tool.h>
#include <diff_sim/global_diff_sim_manager.h>

namespace uipc::backend::cuda
{
class FiniteElementMethod;
class FiniteElementVertexReporter;
class GlobalDiffSimManager;

class FEMDiffSimManager final : public SimSystem
{
  public:
    using SimSystem::SimSystem;

    class Impl
    {
      public:
        void init(backend::WorldVisitor& world);
        void update_parms(GlobalDiffSimManager::DiffParmUpdateInfo& info);
        void update_rest_geometry();
        void validate_parms(backend::WorldVisitor& world) const;
        void accumulate_explicit_mass_gradient(const GlobalDiffSimManager::AdjointProductInfo& info,
                                               Float dt);

        struct RestMesh
        {
            IndexT slot, dim;
            U64    constitution_uid;
            SizeT vertex_offset, vertex_count, primitive_offset, primitive_count;
            vector<Float> orientations;
        };
        vector<RestMesh> rest_meshes;

        vector<Vector3i> h_v_parm_indices;
        vector<IndexT>   h_v_indices;
        vector<Vector2i> h_explicit_mass_bindings;  // FEM vertex, design index

        cuda_tool::DeviceBuffer<Vector3i> v_parm_indices;
        cuda_tool::DeviceBuffer<IndexT>   v_indices;
        cuda_tool::DeviceBuffer<Vector3i> rest_parameter_indices;
        cuda_tool::DeviceBuffer<Float>    rest_mass_density;
        cuda_tool::DeviceBuffer<Vector4>  soft_position_targets;
        cuda_tool::DeviceBuffer<Vector2i> explicit_mass_bindings;
        cuda_tool::DeviceBuffer<IndexT>   updated_mass_vertices;
        cuda_tool::DeviceBuffer<IndexT>   updated_edges;
        cuda_tool::DeviceBuffer<Float>    rod_rest_areas;
        cuda_tool::DeviceBuffer<IndexT>   updated_triangles;
        cuda_tool::DeviceBuffer<IndexT>   updated_tetrahedra;
        cuda_tool::DeviceBuffer<Float>    tetrahedron_orientation;

        GlobalDiffSimManager*        global_diff_sim_manager = nullptr;
        FiniteElementMethod*         finite_element_method   = nullptr;
        FiniteElementVertexReporter* vertex_reporter         = nullptr;
    };

    auto rest_parameter_indices() const noexcept
    {
        return m_impl.rest_parameter_indices.cview();
    }
    auto rest_mass_density() const noexcept
    {
        return m_impl.rest_mass_density.cview();
    }
    auto rod_rest_areas() const noexcept
    {
        return m_impl.rod_rest_areas.cview();
    }
    bool has_rest_parameters() const noexcept
    {
        return m_impl.v_indices.size() != 0;
    }
    // Replayed soft targets: xyz = target, w = mass-normalized stiffness.
    void set_soft_position_constraints(cuda_tool::CBufferView<IndexT>  vertices,
                                       cuda_tool::CBufferView<Vector3> targets,
                                       cuda_tool::CBufferView<Float> strengths);
    auto soft_position_targets() const noexcept
    {
        return m_impl.soft_position_targets.cview();
    }

  private:
    // Internal:
    virtual void do_build() override;

    Impl m_impl;
};
}  // namespace uipc::backend::cuda
