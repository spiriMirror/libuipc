#pragma once
#include <sim_system.h>
#include <cuda_tool/cuda_tool.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <affine_body/abd_jacobi_matrix.h>

namespace uipc::backend::cuda
{
class AffineBodyDynamics;
class AffineBodyVertexReporter;
class GlobalDiffSimManager;

class ABDDiffSimManager final : public SimSystem
{
  public:
    using SimSystem::SimSystem;

    class Impl
    {
      public:
        void init(backend::WorldVisitor& world);
        void update_parms(GlobalDiffSimManager::DiffParmUpdateInfo& info);
        void validate_parms(backend::WorldVisitor& world) const;

        struct RestSurface
        {
            IndexT           slot;
            SizeT            vertex_count;
            Float            rho;
            vector<Vector3i> faces;
            vector<IndexT>   orientations;
        };
        vector<RestSurface> rest_surfaces;

        //vector<Vector3i>             h_triangles;
        //cuda_tool::DeviceBuffer<Vector3i> triangles;

        // triangles that need diff optimization
        vector<Vector3i>                  h_diff_triangles;
        cuda_tool::DeviceBuffer<Vector3i> diff_triangles;

        // tetrahedra that need diff optimization
        vector<Vector4i>                  h_diff_tetrahedra;
        cuda_tool::DeviceBuffer<Vector4i> diff_tetrahedra;
        // vertices that need diff optimization
        vector<IndexT>                  h_diff_vertices;
        cuda_tool::DeviceBuffer<IndexT> diff_vertices;
        // bodies that need diff optimization
        vector<IndexT>                  h_diff_bodies;
        cuda_tool::DeviceBuffer<IndexT> diff_bodies;

        vector<Float>                  h_body_rho;
        cuda_tool::DeviceBuffer<Float> body_rho;

        // a mapping from vertex to DiffSim parameters
        // -1: this vertex is not a DiffSim parameter
        // >=0: the index of the DiffSim parameter
        vector<Vector3i>                  h_diff_rest_positions;
        cuda_tool::DeviceBuffer<Vector3i> diff_rest_positions;

        vector<Vector3>                  h_instance_gravity;
        cuda_tool::DeviceBuffer<Vector3> instance_gravity;


        GlobalDiffSimManager*     global_diff_sim_manager = nullptr;
        AffineBodyDynamics*       affine_body_dynamics    = nullptr;
        AffineBodyVertexReporter* vertex_reporter         = nullptr;
        // Mass reconstruction needs all faces of a selected body, whereas
        // derivative records only need faces incident to selected vertices.
        cuda_tool::DeviceBuffer<Vector3i> mass_triangles;
    };

    cuda_tool::CBufferView<Vector3i> diff_triangles() const noexcept
    {
        return m_impl.diff_triangles;
    }

    cuda_tool::CBufferView<Vector4i> diff_tetrahedra() const noexcept
    {
        return m_impl.diff_tetrahedra;
    }

    cuda_tool::CBufferView<Vector3i> diff_rest_positions() const noexcept
    {
        return m_impl.diff_rest_positions;
    }

    cuda_tool::CBufferView<IndexT> diff_vertices() const noexcept
    {
        return m_impl.diff_vertices;
    }

    cuda_tool::CBufferView<IndexT> diff_bodies() const noexcept
    {
        return m_impl.diff_bodies;
    }

    cuda_tool::CBufferView<Float> body_mass_density() const noexcept
    {
        return m_impl.body_rho;
    }

    cuda_tool::CBufferView<Vector3> instance_gravity() const noexcept
    {
        return m_impl.instance_gravity;
    }

  private:
    // Internal:
    virtual void do_build() override;

    Impl m_impl;
};
}  // namespace uipc::backend::cuda
