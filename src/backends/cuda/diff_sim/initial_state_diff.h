#pragma once
#include <sim_system.h>
#include <cuda_tool/cuda_tool.h>
#include <diff_sim/global_diff_sim_manager.h>

namespace uipc::backend::cuda
{
class FiniteElementMethod;
class FiniteElementVertexReporter;
class AffineBodyDynamics;
class AffineBodyVertexReporter;
class GlobalJointDofManager;

// Initial inputs are parameters, not an extra solved frame.
class InitialStateDiff final : public SimSystem
{
  public:
    using SimSystem::SimSystem;
    void accumulate_inertia(SizeT                              frame,
                            cuda_tool::CDenseVectorView<Float> adjoint,
                            cuda_tool::BufferView<Float>       gradient);
    auto fem_indices() const { return m_fem_indices.cview(); }
    auto fem_maps() const { return m_fem_maps.cview(); }
    auto abd_indices() const { return m_abd_indices.cview(); }

  private:
    friend class SimEngine;
    void                 do_build() override;
    void                 init();
    void                 update(GlobalDiffSimManager::DiffParmUpdateInfo& info);
    FiniteElementMethod* m_fem                          = nullptr;
    FiniteElementVertexReporter*         m_fem_vertices = nullptr;
    AffineBodyDynamics*                  m_abd          = nullptr;
    AffineBodyVertexReporter*            m_abd_vertices = nullptr;
    SimSystemSlot<GlobalJointDofManager> m_joints;
    vector<Matrix4x4>                    m_input_transforms;
    vector<vector<Vector3>>              m_input_positions;
    cuda_tool::DeviceBuffer<Vector3i>    m_fem_indices;
    cuda_tool::DeviceBuffer<Vector3>     m_fem_base, m_fem_translation;
    cuda_tool::DeviceBuffer<Matrix3x3>   m_fem_maps;
    cuda_tool::DeviceBuffer<Vector12i>   m_abd_indices;
};
}  // namespace uipc::backend::cuda
