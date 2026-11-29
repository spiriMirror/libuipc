#pragma once
#include <sim_system.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
class GlobalVertexManager;
class GlobalContactManager;
class GlobalDyTopoEffectManager;
class GlobalTrajectoryFilter;
class GlobalDiffSimManager;
class AffineBodyDynamics;
class AffineBodyVertexReporter;
class ABDDiffSimManager;
class FiniteElementMethod;
class FiniteElementVertexReporter;
class FEMDiffSimManager;
class HalfPlane;
class HalfPlaneVertexReporter;
class InitialStateDiff;

class ContactAdjointProducts final : public SimSystem
{
  public:
    using SimSystem::SimSystem;
    void accumulate(SizeT                              frame,
                    cuda_tool::CDenseVectorView<Float> adjoint,
                    cuda_tool::DenseVectorView<Float>  trajectory_rhs,
                    cuda_tool::BufferView<Float>       parameter_gradient);

  private:
    void                                    do_build() override;
    GlobalVertexManager*                    m_vertices       = nullptr;
    GlobalContactManager*                   m_contact        = nullptr;
    GlobalDyTopoEffectManager*              m_point_energy   = nullptr;
    GlobalTrajectoryFilter*                 m_trajectory     = nullptr;
    GlobalDiffSimManager*                   m_diff           = nullptr;
    AffineBodyDynamics*                     m_abd            = nullptr;
    AffineBodyVertexReporter*               m_abd_vertices   = nullptr;
    ABDDiffSimManager*                      m_abd_parameters = nullptr;
    FiniteElementMethod*                    m_fem            = nullptr;
    SimSystemSlot<FEMDiffSimManager>        m_fem_parameters;
    FiniteElementVertexReporter*            m_fem_vertices   = nullptr;
    HalfPlane*                              m_plane          = nullptr;
    HalfPlaneVertexReporter*                m_plane_vertices = nullptr;
    InitialStateDiff*                       m_initial        = nullptr;
    S<const geometry::AttributeSlot<Float>> m_dt;
    cuda_tool::DeviceBuffer<Vector3>        m_mapped_adjoint;
    cuda_tool::DeviceBuffer<Vector3>        m_history_product;
    cuda_tool::DeviceBuffer<Vector3>        m_point_gradient;
    cuda_tool::DeviceBuffer<Vector3>        m_current_product;
};
}  // namespace uipc::backend::cuda
