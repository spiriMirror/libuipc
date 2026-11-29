#pragma once
#include <sim_system.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda
{
class GlobalLinearSystem;
class GlobalDiffSimManager;
class GlobalAdjointMethodReplayer;
class GlobalTrajectoryFilter;
class GlobalContactManager;
class GlobalDyTopoEffectManager;
class GlobalDiffContactManager;
class GradientHessianComputer;
class AffineBodyDynamics;
class FiniteElementMethod;
class ContactAdjointProducts;
class InitialStateDiff;

class AdjointMethod final : public SimSystem
{
  public:
    using SimSystem::SimSystem;

    class Impl
    {
      public:
        // H[ii] * lambda[i] = f[i]
        cuda_tool::DeviceDenseVector<Float> f;         // full f[0...N-1]
        cuda_tool::DeviceDenseVector<Float> lambda_i;  // lambda[i]
        cuda_tool::DeviceDenseVector<Float> frame_rhs;
        cuda_tool::DeviceDenseVector<Float> residual;
        cuda_tool::DeviceDenseVector<Float> preconditioned;
        cuda_tool::DeviceVar<IndexT>        never_converged;
        bool                                validation_initialized = false;
        bool                                using_bdf1             = false;
        SizeT                               last_selection_frame   = 0;
        cuda_tool::DeviceBuffer<IndexT>     SDI;   // Selected Dof Indices
        cuda_tool::DeviceBuffer<Float>      dofs;  // Selected Dofs

        GlobalLinearSystem*      global_linear_system      = nullptr;  // H[ii]
        GlobalDiffSimManager*    global_diff_sim_manager   = nullptr;
        GradientHessianComputer* gradient_hessian_computer = nullptr;

        GlobalAdjointMethodReplayer* global_adjoint_method_replayer = nullptr;
        GlobalTrajectoryFilter*      global_trajectory_filter       = nullptr;
        GlobalContactManager*        global_contact_manager         = nullptr;
        GlobalDyTopoEffectManager*   global_dytopo_effect_manager   = nullptr;
        GlobalDiffContactManager*    global_diff_contact_manager    = nullptr;
        AffineBodyDynamics*          affine_body_dynamics           = nullptr;
        FiniteElementMethod*         finite_element_method          = nullptr;
        ContactAdjointProducts*      contact_products               = nullptr;
        InitialStateDiff*            initial_states                 = nullptr;
    };

  private:
    virtual void do_build() override;
    virtual void do_apply_recover(RecoverInfo& info) override;

    friend class AdjointMethodFeatureOverrider;
    void select_dofs(SizeT frame, cuda_tool::CBufferView<IndexT> in_SDI);
    void receive_dofs(cuda_tool::BufferView<Float> out_dofs);
    // only be called by AdjointMethodFeatureOverrider
    void compute_dLdP(cuda_tool::BufferView<Float>  out_dLdP,
                      cuda_tool::CBufferView<Float> in_dLdx);
    void compute_dLdP_static(cuda_tool::BufferView<Float>  out_dLdP,
                             cuda_tool::CBufferView<Float> in_dLdx);
    void assemble(SizeT frame);
    void solve_frame(cuda_tool::DenseVectorView<Float>  lambda,
                     cuda_tool::CDenseVectorView<Float> rhs);


    Impl m_impl;
};
}  // namespace uipc::backend::cuda
