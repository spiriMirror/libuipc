#include <diff_sim/adjoint_method.h>
#include <uipc/common/log.h>
#include <uipc/diff_sim/adjoint_method_feature.h>  // base feature
#include <diff_sim/adjoint_method_feature.h>       // overridden feature
#include <sim_engine.h>
#include <time_integrator/bdf1_flag.h>
#include <linear_system/global_linear_system.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <diff_sim/global_adjoint_method_replayer.h>
#include <collision_detection/global_trajectory_filter.h>
#include <contact_system/global_contact_manager.h>
#include <dytopo_effect_system/global_dytopo_effect_manager.h>
#include <contact_system/global_diff_contact_manager.h>
#include <cuda/atomic>
#include <affine_body/affine_body_dynamics.h>
#include <finite_element/finite_element_method.h>
#include <cuda_tool/linear_reduction.h>
#include <contact_system/contact_adjoint_products.h>
#include <diff_sim/initial_state_diff.h>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    __global__ void AdjointMethod_prepare_rhs_kernel(
        cuda_tool::CDenseVectorView<Float> source,
        cuda_tool::DenseVectorView<Float>  destination,
        cuda_tool::CBufferView<IndexT>     affine_fixed,
        cuda_tool::CBufferView<IndexT>     fem_fixed,
        cuda_tool::CBufferView<Vector3i>   fem_fixed_dofs,
        IndexT                             affine_offset,
        IndexT                             fem_offset)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= source.size())
            return;
        bool fixed = false;
        if(i >= affine_offset && i < affine_offset + 12 * affine_fixed.size())
            fixed = affine_fixed((i - affine_offset) / 12) != 0;
        if(i >= fem_offset && i < fem_offset + 3 * fem_fixed.size())
        {
            fixed = fem_fixed((i - fem_offset) / 3) != 0;
            if(fem_fixed_dofs.size())
                fixed = fixed || fem_fixed_dofs((i - fem_offset) / 3)((i - fem_offset) % 3);
        }
        destination(i) = fixed ? Float{0} : source(i);
    }

    template <int M, int N>
    __global__ void AdjointMethod_transpose_product_kernel(
        cuda_tool::DenseVectorView<Float>          y,
        cuda_tool::CTripletMatrixView<Float, M, N> A,
        Float                                      alpha,
        cuda_tool::CDenseVectorView<Float>         x,
        IndexT                                     x_offset)
    {
        const auto I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= A.triplet_count())
            return;
        auto&& [i, j, block] = A(I);
        bool zero            = true;
        for(int r = 0; r < M; ++r)
            for(int c = 0; c < N; ++c)
            {
                UIPC_KERNEL_ASSERT(isfinite(block(r, c)),
                                   "Nonfinite adjoint derivative at triplet %d",
                                   I);
                zero = zero && block(r, c) == Float{0};
            }
        // Unused parameter slots contain an exact zero block and dummy indices.
        if(zero)
            return;
        const auto row = M * i - x_offset;
        const auto col = N * j;
        UIPC_KERNEL_ASSERT(row >= 0 && row + M <= x.size() && col >= 0
                               && col + N <= y.size(),
                           "Adjoint block index outside vector dimensions");
        const Vector<Float, N> product =
            alpha * block.transpose() * x.template segment<M>(row).as_eigen();
        y.template segment<N>(col).atomic_add(product);
    }

    __global__ void AdjointMethod_check_finite_kernel(cuda_tool::CDenseVectorView<Float> vec)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= vec.size())
            return;
        UIPC_KERNEL_ASSERT(isfinite(vec(i)), "Nonfinite adjoint vector entry %d", i);
    }

    template <typename Capture0, typename Capture1, typename Capture2>
    __global__ void AdjointMethod_diff_k2_kernel(int count, Capture0 f, Capture1 SDI, Capture2 dLdx)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto i = SDI(I);  // dof index
        cuda_tool::atomic_add(&f(i), dLdx(I));
    }

    template <typename Capture0, typename Capture1, typename Capture2>
    __global__ void AdjointMethod_diff_k3_kernel(int count, Capture0 dst_view, Capture1 src, Capture2 offset)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        //
        dst_view(I) = src(I) + offset;
    }

}  // namespace

REGISTER_SIM_SYSTEM(AdjointMethod);

void AdjointMethod::do_build()
{
    m_impl.using_bdf1              = find<BDF1Flag>() != nullptr;
    m_impl.global_linear_system    = &require<GlobalLinearSystem>();
    m_impl.global_diff_sim_manager = &require<GlobalDiffSimManager>();

    m_impl.global_adjoint_method_replayer = &require<GlobalAdjointMethodReplayer>();
    m_impl.global_trajectory_filter     = find<GlobalTrajectoryFilter>();
    m_impl.global_contact_manager       = find<GlobalContactManager>();
    m_impl.global_dytopo_effect_manager = find<GlobalDyTopoEffectManager>();
    m_impl.global_diff_contact_manager  = find<GlobalDiffContactManager>();
    m_impl.affine_body_dynamics         = find<AffineBodyDynamics>();
    m_impl.finite_element_method        = find<FiniteElementMethod>();
    m_impl.contact_products             = find<ContactAdjointProducts>();
    m_impl.initial_states               = &require<InitialStateDiff>();


    using uipc::diff_sim::AdjointMethodFeature;
    auto overrider = uipc::make_shared<AdjointMethodFeatureOverrider>(*this);
    auto feature   = uipc::make_shared<AdjointMethodFeature>(overrider);
    features().insert(feature);  // insert the overridden feature
}

void AdjointMethod::do_apply_recover(RecoverInfo& info)
{
    m_impl.last_selection_frame = info.frame();
    m_impl.dofs.clear();
    m_impl.SDI.clear();
}

// y = alpha * A^T * x + y
template <int M, int N>
void spmTv(cuda_tool::DenseVectorView<Float>          y,
           Float                                      alpha,
           cuda_tool::CTripletMatrixView<Float, M, N> A,
           cuda_tool::CDenseVectorView<Float>         x,
           IndexT                                     x_offset);

void check_vector_nan(cuda_tool::CDenseVectorView<Float> vec);

void fill_dLdX(cuda_tool::DenseVectorView<Float> f,
               cuda_tool::CBufferView<IndexT>    SDI,
               cuda_tool::CBufferView<Float>     dLdx);

void append_with_offset(cuda_tool::DeviceBuffer<IndexT>& dst,
                        cuda_tool::CBufferView<IndexT>   src,
                        IndexT                           offset);

static cuda_tool::DenseVectorView<Float> from_buffer_view(cuda_tool::BufferView<Float> view);

void AdjointMethod::select_dofs(SizeT frame, cuda_tool::CBufferView<IndexT> in_SDI)
{
    UIPC_ASSERT_THROW(frame == engine().frame(),
                      "Select DoFs for the current frame {}, got {}",
                      engine().frame(),
                      frame);
    UIPC_ASSERT_THROW(frame == m_impl.last_selection_frame + 1,
                      "Select DoFs once per frame in order. Expected frame {}, got {}",
                      m_impl.last_selection_frame + 1,
                      frame);

    if(in_SDI.size() == 0)
    {
        m_impl.last_selection_frame = frame;
        return;
    }

    Timer timer{"Select Dofs"};

    {  // Append Selected Dofs to m_impl.dofs
        auto offset = m_impl.dofs.size();
        m_impl.dofs.resize(m_impl.dofs.size() + in_SDI.size());
        auto dst_dofs = m_impl.dofs.view().subview(offset, in_SDI.size());
        m_impl.global_linear_system->collect_dofs(dst_dofs, in_SDI);
    }

    {  // Append Selected Dof Indices to m_impl.SDI (with frame-based offset)
        auto dof_offset = m_impl.global_diff_sim_manager->dof_offset(frame);
        append_with_offset(m_impl.SDI, in_SDI, dof_offset);
    }
    m_impl.last_selection_frame = frame;
}

void AdjointMethod::receive_dofs(cuda_tool::BufferView<Float> out_dofs)
{
    UIPC_ASSERT_THROW(out_dofs.size() == m_impl.dofs.size(),
                      "Size mismatch, expected dofs {}, yours {}",
                      m_impl.dofs.size(),
                      out_dofs.size());

    Timer timer{"Receive Dofs"};

    UIPC_ASSERT(m_impl.dofs.size() == m_impl.SDI.size(),
                "Selected Dofs and Selected Dof Indices size mismatch, dofs {}, SDI {}, why can it happen?",
                m_impl.dofs.size(),
                m_impl.SDI.size());

    out_dofs.copy_from(m_impl.dofs);
}

void AdjointMethod::compute_dLdP(cuda_tool::BufferView<Float>  out_dLdP,
                                 cuda_tool::CBufferView<Float> in_dLdx)
{
    UIPC_ASSERT_THROW(m_impl.using_bdf1,
                      "Backward requires the BDF1 integrator; BDF2 adjoint history is unsupported");
    m_impl.global_diff_sim_manager->validate_configuration();
    UIPC_ASSERT_THROW(out_dLdP.size()
                          == m_impl.global_diff_sim_manager->parameters().size(),
                      "Parameter-gradient buffer has the wrong size");
    UIPC_ASSERT_THROW(in_dLdx.size() == m_impl.SDI.size(),
                      "Output-gradient buffer has the wrong size");
    GlobalAdjointMethodReplayer::BackwardScope replay_scope{*m_impl.global_adjoint_method_replayer};
    /***************************************************************************************
    *                                  Function Shortcuts
    ***************************************************************************************/

    auto dof_count = [&](SizeT N)
    { return m_impl.global_adjoint_method_replayer->dof_count(N); };

    auto dof_offset = [&](SizeT N)
    { return m_impl.global_adjoint_method_replayer->dof_offset(N); };

    auto replay = [&](SizeT frame)
    { m_impl.global_adjoint_method_replayer->replay(frame); };

    auto solve_adjoint = [&](cuda_tool::DenseVectorView<Float>  lambda_i,
                             cuda_tool::CDenseVectorView<Float> f)
    { solve_frame(lambda_i, f); };

    auto Hij   = [&] { return m_impl.global_diff_sim_manager->Hij(); };
    auto pGipP = [&] { return m_impl.global_diff_sim_manager->pGipP(); };

    /***************************************************************************************
    *                                  Core Pipeline
    ***************************************************************************************/

    auto& f        = m_impl.f;
    auto& lambda_i = m_impl.lambda_i;
    auto& SDI      = m_impl.SDI;
    auto  dLdP     = from_buffer_view(out_dLdP);

    Timer timer{"Adjoint Method"};

    auto N = engine().frame();
    UIPC_ASSERT(N >= 1, "requires frame >= 1, yours {}.", N);
    auto dof_offset_N = dof_offset(N);
    auto dof_count_N  = dof_count(N);
    auto total_dof    = dof_count_N + dof_offset_N;

    // 1. Seed the adjoint right-hand sides with the loss gradient.
    {
        Timer timer{"Fill dLdX"};

        f.resize(total_dof);
        f.fill(0.0);
        fill_dLdX(f, SDI, in_dLdx);
    }
    // 2. dLdP = 0
    out_dLdP.fill(0.0);

    // 3. Replay from frame N to 1
    for(SizeT i = N; i >= 1; --i)
    {
        spdlog::info(R"(>>> Begin Backward: {})", i);

        auto dof_count_i  = dof_count(i);
        auto dof_offset_i = dof_offset(i);
        // 1) lambda_i = 0
        {
            lambda_i.resize(dof_count_i);
            lambda_i.fill(0.0);
        }

        // 2) replay to frame i
        replay(i);

        // Internal constitutive updates from frame i to i+1 can contribute
        // to the current bias term before the mechanical adjoint is solved.
        m_impl.global_diff_sim_manager->accumulate_rhs({i, f.view(), out_dLdP});

        // 3) assemble H[ii], H[ij] and pG[i]pP
        {
            Timer timer{"Assemble System"};
            assemble(i);
        }

        // 4) solve lambda_i: // H[ii] * lambda[i] = f[i]
        {
            Timer timer{"Solve Adjoint"};
            auto  f_i = f.view().subview(dof_offset_i, dof_count_i);

            // local PCG
            // check_vector_nan(f_i);
            solve_adjoint(lambda_i, f_i);
            // check_vector_nan(lambda_i);
        }


        // 5) update f: (spmv)
        // f = f - H[ij]^T * lambda_i
        {
            Timer timer{"Update Adjoint System Rhs"};
            auto  HijV = Hij();
            spmTv<3, 3>(f.view(), -1.0, HijV, lambda_i, dof_offset_i);
        }

        // 6) update dLdP: (spmv)
        // dLdP = dLdP - pG[i]pP^T * lambda_i
        {
            Timer timer{"Update dLdP"};
            auto  pGipPV = pGipP();
            // check_vector_nan(lambda_i);
            spmTv<3, 1>(dLdP, -1.0, pGipPV, lambda_i, dof_offset_i);
        }

        m_impl.initial_states->accumulate_inertia(i, lambda_i.cview(), out_dLdP);
        if(m_impl.contact_products)
            m_impl.contact_products->accumulate(i, lambda_i.cview(), f.view(), out_dLdP);
        m_impl.global_diff_sim_manager->accumulate_products(
            {i, lambda_i.cview(), f.view(), out_dLdP});

        spdlog::info(R"(<<< End Backward: {})", i);
    }
    replay_scope.finish();
}

void AdjointMethod::solve_frame(cuda_tool::DenseVectorView<Float>  lambda,
                                cuda_tool::CDenseVectorView<Float> rhs)
{
    const auto                       frame = engine().frame();
    cuda_tool::CBufferView<IndexT>   affine_fixed;
    cuda_tool::CBufferView<IndexT>   fem_fixed;
    cuda_tool::CBufferView<Vector3i> fem_fixed_dofs;
    IndexT                           affine_offset = 0;
    IndexT                           fem_offset    = 0;
    if(auto* abd = m_impl.affine_body_dynamics)
    {
        affine_fixed  = abd->body_is_fixed();
        affine_offset = abd->dof_offset(frame);
    }
    if(auto* fem = m_impl.finite_element_method)
    {
        fem_fixed      = fem->is_fixed();
        fem_fixed_dofs = fem->fixed_dofs();
        fem_offset     = fem->dof_offset(frame);
    }
    UIPC_ASSERT(rhs.size() == 12 * affine_fixed.size() + 3 * fem_fixed.size(),
                "Unsupported adjoint DoF layout");
    m_impl.frame_rhs.resize(rhs.size());
    if(rhs.size())
    {
        auto kernel = AdjointMethod_prepare_rhs_kernel;
        kernel<<<cuda_tool::best_grid_dim(rhs.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            rhs, m_impl.frame_rhs.view(), affine_fixed, fem_fixed, fem_fixed_dofs, affine_offset, fem_offset);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    // Stable frame-local addresses allow reuse of the PCG graph across reverse frames.
    if(rhs.size() == 0)
        return;
    if(!m_impl.validation_initialized)
    {
        m_impl.never_converged        = IndexT{0};
        m_impl.validation_initialized = true;
    }
    auto& system = m_impl.global_linear_system->m_impl;
    m_impl.residual.resize(rhs.size());
    m_impl.preconditioned.resize(rhs.size());
    const auto initial = m_impl.global_linear_system->solve_adjoint_variable(
        lambda, m_impl.frame_rhs.cview());
    Float initial_measure = 0;
    if(initial.provided && !initial.pending)
    {
        initial_measure = initial.value;
        UIPC_ASSERT_THROW(std::isfinite(initial_measure) && initial_measure >= 0,
                          "Invalid initial preconditioned adjoint residual");
    }
    else if(!initial.provided)
    {
        system.apply_preconditioner(m_impl.preconditioned.view(),
                                    m_impl.frame_rhs.cview(),
                                    m_impl.never_converged.cview());
        initial_measure =
            system.ctx.dot(m_impl.frame_rhs.cview(), m_impl.preconditioned.cview());
        UIPC_ASSERT_THROW(std::isfinite(initial_measure) && initial_measure >= 0,
                          "Invalid initial preconditioned adjoint residual");
    }
    {
        auto kernel = AdjointMethod_prepare_rhs_kernel;
        kernel<<<cuda_tool::best_grid_dim(rhs.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            lambda.as_const(), lambda, affine_fixed, fem_fixed, fem_fixed_dofs, affine_offset, fem_offset);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    m_impl.residual.buffer_view().copy_from(m_impl.frame_rhs.cview().buffer_view());
    system.spmv(-1, lambda.as_const(), 1, m_impl.residual.view());
    system.apply_preconditioner(m_impl.preconditioned.view(),
                                m_impl.residual.cview(),
                                m_impl.never_converged.cview());
    const Float final_measure =
        system.ctx.dot(m_impl.residual.cview(), m_impl.preconditioned.cview());
    if(initial.provided && initial.pending)
    {
        initial_measure = m_impl.global_linear_system->pending_adjoint_initial_rz();
        UIPC_ASSERT_THROW(std::isfinite(initial_measure) && initial_measure >= 0,
                          "Invalid initial preconditioned adjoint residual");
    }
    if(initial_measure == Float{0})
    {
        const Float rhs_norm_sq =
            system.ctx.dot(m_impl.frame_rhs.cview(), m_impl.frame_rhs.cview());
        UIPC_ASSERT_THROW(rhs_norm_sq == 0, "Invalid zero initial preconditioned adjoint residual for nonzero RHS");
    }
    const Float tolerance =
        world().scene().config().find<Float>("diff_sim/linear_system/tol_rate")->view()[0];
    const Float target = tolerance * initial_measure;
    UIPC_ASSERT_THROW(std::isfinite(final_measure) && std::abs(final_measure) <= target,
                      "Frame {} adjoint did not reach its residual target: {} > {}",
                      frame,
                      final_measure,
                      target);
}

void AdjointMethod::compute_dLdP_static(cuda_tool::BufferView<Float>  out_dLdP,
                                        cuda_tool::CBufferView<Float> in_dLdx)
{
    UIPC_ASSERT_THROW(engine().frame() == 1,
                      "Single-step sensitivities retain inertia. Multi-frame and velocity-reset trajectories require the full reverse pass.");
    compute_dLdP(out_dLdP, in_dLdx);
}

void AdjointMethod::assemble(SizeT frame)
{
    /***************************************************************************************
    *                                  Function Shortcuts
    ***************************************************************************************/

    auto compute_contact = [this]
    {
        if(m_impl.global_dytopo_effect_manager)
        {
            Timer timer{"Compute Contact"};
            GlobalDyTopoEffectManager::ComputeDyTopoEffectInfo info;
            info.project_hessian(false);
            m_impl.global_dytopo_effect_manager->compute_dytopo_effect(info);
        }
    };

    auto compute_diff_contact = [this]
    {
        if(m_impl.global_diff_contact_manager)
        {
            Timer timer{"Compute Contact Diff Dof"};
            m_impl.global_diff_contact_manager->compute_diff_contact();
        }
    };

    /***************************************************************************************
    *                                  Core Pipeline
    ***************************************************************************************/

    try
    {
        // 1) detect the DCD candidates and compute the contact
        compute_contact();
        m_impl.global_linear_system->prepare_adjoint_system();

        // 2) compute the diff contact: H and pGpP
        compute_diff_contact();

        // 3) assemble H and pGpP: H[ij] and pG[i]pP
        {
            Timer timer{"Assemble Diff Dof&Parm"};
            m_impl.global_diff_sim_manager->assemble(frame);
        }
    }
    catch(const SimEngineException& e)
    {
        spdlog::error("SimEngine Backward Error: {}", e.what());
        engine().status().push_back(core::EngineStatus::error(e.what()));
        throw;
    }
}
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
// y = alpha * A^T * x + y.
template <int M, int N>
void spmTv(cuda_tool::DenseVectorView<Float>          y,
           Float                                      alpha,
           cuda_tool::CTripletMatrixView<Float, M, N> A,
           cuda_tool::CDenseVectorView<Float>         x,
           IndexT                                     x_offset)
{
    if(A.triplet_count())
    {
        auto kernel = AdjointMethod_transpose_product_kernel<M, N>;
        kernel<<<cuda_tool::best_grid_dim(A.triplet_count(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            y, A, alpha, x, x_offset);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void check_vector_nan(cuda_tool::CDenseVectorView<Float> vec)
{
    if(vec.size())
    {
        auto kernel = AdjointMethod_check_finite_kernel;
        kernel<<<cuda_tool::best_grid_dim(vec.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(vec);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

// f = dLdx
void fill_dLdX(cuda_tool::DenseVectorView<Float> f,
               cuda_tool::CBufferView<IndexT>    SDI,
               cuda_tool::CBufferView<Float>     dLdx)
{
    using namespace cuda_tool;

    {
        const int task_count = static_cast<int>(SDI.size());
        if(task_count > 0)
        {
            auto kernel =
                AdjointMethod_diff_k2_kernel<std::decay_t<decltype(f.viewer())>,
                                             std::decay_t<decltype(SDI.viewer())>,
                                             std::decay_t<decltype(dLdx.viewer())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count, f.viewer(), SDI.viewer(), dLdx.viewer());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
}


void append_with_offset(cuda_tool::DeviceBuffer<IndexT>& dst,
                        cuda_tool::CBufferView<IndexT>   src,
                        IndexT                           offset)
{
    auto dst_size = dst.size();
    dst.resize(dst_size + src.size());
    auto dst_view = dst.view().subview(dst_size, src.size());

    using namespace cuda_tool;

    {
        const int task_count = static_cast<int>(src.size());
        if(task_count > 0)
        {
            auto kernel =
                AdjointMethod_diff_k3_kernel<std::decay_t<decltype(dst_view.viewer())>,
                                             std::decay_t<decltype(src.viewer())>,
                                             std::decay_t<decltype(offset)>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count, dst_view.viewer(), src.viewer(), offset);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
}

static cuda_tool::DenseVectorView<Float> from_buffer_view(cuda_tool::BufferView<Float> view)
{
    return cuda_tool::DenseVectorView<Float>{
        view.data(), 0, (int)view.size(), (int)view.size()};
}


}  // namespace uipc::backend::cuda
