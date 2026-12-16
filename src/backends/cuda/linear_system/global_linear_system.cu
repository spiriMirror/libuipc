/*
 * NVIDIA contributions: fused SpMV/dot and preconditioner dispatch, blockwise
 * assembly, layout generation and unsupported-layout fallback; the combined
 * ABD/FEM block-diagonal PCG step, the upper BCOO conversion, assembly side
 * streams and prelaunched producers, the FEM gather beside the legacy stream
 * and its in-place writes, batched count read-backs, preconditioner reuse on
 * odd Newton iterations, the Newton-step slope for the line search, parallel
 * PCG preconditioner branches (also in the setup chain), the preconditioner
 * preparation beside the conversion and the deferred solution retrieval; the
 * in-place lead's elastic producers prelaunched right after the contact
 * assembly launch and held to the SMs the contact blocks leave, late Hessian
 * blocks counted after the rest of the assembly is issued and placed behind
 * it, the preconditioner preparation from the DyTopo hook and the one-kernel
 * triplet clear.
 *
 * The NVIDIA notice applies to the contributions described above, not to the
 * pre-existing libuipc or other contributors' code.
 */

/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <algorithm>
#include <linear_system/global_linear_system.h>
#include <linear_system/diag_linear_subsystem.h>
#include <linear_system/off_diag_linear_subsystem.h>
#include <uipc/common/range.h>
#include <linear_system/iterative_solver.h>
#include <linear_system/global_preconditioner.h>
#include <linear_system/local_preconditioner.h>
#include <linear_system/fused_pcg_kernels.h>
#include <fstream>
#include <sim_engine.h>
#include <backends/common/backend_path_tool.h>
#include <cub/block/block_reduce.cuh>
#include <Eigen/Sparse>
#include <utils/matrix_market.h>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void GlobalLinearSystem_select_dofs_kernel(
        cuda_tool::BufferView<Float>       selected,
        cuda_tool::CBufferView<IndexT>     indices,
        cuda_tool::CDenseVectorView<Float> state)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= indices.size())
            return;
        const auto index = indices(i);
        UIPC_KERNEL_ASSERT(index >= 0 && index < state.size(),
                           "Selected DoF %d is outside [0, %d)",
                           index,
                           state.size());
        selected(i) = state(index);
    }
}  // namespace

void GlobalLinearSystem::collect_dofs(cuda_tool::BufferView<Float>   selected,
                                      cuda_tool::CBufferView<IndexT> indices)
{
    UIPC_ASSERT(selected.size() == indices.size(), "Selected DoF size mismatch");
    m_impl.selected_state.resize(m_impl.x.size());
    const auto offsets = m_impl.diag_dof_offsets_counts.offsets();
    const auto counts  = m_impl.diag_dof_offsets_counts.counts();
    for(auto&& [i, subsystem] : enumerate(m_impl.diag_subsystems.view()))
    {
        CurrentDofInfo info;
        info.m_dofs = m_impl.selected_state.view().subview(offsets[i], counts[i]);
        subsystem->report_dofs(info);
    }
    if(indices.size())
    {
        auto kernel = GlobalLinearSystem_select_dofs_kernel;
        kernel<<<cuda_tool::best_grid_dim(indices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            selected, indices, m_impl.selected_state.cview());
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void GlobalLinearSystem::prepare_adjoint_system()
{
    m_impl.build_linear_system();
}

GlobalLinearSystem::AdjointInitialMeasure GlobalLinearSystem::solve_adjoint_variable(
    cuda_tool::DenseVectorView<Float> lambda, cuda_tool::CDenseVectorView<Float> rhs)
{
    UIPC_ASSERT(lambda.size() == dof_count() && rhs.size() == dof_count(),
                "Adjoint dimensions do not match the current frame");
    if(m_impl.empty_system)
        return {.provided = true, .pending = false, .value = 0};
    UIPC_ASSERT(m_impl.iterative_solver, "An iterative solver is required for adjoints");
    SolvingInfo info{&m_impl};
    info.m_b                              = rhs;
    info.m_x                              = lambda;
    info.m_require_nonnegative_initial_rz = true;
    const auto& config                    = world().scene().config();
    info.m_tolerance_override =
        config.find<Float>("diff_sim/linear_system/tol_rate")->view()[0];
    info.m_iteration_limit_override =
        config.find<IndexT>("diff_sim/linear_system/max_iter")->view()[0];
    info.m_graph_mode_override =
        config.find<IndexT>("diff_sim/linear_system/use_cuda_graph")->view()[0];
    m_impl.iterative_solver->solve(info);
    if(info.has_initial_rz_pending())
        return {.provided = true, .pending = true, .value = 0};
    if(info.has_initial_rz())
        return {.provided = true, .pending = false, .value = info.initial_rz()};
    return {};
}

Float GlobalLinearSystem::pending_adjoint_initial_rz()
{
    UIPC_ASSERT(m_impl.iterative_solver, "An iterative solver is required for adjoints");
    return m_impl.iterative_solver->pending_initial_rz();
}

REGISTER_SIM_SYSTEM(GlobalLinearSystem);

GlobalLinearSystem::~GlobalLinearSystem()
{
    if(m_impl.in_place_event)
        cudaEventDestroy(m_impl.in_place_event);
}

namespace
{
    constexpr int FusedPcgBlockSize = 256;

    // marks triplets [begin, end) unwritten: (-1, -1, 0)
    __global__ void global_linear_system_clear_triplets_kernel(
        cuda_tool::BufferView<int>       rows,
        cuda_tool::BufferView<int>       cols,
        cuda_tool::BufferView<Matrix3x3> values,
        int                              begin,
        int                              end)
    {
        int i = begin + blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= end)
            return;
        rows(i)   = -1;
        cols(i)   = -1;
        values(i) = Matrix3x3::Zero();
    }

    __global__ void fused_pcg_update_xr_segment_kernel(
        cuda_tool::DenseVectorView<Float>  x,
        cuda_tool::CDenseVectorView<Float> p,
        cuda_tool::DenseVectorView<Float>  r,
        cuda_tool::CDenseVectorView<Float> Ap,
        cuda_tool::CDense<Float>           rz,
        cuda_tool::CDense<Float>           pAp,
        cuda_tool::CDense<IndexT>          converged,
        int                                n)
    {
        const int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n || *converged != 0)
            return;

        const Float alpha = *rz / *pAp;
        x(i) += alpha * p(i);
        r(i) -= alpha * Ap(i);
    }

    __global__ void fused_pcg_dot_segment_kernel(cuda_tool::CDenseVectorView<Float> r,
                                                 cuda_tool::CDenseVectorView<Float> z,
                                                 cuda_tool::Dense<Float> rz_new,
                                                 cuda_tool::CDense<IndexT> converged,
                                                 int n)
    {
        using BlockReduce = cub::BlockReduce<Float, FusedPcgBlockSize>;
        __shared__ typename BlockReduce::TempStorage storage;

        const int   i     = blockIdx.x * blockDim.x + threadIdx.x;
        const Float value = (i < n && *converged == 0) ? r(i) * z(i) : Float{0};
        const Float sum   = BlockReduce(storage).Sum(value);
        if(threadIdx.x == 0 && sum != Float{0})
            atomicAdd(rz_new.data(), sum);
    }

    __global__ void fused_pcg_identity_update_apply_dot_kernel(
        cuda_tool::DenseVectorView<Float>  x,
        cuda_tool::CDenseVectorView<Float> p,
        cuda_tool::DenseVectorView<Float>  r,
        cuda_tool::CDenseVectorView<Float> Ap,
        cuda_tool::DenseVectorView<Float>  z,
        cuda_tool::CDense<Float>           rz,
        cuda_tool::CDense<Float>           pAp,
        cuda_tool::Dense<Float>            rz_new,
        cuda_tool::CDense<IndexT>          converged,
        int                                n)
    {
        using BlockReduce = cub::BlockReduce<Float, FusedPcgBlockSize>;
        __shared__ typename BlockReduce::TempStorage storage;

        const int i     = blockIdx.x * blockDim.x + threadIdx.x;
        Float     value = 0;
        if(i < n && *converged == 0)
        {
            const Float alpha = *rz / *pAp;
            x(i) += alpha * p(i);
            const Float r_new = r(i) - alpha * Ap(i);
            r(i)              = r_new;
            z(i)              = r_new;
            value             = r_new * r_new;
        }

        const Float sum = BlockReduce(storage).Sum(value);
        if(threadIdx.x == 0 && sum != Float{0})
            atomicAdd(rz_new.data(), sum);
    }

    __global__ void fused_pcg_block_diag_update_apply_dot_kernel(
        FusedPcgBlockDiagSegment<Matrix12x12> block12,
        FusedPcgBlockDiagSegment<Matrix3x3>   block3,
        cuda_tool::CDense<Float>              rz,
        cuda_tool::CDense<Float>              pAp,
        cuda_tool::Dense<Float>               rz_new,
        cuda_tool::CDense<IndexT>             converged)
    {
        const int body_blocks =
            ((int)block12.diag_inv.size() + FusedPcgBlock12PerBlock - 1) / FusedPcgBlock12PerBlock;
        if((int)blockIdx.x < body_blocks)
            fused_pcg_block12_update_apply_dot(blockIdx.x,
                                               block12.diag_inv,
                                               block12.x,
                                               block12.p,
                                               block12.r,
                                               block12.Ap,
                                               block12.z,
                                               rz,
                                               pAp,
                                               rz_new,
                                               converged);
        else
            fused_pcg_block3_update_apply_dot(blockIdx.x - body_blocks,
                                              block3.diag_inv,
                                              block3.x,
                                              block3.p,
                                              block3.r,
                                              block3.Ap,
                                              block3.z,
                                              rz,
                                              pAp,
                                              rz_new,
                                              converged);
    }

    void launch_fused_pcg_update_xr_segment(cuda_tool::DenseVectorView<Float> x,
                                            cuda_tool::CDenseVectorView<Float> p,
                                            cuda_tool::DenseVectorView<Float> r,
                                            cuda_tool::CDenseVectorView<Float> Ap,
                                            cuda_tool::CVarView<Float> rz,
                                            cuda_tool::CVarView<Float> pAp,
                                            cuda_tool::CVarView<IndexT> converged,
                                            cudaStream_t stream)
    {
        const int n = (int)x.size();
        if(n == 0)
            return;
        const int grid_size = (n + FusedPcgBlockSize - 1) / FusedPcgBlockSize;
        fused_pcg_update_xr_segment_kernel<<<grid_size, FusedPcgBlockSize, 0, stream>>>(
            x, p, r, Ap, rz.cviewer(), pAp.cviewer(), converged.cviewer(), n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    void launch_fused_pcg_dot_segment(cuda_tool::CDenseVectorView<Float> r,
                                      cuda_tool::CDenseVectorView<Float> z,
                                      cuda_tool::VarView<Float>          rz_new,
                                      cuda_tool::CVarView<IndexT> converged,
                                      cudaStream_t                stream)
    {
        const int n = (int)r.size();
        if(n == 0)
            return;
        const int grid_size = (n + FusedPcgBlockSize - 1) / FusedPcgBlockSize;
        fused_pcg_dot_segment_kernel<<<grid_size, FusedPcgBlockSize, 0, stream>>>(
            r, z, rz_new.viewer(), converged.cviewer(), n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    void launch_fused_pcg_identity_update_apply_dot(GlobalLinearSystem::FusedPcgUpdateApplyDotInfo& info)
    {
        const int n = (int)info.x().size();
        if(n == 0)
            return;
        const int grid_size = (n + FusedPcgBlockSize - 1) / FusedPcgBlockSize;
        fused_pcg_identity_update_apply_dot_kernel<<<grid_size, FusedPcgBlockSize, 0, info.stream()>>>(
            info.x(),
            info.p(),
            info.r(),
            info.Ap(),
            info.z(),
            info.rz().cviewer(),
            info.pAp().cviewer(),
            info.rz_new().viewer(),
            info.converged().cviewer(),
            n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}  // namespace

void launch_fused_pcg_block_diag_update_apply_dot(
    const FusedPcgBlockDiagSegment<Matrix12x12>& block12,
    const FusedPcgBlockDiagSegment<Matrix3x3>&   block3,
    cuda_tool::CVarView<Float>                   rz,
    cuda_tool::CVarView<Float>                   pAp,
    cuda_tool::VarView<Float>                    rz_new,
    cuda_tool::CVarView<IndexT>                  converged,
    cudaStream_t                                 stream)
{
    UIPC_ASSERT(block12.x.size() == block12.diag_inv.size() * 12
                    && block3.x.size() == block3.diag_inv.size() * 3,
                "fused PCG block-diagonal segments have {}/{} scalars for {}/{} blocks",
                block12.x.size(),
                block3.x.size(),
                block12.diag_inv.size(),
                block3.diag_inv.size());

    const int body_blocks =
        (int)((block12.diag_inv.size() + FusedPcgBlock12PerBlock - 1) / FusedPcgBlock12PerBlock);
    const int vertex_blocks =
        (int)((block3.diag_inv.size() + FusedPcgBlockDiagThreads - 1) / FusedPcgBlockDiagThreads);
    const int grid_size = body_blocks + vertex_blocks;
    if(grid_size > 0)
    {
        fused_pcg_block_diag_update_apply_dot_kernel<<<grid_size, FusedPcgBlockDiagThreads, 0, stream>>>(
            block12,
            block3,
            rz.cviewer(),
            pAp.cviewer(),
            rz_new.viewer(),
            converged.cviewer());
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

SizeT GlobalLinearSystem::dof_count() const
{
    UIPC_ASSERT(m_impl.initialized,
                "GlobalLinearSystem::dof_count() is called before GlobalLinearSystem::init().");
    return m_impl.diag_dof_offsets_counts.total_count();
}

void GlobalLinearSystem::compute_gradient(ComputeGradientInfo& info)
{
    m_impl.compute_gradient(info);
}

void GlobalLinearSystem::do_build()
{
    auto& config = world().scene().config();
    auto dump_linear_system_attr = config.find<IndexT>("extras/debug/dump_linear_system");

    m_impl.need_debug_dump =
        dump_linear_system_attr ? dump_linear_system_attr->view()[0] : false;

    // Preconditioner reuse (see keeps_preconditioner()) is opt-in through
    // linear_system/keep_preconditioner and off by default: PCG stops on
    // |r^T z| <= tol_rate * |r0^T z0|, and a kept preconditioner, one Newton
    // step old, can inflate that norm, so the solve can stop while the step of
    // the free bodies is still about zero. Newton's displacement test then
    // passes and momentum is lost. It applies to the standard IPC Newton
    // loop only; AL-IPC changes its multipliers and active set between
    // Newton iterations and assembles every iteration.
    auto keep_attr = config.find<IndexT>("linear_system/keep_preconditioner");
    auto constitution_attr = config.find<std::string>("contact/constitution");
    m_impl.preconditioner_reuse =
        keep_attr && keep_attr->view()[0] != 0
        && (!constitution_attr || constitution_attr->view()[0] == "ipc");
}

void GlobalLinearSystem::_dump_A_b()
{
    auto path_tool = BackendPathTool(workspace());
    auto output_folder = path_tool.workspace(UIPC_RELATIVE_SOURCE_FILE, "debug");
    auto output_path_A = fmt::format("{}A.{}.{}.mtx",
                                     output_folder.string(),
                                     engine().frame(),
                                     engine().newton_iter());
    export_matrix_market(output_path_A, m_impl.bcoo_A.cview());
    logger::info("Dumped global linear system matrix A to {}", output_path_A);

    auto output_path_b = fmt::format("{}b.{}.{}.mtx",
                                     output_folder.string(),
                                     engine().frame(),
                                     engine().newton_iter());
    export_vector_market(output_path_b, m_impl.b.cview());
    logger::info("Dumped global linear system vector b to {}", output_path_b);
}

void GlobalLinearSystem::_dump_x()
{
    auto path_tool = BackendPathTool(workspace());
    auto output_folder = path_tool.workspace(UIPC_RELATIVE_SOURCE_FILE, "debug");
    export_vector_market(fmt::format("{}x.{}.{}.mtx",
                                     output_folder.string(),
                                     engine().frame(),
                                     engine().newton_iter()),
                         m_impl.x.cview());
}


void GlobalLinearSystem::prepare_prelaunch(SizeT beside_blocks)
{
    m_impl.prepare_prelaunch(beside_blocks);
}

void GlobalLinearSystem::prelaunch_ahead()
{
    m_impl.prelaunch_ahead();
}

void GlobalLinearSystem::prelaunch_assembly(bool contact_launched)
{
    m_impl.prelaunch_assembly(contact_launched);
    // An iteration that assembles its preconditioners prepares them here,
    // beside the DyTopo work, instead of in front of the conversion.
    if(m_impl.initialized
       && !(m_impl.preconditioner_reuse && keeps_preconditioner(engine().newton_iter())))
        m_impl.prepare_preconditioners();
}

void GlobalLinearSystem::solve(bool defer_retrieve)
{
    m_impl.last_solve_iterations = 0;
    m_impl.last_solve_pending    = false;
    m_impl.build_linear_system(m_impl.preconditioner_reuse
                               && keeps_preconditioner(engine().newton_iter()));

    if(m_impl.empty_system) [[unlikely]]
        return;

    if(m_impl.need_debug_dump) [[unlikely]]
        _dump_A_b();

    m_impl.solve_linear_system();

    if(m_impl.need_debug_dump) [[unlikely]]
        _dump_x();

    m_impl.distribute_solution(defer_retrieve);
}

Float GlobalLinearSystem::diag_norm()
{
    m_impl.build_linear_system();
    return m_impl.diag_norm();
}

Float GlobalLinearSystem::mass_norm()
{
    m_impl.build_linear_system();
    return m_impl.mass_norm();
}

Float GlobalLinearSystem::newton_step_slope()
{
    if(m_impl.empty_system)
        return 0.0;
    return -m_impl.ctx.dot(m_impl.b.cview(), m_impl.x.cview());
}

void GlobalLinearSystem::Impl::init()
{
    // 1) Init all diag subsystems and off-diag subsystems

    auto diag_subsystem_view     = diag_subsystems.view();
    auto off_diag_subsystem_view = off_diag_subsystems.view();

    {
        // Sort the diag subsystems by their UIDs to ensure the order is consistent
        // ref: https://github.com/spiriMirror/libuipc/issues/271
        std::ranges::sort(diag_subsystem_view,
                          [](const DiagLinearSubsystem* a, const DiagLinearSubsystem* b)
                          { return a->uid() < b->uid(); });
        std::ranges::sort(off_diag_subsystem_view,
                          [](const OffDiagLinearSubsystem* a,
                             const OffDiagLinearSubsystem* b) -> bool
                          { return a->uid() < b->uid(); });
    }


    auto total_count = diag_subsystem_view.size() + off_diag_subsystem_view.size();
    subsystem_infos.resize(total_count);

    // Diag System Always Go First
    auto diag_span = span{subsystem_infos}.subspan(0, diag_subsystem_view.size());
    // Off Diag System Always After Diag System
    auto off_diag_span = span{subsystem_infos}.subspan(diag_subsystem_view.size(),
                                                       off_diag_subsystem_view.size());
    {
        auto offset = 0;
        for(auto i : range(diag_span.size()))
        {
            auto& dst_diag                  = diag_span[i];
            dst_diag.is_diag                = true;
            dst_diag.local_index            = i;
            auto index                      = offset + i;
            dst_diag.index                  = index;
            diag_subsystem_view[i]->m_index = index;
        }

        offset += diag_subsystem_view.size();
        for(auto i : range(off_diag_span.size()))
        {
            auto& dst_off_diag       = off_diag_span[i];
            dst_off_diag.is_diag     = false;
            dst_off_diag.local_index = i;
            dst_off_diag.index       = offset + i;
        }

        for(auto&& [i, diag_subsystem] : enumerate(diag_subsystem_view))
            diag_subsystem->init();

        for(auto&& [i, off_diag_subsystem] : enumerate(off_diag_subsystem_view))
            off_diag_subsystem->init();
    }


    // 2) DoF Offsets/Counts
    {
        diag_dof_offsets_counts.resize(diag_subsystem_view.size());
        auto diag_dof_counts = diag_dof_offsets_counts.counts();
        for(auto&& [i, diag_subsystem] : enumerate(diag_subsystem_view))
        {
            InitDofExtentInfo info;
            diag_subsystem->report_init_extent(info);
            diag_dof_counts[i] = info.m_dof_count;
            if(info.m_prelaunch_in_place && in_place_lead < 0)
                in_place_lead = static_cast<IndexT>(i);
        }
        diag_dof_offsets_counts.scan();
        auto diag_dof_offsets = diag_dof_offsets_counts.offsets();
        for(auto&& [i, diag_subsystem] : enumerate(diag_subsystem_view))
        {
            InitDofInfo info;
            info.m_dof_offset = diag_dof_offsets[i];
            info.m_dof_count  = diag_dof_counts[i];
            diag_subsystem->receive_init_dof_info(info);
        }
    }
    accuracy_statisfied_flags.resize(diag_subsystem_view.size());

    // 3) Triplet Offsets/Counts
    subsystem_triplet_offsets_counts.resize(total_count);
    off_diag_lr_triplet_counts.resize(off_diag_subsystem_view.size());
    // The in-place lead's range first (its prefix position then does not
    // depend on the other subsystems' counts), the others in their order,
    // then the late blocks (DiagExtentInfo::late_extent()) in subsystem
    // order. No (row, col) key is shared across subsystems, and a
    // subsystem's late blocks stay behind its others: the stable sort of the
    // conversion puts the same entries in the same order under every key,
    // and the reduction sees the same sequence (in its own atomic order).
    triplet_offsets.resize(total_count, 0);
    triplet_order.clear();
    if(in_place_lead >= 0)
        triplet_order.push_back(diag_span[in_place_lead].index);
    for(auto&& [i, subsystem_info] : enumerate(subsystem_infos))
        if(in_place_lead < 0 || subsystem_info.index != diag_span[in_place_lead].index)
            triplet_order.push_back(subsystem_info.index);
    if(in_place_lead >= 0)
        CUDA_TOOL_CHECK(cudaEventCreateWithFlags(&in_place_event, cudaEventDisableTiming));

    // 4) Preconditioner
    // find out diag systems that don't have preconditioner
    auto local_preconditioner_view = local_preconditioners.view();

    for(auto precond : local_preconditioner_view)
    {
        auto index = precond->m_subsystem->m_index;
        local_preconditioner_owners_unique &= !diag_span[index].has_local_preconditioner;
        diag_span[index].has_local_preconditioner = true;
    }

    no_precond_diag_subsystem_indices.reserve(diag_span.size());
    for(auto&& [i, diag_info] : enumerate(diag_span))
    {
        if(!diag_info.has_local_preconditioner)
        {
            no_precond_diag_subsystem_indices.push_back(i);
        }
    }

    for(auto precond : local_preconditioner_view)
    {
        precond->init();
    }

    // Enough streams that the scene's longest single-block producer chains
    // (joints, constraints) each get their own; kept below the default of 8
    // hardware work queues together with the legacy stream.
    constexpr SizeT assembly_side_stream_count = 6;
    assembly_streams.create(assembly_side_stream_count);

    if(local_preconditioner_owners_unique && local_preconditioner_view.size() > 1)
        pcg_segment_streams.create(local_preconditioner_view.size() - 1);

    initialized = true;
}

void GlobalLinearSystem::Impl::prepare_prelaunch(SizeT beside_blocks)
{
    if(!initialized || assembly_streams.size() == 0)
        return;

    for(auto&& diag_subsystem : diag_subsystems.view())
    {
        PrelaunchInfo info;
        info.m_side_streams = &assembly_streams;
        diag_subsystem->prepare_prelaunch(info);
    }
    prelaunch_prepared = true;
    lead_ahead         = false;
    ahead_blocks       = beside_blocks;
}

void GlobalLinearSystem::Impl::prelaunch_ahead()
{
    // The latency-bound contact kernels take one SM per one-warp block, and
    // an elastic producer of whole-SM blocks issued right after them, held
    // to the SMs they leave, runs beside them (issued after the other DyTopo
    // kernels, it would find no free SM). The in-place lead decides whether
    // it prelaunches here.
    const SizeT beside_blocks = std::exchange(ahead_blocks, 0);
    if(!prelaunch_prepared || beside_blocks == 0 || in_place_lead < 0)
        return;
    if(sm_count == 0)
    {
        int device = 0;
        CUDA_TOOL_CHECK(cudaGetDevice(&device));
        CUDA_TOOL_CHECK(cudaDeviceGetAttribute(&sm_count, cudaDevAttrMultiProcessorCount, device));
    }
    const int beside = static_cast<int>(std::min<SizeT>(beside_blocks, sm_count));

    auto diag_subsystem_view = diag_subsystems.view();
    diag_fully_written_triplets.resize(diag_subsystem_view.size(), 0);
    in_place_written = false;

    PrelaunchInfo info;
    info.m_side_streams      = &assembly_streams;
    info.m_ahead_of_contact  = true;
    info.m_elastic_block_cap = std::max(sm_count / 2, sm_count - beside);
    info.m_sm_count          = sm_count;
    info.m_impl              = this;
    info.m_in_place_lead     = true;
    diag_subsystem_view[in_place_lead]->prelaunch_assembly(info);
    if(!in_place_written)
        return;
    diag_fully_written_triplets[in_place_lead] = info.m_fully_written_triplets;
    lead_ahead                                 = true;
}

void GlobalLinearSystem::Impl::prelaunch_assembly(bool contact_launched)
{
    if(!initialized || assembly_streams.size() == 0)
        return;

    if(!prelaunch_prepared)
        prepare_prelaunch(0);
    prelaunch_prepared = false;

    auto diag_subsystem_view = diag_subsystems.view();
    diag_fully_written_triplets.resize(diag_subsystem_view.size(), 0);
    if(!lead_ahead)
        in_place_written = false;

    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystem_view))
    {
        PrelaunchInfo info;
        info.m_side_streams     = &assembly_streams;
        info.m_contact_launched = contact_launched;
        info.m_impl             = this;
        info.m_in_place_lead    = static_cast<IndexT>(i) == in_place_lead;
        diag_subsystem->prelaunch_assembly(info);
        if(info.m_fully_written_triplets > 0)
            diag_fully_written_triplets[i] = info.m_fully_written_triplets;
    }
    lead_ahead           = false;
    assembly_prelaunched = true;
}

void GlobalLinearSystem::Impl::build_linear_system(bool keep_preconditioner)
{
    Timer timer{"Build Linear System"};
    empty_system = !_update_subsystem_extent();

    if(empty_system) [[unlikely]]
    {
        // nothing consumes prelaunched producers; finish them before their
        // buffers are reused
        wait_in_place();
        in_place_written = false;
        assembly_streams.join();
        assembly_prelaunched = false;
        std::ranges::fill(diag_fully_written_triplets, 0);
        logger::warn("The global linear system is empty, skip *assembling, *solving and *solution distributing phase.");
        return;
    }

    {
        Timer t{"Assemble Subsystems"};
        _assemble_linear_system();
        assembly_prelaunched = false;
        std::ranges::fill(diag_fully_written_triplets, 0);
        // the next prelaunch may write in place with this layout
        in_place_ready = in_place_lead >= 0;
    }

    // A kept preconditioner was assembled for the same DoF layout, so its
    // buffers (and every captured PCG graph using them) stay valid. Decided
    // before the conversion, so the local preconditioners prepare their
    // assembly beside it.
    const bool assemble_preconditioner =
        !keep_preconditioner || preconditioner_layout_generation != dof_layout_generation;
    if(assemble_preconditioner)
        prepare_preconditioners();

    {
        Timer t{"Convert To BCOO"};
        converter.convert_upper(triplet_A, bcoo_A);
        // upload the nnz count for graph-stable SpMV launches (async on the
        // default stream; drained before any solve reads it)
        triplet_count_dev = (IndexT)bcoo_A.triplet_count();
    }


    {
        Timer t{"Assemble Preconditioner"};
        if(assemble_preconditioner)
        {
            _assemble_preconditioner();
            preconditioner_layout_generation = dof_layout_generation;
            preconditioners_prepared         = false;
        }
    }

    logger::info("GlobalLinearSystem has {} DoFs, Unique Triplet Count: {}",
                 b.size(),
                 bcoo_A.triplet_count());
}

bool GlobalLinearSystem::Impl::_update_subsystem_extent()
{
    bool dof_count_changed     = false;
    bool triplet_count_changed = false;

    auto diag_subsystem_view      = diag_subsystems.view();
    auto off_diag_subsystem_view  = off_diag_subsystems.view();
    auto diag_dof_counts          = diag_dof_offsets_counts.counts();
    auto diag_dof_offsets         = diag_dof_offsets_counts.offsets();
    auto subsystem_triplet_counts = subsystem_triplet_offsets_counts.counts();

    diag_late.assign(diag_subsystem_view.size(), 0);
    diag_late_counts.assign(diag_subsystem_view.size(), 0);
    late_pending  = false;
    late_reported = false;

    for(const auto& subsystem_info : subsystem_infos)
    {
        if(subsystem_info.is_diag)
        {
            auto           dof_i          = subsystem_info.local_index;
            auto           triplet_i      = subsystem_info.index;
            auto&          diag_subsystem = diag_subsystem_view[dof_i];
            DiagExtentInfo info;
            diag_subsystem->report_extent(info);

            dof_count_changed |= diag_dof_counts[dof_i] != info.m_dof_count;
            diag_dof_counts[dof_i] = info.m_dof_count;
            diag_late[dof_i]       = info.m_late;
            late_pending |= info.m_late;


            triplet_count_changed |= subsystem_triplet_counts[triplet_i] != info.m_block_count;
            subsystem_triplet_counts[triplet_i] = info.m_block_count;
        }
        else
        {
            auto triplet_i = subsystem_info.index;
            auto& off_diag_subsystem = off_diag_subsystem_view[subsystem_info.local_index];
            OffDiagExtentInfo info;
            off_diag_subsystem->report_extent(info);

            auto total_block_count = info.m_lr_block_count + info.m_rl_block_count;

            triplet_count_changed |= subsystem_triplet_counts[triplet_i] != total_block_count;
            subsystem_triplet_counts[triplet_i] = total_block_count;
            off_diag_lr_triplet_counts[subsystem_info.local_index] =
                SizeT2{info.m_lr_block_count, info.m_rl_block_count};
        }
    }

    SizeT total_dof     = 0;
    SizeT total_triplet = 0;

    // An in-place prelaunch used the previous DoF layout: when it changed,
    // the lead's writes are void (and b may move), so wait for them and let
    // the lead assemble in full.
    in_place_discarded = false;
    if(in_place_written && dof_count_changed)
    {
        wait_in_place();
        in_place_written                           = false;
        in_place_discarded                         = true;
        diag_fully_written_triplets[in_place_lead] = 0;
    }

    if(dof_count_changed)
    {
        diag_dof_offsets_counts.scan();
        ++dof_layout_generation;
    }
    total_dof = diag_dof_offsets_counts.total_count();
    if(x.capacity() < total_dof)
    {
        auto reserve_count = total_dof * reserve_ratio;
        x.reserve(reserve_count);
        b.reserve(reserve_count);
    }
    auto blocked_dof = total_dof / DoFBlockSize;
    triplet_A.reshape(blocked_dof, blocked_dof);
    x.resize(total_dof);
    b.resize(total_dof);

    if(triplet_count_changed) [[likely]]
    {
        subsystem_triplet_offsets_counts.scan();
        IndexT offset = 0;
        for(SizeT t : triplet_order)
        {
            triplet_offsets[t] = offset;
            offset += subsystem_triplet_counts[t];
        }
    }
    total_triplet = subsystem_triplet_offsets_counts.total_count();

    if(triplet_A.triplet_capacity() < total_triplet)
    {
        auto reserve_count = static_cast<SizeT>(total_triplet * reserve_ratio) + 64;
        if(in_place_written)
        {
            // keep the in-place prefix (the first triplets): copy it once
            // the lead has written it
            wait_in_place();
            SizeT prefix = diag_fully_written_triplets[in_place_lead];
            triplet_A.resize_triplets_discard(std::max(triplet_A.triplet_count(), prefix));
            triplet_A.reserve_triplets(reserve_count);
        }
        else
            triplet_A.reserve_triplets_discard(reserve_count);
        bcoo_A.reserve_triplets_discard(reserve_count);
    }
    triplet_A.resize_triplets_discard(total_triplet);

    // without other blocks, only the late ones tell whether A is empty
    if(total_triplet == 0 && late_pending && total_dof != 0) [[unlikely]]
        total_triplet = _report_late_extents();

    if(total_dof == 0 || total_triplet == 0) [[unlikely]]
    {
        return false;
    }

    return true;
}

SizeT GlobalLinearSystem::Impl::_report_late_extents()
{
    SizeT total = 0;
    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystems.view()))
    {
        if(!diag_late[i])
            continue;
        LateExtentInfo info;
        diag_subsystem->report_late_extent(info);
        diag_late_counts[i] = info.m_block_count;
        total += info.m_block_count;
    }
    late_reported = true;
    return total;
}

void GlobalLinearSystem::Impl::_assemble_late()
{
    if(!late_pending)
        return;
    if(!late_reported)
        _report_late_extents();

    const SizeT early = subsystem_triplet_offsets_counts.total_count();
    SizeT       total = early;
    for(SizeT count : diag_late_counts)
        total += count;
    if(triplet_A.triplet_capacity() < total)
    {
        // keep the other blocks: copy them once they are written
        wait_in_place();
        assembly_streams.join();
        auto reserve_count = static_cast<SizeT>(total * reserve_ratio) + 64;
        triplet_A.reserve_triplets(reserve_count);
        bcoo_A.reserve_triplets_discard(reserve_count);
        assembly_streams.fork();
    }
    triplet_A.resize_triplets_discard(total);

    auto   HA               = triplet_A.view();
    auto   B                = b.view();
    auto   diag_dof_counts  = diag_dof_offsets_counts.counts();
    auto   diag_dof_offsets = diag_dof_offsets_counts.offsets();
    IndexT offset           = static_cast<IndexT>(early);
    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystems.view()))
    {
        if(!diag_late[i])
            continue;
        int  dof_offset         = diag_dof_offsets[i];
        int  dof_count          = diag_dof_counts[i];
        int  blocked_dof_offset = dof_offset / DoFBlockSize;
        int  blocked_dof_count  = dof_count / DoFBlockSize;
        int2 ij_offset          = {blocked_dof_offset, blocked_dof_offset};
        int2 ij_count           = {blocked_dof_count, blocked_dof_count};
        auto count              = static_cast<IndexT>(diag_late_counts[i]);

        DiagInfo info{this};
        info.m_index        = diag_subsystem->m_index;
        info.m_side_streams = &assembly_streams;
        info.m_prelaunched =
            assembly_prelaunched
            && !(in_place_discarded && static_cast<IndexT>(i) == in_place_lead);
        info.m_gradients = B.subview(dof_offset, dof_count);
        info.m_hessians = HA.subview(offset, count).submatrix(ij_offset, ij_count);
        diag_subsystem->assemble_late(info);
        offset += count;
    }
}

void GlobalLinearSystem::Impl::_clear_triplets()
{
    auto clear = [&](IndexT begin, IndexT end)
    {
        if(end <= begin)
            return;
        constexpr int block = 256;
        global_linear_system_clear_triplets_kernel<<<(end - begin + block - 1) / block, block>>>(
            triplet_A.row_indices(), triplet_A.col_indices(), triplet_A.values(), begin, end);
        CUDA_TOOL_CHECK(cudaGetLastError());
    };

    // Clear and invalidate previous values, except the prefixes that
    // prelaunched subsystems write in full (in triplet order).
    auto   offsets = span<const IndexT>{triplet_offsets};
    auto   counts  = subsystem_triplet_offsets_counts.counts();
    IndexT begin   = 0;
    if(assembly_prelaunched)
    {
        for(SizeT t : triplet_order)
        {
            const auto& subsystem_info = subsystem_infos[t];
            if(!subsystem_info.is_diag)
                continue;
            SizeT written = diag_fully_written_triplets[subsystem_info.local_index];
            if(written == 0)
                continue;
            IndexT offset = offsets[subsystem_info.index];
            UIPC_ASSERT(written <= static_cast<SizeT>(counts[subsystem_info.index]),
                        "Fully written prefix {} exceeds the subsystem's {} triplets",
                        written,
                        counts[subsystem_info.index]);
            clear(begin, offset);
            begin = offset + static_cast<IndexT>(written);
        }
    }
    clear(begin, static_cast<IndexT>(triplet_A.triplet_count()));
}

void GlobalLinearSystem::Impl::_assemble_linear_system()
{
    auto HA = triplet_A.view();

    _clear_triplets();

    // An in-place lead cleared (and is adding to) its gradient range.
    auto B = b.view();
    if(in_place_written)
    {
        IndexT off = diag_dof_offsets_counts.offsets()[in_place_lead];
        IndexT cnt = diag_dof_offsets_counts.counts()[in_place_lead];
        if(off > 0)
            B.buffer_view().subview(0, off).fill(0.0);
        if(off + cnt < (IndexT)B.size())
            B.buffer_view().subview(off + cnt, B.size() - off - cnt).fill(0.0);
    }
    else
        B.buffer_view().fill(0.0);

    auto diag_subsystem_view     = diag_subsystems.view();
    auto off_diag_subsystem_view = off_diag_subsystems.view();

    auto diag_dof_counts  = diag_dof_offsets_counts.counts();
    auto diag_dof_offsets = diag_dof_offsets_counts.offsets();

    auto subsystem_triplet_counts  = subsystem_triplet_offsets_counts.counts();
    auto subsystem_triplet_offsets = span<const IndexT>{triplet_offsets};

    for(const auto& subsystem_info : subsystem_infos)
    {
        if(subsystem_info.is_diag)
        {
            auto  dof_i          = subsystem_info.local_index;
            auto  triplet_i      = subsystem_info.index;
            auto& diag_subsystem = diag_subsystem_view[dof_i];

            int  dof_offset         = diag_dof_offsets[dof_i];
            int  dof_count          = diag_dof_counts[dof_i];
            int  blocked_dof_offset = dof_offset / DoFBlockSize;
            int  blocked_dof_count  = dof_count / DoFBlockSize;
            int2 ij_offset          = {blocked_dof_offset, blocked_dof_offset};
            int2 ij_count           = {blocked_dof_count, blocked_dof_count};

            DiagInfo info{this};

            info.m_index        = triplet_i;
            info.m_side_streams = &assembly_streams;
            info.m_prelaunched =
                assembly_prelaunched
                && !(in_place_discarded && static_cast<IndexT>(dof_i) == in_place_lead);
            info.m_gradients = B.subview(dof_offset, dof_count);
            info.m_hessians  = HA.subview(subsystem_triplet_offsets[triplet_i],
                                         subsystem_triplet_counts[triplet_i])
                                  .submatrix(ij_offset, ij_count);

            diag_subsystem->assemble(info);
        }
        else
        {
            auto triplet_i   = subsystem_info.index;
            auto local_index = subsystem_info.local_index;
            auto& off_diag_subsystem = off_diag_subsystem_view[subsystem_info.local_index];
            auto& l_diag_index = off_diag_subsystem->m_l->m_index;
            auto& r_diag_index = off_diag_subsystem->m_r->m_index;


            int l_blocked_dof_offset = diag_dof_offsets[l_diag_index] / DoFBlockSize;
            int l_blocked_dof_count = diag_dof_counts[l_diag_index] / DoFBlockSize;

            int r_blocked_dof_offset = diag_dof_offsets[r_diag_index] / DoFBlockSize;
            int r_blocked_dof_count = diag_dof_counts[r_diag_index] / DoFBlockSize;

            auto lr_triplet_offset = subsystem_triplet_offsets[triplet_i];
            auto lr_triplet_count  = off_diag_lr_triplet_counts[local_index].x;
            auto rl_triplet_offset = lr_triplet_offset + lr_triplet_count;
            auto rl_triplet_count  = off_diag_lr_triplet_counts[local_index].y;

            OffDiagInfo info{this};
            info.m_index = triplet_i;

            info.m_lr_hessian =
                HA.subview(lr_triplet_offset, lr_triplet_count)
                    .submatrix(int2{l_blocked_dof_offset, r_blocked_dof_offset},
                               int2{l_blocked_dof_count, r_blocked_dof_count});

            info.m_rl_hessian =
                HA.subview(rl_triplet_offset, rl_triplet_count)
                    .submatrix(int2{r_blocked_dof_offset, l_blocked_dof_offset},
                               int2{r_blocked_dof_count, l_blocked_dof_count});

            // logger::info("rl_offset: {}, lr_offset: {}", rl_triplet_offset, lr_triplet_offset);

            off_diag_subsystem->assemble(info);
        }
    }

    // the late blocks, behind the others
    _assemble_late();

    // Subsystems write disjoint ranges of A and b; producers they forked onto
    // side streams (and an in-place prelaunch) are complete before the
    // conversion reads A.
    wait_in_place();
    in_place_written   = false;
    in_place_discarded = false;
    assembly_streams.join();
}


void GlobalLinearSystem::Impl::wait_in_place()
{
    if(!in_place_written || in_place_waited)
        return;
    CUDA_TOOL_CHECK(cudaStreamWaitEvent(nullptr, in_place_event, 0));
    in_place_waited = true;
}

void GlobalLinearSystem::Impl::prepare_preconditioners()
{
    if(std::exchange(preconditioners_prepared, true))
        return;
    LocalPreconditioner::PrepareAssemblyInfo info;
    for(auto&& preconditioner : local_preconditioners.view())
        preconditioner->prepare_assembly(info);
}

void GlobalLinearSystem::Impl::_assemble_preconditioner()
{
    if(global_preconditioner)
    {
        GlobalPreconditionerAssemblyInfo info{this};
        global_preconditioner->assemble(info);
    }

    // Local preconditioners only read the assembled system and write their
    // own state, so each one assembles on its own side stream; the solve
    // starts after the join.
    assembly_streams.fork();
    for(auto&& [i, preconditioner] : enumerate(local_preconditioners.view()))
    {
        cudaStream_t stream = assembly_streams.size() ?
                                  assembly_streams[i % assembly_streams.size()] :
                                  nullptr;
        LocalPreconditionerAssemblyInfo info{this, preconditioner->m_subsystem->m_index, stream};
        preconditioner->assemble(info);
    }
    assembly_streams.join();
}

void GlobalLinearSystem::Impl::solve_linear_system()
{
    Timer timer{"Solve Linear System"};
    if(iterative_solver)
    {
        SolvingInfo info{this};
        info.m_b = b.cview();
        info.m_x = x.view();
        iterative_solver->solve(info);
        last_solve_iterations = info.m_iter_count;
        last_solve_pending    = info.m_iter_count_pending;
        if(!last_solve_pending)
            logger::info("Iterative linear solver iteration count: {}", info.m_iter_count);
    }
}

void GlobalLinearSystem::Impl::distribute_solution(bool deferred)
{
    auto diag_subsystem_view = diag_subsystems.view();
    auto diag_dof_counts     = diag_dof_offsets_counts.counts();
    auto diag_dof_offsets    = diag_dof_offsets_counts.offsets();

    // distribute the solution to all diag subsystems
    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystems.view()))
    {
        SolutionInfo info{this};
        info.m_solution = x.view().subview(diag_dof_offsets[i], diag_dof_counts[i]);
        info.m_deferred = deferred;
        diag_subsystem->retrieve_solution(info);
    }
}

void GlobalLinearSystem::Impl::apply_preconditioner(cuda_tool::DenseVectorView<Float> z,
                                                    cuda_tool::CDenseVectorView<Float> r,
                                                    cuda_tool::CVarView<IndexT> converged,
                                                    cudaStream_t stream)
{
    (void)converged;
    auto diag_dof_counts  = diag_dof_offsets_counts.counts();
    auto diag_dof_offsets = diag_dof_offsets_counts.offsets();

    if(global_preconditioner)
    {
        ApplyPreconditionerInfo info{this};
        info.m_z         = z;
        info.m_r         = r;
        info.m_converged = converged;
        info.m_stream    = stream;
        global_preconditioner->apply(info);
    }

    // On a launch stream of its own (the captured WHILE setup chain), each
    // local preconditioner of unique owners but the last applies on a branch
    // of its own, as in fused_pcg_update_apply_dot: they read r and write
    // disjoint ranges of z. The plain path keeps the serial sequence.
    auto       local_view = local_preconditioners.view();
    const bool branch     = !global_preconditioner && stream != nullptr
                        && pcg_segment_streams.size() + 1 == local_view.size();
    if(branch)
        pcg_segment_streams.fork(stream);

    for(auto&& [k, preconditioner] : enumerate(local_view))
    {
        ApplyPreconditionerInfo info{this};
        auto                    index  = preconditioner->m_subsystem->m_index;
        auto                    offset = diag_dof_offsets[index];
        auto                    count  = diag_dof_counts[index];
        info.m_z                       = z.subview(offset, count);
        info.m_r                       = r.subview(offset, count);
        info.m_converged               = converged;
        info.m_stream =
            branch && k + 1 < local_view.size() ? pcg_segment_streams[k] : stream;
        preconditioner->apply(info);
    }

    if(branch)
        pcg_segment_streams.join(stream);

    if(!global_preconditioner)
    {
        // For diag subsystems without local preconditioner, just copy r to z
        for(auto i : no_precond_diag_subsystem_indices)
        {
            auto offset = diag_dof_offsets[i];
            auto count  = diag_dof_counts[i];
            auto z_sub  = z.subview(offset, count);
            auto r_sub  = r.subview(offset, count);
            cuda_tool::BufferLaunch(stream).copy(z_sub.buffer_view(), r_sub.buffer_view());
        }
    }
}

bool GlobalLinearSystem::Impl::fused_pcg_update_apply_dot(
    cuda_tool::DenseVectorView<Float>  x,
    cuda_tool::CDenseVectorView<Float> p,
    cuda_tool::DenseVectorView<Float>  r,
    cuda_tool::CDenseVectorView<Float> Ap,
    cuda_tool::DenseVectorView<Float>  z,
    cuda_tool::CVarView<Float>         rz,
    cuda_tool::CVarView<Float>         pAp,
    cuda_tool::VarView<Float>          rz_new,
    cuda_tool::CVarView<IndexT>        converged,
    cudaStream_t                       stream)
{
    // A global preconditioner may couple arbitrary segments. Multiple local
    // preconditioners on one subsystem must also keep the reference sequence:
    // update x/r once, apply all preconditioners, then take one dot product.
    // Reject fusion before any hook or kernel can partially update the vectors.
    if(global_preconditioner || !local_preconditioner_owners_unique)
        return false;

    UIPC_ASSERT(x.size() == p.size() && x.size() == r.size()
                    && x.size() == Ap.size() && x.size() == z.size(),
                "fused PCG vectors must have matching sizes");

    // Block replay supplies a zeroed ping-pong accumulation slot. Each local
    // subsystem adds its contribution; the direction kernel clears the slot
    // that the next iteration will consume.
    const auto diag_dof_counts  = diag_dof_offsets_counts.counts();
    const auto diag_dof_offsets = diag_dof_offsets_counts.offsets();

    // When every segment belongs to a block-diagonal preconditioner, with at
    // most one 12x12 and one 3x3 owner, one launch serves both segments.
    if(no_precond_diag_subsystem_indices.empty())
    {
        FusedPcgBlockDiagSegment<Matrix12x12> block12{};
        FusedPcgBlockDiagSegment<Matrix3x3>   block3{};
        int                                   owners12   = 0;
        int                                   owners3    = 0;
        bool                                  block_diag = true;
        for(auto& preconditioner : local_preconditioners.view())
        {
            FusedPcgDiagInverseInfo inverse;
            if(!preconditioner->fused_pcg_diag_inverse(inverse))
            {
                block_diag = false;
                break;
            }
            const auto index  = preconditioner->m_subsystem->m_index;
            const auto offset = diag_dof_offsets[index];
            const auto count  = diag_dof_counts[index];
            if(inverse.m_block_size == 12)
            {
                ++owners12;
                block12 = {inverse.m_inverse_12x12,
                           x.subview(offset, count),
                           p.subview(offset, count),
                           r.subview(offset, count),
                           Ap.subview(offset, count),
                           z.subview(offset, count)};
            }
            else if(inverse.m_block_size == 3)
            {
                ++owners3;
                block3 = {inverse.m_inverse_3x3,
                          x.subview(offset, count),
                          p.subview(offset, count),
                          r.subview(offset, count),
                          Ap.subview(offset, count),
                          z.subview(offset, count)};
            }
            else
            {
                block_diag = false;
                break;
            }
        }
        if(block_diag && owners12 <= 1 && owners3 <= 1)
        {
            launch_fused_pcg_block_diag_update_apply_dot(
                block12, block3, rz, pAp, rz_new, converged, stream);
            return true;
        }
    }

    // Each local preconditioner's segment but the last runs on a branch of
    // its own; the segments write disjoint ranges of x, r and z and add to
    // rz_new atomically, so only the order of those additions changes.
    auto       local_view = local_preconditioners.view();
    const bool branch     = pcg_segment_streams.size() + 1 == local_view.size();
    if(branch)
        pcg_segment_streams.fork(stream);

    for(auto&& [k, preconditioner] : enumerate(local_view))
    {
        const auto   index  = preconditioner->m_subsystem->m_index;
        const auto   offset = diag_dof_offsets[index];
        const auto   count  = diag_dof_counts[index];
        cudaStream_t segment_stream =
            branch && k + 1 < local_view.size() ? pcg_segment_streams[k] : stream;

        FusedPcgUpdateApplyDotInfo fused_info{this};
        fused_info.m_x         = x.subview(offset, count);
        fused_info.m_p         = p.subview(offset, count);
        fused_info.m_r         = r.subview(offset, count);
        fused_info.m_Ap        = Ap.subview(offset, count);
        fused_info.m_z         = z.subview(offset, count);
        fused_info.m_rz        = rz;
        fused_info.m_pAp       = pAp;
        fused_info.m_rz_new    = rz_new;
        fused_info.m_converged = converged;
        fused_info.m_stream    = segment_stream;

        if(preconditioner->fused_pcg_update_apply_dot(fused_info))
            continue;

        launch_fused_pcg_update_xr_segment(fused_info.x(),
                                           fused_info.p(),
                                           fused_info.r(),
                                           fused_info.Ap(),
                                           fused_info.rz(),
                                           fused_info.pAp(),
                                           fused_info.converged(),
                                           segment_stream);

        ApplyPreconditionerInfo apply_info{this};
        apply_info.m_z         = fused_info.z();
        apply_info.m_r         = fused_info.r();
        apply_info.m_converged = converged;
        apply_info.m_stream    = segment_stream;
        preconditioner->apply(apply_info);

        launch_fused_pcg_dot_segment(fused_info.r(), fused_info.z(), rz_new, converged, segment_stream);
    }

    for(auto index : no_precond_diag_subsystem_indices)
    {
        const auto offset = diag_dof_offsets[index];
        const auto count  = diag_dof_counts[index];

        FusedPcgUpdateApplyDotInfo fused_info{this};
        fused_info.m_x         = x.subview(offset, count);
        fused_info.m_p         = p.subview(offset, count);
        fused_info.m_r         = r.subview(offset, count);
        fused_info.m_Ap        = Ap.subview(offset, count);
        fused_info.m_z         = z.subview(offset, count);
        fused_info.m_rz        = rz;
        fused_info.m_pAp       = pAp;
        fused_info.m_rz_new    = rz_new;
        fused_info.m_converged = converged;
        fused_info.m_stream    = stream;
        launch_fused_pcg_identity_update_apply_dot(fused_info);
    }

    if(branch)
        pcg_segment_streams.join(stream);

    return true;
}

void GlobalLinearSystem::Impl::spmv(Float                              a,
                                    cuda_tool::CDenseVectorView<Float> x,
                                    Float                              b,
                                    cuda_tool::DenseVectorView<Float>  y)
{
    spmver.rbk_sym_spmv(a, bcoo_A.cview(), x, b, y);

    // Just some debug options
    //  * spmver.sym_spmv(a, bcoo_A.cview(), x, b, y);      // Slightly slower
    //  * spmver.cpu_sym_spmv(a, bcoo_A.cview(), x, b, y);  // Much slower
}

void GlobalLinearSystem::Impl::spmv_dot(cuda_tool::CDenseVectorView<Float> x,
                                        cuda_tool::DenseVectorView<Float>  y,
                                        cuda_tool::VarView<Float> d_dot,
                                        cudaStream_t              stream)
{
    spmver.rbk_sym_spmv_dot(1.0,
                            bcoo_A.cview(),
                            x,
                            0.0,
                            y,
                            d_dot,
                            triplet_count_dev.cviewer(),
                            bcoo_A.triplet_capacity(),
                            stream);
}

void GlobalLinearSystem::Impl::spmv_dot_pipelined(cuda_tool::CDenseVectorView<Float> x,
                                                  cuda_tool::DenseVectorView<Float> y,
                                                  cuda_tool::VarView<Float> d_dot,
                                                  cuda_tool::DenseVectorView<Float> next_y,
                                                  cuda_tool::VarView<Float> next_dot,
                                                  cuda_tool::CVarView<IndexT> converged,
                                                  cudaStream_t stream)
{
    spmver.rbk_sym_spmv_dot_pipelined(1.0,
                                      bcoo_A.cview(),
                                      x,
                                      y,
                                      d_dot,
                                      next_y,
                                      next_dot,
                                      converged,
                                      triplet_count_dev.cviewer(),
                                      bcoo_A.triplet_capacity(),
                                      stream);
}

bool GlobalLinearSystem::Impl::accuracy_statisfied(cuda_tool::DenseVectorView<Float> r)
{
    auto diag_dof_counts  = diag_dof_offsets_counts.counts();
    auto diag_dof_offsets = diag_dof_offsets_counts.offsets();

    for(auto&& [i, diag_subsystems] : enumerate(diag_subsystems.view()))
    {
        AccuracyInfo info{this};
        info.m_r = r.subview(diag_dof_offsets[i], diag_dof_counts[i]);
        diag_subsystems->accuracy_check(info);

        accuracy_statisfied_flags[i] = info.m_statisfied ? 1 : 0;
    }

    return std::ranges::all_of(accuracy_statisfied_flags,
                               [](bool flag) { return flag; });
}

void GlobalLinearSystem::Impl::compute_gradient(ComputeGradientInfo& info)
{
    auto diag_subsystem_view = diag_subsystems.view();

    // report extent first (gradient only mode)
    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystem_view))
    {
        DiagExtentInfo diag_info;
        diag_info.m_gradient_only   = true;
        diag_info.m_component_flags = info.m_flags;
        diag_subsystem->report_extent(diag_info);
    }

    // assemble gradient only
    auto diag_dof_counts  = diag_dof_offsets_counts.counts();
    auto diag_dof_offsets = diag_dof_offsets_counts.offsets();
    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystem_view))
    {
        DiagInfo diag_info{this};
        diag_info.m_index = diag_subsystem->m_index;
        diag_info.m_gradients =
            info.m_gradients.subview(diag_dof_offsets[i], diag_dof_counts[i]);
        diag_info.m_hessians        = TripletMatrixView{};
        diag_info.m_gradient_only   = true;
        diag_info.m_component_flags = info.m_flags;
        diag_subsystem->assemble(diag_info);
    }
}

Float GlobalLinearSystem::Impl::diag_norm()
{
    Float norm = 0;

    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystems.view()))
    {
        DiagNormInfo info(this, diag_subsystem->m_index);
        norm = max(norm, diag_subsystem->diag_norm(info));
    }

    return norm;
}

Float GlobalLinearSystem::Impl::mass_norm()
{
    Float norm = 0;

    for(auto&& [i, diag_subsystem] : enumerate(diag_subsystems.view()))
    {
        DiagNormInfo info(this, diag_subsystem->m_index);
        norm = max(norm, diag_subsystem->mass_norm(info));
    }

    return norm;
}

void GlobalLinearSystem::DiagExtentInfo::extent(SizeT hessian_block_count, SizeT dof_count) noexcept
{
    m_block_count = hessian_block_count;
    UIPC_ASSERT(dof_count % DoFBlockSize == 0,
                "dof_count must be multiple of {}, yours {}.",
                DoFBlockSize,
                dof_count);
    m_dof_count = dof_count;
}

void GlobalLinearSystem::OffDiagExtentInfo::extent(SizeT lr_hessian_block_count,
                                                   SizeT rl_hassian_block_count) noexcept
{
    m_lr_block_count = lr_hessian_block_count;
    m_rl_block_count = rl_hassian_block_count;
}
bool GlobalLinearSystem::PrelaunchInfo::in_place_available() const noexcept
{
    return m_in_place_lead && m_impl && m_impl->in_place_ready;
}

auto GlobalLinearSystem::PrelaunchInfo::in_place_hessians(SizeT count) -> TripletMatrixView
{
    UIPC_ASSERT(in_place_available(), "in-place prelaunch is not available");
    auto& I = *m_impl;
    // Nothing reads the previous assembly's triplets any more (the
    // reallocation synchronizes), and the global extent update keeps the
    // prefix when it grows the matrix after this.
    if(I.triplet_A.triplet_capacity() < count)
        I.triplet_A.reserve_triplets_discard(static_cast<SizeT>(count * I.reserve_ratio) + 64);
    if(I.triplet_A.triplet_count() < count)
        I.triplet_A.resize_triplets_discard(count);
    I.in_place_written = true;
    I.in_place_waited  = false;

    int offset = I.diag_dof_offsets_counts.offsets()[I.in_place_lead] / DoFBlockSize;
    int blocks = I.diag_dof_offsets_counts.counts()[I.in_place_lead] / DoFBlockSize;
    return I.triplet_A.view().subview(0, count).submatrix(int2{offset, offset},
                                                          int2{blocks, blocks});
}

auto GlobalLinearSystem::PrelaunchInfo::in_place_gradients() -> DenseVectorView
{
    UIPC_ASSERT(in_place_available(), "in-place prelaunch is not available");
    auto& I = *m_impl;
    return I.b.view().subview(I.diag_dof_offsets_counts.offsets()[I.in_place_lead],
                              I.diag_dof_offsets_counts.counts()[I.in_place_lead]);
}

int GlobalLinearSystem::PrelaunchInfo::in_place_block_offset() const
{
    return m_impl->diag_dof_offsets_counts.offsets()[m_impl->in_place_lead] / DoFBlockSize;
}

void GlobalLinearSystem::PrelaunchInfo::in_place_done(cudaStream_t stream)
{
    UIPC_ASSERT(m_impl && m_impl->in_place_written, "no in-place prelaunch to finish");
    CUDA_TOOL_CHECK(cudaEventRecord(m_impl->in_place_event, stream));
}

auto GlobalLinearSystem::AssemblyInfo::A() const -> CBCOOMatrixView
{
    return m_impl->bcoo_A.cview();
}

SizeT GlobalLinearSystem::LocalPreconditionerAssemblyInfo::dof_offset() const
{
    auto diag_dof_offsets = m_impl->diag_dof_offsets_counts.offsets();
    return diag_dof_offsets[m_index];
}

SizeT GlobalLinearSystem::LocalPreconditionerAssemblyInfo::dof_count() const
{
    auto diag_dof_counts = m_impl->diag_dof_offsets_counts.counts();
    return diag_dof_counts[m_index];
}

SizeT GlobalLinearSystem::last_solve_iterations()
{
    if(m_impl.last_solve_pending)
    {
        m_impl.last_solve_pending = false;
        m_impl.last_solve_iterations = m_impl.iterative_solver->pending_iter_count();
        logger::info("Iterative linear solver iteration count: {}", m_impl.last_solve_iterations);
    }
    return m_impl.last_solve_iterations;
}
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
void GlobalLinearSystem::add_subsystem(DiagLinearSubsystem* subsystem)
{
    check_state(SimEngineState::BuildSystems, "add_subsystem()");
    UIPC_ASSERT(subsystem != nullptr, "The subsystem should not be nullptr.");
    m_impl.diag_subsystems.register_sim_system(*subsystem);
}

void GlobalLinearSystem::add_subsystem(OffDiagLinearSubsystem* subsystem)
{
    check_state(SimEngineState::BuildSystems, "add_subsystem()");
    m_impl.off_diag_subsystems.register_sim_system(*subsystem);
}

void GlobalLinearSystem::add_solver(IterativeSolver* solver)
{
    check_state(SimEngineState::BuildSystems, "add_solver()");
    UIPC_ASSERT(solver != nullptr, "The solver should not be nullptr.");
    m_impl.iterative_solver.register_sim_system(*solver);
}

void GlobalLinearSystem::add_preconditioner(LocalPreconditioner* preconditioner)
{
    check_state(SimEngineState::BuildSystems, "add_preconditioner()");
    UIPC_ASSERT(preconditioner != nullptr, "The preconditioner should not be nullptr.");
    m_impl.local_preconditioners.register_sim_system(*preconditioner);
}

void GlobalLinearSystem::add_preconditioner(GlobalPreconditioner* preconditioner)
{
    check_state(SimEngineState::BuildSystems, "add_preconditioner()");
    UIPC_ASSERT(preconditioner != nullptr, "The preconditioner should not be nullptr.");
    m_impl.global_preconditioner.register_sim_system(*preconditioner);
}

void GlobalLinearSystem::init()
{
    m_impl.init();
}

void GlobalLinearSystem::ComputeGradientInfo::flags(ComponentFlags flags) noexcept
{
    m_flags = flags;
}

void GlobalLinearSystem::ComputeGradientInfo::buffer_view(cuda_tool::DenseVectorView<Float> grad) noexcept
{
    m_gradients = grad;
}
}  // namespace uipc::backend::cuda
