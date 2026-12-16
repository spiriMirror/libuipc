/*
 * NVIDIA contributions: direct-store output and specialized vector passes for
 * the supported MAS layout; the fused WHILE-loop step with the diagonal
 * fallback, the diagonal-fallback assembly and the setup-chain applies on the
 * provided streams, and the cluster-Hessian clear prepared beside the BCOO
 * conversion.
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

#include <type_define.h>
#include <Eigen/Dense>
#include <linear_system/local_preconditioner.h>
#include <finite_element/finite_element_method.h>
#include <linear_system/global_linear_system.h>
#include <finite_element/fem_linear_subsystem.h>
#include <global_geometry/global_vertex_manager.h>
#include <finite_element/mas_preconditioner_engine.h>
#include <uipc/builtin/attribute_name.h>
#include <uipc/geometry/simplicial_complex.h>
#include <uipc/geometry/utils/mesh_partition.h>
#include <uipc/common/log.h>
#include <backends/common/backend_path_tool.h>
#include <sim_engine.h>
#include <set>
#include <memory>

namespace uipc::backend::cuda
{
namespace
{
    namespace eigen = cuda_tool::eigen;

    __global__ void assemble_diag_inv_for_unpartitioned_kernel(
        cuda_tool::CBCOOMatrixView<Float, 3> triplet,
        cuda_tool::BufferView<Matrix3x3>     diag,
        cuda_tool::CBufferView<int>          unpart,
        int                                  fem_offset,
        int                                  fem_count,
        int                                  n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        auto&& [g_i, g_j, H3x3] = triplet(I);

        int i = g_i - fem_offset;
        int j = g_j - fem_offset;

        if(i < 0 || i >= fem_count || j < 0 || j >= fem_count)
            return;

        if(i == j && unpart(i) == 1)
            diag(i) = eigen::inverse(H3x3);
    }

}  // namespace

// Must match REGISTER_CONSTITUTION_UIDS EmptyUID in src/constitution/empty.cpp
constexpr ::uipc::U64 kEmptyConstitutionUID = 0ull;
// All device work goes to `stream`, which may be a side stream: it only reads
// the assembled matrix and writes diag_inv, which the solve reads after the
// preconditioner join.
void assemble_diag_inv_for_unpartitioned(cuda_tool::DeviceBuffer<Matrix3x3>& diag_inv,
                                         const cuda_tool::DeviceBuffer<int>& unpart_flags,
                                         cuda_tool::CBCOOMatrixView<Float, 3> A,
                                         int          fem_block_offset,
                                         int          fem_block_count,
                                         SizeT        num_verts,
                                         cudaStream_t stream)
{
    diag_inv.resize(num_verts, stream);
    diag_inv.fill(Matrix3x3::Identity(), stream);

    int n = A.triplet_count();
    if(n > 0)
    {
        auto k = assemble_diag_inv_for_unpartitioned_kernel;
        k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, stream>>>(
            A, diag_inv.view(), unpart_flags.cview(), fem_block_offset, fem_block_count, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

/**
 * @brief FEM MAS (MultiLevel Additive Schwarz) Preconditioner
 *
 * A multi-level domain-decomposition preconditioner that replaces the
 * simpler diagonal (Jacobi) preconditioner for much better convergence
 * on stiff problems. Based on the StiffGIPC paper.
 *
 * Activation:
 *   Set scene config `linear_system/fem_preconditioner = "mas"`. MAS is
 *   all-or-nothing: every non-Empty FEM SimplicialComplex is partitioned
 *   internally (fixed cluster size = BANKSIZE 16) in do_init; a
 *   pre-existing `mesh_part` vertex attribute (custom C++ partitioning)
 *   is respected as-is. Partial manual tagging alone does NOT activate
 *   MAS (measured net-negative — see agent_docs/09 coverage rule).
 */
class FEMMASPreconditioner : public LocalPreconditioner
{
  public:
    using LocalPreconditioner::LocalPreconditioner;

    static constexpr int BANKSIZE = MASPreconditionerEngine::BANKSIZE;

  private:
    FiniteElementMethod* finite_element_method = nullptr;
    GlobalLinearSystem*  global_linear_system  = nullptr;
    FEMLinearSubsystem*  fem_linear_subsystem  = nullptr;

    MASPreconditionerEngine engine;
    bool                    m_has_partition     = false;
    bool                    m_has_unpartitioned = false;

    // Diagonal fallback for unpartitioned vertices
    cuda_tool::DeviceBuffer<Matrix3x3> diag_inv;
    cuda_tool::DeviceBuffer<int> unpartitioned_flags;  // 1 = unpartitioned, 0 = partitioned

    virtual void do_build(BuildInfo& info) override
    {
        finite_element_method       = &require<FiniteElementMethod>();
        global_linear_system        = &require<GlobalLinearSystem>();
        fem_linear_subsystem        = &require<FEMLinearSubsystem>();
        auto& global_vertex_manager = require<GlobalVertexManager>();

        auto precond = world().scene().config().find<std::string>("linear_system/fem_preconditioner");
        if(!precond || precond->view()[0] != "mas")
        {
            throw SimSystemException("FEMMASPreconditioner: linear_system/fem_preconditioner != \"mas\", disabled.");
        }

        info.connect(fem_linear_subsystem);
    }

    virtual void do_init(InitInfo& info) override
    {
        auto& fem = finite_element_method->m_impl;

        SizeT vert_num = fem.xs.size();
        if(vert_num == 0)
            return;

        // ---- 1. Build vertex adjacency from element connectivity ----

        std::vector<std::set<unsigned int>> vert_neighbors(vert_num);

        auto add_edge = [&](IndexT a, IndexT b)
        {
            if(a != b && a >= 0 && b >= 0 && a < static_cast<IndexT>(vert_num)
               && b < static_cast<IndexT>(vert_num))
            {
                vert_neighbors[a].insert(static_cast<unsigned int>(b));
                vert_neighbors[b].insert(static_cast<unsigned int>(a));
            }
        };

        for(auto& tet : fem.h_tets)
            for(int i = 0; i < 4; i++)
                for(int j = i + 1; j < 4; j++)
                    add_edge(tet[i], tet[j]);

        for(auto& tri : fem.h_codim_2ds)
            for(int i = 0; i < 3; i++)
                for(int j = i + 1; j < 3; j++)
                    add_edge(tri[i], tri[j]);

        for(auto& edge : fem.h_codim_1ds)
            add_edge(edge[0], edge[1]);

        // ---- 2. Build CSR neighbor arrays ----

        std::vector<unsigned int> h_neighbor_list;
        std::vector<unsigned int> h_neighbor_start(vert_num, 0);
        std::vector<unsigned int> h_neighbor_num(vert_num, 0);

        for(SizeT i = 0; i < vert_num; i++)
        {
            h_neighbor_start[i] = static_cast<unsigned int>(h_neighbor_list.size());
            h_neighbor_num[i] = static_cast<unsigned int>(vert_neighbors[i].size());
            for(auto n : vert_neighbors[i])
                h_neighbor_list.push_back(n);
        }

        // ---- 3. Partition every FEM geometry and build partition mappings ----
        //
        // MAS is all-or-nothing: every non-Empty FEM SimplicialComplex is
        // covered. A pre-existing mesh_part attribute (custom C++
        // partitioning) is respected as-is; everything else is partitioned
        // internally on a private clone with the fixed cluster size
        // (BANKSIZE), so the user's scene geometry is never mutated.

        std::vector<IndexT> part_ids(vert_num, -1);
        bool                has_parts = false;

        // Partition IDs are mesh-local (each mesh starts at 0).
        // We add a running offset so that IDs are globally unique
        // across all geometries in the FEM system.
        IndexT partition_offset = 0;

        auto geo_slots = world().scene().geometries();
        for(auto& geo_info : fem.geo_infos)
        {
            auto& geo_slot = geo_slots[geo_info.geo_slot_index];
            auto& geo      = geo_slot->geometry();
            auto* sc       = geo.as<geometry::SimplicialComplex>();
            if(!sc || sc->dim() < 1 || geo_info.vertex_count == 0)
                continue;

            // Empty constitution (no material): skip, stays on the
            // diagonal fallback
            auto cuid = geo.meta().find<U64>(builtin::constitution_uid);
            if(!cuid || cuid->view()[0] == kEmptyConstitutionUID)
                continue;

            std::vector<IndexT> local_parts;
            if(auto mesh_part = sc->vertices().find<IndexT>("mesh_part"))
            {
                auto pv = mesh_part->view();
                local_parts.assign(pv.begin(), pv.end());
            }
            else
            {
                auto tmp_geo = std::static_pointer_cast<geometry::Geometry>(geo.clone());
                auto* tmp_sc = tmp_geo->as<geometry::SimplicialComplex>();
                geometry::mesh_partition(*tmp_sc, BANKSIZE);
                auto pv = tmp_sc->vertices().find<IndexT>("mesh_part")->view();
                local_parts.assign(pv.begin(), pv.end());
            }

            bool   geo_has_parts = false;
            IndexT local_max     = -1;
            for(SizeT v = 0; v < geo_info.vertex_count; v++)
            {
                IndexT local_pid = local_parts[v];
                if(local_pid >= 0)
                {
                    part_ids[geo_info.vertex_offset + v] = local_pid + partition_offset;
                    local_max     = std::max(local_max, local_pid);
                    geo_has_parts = true;
                }
                else
                {
                    part_ids[geo_info.vertex_offset + v] = -1;
                }
            }
            if(geo_has_parts)
            {
                has_parts = true;
                partition_offset += local_max + 1;  // next mesh starts after this mesh's max
            }
        }

        if(!has_parts)
        {
            m_has_partition = false;
            return;
        }

        // Tag Empty (non-cloth) FEM vertices; they must not carry mesh_part when using MAS.
        std::vector<uint8_t> h_non_cloth_fem(vert_num, 0);
        for(auto& geo_info : fem.geo_infos)
        {
            auto& geo_slot = geo_slots[geo_info.geo_slot_index];
            auto& geo      = geo_slot->geometry();
            auto  cuid     = geo.meta().find<U64>(builtin::constitution_uid);
            if(!cuid || cuid->view()[0] != kEmptyConstitutionUID)
                continue;
            for(SizeT v = 0; v < geo_info.vertex_count; ++v)
                h_non_cloth_fem[geo_info.vertex_offset + v] = 1;
        }
        for(SizeT v = 0; v < vert_num; ++v)
        {
            UIPC_ASSERT(!(h_non_cloth_fem[v] != 0 && part_ids[v] >= 0),
                        "MAS: Empty FEM vertex {} has mesh_part / partition id {}. "
                        "Strip mesh_part on Empty geometries.",
                        v,
                        part_ids[v]);
        }

        // Check if any vertices are unpartitioned (part_ids[v] == -1)
        {
            std::vector<int> h_unpart_flags(vert_num, 0);
            bool             any_unpartitioned = false;
            for(SizeT i = 0; i < vert_num; i++)
            {
                if(part_ids[i] < 0)
                {
                    h_unpart_flags[i] = 1;
                    any_unpartitioned = true;
                }
            }
            m_has_unpartitioned = any_unpartitioned;
            unpartitioned_flags.resize(vert_num);
            unpartitioned_flags.view().copy_from(h_unpart_flags.data());
        }

        // ---- 4. Build partition-ordered index mappings ----

        IndexT max_part_id = 0;
        for(auto pid : part_ids)
            if(pid > max_part_id)
                max_part_id = pid;

        std::vector<std::vector<int>> part_blocks(max_part_id + 1);
        for(SizeT i = 0; i < vert_num; i++)
            if(part_ids[i] >= 0)
                part_blocks[part_ids[i]].push_back(static_cast<int>(i));

        // Validate: no partition block should exceed BANKSIZE.
        // If this fires, partition IDs from different meshes are colliding.
        for(SizeT b = 0; b < part_blocks.size(); b++)
        {
            UIPC_ASSERT(static_cast<int>(part_blocks[b].size()) <= BANKSIZE,
                        "MAS: partition {} has {} vertices (max {}). "
                        "Partition IDs from different meshes may be colliding — "
                        "need global offset.",
                        b,
                        part_blocks[b].size(),
                        BANKSIZE);
        }

        // Each partition block is padded to BANKSIZE alignment
        int part_map_size = 0;
        for(auto& block : part_blocks)
        {
            int padded = (static_cast<int>(block.size()) + BANKSIZE - 1) / BANKSIZE * BANKSIZE;
            part_map_size += padded;
        }

        std::vector<int> h_part_to_real(part_map_size, -1);
        std::vector<int> h_real_to_part(vert_num, -1);

        int offset = 0;
        for(auto& block : part_blocks)
        {
            for(SizeT i = 0; i < block.size(); i++)
            {
                int real_idx                    = block[i];
                h_part_to_real[offset + (int)i] = real_idx;
                h_real_to_part[real_idx]        = offset + static_cast<int>(i);
            }
            int padded = (static_cast<int>(block.size()) + BANKSIZE - 1) / BANKSIZE * BANKSIZE;
            offset += padded;
        }

        // Validate mappings to avoid out-of-range indices in MAS kernels.
        for(SizeT i = 0; i < vert_num; ++i)
        {
            auto pid = part_ids[i];
            if(pid < 0)
            {
                UIPC_ASSERT(h_real_to_part[i] == -1,
                            "MAS: unpartitioned vertex {} must map to -1, got {}.",
                            i,
                            h_real_to_part[i]);
            }
            else
            {
                UIPC_ASSERT(h_real_to_part[i] >= 0 && h_real_to_part[i] < part_map_size,
                            "MAS: real_to_part[{}]={} out of range [0, {}).",
                            i,
                            h_real_to_part[i],
                            part_map_size);
            }
        }

        for(int i = 0; i < part_map_size; ++i)
        {
            int rid = h_part_to_real[i];
            if(rid >= 0)
            {
                UIPC_ASSERT(rid < static_cast<int>(vert_num),
                            "MAS: part_to_real[{}]={} out of range [0, {}).",
                            i,
                            rid,
                            vert_num);
            }
        }

        // ---- 5. Initialize the engine ----

        engine.init_neighbor(static_cast<int>(vert_num),
                             static_cast<int>(h_neighbor_list.size()),
                             part_map_size,
                             h_neighbor_list,
                             h_neighbor_start,
                             h_neighbor_num,
                             h_part_to_real,
                             h_real_to_part);

        engine.init_matrix();

        m_has_partition = true;
    }

    virtual void do_prepare_assembly(PrepareAssemblyInfo& info) override
    {
        if(!m_has_partition || !engine.is_initialized())
            return;

        // the cluster Hessians are cleared on a side stream during the
        // conversion; set_preconditioner() below waits for it
        engine.prepare_preconditioner();
    }

    virtual void do_assemble(GlobalLinearSystem::LocalPreconditionerAssemblyInfo& info) override
    {
        if(!m_has_partition || !engine.is_initialized())
            return;

        auto A          = info.A();
        int  dof_offset = static_cast<int>(info.dof_offset());

        // MAS assembly for partitioned vertices
        engine.set_preconditioner(A.values(), A.row_indices(), A.col_indices(), dof_offset / 3);

        auto dump_mas = world().scene().config().find<IndexT>("extras/debug/dump_mas_matrices");
        if(dump_mas && dump_mas->view()[0] != 0)
        {
            auto& cuda_engine =
                static_cast<SimEngine&>(uipc::backend::SimSystem::engine());
            backend::BackendPathTool path_tool{std::string{workspace()}};
            auto out_dir = path_tool.workspace(UIPC_RELATIVE_SOURCE_FILE, "debug");
            this->engine.dump_cluster_matrices_debug(out_dir.string(),
                                                     cuda_engine.frame(),
                                                     cuda_engine.newton_iter());
        }

        // Diagonal fallback assembly for unpartitioned vertices: independent
        // of the MAS chain above (legacy stream), so it runs beside it on the
        // preconditioner's own stream
        if(m_has_unpartitioned)
        {
            SizeT num_verts        = finite_element_method->xs().size();
            int   fem_block_offset = dof_offset / 3;
            int   fem_block_count  = static_cast<int>(info.dof_count()) / 3;

            assemble_diag_inv_for_unpartitioned(diag_inv,
                                                unpartitioned_flags,
                                                A,
                                                fem_block_offset,
                                                fem_block_count,
                                                num_verts,
                                                info.stream());
        }
    }

    virtual void do_apply(GlobalLinearSystem::ApplyPreconditionerInfo& info) override
    {
        if(!m_has_partition || !engine.is_initialized())
        {
            // switch enabled but nothing partitionable (e.g. all FEM
            // geometries are Empty constitution): identity fallback so
            // this subsystem's z is never left stale
            cuda_tool::BufferLaunch(info.stream())
                .copy(info.z().buffer_view(), info.r().buffer_view());
            return;
        }

        // MAS for partitioned vertices; the prolongation pass applies the
        // diagonal fallback of the unpartitioned ones
        engine.apply(info.r(),
                     info.z(),
                     info.converged(),
                     info.stream(),
                     m_has_unpartitioned ? diag_inv.cview() :
                                           cuda_tool::CBufferView<Matrix3x3>{});
    }

    virtual bool do_fused_pcg_update_apply_dot(GlobalLinearSystem::FusedPcgUpdateApplyDotInfo& info) override
    {
        // The fused engine owns one update and one dot contribution for every
        // FEM degree of freedom, including the unpartitioned vertices served
        // by the diagonal fallback (their x/r update, z = D^{-1} r and dot
        // happen in the engine's final pass).
        if(!m_has_partition || !engine.is_initialized())
            return false;

        engine.fused_pcg_update_apply_dot(info.x(),
                                          info.p(),
                                          info.r(),
                                          info.Ap(),
                                          info.z(),
                                          info.rz(),
                                          info.pAp(),
                                          info.rz_new(),
                                          info.converged(),
                                          info.stream(),
                                          m_has_unpartitioned ?
                                              diag_inv.cview() :
                                              cuda_tool::CBufferView<Matrix3x3>{});
        return true;
    }
};

REGISTER_SIM_SYSTEM(FEMMASPreconditioner);
}  // namespace uipc::backend::cuda
