/*
 * NVIDIA contributions: TOI filtering on a launch stream and two-phase
 * active-set filtering.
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

#include <collision_detection/vertex_half_plane_trajectory_filter.h>
#include <implicit_geometry/half_plane_vertex_reporter.h>
namespace uipc::backend::cuda
{
namespace
{
    __global__ void VertexHalfPlaneTrajectoryFilter_label_active_vertices_kernel(
        cuda_tool::CBufferView<Vector2i> PHs, cuda_tool::BufferView<IndexT> is_active, int n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        auto PH = PHs(i);
        auto P  = PH[0];
        if(is_active(P) == 0)
            cuda_tool::atomic_exch(&is_active(P), 1);
    }
}  // namespace

void VertexHalfPlaneTrajectoryFilter::do_build()
{
    m_impl.global_vertex_manager = &require<GlobalVertexManager>();
    m_impl.global_simplicial_surface_manager =
        &require<GlobalSimplicialSurfaceManager>();
    m_impl.global_contact_manager     = &require<GlobalContactManager>();
    m_impl.half_plane                 = &require<HalfPlane>();
    m_impl.half_plane_vertex_reporter = &require<HalfPlaneVertexReporter>();
    auto global_trajectory_filter     = &require<GlobalTrajectoryFilter>();

    BuildInfo info;
    do_build(info);

    global_trajectory_filter->add_filter(this);
}

void VertexHalfPlaneTrajectoryFilter::do_detect(GlobalTrajectoryFilter::DetectInfo& info)
{
    DetectInfo this_info{&m_impl};
    this_info.m_alpha = info.alpha();

    do_detect(this_info);  // call the derived class implementation
}

void VertexHalfPlaneTrajectoryFilter::Impl::label_active_vertices(
    GlobalTrajectoryFilter::LabelActiveVerticesInfo& info)
{
    int n = static_cast<int>(PHs.size());
    if(n > 0)
    {
        auto k = VertexHalfPlaneTrajectoryFilter_label_active_vertices_kernel;
        k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, nullptr>>>(
            PHs, info.vert_is_active(), n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

void VertexHalfPlaneTrajectoryFilter::do_filter_active(GlobalTrajectoryFilter::FilterActiveInfo& info)
{
    FilterActiveInfo this_info{&m_impl};
    do_filter_active(this_info);

    logger::info("VertexHalfPlaneTrajectoryFilter PHs: {}.", m_impl.PHs.size());
}

bool VertexHalfPlaneTrajectoryFilter::do_launch_filter_active(FilterActiveInfo& info)
{
    return false;
}

void VertexHalfPlaneTrajectoryFilter::do_finish_filter_active(FilterActiveInfo& info)
{
    UIPC_ASSERT(false, "{} launched no two-phase filter_active", name());
}

bool VertexHalfPlaneTrajectoryFilter::do_launch_filter_active(GlobalTrajectoryFilter::FilterActiveInfo& info)
{
    FilterActiveInfo this_info{&m_impl};
    this_info.m_stream = info.stream();
    return do_launch_filter_active(this_info);
}

void VertexHalfPlaneTrajectoryFilter::do_finish_filter_active(GlobalTrajectoryFilter::FilterActiveInfo& info)
{
    FilterActiveInfo this_info{&m_impl};
    do_finish_filter_active(this_info);

    logger::info("VertexHalfPlaneTrajectoryFilter PHs: {}.", m_impl.PHs.size());
}

void VertexHalfPlaneTrajectoryFilter::do_filter_toi(GlobalTrajectoryFilter::FilterTOIInfo& info)
{
    FilterTOIInfo this_info{&m_impl};
    this_info.m_alpha     = info.alpha();
    this_info.m_toi       = info.toi();
    this_info.m_positions = info.positions();
    this_info.m_stream    = info.stream();
    do_filter_toi(this_info);
}


void VertexHalfPlaneTrajectoryFilter::Impl::record_friction_candidates(
    GlobalTrajectoryFilter::RecordFrictionCandidatesInfo& info)
{
    loose_resize(friction_PHs, PHs.size());
    friction_PHs.view().copy_from(PHs);
}

void VertexHalfPlaneTrajectoryFilter::do_record_friction_candidates(
    GlobalTrajectoryFilter::RecordFrictionCandidatesInfo& info)
{
    m_impl.record_friction_candidates(info);
}

void VertexHalfPlaneTrajectoryFilter::do_label_active_vertices(GlobalTrajectoryFilter::LabelActiveVerticesInfo& info)
{
    m_impl.label_active_vertices(info);
}

cuda_tool::CBufferView<Vector2i> VertexHalfPlaneTrajectoryFilter::PHs() noexcept
{
    return m_impl.PHs;
}

cuda_tool::CBufferView<Vector2i> VertexHalfPlaneTrajectoryFilter::friction_PHs() noexcept
{
    return m_impl.friction_PHs;
}

Float VertexHalfPlaneTrajectoryFilter::BaseInfo::d_hat() const noexcept
{
    return m_impl->global_contact_manager->d_hat();
}

cuda_tool::CBufferView<Float> VertexHalfPlaneTrajectoryFilter::BaseInfo::d_hats() const noexcept
{
    return m_impl->global_vertex_manager->d_hats();
}


Float VertexHalfPlaneTrajectoryFilter::DetectInfo::alpha() const noexcept
{
    return m_alpha;
}

IndexT VertexHalfPlaneTrajectoryFilter::BaseInfo::half_plane_vertex_offset() const noexcept
{
    return m_impl->half_plane_vertex_reporter->vertex_offset();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneTrajectoryFilter::BaseInfo::plane_normals() const noexcept
{
    return m_impl->half_plane->normals();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneTrajectoryFilter::BaseInfo::plane_positions() const noexcept
{
    return m_impl->half_plane->positions();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneTrajectoryFilter::BaseInfo::positions() const noexcept
{
    return m_impl->global_vertex_manager->positions();
}

cuda_tool::CBufferView<IndexT> VertexHalfPlaneTrajectoryFilter::BaseInfo::contact_element_ids() const noexcept
{
    return m_impl->global_vertex_manager->contact_element_ids();
}

cuda_tool::CBufferView<IndexT> VertexHalfPlaneTrajectoryFilter::BaseInfo::subscene_element_ids() const noexcept
{
    return m_impl->global_vertex_manager->subscene_element_ids();
}

cuda_tool::CBuffer2DView<IndexT> VertexHalfPlaneTrajectoryFilter::BaseInfo::contact_mask_tabular() const noexcept
{
    return m_impl->global_contact_manager->contact_mask_tabular();
}

cuda_tool::CBuffer2DView<IndexT> VertexHalfPlaneTrajectoryFilter::BaseInfo::subscene_mask_tabular() const noexcept
{
    return m_impl->global_contact_manager->subscene_mask_tabular();
}

cuda_tool::CBufferView<Float> VertexHalfPlaneTrajectoryFilter::BaseInfo::thicknesses() const noexcept
{
    return m_impl->global_vertex_manager->thicknesses();
}

cuda_tool::CBufferView<IndexT> VertexHalfPlaneTrajectoryFilter::BaseInfo::surf_vertices() const noexcept
{
    return m_impl->global_simplicial_surface_manager->surf_vertices();
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneTrajectoryFilter::DetectInfo::displacements() const noexcept
{
    return m_impl->global_vertex_manager->displacements();
}

void VertexHalfPlaneTrajectoryFilter::FilterActiveInfo::PHs(cuda_tool::CBufferView<Vector2i> PHs) noexcept
{
    m_impl->PHs = PHs;
}

cuda_tool::VarView<Float> VertexHalfPlaneTrajectoryFilter::FilterTOIInfo::toi() noexcept
{
    return m_toi;
}

cuda_tool::CBufferView<Vector3> VertexHalfPlaneTrajectoryFilter::FilterTOIInfo::positions() const noexcept
{
    return m_positions;
}

cudaStream_t VertexHalfPlaneTrajectoryFilter::FilterTOIInfo::stream() const noexcept
{
    return m_stream;
}

void VertexHalfPlaneTrajectoryFilter::do_clear_friction_candidates()
{
    m_impl.friction_PHs.resize(0);
}

bool VertexHalfPlaneTrajectoryFilter::Impl::dump(DumpInfo& info)
{
    auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
    auto frame = info.frame();

    return dump_PHs.dump(fmt::format("{}PHs.{}", path, frame), PHs);
}

bool VertexHalfPlaneTrajectoryFilter::Impl::try_recover(RecoverInfo& info)
{
    auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
    auto frame = info.frame();

    return dump_PHs.load<Vector2i>(fmt::format("{}PHs.{}", path, frame));
}

void VertexHalfPlaneTrajectoryFilter::Impl::apply_recover(RecoverInfo& info)
{
    dump_PHs.apply_to(recovered_PHs);
    // temporary switch to the recovered PHs, which will be used
    // in the record_friction_candidates() function to recover the friction candidates.
    PHs = recovered_PHs.view();
}

void VertexHalfPlaneTrajectoryFilter::Impl::clear_recover(RecoverInfo& info)
{
    dump_PHs.clean_up();
}

bool VertexHalfPlaneTrajectoryFilter::do_dump(DumpInfo& info)
{
    return m_impl.dump(info);
}

bool VertexHalfPlaneTrajectoryFilter::do_try_recover(RecoverInfo& info)
{
    return m_impl.try_recover(info);
}

void VertexHalfPlaneTrajectoryFilter::do_apply_recover(RecoverInfo& info)
{
    m_impl.apply_recover(info);
}

void VertexHalfPlaneTrajectoryFilter::do_clear_recover(RecoverInfo& info)
{
    m_impl.clear_recover(info);
}
}  // namespace uipc::backend::cuda
