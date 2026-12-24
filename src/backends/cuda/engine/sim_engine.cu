/*
 * NVIDIA contributions: frame statistics of active-set and
 * trajectory-candidate reuse.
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

#include <sim_engine.h>
#include <uipc/common/utf8_path.h>
#include <time_integrator/time_integrator_manager.h>
#include <uipc/common/log.h>
#include <cuda_tool/cuda_tool.h>
#include <cuda_tool/cub.h>
#include <kernel_cout.h>
#include <backends/common/module.h>
#include <global_geometry/global_vertex_manager.h>
#include <global_geometry/global_simplicial_surface_manager.h>
#include <animator/global_animator.h>
#include <contact_system/global_contact_manager.h>
#include <external_force/global_external_force_manager.h>
#include <uipc/common/timer.h>
#include <backends/common/backend_path_tool.h>
#include <uipc/backend/engine_create_info.h>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void say_hello_from_cuda_kernel(cuda_tool::LoggerViewer cout)
    {
        cout << "CUDA Backend Kernel Console Init Success!\n";
    }
}  // namespace

void say_hello_from_cuda()
{
    // muda Launch() defaults to a 1x1 launch on the default stream
    say_hello_from_cuda_kernel<<<1, 1, 0, nullptr>>>(KernelCout::viewer());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaStreamSynchronize(nullptr));
}

SimEngine::SimEngine(EngineCreateInfo* info)
    : backend::SimEngine(info)
{
    try
    {
        using namespace cuda_tool;

        logger::info("Initializing Cuda Backend...");

        auto device_id = info->config["gpu"]["device"].get<IndexT>();

        // get gpu device count
        int device_count = 0;
        CUDA_TOOL_CHECK(cudaGetDeviceCount(&device_count));
        if(device_count <= 0)
        {
            throw SimEngineException("No CUDA-capable device found.");
        }
        if(device_id < 0 || device_id >= device_count)
        {
            UIPC_WARN_WITH_LOCATION("Invalid device id {} (available range: [0, {})). Using device 0 instead.",
                                    device_id,
                                    device_count);

            device_id = 0;
        }

        CUDA_TOOL_CHECK(cudaSetDevice(device_id));
        m_device_id = static_cast<int>(device_id);

        cudaDeviceProp prop;
        CUDA_TOOL_CHECK(cudaGetDeviceProperties(&prop, device_id));
        logger::info("Device: [{}] {}", device_id, prop.name);
        logger::info("Compute Capability: {}.{}", prop.major, prop.minor);
        logger::info("Total Global Memory: {} MB", prop.totalGlobalMem / 1024 / 1024);

        Timer::set_sync_func([] { cuda_tool::wait_device(); });

        say_hello_from_cuda();

#ifndef NDEBUG
        // if in debug mode, sync all the time to check for errors
        cuda_tool::Debug::debug_sync_all(true);
#endif
        logger::info("Cuda Backend Init Success.");
    }
    catch(const SimEngineException& e)
    {
        logger::error("Cuda Backend Init Failed: {}", e.what());
        status().push_back(core::EngineStatus::error(e.what()));
    }
}

SimEngine::~SimEngine()
{
    // A sticky CUDA error may survive the failed frame. Teardown must still
    // release the systems and must never trim another device's workspace.
    const auto activation = m_device_id >= 0 ? cudaSetDevice(m_device_id) : cudaErrorNoDevice;
    const auto result = activation == cudaSuccess ? cudaDeviceSynchronize() : activation;
    // Destroy all SimSystems (and their FrameHistory/device buffers) before
    // releasing CUB scratch buffers and trimming the pool back to CUDA.
    destroy_systems();
    if(activation == cudaSuccess)
    {
        cuda_tool::release_current_device_cub_workspaces();
        cuda_tool::trim_device_buffer_pool();
    }

    // remove the sync callback
    cuda_tool::Debug::set_sync_callback(nullptr);

    if(result != cudaSuccess)
        logger::error("CUDA device {} shutdown failed ({}): {}",
                      m_device_id,
                      static_cast<int>(result),
                      cudaGetErrorString(result));
    else
        logger::info("Cuda Backend Shutdown Success.");
}

void SimEngine::activate_device() const
{
    CUDA_TOOL_CHECK(cudaSetDevice(m_device_id));
}

bool SimEngine::try_activate_device()
{
    // World operations report failure through the engine status. Direct
    // feature calls use activate_device() and propagate the exception.
    try
    {
        activate_device();
        return true;
    }
    catch(const std::exception& e)
    {
        logger::error("Failed to activate CUDA device {}: {}", m_device_id, e.what());
        status().push_back(core::EngineStatus::error(e.what()));
        return false;
    }
}

SimEngineState SimEngine::state() const noexcept
{
    return m_state;
}

void SimEngine::event_init_scene()
{
    for(auto& action : m_on_init_scene.view())
        action();
}

void SimEngine::event_rebuild_scene()
{
    for(auto& action : m_on_rebuild_scene.view())
        action();
}

void SimEngine::event_write_scene()
{
    for(auto& action : m_on_write_scene.view())
        action();
}

void SimEngine::step_animation_and_external_forces()
{
    // External-force reporters accumulate into shared dynamics buffers. Clear
    // the previous frame before user animation mutates force attributes, then
    // consume the freshly animated values before predicting the next state.
    if(m_global_external_force_manager)
    {
        Timer timer{"Clear External Forces"};
        m_global_external_force_manager->clear();
    }

    if(m_global_animator)
    {
        Timer timer{"Step Animation"};
        m_global_animator->step();
    }

    if(m_global_external_force_manager)
    {
        Timer timer{"Compute External Force Accelerations"};
        m_global_external_force_manager->step();
    }
}

void SimEngine::reset_frame_stats()
{
    m_frame_newton_iterations        = 0;
    m_frame_line_search_trials       = 0;
    m_frame_linear_solver_iterations = 0;
    m_frame_completed                = false;
    m_frame_converged                = false;
    m_frame_hit_newton_limit         = false;
    m_frame_hit_line_search_limit    = false;
    m_frame_last_line_search_alpha   = 1.0;
    m_frame_last_ccd_toi             = 1.0;
    m_frame_last_cfl_alpha           = 1.0;
    m_frame_active_set_reused        = false;
    m_frame_trajectory_reuses        = 0;
}

Json SimEngine::do_frame_stats() const
{
    Json stats              = Json::object();
    stats["schema_version"] = 1;
    stats["backend"]        = "cuda";
    stats["frame"]          = m_current_frame;
    stats["pipeline"] = m_pipeline_type == PipelineType::Basic ? "ipc" : "al-ipc";
    stats["completed"]                = m_frame_completed;
    stats["converged"]                = m_frame_converged;
    stats["newton_iterations"]        = m_frame_newton_iterations;
    stats["line_search_trials"]       = m_frame_line_search_trials;
    stats["linear_solver_iterations"] = m_frame_linear_solver_iterations;
    stats["hit_newton_limit"]         = m_frame_hit_newton_limit;
    stats["hit_line_search_limit"]    = m_frame_hit_line_search_limit;
    stats["last_line_search_alpha"]   = m_frame_last_line_search_alpha;
    stats["last_ccd_toi"]             = m_frame_last_ccd_toi;
    stats["last_cfl_alpha"]           = m_frame_last_cfl_alpha;
    stats["active_set_reused"]        = m_frame_active_set_reused;
    stats["trajectory_reuses"]        = m_frame_trajectory_reuses;
    return stats;
}

void SimEngine::dump_global_surface()
{
    BackendPathTool tool{workspace()};
    auto output_folder = tool.workspace(UIPC_RELATIVE_SOURCE_FILE, "debug");
    auto file_path =
        output_folder
        / fmt::format("global_surface.{}.{}.{}.obj", frame(), newton_iter(), line_search_iter());

    std::vector<Vector3> positions;
    std::vector<Vector3> disps;

    auto src_ps = m_global_vertex_manager->positions();

    positions.resize(src_ps.size());
    src_ps.copy_to(positions.data());

    std::vector<Vector2i> edges;
    auto src_es = m_global_simplicial_surface_manager->surf_edges();
    edges.resize(src_es.size());
    src_es.copy_to(edges.data());

    std::vector<Vector3i> faces;
    auto src_fs = m_global_simplicial_surface_manager->surf_triangles();
    faces.resize(src_fs.size());
    src_fs.copy_to(faces.data());

    std::ofstream file(file_path);

    for(auto& pos : positions)
        file << fmt::format("v {} {} {}\n", pos.x(), pos.y(), pos.z());

    for(auto& face : faces)
        file << fmt::format("f {} {} {}\n", face.x() + 1, face.y() + 1, face.z() + 1);

    for(auto& edge : edges)
        file << fmt::format("l {} {}\n", edge.x() + 1, edge.y() + 1);

    logger::info("Dumped global surface to {}", uipc::detail::path_to_utf8(file_path));
}

void SimEngine::dump_global_surface_pre_ccd(SizeT newton_iter)
{
    BackendPathTool tool{workspace()};
    auto output_folder = tool.workspace(UIPC_RELATIVE_SOURCE_FILE, "debug");
    auto file_path =
        output_folder / fmt::format("global_surface.pre_ccd.{}.{}.obj", frame(), newton_iter);

    std::vector<Vector3>  global_positions;
    std::vector<Vector3>  global_displacements;
    std::vector<Vector2i> edges;
    std::vector<Vector3i> faces;

    auto src_positions = m_global_vertex_manager->positions();
    global_positions.resize(src_positions.size());
    src_positions.copy_to(global_positions.data());

    auto src_displacements = m_global_vertex_manager->displacements();
    global_displacements.resize(src_displacements.size());
    src_displacements.copy_to(global_displacements.data());

    auto src_edges = m_global_simplicial_surface_manager->surf_edges();
    edges.resize(src_edges.size());
    src_edges.copy_to(edges.data());

    auto src_faces = m_global_simplicial_surface_manager->surf_triangles();
    faces.resize(src_faces.size());
    src_faces.copy_to(faces.data());

    std::vector<Vector3> global_positions_plus_dx(global_positions.size());
    for(SizeT i = 0; i < global_positions.size(); ++i)
        global_positions_plus_dx[i] = global_positions[i] + global_displacements[i];

    std::ofstream file(file_path);

    for(const auto& pos : global_positions_plus_dx)
        file << fmt::format("v {} {} {}\n", pos.x(), pos.y(), pos.z());

    for(const auto& face : faces)
        file << fmt::format("f {} {} {}\n", face.x() + 1, face.y() + 1, face.z() + 1);

    for(const auto& edge : edges)
        file << fmt::format("l {} {}\n", edge.x() + 1, edge.y() + 1);

    logger::info("Dumped global surface to {}", uipc::detail::path_to_utf8(file_path));
}
}  // namespace uipc::backend::cuda

// Dump & Recover:
namespace uipc::backend::cuda
{
bool SimEngine::do_dump(DumpInfo& info)
{
    return try_activate_device()
           && m_time_integrator_manager->matches_checkpoint(info.config());
}

bool SimEngine::do_try_recover(RecoverInfo& info)
{
    return try_activate_device()
           && m_time_integrator_manager->matches_checkpoint(info.config());
}

void SimEngine::do_apply_recover(RecoverInfo& info)
{
    activate_device();
    // If success, set the current frame to the recovered frame
    m_current_frame = info.frame();
    reset_frame_stats();
    if(m_al_friction_enabled && m_global_contact_manager)
        m_global_contact_manager->reset_al_friction(true);
}

void SimEngine::do_clear_recover(RecoverInfo& info)
{
    // If failed, do nothing
}

SizeT SimEngine::get_frame() const
{
    return m_current_frame;
}

SizeT SimEngine::newton_iter() const noexcept
{
    return m_newton_iter;
}

SizeT SimEngine::line_search_iter() const noexcept
{
    return m_line_search_iter;
}
}  // namespace uipc::backend::cuda
