/*
 * NVIDIA contributions: the feasible-step CCD on the line-search prologue
 * stream, the contact-tabular version, one-warp launch shapes of the
 * feasible-step kernels and the read-back of their minimum through mapped
 * memory.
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

#include <contact_system/global_contact_manager.h>
#include <sim_engine.h>
#include <contact_system/contact_reporter.h>
#include <uipc/common/enumerate.h>
#include <kernel_cout.h>
#include <uipc/common/unit.h>
#include <uipc/common/zip.h>
#include <algorithm>
#include <collision_detection/global_trajectory_filter.h>
#include <collision_detection/simplex_trajectory_filter.h>
#include <utils/distance.h>
#include <utils/distance/ccd.h>
#include <utils/codim_thickness.h>
#include <global_geometry/global_simplicial_surface_manager.h>
#include <contact_system/adaptive_contact_parameter_reporter.h>
#include <finite_element/finite_element_method.h>
#include <finite_element/finite_element_vertex_reporter.h>
#include <finite_element/fem_linear_subsystem.h>
#include <affine_body/affine_body_dynamics.h>
#include <affine_body/affine_body_vertex_reporter.h>
#include <numeric>
#include <cmath>
#include <utility>
#include <cuda_tool/cub.h>

namespace uipc::backend
{
template <>
class SimSystemCreator<cuda::GlobalContactManager>
{
  public:
    static U<cuda::GlobalContactManager> create(cuda::SimEngine& engine)
    {
        auto contact_enable_attr =
            engine.world().scene().config().find<IndexT>("contact/enable");
        bool contact_enable = contact_enable_attr->view()[0] != 0;
        if(contact_enable)
            return make_unique<cuda::GlobalContactManager>(engine);
        return nullptr;
    }
};
}  // namespace uipc::backend

namespace uipc::backend::cuda
{
namespace
{
    __global__ void compute_cfl_condition_kernel(cuda_tool::CBufferView<Vector3> disps,
                                                 cuda_tool::BufferView<Float> disp_norms,
                                                 cuda_tool::CBufferView<IndexT> surf_vertices,
                                                 int n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;

        // Stiff-GIPC CFL design: cap by the max displacement over all surface
        // vertices (not only already-active contact vertices), so a fast vertex
        // diving into contact cannot overshoot 0.5*d_hat in one Newton step.
        disp_norms(i) = disps(surf_vertices(i)).norm();
    }

    __global__ void compute_cfl_condition_all_kernel(cuda_tool::CBufferView<Vector3> disps,
                                                     cuda_tool::BufferView<Float> disp_norms,
                                                     int n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;

        disp_norms(i) = disps(i).norm();
    }

    // Stiff-GIPC-style feasible-step pre-cap kernels: over the *active* contact
    // pairs (already within d_hat at the current state), compute the Newton step
    // fraction at which each pair's gap would drop to (1-slackness) of its
    // current value, using the project's exact CCD routines. Pairs that do not
    // come closer within the step contribute no cap (toi = 1).
    __global__ void compute_feasible_step_PT_kernel(cuda_tool::CBufferView<Vector4i> PTs,
                                                    cuda_tool::CBufferView<Vector3> Ps,
                                                    cuda_tool::CBufferView<Vector3> dxs,
                                                    cuda_tool::CBufferView<Float> thicknesses,
                                                    cuda_tool::BufferView<Float> tois,
                                                    Float eta,
                                                    int   n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        Vector4i PT        = PTs(i);
        Float    thickness = PT_thickness(thicknesses(PT[0]),
                                       thicknesses(PT[1]),
                                       thicknesses(PT[2]),
                                       thicknesses(PT[3]));
        Float    toi       = 1.0;
        bool     hit       = distance::point_triangle_ccd(Ps(PT[0]),
                                                Ps(PT[1]),
                                                Ps(PT[2]),
                                                Ps(PT[3]),
                                                dxs(PT[0]),
                                                dxs(PT[1]),
                                                dxs(PT[2]),
                                                dxs(PT[3]),
                                                eta,
                                                thickness,
                                                1000,
                                                toi);
        tois(i)            = hit ? toi : Float(1.0);
    }

    __global__ void compute_feasible_step_EE_kernel(cuda_tool::CBufferView<Vector4i> EEs,
                                                    cuda_tool::CBufferView<Vector3> Ps,
                                                    cuda_tool::CBufferView<Vector3> dxs,
                                                    cuda_tool::CBufferView<Float> thicknesses,
                                                    cuda_tool::BufferView<Float> tois,
                                                    Float eta,
                                                    int   n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        Vector4i EE        = EEs(i);
        Float    thickness = EE_thickness(thicknesses(EE[0]),
                                       thicknesses(EE[1]),
                                       thicknesses(EE[2]),
                                       thicknesses(EE[3]));
        Float    toi       = 1.0;
        bool     hit       = distance::edge_edge_ccd(Ps(EE[0]),
                                           Ps(EE[1]),
                                           Ps(EE[2]),
                                           Ps(EE[3]),
                                           dxs(EE[0]),
                                           dxs(EE[1]),
                                           dxs(EE[2]),
                                           dxs(EE[3]),
                                           eta,
                                           thickness,
                                           1000,
                                           toi);
        tois(i)            = hit ? toi : Float(1.0);
    }

    __global__ void compute_feasible_step_PE_kernel(cuda_tool::CBufferView<Vector3i> PEs,
                                                    cuda_tool::CBufferView<Vector3> Ps,
                                                    cuda_tool::CBufferView<Vector3> dxs,
                                                    cuda_tool::CBufferView<Float> thicknesses,
                                                    cuda_tool::BufferView<Float> tois,
                                                    Float eta,
                                                    int   n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        Vector3i PE = PEs(i);
        Float    thickness =
            PE_thickness(thicknesses(PE[0]), thicknesses(PE[1]), thicknesses(PE[2]));
        Float toi = 1.0;
        bool  hit = distance::point_edge_ccd(
            Ps(PE[0]), Ps(PE[1]), Ps(PE[2]), dxs(PE[0]), dxs(PE[1]), dxs(PE[2]), eta, thickness, 1000, toi);
        tois(i) = hit ? toi : Float(1.0);
    }

    __global__ void compute_feasible_step_PP_kernel(cuda_tool::CBufferView<Vector2i> PPs,
                                                    cuda_tool::CBufferView<Vector3> Ps,
                                                    cuda_tool::CBufferView<Vector3> dxs,
                                                    cuda_tool::CBufferView<Float> thicknesses,
                                                    cuda_tool::BufferView<Float> tois,
                                                    Float eta,
                                                    int   n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        Vector2i PP     = PPs(i);
        Float thickness = PP_thickness(thicknesses(PP[0]), thicknesses(PP[1]));
        Float toi       = 1.0;
        bool  hit       = distance::point_point_ccd(
            Ps(PP[0]), Ps(PP[1]), dxs(PP[0]), dxs(PP[1]), eta, thickness, 1000, toi);
        tois(i) = hit ? toi : Float(1.0);
    }

    __global__ void fill_fem_vert_inv_masses_kernel(cuda_tool::BufferView<Float> inv_masses,
                                                    cuda_tool::CBufferView<Float> masses,
                                                    cuda_tool::CBufferView<Float> base_stiffness,
                                                    cuda_tool::CBufferView<IndexT> is_fixed,
                                                    int n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        const Float m = masses(i);
        const Float k_base =
            (i < static_cast<int>(base_stiffness.size()) && base_stiffness(i) > m) ?
                base_stiffness(i) :
                m;
        inv_masses(i) = (!is_fixed(i) && k_base > Float(0) && isfinite(k_base)) ?
                            (Float(1.0) / k_base) :
                            Float(0.0);
    }

    __global__ void fill_abd_vert_inv_masses_kernel(
        cuda_tool::BufferView<Float>                inv_masses,
        cuda_tool::CBufferView<IndexT>              v2b,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> body_masses,
        cuda_tool::CBufferView<IndexT>              body_is_fixed,
        int                                         n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        const IndexT b = v2b(i);
        const Float  m = static_cast<Float>(body_masses(b).mass());
        inv_masses(i)  = (!body_is_fixed(b) && m > Float(0) && isfinite(m)) ?
                             (Float(1.0) / m) :
                             Float(0.0);
    }
}  // namespace

REGISTER_SIM_SYSTEM(GlobalContactManager);

void GlobalContactManager::do_build()
{
    const auto& config = world().scene().config();

    m_impl.global_vertex_manager    = require<GlobalVertexManager>();
    m_impl.global_trajectory_filter = find<GlobalTrajectoryFilter>();
    m_impl.global_surface_manager   = find<GlobalSimplicialSurfaceManager>();
    m_impl.finite_element_method    = find<FiniteElementMethod>();
    m_impl.finite_element_vertex_reporter = find<FiniteElementVertexReporter>();
    m_impl.fem_linear_subsystem           = find<FEMLinearSubsystem>();
    m_impl.affine_body_dynamics           = find<AffineBodyDynamics>();
    m_impl.affine_body_vertex_reporter    = find<AffineBodyVertexReporter>();


    auto d_hat_attr = config.find<Float>("contact/d_hat");
    m_impl.d_hat    = d_hat_attr->view()[0];

    m_impl.dt_attr = config.find<Float>("dt");
    UIPC_ASSERT(m_impl.dt_attr, "Scene config must have a 'dt' attribute.");

    auto eps_velocity_attr = config.find<Float>("contact/eps_velocity");
    m_impl.eps_velocity    = eps_velocity_attr->view()[0];

    auto fric_enable_attr  = config.find<IndexT>("contact/friction/enable");
    auto constitution_attr = config.find<std::string>("contact/constitution");
    auto friction_model_attr = config.find<std::string>("contact/friction_model");
    m_impl.friction_model = friction_model_attr ? friction_model_attr->view()[0] :
                                                  std::string{"ipc_friction"};
    const bool fric_enabled = fric_enable_attr && fric_enable_attr->view()[0] != 0;
    const bool ipc_pipeline = !constitution_attr || constitution_attr->view()[0] == "ipc";
    m_impl.al_friction_enabled =
        fric_enabled && ipc_pipeline && (m_impl.friction_model == "al_friction");

    auto cfl_enable_attr = config.find<IndexT>("cfl/enable");
    m_impl.cfl_enabled   = cfl_enable_attr->view()[0] != 0;

    m_impl.kappa = world().scene().contact_tabular().default_model().resistance();
}

cuda_tool::CBuffer2DView<IndexT> GlobalContactManager::contact_mask_tabular() const noexcept
{
    return m_impl.contact_mask_tabular;
}

cuda_tool::CBuffer2DView<IndexT> GlobalContactManager::subscene_mask_tabular() const noexcept
{
    return m_impl.subscene_mask_tabular;
}

void GlobalContactManager::Impl::init(WorldVisitor& world)
{
    // 0) scene-relative d_hat override: if contact/d_hat_relative > 0,
    //    the gap is relative_dhat * scene diagonal (Stiff-GIPC convention)
    {
        auto rel_attr = world.scene().config().find<Float>("contact/d_hat_relative");
        Float rel = rel_attr ? rel_attr->view()[0] : 0.0;
        if(rel > 0.0)
        {
            Float diag = global_vertex_manager->scene_diagonal();
            d_hat      = rel * diag;
            logger::info("Contact d_hat (relative): {} = {} x scene_diagonal({})", d_hat, rel, diag);
        }
    }

    // 0.1) scene-relative friction eps_velocity override:
    //    eps_velocity = relative * scene diagonal (Stiff-GIPC convention:
    //    their per-step slip threshold is sqrt(fDhat)*dt = 1e-2*diag*dt,
    //    and our eps_vh = eps_velocity*dt, so eps_velocity = 1e-2*diag)
    {
        auto rel_attr = world.scene().config().find<Float>("contact/eps_velocity_relative");
        Float rel = rel_attr ? rel_attr->view()[0] : 0.0;
        if(rel > 0.0)
        {
            Float diag   = global_vertex_manager->scene_diagonal();
            eps_velocity = rel * diag;
            logger::info("Contact eps_velocity (relative): {} = {} x scene_diagonal({})",
                         eps_velocity,
                         rel,
                         diag);
        }
    }

    // 0.2) Scene-adaptive kappa corridor: port of Stiff-GIPC's
    //    suggestKappa/upperBoundKappa (GIPC.cu:9850-9888). Their barrier
    //    applies kappa raw while ours is scaled by dt^2, so the computed
    //    values are divided by dt^2 to stay in our convention.
    {
        kappa_lower_bound = -1.0;
        kappa_upper_bound = -1.0;

        Float diag       = global_vertex_manager->scene_diagonal();
        SizeT vert_count = global_vertex_manager->positions().size();
        if(diag > 0.0 && vert_count > 0)
        {
            // meanMass = total scene mass / total vertex count (Stiff
            // convention: FEM vertex masses directly; ABD bodies contribute
            // their scalar body mass once)
            Float total_mass = 0.0;
            if(finite_element_method)
            {
                auto               fem_masses = finite_element_method->masses();
                std::vector<Float> h_masses(fem_masses.size());
                fem_masses.copy_to(h_masses.data());
                total_mass =
                    std::accumulate(h_masses.begin(), h_masses.end(), Float{0});
            }
            if(affine_body_dynamics)
            {
                auto body_masses = affine_body_dynamics->body_masses();
                std::vector<ABDJacobiDyadicMass> h_body_masses(body_masses.size());
                body_masses.copy_to(h_body_masses.data());
                for(auto& bm : h_body_masses)
                    total_mass += static_cast<Float>(bm.mass());
            }
            Float mean_mass = total_mass / vert_count;

            Float scale = world.scene()
                              .config()
                              .find<Float>("contact/adaptive/kappa_eval_scale")
                              ->view()[0];
            constexpr Float min_kappa_coef = 1e11;  // Stiff's minKappaCoef
            Float           dt             = dt_attr->view()[0];
            Float           d              = scale * diag * diag;
            Float dHat = d_hat * d_hat;  // Stiff's dHat is a squared distance
            if(d > 0.0 && dHat > 0.0 && dt > 0.0)
            {
                Float t = d - dHat;
                Float H_b = -2.0 * std::log(d / dHat) - 4.0 * t / d + (t * t) / (d * d);
                if(std::isfinite(H_b) && H_b > 0.0)
                {
                    Float base = min_kappa_coef / (4.0 * d * H_b);
                    if(mean_mass > 0.0)
                        base *= mean_mass;
                    kappa_lower_bound = base / (dt * dt);
                    kappa_upper_bound = 100.0 * kappa_lower_bound;
                }
            }
            logger::info(
                "Adaptive kappa corridor: [{:e}, {:e}] "
                "(meanMass={:e}, diag={}, d_hat={}, scale={:e}, dt={})",
                kappa_lower_bound,
                kappa_upper_bound,
                mean_mass,
                diag,
                d_hat,
                scale,
                dt);
        }
    }

    // 1) init tabular
    _build_contact_tabular(world);
    _build_subscene_tabular(world);


    // 2) vertex contact info
    vert_is_active_contact.resize(global_vertex_manager->positions().size(), 0);
    vert_disp_norms.resize(global_vertex_manager->positions().size(), 0.0);
    if(al_friction_enabled)
        refresh_vert_inv_masses();

    // 3) reporters
    auto contact_reporter_view = contact_reporters.view();
    for(auto&& [i, R] : enumerate(contact_reporter_view))
        R->init();
    for(auto&& [i, R] : enumerate(contact_reporter_view))
        R->m_index = i;
    if(adaptive_contact_parameter_reporter)
    {
        adaptive_contact_parameter_reporter->init();
    }
}

using MaskMatrix = Eigen::Matrix<IndexT, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;


void GlobalContactManager::Impl::_build_contact_tabular(WorldVisitor& world)
{
    // Specification:
    // https://spirimirror.github.io/libuipc-doc/specification/#contact-tabular

    auto contact_models = world.scene().contact_tabular().contact_models();

    auto attr_topo          = contact_models.find<Vector2i>("topo");
    auto attr_resistance    = contact_models.find<Float>("resistance");
    auto attr_friction_rate = contact_models.find<Float>("friction_rate");
    auto attr_enabled       = contact_models.find<IndexT>("is_enabled");

    UIPC_ASSERT(attr_topo != nullptr, "topo is not found in contact tabular");
    UIPC_ASSERT(attr_resistance != nullptr, "resistance is not found in contact tabular");
    UIPC_ASSERT(attr_friction_rate != nullptr, "friction_rate is not found in contact tabular");
    UIPC_ASSERT(attr_enabled != nullptr, "is_enabled is not found in contact tabular");

    auto topo_view          = attr_topo->view();
    auto resistance_view    = attr_resistance->view();
    auto friction_rate_view = attr_friction_rate->view();
    auto enabled_view       = attr_enabled->view();

    auto N = world.scene().contact_tabular().element_count();

    // if no contact model is defined, then take the default one
    // so it can be on or off, depending on the default_model setting
    h_contact_mask_tabular.assign(N * N, enabled_view[0]);

    auto mask_map = Eigen::Map<MaskMatrix>(h_contact_mask_tabular.data(), N, N);

    // Default contact stiffness policy:
    //  - the scene-adaptive corridor [kappa_lower_bound, kappa_upper_bound]
    //    (Stiff-GIPC suggestKappa/upperBoundKappa, computed in init) rules;
    //  - when it is not computable for the scene, fall back to the
    //    contact/adaptive/{min,max}_kappa config values;
    //  - negative kappa (adaptive-kappa opt-in) is never clamped
    auto& scene_cfg = world.scene().config();
    Float min_kappa = scene_cfg.find<Float>("contact/adaptive/min_kappa")->view()[0];
    Float max_kappa = scene_cfg.find<Float>("contact/adaptive/max_kappa")->view()[0];
    if(kappa_lower_bound > 0.0)
        min_kappa = kappa_lower_bound;
    if(kappa_upper_bound > 0.0)
        max_kappa = kappa_upper_bound;

    Float default_kappa = resistance_view[0];
    if(!world.scene().contact_tabular().default_model_is_user_set())
    {
        default_kappa = min_kappa;
        logger::info("Contact default kappa not set by user; using the kappa lower bound = {}",
                     min_kappa);
    }
    else if(default_kappa >= 0.0 && (default_kappa < min_kappa || default_kappa > max_kappa))
    {
        logger::warn("Contact default kappa {} is clamped to [{}] (valid range: [{}, {}])",
                     default_kappa,
                     std::clamp(default_kappa, min_kappa, max_kappa),
                     min_kappa,
                     max_kappa);
        default_kappa = std::clamp(default_kappa, min_kappa, max_kappa);
    }

    // Rebuild inherited entries too: resize() preserves their old defaults
    // when an optimization step changes coefficients but not the table size.
    h_contact_tabular.assign(
        N * N, ContactCoeff{.kappa = default_kappa, .mu = friction_rate_view[0]});

    // set the defined contact model
    for(SizeT i = 0; i < topo_view.size(); ++i)
    {
        auto  ids        = topo_view[i];
        Float kappa      = resistance_view[i];
        Float mu         = friction_rate_view[i];
        auto& is_enabled = enabled_view[i];

        // entry 0 is the default model: use the policy-resolved default kappa
        Float kk = (i == 0) ? default_kappa : kappa;
        if(kk >= 0.0 && (kk < min_kappa || kk > max_kappa))
        {
            Float clamped = std::clamp(kk, min_kappa, max_kappa);
            if(i != 0)
                logger::warn(
                    "Contact kappa {} for model ({},{}) is clamped to {} "
                    "(valid range: [{}, {}])",
                    kk,
                    ids.x(),
                    ids.y(),
                    clamped,
                    min_kappa,
                    max_kappa);
            kk = clamped;
        }

        ContactCoeff coeff{.kappa = kk, .mu = mu};

        auto upper                 = ids.x() * N + ids.y();
        h_contact_tabular[upper]   = coeff;
        mask_map(ids.x(), ids.y()) = is_enabled;


        auto lower                 = ids.y() * N + ids.x();
        h_contact_tabular[lower]   = coeff;
        mask_map(ids.y(), ids.x()) = is_enabled;
    }

    contact_tabular = std::make_shared<cuda_tool::DeviceBuffer2D<ContactCoeff>>();

    contact_tabular->resize(cuda_tool::Extent2D{N, N});
    contact_tabular->view().copy_from(h_contact_tabular.data());

    contact_mask_tabular.resize(cuda_tool::Extent2D{N, N});
    contact_mask_tabular.view().copy_from(h_contact_mask_tabular.data());
    ++contact_tabular_version;
}

void GlobalContactManager::Impl::_build_subscene_tabular(WorldVisitor& world)
{
    // Specification:
    // https://spirimirror.github.io/libuipc-doc/specification/#subscene-tabular

    auto subscene_models = world.scene().subscene_tabular().subscene_models();

    auto topo       = subscene_models.find<Vector2i>("topo");
    auto is_enabled = subscene_models.find<IndexT>("is_enabled");


    UIPC_ASSERT(topo != nullptr, "subscene topo is not found in contact tabular");
    UIPC_ASSERT(is_enabled != nullptr, "subscene is_enabled is not found in contact tabular");

    auto topo_view    = topo->view();
    auto enabled_view = is_enabled->view();
    auto SN           = world.scene().subscene_tabular().element_count();

    h_subcene_mask_tabular.resize(SN * SN);
    auto mask_map = Eigen::Map<MaskMatrix>(h_subcene_mask_tabular.data(), SN, SN);

    // According to Specification:
    // 1. default turn off the contact between two different subscenes
    // 2. enable self-scene-contact
    mask_map.setIdentity();

    for(auto&& [ids, is_enabled] : zip(topo_view, enabled_view))
    {
        mask_map(ids.x(), ids.y()) = is_enabled;
        mask_map(ids.y(), ids.x()) = is_enabled;
    }

    subscene_mask_tabular.resize(cuda_tool::Extent2D{SN, SN});
    subscene_mask_tabular.view().copy_from(h_subcene_mask_tabular.data());
}

void GlobalContactManager::Impl::compute_d_hat()
{
    // TODO: Now do nothing
}

void GlobalContactManager::Impl::compute_adaptive_kappa()
{
    // TODO: Now do nothing
}

Float GlobalContactManager::Impl::compute_cfl_condition()
{
    if(!cfl_enabled)  // if cfl is disabled, just return 1.0
        return 1.0;

    if(global_trajectory_filter)
    {
        auto displacements = global_vertex_manager->displacements();

        using namespace cuda_tool;
        if(displacements.size() > 0)
        {
            if(global_surface_manager)
            {
                // Stiff-GIPC design: max |dx| over all *surface* vertices
                auto surf_verts = global_surface_manager->surf_vertices();
                int  n          = static_cast<int>(surf_verts.size());
                vert_disp_norms.resize_discard(n);
                if(n > 0)
                {
                    compute_cfl_condition_kernel<<<cuda_tool::best_grid_dim(n, compute_cfl_condition_kernel), cuda_tool::best_block_dim(compute_cfl_condition_kernel), 0, nullptr>>>(
                        displacements.cviewer(), vert_disp_norms.viewer(), surf_verts, n);
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
            else
            {
                // fallback: max |dx| over all vertices
                int n = static_cast<int>(displacements.size());
                vert_disp_norms.resize_discard(n);
                compute_cfl_condition_all_kernel<<<cuda_tool::best_grid_dim(n, compute_cfl_condition_all_kernel), cuda_tool::best_block_dim(compute_cfl_condition_all_kernel), 0, nullptr>>>(
                    displacements.cviewer(), vert_disp_norms.viewer(), n);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }

        DeviceReduce().Max(vert_disp_norms.data(),
                           max_disp_norm.data(),
                           vert_disp_norms.size());

        Float h_max_disp_norm = max_disp_norm;
        return h_max_disp_norm == 0.0 ? 1.0 : std::min(0.5 * d_hat / h_max_disp_norm, 1.0);
    }
    else
    {
        return 1.0;
    }
}

Float GlobalContactManager::Impl::compute_feasible_step()
{
    launch_feasible_step(cuda_tool::default_stream());
    return finish_feasible_step();
}

Float GlobalContactManager::Impl::finish_feasible_step()
{
    if(!std::exchange(feasible_pending, false))
        return 1.0;
    CUDA_TOOL_CHECK(cudaStreamSynchronize(feasible_stream));
    Float h_min = min_feasible_toi[0];
    return h_min < 1.0 ? h_min : 1.0;
}

void GlobalContactManager::Impl::launch_feasible_step(cudaStream_t stream)
{
    feasible_pending = false;
    if(!global_trajectory_filter)
        return;

    auto simplex = global_trajectory_filter->find<SimplexTrajectoryFilter>();
    if(!simplex)
        return;

    // Stiff-GIPC slackness: keep >= 20% of every active pair's current gap
    constexpr Float eta = 0.2;

    auto positions     = global_vertex_manager->positions();
    auto displacements = global_vertex_manager->displacements();
    auto thicknesses   = global_vertex_manager->thicknesses();

    auto PTs = simplex->PTs();
    auto EEs = simplex->EEs();
    auto PEs = simplex->PEs();
    auto PPs = simplex->PPs();

    SizeT n_pt = PTs.size(), n_ee = EEs.size(), n_pe = PEs.size(), n_pp = PPs.size();
    SizeT total = n_pt + n_ee + n_pe + n_pp;
    if(total == 0)
        return;

    feasible_tois.resize_discard(total);
    SizeT off = 0;
    // PT
    if(n_pt > 0)
    {
        auto k = compute_feasible_step_PT_kernel;
        int  n = (int)n_pt;
        k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, stream>>>(
            PTs, positions, displacements, thicknesses, feasible_tois.view(off, n_pt), eta, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    off += n_pt;
    // EE
    if(n_ee > 0)
    {
        auto k = compute_feasible_step_EE_kernel;
        int  n = (int)n_ee;
        k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, stream>>>(
            EEs, positions, displacements, thicknesses, feasible_tois.view(off, n_ee), eta, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    off += n_ee;
    // PE
    if(n_pe > 0)
    {
        auto k = compute_feasible_step_PE_kernel;
        int  n = (int)n_pe;
        k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, stream>>>(
            PEs, positions, displacements, thicknesses, feasible_tois.view(off, n_pe), eta, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    off += n_pe;
    // PP
    if(n_pp > 0)
    {
        auto k = compute_feasible_step_PP_kernel;
        int  n = (int)n_pp;
        k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, stream>>>(
            PPs, positions, displacements, thicknesses, feasible_tois.view(off, n_pp), eta, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    min_feasible_toi.resize_discard(1);
    cuda_tool::DeviceReduce(stream).Min(
        feasible_tois.data(), min_feasible_toi.device_data(), total);
    min_feasible_toi.enqueue_copy(stream);
    feasible_stream  = stream;
    feasible_pending = true;
}

bool GlobalContactManager::Impl::refresh_vert_inv_masses()
{
    const SizeT total_verts = global_vertex_manager->positions().size();
    const SizeT fem_off = (finite_element_method && finite_element_vertex_reporter) ?
                              finite_element_vertex_reporter->vertex_offset() :
                              0;
    const SizeT fem_cnt = (finite_element_method && finite_element_vertex_reporter) ?
                              finite_element_vertex_reporter->vertex_count() :
                              0;
    const SizeT abd_off = (affine_body_dynamics && affine_body_vertex_reporter) ?
                              affine_body_vertex_reporter->vertex_offset() :
                              0;
    const SizeT abd_cnt = (affine_body_dynamics && affine_body_vertex_reporter) ?
                              affine_body_vertex_reporter->vertex_count() :
                              0;

    const bool had_layout     = (inv_mass_layout_total != ~0ull);
    const bool layout_changed = (total_verts != inv_mass_layout_total)
                                || (fem_off != inv_mass_layout_fem_off)
                                || (fem_cnt != inv_mass_layout_fem_cnt)
                                || (abd_off != inv_mass_layout_abd_off)
                                || (abd_cnt != inv_mass_layout_abd_cnt);

    vert_inv_masses.resize_discard(total_verts);
    if(total_verts == 0)
    {
        inv_mass_layout_total = 0;
        return had_layout && layout_changed;
    }

    if(layout_changed)
    {
        CUDA_TOOL_CHECK(cudaMemsetAsync(vert_inv_masses.data(),
                                        0,
                                        total_verts * sizeof(Float),
                                        cuda_tool::default_stream()));
        inv_mass_layout_total   = total_verts;
        inv_mass_layout_fem_off = fem_off;
        inv_mass_layout_fem_cnt = fem_cnt;
        inv_mass_layout_abd_off = abd_off;
        inv_mass_layout_abd_cnt = abd_cnt;
    }

    if(finite_element_method && finite_element_vertex_reporter)
    {
        UIPC_ASSERT(fem_cnt == finite_element_method->masses().size(),
                    "FEM vertex count mismatch when computing inverse masses");
        if(fem_cnt > 0)
        {
            const int                     n = static_cast<int>(fem_cnt);
            auto                          k = fill_fem_vert_inv_masses_kernel;
            cuda_tool::CBufferView<Float> fem_base =
                fem_linear_subsystem ? fem_linear_subsystem->vert_base_stiffness() :
                                       cuda_tool::CBufferView<Float>{};
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, nullptr>>>(
                vert_inv_masses.view(fem_off, fem_cnt),
                finite_element_method->masses().cview(),
                fem_base,
                finite_element_method->is_fixed().cview(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    if(affine_body_dynamics && affine_body_vertex_reporter)
    {
        UIPC_ASSERT(abd_cnt == affine_body_dynamics->v2b().size(),
                    "ABD vertex count mismatch when computing inverse masses");
        if(abd_cnt > 0)
        {
            const int n = static_cast<int>(abd_cnt);
            auto      k = fill_abd_vert_inv_masses_kernel;
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, nullptr>>>(
                vert_inv_masses.view(abd_off, abd_cnt),
                affine_body_dynamics->v2b().cview(),
                affine_body_dynamics->body_masses().cview(),
                affine_body_dynamics->body_is_fixed().cview(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
    return had_layout && layout_changed;
}

void GlobalContactManager::Impl::reset_al_friction(bool clear_warm_start)
{
    clear_warm_start |= std::exchange(should_discard_al_warm_start, false);
    if(clear_warm_start && fem_linear_subsystem)
        fem_linear_subsystem->invalidate_al_base_stiffness();
    for(auto* reporter : contact_reporters.view())
        reporter->reset_al_friction(clear_warm_start);
}

Float GlobalContactManager::Impl::update_al_friction(Float eps_vh)
{
    Float max_res = Float(0);
    for(auto* reporter : contact_reporters.view())
        max_res = std::max(max_res, reporter->update_al_friction(eps_vh));
    return max_res;
}

void GlobalContactManager::Impl::save_al_friction_warm_start()
{
    for(auto* reporter : contact_reporters.view())
        reporter->save_al_friction_warm_start();
}

}  // namespace uipc::backend::cuda


namespace uipc::backend::cuda
{
cuda_tool::Buffer2DView<ContactCoeff> GlobalContactManager::AdaptiveParameterInfo::contact_tabular() const noexcept
{
    return m_impl->contact_tabular->view();
}

S<cuda_tool::DeviceBuffer2D<ContactCoeff>> GlobalContactManager::AdaptiveParameterInfo::exchange_contact_tabular(
    S<cuda_tool::DeviceBuffer2D<ContactCoeff>> new_buffer) const noexcept
{
    ++m_impl->contact_tabular_version;
    return std::exchange(m_impl->contact_tabular, new_buffer);
}

Float GlobalContactManager::compute_cfl_condition()
{
    return m_impl.compute_cfl_condition();
}

Float GlobalContactManager::compute_feasible_step()
{
    return m_impl.compute_feasible_step();
}

void GlobalContactManager::launch_feasible_step(cudaStream_t stream)
{
    m_impl.launch_feasible_step(stream);
}

Float GlobalContactManager::finish_feasible_step()
{
    return m_impl.finish_feasible_step();
}

bool GlobalContactManager::refresh_vert_inv_masses()
{
    return m_impl.refresh_vert_inv_masses();
}

void GlobalContactManager::require_discard_friction()
{
    m_impl.should_discard_al_warm_start = true;
    if(m_impl.al_friction_enabled)
        m_impl.reset_al_friction(true);
}

void GlobalContactManager::reset_al_friction(bool clear_warm_start)
{
    m_impl.reset_al_friction(clear_warm_start);
}

Float GlobalContactManager::update_al_friction(Float eps_vh)
{
    return m_impl.update_al_friction(eps_vh);
}

void GlobalContactManager::save_al_friction_warm_start()
{
    m_impl.save_al_friction_warm_start();
}


void GlobalContactManager::init()
{
    m_impl.init(world());
}

void GlobalContactManager::compute_adaptive_parameters()
{
    if(!m_impl.adaptive_contact_parameter_reporter)
        return;

    auto info = AdaptiveParameterInfo(&m_impl);
    m_impl.adaptive_contact_parameter_reporter->compute_parameters(info);
    // The reporter may have written new coefficients.
    ++m_impl.contact_tabular_version;
}

Float GlobalContactManager::d_hat() const
{
    return m_impl.d_hat;
}

Float GlobalContactManager::eps_velocity() const
{
    return m_impl.eps_velocity;
}

Float GlobalContactManager::kappa_lower_bound() const
{
    return m_impl.kappa_lower_bound;
}

Float GlobalContactManager::kappa_upper_bound() const
{
    return m_impl.kappa_upper_bound;
}

bool GlobalContactManager::cfl_enabled() const
{
    return m_impl.cfl_enabled;
}

const std::string& GlobalContactManager::friction_model() const noexcept
{
    return m_impl.friction_model;
}

bool GlobalContactManager::is_al_friction() const noexcept
{
    return m_impl.al_friction_enabled;
}

cuda_tool::CBufferView<Float> GlobalContactManager::vert_inv_masses() const noexcept
{
    return m_impl.vert_inv_masses.cview();
}

void GlobalContactManager::add_reporter(ContactReporter* reporter)
{
    check_state(SimEngineState::BuildSystems, "add_reporter()");
    UIPC_ASSERT(reporter != nullptr, "reporter is nullptr");
    m_impl.contact_reporters.register_sim_system(*reporter);
}

void GlobalContactManager::add_reporter(AdaptiveContactParameterReporter* reporter)
{
    check_state(SimEngineState::BuildSystems, "add_reporter()");
    UIPC_ASSERT(!m_impl.adaptive_contact_parameter_reporter,
                "AdaptiveContactParameterReporter is already registered, name: {}",
                m_impl.adaptive_contact_parameter_reporter->name());
    UIPC_ASSERT(reporter != nullptr, "reporter is nullptr");
    m_impl.adaptive_contact_parameter_reporter.register_sim_system(*reporter);
}

cuda_tool::CBuffer2DView<ContactCoeff> GlobalContactManager::contact_tabular() const noexcept
{
    return m_impl.contact_tabular->view();
}

SizeT GlobalContactManager::contact_tabular_version() const noexcept
{
    return m_impl.contact_tabular_version;
}

}  // namespace uipc::backend::cuda
