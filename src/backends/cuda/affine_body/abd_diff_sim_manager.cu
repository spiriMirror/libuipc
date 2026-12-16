#include <affine_body/abd_diff_sim_manager.h>
#include <affine_body/affine_body_dynamics.h>
#include <affine_body/affine_body_vertex_reporter.h>
#include <uipc/common/range.h>
#include <uipc/common/enumerate.h>
#include <affine_body/constitutions/diff_mass_function.h>
#include <affine_body/constitutions/diff_volume_function.h>
#include <uipc/builtin/attribute_name.h>
#include <affine_body/constitutions/abd_force_function.h>
#include <uipc/geometry/utils/affine_body/compute_dyadic_mass.h>
#include <uipc/geometry/utils/is_trimesh_closed.h>
#include <Eigen/Cholesky>
#include <limits>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void AbdDiffSimManager_diff_k0_kernel(int      count,
                                                     Capture0 parms,
                                                     Capture1 diff_vertices,
                                                     Capture2 diff_rest_positions,
                                                     Capture3 Js,
                                                     cuda_tool::BufferView<Vector3> global_rest,
                                                     IndexT global_offset)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto     vI            = diff_vertices(I);
        Vector3  x_bar         = Js(vI).x_bar();
        Vector3i diff_rest_pos = diff_rest_positions(vI);
        for(int i = 0; i < 3; ++i)
        {
            if(diff_rest_pos[i] >= 0)
            {
                // update the diff rest position from the parms
                x_bar[i] = parms(diff_rest_pos[i]);
            }
        }
        Js(vI)                          = ABDJacobi{x_bar};
        global_rest(global_offset + vI) = x_bar;
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void AbdDiffSimManager_diff_k1_kernel(int      count,
                                                     Capture0 diff_bodies,
                                                     Capture1 abd_gravity,
                                                     Capture2 abd_mass,
                                                     Capture3 volumes)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        // Clear the diff body gravity/mass/volume
        IndexT bI       = diff_bodies(I);
        abd_gravity(bI) = Vector12::Zero();
        abd_mass(bI)    = ABDJacobiDyadicMass::zero();
        volumes(bI)     = 0.0f;
        // Remain the other bodies no-change
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8>
    __global__ void AbdDiffSimManager_diff_k2_kernel(int      count,
                                                     Capture0 diff_triangles,
                                                     Capture1 body_rho,
                                                     Capture2 v2b,
                                                     Capture3 Js,
                                                     Capture4 abd_mass,
                                                     Capture5 volumes,
                                                     Capture6 abd_gravity,
                                                     Capture7 instance_gravity,
                                                     Capture8 parms)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        Vector3i F = diff_triangles(I);

        UIPC_KERNEL_ASSERT(v2b(F[0]) == v2b(F[1]) && v2b(F[0]) == v2b(F[2]),
                           "Triangle (%d,%d,%d) is not in the same body, which is in body (%d,%d,%d), why can it happen?",
                           F[0],
                           F[1],
                           F[2],
                           v2b(F[0]),
                           v2b(F[1]),
                           v2b(F[2]));

        Vector9 X0;
        X0.template segment<3>(0) = Js(F[0]).x_bar();
        X0.template segment<3>(3) = Js(F[1]).x_bar();
        X0.template segment<3>(6) = Js(F[2]).x_bar();

        IndexT bI  = v2b(F[0]);
        Float  rho = body_rho(bI);

        Float m;
        sym::diff_m::m(m, X0, rho);

        Vector3 La;
        sym::diff_m::La(La, X0, rho);

        Matrix3x3 Lab;
        sym::diff_m::Lab(Lab, X0, rho);
        auto local_mass = ABDJacobiDyadicMass::from_dyadic_mass(m, La, Lab);
        ABDJacobiDyadicMass::atomic_add(abd_mass(bI), local_mass);

        Float V;
        sym::diff_v::V(V, X0);
        atomic_add(&volumes(bI), V);

        Vector12 abd_gravity_force;
        Vector3  force_density = rho * instance_gravity(bI);

        sym::force::F(abd_gravity_force, X0, force_density);
        cuda_tool::eigen::atomic_add(abd_gravity(bI), abd_gravity_force);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void AbdDiffSimManager_diff_k3_kernel(int      count,
                                                     Capture0 diff_bodies,
                                                     Capture1 abd_mass,
                                                     Capture2 abd_mass_inv,
                                                     Capture3 abd_gravity)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        IndexT bI        = diff_bodies(I);
        abd_mass_inv(bI) = cuda_tool::eigen::inverse(abd_mass(bI).to_mat());
        abd_gravity(bI)  = abd_mass_inv(bI) * abd_gravity(bI);
    }

}  // namespace

REGISTER_SIM_SYSTEM(ABDDiffSimManager);

void ABDDiffSimManager::do_build()
{
    m_impl.affine_body_dynamics    = &require<AffineBodyDynamics>();
    m_impl.global_diff_sim_manager = &require<GlobalDiffSimManager>();
    m_impl.vertex_reporter         = &require<AffineBodyVertexReporter>();
    m_impl.global_diff_sim_manager->on_initialize(
        this, [this] { m_impl.init(world()); });
    m_impl.global_diff_sim_manager->on_parm_validate(
        this,
        [this](GlobalDiffSimManager::DiffParmUpdateInfo&)
        { m_impl.validate_parms(world()); });

    m_impl.global_diff_sim_manager->on_parm_update(this,
                                                   [&](GlobalDiffSimManager::DiffParmUpdateInfo& info)
                                                   { m_impl.update_parms(info); });
}

void ABDDiffSimManager::Impl::init(backend::WorldVisitor& world)
{
    auto    v_size = affine_body_dynamics->Js().size();
    auto    b_size = affine_body_dynamics->body_is_fixed().size();
    Vector3 default_gravity =
        world.scene().config().find<Vector3>("gravity")->view()[0];

    h_diff_rest_positions.resize(v_size);
    std::ranges::fill(h_diff_rest_positions, -Vector3i::Ones());  // -1 means not diff parm (default)

    h_body_rho.resize(b_size);
    h_instance_gravity.resize(b_size);

    vector<IndexT> body_need_diff(b_size, 0);

    auto rest_geo_slots = world.scene().rest_geometries();

    list<IndexT>   diff_vertices_buffer;
    list<IndexT>   bodies_buffer;
    list<Vector3i> diff_triangles_buffer;
    list<Vector3i> triangles_buffer;
    list<Vector4i> diff_tetrahedra_buffer;

    // find in the rest shape
    affine_body_dynamics->for_each(
        rest_geo_slots,
        [&](const AffineBodyDynamics::ForEachInfo& info, geometry::SimplicialComplex& sc)
        {
            auto diff_pos = sc.vertices().find<Vector3i>("diff/position");

            if(!diff_pos)  // no diff position, skip
                return;
            if(std::ranges::none_of(diff_pos->view(),
                                    [](const Vector3i& indices)
                                    { return indices.maxCoeff() >= 0; }))
                return;

            auto&        geo_info = info.geo_info();
            auto         b_count  = geo_info.body_count;
            const IndexT v_offset = geo_info.vertex_offset;
            auto         v_count  = sc.vertices().size();
            const auto*  current =
                world.scene().geometries()[geo_info.geo_slot_index]->geometry().as<geometry::SimplicialComplex>();
            const auto density = current->meta().find<Float>(builtin::mass_density);
            UIPC_ASSERT_THROW(density, "Affine rest differentiation requires mass density");

            UIPC_ASSERT(geo_info.vertex_count == geo_info.body_count * v_count,
                        "vertex count mismatch, body vertex count:{}, body count:{}, geo vertex count:{}",
                        v_count,
                        b_count,
                        geo_info.vertex_count);

            // 1. Label the diff positions and body need diff
            auto geo_diff_pos =
                span{h_diff_rest_positions}.subspan(v_offset, v_count * b_count);
            {
                auto  diff_pos_view = diff_pos->view();
                SizeT offset        = 0;
                for(auto bI : range(b_count))
                {
                    auto dst = geo_diff_pos.subspan(offset, v_count);
                    std::ranges::copy(diff_pos_view, dst.begin());
                    offset += v_count;
                }

                auto& h_v2b = affine_body_dynamics->m_impl.h_vertex_id_to_body_id;
                for(auto&& [I, v] : enumerate(geo_diff_pos))
                {
                    auto v_diff = geo_diff_pos[I];
                    if(v_diff.maxCoeff() >= 0)
                    {
                        body_need_diff[h_v2b[I + v_offset]] = 1;
                    }
                }
            }


            // 2. Record the vertices and bodies
            for(auto&& [I, v] : enumerate(geo_diff_pos))
            {
                auto v_diff = geo_diff_pos[I];
                if(v_diff.maxCoeff() >= 0)
                {
                    diff_vertices_buffer.push_back(I + v_offset);
                }
            }

            for(auto bI : range(b_count))
            {
                if(body_need_diff[bI + geo_info.body_offset] == 1)
                {
                    bodies_buffer.push_back(bI + geo_info.body_offset);
                }
            }


            // 3. Record the triangles or tetrahedra
            UIPC_ASSERT_THROW(sc.dim() == 2 && geometry::is_trimesh_closed(sc),
                              "Unsupported differentiable binding `diff/position` on geometry {} rest collection `vertices`: affine rest derivatives require a closed triangular volume boundary.",
                              rest_geo_slots[geo_info.geo_slot_index]->id());
            if(sc.dim() == 2)  // record the triangles
            {
                const auto raw_faces = sc.triangles().topo().view();
                auto orient = sc.triangles().find<IndexT>(builtin::orient);
                vector<Vector3i> Fs(raw_faces.begin(), raw_faces.end());
                RestSurface      surface{geo_info.geo_slot_index,
                                    sc.vertices().size(),
                                    density->view()[0],
                                    vector<Vector3i>(raw_faces.begin(),
                                                     raw_faces.end()),
                                    vector<IndexT>(Fs.size(), 1)};
                UIPC_ASSERT_THROW(std::isfinite(surface.rho) && surface.rho > 0,
                                  "Affine rest density must be positive");
                Float     reference_mass;
                Vector3   reference_first;
                Matrix3x3 reference_second;
                geometry::affine_body::compute_dyadic_mass(
                    sc, surface.rho, reference_mass, reference_first, reference_second);
                const Matrix12x12 reference_matrix =
                    ABDJacobiDyadicMass::from_dyadic_mass(reference_mass, reference_first, reference_second)
                        .to_mat();
                for(SizeT instance = 0; instance < b_count; ++instance)
                {
                    const auto body = geo_info.body_offset + instance;
                    const auto actual =
                        affine_body_dynamics->m_impl.h_body_id_to_abd_mass[body].to_mat();
                    const Float scale = std::max(actual.cwiseAbs().maxCoeff(),
                                                 reference_matrix.cwiseAbs().maxCoeff());
                    UIPC_ASSERT_THROW(
                        scale > 0 && (actual - reference_matrix).cwiseAbs().maxCoeff() <= 1e-9 * scale,
                        "Unsupported differentiable binding `diff/position` on geometry {} rest collection `vertices`: rest-shape mass updates require geometry-derived mass; explicit/proxy mass differs on body {}.",
                        rest_geo_slots[geo_info.geo_slot_index]->id(),
                        body);
                    const Float volume =
                        affine_body_dynamics->m_impl.h_body_id_to_volume[body];
                    UIPC_ASSERT_THROW(
                        volume > 0 && std::abs(volume - reference_mass / surface.rho) <= 1e-9 * volume,
                        "Rest-shape volume differs from the native body volume on body {}",
                        body);
                }
                for(SizeT f = 0; f < Fs.size(); ++f)
                    if(orient && orient->view()[f] < 0)
                    {
                        std::swap(Fs[f](1), Fs[f](2));
                        surface.orientations[f] = -1;
                    }
                rest_surfaces.push_back(std::move(surface));
                list<Vector3i> body_local_diff_Fs;
                for(auto&& [i, f] : enumerate(Fs))
                {
                    auto v0 = f[0];
                    auto v1 = f[1];
                    auto v2 = f[2];

                    const Vector3i& v0_diff = geo_diff_pos[v0];
                    const Vector3i& v1_diff = geo_diff_pos[v1];
                    const Vector3i& v2_diff = geo_diff_pos[v2];

                    if(v0_diff.maxCoeff() >= 0 || v1_diff.maxCoeff() >= 0
                       || v2_diff.maxCoeff() >= 0)
                    {
                        body_local_diff_Fs.push_back(Vector3i{v0, v1, v2});
                    }
                }

                for(auto bI : range(b_count))
                {
                    const auto offset = v_offset + bI * v_count;
                    for(const Vector3i& diffF : body_local_diff_Fs)
                    {
                        diff_triangles_buffer.push_back(diffF.array() + offset);
                    }
                }

                for(auto bI : range(b_count))
                {
                    const auto offset = v_offset + bI * v_count;
                    for(const Vector3i& F : Fs)
                    {
                        triangles_buffer.push_back(F.array() + offset);
                    }
                }
            }
            else if(sc.dim() == 3)
            {
                // NOTE: just leave the code for completeness, but we haven't finish the tet based optimization

                auto           Ts = sc.tetrahedra().topo().view();
                list<Vector4i> body_local_diff_Ts;
                for(auto&& [i, t] : enumerate(Ts))
                {
                    auto v0 = t[0];
                    auto v1 = t[1];
                    auto v2 = t[2];
                    auto v3 = t[3];

                    const Vector3i& v0_diff = geo_diff_pos[v0];
                    const Vector3i& v1_diff = geo_diff_pos[v1];
                    const Vector3i& v2_diff = geo_diff_pos[v2];
                    const Vector3i& v3_diff = geo_diff_pos[v3];

                    if(v0_diff.maxCoeff() >= 0 || v1_diff.maxCoeff() >= 0
                       || v2_diff.maxCoeff() >= 0 || v3_diff.maxCoeff() >= 0)
                    {
                        body_local_diff_Ts.push_back(t);
                    }
                }

                for(auto bI : range(b_count))
                {
                    auto offset = v_offset;
                    for(const Vector4i& diffT : body_local_diff_Ts)
                    {
                        diff_tetrahedra_buffer.push_back(diffT.array() + offset);
                    }
                    offset += v_count;
                }
            }

            // 4. Record body rho
            auto rho = density;
            UIPC_ASSERT(rho, "Mass density is required for diff optimization!");
            auto geo_rhos = span{h_body_rho}.subspan(geo_info.body_offset, b_count);
            std::ranges::fill(geo_rhos, rho->view()[0]);

            // 5. Record the gravity
            auto gravity = current->instances().find<Vector3>(builtin::gravity);
            if(gravity)
            {
                auto geo_gravity =
                    span{h_instance_gravity}.subspan(geo_info.body_offset, b_count);
                std::ranges::copy(gravity->view(), geo_gravity.begin());
            }
            else
            {
                auto geo_gravity =
                    span{h_instance_gravity}.subspan(geo_info.body_offset, b_count);
                std::ranges::fill(geo_gravity, default_gravity);
            }
        });

    validate_parms(world);

    // 4. Copy to device
    const vector<Vector3i> all_mass_triangles(triangles_buffer.begin(),
                                              triangles_buffer.end());
    mass_triangles.copy_from(all_mass_triangles);

    h_diff_vertices.resize(diff_vertices_buffer.size());
    std::ranges::copy(diff_vertices_buffer, h_diff_vertices.begin());
    diff_vertices.copy_from(h_diff_vertices);

    h_diff_bodies.resize(bodies_buffer.size());
    std::ranges::copy(bodies_buffer, h_diff_bodies.begin());
    diff_bodies.copy_from(h_diff_bodies);

    h_diff_triangles.resize(diff_triangles_buffer.size());
    std::ranges::copy(diff_triangles_buffer, h_diff_triangles.begin());
    diff_triangles.copy_from(h_diff_triangles);

    h_diff_tetrahedra.resize(diff_tetrahedra_buffer.size());
    std::ranges::copy(diff_tetrahedra_buffer, h_diff_tetrahedra.begin());
    diff_tetrahedra.copy_from(h_diff_tetrahedra);

    diff_rest_positions.copy_from(h_diff_rest_positions);
    body_rho.copy_from(h_body_rho);

    instance_gravity.copy_from(h_instance_gravity);
}

void ABDDiffSimManager::Impl::validate_parms(backend::WorldVisitor& world) const
{
    const auto      geometries = world.scene().rest_geometries();
    constexpr Float tolerance  = 64 * std::numeric_limits<Float>::epsilon();
    for(const auto& mesh : rest_surfaces)
    {
        UIPC_ASSERT_THROW(mesh.slot >= 0
                              && static_cast<SizeT>(mesh.slot) < geometries.size(),
                          "Affine rest layout changed");
        const auto* sc =
            geometries[mesh.slot]->geometry().as<geometry::SimplicialComplex>();
        UIPC_ASSERT_THROW(sc && sc->vertices().size() == mesh.vertex_count
                              && sc->triangles().size() == mesh.faces.size(),
                          "Affine rest topology changed");
        const auto x = sc->positions().view();
        for(const auto& p : x)
            UIPC_ASSERT_THROW(p.allFinite(), "Affine rest coordinates must be finite");
        const auto faces  = sc->triangles().topo().view();
        const auto orient = sc->triangles().find<IndexT>(builtin::orient);
        for(SizeT i = 0; i < faces.size(); ++i)
        {
            const IndexT sign = orient && orient->view()[i] < 0 ? -1 : 1;
            UIPC_ASSERT_THROW(faces[i] == mesh.faces[i] && sign == mesh.orientations[i],
                              "Affine rest connectivity and orientation are immutable");
            const auto    t = faces[i];
            const Vector3 a = x[t(1)] - x[t(0)], b = x[t(2)] - x[t(0)];
            UIPC_ASSERT_THROW(a.cross(b).norm() > tolerance * a.norm() * b.norm(),
                              "Affine rest triangle became degenerate");
        }
        Float     mass;
        Vector3   first;
        Matrix3x3 second;
        geometry::affine_body::compute_dyadic_mass(*sc, mesh.rho, mass, first, second);
        UIPC_ASSERT_THROW(std::isfinite(mass) && mass > 0 && first.allFinite()
                              && second.allFinite(),
                          "Affine rest update has invalid volume or mass moments");
        const Matrix3x3 covariance = second - first * first.transpose() / mass;
        const Eigen::LLT<Matrix3x3> factor(covariance);
        UIPC_ASSERT_THROW(covariance.allFinite() && factor.info() == Eigen::Success,
                          "Affine rest update has a singular or indefinite mass distribution");
    }
}

void ABDDiffSimManager::Impl::update_parms(GlobalDiffSimManager::DiffParmUpdateInfo& info)
{
    if(diff_vertices.size() == 0)
        return;
    vertex_reporter->request_attribute_update();
    using namespace cuda_tool;

    auto Js       = affine_body_dynamics->m_impl.vertex_id_to_J.view();
    auto volumes  = affine_body_dynamics->m_impl.body_id_to_volume.view();
    auto abd_mass = affine_body_dynamics->m_impl.body_id_to_abd_mass.view();
    auto abd_mass_inv = affine_body_dynamics->m_impl.body_id_to_abd_mass_inv.view();
    auto abd_gravity = affine_body_dynamics->m_impl.body_id_to_abd_gravity.view();
    auto v2b = affine_body_dynamics->v2b();

    // 1. Update the diff rest positions
    {
        const int task_count = static_cast<int>(h_diff_vertices.size());
        if(task_count > 0)
        {
            auto kernel = AbdDiffSimManager_diff_k0_kernel<
                std::decay_t<decltype(info.parameters().viewer())>,
                std::decay_t<decltype(diff_vertices.viewer())>,
                std::decay_t<decltype(diff_rest_positions.viewer())>,
                std::decay_t<decltype(Js.viewer())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count,
                info.parameters().viewer(),
                diff_vertices.viewer(),
                diff_rest_positions.viewer(),
                Js.viewer(),
                info.global_rest_positions(),
                vertex_reporter->vertex_offset());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    // 2. Update the mass volume and gravity
    {
        const int task_count = static_cast<int>(diff_bodies.size());
        if(task_count > 0)
        {
            auto kernel = AbdDiffSimManager_diff_k1_kernel<
                std::decay_t<decltype(diff_bodies.viewer())>,
                std::decay_t<decltype(abd_gravity.viewer())>,
                std::decay_t<decltype(abd_mass.viewer())>,
                std::decay_t<decltype(volumes.viewer())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count,
                diff_bodies.viewer(),
                abd_gravity.viewer(),
                abd_mass.viewer(),
                volumes.viewer());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    // Reconstruct the complete closed-surface integrals after clearing the
    // selected bodies. Unchanged faces still contribute to their total mass.
    {
        const int task_count = static_cast<int>(mass_triangles.size());
        if(task_count > 0)
        {
            auto kernel = AbdDiffSimManager_diff_k2_kernel<
                std::decay_t<decltype(mass_triangles.viewer())>,
                std::decay_t<decltype(body_rho.viewer())>,
                std::decay_t<decltype(v2b.viewer())>,
                std::decay_t<decltype(Js.viewer())>,
                std::decay_t<decltype(abd_mass.viewer())>,
                std::decay_t<decltype(volumes.viewer())>,
                std::decay_t<decltype(abd_gravity.viewer())>,
                std::decay_t<decltype(instance_gravity.viewer())>,
                std::decay_t<decltype(info.parameters().viewer())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count,
                mass_triangles.viewer(),
                body_rho.viewer(),
                v2b.viewer(),
                Js.viewer(),
                abd_mass.viewer(),
                volumes.viewer(),
                abd_gravity.viewer(),
                instance_gravity.viewer(),
                info.parameters().viewer());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    // update the inverse mass and abd gravity
    {
        const int task_count = static_cast<int>(diff_bodies.size());
        if(task_count > 0)
        {
            auto kernel = AbdDiffSimManager_diff_k3_kernel<
                std::decay_t<decltype(diff_bodies.viewer())>,
                std::decay_t<decltype(abd_mass.viewer())>,
                std::decay_t<decltype(abd_mass_inv.viewer())>,
                std::decay_t<decltype(abd_gravity.viewer())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count,
                diff_bodies.viewer(),
                abd_mass.viewer(),
                abd_mass_inv.viewer(),
                abd_gravity.viewer());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
}

}  // namespace uipc::backend::cuda
