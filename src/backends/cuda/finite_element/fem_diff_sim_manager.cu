#include <finite_element/fem_diff_sim_manager.h>
#include <finite_element/finite_element_method.h>
#include <finite_element/finite_element_vertex_reporter.h>
#include <uipc/builtin/attribute_name.h>
#include <cuda_tool/eigen.h>
#include <limits>
#include <numbers>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void scatter_soft_position_targets(cuda_tool::CBufferView<IndexT> vertices,
                                                  cuda_tool::CBufferView<Vector3> targets,
                                                  cuda_tool::CBufferView<Float> strengths,
                                                  cuda_tool::BufferView<Vector4> per_vertex)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i < vertices.size())
            per_vertex(vertices(i)) << targets(i), strengths(i);
    }

    __global__ void FEMDiffSimManager_update_tet_reference_kernel(
        cuda_tool::CBufferView<IndexT>   selected,
        cuda_tool::CBufferView<Vector4i> tets,
        cuda_tool::CBufferView<Vector3>  rest,
        cuda_tool::CBufferView<Float>    orientation,
        cuda_tool::CBufferView<Float>    density,
        cuda_tool::BufferView<Matrix3x3> inverses,
        cuda_tool::BufferView<Float>     volumes,
        cuda_tool::BufferView<Float>     masses)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= selected.size())
            return;
        const auto e = selected(i);
        const auto t = tets(e);
        Matrix3x3  D;
        for(int j = 0; j < 3; ++j)
            D.col(j) = rest(t(j + 1)) - rest(t(0));
        const Float determinant = D.determinant();
        UIPC_KERNEL_ASSERT(isfinite(determinant) && determinant * orientation(i) > 0,
                           "Designed tetrahedron changed rest orientation or collapsed");
        const Float volume = std::abs(determinant) / 6;
        inverses(e)        = cuda_tool::eigen::inverse(D);
        volumes(e)         = volume;
        for(int j = 0; j < 4; ++j)
            if(density(t(j)) > 0)
                cuda_tool::atomic_add(&masses(t(j)), density(t(j)) * volume / 4);
    }

    __global__ void FEMDiffSimManager_update_rest_kernel(
        cuda_tool::CBufferView<Float>    parameters,
        cuda_tool::CBufferView<IndexT>   vertices,
        cuda_tool::CBufferView<Vector3i> parameter_indices,
        cuda_tool::BufferView<Vector3>   rest,
        cuda_tool::BufferView<Vector3>   global_rest,
        IndexT                           global_offset)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= vertices.size())
            return;
        const auto indices = parameter_indices(i);
        for(int axis = 0; axis < 3; ++axis)
            if(indices(axis) >= 0)
                rest(vertices(i))(axis) = parameters(indices(axis));
        global_rest(global_offset + vertices(i)) = rest(vertices(i));
    }

    __global__ void FEMDiffSimManager_clear_mass_kernel(cuda_tool::CBufferView<IndexT> vertices,
                                                        cuda_tool::CBufferView<Float> density,
                                                        cuda_tool::BufferView<Float> masses)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= vertices.size())
            return;
        if(density(vertices(i)) > 0)
            masses(vertices(i)) = 0;
    }

    __global__ void FEMDiffSimManager_update_rod_reference_kernel(
        cuda_tool::CBufferView<IndexT>   selected,
        cuda_tool::CBufferView<Vector2i> edges,
        cuda_tool::CBufferView<Vector3>  rest,
        cuda_tool::CBufferView<Float>    rest_areas,
        cuda_tool::CBufferView<Float>    density,
        cuda_tool::BufferView<Float>     lengths,
        cuda_tool::BufferView<Float>     masses)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= selected.size())
            return;
        const auto  e      = selected(i);
        const auto  edge   = edges(e);
        const Float length = (rest(edge(1)) - rest(edge(0))).norm();
        lengths(e)         = length;
        for(int j = 0; j < 2; ++j)
            if(density(edge(j)) > 0)
                cuda_tool::atomic_add(&masses(edge(j)),
                                      density(edge(j)) * length * rest_areas(e) / 2);
    }

    __global__ void FEMDiffSimManager_update_shell_reference_kernel(
        cuda_tool::CBufferView<IndexT>   selected,
        cuda_tool::CBufferView<Vector3i> triangles,
        cuda_tool::CBufferView<Vector3>  rest,
        cuda_tool::CBufferView<Float>    thicknesses,
        cuda_tool::CBufferView<Float>    density,
        cuda_tool::BufferView<Float>     areas,
        cuda_tool::BufferView<Float>     masses)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= selected.size())
            return;
        const auto  triangle = selected(i);
        const auto  t        = triangles(triangle);
        const Float area =
            Float{0.5}
            * (rest(t(1)) - rest(t(0))).cross(rest(t(2)) - rest(t(0))).norm();
        UIPC_KERNEL_ASSERT(area > 0 && isfinite(area), "Degenerate designed shell triangle");
        areas(triangle)       = area;
        const Float thickness = thicknesses(t(0));
        const Float volume = area * (thickness == 0 ? Float{1} : 2 * thickness) / 3;
        for(int vertex = 0; vertex < 3; ++vertex)
        {
            const auto v = t(vertex);
            if(density(v) > 0)
            {
                cuda_tool::atomic_add(&masses(v), density(v) * volume);
            }
        }
    }
}  // namespace

REGISTER_SIM_SYSTEM(FEMDiffSimManager);

void FEMDiffSimManager::set_soft_position_constraints(cuda_tool::CBufferView<IndexT> vertices,
                                                      cuda_tool::CBufferView<Vector3> targets,
                                                      cuda_tool::CBufferView<Float> strengths)
{
    auto& data = m_impl.soft_position_targets;
    if(!has_rest_parameters() || !vertices.size())
    {
        data.resize_discard(0);
        return;
    }
    data.resize_discard(m_impl.rest_mass_density.size());
    data.view().fill(Vector4::Zero().eval());
    auto kernel = scatter_soft_position_targets;
    kernel<<<cuda_tool::best_grid_dim(vertices.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
        vertices, targets, strengths, data.view());
}

void FEMDiffSimManager::do_build()
{
    m_impl.finite_element_method   = &require<FiniteElementMethod>();
    m_impl.global_diff_sim_manager = &require<GlobalDiffSimManager>();
    m_impl.vertex_reporter         = &require<FiniteElementVertexReporter>();
    m_impl.global_diff_sim_manager->on_initialize(
        this, [this] { m_impl.init(world()); });
    m_impl.global_diff_sim_manager->on_parm_validate(
        this,
        [this](GlobalDiffSimManager::DiffParmUpdateInfo&)
        { m_impl.validate_parms(world()); });
    m_impl.global_diff_sim_manager->on_parm_update(this,
                                                   [this](GlobalDiffSimManager::DiffParmUpdateInfo& info)
                                                   { m_impl.update_parms(info); });
}

void FEMDiffSimManager::Impl::init(backend::WorldVisitor& world)
{
    const auto       vertex_count = finite_element_method->xs().size();
    vector<Vector3i> full_indices(vertex_count, -Vector3i::Ones());
    vector<Float>    mass_density(vertex_count, 0);
    vector<IndexT>   mass_vertices;
    vector<IndexT>   edges;
    vector<Float>    rod_areas;
    vector<IndexT>   triangles;
    vector<IndexT>   tetrahedra;
    vector<Float>    orientations;
    finite_element_method->for_each(
        world.scene().rest_geometries(),
        [&](const FiniteElementMethod::ForEachInfo& I, geometry::SimplicialComplex& sc)
        {
            auto attribute = sc.vertices().find<Vector3i>("diff/position");
            if(!attribute)
                return;
            const auto offset   = I.geo_info().vertex_offset;
            bool       selected = false;
            for(auto&& [i, indices] : enumerate(attribute->view()))
            {
                full_indices[offset + i] = indices;
                if(indices.maxCoeff() >= 0)
                {
                    selected = true;
                    h_v_parm_indices.push_back(indices);
                    h_v_indices.push_back(static_cast<IndexT>(offset + i));
                }
            }
            if(!selected)
                return;
            const auto uid = I.geo_info().dim_uid.uid;
            const bool rod   = sc.dim() == 1 && uid == 12;
            const bool shell = sc.dim() == 2 && (uid == 11 || uid == 819 || uid == 820);
            const bool tet   = sc.dim() == 3 && (uid == 9 || uid == 10);
            UIPC_ASSERT_THROW(rod || shell || tet,
                              "FEM rest derivatives require a supported spring, membrane, or tetrahedral constitution (9, 10, 11, 12, 819, 820)");
            RestMesh    check{I.geo_info().geo_slot_index,
                           sc.dim(),
                           uid,
                           offset,
                           sc.vertices().size(),
                           I.geo_info().primitive_offset,
                           I.geo_info().primitive_count,
                              {}};
            const auto* current = world.scene()
                                      .geometries()[I.geo_info().geo_slot_index]
                                      ->geometry()
                                      .as<geometry::SimplicialComplex>();
            const bool explicit_mass =
                static_cast<bool>(current->vertices().find<Float>("mass"));
            const auto vertex_density =
                current->vertices().find<Float>(builtin::mass_density);
            const auto mesh_density = current->meta().find<Float>(builtin::mass_density);
            UIPC_ASSERT(vertex_density || mesh_density, "Missing FEM mass density");
            for(SizeT i = 0; i < sc.vertices().size(); ++i)
            {
                const auto v = offset + i;
                if(!explicit_mass)
                    mass_density[v] = vertex_density ? vertex_density->view()[i] :
                                                       mesh_density->view()[0];
                mass_vertices.push_back(static_cast<IndexT>(v));
            }
            if(rod)
            {
                if(rod_areas.empty())
                    rod_areas.resize(finite_element_method->codim_1ds().size());
                const auto thickness = sc.vertices().find<Float>(builtin::thickness);
                const auto topo = sc.edges().topo().view();
                for(SizeT i = 0; i < topo.size(); ++i)
                {
                    const auto e = I.geo_info().primitive_offset + i;
                    const auto r = thickness ? thickness->view()[topo[i](0)] : Float{0};
                    edges.push_back(static_cast<IndexT>(e));
                    // Match the rest-volume convention used by compute_vertex_volume.
                    rod_areas[e] = r == 0 ? Float{1} : r * r * std::numbers::pi;
                }
            }
            if(shell)
                for(SizeT i = 0; i < sc.triangles().size(); ++i)
                    triangles.push_back(
                        static_cast<IndexT>(I.geo_info().primitive_offset + i));
            if(tet)
                for(SizeT i = 0; i < sc.tetrahedra().size(); ++i)
                {
                    const auto indices = sc.tetrahedra().topo().view()[i];
                    const auto rest    = sc.positions().view();
                    Matrix3x3  D;
                    for(int j = 0; j < 3; ++j)
                        D.col(j) = rest[indices(j + 1)] - rest[indices(0)];
                    const Float determinant = D.determinant();
                    UIPC_ASSERT_THROW(std::isfinite(determinant) && determinant != 0,
                                      "Degenerate reference tetrahedron");
                    tetrahedra.push_back(
                        static_cast<IndexT>(I.geo_info().primitive_offset + i));
                    orientations.push_back(determinant > 0 ? 1 : -1);
                    check.orientations.push_back(determinant > 0 ? 1 : -1);
                }
            rest_meshes.push_back(std::move(check));
        });
    v_parm_indices.copy_from(h_v_parm_indices);
    v_indices.copy_from(h_v_indices);
    rest_parameter_indices.copy_from(full_indices);
    rest_mass_density.copy_from(mass_density);
    updated_mass_vertices.copy_from(mass_vertices);
    updated_edges.copy_from(edges);
    rod_rest_areas.copy_from(rod_areas);
    updated_triangles.copy_from(triangles);
    updated_tetrahedra.copy_from(tetrahedra);
    tetrahedron_orientation.copy_from(orientations);
    validate_parms(world);
}

void FEMDiffSimManager::Impl::validate_parms(backend::WorldVisitor& world) const
{
    const auto      geometries = world.scene().rest_geometries();
    const auto&     fem        = finite_element_method->m_impl;
    constexpr Float tolerance  = 64 * std::numeric_limits<Float>::epsilon();
    for(const auto& mesh : rest_meshes)
    {
        UIPC_ASSERT_THROW(mesh.slot >= 0
                              && static_cast<SizeT>(mesh.slot) < geometries.size(),
                          "Differentiable rest geometry layout changed");
        const auto* sc =
            geometries[mesh.slot]->geometry().as<geometry::SimplicialComplex>();
        UIPC_ASSERT_THROW(sc && sc->dim() == mesh.dim && sc->vertices().size() == mesh.vertex_count,
                          "Differentiable rest geometry layout changed");
        const auto x = sc->positions().view();
        for(const auto& p : x)
            UIPC_ASSERT_THROW(p.allFinite(), "Rest positions must be finite");
        if(mesh.dim == 3)
        {
            UIPC_ASSERT_THROW(sc->tetrahedra().size() == mesh.primitive_count,
                              "Differentiable tetrahedral topology changed");
            const auto tets = sc->tetrahedra().topo().view();
            for(SizeT i = 0; i < tets.size(); ++i)
            {
                const auto t = tets[i];
                UIPC_ASSERT_THROW(
                    ((t.array() + static_cast<IndexT>(mesh.vertex_offset)).matrix()
                     == fem.h_tets[mesh.primitive_offset + i]),
                    "Differentiable tetrahedral topology changed");
                Matrix3x3 D;
                for(int j = 0; j < 3; ++j)
                    D.col(j) = x[t(j + 1)] - x[t(0)];
                const Float det = D.determinant();
                const Float scale = D.col(0).norm() * D.col(1).norm() * D.col(2).norm();
                UIPC_ASSERT_THROW(std::isfinite(det) && std::isfinite(scale)
                                      && det * mesh.orientations[i] > tolerance * scale,
                                  "Rest update would invert or degenerate tetrahedron {}",
                                  i);
            }
        }
        else if(mesh.dim == 2)
        {
            UIPC_ASSERT_THROW(sc->triangles().size() == mesh.primitive_count,
                              "Differentiable shell topology changed");
            const auto triangles = sc->triangles().topo().view();
            for(SizeT i = 0; i < triangles.size(); ++i)
            {
                const auto t = triangles[i];
                UIPC_ASSERT_THROW(
                    ((t.array() + static_cast<IndexT>(mesh.vertex_offset)).matrix()
                     == fem.h_codim_2ds[mesh.primitive_offset + i]),
                    "Differentiable shell topology changed");
                const Vector3 a = x[t(1)] - x[t(0)], b = x[t(2)] - x[t(0)];
                UIPC_ASSERT_THROW(a.cross(b).norm() > tolerance * a.norm() * b.norm(),
                                  "Rest update would degenerate shell triangle {}",
                                  i);
            }
        }
        else
        {
            const auto edges = sc->edges().topo().view();
            UIPC_ASSERT_THROW(edges.size() == mesh.primitive_count,
                              "Differentiable spring topology changed");
            for(SizeT i = 0; i < edges.size(); ++i)
            {
                const auto edge = edges[i];
                UIPC_ASSERT_THROW(
                    ((edge.array() + static_cast<IndexT>(mesh.vertex_offset)).matrix()
                     == fem.h_codim_1ds[mesh.primitive_offset + i]),
                    "Differentiable spring topology changed");
                const Float length = (x[edge(1)] - x[edge(0)]).norm();
                UIPC_ASSERT_THROW(std::isfinite(length) && length > 0,
                                  "Rest update would degenerate spring edge {}",
                                  i);
            }
        }
    }
}

void FEMDiffSimManager::Impl::update_parms(GlobalDiffSimManager::DiffParmUpdateInfo& info)
{
    if(v_indices.size() == 0)
        return;
    vertex_reporter->request_attribute_update();
    auto& fem    = finite_element_method->m_impl;
    auto  update = FEMDiffSimManager_update_rest_kernel;
    update<<<cuda_tool::best_grid_dim(v_indices.size(), update), cuda_tool::best_block_dim(update)>>>(
        info.parameters(),
        v_indices.cview(),
        v_parm_indices.cview(),
        fem.x_bars.view(),
        info.global_rest_positions(),
        vertex_reporter->vertex_offset());
    if(updated_mass_vertices.size())
    {
        auto clear = FEMDiffSimManager_clear_mass_kernel;
        clear<<<cuda_tool::best_grid_dim(updated_mass_vertices.size(), clear), cuda_tool::best_block_dim(clear)>>>(
            updated_mass_vertices.cview(), rest_mass_density.cview(), fem.masses.view());
    }
    if(updated_edges.size())
    {
        auto kernel = FEMDiffSimManager_update_rod_reference_kernel;
        kernel<<<cuda_tool::best_grid_dim(updated_edges.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            updated_edges.cview(),
            fem.codim_1ds.cview(),
            fem.x_bars.cview(),
            rod_rest_areas.cview(),
            rest_mass_density.cview(),
            fem.rest_lengths.view(),
            fem.masses.view());
    }
    if(updated_triangles.size())
    {
        auto update_geometry = FEMDiffSimManager_update_shell_reference_kernel;
        update_geometry<<<cuda_tool::best_grid_dim(updated_triangles.size(), update_geometry), cuda_tool::best_block_dim(update_geometry)>>>(
            updated_triangles.cview(),
            fem.codim_2ds.cview(),
            fem.x_bars.cview(),
            fem.thicknesses.cview(),
            rest_mass_density.cview(),
            fem.rest_areas.view(),
            fem.masses.view());
    }
    if(updated_tetrahedra.size())
    {
        auto kernel = FEMDiffSimManager_update_tet_reference_kernel;
        kernel<<<cuda_tool::best_grid_dim(updated_tetrahedra.size(), kernel), cuda_tool::best_block_dim(kernel)>>>(
            updated_tetrahedra.cview(),
            fem.tets.cview(),
            fem.x_bars.cview(),
            tetrahedron_orientation.cview(),
            rest_mass_density.cview(),
            fem.Dm3x3_invs.view(),
            fem.rest_volumes.view(),
            fem.masses.view());
    }
}

}  // namespace uipc::backend::cuda
