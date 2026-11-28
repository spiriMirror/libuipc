#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/neo_hookean_shell.h>
#include <uipc/constitution/strain_limiting_baraff_witkin.h>
#include <uipc/constitution/discrete_shell_bending.h>
#include <uipc/constitution/finite_element_external_force.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/update_parameter_feature.h>
#include <uipc/diff_sim/parameter_collection.h>

using namespace uipc;
namespace
{
template <class T>
backend::BufferView host(span<T> v)
{
    return {reinterpret_cast<backend::HandleT>(v.data()), 0, v.size(), sizeof(T), sizeof(T), builtin::none};
}

void check_cloth(bool bw, int kind, SizeT frames, bool shared = false)
{
    using namespace core;
    using namespace geometry;
    using namespace constitution;
    Engine engine{"cuda",
                  fmt::format("{}bw-{}-kind-{}-frames-{}-shared-{}/",
                              AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE),
                              bw,
                              kind,
                              frames,
                              shared)};
    World  world{engine};
    auto   cfg                               = Scene::default_config();
    cfg["dt"]                                = 0.03;
    cfg["gravity"]                           = Vector3{0, 0, -1};
    cfg["contact"]["enable"]                 = false;
    cfg["sanity_check"]["enable"]            = false;
    cfg["newton"]["velocity_tol"]            = 1e-10;
    cfg["newton"]["velocity_tol_relative"]   = 0.0;
    cfg["newton"]["semi_implicit"]["enable"] = 0;
    cfg["linear_system"]["tol_rate"]         = 1e-12;
    Scene       scene{cfg};
    const Float values[]   = {30, 10, 20, 5, 0, 0.1, 0.7};
    const Float p          = values[kind];
    auto&       parameters = scene.diff_sim().parameters();
    parameters.resize(1);
    view(parameters)[0] = p;
    vector<Vector3> points{
        Vector3{0, 0, 0}, Vector3{1, 0, 0.05}, Vector3{0.1, 1, 0}, Vector3{1.1, 1, 0.1}};
    vector<Vector3i> faces{Vector3i{0, 1, 2}, Vector3i{2, 1, 3}};
    auto             mesh = trimesh(points, faces);
    label_surface(mesh);
    const auto moduli = ElasticModuli2D::youngs_poisson(100, 0.3);
    if(bw)
    {
        if(shared)
            StrainLimitingBaraffWitkinShell{}.apply_to(mesh, moduli, 10, 0.05, 5);
        else
            StrainLimitingBaraffWitkinShell{}.apply_to(
                mesh, moduli, moduli, moduli, 10, 0.05, 5);
    }
    else
        NeoHookeanShell{}.apply_to(mesh, moduli, 10, 0.05);
    for(auto& v : view(*mesh.triangles().find<Float>("lambda")))
        v = 30;
    for(auto& v : view(*mesh.triangles().find<Float>("mu")))
        v = 10;
    if(bw && !shared)
        for(auto& v : view(*mesh.triangles().find<Float>("stretch_stiffness_b")))
            v = 20;
    DiscreteShellBending{}.apply_to(mesh, 0.7);
    auto fixed      = mesh.vertices().find<IndexT>(builtin::is_fixed);
    view(*fixed)[0] = view(*fixed)[1] = 1;
    auto dummy                        = mesh;
    for(auto& v : view(*dummy.vertices().find<IndexT>(builtin::is_fixed)))
        v = 1;
    for(auto& x : view(dummy.positions()))
        x.x() -= 3;
    scene.objects().create("unselected-cloth")->geometries().create(dummy, dummy);
    FiniteElementExternalForce{}.apply_to(mesh, Vector3{0, 0, 0});
    view(*mesh.vertices().find<Vector3>("external_force"))[3] = Vector3{0.4, 0.3, -0.6};
    auto rest = mesh;
    view(mesh.positions())[3] += Vector3{0.12, 0.05, 0.13};
    if(kind < 4)
    {
        const char* names[] = {"diff/lambda", "diff/mu", "diff/stretch_stiffness_b", "diff/strain_rate"};
        mesh.triangles().create<IndexT>(names[kind], 0);
    }
    else if(kind == 6)
        mesh.edges().create<IndexT>("diff/bending_stiffness", 0);
    else
    {
        auto ids = rest.vertices().create<Vector3i>("diff/position", -Vector3i::Ones());
        view(*ids)[kind == 4 ? 0 : 3](kind == 4 ? 0 : 2) = 0;
    }
    auto [geometry, rest_slot] =
        scene.objects().create("selected-cloth")->geometries().create(mesh, rest);
    world.init(scene);
    REQUIRE(world.is_valid());
    world.dump();
    auto record  = world.features().find<diff_sim::EnableGradFeature>();
    auto adjoint = world.features().find<diff_sim::AdjointMethodFeature>();
    auto update  = world.features().find<diff_sim::UpdateParameterFeature>();
    REQUIRE(record);
    REQUIRE(adjoint);
    REQUIRE(update);
    const auto dof =
        geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0];
    vector<Float> seed{0.3, -0.2, 1};
    auto forward = [&](Float candidate, bool differentiate, bool apply = true)
    {
        world.recover(0);
        REQUIRE(world.frame() == 0);
        if(apply)
        {
            vector<Float> value{candidate};
            update->update(host(span<Float>{value}));
        }
        if(differentiate)
            record->with_grad();
        else
            record->no_grad();
        for(SizeT f = 1; f <= frames; ++f)
        {
            world.advance();
            REQUIRE(world.is_valid());
            REQUIRE(world.frame() == f);
            REQUIRE(engine.frame_stats().at("converged").get<bool>());
            vector<IndexT> indices;
            if(f == frames)
                indices = {dof + 9, dof + 10, dof + 11};
            adjoint->select_dofs(f, host(span<IndexT>{indices}));
        }
        vector<Float> out(3);
        adjoint->receive_dofs(host(span<Float>{out}));
        return seed[0] * out[0] + seed[1] * out[1] + seed[2] * out[2];
    };
    const Float original = forward(p, false, false);
    CHECK(std::abs(forward(p, true) - original) < 1e-10);
    vector<Float> grad(1);
    adjoint->compute_dLdP(host(span<Float>{grad}), host(span<Float>{seed}));
    for(Float scale : {1.0, 0.3})
    {
        const Float h  = (kind < 4 ? 1e-3 : 1e-5) * scale;
        const Float fd = (forward(p - 2 * h, false) - 8 * forward(p - h, false)
                          + 8 * forward(p + h, false) - forward(p + 2 * h, false))
                         / (12 * h);
        INFO("bw=" << bw << ", kind=" << kind << ", frames=" << frames << ", shared=" << shared
                   << ", adjoint=" << grad[0] << ", FD=" << fd);
        REQUIRE(std::isfinite(grad[0]));
        REQUIRE(std::abs(fd) > 1e-9);
        CHECK(std::abs(grad[0] - fd) < 2e-8 + 2e-5 * std::abs(fd));
    }
}
}  // namespace

TEST_CASE("cloth_material_bending_and_rest_match_native_trajectories", "[diff][fd][cloth][gpu]")
{
    for(bool bw : {false, true})
        for(int kind = 0; kind < 7; ++kind)
        {
            if(!bw && (kind == 2 || kind == 3))
                continue;
            for(SizeT frames : {SizeT{1}, SizeT{2}, SizeT{3}})
                check_cloth(bw, kind, frames);
        }
    check_cloth(true, 0, 2, true);
}
