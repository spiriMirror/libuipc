#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/stable_neo_hookean.h>
#include <uipc/constitution/finite_element_external_force.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/update_parameter_feature.h>
#include <uipc/diff_sim/parameter_collection.h>
#include <uipc/diff_sim/learning_rate_feature.h>
using namespace uipc;
namespace
{
template <class T>
backend::BufferView host(span<T> v)
{
    return {reinterpret_cast<backend::HandleT>(v.data()), 0, v.size(), sizeof(T), sizeof(T), builtin::none};
}
void check_tet(int kind, SizeT frames, bool explicit_mass)
{
    using namespace core;
    using namespace geometry;
    using namespace constitution;
    Engine engine{"cuda",
                  fmt::format("{}kind-{}-frames-{}-mass-{}/",
                              AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE),
                              kind,
                              frames,
                              explicit_mass)};
    World  world{engine};
    auto   config                               = Scene::default_config();
    config["dt"]                                = 0.05;
    config["gravity"]                           = Vector3{0, 0, -1};
    config["contact"]["enable"]                 = false;
    config["sanity_check"]["enable"]            = false;
    config["newton"]["velocity_tol"]            = 1e-10;
    config["newton"]["velocity_tol_relative"]   = 0.0;
    config["newton"]["semi_implicit"]["enable"] = 0;
    config["linear_system"]["tol_rate"]         = 1e-12;
    Scene       scene{config};
    const Float p = kind == 0 ? 30 : kind == 1 ? 15 : kind == 2 ? 0 : 1;
    auto&       parameters = scene.diff_sim().parameters();
    parameters.resize(1);
    view(parameters)[0] = p;
    vector<Vector3> points{
        Vector3{0, 0, 0}, Vector3{1, 0, 0}, Vector3{0, 1, 0}, Vector3{0, 0, 1}};
    vector<Vector4i> tets{Vector4i{0, 1, 2, 3}};
    auto             mesh = tetmesh(points, tets);
    label_surface(mesh);
    label_triangle_orient(mesh);
    StableNeoHookean{}.apply_to(mesh, ElasticModuli::youngs_poisson(100, 0.3), 10);
    view(*mesh.tetrahedra().find<Float>("lambda"))[0] = 30;
    view(*mesh.tetrahedra().find<Float>("mu"))[0]     = 15;
    auto fixed = mesh.vertices().find<IndexT>(builtin::is_fixed);
    for(int i = 0; i < 3; ++i)
        view(*fixed)[i] = 1;
    auto dummy                                                 = mesh;
    view(*dummy.vertices().find<IndexT>(builtin::is_fixed))[3] = 1;
    for(auto& x : view(dummy.positions()))
        x.x() -= 2;
    scene.objects().create("unselected-tet")->geometries().create(dummy, dummy);
    FiniteElementExternalForce{}.apply_to(mesh, Vector3{0, 0, 0});
    view(*mesh.vertices().find<Vector3>("external_force"))[3] = Vector3{0.4, -0.2, -0.6};
    auto rest = mesh;
    if(explicit_mass)
        mesh.vertices().create<Float>("mass", 0.4);
    if(kind < 2)
        mesh.tetrahedra().create<IndexT>(kind == 0 ? "diff/lambda" : "diff/mu", 0);
    else
    {
        auto indices =
            rest.vertices().create<Vector3i>("diff/position", -Vector3i::Ones());
        view(*indices)[kind == 2 ? 0 : 3](kind == 2 ? 0 : 2) = 0;
        if(kind == 4)
        {
            auto initial =
                mesh.vertices().create<Vector3i>("diff/position", -Vector3i::Ones());
            view(*initial)[3](2) = 0;
        }
    }
    auto object                = scene.objects().create("selected-tet");
    auto [geometry, rest_slot] = object->geometries().create(mesh, rest);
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
        geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0] + 11;
    auto forward = [&](Float value, bool differentiate, bool apply = true)
    {
        world.recover(0);
        REQUIRE(world.frame() == 0);
        if(apply)
        {
            vector<Float> values{value};
            update->update(host(span<Float>{values}));
        }
        if(differentiate)
            record->with_grad();
        else
            record->no_grad();
        for(SizeT frame = 1; frame <= frames; ++frame)
        {
            world.advance();
            REQUIRE(world.is_valid());
            REQUIRE(world.frame() == frame);
            REQUIRE(engine.frame_stats().at("converged").get<bool>());
            vector<IndexT> indices;
            if(frame == frames)
                indices = {dof};
            adjoint->select_dofs(frame, host(span<IndexT>{indices}));
        }
        vector<Float> out(1);
        adjoint->receive_dofs(host(span<Float>{out}));
        return out[0];
    };
    const Float original = forward(p, false, false);
    const Float value    = forward(p, true);
    CHECK(std::abs(original - value) < 1e-10);
    vector<Float> seed{1}, gradient(1);
    adjoint->compute_dLdP(host(span<Float>{gradient}), host(span<Float>{seed}));
    for(Float scale : {1.0, 0.3})
    {
        const Float h  = (kind < 2 ? 1e-3 : 1e-5) * scale;
        const Float fd = (forward(p - 2 * h, false) - 8 * forward(p - h, false)
                          + 8 * forward(p + h, false) - forward(p + 2 * h, false))
                         / (12 * h);
        INFO("kind=" << kind << ", frames=" << frames << ", explicit mass=" << explicit_mass
                     << ", adjoint=" << gradient[0] << ", FD=" << fd);
        REQUIRE(std::isfinite(gradient[0]));
        REQUIRE(std::abs(fd) > 1e-9);
        CHECK(std::abs(gradient[0] - fd) < 2e-8 + 2e-5 * std::abs(fd));
    }
    if(frames == 2 && !explicit_mass)
    {
        world.recover(0);
        const Float   accepted = parameters.view()[0];
        const Float   bad = kind == 0 ? 0 : kind == 1 ? -1 : kind == 2 ? 2 : 0;
        vector<Float> candidate{bad};
        // The CPU mirror may already contain a proposal. Rollback must use
        // the last committed parameters rather than that editable mirror.
        view(parameters)[0] = bad;
        REQUIRE_THROWS(update->update(host(span<Float>{candidate})));
        CHECK(parameters.view()[0] == accepted);
        auto lr = world.features().find<diff_sim::LearningRateFeature>();
        REQUIRE(lr);
        REQUIRE_THROWS(lr->learning_rate(host(span<Float>{candidate})));
        CHECK(parameters.view()[0] == accepted);
        CHECK(std::isfinite(forward(accepted, false)));
    }
}
}  // namespace
TEST_CASE("tet_material_and_rest_parameters_match_native_trajectories", "[diff][fd][tet][gpu]")
{
    for(int kind : {0, 1, 2, 3, 4})
        for(SizeT frames : {SizeT{1}, SizeT{2}, SizeT{3}})
            check_tet(kind, frames, false);
    check_tet(3, 2, true);
}
