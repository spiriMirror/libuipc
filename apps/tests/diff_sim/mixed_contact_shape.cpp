#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/affine_body_constitution.h>
#include <uipc/constitution/particle.h>
#include <uipc/diff_sim/adjoint_method_feature.h>
#include <uipc/diff_sim/enable_grad_feature.h>
#include <uipc/diff_sim/update_parameter_feature.h>
#include <uipc/diff_sim/parameter_collection.h>

using namespace uipc;

namespace
{
template <class T>
backend::BufferView buffer(span<T> values)
{
    return {reinterpret_cast<backend::HandleT>(values.data()),
            0,
            values.size(),
            sizeof(T),
            sizeof(T),
            builtin::none};
}

void check_mixed_shape(Float friction, bool multiple_instances = false)
{
    using namespace core;
    using namespace geometry;
    const auto path = fmt::format("{}mu-{}-multiple-{}/",
                                  AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE),
                                  friction,
                                  multiple_instances);
    Engine     engine{"cuda", path};
    World      world{engine};
    auto       config                           = Scene::default_config();
    config["dt"]                                = 0.02;
    config["gravity"]                           = Vector3{0, -9.8, 0};
    config["contact"]["d_hat"]                  = 0.1;
    config["contact"]["d_hat_relative"]         = 0.0;
    config["contact"]["eps_velocity"]           = 0.05;
    config["contact"]["eps_velocity_relative"]  = 0.0;
    config["contact"]["friction"]["enable"]     = friction > 0;
    config["sanity_check"]["enable"]            = false;
    config["newton"]["velocity_tol"]            = 1e-9;
    config["newton"]["velocity_tol_relative"]   = 0.0;
    config["newton"]["semi_implicit"]["enable"] = 0;
    config["linear_system"]["tol_rate"]         = 1e-12;
    Scene scene{config};
    scene.contact_tabular().default_model(friction, 1e5);
    auto& parameters = scene.diff_sim().parameters();
    parameters.resize(1);
    view(parameters)[0] = 0;

    vector<Vector3> vertices{
        Vector3{0, -1, 0}, Vector3{-1, 0, -1}, Vector3{1, 0, -1}, Vector3{0, 0, 1}};
    vector<Vector4i> tetrahedra{Vector4i{0, 2, 1, 3}};
    auto             volume = tetmesh(vertices, tetrahedra);
    label_surface(volume);
    label_triangle_orient(volume);
    auto platform = flip_inward_triangles(extract_surface(volume));
    if(multiple_instances)
    {
        auto dummy = platform;
        for(auto& point : view(dummy.positions()))
            point = 0.05 * point + Vector3{0.7, -0.4, 0.5};
        constitution::AffineBodyConstitution{}.apply_to(dummy, 1e6, 1000);
        view(*dummy.instances().find<IndexT>(builtin::is_fixed))[0] = 1;
        scene.objects().create("unselected-affine-body")->geometries().create(dummy, dummy);
        platform.instances().resize(2);
        view(platform.transforms())[1](1, 3) = -0.4;
    }
    constitution::AffineBodyConstitution{}.apply_to(platform, 1e6, 1000);
    for(auto& fixed : view(*platform.instances().find<IndexT>(builtin::is_fixed)))
        fixed = 1;
    auto shape_indices =
        platform.vertices().create<Vector3i>("diff/position", -Vector3i::Ones());
    for(SizeT i = 0; i < platform.vertices().size(); ++i)
        if(platform.positions().view()[i].y() == 0)
            view(*shape_indices)[i] = Vector3i{-1, 0, -1};
    auto support = scene.objects().create("affine-support");
    support->geometries().create(platform, platform);

    vector<Vector3> points{Vector3{0.1, 0.03, 0.05}};
    auto            particle = pointcloud(points);
    label_surface(particle);
    constitution::Particle{}.apply_to(particle, 1, 0.0);
    view(*particle.vertices().find<Vector3>(builtin::velocity))[0] = Vector3{1, 0, 0};
    auto object           = scene.objects().create("fem-particle");
    auto [geometry, rest] = object->geometries().create(particle);
    world.init(scene);
    REQUIRE(world.is_valid());
    world.dump();
    auto recording = world.features().find<diff_sim::EnableGradFeature>();
    auto adjoint   = world.features().find<diff_sim::AdjointMethodFeature>();
    auto update    = world.features().find<diff_sim::UpdateParameterFeature>();
    REQUIRE(recording);
    REQUIRE(adjoint);
    REQUIRE(update);
    const auto offset =
        geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0];

    auto forward = [&](Float height, bool differentiate)
    {
        world.recover(0);
        REQUIRE(world.frame() == 0);
        vector<Float> values{height};
        update->update(buffer(span<Float>{values}));
        if(differentiate)
            recording->with_grad();
        else
            recording->no_grad();
        vector<IndexT> selected;
        for(SizeT frame = 1; frame <= 2; ++frame)
        {
            world.advance();
            REQUIRE(world.is_valid());
            REQUIRE(world.frame() == frame);
            REQUIRE(engine.frame_stats().at("converged").get<bool>());
            selected.clear();
            if(frame == 2)
                selected = {offset, offset + 1};
            adjoint->select_dofs(frame, buffer(span<IndexT>{selected}));
        }
        vector<Float> output(2);
        adjoint->receive_dofs(buffer(span<Float>{output}));
        return Vector2{output[0], output[1]};
    };

    const Vector2 value = forward(0, true);
    REQUIRE(value.allFinite());
    Vector2 analytic;
    for(int axis = 0; axis < 2; ++axis)
    {
        vector<Float> seed(2, 0), gradient(1);
        seed[axis] = 1;
        adjoint->compute_dLdP(buffer(span<Float>{gradient}), buffer(span<Float>{seed}));
        analytic(axis) = gradient[0];
        REQUIRE(world.frame() == 2);
    }
    REQUIRE(analytic.allFinite());
    for(Float step : {1e-5, 3e-6})
    {
        const Vector2 numerical =
            (forward(-2 * step, false) - 8 * forward(-step, false)
             + 8 * forward(step, false) - forward(2 * step, false))
            / (12 * step);
        INFO("mu=" << friction << ", step=" << step << ", analytic="
                   << analytic.transpose() << ", FD=" << numerical.transpose());
        REQUIRE(numerical.allFinite());
        REQUIRE(std::abs(numerical.y()) > 0.01);
        for(int axis = 0; axis < 2; ++axis)
            CHECK(std::abs(analytic(axis) - numerical(axis))
                  <= 1e-7 + 2e-4 * std::abs(numerical(axis)));
        if(friction > 0 && !multiple_instances)
            CHECK(std::abs(numerical.x()) > 1e-8);
    }
}
}  // namespace

TEST_CASE("affine_shape_reaches_fem_losses_through_contact_and_friction", "[diff][fd][mixed][gpu]")
{
    SECTION("barrier")
    {
        check_mixed_shape(0);
    }
    SECTION("friction")
    {
        check_mixed_shape(0.2);
    }
    SECTION("multiple affine geometries and instances")
    {
        check_mixed_shape(0.2, true);
    }
}
