#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/builtin/backend_name.h>
#include <uipc/constitution/particle.h>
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
enum class Input
{
    Position,
    Velocity,
    Friction,
    Stiffness,
    ClampedStiffness
};

void check_boundary(Input input, SizeT frames, bool negative_axis, bool independent_dhat, bool friction = true)
{
    using namespace core;
    using namespace geometry;
    const Float p = input == Input::Position  ? (negative_axis ? -0.03 : 0.03) :
                    input == Input::Velocity  ? (negative_axis ? 0.2 : -0.2) :
                    input == Input::Friction  ? 0.2 :
                    input == Input::Stiffness ? 10 :
                                                1e12;
    Engine      engine{"cuda",
                  fmt::format("{}input-{}-frames-{}-axis-{}-dhat-{}/",
                              AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE),
                              static_cast<int>(input),
                              frames,
                              negative_axis,
                              independent_dhat)};
    World       world{engine};
    const Vector3 normal = negative_axis ? Vector3{-1, 0, 0} : Vector3{0, 1, 0};
    const Vector3 tangent = negative_axis ? Vector3{0, 1, 0} : Vector3{1, 0, 0};
    const IndexT  normal_axis                   = negative_axis ? 0 : 1;
    const IndexT  tangent_axis                  = negative_axis ? 1 : 0;
    auto          config                        = Scene::default_config();
    config["gravity"]                           = Vector3(-9.8 * normal);
    config["dt"]                                = 0.02;
    config["contact"]["d_hat"]                  = 0.1;
    config["contact"]["d_hat_relative"]         = 0.0;
    config["contact"]["friction"]["enable"]     = friction;
    config["contact"]["eps_velocity"]           = 0.05;
    config["contact"]["eps_velocity_relative"]  = 0.0;
    config["sanity_check"]["enable"]            = false;
    config["newton"]["semi_implicit"]["enable"] = 0;
    config["newton"]["velocity_tol"]            = 1e-9;
    config["newton"]["velocity_tol_relative"]   = 0.0;
    config["linear_system"]["tol_rate"]         = 1e-12;
    Scene scene{config};
    auto& parameters = scene.diff_sim().parameters();
    parameters.resize(1);
    view(parameters)[0] = p;
    const bool stiffness = input == Input::Stiffness || input == Input::ClampedStiffness;
    scene.contact_tabular().default_model(0.2, stiffness ? p : 1e5);
    if(input == Input::Friction)
        scene.contact_tabular().contact_models().create<IndexT>("diff/friction_rate", 0);
    if(stiffness)
        scene.contact_tabular().contact_models().create<IndexT>("diff/resistance", 0);
    // Only the second vertex contacts the plane, exercising contact/vertex indexing.
    vector<Vector3> points{Vector3(0.25 * normal), Vector3(0.03 * normal)};
    auto            mesh = pointcloud(points);
    label_surface(mesh);
    constitution::Particle{}.apply_to(mesh, 1, 0.0);
    view(*mesh.vertices().find<IndexT>(builtin::is_fixed))[0] = 1;
    view(*mesh.vertices().find<Vector3>(builtin::velocity))[1] = tangent - 0.2 * normal;
    if(independent_dhat)
        mesh.meta().create<Float>(builtin::d_hat, 0.08);
    auto rest = mesh;
    if(input == Input::Position || input == Input::Velocity)
    {
        auto indices = mesh.vertices().create<Vector3i>(
            input == Input::Position ? "diff/position" : "diff/velocity",
            -Vector3i::Ones());
        view(*indices)[1](normal_axis) = 0;
    }
    auto object                = scene.objects().create("particles");
    auto [geometry, rest_slot] = object->geometries().create(mesh, rest);
    object->geometries().create(ground(0.0, normal));
    world.init(scene);
    REQUIRE(world.is_valid());
    world.dump();
    auto recorder = world.features().find<diff_sim::EnableGradFeature>();
    auto adjoint  = world.features().find<diff_sim::AdjointMethodFeature>();
    auto update   = world.features().find<diff_sim::UpdateParameterFeature>();
    REQUIRE(recorder);
    REQUIRE(adjoint);
    REQUIRE(update);
    const auto offset =
        geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0]
        + 3 + (friction ? tangent_axis : normal_axis);
    auto forward = [&](Float value, bool record)
    {
        world.recover(0);
        vector<Float> parameters{value};
        update->update(host(span<Float>{parameters}));
        if(record)
            recorder->with_grad();
        else
            recorder->no_grad();
        for(SizeT frame = 1; frame <= frames; ++frame)
        {
            world.advance();
            REQUIRE(world.is_valid());
            REQUIRE(world.frame() == frame);
            REQUIRE(engine.frame_stats().at("converged").get<bool>());
            vector<IndexT> indices;
            if(frame == frames)
                indices = {offset};
            adjoint->select_dofs(frame, host(span<IndexT>{indices}));
        }
        vector<Float> output(1);
        adjoint->receive_dofs(host(span<Float>{output}));
        return output[0];
    };
    const auto    baseline = forward(p, true);
    vector<Float> seed{1}, gradient(1);
    adjoint->compute_dLdP(host(span<Float>{gradient}), host(span<Float>{seed}));
    for(Float scale : {1.0, 0.3})
    {
        const Float h = (input == Input::Position         ? 1e-5 :
                         input == Input::ClampedStiffness ? 1e6 :
                                                            1e-4)
                        * scale;
        const Float fd = (forward(p - 2 * h, false) - 8 * forward(p - h, false)
                          + 8 * forward(p + h, false) - forward(p + 2 * h, false))
                         / (12 * h);
        INFO("input=" << static_cast<int>(input) << ", frames=" << frames
                      << ", negative_axis=" << negative_axis << ", dhat=" << independent_dhat
                      << ", analytic=" << gradient[0] << ", FD=" << fd);
        CHECK(std::isfinite(gradient[0]));
        CHECK(std::abs(gradient[0] - fd) < 1e-8 + 2e-5 * std::abs(fd));
        if(input == Input::ClampedStiffness)
            CHECK(gradient[0] == 0);
    }
    if(friction && frames >= 2)
        CHECK(baseline < frames * 0.02 - 1e-7);
}
}  // namespace

TEST_CASE("friction_parameters_and_initial_inputs_match_forward_contact_settings",
          "[diff][fd][friction][gpu]")
{
    for(bool negative_axis : {false, true})
    {
        for(Input input : {Input::Position, Input::Velocity})
            for(SizeT frames : {SizeT{1}, SizeT{2}, SizeT{3}})
                check_boundary(input, frames, negative_axis, false);
        check_boundary(Input::Friction, 2, negative_axis, false);
        check_boundary(Input::Friction, 2, negative_axis, true);
        check_boundary(Input::Stiffness, 2, negative_axis, true);
        check_boundary(Input::ClampedStiffness, 2, negative_axis, true);
    }
}

TEST_CASE("normal_resistance_matches_perturbed_plane_contact", "[diff][fd][normal][gpu]")
{
    for(bool negative_axis : {false, true})
    {
        check_boundary(Input::Stiffness, 2, negative_axis, true, false);
        check_boundary(Input::ClampedStiffness, 2, negative_axis, true, false);
    }
}

TEST_CASE("differentiation_rejects_adaptive_kappa_and_time_step_changes", "[diff][contract][gpu]")
{
    using namespace core;
    using namespace geometry;
    for(bool adaptive : {false, true})
    {
        Engine engine{"cuda",
                      fmt::format("{}adaptive-{}/",
                                  AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE),
                                  adaptive)};
        World  world{engine};
        auto   config                    = Scene::default_config();
        config["sanity_check"]["enable"] = false;
        Scene scene{config};
        scene.diff_sim().parameters().resize(0);
        scene.contact_tabular().default_model(0.2, adaptive ? -1 : 1e5);
        vector<Vector3> points{Vector3{0, 1, 0}};
        auto            mesh = pointcloud(points);
        label_surface(mesh);
        constitution::Particle{}.apply_to(mesh);
        auto object = scene.objects().create("particle");
        object->geometries().create(mesh);
        object->geometries().create(ground(0));
        bool rejected = false;
        try
        {
            world.init(scene);
        }
        catch(const std::exception&)
        {
            rejected = true;
        }
        if(adaptive)
        {
            CHECK((rejected || !world.is_valid()));
            continue;
        }
        REQUIRE(!rejected);
        REQUIRE(world.is_valid());
        view(*scene.config().find<Float>("dt"))[0] = 0.03;
        try
        {
            world.advance();
        }
        catch(const std::exception&)
        {
            rejected = true;
        }
        CHECK((rejected || !world.is_valid()));
        CHECK(world.frame() == 0);
    }
}
