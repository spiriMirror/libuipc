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
backend::BufferView host_view(span<T> values)
{
    return {reinterpret_cast<backend::HandleT>(values.data()),
            0,
            values.size(),
            sizeof(T),
            sizeof(T),
            builtin::none};
}
}  // namespace

TEST_CASE("frame_adjoint_free_particles_and_duplicate_outputs", "[diff][gpu]")
{
    using namespace uipc::core;
    using namespace uipc::geometry;
    using namespace uipc::constitution;
    for(SizeT frames : {SizeT{1}, SizeT{3}})
    {
        const auto output = fmt::format(
            "{}frames-{}/", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE), frames);
        Engine      engine{"cuda", output};
        World       world{engine};
        auto        config                  = Scene::default_config();
        const Float dt                      = 0.02;
        config["dt"]                        = dt;
        config["gravity"]                   = Vector3{0, 0, 0};
        config["contact"]["enable"]         = false;
        config["sanity_check"]["enable"]    = false;
        config["linear_system"]["tol_rate"] = 1e-12;
        Scene scene{config};
        REQUIRE(scene.config().find<Vector3>("gravity")->view()[0].norm() == 0);
        auto& parameters = scene.diff_sim().parameters();
        parameters.resize(2);
        view(parameters)[0]    = 0.7;
        view(parameters)[1]    = -0.1;
        auto            object = scene.objects().create("particles");
        vector<Vector3> points{Vector3{0, 0, 0}, Vector3{1, 0, 0}};
        auto            mesh = pointcloud(points);
        label_surface(mesh);
        Particle{}.apply_to(mesh, 1, 0.0);
        auto velocities      = mesh.vertices().find<Vector3>(builtin::velocity);
        view(*velocities)[0] = Vector3{0.7, -0.1, 0};
        auto indices =
            mesh.vertices().create<Vector3i>("diff/velocity", -Vector3i::Ones());
        view(*indices)[0] = Vector3i{0, 1, -1};
        auto fixed        = mesh.vertices().find<IndexT>(builtin::is_fixed);
        if(!fixed)
            fixed = mesh.vertices().create<IndexT>(builtin::is_fixed, 0);
        view(*fixed)[1]       = 1;
        auto [geometry, rest] = object->geometries().create(mesh);
        world.init(scene);
        REQUIRE(world.is_valid());
        auto adjoint = world.features().find<diff_sim::AdjointMethodFeature>();
        auto recording = world.features().find<diff_sim::EnableGradFeature>();
        REQUIRE(adjoint);
        REQUIRE(recording);
        recording->with_grad();
        const auto offset =
            geometry->geometry().meta().find<IndexT>(builtin::dof_offset)->view()[0];
        vector<IndexT> selected;
        for(SizeT frame = 1; frame <= frames; ++frame)
        {
            world.advance();
            REQUIRE(world.is_valid());
            REQUIRE(world.frame() == frame);
            selected.clear();
            if(frame == frames)
                selected = {offset, offset, offset + 1, offset + 3};
            adjoint->select_dofs(frame, host_view(span<IndexT>{selected}));
        }
        vector<Float> outputs(4);
        adjoint->receive_dofs(host_view(span<Float>{outputs}));
        CHECK(std::abs(outputs[0] - 0.7 * dt * frames) < 1e-10);
        CHECK(std::abs(outputs[2] + 0.1 * dt * frames) < 1e-10);
        CHECK(outputs[3] == 1);
        vector<Float> seed{1, 2, 4, 5};
        vector<Float> gradient(2);
        adjoint->compute_dLdP(host_view(span<Float>{gradient}),
                              host_view(span<Float>{seed}));
        INFO("trajectory length=" << frames);
        CHECK(std::abs(gradient[0] - 3 * dt * frames) < 1e-10);
        CHECK(std::abs(gradient[1] - 4 * dt * frames) < 1e-10);
        CHECK(world.frame() == frames);
    }
}
