#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/diff_sim/parameter_collection.h>

TEST_CASE("differentiable_bindings_are_immutable_after_initialization", "[scene][diff]")
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;
    Engine engine{"none", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE)};
    World  world{engine};
    Scene  scene;
    auto&  parameters = scene.diff_sim().parameters();
    parameters.resize(2);
    view(parameters)[0] = 2;
    view(parameters)[1] = 3;
    vector<Vector3> points{Vector3{0, 0, 0}};
    auto            mesh = pointcloud(points);
    // A namespace containing "diff/" below its root is ordinary scene data.
    mesh.vertices().create<Float>("diagnostics/diff/error", 1.25);
    mesh.vertices().create<Vector3i>("diff/position", Vector3i{0, -1, -1});
    auto [geometry, rest] = scene.objects().create("point")->geometries().create(mesh);
    world.init(scene);
    REQUIRE(world.is_valid());
    CHECK(geometry->geometry().vertices().find<Float>("diagnostics/diff/error")->view()[0]
          == 1.25);
    CHECK(geometry->geometry().positions().view()[0].x() == 2);
    REQUIRE_THROWS(parameters.resize(3));
    view(parameters)[0] = 4;
    parameters.broadcast();
    CHECK(geometry->geometry().positions().view()[0].x() == 4);
    auto indices = geometry->geometry().vertices().find<Vector3i>("diff/position");
    view(*indices)[0](0) = 1;
    view(parameters)[0]  = 5;
    REQUIRE_THROWS(parameters.broadcast());
    CHECK(geometry->geometry().positions().view()[0].x() == 4);
    view(*indices)[0](0) = 0;
    REQUIRE_NOTHROW(parameters.broadcast());
    CHECK(geometry->geometry().positions().view()[0].x() == 5);
    view(*indices)[0](0) = 100;
    REQUIRE_THROWS(parameters.broadcast());
}

TEST_CASE("rejected_differentiable_binding_invalidates_the_world", "[scene][diff]")
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;
    Engine engine{"none", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE)};
    World  world{engine};
    Scene  scene;
    scene.diff_sim().parameters().resize(1);
    vector<Vector3> points{Vector3::Zero()};
    auto            mesh = pointcloud(points);
    mesh.vertices().create<IndexT>("diff/unbound_parameter", 0);
    scene.objects().create("point")->geometries().create(mesh);
    REQUIRE_THROWS_AS(world.init(scene), uipc::Exception);
    CHECK_FALSE(world.is_valid());
    CHECK_FALSE(world.dump());
}
