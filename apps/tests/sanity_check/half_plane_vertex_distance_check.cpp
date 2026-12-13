#include <catch2/catch_all.hpp>
#include <app/asset_dir.h>
#include <app/require_log.h>
#include <uipc/uipc.h>
#include <uipc/constitution/particle.h>
#include <filesystem>
#include <fstream>


TEST_CASE("Sanity checks preserve geometry owners across object deletion", "[init_surface]")
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;

    Engine engine{"none", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE)};
    World  world{engine};
    Scene  scene{Scene::default_config()};
    auto   first  = scene.objects().create("first");
    auto   floor  = scene.objects().create("floor");
    auto   middle = scene.objects().create("middle");
    auto   body   = scene.objects().create("particle");
    floor->geometries().create(ground(-1.0));
    vector<Vector3> points{Vector3::Zero()};
    auto            mesh = pointcloud(points);
    label_surface(mesh);
    constitution::Particle{}.apply_to(mesh, 1000.0, 0.001);
    body->geometries().create(mesh);
    scene.objects().destroy(first->id());
    scene.objects().destroy(middle->id());

    REQUIRE_NOTHROW(world.init(scene));
    REQUIRE(world.is_valid());
}

void test_half_plane_vertex_distance_check(std::string_view backend,
                                           std::string_view name,
                                           std::string_view mesh)
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;
    using namespace uipc::constitution;

    std::string tetmesh_dir{AssetDir::tetmesh_path()};
    auto        this_output_path =
        AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE) + fmt::format("/{}", name);

    Engine engine{backend, this_output_path};
    World  world{engine};

    auto config                    = Scene::default_config();
    config["sanity_check"]["mode"] = "quiet";
    Scene scene{config};

    auto object = scene.objects().create("meshes");

    SimplicialComplexIO io;
    auto                m = io.read(fmt::format("{}", mesh));
    label_surface(m);

    if(m.dim() == 3)
        label_triangle_orient(m);
    object->geometries().create(m);

    auto Vs = m.positions().view();

    Vector3 mid = Vector3::Zero();
    for(auto& v : Vs)
        mid += v;
    mid /= Vs.size();

    auto g = ground(mid.y());
    object->geometries().create(g);

    auto g1 = halfplane(mid, Vector3::UnitX());
    object->geometries().create(g1);

    REQUIRE_HAS_ERROR(world.init(scene));
    REQUIRE(!world.is_valid());

    {
        auto& msg  = world.sanity_checker().errors().at(2);
        auto& mesh = msg->geometries().at("close_mesh");

        SimplicialComplexIO io;
        io.write(fmt::format("{}/{}.obj", this_output_path, name),
                 *mesh->as<SimplicialComplex>());
    }
}


TEST_CASE("half_plane_vertex_distance", "[init_surface]")
{
    using namespace uipc;
    auto tetmesh_dir = AssetDir::tetmesh_path();
    auto trimesh_dir = AssetDir::trimesh_path();

    auto run_all = [&](std::string_view backend)
    {
        {
            auto name = "cube.obj";
            auto path = fmt::format("{}/{}", trimesh_dir, name);
            test_half_plane_vertex_distance_check(backend, name, path);
        }

        {
            auto name = "tet.msh";
            auto path = fmt::format("{}/{}", tetmesh_dir, name);
            test_half_plane_vertex_distance_check(backend, name, path);
        }

        {
            auto name = "bunny0.msh";
            auto path = fmt::format("{}/{}", tetmesh_dir, name);
            test_half_plane_vertex_distance_check(backend, name, path);
        }

        {
            auto name = "link.msh";
            auto path = fmt::format("{}/{}", tetmesh_dir, name);
            test_half_plane_vertex_distance_check(backend, name, path);
        }

        {
            auto name = "ball.msh";
            auto path = fmt::format("{}/{}", tetmesh_dir, name);
            test_half_plane_vertex_distance_check(backend, name, path);
        }
    };

    SECTION("none")
    {
        run_all("none");
    }
#if UIPC_TEST_WITH_CUDA_BACKEND
    SECTION("cuda")
    {
        run_all("cuda");
    }
#endif
}
