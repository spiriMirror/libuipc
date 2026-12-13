#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/constitution/stable_neo_hookean.h>

// Regression for issue #520. An exhausted IPC line search must restore the
// last accepted Newton state before the engine updates velocities.
//
// A 12-tet column is dropped 21.2 m onto the implicit ground with
// line_search/max_iter = 1. Impact occurs around frame 208. If earlier
// Newton iterations in a frame succeeded, those steps must be retained.
// When the first iteration fails, the previous frame gives an exact
// reference for the restored positions.
//
// Keep strict mode off so World::retrieve() can inspect the committed state.
TEST_CASE("94_fem_3d_line_search_exhaustion_restore", "[fem]")
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;
    using namespace uipc::constitution;

    std::string this_output_path =
        fmt::format("{}ipc/", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE));

    Engine engine{"cuda", this_output_path};
    World  world{engine};

    auto config                                 = test::Scene::default_config();
    config["gravity"]                           = Vector3{0, -9.8, 0};
    config["dt"]                                = 0.01;
    config["contact"]["enable"]                 = true;
    config["contact"]["friction"]["enable"]     = false;
    config["contact"]["constitution"]           = "ipc";
    config["contact"]["d_hat"]                  = 1e-3;
    config["line_search"]["max_iter"]           = 1;
    config["newton"]["semi_implicit"]["enable"] = 0;
    config["extras"]["strict_mode"]["enable"]   = 0;
    test::Scene::dump_config(config, this_output_path);

    Scene                    scene{config};
    S<SimplicialComplexSlot> geo_slot;
    {
        StableNeoHookean snh;
        scene.contact_tabular().default_model(0.0, 1.0_GPa);
        auto default_element = scene.contact_tabular().default_element();

        auto object = scene.objects().create("column");

        // two stacked unit cubes, six tets per cube sharing the main
        // diagonal (same construction as the minimal reproducer for #520)
        auto vid = [](int i, int j, int k) { return (i * 3 + j) * 2 + k; };
        static const Vector3  corners[8] = {Vector3{0, 0, 0},
                                            Vector3{1, 0, 0},
                                            Vector3{1, 1, 0},
                                            Vector3{0, 1, 0},
                                            Vector3{0, 0, 1},
                                            Vector3{1, 0, 1},
                                            Vector3{1, 1, 1},
                                            Vector3{0, 1, 1}};
        static const Vector4i tets[6]    = {Vector4i{0, 1, 2, 6},
                                            Vector4i{0, 2, 3, 6},
                                            Vector4i{0, 3, 7, 6},
                                            Vector4i{0, 7, 4, 6},
                                            Vector4i{0, 4, 5, 6},
                                            Vector4i{0, 5, 1, 6}};

        vector<Vector3>  Vs;
        vector<Vector4i> Ts;
        for(int i = 0; i <= 1; ++i)
            for(int j = 0; j <= 2; ++j)
                for(int k = 0; k <= 1; ++k)
                    Vs.push_back(Vector3{Float(i), Float(j), Float(k)});
        for(int ci = 0; ci < 1; ++ci)
            for(int cj = 0; cj < 2; ++cj)
                for(int ck = 0; ck < 1; ++ck)
                    for(const auto& t : tets)
                    {
                        Vector4i gt;
                        for(int c = 0; c < 4; ++c)
                            gt[c] = vid(ci + int(corners[t[c]].x()),
                                        cj + int(corners[t[c]].y()),
                                        ck + int(corners[t[c]].z()));
                        Eigen::Matrix3d m;
                        m.col(0) = Vs[gt[1]] - Vs[gt[0]];
                        m.col(1) = Vs[gt[2]] - Vs[gt[0]];
                        m.col(2) = Vs[gt[3]] - Vs[gt[0]];
                        if(m.determinant() < 0.0)
                            std::swap(gt[1], gt[2]);
                        Ts.push_back(gt);
                    }

        // bottom face at y = 20, ground plane at y = -1.2: a 21.2 m drop
        Vector3 lift{0, 20.0, 0};
        for(auto& v : Vs)
            v += lift;

        auto mesh = tetmesh(Vs, Ts);

        label_surface(mesh);
        label_triangle_orient(mesh);

        snh.apply_to(mesh, ElasticModuli::youngs_poisson(100.0_kPa, 0.3), 1e3);
        default_element.apply_to(mesh);

        auto [slot, rest_slot] = object->geometries().create(mesh);
        geo_slot               = slot;

        auto g = ground(-1.2);
        object->geometries().create(g);
    }

    world.init(scene);
    REQUIRE(world.is_valid());

    vector<Vector3> previous;
    bool            checked_rollback = false;
    for(SizeT frame = 1; frame <= 240; ++frame)
    {
        CAPTURE(frame);
        world.advance();
        REQUIRE(world.is_valid());
        world.retrieve();
        REQUIRE(world.frame() == frame);

        auto* sc = geo_slot->geometry().as<SimplicialComplex>();
        REQUIRE(sc);
        auto pos = sc->positions().view();
        REQUIRE(pos.size() == 12);

        const auto stats = engine.frame_stats();
        if(stats.at("hit_line_search_limit").get<bool>())
        {
            REQUIRE(stats.at("completed").get<bool>());
            REQUIRE_FALSE(stats.at("converged").get<bool>());
            REQUIRE_FALSE(stats.at("hit_newton_limit").get<bool>());
            REQUIRE(stats.at("last_line_search_alpha").get<Float>() == 0.0);

            if(stats.at("newton_iterations").get<IndexT>() == 1)
            {
                REQUIRE(stats.at("line_search_trials").get<IndexT>() == 1);
                REQUIRE(previous.size() == pos.size());
                Float min_y = std::numeric_limits<Float>::max();
                for(SizeT i = 0; i < pos.size(); ++i)
                {
                    REQUIRE(pos[i].allFinite());
                    REQUIRE(pos[i].x() == previous[i].x());
                    REQUIRE(pos[i].y() == previous[i].y());
                    REQUIRE(pos[i].z() == previous[i].z());
                    min_y = std::min(min_y, pos[i].y());
                }
                // Verify that the rollback occurred at the ground.
                REQUIRE(min_y < -1.15);
                REQUIRE(min_y > -1.21);
                checked_rollback = true;
            }
        }
        previous.assign(pos.begin(), pos.end());
    }
    REQUIRE(checked_rollback);
}
