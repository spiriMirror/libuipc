#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/constitution/stable_neo_hookean.h>

// Drop the 12-tet column from issue #520 with one trial per Newton iteration.
// Even in strict IPC, exhausting the line search keeps the last trial and
// lets Newton continue from it. Detect the event from the solver statistics
// because the exact iteration and impact frame can vary.
TEST_CASE("94_fem_3d_line_search_exhaustion_continue", "[fem]")
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;
    using namespace uipc::constitution;

    std::string this_output_path =
        fmt::format("{}ipc/", AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE));

    Engine engine{"cuda", this_output_path};
    World  world{engine};

    constexpr Float initial_y                   = 20.0;
    constexpr Float ground_y                    = -1.2;
    constexpr Float d_hat                       = 1e-3;
    auto            config                      = test::Scene::default_config();
    config["gravity"]                           = Vector3{0, -9.8, 0};
    config["dt"]                                = 0.01;
    config["contact"]["enable"]                 = true;
    config["contact"]["friction"]["enable"]     = false;
    config["contact"]["constitution"]           = "ipc";
    config["contact"]["d_hat"]                  = d_hat;
    config["line_search"]["max_iter"]           = 1;
    config["newton"]["semi_implicit"]["enable"] = 0;
    config["extras"]["strict_mode"]["enable"]   = 1;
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
        Vector3 lift{0, initial_y, 0};
        for(auto& v : Vs)
            v += lift;

        auto mesh = tetmesh(Vs, Ts);

        label_surface(mesh);
        label_triangle_orient(mesh);

        snh.apply_to(mesh, ElasticModuli::youngs_poisson(100.0_kPa, 0.3), 1e3);
        default_element.apply_to(mesh);

        auto [slot, rest_slot] = object->geometries().create(mesh);
        geo_slot               = slot;

        auto g = ground(ground_y);
        object->geometries().create(g);
    }

    world.init(scene);
    REQUIRE(world.is_valid());

    Float previous_min_y       = initial_y;
    bool  saw_exhaustion       = false;
    bool  continued_at_contact = false;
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

        Float min_y = std::numeric_limits<Float>::max();
        for(const auto& p : pos)
        {
            REQUIRE(p.allFinite());
            min_y = std::min(min_y, p.y());
        }

        const auto stats = engine.frame_stats();
        REQUIRE(stats.at("completed").get<bool>());
        if(stats.at("hit_line_search_limit").get<bool>())
        {
            saw_exhaustion = true;
            // With semi-implicit termination disabled, a trial at tolerance
            // exits before exhaustion. Convergence in this same frame thus
            // requires another Newton iteration after the exhausted search.
            if(stats.at("converged").get<bool>() && min_y < ground_y + d_hat
               && std::abs(min_y - previous_min_y) > 1e-8)
            {
                REQUIRE(min_y > ground_y);
                REQUIRE(stats.at("newton_iterations").get<IndexT>() > 1);
                REQUIRE(stats.at("line_search_trials").get<IndexT>() > 1);
                REQUIRE(stats.at("last_line_search_alpha").get<Float>() > 0.0);
                continued_at_contact = true;
            }
        }
        previous_min_y = min_y;
    }
    REQUIRE(saw_exhaustion);
    REQUIRE(continued_at_contact);
}
