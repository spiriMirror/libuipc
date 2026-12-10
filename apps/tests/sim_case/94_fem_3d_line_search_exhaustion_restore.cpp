#include <app/app.h>
#include <uipc/uipc.h>
#include <uipc/constitution/stable_neo_hookean.h>

// Regression test for issue #520: when the backtracking line search cannot
// find E(alpha) <= E0 within its budget, the IPC pipeline must not commit the
// last rejected trial (whose energy is above E0) as the frame's state — the
// invariant advance_al.cu already enforces.
//
// A 12-tet column is dropped 21.2 m onto the implicit ground with
// line_search/max_iter = 1. The impact frame (208: the analytic free-fall
// contact time sqrt(2h/g)/dt) and every frame after it exhaust the budget
// deterministically. An exhausted frame must keep its last accepted state and
// make no progress, so the retrieved positions freeze bit-exactly at the
// impact boundary. Before the fix every exhausted frame committed its
// rejected trial instead, and the state kept changing frame after frame.
//
// strict_mode stays off on purpose: a strict abort invalidates the world and
// World::retrieve() is gated on validity, so the committed state is only
// observable through the frames the engine still commits on the warn path.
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
        static const Vector3  corners[8] = {Vector3{0, 0, 0}, Vector3{1, 0, 0},
                                            Vector3{1, 1, 0}, Vector3{0, 1, 0},
                                            Vector3{0, 0, 1}, Vector3{1, 0, 1},
                                            Vector3{1, 1, 1}, Vector3{0, 1, 1}};
        static const Vector4i tets[6] = {Vector4i{0, 1, 2, 6}, Vector4i{0, 2, 3, 6},
                                         Vector4i{0, 3, 7, 6}, Vector4i{0, 7, 4, 6},
                                         Vector4i{0, 4, 5, 6}, Vector4i{0, 5, 1, 6}};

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

    // Frames 1..207 are free fall; from the impact frame on, the frozen state
    // is re-committed every frame. The comparison window starts two frames
    // past the analytic impact frame.
    vector<Vector3> frozen;
    while(world.frame() < 240)
    {
        world.advance();
        REQUIRE(world.is_valid());
        world.retrieve();

        auto* sc = geo_slot->geometry().as<SimplicialComplex>();
        REQUIRE(sc);
        auto pos = sc->positions().view();

        if(world.frame() == 210)
        {
            frozen.clear();
            for(auto& p : pos)
                frozen.push_back(p);
        }
        else if(world.frame() > 210)
        {
            REQUIRE(pos.size() == frozen.size());
            for(SizeT i = 0; i < pos.size(); ++i)
            {
                REQUIRE(std::isfinite(pos[i].x()));
                REQUIRE(std::isfinite(pos[i].y()));
                REQUIRE(std::isfinite(pos[i].z()));
                // an exhausted line search must not move the committed
                // state: every post-impact frame re-commits the same
                // positions instead of ratcheting through rejected trials
                REQUIRE(pos[i].x() == frozen[i].x());
                REQUIRE(pos[i].y() == frozen[i].y());
                REQUIRE(pos[i].z() == frozen[i].z());
            }
        }
    }

    // the column must have fallen into the ground contact band before it
    // froze: it started at min_y = 20, the ground plane sits at y = -1.2
    REQUIRE(frozen.size() == 12);
    Float min_y = std::numeric_limits<Float>::max();
    for(auto& p : frozen)
        min_y = std::min(min_y, p.y());
    REQUIRE(min_y < -1.15);
    REQUIRE(min_y > -1.21);
}
