#include <catch2/catch_all.hpp>
#include <uipc/uipc.h>
#include <algorithm>
#include <limits>

TEST_CASE("scene_config_schema_and_validation", "[scene][config]")
{
    using namespace uipc;
    using namespace uipc::core;

    const auto  schema  = Scene::config_schema();
    const auto& entries = schema.at("entries");

    REQUIRE(schema.at("schemaVersion") == 1);
    REQUIRE(schema.at("strictUnknownKeys") == true);
    REQUIRE(entries.size() == 54);
    REQUIRE(entries.at("diff_sim/linear_system/tol_rate").at("default").get<Float>()
            == Catch::Approx(1e-14));
    REQUIRE(entries.at("diff_sim/linear_system/max_iter").at("default").get<IndexT>() == 30000);
    REQUIRE(entries.at("diff_sim/linear_system/use_cuda_graph").at("default").get<IndexT>()
            == 2);
    REQUIRE(entries.at("diff_sim/linear_system/use_cuda_graph").at("enum")
            == Json::array({0, 1, 2}));
    REQUIRE(entries.at("dt").at("default").get<Float>() == Catch::Approx(0.01));
    REQUIRE(entries.at("dt").at("unit") == "s");
    REQUIRE(entries.at("gravity").at("componentCount") == 3);
    REQUIRE(entries.at("newton/semi_implicit/enable").at("default").get<IndexT>() == 1);
    REQUIRE(entries.at("newton/semi_implicit/K_min").at("default").get<IndexT>() == 6);
    REQUIRE(entries.at("newton/use_adaptive_tol").at("status") == "reserved");
    REQUIRE(entries.at("line_search/cubic_refinement").at("default").get<IndexT>() == 0);
    REQUIRE(entries.at("linear_system/keep_preconditioner").at("default").get<IndexT>() == 0);
    REQUIRE(entries.at("newton/use_adaptive_tol").at("const") == 0);
    REQUIRE(entries.at("sanity_check/mode").at("enum") == Json::array({"normal", "quiet"}));
    REQUIRE(entries.at("contact/friction_model").at("default") == "ipc_friction");
    REQUIRE(entries.at("contact/friction_model").at("enum")
            == Json::array({"ipc_friction", "al_friction"}));
    REQUIRE(entries.at("contact/al-ipc/mu_scale_mode").at("default") == "per_vertex");
    REQUIRE(entries.at("contact/al-ipc/mu_scale_mode").at("enum")
            == Json::array({"diag_norm", "per_vertex"}));
    REQUIRE(entries.at("contact/al-ipc/mu_scale_diag_norm").at("default").get<Float>()
            == Catch::Approx(0.1));

    const auto& collision          = entries.at("collision_detection/method");
    const auto& methods            = collision.at("enum");
    const auto& conditional_values = collision.at("conditionalValues");
    const bool legacy_collision_built = conditional_values.at("enabled").get<bool>();
    REQUIRE(methods.front() == "info_stackless_bvh");
    REQUIRE(conditional_values.at("backend") == "cuda");
    REQUIRE(conditional_values.at("buildOption") == "UIPC_WITH_CUDA_LEGACY_COLLISION");
    for(const auto& legacy_method : conditional_values.at("values"))
    {
        const bool listed = std::ranges::find(methods, legacy_method) != methods.end();
        REQUIRE(listed == legacy_collision_built);
    }

    for(auto&& [name, entry] : entries.items())
    {
        CAPTURE(name);
        REQUIRE(entry.contains("default"));
        REQUIRE(entry.contains("type"));
        REQUIRE(entry.contains("storageType"));
        REQUIRE(entry.contains("description"));
        REQUIRE(entry.contains("consumers"));
        REQUIRE(entry.contains("lifecycle"));
        REQUIRE(entry.contains("status"));
    }

    SECTION("constructor constraints")
    {
        auto config  = Scene::default_config();
        config["dt"] = 0.0;
        REQUIRE_THROWS(Scene{config});

        config                       = Scene::default_config();
        config["integrator"]["type"] = "rk4";
        REQUIRE_THROWS(Scene{config});

        config                               = Scene::default_config();
        config["newton"]["use_adaptive_tol"] = 1;
        REQUIRE_THROWS(Scene{config});

        config                              = Scene::default_config();
        config["contact"]["friction_model"] = "unknown_friction";
        REQUIRE_THROWS(Scene{config});

        config                                       = Scene::default_config();
        config["contact"]["al-ipc"]["mu_scale_mode"] = "unknown";
        REQUIRE_THROWS(Scene{config});

        config                                  = Scene::default_config();
        config["collision_detection"]["method"] = "linear_bvh";
        if(legacy_collision_built)
            REQUIRE_NOTHROW(Scene{config});
        else
            REQUIRE_THROWS(Scene{config});

        config                                      = Scene::default_config();
        config["contact"]["adaptive"]["min_kappa"]  = 2.0e9;
        config["contact"]["adaptive"]["init_kappa"] = 1.0e9;
        REQUIRE_THROWS(Scene{config});
    }

    SECTION("JSON input is checked before narrowing or falling back to defaults")
    {
        Json config                         = Json::object();
        config["extras/strict_mode/enable"] = 1;
        REQUIRE_THROWS(Scene{config});
        config                                    = Json::object();
        config["extras"]["strict_mode"]["enable"] = true;
        config["gravity"]                         = Vector3{1.0, 2.0, 3.0};
        Scene scene{config};
        REQUIRE(scene.config().find<IndexT>("extras/strict_mode/enable")->view()[0] == 1);
        config["newton"]["max_iter"] = std::numeric_limits<std::uint64_t>::max();
        REQUIRE_THROWS(Scene{config});
        config["newton"]["max_iter"] = 1.7;
        REQUIRE_THROWS(Scene{config});
        config["newton"]["max_iter"] = 10;
        config["gravity"]            = Json::array({1.0, 2.0, 3.0});
        REQUIRE_THROWS(Scene{config});
    }

    SECTION("adjoint solver options validate independently")
    {
        const auto defaults = Scene::default_config();
        auto       config   = defaults;
        config["diff_sim"]["linear_system"]["tol_rate"]       = 1e-10;
        config["diff_sim"]["linear_system"]["max_iter"]       = 2000;
        config["diff_sim"]["linear_system"]["use_cuda_graph"] = 0;
        Scene scene{config};
        REQUIRE(scene.config().find<Float>("linear_system/tol_rate")->view()[0]
                == defaults["linear_system"]["tol_rate"].get<Float>());
        for(Float tolerance : {0.0, 1.0})
        {
            config                                          = defaults;
            config["diff_sim"]["linear_system"]["tol_rate"] = tolerance;
            REQUIRE_THROWS(Scene{config});
        }
        config                                          = defaults;
        config["diff_sim"]["linear_system"]["max_iter"] = 0;
        REQUIRE_THROWS(Scene{config});
        config                                                = defaults;
        config["diff_sim"]["linear_system"]["use_cuda_graph"] = 3;
        REQUIRE_THROWS(Scene{config});
    }

    SECTION("mutable config is revalidated")
    {
        Scene scene;
        auto  dt = scene.config().find<Float>("dt");
        REQUIRE(dt);
        view(*dt)[0] = -1.0;
        REQUIRE_THROWS(scene.validate_config());
    }
}

TEST_CASE("tabular_extension_configs_are_not_silently_ignored", "[scene][config]")
{
    using namespace uipc;
    using namespace uipc::core;

    Scene scene;

    auto& contact   = scene.contact_tabular();
    auto  contact_a = contact.create("a");
    auto  contact_b = contact.create("b");
    REQUIRE_THROWS(
        contact.insert(contact_a, contact_b, 0.5, 1.0e8, true, Json{{"ignored", 1}}));
    REQUIRE_THROWS(contact.default_model(0.5, 1.0e8, true, Json{{"ignored", 1}}));
    REQUIRE_THROWS(contact.default_model(-0.5, 1.0e8));
    REQUIRE_THROWS(contact.insert(
        contact_a, contact_b, 0.0, std::numeric_limits<Float>::infinity()));
    REQUIRE_FALSE(contact.default_model_is_user_set());
    REQUIRE_NOTHROW(contact.insert(contact_a, contact_b, 0.0, -1.0));

    auto& subscene   = scene.subscene_tabular();
    auto  subscene_a = subscene.create("a");
    auto  subscene_b = subscene.create("b");
    REQUIRE_THROWS(subscene.insert(subscene_a, subscene_b, true, Json{{"ignored", 1}}));
}
