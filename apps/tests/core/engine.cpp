#include <app/app.h>
#include <app/asset_dir.h>

#include <uipc/uipc.h>
#include <uipc/common/resident_thread.h>
#include <uipc/constitution/affine_body_constitution.h>
#include <uipc/backend/visitors/scene_visitor.h>
#include <uipc/core/i_engine.h>
#include <atomic>
#include <chrono>
#include <fstream>
#include <stdexcept>
#include <thread>

namespace
{
class CountingEngine final : public uipc::core::IEngine
{
  public:
    uipc::SizeT advance_count  = 0;
    uipc::SizeT sync_count     = 0;
    uipc::SizeT retrieve_count = 0;

  private:
    void do_init(uipc::core::internal::World&) override {}

    void do_advance() override
    {
        ++advance_count;
        ++m_frame;
    }

    void do_sync() override { ++sync_count; }

    void do_retrieve() override { ++retrieve_count; }

    uipc::SizeT get_frame() const override { return m_frame; }

    uipc::core::EngineStatusCollection& get_status() override
    {
        return m_status;
    }

    const uipc::core::FeatureCollection& get_features() const override
    {
        return m_features;
    }

    uipc::SizeT                        m_frame = 0;
    uipc::core::EngineStatusCollection m_status;
    uipc::core::FeatureCollection      m_features;
};
}  // namespace

void test_engine(std::string_view name)
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;
    using namespace uipc::core;
    using namespace uipc::constitution;
    namespace fs = std::filesystem;

    auto this_output_path = AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE);

    Engine engine{name, this_output_path};
    World  world{engine};

    auto config                      = Scene::default_config();
    config["sanity_check"]["enable"] = 0;
    Scene scene{config};

    AffineBodyConstitution abd;
    scene.constitution_tabular().insert(abd);

    auto& contact_tabular = scene.contact_tabular();
    auto  default_contact = contact_tabular.default_element();


    auto object = scene.objects().create("cube");

    SimplicialComplexIO io;
    auto mesh = io.read(fmt::format("{}cube.msh", AssetDir::tetmesh_path()));
    // create 5 instances of the mesh, share the underlying mesh
    mesh.instances().resize(5);

    // apply the default contact information to the geometry
    default_contact.apply_to(mesh);

    // apply the constitution to the geometry
    // all the instances will have the same constitution
    abd.apply_to(mesh, 1e8);

    // copy_from the mesh to the object
    // to create the geometry and the rest geometry for simulation
    auto [geo, rest_geo] = object->geometries().create(mesh);

    // initialize the world using the scene
    world.init(scene);
    REQUIRE(engine.frame_stats() == Json::object());

    //std::string output_path = fmt::format("{}/{}", this_output_path, name);

    //fs::exists(output_path) || fs::create_directories(output_path);

    //{
    //    std::ofstream f(fmt::format("{}/engine.json", output_path, name));
    //    f << engine.to_json().dump(4);
    //}

    //std::size_t total_frames = 1;

    //// main loop
    //while(world.frame() < total_frames)
    //{
    //    world.advance();
    //    world.retrieve();
    //}
}


TEST_CASE("engine", "[world]")
{
    test_engine("none");
}

TEST_CASE("retrieve synchronizes at most once per advance", "[world]")
{
    using namespace uipc;
    using namespace uipc::core;

    auto   output_path = AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE);
    auto   backend     = make_shared<CountingEngine>();
    Engine engine{"counting", backend, output_path};
    World  world{engine};

    auto config                      = Scene::default_config();
    config["sanity_check"]["enable"] = 0;
    Scene scene{config};
    world.init(scene);
    REQUIRE(engine.frame_stats() == Json::object());

    world.retrieve();
    world.retrieve();
    REQUIRE(backend->sync_count == 1);
    REQUIRE(backend->retrieve_count == 2);

    world.advance();
    world.retrieve();
    REQUIRE(backend->advance_count == 1);
    REQUIRE(backend->sync_count == 2);

    world.sync();
    world.retrieve();
    REQUIRE(backend->sync_count == 3);
    REQUIRE(backend->retrieve_count == 4);
}

TEST_CASE("none backend settles pending scene mutations on advance", "[world]")
{
    using namespace uipc;
    using namespace uipc::core;
    using namespace uipc::geometry;

    auto   output_path = AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE);
    Engine engine{"none", output_path};
    World  world{engine};

    auto config                      = Scene::default_config();
    config["sanity_check"]["enable"] = 0;
    Scene scene{config};
    world.init(scene);

    backend::SceneVisitor visitor{scene};
    REQUIRE(visitor.is_pending());

    std::vector<Vector3> positions = {Vector3::Zero()};
    auto                 mesh      = pointcloud(positions);
    auto                 object    = scene.objects().create("point");
    object->geometries().create(mesh);

    REQUIRE(visitor.geometries().empty());
    REQUIRE(visitor.pending_geometries().size() == 1);
    REQUIRE(visitor.pending_rest_geometries().size() == 1);

    world.advance();

    REQUIRE_FALSE(visitor.is_pending());
    REQUIRE(visitor.geometries().size() == 1);
    REQUIRE(visitor.rest_geometries().size() == 1);
    REQUIRE(visitor.pending_geometries().empty());
    REQUIRE(visitor.pending_rest_geometries().empty());

    scene.objects().destroy(object->id());
    REQUIRE(visitor.pending_destroy_ids().size() == 1);

    world.advance();

    REQUIRE(visitor.geometries().empty());
    REQUIRE(visitor.rest_geometries().empty());
    REQUIRE(visitor.pending_destroy_ids().empty());
}

namespace
{
class RecoverableFailingEngine final : public uipc::core::IEngine
{
  public:
    bool        fail_next_advance = false;
    bool        fail_next_sync    = false;
    bool        throw_on_recover  = false;
    uipc::SizeT sync_count        = 0;
    uipc::SizeT retrieve_count    = 0;
    uipc::SizeT dump_count        = 0;
    uipc::SizeT recovered_frame   = 0;

  private:
    void do_init(uipc::core::internal::World&) override {}

    void do_advance() override
    {
        if(fail_next_advance)
        {
            fail_next_advance = false;
            m_status.push_back(uipc::core::EngineStatus::error("simulated advance failure"));
            return;
        }
        ++m_frame;
    }

    void do_sync() override
    {
        ++sync_count;
        if(fail_next_sync)
        {
            fail_next_sync = false;
            m_status.push_back(uipc::core::EngineStatus::error("simulated sync failure"));
        }
    }

    void do_retrieve() override { ++retrieve_count; }
    bool do_dump() override
    {
        ++dump_count;
        return true;
    }

    bool do_recover(uipc::SizeT aim_frame) override
    {
        if(throw_on_recover)
            throw std::runtime_error("simulated recovery exception");
        if(aim_frame > m_frame)
            return false;
        m_frame         = aim_frame;
        recovered_frame = aim_frame;
        return true;
    }

    uipc::SizeT get_frame() const override { return m_frame; }
    uipc::core::EngineStatusCollection& get_status() override
    {
        return m_status;
    }
    const uipc::core::FeatureCollection& get_features() const override
    {
        return m_features;
    }

    uipc::SizeT                        m_frame = 0;
    uipc::core::EngineStatusCollection m_status;
    uipc::core::FeatureCollection      m_features;
};
}  // namespace

TEST_CASE("world_recover_after_failed_advance", "[core][engine]")
{
    using namespace uipc;
    using namespace uipc::core;

    auto   backend = uipc::make_shared<RecoverableFailingEngine>();
    auto   output  = AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE);
    Engine engine{"custom", backend, output};
    World  world{engine};

    auto config                      = Scene::default_config();
    config["sanity_check"]["enable"] = 0;
    Scene scene{config};
    world.init(scene);
    REQUIRE(world.is_valid());

    world.advance();
    REQUIRE(world.is_valid());
    REQUIRE(world.frame() == 1);
    REQUIRE(world.dump());

    backend->fail_next_advance = true;
    world.advance();
    REQUIRE_FALSE(world.is_valid());

    REQUIRE(world.recover(1));
    REQUIRE(world.is_valid());
    REQUIRE(world.frame() == 1);
    REQUIRE(backend->recovered_frame == 1);

    world.advance();
    REQUIRE(world.is_valid());
    REQUIRE(world.frame() == 2);
}

TEST_CASE("world rejects incomplete backend state until recovery", "[core][engine]")
{
    using namespace uipc;
    using namespace uipc::core;

    auto backend = uipc::make_shared<RecoverableFailingEngine>();
    Engine engine{"custom", backend, AssetDir::output_path(UIPC_RELATIVE_SOURCE_FILE)};
    World world{engine};
    auto  config                     = Scene::default_config();
    config["sanity_check"]["enable"] = 0;
    Scene scene{config};
    world.init(scene);
    engine.status().push_back(EngineStatus::warning("benign warning"));
    world.advance();
    REQUIRE(world.frame() == 1);

    SECTION("a feature reports an error outside a World operation")
    {
        engine.status().push_back(EngineStatus::error("failed to restore live state"));

        SECTION("advance")
        {
            world.advance();
        }
        SECTION("sync")
        {
            world.sync();
        }
        SECTION("retrieve")
        {
            world.retrieve();
        }
        SECTION("dump")
        {
            REQUIRE_FALSE(world.dump());
        }
        SECTION("recover directly")
        {
            REQUIRE_FALSE(world.is_valid());
            REQUIRE(world.frame() == 0);
        }
        SECTION("throwing recovery preserves the original diagnostics")
        {
            auto previous             = engine.status().to_json();
            backend->throw_on_recover = true;
            REQUIRE_THROWS_WITH(world.recover(1), "simulated recovery exception");
            backend->throw_on_recover = false;
            REQUIRE(engine.status().to_json() == previous);
        }
        SECTION("failed recovery restores the original diagnostics")
        {
            auto previous = engine.status().to_json();
            REQUIRE_FALSE(world.recover(2));
            REQUIRE(engine.status().to_json() == previous);
        }
        REQUIRE(backend->sync_count == 0);
    }
    SECTION("implicit sync fails before retrieve")
    {
        backend->fail_next_sync = true;
        world.retrieve();
        REQUIRE(backend->sync_count == 1);
    }

    REQUIRE_FALSE(world.is_valid());
    REQUIRE(backend->frame() == 1);
    REQUIRE(backend->retrieve_count == 0);
    REQUIRE(backend->dump_count == 0);
    const auto sync_count = backend->sync_count;
    REQUIRE(world.recover(1));
    REQUIRE(world.is_valid());
    REQUIRE_FALSE(engine.status().has_error());
    REQUIRE(world.frame() == 1);
    world.retrieve();
    REQUIRE(backend->sync_count == sync_count + 1);
    REQUIRE(backend->retrieve_count == 1);
}

TEST_CASE("resident_thread_ready_state_and_exception_safety", "[core][resident_thread]")
{
    uipc::ResidentThread worker;
    REQUIRE(worker.is_ready());

    std::atomic_bool gate{false};
    std::atomic_bool ran{false};
    REQUIRE(worker.post(
        [&]
        {
            while(!gate.load(std::memory_order_acquire))
                std::this_thread::yield();
            ran.store(true, std::memory_order_release);
            throw std::runtime_error("expected worker failure");
        }));

    // Immediately after post(), the thread must not report ready before task completion.
    REQUIRE_FALSE(worker.is_ready());
    gate.store(true, std::memory_order_release);

    while(!worker.is_ready())
        std::this_thread::yield();
    REQUIRE(ran.load(std::memory_order_acquire));

    // Worker stays alive after catching an exception and executes subsequent tasks.
    std::atomic_bool second_ran{false};
    REQUIRE(
        worker.post([&] { second_ran.store(true, std::memory_order_release); }));
    while(!worker.is_ready())
        std::this_thread::yield();
    REQUIRE(second_ran.load(std::memory_order_acquire));
}
