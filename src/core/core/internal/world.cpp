#include <uipc/core/internal/world.h>
#include <uipc/core/internal/engine.h>
#include <uipc/core/sanity_checker.h>
#include <uipc/builtin/attribute_name.h>
#include <uipc/common/zip.h>
#include <uipc/common/uipc.h>
#include <dylib.hpp>
#include <uipc/backend/module_init_info.h>
#include <uipc/core/internal/scene.h>


namespace uipc::core::internal
{
static S<internal::Engine> lock(const W<internal::Engine>& e)
{
    UIPC_ASSERT_THROW(!e.expired(), "Engine is expired, did you throw the `Engine`?");
    return e.lock();
}

World::World(internal::Engine& e) noexcept
    : m_engine(e.weak_from_this())
{
}

void World::init(internal::Scene& s)
{
    // 1. Record Scene Pointer
    if(m_scene)
        return;
    m_scene = s.shared_from_this();

    try
    {
        auto engine = lock(m_engine);
        auto sanity_check_enable = m_scene->config().find<IndexT>("sanity_check/enable");
        if(sanity_check_enable && sanity_check_enable->view()[0])
        {
            m_sanity_checker = uipc::make_shared<SanityChecker>(s, *engine);
            _sanity_check();
            if(!m_valid)
                return;
        }
        m_scene->init(*this);
        engine->init(*this);
        if(engine->status().has_error())
        {
            logger::error("Engine has error after init, world becomes invalid.");
            m_valid = false;
        }
        else
        {
            m_initialized = true;
        }
    }
    catch(...)
    {
        m_valid = false;
        throw;
    }
}

void World::advance()
{
    if(!m_scene || !m_valid)
    {
        logger::error("World is not initialized or valid, skipping advance.");
        return;
    }

    auto engine = lock(m_engine);

    engine->advance();

    if(engine->status().has_error())
    {
        logger::error("Engine has error after advance, world becomes invalid.");
        m_valid = false;
    }
}

void World::sync()
{
    if(!m_scene || !m_valid)
    {
        logger::error("World is not initialized or valid, skipping sync.");
        return;
    }

    auto engine = lock(m_engine);

    engine->sync();

    if(engine->status().has_error())
    {
        logger::error("Engine has error after sync, world becomes invalid.");
        m_valid = false;
    }
}

void World::retrieve()
{
    if(!m_scene || !m_valid)
    {
        logger::error("World is not initialized or valid, skipping retrieve.");
        return;
    }

    auto engine = lock(m_engine);

    engine->retrieve();

    if(engine->status().has_error())
    {
        logger::error("Engine has error after retrieve, world becomes invalid.");
        m_valid = false;
    }
}

bool World::dump()
{
    if(!m_scene || !m_valid)
    {
        logger::error("World is not initialized or valid, skipping dump.");
        return false;
    }

    auto engine = lock(m_engine);

    bool success   = engine->dump();
    bool has_error = engine->status().has_error();
    if(has_error)
    {
        logger::error("Engine has error after dump, world becomes invalid.");
        m_valid = false;
    }

    return success && !has_error;
}

bool World::recover(SizeT aim_frame)
{
    if(!m_scene || !m_initialized)
    {
        logger::warn("Scene has not been initialized, skipping recover. Hint: you may call World::init() first.");
        return false;
    }

    auto engine = lock(m_engine);

    Json       prev_status;
    const bool was_invalid = !m_valid;
    if(was_invalid)
    {
        logger::warn("World is invalid, clearing engine status and attempting to recover to frame {}.",
                     aim_frame);
        prev_status = engine->status().to_json();
        engine->status().clear();
    }

    bool success   = engine->recover(aim_frame);
    bool has_error = engine->status().has_error();

    if(has_error)
    {
        logger::error("Engine has error after recover, world becomes invalid.");
        m_valid = false;
    }
    else if(success)
    {
        m_valid = true;
        // if diff_sim is not empty, broadcast parameters
        auto& diff_sim = m_scene->diff_sim();
        if(diff_sim.parameters().size() > 0)
            diff_sim.parameters().broadcast();
    }
    else if(was_invalid)
    {
        for(const auto& msg : prev_status["infos"])
            engine->status().push_back(core::EngineStatus::info(msg.get<std::string>()));
        for(const auto& msg : prev_status["warnings"])
            engine->status().push_back(core::EngineStatus::warning(msg.get<std::string>()));
        for(const auto& msg : prev_status["errors"])
            engine->status().push_back(core::EngineStatus::error(msg.get<std::string>()));
    }

    return success && !has_error;
}

bool World::is_valid() const
{
    return m_valid;
}

SizeT World::frame() const
{
    if(!m_scene || !m_valid)
    {
        return 0;
    }
    auto engine = lock(m_engine);
    return engine->frame();
}

const FeatureCollection& World::features() const
{
    auto engine = lock(m_engine);
    return engine->features();
}

SanityChecker& World::sanity_checker()
{
    UIPC_ASSERT_THROW(m_sanity_checker, "SanityChecker is not initialized. You should call World::init() first.");
    return *m_sanity_checker;
}

const SanityChecker& World::sanity_checker() const
{
    UIPC_ASSERT_THROW(m_sanity_checker, "SanityChecker is not initialized. You should call World::init() first.");
    return *m_sanity_checker;
}

void World::_sanity_check()
{
    auto& sanity_checker = *m_sanity_checker;
    auto  result         = sanity_checker.check();
    if(result != SanityCheckResult::Success)
        sanity_checker.report();
    m_valid = (result == SanityCheckResult::Success);
}
}  // namespace uipc::core::internal
