#include <uipc/core/engine.h>
#include <uipc/core/internal/engine.h>
#include <dylib.hpp>
#include <uipc/backend/module_info.h>
#include <uipc/backend/module_init_info.h>
#include <uipc/backend/engine_create_info.h>
#include <uipc/common/uipc.h>
#include <uipc/common/utf8_path.h>
#include <filesystem>
#include <uipc/common/log_pattern_guard.h>
#include <fstream>

namespace uipc::core::internal
{
static string to_lower(std::string_view s)
{
    string result{s};
    std::transform(result.begin(), result.end(), result.begin(), ::tolower);
    return result;
}

class Engine::Impl
{
    using Deleter = void (*)(IEngine*);

    string   m_backend_name;
    S<dylib> m_module;

    IEngine*   m_engine    = nullptr;
    S<IEngine> m_overrider = nullptr;

    Deleter      m_deleter   = nullptr;
    mutable bool m_sync_flag = false;
    string       m_workspace;

    static unordered_map<string, S<dylib>> m_cache;
    static std::mutex                      m_cache_mutex;

    static S<dylib> load_module(std::string_view backend_name)
    {
        std::lock_guard lock{m_cache_mutex};

        // find in cache
        auto it = m_cache.find(std::string{backend_name});
        if(it != m_cache.end())
            return it->second;

        // if not found, load it
        auto& uipc_config = uipc::config();
        auto  backend =
            uipc::make_shared<dylib>(uipc_config["module_dir"].get<std::string>(),
                                     fmt::format("uipc_backend_{}", backend_name));

        auto query = backend->get_function<int(UIPCBackendModuleInfo*)>("uipc_query_module");
        if(!query)
            throw Exception{
                fmt::format("Backend [{}] does not expose uipc_query_module; the module is too old "
                            "or is not a libuipc backend.",
                            backend_name)};

        UIPCBackendModuleInfo module_info{};
        module_info.struct_size = sizeof(UIPCBackendModuleInfo);
        if(!query(&module_info))
            throw Exception{fmt::format("Backend [{}] rejected module-info structure size {}.",
                                        backend_name,
                                        sizeof(UIPCBackendModuleInfo))};
        if(module_info.abi_version != UIPC_BACKEND_ABI_VERSION)
            throw Exception{fmt::format("Backend [{}] ABI mismatch: module {}, core {}.",
                                        backend_name,
                                        module_info.abi_version,
                                        UIPC_BACKEND_ABI_VERSION)};
        if(module_info.uipc_version_major != UIPC_VERSION_MAJOR
           || module_info.uipc_version_minor != UIPC_VERSION_MINOR)
            throw Exception{fmt::format("Backend [{}] version mismatch: module {}.{}.{}, core {}.{}.{}.",
                                        backend_name,
                                        module_info.uipc_version_major,
                                        module_info.uipc_version_minor,
                                        module_info.uipc_version_patch,
                                        UIPC_VERSION_MAJOR,
                                        UIPC_VERSION_MINOR,
                                        UIPC_VERSION_PATCH)};
        if(module_info.backend_name == nullptr
           || to_lower(module_info.backend_name) != to_lower(backend_name))
            throw Exception{fmt::format(
                "Backend identity mismatch: requested [{}], module reports [{}].",
                backend_name,
                module_info.backend_name ? module_info.backend_name : "<null>")};

        auto info             = make_unique<UIPCModuleInitInfo>();
        info->module_name     = backend_name;
        info->memory_resource = std::pmr::get_default_resource();

        auto init = backend->get_function<void(UIPCModuleInitInfo*)>("uipc_init_module");
        if(!init)
            throw Exception{fmt::format("Can't find backend [{}]'s module initializer.",
                                        backend_name)};
        init(info.get());

        return m_cache[std::string{backend_name}] = backend;
    }

  public:
    Impl(std::string_view backend_name, std::string_view workspace, const Json& config)
        : m_backend_name(to_lower(backend_name))
    {
        namespace fs = std::filesystem;

        auto& uipc_config = uipc::config();

        m_module = load_module(m_backend_name);

        if(workspace.find('\0') != std::string_view::npos)
            throw EngineException{"Engine workspace contains a null character."};
        std::error_code ec;
        const auto path = fs::absolute(uipc::detail::path_from_utf8(workspace), ec);
        if(!ec)
            fs::create_directories(path, ec);
        if(ec)
            throw EngineException{fmt::format("Cannot create workspace [{}] (filesystem error {}).",
                                              workspace,
                                              ec.value())};
        if(!fs::is_directory(path, ec))
            throw EngineException{fmt::format("Workspace [{}] is not a directory.", workspace)};
        m_workspace = uipc::detail::path_to_utf8(path);

        auto creator = m_module->get_function<IEngine*(EngineCreateInfo*)>("uipc_create_engine");
        if(!creator)
            throw EngineException{fmt::format("Can't find backend [{}]'s engine creator.",
                                              backend_name)};

        EngineCreateInfo info;
        info.workspace = m_workspace;
        info.config    = config;
        {
            // guard the creation
            LogPatternGuard guard{backend_name};
            m_engine = creator(&info);
        }

        m_deleter = m_module->get_function<void(IEngine*)>("uipc_destroy_engine");
        if(!m_deleter)
            throw EngineException{fmt::format("Can't find backend [{}]'s engine deleter.",
                                              backend_name)};
    }

    Impl(std::string_view backend_name, S<IEngine> overrider, std::string_view workspace, const Json& config)
        : m_backend_name(to_lower(backend_name))
        , m_module(nullptr)  // no module for overrider
        , m_overrider(overrider)
        , m_engine(overrider.get())
        , m_deleter{nullptr}
        , m_workspace(workspace)
    {
        if(!m_engine)
            throw EngineException{"Overrider engine is null."};
    }

    std::string_view backend_name() const noexcept { return m_backend_name; }

    void init(internal::World& w)
    {
        LogPatternGuard guard{backend_name()};
        m_engine->init(w);
    }

    IEngine* engine() const noexcept { return m_engine; }

    void advance()
    {
        // A direct feature call can report an error between World operations.
        if(m_engine->status().has_error())
            return;
        m_sync_flag = false;
        LogPatternGuard guard{backend_name()};
        m_engine->advance();
    }

    void sync()
    {
        if(m_engine->status().has_error())
            return;
        LogPatternGuard guard{backend_name()};
        m_sync_flag = false;
        m_engine->sync();
        m_sync_flag = !m_engine->status().has_error();
    }

    void retrieve()
    {
        if(m_engine->status().has_error())
            return;
        LogPatternGuard guard{backend_name()};
        if(!m_sync_flag)
        {
            m_engine->sync();
            if(m_engine->status().has_error())
                return;
            m_sync_flag = true;
        }
        m_engine->retrieve();
    }

    bool do_dump()
    {
        LogPatternGuard guard{backend_name()};
        return !m_engine->status().has_error() && m_engine->dump();
    }

    bool do_recover(SizeT dst_frame)
    {
        LogPatternGuard guard{backend_name()};
        const bool      recovered = m_engine->recover(dst_frame);
        if(recovered)
            m_sync_flag = false;
        return recovered;
    }

    SizeT get_frame() const
    {
        LogPatternGuard guard{backend_name()};
        return m_engine->frame();
    }

    Json to_json() const
    {
        Json j;
        // force copy
        j = m_engine->to_json();
        return j;
    }

    Json frame_stats() const
    {
        LogPatternGuard guard{backend_name()};
        Json            j;
        j = m_engine->frame_stats();
        return j;
    }

    EngineStatusCollection& status() { return m_engine->status(); }

    const FeatureCollection& features()
    {
        LogPatternGuard guard{backend_name()};
        return m_engine->features();
    }

    std::string_view workspace() const noexcept { return m_workspace; }

    ~Impl()
    {
        if(!m_overrider && m_deleter && m_engine)
        {
            m_deleter(m_engine);
        }
    }
};

unordered_map<string, S<dylib>> Engine::Impl::m_cache;
std::mutex                      Engine::Impl::m_cache_mutex;


Engine::Engine(std::string_view backend_name, std::string_view workspace, const Json& config)
    : m_impl{uipc::make_unique<Impl>(backend_name, workspace, config)}
{
}

Engine::Engine(std::string_view backend_name,
               S<IEngine>       overrider,
               std::string_view workspace,
               const Json&      config)
    : m_impl{uipc::make_unique<Impl>(backend_name, std::move(overrider), workspace, config)}
{
}

Engine::~Engine() {}

Json Engine::default_config()
{
    Json j;
    auto config_path      = std::getenv("UIPC_ENGINE_DEFAULT_CONFIG");
    bool override_default = false;

    if(config_path)
    {
        std::ifstream ifs{config_path};
        if(!ifs)
        {
            logger::warn("Load default config file [{}] failed, fallback to default config.",
                         config_path);
        }
        else
        {
            try
            {
                j                = Json::parse(ifs);
                override_default = true;
                logger::info("Override default config using config file [{}] successfully.",
                             config_path);
            }
            catch(const std::exception& e)
            {
                logger::warn("Load default config file [{}] failed: {}, rollback to default config.",
                             config_path,
                             e.what());
            }
        }
    }

    if(!override_default)
    {
        j["gpu"]["device"]           = 0;
        j["extras"]["gui"]["enable"] = true;
    }
    return j;
}

std::string_view Engine::backend_name() const noexcept
{
    return m_impl->backend_name();
}

std::string_view Engine::workspace() const noexcept
{
    return m_impl->workspace();
}

EngineStatusCollection& Engine::status()
{
    return m_impl->status();
}

const FeatureCollection& Engine::features()
{
    return m_impl->features();
}

void Engine::init(internal::World& v)
{
    m_impl->init(v);
}

void Engine::advance()
{
    m_impl->advance();
}

void Engine::sync()
{
    m_impl->sync();
}

void Engine::retrieve()
{
    m_impl->retrieve();
}

Json Engine::to_json() const
{
    return m_impl->to_json();
}
Json Engine::frame_stats() const
{
    return m_impl->frame_stats();
}
bool Engine::dump()
{
    return m_impl->do_dump();
}
bool Engine::recover(SizeT dst_frame)
{
    return m_impl->do_recover(dst_frame);
}
SizeT Engine::frame() const
{
    return m_impl->get_frame();
}

void Engine::insert_sanity_checkers(ISanityCheckerCollection& collection)
{
    m_impl->engine()->insert_sanity_checkers(collection);
}
}  // namespace uipc::core::internal
