#include <backends/common/sim_engine.h>
#include <backends/common/sim_system_auto_register.h>
#include <backends/common/sanity_checker_auto_register.h>
#include <backends/common/module.h>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <uipc/backend/engine_create_info.h>
#include <uipc/backend/visitors/world_visitor.h>
#include <backends/common/backend_path_tool.h>
#include <uipc/common/utf8_path.h>
#include <algorithm>
#include <vector>

namespace uipc::backend
{
SimEngine::SimEngine(EngineCreateInfo* info)
    : m_workspace(info->workspace)
{
}

Json SimEngine::do_to_json() const
{
    Json j;
    j["sim_systems"] = m_system_collection.to_json();
    j["features"]    = m_features.to_json();
    return j;
}

Json SimEngine::do_frame_stats() const
{
    return Json::object();
}

WorldVisitor& SimEngine::world() noexcept
{
    UIPC_ASSERT(m_world_visitor, "WorldVisitor is not initialized.");
    return *m_world_visitor;
}

void SimEngine::build_systems()
{
    const auto& registered_entries = SimSystemAutoRegister::creators().entries;

    std::vector<const SimSystemAutoRegister::Entry*> entries;
    entries.reserve(registered_entries.size());
    for(const auto& entry : registered_entries)
        entries.push_back(&entry);

    std::ranges::sort(entries,
                      {},
                      [](const auto* entry) -> std::string_view
                      { return entry->type_name; });

    for(const auto* entry : entries)
    {
        auto uptr = entry->creator(*this);
        if(uptr)
            m_system_collection.create(std::move(uptr));
    }

    m_system_collection.build_systems();
}

void SimEngine::destroy_systems() noexcept
{
    m_system_collection.clear();
}

void SimEngine::dump_system_info() const
{
    namespace fs = std::filesystem;

    logger::debug("Built systems:\n{}", m_system_collection);

    fs::path p = fs::absolute(BackendPathTool{workspace()}.workspace() / "systems.json");
    {
        std::ofstream ofs(p);
        ofs << to_json().dump(4);
    }
    logger::info("System info dumped to {}", uipc::detail::path_to_utf8(p));
}

std::string SimEngine::dump_path(std::string_view _file_) const noexcept
{
    BackendPathTool tool{workspace()};
    return uipc::detail::path_to_utf8(tool.workspace(_file_, "dump"));
}

span<ISimSystem* const> SimEngine::systems() noexcept
{
    return m_system_collection.systems();
}

core::FeatureCollection& SimEngine::features() noexcept
{
    return m_features;
}

core::EngineStatusCollection& SimEngine::get_status()
{
    return m_status;
}

const core::FeatureCollection& SimEngine::get_features() const
{
    return m_features;
}

ISimSystem* SimEngine::find_system(ISimSystem* ptr)
{
    if(ptr)
    {
        if(!ptr->is_valid())
        {
            ptr = nullptr;
        }
        else
        {
            ptr->set_engine_aware();
        }
    }
    return ptr;
}

ISimSystem* SimEngine::require_system(ISimSystem* ptr)
{
    if(ptr)
    {
        if(!ptr->is_valid())
        {
            throw SimEngineException(fmt::format("SimSystem [{}] is invalid", ptr->name()));
        }
        else
        {
            ptr->set_engine_aware();
        }
    }
    return ptr;
}

std::string_view SimEngine::workspace() const noexcept
{
    return m_workspace;
}

static constexpr std::string_view dump_file_name = "state";

static bool find_max_dump_frame(const std::filesystem::path& path, SizeT& max_frame)
{
    namespace fs = std::filesystem;
    std::error_code ec;
    bool            found = false;
    max_frame             = 0;
    for(fs::directory_iterator it(path, ec), end; !ec && it != end; it.increment(ec))
    {
        if(!it->is_regular_file(ec))
            continue;
        const auto name = uipc::detail::path_to_utf8(it->path().filename());
        const std::string_view     file{name};
        constexpr std::string_view prefix = "state.", suffix = ".json";
        if(!file.starts_with(prefix) || !file.ends_with(suffix)
           || file.size() <= prefix.size() + suffix.size())
            continue;
        const auto digits =
            file.substr(prefix.size(), file.size() - prefix.size() - suffix.size());
        if(digits.size() > 1 && digits.front() == '0')
            continue;
        SizeT frame;
        auto [next, error] =
            std::from_chars(digits.data(), digits.data() + digits.size(), frame);
        if(error == std::errc{} && next == digits.data() + digits.size())
        {
            max_frame = std::max(max_frame, frame);
            found     = true;
        }
    }
    return !ec && found;
}


bool SimEngine::do_dump()
{
    if(!m_world_visitor)
        return false;
    namespace fs                 = std::filesystem;
    const auto     current_frame = frame();
    const fs::path marker =
        uipc::detail::path_from_utf8(dump_path(UIPC_RELATIVE_SOURCE_FILE))
        / fmt::format("{}.{}.json", dump_file_name, current_frame);
    const fs::path pending =
        marker.parent_path() / fmt::format("pending-checkpoint.{}", current_frame);
    // A visible state.<frame>.json identifies a completed checkpoint. A
    // failed overwrite must not advertise a mixture of old and new buffers.
    try
    {
        if(fs::exists(marker) && !fs::is_regular_file(marker))
            return false;
        std::ofstream file(pending, std::ios::trunc);
        if(!file)
            return false;
        BackendPathTool tool{workspace()};
        auto&           config   = world().scene().config();
        Json            metadata = {{"frame", current_frame},
                                    {"backend", tool.backend_name()},
                                    {"integrator",
                                     config.find<std::string>("integrator/type")->view()[0]},
                                    {"dt", config.find<Float>("dt")->view()[0]},
                                    {"vertex_update_flags", true}};
        file << metadata.dump(4);
        file.close();
        if(!file)
            return false;

        DumpInfo info{current_frame, workspace(), metadata};
        fs::remove(marker);
        if(!do_dump(info))
            return false;
        ISimSystem::DumpInfo system_info{current_frame, workspace(), Json::object()};
        for(auto system : systems())
        {
            if(!system->do_dump(system_info))
            {
                logger::error("Failed to dump system [{}]", system->name());
                return false;
            }
        }
        fs::rename(pending, marker);
        return true;
    }
    catch(const std::exception& e)
    {
        logger::error("Failed to save checkpoint {}: {}", current_frame, e.what());
        return false;
    }
}

void SimEngine::do_init(core::internal::World& w)
{
    m_world_visitor = make_unique<backend::WorldVisitor>(w);

    InitInfo init_info{Json::object()};
    do_init(init_info);
}

bool SimEngine::do_recover(SizeT dst_frame)
{
    if(!m_world_visitor)
        return false;
    auto            path = dump_path(UIPC_RELATIVE_SOURCE_FILE);
    BackendPathTool tool{workspace()};

    SizeT try_recover_frame = dst_frame;
    auto  backend_name      = tool.backend_name();

    // 1. Get the file path
    std::string dump_file_path;
    {
        if(try_recover_frame == ~0ull)  // Try to find the max frame
        {
            SizeT max_frame;
            if(find_max_dump_frame(uipc::detail::path_from_utf8(path), max_frame))
            {
                try_recover_frame = max_frame;
            }
            else
            {
                logger::info("No dump files found, so skip recovery.");
                return false;
            }
        }
        dump_file_path =
            fmt::format("{}{}.{}.json", path, dump_file_name, try_recover_frame);
    }

    Json metadata;
    // 2. Check if the dump file is valid
    {
        std::ifstream ifs(uipc::detail::path_from_utf8(dump_file_path));
        if(!ifs)
        {
            logger::info("No dump file {} found, so skip recovery.", dump_file_path);
            return false;
        }

        metadata      = Json::parse(ifs, nullptr, false);
        const auto& j = metadata;
        if(!j.is_object() || !j.contains("frame") || !j["frame"].is_number_unsigned()
           || !j.contains("backend") || !j["backend"].is_string())
        {
            logger::warn("Invalid checkpoint metadata in {}", dump_file_path);
            return false;
        }
        const auto check_frame        = j["frame"].get<U64>();
        const auto check_backend_name = j["backend"].get<std::string>();
        if(check_frame != try_recover_frame)
        {
            logger::info("Frame mismatch when recovering, so skip recovery. try={}, record={}",
                         try_recover_frame,
                         check_frame);
            return false;
        }
        if(check_backend_name != backend_name)
        {
            logger::info("Backend name mismatch when recovering, so skip recovery. try={}, record={}",
                         backend_name,
                         check_backend_name);
            return false;
        }
    }

    bool all_success = true;
    {
        RecoverInfo engine_recover_info{try_recover_frame, workspace(), metadata};
        ISimSystem::RecoverInfo simsystem_recover_info{try_recover_frame, workspace(), metadata};

        all_success &= this->do_try_recover(engine_recover_info);
        if(!all_success)
        {
            logger::warn("Try recovering engine fails, so skip recovery.");
        }
        else
        {
            for(auto system : systems())
            {
                all_success &= system->try_recover(simsystem_recover_info);

                if(!all_success)
                {
                    logger::warn("Try recovering system [{}] fails, so skip recovery.",
                                 system->name());
                    break;
                }
            }
        }

        if(all_success)  // If all success, apply recover
        {
            this->do_apply_recover(engine_recover_info);
            for(auto system : systems())
                system->apply_recover(simsystem_recover_info);
        }
        else  // If any fails, clear all recover
        {
            this->do_clear_recover(engine_recover_info);
            for(auto system : systems())
                system->clear_recover(simsystem_recover_info);
        }
    }

    if(all_success)
    {
        logger::info("Successfully recovered to frame {}", try_recover_frame);
    }

    return all_success;
}

void SimEngine::do_insert_sanity_checkers(core::ISanityCheckerCollection& collection)
{
    auto& creators = SanityCheckerAutoRegister::creators().entries;
    logger::info("Backend [{}] insert_sanity_checkers: {} registered checker(s)",
                 BackendPathTool::backend_name(),
                 creators.size());
    if(creators.empty())
        return;

    auto& ctx = collection.context();
    for(auto& creator : creators)
        collection.insert(creator(ctx));
}
}  // namespace uipc::backend
