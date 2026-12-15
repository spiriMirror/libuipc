#include <sanity_checker_collection.h>
#include <sanity_checker_auto_register.h>
#include <context.h>
#include <spdlog/spdlog.h>
#include <filesystem>
#include <uipc/common/utf8_path.h>

namespace uipc::sanity_check
{
SanityCheckerCollection::SanityCheckerCollection(std::string_view workspace) noexcept
{
    namespace fs = std::filesystem;

    const auto path = uipc::detail::path_from_utf8(workspace) / "sanity_check";
    m_workspace     = uipc::detail::path_to_utf8(path);
    std::error_code ec;
    fs::create_directories(path, ec);
    if(ec)
        logger::warn("Cannot create sanity-check workspace {} (filesystem error {})",
                     m_workspace,
                     ec.value());
}

SanityCheckerCollection::~SanityCheckerCollection() = default;

std::string_view SanityCheckerCollection::workspace() const noexcept
{
    return m_workspace;
}

void SanityCheckerCollection::build(core::internal::Scene& s)
{
    for(const auto& creator : SanityCheckerAutoRegister::creators().entries)
    {
        auto entry = creator(*this, s);
        if(entry)
        {
            m_entries.emplace_back(std::move(entry));
        }
    }

    for(const auto& entry : m_entries)
    {
        try
        {
            entry->build();
            m_valid_entries.emplace_back(entry.get());
        }
        catch(const SanityCheckerException& e)
        {
            logger::debug("[{}] shutdown, reason: {}", entry->name(), e.what());
        }
    }

    auto ctx = find<Context>();
    UIPC_ASSERT_THROW(ctx != nullptr, "SanityCheckBuild: Context not found");

    ctx->prepare();
}

void SanityCheckerCollection::insert(S<core::ISanityChecker> checker)
{
    U64 new_id = checker->id();

    auto it = std::find_if(m_entries.begin(),
                           m_entries.end(),
                           [new_id](const auto& e) { return e->id() == new_id; });

    if(it != m_entries.end())
    {
        m_valid_entries.remove(it->get());
        *it = std::move(checker);
    }
    else
    {
        m_entries.emplace_back(std::move(checker));
        it = std::prev(m_entries.end());
    }

    try
    {
        (*it)->build();
        m_valid_entries.emplace_back(it->get());
    }
    catch(const uipc::Exception& e)
    {
        logger::debug("[{}] shutdown, reason: {}", (*it)->name(), e.what());
    }
}

core::ISanityCheckContext& SanityCheckerCollection::context()
{
    auto ctx = find<Context>();
    UIPC_ASSERT_THROW(ctx != nullptr, "SanityCheckerCollection::context(): Context not found");
    return *ctx;
}

SanityCheckResult SanityCheckerCollection::check(core::SanityCheckMessageCollection& msgs) const
{
    auto ctx    = find<Context>();
    int  result = static_cast<int>(SanityCheckResult::Success);
    for(const auto& entry : m_valid_entries)
    {
        auto& msg = msgs.messages()[entry->id()];
        if(!msg)
            msg = uipc::make_shared<core::SanityCheckMessage>();
        int check = static_cast<int>(entry->check(*msg));
        if(check > result)
            result = check;
    }
    ctx->destroy();
    return static_cast<SanityCheckResult>(result);
}
}  // namespace uipc::sanity_check
