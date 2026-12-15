#include <sanity_checker.h>
#include <sanity_checker_collection.h>
#include <uipc/backend/visitors/scene_visitor.h>
#include <uipc/backend/visitors/sanity_check_message_visitor.h>
#include <uipc/common/demangle.h>
#include <uipc/common/utf8_path.h>
#include <uipc/core/internal/scene.h>

namespace uipc::sanity_check
{
SanityChecker::SanityChecker(SanityCheckerCollection& c, core::internal::Scene& s) noexcept
    : m_collection{c}
    , m_scene{S<core::Scene>{new core::Scene(s.shared_from_this())}}
{
}

std::string_view SanityChecker::workspace() const noexcept
{
    return m_collection.workspace();
}

std::string SanityChecker::this_output_path(std::string_view filename) const
{
    auto path = uipc::detail::path_from_utf8(workspace()) / fmt::format("{}", get_id());
    std::filesystem::create_directories(path);
    return uipc::detail::path_to_utf8(path / uipc::detail::path_from_utf8(filename));
}

std::string SanityChecker::get_name() const noexcept
{
    return uipc::demangle(typeid(*this).name());
}

void SanityChecker::build(backend::SceneVisitor& scene) {}

core::Scene::CObjects SanityChecker::objects() const noexcept
{
    return std::as_const(*m_scene).objects();
}

void SanityChecker::build()
{
    backend::SceneVisitor sv{*m_scene};
    build(sv);
}

SanityCheckResult SanityChecker::do_check(core::SanityCheckMessage& msg)
{
    backend::SceneVisitor              sv{*m_scene};
    backend::SanityCheckMessageVisitor scmv{msg};

    return do_check(sv, scmv);
}
}  // namespace uipc::sanity_check
