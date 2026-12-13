#pragma once
#include <uipc/core/i_sanity_checker.h>
#include <uipc/common/demangle.h>
#include <uipc/common/utf8_path.h>
#include <backends/common/sanity_checker_auto_register.h>
#include <filesystem>

namespace uipc::backend::cuda
{
using uipc::core::SanityCheckResult;

class BackendSanityChecker : public core::ISanityChecker
{
  public:
    explicit BackendSanityChecker(core::ISanityCheckContext& ctx) noexcept
        : m_ctx(ctx)
    {
    }

    std::string_view workspace() const noexcept { return m_ctx.workspace(); }

    std::string this_output_path(std::string_view filename) const
    {
        auto path =
            uipc::detail::path_from_utf8(workspace()) / fmt::format("{}", get_id());
        std::filesystem::create_directories(path);
        return uipc::detail::path_to_utf8(path / uipc::detail::path_from_utf8(filename));
    }

    S<const core::Object> find_object(IndexT id) const noexcept
    {
        return m_ctx.find_object(id);
    }

  protected:
    virtual std::string get_name() const noexcept override
    {
        return uipc::demangle(typeid(*this).name());
    }

    core::ISanityCheckContext&       context() noexcept { return m_ctx; }
    const core::ISanityCheckContext& context() const noexcept { return m_ctx; }

  private:
    core::ISanityCheckContext& m_ctx;
};

class BackendSanityCheckerException : public Exception
{
  public:
    using Exception::Exception;
};
}  // namespace uipc::backend::cuda
