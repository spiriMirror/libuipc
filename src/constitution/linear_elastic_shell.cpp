#include <uipc/constitution/linear_elastic_shell.h>
#include <uipc/builtin/constitution_uid_auto_register.h>
#include <uipc/builtin/constitution_type.h>

namespace uipc::constitution
{
REGISTER_CONSTITUTION_UIDS()
{
    using namespace uipc::builtin;
    list<UIDInfo> uids;
    uids.push_back(UIDInfo{.uid  = 820,
                           .name = "LinearElasticShell",
                           .type = string{builtin::FiniteElement}});
    return uids;
}
LinearElasticShell::LinearElasticShell(const Json& config) noexcept
    : NeoHookeanShell(config)
{
}
U64 LinearElasticShell::get_uid() const noexcept
{
    return 820;
}
}  // namespace uipc::constitution
