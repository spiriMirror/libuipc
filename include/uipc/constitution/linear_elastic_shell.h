#pragma once
#include <uipc/constitution/neo_hookean_shell.h>

namespace uipc::constitution
{
// Small-strain isotropic membrane. Material/thickness conventions match
// NeoHookeanShell; finite rigid rotations are outside the linear model.
class UIPC_CONSTITUTION_API LinearElasticShell final : public NeoHookeanShell
{
  public:
    LinearElasticShell(const Json& config = default_config()) noexcept;

  protected:
    U64 get_uid() const noexcept override;
};
}  // namespace uipc::constitution
