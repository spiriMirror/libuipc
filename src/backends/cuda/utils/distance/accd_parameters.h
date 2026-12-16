#pragma once
#include <type_define.h>

// Simplex trajectory filtering only. The feasible-step cap on already active
// pairs uses its own slack and time interval.
namespace uipc::backend::cuda::distance::trajectory_ccd
{
constexpr Float ipc_eta     = 0.1;
constexpr Float al_ipc_eta  = 0.001;
constexpr Float initial_toi = 1.1;
constexpr Float max_eta     = ipc_eta > al_ipc_eta ? ipc_eta : al_ipc_eta;

static_assert(ipc_eta >= 0.0 && al_ipc_eta >= 0.0 && max_eta < 1.0);
static_assert(initial_toi > 1.0);
}  // namespace uipc::backend::cuda::distance::trajectory_ccd
