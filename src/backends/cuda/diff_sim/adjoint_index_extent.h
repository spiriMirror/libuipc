#pragma once
#include <uipc/common/log.h>
#include <uipc/common/type_define.h>
#include <limits>

namespace uipc::backend::cuda
{
// CUDA adjoint views, triplet indices and launch counts use signed IndexT.
// Check in SizeT before adding so even an oversized external buffer is safe.
inline IndexT checked_adjoint_extent(SizeT offset, SizeT count, const char* name)
{
    constexpr SizeT limit = std::numeric_limits<IndexT>::max();
    UIPC_ASSERT_THROW(offset <= limit && count <= limit - offset,
                      "{} exceeds the adjoint index range (offset {}, count {}, limit {})",
                      name,
                      offset,
                      count,
                      limit);
    return static_cast<IndexT>(offset + count);
}
}  // namespace uipc::backend::cuda
