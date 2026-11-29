#pragma once
#include <type_define.h>
#include <uipc/common/vector.h>
#include <uipc/common/log.h>
#include <algorithm>

namespace uipc::backend::cuda
{
// Constraint geometries may be a subset of a joint constitution's geometries.
// Resolve their edges against the owning joint layout, never by local ordinal.
template <class Joint, class GeometryRange>
vector<IndexT> joint_indices_for_constraints(const Joint& joint, const GeometryRange& geometries)
{
    vector<IndexT> result;
    const auto     owners = joint.inter_geo_info();
    for(const auto& geometry : geometries)
    {
        const auto owner = std::find_if(owners.begin(),
                                        owners.end(),
                                        [&](const auto& candidate) {
                                            return candidate.geo_slot_index
                                                   == geometry.geo_slot_index;
                                        });
        UIPC_ASSERT_THROW(owner != owners.end(),
                          "Constraint geometry {} has no owning joint",
                          geometry.geo_slot_index);
        const auto [offset, count] =
            joint.h_geo_joint_offsets_counts[owner - owners.begin()];
        for(IndexT i = 0; i < count; ++i)
            result.push_back(offset + i);
    }
    return result;
}
}  // namespace uipc::backend::cuda
