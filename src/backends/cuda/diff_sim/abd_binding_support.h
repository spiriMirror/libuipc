#pragma once

#include <uipc/builtin/attribute_name.h>
#include <uipc/geometry/simplicial_complex.h>
#include <charconv>
#include <string_view>

namespace uipc::backend::cuda::diff_binding_support
{
namespace abd_bindings
{
    inline U64 primary_uid(const geometry::SimplicialComplex& current)
    {
        const auto slot = current.meta().find<U64>(builtin::constitution_uid);
        return slot && slot->size() ? slot->view()[0] : U64{0};
    }

    inline bool contains_uid(const geometry::SimplicialComplex& current,
                             std::string_view                   name,
                             U64                                uid)
    {
        const auto slot = current.meta().find<VectorXu64>(name);
        return slot && slot->size() && (slot->view()[0].array() == uid).any();
    }

    // Match the same positive-integer syntax as the native FrameControl parser.
    inline bool is_frame_control(std::string_view attribute, std::string_view base)
    {
        if(attribute == base)
            return true;
        if(!attribute.starts_with(base))
            return false;
        attribute.remove_prefix(base.size());
        if(!attribute.starts_with("/frame/"))
            return false;
        attribute.remove_prefix(sizeof("/frame/") - 1);
        SizeT      frame  = 0;
        const auto end    = attribute.data() + attribute.size();
        const auto result = std::from_chars(attribute.data(), end, frame);
        return result.ec == std::errc{} && result.ptr == end && frame > 0;
    }
}  // namespace abd_bindings

inline bool supports_abd(const geometry::SimplicialComplex& current,
                         const geometry::SimplicialComplex& mesh,
                         bool                               rest,
                         std::string_view                   collection,
                         std::string_view                   attribute,
                         SizeT                              row)
{
    const U64 uid = abd_bindings::primary_uid(current);
    if(uid != 1 && uid != 2)  // Native OrthoPotential and affine ARAP.
        return false;
    if(rest)
        // ABDDiffSimManager checks closedness and the mass model once per
        // rest mesh, rather than repeating that work for every bound row.
        return collection == "vertices" && attribute == "position"
               && row < mesh.vertices().size() && mesh.dim() == 2
               && bool(mesh.vertices().find<Vector3>(attribute));
    if(collection != "instances" || row >= mesh.instances().size())
        return false;

    if(attribute == "transform")
        return bool(mesh.instances().find<Matrix4x4>(attribute));
    if(attribute == "velocity")
    {
        // Initial angular/affine velocity uses only the first three rows.
        // The velocity reporter omits the homogeneous row when flattening.
        const auto binding = mesh.instances().find<Matrix4x4i>("diff/velocity");
        return binding && binding->view()[row].row(3).maxCoeff() < 0
               && bool(mesh.instances().find<Matrix4x4>(attribute));
    }
    if(attribute == "kappa")
        return bool(mesh.instances().find<Float>(attribute));
    if(attribute == "external_force")
        return abd_bindings::contains_uid(current, builtin::constraint_uids, 666)
               && bool(mesh.instances().find<Vector12>(attribute));
    if(attribute == "strength_ratio" || abd_bindings::is_frame_control(attribute, "aim_transform"))
    {
        if(!abd_bindings::contains_uid(current, builtin::constraint_uids, 16))
            return false;
        if(attribute == "strength_ratio")
            return bool(mesh.instances().find<Vector2>(attribute));
        return bool(mesh.instances().find<Matrix4x4>(attribute));
    }
    return false;
}

inline bool supports_joint(const geometry::SimplicialComplex& current,
                           const geometry::SimplicialComplex& mesh,
                           bool                               rest,
                           std::string_view                   collection,
                           std::string_view                   attribute,
                           SizeT                              row)
{
    if(rest)
        return false;
    const U64 uid = abd_bindings::primary_uid(current);
    if(uid == 25 || uid == 26)  // Fixed and spherical joint point stencils.
        return mesh.dim() == 0 && collection == "vertices"
               && attribute == "strength_ratio" && row < mesh.vertices().size()
               && bool(mesh.vertices().find<Float>(attribute));
    if((uid != 18 && uid != 20) || mesh.dim() != 1 || collection != "edges"
       || row >= mesh.edges().size() || !mesh.edges().find<Float>(attribute))
        return false;

    // A disabled driver/force row can be enabled later in a trajectory.
    // Check installation of the corresponding model, not its current mask.
    const bool revolute = uid == 18;
    if(attribute == "strength_ratio")
        return true;
    if(attribute == "driving/strength_ratio"
       || abd_bindings::is_frame_control(attribute, revolute ? "aim_angle" : "aim_distance"))
        return abd_bindings::contains_uid(current, builtin::constraint_uids, revolute ? 19 : 21);
    if(abd_bindings::is_frame_control(attribute, revolute ? "external_torque" : "external_force"))
        return abd_bindings::contains_uid(current, builtin::constraint_uids, revolute ? 668 : 667);
    if(attribute == "limit/strength" || attribute == "limit/lower" || attribute == "limit/upper")
        return abd_bindings::contains_uid(
            current, builtin::extra_constitution_uids, revolute ? 670 : 669);
    return false;
}
}  // namespace uipc::backend::cuda::diff_binding_support
