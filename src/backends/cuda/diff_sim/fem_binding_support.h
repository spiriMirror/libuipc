#pragma once
#include <uipc/builtin/attribute_name.h>
#include <uipc/geometry/simplicial_complex.h>
#include <string_view>

namespace uipc::backend::cuda::diff_binding_support
{
inline bool has_fem_auxiliary_uid(const geometry::SimplicialComplex& mesh,
                                  std::string_view                   name,
                                  U64                                uid)
{
    const auto attr = mesh.meta().find<VectorXu64>(name);
    return attr && attr->size() && (attr->view().front().array() == uid).any();
}

// A match means that this model has a derivative for the specified input on
// this collection. It does not imply a nonzero derivative at a particular
// state. For example, an inactive prescribed load has a zero contribution.
inline bool supports_fem(const geometry::SimplicialComplex& current,
                         const geometry::SimplicialComplex& mesh,
                         bool                               rest,
                         std::string_view                   collection,
                         std::string_view                   attribute,
                         SizeT                              row)
{
    const auto primary = current.meta().find<U64>(builtin::constitution_uid);
    if(!primary || !primary->size())
        return false;
    const auto uid      = primary->view().front();
    const auto dim      = current.dim();
    const bool rod      = dim == 1 && uid == 12;  // HookeanSpring
    const bool membrane = dim == 2 && (uid == 11 || uid == 819 || uid == 820);
    const bool tet      = dim == 3 && (uid == 9 || uid == 10);  // ARAP or SNK1

    if(rest)
        return collection == "vertices" && attribute == builtin::position
               && row < mesh.vertices().size() && mesh.dim() == dim
               && (rod || membrane || tet);

    const auto has_constraint = [&](U64 model)
    { return has_fem_auxiliary_uid(current, builtin::constraint_uids, model); };
    const auto has_extra = [&](U64 model)
    {
        return has_fem_auxiliary_uid(current, builtin::extra_constitution_uids, model);
    };

    if(collection == "vertices" && row < current.vertices().size())
    {
        if(attribute == builtin::position || attribute == builtin::velocity || attribute == "mass")
            return true;
        if(attribute == "external_force")
            return has_constraint(671);  // FiniteElementExternalForce
        if(attribute == builtin::aim_position || attribute == "strength_ratio")
            return has_constraint(14);  // SoftPositionConstraint
        if(attribute == "bending_stiffness")
            return dim == 1 && has_extra(15);  // KirchhoffRodBending
    }
    else if(collection == "edges" && row < current.edges().size())
    {
        if(attribute == "kappa")
            return rod;
        if(dim == 2)
        {
            const bool strain_plastic = has_extra(31);
            const bool stress_plastic = has_extra(32);
            if(attribute == "bending_stiffness")
                return has_extra(17) || strain_plastic || stress_plastic;
            if(attribute == "bending_hardening_modulus")
                return strain_plastic || stress_plastic;
            if(attribute == "bending_yield_threshold")
                return strain_plastic;
            if(attribute == "bending_yield_stress")
                return stress_plastic;
        }
    }
    else if(collection == "triangles" && row < current.triangles().size() && membrane)
    {
        return attribute == "lambda" || attribute == "mu"
               || (uid == 819 && (attribute == "stretch_stiffness_b" || attribute == "strain_rate"));
    }
    else if(collection == "tetrahedra" && row < current.tetrahedra().size() && tet)
        return uid == 9 ? attribute == "kappa" : attribute == "lambda" || attribute == "mu";

    return false;
}
}  // namespace uipc::backend::cuda::diff_binding_support
