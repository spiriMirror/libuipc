#include <diff_sim/binding_support.h>
#include <diff_sim/abd_binding_support.h>
#include <diff_sim/fem_binding_support.h>
#include <uipc/backend/visitors/contact_tabular_visitor.h>
#include <uipc/backend/visitors/geometry_visitor.h>
#include <uipc/backend/visitors/scene_visitor.h>
#include <uipc/builtin/attribute_name.h>
#include <uipc/builtin/constitution_type.h>
#include <uipc/builtin/constitution_uid_collection.h>
#include <uipc/common/log.h>
#include <uipc/common/zip.h>
#include <uipc/geometry/simplicial_complex.h>

namespace uipc::backend::cuda
{
namespace
{
    constexpr std::string_view BindingPrefix = "diff/";

    struct AttributeCollections
    {
        vector<std::string>                    names;
        vector<geometry::AttributeCollection*> collections;

        explicit AttributeCollections(geometry::Geometry& geo)
        {
            GeometryVisitor{geo}.collect_attribute_collections(names, collections);
        }

        S<const geometry::IAttributeSlot> find(std::string_view collection,
                                               std::string_view attribute) const
        {
            for(auto&& [name, attrs] : zip(names, collections))
                if(collection == name)
                    return attrs->find(attribute);
            return {};
        }
    };

    template <class Index, class Check>
    bool visit_selected_rows(const geometry::IAttributeSlot& slot,
                             const geometry::IAttributeSlot* counterpart,
                             Check&                          check)
    {
        const auto* typed = dynamic_cast<const geometry::AttributeSlot<Index>*>(&slot);
        if(!typed)
            return false;
        const auto* mirror =
            dynamic_cast<const geometry::AttributeSlot<Index>*>(counterpart);
        const auto rows = typed->view();
        for(SizeT row = 0; row < rows.size(); ++row)
        {
            const auto& indices  = rows[row];
            const bool  has_peer = mirror && row < mirror->size();
            if constexpr(std::is_same_v<Index, IndexT>)
            {
                if(indices >= 0)
                    check(row, has_peer && indices == mirror->view()[row]);
            }
            else if(indices.maxCoeff() >= 0)
            {
                check(row,
                      has_peer
                          && (indices.array() == mirror->view()[row].array()).all());
            }
        }
        return true;
    }

    template <class Check>
    void visit_binding_rows(const geometry::IAttributeSlot& slot,
                            const geometry::IAttributeSlot* mirror,
                            Check&&                         check)
    {
        // The core ParameterCollection has already checked the index/value
        // pair. Visit the same supported integer slot shapes without JSON or
        // flattening the indices into an ambiguous global parameter set.
        const bool typed = visit_selected_rows<IndexT>(slot, mirror, check)
                           || visit_selected_rows<Vector2i>(slot, mirror, check)
                           || visit_selected_rows<Vector3i>(slot, mirror, check)
                           || visit_selected_rows<Vector4i>(slot, mirror, check)
                           || visit_selected_rows<Vector6i>(slot, mirror, check)
                           || visit_selected_rows<Vector9i>(slot, mirror, check)
                           || visit_selected_rows<Vector12i>(slot, mirror, check)
                           || visit_selected_rows<Matrix2x2i>(slot, mirror, check)
                           || visit_selected_rows<Matrix3x3i>(slot, mirror, check)
                           || visit_selected_rows<Matrix4x4i>(slot, mirror, check)
                           || visit_selected_rows<Matrix6x6i>(slot, mirror, check)
                           || visit_selected_rows<Matrix9x9i>(slot, mirror, check)
                           || visit_selected_rows<Matrix12x12i>(slot, mirror, check);
        UIPC_ASSERT_THROW(typed,
                          "Unsupported differentiable binding index type for `{}`: {}",
                          slot.name(),
                          slot.type_name());
    }

    void validate_geometry(geometry::GeometrySlot& current_slot, geometry::GeometrySlot& rest_slot)
    {
        auto&                      current = current_slot.geometry();
        auto&                      rest    = rest_slot.geometry();
        const AttributeCollections current_attributes{current};
        const AttributeCollections rest_attributes{rest};
        const auto* current_mesh = current.as<geometry::SimplicialComplex>();
        const auto* rest_mesh    = rest.as<geometry::SimplicialComplex>();
        const auto uid_slot = current.meta().find<U64>(builtin::constitution_uid);
        const U64   uid      = uid_slot ? uid_slot->view()[0] : 0;
        const auto& registry = builtin::ConstitutionUIDCollection::instance();
        const auto* constitution =
            uid_slot && registry.exists(uid) ? &registry.find(uid) : nullptr;
        const auto supports =
            [&](bool reference, std::string_view collection, std::string_view attribute, SizeT row)
        {
            const auto* mesh = reference ? rest_mesh : current_mesh;
            if(!current_mesh || !mesh || !constitution)
                return false;
            using namespace diff_binding_support;
            if(constitution->type == builtin::FiniteElement)
                return supports_fem(*current_mesh, *mesh, reference, collection, attribute, row);
            if(constitution->type == builtin::AffineBody)
                return supports_abd(*current_mesh, *mesh, reference, collection, attribute, row);
            if(constitution->type == builtin::InterAffineBody)
                return supports_joint(*current_mesh, *mesh, reference, collection, attribute, row);
            return false;
        };
        for(const bool reference : {false, true})
        {
            const auto& source = reference ? rest_attributes : current_attributes;
            const auto& peer = reference ? current_attributes : rest_attributes;
            for(auto&& [collection, attributes] : zip(source.names, source.collections))
            {
                for(const auto& name : attributes->names())
                {
                    if(!name.starts_with(BindingPrefix))
                        continue;
                    const auto attr =
                        std::string_view{name}.substr(BindingPrefix.size());
                    const auto slot        = attributes->find(name);
                    const auto counterpart = peer.find(collection, name);
                    visit_binding_rows(
                        *slot,
                        counterpart.get(),
                        [&](SizeT row, bool mirrored)
                        {
                            // The standard single-geometry constructor copies
                            // current attributes to rest (and vice versa for
                            // linked geometry inputs). An identical index row is
                            // not another design variable on the unused side.
                            // A selected rest position is not a mere mirror:
                            // the value is used as reference geometry.
                            const bool rest_position = reference && collection == "vertices"
                                                       && attr == builtin::position;
                            const bool supported =
                                supports(reference, collection, attr, row)
                                || (mirrored && !rest_position
                                    && supports(!reference, collection, attr, row));
                            UIPC_ASSERT_THROW(supported,
                                              "Unsupported differentiable binding `{}` on geometry {} {} collection `{}` row {} (constitution `{}`, UID {}).",
                                              name,
                                              current_slot.id(),
                                              reference ? "rest" : "current",
                                              collection,
                                              row,
                                              constitution ?
                                                  std::string_view{constitution->name} :
                                                  std::string_view{"none"},
                                              uid);
                        });
                }
            }
        }
    }
}  // namespace

void validate_differentiable_bindings(SceneVisitor& scene)
{
    auto& contacts = ContactTabularVisitor{scene.contact_tabular()}.contact_models();
    for(const auto& name : contacts.names())
    {
        if(!name.starts_with(BindingPrefix) || name == "diff/friction_rate" || name == "diff/resistance")
            continue;
        visit_binding_rows(*contacts.find(name),
                           nullptr,
                           [&](SizeT row, bool)
                           {
                               UIPC_ASSERT_THROW(false,
                                                 "Unsupported differentiable binding `{}` on the contact table row {}.",
                                                 name,
                                                 row);
                           });
    }
    for(auto&& [current, rest] : zip(scene.geometries(), scene.rest_geometries()))
        validate_geometry(*current, *rest);
}
}  // namespace uipc::backend::cuda
