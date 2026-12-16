#include <pyuipc/core/scene.h>
#include <uipc/core/scene.h>
#include <uipc/geometry/geometry.h>
#include <uipc/geometry/attribute_friend.h>

namespace uipc::geometry
{
namespace py = pybind11;
template <>
class AttributeFriend<pyuipc::core::PyScene>
{
  public:
    static S<IAttributeSlot> find(core::Scene::ConfigAttributes& a, std::string_view name)
    {
        return a.m_attributes.find(name);
    }

    static void share(core::Scene::ConfigAttributes& a, std::string_view name, IAttributeSlot& b)
    {
        a.m_attributes.share(name, b);
    }

    static S<IAttributeSlot> create(core::Scene::ConfigAttributes& a,
                                    std::string_view               name,
                                    py::object                     object)
    {
        auto pyobj = py::cast(a.m_attributes,
                              py::return_value_policy::reference_internal,  // member object is a reference in the parent object
                              py::cast(a)  // parent object
        );

        // call the create method of the member object
        return py::cast<S<IAttributeSlot>>(
            pyobj.attr("create").operator()(py::cast(name), object));
    }
};
}  // namespace uipc::geometry

namespace pyuipc::core
{
using namespace uipc::core;

using Accessor = uipc::geometry::AttributeFriend<PyScene>;

void def_method(py::module& m, py::class_<Scene::ConfigAttributes>& class_Attribute)
{
    using Attributes = Scene::ConfigAttributes;

    class_Attribute.def(
        "find",
        [](Attributes& self, std::string_view name)
        { return Accessor::find(self, name); },
        py::arg("name"),
        R"(Find an attribute by name.
Args:
    name: Name of the attribute to find.
Returns:
    AttributeSlot or None: The attribute slot if found, None otherwise.)");

    class_Attribute.def(
        "destroy",
        [](Attributes& self, std::string_view name)
        { std::move(self).destroy(name); },
        py::arg("name"),
        R"(Destroy an attribute by name.
Args:
    name: Name of the attribute to destroy.)");

    class_Attribute.def(
        "share",
        [](Attributes& self, std::string_view name, uipc::geometry::IAttributeSlot& attribute)
        { Accessor::share(self, name, attribute); },
        py::arg("name"),
        py::arg("attribute"),
        R"(Share an existing attribute slot with a new name.
Args:
    name: New name for the shared attribute.
    attribute: Attribute slot to share.)");

    class_Attribute.def(
        "create",
        [](Attributes& self, std::string_view name, py::object object)
        { return Accessor::create(self, name, object); },
        py::arg("name"),
        py::arg("object"),
        R"(Create a new attribute from a Python object.
Args:
    name: Name for the new attribute.
    object: Python object to create attribute from (can be scalar, array, or numpy array).
Returns:
    AttributeSlot: The created attribute slot.)");

    class_Attribute.def("to_json",
                        &Attributes::to_json,
                        R"(Convert attributes to JSON representation.
Returns:
    dict: JSON dictionary representation of the attributes.)");

    class_Attribute.def(
        "__repr__",
        [](const Attributes& self)
        { return fmt::format("{}", self.to_json().dump(4)); },
        R"(String representation of the attributes.
Returns:
    str: Formatted JSON string.)");
}

}  // namespace pyuipc::core

namespace pyuipc::core
{
using namespace uipc::core;
using namespace uipc::geometry;
namespace
{
    // Each Python Object handle keeps both native owners alive, even after
    // deletion from the scene. Repeated lookups reuse the existing wrapper.
    struct SceneObjects
    {
        S<Scene> scene;

        S<Object> own(S<Object> object) const
        {
            if(!object)
                return {};
            auto owners = std::make_shared<std::pair<S<Scene>, S<Object>>>(scene, object);
            return {std::move(owners), object.get()};
        }
    };
}  // namespace

PyScene::PyScene(py::module& m)
{
    // def class
    auto class_Scene = py::class_<Scene, S<Scene>>(
        m, "Scene", py::dynamic_attr(), R"(Scene class representing a simulation scene containing objects, geometries, and constitutions.)");
    auto class_Objects =
        py::class_<SceneObjects>(class_Scene, "Objects", R"(Collection of objects in the scene.)");
    auto class_Geometries = py::class_<Scene::Geometries>(
        class_Scene, "Geometries", R"(Collection of geometries in the scene.)");


    // def methods
    class_Scene.def(py::init<const Json&>(),
                    py::arg("config") = Scene::default_config(),
                    R"(Create a new scene.
Args:
    config: Configuration dictionary (optional, uses default if not provided).)");

    auto class_ConfigAttributes = py::class_<Scene::ConfigAttributes>(
        class_Scene, "ConfigAttributes", R"(Configuration attributes for the scene.)");

    def_method(m, class_ConfigAttributes);

    class_Scene.def(
        "config",
        [](Scene& self) { return self.config(); },
        KeepAliveOnReturn(),
        R"(Get the scene configuration.
Returns:
    ConfigAttributes: Attribute collection for the scene configuration.)");

    class_Scene.def_static("default_config",
                           &Scene::default_config,
                           R"(Get the default scene configuration.

For an absolute contact distance in meters, set config["contact"]["d_hat_relative"]
to 0.0 (the default) and set config["contact"]["d_hat"]. A positive d_hat_relative
overrides d_hat with that fraction of the initial scene bounding box diagonal.

Returns:
    dict: Default configuration dictionary.)");

    class_Scene.def_static("config_schema",
                           &Scene::config_schema,
                           R"(Get machine-readable metadata for every scene configuration key.
Returns:
    dict: Defaults, types, constraints, lifecycle, status, and consumers.)");

    class_Scene.def("validate_config",
                    &Scene::validate_config,
                    R"(Validate the current mutable scene configuration.

World.init(scene) calls this automatically before backend initialization.)");

    class_Scene.def(
        "objects",  //
        [](S<Scene> scene) { return SceneObjects{std::move(scene)}; },
        py::return_value_policy::move,
        KeepAliveOnReturn(),
        R"(Get the objects collection.
Returns:
    Objects: Collection of objects in the scene.)");
    class_Scene.def(
        "geometries",  //
        [](Scene& self) { return self.geometries(); },
        py::return_value_policy::move,
        KeepAliveOnReturn(),
        R"(Get the geometries collection.
Returns:
    Geometries: Collection of geometries in the scene.)");

    class_Scene.def(
        "contact_tabular",
        [](Scene& self) -> ContactTabular& { return self.contact_tabular(); },
        py::return_value_policy::reference_internal,
        R"(Get the contact tabular (contact system configuration).
Returns:
    ContactTabular: Reference to the contact tabular.)");

    class_Scene.def(
        "subscene_tabular",
        [](Scene& self) -> SubsceneTabular& { return self.subscene_tabular(); },
        py::return_value_policy::reference_internal,
        R"(Get the subscene tabular (subscene configuration).
Returns:
    SubsceneTabular: Reference to the subscene tabular.)");

    class_Scene.def(
        "constitution_tabular",
        [](Scene& self) -> ConstitutionTabular&
        { return self.constitution_tabular(); },
        py::return_value_policy::reference_internal,
        R"(Get the constitution tabular (constitution configuration).
Returns:
    ConstitutionTabular: Reference to the constitution tabular.)");

    class_Scene.def(
        "animator",
        [](S<Scene> self)
        {
            // The Python scene owns the callback registry. The animator can
            // also outlive this wrapper without keeping it in an opaque cycle.
            auto scene = py::cast(self);
            if(!py::hasattr(scene, "_animator"))
            {
                auto animator = py::cast(S<Animator>{self, &self->animator()});
                // SceneVisitor::get can wrap the very same native scene.
                if(!py::hasattr(animator, "_callbacks"))
                    animator.attr("_callbacks") = py::dict();
                scene.attr("_animator") = animator;
            }
            return scene.attr("_animator").cast<py::object>();
        },
        R"(Get the animator for the scene.
Returns:
    Animator: Reference to the scene animator.)");

    class_Objects.def(
        "create",
        [](SceneObjects& self, std::string_view name) -> S<Object>
        { return self.own(self.scene->objects().create(name)); },
        py::arg("name"),
        R"(Create a new object with the given name.
Args:
    name: Name of the object to create.
Returns:
    Object: The created object.)");

    class_Objects.def(
        "find",
        [](SceneObjects& self, IndexT id)
        { return self.own(self.scene->objects().find(id)); },
        py::arg("id"),
        R"(Find an object by ID.
Args:
    id: Object ID.
Returns:
    Object or None: The object if found, None otherwise.)");

    class_Objects.def(
        "find",
        [](SceneObjects& self, std::string_view name) -> py::list
        {
            py::list ret;
            auto     objects = self.scene->objects().find(name);
            for(auto& obj : objects)
            {
                ret.append(self.own(std::move(obj)));
            }
            return ret;
        },
        py::arg("name"),
        R"(Find all objects with the given name.
Args:
    name: Object name.
Returns:
    list: List of objects with the given name.)");

    class_Objects.def(
        "destroy",
        [](SceneObjects& self, IndexT id) { self.scene->objects().destroy(id); },
        py::arg("id"),
        R"(Destroy an object by ID.
Args:
    id: Object ID to destroy.)");

    class_Objects.def(
        "size",
        [](SceneObjects& self) { return self.scene->objects().size(); },
        R"(Get the number of objects in the collection.
Returns:
    int: Number of objects.)");

    class_Objects.def(
        "created_count",
        [](SceneObjects& self) { return self.scene->objects().created_count(); },
        R"(Get the number of object IDs allocated since Scene creation.

This is also the exclusive upper bound for object IDs. Unlike size(), it does
not decrease when objects are destroyed.
Returns:
    int: Exclusive upper bound for object IDs.)");

    class_Geometries.def(
        "find",
        [](Scene::Geometries& self, IndexT id)
        {
            auto [geo, rest_geo] = std::move(self).find(id);
            return std::make_pair(geo, rest_geo);
        },
        py::arg("id"),
        R"(Find geometry and rest geometry by ID.
Args:
    id: Geometry ID.
Returns:
    tuple: Pair of (geometry, rest_geometry).)");

    class_Scene.def(
        "diff_sim",
        [](Scene& self) -> DiffSim& { return self.diff_sim(); },
        py::return_value_policy::reference_internal,
        R"(Get the differential simulator for the scene.
Returns:
    DiffSim: Reference to the differential simulator.)");

    class_Scene.def(
        "__repr__",
        [](const Scene& self) { return fmt::format("{}", self); },
        R"(String representation of the scene.
Returns:
    str: String representation.)");
}
}  // namespace pyuipc::core
