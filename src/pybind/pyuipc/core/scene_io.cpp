#include <pyuipc/core/scene_io.h>
#include <pyuipc/geometry/attribute_slot.h>
#include <pyuipc/as_numpy.h>
#include <uipc/io/scene_io.h>
#include <uipc/core/scene_snapshot.h>

namespace pyuipc::core
{
using namespace uipc::core;
PySceneIO::PySceneIO(py::module& m)
{
    auto class_SceneIO = py::class_<SceneIO>(
        m, "SceneIO", R"(SceneIO class for loading and saving scenes to/from files and JSON.)");
    class_SceneIO.def(py::init<Scene&>(),
                      py::arg("scene"),
                      py::keep_alive<1, 2>(),
                      R"(Create a SceneIO instance for a scene.
Args:
    scene: Scene to perform I/O operations on.)");
    class_SceneIO.def("write_surface",
                      &SceneIO::write_surface,
                      py::arg("filename"),
                      R"(Write the labeled scene surface to an OBJ file.
Args:
    filename: UTF-8 path ending in .obj.)");
    class_SceneIO.def(
        "simplicial_surface",
        [](SceneIO& self, IndexT dim) { return self.simplicial_surface(dim); },
        py::arg("dim") = -1,
        R"(Get simplicial surface geometry.
Args:
    dim: Dimension of simplices to extract (-1 for all dimensions).
Returns:
    SimplicialComplex: Simplicial surface geometry.)");
    class_SceneIO.def_static(
        "load",
        [](std::string_view filename) { return SceneIO::load(filename); },
        py::arg("filename"),
        R"(Load a scene snapshot from a JSON or BSON file.
Args:
    filename: UTF-8 path ending in .json or .bson.
Returns:
    Scene: Loaded scene.)");
    class_SceneIO.def(
        "save",
        [](SceneIO& self, std::string_view file) { self.save(file); },
        py::arg("filename"),
        R"(Save a scene snapshot to a JSON or BSON file.
Args:
    filename: UTF-8 path ending in .json or .bson.)");
    class_SceneIO.def("to_json",
                      &SceneIO::to_json,
                      R"(Convert scene to JSON representation.
Returns:
    dict: JSON representation of the scene.)");
    class_SceneIO.def_static("from_json",
                             &SceneIO::from_json,
                             py::arg("json"),
                             R"(Create a scene from JSON.
Args:
    json: JSON dictionary representing the scene.
Returns:
    Scene: Scene created from JSON.)");

    class_SceneIO.def(
        "commit",
        [](SceneIO& self, const SceneSnapshot& last, std::string_view filename)
        { return self.commit(last, filename); },
        py::arg("last"),
        py::arg("name"),
        R"(Save the changes since the reference snapshot to a file.
Args:
    last: Last scene snapshot for comparison.
    name: UTF-8 path ending in .json or .bson.)");

    class_SceneIO.def(
        "update",
        [](SceneIO& self, std::string_view filename)
        { return self.update(filename); },
        py::arg("filename"),
        R"(Apply a saved change set to the scene in place.
Args:
    filename: UTF-8 path ending in .json or .bson.)");

    class_SceneIO.def(
        "update_from_json",
        [](SceneIO& self, const Json& json)
        { return self.update_from_json(json); },
        py::arg("commit_json"),
        R"(Apply a JSON change set to the scene in place.
Args:
    commit_json: JSON dictionary containing scene updates.)");

    class_SceneIO.def(
        "commit_to_json",
        [](SceneIO& self, const SceneSnapshot& reference)
        { return self.commit_to_json(reference); },
        py::arg("reference"),
        R"(Commit scene changes to JSON.
Args:
    reference: Reference scene snapshot for comparison.
Returns:
    dict: JSON dictionary containing committed changes.)");

    auto class_SceneSurfaceCache = py::class_<SceneSurfaceCache>(
        m, "SceneSurfaceCache", R"(Topology-aware cache for fast per-frame surface position updates.)");

    py::enum_<SceneSurfaceCache::UpdateStatus>(class_SceneSurfaceCache, "UpdateStatus")
        .value("Unchanged", SceneSurfaceCache::UpdateStatus::Unchanged)
        .value("PositionsUpdated", SceneSurfaceCache::UpdateStatus::PositionsUpdated)
        .value("TopologyRebuilt", SceneSurfaceCache::UpdateStatus::TopologyRebuilt);

    class_SceneSurfaceCache.def(py::init<Scene&, IndexT>(),
                                py::arg("scene"),
                                py::arg("dim") = 2,
                                py::keep_alive<1, 2>(),
                                R"(Create a topology-aware surface cache for a scene.
Args:
    scene: Scene to track.
    dim: Target simplex dimension (-1, 0, 1, or 2).)");
    class_SceneSurfaceCache.def(
        "update",
        [](SceneSurfaceCache& self)
        {
            pyuipc::geometry::sync_surface_views();
            return self.update();
        },
        R"(Synchronize cached surface positions and topology with the scene.
Returns:
    UpdateStatus: Whether nothing changed, only positions changed, or topology was rebuilt.)");
    class_SceneSurfaceCache.def("invalidate",
                                &SceneSurfaceCache::invalidate,
                                R"(Force a full topology and surface rebuild on the next update().)");
    class_SceneSurfaceCache.def(
        "surface",
        [](const SceneSurfaceCache& self) { return self.surface_shared(); },
        R"(Get the merged SimplicialComplex from the latest topology rebuild.)");
    class_SceneSurfaceCache.def(
        "positions",
        [](const SceneSurfaceCache& self)
        {
            auto                buf = self.positions_buffer();
            span<const Vector3> s   = *buf;
            py::capsule owner(new S<const vector<Vector3>>(std::move(buf)),
                              [](void* p) {
                                  delete static_cast<S<const vector<Vector3>>*>(p);
                              });
            return as_numpy(s, owner);
        },
        R"(Get a read-only zero-copy NumPy view of the live surface vertex positions.)");
    class_SceneSurfaceCache.def("dim", &SceneSurfaceCache::dim, R"(Get the target simplex dimension tracked by this cache.)");
}
}  // namespace pyuipc::core
