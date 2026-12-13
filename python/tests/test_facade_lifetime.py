import gc
import weakref

import numpy as np
import pytest

from uipc import Engine, Scene, SceneIO, World, view
from uipc.backend import AnimatorVisitor, SceneVisitor
from uipc.geometry import pointcloud


@pytest.mark.parametrize("get", [
    lambda s: s.config(), lambda s: s.objects(), lambda s: s.geometries(),
    lambda s: s.contact_tabular().contact_models(),
    lambda s: s.subscene_tabular().subscene_models(),
    SceneIO,
    lambda s: SceneVisitor(s).geometries(),
])
def test_scene_facade_retains_owner(get):
    scene = Scene()
    owner = weakref.ref(scene)
    facade = get(scene)
    del scene
    gc.collect()
    assert owner() is not None
    del facade
    gc.collect()
    assert owner() is None


@pytest.mark.parametrize("lookup", [lambda scene: scene.objects().find(0),
                                    lambda scene: scene.objects().find("body")[0]])
def test_object_lookup_keeps_scene_for_geometry_access(lookup):
    scene = Scene()
    scene.objects().create("body")
    obj = lookup(scene)
    temporary_collections = []
    for _ in range(8):
        objects = scene.objects()
        temporary_collections.append(weakref.ref(objects))
        assert objects.find(obj.id()) is obj
        assert objects.find("body")[0] is obj
    del objects
    assert all(ref() is None for ref in temporary_collections)
    del scene
    gc.collect()
    geometry = obj.geometries()
    owner = weakref.ref(obj)
    del obj
    gc.collect()
    assert owner() is not None
    geometry.create(pointcloud(np.zeros((1, 3))))
    assert geometry.ids().size == 1
    del geometry
    gc.collect()
    assert owner() is None


@pytest.mark.parametrize("method", ["meta", "instances", "vertices", "edges", "triangles", "tetrahedra"])
def test_geometry_facade_retains_owner(method):
    mesh = pointcloud(np.zeros((1, 3)))
    owner = weakref.ref(mesh)
    facade = getattr(mesh, method)()
    del mesh
    gc.collect()
    assert owner() is not None
    del facade
    gc.collect()
    assert owner() is None


@pytest.mark.parametrize("get_span", [lambda slot: slot.view(), view])
def test_string_span_retains_attribute_slot(get_span):
    mesh = pointcloud(np.zeros((1, 3)))
    slot = mesh.vertices().create("label", "v0")
    owner = weakref.ref(slot)
    span = get_span(slot)
    del slot, mesh
    gc.collect()
    assert owner() is not None
    assert span[0] == "v0"
    del span
    gc.collect()
    assert owner() is None


def test_animation_info_owns_per_call_data_after_callback_and_scene_release():
    scene = Scene()
    dt = scene.config().find("dt").view().item()
    calls = []

    def save(info):
        calls.append((info.object().name(), info))

    for i, name in enumerate(("left", "right")):
        obj = scene.objects().create(name)
        obj.geometries().create(pointcloud(np.full((1, 3), float(i))))
        scene.animator().insert(obj, save)
    visitor = AnimatorVisitor(scene.animator())
    visitor.init()
    visitor.init()
    visitor.update()
    del obj, visitor, scene
    gc.collect()
    assert len(calls) == 2 and calls[0][1] is not calls[1][1]
    for name, info in calls:
        assert info.object().name() == name
        assert info.frame() == 0 and info.dt() == dt
        assert len(info.geo_slots()) == len(info.rest_geo_slots()) == 1
        assert info.geo_slots()[0].id() == info.object().geometries().ids()[0]


@pytest.mark.parametrize("capture", ["object", "scene", "animator"])
def test_animation_callback_cycle_is_collectable(capture):
    def make_scene():
        scene = Scene()
        obj = scene.objects().create("object")
        animator = scene.animator()
        target = {"object": obj, "scene": scene, "animator": animator}[capture]

        def callback(info):
            return target

        animator.insert(obj, callback)
        return [weakref.ref(x) for x in (scene, obj, animator, callback)]

    refs = make_scene()
    gc.collect()
    assert all(ref() is None for ref in refs)


@pytest.mark.parametrize("remove_object", [False, True])
def test_animation_callback_released_on_remove(remove_object):
    scene = Scene()
    obj = scene.objects().create("body")
    animator = scene.animator()
    callback = lambda info: None
    ref = weakref.ref(callback)
    animator.insert(obj, callback)
    del callback
    assert ref() is not None
    if remove_object:
        scene.objects().destroy(obj.id())
    else:
        animator.erase(obj.id())
    assert ref() is None
    assert not animator.has_animation(obj.id())


def test_world_owns_python_callbacks_when_scene_wrapper_goes_out_of_scope(tmp_path):
    cfg = Scene.default_config()
    cfg["sanity_check"]["enable"] = False
    scene = Scene(cfg)
    world = World(Engine("none", str(tmp_path)))
    callback = lambda info: None
    ref = weakref.ref(callback)
    scene.animator().insert(scene.objects().create("body"), callback)
    world.init(scene)
    del scene, callback
    gc.collect()
    assert ref() is not None
    del world
    gc.collect()
    assert ref() is None


@pytest.mark.parametrize("register_on_alias", [False, True])
def test_scene_visitor_alias_preserves_animation_callbacks(register_on_alias):
    scene = Scene()
    obj = scene.objects().create("animated")
    calls = []
    if register_on_alias:
        alias = SceneVisitor(scene).get()
        alias.animator().insert(obj, calls.append)
        del alias
    else:
        scene.animator().insert(obj, calls.append)
        alias = SceneVisitor(scene).get()
        assert alias.animator() is scene.animator()
        scene = alias
    gc.collect()
    visitor = AnimatorVisitor(scene.animator())
    visitor.init()
    visitor.update()
    assert len(calls) == 1 and calls[0].object() is obj


@pytest.mark.parametrize("operation", ["erase", "destroy", "insert", "recursive"])
def test_callback_cannot_invalidate_active_animations(operation):
    scene = Scene()
    obj = scene.objects().create("animated")
    slot, _ = obj.geometries().create(pointcloud(np.zeros((1, 3))))
    other = scene.objects().create("other")
    animator = scene.animator()
    visitor = AnimatorVisitor(animator)
    errors = []

    def callback(info):
        try:
            if operation == "erase":
                animator.erase(obj.id())
            elif operation == "destroy":
                scene.objects().destroy(obj.id())
            elif operation == "insert":
                animator.insert(other, lambda _: None)
            else:
                visitor.update()
        except Exception as error:
            errors.append(str(error))

    animator.insert(obj, callback)
    visitor.init()
    visitor.update()
    assert len(errors) == 1 and "during an animation callback" in errors[0]
    assert animator.animation_ids() == [obj.id()]
    assert scene.geometries().find(slot.id())[0] is slot
    scene.objects().destroy(obj.id())
    assert animator.animation_count() == 0
