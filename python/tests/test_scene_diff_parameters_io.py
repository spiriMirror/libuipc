import numpy as np
import pytest

from uipc import Engine, Scene, SceneIO, World, view
from uipc.core import SceneSnapshot
from uipc.geometry import pointcloud


def make_scene():
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = cfg["sanity_check"]["enable"] = False
    scene = Scene(cfg)
    parameters = scene.diff_sim().parameters()
    parameters.resize(2)
    view(parameters)[:] = [2.5, 99.0]
    mesh = pointcloud(np.array([[1., 0., 0.], [2., 1., 0.]]))
    rest = mesh.copy()
    mesh.vertices().create("diff/position", np.array([0, -1, -1], np.int32))
    scene.objects().create("points").geometries().create(mesh, rest)
    return scene


@pytest.mark.parametrize("format", ["memory", "json", "bson"])
def test_scene_io_preserves_shared_and_unselected_parameters(tmp_path, format):
    scene = make_scene()
    source = World(Engine("none", str(tmp_path / "source")))
    source.init(scene)
    assert source.is_valid()
    if format == "memory":
        loaded = SceneIO.from_json(SceneIO(scene).to_json())
    else:
        path = str(tmp_path / f"scene.{format}")
        SceneIO(scene).save(path)
        loaded = SceneIO.load(path)

    assert loaded.config().find("diff_sim/enable").view().item() == 1
    np.testing.assert_array_equal(loaded.diff_sim().parameters().view(), [2.5, 99.])
    world = World(Engine("none", str(tmp_path / "loaded")))
    world.init(loaded)
    assert world.is_valid()
    slot, _ = loaded.geometries().find(0)
    np.testing.assert_array_equal(slot.geometry().positions().view()[:, 0, 0], [2.5, 2.5])


def test_scene_io_updates_parameters_against_snapshot(tmp_path):
    scene = make_scene()
    reference = SceneSnapshot(scene)
    target = SceneIO.from_json(SceneIO(scene).to_json())
    view(scene.diff_sim().parameters())[:] = [3.5, 42.]
    commit = SceneIO(scene).commit_to_json(reference)
    SceneIO(target).update_from_json(commit)
    np.testing.assert_array_equal(target.diff_sim().parameters().view(), [3.5, 42.])
    world = World(Engine("none", str(tmp_path)))
    world.init(target)
    assert world.is_valid()
    slot, _ = target.geometries().find(0)
    np.testing.assert_array_equal(slot.geometry().positions().view()[:, 0, 0], [3.5, 3.5])


def test_scene_io_does_not_enable_diff_sim_implicitly():
    scene = Scene()
    assert SceneIO.from_json(SceneIO(scene).to_json()).config().find(
        "diff_sim/enable").view().item() == 0
