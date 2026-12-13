"""Verify the files on disk independently of the library's path conversion."""
from pathlib import Path
import sys

import numpy as np
import pytest

from uipc import Engine, Exception as UIPCException, Scene, SceneIO, view
from uipc.core import SceneSnapshot
from uipc.geometry import label_surface, trimesh


@pytest.mark.parametrize("directory", ["missing parent", "\u9879\u76ee"])
def test_nested_engine_workspace(tmp_path, directory):
    path = tmp_path / directory / "simulation"
    engine = Engine("none", str(path))
    assert Path(engine.workspace()) == path
    assert path.is_dir()
    assert list(tmp_path.iterdir()) == [path.parent]


def test_workspace_parent_must_be_a_directory(tmp_path):
    parent = tmp_path / "existing file"
    parent.write_bytes(b"preserve")
    with pytest.raises(UIPCException, match="workspace"):
        Engine("none", str(parent / "run"))
    assert parent.read_bytes() == b"preserve"


def test_embedded_null_does_not_truncate_path(tmp_path):
    existing = tmp_path / "existing.json"
    existing.write_bytes(b"preserve")
    with pytest.raises(UIPCException, match="null character"):
        SceneIO(Scene()).save(str(existing) + "\0suffix.json")
    assert existing.read_bytes() == b"preserve"
    with pytest.raises(UIPCException, match="null character"):
        Engine("none", str(tmp_path / "partial") + "\0suffix")
    assert not (tmp_path / "partial").exists()


@pytest.mark.skipif(sys.platform != "win32", reason="question marks are valid POSIX filenames")
def test_invalid_windows_paths_report_io_errors(tmp_path):
    path = tmp_path / "invalid?directory"
    with pytest.raises(UIPCException, match="workspace"):
        Engine("none", str(path))
    with pytest.raises(UIPCException, match="directory"):
        SceneIO(Scene()).save(str(path / "snapshot.json"))


@pytest.mark.parametrize("extension", ["json", "bson"])
def test_missing_scene_file_does_not_create_directories(tmp_path, extension):
    path = tmp_path / "\u9879\u76ee" / f"missing.{extension}"
    with pytest.raises(UIPCException, match="for reading"):
        SceneIO.load(str(path))
    with pytest.raises(UIPCException, match="for reading"):
        SceneIO(Scene()).update(str(path))
    assert not path.parent.exists()


@pytest.mark.parametrize("extension", ["json", "bson"])
def test_utf8_scene_and_commit(tmp_path, extension):
    source = Scene()
    parameters = source.diff_sim().parameters()
    parameters.resize(1)
    view(parameters)[:] = [0.25]
    reference = SceneSnapshot(source)
    io = SceneIO(source)
    path = tmp_path / "\u9879\u76ee" / f"sc\u00e8ne.{extension}"
    io.save(str(path))
    assert path.is_file()
    target = SceneIO.load(str(path))
    np.testing.assert_array_equal(target.diff_sim().parameters().view(), [0.25])

    view(parameters)[:] = [0.75]
    changes = path.parent / f"\u66f4\u65b0.{extension}"
    assert io.commit(reference, str(changes)) is None
    assert changes.is_file()
    assert SceneIO(target).update(str(changes)) is None
    np.testing.assert_array_equal(target.diff_sim().parameters().view(), [0.75])


def test_utf8_scene_surface(tmp_path):
    scene = Scene()
    mesh = trimesh(np.eye(3), np.array([[0, 1, 2]], dtype=np.int32))
    label_surface(mesh)
    scene.objects().create("triangle").geometries().create(mesh)
    path = tmp_path / "simulation" / "\u8868\u9762.obj"
    SceneIO(scene).write_surface(str(path))
    assert "\nf " in path.read_text(encoding="utf-8")


@pytest.mark.cuda
def test_utf8_checkpoint(tmp_path):
    from test_solver_history import make_world

    path = tmp_path / "\u4eff\u771f\u6d4b\u8bd5"
    path.mkdir()
    scene, engine, world, slot = make_world(path, Scene.default_config(), vx=1.0)
    world.advance()
    world.retrieve()
    expected = slot.geometry().positions().view().copy()
    assert world.dump()
    assert (path / "systems.json").is_file()
    assert (path / "sanity_check").is_dir()
    for name in ("state.1.json", "q.1", "update.1"):
        assert any((path / "dump").rglob(name)), name
    assert list(tmp_path.iterdir()) == [path]

    for args in ((1,), ()):
        world.advance()
        assert world.recover(*args)
        world.retrieve()
        assert world.frame() == 1 and world.is_valid()
        np.testing.assert_array_equal(slot.geometry().positions().view(), expected)
