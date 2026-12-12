from __future__ import annotations

from unittest.mock import MagicMock, patch
import numpy as np
import pytest

from uipc import Scene, SceneIO, Transform, Vector3, view
from uipc.core import SceneSurfaceCache
from uipc.geometry import (
    SimplicialComplex,
    label_surface,
    tetmesh,
    trimesh,
    linemesh,
    pointcloud,
)
from uipc.gui import SceneGUI


def _make_tet_cube() -> SimplicialComplex:
    vs = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
            [1.0, 1.0, 1.0],
        ],
        dtype=np.float64,
    )
    tets = np.array([[0, 1, 2, 3], [1, 2, 3, 4]], dtype=np.int32)
    sc = tetmesh(vs, tets)
    label_surface(sc)
    return sc


def _make_tri_sheet() -> SimplicialComplex:
    vs = np.array(
        [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
        ],
        dtype=np.float64,
    )
    fs = np.array([[0, 1, 2], [1, 3, 2]], dtype=np.int32)
    sc = trimesh(vs, fs)
    label_surface(sc)
    return sc


def test_surface_cache_matches_simplicial_surface_and_tracks_topology():
    scene = Scene(Scene.default_config())
    sio = SceneIO(scene)

    tet_obj = scene.objects().create("tet")
    tet_slot, _ = tet_obj.geometries().create(_make_tet_cube())
    tri_obj = scene.objects().create("tri")
    tri_slot, _ = tri_obj.geometries().create(_make_tri_sheet())

    cache = SceneSurfaceCache(scene, 2)
    status = SceneSurfaceCache.UpdateStatus

    # 1) Initial sync builds topology and matches SceneIO.simplicial_surface(2)
    assert cache.update() == status.TopologyRebuilt
    ref = sio.simplicial_surface(2).positions().view().reshape(-1, 3)
    np.testing.assert_array_equal(cache.positions().reshape(-1, 3), ref)

    # 2) Unmodified frame is a zero-work Unchanged hit
    assert cache.update() == status.Unchanged

    # 3) Rigid/affine transform update takes fast PositionsUpdated path (bit-exact)
    t = Transform.Identity()
    t.translate(Vector3.Values([1.5, -2.0, 0.25]))
    t.scale(1.25)
    view(tet_slot.geometry().transforms())[0] = t.matrix()
    assert cache.update() == status.PositionsUpdated
    ref = sio.simplicial_surface(2).positions().view().reshape(-1, 3)
    np.testing.assert_allclose(cache.positions().reshape(-1, 3), ref, rtol=0.0, atol=1e-14)
    assert cache.update() == status.Unchanged

    # 4) Deforming FEM vertex positions takes fast PositionsUpdated path (bit-exact)
    pos_view = view(tri_slot.geometry().positions())
    pos_view[0] = Vector3.Values([0.1, 0.2, 0.3])
    assert cache.update() == status.PositionsUpdated
    ref = sio.simplicial_surface(2).positions().view().reshape(-1, 3)
    np.testing.assert_array_equal(cache.positions().reshape(-1, 3), ref)

    # 5) In-place topology mutation triggers TopologyRebuilt
    topo_view = view(tri_slot.geometry().triangles().topo())
    topo_view[0] = np.array([0, 2, 1], dtype=np.int32).reshape(3, 1)
    assert cache.update() == status.TopologyRebuilt
    assert cache.update() == status.Unchanged

    # 6) Adding a new geometry triggers TopologyRebuilt
    extra_obj = scene.objects().create("extra")
    extra_obj.geometries().create(_make_tet_cube())
    assert cache.update() == status.TopologyRebuilt
    ref = sio.simplicial_surface(2).positions().view().reshape(-1, 3)
    np.testing.assert_array_equal(cache.positions().reshape(-1, 3), ref)

    # 7) Removing an object triggers TopologyRebuilt
    scene.objects().destroy(extra_obj.id())
    assert cache.update() == status.TopologyRebuilt
    ref = sio.simplicial_surface(2).positions().view().reshape(-1, 3)
    np.testing.assert_array_equal(cache.positions().reshape(-1, 3), ref)

    # 8) Removing all meshes transitions cleanly to empty surface
    scene.objects().destroy(tet_obj.id())
    scene.objects().destroy(tri_obj.id())
    assert cache.update() == status.TopologyRebuilt
    assert cache.positions().reshape(-1, 3).shape == (0, 3)
    assert cache.update() == status.Unchanged


def test_surface_cache_tracks_repeated_writes_and_last_write_before_release():
    scene = Scene()
    slot, _ = scene.objects().create("sheet").geometries().create(_make_tri_sheet())
    cache = SceneSurfaceCache(scene)
    status = SceneSurfaceCache.UpdateStatus
    assert cache.update() == status.TopologyRebuilt

    pos = view(slot.geometry().positions()).reshape(-1, 3)
    other = view(slot.geometry().positions())
    for x in (10., 20., 30.):
        pos[0, 0] = x
        assert cache.update() == status.PositionsUpdated
        assert cache.positions().flat[0] == x
        assert cache.update() == status.Unchanged
    del pos
    other[0, 0, 0] = 40.
    del other
    assert cache.update() == status.PositionsUpdated
    assert cache.positions().flat[0] == 40.
    assert cache.update() == status.Unchanged

    faces = view(slot.geometry().triangles().topo())
    for order in ([0, 2, 1], [0, 1, 2]):
        faces[0, :, 0] = order
        assert cache.update() == status.TopologyRebuilt
        np.testing.assert_array_equal(
            cache.surface().triangles().topo().view(),
            SceneIO(scene).simplicial_surface(2).triangles().topo().view(),
        )
        assert cache.update() == status.Unchanged


def test_surface_cache_line_and_point_dims():
    scene = Scene(Scene.default_config())
    sio = SceneIO(scene)

    l_vs = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=np.float64)
    l_es = np.array([[0, 1]], dtype=np.int32)
    lm = linemesh(l_vs, l_es)
    label_surface(lm)
    l_slot, _ = scene.objects().create("rod").geometries().create(lm)

    p_vs = np.array([[0.0, 1.0, 0.0], [0.0, 2.0, 0.0]], dtype=np.float64)
    pc = pointcloud(p_vs)
    label_surface(pc)
    p_slot, _ = scene.objects().create("pts").geometries().create(pc)

    line_cache = SceneSurfaceCache(scene, 1)
    point_cache = SceneSurfaceCache(scene, 0)
    status = SceneSurfaceCache.UpdateStatus

    assert line_cache.update() == status.TopologyRebuilt
    assert point_cache.update() == status.TopologyRebuilt

    view(l_slot.geometry().positions())[1] = Vector3.Values([2.0, 0.5, 0.0])
    assert line_cache.update() == status.PositionsUpdated
    assert point_cache.update() == status.Unchanged
    np.testing.assert_array_equal(
        line_cache.positions().reshape(-1, 3),
        sio.simplicial_surface(1).positions().view().reshape(-1, 3),
    )

    view(p_slot.geometry().positions())[0] = Vector3.Values([-1.0, 3.0, 0.0])
    assert point_cache.update() == status.PositionsUpdated
    np.testing.assert_array_equal(
        point_cache.positions().reshape(-1, 3),
        sio.simplicial_surface(0).positions().view().reshape(-1, 3),
    )


def test_scene_gui_merge_fast_path_and_topology_rebuild():
    scene = Scene(Scene.default_config())
    tet_obj = scene.objects().create("tet")
    tet_slot, _ = tet_obj.geometries().create(_make_tet_cube())

    mock_mesh = MagicMock()
    mock_mesh.get_edge_width.return_value = 1.5

    with (
        patch("uipc.gui.ps.set_ground_plane_mode"),
        patch("uipc.gui.ps.register_surface_mesh", return_value=mock_mesh) as reg_mesh,
        patch("uipc.gui.ps.remove_surface_mesh") as rem_mesh,
    ):
        sgui = SceneGUI(scene, surf_type="merge")
        tri, line, pts = sgui.register()
        assert tri is mock_mesh
        assert line is None
        assert pts is None
        assert reg_mesh.call_count == 1
        assert mock_mesh.update_vertex_positions.call_count == 0

        # Paused frame: neither register nor update_vertex_positions is called
        sgui.update()
        assert reg_mesh.call_count == 1
        assert mock_mesh.update_vertex_positions.call_count == 0

        # Transform change: only update_vertex_positions is called
        t = Transform.Identity()
        t.translate(Vector3.Values([0.0, 1.0, 0.0]))
        view(tet_slot.geometry().transforms())[0] = t.matrix()
        sgui.update()
        assert reg_mesh.call_count == 1
        assert mock_mesh.update_vertex_positions.call_count == 1

        # Adding a second mesh triggers re-registration and preserves edge width
        sgui.set_edge_width(2.0)
        extra_obj = scene.objects().create("extra")
        extra_obj.geometries().create(_make_tri_sheet())
        sgui.update()
        assert reg_mesh.call_count == 2
        mock_mesh.set_edge_width.assert_called_with(2.0)

        # Removing all meshes removes the Polyscope surface mesh cleanly
        scene.objects().destroy(tet_obj.id())
        scene.objects().destroy(extra_obj.id())
        sgui.update()
        rem_mesh.assert_called_once_with("trimesh", error_if_absent=False)


def test_surface_cache_lifetime_across_rebuilds_and_orient_thickness_stamps():
    import gc
    from uipc import builtin

    scene = Scene(Scene.default_config())
    tri_obj = scene.objects().create("tri")
    tri_sc = _make_tri_sheet()
    tri_sc.triangles().create(builtin.orient, 1)
    tri_sc.vertices().create(builtin.thickness, 0.01)
    tri_slot, _ = tri_obj.geometries().create(tri_sc)

    cache = SceneSurfaceCache(scene, 2)
    status = SceneSurfaceCache.UpdateStatus
    assert cache.update() == status.TopologyRebuilt

    # Hold Python references to surface() and positions() across topology growth
    held_surf = cache.surface()
    held_pos = cache.positions()
    orig_pos_copy = held_pos.copy()

    # Mutating orient or thickness on dim=2 triggers TopologyRebuilt
    view(tri_slot.geometry().triangles().find(builtin.orient))[0] = -1
    assert cache.update() == status.TopologyRebuilt
    view(tri_slot.geometry().vertices().find(builtin.thickness))[0] = 0.05
    assert cache.update() == status.TopologyRebuilt

    # Grow scene significantly so cache reallocates m_positions & replaces m_surface
    for idx in range(8):
        extra = scene.objects().create(f"extra_{idx}")
        extra.geometries().create(_make_tet_cube())
    assert cache.update() == status.TopologyRebuilt

    # Drop cache altogether while held_surf and held_pos remain live
    del cache
    gc.collect()

    assert held_surf.vertices().size() == 4
    np.testing.assert_array_equal(held_pos, orig_pos_copy)


def test_scene_gui_split_zero_instances_and_topology_mutation():
    scene = Scene(Scene.default_config())
    # 0-instance geometry should be skipped cleanly without crashing update()
    zero_sc = _make_tri_sheet()
    zero_sc.instances().resize(0)
    scene.objects().create("zero").geometries().create(zero_sc)

    live_obj = scene.objects().create("live")
    live_slot, _ = live_obj.geometries().create(_make_tri_sheet())

    mock_mesh = MagicMock()
    with (
        patch("uipc.gui.ps.set_ground_plane_mode"),
        patch("uipc.gui.ps.register_surface_mesh", return_value=mock_mesh) as reg_mesh,
        patch("uipc.gui.ps.remove_surface_mesh"),
    ):
        sgui = SceneGUI(scene, surf_type="split")
        sgui.register()
        assert reg_mesh.call_count == 1

        # Normal position update calls update_vertex_positions
        sgui.update()
        assert reg_mesh.call_count == 1
        assert mock_mesh.update_vertex_positions.call_count == 1

        # Same-count connectivity edit triggers re-registration in split mode
        topo_v = view(live_slot.geometry().triangles().topo())
        topo_v[0] = np.array([0, 2, 1], dtype=np.int32).reshape(3, 1)
        sgui.update()
        assert reg_mesh.call_count == 2


def test_resident_thread_destroy_while_python_callback_running():
    import gc
    import threading
    import time
    from uipc._native.pyuipc import ResidentThread

    entered = threading.Event()
    finished = threading.Event()

    rt = ResidentThread()

    def worker_cb():
        entered.set()
        time.sleep(0.03)
        finished.set()

    assert rt.post(worker_cb)
    assert entered.wait(timeout=2.0)
    # Destroying rt on the main thread while holding the GIL must release the GIL
    # during worker.join() so worker_cb (and its py::function deleter) never deadlock.
    del rt
    gc.collect()
    assert finished.is_set()
