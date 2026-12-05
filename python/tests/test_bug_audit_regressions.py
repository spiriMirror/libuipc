"""Regression tests for bugs identified and fixed during the full codebase audit."""

import numpy as np
import pytest

import uipc
from uipc import Engine, Logger, Matrix4x4, Scene, Vector3, World, builtin, view
from uipc.constitution import (
    AffineBodyConstitution,
    ElasticModuli,
    FiniteElementExternalForce,
    Particle,
    SoftVertexStitch,
    StableNeoHookean,
)
from uipc.geometry import (
    ground,
    label_surface,
    label_triangle_orient,
    pointcloud,
    tetmesh,
)

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason

requires_cuda = pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason)


def make_tet_cube(size=0.2, offset=(0.0, 0.0, 0.0)):
    ox, oy, oz = offset
    vs = (
        np.array(
            [
                [0, 0, 0],
                [1, 0, 0],
                [1, 1, 0],
                [0, 1, 0],
                [0, 0, 1],
                [1, 0, 1],
                [1, 1, 1],
                [0, 1, 1],
            ],
            dtype=np.float64,
        )
        * size
    )
    vs[:, 0] += ox
    vs[:, 1] += oy
    vs[:, 2] += oz
    tets = np.array(
        [
            [0, 1, 3, 4],
            [1, 2, 3, 6],
            [1, 4, 5, 6],
            [3, 4, 6, 7],
            [1, 3, 4, 6],
        ],
        dtype=np.int32,
    )
    m = tetmesh(vs, tets)
    label_surface(m)
    label_triangle_orient(m)
    return m


def test_pybind_attribute_collection_shapes_and_span_bounds():
    """Row vectors (1, N) and 1-element int32 arrays are accepted; Span OOB raises IndexError."""
    m = make_tet_cube(0.2)
    m.vertices().create("f_row3", np.array([[1.0, 2.0, 3.0]], dtype=np.float64))
    m.vertices().create("f_col3", np.array([[1.0], [2.0], [3.0]], dtype=np.float64))
    m.vertices().create("i_scalar1", np.array([7], dtype=np.int32))
    m.vertices().create("i_scalar11", np.array([[9]], dtype=np.int32))
    m.vertices().create("i_row3", np.array([[1, 2, 3]], dtype=np.int32))

    np.testing.assert_allclose(
        np.asarray(m.vertices().find("f_row3").view())[0].reshape(3),
        [1.0, 2.0, 3.0],
    )
    np.testing.assert_array_equal(
        np.asarray(m.vertices().find("i_scalar1").view()).reshape(-1),
        np.full(m.vertices().size(), 7, dtype=np.int32),
    )
    np.testing.assert_array_equal(
        np.asarray(m.vertices().find("i_row3").view())[0].reshape(3),
        [1, 2, 3],
    )

    scene = Scene()
    obj = scene.objects().create("cube")
    obj.geometries().create(m)
    ids = obj.geometries().ids()
    assert len(ids) == 1
    assert ids[-1] == ids[0]
    with pytest.raises(IndexError):
        _ = ids[1]
    with pytest.raises(IndexError):
        _ = ids[-2]


@pytest.mark.cuda
@requires_cuda
def test_adaptive_kappa_inherited_default_model(tmp_path):
    """Adaptive default_model(mu, -1) updates inherited (0, 1) and (1, 1) pairs."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.02
    cfg["contact"]["d_hat"] = 0.02
    scene = Scene(cfg)
    ct = scene.contact_tabular()
    ct.default_model(0.3, -1.0)
    e_cube = ct.create("cube_elem")

    snh = StableNeoHookean()
    m = make_tet_cube(0.2, (0.0, 0.015, 0.0))
    snh.apply_to(m, ElasticModuli.lame(1e5, 1e5), 1e3)
    e_cube.apply_to(m)

    obj = scene.objects().create("cube")
    gs, _ = obj.geometries().create(m)
    scene.objects().create("ground").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "ws_adaptive_inherited"))
    world = World(engine)
    world.init(scene)
    for _ in range(5):
        world.advance()
        world.retrieve()
        assert world.is_valid()
        pos = np.asarray(gs.geometry().positions().view()).reshape(-1, 3)
        assert pos[:, 1].min() > 0.0


@pytest.mark.cuda
@requires_cuda
def test_mixed_abd_fem_adaptive_gradient_isolation(tmp_path):
    """GlobalLinearSystem::compute_gradient slices gradients per subsystem without clobbering."""
    Logger.set_level(Logger.Level.Warn)

    def run_scene(second_is_fem):
        cfg = Scene.default_config()
        cfg["dt"] = 0.02
        cfg["contact"]["d_hat"] = 0.02
        scene = Scene(cfg)
        scene.contact_tabular().default_model(0.3, -1.0)

        abd = AffineBodyConstitution()
        m_abd = make_tet_cube(0.2, (0.0, 0.005, 0.0))
        abd.apply_to(m_abd, 1e6)
        o_abd = scene.objects().create("abd_cube")
        gs_abd, _ = o_abd.geometries().create(m_abd)

        # Second cube placed above (out of contact) with identical geometry & mass
        # so scene diagonal and meanMass match identically between ABD+ABD and ABD+FEM.
        m_other = make_tet_cube(0.2, (0.0, 0.35, 0.0))
        if second_is_fem:
            StableNeoHookean().apply_to(m_other, ElasticModuli.lame(1e5, 1e5), 1e3)
        else:
            abd.apply_to(m_other, 1e6)
        scene.objects().create("other_cube").geometries().create(m_other)

        scene.objects().create("ground").geometries().create(ground(0.0))

        ws = tmp_path / f"ws_mixed_{int(second_is_fem)}"
        engine = Engine("cuda", str(ws))
        world = World(engine)
        world.init(scene)
        world.advance()
        world.retrieve()
        assert world.is_valid()
        return np.asarray(gs_abd.geometry().transforms().view()).copy()

    t_abd_abd = run_scene(False)
    t_abd_fem = run_scene(True)
    np.testing.assert_allclose(t_abd_fem, t_abd_abd, rtol=1e-6, atol=1e-6)


@pytest.mark.cuda
@requires_cuda
def test_world_recover_after_failed_advance(tmp_path):
    """World::recover restores validity after a failed advance() on CUDA and allows continuing."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["contact"]["enable"] = False
    cfg["linear_system"]["use_cuda_graph"] = 0
    scene = Scene(cfg)

    snh = StableNeoHookean()
    ext_f = FiniteElementExternalForce()
    m = make_tet_cube(0.2, (0.0, 0.5, 0.0))
    snh.apply_to(m, ElasticModuli.lame(1e5, 1e5), 1e3)
    ext_f.apply_to(m, Vector3.Zero())
    obj = scene.objects().create("fem")
    gs, _ = obj.geometries().create(m)

    fail_once = {"flag": True}

    def anim(info):
        if info.frame() == 2 and fail_once["flag"]:
            fail_once["flag"] = False
            for slot in info.geo_slots():
                g = slot.geometry()
                view(g.vertices().find("external_force"))[:] = np.full((3, 1), np.nan)
        elif info.frame() == 2:
            for slot in info.geo_slots():
                g = slot.geometry()
                view(g.vertices().find("external_force"))[:] = np.zeros((3, 1))

    scene.animator().insert(obj, anim)
    engine = Engine("cuda", str(tmp_path / "ws_recover"))
    world = World(engine)
    world.init(scene)
    assert world.dump()

    world.advance()
    world.retrieve()
    assert world.is_valid()
    assert world.frame() == 1
    assert world.dump()

    world.advance()
    assert not world.is_valid()

    assert world.recover(1)
    assert world.is_valid()
    assert world.frame() == 1

    world.advance()
    world.retrieve()
    assert world.is_valid()
    assert world.frame() == 2
    pos = np.asarray(gs.geometry().positions().view())
    assert np.all(np.isfinite(pos))


@pytest.mark.cuda
@requires_cuda
def test_vertex_behind_half_plane_does_not_abort(tmp_path):
    """Vertex starting behind a half-plane does not produce negative TOI or abort."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["sanity_check"]["enable"] = False
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.0, 1e7)

    p = pointcloud(np.array([[0.0, -0.05, 0.0], [0.0, 0.5, 0.0]], dtype=np.float64))
    label_surface(p)
    Particle().apply_to(p, 1000.0, 0.01)
    scene.objects().create("pts").geometries().create(p)
    scene.objects().create("ground").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "ws_behind_hp"))
    world = World(engine)
    world.init(scene)
    world.advance()
    world.retrieve()
    assert world.is_valid()


@pytest.mark.cuda
@requires_cuda
def test_al_ipc_respects_friction_disabled(tmp_path):
    """AL-IPC produces identical motion for mu=0 and mu=0.8 when friction is disabled."""
    Logger.set_level(Logger.Level.Warn)
    mean_x = {}
    for mu_val in (0.0, 0.8):
        cfg = Scene.default_config()
        cfg["dt"] = 0.01
        cfg["contact"]["constitution"] = "al-ipc"
        cfg["contact"]["friction"]["enable"] = False
        cfg["contact"]["d_hat"] = 0.01
        scene = Scene(cfg)
        scene.contact_tabular().default_model(mu_val, 1e8)

        snh = StableNeoHookean()
        m = make_tet_cube(0.2, (0.0, 0.002, 0.0))
        snh.apply_to(m, ElasticModuli.lame(1e5, 1e5), 1e3)
        vel = m.vertices().find("velocity")
        if vel is None:
            vel = m.vertices().create("velocity", Vector3.Zero())
        view(vel)[:] = np.array([2.0, -1.0, 0.0]).reshape(3, 1)

        obj = scene.objects().create("cube")
        gs, _ = obj.geometries().create(m)
        scene.objects().create("ground").geometries().create(ground(0.0))

        engine = Engine("cuda", str(tmp_path / f"ws_al_fric_{mu_val}"))
        world = World(engine)
        world.init(scene)
        for _ in range(5):
            world.advance()
            world.retrieve()
            assert world.is_valid()
        pos = np.asarray(gs.geometry().positions().view()).reshape(-1, 3)
        mean_x[mu_val] = float(pos[:, 0].mean())

    assert abs(mean_x[0.0] - mean_x[0.8]) < 1e-10


@pytest.mark.cuda
@requires_cuda
def test_abd_arap_compressed_twist_stays_valid(tmp_path):
    """ABD ARAP with compressed F=0.3*I projects negative twist eigenvalues analytically."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.05
    cfg["contact"]["enable"] = False
    scene = Scene(cfg)

    abd = AffineBodyConstitution()
    m = make_tet_cube(0.2, (0.0, 0.5, 0.0))
    abd.apply_to(m, 1e7)
    view(m.meta().find("constitution_uid"))[:] = 2  # ABD ARAP

    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = 0.3 * np.eye(3)
    view(m.transforms())[:] = T

    V = np.zeros((4, 4), dtype=np.float64)
    V[0, 1] = -5.0
    V[1, 0] = 5.0
    vel = m.instances().find("velocity")
    if vel is None:
        vel = m.instances().create("velocity", Matrix4x4.Zero())
    view(vel)[:] = V

    obj = scene.objects().create("abd_arap")
    gs, _ = obj.geometries().create(m)

    engine = Engine("cuda", str(tmp_path / "ws_abd_arap"))
    world = World(engine)
    world.init(scene)
    for _ in range(3):
        world.advance()
        world.retrieve()
        assert world.is_valid()
        Tf = np.asarray(gs.geometry().transforms().view())[0]
        assert np.all(np.isfinite(Tf))


@pytest.mark.cuda
@requires_cuda
def test_fem_mas_multi_mesh_with_unpartitioned_vertices(tmp_path):
    """FEM MAS preconditioner keeps sentinel -1 unpartitioned vertices intact across meshes."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.02
    cfg["contact"]["enable"] = False
    cfg["linear_system"]["fem_preconditioner"] = "mas"
    scene = Scene(cfg)

    snh = StableNeoHookean()
    m1 = make_tet_cube(0.2, (0.0, 0.5, 0.0))
    snh.apply_to(m1, ElasticModuli.lame(1e5, 1e5), 1e3)
    m1.vertices().create("mas_partition_id", np.int32(0))
    scene.objects().create("cube1").geometries().create(m1)

    m2 = make_tet_cube(0.2, (1.0, 0.5, 0.0))
    snh.apply_to(m2, ElasticModuli.lame(1e5, 1e5), 1e3)
    pids2 = m2.vertices().create("mas_partition_id", np.int32(0))
    view(pids2)[:2] = -1  # unpartitioned sentinel vertices on second mesh
    scene.objects().create("cube2").geometries().create(m2)

    engine = Engine("cuda", str(tmp_path / "ws_fem_mas_sentinel"))
    world = World(engine)
    world.init(scene)
    world.advance()
    world.retrieve()
    assert world.is_valid()


@pytest.mark.cuda
@requires_cuda
def test_compressed_soft_vertex_stitch_adjoint_matches_fd(tmp_path):
    """Backward adjoint uses exact unprojected Hessian for compressed SoftVertexStitch."""
    torch = pytest.importorskip("torch")
    from uipc.torch import DiffSimModule, DiffSimParameter

    Logger.set_level(Logger.Level.Warn)

    def eval_case(v0_y, compute_grad, tag):
        cfg = Scene.default_config()
        cfg["dt"] = 0.02
        cfg["contact"]["enable"] = False
        cfg["sanity_check"]["enable"] = False
        cfg["gravity"] = [[0.0], [0.0], [0.0]]
        cfg["newton"]["semi_implicit"]["enable"] = 0
        cfg["newton"]["velocity_tol"] = 1e-12
        cfg["newton"]["velocity_tol_relative"] = 0.0
        cfg["linear_system"]["tol_rate"] = 1e-13
        cfg["linear_system"]["use_cuda_graph"] = 0
        cfg["diff_sim"]["linear_system"]["use_cuda_graph"] = 0
        scene = Scene(cfg)
        param = DiffSimParameter(scene, 1)
        with torch.no_grad():
            param.U().fill_(v0_y)
        param.sync()

        p0 = pointcloud(np.array([[0.0, 0.0, 0.0]]))
        Particle().apply_to(p0, 1000.0, 0.001)
        p0.vertices().create("mass", 1.0)
        view(p0.vertices().find("is_fixed"))[:] = 1

        p1 = pointcloud(np.array([[0.1, 0.02, 0.0]]))
        Particle().apply_to(p1, 1000.0, 0.001)
        p1.vertices().create("mass", 1.0)
        p1.vertices().create("diff/velocity", np.array([-1, 0, -1], dtype=np.int32))
        view(p1.vertices().find(builtin.velocity)).reshape(3)[:] = [0.0, v0_y, 0.0]

        s0, _ = scene.objects().create("p0").geometries().create(p0)
        s1, _ = scene.objects().create("p1").geometries().create(p1)

        stitch = SoftVertexStitch().create_geometry(
            (s0, s1), np.array([[0, 0]], dtype=np.int32), kappa=1e4, rest_length=0.5
        )
        scene.objects().create("stitch").geometries().create(stitch)

        engine = Engine("cuda", str(tmp_path / f"ws_stitch_{tag}"))
        world = World(engine)
        world.init(scene)
        off = int(np.asarray(view(s1.geometry().meta().find(builtin.dof_offset))).item())
        mod = DiffSimModule(
            world,
            1,
            param,
            lambda _: torch.tensor([off, off + 1, off + 2], dtype=torch.int32),
        )
        x = mod()
        loss = x[0] * 0.3 + x[1] * 1.0
        if compute_grad:
            loss.backward()
            return loss.item(), param.U().grad.item()
        return loss.item(), None

    v0 = 0.5
    _, ana = eval_case(v0, True, "ana")
    h = 1e-6
    lp, _ = eval_case(v0 + h, False, "p")
    lm, _ = eval_case(v0 - h, False, "m")
    fd = (lp - lm) / (2 * h)
    rel_err = abs(ana - fd) / max(abs(fd), 1e-12)
    assert rel_err < 1e-5, f"analytical={ana}, fd={fd}, rel_err={rel_err}"


@pytest.mark.cuda
@requires_cuda
def test_per_geometry_dhat_half_plane_friction_adjoint_matches_fd(tmp_path):
    """VertexHalfPlaneFrictionalContactDiffDof uses per-vertex d_hats instead of global d_hat."""
    torch = pytest.importorskip("torch")
    from uipc.torch import DiffSimModule, DiffSimParameter

    Logger.set_level(Logger.Level.Warn)

    def eval_case(vx0, compute_grad, tag):
        cfg = Scene.default_config()
        cfg["dt"] = 0.02
        cfg["contact"]["enable"] = True
        cfg["contact"]["d_hat"] = 0.01
        cfg["contact"]["d_hat_relative"] = 0.0
        cfg["sanity_check"]["enable"] = False
        cfg["gravity"] = [[0.0], [-9.8], [0.0]]
        cfg["newton"]["semi_implicit"]["enable"] = 0
        cfg["newton"]["velocity_tol"] = 1e-12
        cfg["newton"]["velocity_tol_relative"] = 0.0
        cfg["linear_system"]["tol_rate"] = 1e-13
        cfg["linear_system"]["use_cuda_graph"] = 0
        cfg["diff_sim"]["linear_system"]["use_cuda_graph"] = 0
        scene = Scene(cfg)
        scene.contact_tabular().default_model(0.3, 1e5)
        param = DiffSimParameter(scene, 1)
        with torch.no_grad():
            param.U().fill_(vx0)
        param.sync()

        p = pointcloud(np.array([[0.0, 0.02, 0.0]]))
        label_surface(p)
        Particle().apply_to(p, 1000.0, 0.001)
        p.vertices().create("mass", 1.0)
        p.meta().create("d_hat", 0.05)
        p.vertices().create("diff/velocity", np.array([0, -1, -1], dtype=np.int32))
        view(p.vertices().find(builtin.velocity)).reshape(3)[:] = [vx0, -0.1, 0.0]

        obj = scene.objects().create("p_plane")
        slot, _ = obj.geometries().create(p)
        obj.geometries().create(ground(0.0))

        engine = Engine("cuda", str(tmp_path / f"ws_dhat_{tag}"))
        world = World(engine)
        world.init(scene)
        off = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())
        mod = DiffSimModule(
            world,
            2,
            param,
            lambda _: torch.tensor([off, off + 1, off + 2], dtype=torch.int32),
        )
        x = mod()
        loss = x[0] * 1.0 + x[1] * 0.5
        if compute_grad:
            loss.backward()
            return loss.item(), param.U().grad.item()
        return loss.item(), None

    vx0 = 0.4
    _, ana = eval_case(vx0, True, "ana")
    h = 1e-6
    lp, _ = eval_case(vx0 + h, False, "p")
    lm, _ = eval_case(vx0 - h, False, "m")
    fd = (lp - lm) / (2 * h)
    rel_err = abs(ana - fd) / max(abs(fd), 1e-12)
    assert rel_err < 1e-5, f"analytical={ana}, fd={fd}, rel_err={rel_err}"


@pytest.mark.cuda
@requires_cuda
def test_fused_pcg_max_iter_1_consistent_across_graph_modes(tmp_path):
    """LinearFusedPCG max_iter=1 runs 1 iteration consistently across graph modes 0, 1, 2."""
    import re

    torch = pytest.importorskip("torch")
    from uipc.torch import DiffSimModule, DiffSimParameter

    Logger.set_level(Logger.Level.Warn)
    residuals = {}
    for mode in (0, 1, 2):
        cfg = Scene.default_config()
        cfg["dt"] = 0.02
        cfg["contact"]["enable"] = False
        cfg["sanity_check"]["enable"] = False
        cfg["linear_system"]["solver"] = "fused_pcg"
        cfg["linear_system"]["use_cuda_graph"] = mode
        cfg["diff_sim"]["linear_system"]["use_cuda_graph"] = mode
        cfg["diff_sim"]["linear_system"]["max_iter"] = 1
        scene = Scene(cfg)
        param = DiffSimParameter(scene, 1)
        with torch.no_grad():
            param.U().fill_(0.5)
        param.sync()

        m = make_tet_cube(0.2, (0.0, 0.5, 0.0))
        StableNeoHookean().apply_to(m, ElasticModuli.lame(1e5, 1e5), 1e3)
        view(m.vertices().find("is_fixed"))[:2] = 1
        dv = m.vertices().create("diff/velocity", np.array([-1, -1, -1], dtype=np.int32))
        view(dv)[4] = np.array([0, -1, -1], dtype=np.int32).reshape(3, 1)

        slot, _ = scene.objects().create("fem").geometries().create(m)
        engine = Engine("cuda", str(tmp_path / f"ws_pcg1_{mode}"))
        world = World(engine)
        world.init(scene)
        off = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())
        mod = DiffSimModule(
            world,
            1,
            param,
            lambda _: torch.tensor([off + 12], dtype=torch.int32),
        )
        x = mod()
        with pytest.raises(uipc.Exception, match="residual target") as exc_info:
            x.sum().backward()
        m_res = re.search(r"residual target:\s*([0-9.eE+-]+)\s*>", str(exc_info.value))
        assert m_res is not None, str(exc_info.value)
        residuals[mode] = float(m_res.group(1))

    # All three graph modes must execute exactly 1 PCG step and land on the same residual
    # (much smaller than the 0-iteration residual ~1.13).
    assert residuals[0] < 0.1
    assert residuals[0] == pytest.approx(residuals[1], rel=1e-12, abs=1e-12)
    assert residuals[0] == pytest.approx(residuals[2], rel=1e-12, abs=1e-12)


@pytest.mark.cuda
@requires_cuda
def test_half_plane_1ulp_and_subthickness_ccd_no_tunneling(tmp_path):
    """Half-plane CCD prevents tunneling on 1-ULP gaps at large coordinates and sub-thickness offsets."""
    Logger.set_level(Logger.Level.Warn)

    # 1) Zero-thickness particle 1 ULP above plane y = 100.0 moving downward fast
    cfg = Scene.default_config()
    cfg["dt"] = 0.02
    cfg["contact"]["enable"] = True
    cfg["contact"]["d_hat"] = 0.01
    cfg["contact"]["d_hat_relative"] = 0.0
    cfg["sanity_check"]["enable"] = False
    cfg["gravity"] = [[0.0], [-50.0], [0.0]]
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.0, 1e5)

    y_plane = 100.0
    y0_1ulp = y_plane + np.ldexp(1.0, -46)  # 1 ULP above 100.0
    p1 = pointcloud(np.array([[0.0, y0_1ulp, 0.0]], dtype=np.float64))
    label_surface(p1)
    Particle().apply_to(p1, 1e3, 0.0)
    p1.vertices().create("mass", 1.0)
    view(p1.vertices().find(builtin.velocity)).reshape(3)[:] = [0.0, -50.0, 0.0]

    obj = scene.objects().create("p1")
    slot1, _ = obj.geometries().create(p1)
    obj.geometries().create(ground(y_plane))

    engine = Engine("cuda", str(tmp_path / "ws_hp_1ulp"))
    world = World(engine)
    world.init(scene)
    for _ in range(3):
        world.advance()
        assert world.is_valid()
        world.retrieve()
        y_cur = float(view(slot1.geometry().positions()).reshape(-1, 3)[0, 1])
        assert y_cur > y_plane, f"Particle tunneled through half-plane: y={y_cur}"

    # 2) Positive-thickness particle starting inside 0 < dst <= thickness still stays above y_plane
    scene2 = Scene(cfg)
    scene2.contact_tabular().default_model(0.0, 1e5)
    p2 = pointcloud(np.array([[0.0, y_plane + 0.002, 0.0]], dtype=np.float64))
    label_surface(p2)
    Particle().apply_to(p2, 1e3, 0.005)  # dst = 0.002 < thickness = 0.005
    p2.vertices().create("mass", 1.0)
    view(p2.vertices().find(builtin.velocity)).reshape(3)[:] = [0.0, -50.0, 0.0]
    obj2 = scene2.objects().create("p2")
    slot2, _ = obj2.geometries().create(p2)
    obj2.geometries().create(ground(y_plane))

    engine2 = Engine("cuda", str(tmp_path / "ws_hp_subthick"))
    world2 = World(engine2)
    world2.init(scene2)
    world2.advance()
    assert world2.is_valid()
    world2.retrieve()
    y_cur2 = float(view(slot2.geometry().positions()).reshape(-1, 3)[0, 1])
    assert y_cur2 > y_plane, f"Sub-thickness particle tunneled below plane: y={y_cur2}"


@pytest.mark.cuda
@requires_cuda
def test_fused_pcg_while_mode_nonfinite_throws_without_poisoning_cuda(tmp_path):
    """Mode 2 (GraphWhile) non-finite rz0 reports Engine error cleanly without CUDA __trap()."""
    Logger.set_level(Logger.Level.Warn)

    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["linear_system"]["solver"] = "fused_pcg"
    cfg["linear_system"]["use_cuda_graph"] = 2
    scene = Scene(cfg)

    m = make_tet_cube(0.2, (0.0, 0.5, 0.0))
    StableNeoHookean().apply_to(m, ElasticModuli.lame(1e5, 1e5), 1e3)
    FiniteElementExternalForce().apply_to(m, Vector3.Zero())
    view(m.vertices().find("is_fixed"))[:2] = 1
    obj = scene.objects().create("bad_fem")
    obj.geometries().create(m)

    inject_nan = {"active": True}

    def anim(info):
        for slot in info.geo_slots():
            g = slot.geometry()
            if info.frame() == 2 and inject_nan["active"]:
                inject_nan["active"] = False
                view(g.vertices().find("external_force"))[:] = np.full((3, 1), np.nan)
            else:
                view(g.vertices().find("external_force"))[:] = np.zeros((3, 1))

    scene.animator().insert(obj, anim)

    engine = Engine("cuda", str(tmp_path / "ws_pcg_nan"))
    world = World(engine)
    world.init(scene)
    assert world.dump()
    world.advance()
    assert world.is_valid()
    assert world.dump()

    # Frame 2 injects NaN external_force -> Mode 2 setup sees rz0=NaN and throws
    # catchable uipc::Exception instead of __trap() poisoning the CUDA context.
    world.advance()
    assert not world.is_valid()

    # Recovering to Frame 1 and advancing again in the SAME process succeeds cleanly.
    assert world.recover(1)
    assert world.is_valid()
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]
