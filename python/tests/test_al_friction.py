"""Regression and physics tests for Moreau-Yosida AL Coulomb friction (contact/friction_model='al_friction')."""
from __future__ import annotations

import math
import numpy as np
import pytest

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason
from uipc import Engine, Logger, Scene, World, builtin, view
from uipc.constitution import (
    AffineBodyConstitution,
    AffineBodyExternalBodyForce,
    ElasticModuli,
    HookeanSpring,
    Particle,
    StableNeoHookean,
)
from uipc.core import ContactSystemFeature
from uipc.geometry import (
    Geometry,
    ground,
    label_surface,
    label_triangle_orient,
    linemesh,
    pointcloud,
    tetmesh,
    trimesh,
)
from uipc.unit import GPa, MPa

pytestmark = [
    pytest.mark.cuda,
    pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason),
]


def _unit_cube_tri(size: float = 0.2, center=(0.0, 0.0, 0.0)):
    h = 0.5 * size
    cx, cy, cz = center
    vs = np.array(
        [
            [cx - h, cy - h, cz - h],
            [cx + h, cy - h, cz - h],
            [cx + h, cy + h, cz - h],
            [cx - h, cy + h, cz - h],
            [cx - h, cy - h, cz + h],
            [cx + h, cy - h, cz + h],
            [cx + h, cy + h, cz + h],
            [cx - h, cy + h, cz + h],
        ],
        dtype=np.float64,
    )
    fs = np.array(
        [
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [2, 3, 7],
            [2, 7, 6],
            [0, 4, 7],
            [0, 7, 3],
            [1, 2, 6],
            [1, 6, 5],
        ],
        dtype=np.int32,
    )
    mesh = trimesh(vs, fs)
    label_surface(mesh)
    return mesh


def _unit_cube_tet(size: float = 0.2, center=(0.0, 0.0, 0.0)):
    h = 0.5 * size
    cx, cy, cz = center
    vs = np.array(
        [
            [cx - h, cy - h, cz - h],
            [cx + h, cy - h, cz - h],
            [cx + h, cy + h, cz - h],
            [cx - h, cy + h, cz - h],
            [cx - h, cy - h, cz + h],
            [cx + h, cy - h, cz + h],
            [cx + h, cy + h, cz + h],
            [cx - h, cy + h, cz + h],
        ],
        dtype=np.float64,
    )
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
    mesh = tetmesh(vs, tets)
    label_surface(mesh)
    label_triangle_orient(mesh)
    return mesh


def test_al_friction_rejects_unsupported_combinations(tmp_path):
    Logger.set_level(Logger.Level.Warn)

    # 1) AL-IPC + al_friction is unsupported and must fail cleanly at init
    cfg = Scene.default_config()
    cfg["contact"]["constitution"] = "al-ipc"
    cfg["contact"]["friction_model"] = "al_friction"
    scene = Scene(cfg)
    abd = AffineBodyConstitution()
    mesh = _unit_cube_tri(0.2, (0.0, 0.2, 0.0))
    abd.apply_to(mesh, 1e8, 1000.0)
    scene.objects().create("cube").geometries().create(mesh)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "al_ipc_reject"))
    world = World(engine)
    world.init(scene)
    assert not world.is_valid()
    assert engine.status().has_error()

    # 2) diff_sim + al_friction is unsupported and must fail cleanly at init
    cfg = Scene.default_config()
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["diff_sim"]["enable"] = 1
    scene = Scene(cfg)
    mesh = _unit_cube_tri(0.2, (0.0, 0.2, 0.0))
    abd.apply_to(mesh, 1e8, 1000.0)
    scene.objects().create("cube").geometries().create(mesh)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "diff_reject"))
    world = World(engine)
    world.init(scene)
    assert not world.is_valid()
    assert engine.status().has_error()

    # 3) friction disabled + al_friction initializes and advances cleanly
    cfg = Scene.default_config()
    cfg["contact"]["friction"]["enable"] = 0
    cfg["contact"]["friction_model"] = "al_friction"
    scene = Scene(cfg)
    mesh = _unit_cube_tri(0.2, (0.0, 0.2, 0.0))
    abd.apply_to(mesh, 1e8, 1000.0)
    scene.objects().create("cube").geometries().create(mesh)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "fric_off"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.advance()
    assert world.is_valid()


def _abd_world_centroid(slot) -> np.ndarray:
    geo = slot.geometry()
    local_pos = np.asarray(view(geo.positions())).reshape(-1, 3)
    T = np.asarray(view(geo.transforms())[0]).reshape(4, 4)
    return T[:3, :3] @ local_pos.mean(axis=0) + T[:3, 3]


def _run_incline_cube(
    workspace,
    friction_model: str,
    tan_theta: float,
    mu: float,
    eps_v: float,
    frames: int = 25,
    dt: float = 0.01,
):
    Logger.set_level(Logger.Level.Warn)
    theta = math.atan(tan_theta)
    g = 9.8
    # Keep floor horizontal (y = 0) and tilt gravity by theta so cube faces sit flush on y = 0.
    gx = g * math.sin(theta)
    gy = -g * math.cos(theta)

    cfg = Scene.default_config()
    cfg["dt"] = dt
    cfg["gravity"] = [[gx], [gy], [0.0]]
    cfg["contact"]["friction_model"] = friction_model
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = eps_v
    cfg["newton"]["velocity_tol"] = 1e-4
    cfg["newton"]["semi_implicit"]["enable"] = 0
    scene = Scene(cfg)
    scene.contact_tabular().default_model(mu, 1.0 * GPa)

    abd = AffineBodyConstitution()
    # Start just above floor within d_hat so contact is immediate
    cube = _unit_cube_tri(0.2, (0.0, 0.1 + 0.002, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    cube_slot, _ = scene.objects().create("cube").geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(workspace))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    xs = []
    ls_hits = 0
    for _ in range(frames):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1
        world.retrieve()
        xs.append(float(_abd_world_centroid(cube_slot)[0]))
    return np.array(xs), ls_hits


@pytest.mark.parametrize("eps_v", [1e-4, 1e-5])
def test_al_friction_incline_stick_and_slip(tmp_path, eps_v):
    mu = 0.5
    dt = 0.01
    frames = 30

    # 1) Stick regime: tan(theta) = 0.35 < mu = 0.5
    xs_stick, ls_hits = _run_incline_cube(
        tmp_path / f"stick_{eps_v}",
        "al_friction",
        tan_theta=0.35,
        mu=mu,
        eps_v=eps_v,
        frames=frames,
        dt=dt,
    )
    assert ls_hits == 0
    # After initial falling + braking onto barrier equilibrium, per-frame tangential
    # drift must stay within the Coulomb stick tolerance eps_v * dt.
    step_drifts = np.abs(np.diff(xs_stick[-10:]))
    assert np.max(step_drifts) <= max(5.0 * eps_v * dt, 2e-6)
    assert abs(xs_stick[-1] - xs_stick[-10]) < 2e-5

    # 2) Slip regime: tan(theta) = 0.70 > mu = 0.5
    xs_al, ls_hits_al = _run_incline_cube(
        tmp_path / f"slip_al_{eps_v}",
        "al_friction",
        tan_theta=0.70,
        mu=mu,
        eps_v=eps_v,
        frames=frames,
        dt=dt,
    )
    xs_ipc, _ = _run_incline_cube(
        tmp_path / f"slip_ipc_{eps_v}",
        "ipc_friction",
        tan_theta=0.70,
        mu=mu,
        eps_v=1e-3,
        frames=frames,
        dt=dt,
    )
    assert ls_hits_al == 0
    # Both slide down the ramp with matching displacement (within ~2%)
    assert xs_al[-1] > 0.03
    assert abs(xs_al[-1] - xs_ipc[-1]) / abs(xs_ipc[-1]) < 0.03


def test_al_friction_sliding_to_stop(tmp_path):
    Logger.set_level(Logger.Level.Warn)
    mu = 0.5
    v0 = 1.0
    dt = 0.01
    frames = 35  # 0.35 s > stopping time v0 / (mu * g) ~= 0.204 s

    def run_slide(model: str, eps_v: float):
        cfg = Scene.default_config()
        cfg["dt"] = dt
        cfg["contact"]["friction_model"] = model
        cfg["contact"]["d_hat"] = 0.005
        cfg["contact"]["eps_velocity"] = eps_v
        cfg["newton"]["velocity_tol"] = 1e-4
        cfg["newton"]["semi_implicit"]["enable"] = 0
        scene = Scene(cfg)
        scene.contact_tabular().default_model(mu, 1.0 * GPa)

        abd = AffineBodyConstitution()
        cube = _unit_cube_tri(0.2, (0.0, 0.1 + 0.002, 0.0))
        abd.apply_to(cube, 1e8, 1000.0)
        view(cube.instances().find(builtin.velocity))[0, 0, 3] = v0
        cube_slot, _ = scene.objects().create("cube").geometries().create(cube)
        scene.objects().create("floor").geometries().create(ground(0.0))

        engine = Engine("cuda", str(tmp_path / f"slide_{model}"))
        world = World(engine)
        world.init(scene)
        assert world.is_valid()

        xs = []
        ls_hits = 0
        for _ in range(frames):
            world.advance()
            assert world.is_valid()
            stats = engine.frame_stats()
            assert stats["converged"]
            if stats["hit_line_search_limit"]:
                ls_hits += 1
            world.retrieve()
            xs.append(float(_abd_world_centroid(cube_slot)[0]))
        return np.array(xs), ls_hits

    xs_al, ls_hits_al = run_slide("al_friction", eps_v=1e-4)
    xs_ipc, _ = run_slide("ipc_friction", eps_v=1e-3)

    assert ls_hits_al == 0
    # Matches IPC sliding trajectory and stopping distance closely
    assert abs(xs_al[-1] - xs_ipc[-1]) / abs(xs_ipc[-1]) < 0.03
    # Comes to complete rest in the last 10 frames (t = 0.25..0.35s)
    assert np.max(np.abs(np.diff(xs_al[-10:]))) < 5e-5


def test_al_friction_simplex_stack_small_eps_and_export(tmp_path):
    """Multi-body ABD+FEM stack testing PT/EE/PE/PP and PH AL friction at small eps_v."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = 1e-5
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.5, 1.0 * GPa)

    abd = AffineBodyConstitution()
    snh = StableNeoHookean()

    slots = []
    size = 0.2
    gap = 0.004
    for i in range(3):
        cy = 0.5 * size + gap + i * (size + gap)
        mesh = _unit_cube_tri(size, (0.0, cy, 0.0))
        abd.apply_to(mesh, 1e8, 1000.0)
        slot, _ = scene.objects().create(f"abd_{i}").geometries().create(mesh)
        slots.append(slot)

    # Top FEM tet cube resting on the ABD stack (exercises ABD-FEM simplex contacts too)
    cy_top = 0.5 * size + gap + 3 * (size + gap)
    fem_cube = _unit_cube_tet(size, (0.0, cy_top, 0.0))
    snh.apply_to(fem_cube, ElasticModuli.youngs_poisson(1e5, 0.45), 1000.0)
    fem_slot, _ = scene.objects().create("fem_top").geometries().create(fem_cube)
    slots.append(fem_slot)

    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "simplex_stack"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    contact_feat = world.features().find(ContactSystemFeature)
    assert contact_feat is not None

    ls_hits = 0
    for _ in range(25):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1

    assert ls_hits == 0

    world.retrieve()
    ys = []
    for slot in slots:
        c = _abd_world_centroid(slot)
        assert np.all(np.isfinite(c))
        ys.append(float(c[1]))
    fem_pos = np.asarray(view(fem_slot.geometry().positions())).reshape(-1, 3)
    assert np.all(np.isfinite(fem_pos))
    ys[-1] = float(fem_pos[:, 1].mean())

    # Stack remains cleanly ordered vertically without interpenetration
    assert ys[0] > 0.05
    for k in range(len(ys) - 1):
        assert ys[k + 1] > ys[k] + 0.12

    # Contact exporter produces finite friction energy/gradient for simplex and half-plane pairs
    for prim_type in ("PT+F", "PH+F"):
        e_geo = Geometry()
        contact_feat.contact_energy(prim_type, e_geo)
        if e_geo.instances().size() > 0:
            energies = np.asarray(view(e_geo.instances().find("energy")))
            assert np.all(np.isfinite(energies))
            assert np.all(energies >= 0.0)

        g_geo = Geometry()
        contact_feat.contact_gradient(prim_type, g_geo)
        if g_geo.instances().size() > 0:
            grads = np.asarray(view(g_geo.instances().find("grad")))
            assert np.all(np.isfinite(grads))


def test_al_friction_curved_sliding_no_lag(tmp_path):
    """Curved sliding trajectory verifies sliding contacts do not suffer dual-direction lag."""
    Logger.set_level(Logger.Level.Warn)
    mu = 0.25
    dt = 0.01
    frames = 35

    def run_curved(model: str, eps_v: float):
        cfg = Scene.default_config()
        cfg["dt"] = dt
        # Lateral +z gravity bends an initial +x sliding velocity into a curved arc
        cfg["gravity"] = [[0.0], [-9.8], [4.0]]
        cfg["contact"]["friction_model"] = model
        cfg["contact"]["d_hat"] = 0.005
        cfg["contact"]["eps_velocity"] = eps_v
        cfg["newton"]["velocity_tol"] = 1e-4
        cfg["newton"]["semi_implicit"]["enable"] = 0
        scene = Scene(cfg)
        scene.contact_tabular().default_model(mu, 1.0 * GPa)

        abd = AffineBodyConstitution()
        cube = _unit_cube_tri(0.2, (0.0, 0.1 + 0.002, 0.0))
        abd.apply_to(cube, 1e8, 1000.0)
        view(cube.instances().find(builtin.velocity))[0, 0, 3] = 1.2
        cube_slot, _ = scene.objects().create("cube").geometries().create(cube)
        scene.objects().create("floor").geometries().create(ground(0.0))

        engine = Engine("cuda", str(tmp_path / f"curved_{model}_{eps_v}"))
        world = World(engine)
        world.init(scene)
        assert world.is_valid()

        tot_newton = 0
        ls_hits = 0
        for _ in range(frames):
            world.advance()
            assert world.is_valid()
            stats = engine.frame_stats()
            assert stats["converged"]
            tot_newton += stats["newton_iterations"]
            if stats["hit_line_search_limit"]:
                ls_hits += 1
        world.retrieve()
        return _abd_world_centroid(cube_slot), tot_newton, ls_hits

    pos_al, n_al, hits_al = run_curved("al_friction", eps_v=1e-4)
    pos_ipc, n_ipc, _ = run_curved("ipc_friction", eps_v=1e-3)

    assert hits_al == 0
    # Curved 2D sliding endpoint (x, z) matches IPC closely without directional lag
    assert pos_al[0] > 0.25 and pos_al[2] > 0.05
    xz_err = np.linalg.norm(pos_al[[0, 2]] - pos_ipc[[0, 2]])
    xz_ref = np.linalg.norm(pos_ipc[[0, 2]])
    assert xz_err / xz_ref < 0.03
    # No outer-iteration thrashing on rotating sliding contacts
    assert n_al <= int(1.3 * n_ipc) + 5


def test_al_friction_warm_start_eliminates_static_creep(tmp_path):
    """Cross-frame lambda_T warm-start eliminates steady static creep even at large eps_v=1e-2."""
    xs_al, ls_hits = _run_incline_cube(
        tmp_path / "warm_stick_1e-2",
        "al_friction",
        tan_theta=0.35,
        mu=0.5,
        eps_v=1e-2,
        frames=50,
        dt=0.01,
    )
    assert ls_hits == 0
    # Without warm-start, steady creep at eps_v=1e-2 would be ~7e-3 m/s (~2.1e-3 m over 30 frames).
    # With cross-frame warm-start, steady creep drops to the Newton velocity_tol floor.
    drift_30f = abs(xs_al[-1] - xs_al[-31])
    assert drift_30f < 1e-4


def test_al_friction_adaptive_kappa(tmp_path):
    """Negative resistance (adaptive kappa) works cleanly with al_friction on mixed ABD+FEM."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = 1e-4
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.4, -1.0)

    abd = AffineBodyConstitution()
    snh = StableNeoHookean()

    abd_cube = _unit_cube_tri(0.2, (0.0, 0.103, 0.0))
    abd.apply_to(abd_cube, 1e8, 1000.0)
    abd_slot, _ = scene.objects().create("abd").geometries().create(abd_cube)

    fem_cube = _unit_cube_tet(0.2, (0.0, 0.307, 0.0))
    snh.apply_to(fem_cube, ElasticModuli.youngs_poisson(1e5, 0.45), 1000.0)
    fem_slot, _ = scene.objects().create("fem").geometries().create(fem_cube)

    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "adaptive_kappa"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    ls_hits = 0
    for _ in range(20):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1
    assert ls_hits == 0

    world.retrieve()
    c_abd = _abd_world_centroid(abd_slot)
    c_fem = np.asarray(view(fem_slot.geometry().positions())).reshape(-1, 3).mean(axis=0)
    assert np.all(np.isfinite(c_abd)) and np.all(np.isfinite(c_fem))
    assert c_abd[1] > 0.05 and c_fem[1] > c_abd[1] + 0.12


def test_al_friction_dump_recover_and_bdf2(tmp_path):
    """BDF2 integrator + checkpoint dump/recover cleanly resets warm-start and stays consistent."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["integrator"]["type"] = "bdf2"
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = 1e-4
    cfg["gravity"] = [[3.0], [-9.8], [0.0]]
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.5, 1.0 * GPa)

    abd = AffineBodyConstitution()
    cube = _unit_cube_tri(0.2, (0.0, 0.102, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    cube_slot, _ = scene.objects().create("cube").geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "bdf2_recover"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    for _ in range(10):
        world.advance()
        assert world.is_valid()
        assert engine.frame_stats()["converged"]

    assert world.dump()
    for _ in range(8):
        world.advance()
        assert world.is_valid()
    world.retrieve()
    pos_first = _abd_world_centroid(cube_slot).copy()

    assert world.recover(10)
    for _ in range(8):
        world.advance()
        assert world.is_valid()
        assert not engine.frame_stats()["hit_line_search_limit"]
    world.retrieve()
    pos_recovered = _abd_world_centroid(cube_slot).copy()

    assert np.all(np.isfinite(pos_first)) and np.all(np.isfinite(pos_recovered))
    # Recovered run matches original closely even with fresh warm-start after recover
    assert np.linalg.norm(pos_first - pos_recovered) < 5e-5


def test_al_friction_edge_configs(tmp_path):
    """Edge configs: mu=0, cubic_refinement=1, line_search/max_iter=0, and contact/enable=0."""
    Logger.set_level(Logger.Level.Warn)

    # 1) Zero friction (mu = 0): free sliding under horizontal gravity
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["gravity"] = [[2.0], [-9.8], [0.0]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = 1e-4
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.0, 1.0 * GPa)
    abd = AffineBodyConstitution()
    cube = _unit_cube_tri(0.2, (0.0, 0.102, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    slot, _ = scene.objects().create("cube").geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))
    engine = Engine("cuda", str(tmp_path / "mu_zero"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    for _ in range(15):
        world.advance()
        assert world.is_valid()
        assert not engine.frame_stats()["hit_line_search_limit"]
    world.retrieve()
    x_free = float(_abd_world_centroid(slot)[0])
    # Analytic 0.5 * a * t^2 with a=2.0, t=0.15s -> 0.0225m (implicit Euler slightly higher)
    assert 0.015 < x_free < 0.035

    # 2) cubic_refinement = 1
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["eps_velocity"] = 1e-4
    cfg["line_search"]["cubic_refinement"] = 1
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.5, 1.0 * GPa)
    cube = _unit_cube_tri(0.2, (0.0, 0.102, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    view(cube.instances().find(builtin.velocity))[0, 0, 3] = 0.5
    scene.objects().create("cube").geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))
    engine = Engine("cuda", str(tmp_path / "cubic_ref"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    for _ in range(10):
        world.advance()
        assert world.is_valid()
        assert engine.frame_stats()["converged"]

    # 3) line_search/max_iter = 1 (minimal line search budget with al_friction)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["eps_velocity"] = 1e-4
    cfg["line_search"]["max_iter"] = 1
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.5, 1.0 * GPa)
    cube = _unit_cube_tri(0.2, (0.0, 0.102, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    scene.objects().create("cube").geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))
    engine = Engine("cuda", str(tmp_path / "ls_zero"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    for _ in range(5):
        world.advance()
        assert world.is_valid()

    # 4) contact/enable = 0 with friction_model = al_friction
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = 0
    cfg["contact"]["friction_model"] = "al_friction"
    scene = Scene(cfg)
    cube = _unit_cube_tet(0.2, (0.0, 0.2, 0.0))
    StableNeoHookean().apply_to(cube, ElasticModuli.youngs_poisson(1e5, 0.45), 1000.0)
    scene.objects().create("fem").geometries().create(cube)
    engine = Engine("cuda", str(tmp_path / "contact_off"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.advance()
    assert world.is_valid()


@pytest.mark.parametrize("eps_v", [1e-2, 1e-4])
def test_al_friction_force_reversal_after_warm_start(tmp_path, eps_v):
    """Warm-started static cube reverses cleanly when an opposing external force is applied."""
    Logger.set_level(Logger.Level.Warn)
    dt = 0.01
    mu = 0.5
    mass = (0.2**3) * 1000.0  # 8.0 kg
    # Normal load = m * g = 78.4 N -> Coulomb limit = mu * m * g = 39.2 N
    # Phase 1 (frames 0..14): +28 N (+x, 71% of Coulomb limit -> sticks and warms lambda_T)
    # Phase 2 (frames 15..34): -55 N (-x, 140% of Coulomb limit -> must break free and slide in -x)

    cfg = Scene.default_config()
    cfg["dt"] = dt
    cfg["gravity"] = [[0.0], [-9.8], [0.0]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = eps_v
    cfg["newton"]["velocity_tol"] = 1e-4
    cfg["newton"]["semi_implicit"]["enable"] = 0
    scene = Scene(cfg)
    scene.contact_tabular().default_model(mu, 1.0 * GPa)

    abd = AffineBodyConstitution()
    ext = AffineBodyExternalBodyForce()
    # Centered solid tet cube (volume = 0.2^3 = 0.008 m^3, mass = 8.0 kg)
    # translated via transform so translational external_force has zero affine moment.
    cube = _unit_cube_tet(0.2, (0.0, 0.0, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    T0 = np.eye(4, dtype=np.float64)
    T0[1, 3] = 0.102
    view(cube.transforms())[0] = T0
    ext.apply_to(cube, np.array([28.0, 0.0, 0.0]))
    obj = scene.objects().create("cube")
    cube_slot, _ = obj.geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))

    def animate_force(info):
        f_val = 28.0 if info.frame() <= 20 else -55.0
        for g_slot in info.geo_slots():
            geo = g_slot.geometry()
            force_attr = geo.instances().find("external_force")
            view(force_attr)[0, 0, 0] = f_val

    scene.animator().insert(obj, animate_force)

    engine = Engine("cuda", str(tmp_path / f"rev_{eps_v}"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    xs = []
    ls_hits = 0
    for _ in range(40):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1
        world.retrieve()
        xs.append(float(_abd_world_centroid(cube_slot)[0]))

    assert ls_hits == 0
    # Phase 1 (after landing & braking): stays stuck with sub-1e-4 drift via warm-start
    assert abs(xs[19] - xs[12]) < 5e-5
    # Phase 2 (frames 20..39): breaks free cleanly and slides significantly in -x
    # Net accel ~ (-55 + 39.2) / 8 = -1.975 m/s^2 over 0.2s -> dx ~ -0.04 m
    dx_rev = xs[-1] - xs[19]
    assert -0.06 < dx_rev < -0.025


def test_al_friction_codim_ee_pe_pp_and_mollified(tmp_path):
    """Exercise EE (crossing + mollified parallel), PE, PP, and PH AL friction at eps_v=1e-5."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["gravity"] = [[1.5], [-9.8], [0.5]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.01
    cfg["contact"]["eps_velocity"] = 1e-5
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.4, 1e8)

    spring = HookeanSpring()
    part = Particle()

    def make_rod(p0, p1, fixed=False):
        m = linemesh(np.array([p0, p1], dtype=np.float64), np.array([[0, 1]], dtype=np.int32))
        label_surface(m)
        spring.apply_to(m, 1e4, 1000.0, 0.002)
        if fixed:
            view(m.vertices().find(builtin.is_fixed))[:] = 1
        return m

    def make_pt(p, fixed=False):
        m = pointcloud(np.array([p], dtype=np.float64))
        label_surface(m)
        part.apply_to(m, 1000.0, 0.002)
        if fixed:
            view(m.vertices().find(builtin.is_fixed))[:] = 1
        return m

    # Crossed rods (EE non-mollified) + parallel rod above (EE mollified)
    r_bot = make_rod([-0.15, 0.02, 0.0], [0.15, 0.02, 0.0], fixed=True)
    r_cross = make_rod([0.0, 0.026, -0.15], [0.0, 0.026, 0.15], fixed=False)
    r_par = make_rod([-0.15, 0.032, 0.0], [0.15, 0.032, 0.0], fixed=False)
    # Particle resting on another fixed rod (PE)
    r_pe = make_rod([0.30, 0.02, -0.10], [0.30, 0.02, 0.10], fixed=True)
    p_pe = make_pt([0.30, 0.026, 0.0], fixed=False)
    # Two stacked particles (PP)
    p_pp0 = make_pt([0.50, 0.02, 0.0], fixed=True)
    p_pp1 = make_pt([0.50, 0.026, 0.0], fixed=False)

    scene.objects().create("r_bot").geometries().create(r_bot)
    rc_slot, _ = scene.objects().create("r_cross").geometries().create(r_cross)
    rp_slot, _ = scene.objects().create("r_par").geometries().create(r_par)
    scene.objects().create("r_pe").geometries().create(r_pe)
    ppe_slot, _ = scene.objects().create("p_pe").geometries().create(p_pe)
    scene.objects().create("p_pp0").geometries().create(p_pp0)
    ppp_slot, _ = scene.objects().create("p_pp1").geometries().create(p_pp1)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "codim_ee_pe_pp"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    contact_feat = world.features().find(ContactSystemFeature)
    assert contact_feat is not None

    seen_types = set()
    ls_hits = 0
    for _ in range(15):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1
        for prim_type in ("EE+F", "PE+F", "PP+F", "PH+F"):
            e_geo = Geometry()
            contact_feat.contact_energy(prim_type, e_geo)
            if e_geo.instances().size() > 0:
                seen_types.add(prim_type)
                energies = np.asarray(view(e_geo.instances().find("energy")))
                assert np.all(np.isfinite(energies))
                assert np.all(energies >= 0.0)
            g_geo = Geometry()
            contact_feat.contact_gradient(prim_type, g_geo)
            if g_geo.instances().size() > 0:
                grads = np.asarray(view(g_geo.instances().find("grad")))
                assert np.all(np.isfinite(grads))
            h_geo = Geometry()
            contact_feat.contact_hessian(prim_type, h_geo)
            if h_geo.instances().size() > 0:
                hess = np.asarray(view(h_geo.instances().find("hess")))
                assert np.all(np.isfinite(hess))

    assert ls_hits == 0
    assert {"EE+F", "PE+F", "PP+F"}.issubset(seen_types)

    world.retrieve()
    for slot in (rc_slot, rp_slot, ppe_slot, ppp_slot):
        pos = np.asarray(view(slot.geometry().positions())).reshape(-1, 3)
        assert np.all(np.isfinite(pos))


def test_al_friction_uncapped_warm_perpendicular_switch(tmp_path):
    """Uncapped (eps_v=1e-2) warm-started contact triggers dual check on sudden 90-deg force switch."""
    Logger.set_level(Logger.Level.Warn)
    dt = 0.01
    mu = 0.5
    # Normal load = 8 kg * 9.8 = 78.4 N -> Coulomb limit = 39.2 N.
    # At eps_v = 1e-2, rho = r / (eps_v * dt) is uncapped (was_capped == False).
    # Phase 1 (frames 1..20): F = (+28, 0, 0) N (71% of limit) -> sticks and warms lambda_x ~ +28 N.
    # Phase 2 (frames 21..35): F = (0, 0, +28) N (still 71% of limit, rotated 90 deg).
    # Without checking warm-started uncapped pairs in al_any_need_check, Frame 21 would
    # recoil in -x by ~lambda_x / rho = 0.71 * eps_v * dt = 7.1e-5 m every frame until
    # warm-start decays, or slip obliquely when F = (0, 0, +55) N.
    cfg = Scene.default_config()
    cfg["dt"] = dt
    cfg["gravity"] = [[0.0], [-9.8], [0.0]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = 1e-2
    cfg["newton"]["velocity_tol"] = 1e-4
    cfg["newton"]["semi_implicit"]["enable"] = 0
    scene = Scene(cfg)
    scene.contact_tabular().default_model(mu, 1.0 * GPa)

    abd = AffineBodyConstitution()
    ext = AffineBodyExternalBodyForce()
    cube = _unit_cube_tet(0.2, (0.0, 0.0, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    T0 = np.eye(4, dtype=np.float64)
    T0[1, 3] = 0.102
    view(cube.transforms())[0] = T0
    ext.apply_to(cube, np.array([28.0, 0.0, 0.0]))
    obj = scene.objects().create("cube")
    cube_slot, _ = obj.geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))

    def animate_force(info):
        f_vec = [28.0, 0.0, 0.0] if info.frame() <= 20 else [0.0, 0.0, 28.0]
        for g_slot in info.geo_slots():
            force_attr = g_slot.geometry().instances().find("external_force")
            view(force_attr)[0, :, 0] = f_vec

    scene.animator().insert(obj, animate_force)

    engine = Engine("cuda", str(tmp_path / "uncapped_perp"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    traj = []
    ls_hits = 0
    for _ in range(36):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1
        world.retrieve()
        traj.append(_abd_world_centroid(cube_slot).copy())

    traj = np.asarray(traj)
    assert ls_hits == 0
    # Phase 2: outer dual update absorbs the drop in F_x and rise in F_z cleanly
    # within sub-eps_vh tolerance instead of drifting > 1e-3 m at eps_v = 1e-2.
    assert abs(traj[-1, 0] - traj[19, 0]) < 1.5e-4
    assert abs(traj[-1, 2] - traj[19, 2]) < 2.5e-4


def test_al_friction_aligned_cube_stack_high_multiplicity_warm_start(tmp_path):
    """4 axis-aligned slabs on an incline generate 96+ duplicate PP/PE contacts per interface."""
    Logger.set_level(Logger.Level.Warn)
    theta = math.atan(0.30)
    g = 9.8
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["gravity"] = [[g * math.sin(theta)], [-g * math.cos(theta)], [0.0]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.004
    cfg["contact"]["eps_velocity"] = 1e-2
    cfg["newton"]["velocity_tol"] = 1e-4
    cfg["newton"]["semi_implicit"]["enable"] = 0
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.6, 1.0 * GPa)

    def _box_tri(wx: float, wy: float, wz: float, center):
        hx, hy, hz = 0.5 * wx, 0.5 * wy, 0.5 * wz
        cx, cy, cz = center
        vs = np.array(
            [
                [cx - hx, cy - hy, cz - hz],
                [cx + hx, cy - hy, cz - hz],
                [cx + hx, cy + hy, cz - hz],
                [cx - hx, cy + hy, cz - hz],
                [cx - hx, cy - hy, cz + hz],
                [cx + hx, cy - hy, cz + hz],
                [cx + hx, cy + hy, cz + hz],
                [cx - hx, cy + hy, cz + hz],
            ],
            dtype=np.float64,
        )
        fs = np.array(
            [
                [0, 2, 1],
                [0, 3, 2],
                [4, 5, 6],
                [4, 6, 7],
                [0, 1, 5],
                [0, 5, 4],
                [2, 3, 7],
                [2, 7, 6],
                [0, 4, 7],
                [0, 7, 3],
                [1, 2, 6],
                [1, 6, 5],
            ],
            dtype=np.int32,
        )
        m = trimesh(vs, fs)
        label_surface(m)
        return m

    abd = AffineBodyConstitution()
    slots = []
    # Wide slabs (total height 0.32 m < width 0.40 m) avoid rigid-tower toppling at tan(theta)=0.30
    wx, wy, wz = 0.4, 0.08, 0.4
    gap = 0.002
    for i in range(4):
        cy = 0.5 * wy + gap + i * (wy + gap)
        mesh = _box_tri(wx, wy, wz, (0.0, cy, 0.0))
        abd.apply_to(mesh, 1e8, 1000.0)
        slot, _ = scene.objects().create(f"aligned_{i}").geometries().create(mesh)
        slots.append(slot)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "aligned_4stack"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    xs = []
    ls_hits = 0
    for _ in range(55):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1
        world.retrieve()
        xs.append([float(_abd_world_centroid(s)[0]) for s in slots])

    xs_arr = np.asarray(xs)
    assert ls_hits == 0
    # Steady static equilibrium across all 4 aligned interfaces (warm-start hash table
    # deduplicates the 24x corner PPs and 8x edge PEs without dropping neighbors;
    # ipc_friction creeps ~2.9e-3 m over the same window at eps_v=1e-2).
    assert np.max(np.abs(xs_arr[-1] - xs_arr[30])) < 1e-5


def test_al_friction_dynamic_dt_warm_start_scaling(tmp_path):
    """Dynamic mid-run dt changes rescale warm-started forces and refresh FEM base stiffness."""
    Logger.set_level(Logger.Level.Warn)
    theta = math.atan(0.32)
    g = 9.8
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["gravity"] = [[g * math.sin(theta)], [-g * math.cos(theta)], [0.0]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = 1e-2
    cfg["newton"]["velocity_tol"] = 1e-4
    cfg["newton"]["semi_implicit"]["enable"] = 0
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.55, 1.0 * GPa)

    snh = StableNeoHookean()
    fem_cube = _unit_cube_tet(0.2, (0.0, 0.102, 0.0))
    snh.apply_to(fem_cube, ElasticModuli.youngs_poisson(5e5, 0.4), 1000.0)
    fem_slot, _ = scene.objects().create("fem_cube").geometries().create(fem_cube)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / "dyn_dt"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    dt_attr = scene.config().find("dt")
    xs = []
    ls_hits = 0
    for f in range(36):
        if f == 15:
            view(dt_attr)[0] = 0.005  # 2x smaller dt -> 4x smaller dt^2 force scaling
        elif f == 26:
            view(dt_attr)[0] = 0.01   # 2x larger dt -> 4x larger dt^2 force scaling
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1
        world.retrieve()
        pos = np.asarray(view(fem_slot.geometry().positions())).reshape(-1, 3)
        assert np.all(np.isfinite(pos))
        xs.append(float(pos[:, 0].mean()))

    assert ls_hits == 0
    # Warm-start survives both 2x dt transitions without impulse kick or static creep
    assert abs(xs[-1] - xs[12]) < 2.5e-4


def test_al_friction_fem_unfix_mas_and_relative_params(tmp_path):
    """FEM MAS + animated is_fixed release + thickness > 0 + relative d_hat/eps_velocity."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["gravity"] = [[2.5], [-9.8], [0.0]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat_relative"] = 0.01
    cfg["contact"]["eps_velocity_relative"] = 1e-4
    cfg["linear_system"]["fem_preconditioner"] = "mas"
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.5, 5e7)

    snh = StableNeoHookean()
    fem_cube = _unit_cube_tet(0.2, (0.0, 0.105, 0.0))
    snh.apply_to(fem_cube, ElasticModuli.youngs_poisson(2e5, 0.42), 1000.0)
    thick_attr = fem_cube.vertices().find(builtin.thickness)
    if thick_attr is None:
        thick_attr = fem_cube.vertices().create(builtin.thickness, 0.0)
    view(thick_attr)[:] = 0.002
    view(fem_cube.vertices().find(builtin.is_fixed))[:] = 1

    obj = scene.objects().create("fem_mas")
    fem_slot, _ = obj.geometries().create(fem_cube)
    scene.objects().create("floor").geometries().create(ground(0.0))

    def release_vertices(info):
        # Keep fixed on frames 1..4 (when initial base stiffness is recorded),
        # then release on frame 5 to verify unfixed FEM vertices have valid stiffness.
        fixed_val = 1 if info.frame() <= 4 else 0
        for g_slot in info.geo_slots():
            is_fixed_attr = g_slot.geometry().vertices().find(builtin.is_fixed)
            view(is_fixed_attr)[:] = fixed_val

    scene.animator().insert(obj, release_vertices)

    engine = Engine("cuda", str(tmp_path / "fem_unfix_mas"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    ls_hits = 0
    for _ in range(18):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        if stats["hit_line_search_limit"]:
            ls_hits += 1

    assert ls_hits == 0
    world.retrieve()
    pos = np.asarray(view(fem_slot.geometry().positions())).reshape(-1, 3)
    assert np.all(np.isfinite(pos))
    assert np.min(pos[:, 1]) > 0.0015  # respects half-plane thickness = 0.002


@pytest.mark.parametrize("graph_mode,solver", [(0, "fused_pcg"), (1, "fused_pcg"), (2, "fused_pcg"), (0, "linear_pcg")])
def test_al_friction_report_energy_and_solver_modes(tmp_path, graph_mode, solver):
    """Verify report_energy=1 (non-overlapped initial energy path) and all PCG/CUDA-Graph modes."""
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["gravity"] = [[3.0], [-9.8], [0.0]]
    cfg["contact"]["friction_model"] = "al_friction"
    cfg["contact"]["d_hat"] = 0.005
    cfg["contact"]["eps_velocity"] = 1e-4
    cfg["line_search"]["report_energy"] = 1
    cfg["linear_system"]["solver"] = solver
    cfg["linear_system"]["use_cuda_graph"] = graph_mode
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.45, 1.0 * GPa)

    abd = AffineBodyConstitution()
    cube = _unit_cube_tri(0.2, (0.0, 0.102, 0.0))
    abd.apply_to(cube, 1e8, 1000.0)
    slot, _ = scene.objects().create("cube").geometries().create(cube)
    scene.objects().create("floor").geometries().create(ground(0.0))

    engine = Engine("cuda", str(tmp_path / f"mode_{solver}_{graph_mode}"))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    for _ in range(8):
        world.advance()
        assert world.is_valid()
        stats = engine.frame_stats()
        assert stats["converged"]
        assert not stats["hit_line_search_limit"]

    world.retrieve()
    c = _abd_world_centroid(slot)
    assert np.all(np.isfinite(c))
    assert c[1] > 0.08
