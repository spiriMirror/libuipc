"""CUDA checks for integrator history, Newton limits and restart consistency."""
import numpy as np
import pytest

from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import AffineBodyConstitution, HookeanSpring, Particle
from uipc.geometry import ground, label_surface, linemesh, pointcloud, tetmesh

pytestmark = pytest.mark.cuda


def make_world(path, config, vx=0.0, abd=False, floor=False):
    scene = Scene(config)
    scene.contact_tabular().default_model(0.8, 1e9)
    obj = scene.objects().create("body")
    if abd:
        mesh = tetmesh(np.vstack((np.zeros(3), np.eye(3))), np.array([[0, 1, 2, 3]], dtype=np.int32))
        AffineBodyConstitution().apply_to(mesh, 1e6, 1000.0)
        view(mesh.instances().find(builtin.velocity))[0, 0, 3] = vx
    else:
        mesh = pointcloud(np.array([[0.0, 0.03, 0.0]]))
        Particle().apply_to(mesh, 1000.0, 0.001)
        view(mesh.vertices().find(builtin.velocity))[0, 0, 0] = vx
    label_surface(mesh)
    scene.contact_tabular().default_element().apply_to(mesh)
    slot, _ = obj.geometries().create(mesh)
    if floor:
        obj.geometries().create(ground(0.0))
    engine = Engine("cuda", str(path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    return scene, engine, world, slot


@pytest.mark.parametrize("abd", [False, True], ids=["fem", "abd"])
def test_bdf2_preserves_initial_velocity(tmp_path, abd):
    cfg = Scene.default_config()
    cfg["dt"] = 0.03
    cfg["gravity"] = [[0.0], [-9.8], [0.0]]
    cfg["integrator"]["type"] = "bdf2"
    scene, engine, world, slot = make_world(tmp_path, cfg, vx=1.0, abd=abd)
    for i in range(1, 4):
        world.advance()
        world.retrieve()
        assert world.is_valid()
        geom = slot.geometry()
        position = geom.transforms().view()[0, :3, 3] if abd else geom.positions().view()[0, :, 0]
        assert position[0] == pytest.approx(i * cfg["dt"], abs=1e-8)
        if i == 1:
            assert world.dump()
    expected = position.copy()
    assert world.recover(1)
    world.advance()
    world.advance()
    world.retrieve()
    actual = geom.transforms().view()[0, :3, 3] if abd else geom.positions().view()[0, :, 0]
    np.testing.assert_allclose(actual, expected, rtol=1e-7, atol=1e-9)


def test_newton_minimum_equals_maximum(tmp_path):
    cfg = Scene.default_config()
    cfg["extras"]["strict_mode"]["enable"] = 1
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    cfg["newton"].update(min_iter=2, max_iter=2)
    cfg["newton"]["semi_implicit"]["enable"] = 0
    scene, engine, world, slot = make_world(tmp_path, cfg)
    world.advance()
    stats = engine.frame_stats()
    assert stats["newton_iterations"] == 2
    assert stats["converged"] and not stats["hit_newton_limit"]


@pytest.mark.parametrize("pipeline", ["ipc", "al-ipc"])
def test_strict_limit_reaches_engine_status(tmp_path, pipeline):
    cfg = Scene.default_config()
    cfg["contact"]["constitution"] = pipeline
    cfg["extras"]["strict_mode"]["enable"] = 1
    cfg["newton"]["max_iter"] = 1
    cfg["newton"]["velocity_tol"] = 1e-12
    scene, engine, world, slot = make_world(tmp_path, cfg, vx=1.0, floor=True)
    world.advance()
    assert engine.status().has_error()
    assert not world.is_valid()
    assert engine.frame_stats()["hit_newton_limit"]
    assert not engine.frame_stats()["completed"]


def stiff_spring_scene(pipeline, trials, *, strict=False, stiffness=4e7):
    """The first full step moves 2 cm transversely and increases the energy."""
    cfg = Scene.default_config()
    cfg["dt"] = 0.01
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    cfg["contact"]["constitution"] = pipeline
    cfg["newton"]["semi_implicit"].update(enable=int(pipeline == "ipc"), K_min=0)
    cfg["line_search"]["max_iter"] = trials
    cfg["extras"]["strict_mode"]["enable"] = int(strict)
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.3, 1e8)
    mesh = linemesh(np.array([[0.0, 0.0, 0.0], [0.1, 0.0, 0.0]]),
                    np.array([[0, 1]], dtype=np.int32))
    label_surface(mesh)
    HookeanSpring().apply_to(mesh, stiffness, 1000.0, 0.001)
    view(mesh.vertices().find(builtin.is_fixed))[0] = 1
    view(mesh.vertices().find(builtin.velocity))[1, 1, 0] = 2.0
    slot, _ = scene.objects().create("spring").geometries().create(mesh)
    return scene, slot


def advance_stiff_spring(path, pipeline, trials, *, strict=False, stiffness=4e7):
    scene, slot = stiff_spring_scene(pipeline, trials, strict=strict, stiffness=stiffness)
    engine = Engine("cuda", str(path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.advance()
    assert world.is_valid() and not engine.status().has_error()
    world.retrieve()
    assert world.is_valid()
    return engine.frame_stats(), slot.geometry().positions().view()[1, :, 0].copy()


@pytest.mark.parametrize("contact", [False, True])
@pytest.mark.parametrize("budget", [2, 32])
def test_al_outer_progress_without_collisions(tmp_path, contact, budget):
    # A single spring cannot collide. Its motion should be independent of
    # whether the contact manager was created.
    scene, slot = stiff_spring_scene("al-ipc", 8, strict=True)
    cfg = scene.config()
    view(cfg.find("contact/enable"))[:] = int(contact)
    view(cfg.find("newton/semi_implicit/enable"))[:] = 1
    view(cfg.find("newton/semi_implicit/K_min"))[:] = 6
    view(cfg.find("newton/max_iter"))[:] = budget
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.advance()
    stats = engine.frame_stats()
    assert not stats["hit_line_search_limit"]
    if budget < 6:
        assert stats["hit_newton_limit"] and not stats["converged"]
        assert engine.status().has_error() and not world.is_valid()
        return

    assert world.is_valid() and stats["converged"]
    assert stats["newton_iterations"] >= 6
    world.retrieve()
    # The implicit Euler minimizer lies along the inertial predictor.
    # Endpoint mass is rho*A*L/2 and axial stiffness is k*A/L.
    length, dt, density, stiffness = 0.1, 0.01, 1000.0, 4e7
    predictor = np.array([length, 2.0 * dt, 0.0])
    ratio = 2.0 * stiffness * dt**2 / (density * length**2)
    predicted_length = np.linalg.norm(predictor)
    expected_length = (predicted_length + ratio * length) / (1.0 + ratio)
    expected = predictor * (expected_length / predicted_length)
    endpoint = slot.geometry().positions().view()[1, :, 0]
    np.testing.assert_allclose(endpoint, expected, atol=1e-9, rtol=1e-8)


@pytest.mark.parametrize("enabled,k_min", [(0, 6), (1, 0), (1, 3)])
def test_al_no_contact_honors_configured_delay(tmp_path, enabled, k_min):
    cfg = Scene.default_config()
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    cfg["contact"].update(enable=False, constitution="al-ipc")
    cfg["newton"]["semi_implicit"].update(enable=enabled, K_min=k_min)
    cfg["extras"]["strict_mode"]["enable"] = 1
    scene, engine, world, slot = make_world(tmp_path, cfg)
    world.advance()
    assert world.is_valid()
    stats = engine.frame_stats()
    assert stats["converged"]
    assert stats["newton_iterations"] == (max(1, k_min) if enabled else 1)
    # Racecheck can retain this frame until process shutdown on Windows.
    # Finish the queued velocity update while the CUDA context is still live.
    world.sync()


@pytest.mark.parametrize("strict", [False, True])
def test_ipc_keeps_final_trial_for_semi_implicit_progress(tmp_path, strict):
    stats, endpoint = advance_stiff_spring(tmp_path, "ipc", 1, strict=strict)
    assert stats["hit_line_search_limit"] and not stats["hit_newton_limit"]
    assert stats["line_search_trials"] == 1
    assert stats["last_line_search_alpha"] == 1.0
    # With K_min=0 the retained full step consumes the remaining weight.
    assert stats["completed"] and stats["converged"]
    np.testing.assert_allclose(endpoint, [0.1, 0.02, 0.0], atol=1e-12)


@pytest.mark.parametrize("strict", [False, True])
def test_al_keeps_backtrack_and_continues_inner_newton(tmp_path, strict):
    stats, endpoint = advance_stiff_spring(tmp_path, "al-ipc", 1,
                                          strict=strict, stiffness=4e8)
    assert stats["hit_line_search_limit"] and not stats["hit_newton_limit"]
    assert stats["completed"] and stats["converged"]
    assert stats["newton_iterations"] > 1
    assert stats["line_search_trials"] > stats["newton_iterations"]
    assert endpoint[1] > 0.0


@pytest.mark.parametrize("pipeline, trials", [("ipc", 2), ("al-ipc", 1)])
@pytest.mark.parametrize("strict", [False, True])
def test_line_search_limit_does_not_mask_newton_limit(tmp_path, pipeline, trials, strict):
    # IPC counts the initial trial in the budget, AL counts only backtracks.
    scene, _ = stiff_spring_scene(pipeline, trials, strict=strict, stiffness=4e8)
    view(scene.config().find("newton/max_iter"))[:] = 1
    view(scene.config().find("newton/semi_implicit/enable"))[:] = 0
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.advance()
    stats = engine.frame_stats()
    assert stats["hit_line_search_limit"] and stats["hit_newton_limit"]
    assert stats["line_search_trials"] == 2
    assert stats["last_line_search_alpha"] == 0.5
    assert not stats["converged"]
    assert stats["completed"] == (not strict)
    assert engine.status().has_error() == strict
    assert world.is_valid() == (not strict)


def test_ipc_keeps_last_backtrack_but_newton_limit_blocks_adjoint(tmp_path):
    torch = pytest.importorskip("torch")
    from uipc import Exception as UIPCException
    from uipc.torch import DiffSimModule, DiffSimParameter

    # Both alpha=1 and alpha=0.5 increase the energy. Stop Newton after
    # this search so the retained half step can be inspected directly.
    scene, slot = stiff_spring_scene("ipc", 2, stiffness=4e8)
    view(scene.config().find("newton/max_iter"))[:] = 1
    view(scene.config().find("newton/semi_implicit/enable"))[:] = 0
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad():
        parameter.U().fill_(2.0)
    parameter.sync()
    velocity = slot.geometry().vertices().create("diff/velocity", np.full(3, -1, np.int32))
    view(velocity)[1, 1, 0] = 0
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(slot.geometry().meta().find(builtin.dof_offset).view().item())
    module = DiffSimModule(world, 1, parameter,
                           lambda _: torch.tensor([offset + 4], dtype=torch.int32))
    output = module()
    stats = engine.frame_stats()
    assert stats["completed"] and stats["hit_line_search_limit"]
    assert stats["hit_newton_limit"] and not stats["converged"]
    assert stats["line_search_trials"] == 2
    assert stats["last_line_search_alpha"] == 0.5
    assert output.item() == pytest.approx(0.01, abs=1e-12)
    with pytest.raises(UIPCException, match="converged recorded trajectory"):
        output.sum().backward()


@pytest.mark.parametrize("pipeline", ["ipc", "al-ipc"])
def test_first_newton_step_uses_current_displacement(tmp_path, pipeline):
    # A stale zero displacement lets AL-IPC immediately accept the full step.
    stats, endpoint = advance_stiff_spring(tmp_path, pipeline, 2)
    assert stats["converged"] and not stats["hit_line_search_limit"]
    assert stats["line_search_trials"] > stats["newton_iterations"] >= 2
    assert 0.0 < endpoint[1] < 0.02


@pytest.mark.parametrize("center", [0.0, 524288.03125, -524288.03125])
def test_swept_particle_boxes_preserve_thickness_under_translation(tmp_path, center):
    # At this offset one FP32 ulp (0.0625) exceeds the diameter and d_hat.
    cfg = Scene.default_config()
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    cfg["dt"] = 0.01
    cfg["contact"]["d_hat"] = 0.01
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0.3, 1e8)
    slots = []
    for sign in (-1, 1):
        mesh = pointcloud(np.array([[center + sign * 0.015, 0.0, 0.0]]))
        label_surface(mesh)
        Particle().apply_to(mesh, 1000.0, 0.005)
        view(mesh.vertices().find(builtin.velocity))[0, 0, 0] = -sign * 1.25
        slot, _ = scene.objects().create(str(sign)).geometries().create(mesh)
        slots.append(slot)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.advance()
    world.retrieve()
    assert world.is_valid() and engine.frame_stats()["converged"]
    left, right = [s.geometry().positions().view()[0, 0, 0] for s in slots]
    assert 0.01 < right - left < 0.03


def test_al_sliding_restart_restores_lagged_friction(tmp_path):
    cfg = Scene.default_config()
    cfg["dt"] = 0.02
    cfg["contact"].update(constitution="al-ipc", d_hat=0.01)
    scene, engine, world, slot = make_world(tmp_path, cfg, vx=1.5, floor=True)
    for _ in range(4):
        world.advance()
    assert world.dump()
    world.advance()
    world.retrieve()
    expected = slot.geometry().positions().view().copy()

    scene2, engine2, world2, slot2 = make_world(tmp_path, cfg, vx=1.5, floor=True)
    assert world2.recover(4)
    world2.advance()
    world2.retrieve()
    np.testing.assert_allclose(slot2.geometry().positions().view(), expected, rtol=1e-7, atol=1e-9)

    payload = next(tmp_path.rglob("PH_lambda.4"))
    data = payload.read_bytes()
    assert len(data) > 16
    payload.write_bytes(data[:-1])
    assert not world2.recover(4)
    assert world2.frame() == 5
    payload.unlink()
    assert not world2.recover(4)

    # A failed subsystem write must not publish a checkpoint for frame five.
    payload.with_name("PH_lambda.5").mkdir()
    assert not world2.dump()
    assert not list(tmp_path.rglob("state.5.json"))


def test_al_empty_history_checkpoint(tmp_path):
    cfg = Scene.default_config()
    cfg["contact"]["constitution"] = "al-ipc"
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    scene, engine, world, slot = make_world(tmp_path, cfg, vx=1.0)
    for frame in (0, 1):
        assert world.dump()
        world.advance()
        assert world.recover(frame)
        assert world.frame() == frame
        world.advance()
        assert world.is_valid()
