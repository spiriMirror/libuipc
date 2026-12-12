"""Checkpoint recovery preserves live simulation and discards the old adjoint tape."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from uipc import Engine, Exception as UIPCException, Logger, Scene, World, builtin, view
from uipc.constitution import Particle
from uipc.core import FiniteElementStateAccessorFeature
from uipc.diff_sim import AdjointMethodFeature, EnableGradFeature
from uipc.geometry import pointcloud
from uipc.torch import DiffSimModule, DiffSimParameter
from uipc.torch.diff_sim_module import BufferUtils

pytestmark = pytest.mark.cuda


def recovery_world(workspace, graph_mode=1, integrator="bdf1"):
    Logger.set_level(Logger.Level.Warn)
    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["sanity_check"]["enable"] = False
    config["gravity"] = [[0.0], [0.0], [0.0]]
    config["dt"] = 0.02
    config["integrator"]["type"] = integrator
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["velocity_tol"] = 1e-10
    config["newton"]["velocity_tol_relative"] = 0.0
    config["linear_system"]["tol_rate"] = 1e-12
    config["linear_system"]["use_cuda_graph"] = graph_mode
    config["diff_sim"]["linear_system"]["use_cuda_graph"] = graph_mode
    scene = Scene(config)
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad():
        parameter.U().fill_(0.4)
    parameter.sync()
    mesh = pointcloud(np.zeros((1, 3)))
    Particle().apply_to(mesh, 1000.0, 0.001)
    mesh.vertices().create("mass", 1.0)
    mesh.vertices().create("diff/velocity", np.array([-1, 0, -1], dtype=np.int32))
    view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[:] = [0.0, 0.4, 0.0]
    slot, _ = scene.objects().create("particle").geometries().create(mesh)
    engine = Engine("cuda", str(workspace))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())
    module = DiffSimModule(
        world, 3, parameter,
        lambda _: torch.tensor([offset + 1], dtype=torch.int32),
    )
    return engine, world, parameter, module


@pytest.mark.parametrize("integrator", ["bdf1", "bdf2"])
def test_affine_velocity_updates_after_recovery(tmp_path, integrator):
    from test_external_force import make_body

    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["gravity"] = [[0.], [0.], [0.]]
    config["dt"] = 0.02
    config["integrator"]["type"] = integrator
    scene = Scene(config)
    parameter = DiffSimParameter(scene, 1)
    mesh, _ = make_body("abd")
    ids = mesh.instances().create("diff/velocity", np.full((4, 4), -1, np.int32))
    view(ids)[0, 0, 3] = 0
    slot, _ = scene.objects().create("body").geometries().create(mesh)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(view(slot.geometry().meta().find(builtin.dof_offset)).item())
    module = DiffSimModule(world, 2, parameter, lambda _: torch.tensor([offset]))
    with torch.no_grad():
        for speed in (1., 2.):
            parameter.U().fill_(speed)
            positions = module()
            assert engine.frame_stats()["converged"]
            np.testing.assert_allclose(positions.numpy(), [0.02 * speed, 0.04 * speed],
                                       rtol=1e-9, atol=1e-11)


def assert_particle_state(world, frame):
    feature = world.features().find(FiniteElementStateAccessorFeature)
    state = feature.create_geometry()
    state.vertices().create(builtin.position, np.zeros(3))
    state.vertices().create(builtin.velocity, np.zeros(3))
    feature.copy_to(state)
    np.testing.assert_allclose(
        np.asarray(view(state.positions())).reshape(-1, 3),
        [[0.0, frame * 0.02 * 0.4, 0.0]], atol=1e-11, rtol=1e-10,
    )
    np.testing.assert_allclose(
        np.asarray(view(state.vertices().find(builtin.velocity))).reshape(-1, 3),
        [[0.0, 0.4, 0.0]], atol=1e-11, rtol=1e-10,
    )
    assert world.frame() == frame and world.is_valid()


def selected_gradient(module, seed_count=1):
    gradient = torch.empty(1, dtype=torch.float64)
    seed = torch.ones(seed_count, dtype=torch.float64)
    module._adjoint_method.compute_dLdP(
        BufferUtils.tensor2bufferview(gradient), BufferUtils.tensor2bufferview(seed),
    )
    return gradient


@pytest.mark.parametrize("bound", [False, True])
def test_frame_zero_recovery_only_requires_sync_for_physical_parameters(tmp_path, bound):
    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["gravity"] = [[0.], [0.], [0.]]
    scene = Scene(config)
    parameters = scene.diff_sim().parameters()
    mesh = pointcloud(np.zeros((1, 3)))
    Particle().apply_to(mesh, 1000., .001)
    if bound:
        parameters.resize(1)
        view(parameters)[:] = .4
        mesh.vertices().create("diff/velocity", np.array([-1, 0, -1], np.int32))
    scene.objects().create("particle").geometries().create(mesh)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid() and world.dump()
    assert world.recover(0)
    world.features().find(EnableGradFeature).with_grad()
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]
    adjoint = world.features().find(AdjointMethodFeature)
    buf = BufferUtils.tensor2bufferview
    indices = torch.tensor([1], dtype=torch.int32)
    adjoint.select_dofs(1, buf(indices))
    gradient = torch.empty(parameters.size(), dtype=torch.float64)
    seed = torch.ones(1, dtype=torch.float64)
    if bound:
        with pytest.raises(UIPCException, match="Reapply the physical parameters"):
            adjoint.compute_dLdP(buf(gradient), buf(seed))
    else:
        adjoint.compute_dLdP(buf(gradient), buf(seed))


@pytest.mark.parametrize("graph_mode", [0, 1, 2])
@pytest.mark.parametrize("recording", [False, True])
@pytest.mark.parametrize("fresh_world", [False, True])
def test_nonzero_recovery_can_continue_without_a_prefix_tape(
    tmp_path, graph_mode, recording, fresh_world
):
    engine, world, parameter, module = recovery_world(tmp_path, graph_mode)
    enable = world.features().find(EnableGradFeature)
    if recording:
        enable.with_grad()
    for frame in (1, 2):
        world.advance()
        assert engine.frame_stats()["converged"]
        assert_particle_state(world, frame)
        assert world.dump()
    # Check both rewinding an existing world and loading into a new backend.
    if fresh_world:
        old_world = engine, world, parameter, module
        engine, world, parameter, module = recovery_world(tmp_path, graph_mode)
        enable = world.features().find(EnableGradFeature)
        if recording:
            enable.with_grad()
    version = module._adjoint_method.trajectory_version()
    assert world.recover(1)
    assert module._adjoint_method.trajectory_version() != version
    assert_particle_state(world, 1)
    empty = torch.empty(0, dtype=torch.float64)
    module._adjoint_method.receive_dofs(BufferUtils.tensor2bufferview(empty))
    for frame in (2, 3):
        world.advance()
        assert engine.frame_stats()["converged"]
        assert_particle_state(world, frame)
    with pytest.raises(UIPCException, match="Record again from frame 0"):
        selected_gradient(module, seed_count=0)
    # Starting over creates a complete, differentiable trajectory again.
    module().sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([0.12], dtype=torch.float64))


@pytest.mark.parametrize("checkpoint", [0, 3])
def test_successful_recovery_invalidates_old_outputs_and_selections(tmp_path, checkpoint):
    engine, world, parameter, module = recovery_world(tmp_path)
    old = module()
    assert world.dump()
    version = module._adjoint_method.trajectory_version()
    assert world.recover(checkpoint)
    assert module._adjoint_method.trajectory_version() != version
    with pytest.raises(RuntimeError, match="trajectory has been replaced"):
        old.sum().backward()
    empty = torch.empty(0, dtype=torch.float64)
    module._adjoint_method.receive_dofs(BufferUtils.tensor2bufferview(empty))
    current = module()
    current.sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([0.12], dtype=torch.float64))


@pytest.mark.parametrize("failure", ["missing_metadata", "missing_payload"])
def test_failed_recovery_preserves_the_live_trajectory(tmp_path, failure):
    engine, world, parameter, module = recovery_world(tmp_path)
    output = module()
    version = module._adjoint_method.trajectory_version()
    if failure == "missing_metadata":
        assert not world.recover(100)
    else:
        assert world.dump()
        payloads = [p for p in tmp_path.rglob("q_v.3") if "finite_element_method" in str(p)]
        assert len(payloads) == 1
        payload = payloads[0]
        unavailable = payload.with_suffix(".unavailable")
        payload.rename(unavailable)
        try:
            assert not world.recover(3)
        finally:
            unavailable.rename(payload)
    assert module._adjoint_method.trajectory_version() == version
    assert_particle_state(world, 3)
    output.sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([0.12], dtype=torch.float64))


@pytest.mark.parametrize("unrecorded_frame", [1, 2])
def test_recording_cannot_resume_across_a_missing_frame(tmp_path, unrecorded_frame):
    engine, world, parameter, module = recovery_world(tmp_path)
    enable = world.features().find(EnableGradFeature)
    for frame in (1, 2, 3):
        if frame == unrecorded_frame:
            enable.no_grad()
        else:
            enable.with_grad()
        world.advance()
        assert engine.frame_stats()["converged"]
        assert_particle_state(world, frame)
        selected = torch.tensor([1] if frame == 3 else [], dtype=torch.int32)
        module._adjoint_method.select_dofs(frame, BufferUtils.tensor2bufferview(selected))
    with pytest.raises(UIPCException, match="Record again from frame 0"):
        selected_gradient(module)
    module().sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([0.12], dtype=torch.float64))
