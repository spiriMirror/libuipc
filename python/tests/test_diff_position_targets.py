"""Affine position targets, frame replay and native rest-dependent weights."""
import numpy as np
import pytest
torch = pytest.importorskip("torch")

from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import AffineBodyConstitution, SoftTransformConstraint, AffineBodyExternalBodyForce
from uipc.geometry import tetmesh, label_surface, label_triangle_orient, extract_surface
from uipc.torch import DiffSimParameter, DiffSimModule

pytestmark = pytest.mark.cuda


def target_world(tmp_path, frames, schedule=False, toggle=False, forward_only=False):
    config = Scene.default_config()
    config["gravity"] = [[0.0], [0.0], [-0.3]]
    config["contact"]["enable"] = False
    config["sanity_check"]["enable"] = False
    config["dt"] = 0.03
    config["diff_sim"]["enable"] = not forward_only
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["velocity_tol"] = 1e-10
    config["newton"]["velocity_tol_relative"] = 0.0
    config["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(config)
    baseline = [0.2, 1.2] + ([0.12, 0.25] if schedule else [])
    parameter = DiffSimParameter(scene, len(baseline))
    with torch.no_grad():
        parameter.U().copy_(torch.tensor(baseline, dtype=torch.float64))
    parameter.sync()
    points = np.array([[0.2, 0.1, 0.1], [1.2, 0.1, 0.1], [0.2, 1.1, 0.1], [0.2, 0.1, 1.1]])
    solid = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
    label_surface(solid)
    label_triangle_orient(solid)
    mesh = extract_surface(solid)
    AffineBodyConstitution().apply_to(mesh, 1e4, 10.0)
    dummy = mesh.copy()
    view(dummy.instances().find(builtin.is_fixed))[:] = 1
    scene.objects().create("unselected").geometries().create(dummy, dummy)
    mesh.instances().resize(2)
    transforms = np.repeat(np.eye(4)[None], 2, axis=0)
    transforms[1, 0, 3] = 3.0
    transforms[:, 0, 1] = 0.04
    view(mesh.transforms())[:] = transforms
    rest = mesh.copy()
    rest_indices = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
    rest_positions = np.asarray(view(rest.positions())).reshape(-1, 3)
    vertex = int(np.argmax(rest_positions[:, 0]))
    view(rest_indices).reshape(-1, 3)[vertex, 0] = 1
    SoftTransformConstraint().apply_to(mesh, np.array([3.0, 0.7]))
    view(mesh.instances().find(builtin.is_constrained))[:] = 1
    aims = transforms.copy()
    aims[:, 1, 3] = baseline[0]
    view(mesh.instances().find(builtin.aim_transform))[:] = aims
    target_indices = mesh.instances().create("diff/aim_transform", -np.ones((4, 4), dtype=np.int32))
    view(target_indices)[:, 1, 3] = 0 # Shared height on two separate instances.
    if schedule:
        for frame, index in ((1, 2), (2, 3), (3, 3)):
            values = aims.copy()
            values[:, 1, 3] = baseline[index]
            field = f"aim_transform/frame/{frame}"
            slot = mesh.instances().create(field, np.eye(4))
            view(slot)[:] = values
            indices = mesh.instances().create("diff/" + field, -np.ones((4, 4), dtype=np.int32))
            view(indices)[:, 1, 3] = index
    AffineBodyExternalBodyForce().apply_to(mesh, np.array([0.2, 0.4, -0.3]))
    obj = scene.objects().create("controlled")
    geometry, _ = obj.geometries().create(mesh, rest)
    if toggle:
        def animate(info):
            flags = info.geo_slots()[0].geometry().instances().find(builtin.is_constrained)
            view(flags)[:] = 0 if info.frame() == 2 else 1
        scene.animator().insert(obj, animate)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    if forward_only:
        outputs = []
        for _ in range(frames):
            world.advance()
            assert world.is_valid() and engine.frame_stats()["converged"]
            world.retrieve()
            matrices = np.asarray(view(geometry.geometry().transforms()))
            outputs.append(np.concatenate([np.r_[matrix[:3, 3], matrix[:3, :3].reshape(-1)]
                                           for matrix in matrices]))
        return engine, world, parameter, torch.tensor(np.concatenate(outputs), dtype=torch.float64)
    offset = int(np.asarray(view(geometry.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    module = DiffSimModule(world, frames, parameter,
        lambda _: torch.arange(offset, offset + 24, dtype=torch.int32))
    return engine, world, parameter, module


@pytest.mark.parametrize("frames", [1, 2, 3])
def test_affine_target_and_rest_weight_gradients(tmp_path, frames):
    check_target(tmp_path, frames)


@pytest.mark.parametrize("schedule,toggle", [(True, False), (False, True), (True, True)])
def test_affine_target_frame_controls_and_activation_replay(tmp_path, schedule, toggle):
    check_target(tmp_path, 4, schedule, toggle)


@pytest.mark.parametrize("schedule", [False, True])
def test_identity_design_update_preserves_native_forward(tmp_path, schedule):
    engine0, world0, parameter0, reference = target_world(tmp_path / "native", 3, schedule, True, True)
    engine1, world1, parameter1, module = target_world(tmp_path / "diff", 3, schedule, True)
    with torch.no_grad():
        actual = module()
    torch.testing.assert_close(actual, reference, atol=1e-10, rtol=1e-10)


def check_target(tmp_path, frames, schedule=False, toggle=False):
    engine, world, parameter, module = target_world(tmp_path, frames, schedule, toggle)
    weights = torch.linspace(-0.4, 0.6, 24, dtype=torch.float64).repeat(frames) / frames
    output = module()
    assert engine.frame_stats()["converged"]
    (output * weights).sum().backward(retain_graph=True)
    analytical = parameter.U().grad.clone()
    # Repeating backward must also restore variable-size live control lists.
    parameter.U().grad = None
    (output * weights).sum().backward()
    torch.testing.assert_close(parameter.U().grad, analytical, atol=1e-10, rtol=1e-10)
    assert world.frame() == frames
    baseline = parameter.U().detach().clone()
    for axis in range(baseline.numel()):
        for step in (1e-4, 3e-5):
            values = []
            for multiple in (-2, -1, 1, 2):
                with torch.no_grad():
                    parameter.U().copy_(baseline)
                    parameter.U()[axis] += multiple * step
                    values.append((module() * weights).sum().item())
                assert engine.frame_stats()["converged"]
            fd = (values[0] - 8*values[1] + 8*values[2] - values[3]) / (12*step)
            assert abs(fd) > 1e-8, (frames, schedule, toggle, axis, fd)
            assert abs(analytical[axis].item() - fd) < 2e-7 + 2e-4*abs(fd), (
                frames, schedule, toggle, axis, analytical.tolist(), fd)
