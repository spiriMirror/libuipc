"""Physical input derivatives for loads and FEM soft positions."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Logger, Scene, World, builtin, view
from uipc.constitution import (
    AffineBodyExternalBodyForce,
    FiniteElementExternalForce,
    Particle,
    SoftPositionConstraint,
)
from uipc.geometry import pointcloud
from uipc.torch import DiffSimModule, DiffSimParameter

from test_external_force import make_body

pytestmark = pytest.mark.cuda


def make_config():
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.02
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["gravity"] = [[0.], [0.], [0.]]
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-9
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["linear_system"]["tol_rate"] = 1e-12
    return cfg


def check_gradient(tmp_path, scene, slot, parameter, design, output_axis, expected=None):
    initial = torch.tensor(design, dtype=torch.float64)
    with torch.no_grad():
        parameter.U().copy_(initial)
    parameter.sync()
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(info):
        assert engine.frame_stats()["converged"]
        return torch.tensor([offset + output_axis], dtype=torch.int32) if info.frame() == 2 else None

    module = DiffSimModule(world, 2, parameter, select)
    module().sum().backward()
    analytic = parameter.U().grad.detach().numpy().copy()
    if expected is not None:
        np.testing.assert_allclose(analytic, [expected], atol=1e-10, rtol=1e-8)
    for i, derivative in enumerate(analytic):
        for step in (1e-4, 3e-5):
            with torch.no_grad():
                samples = []
                for sign in (-1, 1):
                    parameter.U().copy_(initial)
                    parameter.U()[i] += sign * step
                    samples.append(module().item())
            fd = (samples[1] - samples[0]) / (2 * step)
            assert abs(fd) > 1e-5
            assert derivative == pytest.approx(fd, abs=1e-9, rel=2e-6)


@pytest.mark.parametrize("affine", [False, True])
@pytest.mark.parametrize("disable_second", [False, True])
def test_external_force_parameter_fd(tmp_path, affine, disable_second):
    scene = Scene(make_config())
    parameter = DiffSimParameter(scene, 1)
    if affine:
        mesh, _ = make_body("abd")
        AffineBodyExternalBodyForce().apply_to(mesh, np.zeros(12))
        indices = np.full(12, -1, dtype=np.int32)
        collection = mesh.instances()
        mass = 1. / 6
    else:
        mesh = pointcloud(np.zeros((1, 3)))
        Particle().apply_to(mesh, 1000., 0.01)
        mesh.vertices().create("mass", 1.)
        FiniteElementExternalForce().apply_to(mesh, np.zeros(3))
        indices = np.full(3, -1, dtype=np.int32)
        collection = mesh.vertices()
        mass = 1.
    indices[1] = 0
    collection.create("diff/external_force", indices)
    obj = scene.objects().create("loaded")
    slot, _ = obj.geometries().create(mesh)

    if disable_second:
        def toggle(info):
            geo = info.geo_slots()[0].geometry()
            attrs = geo.instances() if affine else geo.vertices()
            view(attrs.find("external_force/is_constrained"))[:] = int(info.frame() == 1)
        scene.animator().insert(obj, toggle)

    expected = (2 if disable_second else 3) * 0.02**2 / mass
    check_gradient(tmp_path, scene, slot, parameter, [0.1], 1, expected)


@pytest.mark.parametrize("release", [False, True])
def test_fem_soft_position_target_and_strength_parameter_fd(tmp_path, release):
    scene = Scene(make_config())
    parameter = DiffSimParameter(scene, 2)
    mesh = pointcloud(np.zeros((1, 3)))
    Particle().apply_to(mesh, 1000., .01)
    SoftPositionConstraint().apply_to(mesh, 3.)
    rest = mesh.copy()
    mesh.vertices().create("diff/aim_position", np.array([0, -1, -1], dtype=np.int32))
    mesh.vertices().create("diff/strength_ratio", 1)
    obj = scene.objects().create("controlled")
    slot, _ = obj.geometries().create(mesh, rest)

    def toggle(info):
        attrs = info.geo_slots()[0].geometry().vertices()
        view(attrs.find(builtin.is_constrained))[:] = int(not release or info.frame() == 1)
    scene.animator().insert(obj, toggle)

    # At strength 3 the two-step terminal position is stationary in the
    # strength direction for the always-active fixture.
    check_gradient(tmp_path, scene, slot, parameter, [.1, 2.], 0)
