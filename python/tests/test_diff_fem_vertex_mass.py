"""Check the explicit vertex-mass derivative, not a rest-density derivative."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")

from uipc import Engine, Logger, Scene, World, builtin, view
from uipc.constitution import FiniteElementExternalForce, Particle, SoftPositionConstraint
from uipc.geometry import pointcloud
from uipc.torch import DiffSimModule, DiffSimParameter


pytestmark = pytest.mark.cuda


@pytest.mark.parametrize("force", [0., -3.], ids=["gravity-only", "physical-force"])
@pytest.mark.parametrize("soft", [False, True], ids=["free", "soft-position"])
def test_explicit_vertex_mass(tmp_path, force, soft):
    Logger.set_level(Logger.Level.Warn)
    dt, gravity, initial_y, v0, mass = 0.05, -2.5, 0.3, 0.2, 2.
    cfg = Scene.default_config()
    cfg["dt"] = dt
    cfg["gravity"] = [[0.], [gravity], [0.]]
    cfg["contact"]["enable"] = False
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)

    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad():
        parameter.U().fill_(mass)
    parameter.sync()
    particle = pointcloud(np.array([[0., initial_y, 0.]]))
    Particle().apply_to(particle, 1000., 0.01)
    view(particle.vertices().find(builtin.velocity)).reshape(3)[1] = v0
    particle.vertices().create("mass", mass)
    particle.vertices().create("diff/mass", 0)
    if force:
        FiniteElementExternalForce().apply_to(particle, np.array([0., force, 0.]))
    if soft:
        SoftPositionConstraint().apply_to(particle, 1.)
    obj = scene.objects().create("mass-particle")
    slot, _ = obj.geometries().create(particle)

    def target(frame):
        return (2. if frame == 1 else 0.5), initial_y + 0.02 * frame

    if soft:
        def animate(info):
            strength, y = target(info.frame())
            attrs = info.geo_slots()[0].geometry().vertices()
            view(attrs.find(builtin.is_constrained)).reshape(-1)[0] = 1
            view(attrs.find("strength_ratio")).reshape(-1)[0] = strength
            view(attrs.find(builtin.aim_position)).reshape(3)[1] = y

        scene.animator().insert(obj, animate)

    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()

    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(info):
        assert engine.frame_stats()["converged"]
        return torch.tensor([offset + 1], dtype=torch.int32) if info.frame() == 2 else None

    module = DiffSimModule(world, 2, parameter, select)

    def reference(m):
        y, v = initial_y, v0
        dy, dv = 0., 0.
        for frame in (1, 2):
            strength, aim = target(frame) if soft else (0., 0.)
            new_y = (y + dt * v + dt**2 * (gravity + force/m) + strength * aim) / (1 + strength)
            new_dy = (dy + dt * dv - dt**2 * force / m**2) / (1 + strength)
            v, y = (new_y - y)/dt, new_y
            dv, dy = (new_dy - dy)/dt, new_dy
        return y, dy

    loss = module().sum()
    loss.backward()
    gradient = parameter.U().grad.item()
    y, dy = reference(mass)
    assert loss.item() == pytest.approx(y, abs=2e-11)
    assert gradient == pytest.approx(dy, abs=2e-10)

    with torch.no_grad():
        for h in (1e-4, 3e-5):
            samples = []
            for candidate in (mass - h, mass + h):
                parameter.U().fill_(candidate)
                trial = module().item()
                assert trial == pytest.approx(reference(candidate)[0], abs=2e-11)
                samples.append(trial)
            assert gradient == pytest.approx((samples[1] - samples[0])/(2*h), abs=2e-9)
