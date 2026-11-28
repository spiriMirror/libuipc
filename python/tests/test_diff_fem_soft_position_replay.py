"""FEM soft constraints must use the forward frame's active vertices and strengths."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Logger, Scene, World, builtin, view
from uipc.constitution import Particle, SoftPositionConstraint
from uipc.geometry import pointcloud
from uipc.torch import DiffSimModule, DiffSimParameter


pytestmark = pytest.mark.cuda


@pytest.mark.parametrize("schedule", ["release", "swap", "vary_strength"])
def test_initial_velocity_through_animated_soft_positions(tmp_path, schedule):
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["dt"] = 0.02
    cfg["gravity"] = [[0.], [0.], [0.]]
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)

    parameter = DiffSimParameter(scene, 2)
    baseline = torch.tensor([0.5, -0.3], dtype=torch.float64)
    with torch.no_grad():
        parameter.U().copy_(baseline)
    parameter.sync()
    mesh = pointcloud(np.array([[0., 0., 0.], [0., 1., 0.]]))
    Particle().apply_to(mesh, 1000., 0.01)
    SoftPositionConstraint().apply_to(mesh, 3.)
    indices = mesh.vertices().create("diff/velocity", -np.ones(3, dtype=np.int32))
    view(indices).reshape(-1, 3)[:, 0] = [0, 1]
    obj = scene.objects().create("animated-particles")
    slot, _ = obj.geometries().create(mesh)

    def animate(info):
        attrs = info.geo_slots()[0].geometry().vertices()
        frame = info.frame()
        if schedule == "release":
            mask = [int(frame == 1), 0]
        elif schedule == "swap":
            mask = [int(frame % 2 == 1), int(frame % 2 == 0)]
        else:
            mask = [1, 1]
        view(attrs.find(builtin.is_constrained)).reshape(-1)[:] = mask
        strengths = [2. + frame, 1. + 2. * frame] if schedule == "vary_strength" else [3., 3.]
        view(attrs.find("strength_ratio")).reshape(-1)[:] = strengths
        if schedule != "release":
            view(attrs.find(builtin.aim_position)).reshape(-1, 3)[:, 0] = [0.01 * frame, -0.02 * frame]

    scene.animator().insert(obj, animate)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])

    def select(info):
        assert engine.frame_stats()["converged"]
        return torch.tensor([offset, offset + 3], dtype=torch.int32) if info.frame() == 2 else None

    module = DiffSimModule(world, 2, parameter, select)
    weights = torch.tensor([1., -0.7], dtype=torch.float64)
    result = module()
    (result @ weights).backward()
    analytic = parameter.U().grad.detach().clone()
    if schedule == "release":
        # x2 = 2 h v0 / (1 + 3) after release.
        assert result[0].item() == pytest.approx(0.005, abs=1e-11)
        assert analytic[0].item() == pytest.approx(0.01, abs=1e-10)

    def continue_one_frame():
        world.advance()
        assert world.is_valid() and engine.frame_stats()["converged"]
        world.retrieve()
        return np.array(view(slot.geometry().positions()), copy=True)

    after_reverse = continue_one_frame()
    with torch.no_grad():
        module()
        np.testing.assert_allclose(after_reverse, continue_one_frame(), rtol=0., atol=1e-11)
        for k in range(2):
            for eps in (1e-3, 1e-4):
                trial = []
                for sign in (-1., 1.):
                    parameter.U().copy_(baseline)
                    parameter.U()[k] += sign * eps
                    trial.append((module() @ weights).item())
                fd = (trial[1] - trial[0]) / (2. * eps)
                assert analytic[k].item() == pytest.approx(fd, abs=2e-9, rel=1e-7)
