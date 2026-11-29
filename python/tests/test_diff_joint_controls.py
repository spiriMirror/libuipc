"""Native target/effort gradients and their first- and second-frame history."""
import numpy as np
import pytest
torch = pytest.importorskip("torch")

from uipc import Engine, Exception as UIPCException, Scene, World, Logger, builtin, view
from uipc.constitution import (
    AffineBodyConstitution, AffineBodyPrismaticJoint, AffineBodyRevoluteJoint,
    AffineBodyDrivingPrismaticJoint, AffineBodyDrivingRevoluteJoint,
    AffineBodyPrismaticJointExternalForce, AffineBodyRevoluteJointExternalForce,
    AffineBodyPrismaticJointLimit, AffineBodyRevoluteJointLimit,
)
from uipc.geometry import tetmesh, label_surface, label_triangle_orient
from uipc.torch import DiffSimParameter, DiffSimModule

pytestmark = pytest.mark.cuda


@pytest.fixture(autouse=True)
def quiet_native_iterations():
    Logger.set_level(Logger.Level.Warn)
    yield
    Logger.set_level(Logger.Level.Info)


def control_world(tmp_path, revolute, target, frames, passive=False, dynamic=1, schedule=False, limits=False,
                  velocity_tol=1e-10, adjoint_tol=1e-14, strength_parameter=None, bound_parameter=None):
    cfg = Scene.default_config()
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    cfg["dt"] = 0.02
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = velocity_tol
    cfg["newton"]["velocity_tol_relative"] = 0.0
    cfg["linear_system"]["tol_rate"] = 1e-12
    cfg["diff_sim"]["linear_system"]["tol_rate"] = adjoint_tol
    scene = Scene(cfg)
    baseline = [0.15 if target else (0.03 if revolute else 1.0), 0.1, 0.05]
    limit_origin = .37 if bound_parameter else .0
    baseline[0] += limit_origin
    if schedule:
        baseline += [0.7 * baseline[0], 1.2 * baseline[0]]
    if strength_parameter:
        baseline += [{"strength_ratio": 20., "driving/strength_ratio": 10.,
                      "limit/strength": .02}[strength_parameter]]
    if bound_parameter:
        baseline += [limit_origin + {"lower": -.02, "upper": .02}[bound_parameter]]
    parameter = DiffSimParameter(scene, len(baseline))
    with torch.no_grad():
        parameter.U().copy_(torch.tensor(baseline, dtype=torch.float64))
    parameter.sync()
    points = 0.1 * np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
    points -= points.mean(axis=0)
    mesh = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
    label_surface(mesh)
    label_triangle_orient(mesh)
    AffineBodyConstitution().apply_to(mesh, 1e5, 1000.0)
    mesh.instances().resize(2)
    transforms = np.repeat(np.eye(4)[None], 2, axis=0)
    transforms[1, 0, 2] = baseline[1]
    transforms[1, 1, 0] = baseline[2]
    view(mesh.transforms())[:] = transforms
    view(mesh.instances().find(builtin.is_fixed)).reshape(-1)[:] = [1, 0]
    view(mesh.instances().find(builtin.is_dynamic))[:] = dynamic
    rest = mesh.copy()
    ids = mesh.instances().create("diff/transform", -np.ones((4, 4), dtype=np.int32))
    view(ids)[1, 0, 2] = 1
    view(ids)[1, 1, 0] = 2
    slot, _ = scene.objects().create("bodies").geometries().create(mesh, rest)
    joint = AffineBodyRevoluteJoint() if revolute else AffineBodyPrismaticJoint()
    joint_mesh = joint.create_geometry(
        np.array([[0., 0., 0.]]), np.array([[0., 0., 1.]]),
        [slot], np.array([0], dtype=np.int32), [slot], np.array([1], dtype=np.int32),
        np.array([20.0]),
    )
    if target:
        driver = AffineBodyDrivingRevoluteJoint() if revolute else AffineBodyDrivingPrismaticJoint()
        driver.apply_to(joint_mesh, 10.0)
        name = "aim_angle" if revolute else "aim_distance"
        view(joint_mesh.edges().find(name))[:] = baseline[0]
        view(joint_mesh.edges().find("driving/is_constrained"))[:] = 1
        view(joint_mesh.edges().find("is_passive"))[:] = int(passive)
        joint_mesh.edges().create("diff/" + name, 0)
    if not target or passive:
        force = AffineBodyRevoluteJointExternalForce() if revolute else AffineBodyPrismaticJointExternalForce()
        force.apply_to(joint_mesh, 0.03 if revolute else 1.0)
        name = "external_torque" if revolute else "external_force"
        view(joint_mesh.edges().find(name + "/is_constrained"))[:] = 1
        if not target:
            joint_mesh.edges().create("diff/" + name, 0)
    if schedule:
        # Frame 1 is independent, frames 2 and 3 share one physical input,
        # frame 4 has a constant override and frame 5 uses the base input.
        name = ("aim_angle" if revolute else "aim_distance") if target else (
            "external_torque" if revolute else "external_force")
        for frame, index in ((1, 3), (2, 4), (3, 4)):
            field = f"{name}/frame/{frame}"
            joint_mesh.edges().create(field, float(baseline[index]))
            joint_mesh.edges().create("diff/" + field, index)
        joint_mesh.edges().create(f"{name}/frame/4", float(0.9 * baseline[0]))
    if limits:
        limit = AffineBodyRevoluteJointLimit() if revolute else AffineBodyPrismaticJointLimit()
        limit.apply_to(joint_mesh, limit_origin - .02, limit_origin + .02, .02)
        if bound_parameter:
            init_name = "init_angle" if revolute else "init_distance"
            view(joint_mesh.edges().find(init_name))[:] = limit_origin
            joint_mesh.edges().create("diff/limit/" + bound_parameter, len(baseline) - 1)
    if strength_parameter:
        joint_mesh.edges().create("diff/" + strength_parameter, len(baseline) - 1)
    scene.objects().create("joint").geometries().create(joint_mesh)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    module = DiffSimModule(world, frames, parameter,
        lambda info: torch.arange(offset + 12, offset + 24, dtype=torch.int32)
        if schedule or not dynamic or info.frame() == frames else None)
    return engine, world, parameter, module


@pytest.mark.parametrize("revolute", [False, True])
@pytest.mark.parametrize("target,passive", [(False, False), (True, False), (True, True)])
@pytest.mark.parametrize("frames", [1, 2, 3])
@pytest.mark.parametrize("dynamic", [0, 1])
def test_joint_control_and_initial_pose_gradients(tmp_path, revolute, target, passive, frames, dynamic):
    engine, world, parameter, module = control_world(tmp_path, revolute, target, frames, passive, dynamic)
    weights = torch.linspace(-0.5, 0.7, 12, dtype=torch.float64)
    if not dynamic:
        # A reset-velocity rollout rapidly forgets some initial-pose directions.
        # Include every frame so this test exercises a nonvanishing initial
        # gradient, instead of accepting a trivially insensitive final output.
        weights = weights.repeat(frames) / frames
    output = module()
    assert engine.frame_stats()["converged"]
    (output * weights).sum().backward()
    gradient = parameter.U().grad.clone()
    baseline = parameter.U().detach().clone()
    assert torch.isfinite(gradient).all()
    for axis in range(3):
        for step in (1e-4, 3e-5):
            values = []
            for multiple in (-2, -1, 1, 2):
                with torch.no_grad():
                    parameter.U().copy_(baseline)
                    parameter.U()[axis] += multiple * step
                    values.append((module() * weights).sum().item())
                assert engine.frame_stats()["converged"]
            fd = (values[0] - 8 * values[1] + 8 * values[2] - values[3]) / (12 * step)
            assert abs(gradient[axis].item() - fd) < 2e-7 + 2e-4 * abs(fd), (
                revolute, target, passive, frames, axis, step, gradient.tolist(), fd)
            if axis == 0 and passive:
                assert abs(fd) < 1e-8
            else:
                assert abs(fd) > 1e-8


@pytest.mark.parametrize("revolute", [False, True])
@pytest.mark.parametrize("target", [False, True])
def test_frame_controls_shared_parameters_and_constant_overrides(tmp_path, revolute, target):
    engine, world, parameter, module = control_world(tmp_path, revolute, target, 5, schedule=True)
    weights = torch.linspace(-0.5, 0.7, 12, dtype=torch.float64).repeat(5) / 5
    (module() * weights).sum().backward()
    analytical = parameter.U().grad.clone()
    baseline = parameter.U().detach().clone()
    for axis in range(5):
        for step in (1e-4, 3e-5):
            samples = []
            for multiple in (-2, -1, 1, 2):
                with torch.no_grad():
                    parameter.U().copy_(baseline)
                    parameter.U()[axis] += multiple * step
                    samples.append((module() * weights).sum().item())
                assert engine.frame_stats()["converged"]
            fd = (samples[0] - 8*samples[1] + 8*samples[2] - samples[3]) / (12*step)
            assert abs(fd) > 1e-8, (revolute, target, axis, fd)
            assert abs(analytical[axis].item() - fd) < 2e-7 + 2e-4 * abs(fd), (
                revolute, target, axis, analytical.tolist(), fd)


@pytest.mark.parametrize("revolute", [False, True])
@pytest.mark.parametrize("frames", [1, 2, 3])
def test_active_joint_limits_keep_control_and_initial_gradients(tmp_path, revolute, frames):
    # Small initial-pose sensitivities need a tighter forward solution to keep
    # solver error below the FD quotient at both step sizes. Acceptance is not
    # relaxed, and the production defaults and forward equations are unchanged.
    engine, world, parameter, module = control_world(
        tmp_path, revolute, True, frames, limits=True,
        velocity_tol=1e-12, adjoint_tol=1e-18)
    weights = torch.linspace(-0.5, 0.7, 12, dtype=torch.float64)
    (module()*weights).sum().backward()
    gradient = parameter.U().grad.clone()
    baseline = parameter.U().detach().clone()
    for axis in range(3):
        for step in (1e-4, 3e-5):
            values = []
            for k in (-2, -1, 1, 2):
                with torch.no_grad():
                    parameter.U().copy_(baseline)
                    parameter.U()[axis] += k*step
                    values.append((module()*weights).sum().item())
                assert engine.frame_stats()["converged"]
            fd = (values[0]-8*values[1]+8*values[2]-values[3])/(12*step)
            assert abs(gradient[axis].item()-fd) < 2e-7+2e-4*abs(fd), (revolute, frames, axis, step, gradient.tolist(), fd)


@pytest.mark.parametrize("revolute", [False, True], ids=["prismatic", "revolute"])
@pytest.mark.parametrize("field", ["strength_ratio", "driving/strength_ratio", "limit/strength"])
def test_joint_strength_uses_native_stiffness_scaling(tmp_path, revolute, field):
    # Native drive pushes past the upper limit when testing its strength.
    engine, world, p, module = control_world(
        tmp_path, revolute, True, 1, limits=field == "limit/strength",
        velocity_tol=1e-12 if field == "limit/strength" else 1e-9,
        adjoint_tol=1e-18 if field == "limit/strength" else 1e-14,
        strength_parameter=field,
    )
    # Observe a coordinate with a nonzero derivative, rather than summing
    # nearly cancelling entries of the affine transform.
    coordinate = {"strength_ratio": 11 if revolute else 5,
                  "driving/strength_ratio": 4 if revolute else 11,
                  "limit/strength": 4 if revolute else 2}[field]
    def loss():
        y = module()[coordinate]
        assert engine.frame_stats()["converged"]
        return y

    loss().backward()
    analytic = p.U().grad[-1].item()
    base = p.U()[-1].item()
    for scale in (1e-3, 3e-4):
        step = base * scale
        with torch.no_grad():
            p.U()[-1] = base + step
            plus = loss().item()
            p.U()[-1] = base - step
            minus = loss().item()
        fd = (plus - minus) / (2 * step)
        assert abs(fd) > 1e-7
        assert analytic == pytest.approx(fd, abs=2e-10, rel=2e-4)


@pytest.mark.parametrize("revolute", [False, True], ids=["prismatic", "revolute"])
@pytest.mark.parametrize("bound", ["lower", "upper"])
def test_joint_limit_bound_gradients_include_interval_width(tmp_path, revolute, bound):
    # The drive pushes through the upper bound. Moving the opposite lower
    # bound still affects loss by changing the interval normalization.
    engine, world, p, module = control_world(
        tmp_path, revolute, True, 1, limits=True,
        velocity_tol=1e-12, adjoint_tol=1e-18, bound_parameter=bound,
    )
    coordinate = 4 if revolute else 2

    def loss():
        y = module()[coordinate]
        assert engine.frame_stats()["converged"]
        return y

    baseline = loss()
    baseline.backward()
    ad = p.U().grad[-1].item()
    base = p.U()[-1].item()
    with torch.no_grad():
        for h in (1e-4, 3e-5):
            p.U()[-1] = base + h
            plus = loss().item()
            p.U()[-1] = base - h
            minus = loss().item()
            fd = (plus - minus) / (2 * h)
            assert abs(fd) > 1e-4
            assert ad == pytest.approx(fd, abs=2e-8, rel=3e-4)
        p.U()[-1] = .37 + (.02 if bound == "lower" else -.02)
        with pytest.raises(UIPCException, match="finite nonzero width"):
            module()
        p.U()[-1] = base
        torch.testing.assert_close(loss(), baseline.detach(), atol=2e-10, rtol=0)
