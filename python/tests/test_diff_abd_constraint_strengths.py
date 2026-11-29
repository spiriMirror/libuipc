"""Translation and rotation strengths use distinct mass blocks in the adjoint."""
import numpy as np
import pytest

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason
from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import AffineBodyConstitution, SoftTransformConstraint
from uipc.geometry import label_surface, label_triangle_orient, tetmesh

torch = pytest.importorskip("torch")
from uipc.torch import DiffSimModule, DiffSimParameter

pytestmark = [
    pytest.mark.cuda,
    pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason),
]


@pytest.mark.parametrize("frames", [1, 3])
def test_soft_transform_strengths(tmp_path, frames):
    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["gravity"] = [[0.], [0.], [0.]]
    config["dt"] = .02
    config["newton"]["semi_implicit"]["enable"] = False
    config["newton"]["velocity_tol"] = 1e-8
    config["newton"]["velocity_tol_relative"] = 0.
    config["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(config)
    p = DiffSimParameter(scene, 2)
    baseline = torch.tensor([3., .7], dtype=torch.float64)
    with torch.no_grad():
        p.U().copy_(baseline)
    p.sync()

    # Non-zero centroid exercises the tensor coupling in M_cm.
    points = np.array([.2, .1, .15]) + np.vstack([np.zeros(3), np.eye(3)])
    mesh = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
    label_surface(mesh)
    label_triangle_orient(mesh)
    AffineBodyConstitution().apply_to(mesh, 1e4, 10.)
    SoftTransformConstraint().apply_to(mesh, baseline.numpy())
    view(mesh.instances().find(builtin.is_constrained))[:] = 1
    aim = np.eye(4)
    cos, sin = np.cos(.2), np.sin(.2)
    aim[:2, :2] = [[cos, -sin], [sin, cos]]
    aim[1, 3] = .2
    view(mesh.instances().find(builtin.aim_transform))[0] = aim
    mesh.instances().create("diff/strength_ratio", np.array([0, 1], dtype=np.int32))
    obj = scene.objects().create("controlled")
    slot, _ = obj.geometries().create(mesh)
    if frames > 1:
        def toggle(info):
            mesh = info.geo_slots()[0].geometry()
            view(mesh.instances().find(builtin.is_constrained))[:] = info.frame() != 2
        scene.animator().insert(obj, toggle)

    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.arange(offset, offset + 12, dtype=torch.int32)

    mod = DiffSimModule(world, frames, p, select)
    weights = torch.linspace(-.5, .9, 12, dtype=torch.float64)

    def loss():
        return mod()[-12:] @ weights

    loss().backward()
    ad = p.U().grad.detach().clone()
    for axis in range(2):
        for h in (1e-4, 3e-5):
            with torch.no_grad():
                p.U().copy_(baseline)
                p.U()[axis] += h
                plus = loss().item()
                p.U()[axis] -= 2 * h
                minus = loss().item()
            fd = (plus - minus) / (2 * h)
            assert abs(fd) > 1e-5
            assert ad[axis].item() == pytest.approx(fd, abs=3e-8, rel=3e-5)
