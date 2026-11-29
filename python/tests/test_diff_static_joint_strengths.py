"""Check direct joint stiffness and indirect mass terms with shared designs."""
import numpy as np
import pytest

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason
from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import (
    AffineBodyConstitution,
    AffineBodyFixedJoint,
    AffineBodySphericalJoint,
)
from uipc.geometry import extract_surface, label_surface, label_triangle_orient, tetmesh

torch = pytest.importorskip("torch")
from uipc.torch import DiffSimModule, DiffSimParameter

pytestmark = [
    pytest.mark.cuda,
    pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason),
]


@pytest.mark.parametrize("kind", ["fixed", "spherical"])
@pytest.mark.parametrize("share_rest", [False, True])
def test_static_joints_share_one_strength_design(tmp_path, kind, share_rest):
    cfg = Scene.default_config()
    cfg["gravity"] = [[2.], [-1.], [-2.]]
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["dt"] = .03
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-8
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)
    p = DiffSimParameter(scene, 1)
    baseline = .75
    with torch.no_grad():
        p.U().fill_(baseline)
    p.sync()

    points = np.vstack([np.zeros(3), np.eye(3)]) - .25
    solid = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
    label_surface(solid)
    label_triangle_orient(solid)
    fixed = extract_surface(solid)
    moving = fixed.copy()
    AffineBodyConstitution().apply_to(fixed, 1e4, 10.)
    AffineBodyConstitution().apply_to(moving, 1e4, 35.)
    view(fixed.instances().find(builtin.is_fixed))[:] = 1
    rest = fixed.copy()
    if share_rest:
        vertices = np.asarray(view(rest.positions())).reshape(-1, 3)
        vertex = int(np.argmax(vertices[:, 0]))
        indices = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
        view(indices).reshape(-1, 3)[vertex, 0] = 0

    left, _ = scene.objects().create("fixed").geometries().create(fixed, rest)
    view(moving.transforms())[0, 0, 1] = .03
    right, _ = scene.objects().create("moving").geometries().create(moving)

    ids = np.zeros(2, dtype=np.int32)
    args = ([left, left], ids, [right, right], ids, np.full(2, baseline))
    if kind == "fixed":
        joint = AffineBodyFixedJoint().create_geometry(*args)
    else:
        anchors = np.array([[0., 0., 0.], [.1, -.12, .18]])
        joint = AffineBodySphericalJoint().create_geometry(anchors, *args)
    # Both joints contribute to the same design. In the linked case the same
    # parameter also changes the fixed body's mass, seen by the moving body.
    joint.vertices().create("diff/strength_ratio", 0)
    scene.objects().create("joints").geometries().create(joint)

    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(right.geometry().meta().find(builtin.dof_offset))).item())

    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.arange(offset, offset + 12, dtype=torch.int32)

    module = DiffSimModule(world, 2, p, select)
    weights = torch.linspace(-.4, .7, 12, dtype=torch.float64)

    def loss():
        return module()[-12:] @ weights

    loss().backward()
    ad = p.U().grad.item()
    for h in (1e-4, 3e-5):
        with torch.no_grad():
            p.U().fill_(baseline + h)
            plus = loss().item()
            p.U().fill_(baseline - h)
            minus = loss().item()
        fd = (plus - minus) / (2 * h)
        assert abs(fd) > 1e-6
        assert ad == pytest.approx(fd, rel=3e-5, abs=2e-8)
