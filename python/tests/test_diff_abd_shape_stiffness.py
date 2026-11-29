"""Use real forward solves to check affine state Hessians and shape stiffness."""
import numpy as np
import pytest

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason
from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import AffineBodyConstitution
from uipc.geometry import label_surface, label_triangle_orient, tetmesh

torch = pytest.importorskip("torch")
from uipc.torch import DiffSimModule, DiffSimParameter

pytestmark = [
    pytest.mark.cuda,
    pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason),
]


@pytest.mark.parametrize("model", ["ARAP", "OrthoPotential"])
@pytest.mark.parametrize("parameter", ["initial_affine", "stiffness"])
@pytest.mark.parametrize("frames", [1, 2])
def test_affine_shape_energy_derivatives(tmp_path, model, parameter, frames):
    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["gravity"] = [[0.], [0.], [0.]]
    config["dt"] = .005
    config["newton"]["semi_implicit"]["enable"] = False
    config["newton"]["velocity_tol"] = 1e-7
    config["newton"]["velocity_tol_relative"] = 0.
    config["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(config)

    points = .1 * np.vstack([np.zeros(3), np.eye(3)])
    points -= points.mean(axis=0)
    mesh = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
    label_surface(mesh)
    label_triangle_orient(mesh)
    AffineBodyConstitution({"name": model}).apply_to(mesh, 1000., 1000.)
    # A nonsymmetric affine state distinguishes row- and column-major Hessians.
    affine = np.array([[.8, .5, 0.], [-.5, .78, .02], [.01, 0., .98]])
    view(mesh.transforms())[0, :3, :3] = affine

    if parameter == "initial_affine":
        indices = -np.ones((4, 4), dtype=np.int32)
        indices[0, 1] = 0
        mesh.instances().create("diff/transform", indices)
        p = DiffSimParameter(scene, 1)
        base = affine[0, 1]
    else:
        mesh.instances().create("diff/kappa", 0)
        p = DiffSimParameter(scene, 1, lambda u: 1000. * u)
        base = 1.
    with torch.no_grad():
        p.U().fill_(base)
    p.sync()
    slot, _ = scene.objects().create("body").geometries().create(mesh)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.arange(offset, offset + 12, dtype=torch.int32)

    module = DiffSimModule(world, frames, p, select)
    weights = torch.linspace(-.5, .9, 12, dtype=torch.float64)

    def loss():
        return module()[-12:] @ weights

    loss().backward()
    ad = p.U().grad.item()
    for h in (1e-4, 3e-5):
        with torch.no_grad():
            p.U().fill_(base + h)
            plus = loss().item()
            p.U().fill_(base - h)
            minus = loss().item()
        fd = (plus - minus) / (2 * h)
        assert abs(fd) > 1e-5
        assert ad == pytest.approx(fd, rel=2e-5, abs=1e-8)
