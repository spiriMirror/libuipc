"""Native tetrahedral ARAP stiffness and rest-shape gradients."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import ARAP
from uipc.geometry import tetmesh
from uipc.torch import DiffSimModule, DiffSimParameter

from conftest import skip_cuda_on_macos, skip_cuda_on_macos_reason

pytestmark = [
    pytest.mark.cuda,
    pytest.mark.skipif(skip_cuda_on_macos, reason=skip_cuda_on_macos_reason),
]


@pytest.mark.parametrize("frames", [1, 3])
@pytest.mark.parametrize("explicit_mass", [False, True])
def test_arap_stiffness_and_rest_shape_match_trajectory_fd(tmp_path, frames, explicit_mass):
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["dt"] = 0.03
    cfg["gravity"] = [[0.3], [-0.6], [0.2]]
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.0
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)
    parm = DiffSimParameter(scene, 2, lambda u: torch.stack((30 * u[0].exp(), u[1])))
    rest_xyz = np.vstack((np.zeros(3), np.eye(3)))
    mesh = tetmesh(rest_xyz, np.array([[0, 1, 2, 3]], dtype=np.int32))
    ARAP().apply_to(mesh, 30.0, 10.0)
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1, 0, 1, 1]
    if explicit_mass:
        mesh.vertices().create("mass", 0.4)
    # Perturb the rest coordinate of a fixed vertex without moving its current
    # position. The free vertex starts away from the ARAP energy minimum.
    rest = mesh.copy()
    view(mesh.positions()).reshape(-1, 3)[1] += [0.10, 0.06, -0.03]
    view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[1] = [0.3, -0.2, 0.1]
    mesh.tetrahedra().create("diff/kappa", 0)
    selected = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
    view(selected).reshape(-1, 3)[0, 0] = 1
    slot, _ = scene.objects().create("arap").geometries().create(mesh, rest)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())

    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.arange(offset + 3, offset + 6, dtype=torch.int32)

    module = DiffSimModule(world, frames, parm, select)
    seed = torch.linspace(0.5, 1.2, 3 * frames, dtype=torch.float64)
    (module() * seed).sum().backward()
    gradient = parm.U().grad.detach().clone()
    for axis in range(2):
        for h in (1e-4, 3e-5):
            with torch.no_grad():
                trial = []
                for sign in (-1, 1):
                    parm.U().zero_()
                    parm.U()[axis] = sign * h
                    trial.append((module() * seed).sum().item())
            fd = (trial[1] - trial[0]) / (2 * h)
            assert abs(fd) > 1e-6
            assert gradient[axis].item() == pytest.approx(fd, abs=3e-8, rel=5e-6)
