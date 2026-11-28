"""The FEM soft position spring uses the rest-shape-dependent vertex mass."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import (
    ElasticModuli, ElasticModuli2D, LinearElasticShell, SoftPositionConstraint,
    StableNeoHookean,
)
from uipc.geometry import label_surface, tetmesh, trimesh
from uipc.torch import DiffSimModule, DiffSimParameter


@pytest.mark.cuda
@pytest.mark.parametrize("tet", [False, True], ids=["membrane", "tet"])
@pytest.mark.parametrize("frames", [1, 2])
@pytest.mark.parametrize("explicit_mass", [False, True], ids=["derived-mass", "fixed-mass"])
def test_rest_mass_of_soft_position_constraint(tmp_path, tet, frames, explicit_mass):
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["dt"] = 0.03
    cfg["gravity"] = [[0.4], [-1.0], [0.0]]
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-11
    cfg["newton"]["velocity_tol_relative"] = 0.0
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad():
        parameter.U().zero_()
    parameter.sync()
    if tet:
        points = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        mesh = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
        StableNeoHookean().apply_to(mesh, ElasticModuli.youngs_poisson(1200., .25), 10.)
    else:
        points = np.array([[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]])
        mesh = trimesh(points, np.array([[0, 1, 2], [0, 2, 3]], dtype=np.int32))
        LinearElasticShell().apply_to(mesh, ElasticModuli2D.youngs_poisson(1200., .25),
                                     10., .001)
    label_surface(mesh)
    if explicit_mass:
        # In this control the spring and inertia are unchanged by a rest edit.
        # Elastic forces still depend on that edit, so the FD is not trivial.
        mesh.vertices().create("mass", .3 if tet else .003)
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1, 0, 0, 1]
    SoftPositionConstraint().apply_to(mesh, 3.)
    view(mesh.vertices().find(builtin.is_constrained)).reshape(-1)[2] = 1
    view(mesh.vertices().find(builtin.aim_position)).reshape(-1, 3)[2, 0] += .3
    rest = mesh.copy()
    ids = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
    view(ids).reshape(-1, 3)[0, 0] = 0
    slot, _ = scene.objects().create("designed").geometries().create(mesh, rest)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).item())
    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.arange(offset, offset + 12, dtype=torch.int32)
    module = DiffSimModule(world, frames, parameter, select)
    weights = torch.linspace(-.3, .8, 12 * frames, dtype=torch.float64)
    (module() * weights).sum().backward()
    derivative = parameter.U().grad.item()
    for h in (1e-4, 3e-5):
        values = []
        for k in (-2, -1, 1, 2):
            with torch.no_grad():
                parameter.U().fill_(k * h)
                values.append((module() * weights).sum().item())
        fd = (values[0] - 8 * values[1] + 8 * values[2] - values[3]) / (12 * h)
        assert abs(fd) > 1e-6
        assert derivative == pytest.approx(fd, abs=2e-8, rel=2e-4)
