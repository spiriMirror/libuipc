"""Edge-aligned BW rest coordinates remain differentiable at negative-Z normals."""
import numpy as np
import pytest
torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, Logger, builtin, view
from uipc.constitution import StrainLimitingBaraffWitkinShell, ElasticModuli2D
from uipc.geometry import trimesh, label_surface
from uipc.torch import DiffSimParameter, DiffSimModule

pytestmark = pytest.mark.cuda


def make_chart_world(path, mode, frames, tilt):
    Logger.set_level(Logger.Level.Warn)
    config = Scene.default_config()
    config["contact"]["enable"] = False
    config["sanity_check"]["enable"] = False
    config["gravity"] = [[0.], [0.], [-1.]]
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["velocity_tol"] = 1e-12
    config["newton"]["velocity_tol_relative"] = 0.
    config["linear_system"]["tol_rate"] = 1e-12
    config["diff_sim"]["linear_system"]["tol_rate"] = 1e-18
    scene = Scene(config)
    points = np.array([[0.,0.,0.], [1.,0.,0.], [.2,-.8,0.]])
    angle = .3
    rotation = np.array([[np.cos(angle), -np.sin(angle), 0.],
                         [np.sin(angle), np.cos(angle), 0.], [0.,0.,1.]])
    points = points @ rotation.T
    points[2, 2] = tilt
    mesh = trimesh(points, np.array([[0,1,2]], dtype=np.int32))
    label_surface(mesh)
    StrainLimitingBaraffWitkinShell().apply_to(
        mesh, stretch_a_moduli=ElasticModuli2D.youngs_poisson(1000., .3),
        stretch_b_moduli=ElasticModuli2D.youngs_poisson(2000., .3),
        shear_moduli=ElasticModuli2D.youngs_poisson(1., .3))
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:2] = 1
    rest = mesh.copy()
    initial = 0.
    if mode == "material":
        initial = float(np.asarray(view(mesh.triangles().find("mu"))).reshape(-1)[0])
        mesh.triangles().create("diff/mu", 0)
    else:
        ids = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
        selected = view(ids).reshape(-1, 3)
        if mode == "translate":
            selected[:, 2] = 0
        else:
            axis = 0 if mode == "in_plane" else 2
            selected[2, axis] = 0
            initial = points[2, axis]
            if mode == "linked_tilt":
                current_ids = mesh.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
                view(current_ids).reshape(-1, 3)[2, axis] = 0
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad(): parameter.U().fill_(initial)
    parameter.sync()
    slot, _ = scene.objects().create("negative-z-cloth").geometries().create(mesh, rest)
    engine = Engine("cuda", str(path))
    world = World(engine)
    world.init(scene)
    if not world.is_valid():
        return engine, world, parameter, None, initial
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    module = DiffSimModule(world, frames, parameter,
        lambda _: torch.arange(offset+6, offset+9, dtype=torch.int32))
    return engine, world, parameter, module, initial


@pytest.mark.parametrize("mode", ["in_plane", "translate", "material", "tilt", "linked_tilt"])
@pytest.mark.parametrize("frames", [1, 2, 3])
@pytest.mark.parametrize("tilt", [0., 1e-7])
def test_bw_selected_directions_at_and_near_negative_z(tmp_path, mode, frames, tilt):
    engine, world, parameter, module, initial = make_chart_world(tmp_path, mode, frames, tilt)
    assert world.is_valid()
    weights = torch.tensor([.2, -.5, .8], dtype=torch.float64).repeat(frames)
    (module()*weights).sum().backward()
    analytical = parameter.U().grad.item()
    if mode == "linked_tilt":
        assert abs(analytical) > 1e-5
    # The native one-sided cubic stretch extension switches at unit stretch.
    # This near-rest scene has an O(h) central-FD bias across that switch.
    # A step sweep confirms convergence to the analytic value. Keep the same
    # error criterion and use smaller perturbations, not a relaxed tolerance.
    for step in (1e-5, 3e-6):
        values = []
        for k in (-2, -1, 1, 2):
            with torch.no_grad():
                parameter.U().fill_(initial+k*step)
                values.append((module()*weights).sum().item())
            assert engine.frame_stats()["converged"]
        fd = (values[0]-8*values[1]+8*values[2]-values[3])/(12*step)
        assert abs(analytical-fd) < 1e-7+2e-4*abs(fd), (mode, analytical, fd)
