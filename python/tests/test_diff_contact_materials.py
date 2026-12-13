"""Contact material averaging, inherited coefficients and scale-invariant planes."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Scene, builtin, view, Exception as UIPCException
from uipc.constitution import AffineBodyConstitution, Particle
from uipc.geometry import ground, halfplane, label_surface, label_triangle_orient, pointcloud, tetmesh
from uipc.torch import DiffSimParameter
from test_diff_coordinate_constraints import configuration, index, start
from test_diff_contact_restore import contact_snapshot


def fd(parameter, evaluate, axis, h):
    with torch.no_grad():
        base = parameter.U().detach().clone()
        samples = []
        for offset in (-1, 1):
            parameter.U().copy_(base)
            parameter.U()[axis] += offset * h
            samples.append(evaluate().item())
        parameter.U().copy_(base)
    return (samples[1] - samples[0]) / (2 * h)


def config(gap):
    cfg = configuration()
    cfg["contact"]["enable"] = True
    cfg["contact"]["d_hat"] = gap
    cfg["contact"]["d_hat_relative"] = 0.
    cfg["linear_system"]["use_cuda_graph"] = 0
    cfg["diff_sim"]["linear_system"]["use_cuda_graph"] = 0
    return cfg


@pytest.mark.parametrize("scale", [0., np.inf, np.nan])
def test_invalid_plane_factory_normal(scale):
    with pytest.raises(UIPCException, match="finite and nonzero"):
        halfplane(np.zeros(3), np.array([0., scale, 0.]))


def test_ground_height_uses_unit_normal():
    plane = ground(.25, np.array([0., 3., 0.]))
    np.testing.assert_allclose(np.asarray(view(plane.instances().find("P"))).reshape(3),
                               [0., .25, 0.])
    np.testing.assert_allclose(np.asarray(view(plane.instances().find("N"))).reshape(3),
                               [0., 1., 0.])


@pytest.mark.cuda
@pytest.mark.parametrize("inherit_mu", [False, True])
def test_plane_history_or_inherited_friction_matches_fd(tmp_path, inherit_mu):
    cfg = config(.01)
    cfg["gravity"] = [[0.], [-9.8], [0.]]
    scene = Scene(cfg)
    table = scene.contact_tabular()
    table.default_model(.2, 1e5)
    p = DiffSimParameter(scene, 1)
    with torch.no_grad():
        p.U().fill_(.2 if inherit_mu else -.1)
    p.sync()
    mesh = pointcloud(np.array([[0., .004, 0.]]))
    label_surface(mesh)
    Particle().apply_to(mesh, 1000., .001)
    mesh.vertices().create("mass", 1.)
    view(mesh.vertices().find(builtin.velocity)).reshape(3)[:] = [.5 if inherit_mu else 0., -.1, 0.]
    if inherit_mu:
        table.create("particle").apply_to(mesh)  # No explicit material pair with the ground.
        table.contact_models().create("diff/friction_rate", 0)
    else:
        mesh.vertices().create("diff/velocity", np.array([-1, 0, -1], dtype=np.int32))
    obj = scene.objects().create("particle and plane")
    slot, _ = obj.geometries().create(mesh)
    plane = ground(0.)
    if not inherit_mu:
        # Model imported/edited geometry which bypasses the convenience constructor.
        view(plane.instances().find("N")).reshape(3)[:] = [0., 2., 0.]
    obj.geometries().create(plane)
    engine, world, module = start(tmp_path, scene, p, 2,
        lambda _: torch.arange(index(slot), index(slot) + 3, dtype=torch.int32))
    def objective():
        return module().reshape(-1, 3)[-1, 0 if inherit_mu else 1]
    objective().backward()
    g = p.U().grad.item()
    assert abs(g) > 1e-8
    for h in (1e-4, 3e-5):
        assert g == pytest.approx(fd(p, objective, 0, h), abs=1e-11, rel=1e-5)


@pytest.mark.cuda
@pytest.mark.parametrize("initial_only", [False, True])
def test_heterogeneous_pt_parameters_match_fd(tmp_path, initial_only):
    cfg = config(.005)
    cfg["gravity"] = [[0.], [0.], [0.]]
    scene = Scene(cfg)
    table = scene.contact_tabular()
    table.default_model(.2, 3e8)
    second = table.create("second material")
    row = table.insert(table.default_element(), second, .35, 6e8)
    if initial_only:
        p = DiffSimParameter(scene, 1)
        with torch.no_grad(): p.U().fill_(-.1)
    else:
        rows = table.contact_models()
        mu = view(rows.create("diff/friction_rate", -1)).reshape(-1)
        mu[0], mu[row] = 0, 1
        stiffness = view(rows.create("diff/resistance", -1)).reshape(-1)
        stiffness[0], stiffness[row] = 2, 3
        units = torch.tensor([1., 1., 1e8, 1e8], dtype=torch.float64)
        p = DiffSimParameter(scene, 4, lambda u: u * units)
        with torch.no_grad(): p.U().copy_(torch.tensor([.2, .35, 3., 6.], dtype=torch.float64))
    p.sync()
    plate = tetmesh(np.array([[-1.,0.,-1.], [1.,0.,-1.], [0.,0.,1.], [0.,-.1,0.]]),
                    np.array([[0,1,2,3]], dtype=np.int32))
    label_surface(plate)
    label_triangle_orient(plate)
    AffineBodyConstitution().apply_to(plate, 1e6, 100.)
    ids = plate.vertices().create(builtin.contact_element_id, 0)
    view(ids).reshape(-1)[:] = [0, second.id(), 0, 0]
    view(plate.instances().find(builtin.velocity))[0, 0, 3] = .1
    scene.objects().create("plate").geometries().create(plate)
    mesh = pointcloud(np.array([[.13,.0059,.07]]))
    label_surface(mesh)
    Particle().apply_to(mesh, 1000., .001)
    mesh.vertices().create("mass", 1.)
    mesh.vertices().create(builtin.gravity, np.array([0.,-9.8,0.]))
    view(mesh.vertices().find(builtin.velocity)).reshape(3)[:] = [0.,-.1,0.]
    if initial_only:
        mesh.vertices().create("diff/velocity", np.array([-1, 0, -1], dtype=np.int32))
    point, _ = scene.objects().create("point").geometries().create(mesh)
    engine, world, module = start(tmp_path, scene, p, 2,
        lambda _: torch.arange(index(point), index(point)+3, dtype=torch.int32))
    def objective():
        final = module().reshape(-1,3)[-1]
        return final[0] + final[1]
    loss = objective()
    snapshot = contact_snapshot(world)
    assert snapshot["PT+N", "energy"]["count"] == 1
    assert snapshot["PT+F", "energy"]["count"] == 1
    loss.backward()
    g = p.U().grad.detach().numpy()
    if not initial_only:
        np.testing.assert_allclose(g[[0,2]], 2 * g[[1,3]], rtol=1e-7, atol=1e-12)
    for axis in range(g.size):
        assert abs(g[axis]) > 1e-8
        for h in (1e-4, 3e-5):
            assert g[axis] == pytest.approx(fd(p, objective, axis, h), abs=3e-9, rel=3e-4)


@pytest.mark.cuda
def test_negative_friction_rate_rejected_and_rolled_back(tmp_path):
    from uipc import Engine, World

    # A raw attribute edit can bypass the setter and must fail at initialization.
    bad_cfg = config(.01)
    bad_cfg["diff_sim"]["enable"] = 1
    bad_scene = Scene(bad_cfg)
    bad_scene.contact_tabular().default_model(.1, 1e5)
    view(bad_scene.contact_tabular().contact_models().find("friction_rate"))[0] = -.1
    mesh = pointcloud(np.array([[0., .004, 0.]]))
    label_surface(mesh)
    Particle().apply_to(mesh, 1000., .001)
    obj = bad_scene.objects().create("particle")
    obj.geometries().create(mesh)
    obj.geometries().create(ground(0.))
    bad_world = World(Engine("cuda", str(tmp_path / "init_fail")))
    with pytest.raises(UIPCException, match="friction rate"):
        bad_world.init(bad_scene)

    # Negative update on diff/friction_rate must fail and roll back cleanly.
    cfg = config(.01)
    cfg["gravity"] = [[0.], [-9.8], [0.]]
    scene = Scene(cfg)
    table = scene.contact_tabular()
    table.default_model(.2, 1e5)
    p = DiffSimParameter(scene, 1)
    with torch.no_grad():
        p.U().fill_(.2)
    p.sync()
    table.contact_models().create("diff/friction_rate", 0)
    mesh = pointcloud(np.array([[0., .004, 0.]]))
    label_surface(mesh)
    Particle().apply_to(mesh, 1000., .001)
    mesh.vertices().create("mass", 1.)
    view(mesh.vertices().find(builtin.velocity)).reshape(3)[:] = [.5, -.1, 0.]
    obj = scene.objects().create("particle and plane")
    slot, _ = obj.geometries().create(mesh)
    obj.geometries().create(ground(0.))
    engine, world, module = start(
        tmp_path / "rollback", scene, p, 1,
        lambda _: torch.arange(index(slot), index(slot) + 3, dtype=torch.int32),
    )
    with torch.no_grad():
        p.U().fill_(-.1)
    with pytest.raises(UIPCException, match="friction rate"):
        p.sync()
    assert float(view(scene.diff_sim().parameters())[0]) == pytest.approx(.2)
    with torch.no_grad():
        p.U().fill_(.2)
    module().sum().backward()
    assert torch.isfinite(p.U().grad).all()
