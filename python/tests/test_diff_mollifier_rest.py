"""Reference-edge dependence of normal contact, without moving that surface."""
import numpy as np
import pytest
torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, Logger, builtin, view
from uipc.constitution import AffineBodyConstitution, StableNeoHookean, ElasticModuli
from uipc.geometry import tetmesh, label_surface, label_triangle_orient, extract_surface
from uipc.torch import DiffSimParameter, DiffSimModule


@pytest.mark.cuda
@pytest.mark.parametrize("affine_support", [False, True])
def test_reference_edge_dependence_of_mollified_normal_contact(tmp_path, affine_support):
    Logger.set_level(Logger.Level.Warn)
    config = Scene.default_config()
    config["dt"] = .02
    config["gravity"] = [[0.], [0.], [-1.]]
    config["contact"]["d_hat"] = .02
    config["contact"]["friction"]["enable"] = False
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["velocity_tol"] = 1e-9
    config["newton"]["velocity_tol_relative"] = 0.
    config["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(config)
    scene.contact_tabular().default_model(0., 1e6)
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad(): parameter.U().fill_(.5)
    parameter.sync()
    a = np.array([[-.5,0.,0.], [.5,0.,0.], [0.,-.5,-.5], [0.,.5,-.5]])
    support = tetmesh(a, np.array([[0,1,2,3]], dtype=np.int32))
    label_surface(support); label_triangle_orient(support)
    if affine_support:
        support = extract_surface(support)
        AffineBodyConstitution().apply_to(support, 1e6, 10.)
        view(support.instances().find(builtin.is_fixed))[:] = 1
    else:
        StableNeoHookean().apply_to(support, ElasticModuli.youngs_poisson(1e3,.3), 10.)
        view(support.vertices().find(builtin.is_fixed))[:] = 1
    rest = support.copy()
    indices = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
    selected = int(np.argmax(np.asarray(view(rest.positions())).reshape(-1, 3)[:, 0]))
    view(indices).reshape(-1,3)[selected,0] = 0
    scene.objects().create("fixed-support").geometries().create(support, rest)
    b = np.array([[-.4,-.01,.005], [.6,.01,.005], [.1,-.5,.5], [.1,.5,.5]])
    moving = tetmesh(b, np.array([[0,1,3,2]], dtype=np.int32))
    label_surface(moving); label_triangle_orient(moving)
    AffineBodyConstitution().apply_to(moving, 1e6, 10.)
    body, _ = scene.objects().create("moving-affine").geometries().create(moving)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(body.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    module = DiffSimModule(world, 2, parameter,
        lambda _: torch.arange(offset,offset+12,dtype=torch.int32))
    weights = torch.linspace(-.4,.7,12,dtype=torch.float64).repeat(2)/2
    (module()*weights).sum().backward()
    gradient = parameter.U().grad.item()
    for h in (1e-4, 3e-5):
        values=[]
        for k in (-2,-1,1,2):
            with torch.no_grad():
                parameter.U().fill_(.5+k*h)
                values.append((module()*weights).sum().item())
            assert engine.frame_stats()["converged"]
        fd=(values[0]-8*values[1]+8*values[2]-values[3])/(12*h)
        # On FEM only the reference edge changes. For ABD the same change also
        # moves the fixed surface, exercising cancellation with current-geometry
        # and point-map derivatives instead of a spurious reference-only force.
        if not affine_support:
            assert abs(fd)>1e-7
        assert abs(gradient-fd)<1e-7+2e-4*abs(fd), (gradient,fd)
