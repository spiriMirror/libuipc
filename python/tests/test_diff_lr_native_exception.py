"""Native rest-domain and collision checks on mapped optimizer steps."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, Logger, builtin, view
from uipc.geometry import tetmesh, label_surface, pointcloud
from uipc.constitution import StableNeoHookean, ElasticModuli, Particle
from uipc.torch import DiffSimParameter, DiffSimModule, DiffSimLR

pytestmark = pytest.mark.cuda


def test_lbfgs_step_cannot_move_through_a_fixed_particle(tmp_path):
    cfg = Scene.default_config()
    cfg["gravity"] = [[0.], [0.], [0.]]
    cfg["contact"].update(enable=True, d_hat=.002, d_hat_relative=0.)
    scene = Scene(cfg)
    scene.contact_tabular().default_model(0., 1e8)
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad():
        parameter.U().fill_(.5)
    parameter.sync()

    for fixed, x in [(False, .5), (True, 0.)]:
        mesh = pointcloud(np.array([[x, 0., 0.]]))
        label_surface(mesh)
        Particle().apply_to(mesh, 1000., .01)
        mesh.vertices().create("mass", 1.)
        rest = mesh.copy()
        if fixed:
            view(mesh.vertices().find(builtin.is_fixed))[:] = 1
        else:
            mesh.vertices().create("diff/position", np.array([0, -1, -1], np.int32))
        slot, _ = scene.objects().create(str(x)).geometries().create(mesh, rest)
        if not fixed:
            moving = slot

    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(view(moving.geometry().meta().find(builtin.dof_offset)).item())
    model = DiffSimModule(world, 1, parameter, lambda _: torch.tensor([offset]))
    optimizer = torch.optim.LBFGS(
        model.parameters(), lr=1., max_iter=2, line_search_fn="strong_wolfe")
    scheduler = DiffSimLR(model, optimizer)
    trials = []

    def closure():
        optimizer.zero_grad()
        x = model()[0]
        assert engine.frame_stats()["converged"]
        trials.append(x.item())
        loss = .5 * (x + .5).square()
        loss.backward()
        return loss

    optimizer.step(closure)
    scheduler.close()
    assert min(trials) < 0.
    assert .02 < model.U.item() < .5
    assert view(scene.diff_sim().parameters()).item() == pytest.approx(model.U.item())


def test_native_invalid_rest_trial_is_backtracked(tmp_path):
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    cfg["gravity"] = [[0.], [0.], [0.]]
    scene = Scene(cfg)
    mesh = tetmesh(np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]]),
                   np.array([[0,1,2,3]], dtype=np.int32))
    label_surface(mesh)
    StableNeoHookean().apply_to(mesh, ElasticModuli.youngs_poisson(1200.,.25), 10.)
    view(mesh.vertices().find(builtin.is_fixed))[:] = 1
    rest = mesh.copy()
    ids = rest.vertices().create("diff/position", -np.ones(3,dtype=np.int32))
    view(ids).reshape(-1,3)[1,0] = 0
    parameter = DiffSimParameter(scene,1)
    with torch.no_grad():
        parameter.U().fill_(1.)
    parameter.sync()
    slot,rest_slot = scene.objects().create("tet").geometries().create(mesh,rest)
    engine = Engine("cuda",str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    module = DiffSimModule(world,1,parameter,
        lambda _:torch.arange(offset,offset+12,dtype=torch.int32))
    optimizer = torch.optim.SGD(module.parameters(),lr=1.)
    scheduler = DiffSimLR(module,optimizer)
    # Proposals x=-3, -1 and 0 invert/degenerate the rest tetrahedron.
    parameter.U().grad = torch.tensor([4.],dtype=torch.float64)
    optimizer.step()
    assert parameter.U().item() == pytest.approx(.5)
    assert np.asarray(view(rest_slot.geometry().positions())).reshape(-1,3)[1,0] == pytest.approx(.5)
    with torch.no_grad():
        output = module()
    assert torch.isfinite(output).all()
    assert engine.frame_stats()["converged"]
    scheduler.close()
