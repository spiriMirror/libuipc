"""Actual native rest-domain rejection must backtrack, not escape the scheduler."""
import numpy as np
import pytest

torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, Logger, builtin, view
from uipc.geometry import tetmesh, label_surface
from uipc.constitution import StableNeoHookean, ElasticModuli
from uipc.torch import DiffSimParameter, DiffSimModule, DiffSimLR

pytestmark = pytest.mark.cuda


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
    scheduler._hook.remove()
