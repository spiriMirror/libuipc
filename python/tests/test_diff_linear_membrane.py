"""Native linear-membrane material/rest gradients through actual trajectories."""
import numpy as np
import pytest
torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, Logger, builtin, view
from uipc.geometry import trimesh, label_surface
from uipc.constitution import LinearElasticShell, ElasticModuli2D
from uipc.torch import DiffSimParameter, DiffSimModule

pytestmark = pytest.mark.cuda


@pytest.mark.parametrize("kind", ["lambda","mu","linked_rest","fixed_rest"])
@pytest.mark.parametrize("frames", [1,2,3])
@pytest.mark.parametrize("contact_pipeline", [False])  # Contact assembly is verified with its adjoint providers.
def test_linear_membrane_trajectory_fd(tmp_path,kind,frames,contact_pipeline):
    Logger.set_level(Logger.Level.Warn)
    cfg=Scene.default_config()
    cfg["contact"]["enable"]=contact_pipeline
    cfg["sanity_check"]["enable"]=False
    cfg["dt"]=.03
    cfg["gravity"]=[[.4],[-1.],[0.]]
    cfg["newton"]["semi_implicit"]["enable"]=0
    cfg["newton"]["velocity_tol"]=1e-11
    cfg["newton"]["velocity_tol_relative"]=0.
    cfg["linear_system"]["tol_rate"]=1e-12
    scene=Scene(cfg)
    x=np.array([[0.,0.,0.],[1.,0.,0.],[1.,1.,0.],[0.,1.,0.]])
    mesh=trimesh(x,np.array([[0,1,2],[0,2,3]],dtype=np.int32))
    label_surface(mesh)
    LinearElasticShell().apply_to(mesh,ElasticModuli2D.youngs_poisson(1200.,.25),10.,.001)
    assert int(np.asarray(view(mesh.meta().find(builtin.constitution_uid))).reshape(-1)[0])==820
    view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:]=[1,0,0,1]
    # Without coordinate masks the contact pipeline may prelaunch this material
    # on a side stream; both dispatch paths must retain the same derivatives.
    if not contact_pipeline:
        mesh.vertices().create("fixed_dofs",np.array([0,0,1],dtype=np.int32))
    rest=mesh.copy()
    if kind in ("lambda","mu"):
        value=float(np.asarray(view(mesh.triangles().find(kind))).reshape(-1)[0])
        mesh.triangles().create("diff/"+kind,0)
        initial=np.log(value)
        mapping=lambda u:torch.exp(u)
    else:
        vertex,axis=(2,1) if kind=="linked_rest" else (0,0)
        ids=rest.vertices().create("diff/position",-np.ones(3,dtype=np.int32))
        view(ids).reshape(-1,3)[vertex,axis]=0
        if kind=="linked_rest":
            ids=mesh.vertices().create("diff/position",-np.ones(3,dtype=np.int32))
            view(ids).reshape(-1,3)[vertex,axis]=0
        initial=x[vertex,axis]
        mapping=None
    p=DiffSimParameter(scene,1,mapping)
    with torch.no_grad():p.U().fill_(initial)
    p.sync()
    slot,_=scene.objects().create("linear-membrane").geometries().create(mesh,rest)
    engine=Engine("cuda",str(tmp_path)); world=World(engine); world.init(scene)
    assert world.is_valid()
    offset=int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.arange(offset,offset+12,dtype=torch.int32)
    module=DiffSimModule(world,frames,p,select)
    weights=torch.linspace(-.3,.8,12*frames,dtype=torch.float64)
    (module()*weights).sum().backward()
    analytic=p.U().grad.item()
    assert abs(analytic)>1e-9
    for h in (1e-4,3e-5):
        samples=[]
        for k in (-2,-1,1,2):
            with torch.no_grad():
                p.U().fill_(initial+k*h)
                samples.append((module()*weights).sum().item())
        fd=(samples[0]-8*samples[1]+8*samples[2]-samples[3])/(12*h)
        assert abs(analytic-fd)<2e-8+2e-4*abs(fd),(kind,frames,analytic,fd)
