"""Per-coordinate FEM constraints in forward, coupled and adjoint equations."""
import numpy as np
import pytest
torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, Logger, Exception as UIPCException, builtin, view
from uipc.geometry import pointcloud, tetmesh, trimesh, label_surface, label_triangle_orient
from uipc.constitution import Particle, StableNeoHookean, NeoHookeanShell, AffineBodyConstitution, ElasticModuli, ElasticModuli2D
from uipc.torch import DiffSimParameter, DiffSimModule

pytestmark = pytest.mark.cuda


def configuration():
    Logger.set_level(Logger.Level.Warn)
    cfg = Scene.default_config()
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["dt"] = .02
    cfg["gravity"] = [[1.], [-2.], [3.]]
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.
    cfg["linear_system"]["tol_rate"] = 1e-12
    return cfg


def index(slot):
    return int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])


def start(tmp_path, scene, p, frames, select):
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    def checked(info):
        assert engine.frame_stats()["converged"]
        return select(info)
    return engine, world, DiffSimModule(world, frames, p, checked)


def check_fd(p, module, weights, axes):
    (module()*weights).sum().backward()
    gradient = p.U().grad.detach().clone()
    baseline = p.U().detach().clone()
    for axis in axes:
        for h in (1e-4, 3e-5):
            values = []
            for k in (-2,-1,1,2):
                with torch.no_grad():
                    p.U().copy_(baseline)
                    p.U()[axis] += k*h
                    values.append((module()*weights).sum().item())
            fd = (values[0]-8*values[1]+8*values[2]-values[3])/(12*h)
            assert abs(gradient[axis].item()-fd) < 2e-7+2e-4*abs(fd), (gradient.tolist(), axis, h, fd)
    return gradient


def test_translated_neo_hookean_shell_trajectory_design_gradients(tmp_path):
    """Both frames contribute to a relative edge observation in each world."""
    def run(translation, workspace):
        scene = Scene(configuration())
        rest_positions = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]) + translation
        mesh = trimesh(rest_positions, np.array([[0, 1, 2]], dtype=np.int32))
        label_surface(mesh)
        NeoHookeanShell().apply_to(mesh, ElasticModuli2D.youngs_poisson(1200., .25),
                                  10., .001)
        view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:] = [1, 0, 1]
        rest = mesh.copy()
        view(mesh.positions()).reshape(-1, 3)[1] += [.125, .0625, .03125]
        moduli = []
        for k, name in enumerate(("lambda", "mu")):
            moduli.append(np.asarray(view(mesh.triangles().find(name))).item())
            mesh.triangles().create("diff/" + name, k)
        indices = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
        view(indices).reshape(-1, 3)[1, 0] = 2
        p = DiffSimParameter(scene, 3, lambda u: torch.stack((
            moduli[0] * u[0].exp(), moduli[1] * u[1].exp(), rest_positions[1, 0] + u[2])))
        slot, _ = scene.objects().create("shell").geometries().create(mesh, rest)
        engine, world, module = start(
            workspace, scene, p, 2, lambda _: torch.arange(index(slot), index(slot) + 6,
                                                          dtype=torch.int32))

        def objective():
            positions = module().reshape(2, 2, 3)
            edge = positions[:, 1] - positions[:, 0]
            return (edge[0, 0] + .25 * edge[0, 1] + 2 * edge[1, 0] - .5 * edge[1, 1])

        loss = objective()
        loss.backward()
        gradient = p.U().grad.detach().clone()
        with torch.no_grad():
            for axis in range(3):
                for h in (1e-4, 3e-5):
                    p.U()[axis] = -h
                    lower = objective().item()
                    p.U()[axis] = h
                    upper = objective().item()
                    p.U()[axis] = 0.
                    fd = (upper - lower) / (2 * h)
                    assert abs(fd) > 1e-5
                    assert gradient[axis].item() == pytest.approx(fd, rel=1e-6, abs=2e-9)
        return loss.item(), gradient

    a, ga = run(np.zeros(3), tmp_path / "local")
    b, gb = run(np.array([100., -50., 25.]), tmp_path / "translated")
    assert b == pytest.approx(a, rel=0., abs=3e-10)
    torch.testing.assert_close(gb, ga, rtol=1e-7, atol=3e-9)


@pytest.mark.parametrize("frames", [1,2,3])
@pytest.mark.parametrize("dynamic", [0,1])
def test_partial_particle_initial_inputs_and_history(tmp_path, frames, dynamic):
    scene = Scene(configuration())
    p = DiffSimParameter(scene, 3)
    with torch.no_grad(): p.U().copy_(torch.tensor([-.5,.2,.6], dtype=torch.float64))
    p.sync()
    mesh = pointcloud(np.array([[.1,.2,.3]]))
    Particle().apply_to(mesh, 1000., .01)
    view(mesh.vertices().find(builtin.is_dynamic))[:] = dynamic
    mesh.vertices().create("fixed_dofs", np.array([1,0,1], dtype=np.int32))
    rest = mesh.copy()
    mesh.vertices().create("diff/velocity", np.array([-1,0,2], dtype=np.int32))
    mesh.vertices().create("diff/position", np.array([-1,1,-1], dtype=np.int32))
    view(mesh.vertices().find(builtin.velocity)).reshape(-1,3)[:] = np.array([5.,-.5,.6])
    slot, _ = scene.objects().create("particle").geometries().create(mesh, rest)
    engine, world, module = start(tmp_path, scene, p, frames,
                                  lambda _: torch.arange(index(slot),index(slot)+3,dtype=torch.int32))
    output = module().reshape(frames,3)
    times = torch.arange(1,frames+1,dtype=torch.float64)
    expected_y = .2 + (dynamic*(-.5)*.02*times) - 2*.02**2*(times*(times+1)/2 if dynamic else times)
    torch.testing.assert_close(output[:,0], torch.full((frames,),.1,dtype=torch.float64),atol=1e-14,rtol=0)
    torch.testing.assert_close(output[:,2], torch.full((frames,),.3,dtype=torch.float64),atol=1e-14,rtol=0)
    torch.testing.assert_close(output[:,1], expected_y,atol=1e-12,rtol=1e-10)
    gradient = check_fd(p, module, torch.linspace(.1,1.,3*frames,dtype=torch.float64), range(3))
    assert gradient[2].item() == 0
    if not dynamic:
        assert gradient[0].item() == 0


@pytest.mark.parametrize("shell", [False,True])
@pytest.mark.parametrize("frames", [1,2,3])
@pytest.mark.parametrize("preconditioner", ["diag","mas"])
def test_material_gradient_on_constrained_coordinates(tmp_path, shell, frames, preconditioner):
    cfg = configuration()
    cfg["gravity"] = [[.4],[-1.],[2.]]
    cfg["linear_system"]["fem_preconditioner"] = preconditioner
    scene = Scene(cfg)
    if shell:
        mesh = trimesh(np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.]]),
                       np.array([[0,1,2]],dtype=np.int32))
        material = ElasticModuli2D.youngs_poisson(1000.,.3)
        NeoHookeanShell().apply_to(mesh, material, 10., .001)
        mesh.triangles().create("diff/mu",0)
        view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:2] = 1
        mesh.vertices().create("fixed_dofs",np.array([0,0,1],dtype=np.int32))
        chosen = 2
    else:
        mesh = tetmesh(np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[.1,.1,1.]]),
                       np.array([[0,1,2,3]],dtype=np.int32))
        material = ElasticModuli.youngs_poisson(1000.,.3)
        StableNeoHookean().apply_to(mesh,material,10.)
        mesh.tetrahedra().create("diff/mu",0)
        view(mesh.vertices().find(builtin.is_fixed)).reshape(-1)[:3] = 1
        mesh.vertices().create("fixed_dofs",np.array([1,1,0],dtype=np.int32))
        chosen = 3
    label_surface(mesh)
    p = DiffSimParameter(scene,1,lambda u:torch.exp(u))
    with torch.no_grad(): p.U().fill_(np.log(material.mu()))
    p.sync()
    slot,_=scene.objects().create("elastic").geometries().create(mesh)
    engine,world,module=start(tmp_path,scene,p,frames,
        lambda _:torch.arange(index(slot)+3*chosen,index(slot)+3*chosen+3,dtype=torch.int32))
    gradient=check_fd(p,module,torch.linspace(.2,.9,frames*3,dtype=torch.float64),[0])
    assert abs(gradient.item())>1e-9
    world.retrieve()
    result=np.asarray(view(slot.geometry().positions())).reshape(-1,3)[chosen]
    if shell:
        assert result[2]==0
    else:
        np.testing.assert_array_equal(result[:2],[.1,.1])


@pytest.mark.parametrize("graph_mode", [0, 1, 2])
def test_partial_constraint_keeps_mixed_friction_gradient(tmp_path, graph_mode):
    cfg=configuration()
    cfg["linear_system"]["use_cuda_graph"] = graph_mode
    cfg["diff_sim"]["linear_system"]["use_cuda_graph"] = graph_mode
    cfg["gravity"]=[[0.],[0.],[0.]]
    cfg["contact"]["enable"]=True
    cfg["contact"]["d_hat"]=.005
    scene=Scene(cfg)
    scene.contact_tabular().default_model(.2,1e6)
    scene.contact_tabular().contact_models().create("diff/friction_rate",0)
    p=DiffSimParameter(scene,1)
    with torch.no_grad(): p.U().fill_(.2)
    p.sync()
    # A tetrahedron with a horizontal upper face.
    plate=tetmesh(np.array([[-1.,0.,-1.],[1.,0.,-1.],[0.,0.,1.],[0.,-.1,0.]]),
                  np.array([[0,1,2,3]],dtype=np.int32))
    label_surface(plate); label_triangle_orient(plate)
    AffineBodyConstitution().apply_to(plate,1e6,100.)
    velocity=plate.instances().find(builtin.velocity)
    if velocity is None:
        velocity=plate.instances().create(builtin.velocity,np.zeros((4,4)))
    view(velocity)[0,0,3]=.1
    body,_=scene.objects().create("moving-plate").geometries().create(plate)
    mesh=pointcloud(np.array([[.13,.002,.07]]))
    Particle().apply_to(mesh,1000.,.001)
    label_surface(mesh)
    mesh.vertices().create("mass",1.)
    view(mesh.vertices().find(builtin.velocity)).reshape(-1,3)[:] = np.array([0.,-.1,0.])
    mesh.vertices().create("fixed_dofs",np.array([1,0,1],dtype=np.int32))
    point,_=scene.objects().create("guided-point").geometries().create(mesh)
    _,world,module=start(tmp_path,scene,p,2,lambda _:
        torch.cat([torch.arange(index(body),index(body)+12,dtype=torch.int32),
                   torch.arange(index(point),index(point)+3,dtype=torch.int32)]))
    gradient=check_fd(p,module,torch.linspace(.1,.8,30,dtype=torch.float64),[0])
    assert abs(gradient.item())>1e-8
    world.retrieve()
    np.testing.assert_array_equal(np.asarray(view(point.geometry().positions())).reshape(-1,3)[0,[0,2]],[.13,.07])


@pytest.mark.parametrize("mask", [[-1,0,0],[0,2,0]])
def test_invalid_coordinate_mask_rejected(tmp_path,mask):
    scene=Scene(configuration())
    mesh=pointcloud(np.array([[0.,0.,0.]]))
    Particle().apply_to(mesh,1000.,.01)
    mesh.vertices().create("fixed_dofs",np.array(mask,dtype=np.int32))
    scene.objects().create("invalid").geometries().create(mesh)
    engine=Engine("cuda",str(tmp_path)); world=World(engine)
    with pytest.raises(UIPCException,match="fixed_dofs entries"):
        world.init(scene)


@pytest.mark.parametrize("integrator", ["bdf1","bdf2"])
def test_forward_component_mask_and_full_fixed_equivalence(tmp_path,integrator):
    def simulate(name, mask=None, fixed=False):
        cfg=configuration()
        cfg["integrator"]["type"]=integrator
        scene=Scene(cfg)
        mesh=pointcloud(np.array([[.1,.2,.3]]))
        Particle().apply_to(mesh,1000.,.01)
        view(mesh.vertices().find(builtin.velocity)).reshape(-1,3)[:]=[.4,.5,.6]
        view(mesh.vertices().find(builtin.is_fixed))[:]=int(fixed)
        if mask is not None:
            mesh.vertices().create("fixed_dofs",np.array(mask,dtype=np.int32))
        slot,_=scene.objects().create("particle").geometries().create(mesh)
        engine=Engine("cuda",str(tmp_path/name)); world=World(engine); world.init(scene)
        assert world.is_valid()
        states=[]
        for _ in range(3):
            world.advance(); world.retrieve()
            assert engine.frame_stats()["converged"]
            states.append(np.array(view(slot.geometry().positions()),copy=True).reshape(3))
        return np.array(states)
    free=simulate("free")
    np.testing.assert_allclose(simulate("zeros",[0,0,0]),free,atol=1e-13,rtol=0)
    partial=simulate("partial",[0,1,0])
    np.testing.assert_allclose(partial[:,[0,2]],free[:,[0,2]],atol=1e-13,rtol=0)
    np.testing.assert_array_equal(partial[:,1],np.full(3,.2))
    np.testing.assert_array_equal(simulate("all",[1,1,1]),simulate("legacy",fixed=True))


@pytest.mark.parametrize("rotated", [False,True])
def test_initial_parameter_cannot_move_a_constrained_world_coordinate(tmp_path,rotated):
    scene=Scene(configuration())
    p=DiffSimParameter(scene,1)
    with torch.no_grad(): p.U().fill_(.2)
    p.sync()
    mesh=pointcloud(np.array([[.1,.2,.3]]))
    Particle().apply_to(mesh,1000.,.01)
    mesh.vertices().create("fixed_dofs",np.array([1,0,0] if rotated else [0,0,1],dtype=np.int32))
    if rotated:
        view(mesh.transforms())[0,:2,:2]=np.array([[1.,-1.],[1.,1.]])/np.sqrt(2)
    rest=mesh.copy()
    mesh.vertices().create("diff/position",np.array([-1,0,-1] if rotated else [-1,-1,0],dtype=np.int32))
    scene.objects().create("invalid-initial-input").geometries().create(mesh,rest)
    engine=Engine("cuda",str(tmp_path)); world=World(engine)
    with pytest.raises(UIPCException,match="changes fixed FEM coordinate"):
        world.init(scene)
