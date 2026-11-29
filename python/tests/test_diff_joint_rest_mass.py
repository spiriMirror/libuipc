"""Changing only a fixed body's shape differentiates joint mass scaling."""
import numpy as np
import pytest
torch = pytest.importorskip("torch")
from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import (
    AffineBodyConstitution, AffineBodyRevoluteJoint, AffineBodyPrismaticJoint,
    AffineBodyDrivingRevoluteJoint, AffineBodyDrivingPrismaticJoint,
    AffineBodyFixedJoint, AffineBodySphericalJoint,
)
from uipc.geometry import tetmesh, label_surface, label_triangle_orient, extract_surface
from uipc.torch import DiffSimParameter, DiffSimModule

pytestmark = pytest.mark.cuda


@pytest.mark.parametrize("kind", ["prismatic", "revolute", "fixed", "spherical"])
@pytest.mark.parametrize("frames", [1, 2])
def test_fixed_body_rest_mass_enters_coupled_joint_stiffness(tmp_path, kind, frames):
    revolute = kind == "revolute"
    static = kind in ("fixed", "spherical")
    cfg = Scene.default_config()
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    if static:
        cfg["gravity"] = [[2.0], [-1.0], [-2.0]]
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["dt"] = 0.03
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-10
    cfg["newton"]["velocity_tol_relative"] = 0.0
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad(): parameter.U().fill_(0.75)
    parameter.sync()
    vertices = np.array([[0.,0.,0.], [1.,0.,0.], [0.,1.,0.], [0.,0.,1.]]) - 0.25
    volume = tetmesh(vertices, np.array([[0,1,2,3]], dtype=np.int32))
    label_surface(volume)
    label_triangle_orient(volume)
    surface = extract_surface(volume)
    AffineBodyConstitution().apply_to(surface, 1e4, 10.0)
    fixed = surface.copy()
    view(fixed.instances().find(builtin.is_fixed))[:] = 1
    rest = fixed.copy()
    selected = rest.vertices().create("diff/position", -np.ones(3, dtype=np.int32))
    vertex = int(np.argmax(np.asarray(view(rest.positions())).reshape(-1, 3)[:,0]))
    view(selected).reshape(-1,3)[vertex,0] = 0
    left, _ = scene.objects().create("fixed-design").geometries().create(fixed, rest)
    moving = surface.copy()
    view(moving.transforms())[0,0,1] = 0.03
    right, _ = scene.objects().create("moving").geometries().create(moving)
    if static:
        joint = AffineBodyFixedJoint() if kind == "fixed" else AffineBodySphericalJoint()
        arguments = ([left], np.array([0], dtype=np.int32),
                     [right], np.array([0], dtype=np.int32), np.array([0.2]))
        mesh = joint.create_geometry(*arguments) if kind == "fixed" else joint.create_geometry(
            np.array([[0.,0.,0.]]), *arguments)
    else:
        joint = AffineBodyRevoluteJoint() if revolute else AffineBodyPrismaticJoint()
        mesh = joint.create_geometry(np.array([[0.,0.,0.]]), np.array([[0.,0.,1.]]),
            [left], np.array([0], dtype=np.int32), [right], np.array([0], dtype=np.int32), np.array([0.2]))
        driver = AffineBodyDrivingRevoluteJoint() if revolute else AffineBodyDrivingPrismaticJoint()
        driver.apply_to(mesh, 1.0)
        view(mesh.edges().find("driving/is_constrained"))[:] = 1
        view(mesh.edges().find("is_passive"))[:] = 0
        view(mesh.edges().find("aim_angle" if revolute else "aim_distance"))[:] = 0.2
    scene.objects().create("joint").geometries().create(mesh)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(right.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])
    module = DiffSimModule(world, frames, parameter,
        lambda _: torch.arange(offset, offset+12, dtype=torch.int32))
    weights = torch.linspace(-0.4, 0.7, 12, dtype=torch.float64).repeat(frames)/frames
    (module()*weights).sum().backward()
    analytical = parameter.U().grad.item()
    for h in (1e-4, 3e-5):
        outputs = []
        for k in (-2, -1, 1, 2):
            with torch.no_grad():
                parameter.U().fill_(0.75 + k*h)
                outputs.append((module()*weights).sum().item())
            assert engine.frame_stats()["converged"]
        fd = (outputs[0]-8*outputs[1]+8*outputs[2]-outputs[3])/(12*h)
        assert abs(fd) > 1e-7
        assert abs(analytical-fd) < 2e-7 + 2e-4*abs(fd), (kind, frames, analytical, fd)
