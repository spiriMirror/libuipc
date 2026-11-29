"""A force on a later joint geometry must not act on an earlier joint."""
import numpy as np
import pytest

from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import (
    AffineBodyConstitution, AffineBodyPrismaticJoint, AffineBodyRevoluteJoint,
    AffineBodyPrismaticJointExternalForce, AffineBodyRevoluteJointExternalForce,
)
from uipc.geometry import tetmesh, label_surface, label_triangle_orient


@pytest.mark.cuda
@pytest.mark.parametrize("revolute", [False, True])
@pytest.mark.parametrize("scheduled", [False, True])
def test_external_effort_on_selected_joint_geometry(tmp_path, revolute, scheduled):
    cfg = Scene.default_config()
    cfg["diff_sim"]["enable"] = False
    cfg["gravity"] = [[0.0], [0.0], [0.0]]
    cfg["dt"] = 0.01
    cfg["contact"]["enable"] = False
    cfg["sanity_check"]["enable"] = False
    cfg["newton"]["semi_implicit"]["enable"] = 0
    cfg["newton"]["velocity_tol"] = 1e-9
    cfg["newton"]["velocity_tol_relative"] = 0.0
    cfg["linear_system"]["tol_rate"] = 1e-12
    scene = Scene(cfg)
    geometry_slots = []
    initial = []
    for group in range(2):
        points = 0.1 * np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
        points -= points.mean(axis=0)
        mesh = tetmesh(points, np.array([[0, 1, 2, 3]], dtype=np.int32))
        label_surface(mesh)
        label_triangle_orient(mesh)
        AffineBodyConstitution().apply_to(mesh, 1e6, 1000.0)
        mesh.instances().resize(2)
        transforms = np.repeat(np.eye(4)[None], 2, axis=0)
        transforms[:, 0, 3] = 3.0 * group
        view(mesh.transforms())[:] = transforms
        view(mesh.instances().find(builtin.is_fixed)).reshape(-1)[:] = [1, 0]
        slot, _ = scene.objects().create(f"body-{group}").geometries().create(mesh)
        geometry_slots.append(slot)
        initial.append(transforms[1].copy())
        joint = AffineBodyRevoluteJoint() if revolute else AffineBodyPrismaticJoint()
        joint_mesh = joint.create_geometry(
            np.array([[3.0 * group, 0., 0.]]), np.array([[3.0 * group, 0., 1.]]),
            [slot], np.array([0], dtype=np.int32), [slot], np.array([1], dtype=np.int32),
            np.array([100.0]),
        )
        if group == 1:
            effort = AffineBodyRevoluteJointExternalForce() if revolute else AffineBodyPrismaticJointExternalForce()
            value = 0.01 if revolute else 1.0
            effort.apply_to(joint_mesh, 0.0 if scheduled else value)
            if scheduled:
                name = "external_torque" if revolute else "external_force"
                joint_mesh.edges().create(name + "/frame/1", value)
            flag = "external_torque/is_constrained" if revolute else "external_force/is_constrained"
            view(joint_mesh.edges().find(flag))[:] = 1
        scene.objects().create(f"joint-{group}").geometries().create(joint_mesh)
    engine = Engine("cuda", str(tmp_path))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    world.advance()
    assert world.is_valid() and world.frame() == 1
    world.retrieve()
    movements = [np.linalg.norm(np.asarray(view(slot.geometry().transforms()))[1] - pose)
                 for slot, pose in zip(geometry_slots, initial)]
    assert movements[0] < 1e-10, movements
    assert movements[1] > 1e-7, movements
