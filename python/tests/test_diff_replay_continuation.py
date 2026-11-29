"""Reverse traversal preserves rigid/soft state and subsequent native steps."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from uipc import Engine, Scene, World, builtin, view
from uipc.constitution import AffineBodyConstitution, Particle
from uipc.core import AffineBodyStateAccessorFeature, FiniteElementStateAccessorFeature
from uipc.geometry import label_surface, label_triangle_orient, pointcloud, tetmesh
from uipc.torch import DiffSimModule, DiffSimParameter
from test_diff_contact_restore import assert_same_contacts, contact_snapshot
from test_diff_coordinate_constraints import configuration, index
from test_diff_joint_controls import control_world

pytestmark = pytest.mark.cuda


def physical_state(world):
    result = {}
    for kind, feature_type in (
        ("affine", AffineBodyStateAccessorFeature),
        ("fem", FiniteElementStateAccessorFeature),
    ):
        feature = world.features().find(feature_type)
        if feature is None:
            continue
        state = feature.create_geometry()
        attributes = state.instances() if kind == "affine" else state.vertices()
        position_name = builtin.transform if kind == "affine" else builtin.position
        zero = np.zeros((4, 4)) if kind == "affine" else np.zeros(3)
        position = attributes.create(position_name, zero)
        velocity = attributes.create(builtin.velocity, zero)
        feature.copy_to(state)
        result[kind, "position"] = np.asarray(view(position)).copy()
        result[kind, "velocity"] = np.asarray(view(velocity)).copy()
    return result


def assert_same_state(actual, expected, exact=False):
    assert actual.keys() == expected.keys()
    for key in actual:
        if exact:
            np.testing.assert_array_equal(actual[key], expected[key], err_msg=str(key))
        else:
            np.testing.assert_allclose(actual[key], expected[key], rtol=1e-7, atol=1e-10,
                                       err_msg=str(key))


@pytest.mark.parametrize("revolute", [False, True])
@pytest.mark.parametrize("target,passive", [(False, False), (True, False), (True, True)])
def test_scheduled_joint_controls_survive_backward_and_continuation(
    tmp_path, revolute, target, passive
):
    engine, world, parameter, module = control_world(
        tmp_path / "differentiated", revolute, target, 5, passive=passive, schedule=True,
    )
    output = module()
    state = physical_state(world)
    weights = torch.linspace(-0.4, 0.7, output.numel(), dtype=torch.float64)
    loss = (output * weights).sum()
    version = module._adjoint_method.trajectory_version()
    loss.backward(retain_graph=True)
    gradient = parameter.U().grad.detach().clone()
    assert torch.isfinite(gradient).all() and gradient.abs().max() > 1e-8
    assert_same_state(physical_state(world), state, exact=True)
    parameter.U().grad = None
    loss.backward()
    torch.testing.assert_close(parameter.U().grad, gradient, rtol=1e-7, atol=1e-10)
    assert module._adjoint_method.trajectory_version() == version
    assert_same_state(physical_state(world), state, exact=True)

    reference_engine, reference, _, reference_module = control_world(
        tmp_path / "reference", revolute, target, 5, passive=passive, schedule=True,
    )
    with torch.no_grad():
        reference_module()
    for frame in (6, 7, 8):
        world.advance()
        reference.advance()
        assert world.frame() == reference.frame() == frame
        assert engine.frame_stats()["converged"] and reference_engine.frame_stats()["converged"]
        assert_same_state(physical_state(world), physical_state(reference))


def mixed_world(workspace, graph_mode, coordinate_mask):
    config = configuration()
    config["gravity"] = [[0.0], [0.0], [0.0]]
    config["contact"]["enable"] = True
    config["contact"]["d_hat"] = 0.005
    config["contact"]["d_hat_relative"] = 0.0
    config["linear_system"]["use_cuda_graph"] = graph_mode
    config["diff_sim"]["linear_system"]["use_cuda_graph"] = graph_mode
    scene = Scene(config)
    scene.contact_tabular().default_model(0.2, 1e6)
    scene.contact_tabular().contact_models().create("diff/friction_rate", 0)
    parameter = DiffSimParameter(scene, 1)
    with torch.no_grad():
        parameter.U().fill_(0.2)
    parameter.sync()
    plate = tetmesh(
        np.array([[-1.0, 0.0, -1.0], [1.0, 0.0, -1.0], [0.0, 0.0, 1.0], [0.0, -0.1, 0.0]]),
        np.array([[0, 1, 2, 3]], dtype=np.int32),
    )
    label_surface(plate)
    label_triangle_orient(plate)
    AffineBodyConstitution().apply_to(plate, 1e6, 100.0)
    view(plate.instances().find(builtin.velocity))[0, 0, 3] = 0.1
    body, _ = scene.objects().create("moving plate").geometries().create(plate)
    mesh = pointcloud(np.array([[0.13, 0.0059, 0.07]]))
    Particle().apply_to(mesh, 1000.0, 0.001)
    label_surface(mesh)
    mesh.vertices().create("mass", 1.0)
    mesh.vertices().create(builtin.gravity, np.array([0.0, -9.8, 0.0]))
    view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[:] = [0.0, -0.1, 0.0]
    if coordinate_mask:
        mesh.vertices().create("fixed_dofs", np.array([1, 0, 1], dtype=np.int32))
    point, _ = scene.objects().create("point").geometries().create(mesh)
    engine = Engine("cuda", str(workspace))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    selected = torch.cat([
        torch.arange(index(body), index(body) + 12, dtype=torch.int32),
        torch.arange(index(point), index(point) + 3, dtype=torch.int32),
    ])
    module = DiffSimModule(world, 2, parameter, lambda _: selected)
    return engine, world, parameter, module


@pytest.mark.parametrize("graph_mode", [0, 1, 2])
@pytest.mark.parametrize("coordinate_mask", [False, True])
def test_mixed_contact_preserves_both_states_exports_and_continuation(
    tmp_path, graph_mode, coordinate_mask
):
    engine, world, parameter, module = mixed_world(
        tmp_path / "differentiated", graph_mode, coordinate_mask,
    )
    output = module()
    assert engine.frame_stats()["converged"]
    state = physical_state(world)
    contacts = contact_snapshot(world)
    assert contacts["PT+N", "energy"]["count"] > 0
    weights = torch.linspace(0.1, 0.8, output.numel(), dtype=torch.float64)
    loss = (output * weights).sum()
    loss.backward(retain_graph=True)
    gradient = parameter.U().grad.detach().clone()
    assert torch.isfinite(gradient).all() and gradient.abs().max() > 1e-8
    assert_same_state(physical_state(world), state, exact=True)
    assert_same_contacts(contact_snapshot(world), contacts)
    parameter.U().grad = None
    loss.backward()
    torch.testing.assert_close(parameter.U().grad, gradient, rtol=1e-7, atol=1e-10)
    assert_same_state(physical_state(world), state, exact=True)
    assert_same_contacts(contact_snapshot(world), contacts)

    reference_engine, reference, _, reference_module = mixed_world(
        tmp_path / "reference", graph_mode, coordinate_mask,
    )
    with torch.no_grad():
        reference_module()
    for frame in (3, 4, 5):
        world.advance()
        reference.advance()
        assert world.frame() == reference.frame() == frame
        assert engine.frame_stats()["converged"] and reference_engine.frame_stats()["converged"]
        assert_same_state(physical_state(world), physical_state(reference))
        assert_same_contacts(contact_snapshot(world), contact_snapshot(reference))
