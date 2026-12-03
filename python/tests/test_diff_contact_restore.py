"""Reverse replay preserves the completed frame's public contact diagnostics."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from uipc import Engine, Exception as UIPCException, Logger, Scene, World, builtin, view
from uipc.constitution import HookeanSpring, Particle
from uipc.core import ContactSystemFeature
from uipc.geometry import Geometry, ground, label_surface, linemesh, pointcloud
from uipc.torch import DiffSimModule, DiffSimParameter

pytestmark = pytest.mark.cuda


def make_contact_world(
    workspace, graph_mode, leave_contact, backward_max_iter=30000, coupled=False
):
    config = Scene.default_config()
    config["dt"] = 0.02
    config["gravity"] = [[0.0], [100.0 if leave_contact else -9.8], [0.0]]
    config["contact"]["d_hat"] = 0.01
    config["contact"]["d_hat_relative"] = 0.0
    config["sanity_check"]["enable"] = False
    config["newton"]["semi_implicit"]["enable"] = 0
    config["newton"]["velocity_tol"] = 1e-9
    config["newton"]["velocity_tol_relative"] = 0.0
    config["linear_system"]["tol_rate"] = 1e-12
    config["linear_system"]["use_cuda_graph"] = graph_mode
    config["diff_sim"]["linear_system"]["use_cuda_graph"] = graph_mode
    config["diff_sim"]["linear_system"]["max_iter"] = backward_max_iter
    scene = Scene(config)
    scene.contact_tabular().default_model(0.2, 1e5)
    parameter = DiffSimParameter(scene, 1)
    initial_velocity = 0.0 if leave_contact else -0.1
    with torch.no_grad():
        parameter.U().fill_(initial_velocity)
    parameter.sync()

    height = 0.005 if leave_contact else 0.009
    if coupled:
        points = np.array(
            [[0.0, height, 0.0], [0.1, height, 0.0], [0.22, height, 0.0]]
        )
        edges = np.array([[0, 1], [1, 2]], dtype=np.int32)
        mesh = linemesh(points, edges)
        label_surface(mesh)
        HookeanSpring().apply_to(mesh, 1e5, 1000.0, 0.001)
        view(mesh.vertices().create("mass", 1.0)).reshape(-1)[:] = [1.0, 0.5, 1.5]
        dv = mesh.vertices().create("diff/velocity", np.array([-1, -1, -1], dtype=np.int32))
        view(dv).reshape(-1, 3)[0] = [-1, 0, -1]
        view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[:] = [
            0.5,
            initial_velocity,
            0.0,
        ]
    else:
        mesh = pointcloud(np.array([[0.0, height, 0.0]]))
        label_surface(mesh)
        Particle().apply_to(mesh, 1000.0, 0.001)
        mesh.vertices().create("mass", 1.0)
        mesh.vertices().create("diff/velocity", np.array([-1, 0, -1], dtype=np.int32))
        view(mesh.vertices().find(builtin.velocity)).reshape(-1, 3)[:] = [
            0.5,
            initial_velocity,
            0.0,
        ]
    obj = scene.objects().create("particle and plane")
    slot, _ = obj.geometries().create(mesh)
    obj.geometries().create(ground(0.0))

    engine = Engine("cuda", str(workspace))
    world = World(engine)
    world.init(scene)
    assert world.is_valid()
    offset = int(np.asarray(view(slot.geometry().meta().find(builtin.dof_offset))).reshape(-1)[0])

    def select(_):
        assert engine.frame_stats()["converged"]
        return torch.arange(offset, offset + 3, dtype=torch.int32)

    module = DiffSimModule(world, 2, parameter, select)
    return engine, world, parameter, module, slot


def contact_snapshot(world):
    feature = world.features().find(ContactSystemFeature)
    result = {}
    for primitive in feature.contact_primitive_types():
        for kind, export, fields in (
            ("energy", feature.contact_energy, ("topo", "energy")),
            ("gradient", feature.contact_gradient, ("i", "grad")),
            ("hessian", feature.contact_hessian, ("i", "j", "hess")),
        ):
            geometry = Geometry()
            export(primitive, geometry)
            values = {"count": geometry.instances().size()}
            for name in fields:
                attribute = geometry.instances().find(name)
                if attribute is not None:
                    values[name] = np.asarray(view(attribute)).copy()
            result[primitive, kind] = values
    return result


def assert_same_contacts(actual, expected):
    assert actual.keys() == expected.keys()
    for key, values in expected.items():
        assert actual[key].keys() == values.keys(), key
        for name, expected_value in values.items():
            if name in ("energy", "grad", "hess"):
                np.testing.assert_allclose(actual[key][name], expected_value,
                                           rtol=2e-6, atol=2e-10, err_msg=str((key, name)))
            else:
                np.testing.assert_array_equal(actual[key][name], expected_value,
                                              err_msg=str((key, name)))


@pytest.mark.parametrize("graph_mode", [0, 1, 2])
@pytest.mark.parametrize("leave_contact", [False, True])
@pytest.mark.parametrize("query_after_backward", [False, True])
def test_backward_preserves_contact_exports_and_forward_continuation(
    tmp_path, graph_mode, leave_contact, query_after_backward
):
    Logger.set_level(Logger.Level.Warn)
    engine, world, parameter, module, slot = make_contact_world(
        tmp_path / "differentiated", graph_mode, leave_contact
    )
    output = module()
    world.retrieve()
    before_position = np.asarray(view(slot.geometry().positions())).copy()
    before = contact_snapshot(world)
    if leave_contact:
        assert before["PH+N", "energy"]["count"] == 0
        assert before["PH+F", "energy"]["count"] == 0
    else:
        assert before["PH+N", "energy"]["count"] == 1
    weights = torch.linspace(0.2, 0.8, output.numel(), dtype=torch.float64)
    loss = (output * weights).sum()
    version = module._adjoint_method.trajectory_version()
    loss.backward(retain_graph=True)
    gradient = parameter.U().grad.detach().clone()
    assert torch.isfinite(gradient).all() and gradient.abs().max() > 1e-9
    world.retrieve()
    np.testing.assert_array_equal(view(slot.geometry().positions()), before_position)
    if query_after_backward:
        assert_same_contacts(contact_snapshot(world), before)
    assert world.frame() == 2 and engine.frame_stats()["completed"]
    assert module._adjoint_method.trajectory_version() == version

    parameter.U().grad = None
    loss.backward()
    torch.testing.assert_close(parameter.U().grad, gradient, rtol=1e-8, atol=1e-10)
    if query_after_backward:
        assert_same_contacts(contact_snapshot(world), before)
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]
    world.retrieve()
    continued = np.asarray(view(slot.geometry().positions())).copy()

    reference_engine, reference, _, reference_module, reference_slot = make_contact_world(
        tmp_path / "reference", graph_mode, leave_contact
    )
    with torch.no_grad():
        reference_module()
    reference.advance()
    assert reference.is_valid() and reference_engine.frame_stats()["converged"]
    reference.retrieve()
    np.testing.assert_allclose(continued, view(reference_slot.geometry().positions()),
                               rtol=1e-9, atol=1e-10)
    assert_same_contacts(contact_snapshot(world), contact_snapshot(reference))

    assert world.recover(0)
    assert all(values["count"] == 0 for values in contact_snapshot(world).values())


@pytest.mark.parametrize("graph_mode", [0, 1, 2])
def test_failed_adjoint_restores_live_contact_diagnostics(tmp_path, graph_mode):
    Logger.set_level(Logger.Level.Warn)
    engine, world, _, module, slot = make_contact_world(
        tmp_path, graph_mode, False, backward_max_iter=1, coupled=True
    )
    output = module()
    world.retrieve()
    position = np.asarray(view(slot.geometry().positions())).copy()
    before = contact_snapshot(world)
    assert before["PH+N", "energy"]["count"] >= 1
    version = module._adjoint_method.trajectory_version()
    with pytest.raises(UIPCException, match="adjoint did not reach its residual target"):
        output.sum().backward()
    world.retrieve()
    np.testing.assert_array_equal(view(slot.geometry().positions()), position)
    assert_same_contacts(contact_snapshot(world), before)
    assert world.frame() == 2 and engine.frame_stats()["completed"]
    assert module._adjoint_method.trajectory_version() == version
