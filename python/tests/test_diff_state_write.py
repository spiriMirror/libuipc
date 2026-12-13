"""Public state writes must not silently differentiate across an untracked jump."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from uipc import Exception as UIPCException, builtin, view
from uipc.core import AffineBodyStateAccessorFeature, FiniteElementStateAccessorFeature
from uipc.diff_sim import EnableGradFeature
from uipc.torch.diff_sim_module import BufferUtils
from test_diff_joint_controls import control_world
from test_diff_recovery import recovery_world, selected_gradient

pytestmark = pytest.mark.cuda


@pytest.mark.parametrize("body", ["fem", "affine"])
@pytest.mark.parametrize("field", ["position", "velocity"])
def test_state_writes_invalidate_old_outputs_but_reads_do_not(tmp_path, body, field):
    if body == "fem":
        engine, world, parameter, module = recovery_world(tmp_path)
        feature_type = FiniteElementStateAccessorFeature
    else:
        engine, world, parameter, module = control_world(
            tmp_path, revolute=True, target=True, frames=3,
        )
        feature_type = AffineBodyStateAccessorFeature
    output = module()
    output.sum().backward(retain_graph=True)
    gradient = parameter.U().grad.detach().clone()
    version = module._adjoint_method.trajectory_version()
    feature = world.features().find(feature_type)
    # A state geometry without position/velocity attributes does not write state.
    feature.copy_from(feature.create_geometry())
    assert module._adjoint_method.trajectory_version() == version
    state = feature.create_geometry()
    if body == "fem":
        attributes = state.vertices()
        name = builtin.position if field == "position" else builtin.velocity
        value = np.zeros(3)
    else:
        attributes = state.instances()
        name = builtin.transform if field == "position" else builtin.velocity
        value = np.eye(4) if field == "position" else np.zeros((4, 4))
    slot = attributes.create(name, value)
    feature.copy_to(state)
    assert module._adjoint_method.trajectory_version() == version
    values = view(slot)
    if body == "fem":
        values.reshape(-1, 3)[0, 1] += 0.001 if field == "position" else 0.2
    else:
        values.reshape(-1, 4, 4)[1, 2, 3] += 0.001 if field == "position" else 0.2
    feature.copy_from(state)
    assert module._adjoint_method.trajectory_version() != version
    with pytest.raises(RuntimeError, match="trajectory has been replaced"):
        output.sum().backward()
    world.advance()
    assert world.is_valid() and world.frame() == 4 and engine.frame_stats()["converged"]
    # The module restores frame zero and can record/differentiate again.
    parameter.U().grad = None
    current = module()
    torch.testing.assert_close(current, output, rtol=1e-8, atol=1e-10)
    current.sum().backward()
    torch.testing.assert_close(parameter.U().grad, gradient, rtol=1e-7, atol=1e-10)


@pytest.mark.parametrize("graph_mode", [0, 1, 2])
@pytest.mark.parametrize("write_frame", [0, 1])
def test_velocity_jump_rejects_an_incorrect_adjoint(tmp_path, graph_mode, write_frame):
    engine, world, parameter, module = recovery_world(tmp_path, graph_mode)
    world.features().find(EnableGradFeature).with_grad()
    feature = world.features().find(FiniteElementStateAccessorFeature)
    for frame in (1, 2, 3):
        if world.frame() == write_frame:
            state = feature.create_geometry()
            state.vertices().create(builtin.velocity, np.array([0.0, 2.0, 0.0]))
            feature.copy_from(state)
        world.advance()
        assert world.is_valid() and engine.frame_stats()["converged"]
        selected = torch.tensor([1] if frame == 3 else [], dtype=torch.int32)
        module._adjoint_method.select_dofs(frame, BufferUtils.tensor2bufferview(selected))
    output = torch.empty(1, dtype=torch.float64)
    module._adjoint_method.receive_dofs(BufferUtils.tensor2bufferview(output))
    expected = 0.02 * (write_frame * 0.4 + (3 - write_frame) * 2.0)
    assert output.item() == pytest.approx(expected, abs=1e-11)
    # Only the time before the overwrite depends on the initial velocity.
    with pytest.raises(UIPCException, match="external state write"):
        selected_gradient(module)
    module().sum().backward()
    torch.testing.assert_close(parameter.U().grad, torch.tensor([0.12], dtype=torch.float64))
