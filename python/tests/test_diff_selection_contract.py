"""Frame-ordered native selections, buffer layout, and failed-call ownership."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from uipc import Exception as UIPCException, builtin, view
from uipc.backend import BufferView
from uipc.core import AffineBodyStateAccessorFeature, FiniteElementStateAccessorFeature
from uipc.diff_sim import (
    AdjointMethodFeature, EnableGradFeature, LearningRateFeature, UpdateParameterFeature,
)
from test_diff_joint_controls import control_world
from test_diff_recovery import recovery_world

pytestmark = pytest.mark.cuda


def host(values, *, count=None, stride=1):
    return BufferView(values.ctypes.data, 0, values.size if count is None else count,
                      values.itemsize, stride * values.itemsize, builtin.none)


def test_strided_input_output_and_repeated_indices(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    adjoint = world.features().find(AdjointMethodFeature)
    # A logical element is two storage entries apart. Nested offsets count
    # logical elements, with the same units as direct construction.
    physical = np.array([0.1, 0.2, 0.3, 0.4, 0.7])
    source = host(physical, count=3, stride=2).subview(1, 2).subview(1, 1)
    assert source.offset() == 2
    world.features().find(UpdateParameterFeature).update(source)
    world.features().find(EnableGradFeature).with_grad()
    world.advance()
    assert engine.frame_stats()["converged"]

    indices = np.array([0, 0, 1, 0, 1], dtype=np.int32)
    adjoint.select_dofs(1, host(indices, count=3, stride=2).subview(1, 2))
    out = np.full(7, -3.0)
    adjoint.receive_dofs(host(out, count=4, stride=2).subview(1, 2))
    np.testing.assert_allclose(out, [-3, -3, 0.014, -3, 0.014, -3, -3], atol=1e-11)
    seeds = np.array([11.0, 0.0, 2.0, 0.0, 3.0])
    grad = np.full(3, -9.0)
    adjoint.compute_dLdP(host(grad).subview(1, 1),
                         host(seeds, count=3, stride=2).subview(1, 2))
    np.testing.assert_allclose(grad, [-9, 0.1, -9], atol=1e-11)


@pytest.mark.skipif(torch.cuda.device_count() < 2, reason="Requires two CUDA devices")
def test_features_use_the_engine_device_after_external_switches(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path / "fem")
    adjoint = world.features().find(AdjointMethodFeature)

    def switched(call, *args):
        # The engine owns device zero. A different CUDA client can change
        # the calling thread's active device between any two feature calls.
        with torch.cuda.device(1):
            result = call(*args)
            assert torch.cuda.current_device() == 0
            return result

    accessor = world.features().find(FiniteElementStateAccessorFeature)
    state = accessor.create_geometry()
    state.vertices().create(builtin.velocity, np.zeros(3))
    switched(accessor.copy_to, state)
    switched(accessor.copy_from, state)
    physical = np.array([.7])
    switched(world.features().find(UpdateParameterFeature).update, host(physical))
    assert switched(world.features().find(LearningRateFeature).learning_rate, host(physical)) == 1.
    world.features().find(EnableGradFeature).with_grad()
    world.advance()
    assert world.is_valid() and engine.frame_stats()["converged"]
    indices = np.array([1], dtype=np.int32)
    out, gradient, seed = np.empty(1), np.empty(1), np.ones(1)
    switched(adjoint.select_dofs, 1, host(indices))
    switched(adjoint.receive_dofs, host(out))
    switched(adjoint.compute_dLdP, host(gradient), host(seed))
    np.testing.assert_allclose(out, [.014], atol=1e-11)
    np.testing.assert_allclose(gradient, [.02], atol=1e-11)

    _, affine, _, _ = control_world(tmp_path / "abd", revolute=True, target=True, frames=1)
    accessor = affine.features().find(AffineBodyStateAccessorFeature)
    state = accessor.create_geometry()
    state.instances().create(builtin.transform, np.eye(4))
    switched(accessor.copy_to, state)
    switched(accessor.copy_from, state)
    transforms = np.empty((accessor.body_count(), 4, 4))
    size = 16 * transforms.itemsize
    switched(accessor.copy_transform_to, BufferView(
        transforms.ctypes.data, 0, len(transforms), size, size, builtin.none))
    np.testing.assert_allclose(transforms.swapaxes(-1, -2),
                               state.instances().find(builtin.transform).view(), atol=1e-11)


def test_rejected_calls_preserve_selections_and_output_buffers(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    feature = world.features().find(AdjointMethodFeature)
    world.features().find(EnableGradFeature).with_grad()
    indices = np.array([1], dtype=np.int32)
    world.advance()
    feature.select_dofs(1, host(indices))
    version = feature.trajectory_version()
    with pytest.raises(UIPCException, match="once per frame"):
        feature.select_dofs(1, host(indices))
    with pytest.raises(UIPCException, match="current frame"):
        feature.select_dofs(2, host(indices))
    assert feature.trajectory_version() == version

    world.advance()
    version = feature.trajectory_version()
    invalid = np.array([3], dtype=np.int32)  # this scene has precisely three DoFs
    with pytest.raises(UIPCException, match="Selected DoF"):
        feature.select_dofs(2, host(invalid))
    assert feature.trajectory_version() == version
    feature.select_dofs(2, host(indices))
    wrong_size = np.array([12.0])
    with pytest.raises(UIPCException):
        feature.receive_dofs(host(wrong_size))
    np.testing.assert_array_equal(wrong_size, [12.0])
    gradient = np.full(1, 29.0)
    with pytest.raises(UIPCException, match="Output-gradient buffer"):
        feature.compute_dLdP(host(gradient), host(wrong_size))
    np.testing.assert_array_equal(gradient, [29.0])
    out = np.zeros(2)
    feature.receive_dofs(host(out))
    np.testing.assert_allclose(out, [0.008, 0.016], atol=1e-11)
    seeds = np.array([1.0, 1.0])
    feature.compute_dLdP(host(gradient), host(seeds))
    np.testing.assert_allclose(gradient, [0.06], atol=1e-11)


def test_nonzero_recovery_starts_an_empty_forward_selection_suffix(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    feature = world.features().find(AdjointMethodFeature)
    indices = np.array([1], dtype=np.int32)
    for frame in range(1, 4):
        world.advance()
        feature.select_dofs(frame, host(indices))
        if frame == 1:
            assert world.dump()
    assert world.recover(1)
    world.advance()
    feature.select_dofs(2, host(indices))
    out = np.zeros(1)
    feature.receive_dofs(host(out))
    np.testing.assert_allclose(out, [0.016], atol=1e-11)


@pytest.mark.skipif(not torch.cuda.is_available(), reason="CUDA PyTorch is unavailable")
def test_device_strided_selection_validates_and_keeps_output_padding(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path)
    feature = world.features().find(AdjointMethodFeature)
    world.advance()

    def device_view(tensor):
        return BufferView(tensor.data_ptr(), 0, 3, tensor.element_size(),
                          2 * tensor.element_size(), builtin.cuda).subview(1, 2)

    indices = torch.tensor([0, 0, 1, 0, 3], dtype=torch.int32, device="cuda")
    torch.cuda.synchronize()
    with pytest.raises(UIPCException, match="Selected DoF"):
        feature.select_dofs(1, device_view(indices))
    indices[4] = 0
    torch.cuda.synchronize()
    feature.select_dofs(1, device_view(indices))
    out = torch.full((5,), -1.0, dtype=torch.float64, device="cuda")
    torch.cuda.synchronize()
    feature.receive_dofs(device_view(out))
    torch.cuda.synchronize()
    np.testing.assert_allclose(out.cpu().numpy(), [-1, -1, 0.008, -1, 0.0], atol=1e-11)


def test_bdf2_remains_available_for_forward_but_rejects_unsupported_backward(tmp_path):
    engine, world, parameter, module = recovery_world(tmp_path, integrator="bdf2")
    recorded = module()
    assert world.is_valid() and engine.frame_stats()["converged"]
    assert torch.isfinite(recorded).all() and recorded[-1] > recorded[0]
    with pytest.raises(UIPCException, match="BDF2 adjoint history is unsupported"):
        recorded.sum().backward()
    with torch.no_grad():
        torch.testing.assert_close(module(), recorded)


@pytest.mark.parametrize("affine", [False, True])
def test_state_accessor_external_buffer_uses_element_offset_and_stride(tmp_path, affine):
    if affine:
        engine, world, parameter, module = control_world(tmp_path, revolute=True, target=True, frames=3)
        feature = world.features().find(AffineBodyStateAccessorFeature)
        count = feature.body_count()
        components = 16
        fields = [(builtin.transform, feature.copy_transform_to),
                  (builtin.velocity, feature.copy_velocity_to)]
    else:
        engine, world, parameter, module = recovery_world(tmp_path)
        feature = world.features().find(FiniteElementStateAccessorFeature)
        count = feature.vertex_count()
        components = 3
        fields = [(builtin.position, feature.copy_position_to),
                  (builtin.velocity, feature.copy_velocity_to)]
    world.advance()
    assert world.is_valid()
    for name, export in fields:
        state = feature.create_geometry()
        attrs = state.instances() if affine else state.vertices()
        reference = attrs.create(name, np.zeros((4, 4)) if affine else np.zeros(3))
        feature.copy_to(state)
        # Native Eigen matrices store each exported matrix in column-major order.
        flat = np.asarray(view(reference))
        expected = flat.swapaxes(-1, -2).reshape(count, components) if affine else flat.reshape(count, components)
        storage = np.full((2 * count + 3, components), -39.0)
        itemsize = components * storage.itemsize
        external = BufferView(storage.ctypes.data, 1, count, itemsize, 2 * itemsize, builtin.none)
        export(external)
        np.testing.assert_allclose(storage[2:2 + 2 * count:2], expected, atol=1e-10)
        untouched = np.ones(len(storage), dtype=bool)
        untouched[2:2 + 2 * count:2] = False
        assert (storage[untouched] == -39.0).all()
        with pytest.raises(UIPCException):
            export(external.subview(0, count - 1))
    with pytest.raises(UIPCException, match="range exceeds"):
        feature.create_geometry(0, count + 1)
