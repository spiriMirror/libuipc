"""Real autograd tests with a pointer-reading feature double, not a physics test."""
import ctypes
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

try:
    import numpy as np
    import torch
except ImportError:
    np = torch = None


class BufferView:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class AdjointFeature:
    pass


class RecordFeature:
    pass


class UpdateFeature:
    pass


class RateFeature:
    pass


class NativeException(Exception):
    pass


def array(buffer, integer=False):
    assert buffer.backend_name == "none"
    if buffer.element_count == 0:
        return np.empty(0, dtype=np.int32 if integer else np.float64)
    element = ctypes.c_int32 if integer else ctypes.c_double
    assert buffer.element_size == ctypes.sizeof(element)
    return np.ctypeslib.as_array(
        (element * buffer.element_count).from_address(buffer.handle))


class Parameters:
    def __init__(self):
        self.values = np.empty(0)

    def size(self):
        return self.values.size

    def resize(self, count):
        self.values = np.zeros(count)


class Scene:
    def __init__(self):
        self.parms = Parameters()

    def diff_sim(self):
        return self

    def parameters(self):
        return self.parms


class World:
    def __init__(self, scene):
        self.scene = scene
        self.current_frame = 0
        self.version = 0
        self.recording = False
        self.recorded = []
        self.selected = []
        self.value = scene.parms.values.copy()
        self.lower = None
        self.queries = []
        self.fail_advance = False
        self.reject_negative = False
        self.invalid_candidate_exception = RuntimeError

    def frame(self):
        return self.current_frame

    def has_scene(self, scene):
        return self.scene is scene

    def features(self):
        return self

    def find(self, _kind):
        return self

    def dump(self):
        return True

    def recover(self, frame):
        self.current_frame = frame
        self.selected = []
        return True

    def is_valid(self):
        return not self.fail_advance

    def advance(self):
        if self.fail_advance:
            return
        self.current_frame += 1
        self.version += 1
        self.recorded.append(self.recording)

    def update(self, values):
        self.value = array(values).copy()
        self.version += 1

    def with_grad(self):
        self.recording = True

    def no_grad(self):
        self.recording = False

    def select_dofs(self, frame, values):
        self.selected.extend((frame, int(i)) for i in array(values, True))
        self.version += 1

    def receive_dofs(self, values):
        array(values)[:] = [frame * self.value[i] for frame, i in self.selected]

    def trajectory_version(self):
        return self.version

    def compute_dLdP(self, out_dLdP, in_dLdX):
        out = array(out_dLdP)
        out[:] = 0
        for (frame, index), seed in zip(self.selected, array(in_dLdX)):
            out[index] += frame * seed

    def learning_rate(self, candidate):
        values = array(candidate).copy()
        self.queries.append(values)
        self.version += 1
        if self.reject_negative and np.any(values <= 0):
            raise self.invalid_candidate_exception("Invalid candidate")
        if self.lower is None:
            return 1.0
        mask = values < self.lower
        if not np.any(mask):
            return 1.0
        return float(np.min((self.value[mask] - self.lower)
                            / (self.value[mask] - values[mask])))


@unittest.skipIf(torch is None, "PyTorch is optional for repository helper tests")
class AdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        fake = types.ModuleType("uipc")
        fake.view = lambda parms: parms.values
        fake.Exception = NativeException
        fake.backend = types.ModuleType("uipc.backend")
        fake.backend.BufferView = BufferView
        fake.builtin = types.ModuleType("uipc.builtin")
        fake.builtin.none = "none"
        diff = types.ModuleType("uipc.diff_sim")
        diff.AdjointMethodFeature = AdjointFeature
        diff.EnableGradFeature = RecordFeature
        diff.UpdateParameterFeature = UpdateFeature
        diff.LearningRateFeature = RateFeature
        path = Path(__file__).resolve().parents[2] / "python/src/uipc/torch/diff_sim_module.py"
        spec = importlib.util.spec_from_file_location("tested_diff_adapter", path)
        cls.adapter = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, {"uipc": fake, "uipc.backend": fake.backend,
                                    "uipc.builtin": fake.builtin, "uipc.diff_sim": diff}):
            spec.loader.exec_module(cls.adapter)

    def make(self, mapping=None, size=4, selector=None):
        scene = Scene()
        parameter = self.adapter.DiffSimParameter(scene, size, mapping)
        world = World(scene)
        if selector is None:
            selector = lambda _: torch.arange(scene.parms.size(), dtype=torch.int64)
        module = self.adapter.DiffSimModule(world, 2, parameter, selector)
        return scene, parameter, world, module

    def test_initial_mapping_is_stored_and_flattened(self):
        scene, parameter, _, module = self.make(lambda u: torch.exp(u.reshape(2, 2).T))
        np.testing.assert_equal(scene.parms.values, np.ones(4))
        module().sum().backward()
        torch.testing.assert_close(parameter.U().grad, torch.full((4,), 3.0, dtype=torch.float64))

    def test_noncontiguous_and_expanded_output_seeds(self):
        _, parameter, _, module = self.make()
        output = module()
        seed = torch.arange(16, dtype=torch.float64)[::2]
        self.assertFalse(seed.is_contiguous())
        output.backward(seed, retain_graph=True)
        torch.testing.assert_close(parameter.U().grad, seed[:4] + 2 * seed[4:])
        parameter.U().grad = None
        output.sum().backward()
        torch.testing.assert_close(parameter.U().grad, torch.full((4,), 3.0, dtype=torch.float64))

    def test_borrowed_buffer_rejects_temporary_copy(self):
        value = torch.zeros(8)[::2]
        with self.assertRaisesRegex(ValueError, "caller-owned"):
            self.adapter.BufferUtils.tensor2bufferview(value)

    def test_native_buffers_do_not_follow_the_default_device(self):
        _, parameter, _, module = self.make(
            size=1, selector=lambda info: None if info.frame() == 1
            else torch.tensor([0], dtype=torch.int32, device="cpu"))
        # A model on CPU still requires CPU staging when launched inside a
        # different default-device context (e.g. an outer CUDA application).
        with torch.device("meta"):
            output = module()
            output.backward(torch.ones(1, dtype=torch.float64, device="cpu"))
        self.assertEqual(output.device.type, "cpu")
        torch.testing.assert_close(parameter.U().grad, torch.tensor([2.], dtype=torch.float64))

    def test_module_hooks_and_parameter_registration(self):
        _, parameter, _, module = self.make()
        called = []
        module.register_forward_hook(lambda *_: called.append(True))
        module()
        self.assertEqual(called, [True])
        self.assertEqual(len(list(module.parameters())), 1)
        self.assertIs(module.U, parameter.U())

    def test_old_output_rejects_new_forward_and_external_tape_change(self):
        _, _, world, module = self.make()
        old = module()
        module()
        with self.assertRaisesRegex(RuntimeError, "replaced"):
            old.sum().backward()
        current = module()
        world.version += 1
        with self.assertRaisesRegex(RuntimeError, "replaced"):
            current.sum().backward()

    def test_failed_initial_dump_does_not_bind_the_parameter(self):
        scene = Scene()
        parameter = self.adapter.DiffSimParameter(scene, 1)
        world = World(scene)
        with patch.object(world, "dump", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "save.*checkpoint"):
                self.adapter.DiffSimModule(world, 1, parameter, lambda _: None)
        # Construction can be retried in a fresh workspace.
        replacement = World(scene)
        self.adapter.DiffSimModule(replacement, 1, parameter, lambda _: None)
        self.assertIs(parameter._world, replacement)

    def test_rejected_initial_sync_does_not_bind_the_parameter(self):
        scene = Scene()
        parameter = self.adapter.DiffSimParameter(scene, 1)
        world = World(scene)
        with patch.object(world, "update", side_effect=NativeException("initial update rejected")):
            with self.assertRaisesRegex(NativeException, "initial update rejected"):
                self.adapter.DiffSimModule(world, 1, parameter, lambda _: None)
        parameter.sync()
        replacement = World(scene)
        self.adapter.DiffSimModule(replacement, 1, parameter, lambda _: None)
        self.assertIs(parameter._world, replacement)

    def test_failed_frame_zero_restore_does_not_start_a_rollout(self):
        _, _, world, module = self.make(size=1)
        self.assertEqual(world.frame(), 0)
        with patch.object(world, "recover", return_value=False):
            with self.assertRaisesRegex(RuntimeError, "recover.*checkpoint"):
                module()
        self.assertFalse(world.recorded)
        self.assertEqual(world.frame(), 0)

    def test_scheduler_restores_design_on_checkpoint_or_setup_failure(self):
        for cause in ("checkpoint", "baseline update"):
            with self.subTest(cause=cause):
                _, parameter, world, module = self.make(size=1)
                optimizer = torch.optim.SGD(module.parameters(), lr=1)
                scheduler = self.adapter.DiffSimLR(module, optimizer)
                parameter.U().grad = torch.tensor([1.0], dtype=torch.float64)
                failure = (patch.object(world, "recover", return_value=False)
                           if cause == "checkpoint" else
                           patch.object(world, "update", side_effect=NativeException("setup failed")))
                with failure, self.assertRaises((RuntimeError, NativeException)):
                    optimizer.step()
                self.assertEqual(parameter.U().item(), 0)
                self.assertEqual(world.value.item(), 0)
                self.assertFalse(world.queries)
                optimizer.step()
                self.assertEqual(parameter.U().item(), -1)
                self.assertEqual(world.value.item(), -1)
                scheduler.close()

    def test_lbfgs_trials_keep_the_prestep_design_for_feasibility(self):
        _, parameter, world, module = self.make(size=1)
        optimizer = torch.optim.LBFGS(
            module.parameters(), lr=1., max_iter=2, line_search_fn="strong_wolfe")
        scheduler = self.adapter.DiffSimLR(module, optimizer)
        with torch.no_grad():
            module.U.fill_(.5)
            module()
        trials, starts = [], []

        def closure():
            optimizer.zero_grad()
            x = module()[0]
            trials.append(x.item())
            loss = .5 * (x + .5).square()
            loss.backward()
            return loss

        def feasibility(candidate):
            starts.append(world.value.item())
            return .4 if array(candidate).item() < 0 else 1.

        with patch.object(world, "learning_rate", side_effect=feasibility):
            optimizer.step(closure)
        self.assertEqual(trials, [.5, -.5])
        self.assertEqual(starts, [.5, .5])
        self.assertAlmostEqual(parameter.U().item(), .14)
        self.assertEqual(world.value.item(), parameter.U().item())
        scheduler.close()

    def test_no_grad_and_failed_forward_close_recording(self):
        _, _, world, module = self.make()
        with torch.no_grad():
            self.assertFalse(module().requires_grad)
        self.assertFalse(any(world.recorded))
        world.fail_advance = True
        with self.assertRaisesRegex(RuntimeError, "frame 1"):
            module()
        self.assertFalse(world.recording)

    def test_invalid_indices_are_not_silently_truncated(self):
        for indices in (torch.tensor([0.1]), torch.tensor([2**33]), torch.tensor([-1])):
            _, _, world, module = self.make(selector=lambda _: indices)
            with self.assertRaises(ValueError):
                module()
            self.assertFalse(world.recording)

    def test_nonlinear_step_checks_actual_mapped_candidate(self):
        _, parameter, world, module = self.make(lambda u: u.square(), size=1)
        with torch.no_grad():
            parameter.U().fill_(2)
        module()
        optimizer = torch.optim.SGD(module.parameters(), lr=1)
        scheduler = self.adapter.DiffSimLR(module, optimizer)
        world.lower = 1.0
        parameter.U().grad = torch.tensor([2.0], dtype=torch.float64)
        optimizer.step()
        self.assertGreater(len(world.queries), 1)
        self.assertGreaterEqual(world.value[0], 1.0)
        self.assertLess(world.value[0], 4.0)
        np.testing.assert_allclose(world.value, parameter.physical_values().detach().numpy())
        self.assertNotEqual(scheduler._old_U.data_ptr(), parameter.U().data_ptr())

    def test_invalid_design_step_is_backtracked(self):
        _, parameter, world, module = self.make(size=1)
        with torch.no_grad():
            parameter.U().fill_(2)
        module()
        optimizer = torch.optim.SGD(module.parameters(), lr=1)
        self.adapter.DiffSimLR(module, optimizer)
        world.reject_negative = True
        parameter.U().grad = torch.tensor([4.0], dtype=torch.float64)
        optimizer.step()
        self.assertEqual(world.value[0], 1.0)
        self.assertEqual(parameter.U().item(), 1.0)

    def test_native_invalid_design_step_is_backtracked(self):
        _, parameter, world, module = self.make(size=1)
        with torch.no_grad():
            parameter.U().fill_(2)
        module()
        optimizer = torch.optim.SGD(module.parameters(), lr=1)
        self.adapter.DiffSimLR(module, optimizer)
        world.reject_negative = True
        world.invalid_candidate_exception = NativeException
        parameter.U().grad = torch.tensor([4.0], dtype=torch.float64)
        optimizer.step()
        self.assertEqual(world.value[0], 1.0)
        self.assertEqual(parameter.U().item(), 1.0)

    @unittest.skipUnless(torch is not None and torch.cuda.is_available(), "CUDA PyTorch is unavailable")
    def test_cuda_parameter_and_seed_are_staged_to_host(self):
        _, parameter, _, module = self.make(lambda u: u.exp())
        module.to("cuda")
        output = module()
        self.assertEqual(output.device.type, "cuda")
        output.sum().backward()
        torch.testing.assert_close(parameter.U().grad, torch.full_like(parameter.U(), 3))


if __name__ == "__main__":
    unittest.main()
