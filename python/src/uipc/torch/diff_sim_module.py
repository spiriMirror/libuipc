from __future__ import annotations

import math
from typing import Callable

import torch
from torch.autograd.function import once_differentiable
from torch.optim import Optimizer
from torch.optim.lr_scheduler import LRScheduler

import uipc
import uipc.backend as backend
import uipc.builtin as builtin
from uipc.diff_sim import (
    AdjointMethodFeature,
    EnableGradFeature,
    LearningRateFeature,
    UpdateParameterFeature,
)


class BufferUtils:
    @staticmethod
    def tensor2bufferview(tensor: torch.Tensor) -> backend.BufferView:
        """Borrow a CPU tensor. The caller retains it through the native call."""
        if tensor.device.type != "cpu" or not tensor.is_contiguous():
            raise ValueError("BufferView requires a caller-owned contiguous CPU tensor")
        return backend.BufferView(
            handle=tensor.data_ptr(),
            element_offset=0,
            element_count=tensor.numel(),
            element_size=tensor.element_size(),
            element_stride=tensor.element_size(),
            backend_name=builtin.none,
        )


def _native_values(tensor: torch.Tensor) -> torch.Tensor:
    # Retain this named tensor throughout the native call. CUDA addresses must
    # never be tagged as host pointers.
    values = tensor.detach().to(device="cpu", dtype=torch.float64).contiguous()
    if not bool(torch.isfinite(values).all()):
        raise ValueError("Physical parameters and output seeds must be finite")
    return values


class DiffSimParameter(torch.nn.Module):
    def __init__(self, scene: uipc.Scene, size: int,
                 u2p: Callable[[torch.Tensor], torch.Tensor] | None = None):
        super().__init__()
        self._scene = scene
        self._U = torch.nn.Parameter(torch.zeros(size, dtype=torch.float64))
        self._u2p = u2p
        self._world = None
        self._update_parm_feature = None
        self._generation = 0
        parms = scene.diff_sim().parameters()
        if parms.size() != 0:
            raise ValueError("DiffSimParameter requires an empty parameter collection")
        physical = self.physical_values()
        parms.resize(physical.numel())
        uipc.view(parms)[:] = _native_values(physical).numpy()
        self._record_synced(self._U, physical)

    def U(self) -> torch.Tensor:
        return self._U

    def forward(self) -> torch.Tensor:
        return self._u2p(self._U) if self._u2p is not None else self._U

    def physical_values(self) -> torch.Tensor:
        values = self()
        if not isinstance(values, torch.Tensor) or not values.is_floating_point():
            raise TypeError("The physical parameter map must return a floating-point tensor")
        return values.to(dtype=torch.float64).reshape(-1).contiguous()

    def _record_synced(self, U: torch.Tensor, physical: torch.Tensor) -> None:
        self._synced_U = U.detach().clone()
        self._synced_P = physical.detach().clone()

    def sync(self) -> torch.Tensor:
        physical = self.physical_values()
        self._apply_physical(physical, self._update_parm_feature)
        self._record_synced(self._U, physical)
        return physical

    def _apply_physical(self, physical: torch.Tensor, update) -> None:
        parms = self._scene.diff_sim().parameters()
        if parms.size() != physical.numel():
            raise ValueError("The physical parameter count cannot change after construction")
        native = _native_values(physical)
        if update is None:
            # World initialization broadcasts these values into the attributes.
            uipc.view(parms)[:] = native.numpy()
        else:
            update.update(BufferUtils.tensor2bufferview(native))
        self._generation += 1


class DiffSimModule(torch.nn.Module):
    """One live native trajectory per module/world, with first-order adjoints.

    Backpropagate an output before starting another forward simulation in the
    same world. Loss and parameter-map differentiation remain ordinary PyTorch
    operations and can use either CPU or CUDA tensors.
    """

    class F(torch.autograd.Function):
        @staticmethod
        def forward(ctx, module, physical, output):
            ctx.module = module
            ctx.generation = module._parm._generation
            ctx.trajectory = module._adjoint_method.trajectory_version()
            ctx.save_for_backward(physical)
            return output

        @staticmethod
        @once_differentiable
        def backward(ctx, seed):
            module = ctx.module
            if (ctx.generation != module._parm._generation
                    or ctx.trajectory != module._adjoint_method.trajectory_version()):
                raise RuntimeError(
                    "This output's native trajectory has been replaced. "
                    "Call backward before another forward or parameter update."
                )
            (physical,) = ctx.saved_tensors
            native_seed = _native_values(seed.reshape(-1))
            gradient = torch.empty(physical.numel(), dtype=torch.float64, device="cpu")
            module._adjoint_method.compute_dLdP(
                out_dLdP=BufferUtils.tensor2bufferview(gradient),
                in_dLdX=BufferUtils.tensor2bufferview(native_seed),
            )
            return None, gradient.to(physical.device).reshape(physical.shape), None

    class DofSelectInfo:
        def __init__(self, frame: int):
            self._frame = frame

        def frame(self) -> int:
            return self._frame

    def __init__(self, world: uipc.World, end_frame: int,
                 parm: DiffSimParameter,
                 dof_select: Callable[[DofSelectInfo], torch.Tensor | None]):
        super().__init__()
        if end_frame < 1 or dof_select is None or world.frame() != 0:
            raise ValueError("A new module needs frame 0, end_frame >= 1 and a DoF selector")
        if parm._world is not None and parm._world is not world:
            raise ValueError("A DiffSimParameter cannot be shared between different worlds")
        if not world.has_scene(parm._scene):
            raise ValueError("The parameter's scene must be the scene used to initialize the world")
        self._parm = parm
        self._world = world
        self._scene = parm._scene
        self._end_frame = end_frame
        self._dof_select = dof_select
        features = world.features()
        self._adjoint_method = features.find(AdjointMethodFeature)
        self._enable_grad_feature = features.find(EnableGradFeature)
        update = features.find(UpdateParameterFeature)
        if any(feature is None for feature in (self._adjoint_method, self._enable_grad_feature, update)):
            raise ValueError("The world is missing differentiable simulation features")
        if not world.dump():
            raise RuntimeError("Could not save the initial simulation checkpoint")
        physical = parm.physical_values()
        parm._apply_physical(physical, update)
        parm._record_synced(parm.U(), physical)
        parm._world = world
        parm._update_parm_feature = update

    @property
    def U(self) -> torch.Tensor:
        return self._parm.U()

    def _recover_initial(self) -> None:
        if not self._world.recover(0) or self._world.frame() != 0:
            raise RuntimeError("Could not recover the initial simulation checkpoint")

    def forward(self) -> torch.Tensor:
        self._recover_initial()
        physical = self._parm.sync()
        if torch.is_grad_enabled() and physical.requires_grad:
            self._enable_grad_feature.with_grad()
        else:
            self._enable_grad_feature.no_grad()
        total = 0
        try:
            for frame in range(1, self._end_frame + 1):
                self._world.advance()
                if not self._world.is_valid() or self._world.frame() != frame:
                    raise RuntimeError(f"Forward simulation failed at frame {frame}")
                selected = self._dof_select(self.DofSelectInfo(frame))
                if selected is None:
                    selected = torch.empty(0, dtype=torch.int32, device="cpu")
                elif (not isinstance(selected, torch.Tensor) or selected.ndim != 1
                      or selected.dtype not in (torch.int32, torch.int64)):
                    raise ValueError("Selected DoFs must be a one-dimensional integer tensor")
                if selected.numel() and (int(selected.min()) < 0
                                         or int(selected.max()) > torch.iinfo(torch.int32).max):
                    raise ValueError("Selected DoFs must be nonnegative int32 indices")
                native_indices = selected.to(device="cpu", dtype=torch.int32).contiguous()
                total += native_indices.numel()
                self._adjoint_method.select_dofs(
                    frame, BufferUtils.tensor2bufferview(native_indices))
            native_output = torch.empty(total, dtype=torch.float64, device="cpu")
            self._adjoint_method.receive_dofs(BufferUtils.tensor2bufferview(native_output))
        finally:
            self._enable_grad_feature.no_grad()
        output = native_output.to(physical.device)
        return self.F.apply(self, physical, output)


class DiffSimLR(LRScheduler):
    """Backtrack the actual mapped design after an optimizer proposes a step."""

    def __init__(self, module: DiffSimModule, optimizer: Optimizer, last_epoch: int = -1):
        self._module = module
        self._world = module._world
        self._learning_rate_feature = self._world.features().find(LearningRateFeature)
        if self._learning_rate_feature is None:
            raise ValueError("The world has no differentiable learning-rate feature")
        super().__init__(optimizer, last_epoch)
        self._pre_hook = optimizer.register_step_pre_hook(self.step_pre_hook)
        self._hook = optimizer.register_step_post_hook(self.step_post_hook)

    def close(self) -> None:
        if self._hook is not None:
            self._pre_hook.remove()
            self._hook.remove()
            self._pre_hook = None
            self._hook = None

    def step_pre_hook(self, optimizer: Optimizer, args, kwargs) -> None:
        # A closure can call forward() several times and sync trial designs.
        # _record_synced replaces both detached snapshots on every sync, so
        # these references preserve the step's starting point without copying.
        parm = self._module._parm
        self._old_U, self._old_P = parm._synced_U, parm._synced_P

    def step_post_hook(self, optimizer: Optimizer, args, kwargs) -> None:
        with torch.no_grad():
            parm = self._module._parm
            proposal = parm.U().detach().clone()
            base_U, base_P = self._old_U, self._old_P
            # A post-step hook sees the optimizer's proposed design. Restore U
            # first so a failed recovery or baseline update also rolls it back.
            parm.U().copy_(base_U)
            parm._synced_U, parm._synced_P = base_U, base_P
            self._module._recover_initial()
            parm._apply_physical(base_P, parm._update_parm_feature)
            alpha = 1.0
            last_error = None
            try:
                for _ in range(32):
                    parm.U().copy_(base_U + alpha * (proposal - base_U))
                    try:
                        physical = parm.physical_values()
                        candidate = _native_values(physical)
                        rate = self._learning_rate_feature.learning_rate(
                            BufferUtils.tensor2bufferview(candidate))
                    except (RuntimeError, ValueError, uipc.Exception) as error:
                        last_error = error
                        alpha *= 0.5
                        continue
                    if not math.isfinite(rate) or rate < 0:
                        raise RuntimeError(f"Invalid native feasibility fraction: {rate}")
                    if rate >= 1 - 1e-12:
                        parm._apply_physical(physical, parm._update_parm_feature)
                        parm._record_synced(parm.U(), physical)
                        return
                    alpha *= max(0.1, min(0.8, 0.9 * rate))
                raise RuntimeError("No feasible mapped parameter update was found") from last_error
            except Exception:
                parm.U().copy_(base_U)
                parm._apply_physical(base_P, parm._update_parm_feature)
                raise

    def get_lr(self):
        return self.base_lrs
