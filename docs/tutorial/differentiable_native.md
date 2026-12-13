# Native differentiable simulation features

Use the native features when your C++ application or Python solver owns the
objective and supplies its derivative. The CUDA backend advances a scene for
physical parameters `P`, collects the requested output coordinates in a
vector `y`, and computes a gradient for a scalar loss `L(y)`. In PyTorch the
adapter supplies the output derivative for you. See the
[PyTorch frontend tutorial](differentiable_simulation.md).

For a first installation, follow the [build and native gradient check](../build_install/differentiable.md).
The C++ interface does not require Python bindings, and the NumPy interface does not require PyTorch.

## From an initial velocity to a loss gradient

The following programs move one particle in free space for two steps of
0.02 seconds. A single physical parameter sets its initial x velocity.
At frame zero the example updates this parameter to 0.5. It selects the
particle's x coordinate at frame two and uses the loss
`L = 0.5 * (x - 0.07)^2`. The analytic result is `x = 0.02` and
`dL/dP = (0.02 - 0.07) * 0.04 = -0.002`.

Open the source files directly or use the language tabs below.
[C++ source](code/differentiable_native.cpp) and [Python source](code/differentiable_native.py).

=== "C++"

    ```cpp
    --8<-- "docs/tutorial/code/differentiable_native.cpp"
    ```

    Link against this checkout's `uipc::uipc` target with the CUDA backend built.
    Pass the directory containing its backend modules as the first argument
    to the executable.

=== "Python"

    ```python
    --8<-- "docs/tutorial/code/differentiable_native.py"
    ```

    With this checkout's Python package installed, run
    `python docs/tutorial/code/differentiable_native.py` from the checkout.

## Call order and buffer sizes

1. Before `world.init(scene)`, access the mutable `scene.diff_sim()`, resize its
   parameter collection to size `N`, set its initial physical values, and
   attach index attributes such as `diff/velocity` to the model. Here
   `[0, -1, -1]` binds the x component to `P[0]` and leaves y and z constant.
   Initialization connects the indices, broadcasts the values, and fixes the
   parameter layout. See the [supported parameter bindings](../specification/differentiable_parameters.md).
2. After initialization, resolve the features through `world.features()` and
   dump frame zero. To start a new design evaluation, recover frame zero and
   call `UpdateParameterFeature.update(P)` with all `N` physical values.
   The snapshot restores the frame's motion state. The update synchronizes
   the design you actually want to evaluate.
3. Call `EnableGradFeature.with_grad()` before the first advance of a
   differentiated rollout. After **each** advance, check the world and frame
   convergence, then call `select_dofs(frame, indices)` for that frame, starting
   at frame 1. Select once per frame, using valid indices into that frame's
   global DoF vector. A rejected selection leaves its cursor and version
   unchanged, so a corrected call can be retried. Supply an empty index
   buffer for an unobserved frame. Call
   `no_grad()` after the last advance, or before a forward-only rollout.
4. Let `M` be the sum of the per-frame selection lengths. Call
   `AdjointMethodFeature.receive_dofs(y)` with space for `M` scalars. The order
   is frame order followed by the order of your index list within each frame.
   Read `trajectory_version()` after the last selection if your application
   retains outputs for a later backward call.
5. Compute a seed `s = dL/dy` of length `M` from your objective. Allocate an
   output of length `N` and call `compute_dLdP(gradient, seed)`. The result
   is `(dy/dP)^T s` in physical-parameter order. Repeating an output index
   adds its seed contributions. If your loss also depends directly on `P`,
   add that explicit derivative in the caller.

| Native buffer | Element type | Length |
|---|---|---|
| Physical parameters, trial parameters, returned physical gradient | `Float` / float64 | `N` |
| Frame-local output indices | `IndexT` / int32 | Selected count for the current frame |
| Selected values and output seed | `Float` / float64 | `M` |

An index in `select_dofs` addresses the assembled coordinates of the **current
frame**. Read the geometry's `builtin.dof_offset` metadata after world
initialization. FEM vertex `v` starts at `offset + 3*v`. An affine instance
`i` starts at `offset + 12*i`, with three translation entries followed by the
nine linear-transform entries in row order. An off-center body point with
local coordinates `r` is at `translation + A * r` in world space.

The examples wrap contiguous host arrays with `builtin.none`, zero element
offset, and element size and stride both set to the scalar byte size. A
`BufferView` **borrows** its storage. Keep the underlying arrays alive through
the native call, including the output buffers. A native caller wrapping
contiguous CUDA storage uses `builtin.cuda` and a device pointer.

For interleaved storage, specify the element stride in bytes. Both
`element_offset` and subview offsets count logical elements. Selected
outputs and gradients are copied to the caller's destination after the native
operation succeeds. Provide exactly the requested number of elements with
the scalar type listed above.

The separate FEM and affine state accessors also accept strided host or CUDA
destinations for their `copy_*_to` methods. Each destination element is one
native `Vector3` (FEM) or column-major `Matrix4x4` (affine), with room for
the number of requested vertices or bodies. Use these methods to inspect live
state, and use `select_dofs` to connect observations to an adjoint seed.

## Feasibility and trajectory lifetime

`LearningRateFeature.learning_rate(trial_P)` evaluates a physical proposal
at frame zero and restores the current physical values after the query.
A result of 1 allows the full proposal. A smaller fraction calls for a
shorter step. For a nonlinear design-to-physical map, recompute the physical
parameters at the shorter design step and check that actual candidate again.
Evaluate the objective separately to choose an improving step.

Keep the trajectory unchanged between receiving outputs and computing their
derivative. Another advance, a new output selection, a parameter update, a
successful recovery, or a write to FEM/affine state through its accessor
changes the trajectory version. A native caller retaining `y` can compare
the saved version with the current one before submitting `dL/dy`.
Repeated backward calls on the same complete trajectory may use different
seeds. Both the forward convergence test and the adjoint residual test must
pass for a supported gradient.

To differentiate after recovery, a state write or a skipped recording
frame, recover frame zero, call `UpdateParameterFeature.update(P)` if the
scene has physical parameters, and record every frame again. Even a state
write before the first advance can overwrite a bound initial velocity or
position. Checkpoints contain
live simulation state, while reverse traversal uses the full recorded
trajectory. For forward-only observations after recovery, advance once and
resume selecting at the frame following the checkpoint. Received output then
contains only the new suffix. Keep the default `static_case=false` for multi-frame rollouts,
including relaxation with velocity reset. The native `static_case=true`
entry accepts a one-frame sensitivity and retains that step's inertia.
