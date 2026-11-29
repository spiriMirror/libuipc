# Local differentiable pipeline port

Baseline: upstream `8c87bc24`. Comparison: `libuipc-diff/new-merge`
at `453052e6`. All port commits stay local. The existing native forward
implementation, not a second simulation engine, owns the equations that are
differentiated. A new input must have a matching derivative of this model.

One deliberate forward convention change is the Baraff-Witkin membrane.
Its first ordered rest edge sets its first material direction for every
scene, whether or not gradients are requested. Compare that model with the
differentiable fork's forward and FD results; do not expect equivalence to
upstream's former material directions.

## First gate: forward without differentiation

Run `python scripts/check_diff_port_forward.py --save baseline.json` on
an untouched upstream build, then `--compare baseline.json` on the candidate.
Load each native package in a separate Python process. The JSON records the
loaded module location for provenance, but compares the actual trajectories,
not the version string. The probe exercises free FEM/affine motion and a
sliding particle on a plane, with no parameter bindings or recording.

## Acceptance criteria

1. A two-frame free particle must produce the analytically known trajectory
   and design gradient through PyTorch. An optimizer step must use that
   gradient. Shared or repeated state reads must sum, not overwrite.
2. Recovery, a new forward or an external state write must not allow an old
   gradient to silently consume an incompatible trajectory. Reverse replay
   must preserve subsequent forward motion.
3. For each physical family, compare native local derivatives and complete
   trajectory losses against perturbations of the original design variables.
   Use multiple steps and converged forward states. A falling loss, or
   agreement between the two forks, does not by itself certify a gradient.
4. For friction distinguish derivatives through previous-frame geometry from
   current-frame and material terms; exercise both the first and second frame.
5. Test the ordinary and accelerated reverse linear solve against the same
   numerical target. Do not weaken solver or FD tolerances to pass a gate.

## First native checkpoint

With BDF1 and contact disabled the PyTorch velocity example returned
positions 0.2 and 0.4, design gradient -0.08 and updated terminal
position 0.432. The native frame-adjoint and configuration tests and the
1/2/3-frame PyTorch FD checks pass. All three ordinary forward trajectories
in the baseline probe matched upstream (maximum absolute difference zero).

## Reviewing the port

| Local commit | Capability to check | What distinguishes the check |
| --- | --- | --- |
| `f2e2330d` | CPU/PyTorch parameter map through native frame solves | Independent two-frame particle calculation and finite differences |
| `cba5717e` | Checkpoint/replay and index limits | Failed restores preserve usable state; successful restores invalidate old outputs. Index limits are tested without huge allocations. |
| `85998c3d`, `cd768fbf` | Edge-aligned BW, FEM materials and rest shape | Local derivatives plus trajectory FD, including negative-Z normals, explicit versus geometry-derived mass, and changing soft constraints |
| `ccee0a3f` | ABD rest shape, mass and inertia | Sparse rest edits, rollback and multi-body output order |
| `64fb94b7` | Joint targets/efforts and position control | Independent, shared and frame-specific controls including active limits |
| `06fa536d` | Frictionless mixed IPC | Normal resistance/clamping and affine design read through a FEM loss; a friction-enabled backward explicitly fails at this intermediate revision |
| `47969663` | Lagged friction | Plane and mesh contact, previous-position derivatives, mixed contact materials, inherited coefficients, and initial/earlier-state propagation |

To check reference parity, use separate processes and record the **loaded
native library** for each. On the integrated FEM checkpoint the two-frame
BW selected positions and scalar design gradient matched `453052e6`
(maximum observed absolute difference zero) for in-plane rest shape,
material, linked tilt, and common rest translation. These comparisons
complement, not replace, the independent FD checks. Ordinary BDF2 forward
startup retains the upstream algorithm; native trajectory gradients support
BDF1. The forward line search and Newton exit criterion were not redesigned.

The [BDF2 forward load and mask regression](../python/tests/test_bdf2_loads_and_masks.py)
checks two exceptions to exact upstream forward parity: applied body-force
acceleration participates in the ABD predictor, and FEM locked components
are projected in both prediction and velocity history. The tests retain
the upstream virtual-history starter, not the comparison fork's initial
backward-Euler step.

For a fresh environment, use the [installation and gradient check](../docs/build_install/differentiable.md)
to verify the loaded extension and run an analytic backward example before comparing two builds.
CTest groups `uipc.diff_local` and `uipc.diff_sim` cover the CUDA operators
and complete adjoints. The user-facing [native](../docs/tutorial/differentiable_native.md)
and [PyTorch](../docs/tutorial/differentiable_simulation.md) guides use the
same implementation as the [inverse-problem examples](../python/examples/diff_sim/README.md).

## Integrated checks on Windows CUDA

The target was built in a private directory against an isolated Python
build environment. Tests loaded its staged package via `PYTHONPATH`;
the PyTorch adapter and all 14 native extension/DLL files were checked
against the target build. The installed comparison fork was not replaced.
The complete headless Python suite passed 642 tests, skipped Warp and two
CUDA-tensor PyTorch tests on this machine, and deselected six GUI/example
tests. The simulation backend itself ran on CUDA. All nine native CTest
groups passed. Two plastic restart regressions use short workspaces on
Windows and assert each dump succeeds before testing the resumed trajectory.

The external examples at `3dd8740` passed the design-space finite-difference
gate at their authored horizons for bunny bump (25 frames), Neo-Hookean
shell (20), bunny–ground friction (20), and bunny–box friction (30).
All 21 numbered entry points completed. All 20 optimization tasks lowered
their loss after one iteration. These entry-point/optimizer results do not
imply that all 21 examples received independent finite differences. The
forward baseline and all stage reports for this build are in the private
`output/port-verify/` directory. Tests do not rely on that directory when
run on a new checkout.

## Constitution derivative follow-up

The [binding reference](../docs/specification/differentiable_parameters.md)
is authoritative per model and field. Do not infer derivative support from
`diff/` attribute acceptance. In the old ARAP tetrahedral path a valid
`diff/kappa` binding changed the initial forward stiffness but returned a
zero adjoint. The native CUDA regression now compares that gradient and
rest-position gradients with converged forward perturbations.

- `a374f5ac`: FEM/affine ARAP and affine shape stiffness, rod and spring
  geometry, prescribed loads, and soft-constraint targets/strengths.
  The targeted Python suite passed 77 tests; both native differentiation
  groups passed.
- `a04888f6`: strain- and stress-plastic hinge state pullbacks. Both
  five-frame yielding cases passed two-step FD and repeated backward on
  one recording. The targeted Python suite passed 37 tests. Forward plastic
  restart and residual-shape controls passed 490 assertions in three cases.
- `1c4f0798`: explicit FEM vertex mass and fixed, spherical, revolute and
  prismatic joint strengths. The targeted Python suite passed 74 tests.
  All nine native CTest groups passed at this checkpoint.
- Revolute/prismatic finite-width limit bounds: the native local and
  trajectory adjoint suites and all 14 targeted Python cases passed on
  the subsequent build. The tests exercise both active sides, initial
  coordinate offsets and rollback of invalid widths.

These suite counts overlap. The stages used a private Windows CUDA build.
Unrecorded forward tests for a particle, an affine body and plane friction
matched the upstream baseline. Direct density/thickness and the
section-dependent rest mass of affine shells and rods require additional
forward data and derivative paths; do not treat the closed-solid mass
formulas as a substitute.

### Unsupported bindings

Native CUDA initialization checks selected `diff/` input rows against the
model and collection rules in `src/backends/cuda/diff_sim/binding_support.cpp`
and its FEM/ABD rule headers. A typed binding to an existing attribute is
not sufficient. Multiple fields sharing a parameter index are checked
independently. Index rows copied to unused geometry by `create(mesh)`
are accepted if the used side supports the same row; selected rest
positions are always validated as reference geometry.

`python/tests/test_diff_unsupported_bindings.py` covers the diagnostic
location, unsupported fields and types of model, shared indices, and
valid controls. Extend the support rules and these tests when adding a
new derivative. Do not classify valid currently inactive contributions
as unsupported.
