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
