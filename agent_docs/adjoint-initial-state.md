# Native trajectory adjoint: first validation target

A loss on selected coordinates of converged BDF1 frames is differentiated
by solving one system per frame in reverse order. Initial FEM positions and
velocities use the same callback for all selected parameters. The analogous
affine input uses translation and nine affine entries, not surface DoFs.
History and state replayers are disabled unless differentiable simulation
is enabled. A live-state write or checkpoint recovery invalidates a tape.

The native tests `frame_adjoint_free_particles_and_duplicate_outputs` and
`initial_fem_positions_and_affine_poses_include_first_two_frame_terms`
verify seed ordering, duplicate selections and the first/second-frame
inertial terms against exact or finite-difference derivatives. Contact and
constitutive parameters need dedicated providers and tests; success on a
particle is not a validation of either.

The BDF2 integrator remains forward-only for this adjoint. Both BDF1 and
BDF2 consume updated FEM and affine initial velocities. FEM rest bindings
refresh derived masses after the initial parameter broadcast and on each
subsequent update. Explicit vertex masses keep their precedence.

The initial broadcast starts a valid empty trajectory. For a parameterized
scene, reapply the physical parameters at frame zero after recovery or
a live state write. An external write can override the first frame's bound
inputs. A converged first step alone cannot reestablish those bindings.
The Torch adapter synchronizes after recovery. Its feasibility scheduler
retains the last synchronized design before entering an optimizer step
so L-BFGS closure evaluations cannot replace the backtracking origin.

Feature entry points for state transfer, parameter updates, feasibility,
DoF selection and adjoint solves activate the owning engine's CUDA device
before staging any caller buffers. The multi-device regression in
`python/tests/test_diff_selection_contract.py` switches devices between
calls to exercise interleaving with another CUDA client.

Checkpoint publication is independent of tape recording. Use the same scene
layout and integrator when loading a checkpoint. The latest available frame
is selected only from completed markers. A failed restore does not publish
an incomplete state, advance the frame, or invalidate the usable adjoint
tape. A successful restore discards the old tape. Replay requires a
complete trajectory starting from frame zero. Scenes without physical
parameters can start recording immediately after recovering frame zero. See
`python/tests/test_diff_recovery.py` and `python/tests/test_checkpoint_io.py`.

The stacked DoF, selected-output and parameter dimensions must fit the
backend's signed 32-bit indices. Oversized concatenations are rejected
before resizing the adjoint buffers; zero-length selections are valid.
