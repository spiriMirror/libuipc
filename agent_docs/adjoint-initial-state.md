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

The BDF2 integrator remains forward-only for this adjoint. Its forward
startup follows upstream libuipc, including after the integrator is reset.

Checkpoint publication is independent of tape recording. Use the same scene
layout and integrator when loading a checkpoint. The latest available frame
is selected only from completed markers. A failed restore does not publish
an incomplete state, advance the frame, or invalidate the usable adjoint
tape. A successful restore discards the old tape; replay requires recording
a complete trajectory starting from frame zero. See
`python/tests/test_diff_recovery.py` and `python/tests/test_checkpoint_io.py`.

The stacked DoF, selected-output and parameter dimensions must fit the
backend's signed 32-bit indices. Oversized concatenations are rejected
before resizing the adjoint buffers; zero-length selections are valid.
