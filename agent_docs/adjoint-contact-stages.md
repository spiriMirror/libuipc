# Contact derivatives in the mixed trajectory adjoint

Normal contact uses the converged contact set, vertex geometry and material
table of each recorded frame. Normal force and Hessian blocks contribute to
the coupled system. For affine rest design, the backward calculation also
differentiates the mapping of point forces and the current contact geometry.
A reference-edge mollifier can introduce an additional explicit rest term.
No previous-frame friction product belongs to this normal-contact path.

The normal-contact stage rejects backward when both contact and friction are
enabled. Disable `contact/friction/enable` explicitly for its barrier-only
tests. The `normal_resistance_matches_perturbed_plane_contact` and mixed
affine-shape tests use converged perturbed trajectories to check resistance
and rest shape, respectively. Unlisted material pairs inherit the current
default model, and mixed vertex materials use the forward pair weights.
