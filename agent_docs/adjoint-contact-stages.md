# Contact derivatives in the mixed trajectory adjoint

Normal contact uses the converged contact set, vertex geometry and material
table of each recorded frame. Normal force and Hessian blocks contribute to
the coupled system. For affine rest design, the backward calculation also
differentiates the mapping of point forces and the current contact geometry.
A reference-edge mollifier can introduce an additional explicit rest term.
No previous-frame friction product belongs to this normal-contact path.

Disable `contact/friction/enable` explicitly for barrier-only tests. The `normal_resistance_matches_perturbed_plane_contact` and mixed
affine-shape tests use converged perturbed trajectories to check resistance
and rest shape, respectively. Unlisted material pairs inherit the current
default model, and mixed vertex materials use the forward pair weights.

For friction, record the lagged mesh/plane contacts in addition to the current
normal contacts. The derivative of the point force with respect to the
previous-frame point positions contributes to the previous adjoint RHS and to
initial and rest parameters when selected. The finite-difference suite tests
these products locally and through one-, two- and three-frame trajectories,
including the mixed FEM–affine response and recovery of the live diagnostics.
