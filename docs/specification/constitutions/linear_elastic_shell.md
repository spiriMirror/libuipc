# Linear elastic membrane

`LinearElasticShell` (UID 820) provides a small-strain isotropic membrane.
It uses the same Lamé coefficients, density and thickness-radius convention
as `NeoHookeanShell`. It is not a finite-rotation-invariant material.
The planar baseline examples constrain the out-of-plane coordinates.

For reference and current edge matrices $\mathbf E,\mathbf D\in\mathbb R^{3\times2}$,
define $\mathbf W=(\mathbf E^T\mathbf E)^{-1}$ and
$\mathbf S=\tfrac12(\mathbf E^T\mathbf D+\mathbf D^T\mathbf E)-\mathbf E^T\mathbf E$.
The energy density is

$$
\psi=\frac{\lambda}{2}\bigl[\operatorname{tr}(\mathbf W\mathbf S)\bigr]^2
+\mu\operatorname{tr}(\mathbf W\mathbf S\mathbf W\mathbf S).
$$

The triangle contribution is $h^2 A(2r)\psi$, with rest area $A$ and
one-sided thickness radius $r$. Positive density and thickness provide
the usual inertial term. Valid coefficients satisfy $\mu>0$ and
$\lambda+\mu>0$.

The current-edge gradient is

$$
\frac{\partial\psi}{\partial\mathbf D}
=\mathbf E\left[\lambda\operatorname{tr}(\mathbf W\mathbf S)\mathbf W
+2\mu\mathbf W\mathbf S\mathbf W\right].
$$

Its state derivative is constant for fixed reference geometry.
Rest derivatives retain the changes in $\mathbf E$, $\mathbf W$, $\mathbf S$,
integration area and density-derived mass. In particular,
$d\mathbf W=-\mathbf W(d\mathbf E^T\mathbf E+\mathbf E^Td\mathbf E)\mathbf W$.
Material parameters use triangle attributes `diff/lambda` and `diff/mu`.
Reference positions use rest-vertex `diff/position` bindings.

The runtime formula and its GPU derivatives are checked against an independent
orthonormal-plane energy and finite differences. Trajectory tests cover
one/two/three frames, material parameters, linked initial/rest shape and
rest-only changes at fixed vertices.
