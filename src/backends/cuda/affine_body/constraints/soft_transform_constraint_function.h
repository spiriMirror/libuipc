#pragma once
#include <affine_body/abd_jacobi_matrix.h>
#include <cuda_tool/debug.h>

namespace uipc::backend::cuda
{
inline UIPC_GENERIC Matrix12x12 compute_constraint_mass(const ABDJacobiDyadicMass& mass,
                                                        Float translation_strength,
                                                        Float rotation_strength)
{
    Float s_t = translation_strength;
    Float s_r = rotation_strength;
    Float m   = mass.mass();

    UIPC_KERNEL_ASSERT(m > 0.0,
                       "ABDJacobiDyadicMass has non-positive mass (%f), cannot build constraint mass matrix.",
                       m);

    Matrix12x12 M = mass.to_mat();

    // Build M_cm = m*J(c)^T*J(c): the ABD mass matrix of a point mass m
    // concentrated at the center of mass c (where mc = m*c is the first moment).
    // M = M_cm + M_rot  (parallel-axis decomposition)
    // M_cm captures CM translation kinetics; M_rot captures rotation/deformation about CM.
    Vector3   mc   = mass.mass_times_x_bar();  // m*c
    Matrix3x3 mccT = mc * mc.transpose() / m;  // m*c*c^T

    ABDJacobiDyadicMass cm_mass = ABDJacobiDyadicMass::from_dyadic_mass(m, mc, mccT);
    Matrix12x12 M_cm = cm_mass.to_mat();

    // M_constraint = s_t*M_cm + s_r*(M - M_cm)
    //              = s_r*M + (s_t - s_r)*M_cm
    return s_r * M + (s_t - s_r) * M_cm;
}
inline UIPC_GENERIC Vector12 apply_constraint_mass(const ABDJacobiDyadicMass& mass,
                                                   const Vector2&  strength,
                                                   const Vector12& value)
{
    const Float m = mass.mass();
    UIPC_KERNEL_ASSERT(m > 0, "Invalid affine constraint mass");
    const Vector3   first  = mass.mass_times_x_bar();
    const Matrix3x3 second = (first * first.transpose()) / m;
    const auto center_mass = ABDJacobiDyadicMass::from_dyadic_mass(m, first, second);
    const Vector12 full        = mass * value;
    const Vector12 translation = center_mass * value;
    return strength(1) * full + (strength(0) - strength(1)) * translation;
}
}  // namespace uipc::backend::cuda
