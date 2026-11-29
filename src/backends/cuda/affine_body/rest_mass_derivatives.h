#pragma once
#include <affine_body/abd_jacobi_matrix.h>
#include <affine_body/constitutions/diff_volume_function.h>
#include <affine_body/constitutions/diff_mass_function.h>

namespace uipc::backend::cuda::rest_mass_diff
{
struct Moments
{
    Float     mass;
    Vector3   first;
    Matrix3x3 second;
};

// Use the native per-face moment Jacobian. Applying it to zero translation and
// an identity affine matrix exposes first/second moment derivatives in the
// twelve output entries. Surface orientation is resolved by the owning mesh.
inline UIPC_GENERIC Moments triangle_column(const Vector9& triangle, Float rho, int column)
{
    Vector9 volume_gradient;
    sym::diff_v::pVpX0(volume_gradient, triangle);
    Vector12 identity = Vector12::Zero();
    identity(3) = identity(7) = identity(11) = 1;
    Matrix<Float, 12, 9> derivative;
    sym::diff_m::pGpX0(derivative, triangle, identity, rho);
    Moments result;
    result.mass  = rho * volume_gradient(column);
    result.first = derivative.block<3, 1>(0, column);
    for(int axis = 0; axis < 3; ++axis)
        result.second.col(axis) = derivative.block<3, 1>(3 + 3 * axis, column);
    return result;
}

inline UIPC_GENERIC Vector12 action(const Moments& m, const Vector12& q)
{
    const auto mass = ABDJacobiDyadicMass::from_dyadic_mass(m.mass, m.first, m.second);
    return mass * q;
}

inline UIPC_GENERIC Moments center_mass_column(Float mass, const Vector3& first, const Moments& derivative)
{
    UIPC_KERNEL_ASSERT(mass > 0, "Invalid affine mass in constraint derivative");
    const Matrix3x3 moment =
        (derivative.first * first.transpose() + first * derivative.first.transpose()) / mass
        - (derivative.mass / (mass * mass)) * (first * first.transpose());
    return {derivative.mass, derivative.first, moment};
}

inline UIPC_GENERIC Vector12 constraint_column(const ABDJacobiDyadicMass& mass,
                                               const Moments&  derivative,
                                               const Vector12& displacement,
                                               const Vector2&  strength)
{
    const Moments center =
        center_mass_column(mass.mass(), mass.mass_times_x_bar(), derivative);
    const Vector12 full        = action(derivative, displacement);
    const Vector12 translation = action(center, displacement);
    return strength(1) * full + (strength(0) - strength(1)) * translation;
}
}  // namespace uipc::backend::cuda::rest_mass_diff
