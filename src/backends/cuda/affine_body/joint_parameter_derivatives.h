#pragma once
#include <affine_body/constitutions/affine_body_revolute_joint_function.h>
#include <affine_body/constitutions/affine_body_prismatic_joint_function.h>
#include <affine_body/utils.h>
#include <cuda_tool/debug.h>

namespace uipc::backend::cuda::joint_diff
{
using Vector24 = Vector<Float, 24>;
using Matrix24 = Matrix<Float, 24, 24>;

struct Coordinate
{
    Float    value;
    Vector24 gradient;
};

template <bool Revolute>
inline UIPC_GENERIC Vector24 target_column(Float stiffness, const Coordinate& coordinate)
{
    // Revolute: 0.5*k*(theta-target)^2.
    // Prismatic: 0.5*k*((d_i-target)^2 + (d_j-target)^2),
    // with the reported coordinate d = (d_i+d_j)/2.
    return -(Revolute ? Float{1} : Float{2}) * stiffness * coordinate.gradient;
}

inline UIPC_GENERIC Coordinate revolute_coordinate(const Vector12& qi,
                                                   const Vector12& qj,
                                                   const Vector6&  left,
                                                   const Vector6&  right)
{
    namespace RJ = sym::affine_body_driving_revolute_joint;
    Vector12 F;
    RJ::F01_q<Float>(
        F, left.head<3>(), left.tail<3>(), qi, right.head<3>(), right.tail<3>(), qj);
    const Vector3 ni = F.head<3>(), bi = F.segment<3>(3);
    const Vector3 nj = F.segment<3>(6), bj = F.tail<3>();
    const Float   s           = 0.5 * (bi.dot(nj) - ni.dot(bj));
    const Float   c           = 0.5 * (ni.dot(nj) + bi.dot(bj));
    const Float   denominator = s * s + c * c;
    UIPC_KERNEL_ASSERT(denominator > 0 && isfinite(denominator),
                       "Revolute coordinate has an undefined angle");
    Vector12 ds, dc;
    ds << -0.5 * bj, 0.5 * nj, 0.5 * bi, -0.5 * ni;
    dc << 0.5 * nj, 0.5 * bj, 0.5 * ni, 0.5 * bi;
    const Vector12 derivative = (c * ds - s * dc) / denominator;
    Coordinate     result;
    RJ::theta<Float>(result.value, F);
    RJ::J01T_G01<Float>(result.gradient,
                        derivative,
                        left.head<3>(),
                        left.tail<3>(),
                        right.head<3>(),
                        right.tail<3>());
    return result;
}

inline UIPC_GENERIC Coordinate prismatic_coordinate(const Vector12& qi,
                                                    const Vector12& qj,
                                                    const Vector6&  anchors,
                                                    const Vector6&  axes)
{
    namespace PJ = sym::affine_body_driving_prismatic_joint;
    Vector9 F, derivative;
    PJ::F01_q<Float>(
        F, anchors.head<3>(), axes.head<3>(), qi, anchors.tail<3>(), axes.tail<3>(), qj);
    Coordinate result;
    PJ::Distance<Float>(result.value, F);
    PJ::dxdF01<Float>(derivative, F);
    PJ::J01T_G01<Float>(result.gradient,
                        derivative,
                        anchors.head<3>(),
                        axes.head<3>(),
                        anchors.tail<3>(),
                        axes.tail<3>());
    return result;
}

inline UIPC_GENERIC Vector24 prismatic_force(Float           force,
                                             const Vector12& qi,
                                             const Vector12& qj,
                                             const Vector6&  axes)
{
    const Vector3 direction =
        0.5 * (q_to_A(qi) * axes.head<3>() + q_to_A(qj) * axes.tail<3>());
    Vector24 result       = Vector24::Zero();
    result.head<3>()      = -force * direction;
    result.segment<3>(12) = force * direction;
    return result;
}

inline UIPC_GENERIC Vector24 revolute_force(Float           torque,
                                            const Vector12& qi,
                                            const Vector12& qj,
                                            const Vector6&  axes)
{
    const Vector3 ei        = (q_to_A(qi) * axes.head<3>()).normalized();
    const Vector3 ej        = (q_to_A(qj) * axes.tail<3>()).normalized();
    const Vector3 direction = 0.5 * (ei + ej);
    Vector24      result;
    result.head<12>() = torque_to_F(torque, -direction, qi);
    result.tail<12>() = torque_to_F(torque, direction, qj);
    return result;
}

inline UIPC_GENERIC Matrix3x3 affine_direction(int component)
{
    Matrix3x3 result = Matrix3x3::Zero();
    if(component >= 3 && component < 12)
        result((component - 3) / 3, (component - 3) % 3) = 1;
    return result;
}

inline UIPC_GENERIC Vector12 torque_differential(Float            torque,
                                                 const Vector3&   direction,
                                                 const Vector3&   d_direction,
                                                 const Matrix3x3& A,
                                                 const Matrix3x3& dA)
{
    Vector12    result = Vector12::Zero();
    const Float scale  = A.row(0).norm() * A.row(1).norm() * A.row(2).norm();
    if(!(scale > 0 && ::fabs(A.determinant()) >= 1e-6 * scale))
        return result;  // Match the native dropped-torque branch.
    // Materialize small matrices before composing the device expression.
    // The CPU/GPU derivative regression covers this evaluation boundary.
    const Matrix3x3 inverse           = A.inverse();
    const Matrix3x3 inverse_transpose = inverse.transpose();
    const Matrix3x3 axis_matrix       = skew(direction);
    const Matrix3x3 axis_derivative   = skew(d_direction);
    const Matrix3x3 inverse_derivative = -inverse_transpose * dA.transpose() * inverse_transpose;
    const Matrix3x3 derivative =
        0.5 * torque * (axis_derivative * inverse_transpose + axis_matrix * inverse_derivative);
    result.tail<9>() = A_to_q(derivative);
    return result;
}

template <bool Revolute>
inline UIPC_GENERIC Vector24 force_state_column(
    Float effort, const Vector12& qi, const Vector12& qj, const Vector6& axes, int column)
{
    const Matrix3x3 Ai = q_to_A(qi), Aj = q_to_A(qj);
    const Matrix3x3 dAi    = affine_direction(column);
    const Matrix3x3 dAj    = affine_direction(column - 12);
    Vector24        result = Vector24::Zero();
    if constexpr(!Revolute)
    {
        const Vector3 delta =
            0.5 * effort * (dAi * axes.head<3>() + dAj * axes.tail<3>());
        result.head<3>()      = -delta;
        result.segment<3>(12) = delta;
    }
    else
    {
        const Vector3 ti = Ai * axes.head<3>(), tj = Aj * axes.tail<3>();
        const Float   li = ti.norm(), lj = tj.norm();
        UIPC_KERNEL_ASSERT(li > 0 && lj > 0 && isfinite(li) && isfinite(lj),
                           "Revolute force has an undefined axis");
        const Vector3 ei = ti / li, ej = tj / lj;
        const Vector3 dti = dAi * axes.head<3>(), dtj = dAj * axes.tail<3>();
        const Vector3 direction = 0.5 * (ei + ej);
        const Vector3 delta =
            0.5 * ((dti - ei * ei.dot(dti)) / li + (dtj - ej * ej.dot(dtj)) / lj);
        result.head<12>() = torque_differential(effort, -direction, -delta, Ai, dAi);
        result.tail<12>() = torque_differential(effort, direction, delta, Aj, dAj);
    }
    return result;
}
}  // namespace uipc::backend::cuda::joint_diff
