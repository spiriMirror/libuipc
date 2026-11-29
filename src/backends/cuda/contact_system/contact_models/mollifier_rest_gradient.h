#pragma once
#include <contact_system/contact_models/codim_ipc_simplex_normal_contact_function.h>

namespace uipc::backend::cuda::contact_diff
{
// Direct reference-geometry dependence of the native mollified normal energy.
// Current point motion and the affine point-map derivative are separate terms.
inline __device__ Vector12 mollifier_rest_gradient(const Vector12& x,
                                                   const Vector12& rest,
                                                   const Vector12& adjoint,
                                                   Float           kappa,
                                                   Float           d_hat,
                                                   Float           thickness)
{
    using namespace distance;
    const Vector3 a0 = x.head<3>(), a1 = x.segment<3>(3), b0 = x.segment<3>(6),
                  b1  = x.tail<3>();
    const Vector3 ra  = rest.segment<3>(3) - rest.head<3>();
    const Vector3 rb  = rest.tail<3>() - rest.segment<3>(6);
    const Float   la2 = ra.squaredNorm(), lb2 = rb.squaredNorm();
    const Float   epsilon = 1e-3 * la2 * lb2;
    Float         cross2;
    edge_edge_cross_norm2(a0, a1, b0, b1, cross2);
    if(!(epsilon > 0) || cross2 >= epsilon)
        return Vector12::Zero();
    const auto flag = edge_edge_distance_flag(a0, a1, b0, b1);
    Float      distance2, barrier, barrier_derivative;
    Vector12   distance_gradient, cross_gradient;
    edge_edge_distance2(flag, a0, a1, b0, b1, distance2);
    edge_edge_distance2_gradient(flag, a0, a1, b0, b1, distance_gradient);
    edge_edge_cross_norm2_gradient(a0, a1, b0, b1, cross_gradient);
    sym::codim_ipc_contact::KappaBarrier(barrier, kappa, distance2, d_hat, thickness);
    sym::codim_ipc_contact::dKappaBarrierdD(barrier_derivative, kappa, distance2, d_hat, thickness);
    const Float r = cross2 / epsilon;
    // epsilon*d(gradient_x)/d(epsilon), avoiding a separate epsilon^-2 factor.
    const Vector12 mixed = (2 * r * (r - 1) * barrier_derivative) * distance_gradient
                           + ((4 * r - 2) * barrier / epsilon) * cross_gradient;
    const Float weight = -adjoint.dot(mixed);
    Vector12    result;
    result.head<3>()     = (-2 * weight / la2) * ra;
    result.segment<3>(3) = -result.head<3>();
    result.segment<3>(6) = (-2 * weight / lb2) * rb;
    result.tail<3>()     = -result.segment<3>(6);
    return result;
}
}  // namespace uipc::backend::cuda::contact_diff
