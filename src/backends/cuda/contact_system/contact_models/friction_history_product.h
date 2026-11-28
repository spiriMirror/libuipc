#pragma once
#include <contact_system/contact_models/codim_ipc_contact_function.h>
#include <cuda_tool/eigen.h>

namespace uipc::backend::cuda::friction_diff
{
enum class Kind
{
    PP,
    PE,
    PT,
    EE
};
template <Kind K>
inline constexpr int VertexCount = K == Kind::PP ? 2 :
                                   K == Kind::PE ? 3 :
                                                   4;

template <Kind K>
__device__ void weights_and_differential(const Matrix<Float, 3, VertexCount<K>>& x,
                                         const Matrix<Float, 3, VertexCount<K>>& dx,
                                         Vector<Float, VertexCount<K>>& weights,
                                         Vector<Float, VertexCount<K>>& differential)
{
    weights.setZero();
    differential.setZero();
    if constexpr(K == Kind::PP)
    {
        weights << 1, -1;
    }
    else if constexpr(K == Kind::PE)
    {
        const Vector3 e   = x.col(2) - x.col(1);
        const Vector3 de  = dx.col(2) - dx.col(1);
        const Vector3 v   = x.col(0) - x.col(1);
        const Vector3 dv  = dx.col(0) - dx.col(1);
        const Float   eta = e.dot(v) / e.squaredNorm();
        const Float   deta =
            (de.dot(v) + e.dot(dv) - 2 * eta * e.dot(de)) / e.squaredNorm();
        weights << 1, eta - 1, -eta;
        differential << 0, deta, -deta;
    }
    else
    {
        Matrix<Float, 3, 2> edges, dedges;
        Vector3             v, dv;
        if constexpr(K == Kind::PT)
        {
            edges.col(0)  = x.col(2) - x.col(1);
            edges.col(1)  = x.col(3) - x.col(1);
            dedges.col(0) = dx.col(2) - dx.col(1);
            dedges.col(1) = dx.col(3) - dx.col(1);
            v             = x.col(0) - x.col(1);
            dv            = dx.col(0) - dx.col(1);
        }
        else
        {
            edges.col(0)  = x.col(1) - x.col(0);
            edges.col(1)  = x.col(2) - x.col(3);
            dedges.col(0) = dx.col(1) - dx.col(0);
            dedges.col(1) = dx.col(2) - dx.col(3);
            v             = x.col(2) - x.col(0);
            dv            = dx.col(2) - dx.col(0);
        }
        const Matrix2x2 D = edges.transpose() * edges;
        const Matrix2x2 dD = dedges.transpose() * edges + edges.transpose() * dedges;
        const Matrix2x2 inverse    = cuda_tool::eigen::inverse(D);
        const Vector2   coordinate = inverse * edges.transpose() * v;
        const Vector2   dcoordinate =
            inverse * (dedges.transpose() * v + edges.transpose() * dv - dD * coordinate);
        if constexpr(K == Kind::PT)
        {
            weights << 1, coordinate.sum() - 1, -coordinate(0), -coordinate(1);
            differential << 0, dcoordinate.sum(), -dcoordinate(0), -dcoordinate(1);
        }
        else
        {
            weights << 1 - coordinate(0), coordinate(0), coordinate(1) - 1,
                -coordinate(1);
            differential << -dcoordinate(0), dcoordinate(0), dcoordinate(1),
                -dcoordinate(1);
        }
    }
}

__device__ inline void slip_force_differential(const Vector3& slip,
                                               const Vector3& dslip,
                                               Float          epsilon,
                                               Vector3&       force,
                                               Vector3&       differential)
{
    UIPC_KERNEL_ASSERT(epsilon > 0, "Friction smoothing length must be positive");
    const Float length = slip.norm();
    Float       factor;
    Float       derivative = 0;
    if(length > epsilon)
    {
        factor     = 1 / length;
        derivative = -1 / (length * length);
    }
    else
    {
        factor     = (2 * epsilon - length) / (epsilon * epsilon);
        derivative = -1 / (epsilon * epsilon);
    }
    force        = factor * slip;
    differential = factor * dslip;
    if(length > 0)
        differential += (derivative * slip.dot(dslip) / length) * slip;
}

// One previous-position coordinate supplies one column product C^T * adjoint.
// No contact derivative matrix is formed. The contact type is held fixed.
template <Kind K>
__device__ Float history_product(const Matrix<Float, 3, VertexCount<K>>& current,
                                 const Matrix<Float, 3, VertexCount<K>>& previous,
                                 const Matrix<Float, 3, VertexCount<K>>& mapped_adjoint,
                                 int   column,
                                 Float kappa,
                                 Float mu,
                                 Float d_hat,
                                 Float thickness,
                                 Float epsilon)
{
    constexpr int       N             = VertexCount<K>;
    Matrix<Float, 3, N> direction     = Matrix<Float, 3, N>::Zero();
    direction(column % 3, column / 3) = 1;
    Vector<Float, N> weights, dweights;
    weights_and_differential<K>(previous, direction, weights, dweights);
    const Vector3 gap      = previous * weights;
    const Vector3 dgap     = direction * weights + previous * dweights;
    const Float   distance = gap.norm();
    UIPC_KERNEL_ASSERT(distance > 0, "Friction contact has zero distance");
    const Vector3 normal   = gap / distance;
    const Vector3 dnormal  = (dgap - normal * normal.dot(dgap)) / distance;
    const Vector3 relative = (current - previous) * weights;
    const Vector3 drelative = (current - previous) * dweights - direction * weights;
    const Vector3 slip  = relative - normal * normal.dot(relative);
    const Vector3 dslip = drelative - dnormal * normal.dot(relative)
                          - normal * (dnormal.dot(relative) + normal.dot(drelative));
    Vector3 force, dforce;
    slip_force_differential(slip, dslip, epsilon, force, dforce);
    namespace IPC = sym::codim_ipc_contact;
    const Float normal_force =
        IPC::normal_force(kappa, d_hat, thickness, gap.squaredNorm());
    const Float dnormal_force =
        IPC::d_normal_force_dD(kappa, d_hat, thickness, gap.squaredNorm()) * 2
        * gap.dot(dgap);
    Float result = 0;
    for(int vertex = 0; vertex < N; ++vertex)
    {
        const Vector3 gradient =
            mu
            * ((dnormal_force * weights(vertex) + normal_force * dweights(vertex)) * force
               + normal_force * weights(vertex) * dforce);
        result += mapped_adjoint.col(vertex).dot(gradient);
    }
    return result;
}

__device__ inline Float plane_history_product(const Vector3& current,
                                              const Vector3& previous,
                                              const Vector3& mapped_adjoint,
                                              const Vector3& plane_position,
                                              const Vector3& plane_normal,
                                              int            axis,
                                              Float          kappa,
                                              Float          mu,
                                              Float          d_hat,
                                              Float          thickness,
                                              Float          epsilon)
{
    const Float   gap      = plane_normal.dot(previous - plane_position);
    const Vector3 relative = current - previous;
    const Vector3 slip = relative - plane_normal * plane_normal.dot(relative);
    Vector3       direction = Vector3::Zero();
    direction(axis)         = -1;
    const Vector3 dslip = direction - plane_normal * plane_normal.dot(direction);
    Vector3 force, dforce;
    slip_force_differential(slip, dslip, epsilon, force, dforce);
    namespace IPC = sym::codim_ipc_contact;
    const Float normal_force = IPC::normal_force(kappa, d_hat, thickness, gap * gap);
    const Float dnormal_force = IPC::d_normal_force_dD(kappa, d_hat, thickness, gap * gap)
                                * 2 * gap * plane_normal(axis);
    return mapped_adjoint.dot(mu * (dnormal_force * force + normal_force * dforce));
}
}  // namespace uipc::backend::cuda::friction_diff
