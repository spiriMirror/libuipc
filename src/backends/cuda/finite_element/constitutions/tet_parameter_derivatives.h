#pragma once
#include <finite_element/constitutions/stable_neo_hookean_3d_function.h>
#include <finite_element/fem_utils.h>
#include <cuda_tool/eigen.h>
#include <Eigen/Geometry>

namespace uipc::backend::cuda::tet_diff
{
UIPC_GENERIC UIPC_INLINE Matrix3x3 edges(const Vector12& positions)
{
    Matrix3x3 result;
    for(int i = 0; i < 3; ++i)
        result.col(i) = positions.segment<3>(3 * (i + 1)) - positions.segment<3>(0);
    return result;
}

UIPC_GENERIC UIPC_INLINE Matrix3x3 cofactor(const Matrix3x3& F)
{
    Matrix3x3 C;
    C.col(0) = F.col(1).cross(F.col(2));
    C.col(1) = F.col(2).cross(F.col(0));
    C.col(2) = F.col(0).cross(F.col(1));
    return C;
}

UIPC_GENERIC UIPC_INLINE Matrix3x3 stress_differential(const Matrix3x3& F,
                                                       const Matrix3x3& dF,
                                                       Float            mu,
                                                       Float            lambda)
{
    const Matrix3x3 C = cofactor(F);
    Matrix3x3       dC;
    for(int i = 0; i < 3; ++i)
    {
        const int j = (i + 1) % 3, k = (i + 2) % 3;
        dC.col(i) = dF.col(j).cross(F.col(k)) + F.col(j).cross(dF.col(k));
    }
    const Float dJ = (C.array() * dF.array()).sum();
    return mu * dF + lambda * dJ * C + (lambda * (F.determinant() - 1) - mu) * dC;
}

UIPC_GENERIC UIPC_INLINE Matrix9x9 exact_hessian(const Matrix3x3& F, Float mu, Float lambda)
{
    Matrix9x9 result;
    for(int col = 0; col < 9; ++col)
    {
        Matrix3x3 dF         = Matrix3x3::Zero();
        dF(col % 3, col / 3) = 1;
        const Matrix3x3 dP   = stress_differential(F, dF, mu, lambda);
        for(int row = 0; row < 9; ++row)
            result(row, col) = dP(row % 3, row / 3);
    }
    return result;
}

UIPC_GENERIC UIPC_INLINE Vector12 gradient(const Vector12& current,
                                           const Vector12& rest,
                                           Float           mu,
                                           Float           lambda)
{
    const Matrix3x3 D = edges(rest);
    const Matrix3x3 B = cuda_tool::eigen::inverse(D);
    const Float     V = std::abs(D.determinant()) / 6;
    const Matrix3x3 F = edges(current) * B;
    Matrix3x3       P;
    snk1::dEdF(P, mu, lambda, F);
    const auto shapes = fem::tetrahedron_shape_gradients(B);
    Vector12   result;
    for(int i = 0; i < 4; ++i)
        result.segment<3>(3 * i) = V * P * shapes.col(i);
    return result;
}

// Columns correspond to stored native lambda and mu, not E/nu.
UIPC_GENERIC UIPC_INLINE Matrix<Float, 12, 2> material_jacobian(const Vector12& current,
                                                                const Vector12& rest)
{
    const Matrix3x3      D      = edges(rest);
    const Matrix3x3      B      = cuda_tool::eigen::inverse(D);
    const Float          V      = std::abs(D.determinant()) / 6;
    const Matrix3x3      F      = edges(current) * B;
    const Matrix3x3      C      = cofactor(F);
    const auto           shapes = fem::tetrahedron_shape_gradients(B);
    Matrix<Float, 12, 2> result;
    for(int i = 0; i < 4; ++i)
    {
        result.block<3, 1>(3 * i, 0) = V * (F.determinant() - 1) * C * shapes.col(i);
        result.block<3, 1>(3 * i, 1) = V * (F - C) * shapes.col(i);
    }
    return result;
}

struct RestDerivative
{
    Vector12 gradient;
    Float    volume;
};

struct RestGeometryDerivative
{
    Matrix3x3 inverse;
    Matrix3x3 inverse_derivative;
    Matrix3x3 deformation;
    Matrix3x3 deformation_derivative;
    Float     volume;
    Float     volume_derivative;
};

UIPC_GENERIC UIPC_INLINE RestGeometryDerivative
rest_geometry_derivative(const Vector12& current, const Vector12& rest, int column)
{
    const Matrix3x3 D      = edges(rest);
    const Matrix3x3 B      = cuda_tool::eigen::inverse(D);
    const Float     V      = std::abs(D.determinant()) / 6;
    Matrix3x3       dD     = Matrix3x3::Zero();
    const int       vertex = column / 3, axis = column % 3;
    if(vertex == 0)
        dD.row(axis).setConstant(-1);
    else
        dD(axis, vertex - 1) = 1;
    const Matrix3x3 dB = -B * dD * B;
    const Matrix3x3 Ds = edges(current);
    return {B, dB, Ds * B, Ds * dB, V, V * (B * dD).trace()};
}

UIPC_GENERIC UIPC_INLINE RestDerivative map_rest_derivative(const RestGeometryDerivative& geometry,
                                                            const Matrix3x3& P,
                                                            const Matrix3x3& dP)
{
    const auto shapes = fem::tetrahedron_shape_gradients(geometry.inverse);
    const auto dshapes = fem::tetrahedron_shape_gradients(geometry.inverse_derivative);
    RestDerivative  result;
    result.volume = geometry.volume_derivative;
    const Float V = geometry.volume;
    for(int i = 0; i < 4; ++i)
        result.gradient.segment<3>(3 * i) =
            (result.volume * P + V * dP) * shapes.col(i) + V * P * dshapes.col(i);
    return result;
}

UIPC_GENERIC UIPC_INLINE RestDerivative rest_derivative(
    const Vector12& current, const Vector12& rest, Float mu, Float lambda, int column)
{
    const auto geometry = rest_geometry_derivative(current, rest, column);
    Matrix3x3  P;
    snk1::dEdF(P, mu, lambda, geometry.deformation);
    const Matrix3x3 dP =
        stress_differential(geometry.deformation, geometry.deformation_derivative, mu, lambda);
    return map_rest_derivative(geometry, P, dP);
}
}  // namespace uipc::backend::cuda::tet_diff
