#pragma once
#include <type_define.h>
#include <cuda_tool/eigen.h>
#include <finite_element/constitutions/linear_membrane.h>
#include <finite_element/constitutions/neo_hookean_shell_2d_function.h>
#include <finite_element/constitutions/strain_limiting_baraff_witkin_shell_2d.h>

namespace uipc::backend::cuda::shell_diff
{
enum class Model
{
    NeoHookean,
    LinearElastic,
    StrainLimitingBaraffWitkin
};

using Matrix32 = Matrix<Float, 3, 2>;

inline UIPC_GENERIC Matrix32 edges(const Vector9& x)
{
    Matrix32 E;
    E.col(0) = x.segment<3>(3) - x.segment<3>(0);
    E.col(1) = x.segment<3>(6) - x.segment<3>(0);
    return E;
}

inline UIPC_GENERIC Vector9 scatter(const Matrix32& P)
{
    Vector9 g;
    g.segment<3>(0) = -P.col(0) - P.col(1);
    g.segment<3>(3) = P.col(0);
    g.segment<3>(6) = P.col(1);
    return g;
}

inline UIPC_GENERIC Vector9 area_gradient(const Vector9& rest)
{
    const auto    E = edges(rest);
    const Vector3 n = E.col(0).cross(E.col(1)).normalized();
    Matrix32      gradient;
    gradient.col(0) = Float{0.5} * E.col(1).cross(n);
    gradient.col(1) = Float{0.5} * n.cross(E.col(0));
    return scatter(gradient);
}

template <Model M>
inline UIPC_GENERIC Matrix2x2 inverse_rest_basis(const Vector9& rest)
{
    Matrix2x2 B;
    if constexpr(M != Model::StrainLimitingBaraffWitkin)
        B = edges(rest).transpose() * edges(rest);
    else
        B = sym::strainlimiting_baraff_witkin_shell_2d::Dm2x2(
            rest.segment<3>(0), rest.segment<3>(3), rest.segment<3>(6));
    return cuda_tool::eigen::inverse(B);
}

// Parameters: lambda/stretch-a, mu/shear, stretch-b, strain rate.
template <Model M>
inline UIPC_GENERIC Vector9 gradient_density(const Vector9& x,
                                             const Vector9& rest,
                                             const Vector4& parameters)
{
    const auto IB = inverse_rest_basis<M>(rest);
    if constexpr(M == Model::NeoHookean)
    {
        Vector9 g;
        sym::neo_hookean_shell_2d::dEdX(g, parameters(0), parameters(1), x, IB);
        return g;
    }
    else if constexpr(M == Model::LinearElastic)
    {
        return scatter(linear::gradient_edges(
            edges(rest), IB, edges(x), parameters(0), parameters(1)));
    }
    else
    {
        namespace BW     = sym::strainlimiting_baraff_witkin_shell_2d;
        const Matrix32 F = edges(x) * IB;
        Matrix32       P;
        BW::dEdF(P, F, Vector2{1, 0}, Vector2{0, 1}, parameters(0), parameters(2), parameters(1), parameters(3));
        return BW::dFdX(IB).transpose() * BW::flatten(P);
    }
}

template <Model M>
inline UIPC_GENERIC Float integration_scale(Float thickness, Float dt)
{
    // Match upstream: Neo-Hookean uses volume; BW stiffnesses include thickness.
    if constexpr(M != Model::StrainLimitingBaraffWitkin)
        return 2 * thickness * dt * dt;
    else
        return dt * dt;
}

inline UIPC_GENERIC Matrix9x9 linear_state_hessian(const Matrix32&  E,
                                                   const Matrix2x2& W,
                                                   Float            lambda,
                                                   Float            mu)
{
    Matrix9x9 H;
    for(int k = 0; k < 9; ++k)
    {
        Matrix32  dD     = Matrix32::Zero();
        const int vertex = k / 3;
        dD(k % 3, 0)     = vertex == 1 ? 1 : vertex == 0 ? -1 : 0;
        dD(k % 3, 1)     = vertex == 2 ? 1 : vertex == 0 ? -1 : 0;
        H.col(k) = scatter(linear::current_differential(E, W, dD, lambda, mu));
    }
    return H;
}

inline UIPC_GENERIC Matrix32 bw_stress_differential(const Matrix32& F,
                                                    const Matrix32& dF,
                                                    const Vector4&  parameters)
{
    Matrix32 dP;
    for(int column = 0; column < 2; ++column)
    {
        const Float length = F.col(column).norm();
        if(length <= Float{1e-6})
        {
            // Differentiate the native clamped-gradient branch, not an
            // unclamped constitutive formula at a collapsed current column.
            dP.col(column) = 2 * parameters(column == 0 ? 0 : 2)
                             * (1 - Float{1e6}) * dF.col(column);
            continue;
        }
        const Vector3 direction = F.col(column) / length;
        const Float   extension = length - 1;
        const Float   rate      = length > 1 ? parameters(3) : Float{0};
        const Float   stiffness = parameters(column == 0 ? 0 : 2);
        const Float   first  = 2 * extension + 3 * rate * extension * extension;
        const Float   second = 2 + 6 * rate * extension;
        const Float   dl     = direction.dot(dF.col(column));
        dP.col(column)       = stiffness
                         * (second * dl * direction
                            + (first / length) * (dF.col(column) - dl * direction));
    }
    const Float shear  = F.col(0).dot(F.col(1));
    const Float dshear = dF.col(0).dot(F.col(1)) + F.col(0).dot(dF.col(1));
    dP.col(0) += 2 * parameters(1) * (dshear * F.col(1) + shear * dF.col(1));
    dP.col(1) += 2 * parameters(1) * (dshear * F.col(0) + shear * dF.col(0));
    return dP;
}

inline UIPC_GENERIC Matrix6x6 bw_exact_stress_hessian(const Matrix32& F, const Vector4& parameters)
{
    Matrix6x6 H;
    for(int k = 0; k < 6; ++k)
    {
        Matrix32 direction      = Matrix32::Zero();
        direction(k % 3, k / 3) = 1;
        const Matrix32 column = bw_stress_differential(F, direction, parameters);
        H.col(k).head<3>() = column.col(0);
        H.col(k).tail<3>() = column.col(1);
    }
    return H;
}

template <Model M>
inline UIPC_GENERIC Matrix9x9 rest_jacobian(const Vector9& x,
                                            const Vector9& rest,
                                            const Vector4& parameters,
                                            Float          thickness,
                                            Float          dt)
{
    namespace BW        = sym::strainlimiting_baraff_witkin_shell_2d;
    const auto    E     = edges(rest);
    const auto    Ds    = edges(x);
    const auto    IB    = inverse_rest_basis<M>(rest);
    const Float   area  = Float{0.5} * E.col(0).cross(E.col(1)).norm();
    const Vector9 darea = area_gradient(rest);
    const Vector9 g     = gradient_density<M>(x, rest, parameters);
    Matrix9x9     result;

    Matrix<Float, 4, 9> dIB;
    Matrix32            P;
    Matrix32            dual_edges;
    if constexpr(M == Model::NeoHookean)
    {
        // Ds * (Ds^T Ds)^-1: use the same squared cross-product area
        // as the forward shell instead of subtracting nearly equal dot products.
        const Vector3 normal  = Ds.col(0).cross(Ds.col(1));
        const Float   inv_det = 1 / normal.squaredNorm();
        dual_edges.col(0)     = Ds.col(1).cross(normal) * inv_det;
        dual_edges.col(1)     = normal.cross(Ds.col(0)) * inv_det;
    }
    if constexpr(M == Model::StrainLimitingBaraffWitkin)
    {
        dIB = BW::Dm_inv_Jacobian_4x9(
            rest.segment<3>(0), rest.segment<3>(3), rest.segment<3>(6));
        const Matrix32 F = Ds * IB;
        BW::dEdF(P, F, Vector2{1, 0}, Vector2{0, 1}, parameters(0), parameters(2), parameters(1), parameters(3));
    }
    for(int k = 0; k < 9; ++k)
    {
        Vector9 dg;
        if constexpr(M == Model::NeoHookean)
        {
            Matrix32  dE          = Matrix32::Zero();
            const int vertex      = k / 3;
            dE(k % 3, 0)          = vertex == 1 ? 1 : vertex == 0 ? -1 : 0;
            dE(k % 3, 1)          = vertex == 2 ? 1 : vertex == 0 ? -1 : 0;
            const Matrix2x2 dB    = dE.transpose() * E + E.transpose() * dE;
            const Matrix2x2 dR    = -IB * dB * IB;
            const Float     dlogJ = -Float{0.5} * (IB * dB).trace();
            const Matrix32 dP = parameters(1) * Ds * dR + parameters(0) * dlogJ * dual_edges;
            dg = scatter(dP);
        }
        else if constexpr(M == Model::LinearElastic)
        {
            Matrix32  dE     = Matrix32::Zero();
            const int vertex = k / 3;
            dE(k % 3, 0)     = vertex == 1 ? 1 : vertex == 0 ? -1 : 0;
            dE(k % 3, 1)     = vertex == 2 ? 1 : vertex == 0 ? -1 : 0;
            dg = scatter(linear::rest_differential(E, IB, Ds, dE, parameters(0), parameters(1)));
        }
        else
        {
            Matrix2x2 dR;
            dR << dIB(0, k), dIB(2, k), dIB(1, k), dIB(3, k);
            const Matrix32 dF = Ds * dR;
            const Matrix32 dP = bw_stress_differential(Ds * IB, dF, parameters);
            dg                = BW::dFdX(dR).transpose() * BW::flatten(P)
                 + BW::dFdX(IB).transpose() * BW::flatten(dP);
        }
        result.col(k) = integration_scale<M>(thickness, dt) * (area * dg + darea(k) * g);
    }
    return result;
}
}  // namespace uipc::backend::cuda::shell_diff
