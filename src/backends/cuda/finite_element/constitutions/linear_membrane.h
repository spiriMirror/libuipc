#pragma once
#include <type_define.h>

namespace uipc::backend::cuda::shell_diff::linear
{
using Matrix32 = Matrix<Float, 3, 2>;

// E: reference edges, D: current edges, W=(E^T E)^-1.
// S is the covariant small-strain tensor. This is a linear membrane,
// not a finite-rotation-invariant constitutive model.
inline UIPC_GENERIC Matrix2x2 strain(const Matrix32& E, const Matrix32& D)
{
    const Matrix2x2 ED = E.transpose() * D;
    const Matrix2x2 G  = E.transpose() * E;
    return Float{0.5} * (ED + ED.transpose()) - G;
}

inline UIPC_GENERIC Float
energy(const Matrix32& E, const Matrix2x2& W, const Matrix32& D, Float lambda, Float mu)
{
    const Matrix2x2 S     = strain(E, D);
    const Matrix2x2 WS    = W * S;
    const Matrix2x2 WSWS  = WS * WS;
    const Float     trace = WS.trace();
    return Float{0.5} * lambda * trace * trace + mu * WSWS.trace();
}

inline UIPC_GENERIC Matrix2x2 stress(const Matrix2x2& W, const Matrix2x2& S, Float lambda, Float mu)
{
    const Matrix2x2 WS  = W * S;
    const Matrix2x2 WSW = WS * W;
    return lambda * WS.trace() * W + 2 * mu * WSW;
}

inline UIPC_GENERIC Matrix32 gradient_edges(
    const Matrix32& E, const Matrix2x2& W, const Matrix32& D, Float lambda, Float mu)
{
    const Matrix2x2 A = stress(W, strain(E, D), lambda, mu);
    return E * A;
}

inline UIPC_GENERIC Matrix32 current_differential(
    const Matrix32& E, const Matrix2x2& W, const Matrix32& dD, Float lambda, Float mu)
{
    const Matrix2x2 EdD = E.transpose() * dD;
    const Matrix2x2 dS  = Float{0.5} * (EdD + EdD.transpose());
    const Matrix2x2 dA  = stress(W, dS, lambda, mu);
    return E * dA;
}

inline UIPC_GENERIC Matrix32 rest_differential(const Matrix32&  E,
                                               const Matrix2x2& W,
                                               const Matrix32&  D,
                                               const Matrix32&  dE,
                                               Float            lambda,
                                               Float            mu)
{
    const Matrix2x2 EdE  = E.transpose() * dE;
    const Matrix2x2 dG   = EdE + EdE.transpose();
    const Matrix2x2 dW   = -W * dG * W;
    const Matrix2x2 dED  = dE.transpose() * D;
    const Matrix2x2 dS   = Float{0.5} * (dED + dED.transpose()) - dG;
    const Matrix2x2 S    = strain(E, D);
    const Matrix2x2 WS   = W * S;
    const Matrix2x2 dWS  = dW * S + W * dS;
    const Matrix2x2 A    = stress(W, S, lambda, mu);
    const Matrix2x2 dWSW = dWS * W + WS * dW;
    const Matrix2x2 dA = lambda * (dWS.trace() * W + WS.trace() * dW) + 2 * mu * dWSW;
    return dE * A + E * dA;
}
}  // namespace uipc::backend::cuda::shell_diff::linear
