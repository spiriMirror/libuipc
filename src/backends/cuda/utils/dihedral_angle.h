#pragma once
#include <type_define.h>
#include <Eigen/Geometry>

// ref: https://github.com/ipc-sim/Codim-IPC/blob/main/Library/Math/DIHEDRAL_ANGLE.h
namespace uipc::backend::cuda
{
/**
 * @brief Compute the dihedral angle between two planes defined by four points.
 * 
 * Mid-Edge: V1-V2
 * Opposite Points: V0, V3
 */
template <typename T>
UIPC_GENERIC void dihedral_angle(const Eigen::Matrix<T, 3, 1>& v0,
                                 const Eigen::Matrix<T, 3, 1>& v1,
                                 const Eigen::Matrix<T, 3, 1>& v2,
                                 const Eigen::Matrix<T, 3, 1>& v3,
                                 T&                            DA)
{
    const Eigen::Matrix<T, 3, 1> n1 = (v1 - v0).cross(v2 - v0);
    const Eigen::Matrix<T, 3, 1> n2 = (v2 - v3).cross(v1 - v3);
    DA                              = std::acos(std::max(
        T(-1), std::min(T(1), n1.dot(n2) / std::sqrt(n1.squaredNorm() * n2.squaredNorm()))));
    if(n2.cross(n1).dot(v1 - v2) < 0)
    {
        DA = -DA;
    }
}

namespace detail
{
    // here we map our v order to rusmas' in this function for implementation convenience
    template <typename T>
    UIPC_GENERIC void dihedral_angle_gradient(const Eigen::Matrix<T, 3, 1>& v2,  // input: V0
                                              const Eigen::Matrix<T, 3, 1>& v0,  // input: V1
                                              const Eigen::Matrix<T, 3, 1>& v1,  // input: V2
                                              const Eigen::Matrix<T, 3, 1>& v3,  // input: V3
                                              Eigen::Matrix<T, 12, 1>& grad)
    {
        Eigen::Matrix<T, 3, 1> e0 = v1 - v0;
        Eigen::Matrix<T, 3, 1> e1 = v2 - v0;
        Eigen::Matrix<T, 3, 1> e2 = v3 - v0;
        Eigen::Matrix<T, 3, 1> e3 = v2 - v1;
        Eigen::Matrix<T, 3, 1> e4 = v3 - v1;
        Eigen::Matrix<T, 3, 1> n1 = e0.cross(e1);
        Eigen::Matrix<T, 3, 1> n2 = e2.cross(e0);

        T n1SqNorm = n1.squaredNorm();
        T n2SqNorm = n2.squaredNorm();
        T e0norm   = e0.norm();

        // fill in gradient in order with g2, g0, g1, g3 in rusmas' doc
        grad.template segment<3>(0) = -e0norm / n1SqNorm * n1;
        grad.template segment<3>(3) = -e0.dot(e3) / (e0norm * n1SqNorm) * n1
                                      - e0.dot(e4) / (e0norm * n2SqNorm) * n2;
        grad.template segment<3>(6) = e0.dot(e1) / (e0norm * n1SqNorm) * n1
                                      + e0.dot(e2) / (e0norm * n2SqNorm) * n2;
        grad.template segment<3>(9) = -e0norm / n2SqNorm * n2;
    }


    template <typename T>
    UIPC_GENERIC void compute_m_hat(const Eigen::Matrix<T, 3, 1>& xp,
                                    const Eigen::Matrix<T, 3, 1>& xe0,
                                    const Eigen::Matrix<T, 3, 1>& xe1,
                                    Eigen::Matrix<T, 3, 1>&       mHat)
    {
        Eigen::Matrix<T, 3, 1> e = xe1 - xe0;
        mHat = (xe0 + (xp - xe0).dot(e) / e.squaredNorm() * e - xp).normalized();
    }

    // here we map our v order to rusmas' in this function for implementation convenience
    template <typename T>
    UIPC_GENERIC void dihedral_angle_hessian(const Eigen::Matrix<T, 3, 1>& v2,  // input: V0
                                             const Eigen::Matrix<T, 3, 1>& v0,  // input: V1
                                             const Eigen::Matrix<T, 3, 1>& v1,  // input: V2
                                             const Eigen::Matrix<T, 3, 1>& v3,  // input: V3
                                             Eigen::Matrix<T, 12, 12>& Hess)
    {
        Eigen::Matrix<T, 3, 1> e[5] = {v1 - v0, v2 - v0, v3 - v0, v2 - v1, v3 - v1};
        T norm_e[5] = {
            e[0].norm(),
            e[1].norm(),
            e[2].norm(),
            e[3].norm(),
            e[4].norm(),
        };

        Eigen::Matrix<T, 3, 1> n1     = e[0].cross(e[1]);
        Eigen::Matrix<T, 3, 1> n2     = e[2].cross(e[0]);
        T                      n1norm = n1.norm();
        T                      n2norm = n2.norm();

        Eigen::Matrix<T, 3, 1> mHat1, mHat2, mHat3, mHat4, mHat01, mHat02;
        compute_m_hat(v1, v0, v2, mHat1);
        compute_m_hat(v1, v0, v3, mHat2);
        compute_m_hat(v0, v1, v2, mHat3);
        compute_m_hat(v0, v1, v3, mHat4);
        compute_m_hat(v2, v0, v1, mHat01);
        compute_m_hat(v3, v0, v1, mHat02);

        T cosalpha1, cosalpha2, cosalpha3, cosalpha4;
        cosalpha1 = e[0].dot(e[1]) / (norm_e[0] * norm_e[1]);
        cosalpha2 = e[0].dot(e[2]) / (norm_e[0] * norm_e[2]);
        cosalpha3 = -e[0].dot(e[3]) / (norm_e[0] * norm_e[3]);
        cosalpha4 = -e[0].dot(e[4]) / (norm_e[0] * norm_e[4]);

        T h1, h2, h3, h4, h01, h02;
        h1  = n1norm / norm_e[1];
        h2  = n2norm / norm_e[2];
        h3  = n1norm / norm_e[3];
        h4  = n2norm / norm_e[4];
        h01 = n1norm / norm_e[0];
        h02 = n2norm / norm_e[0];

        //TODO: can extract to functions
        Eigen::Matrix<T, 3, 3> N1_01 = n1 * (mHat01.transpose() / (h01 * h01 * n1norm));
        Eigen::Matrix<T, 3, 3> N1_3 = n1 * (mHat3.transpose() / (h01 * h3 * n1norm));
        Eigen::Matrix<T, 3, 3> N1_1 = n1 * (mHat1.transpose() / (h01 * h1 * n1norm));
        Eigen::Matrix<T, 3, 3> N2_4 = n2 * (mHat4.transpose() / (h02 * h4 * n2norm));
        Eigen::Matrix<T, 3, 3> N2_2 = n2 * (mHat2.transpose() / (h02 * h2 * n2norm));
        Eigen::Matrix<T, 3, 3> N2_02 = n2 * (mHat02.transpose() / (h02 * h02 * n2norm));
        Eigen::Matrix<T, 3, 3> M3_01_1 =
            (cosalpha3 / (h3 * h01 * n1norm) * mHat01) * n1.transpose();
        Eigen::Matrix<T, 3, 3> M1_01_1 =
            (cosalpha1 / (h1 * h01 * n1norm) * mHat01) * n1.transpose();
        Eigen::Matrix<T, 3, 3> M1_1_1 =
            (cosalpha1 / (h1 * h1 * n1norm) * mHat1) * n1.transpose();
        Eigen::Matrix<T, 3, 3> M3_3_1 =
            (cosalpha3 / (h3 * h3 * n1norm) * mHat3) * n1.transpose();
        Eigen::Matrix<T, 3, 3> M3_1_1 =
            (cosalpha3 / (h3 * h1 * n1norm) * mHat1) * n1.transpose();
        Eigen::Matrix<T, 3, 3> M1_3_1 =
            (cosalpha1 / (h1 * h3 * n1norm) * mHat3) * n1.transpose();
        Eigen::Matrix<T, 3, 3> M4_02_2 =
            (cosalpha4 / (h4 * h02 * n2norm) * mHat02) * n2.transpose();
        Eigen::Matrix<T, 3, 3> M2_02_2 =
            (cosalpha2 / (h2 * h02 * n2norm) * mHat02) * n2.transpose();
        Eigen::Matrix<T, 3, 3> M4_4_2 =
            (cosalpha4 / (h4 * h4 * n2norm) * mHat4) * n2.transpose();
        Eigen::Matrix<T, 3, 3> M2_4_2 =
            (cosalpha2 / (h2 * h4 * n2norm) * mHat4) * n2.transpose();
        Eigen::Matrix<T, 3, 3> M4_2_2 =
            (cosalpha4 / (h4 * h2 * n2norm) * mHat2) * n2.transpose();
        Eigen::Matrix<T, 3, 3> M2_2_2 =
            (cosalpha2 / (h2 * h2 * n2norm) * mHat2) * n2.transpose();
        Eigen::Matrix<T, 3, 3> B1 =
            n1 * (mHat01.transpose() / (norm_e[0] * norm_e[0] * n1norm));
        Eigen::Matrix<T, 3, 3> B2 =
            n2 * (mHat02.transpose() / (norm_e[0] * norm_e[0] * n2norm));

        // fill in Hessiann in order with g2, g0, g1, g3 in rusmus' doc
        Hess.template block<3, 3>(0, 0) = -(N1_01 + N1_01.transpose());
        Hess.template block<3, 3>(3, 0) = M3_01_1 - N1_3;
        Hess.template block<3, 3>(0, 3) = Hess.template block<3, 3>(3, 0).transpose();
        Hess.template block<3, 3>(6, 0) = M1_01_1 - N1_1;
        Hess.template block<3, 3>(0, 6) = Hess.template block<3, 3>(6, 0).transpose();
        Hess.template block<3, 3>(0, 9).setZero();
        Hess.template block<3, 3>(9, 0).setZero();

        Hess.template block<3, 3>(3, 3) =
            M3_3_1 + M3_3_1.transpose() - B1 + M4_4_2 + M4_4_2.transpose() - B2;
        Hess.template block<3, 3>(3, 6) =
            M3_1_1 + M1_3_1.transpose() + B1 + M4_2_2 + M2_4_2.transpose() + B2;
        Hess.template block<3, 3>(6, 3) = Hess.template block<3, 3>(3, 6).transpose();
        Hess.template block<3, 3>(3, 9) = M4_02_2 - N2_4;
        Hess.template block<3, 3>(9, 3) = Hess.template block<3, 3>(3, 9).transpose();

        Hess.template block<3, 3>(6, 6) =
            M1_1_1 + M1_1_1.transpose() - B1 + M2_2_2 + M2_2_2.transpose() - B2;
        Hess.template block<3, 3>(6, 9) = M2_02_2 - N2_2;
        Hess.template block<3, 3>(9, 6) = Hess.template block<3, 3>(6, 9).transpose();

        Hess.template block<3, 3>(9, 9) = -(N2_02 + N2_02.transpose());
    }
}  // namespace detail

/**
 * @brief Compute the gradient of the dihedral angle between two planes defined by four points.
 * 
 * Mid-Edge: V1-V2
 * Opposite Points: V0, V3
 */
template <typename T>
UIPC_GENERIC void dihedral_angle_gradient(const Eigen::Matrix<T, 3, 1>& v0,
                                          const Eigen::Matrix<T, 3, 1>& v1,
                                          const Eigen::Matrix<T, 3, 1>& v2,
                                          const Eigen::Matrix<T, 3, 1>& v3,
                                          Eigen::Matrix<T, 12, 1>&      grad)
{
    detail::dihedral_angle_gradient(v0, v1, v2, v3, grad);
}


template <typename T>
UIPC_GENERIC void dihedral_angle_hessian(const Eigen::Matrix<T, 3, 1>& v0,
                                         const Eigen::Matrix<T, 3, 1>& v1,
                                         const Eigen::Matrix<T, 3, 1>& v2,
                                         const Eigen::Matrix<T, 3, 1>& v3,
                                         Eigen::Matrix<T, 12, 12>&     Hess)
{
    detail::dihedral_angle_hessian(v0, v1, v2, v3, Hess);
}

// Fused dihedral angle, gradient, and Hessian combination written directly into
// a caller-provided 12x12 workspace H (e.g. FixedBankSoAMap in shared memory):
//   H = w_gg * (dtheta * dtheta^T) + w_h * d2theta
// Avoids recomputing edge vectors/normals, avoids 6 separate compute_m_hat
// normalizations (using exact orthogonal cross products), and avoids stack
// allocation of 20 temporary 3x3 matrices and a 12x12 ddthetaddx matrix.
template <typename T, typename Hessian, typename ScalarDerivFn>
UIPC_GENERIC void dihedral_angle_fused_energy_derivatives(
    const Eigen::Matrix<T, 3, 1>& v2,  // input: V0
    const Eigen::Matrix<T, 3, 1>& v0,  // input: V1
    const Eigen::Matrix<T, 3, 1>& v1,  // input: V2
    const Eigen::Matrix<T, 3, 1>& v3,  // input: V3
    Eigen::Matrix<T, 12, 1>&      G,
    Hessian&                      H,
    ScalarDerivFn&&               scalar_derivs)
{
    using V3 = Eigen::Matrix<T, 3, 1>;
    using M3 = Eigen::Matrix<T, 3, 3>;

    const V3 e0 = v1 - v0;
    const V3 e1 = v2 - v0;
    const V3 e2 = v3 - v0;
    const V3 e3 = v2 - v1;
    const V3 e4 = v3 - v1;

    const T ne0    = e0.norm();
    const T ne1    = e1.norm();
    const T ne2    = e2.norm();
    const T ne3    = e3.norm();
    const T ne4    = e4.norm();
    const T inv_e0 = T(1) / ne0;
    const T inv_e1 = T(1) / ne1;
    const T inv_e2 = T(1) / ne2;
    const T inv_e3 = T(1) / ne3;
    const T inv_e4 = T(1) / ne4;

    const V3 n1     = e0.cross(e1);
    const V3 n2     = e2.cross(e0);
    const T  n1norm = n1.norm();
    const T  n2norm = n2.norm();
    const T  inv_n1 = T(1) / n1norm;
    const T  inv_n2 = T(1) / n2norm;
    const V3 n1h    = n1 * inv_n1;
    const V3 n2h    = n2 * inv_n2;

    T theta = std::acos(std::max(T(-1), std::min(T(1), n1h.dot(n2h))));
    if(n2h.cross(n1h).dot(-e0) < T(0))
        theta = -theta;

    T dEdtheta;
    T ddEddtheta;
    scalar_derivs(theta, dEdtheta, ddEddtheta);

    const T e0_e1 = e0.dot(e1);
    const T e0_e2 = e0.dot(e2);
    const T e0_e3 = e0.dot(e3);
    const T e0_e4 = e0.dot(e4);

    const T  inv_h01 = ne0 * inv_n1;
    const T  inv_h02 = ne0 * inv_n2;
    const V3 g0      = -inv_h01 * n1h;
    const V3 g1 = (-e0_e3 * inv_e0 * inv_n1) * n1h + (-e0_e4 * inv_e0 * inv_n2) * n2h;
    const V3 g2 = (e0_e1 * inv_e0 * inv_n1) * n1h + (e0_e2 * inv_e0 * inv_n2) * n2h;
    const V3 g3 = -inv_h02 * n2h;

    G.template segment<3>(0) = dEdtheta * g0;
    G.template segment<3>(3) = dEdtheta * g1;
    G.template segment<3>(6) = dEdtheta * g2;
    G.template segment<3>(9) = dEdtheta * g3;

    const V3 m1  = n1h.cross(e1) * inv_e1;
    const V3 m2  = e2.cross(n2h) * inv_e2;
    const V3 m3  = e3.cross(n1h) * inv_e3;
    const V3 m4  = n2h.cross(e4) * inv_e4;
    const V3 m01 = e0.cross(n1h) * inv_e0;
    const V3 m02 = n2h.cross(e0) * inv_e0;

    const T c1 = e0_e1 * inv_e0 * inv_e1;
    const T c2 = e0_e2 * inv_e0 * inv_e2;
    const T c3 = -e0_e3 * inv_e0 * inv_e3;
    const T c4 = -e0_e4 * inv_e0 * inv_e4;

    const T inv_h1    = ne1 * inv_n1;
    const T inv_h2    = ne2 * inv_n2;
    const T inv_h3    = ne3 * inv_n1;
    const T inv_h4    = ne4 * inv_n2;
    const T inv_e0_sq = inv_e0 * inv_e0;

    auto write_sym_diag = [&](int bi, const M3& B)
    {
        const int base = 3 * bi;
#pragma unroll
        for(int r = 0; r < 3; ++r)
#pragma unroll
            for(int c = 0; c < 3; ++c)
                H(base + r, base + c) = B(r, c);
    };

    auto write_sym_pair = [&](int bi, int bj, const M3& B_ij)
    {
        const int rbase = 3 * bi;
        const int cbase = 3 * bj;
#pragma unroll
        for(int r = 0; r < 3; ++r)
#pragma unroll
            for(int c = 0; c < 3; ++c)
            {
                const T val             = B_ij(r, c);
                H(rbase + r, cbase + c) = val;
                H(cbase + c, rbase + r) = val;
            }
    };

    // Block (0, 0)
    {
        const V3 u00 = (dEdtheta * inv_h01 * inv_h01) * m01;
        const M3 B00 = (ddEddtheta * g0) * g0.transpose()
                       - (n1h * u00.transpose() + u00 * n1h.transpose());
        write_sym_diag(0, B00);
    }

    // Block (1, 0) and (0, 1)
    {
        const V3 u10 = (dEdtheta * c3 * inv_h3 * inv_h01) * m01;
        const V3 v10 = (dEdtheta * inv_h01 * inv_h3) * m3;
        const M3 B10 = (ddEddtheta * g1) * g0.transpose()
                       + u10 * n1h.transpose() - n1h * v10.transpose();
        write_sym_pair(1, 0, B10);
    }

    // Block (2, 0) and (0, 2)
    {
        const V3 u20 = (dEdtheta * c1 * inv_h1 * inv_h01) * m01;
        const V3 v20 = (dEdtheta * inv_h01 * inv_h1) * m1;
        const M3 B20 = (ddEddtheta * g2) * g0.transpose()
                       + u20 * n1h.transpose() - n1h * v20.transpose();
        write_sym_pair(2, 0, B20);
    }

    // Block (3, 0) and (0, 3): ddthetaddx(3,0) == 0
    {
        const M3 B30 = (ddEddtheta * g3) * g0.transpose();
        write_sym_pair(3, 0, B30);
    }

    // Block (1, 1)
    {
        const V3 u11_1 = (dEdtheta * c3 * inv_h3 * inv_h3) * m3;
        const V3 w11_1 = u11_1 - (dEdtheta * inv_e0_sq) * m01;
        const V3 u11_2 = (dEdtheta * c4 * inv_h4 * inv_h4) * m4;
        const V3 w11_2 = u11_2 - (dEdtheta * inv_e0_sq) * m02;
        const M3 B11   = (ddEddtheta * g1) * g1.transpose()
                       + u11_1 * n1h.transpose() + n1h * w11_1.transpose()
                       + u11_2 * n2h.transpose() + n2h * w11_2.transpose();
        write_sym_diag(1, B11);
    }

    // Block (1, 2) and (2, 1)
    {
        const V3 u12_1 = (dEdtheta * c3 * inv_h3 * inv_h1) * m1;
        const V3 w12_1 =
            (dEdtheta * c1 * inv_h1 * inv_h3) * m3 + (dEdtheta * inv_e0_sq) * m01;
        const V3 u12_2 = (dEdtheta * c4 * inv_h4 * inv_h2) * m2;
        const V3 w12_2 =
            (dEdtheta * c2 * inv_h2 * inv_h4) * m4 + (dEdtheta * inv_e0_sq) * m02;
        const M3 B12 = (ddEddtheta * g1) * g2.transpose()
                       + u12_1 * n1h.transpose() + n1h * w12_1.transpose()
                       + u12_2 * n2h.transpose() + n2h * w12_2.transpose();
        write_sym_pair(1, 2, B12);
    }

    // Block (1, 3) and (3, 1)
    {
        const V3 u13 = (dEdtheta * c4 * inv_h4 * inv_h02) * m02;
        const V3 v13 = (dEdtheta * inv_h02 * inv_h4) * m4;
        const M3 B13 = (ddEddtheta * g1) * g3.transpose()
                       + u13 * n2h.transpose() - n2h * v13.transpose();
        write_sym_pair(1, 3, B13);
    }

    // Block (2, 2)
    {
        const V3 u22_1 = (dEdtheta * c1 * inv_h1 * inv_h1) * m1;
        const V3 w22_1 = u22_1 - (dEdtheta * inv_e0_sq) * m01;
        const V3 u22_2 = (dEdtheta * c2 * inv_h2 * inv_h2) * m2;
        const V3 w22_2 = u22_2 - (dEdtheta * inv_e0_sq) * m02;
        const M3 B22   = (ddEddtheta * g2) * g2.transpose()
                       + u22_1 * n1h.transpose() + n1h * w22_1.transpose()
                       + u22_2 * n2h.transpose() + n2h * w22_2.transpose();
        write_sym_diag(2, B22);
    }

    // Block (2, 3) and (3, 2)
    {
        const V3 u23 = (dEdtheta * c2 * inv_h2 * inv_h02) * m02;
        const V3 v23 = (dEdtheta * inv_h02 * inv_h2) * m2;
        const M3 B23 = (ddEddtheta * g2) * g3.transpose()
                       + u23 * n2h.transpose() - n2h * v23.transpose();
        write_sym_pair(2, 3, B23);
    }

    // Block (3, 3)
    {
        const V3 u33 = (dEdtheta * inv_h02 * inv_h02) * m02;
        const M3 B33 = (ddEddtheta * g3) * g3.transpose()
                       - (n2h * u33.transpose() + u33 * n2h.transpose());
        write_sym_diag(3, B33);
    }
}

// Same fused dihedral derivative computation, emitting the 10 upper 3x3 blocks
// via callbacks (diag_fn(u, B_uu), offdiag_fn(u, v, B_uv)) so callers can
// accumulate directly into a compact 9x9 translation-free shared workspace.
template <typename T, typename ScalarDerivFn, typename DiagFn, typename OffDiagFn>
UIPC_GENERIC void dihedral_angle_fused_energy_blocks(const Eigen::Matrix<T, 3, 1>& v2,  // input: V0
                                                     const Eigen::Matrix<T, 3, 1>& v0,  // input: V1
                                                     const Eigen::Matrix<T, 3, 1>& v1,  // input: V2
                                                     const Eigen::Matrix<T, 3, 1>& v3,  // input: V3
                                                     Eigen::Matrix<T, 12, 1>& G,
                                                     ScalarDerivFn&& scalar_derivs,
                                                     DiagFn&&    emit_diag,
                                                     OffDiagFn&& emit_offdiag)
{
    using V3 = Eigen::Matrix<T, 3, 1>;
    using M3 = Eigen::Matrix<T, 3, 3>;

    const V3 e0 = v1 - v0;
    const V3 e1 = v2 - v0;
    const V3 e2 = v3 - v0;
    const V3 e3 = v2 - v1;
    const V3 e4 = v3 - v1;

    const T ne0    = e0.norm();
    const T ne1    = e1.norm();
    const T ne2    = e2.norm();
    const T ne3    = e3.norm();
    const T ne4    = e4.norm();
    const T inv_e0 = T(1) / ne0;
    const T inv_e1 = T(1) / ne1;
    const T inv_e2 = T(1) / ne2;
    const T inv_e3 = T(1) / ne3;
    const T inv_e4 = T(1) / ne4;

    const V3 n1     = e0.cross(e1);
    const V3 n2     = e2.cross(e0);
    const T  n1norm = n1.norm();
    const T  n2norm = n2.norm();
    const T  inv_n1 = T(1) / n1norm;
    const T  inv_n2 = T(1) / n2norm;
    const V3 n1h    = n1 * inv_n1;
    const V3 n2h    = n2 * inv_n2;

    T theta = std::acos(std::max(T(-1), std::min(T(1), n1h.dot(n2h))));
    if(n2h.cross(n1h).dot(-e0) < T(0))
        theta = -theta;

    T dEdtheta;
    T ddEddtheta;
    scalar_derivs(theta, dEdtheta, ddEddtheta);

    const T e0_e1 = e0.dot(e1);
    const T e0_e2 = e0.dot(e2);
    const T e0_e3 = e0.dot(e3);
    const T e0_e4 = e0.dot(e4);

    const T  inv_h01 = ne0 * inv_n1;
    const T  inv_h02 = ne0 * inv_n2;
    const V3 g0      = -inv_h01 * n1h;
    const V3 g1 = (-e0_e3 * inv_e0 * inv_n1) * n1h + (-e0_e4 * inv_e0 * inv_n2) * n2h;
    const V3 g2 = (e0_e1 * inv_e0 * inv_n1) * n1h + (e0_e2 * inv_e0 * inv_n2) * n2h;
    const V3 g3 = -inv_h02 * n2h;

    G.template segment<3>(0) = dEdtheta * g0;
    G.template segment<3>(3) = dEdtheta * g1;
    G.template segment<3>(6) = dEdtheta * g2;
    G.template segment<3>(9) = dEdtheta * g3;

    const V3 m1  = n1h.cross(e1) * inv_e1;
    const V3 m2  = e2.cross(n2h) * inv_e2;
    const V3 m3  = e3.cross(n1h) * inv_e3;
    const V3 m4  = n2h.cross(e4) * inv_e4;
    const V3 m01 = e0.cross(n1h) * inv_e0;
    const V3 m02 = n2h.cross(e0) * inv_e0;

    const T c1 = e0_e1 * inv_e0 * inv_e1;
    const T c2 = e0_e2 * inv_e0 * inv_e2;
    const T c3 = -e0_e3 * inv_e0 * inv_e3;
    const T c4 = -e0_e4 * inv_e0 * inv_e4;

    const T inv_h1    = ne1 * inv_n1;
    const T inv_h2    = ne2 * inv_n2;
    const T inv_h3    = ne3 * inv_n1;
    const T inv_h4    = ne4 * inv_n2;
    const T inv_e0_sq = inv_e0 * inv_e0;

    // Block (0, 0)
    {
        const V3 u00 = (dEdtheta * inv_h01 * inv_h01) * m01;
        emit_diag(0,
                  (ddEddtheta * g0) * g0.transpose()
                      - (n1h * u00.transpose() + u00 * n1h.transpose()));
    }
    // Block (1, 0)
    {
        const V3 u10 = (dEdtheta * c3 * inv_h3 * inv_h01) * m01;
        const V3 v10 = (dEdtheta * inv_h01 * inv_h3) * m3;
        emit_offdiag(1,
                     0,
                     (ddEddtheta * g1) * g0.transpose() + u10 * n1h.transpose()
                         - n1h * v10.transpose());
    }
    // Block (2, 0)
    {
        const V3 u20 = (dEdtheta * c1 * inv_h1 * inv_h01) * m01;
        const V3 v20 = (dEdtheta * inv_h01 * inv_h1) * m1;
        emit_offdiag(2,
                     0,
                     (ddEddtheta * g2) * g0.transpose() + u20 * n1h.transpose()
                         - n1h * v20.transpose());
    }
    // Block (3, 0)
    emit_offdiag(3, 0, (ddEddtheta * g3) * g0.transpose());

    // Block (1, 1)
    {
        const V3 u11_1 = (dEdtheta * c3 * inv_h3 * inv_h3) * m3;
        const V3 w11_1 = u11_1 - (dEdtheta * inv_e0_sq) * m01;
        const V3 u11_2 = (dEdtheta * c4 * inv_h4 * inv_h4) * m4;
        const V3 w11_2 = u11_2 - (dEdtheta * inv_e0_sq) * m02;
        emit_diag(1,
                  (ddEddtheta * g1) * g1.transpose() + u11_1 * n1h.transpose()
                      + n1h * w11_1.transpose() + u11_2 * n2h.transpose()
                      + n2h * w11_2.transpose());
    }
    // Block (1, 2)
    {
        const V3 u12_1 = (dEdtheta * c3 * inv_h3 * inv_h1) * m1;
        const V3 w12_1 =
            (dEdtheta * c1 * inv_h1 * inv_h3) * m3 + (dEdtheta * inv_e0_sq) * m01;
        const V3 u12_2 = (dEdtheta * c4 * inv_h4 * inv_h2) * m2;
        const V3 w12_2 =
            (dEdtheta * c2 * inv_h2 * inv_h4) * m4 + (dEdtheta * inv_e0_sq) * m02;
        emit_offdiag(1,
                     2,
                     (ddEddtheta * g1) * g2.transpose()
                         + u12_1 * n1h.transpose() + n1h * w12_1.transpose()
                         + u12_2 * n2h.transpose() + n2h * w12_2.transpose());
    }
    // Block (1, 3)
    {
        const V3 u13 = (dEdtheta * c4 * inv_h4 * inv_h02) * m02;
        const V3 v13 = (dEdtheta * inv_h02 * inv_h4) * m4;
        emit_offdiag(1,
                     3,
                     (ddEddtheta * g1) * g3.transpose() + u13 * n2h.transpose()
                         - n2h * v13.transpose());
    }
    // Block (2, 2)
    {
        const V3 u22_1 = (dEdtheta * c1 * inv_h1 * inv_h1) * m1;
        const V3 w22_1 = u22_1 - (dEdtheta * inv_e0_sq) * m01;
        const V3 u22_2 = (dEdtheta * c2 * inv_h2 * inv_h2) * m2;
        const V3 w22_2 = u22_2 - (dEdtheta * inv_e0_sq) * m02;
        emit_diag(2,
                  (ddEddtheta * g2) * g2.transpose() + u22_1 * n1h.transpose()
                      + n1h * w22_1.transpose() + u22_2 * n2h.transpose()
                      + n2h * w22_2.transpose());
    }
    // Block (2, 3)
    {
        const V3 u23 = (dEdtheta * c2 * inv_h2 * inv_h02) * m02;
        const V3 v23 = (dEdtheta * inv_h02 * inv_h2) * m2;
        emit_offdiag(2,
                     3,
                     (ddEddtheta * g2) * g3.transpose() + u23 * n2h.transpose()
                         - n2h * v23.transpose());
    }
    // Block (3, 3)
    {
        const V3 u33 = (dEdtheta * inv_h02 * inv_h02) * m02;
        emit_diag(3,
                  (ddEddtheta * g3) * g3.transpose()
                      - (n2h * u33.transpose() + u33 * n2h.transpose()));
    }
}
}  // namespace uipc::backend::cuda
