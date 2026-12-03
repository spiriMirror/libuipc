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

// Fused dihedral angle geometry intermediates so value+gradient and Hessian
// blocks share all edge/normal quantities with only 2 square roots and 4
// divisions (instead of 13 square roots and 24 divisions) and zero 12x12 spill.
template <typename T>
struct DihedralAngleGeom
{
    Eigen::Matrix<T, 3, 1> e0, e1, e2, e3, e4;
    Eigen::Matrix<T, 3, 1> n1, n2;
    T                      e0Sq, e0norm, inv_e0;
    T                      inv_n1Sq, inv_n2Sq;
    T                      d01, d02, d03, d04;
};

template <typename T>
UIPC_GENERIC void dihedral_angle_value_grad(const Eigen::Matrix<T, 3, 1>& x0,
                                            const Eigen::Matrix<T, 3, 1>& x1,
                                            const Eigen::Matrix<T, 3, 1>& x2,
                                            const Eigen::Matrix<T, 3, 1>& x3,
                                            T&                            theta,
                                            Eigen::Matrix<T, 12, 1>&      grad,
                                            DihedralAngleGeom<T>&         g)
{
    g.e0 = x2 - x1;
    g.e1 = x0 - x1;
    g.e2 = x3 - x1;
    g.e3 = x0 - x2;
    g.e4 = x3 - x2;

    g.n1 = g.e0.cross(g.e1);
    g.n2 = g.e2.cross(g.e0);

    const T n1Sq = g.n1.squaredNorm();
    const T n2Sq = g.n2.squaredNorm();
    g.e0Sq       = g.e0.squaredNorm();
    g.e0norm     = std::sqrt(g.e0Sq);
    g.inv_e0     = T(1) / g.e0norm;
    g.inv_n1Sq   = T(1) / n1Sq;
    g.inv_n2Sq   = T(1) / n2Sq;

    const T cos_t =
        std::max(T(-1), std::min(T(1), g.n1.dot(g.n2) / std::sqrt(n1Sq * n2Sq)));
    theta = std::acos(cos_t);
    if(g.n1.cross(g.n2).dot(g.e0) < T(0))
        theta = -theta;

    g.d01 = g.e0.dot(g.e1);
    g.d02 = g.e0.dot(g.e2);
    g.d03 = -g.e0.dot(g.e3);
    g.d04 = -g.e0.dot(g.e4);

    grad.template segment<3>(0) = (-g.e0norm * g.inv_n1Sq) * g.n1;
    grad.template segment<3>(3) = (g.d03 * g.inv_e0 * g.inv_n1Sq) * g.n1
                                  + (g.d04 * g.inv_e0 * g.inv_n2Sq) * g.n2;
    grad.template segment<3>(6) = (g.d01 * g.inv_e0 * g.inv_n1Sq) * g.n1
                                  + (g.d02 * g.inv_e0 * g.inv_n2Sq) * g.n2;
    grad.template segment<3>(9) = (-g.e0norm * g.inv_n2Sq) * g.n2;
}

// H_blocks[0..9] stores upper-triangle blocks in row-major order:
//   0:(0,0), 1:(0,1), 2:(0,2), 3:(0,3)=0,
//   4:(1,1), 5:(1,2), 6:(1,3),
//   7:(2,2), 8:(2,3),
//   9:(3,3).
template <typename T>
UIPC_GENERIC void dihedral_angle_hess_blocks(const DihedralAngleGeom<T>& g,
                                             Eigen::Matrix<T, 3, 3> H_blocks[10])
{
    using V3 = Eigen::Matrix<T, 3, 1>;
    using M3 = Eigen::Matrix<T, 3, 3>;

    const V3 u01 = g.e0.cross(g.n1);
    const V3 u1  = g.n1.cross(g.e1);
    const V3 u3  = g.e3.cross(g.n1);
    const V3 u02 = g.n2.cross(g.e0);
    const V3 u2  = g.e2.cross(g.n2);
    const V3 u4  = g.n2.cross(g.e4);

    const T inv_n1Sq2 = g.inv_n1Sq * g.inv_n1Sq;
    const T inv_n2Sq2 = g.inv_n2Sq * g.inv_n2Sq;
    const T k1        = g.inv_e0 * inv_n1Sq2;
    const T k2        = g.inv_e0 * inv_n2Sq2;
    const T c1        = g.e0norm * inv_n1Sq2;
    const T c2        = g.e0norm * inv_n2Sq2;
    const T inv_e03   = g.inv_e0 / g.e0Sq;
    const T b1        = inv_e03 * g.inv_n1Sq;
    const T b2        = inv_e03 * g.inv_n2Sq;

    const T d01_k1 = g.d01 * k1;
    const T d03_k1 = g.d03 * k1;
    const T d02_k2 = g.d02 * k2;
    const T d04_k2 = g.d04 * k2;

    auto outer_sym = [](const V3& a, const V3& b) -> M3
    {
        M3 m;
#pragma unroll
        for(int j = 0; j < 3; ++j)
#pragma unroll
            for(int i = 0; i <= j; ++i)
            {
                const T v = a(i) * b(j) + b(i) * a(j);
                m(i, j)   = v;
                m(j, i)   = v;
            }
        return m;
    };

    const M3 B1_plus_B2 = b1 * (g.n1 * u01.transpose()) + b2 * (g.n2 * u02.transpose());

    H_blocks[0] = -c1 * outer_sym(g.n1, u01);
    H_blocks[1] = d03_k1 * (g.n1 * u01.transpose()) - c1 * (u3 * g.n1.transpose());
    H_blocks[2] = d01_k1 * (g.n1 * u01.transpose()) - c1 * (u1 * g.n1.transpose());
    H_blocks[3].setZero();
    H_blocks[4] = d03_k1 * outer_sym(u3, g.n1) + d04_k2 * outer_sym(u4, g.n2) - B1_plus_B2;
    H_blocks[5] = d03_k1 * (u1 * g.n1.transpose()) + d01_k1 * (g.n1 * u3.transpose())
                  + d04_k2 * (u2 * g.n2.transpose())
                  + d02_k2 * (g.n2 * u4.transpose()) + B1_plus_B2;
    H_blocks[6] = d04_k2 * (u02 * g.n2.transpose()) - c2 * (g.n2 * u4.transpose());
    H_blocks[7] = d01_k1 * outer_sym(u1, g.n1) + d02_k2 * outer_sym(u2, g.n2) - B1_plus_B2;
    H_blocks[8] = d02_k2 * (u02 * g.n2.transpose()) - c2 * (g.n2 * u2.transpose());
    H_blocks[9] = -c2 * outer_sym(g.n2, u02);
}
}  // namespace uipc::backend::cuda
