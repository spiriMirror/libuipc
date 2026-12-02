#pragma once
#include <type_define.h>
#include <cuda_tool/debug.h>
#include <Eigen/Geometry>

namespace uipc::backend::cuda
{
namespace sym::strainlimiting_baraff_witkin_shell_2d
{
    inline UIPC_GENERIC Vector6 flatten(const Matrix<Float, 3, 2>& F)
    {
        Vector6 R;
        R.segment<3>(0) = F.col(0);
        R.segment<3>(3) = F.col(1);
        return R;
    }

    inline UIPC_GENERIC Matrix<Float, 3, 2> F3x2(const Matrix<Float, 3, 2>& Ds3x2,
                                                 const Matrix2x2& Dms2x2_inv)
    {
        return Ds3x2 * Dms2x2_inv;
    }

    inline UIPC_GENERIC Matrix<Float, 3, 2> Ds3x2(const Vector3& x0,
                                                  const Vector3& x1,
                                                  const Vector3& x2)
    {
        Matrix<Float, 3, 2> M;
        M.col(0) = x1 - x0;
        M.col(1) = x2 - x0;
        return M;
    }


    inline UIPC_GENERIC Matrix2x2 Dm2x2(const Vector3& x0, const Vector3& x1, const Vector3& x2)
    {
        // Paper material coordinates: the first rest edge defines the first axis.
        // Only a degenerate triangle is singular, independently of its world normal.
        const Vector3 e1         = x1 - x0;
        const Vector3 e2         = x2 - x0;
        const Float   length     = e1.norm();
        const Float   twice_area = e1.cross(e2).norm();
        UIPC_KERNEL_ASSERT(length > 0 && isfinite(length) && twice_area > 0
                               && isfinite(twice_area),
                           "Cannot construct material coordinates for a degenerate rest triangle");
        Matrix2x2 Dm;
        Dm << length, e1.dot(e2) / length, 0, twice_area / length;
        return Dm;
    }

    inline UIPC_GENERIC Matrix<Float, 6, 9> dFdX(const Matrix2x2& DmI)
    {
        Matrix<Float, 6, 9> dfdx;
        dfdx.setZero();
        Float d0 = DmI(0, 0);
        Float d1 = DmI(1, 0);
        Float d2 = DmI(0, 1);
        Float d3 = DmI(1, 1);
        Float s0 = d0 + d1;
        Float s1 = d2 + d3;

        for(int i = 0; i < 3; i++)
        {
            dfdx(i, i)     = -s0;
            dfdx(i + 3, i) = -s1;
        }

        for(int i = 0; i < 3; i++)
        {
            dfdx(i, i + 3)     = d0;
            dfdx(i + 3, i + 3) = d2;
        }

        for(int i = 0; i < 3; i++)
        {
            dfdx(i, i + 6)     = d1;
            dfdx(i + 3, i + 6) = d3;
        }

        return dfdx;
    }

    inline UIPC_GENERIC Matrix<Float, 4, 9> Dm2x2_Jacobian_4x9(const Vector3& x0,
                                                               const Vector3& x1,
                                                               const Vector3& x2)
    {
        const Vector3 e1          = x1 - x0;
        const Vector3 e2          = x2 - x0;
        const Vector3 area_normal = e1.cross(e2);
        const Float   length      = e1.norm();
        const Float   twice_area  = area_normal.norm();
        UIPC_KERNEL_ASSERT(length > 0 && isfinite(length) && twice_area > 0
                               && isfinite(twice_area),
                           "Cannot differentiate a degenerate rest triangle");
        const Vector3 axis       = e1 / length;
        const Vector3 normal     = area_normal / twice_area;
        const Float   projection = e1.dot(e2) / length;
        const Float   height     = twice_area / length;

        Matrix<Float, 4, 9> jacobian;
        for(int k = 0; k < 9; ++k)
        {
            const int vertex    = k / 3;
            Vector3   direction = Vector3::Zero();
            direction(k % 3)    = 1;
            const Vector3 de1   = (vertex == 1 ? 1 :
                                   vertex == 0 ? -1 :
                                                 0)
                                * direction;
            const Vector3 de2 = (vertex == 2 ? 1 :
                                 vertex == 0 ? -1 :
                                               0)
                                * direction;
            const Float dlength = axis.dot(de1);
            const Float darea   = normal.dot(de1.cross(e2) + e1.cross(de2));
            const Float dprojection =
                (de1.dot(e2) + e1.dot(de2) - projection * dlength) / length;
            const Float dheight = (darea - height * dlength) / length;
            // Column-major vectorization: (Dm00, Dm10, Dm01, Dm11).
            jacobian.col(k) << dlength, 0, dprojection, dheight;
        }
        return jacobian;
    }

    inline UIPC_GENERIC Matrix<Float, 4, 9> Dm_inv_Jacobian_4x9(const Vector3& x0,
                                                                const Vector3& x1,
                                                                const Vector3& x2)
    {
        // Step 1: Compute the Dm matrix itself using the forward function.
        Matrix2x2 Dm = Dm2x2(x0, x1, x2);

        // Step 2: Compute the inverse of Dm, checking for singularity.
        Float det = Dm.determinant();
        UIPC_KERNEL_ASSERT(det != 0 && isfinite(det), "Singular rest matrix in shell derivative");
        Matrix2x2 Dm_inv = Dm.inverse();

        // Step 3: Compute the Kronecker product term: K = (Dm_inv^T) ⊗ Dm_inv
        // For 2x2 matrices, we can construct this 4x4 matrix explicitly.
        Matrix2x2           Dm_inv_T = Dm_inv.transpose();
        Matrix<Float, 4, 4> K;
        for(int i = 0; i < 2; ++i)
        {
            for(int j = 0; j < 2; ++j)
            {
                K.block<2, 2>(i * 2, j * 2) = Dm_inv_T(i, j) * Dm_inv;
            }
        }

        // Step 4: Get the original Jacobian of Dm, J_Dm.
        // This reuses the function you provided.
        Matrix<Float, 4, 9> J_Dm = Dm2x2_Jacobian_4x9(x0, x1, x2);

        // Step 5: Apply the chain rule formula: J_Dm_inv = -K * J_Dm
        Matrix<Float, 4, 9> J_Dm_inv = -K * J_Dm;

        return J_Dm_inv;
    }

    inline UIPC_GENERIC Matrix<Float, 6, 9> dFdX_bar(const Matrix<Float, 3, 2> Ds3x2,
                                                     const Vector3& x0,
                                                     const Vector3& x1,
                                                     const Vector3& x2)
    {
        Matrix<Float, 6, 9> dfdx_bar;
        dfdx_bar.setZero();
        Matrix<Float, 6, 4> dfdDm_inv;
        dfdDm_inv.setZero();
        dfdDm_inv.block<3, 2>(0, 0)        = Ds3x2;
        dfdDm_inv.block<3, 2>(3, 2)        = Ds3x2;
        Matrix<Float, 4, 9> dDm_inv_dx_bar = Dm_inv_Jacobian_4x9(x0, x1, x2);
        dfdx_bar                           = dfdDm_inv * dDm_inv_dx_bar;
        return dfdx_bar;
    }

    inline UIPC_GENERIC Float E(const Matrix<Float, 3, 2>& F,
                                const Vector2&             anisotropic_a,
                                const Vector2&             anisotropic_b,
                                Float                      stretchA,
                                Float                      stretchB,
                                Float                      shearS,
                                Float                      strainRate)
    {
        Float I6 = anisotropic_a.transpose() * F.transpose() * F * anisotropic_b;
        Float shear_energy = I6 * I6;

        Float I5u = (F * anisotropic_a).norm();
        Float I5v = (F * anisotropic_b).norm();

        Float ucoeff = 1;
        Float vcoeff = 1;

        if(I5u <= 1)
        {
            ucoeff = 0;
        }
        if(I5v <= 1)
        {
            vcoeff = 0;
        }


        Float stretch_energy_a =
            std::pow(I5u - 1, 2) + ucoeff * strainRate * std::pow(I5u - 1, 3);
        Float stretch_energy_b =
            std::pow(I5v - 1, 2) + vcoeff * strainRate * std::pow(I5v - 1, 3);

        return stretchA * stretch_energy_a + stretchB * stretch_energy_b + shearS * shear_energy;
    }

    inline UIPC_GENERIC void dEdF(Matrix<Float, 3, 2>&       R,
                                  const Matrix<Float, 3, 2>& F,
                                  const Vector2&             anisotropic_a,
                                  const Vector2&             anisotropic_b,
                                  Float                      stretchA,
                                  Float                      stretchB,
                                  Float                      shearS,
                                  Float                      strainRate)
    {
        Float I6 = anisotropic_a.transpose() * F.transpose() * F * anisotropic_b;
        Eigen::Matrix<Float, 3, 2> stretch_pk1, shear_pk1;

        shear_pk1 = 2 * (I6 - anisotropic_a.transpose() * anisotropic_b)
                    * (F * anisotropic_a * anisotropic_b.transpose()
                       + F * anisotropic_b * anisotropic_a.transpose());
        // guard the 1/sqrt(I5) singularity: a fully collapsed triangle
        // (stretch -> 0) must not produce NaN/Inf (same hole exists in
        // Stiff-GIPC; finite huge response is strictly better)
        Float I5u = std::max((F * anisotropic_a).squaredNorm(), Float(1e-12));
        Float I5v = std::max((F * anisotropic_b).squaredNorm(), Float(1e-12));
        Float ucoeff = Float{1} - Float{1} / sqrt(I5u);
        Float vcoeff = Float{1} - Float{1} / sqrt(I5v);

        if(I5u > 1)
        {
            ucoeff += 1.5 * strainRate * (sqrt(I5u) + 1 / sqrt(I5u) - 2);
        }
        if(I5v > 1)
        {
            vcoeff += 1.5 * strainRate * (sqrt(I5v) + 1 / sqrt(I5v) - 2);
        }


        stretch_pk1 =
            stretchA * ucoeff * Float{2} * F * anisotropic_a * anisotropic_a.transpose()
            + stretchB * vcoeff * Float{2} * F * anisotropic_b * anisotropic_b.transpose();

        R = stretch_pk1 + shearS * shear_pk1;
    }

    inline UIPC_GENERIC void ddEddF(Eigen::Matrix<Float, 6, 6>& R,
                                    const Matrix<Float, 3, 2>&  F,
                                    const Vector2&              anisotropic_a,
                                    const Vector2&              anisotropic_b,
                                    Float                       stretchA,
                                    Float                       stretchB,
                                    Float                       shearS,
                                    Float                       strainRate)
    {
        Eigen::Matrix<Float, 6, 6> H_stretc = Eigen::Matrix<Float, 6, 6>::Zero();
        {
            // same 1/sqrt(I5) singularity guard as dEdF
            Float I5u = std::max((F * anisotropic_a).squaredNorm(), Float(1e-12));
            Float I5v = std::max((F * anisotropic_b).squaredNorm(), Float(1e-12));
            Float invSqrtI5u = Float{1} / sqrt(I5u);
            Float invSqrtI5v = Float{1} / sqrt(I5v);

            Float sqrtI5u = sqrt(I5u);
            Float sqrtI5v = sqrt(I5v);

            if(sqrtI5u > 1)
            {
                H_stretc(0, 0) = H_stretc(1, 1) = H_stretc(2, 2) =
                    2
                    * (((sqrtI5u - 1) * (3 * sqrtI5u * strainRate - 3 * strainRate + 2))
                       / (2 * sqrtI5u));
            }
            if(sqrtI5v > 1)
            {
                H_stretc(3, 3) = H_stretc(4, 4) = H_stretc(5, 5) =
                    2
                    * (((sqrtI5v - 1) * (3 * sqrtI5v * strainRate - 3 * strainRate + 2))
                       / (2 * sqrtI5v));
            }

            auto fu = F.col(0).normalized();
            auto fv = F.col(1).normalized();

            Float uCoeff = (sqrtI5u > Float{1.0}) ?
                               (3 * I5u * strainRate - 3 * strainRate + 2) / (sqrt(I5u)) :
                               2.0;

            Float vCoeff = (sqrtI5v > Float{1.0}) ?
                               (3 * I5v * strainRate - 3 * strainRate + 2) / (sqrt(I5v)) :
                               Float{2.0};


            H_stretc.block<3, 3>(0, 0) += uCoeff * (fu * fu.transpose());
            H_stretc.block<3, 3>(3, 3) += vCoeff * (fv * fv.transpose());
            // The projected stretch blocks use the canonical rest-frame axes.
            H_stretc.block<3, 3>(0, 0) *= stretchA;
            H_stretc.block<3, 3>(3, 3) *= stretchB;
        }

        Eigen::Matrix<Float, 6, 6> H_shear = Eigen::Matrix<Float, 6, 6>::Zero();
        {
            Eigen::Matrix<Float, 6, 6> H = Eigen::Matrix<Float, 6, 6>::Zero();
            H(3, 0) = H(4, 1) = H(5, 2) = H(0, 3) = H(1, 4) = H(2, 5) = 1.0;
            Float I6 = anisotropic_a.transpose() * F.transpose() * F * anisotropic_b;
            Float                      signI6 = (I6 >= 0) ? 1.0 : -1.0;
            Eigen::Matrix<Float, 3, 2> g =
                F
                * (anisotropic_a * anisotropic_b.transpose()
                   + anisotropic_b * anisotropic_a.transpose());

            Eigen::Vector<Float, 6> vec_g = Eigen::Vector<Float, 6>::Zero();
            vec_g.segment<3>(0)           = g.col(0);
            vec_g.segment<3>(3)           = g.col(1);

            Float I2      = F.squaredNorm();
            Float lambda0 = 0.5 * (I2 + sqrt(I2 * I2 + 12.0 * I6 * I6));
            Eigen::Matrix<Float, 6, 1> q0 =
                (I6 * H * vec_g + lambda0 * vec_g).normalized();
            Eigen::Matrix<Float, 6, 6> T = Eigen::Matrix<Float, 6, 6>::Identity();
            T            = Float{0.5} * (T + signI6 * H);
            auto  Tq     = T * q0;
            Float normTq = Tq.squaredNorm();
            H_shear = fabs(I6) * (normTq > Float(0) ? (T - (Tq * Tq.transpose()) / normTq) : T)
                      + lambda0 * (q0 * q0.transpose());
            H_shear *= 2;
        }

        R = H_stretc + shearS * H_shear;
    }

    template <typename T>
    __host__ __device__ void dareadY(Eigen::Vector<T, 9>& R, const Eigen::Vector<T, 9>& Y)
    {
        /*****************************************************************************************************************************
        Function generated by SymEigen.py
        Author: MuGdxy
        GitHub: https://github.com/MuGdxy/SymEigen
        E-Mail: lxy819469559@gmail.com
        ******************************************************************************************************************************
        Symbol Name Mapping:
        mu:
            -> {}
            -> Matrix([[mu]])
        lambda:
            -> {}
            -> Matrix([[lambda]])
        X:
            -> {}
            -> Matrix([[X(0)], [X(1)], [X(2)], [X(3)], [X(4)], [X(5)], [X(6)], [X(7)], [X(8)]])
        Y:
            -> {}
            -> Matrix([[Y(0)], [Y(1)], [Y(2)], [Y(3)], [Y(4)], [Y(5)], [Y(6)], [Y(7)], [Y(8)]])
        *****************************************************************************************************************************/
        /* Sub Exprs */
        auto x0  = 2 * Y(4);
        auto x1  = -2 * Y(7);
        auto x2  = x0 + x1;
        auto x3  = Y(0) - Y(3);
        auto x4  = -Y(1) + Y(7);
        auto x5  = Y(0) - Y(6);
        auto x6  = -Y(1) + Y(4);
        auto x7  = -x3 * x4 + x5 * x6;
        auto x8  = (1.0 / 2.0) * x7;
        auto x9  = Y(2) - Y(8);
        auto x10 = Y(2) - Y(5);
        auto x11 = -x10 * x5 + x3 * x9;
        auto x12 = 2 * Y(5);
        auto x13 = -2 * Y(8);
        auto x14 = (1.0 / 2.0) * x12 + (1.0 / 2.0) * x13;
        auto x15 = x10 * x4 - x6 * x9;
        auto x16 =
            0.5 / std::pow(std::pow(x11, 2) + std::pow(x15, 2) + std::pow(x7, 2), 1.0 / 2.0);
        auto x17 = 2 * Y(3);
        auto x18 = -2 * Y(6);
        auto x19 = -x17 - x18;
        auto x20 = (1.0 / 2.0) * x11;
        auto x21 = (1.0 / 2.0) * x15;
        auto x22 = 2 * Y(1);
        auto x23 = x1 + x22;
        auto x24 = 2 * Y(2);
        auto x25 = -x13 - x24;
        auto x26 = 2 * Y(0);
        auto x27 = x18 + x26;
        auto x28 = -x0 + x22;
        auto x29 = -x12 + x24;
        auto x30 = x17 - x26;
        /* Simplified Expr */
        R(0) = x16 * (x11 * x14 + x2 * x8);
        R(1) = x16 * (x14 * x15 + x19 * x8);
        R(2) = x16 * (x19 * x20 - x2 * x21);
        R(3) = x16 * (x20 * x25 - x23 * x8);
        R(4) = x16 * (x21 * x25 + x27 * x8);
        R(5) = x16 * (x20 * x27 + x21 * x23);
        R(6) = x16 * (x20 * x29 + x28 * x8);
        R(7) = x16 * (x21 * x29 + x30 * x8);
        R(8) = x16 * (x20 * x30 - x21 * x28);
    }
}  // namespace sym::strainlimiting_baraff_witkin_shell_2d
}  // namespace uipc::backend::cuda
