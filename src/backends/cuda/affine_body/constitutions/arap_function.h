#pragma once
#include <cuda_tool/cuda_tool.h>
#include <finite_element/matrix_utils.h>
namespace uipc::backend::cuda
{
namespace sym::abd_arap
{
    constexpr double sqrt2 =
        1.4142135623730950488016887242096980785696718753769480731766797379907324784621070388503875343276;

    // Function to extract F matrix from q vector
    template <typename T>
    __host__ __device__ void extractF(Eigen::Matrix<T, 3, 3>&     F,
                                      const Eigen::Vector<T, 12>& q)
    {
        F.row(0) = q.segment<3>(3);
        F.row(1) = q.segment<3>(6);
        F.row(2) = q.segment<3>(9);
    }


    // Function to compute the ARAP energy
    template <typename T>
    __host__ __device__ void E(T& energy, const T& kappa, const Eigen::Vector<T, 12>& q)
    {
        Eigen::Matrix<T, 3, 3> F;
        extractF(F, q);
        Eigen::Matrix<T, 3, 3> R;
        Eigen::Matrix<T, 3, 3> U, V;
        Eigen::Vector3<T>      Sigma;
        svd(F, U, Sigma, V);
        R      = U * V.transpose();
        energy = kappa * (F - R).squaredNorm();
    }

    // Function to compute the gradient of the ARAP energy
    template <typename T>
    __host__ __device__ void dEdq(Eigen::Vector<T, 9>&        gradients,
                                  const T&                    kappa,
                                  const Eigen::Vector<T, 12>& q)
    {
        Eigen::Matrix<T, 3, 3> F;
        extractF(F, q);
        Eigen::Matrix<T, 3, 3> R;
        Eigen::Matrix<T, 3, 3> U, V;
        Eigen::Vector3<T>      Sigma;
        svd(F, U, Sigma, V);
        R = U * V.transpose();

        Eigen::Matrix<T, 3, 3> dPsi_dF = 2 * (F - R);

        for(int i = 0; i < 3; ++i)
        {
            for(int j = 0; j < 3; ++j)
            {
                gradients(i * 3 + j) = kappa * dPsi_dF(i, j);
            }
        }
    }

    // q and dEdq store affine matrix entries row by row.
    template <typename T>
    __host__ __device__ Eigen::Matrix<T, 9, 1> vec(const Eigen::Matrix<T, 3, 3>& mat)
    {
        Eigen::Matrix<T, 9, 1> vector;
        vector << mat(0, 0), mat(0, 1), mat(0, 2), mat(1, 0), mat(1, 1),
            mat(1, 2), mat(2, 0), mat(2, 1), mat(2, 2);
        return vector;
    }

    // Function to compute the ARAP Hessian.
    // The 3 twist modes {t0, t1, t2} are orthonormal eigenvectors with
    // eigenvalues 2 - 4 / (s_i + s_j). Clamping s_i + s_j >= 2 performs the
    // exact analytical PSD projection while preventing division by zero when
    // s_i + s_j <= 0; when unprojected (e.g. adjoint solve), guard near-zero
    // denominators.
    template <typename T>
    __host__ __device__ void ARAP_Hessian(Eigen::Matrix<T, 9, 9>&       H,
                                          const Eigen::Matrix<T, 3, 3>& F,
                                          bool project_hessian = true)
    {
        Eigen::Matrix<T, 3, 3> U, V;
        Eigen::Vector3<T>      Sigma;
        svd(F, U, Sigma, V);
        // Define the twist modes
        Eigen::Matrix<T, 3, 3> T0, T1, T2;
        T0.row(0) = Eigen::Vector3<T>(0, -1, 0);
        T0.row(1) = Eigen::Vector3<T>(1, 0, 0);
        T0.row(2) = Eigen::Vector3<T>(0, 0, 0);
        T1.row(0) = Eigen::Vector3<T>(0, 0, 0);
        T1.row(1) = Eigen::Vector3<T>(0, 0, 1);
        T1.row(2) = Eigen::Vector3<T>(0, -1, 0);
        T2.row(0) = Eigen::Vector3<T>(0, 0, 1);
        T2.row(1) = Eigen::Vector3<T>(0, 0, 0);
        T2.row(2) = Eigen::Vector3<T>(-1, 0, 0);

        T0 = (1 / sqrt2) * U * T0 * V.transpose();
        T1 = (1 / sqrt2) * U * T1 * V.transpose();
        T2 = (1 / sqrt2) * U * T2 * V.transpose();

        // Flatten the twist modes
        Eigen::Matrix<T, 9, 1> t0 = vec(T0);
        Eigen::Matrix<T, 9, 1> t1 = vec(T1);
        Eigen::Matrix<T, 9, 1> t2 = vec(T2);

        // Get the singular values
        T s0 = Sigma(0);
        T s1 = Sigma(1);
        T s2 = Sigma(2);

        auto denom = [project_hessian](T a, T b) -> T
        {
            const T sum = a + b;
            if(project_hessian)
                return sum > T(2) ? sum : T(2);
            constexpr T eps     = T(1e-12);
            const T     abs_sum = sum < T(0) ? -sum : sum;
            return abs_sum < eps ? (sum < T(0) ? -eps : eps) : sum;
        };

        // Compute the Hessian
        H.setIdentity();
        H *= 2;
        H -= (4 / denom(s0, s1)) * (t0 * t0.transpose());
        H -= (4 / denom(s1, s2)) * (t1 * t1.transpose());
        H -= (4 / denom(s0, s2)) * (t2 * t2.transpose());
    }
    // Function to compute the Hessian of the ARAP energy
    template <typename T>
    __host__ __device__ void ddEddq(Eigen::Matrix<T, 9, 9>&     hessians,
                                    const T&                    kappa,
                                    const Eigen::Vector<T, 12>& q,
                                    bool project_hessian = true)
    {
        Eigen::Matrix<T, 3, 3> F;
        extractF(F, q);
        ARAP_Hessian(hessians, F, project_hessian);
        hessians *= kappa;
    }

}  // namespace sym::abd_arap
}  // namespace uipc::backend::cuda
