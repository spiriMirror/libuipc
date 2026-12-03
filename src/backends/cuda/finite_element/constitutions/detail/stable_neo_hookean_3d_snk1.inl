// Stiff-GIPC SNK1 constitution (ported from StiffGIPC/femEnergy.cu):
//   energy   = __cal_StabbleNHK_energy1_3D
//   gradient = __computePEPF_StableNHK3D1_double
//   Hessian  = __project_StabbleNHK_H_3D1_makePD (analytic SPD projection)
//
// Unit-volume energy:  Psi = 0.5*mu*(Ic - 3) + 0.5*lambda*(J - 1 - mu/lambda)^2
// with Ic = |F|_F^2, J = det(F). The Hessian uses Stiff's analytic
// eigensystem (twist/flip modes from the SVD of F + a 3x3 direct eigensolve)
// instead of a generic 9x9 EVD + clamp.
// Included inside namespace uipc::backend::cuda::snk1 by
// stable_neo_hookean_3d_function.h — no includes allowed here.

template <typename T>
__host__ __device__ void E(T& R, const T& mu, const T& lambda, const Eigen::Matrix<T, 3, 3>& F)
{
    // E = 0 yields two zero moduli: the element retains mass but no elasticity.
    if(lambda == T(0) && mu == T(0))
    {
        R = T(0);
        return;
    }
    T J  = F.determinant();
    T Ic = F.squaredNorm();
    T Jm = J - 1 - mu / lambda;
    R    = 0.5 * (mu * (Ic - 3) + lambda * Jm * Jm);
}

template <typename T>
__host__ __device__ void dEdF(Eigen::Matrix<T, 3, 3>&       PEPF,
                              const T&                      mu,
                              const T&                      lambda,
                              const Eigen::Matrix<T, 3, 3>& F)
{
    T                      J = F.determinant();
    Eigen::Matrix<T, 3, 3> pJpF;  // cofactor matrix dJ/dF

    pJpF(0, 0) = F(1, 1) * F(2, 2) - F(1, 2) * F(2, 1);
    pJpF(0, 1) = F(1, 2) * F(2, 0) - F(1, 0) * F(2, 2);
    pJpF(0, 2) = F(1, 0) * F(2, 1) - F(1, 1) * F(2, 0);

    pJpF(1, 0) = F(2, 1) * F(0, 2) - F(2, 2) * F(0, 1);
    pJpF(1, 1) = F(2, 2) * F(0, 0) - F(2, 0) * F(0, 2);
    pJpF(1, 2) = F(2, 0) * F(0, 1) - F(2, 1) * F(0, 0);

    pJpF(2, 0) = F(0, 1) * F(1, 2) - F(1, 1) * F(0, 2);
    pJpF(2, 1) = F(0, 2) * F(1, 0) - F(0, 0) * F(1, 2);
    pJpF(2, 2) = F(0, 0) * F(1, 1) - F(0, 1) * F(1, 0);

    PEPF = mu * F + (lambda * (J - 1) - mu) * pJpF;
}

template <typename T>
__host__ __device__ void build_twist_flip_eigenvectors(const Eigen::Matrix<T, 3, 3>& U,
                                                       const Eigen::Matrix<T, 3, 3>& V,
                                                       Eigen::Matrix<T, 9, 9>& Q)
{
    const T                      scale = T(1) / sqrt(T(2));
    const Eigen::Matrix<T, 3, 3> sV    = scale * V;

    using M3 = Eigen::Matrix<T, 3, 3, Eigen::ColMajor>;

    M3 A;
    A << sV(0, 2) * U(0, 1), sV(1, 2) * U(0, 1), sV(2, 2) * U(0, 1),
        sV(0, 2) * U(1, 1), sV(1, 2) * U(1, 1), sV(2, 2) * U(1, 1),
        sV(0, 2) * U(2, 1), sV(1, 2) * U(2, 1), sV(2, 2) * U(2, 1);

    M3 B;
    B << sV(0, 1) * U(0, 2), sV(1, 1) * U(0, 2), sV(2, 1) * U(0, 2),
        sV(0, 1) * U(1, 2), sV(1, 1) * U(1, 2), sV(2, 1) * U(1, 2),
        sV(0, 1) * U(2, 2), sV(1, 1) * U(2, 2), sV(2, 1) * U(2, 2);

    M3 C;
    C << sV(0, 2) * U(0, 0), sV(1, 2) * U(0, 0), sV(2, 2) * U(0, 0),
        sV(0, 2) * U(1, 0), sV(1, 2) * U(1, 0), sV(2, 2) * U(1, 0),
        sV(0, 2) * U(2, 0), sV(1, 2) * U(2, 0), sV(2, 2) * U(2, 0);

    M3 D;
    D << sV(0, 0) * U(0, 2), sV(1, 0) * U(0, 2), sV(2, 0) * U(0, 2),
        sV(0, 0) * U(1, 2), sV(1, 0) * U(1, 2), sV(2, 0) * U(1, 2),
        sV(0, 0) * U(2, 2), sV(1, 0) * U(2, 2), sV(2, 0) * U(2, 2);

    M3 E;
    E << sV(0, 1) * U(0, 0), sV(1, 1) * U(0, 0), sV(2, 1) * U(0, 0),
        sV(0, 1) * U(1, 0), sV(1, 1) * U(1, 0), sV(2, 1) * U(1, 0),
        sV(0, 1) * U(2, 0), sV(1, 1) * U(2, 0), sV(2, 1) * U(2, 0);

    M3 F_;
    F_ << sV(0, 0) * U(0, 1), sV(1, 0) * U(0, 1), sV(2, 0) * U(0, 1),
        sV(0, 0) * U(1, 1), sV(1, 0) * U(1, 1), sV(2, 0) * U(1, 1),
        sV(0, 0) * U(2, 1), sV(1, 0) * U(2, 1), sV(2, 0) * U(2, 1);

    // Twist eigenvectors
    Eigen::Map<M3>(Q.data())      = B - A;
    Eigen::Map<M3>(Q.data() + 9)  = D - C;
    Eigen::Map<M3>(Q.data() + 18) = F_ - E;

    // Flip eigenvectors
    Eigen::Map<M3>(Q.data() + 27) = A + B;
    Eigen::Map<M3>(Q.data() + 36) = C + D;
    Eigen::Map<M3>(Q.data() + 45) = E + F_;
}

// Analytic SPD-projected 9x9 energy Hessian (replaces generic EVD + clamp).
template <typename T>
__host__ __device__ void ddEddF_spd(Eigen::Matrix<T, 9, 9>&       H,
                                    const T&                      mu,
                                    const T&                      lambda,
                                    const Eigen::Matrix<T, 3, 3>& F)
{
    using M3 = Eigen::Matrix<T, 3, 3, Eigen::ColMajor>;
    if(lambda == T(0) && mu == T(0))
    {
        H.setZero();
        return;
    }

    const T J = F.determinant();

    Eigen::Matrix<T, 3, 3> U, V;
    Eigen::Matrix<T, 3, 1> S;
    math::qr_svd(F, S, U, V);

    Eigen::Matrix<T, 9, 1> eigenvalues;
    Eigen::Matrix<T, 9, 9> Q;

    // Twist & flip eigenvalues: mu +/- sigma_i * (lambda*(J-1) - mu)
    const T evScale                    = lambda * (J - 1.0) - mu;
    eigenvalues.template segment<3>(0) = S * evScale;
    eigenvalues.template segment<3>(3) = -S * evScale;
    eigenvalues.template segment<6>(0).array() += mu;

    build_twist_flip_eigenvectors(U, V, Q);

    // Remaining three eigenpairs from the 3x3 stretch block
    {
        Eigen::Matrix<T, 3, 3> A;
        const T                s0s0 = S(0) * S(0);
        const T                s1s1 = S(1) * S(1);
        const T                s2s2 = S(2) * S(2);
        A(0, 0)                     = mu + lambda * s1s1 * s2s2;
        A(1, 1)                     = mu + lambda * s0s0 * s2s2;
        A(2, 2)                     = mu + lambda * s0s0 * s1s1;
        const T evScale2            = lambda * (2.0 * J - 1.0) - mu;
        A(0, 1)                     = evScale2 * S(2);
        A(1, 0)                     = A(0, 1);
        A(0, 2)                     = evScale2 * S(1);
        A(2, 0)                     = A(0, 2);
        A(1, 2)                     = evScale2 * S(0);
        A(2, 1)                     = A(1, 2);

        Eigen::Matrix<T, 3, 1> block_values;
        Eigen::Matrix<T, 3, 3> block_vectors;
        cuda_tool::eigen::evd<T, 3>(A, block_values, block_vectors);
        eigenvalues.template segment<3>(6) = block_values;

        Eigen::Map<M3>(Q.data() + 54) =
            U * block_vectors.col(0).asDiagonal() * V.transpose();
        Eigen::Map<M3>(Q.data() + 63) =
            U * block_vectors.col(1).asDiagonal() * V.transpose();
        Eigen::Map<M3>(Q.data() + 72) =
            U * block_vectors.col(2).asDiagonal() * V.transpose();
    }

    for(int i = 0; i < 9; i++)
    {
        if(eigenvalues(i) < 0.0)
            eigenvalues(i) = 0.0;
    }
    H = Q * eigenvalues.asDiagonal() * Q.transpose();
}

// Compute the 10 upper-triangular 3x3 tet Hessian blocks directly in SVD space
// (U, V) without materializing either the 9x9 eigenvector matrix Q or the 9x9
// d^2E/dF^2 tensor, and exploit tet translation invariance (g0 = -(g1+g2+g3))
// to derive the 4 blocks touching vertex 0 from the 6 independent blocks.
template <typename T, typename WriteBlockFn>
__host__ __device__ void project_spd_tet_hessian_blocks(const T& mu,
                                                        const T& lambda,
                                                        const T& scale,
                                                        const Eigen::Matrix<T, 3, 3>& F,
                                                        const Eigen::Matrix<T, 3, 3>& Dm_inv,
                                                        WriteBlockFn&& write_block)
{
    using M3 = Eigen::Matrix<T, 3, 3>;
    using V3 = Eigen::Matrix<T, 3, 1>;

    if(lambda == T(0) && mu == T(0))
    {
        const M3 zero = M3::Zero();
#pragma unroll
        for(int i = 0; i < 4; ++i)
#pragma unroll
            for(int j = i; j < 4; ++j)
                write_block(i, j, zero);
        return;
    }

    const T J = F.determinant();

    M3 U, V;
    V3 S;
    math::qr_svd(F, S, U, V);

    const T evScale = lambda * (J - T(1)) - mu;
    T       lt0     = mu + S(0) * evScale;
    T       lt1     = mu + S(1) * evScale;
    T       lt2     = mu + S(2) * evScale;
    T       lf0     = mu - S(0) * evScale;
    T       lf1     = mu - S(1) * evScale;
    T       lf2     = mu - S(2) * evScale;

    lt0 = lt0 > T(0) ? lt0 * scale : T(0);
    lt1 = lt1 > T(0) ? lt1 * scale : T(0);
    lt2 = lt2 > T(0) ? lt2 * scale : T(0);
    lf0 = lf0 > T(0) ? lf0 * scale : T(0);
    lf1 = lf1 > T(0) ? lf1 * scale : T(0);
    lf2 = lf2 > T(0) ? lf2 * scale : T(0);

    const T p0 = T(0.5) * (lf0 + lt0);
    const T q0 = T(0.5) * (lf0 - lt0);
    const T p1 = T(0.5) * (lf1 + lt1);
    const T q1 = T(0.5) * (lf1 - lt1);
    const T p2 = T(0.5) * (lf2 + lt2);
    const T q2 = T(0.5) * (lf2 - lt2);

    // 3x3 stretch eigenblock projected to PSD and scaled by `scale`.
    M3      A;
    const T s0s0     = S(0) * S(0);
    const T s1s1     = S(1) * S(1);
    const T s2s2     = S(2) * S(2);
    A(0, 0)          = mu + lambda * s1s1 * s2s2;
    A(1, 1)          = mu + lambda * s0s0 * s2s2;
    A(2, 2)          = mu + lambda * s0s0 * s1s1;
    const T evScale2 = lambda * (T(2) * J - T(1)) - mu;
    A(0, 1) = A(1, 0) = evScale2 * S(2);
    A(0, 2) = A(2, 0) = evScale2 * S(1);
    A(1, 2) = A(2, 1) = evScale2 * S(0);

    V3 w_vals;
    M3 w_vecs;
    cuda_tool::eigen::evd<T, 3>(A, w_vals, w_vecs);
    const T l0 = w_vals(0) > T(0) ? w_vals(0) * scale : T(0);
    const T l1 = w_vals(1) > T(0) ? w_vals(1) * scale : T(0);
    const T l2 = w_vals(2) > T(0) ? w_vals(2) * scale : T(0);

    const T a00 = l0 * w_vecs(0, 0) * w_vecs(0, 0) + l1 * w_vecs(0, 1) * w_vecs(0, 1)
                  + l2 * w_vecs(0, 2) * w_vecs(0, 2);
    const T a11 = l0 * w_vecs(1, 0) * w_vecs(1, 0) + l1 * w_vecs(1, 1) * w_vecs(1, 1)
                  + l2 * w_vecs(1, 2) * w_vecs(1, 2);
    const T a22 = l0 * w_vecs(2, 0) * w_vecs(2, 0) + l1 * w_vecs(2, 1) * w_vecs(2, 1)
                  + l2 * w_vecs(2, 2) * w_vecs(2, 2);
    const T a01 = l0 * w_vecs(0, 0) * w_vecs(1, 0) + l1 * w_vecs(0, 1) * w_vecs(1, 1)
                  + l2 * w_vecs(0, 2) * w_vecs(1, 2);
    const T a02 = l0 * w_vecs(0, 0) * w_vecs(2, 0) + l1 * w_vecs(0, 1) * w_vecs(2, 1)
                  + l2 * w_vecs(0, 2) * w_vecs(2, 2);
    const T a12 = l0 * w_vecs(1, 0) * w_vecs(2, 0) + l1 * w_vecs(1, 1) * w_vecs(2, 1)
                  + l2 * w_vecs(1, 2) * w_vecs(2, 2);

    // Shape gradients of vertices 1, 2, 3 are the rows of Dm_inv; rotate into V-basis.
    // gt(r, k) = (Dm_inv * V)(r, k) = (V^T * g_{r+1})(k)
    const M3 gt = Dm_inv * V;
    const V3 g1{gt(0, 0), gt(0, 1), gt(0, 2)};
    const V3 g2{gt(1, 0), gt(1, 1), gt(1, 2)};
    const V3 g3{gt(2, 0), gt(2, 1), gt(2, 2)};

    auto eval_block = [&](const V3& gr, const V3& gs) -> M3
    {
        M3 M;
        M(0, 0) = a00 * gr(0) * gs(0) + p2 * gr(1) * gs(1) + p1 * gr(2) * gs(2);
        M(1, 1) = p2 * gr(0) * gs(0) + a11 * gr(1) * gs(1) + p0 * gr(2) * gs(2);
        M(2, 2) = p1 * gr(0) * gs(0) + p0 * gr(1) * gs(1) + a22 * gr(2) * gs(2);
        M(0, 1) = a01 * gr(0) * gs(1) + q2 * gr(1) * gs(0);
        M(1, 0) = a01 * gr(1) * gs(0) + q2 * gr(0) * gs(1);
        M(0, 2) = a02 * gr(0) * gs(2) + q1 * gr(2) * gs(0);
        M(2, 0) = a02 * gr(2) * gs(0) + q1 * gr(0) * gs(2);
        M(1, 2) = a12 * gr(1) * gs(2) + q0 * gr(2) * gs(1);
        M(2, 1) = a12 * gr(2) * gs(1) + q0 * gr(1) * gs(2);
        return (U * M) * U.transpose();
    };

    // Compute and emit the 6 independent blocks while accumulating vertex-0 sums
    // so only a minimal set of 3x3 blocks stays live in registers.
    M3 H01, H02, H03;
    {
        const M3 H11 = eval_block(g1, g1);
        write_block(1, 1, H11);
        H01 = -H11;
    }
    {
        const M3 H12 = eval_block(g1, g2);
        write_block(1, 2, H12);
        H01 -= H12.transpose();
        H02 = -H12;
    }
    {
        const M3 H13 = eval_block(g1, g3);
        write_block(1, 3, H13);
        H01 -= H13.transpose();
        H03 = -H13;
    }
    write_block(0, 1, H01);

    {
        const M3 H22 = eval_block(g2, g2);
        write_block(2, 2, H22);
        H02 -= H22;
    }
    {
        const M3 H23 = eval_block(g2, g3);
        write_block(2, 3, H23);
        H02 -= H23.transpose();
        H03 -= H23;
    }
    write_block(0, 2, H02);

    {
        const M3 H33 = eval_block(g3, g3);
        write_block(3, 3, H33);
        H03 -= H33;
    }
    write_block(0, 3, H03);

    const M3 H00 = -(H01 + H02 + H03);
    write_block(0, 0, H00);
}
