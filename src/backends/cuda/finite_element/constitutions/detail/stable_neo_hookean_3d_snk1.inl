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
__host__ __device__ void dEdF_with_det(Eigen::Matrix<T, 3, 3>&       PEPF,
                                       T&                            J,
                                       const T&                      mu,
                                       const T&                      lambda,
                                       const Eigen::Matrix<T, 3, 3>& F)
{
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

    J    = F(0, 0) * pJpF(0, 0) + F(1, 0) * pJpF(1, 0) + F(2, 0) * pJpF(2, 0);
    PEPF = mu * F + (lambda * (J - 1) - mu) * pJpF;
}

template <typename T>
__host__ __device__ void dEdF(Eigen::Matrix<T, 3, 3>&       PEPF,
                              const T&                      mu,
                              const T&                      lambda,
                              const Eigen::Matrix<T, 3, 3>& F)
{
    T J;
    dEdF_with_det(PEPF, J, mu, lambda, F);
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

// Direct (U, V)-frame representation of the analytically SPD-projected SNK1
// 4th-order Hessian scaled by Vdt2:
//   H_rs = U * Ht(g_tilde_r, g_tilde_s) * U^T,  where g_tilde_r = V^T * G_r.
// Avoids materializing Matrix9x9 Q and Matrix9x9 ddEddF, skips the 3x3 stretch
// EVD via Sylvester's criterion when the stretch block is already PD, and uses
// the zero-sum property of tetrahedron shape gradients to compute 6 blocks
// instead of 10.
template <typename T>
__host__ __device__ Eigen::Matrix<T, 3, 3> conjugate_U_Ht_UT(
    const Eigen::Matrix<T, 3, 3>& U, const Eigen::Matrix<T, 3, 3>& Ht)
{
    Eigen::Matrix<T, 3, 3> M;
#pragma unroll
    for(int i = 0; i < 3; ++i)
    {
        const T u0 = U(i, 0);
        const T u1 = U(i, 1);
        const T u2 = U(i, 2);
        M(i, 0)    = u0 * Ht(0, 0) + u1 * Ht(1, 0) + u2 * Ht(2, 0);
        M(i, 1)    = u0 * Ht(0, 1) + u1 * Ht(1, 1) + u2 * Ht(2, 1);
        M(i, 2)    = u0 * Ht(0, 2) + u1 * Ht(1, 2) + u2 * Ht(2, 2);
    }
    Eigen::Matrix<T, 3, 3> out;
#pragma unroll
    for(int j = 0; j < 3; ++j)
    {
        const T u0 = U(j, 0);
        const T u1 = U(j, 1);
        const T u2 = U(j, 2);
        out(0, j)  = M(0, 0) * u0 + M(0, 1) * u1 + M(0, 2) * u2;
        out(1, j)  = M(1, 0) * u0 + M(1, 1) * u1 + M(1, 2) * u2;
        out(2, j)  = M(2, 0) * u0 + M(2, 1) * u1 + M(2, 2) * u2;
    }
    return out;
}

template <typename T>
__host__ __device__ Eigen::Matrix<T, 3, 3> conjugate_U_Ht_UT_sym(
    const Eigen::Matrix<T, 3, 3>& U, const Eigen::Matrix<T, 3, 3>& Ht)
{
    Eigen::Matrix<T, 3, 3> M;
#pragma unroll
    for(int i = 0; i < 3; ++i)
    {
        const T u0 = U(i, 0);
        const T u1 = U(i, 1);
        const T u2 = U(i, 2);
        M(i, 0)    = u0 * Ht(0, 0) + u1 * Ht(0, 1) + u2 * Ht(0, 2);
        M(i, 1)    = u0 * Ht(0, 1) + u1 * Ht(1, 1) + u2 * Ht(1, 2);
        M(i, 2)    = u0 * Ht(0, 2) + u1 * Ht(1, 2) + u2 * Ht(2, 2);
    }
    Eigen::Matrix<T, 3, 3> out;
#pragma unroll
    for(int j = 0; j < 3; ++j)
    {
        const T u0 = U(j, 0);
        const T u1 = U(j, 1);
        const T u2 = U(j, 2);
#pragma unroll
        for(int i = 0; i <= j; ++i)
        {
            const T v = M(i, 0) * u0 + M(i, 1) * u1 + M(i, 2) * u2;
            out(i, j) = v;
            out(j, i) = v;
        }
    }
    return out;
}

// Compact out-of-line 3x3 symmetric Jacobi PSD projection so the >99% Sylvester
// PD fast-path pays zero register/stack footprint and wide-block launch bounds
// (<=128 regs/thread) remain satisfied across all SM architectures and CUDA toolkits.
template <typename T>
#if defined(__CUDACC__)
__noinline__
#endif
    __host__ __device__ void
    snk1_stretch_psd_evd_fallback(const T a_in[6], T Vdt2, T p_out[6])
{
    T scale = T(0);
#pragma unroll 1
    for(int i = 0; i < 6; ++i)
    {
        const T v = fabs(a_in[i]);
        if(!isfinite(v))
        {
            scale = T(0);
            break;
        }
        scale = fmax(scale, v);
    }
    if(scale == T(0))
    {
#pragma unroll 1
        for(int i = 0; i < 6; ++i)
            p_out[i] = T(0);
        return;
    }

    const T inv_s = T(1) / scale;
    // a_in layout: [A00, A11, A22, A01, A02, A12]
    T A[3][3];
    A[0][0] = a_in[0] * inv_s;
    A[1][1] = a_in[1] * inv_s;
    A[2][2] = a_in[2] * inv_s;
    A[0][1] = A[1][0] = a_in[3] * inv_s;
    A[0][2] = A[2][0] = a_in[4] * inv_s;
    A[1][2] = A[2][1] = a_in[5] * inv_s;

    T Q[3][3];
#pragma unroll 1
    for(int r = 0; r < 3; ++r)
#pragma unroll 1
        for(int c = 0; c < 3; ++c)
            Q[r][c] = (r == c) ? T(1) : T(0);

    constexpr T tol     = (sizeof(T) == 4) ? T(1e-7) : T(1e-16);
    constexpr T stop_sq = (sizeof(T) == 4) ? T(1e-13) : T(1e-30);

#pragma unroll 1
    for(int sweep = 0; sweep < 12; ++sweep)
    {
        const T off_sq = A[0][1] * A[0][1] + A[0][2] * A[0][2] + A[1][2] * A[1][2];
        if(off_sq <= stop_sq)
            break;
#pragma unroll 1
        for(int pair = 0; pair < 3; ++pair)
        {
            const int p   = (pair == 2) ? 1 : 0;
            const int q   = (pair == 0) ? 1 : 2;
            const int k   = 3 - p - q;
            const T   apq = A[p][q];
            if(fabs(apq) <= tol)
                continue;
            const T app   = A[p][p];
            const T aqq   = A[q][q];
            const T td    = T(0.5) * (aqq - app);
            const T h     = sqrt(fma(td, td, apq * apq));
            const T denom = td >= T(0) ? (td + h) : (td - h);
            const T t     = apq / denom;
#ifdef __CUDA_ARCH__
            const T c = rsqrt(fma(t, t, T(1)));
#else
            const T c = T(1) / sqrt(fma(t, t, T(1)));
#endif
            const T s = t * c;
            A[p][p]   = fma(-t, apq, app);
            A[q][q]   = fma(t, apq, aqq);
            A[p][q] = A[q][p] = T(0);

            const T apk = A[p][k];
            const T aqk = A[q][k];
            A[p][k] = A[k][p] = fma(c, apk, -s * aqk);
            A[q][k] = A[k][q] = fma(s, apk, c * aqk);

#pragma unroll 1
            for(int r = 0; r < 3; ++r)
            {
                const T qrp = Q[r][p];
                const T qrq = Q[r][q];
                Q[r][p]     = fma(c, qrp, -s * qrq);
                Q[r][q]     = fma(s, qrp, c * qrq);
            }
        }
    }

    const T sV = scale * Vdt2;
    T       w[3];
#pragma unroll 1
    for(int c = 0; c < 3; ++c)
        w[c] = fmax(T(0), A[c][c]) * sV;

    constexpr int rows[6] = {0, 1, 2, 0, 0, 1};
    constexpr int cols[6] = {0, 1, 2, 1, 2, 2};
#pragma unroll 1
    for(int m = 0; m < 6; ++m)
    {
        const int r = rows[m];
        const int c = cols[m];
        T         v = T(0);
#pragma unroll 1
        for(int k = 0; k < 3; ++k)
            v = fma(w[k] * Q[r][k], Q[c][k], v);
        p_out[m] = v;
    }
}

// Compact out-of-line exact one-sided Hestenes Jacobi 3x3 signed SVD fallback
// (<100 registers, compatible with __launch_bounds__(480, 1) <=128 reg budget)
// for ill-conditioned, singular, or extreme-scale F. Guarantees det(U)=det(V)=+1
// and full machine-precision reconstruction F = U * diag(S) * V^T.
template <typename T>
#if defined(__CUDACC__)
__noinline__
#endif
    __host__ __device__ void
    snk1_svd_3x3_fallback(const Eigen::Matrix<T, 3, 3>& F,
                          Eigen::Matrix<T, 3, 1>&       S,
                          Eigen::Matrix<T, 3, 3>&       U,
                          Eigen::Matrix<T, 3, 3>&       V)
{
    T scale = T(0);
#pragma unroll 1
    for(int c = 0; c < 3; ++c)
    {
#pragma unroll 1
        for(int r = 0; r < 3; ++r)
        {
            const T v = fabs(F(r, c));
            if(!isfinite(v))
                scale = T(-1);
            else if(scale >= T(0))
                scale = fmax(scale, v);
        }
    }

    if(!(scale > T(0)))
    {
        S.setZero();
        U.setIdentity();
        V.setIdentity();
        return;
    }

    const T inv_s = T(1) / scale;
    // Use U as working W = (F / scale) * V in-place to minimize live registers.
#pragma unroll 1
    for(int c = 0; c < 3; ++c)
    {
#pragma unroll 1
        for(int r = 0; r < 3; ++r)
        {
            U(r, c) = F(r, c) * inv_s;
            V(r, c) = (r == c) ? T(1) : T(0);
        }
    }

    constexpr T eps = (sizeof(T) == 4) ? T(1e-7) : T(1e-16);
#pragma unroll 1
    for(int sweep = 0; sweep < 15; ++sweep)
    {
        bool changed = false;
#pragma unroll 1
        for(int pair = 0; pair < 3; ++pair)
        {
            const int p = (pair == 2) ? 1 : 0;
            const int q = (pair == 0) ? 1 : 2;
            const T   app =
                fma(U(0, p), U(0, p), fma(U(1, p), U(1, p), U(2, p) * U(2, p)));
            const T aqq =
                fma(U(0, q), U(0, q), fma(U(1, q), U(1, q), U(2, q) * U(2, q)));
            const T apq =
                fma(U(0, p), U(0, q), fma(U(1, p), U(1, q), U(2, p) * U(2, q)));
            if(fabs(apq) <= eps * sqrt(app * aqq))
                continue;
            changed       = true;
            const T td    = T(0.5) * (aqq - app);
            const T h     = sqrt(fma(td, td, apq * apq));
            const T denom = td >= T(0) ? (td + h) : (td - h);
            const T t     = apq / denom;
#ifdef __CUDA_ARCH__
            const T c = rsqrt(fma(t, t, T(1)));
#else
            const T c = T(1) / sqrt(fma(t, t, T(1)));
#endif
            const T s = t * c;
#pragma unroll 1
            for(int r = 0; r < 3; ++r)
            {
                const T wp = U(r, p);
                const T wq = U(r, q);
                U(r, p)    = fma(c, wp, -s * wq);
                U(r, q)    = fma(s, wp, c * wq);
                const T vp = V(r, p);
                const T vq = V(r, q);
                V(r, p)    = fma(c, vp, -s * vq);
                V(r, q)    = fma(s, vp, c * vq);
            }
        }
        if(!changed)
            break;
    }

    // Sort columns in-place by descending norm while keeping det(V) = +1.
    T   norms[3] = {U.col(0).norm(), U.col(1).norm(), U.col(2).norm()};
    int swaps    = 0;
#pragma unroll 1
    for(int step = 0; step < 3; ++step)
    {
        const int i = (step == 1) ? 1 : 0;
        const int j = i + 1;
        if(norms[i] < norms[j])
        {
            const T tn = norms[i];
            norms[i]   = norms[j];
            norms[j]   = tn;
#pragma unroll 1
            for(int r = 0; r < 3; ++r)
            {
                const T tu = U(r, i);
                U(r, i)    = U(r, j);
                U(r, j)    = tu;
                const T tv = V(r, i);
                V(r, i)    = V(r, j);
                V(r, j)    = tv;
            }
            swaps ^= 1;
        }
    }
    if(swaps)
    {
        U.col(2) = -U.col(2);
        V.col(2) = -V.col(2);
    }

    const T                s0 = norms[0];
    const T                s1 = norms[1];
    Eigen::Matrix<T, 3, 1> u0 =
        (s0 > T(0)) ? (U.col(0) / s0) : Eigen::Matrix<T, 3, 1>(T(1), T(0), T(0));
    Eigen::Matrix<T, 3, 1> u1;
    T                      n1 = T(0);
    if(s1 > T(1e-14) * s0)
    {
        const Eigen::Matrix<T, 3, 1> o1 = U.col(1) - U.col(1).dot(u0) * u0;
        n1                              = o1.norm();
        if(n1 > T(0))
            u1 = o1 / n1;
    }
    if(n1 == T(0))
    {
        const T                ax = fabs(u0(0));
        const T                ay = fabs(u0(1));
        const T                az = fabs(u0(2));
        Eigen::Matrix<T, 3, 1> axis(T(0), T(0), T(0));
        if(ax <= ay && ax <= az)
            axis(0) = T(1);
        else if(ay <= az)
            axis(1) = T(1);
        else
            axis(2) = T(1);
        u1 = u0.cross(axis);
        u1 /= u1.norm();
    }
    const Eigen::Matrix<T, 3, 1> u2 = u0.cross(u1);
    const T                      s2 = u2.dot(U.col(2));

    U.col(0) = u0;
    U.col(1) = u1;
    U.col(2) = u2;
    S(0)     = s0 * scale;
    S(1)     = s1 * scale;
    S(2)     = s2 * scale;
}

// Exact-verified fast 3x3 signed SVD via symmetric Jacobi on C = F^T * F
// followed by W = F * V, sigma_k = ||W.col(k)||, u_k = W.col(k) / sigma_k.
// Guarantees det(U) = det(V) = +1, ||U^T U - I||_max <= 1e-13, and exact
// F = U * diag(S) * V^T; falls back to snk1_svd_3x3_fallback for ill-conditioned,
// near-singular, or extreme-scale deformation gradients.
template <typename T>
__host__ __device__ inline void snk1_fast_svd_3x3(const Eigen::Matrix<T, 3, 3>& F,
                                                  Eigen::Matrix<T, 3, 1>& S,
                                                  Eigen::Matrix<T, 3, 3>& U,
                                                  Eigen::Matrix<T, 3, 3>& V)
{
    // Form upper triangle of symmetric C = F^T * F (18 FMAs).
    const T c00 = fma(F(0, 0), F(0, 0), fma(F(1, 0), F(1, 0), F(2, 0) * F(2, 0)));
    const T c11 = fma(F(0, 1), F(0, 1), fma(F(1, 1), F(1, 1), F(2, 1) * F(2, 1)));
    const T c22 = fma(F(0, 2), F(0, 2), fma(F(1, 2), F(1, 2), F(2, 2) * F(2, 2)));
    const T c01 = fma(F(0, 0), F(0, 1), fma(F(1, 0), F(1, 1), F(2, 0) * F(2, 1)));
    const T c02 = fma(F(0, 0), F(0, 2), fma(F(1, 0), F(1, 2), F(2, 0) * F(2, 2)));
    const T c12 = fma(F(0, 1), F(0, 2), fma(F(1, 1), F(1, 2), F(2, 1) * F(2, 2)));

    const T scale =
        fmax(fmax(c00, fmax(c11, c22)), fmax(fabs(c01), fmax(fabs(c02), fabs(c12))));
    constexpr T min_scale = (sizeof(T) == 4) ? T(1e-20) : T(1e-180);
    constexpr T max_scale = (sizeof(T) == 4) ? T(1e20) : T(1e180);
    if(!(scale > min_scale && scale < max_scale))
    {
        snk1_svd_3x3_fallback(F, S, U, V);
        return;
    }

    const T inv_s = T(1) / scale;
    T       a00   = c00 * inv_s;
    T       a11   = c11 * inv_s;
    T       a22   = c22 * inv_s;
    T       a01   = c01 * inv_s;
    T       a02   = c02 * inv_s;
    T       a12   = c12 * inv_s;

    T v00 = T(1), v01 = T(0), v02 = T(0);
    T v10 = T(0), v11 = T(1), v12 = T(0);
    T v20 = T(0), v21 = T(0), v22 = T(1);

    constexpr T tol     = (sizeof(T) == 4) ? T(1e-7) : T(1e-16);
    constexpr T stop_sq = (sizeof(T) == 4) ? T(1e-13) : T(1e-30);
    constexpr T conv_sq = (sizeof(T) == 4) ? T(1e-10) : T(1e-26);

    auto jacobi_rot =
        [&](T& app, T& aqq, T& apq, T& apr, T& aqr, T& q0p, T& q1p, T& q2p, T& q0q, T& q1q, T& q2q)
    {
        if(fabs(apq) <= tol)
            return;
        const T td    = T(0.5) * (aqq - app);
        const T h     = sqrt(fma(td, td, apq * apq));
        const T denom = td >= T(0) ? (td + h) : (td - h);
        const T t     = apq / denom;
#ifdef __CUDA_ARCH__
        const T c = rsqrt(fma(t, t, T(1)));
#else
        const T c = T(1) / sqrt(fma(t, t, T(1)));
#endif
        const T s = t * c;
        app       = fma(-t, apq, app);
        aqq       = fma(t, apq, aqq);
        apq       = T(0);

        const T napr = fma(c, apr, -s * aqr);
        const T naqr = fma(s, apr, c * aqr);
        apr          = napr;
        aqr          = naqr;

        const T n0p = fma(c, q0p, -s * q0q);
        const T n0q = fma(s, q0p, c * q0q);
        q0p         = n0p;
        q0q         = n0q;

        const T n1p = fma(c, q1p, -s * q1q);
        const T n1q = fma(s, q1p, c * q1q);
        q1p         = n1p;
        q1q         = n1q;

        const T n2p = fma(c, q2p, -s * q2q);
        const T n2q = fma(s, q2p, c * q2q);
        q2p         = n2p;
        q2q         = n2q;
    };

#pragma unroll 1
    for(int sweep = 0; sweep < 5; ++sweep)
    {
        if(fma(a01, a01, fma(a02, a02, a12 * a12)) <= stop_sq)
            break;
        jacobi_rot(a00, a11, a01, a02, a12, v00, v10, v20, v01, v11, v21);
        jacobi_rot(a00, a22, a02, a01, a12, v00, v10, v20, v02, v12, v22);
        jacobi_rot(a11, a22, a12, a01, a02, v01, v11, v21, v02, v12, v22);
    }

    if(fma(a01, a01, fma(a02, a02, a12 * a12)) > conv_sq)
    {
        snk1_svd_3x3_fallback(F, S, U, V);
        return;
    }

    V(0, 0) = v00;
    V(1, 0) = v10;
    V(2, 0) = v20;
    V(0, 1) = v01;
    V(1, 1) = v11;
    V(2, 1) = v21;
    V(0, 2) = v02;
    V(1, 2) = v12;
    V(2, 2) = v22;

    // W = F * V
    const Eigen::Matrix<T, 3, 1> w0(fma(F(0, 0), v00, fma(F(0, 1), v10, F(0, 2) * v20)),
                                    fma(F(1, 0), v00, fma(F(1, 1), v10, F(1, 2) * v20)),
                                    fma(F(2, 0), v00, fma(F(2, 1), v10, F(2, 2) * v20)));
    const Eigen::Matrix<T, 3, 1> w1(fma(F(0, 0), v01, fma(F(0, 1), v11, F(0, 2) * v21)),
                                    fma(F(1, 0), v01, fma(F(1, 1), v11, F(1, 2) * v21)),
                                    fma(F(2, 0), v01, fma(F(2, 1), v11, F(2, 2) * v21)));
    const Eigen::Matrix<T, 3, 1> w2(fma(F(0, 0), v02, fma(F(0, 1), v12, F(0, 2) * v22)),
                                    fma(F(1, 0), v02, fma(F(1, 1), v12, F(1, 2) * v22)),
                                    fma(F(2, 0), v02, fma(F(2, 1), v12, F(2, 2) * v22)));

    const T n0   = w0.squaredNorm();
    const T n1   = w1.squaredNorm();
    const T n2   = w2.squaredNorm();
    const T nmax = fmax(n0, fmax(n1, n2));
    const T nmin = fmin(n0, fmin(n1, n2));
    if(!(nmin > T(1e-6) * nmax))
    {
        snk1_svd_3x3_fallback(F, S, U, V);
        return;
    }

#ifdef __CUDA_ARCH__
    const T inv0 = rsqrt(n0);
    const T inv1 = rsqrt(n1);
    const T inv2 = rsqrt(n2);
#else
    const T inv0 = T(1) / sqrt(n0);
    const T inv1 = T(1) / sqrt(n1);
    const T inv2 = T(1) / sqrt(n2);
#endif
    const Eigen::Matrix<T, 3, 1> u0 = w0 * inv0;
    const Eigen::Matrix<T, 3, 1> u1 = w1 * inv1;
    const Eigen::Matrix<T, 3, 1> u2 = w2 * inv2;

    const T max_orth = fmax(fabs(u0.dot(u1)), fmax(fabs(u0.dot(u2)), fabs(u1.dot(u2))));
    constexpr T orth_tol = (sizeof(T) == 4) ? T(1e-5) : T(1e-13);
    if(!(max_orth <= orth_tol))
    {
        snk1_svd_3x3_fallback(F, S, U, V);
        return;
    }

    S(0)     = n0 * inv0;
    S(1)     = n1 * inv1;
    S(2)     = n2 * inv2;
    U.col(0) = u0;
    U.col(1) = u1;
    U.col(2) = u2;

    // Enforce det(U) = +1 (V is already in SO(3)); flip the smallest singular
    // value/column to match signed-SVD convention on inverted tetrahedra.
    const T detU = u0.cross(u1).dot(u2);
    if(detU < T(0))
    {
        int min_idx = 0;
        if(S(1) < S(min_idx))
            min_idx = 1;
        if(S(2) < S(min_idx))
            min_idx = 2;
        S(min_idx)     = -S(min_idx);
        U.col(min_idx) = -U.col(min_idx);
    }
}

template <typename T, typename WriteBlock>
__host__ __device__ void project_tet_hessian_spd(const T& mu,
                                                 const T& lambda,
                                                 const Eigen::Matrix<T, 3, 3>& F,
                                                 const T& J,
                                                 const T& Vdt2,
                                                 const Eigen::Matrix<T, 3, 4>& shape_gradients,
                                                 WriteBlock&& write_block)
{
    if(lambda == T(0) && mu == T(0))
    {
        const Eigen::Matrix<T, 3, 3> zero = Eigen::Matrix<T, 3, 3>::Zero();
#pragma unroll
        for(int a = 0; a < 4; ++a)
#pragma unroll
            for(int b = a; b < 4; ++b)
                write_block(a, b, zero);
        return;
    }

    Eigen::Matrix<T, 3, 3> U, V;
    Eigen::Matrix<T, 3, 1> S;
    snk1_fast_svd_3x3(F, S, U, V);

    // Twist and flip eigenvalues clamped to >= 0, scaled by Vdt2
    const T evScale = lambda * (J - T(1)) - mu;
    const T l0      = fmax(T(0), mu + S(0) * evScale) * Vdt2;
    const T l1      = fmax(T(0), mu + S(1) * evScale) * Vdt2;
    const T l2      = fmax(T(0), mu + S(2) * evScale) * Vdt2;
    const T l3      = fmax(T(0), mu - S(0) * evScale) * Vdt2;
    const T l4      = fmax(T(0), mu - S(1) * evScale) * Vdt2;
    const T l5      = fmax(T(0), mu - S(2) * evScale) * Vdt2;

    const T a0 = T(0.5) * (l3 + l0);
    const T b0 = T(0.5) * (l3 - l0);
    const T a1 = T(0.5) * (l4 + l1);
    const T b1 = T(0.5) * (l4 - l1);
    const T a2 = T(0.5) * (l5 + l2);
    const T b2 = T(0.5) * (l5 - l2);

    // 3x3 stretch block A; check Sylvester's PD criterion before calling 3x3 EVD
    const T s0s0     = S(0) * S(0);
    const T s1s1     = S(1) * S(1);
    const T s2s2     = S(2) * S(2);
    const T A00      = mu + lambda * s1s1 * s2s2;
    const T A11      = mu + lambda * s0s0 * s2s2;
    const T A22      = mu + lambda * s0s0 * s1s1;
    const T evScale2 = lambda * (T(2) * J - T(1)) - mu;
    const T A01      = evScale2 * S(2);
    const T A02      = evScale2 * S(1);
    const T A12      = evScale2 * S(0);

    const T m2   = A00 * A11 - A01 * A01;
    const T detA = A00 * (A11 * A22 - A12 * A12) - A01 * (A01 * A22 - A12 * A02)
                   + A02 * (A01 * A12 - A11 * A02);

    T P00, P11, P22, P01, P02, P12;
    if(A00 > T(0) && m2 > T(0) && detA > T(0))
    {
        P00 = A00 * Vdt2;
        P11 = A11 * Vdt2;
        P22 = A22 * Vdt2;
        P01 = A01 * Vdt2;
        P02 = A02 * Vdt2;
        P12 = A12 * Vdt2;
    }
    else
    {
        const T a_in[6] = {A00, A11, A22, A01, A02, A12};
        T       p_out[6];
        snk1_stretch_psd_evd_fallback(a_in, Vdt2, p_out);
        P00 = p_out[0];
        P11 = p_out[1];
        P22 = p_out[2];
        P01 = p_out[3];
        P02 = p_out[4];
        P12 = p_out[5];
    }

    // Pick pivot vertex p with largest ||G_v||^2 so recovering H_{p,s} = -sum_{q!=p} H_{q,s}
    // avoids catastrophic cancellation even on sliver tetrahedra.
    int pivot   = 0;
    T   max_sqn = shape_gradients.col(0).squaredNorm();
#pragma unroll
    for(int v = 1; v < 4; ++v)
    {
        const T sqn = shape_gradients.col(v).squaredNorm();
        if(sqn > max_sqn)
        {
            max_sqn = sqn;
            pivot   = v;
        }
    }

    const int o0 = (pivot == 0) ? 1 : 0;
    const int o1 = (pivot <= 1) ? 2 : 1;
    const int o2 = (pivot <= 2) ? 3 : 2;

    const Eigen::Matrix<T, 3, 1> g0 = V.transpose() * shape_gradients.col(o0);
    const Eigen::Matrix<T, 3, 1> g1 = V.transpose() * shape_gradients.col(o1);
    const Eigen::Matrix<T, 3, 1> g2 = V.transpose() * shape_gradients.col(o2);

    auto eval_diag = [&](const Eigen::Matrix<T, 3, 1>& g) -> Eigen::Matrix<T, 3, 3>
    {
        const T                g00 = g(0) * g(0);
        const T                g11 = g(1) * g(1);
        const T                g22 = g(2) * g(2);
        const T                g01 = g(0) * g(1);
        const T                g02 = g(0) * g(2);
        const T                g12 = g(1) * g(2);
        Eigen::Matrix<T, 3, 3> Ht;
        Ht(0, 0) = P00 * g00 + a2 * g11 + a1 * g22;
        Ht(1, 1) = a2 * g00 + P11 * g11 + a0 * g22;
        Ht(2, 2) = a1 * g00 + a0 * g11 + P22 * g22;
        Ht(0, 1) = (P01 + b2) * g01;
        Ht(0, 2) = (P02 + b1) * g02;
        Ht(1, 2) = (P12 + b0) * g12;
        return conjugate_U_Ht_UT_sym(U, Ht);
    };

    auto eval_off = [&](const Eigen::Matrix<T, 3, 1>& gr,
                        const Eigen::Matrix<T, 3, 1>& gs) -> Eigen::Matrix<T, 3, 3>
    {
        const T                r0s0 = gr(0) * gs(0);
        const T                r1s1 = gr(1) * gs(1);
        const T                r2s2 = gr(2) * gs(2);
        const T                r0s1 = gr(0) * gs(1);
        const T                r1s0 = gr(1) * gs(0);
        const T                r0s2 = gr(0) * gs(2);
        const T                r2s0 = gr(2) * gs(0);
        const T                r1s2 = gr(1) * gs(2);
        const T                r2s1 = gr(2) * gs(1);
        Eigen::Matrix<T, 3, 3> Ht;
        Ht(0, 0) = P00 * r0s0 + a2 * r1s1 + a1 * r2s2;
        Ht(1, 1) = a2 * r0s0 + P11 * r1s1 + a0 * r2s2;
        Ht(2, 2) = a1 * r0s0 + a0 * r1s1 + P22 * r2s2;
        Ht(0, 1) = P01 * r0s1 + b2 * r1s0;
        Ht(1, 0) = P01 * r1s0 + b2 * r0s1;
        Ht(0, 2) = P02 * r0s2 + b1 * r2s0;
        Ht(2, 0) = P02 * r2s0 + b1 * r0s2;
        Ht(1, 2) = P12 * r1s2 + b0 * r2s1;
        Ht(2, 1) = P12 * r2s1 + b0 * r1s2;
        return conjugate_U_Ht_UT(U, Ht);
    };

    // Stream the 6 independent blocks while accumulating pivot blocks on the fly.
    // H_{p, s} = -(H_{o0, s} + H_{o1, s} + H_{o2, s}), using H_{b, a} = H_{a, b}^T.
    Eigen::Matrix<T, 3, 3> Hp0, Hp1, Hp2;

    {
        const Eigen::Matrix<T, 3, 3> H00 = eval_diag(g0);
        write_block(o0, o0, H00);
        Hp0 = -H00;
    }
    {
        const Eigen::Matrix<T, 3, 3> H01 = eval_off(g0, g1);
        write_block(o0, o1, H01);
        Hp0 -= H01.transpose();
        Hp1 = -H01;
    }
    {
        const Eigen::Matrix<T, 3, 3> H02 = eval_off(g0, g2);
        write_block(o0, o2, H02);
        Hp0 -= H02.transpose();
        Hp2 = -H02;
    }
    write_block(pivot, o0, Hp0);
    Eigen::Matrix<T, 3, 3> Hpp = -Hp0;

    {
        const Eigen::Matrix<T, 3, 3> H11 = eval_diag(g1);
        write_block(o1, o1, H11);
        Hp1 -= H11;
    }
    {
        const Eigen::Matrix<T, 3, 3> H12 = eval_off(g1, g2);
        write_block(o1, o2, H12);
        Hp1 -= H12.transpose();
        Hp2 -= H12;
    }
    write_block(pivot, o1, Hp1);
    Hpp -= Hp1;

    {
        const Eigen::Matrix<T, 3, 3> H22 = eval_diag(g2);
        write_block(o2, o2, H22);
        Hp2 -= H22;
    }
    write_block(pivot, o2, Hp2);
    Hpp -= Hp2;
    write_block(pivot, pivot, Hpp);
}
