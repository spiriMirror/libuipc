/*
 * Portions adapted from Eigen 3.4.0:
 * Eigen/src/Eigenvalues/SelfAdjointEigenSolver.h (tridiagonal QR and driver),
 * Eigen/src/Eigenvalues/Tridiagonalization.h (Householder reduction).
 * Original source: https://gitlab.com/libeigen/eigen/-/tree/3.4.0
 *
 * Copyright (C) 2008-2010 Gael Guennebaud <gael.guennebaud@inria.fr>
 * Copyright (C) 2010 Jitse Niesen <jitse@maths.leeds.ac.uk>
 *
 * NVIDIA modifications: shared-memory fixed-bank SoA workspaces, stride-aware
 * coefficient access and transformations, and PSD clamping/reconstruction.
 * The NVIDIA copyright below applies to those modifications, not to the
 * original Eigen routines.
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: MPL-2.0
 *
 * This Source Code Form is subject to the terms of the Mozilla
 * Public License v. 2.0. If a copy of the MPL was not distributed
 * with this file, You can obtain one at http://mozilla.org/MPL/2.0/.
 */

#pragma once

#include <type_define.h>
#include <cuda_tool/eigen/evd.h>
#include <cfloat>

namespace uipc::backend::cuda
{
// One thread owns one EVD problem. Matrix coefficient e for lane l is stored
// at shared[e * LanePitch + l], so neighboring lanes access neighboring banks
// instead of spilling a private NxN Eigen workspace to local memory.
template <int N, int LanePitch>
using FixedBankSoAStride = Eigen::Stride<N * LanePitch, LanePitch>;

template <int N, int LanePitch>
using FixedBankSoAMap =
    Eigen::Map<Matrix<Float, N, N>, Eigen::Unaligned, FixedBankSoAStride<N, LanePitch>>;

namespace fixed_bank_soa_evd_detail
{
    UIPC_DEVICE inline Float fast_hypot(Float a, Float b)
    {
        const Float aa = fabs(a);
        const Float bb = fabs(b);
        const Float mx = aa > bb ? aa : bb;
        if(mx == 0.0)
            return 0.0;
        if(mx > 1e-150 && mx < 1e150)
            return sqrt(fma(aa, aa, bb * bb));
        const Float mn = aa > bb ? bb : aa;
        const Float r  = mn / mx;
        return mx * sqrt(fma(r, r, 1.0));
    }

    UIPC_DEVICE inline void fast_givens(Float x, Float z, Float& c, Float& s)
    {
        const Float ax = fabs(x);
        const Float az = fabs(z);
        const Float mx = ax > az ? ax : az;
        if(mx == 0.0)
        {
            c = 1.0;
            s = 0.0;
            return;
        }
        if(mx > 1e-150 && mx < 1e150)
        {
            const Float inv_r = rsqrt(fma(x, x, z * z));
            c                 = x * inv_r;
            s                 = -z * inv_r;
        }
        else
        {
            const Float xs    = x / mx;
            const Float zs    = z / mx;
            const Float inv_r = rsqrt(fma(xs, xs, zs * zs));
            c                 = xs * inv_r;
            s                 = -zs * inv_r;
        }
    }

    // In-place Householder tridiagonalization using ONLY the strict lower triangle
    // of `workspace` as input and storing `work[0..remaining-1]` + `hcoeffs[0..N-3]`
    // in the unused strict upper-triangle row 0 (`workspace(0, 1..N-1)`).
    // Zero local-memory arrays (`ref`/`work`/`hcoeffs`) are allocated.
    template <int N, typename Workspace>
    UIPC_DEVICE void tridiagonalization_inplace_strided(Workspace& workspace)
    {
        if constexpr(N <= 2)
            return;

#pragma unroll 1
        for(int step = 0; step < N - 2; ++step)
        {
            const int base      = step + 1;
            const int remaining = N - base;

            const Float c0      = workspace(base, step);
            Float       tail_sq = 0.0;
            for(int i = 1; i < remaining; ++i)
            {
                const Float v = workspace(base + i, step);
                tail_sq       = fma(v, v, tail_sq);
            }

            Float beta = c0;
            Float tau  = 0.0;

            if(tail_sq != 0.0)
            {
                const Float norm = sqrt(fma(c0, c0, tail_sq));
                beta             = c0 >= 0.0 ? -norm : norm;
                const Float diff = c0 - beta;
                tau              = -diff / beta;
                const Float inv  = 1.0 / diff;
                for(int i = 1; i < remaining; ++i)
                    workspace(base + i, step) *= inv;

                // Single-pass lower-triangle symmetric matvec: work = A_sub * ref
                // stored in workspace(0, base + 0 .. base + remaining - 1).
                // Note ref[0] == 1.0 and ref[i] == workspace(base + i, step) for i >= 1.
                {
                    Float w0 = workspace(base, base);
                    for(int row = 1; row < remaining; ++row)
                    {
                        const Float a            = workspace(base + row, base);
                        workspace(0, base + row) = a;
                        w0 = fma(a, workspace(base + row, step), w0);
                    }
                    workspace(0, base) = w0;
                }
                for(int col = 1; col < remaining; ++col)
                {
                    const Float rc = workspace(base + col, step);
                    Float       wcol =
                        fma(workspace(base + col, base + col), rc, workspace(0, base + col));
                    for(int row = col + 1; row < remaining; ++row)
                    {
                        const Float a = workspace(base + row, base + col);
                        workspace(0, base + row) = fma(a, rc, workspace(0, base + row));
                        wcol = fma(a, workspace(base + row, step), wcol);
                    }
                    workspace(0, base + col) = wcol;
                }

                // work *= tau and dot = work^T * ref
                const Float w0_scaled = tau * workspace(0, base);
                Float       dot       = w0_scaled;
                for(int row = 1; row < remaining; ++row)
                {
                    const Float wr           = tau * workspace(0, base + row);
                    workspace(0, base + row) = wr;
                    dot = fma(wr, workspace(base + row, step), dot);
                }

                const Float correction = -0.5 * tau * dot;
                const Float wc0        = w0_scaled + correction;
                workspace(0, base)     = wc0;
                for(int row = 1; row < remaining; ++row)
                    workspace(0, base + row) = fma(correction,
                                                   workspace(base + row, step),
                                                   workspace(0, base + row));

                // Lower-triangle rank-2 update: A_sub -= ref * work^T + work * ref^T
                workspace(base, base) = fma(-2.0, wc0, workspace(base, base));
                for(int row = 1; row < remaining; ++row)
                {
                    Float a = workspace(base + row, base) - workspace(0, base + row);
                    a = fma(-wc0, workspace(base + row, step), a);
                    workspace(base + row, base) = a;
                }
                for(int col = 1; col < remaining; ++col)
                {
                    const Float rc = workspace(base + col, step);
                    const Float wc = workspace(0, base + col);
                    for(int row = col; row < remaining; ++row)
                    {
                        Float a = workspace(base + row, base + col);
                        a       = fma(-rc, workspace(0, base + row), a);
                        a       = fma(-wc, workspace(base + row, step), a);
                        workspace(base + row, base + col) = a;
                    }
                }
            }

            workspace(base, step) = beta;
            workspace(0, base) = tau;  // hcoeffs[step], safe from later steps (base' > base)
        }
    }

    template <int N, typename Workspace>
    UIPC_DEVICE void accumulate_householder_q_strided(Workspace& workspace)
    {
        if constexpr(N == 1)
        {
            workspace(0, 0) = 1.0;
            return;
        }
        if constexpr(N == 2)
        {
            workspace(0, 0) = 1.0;
            workspace(1, 0) = 0.0;
            workspace(0, 1) = 0.0;
            workspace(1, 1) = 1.0;
            return;
        }

        workspace(N - 1, N - 1) = 1.0;

#pragma unroll 1
        for(int step = N - 3; step >= 0; --step)
        {
            const int   base      = step + 1;
            const int   remaining = N - base;
            const Float tau       = workspace(0, base);

            if(tau != 0.0)
            {
                for(int col = base + 1; col < N; ++col)
                {
                    Float dot = 0.0;
                    for(int i = 1; i < remaining; ++i)
                        dot = fma(workspace(base + i, step), workspace(base + i, col), dot);
                    const Float tdot     = tau * dot;
                    workspace(base, col) = -tdot;
                    for(int i = 1; i < remaining; ++i)
                        workspace(base + i, col) =
                            fma(-tdot, workspace(base + i, step), workspace(base + i, col));
                }

                workspace(base, base) = 1.0 - tau;
                for(int i = 1; i < remaining; ++i)
                    workspace(base + i, base) = -tau * workspace(base + i, step);
            }
            else
            {
                for(int col = base + 1; col < N; ++col)
                    workspace(base, col) = 0.0;
                workspace(base, base) = 1.0;
                for(int i = 1; i < remaining; ++i)
                    workspace(base + i, base) = 0.0;
            }
        }

        workspace(0, 0) = 1.0;
        for(int i = 1; i < N; ++i)
        {
            workspace(i, 0) = 0.0;
            workspace(0, i) = 0.0;
        }
    }

    template <int N, typename Workspace>
    UIPC_DEVICE void tridiagonal_qr_step_strided(Vector<Float, N>&     diag,
                                                 Vector<Float, N - 1>& subdiag,
                                                 int                   start,
                                                 int                   end,
                                                 Workspace&            q)
    {
        const Float td = (diag(end - 1) - diag(end)) * 0.5;
        const Float e  = subdiag(end - 1);
        Float       mu = diag(end);
        if(td == 0.0)
            mu -= fabs(e);
        else if(e != 0.0)
        {
            const Float e2 = e * e;
            const Float h  = fast_hypot(td, e);
            if(e2 == 0.0)
                mu -= e / ((td + (td > 0.0 ? h : -h)) / e);
            else
                mu -= e2 / (td + (td > 0.0 ? h : -h));
        }

        Float x = diag(start) - mu;
        Float z = subdiag(start);
        for(int k = start; k < end && z != 0.0; ++k)
        {
            Float c;
            Float s;
            fast_givens(x, z, c, s);

            const Float dk   = diag(k);
            const Float dk1  = diag(k + 1);
            const Float sk   = subdiag(k);
            const Float sdk  = fma(s, dk, c * sk);
            const Float dkp1 = fma(s, sk, c * dk1);
            diag(k)     = c * fma(c, dk, -s * sk) - s * fma(c, sk, -s * dk1);
            diag(k + 1) = fma(s, sdk, c * dkp1);
            const Float new_sk = fma(c, sdk, -s * dkp1);
            subdiag(k)         = new_sk;

            if(k > start)
                subdiag(k - 1) = fma(c, subdiag(k - 1), -s * z);

            x = new_sk;
            if(k < end - 1)
            {
                const Float sk1 = subdiag(k + 1);
                z               = -s * sk1;
                subdiag(k + 1)  = c * sk1;
            }
#pragma unroll
            for(int row = 0; row < N; ++row)
            {
                const Float qk   = q(row, k);
                const Float qkp1 = q(row, k + 1);
                q(row, k)        = fma(c, qk, -s * qkp1);
                q(row, k + 1)    = fma(s, qk, c * qkp1);
            }
        }
    }

    template <int N, bool SortEigenvalues, typename Workspace>
    UIPC_DEVICE Eigen::ComputationInfo compute_from_tridiagonal_strided(
        Vector<Float, N>& diag, Vector<Float, N - 1>& subdiag, Workspace& q)
    {
        int             end              = N - 1;
        int             start            = 0;
        int             iter             = 0;
        constexpr int   MaxIterations    = 30;
        constexpr Float ConsiderAsZero   = DBL_MIN;
        constexpr Float PrecisionInverse = 1.0 / DBL_EPSILON;

        while(end > 0)
        {
            for(int i = start; i < end; ++i)
            {
                if(fabs(subdiag(i)) < ConsiderAsZero)
                    subdiag(i) = 0.0;
                else
                {
                    const Float scaled_subdiag = PrecisionInverse * subdiag(i);
                    if(scaled_subdiag * scaled_subdiag <= fabs(diag(i)) + fabs(diag(i + 1)))
                        subdiag(i) = 0.0;
                }
            }

            while(end > 0 && subdiag(end - 1) == 0.0)
                --end;
            if(end <= 0)
                break;
            if(++iter > MaxIterations * N)
                break;

            start = end - 1;
            while(start > 0 && subdiag(start - 1) != 0.0)
                --start;

            // Exact one-shot closed-form symmetric 2x2 diagonalization when the
            // active unreduced block has size 2 (avoids 2-3 QR sweeps + shifts).
            if(start == end - 1)
            {
                const Float a     = diag(start);
                const Float d     = diag(end);
                const Float b     = subdiag(start);
                const Float td    = (d - a) * 0.5;
                const Float h     = fast_hypot(td, b);
                const Float denom = td >= 0.0 ? (td + h) : (td - h);
                const Float t     = (denom != 0.0) ? (b / denom) : 0.0;
                const Float c     = rsqrt(fma(t, t, 1.0));
                const Float s     = t * c;
                diag(start)       = fma(-t, b, a);
                diag(end)         = fma(t, b, d);
                subdiag(start)    = 0.0;
#pragma unroll
                for(int row = 0; row < N; ++row)
                {
                    const Float q0 = q(row, start);
                    const Float q1 = q(row, end);
                    q(row, start)  = fma(c, q0, -s * q1);
                    q(row, end)    = fma(s, q0, c * q1);
                }
                end = start - 1;
                continue;
            }

            tridiagonal_qr_step_strided<N>(diag, subdiag, start, end, q);
        }

        const Eigen::ComputationInfo info =
            iter <= MaxIterations * N ? Eigen::Success : Eigen::NoConvergence;
        if constexpr(SortEigenvalues)
        {
            if(info == Eigen::Success)
            {
                for(int i = 0; i < N - 1; ++i)
                {
                    int   selected = i;
                    Float value    = diag(i);
                    for(int j = i + 1; j < N; ++j)
                    {
                        if(diag(j) < value)
                        {
                            value    = diag(j);
                            selected = j;
                        }
                    }
                    if(selected != i)
                    {
                        const Float temporary = diag(i);
                        diag(i)               = diag(selected);
                        diag(selected)        = temporary;
                        for(int row = 0; row < N; ++row)
                        {
                            const Float tmp  = q(row, i);
                            q(row, i)        = q(row, selected);
                            q(row, selected) = tmp;
                        }
                    }
                }
            }
        }
        return info;
    }
}  // namespace fixed_bank_soa_evd_detail

template <int N, bool SortEigenvalues = true, typename Workspace>
UIPC_DEVICE bool selfadjoint_evd_fixed_bank_shared(Workspace& eigen_vectors,
                                                   Vector<Float, N>& eigen_values)
{
    Vector<Float, N - 1> subdiag;

    // SelfAdjointEigenSolver treats only the lower triangle as authoritative.
    Float scale    = 0.0;
    bool  all_zero = true;
    bool  bad      = false;
    for(int col = 0; col < N; ++col)
    {
        for(int row = col; row < N; ++row)
        {
            const Float a = fabs(eigen_vectors(row, col));
            if(!isfinite(a))
                bad = true;
            if(a != 0.0)
                all_zero = false;
            if(a > scale)
                scale = a;
        }
    }
    if(bad || all_zero)
    {
        eigen_values.setZero();
        for(int col = 0; col < N; ++col)
            for(int row = 0; row < N; ++row)
                eigen_vectors(row, col) = (row == col) ? 1.0 : 0.0;
        return !bad;
    }
    if(scale == 0.0)
        scale = 1.0;
    else
    {
        const Float inv_scale = 1.0 / scale;
        for(int col = 0; col < N; ++col)
            for(int row = col; row < N; ++row)
                eigen_vectors(row, col) *= inv_scale;
    }

    fixed_bank_soa_evd_detail::tridiagonalization_inplace_strided<N>(eigen_vectors);
    for(int i = 0; i < N; ++i)
        eigen_values(i) = eigen_vectors(i, i);
    for(int i = 0; i < N - 1; ++i)
        subdiag(i) = eigen_vectors(i + 1, i);
    fixed_bank_soa_evd_detail::accumulate_householder_q_strided<N>(eigen_vectors);
    const Eigen::ComputationInfo info =
        fixed_bank_soa_evd_detail::compute_from_tridiagonal_strided<N, SortEigenvalues>(
            eigen_values, subdiag, eigen_vectors);

    for(int i = 0; i < N; ++i)
    {
        const Float v   = eigen_values(i) * scale;
        eigen_values(i) = v < 0.0 ? 0.0 : v;
    }
    return info == Eigen::Success;
}

template <int N, typename Workspace, typename Output>
UIPC_DEVICE bool make_spd_fixed_bank_shared_upper_fma(Workspace& eigen_vectors, Output& projected)
{
    Vector<Float, N> eigen_values;
    const bool       success =
        selfadjoint_evd_fixed_bank_shared<N, false>(eigen_vectors, eigen_values);

    for(int row = 0; row < N; ++row)
    {
        for(int col = row; col < N; ++col)
        {
            Float value = 0.0;
#pragma unroll
            for(int k = 0; k < N; ++k)
            {
                const Float weighted_col = eigen_values(k) * eigen_vectors(col, k);
                value = fma(eigen_vectors(row, k), weighted_col, value);
            }
            projected(row, col) = value;
            projected(col, row) = value;
        }
    }
    return success;
}
}  // namespace uipc::backend::cuda
