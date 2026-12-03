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
    template <int N, typename Workspace>
    UIPC_DEVICE void tridiagonalization_inplace_strided(Workspace& workspace,
                                                        Vector<Float, N - 1>& hcoeffs)
    {
        if constexpr(N <= 2)
        {
            if constexpr(N == 2)
                hcoeffs(0) = 0.0;
            return;
        }

        hcoeffs(N - 2) = 0.0;

        Float ref[N];
        Float work[N];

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
                ref[i]        = v;
                tail_sq       = fma(v, v, tail_sq);
            }

            Float beta = c0;
            Float tau  = 0.0;
            ref[0]     = 1.0;

            if(tail_sq != 0.0)
            {
                const Float norm = sqrt(fma(c0, c0, tail_sq));
                beta             = c0 >= 0.0 ? -norm : norm;
                const Float diff = c0 - beta;
                tau              = -diff / beta;
                const Float inv  = 1.0 / diff;
                for(int i = 1; i < remaining; ++i)
                {
                    ref[i] *= inv;
                    workspace(base + i, step) = ref[i];
                }

                // work = tau * A_sub * ref (reading only lower triangle of A_sub)
                for(int row = 0; row < remaining; ++row)
                {
                    Float sum = 0.0;
                    for(int col = 0; col < remaining; ++col)
                    {
                        const Float a = row >= col ?
                                            workspace(base + row, base + col) :
                                            workspace(base + col, base + row);
                        sum           = fma(a, ref[col], sum);
                    }
                    work[row] = tau * sum;
                }

                Float dot = 0.0;
                for(int row = 0; row < remaining; ++row)
                    dot = fma(work[row], ref[row], dot);

                const Float correction = -0.5 * tau * dot;
                for(int row = 0; row < remaining; ++row)
                    work[row] = fma(correction, ref[row], work[row]);

                // Lower-triangle rank-2 update: A_sub -= ref * work^T + work * ref^T
                for(int col = 0; col < remaining; ++col)
                {
                    const Float rc = ref[col];
                    const Float wc = work[col];
                    for(int row = col; row < remaining; ++row)
                    {
                        Float a = workspace(base + row, base + col);
                        a       = fma(-rc, work[row], a);
                        a       = fma(-wc, ref[row], a);
                        workspace(base + row, base + col) = a;
                    }
                }
            }

            workspace(base, step) = beta;
            hcoeffs(step)         = tau;
        }
    }

    template <int N, typename Workspace>
    UIPC_DEVICE void accumulate_householder_q_strided(Workspace& workspace,
                                                      const Vector<Float, N - 1>& hcoeffs)
    {
        Float ref[N];
        workspace(N - 1, N - 1) = 1.0;

#pragma unroll 1
        for(int step = N - 3; step >= 0; --step)
        {
            const int   base      = step + 1;
            const int   remaining = N - base;
            const Float tau       = hcoeffs(step);

            if(tau != 0.0)
            {
                for(int i = 1; i < remaining; ++i)
                    ref[i] = workspace(base + i, step);

                for(int col = base + 1; col < N; ++col)
                {
                    Float dot = 0.0;
                    for(int i = 1; i < remaining; ++i)
                        dot = fma(ref[i], workspace(base + i, col), dot);
                    const Float tdot     = tau * dot;
                    workspace(base, col) = -tdot;
                    for(int i = 1; i < remaining; ++i)
                        workspace(base + i, col) =
                            fma(-tdot, ref[i], workspace(base + i, col));
                }

                workspace(base, base) = 1.0 - tau;
                for(int i = 1; i < remaining; ++i)
                    workspace(base + i, base) = -tau * ref[i];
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
        Float td = (diag(end - 1) - diag(end)) * 0.5;
        Float e  = subdiag(end - 1);
        Float mu = diag(end);
        if(td == 0.0)
            mu -= Eigen::numext::abs(e);
        else if(e != 0.0)
        {
            const Float e2 = Eigen::numext::abs2(e);
            const Float h  = Eigen::numext::hypot(td, e);
            if(e2 == 0.0)
                mu -= e / ((td + (td > 0.0 ? h : -h)) / e);
            else
                mu -= e2 / (td + (td > 0.0 ? h : -h));
        }

        Float x = diag(start) - mu;
        Float z = subdiag(start);
        for(int k = start; k < end && z != 0.0; ++k)
        {
            Eigen::JacobiRotation<Float> rotation;
            rotation.makeGivens(x, z);
            const Float c = rotation.c();
            const Float s = rotation.s();

            const Float sdk  = s * diag(k) + c * subdiag(k);
            const Float dkp1 = s * subdiag(k) + c * diag(k + 1);
            diag(k)          = c * (c * diag(k) - s * subdiag(k))
                      - s * (c * subdiag(k) - s * diag(k + 1));
            diag(k + 1) = s * sdk + c * dkp1;
            subdiag(k)  = c * sdk - s * dkp1;

            if(k > start)
                subdiag(k - 1) = c * subdiag(k - 1) - s * z;

            x = subdiag(k);
            if(k < end - 1)
            {
                z              = -s * subdiag(k + 1);
                subdiag(k + 1) = c * subdiag(k + 1);
            }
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
                if(Eigen::numext::abs(subdiag(i)) < ConsiderAsZero)
                    subdiag(i) = 0.0;
                else
                {
                    const Float scaled_subdiag = PrecisionInverse * subdiag(i);
                    if(scaled_subdiag * scaled_subdiag
                       <= Eigen::numext::abs(diag(i)) + Eigen::numext::abs(diag(i + 1)))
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
    Vector<Float, N - 1> hcoeffs;

    // SelfAdjointEigenSolver treats only the lower triangle as authoritative.
    Float scale = 0.0;
    for(int col = 0; col < N; ++col)
    {
        for(int row = col; row < N; ++row)
        {
            const Float a = fabs(eigen_vectors(row, col));
            if(a > scale)
                scale = a;
        }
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

    fixed_bank_soa_evd_detail::tridiagonalization_inplace_strided<N>(eigen_vectors, hcoeffs);
    for(int i = 0; i < N; ++i)
        eigen_values(i) = eigen_vectors(i, i);
    for(int i = 0; i < N - 1; ++i)
        subdiag(i) = eigen_vectors(i + 1, i);
    fixed_bank_soa_evd_detail::accumulate_householder_q_strided<N>(eigen_vectors, hcoeffs);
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
