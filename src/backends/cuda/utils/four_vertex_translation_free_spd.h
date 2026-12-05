/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once

#include <type_define.h>
#include <utils/fixed_bank_soa_evd.h>

namespace uipc::backend::cuda
{
namespace four_vertex_translation_free_spd_detail
{
    // Three non-translation columns of the normalized 4x4 Hadamard basis.
    // Keeping the signs explicit avoids materializing a 12x9 matrix.
    UIPC_DEVICE inline void four_to_relative(
        Float x0, Float x1, Float x2, Float x3, Float& r0, Float& r1, Float& r2)
    {
        r0 = x0 + x1 - x2 - x3;
        r1 = x0 - x1 + x2 - x3;
        r2 = x0 - x1 - x2 + x3;
    }

    UIPC_DEVICE inline void relative_to_four(
        Float r0, Float r1, Float r2, Float& x0, Float& x1, Float& x2, Float& x3)
    {
        x0 = r0 + r1 + r2;
        x1 = r0 - r1 - r2;
        x2 = -r0 + r1 - r2;
        x3 = -r0 - r1 + r2;
    }

    // Orthonormal 3x2 Helmert basis for the zero-sum subspace of R^3:
    // q0 = [1, -1, 0]^T / sqrt(2), q1 = [1, 1, -2]^T / sqrt(6).
    constexpr Float InvSqrt2 = 0.707106781186547524400844362104849039;
    constexpr Float InvSqrt6 = 0.408248290463863016366214012450981899;

    UIPC_DEVICE inline void three_to_relative(Float x0, Float x1, Float x2, Float& r0, Float& r1)
    {
        r0 = InvSqrt2 * (x0 - x1);
        r1 = InvSqrt6 * (x0 + x1 - Float(2) * x2);
    }

    UIPC_DEVICE inline void relative_to_three(Float r0, Float r1, Float& x0, Float& x1, Float& x2)
    {
        const Float a = InvSqrt2 * r0;
        const Float b = InvSqrt6 * r1;
        x0            = a + b;
        x1            = -a + b;
        x2            = Float(-2) * b;
    }
}  // namespace four_vertex_translation_free_spd_detail

/**
 * Remove the three known common-translation zero modes from a four-vertex
 * Hessian, solve the remaining 9D PSD projection, and lift its eigenvectors
 * back to 12D.  The caller must guarantee common-translation invariance.
 *
 * H is an in-place 12x12 fixed-bank workspace.  On return its first nine
 * columns hold lifted eigenvectors, its final three columns and eigenvalues
 * are zero, so the normal triplet writer can keep its existing 12D contract.
 */
template <int LanePitch, typename Workspace>
UIPC_DEVICE bool selfadjoint_evd_four_vertex_translation_free_fixed_bank(Workspace& H, Vector12& eigen_values)
{
    using namespace four_vertex_translation_free_spd_detail;

    // Each transform sums four coefficients before applying its 0.5 factor.
    // Across both transforms the largest intermediate is bounded by eight
    // times the largest input coefficient. Normalize only the extreme range:
    // the ordinary contact path keeps its existing floating-point operations.
    const Float input_scale = H.cwiseAbs().maxCoeff();
    const bool normalize_input = isfinite(input_scale) && input_scale > DBL_MAX / 8.0;
    if(normalize_input)
        H /= input_scale;

        // Form H * Q in the first nine logical 12D columns.
#pragma unroll
    for(int row = 0; row < 12; ++row)
    {
        Float input[12];
#pragma unroll
        for(int col = 0; col < 12; ++col)
            input[col] = H(row, col);
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            Float r0;
            Float r1;
            Float r2;
            four_to_relative(
                input[axis], input[3 + axis], input[6 + axis], input[9 + axis], r0, r1, r2);
            H(row, axis)     = 0.5 * r0;
            H(row, 3 + axis) = 0.5 * r1;
            H(row, 6 + axis) = 0.5 * r2;
        }
    }

    FixedBankSoAMap<9, LanePitch> reduced(H.data());

    // Form Q^T * H * Q and compact to the 9-stride workspace.  A destination
    // column always precedes any source column that has not been consumed.
#pragma unroll
    for(int col = 0; col < 9; ++col)
    {
        Float input[12];
#pragma unroll
        for(int row = 0; row < 12; ++row)
            input[row] = H(row, col);
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            Float r0;
            Float r1;
            Float r2;
            four_to_relative(
                input[axis], input[3 + axis], input[6 + axis], input[9 + axis], r0, r1, r2);
            reduced(axis, col)     = 0.5 * r0;
            reduced(3 + axis, col) = 0.5 * r1;
            reduced(6 + axis, col) = 0.5 * r2;
        }
    }

    Vector9    reduced_eigen_values;
    const bool success =
        selfadjoint_evd_fixed_bank_shared<9, false>(reduced, reduced_eigen_values);

    eigen_values.setZero();
#pragma unroll
    for(int i = 0; i < 9; ++i)
        eigen_values(i) = reduced_eigen_values(i);
    if(normalize_input)
        eigen_values.template head<9>() *= input_scale;

        // Lift the nine eigenvectors back to four vertices.  Reverse column order
        // keeps expanded 12-stride destinations from overwriting compact sources.
#pragma unroll
    for(int col = 8; col >= 0; --col)
    {
        Float input[9];
#pragma unroll
        for(int row = 0; row < 9; ++row)
            input[row] = reduced(row, col);
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            Float x0;
            Float x1;
            Float x2;
            Float x3;
            relative_to_four(input[axis], input[3 + axis], input[6 + axis], x0, x1, x2, x3);
            H(axis, col)     = 0.5 * x0;
            H(3 + axis, col) = 0.5 * x1;
            H(6 + axis, col) = 0.5 * x2;
            H(9 + axis, col) = 0.5 * x3;
        }
    }

#pragma unroll
    for(int col = 9; col < 12; ++col)
#pragma unroll
        for(int row = 0; row < 12; ++row)
            H(row, col) = 0.0;

    return success;
}

/**
 * Remove the three common-translation zero modes from a three-vertex (9D)
 * Hessian via the orthonormal Helmert basis, solve the remaining 6D PSD
 * projection, and lift its six eigenvectors back to 9D.
 */
template <int LanePitch, typename Workspace>
UIPC_DEVICE bool selfadjoint_evd_three_vertex_translation_free_fixed_bank(Workspace& H, Vector9& eigen_values)
{
    using namespace four_vertex_translation_free_spd_detail;

    const Float input_scale = H.cwiseAbs().maxCoeff();
    const bool normalize_input = isfinite(input_scale) && input_scale > DBL_MAX / 8.0;
    if(normalize_input)
        H /= input_scale;

        // Form H * Q in the first six logical 9D columns.
#pragma unroll
    for(int row = 0; row < 9; ++row)
    {
        Float input[9];
#pragma unroll
        for(int col = 0; col < 9; ++col)
            input[col] = H(row, col);
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            Float r0, r1;
            three_to_relative(input[axis], input[3 + axis], input[6 + axis], r0, r1);
            H(row, axis)     = r0;
            H(row, 3 + axis) = r1;
        }
    }

    FixedBankSoAMap<6, LanePitch> reduced(H.data());

    // Form Q^T * H * Q and compact into the 6-stride workspace.
#pragma unroll
    for(int col = 0; col < 6; ++col)
    {
        Float input[9];
#pragma unroll
        for(int row = 0; row < 9; ++row)
            input[row] = H(row, col);
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            Float r0, r1;
            three_to_relative(input[axis], input[3 + axis], input[6 + axis], r0, r1);
            reduced(axis, col)     = r0;
            reduced(3 + axis, col) = r1;
        }
    }

    Vector6    reduced_eigen_values;
    const bool success =
        selfadjoint_evd_fixed_bank_shared<6, false>(reduced, reduced_eigen_values);

    eigen_values.setZero();
#pragma unroll
    for(int i = 0; i < 6; ++i)
        eigen_values(i) = reduced_eigen_values(i);
    if(normalize_input)
        eigen_values.template head<6>() *= input_scale;

        // Lift six eigenvectors back to 9D in reverse column order to avoid aliasing.
#pragma unroll
    for(int col = 5; col >= 0; --col)
    {
        Float input[6];
#pragma unroll
        for(int row = 0; row < 6; ++row)
            input[row] = reduced(row, col);
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            Float x0, x1, x2;
            relative_to_three(input[axis], input[3 + axis], x0, x1, x2);
            H(axis, col)     = x0;
            H(3 + axis, col) = x1;
            H(6 + axis, col) = x2;
        }
    }

#pragma unroll
    for(int col = 6; col < 9; ++col)
#pragma unroll
        for(int row = 0; row < 9; ++row)
            H(row, col) = 0.0;

    return success;
}

/**
 * Remove the three common-translation zero modes from a two-vertex (6D)
 * Hessian via q0 = [1, -1]^T / sqrt(2), solve the remaining 3D PSD projection,
 * and lift its three eigenvectors back to 6D.
 */
template <int LanePitch, typename Workspace>
UIPC_DEVICE bool selfadjoint_evd_two_vertex_translation_free_fixed_bank(Workspace& H, Vector6& eigen_values)
{
    using namespace four_vertex_translation_free_spd_detail;

    const Float input_scale = H.cwiseAbs().maxCoeff();
    const bool normalize_input = isfinite(input_scale) && input_scale > DBL_MAX / 8.0;
    if(normalize_input)
        H /= input_scale;

    Float red_copy[3][3];
#pragma unroll
    for(int col = 0; col < 3; ++col)
    {
#pragma unroll
        for(int row = 0; row < 3; ++row)
        {
            red_copy[row][col] = Float(0.5)
                                 * (H(row, col) - H(row, 3 + col)
                                    - H(3 + row, col) + H(3 + row, 3 + col));
        }
    }

    FixedBankSoAMap<3, LanePitch> reduced(H.data());
#pragma unroll
    for(int col = 0; col < 3; ++col)
#pragma unroll
        for(int row = 0; row < 3; ++row)
            reduced(row, col) = red_copy[row][col];

    Vector3    reduced_eigen_values;
    const bool success =
        selfadjoint_evd_fixed_bank_shared<3, false>(reduced, reduced_eigen_values);

    eigen_values.setZero();
#pragma unroll
    for(int i = 0; i < 3; ++i)
        eigen_values(i) = reduced_eigen_values(i);
    if(normalize_input)
        eigen_values.template head<3>() *= input_scale;

#pragma unroll
    for(int col = 2; col >= 0; --col)
    {
        Float input[3];
#pragma unroll
        for(int row = 0; row < 3; ++row)
            input[row] = reduced(row, col);
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            const Float v    = InvSqrt2 * input[axis];
            H(axis, col)     = v;
            H(3 + axis, col) = -v;
        }
    }

#pragma unroll
    for(int col = 3; col < 6; ++col)
#pragma unroll
        for(int row = 0; row < 6; ++row)
            H(row, col) = 0.0;

    return success;
}

/**
 * Compact 9x9 workspace path for four-vertex (12D) translation-free Hessians:
 * reduces a dense 12x12 matrix M into a 9x9 FixedBankSoAMap via Q^T M Q in
 * registers without materializing a 12x12 shared-memory workspace (halving
 * shared memory from 36.9 KB to 20.7 KB per 32-thread CTA for 2x occupancy).
 *
 * Overflow-guarded: when max(|M|) > DBL_MAX / 64.0, M is scaled by 1/scale
 * before the 4-term Hadamard sums and remains scaled through EVD + lifting
 * until the final 3x3 block write-out, so intermediates never overflow.
 */
template <int LanePitch, typename Mat12>
UIPC_DEVICE inline void reduce_four_vertex_dense_to_9d_fixed_bank(
    const Mat12& M, FixedBankSoAMap<9, LanePitch>& H9, Float& out_scale, bool accumulate = false)
{
    using namespace four_vertex_translation_free_spd_detail;

    constexpr Float ScaleThreshold = DBL_MAX / 64.0;
    const Float     max_abs        = M.cwiseAbs().maxCoeff();
    Float           inv_s          = Float(1);
    if(!accumulate)
    {
        out_scale = (isfinite(max_abs) && max_abs > ScaleThreshold) ? max_abs : Float(1);
        if(out_scale != Float(1))
            inv_s = Float(1) / out_scale;
    }
    else
    {
        if(isfinite(max_abs) && max_abs > ScaleThreshold && max_abs > out_scale)
        {
            const Float ratio = out_scale / max_abs;
#pragma unroll
            for(int c = 0; c < 9; ++c)
#pragma unroll
                for(int r = 0; r < 9; ++r)
                    H9(r, c) *= ratio;
            out_scale = max_abs;
        }
        if(out_scale != Float(1))
            inv_s = Float(1) / out_scale;
    }

    // Stream 3 columns at a time (one axis of M * Q), reading each entry of M
    // exactly once with minimal register/stack footprint.
#pragma unroll
    for(int c_axis = 0; c_axis < 3; ++c_axis)
    {
        Float col0[12], col1[12], col2[12];
#pragma unroll
        for(int row = 0; row < 12; ++row)
        {
            Float r0, r1, r2;
            four_to_relative(M(row, c_axis) * inv_s,
                             M(row, 3 + c_axis) * inv_s,
                             M(row, 6 + c_axis) * inv_s,
                             M(row, 9 + c_axis) * inv_s,
                             r0,
                             r1,
                             r2);
            col0[row] = Float(0.5) * r0;
            col1[row] = Float(0.5) * r1;
            col2[row] = Float(0.5) * r2;
        }
        auto finish_col = [&](const Float(&col)[12], int dst_col)
        {
#pragma unroll
            for(int r_axis = 0; r_axis < 3; ++r_axis)
            {
                Float r0, r1, r2;
                four_to_relative(
                    col[r_axis], col[3 + r_axis], col[6 + r_axis], col[9 + r_axis], r0, r1, r2);
                if(accumulate)
                {
                    H9(r_axis, dst_col) += Float(0.5) * r0;
                    H9(3 + r_axis, dst_col) += Float(0.5) * r1;
                    H9(6 + r_axis, dst_col) += Float(0.5) * r2;
                }
                else
                {
                    H9(r_axis, dst_col)     = Float(0.5) * r0;
                    H9(3 + r_axis, dst_col) = Float(0.5) * r1;
                    H9(6 + r_axis, dst_col) = Float(0.5) * r2;
                }
            }
        };
        finish_col(col0, c_axis);
        finish_col(col1, 3 + c_axis);
        finish_col(col2, 6 + c_axis);
    }
}

/**
 * Solve 9D unsorted EVD in H9, reconstruct symmetric P = V diag(max(lam,0)) V^T
 * in 405 FMAs inside p9_scratch[81], lift H_12 = Q P Q^T directly into the 10
 * upper-triangular 3x3 triplet slots, rescaling by `scale` only at write-out.
 */
template <int LanePitch, typename TripletView>
UIPC_DEVICE inline bool project_four_vertex_9d_fixed_bank_and_write(
    FixedBankSoAMap<9, LanePitch>& H9,
    Float                          scale,
    Float*                         p9_scratch,
    const Vector4i&                stencil,
    TripletView&                   Hs,
    IndexT                         h_offset)
{
    Vector9    evals;
    const bool ok = selfadjoint_evd_fixed_bank_shared<9, false>(H9, evals);
#pragma unroll
    for(int k = 0; k < 9; ++k)
        evals(k) = (evals(k) < Float(0)) ? Float(0) : evals(k);

        // Reconstruct unscaled symmetric P (9x9) in p9_scratch (45 * 9 = 405 FMAs).
#pragma unroll
    for(int c = 0; c < 9; ++c)
    {
        Float vc[9];
#pragma unroll
        for(int k = 0; k < 9; ++k)
            vc[k] = H9(c, k) * evals(k);
#pragma unroll
        for(int r = 0; r <= c; ++r)
        {
            Float sum = Float(0);
#pragma unroll
            for(int k = 0; k < 9; ++k)
                sum = fma(H9(r, k), vc[k], sum);
            p9_scratch[r + 9 * c] = sum;
            p9_scratch[c + 9 * r] = sum;
        }
    }

    // Lift H_12 = Q * P * Q^T using the 4x3 Hadamard sign matrix s[v][m] in {+1,-1}.
    // Apply 0.5 at each contraction stage and multiply by `scale` last so finite
    // large outputs (up to ~1.2e308) cannot overflow intermediate sums.
    constexpr Float S[4][3] = {
        {Float(1), Float(1), Float(1)},
        {Float(1), Float(-1), Float(-1)},
        {Float(-1), Float(1), Float(-1)},
        {Float(-1), Float(-1), Float(1)},
    };

    IndexT slot = h_offset;
#pragma unroll
    for(int a = 0; a < 4; ++a)
    {
        // T_a[m](i, j) = 0.5 * sum_{p=0..2} S[a][p] * P(3*p + i, 3*m + j)
        Float Ta[3][3][3];
#pragma unroll
        for(int m = 0; m < 3; ++m)
#pragma unroll
            for(int i = 0; i < 3; ++i)
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
                    Ta[m][i][j] =
                        Float(0.5)
                        * (S[a][0] * p9_scratch[(0 + i) + 9 * (3 * m + j)]
                           + S[a][1] * p9_scratch[(3 + i) + 9 * (3 * m + j)]
                           + S[a][2] * p9_scratch[(6 + i) + 9 * (3 * m + j)]);
                }

#pragma unroll
        for(int b = a; b < 4; ++b)
        {
            Matrix3x3 H_ab;
#pragma unroll
            for(int i = 0; i < 3; ++i)
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
                    const Float unscaled =
                        Float(0.5)
                        * (S[b][0] * Ta[0][i][j] + S[b][1] * Ta[1][i][j]
                           + S[b][2] * Ta[2][i][j]);
                    H_ab(i, j) = unscaled * scale;
                }

            const IndexT ia = stencil(a);
            const IndexT ib = stencil(b);
            if(ia <= ib)
                Hs(slot++).write(ia, ib, H_ab);
            else
                Hs(slot++).write(ib, ia, H_ab.transpose());
        }
    }
    return ok;
}

/**
 * Zero-scratch streaming variant of project_four_vertex_9d_fixed_bank_and_write:
 * solves 9D unsorted EVD in H9, writes triplet (row, col) indices once, then
 * streams the 6 upper-triangle (r, c) axis pairs in 9 registers directly into
 * Hs.values() without any 81-double local-memory p9_scratch buffer.
 */
template <int LanePitch, typename TripletView>
UIPC_DEVICE inline bool project_four_vertex_9d_fixed_bank_and_write_direct(
    FixedBankSoAMap<9, LanePitch>& H9, Float scale, const Vector4i& stencil, TripletView& Hs, IndexT h_offset)
{
    using namespace four_vertex_translation_free_spd_detail;

    Vector9    evals;
    const bool ok = selfadjoint_evd_fixed_bank_shared<9, false>(H9, evals);

    const int2 sub_off  = Hs.submatrix_offset();
    auto       row_view = Hs.row_indices();
    auto       col_view = Hs.col_indices();
    auto       val_view = Hs.values();
    {
        int slot = 0;
#pragma unroll
        for(int a = 0; a < 4; ++a)
        {
#pragma unroll
            for(int b = a; b < 4; ++b)
            {
                const IndexT ia           = stencil(a);
                const IndexT ib           = stencil(b);
                row_view(h_offset + slot) = sub_off.x + (ia <= ib ? ia : ib);
                col_view(h_offset + slot) = sub_off.y + (ia <= ib ? ib : ia);
                ++slot;
            }
        }
    }

    for(int r = 0; r < 3; ++r)
    {
        for(int c = r; c < 3; ++c)
        {
            Float p[3][3];
            for(int q = 0; q < 3; ++q)
            {
                const int p_start = (r == c) ? q : 0;
                for(int pi = p_start; pi < 3; ++pi)
                {
                    Float acc = Float(0);
#pragma unroll
                    for(int k = 0; k < 9; ++k)
                    {
                        const Float wv = evals(k) * H9(3 * q + c, k);
                        acc            = fma(H9(3 * pi + r, k), wv, acc);
                    }
                    p[pi][q] = acc;
                    if(r == c && pi != q)
                        p[q][pi] = acc;
                }
            }

            // Apply 0.5 at each Hadamard contraction stage and multiply by `scale`
            // last so finite large outputs (up to ~1.2e308) cannot overflow.
            Float w[4][3];
#pragma unroll
            for(int q = 0; q < 3; ++q)
            {
                Float w0, w1, w2, w3;
                relative_to_four(p[0][q], p[1][q], p[2][q], w0, w1, w2, w3);
                w[0][q] = Float(0.5) * w0;
                w[1][q] = Float(0.5) * w1;
                w[2][q] = Float(0.5) * w2;
                w[3][q] = Float(0.5) * w3;
            }

            Float h[4][4];
#pragma unroll
            for(int a = 0; a < 4; ++a)
            {
                Float h0, h1, h2, h3;
                relative_to_four(w[a][0], w[a][1], w[a][2], h0, h1, h2, h3);
                h[a][0] = (Float(0.5) * h0) * scale;
                h[a][1] = (Float(0.5) * h1) * scale;
                h[a][2] = (Float(0.5) * h2) * scale;
                h[a][3] = (Float(0.5) * h3) * scale;
            }

            int slot = 0;
#pragma unroll
            for(int a = 0; a < 4; ++a)
            {
#pragma unroll
                for(int b = a; b < 4; ++b)
                {
                    const bool swap_ab = stencil(a) > stencil(b);
                    Matrix3x3& M       = val_view(h_offset + slot);
                    if(!swap_ab)
                    {
                        M(r, c) = h[a][b];
                        if(r < c)
                            M(c, r) = h[b][a];
                    }
                    else
                    {
                        M(r, c) = h[b][a];
                        if(r < c)
                            M(c, r) = h[a][b];
                    }
                    ++slot;
                }
            }
        }
    }
    return ok;
}

/**
 * Compact 6x6 workspace path for three-vertex (9D) translation-free Hessians
 * via the orthonormal Helmert basis, overflow-guarded and lifting in 126 FMAs.
 */
template <int LanePitch, typename Mat9>
UIPC_DEVICE inline void reduce_three_vertex_dense_to_6d_fixed_bank(
    const Mat9& M, FixedBankSoAMap<6, LanePitch>& H6, Float& out_scale)
{
    using namespace four_vertex_translation_free_spd_detail;

    constexpr Float ScaleThreshold = DBL_MAX / 64.0;
    const Float     max_abs        = M.cwiseAbs().maxCoeff();
    out_scale = (isfinite(max_abs) && max_abs > ScaleThreshold) ? max_abs : Float(1);
    const Float inv_s = out_scale != Float(1) ? (Float(1) / out_scale) : Float(1);

#pragma unroll
    for(int c_axis = 0; c_axis < 3; ++c_axis)
    {
        Float col0[9], col1[9];
#pragma unroll
        for(int row = 0; row < 9; ++row)
        {
            Float r0, r1;
            three_to_relative(M(row, c_axis) * inv_s,
                              M(row, 3 + c_axis) * inv_s,
                              M(row, 6 + c_axis) * inv_s,
                              r0,
                              r1);
            col0[row] = r0;
            col1[row] = r1;
        }
        auto finish_col = [&](const Float(&col)[9], int dst_col)
        {
#pragma unroll
            for(int r_axis = 0; r_axis < 3; ++r_axis)
            {
                Float r0, r1;
                three_to_relative(col[r_axis], col[3 + r_axis], col[6 + r_axis], r0, r1);
                H6(r_axis, dst_col)     = r0;
                H6(3 + r_axis, dst_col) = r1;
            }
        };
        finish_col(col0, c_axis);
        finish_col(col1, 3 + c_axis);
    }
}

template <int LanePitch, typename TripletView>
UIPC_DEVICE inline bool project_three_vertex_6d_fixed_bank_and_write(
    FixedBankSoAMap<6, LanePitch>& H6,
    Float                          scale,
    Float*                         p6_scratch,
    const Vector3i&                stencil,
    TripletView&                   Hs,
    IndexT                         h_offset)
{
    using namespace four_vertex_translation_free_spd_detail;

    Vector6    evals;
    const bool ok = selfadjoint_evd_fixed_bank_shared<6, false>(H6, evals);
#pragma unroll
    for(int k = 0; k < 6; ++k)
        evals(k) = (evals(k) < Float(0)) ? Float(0) : evals(k);

        // Reconstruct unscaled symmetric P (6x6) in p6_scratch (21 * 6 = 126 FMAs).
#pragma unroll
    for(int c = 0; c < 6; ++c)
    {
        Float vc[6];
#pragma unroll
        for(int k = 0; k < 6; ++k)
            vc[k] = H6(c, k) * evals(k);
#pragma unroll
        for(int r = 0; r <= c; ++r)
        {
            Float sum = Float(0);
#pragma unroll
            for(int k = 0; k < 6; ++k)
                sum = fma(H6(r, k), vc[k], sum);
            p6_scratch[r + 6 * c] = sum;
            p6_scratch[c + 6 * r] = sum;
        }
    }

    constexpr Float Q[3][2] = {
        {InvSqrt2, InvSqrt6},
        {-InvSqrt2, InvSqrt6},
        {Float(0), Float(-2) * InvSqrt6},
    };

    IndexT slot = h_offset;
#pragma unroll
    for(int a = 0; a < 3; ++a)
    {
        Float Ta[2][3][3];
#pragma unroll
        for(int m = 0; m < 2; ++m)
#pragma unroll
            for(int i = 0; i < 3; ++i)
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
                    Ta[m][i][j] = Q[a][0] * p6_scratch[(0 + i) + 6 * (3 * m + j)]
                                  + Q[a][1] * p6_scratch[(3 + i) + 6 * (3 * m + j)];
                }

#pragma unroll
        for(int b = a; b < 3; ++b)
        {
            Matrix3x3 H_ab;
#pragma unroll
            for(int i = 0; i < 3; ++i)
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
                    H_ab(i, j) = (Q[b][0] * Ta[0][i][j] + Q[b][1] * Ta[1][i][j]) * scale;
                }

            const IndexT ia = stencil(a);
            const IndexT ib = stencil(b);
            if(ia <= ib)
                Hs(slot++).write(ia, ib, H_ab);
            else
                Hs(slot++).write(ib, ia, H_ab.transpose());
        }
    }
    return ok;
}
}  // namespace uipc::backend::cuda
