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
#include <cuda_tool/linear_system.h>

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
    const Float input_scale     = H.cwiseAbs().maxCoeff();
    const bool  normalize_input = input_scale > DBL_MAX / 8.0;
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

    Vector9 reduced_eigen_values;
    const bool success = selfadjoint_evd_fixed_bank_shared<9>(reduced, reduced_eigen_values);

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

namespace translation_free_9d_detail
{
    UIPC_DEVICE inline Float hadamard_sign(int vertex, int rel_col)
    {
        // Row 0: (+1,+1,+1), Row 1: (+1,-1,-1), Row 2: (-1,+1,-1), Row 3: (-1,-1,+1)
        if(rel_col == 0)
            return vertex < 2 ? Float(1) : Float(-1);
        if(rel_col == 1)
            return (vertex == 0 || vertex == 2) ? Float(1) : Float(-1);
        return (vertex == 0 || vertex == 3) ? Float(1) : Float(-1);
    }

    UIPC_DEVICE inline Vector3 lift_vertex_from_9d(const auto& H9x9, int vertex, int mode)
    {
        const Float s0 = hadamard_sign(vertex, 0);
        const Float s1 = hadamard_sign(vertex, 1);
        const Float s2 = hadamard_sign(vertex, 2);
        Vector3     v;
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
        {
            v(axis) = Float(0.5)
                      * (s0 * H9x9(axis, mode) + s1 * H9x9(3 + axis, mode)
                         + s2 * H9x9(6 + axis, mode));
        }
        return v;
    }

    // Orthonormal 3-vertex translation-free basis Q3 (9x6):
    //   col 0: (+1/sqrt(2), -1/sqrt(2), 0)
    //   col 1: (+1/sqrt(6), +1/sqrt(6), -2/sqrt(6))
    UIPC_DEVICE inline Float three_vertex_coeff(int vertex, int rel_col)
    {
        constexpr Float inv_sqrt2 = 0.70710678118654752440;
        constexpr Float inv_sqrt6 = 0.40824829046386301637;
        if(rel_col == 0)
            return vertex == 0 ? inv_sqrt2 : (vertex == 1 ? -inv_sqrt2 : Float(0));
        return vertex < 2 ? inv_sqrt6 : Float(-2) * inv_sqrt6;
    }

    UIPC_DEVICE inline Vector3 lift_vertex_from_6d(const auto& H6x6, int vertex, int mode)
    {
        const Float c0 = three_vertex_coeff(vertex, 0);
        const Float c1 = three_vertex_coeff(vertex, 1);
        Vector3     v;
#pragma unroll
        for(int axis = 0; axis < 3; ++axis)
            v(axis) = c0 * H6x6(axis, mode) + c1 * H6x6(3 + axis, mode);
        return v;
    }
}  // namespace translation_free_9d_detail

// Zero the lower triangle of a 9x9 shared workspace (all that EVD reads).
template <typename Workspace9>
UIPC_DEVICE inline void zero_lower_9d(Workspace9& H9x9)
{
#pragma unroll
    for(int row = 0; row < 9; ++row)
#pragma unroll
        for(int col = 0; col <= row; ++col)
            H9x9(row, col) = Float(0);
}

// Accumulate a symmetric diagonal 3x3 block H_{u,u} into the lower triangle of
// the 9x9 Hadamard-reduced workspace H9x9 = Q^T H Q.
template <typename Workspace9>
UIPC_DEVICE inline void accumulate_four_vertex_diag_block_to_9d(Workspace9& H9x9,
                                                                int u,
                                                                const Matrix3x3& B)
{
    using namespace translation_free_9d_detail;
    const Float s[3] = {hadamard_sign(u, 0), hadamard_sign(u, 1), hadamard_sign(u, 2)};
#pragma unroll
    for(int a = 0; a < 3; ++a)
    {
#pragma unroll
        for(int b = 0; b <= a; ++b)
        {
            const Float coeff = Float(0.25) * s[a] * s[b];
            const int   rbase = 3 * a;
            const int   cbase = 3 * b;
#pragma unroll
            for(int r = 0; r < 3; ++r)
            {
                const int c_end = (a == b) ? (r + 1) : 3;
#pragma unroll
                for(int c = 0; c < c_end; ++c)
                    H9x9(rbase + r, cbase + c) += coeff * B(r, c);
            }
        }
    }
}

// Accumulate an off-diagonal 3x3 block H_{u,v} (and its symmetric twin H_{v,u}
// = B^T, with u != v) into the lower triangle of the 9x9 Hadamard workspace.
template <typename Workspace9>
UIPC_DEVICE inline void accumulate_four_vertex_offdiag_block_to_9d(
    Workspace9& H9x9, int u, int v, const Matrix3x3& B)
{
    using namespace translation_free_9d_detail;
    const Float su[3] = {hadamard_sign(u, 0), hadamard_sign(u, 1), hadamard_sign(u, 2)};
    const Float sv[3] = {hadamard_sign(v, 0), hadamard_sign(v, 1), hadamard_sign(v, 2)};
#pragma unroll
    for(int a = 0; a < 3; ++a)
    {
#pragma unroll
        for(int b = 0; b <= a; ++b)
        {
            const Float c1    = Float(0.25) * su[a] * sv[b];
            const Float c2    = Float(0.25) * sv[a] * su[b];
            const int   rbase = 3 * a;
            const int   cbase = 3 * b;
#pragma unroll
            for(int r = 0; r < 3; ++r)
            {
                const int c_end = (a == b) ? (r + 1) : 3;
#pragma unroll
                for(int c = 0; c < c_end; ++c)
                    H9x9(rbase + r, cbase + c) += c1 * B(r, c) + c2 * B(c, r);
            }
        }
    }
}

// Accumulate alpha * (Q^T g) * (Q^T g)^T directly into the lower triangle of H9x9.
template <typename Workspace9>
UIPC_DEVICE inline void accumulate_four_vertex_rank1_to_9d(Workspace9&     H9x9,
                                                           const Vector12& g,
                                                           Float alpha)
{
    using namespace four_vertex_translation_free_spd_detail;
    Vector9 qg;
#pragma unroll
    for(int axis = 0; axis < 3; ++axis)
    {
        Float r0, r1, r2;
        four_to_relative(g(axis), g(3 + axis), g(6 + axis), g(9 + axis), r0, r1, r2);
        qg(axis)     = Float(0.5) * r0;
        qg(3 + axis) = Float(0.5) * r1;
        qg(6 + axis) = Float(0.5) * r2;
    }
#pragma unroll
    for(int row = 0; row < 9; ++row)
    {
        const Float a_r = alpha * qg(row);
#pragma unroll
        for(int col = 0; col <= row; ++col)
            H9x9(row, col) += a_r * qg(col);
    }
}

// Accumulate (Q^T u)(Q^T v)^T + (Q^T v)(Q^T u)^T directly into the lower triangle of H9x9.
template <typename Workspace9>
UIPC_DEVICE inline void accumulate_four_vertex_sym_rank2_to_9d(Workspace9& H9x9,
                                                               const Vector12& u,
                                                               const Vector12& v)
{
    using namespace four_vertex_translation_free_spd_detail;
    Vector9 qu, qv;
#pragma unroll
    for(int axis = 0; axis < 3; ++axis)
    {
        Float r0, r1, r2;
        four_to_relative(u(axis), u(3 + axis), u(6 + axis), u(9 + axis), r0, r1, r2);
        qu(axis)     = Float(0.5) * r0;
        qu(3 + axis) = Float(0.5) * r1;
        qu(6 + axis) = Float(0.5) * r2;
        four_to_relative(v(axis), v(3 + axis), v(6 + axis), v(9 + axis), r0, r1, r2);
        qv(axis)     = Float(0.5) * r0;
        qv(3 + axis) = Float(0.5) * r1;
        qv(6 + axis) = Float(0.5) * r2;
    }
#pragma unroll
    for(int row = 0; row < 9; ++row)
    {
#pragma unroll
        for(int col = 0; col <= row; ++col)
            H9x9(row, col) += qu(row) * qv(col) + qv(row) * qu(col);
    }
}

// Accumulate alpha * Q^T * M12 * Q into the lower triangle of H9x9 without
// allocating any 12x12 shared memory buffer.
template <typename Workspace9>
UIPC_DEVICE inline void accumulate_four_vertex_dense_to_9d(Workspace9& H9x9,
                                                           const Matrix12x12& M,
                                                           Float alpha)
{
    using namespace four_vertex_translation_free_spd_detail;
    // Step 1: R(row, c) = 0.5 * (M * Q)(row, c) in registers column-by-column
    // to keep register footprint small, then apply Q^T on the left.
    for(int col_block = 0; col_block < 3; ++col_block)
    {
        for(int c_axis = 0; c_axis < 3; ++c_axis)
        {
            const int col = 3 * col_block + c_axis;
            Float     mq[12];
#pragma unroll
            for(int row = 0; row < 12; ++row)
            {
                Float r0, r1, r2;
                four_to_relative(M(row, c_axis),
                                 M(row, 3 + c_axis),
                                 M(row, 6 + c_axis),
                                 M(row, 9 + c_axis),
                                 r0,
                                 r1,
                                 r2);
                const Float val = col_block == 0 ? r0 : (col_block == 1 ? r1 : r2);
                mq[row] = Float(0.5) * alpha * val;
            }
#pragma unroll
            for(int r_axis = 0; r_axis < 3; ++r_axis)
            {
                Float r0, r1, r2;
                four_to_relative(
                    mq[r_axis], mq[3 + r_axis], mq[6 + r_axis], mq[9 + r_axis], r0, r1, r2);
                if(r_axis >= col)
                    H9x9(r_axis, col) += Float(0.5) * r0;
                if(3 + r_axis >= col)
                    H9x9(3 + r_axis, col) += Float(0.5) * r1;
                if(6 + r_axis >= col)
                    H9x9(6 + r_axis, col) += Float(0.5) * r2;
            }
        }
    }
}

// Reconstruct all 10 upper-triangular 3x3 triplets directly from a 9x9
// translation-free eigendecomposition in shared memory (20.7 KB for B=32 ->
// 4 warps/SM on sm_120), skipping non-positive modes and lifting on the fly.
template <typename Workspace9>
UIPC_DEVICE inline void write_four_vertex_psd_from_9d_evd(cuda_tool::TripletMatrixView<Float, 3> H3x3s,
                                                          IndexT triplet_offset,
                                                          const Vector4i& indices,
                                                          const Workspace9& H9x9,
                                                          const Vector9& eigen_values)
{
    using namespace translation_free_9d_detail;
    IndexT offset = triplet_offset;
    for(int ii = 0; ii < 4; ++ii)
    {
        for(int jj = ii; jj < 4; ++jj)
        {
            int L = ii;
            int R = jj;
            if(indices(L) > indices(R))
            {
                int tmp = L;
                L       = R;
                R       = tmp;
            }

            Matrix3x3 H = Matrix3x3::Zero();
            for(int k = 0; k < 9; ++k)
            {
                const Float lam = eigen_values(k);
                if(lam <= Float(0))
                    continue;
                const Vector3 vL = lift_vertex_from_9d(H9x9, L, k);
                const Vector3 vR = (L == R) ? vL : lift_vertex_from_9d(H9x9, R, k);
                const Vector3 wR = lam * vR;
#pragma unroll
                for(int r = 0; r < 3; ++r)
#pragma unroll
                    for(int c = 0; c < 3; ++c)
                        H(r, c) = fma(vL(r), wR(c), H(r, c));
            }
            H3x3s(offset++).write(indices(L), indices(R), H);
        }
    }
}

// Reduce a translation-invariant 3-vertex 9x9 Hessian (ddBddD * g * g^T +
// dBdD * HessD) directly into the lower triangle of a 6x6 shared workspace.
template <typename Workspace6>
UIPC_DEVICE inline void reduce_three_vertex_hessian_to_6d(Workspace6& H6x6,
                                                          const Matrix9x9& HessD,
                                                          Float          dBdD,
                                                          const Vector9& GradD,
                                                          Float          ddBddD)
{
    using namespace translation_free_9d_detail;
    constexpr Float inv_sqrt2 = 0.70710678118654752440;
    constexpr Float inv_sqrt6 = 0.40824829046386301637;

    Vector6 qg;
#pragma unroll
    for(int axis = 0; axis < 3; ++axis)
    {
        const Float g0 = GradD(axis);
        const Float g1 = GradD(3 + axis);
        const Float g2 = GradD(6 + axis);
        qg(axis)       = inv_sqrt2 * (g0 - g1);
        qg(3 + axis)   = inv_sqrt6 * (g0 + g1 - Float(2) * g2);
    }

    for(int col_block = 0; col_block < 2; ++col_block)
    {
        for(int c_axis = 0; c_axis < 3; ++c_axis)
        {
            const int col = 3 * col_block + c_axis;
            Float     mq[9];
#pragma unroll
            for(int row = 0; row < 9; ++row)
            {
                const Float m0  = HessD(row, c_axis);
                const Float m1  = HessD(row, 3 + c_axis);
                const Float m2  = HessD(row, 6 + c_axis);
                const Float val = col_block == 0 ?
                                      inv_sqrt2 * (m0 - m1) :
                                      inv_sqrt6 * (m0 + m1 - Float(2) * m2);
                mq[row]         = dBdD * val;
            }
#pragma unroll
            for(int r_axis = 0; r_axis < 3; ++r_axis)
            {
                const Float r0 = inv_sqrt2 * (mq[r_axis] - mq[3 + r_axis]);
                const Float r1 =
                    inv_sqrt6 * (mq[r_axis] + mq[3 + r_axis] - Float(2) * mq[6 + r_axis]);
                if(r_axis >= col)
                    H6x6(r_axis, col) = r0 + ddBddD * qg(r_axis) * qg(col);
                if(3 + r_axis >= col)
                    H6x6(3 + r_axis, col) = r1 + ddBddD * qg(3 + r_axis) * qg(col);
            }
        }
    }
}

// Reconstruct all 6 upper-triangular 3x3 triplets directly from a 6x6
// 3-vertex translation-free eigendecomposition, skipping non-positive modes.
template <typename Workspace6>
UIPC_DEVICE inline void write_three_vertex_psd_from_6d_evd(cuda_tool::TripletMatrixView<Float, 3> H3x3s,
                                                           IndexT triplet_offset,
                                                           const Vector3i& indices,
                                                           const Workspace6& H6x6,
                                                           const Vector6& eigen_values)
{
    using namespace translation_free_9d_detail;
    IndexT offset = triplet_offset;
    for(int ii = 0; ii < 3; ++ii)
    {
        for(int jj = ii; jj < 3; ++jj)
        {
            int L = ii;
            int R = jj;
            if(indices(L) > indices(R))
            {
                int tmp = L;
                L       = R;
                R       = tmp;
            }

            Matrix3x3 H = Matrix3x3::Zero();
            for(int k = 0; k < 6; ++k)
            {
                const Float lam = eigen_values(k);
                if(lam <= Float(0))
                    continue;
                const Vector3 vL = lift_vertex_from_6d(H6x6, L, k);
                const Vector3 vR = (L == R) ? vL : lift_vertex_from_6d(H6x6, R, k);
                const Vector3 wR = lam * vR;
#pragma unroll
                for(int r = 0; r < 3; ++r)
#pragma unroll
                    for(int c = 0; c < 3; ++c)
                        H(r, c) = fma(vL(r), wR(c), H(r, c));
            }
            H3x3s(offset++).write(indices(L), indices(R), H);
        }
    }
}
}  // namespace uipc::backend::cuda
