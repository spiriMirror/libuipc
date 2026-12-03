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

    const Float input_scale     = H.cwiseAbs().maxCoeff();
    const bool  normalize_input = input_scale > DBL_MAX / 8.0;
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

    const Float input_scale     = H.cwiseAbs().maxCoeff();
    const bool  normalize_input = input_scale > DBL_MAX / 8.0;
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
}  // namespace uipc::backend::cuda
