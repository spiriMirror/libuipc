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

#include <app/app.h>

#include <contact_system/contact_models/codim_ipc_simplex_normal_contact_function.h>
#include <utils/four_vertex_translation_free_spd.h>
#include <utils/make_spd.h>
#include <utils/translation_free_warp_spd.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

using namespace uipc;
using namespace uipc::backend::cuda;

namespace
{
constexpr int PTCaseCount      = 7;
constexpr int EECaseCount      = 10;
constexpr int ParameterCount   = 3;
constexpr int ContactCaseCount = PTCaseCount + EECaseCount;
constexpr int CaseCount        = 1 + ParameterCount * ContactCaseCount;
constexpr int Dof              = 12;
// The production normal-contact Hessian path uses CTA8 / lane pitch 8.
constexpr int BlockSize = 8;
constexpr int LanePitch = 8;

template <typename T>
class DeviceAllocation
{
  public:
    explicit DeviceAllocation(std::size_t count)
    {
        CUDA_TOOL_CHECK(cudaMalloc(&m_data, count * sizeof(T)));
    }
    DeviceAllocation(const DeviceAllocation&)            = delete;
    DeviceAllocation& operator=(const DeviceAllocation&) = delete;
    ~DeviceAllocation()
    {
        if(m_data)
            cudaFree(m_data);
    }
    T* data() const { return m_data; }

  private:
    T* m_data = nullptr;
};

UIPC_DEVICE Float parameter_kappa(int parameter)
{
    return parameter == 0 ? 0.25 : parameter == 1 ? 2.0 : 64.0;
}

UIPC_DEVICE Float parameter_thickness(int parameter)
{
    return parameter == 0 ? 0.0 : parameter == 1 ? 0.05 : 0.075;
}

UIPC_DEVICE void make_synthetic(Matrix12x12& H)
{
    constexpr Float signs[4][3] = {
        {0.5, 0.5, 0.5}, {0.5, -0.5, -0.5}, {-0.5, 0.5, -0.5}, {-0.5, -0.5, 0.5}};
    Matrix9x9 relative;
#pragma unroll
    for(int row = 0; row < 9; ++row)
#pragma unroll
        for(int col = 0; col < 9; ++col)
            relative(row, col) =
                row == col ? Float(row - 4) : 0.03125 * Float(row + col + 1);

#pragma unroll
    for(int va = 0; va < 4; ++va)
#pragma unroll
        for(int aa = 0; aa < 3; ++aa)
#pragma unroll
            for(int vb = 0; vb < 4; ++vb)
#pragma unroll
                for(int ab = 0; ab < 3; ++ab)
                {
                    Float value = 0.0;
#pragma unroll
                    for(int ma = 0; ma < 3; ++ma)
#pragma unroll
                        for(int mb = 0; mb < 3; ++mb)
                            value += signs[va][ma] * relative(3 * ma + aa, 3 * mb + ab)
                                     * signs[vb][mb];
                    H(3 * va + aa, 3 * vb + ab) = value;
                }
}

UIPC_DEVICE void make_pt(Matrix12x12& H, int topology, int parameter)
{
    using namespace sym::codim_ipc_simplex_contact;
    const Vector4i flags[PTCaseCount] = {{1, 1, 0, 0},
                                         {1, 0, 1, 0},
                                         {1, 0, 0, 1},
                                         {1, 1, 1, 0},
                                         {1, 1, 0, 1},
                                         {1, 0, 1, 1},
                                         {1, 1, 1, 1}};
    const Vector3  P{0.0, 0.0, 0.1};
    const Vector3  T0{-1.0, -1.0, 0.0};
    const Vector3  T1{1.0, -1.0, 0.0};
    const Vector3  T2{0.0, 1.0, 0.0};
    Vector12       G;
    PT_barrier_gradient_hessian(
        G, H, flags[topology], parameter_kappa(parameter), 5.0, parameter_thickness(parameter), P, T0, T1, T2);
}

UIPC_DEVICE void make_ee(Matrix12x12& H, int topology, int parameter)
{
    using namespace sym::codim_ipc_simplex_contact;
    const Vector4i flags[EECaseCount - 1] = {{1, 0, 1, 0},
                                             {1, 0, 0, 1},
                                             {0, 1, 1, 0},
                                             {0, 1, 0, 1},
                                             {1, 0, 1, 1},
                                             {0, 1, 1, 1},
                                             {1, 1, 1, 0},
                                             {1, 1, 0, 1},
                                             {1, 1, 1, 1}};
    const Vector3  rest_a0{-1.0, 0.0, 0.1};
    const Vector3  rest_a1{1.0, 0.0, 0.1};
    const Vector3  rest_b0{0.0, -1.0, 0.0};
    const Vector3  rest_b1{0.0, 1.0, 0.0};
    Vector3        a0 = rest_a0;
    Vector3        a1 = rest_a1;
    Vector3        b0 = rest_b0;
    Vector3        b1 = rest_b1;
    Vector4i       flag;
    if(topology < EECaseCount - 1)
        flag = flags[topology];
    else
    {
        b0   = Vector3{-0.75, 0.2, 0.0};
        b1   = Vector3{0.75, 0.2, 0.0};
        flag = Vector4i{1, 0, 1, 1};
    }
    Vector12 G;
    mollified_EE_barrier_gradient_hessian(G,
                                          H,
                                          flag,
                                          parameter_kappa(parameter),
                                          5.0,
                                          parameter_thickness(parameter),
                                          rest_a0,
                                          rest_a1,
                                          rest_b0,
                                          rest_b1,
                                          a0,
                                          a1,
                                          b0,
                                          b1);
}

__global__ void generate_cases_kernel(Float* raw)
{
    const int index = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(index >= CaseCount)
        return;
    Matrix12x12 H;
    if(index == 0)
        make_synthetic(H);
    else
    {
        const int contact   = index - 1;
        const int parameter = contact / ContactCaseCount;
        const int topology  = contact % ContactCaseCount;
        if(topology < PTCaseCount)
            make_pt(H, topology, parameter);
        else
            make_ee(H, topology - PTCaseCount, parameter);
    }
#pragma unroll
    for(int col = 0; col < Dof; ++col)
#pragma unroll
        for(int row = 0; row < Dof; ++row)
            raw[std::size_t(index) * Dof * Dof + col * Dof + row] = H(row, col);
}

template <bool Reduced, int Count = CaseCount>
__global__ void project_cases_kernel(const Float* raw, Float* projected, int* status)
{
    __shared__ Float workspace_storage[Dof * Dof * LanePitch];
    const int        index = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(index >= Count)
        return;
    FixedBankSoAMap<Dof, LanePitch> H(workspace_storage + threadIdx.x);
    const std::size_t               offset = std::size_t(index) * Dof * Dof;
#pragma unroll
    for(int col = 0; col < Dof; ++col)
#pragma unroll
        for(int row = 0; row < Dof; ++row)
            H(row, col) = raw[offset + col * Dof + row];

    Vector12 eigenvalues;
    bool     success;
    if constexpr(Reduced)
        success =
            selfadjoint_evd_four_vertex_translation_free_fixed_bank<LanePitch>(H, eigenvalues);
    else
        success = selfadjoint_evd_fixed_bank_shared<Dof>(H, eigenvalues);

    bool finite = success;
#pragma unroll
    for(int col = 0; col < Dof; ++col)
#pragma unroll
        for(int row = 0; row < Dof; ++row)
        {
            Float value = 0.0;
#pragma unroll
            for(int k = 0; k < Dof; ++k)
                value = fma(H(row, k), eigenvalues(k) * H(col, k), value);
            projected[offset + col * Dof + row] = value;
            finite                              = finite && isfinite(value);
        }
    status[index] = finite ? 0 : 1;
}

Float max_translation_residual(const Float* matrix)
{
    Float result = 0.0;
    for(int row = 0; row < Dof; ++row)
        for(int axis = 0; axis < 3; ++axis)
        {
            Float value = 0.0;
            for(int vertex = 0; vertex < 4; ++vertex)
                value += matrix[(3 * vertex + axis) * Dof + row];
            result = std::max(result, std::abs(value));
        }
    return result;
}

template <int Verts>
Float max_translation_residual_n(const Float* matrix)
{
    constexpr int N      = 3 * Verts;
    Float         result = 0.0;
    for(int row = 0; row < N; ++row)
        for(int axis = 0; axis < 3; ++axis)
        {
            Float value = 0.0;
            for(int vertex = 0; vertex < Verts; ++vertex)
                value += matrix[(3 * vertex + axis) * N + row];
            result = std::max(result, std::abs(value));
        }
    return result;
}

constexpr int PECaseCount = 4;  // 1 synthetic + 3 PE flags
constexpr int PPCaseCount = 2;  // 1 synthetic + 1 PP flag

UIPC_DEVICE void make_pe_case(Matrix9x9& H, int idx)
{
    if(idx == 0)
    {
        // Indefinite translation-invariant 9x9 matrix via Helmert basis
        const Float Q[3][2] = {{0.70710678118654752440, 0.40824829046386301637},
                               {-0.70710678118654752440, 0.40824829046386301637},
                               {0.0, -0.81649658092772603273}};
        Matrix6x6   rel;
        for(int r = 0; r < 6; ++r)
            for(int c = 0; c < 6; ++c)
                rel(r, c) = (r == c) ? Float(r - 2.5) : 0.0625 * Float(r + c + 1);
        for(int va = 0; va < 3; ++va)
            for(int aa = 0; aa < 3; ++aa)
                for(int vb = 0; vb < 3; ++vb)
                    for(int ab = 0; ab < 3; ++ab)
                    {
                        Float v = 0.0;
                        for(int ma = 0; ma < 2; ++ma)
                            for(int mb = 0; mb < 2; ++mb)
                                v += Q[va][ma] * rel(3 * ma + aa, 3 * mb + ab)
                                     * Q[vb][mb];
                        H(3 * va + aa, 3 * vb + ab) = v;
                    }
        return;
    }
    using namespace sym::codim_ipc_simplex_contact;
    const Vector3i flags[3] = {{1, 1, 0}, {1, 0, 1}, {1, 1, 1}};
    const Vector3  P{0.1, 0.05, 0.08};
    const Vector3  E0{-1.0, 0.0, 0.0};
    const Vector3  E1{1.0, 0.0, 0.0};
    Vector9        G;
    PE_barrier_gradient_hessian(G, H, flags[idx - 1], 4.0, 5.0, 0.02, P, E0, E1);
}

UIPC_DEVICE void make_pp_case(Matrix6x6& H, int idx)
{
    if(idx == 0)
    {
        Matrix3x3 rel;
        rel << 3.0, 0.25, -0.5, 0.25, -2.0, 0.125, -0.5, 0.125, 0.5;
        H.block<3, 3>(0, 0) = 0.5 * rel;
        H.block<3, 3>(0, 3) = -0.5 * rel;
        H.block<3, 3>(3, 0) = -0.5 * rel;
        H.block<3, 3>(3, 3) = 0.5 * rel;
        return;
    }
    using namespace sym::codim_ipc_simplex_contact;
    const Vector2i flag{1, 1};
    const Vector3  P0{0.0, 0.0, 0.0};
    const Vector3  P1{0.03, 0.04, 0.05};
    Vector6        G;
    PP_barrier_gradient_hessian(G, H, flag, 4.0, 5.0, 0.02, P0, P1);
}

__global__ void generate_pe_cases_kernel(Float* raw)
{
    const int idx = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(idx >= PECaseCount)
        return;
    Matrix9x9 H;
    make_pe_case(H, idx);
    for(int c = 0; c < 9; ++c)
        for(int r = 0; r < 9; ++r)
            raw[std::size_t(idx) * 81 + c * 9 + r] = H(r, c);
}

__global__ void generate_pp_cases_kernel(Float* raw)
{
    const int idx = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(idx >= PPCaseCount)
        return;
    Matrix6x6 H;
    make_pp_case(H, idx);
    for(int c = 0; c < 6; ++c)
        for(int r = 0; r < 6; ++r)
            raw[std::size_t(idx) * 36 + c * 6 + r] = H(r, c);
}

template <int Verts, bool Reduced>
__global__ void project_n_cases_kernel(const Float* raw, Float* projected, int count)
{
    constexpr int    N = 3 * Verts;
    __shared__ Float workspace_storage[N * N * LanePitch];
    const int        index = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(index >= count)
        return;
    FixedBankSoAMap<N, LanePitch> H(workspace_storage + threadIdx.x);
    const std::size_t             offset = std::size_t(index) * N * N;
    for(int col = 0; col < N; ++col)
        for(int row = 0; row < N; ++row)
            H(row, col) = raw[offset + col * N + row];

    Vector<Float, N> eigenvalues;
    if constexpr(Reduced && Verts == 3)
        selfadjoint_evd_three_vertex_translation_free_fixed_bank<LanePitch>(H, eigenvalues);
    else if constexpr(Reduced && Verts == 2)
        selfadjoint_evd_two_vertex_translation_free_fixed_bank<LanePitch>(H, eigenvalues);
    else
        selfadjoint_evd_fixed_bank_shared<N>(H, eigenvalues);

    constexpr int ActiveCols = Reduced ? (N - 3) : N;
    for(int col = 0; col < N; ++col)
        for(int row = 0; row < N; ++row)
        {
            Float value = 0.0;
            for(int k = 0; k < ActiveCols; ++k)
                value = fma(H(row, k), eigenvalues(k) * H(col, k), value);
            projected[offset + col * N + row] = value;
        }
}

template <int Verts>
__global__ __launch_bounds__(32) void warp_project_n_cases_kernel(const Float* raw, Float* projected)
{
    constexpr int     N      = 3 * Verts;
    const int         index  = int(blockIdx.x);
    const int         lane   = int(threadIdx.x);
    const std::size_t offset = std::size_t(index) * N * N;

    __shared__ Float s_H[N * N];
    __shared__ Float s_tmp[N * (N - 3)];
    __shared__ Float s_A[(N - 3) * (N - 3)];
    __shared__ Float s_A2[(N - 3) * (N - 3)];
    __shared__ Float s_V[(N - 3) * (N - 3)];
    __shared__ Float s_V2[(N - 3) * (N - 3)];
    __shared__ Float s_P[(N - 3) * (N - 3)];
    __shared__ Float s_rot[warp_spd_rot_size<N - 3>];
    __shared__ int   s_part[N - 3];

    for(int e = lane; e < N * N; e += 32)
        s_H[e] = raw[offset + e];
    __syncwarp();

    if constexpr(Verts == 4)
        warp_project_four_vertex_translation_free_psd(
            s_H, s_tmp, s_A, s_A2, s_V, s_V2, s_P, s_rot, s_part, lane);
    else if constexpr(Verts == 3)
        warp_project_three_vertex_translation_free_psd(
            s_H, s_tmp, s_A, s_A2, s_V, s_V2, s_P, s_rot, s_part, lane);
    else
        warp_project_two_vertex_translation_free_psd(
            s_H, s_A, s_A2, s_V, s_V2, s_P, s_rot, s_part, lane);

    for(int e = lane; e < N * N; e += 32)
        projected[offset + e] = s_H[e];
}
}  // namespace

TEST_CASE("four-vertex normal-contact PSD reduction matches full EVD",
          "[cuda][contact][normal][translation_free_evd]")
{
    const std::size_t       matrix_values = std::size_t(CaseCount) * Dof * Dof;
    DeviceAllocation<Float> raw_device(matrix_values);
    DeviceAllocation<Float> full_device(matrix_values);
    DeviceAllocation<Float> reduced_device(matrix_values);
    DeviceAllocation<int>   full_status_device(CaseCount);
    DeviceAllocation<int>   reduced_status_device(CaseCount);

    generate_cases_kernel<<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
        raw_device.data());
    project_cases_kernel<false><<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
        raw_device.data(), full_device.data(), full_status_device.data());
    project_cases_kernel<true><<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
        raw_device.data(), reduced_device.data(), reduced_status_device.data());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());

    std::vector<Float> raw(matrix_values);
    std::vector<Float> full(matrix_values);
    std::vector<Float> reduced(matrix_values);
    std::vector<int>   full_status(CaseCount);
    std::vector<int>   reduced_status(CaseCount);
    CUDA_TOOL_CHECK(cudaMemcpy(
        raw.data(), raw_device.data(), matrix_values * sizeof(Float), cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(
        full.data(), full_device.data(), matrix_values * sizeof(Float), cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(reduced.data(),
                               reduced_device.data(),
                               matrix_values * sizeof(Float),
                               cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(full_status.data(),
                               full_status_device.data(),
                               CaseCount * sizeof(int),
                               cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(reduced_status.data(),
                               reduced_status_device.data(),
                               CaseCount * sizeof(int),
                               cudaMemcpyDeviceToHost));

    for(int index = 0; index < CaseCount; ++index)
    {
        const Float* raw_matrix  = raw.data() + std::size_t(index) * Dof * Dof;
        const Float* full_matrix = full.data() + std::size_t(index) * Dof * Dof;
        const Float* reduced_matrix = reduced.data() + std::size_t(index) * Dof * Dof;
        Float max_abs = 0.0;
        Float scale   = 0.0;
        for(int i = 0; i < Dof * Dof; ++i)
        {
            max_abs = std::max(max_abs, std::abs(full_matrix[i] - reduced_matrix[i]));
            scale = std::max(
                scale, std::max(std::abs(full_matrix[i]), std::abs(reduced_matrix[i])));
        }
        const Float tolerance = 2e-9 * (1.0 + scale);
        INFO("case=" << index << " max_abs=" << max_abs << " scale=" << scale);
        REQUIRE(full_status[index] == 0);
        REQUIRE(reduced_status[index] == 0);
        REQUIRE(max_translation_residual(raw_matrix) <= 1e-10 * (1.0 + scale));
        REQUIRE(max_translation_residual(reduced_matrix) <= tolerance);
        REQUIRE(max_abs <= tolerance);
    }
}

TEST_CASE("four-vertex PSD reduction avoids overflow in finite Hadamard sums",
          "[cuda][contact][normal][translation_free_evd]")
{
    // The input entries are at most 3e307, and the nonzero eigenvalue is
    // +/-1.2e308. Both are representable. Summing before multiplying by 0.5
    // in the second Hadamard transform nevertheless used to form +/-2.4e308.
    constexpr int Count              = 4;
    const Float   eigenvalues[Count] = {1.2e308, -1.2e308, 1e300, -1e300};
    Vector12      mode               = Vector12::Zero();
    mode(0) = mode(3) = 0.5;
    mode(6) = mode(9)                = -0.5;
    const Matrix12x12  projector     = mode * mode.transpose();
    const std::size_t  matrix_values = std::size_t(Count) * Dof * Dof;
    std::vector<Float> raw(matrix_values);
    for(int index = 0; index < Count; ++index)
        for(int col = 0; col < Dof; ++col)
            for(int row = 0; row < Dof; ++row)
                raw[std::size_t(index) * Dof * Dof + col * Dof + row] =
                    eigenvalues[index] * projector(row, col);

    DeviceAllocation<Float> raw_device(matrix_values);
    DeviceAllocation<Float> full_device(matrix_values);
    DeviceAllocation<Float> reduced_device(matrix_values);
    DeviceAllocation<int>   full_status_device(Count);
    DeviceAllocation<int>   reduced_status_device(Count);
    CUDA_TOOL_CHECK(cudaMemcpy(
        raw_device.data(), raw.data(), matrix_values * sizeof(Float), cudaMemcpyHostToDevice));
    project_cases_kernel<false, Count><<<1, BlockSize>>>(
        raw_device.data(), full_device.data(), full_status_device.data());
    project_cases_kernel<true, Count><<<1, BlockSize>>>(
        raw_device.data(), reduced_device.data(), reduced_status_device.data());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());

    std::vector<Float> full(matrix_values);
    std::vector<Float> reduced(matrix_values);
    std::vector<int>   full_status(Count);
    std::vector<int>   reduced_status(Count);
    CUDA_TOOL_CHECK(cudaMemcpy(
        full.data(), full_device.data(), matrix_values * sizeof(Float), cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(reduced.data(),
                               reduced_device.data(),
                               matrix_values * sizeof(Float),
                               cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(
        full_status.data(), full_status_device.data(), Count * sizeof(int), cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(reduced_status.data(),
                               reduced_status_device.data(),
                               Count * sizeof(int),
                               cudaMemcpyDeviceToHost));

    for(int index = 0; index < Count; ++index)
    {
        INFO("eigenvalue=" << eigenvalues[index]);
        REQUIRE(full_status[index] == 0);
        REQUIRE(reduced_status[index] == 0);
        const Float magnitude = std::abs(eigenvalues[index]);
        const Matrix12x12 expected = (eigenvalues[index] > 0.0 ? 1.0 : 0.0) * projector;
        // Normalize before differences, sums, or norms, so the oracle itself
        // cannot overflow merely because the finite Hessian is large.
        const Matrix12x12 full_normalized =
            Eigen::Map<const Matrix12x12>(full.data() + index * Dof * Dof) / magnitude;
        const Matrix12x12 reduced_normalized =
            Eigen::Map<const Matrix12x12>(reduced.data() + index * Dof * Dof) / magnitude;
        REQUIRE(full_normalized.allFinite());
        REQUIRE(reduced_normalized.allFinite());
        REQUIRE((full_normalized - expected).cwiseAbs().maxCoeff() <= 2e-12);
        REQUIRE((reduced_normalized - expected).cwiseAbs().maxCoeff() <= 2e-12);
        REQUIRE((reduced_normalized - full_normalized).cwiseAbs().maxCoeff() <= 2e-12);
        REQUIRE((reduced_normalized - reduced_normalized.transpose()).cwiseAbs().maxCoeff()
                <= 2e-12);
        REQUIRE(max_translation_residual(reduced_normalized.data()) <= 2e-12);
        Eigen::SelfAdjointEigenSolver<Matrix12x12> solver(reduced_normalized);
        REQUIRE(solver.info() == Eigen::Success);
        REQUIRE(solver.eigenvalues().minCoeff() >= -2e-12);
    }
}

TEST_CASE("three- and two-vertex and warp translation-free PSD reductions match full EVD",
          "[cuda][contact][normal][translation_free_evd]")
{
    // 1) Four-vertex warp-cooperative projection vs full 12x12 EVD
    {
        const std::size_t       vals = std::size_t(CaseCount) * 144;
        DeviceAllocation<Float> raw_d(vals);
        DeviceAllocation<Float> full_d(vals);
        DeviceAllocation<Float> warp_d(vals);
        DeviceAllocation<int>   status_d(CaseCount);

        generate_cases_kernel<<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
            raw_d.data());
        project_cases_kernel<false>
            <<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
                raw_d.data(), full_d.data(), status_d.data());
        warp_project_n_cases_kernel<4><<<CaseCount, 32>>>(raw_d.data(), warp_d.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());

        std::vector<Float> full(vals), warp(vals);
        CUDA_TOOL_CHECK(cudaMemcpy(full.data(), full_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(warp.data(), warp_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        for(int c = 0; c < CaseCount; ++c)
        {
            const Float* f       = full.data() + std::size_t(c) * 144;
            const Float* w       = warp.data() + std::size_t(c) * 144;
            Float        max_abs = 0.0, scale = 0.0;
            for(int i = 0; i < 144; ++i)
            {
                max_abs = std::max(max_abs, std::abs(f[i] - w[i]));
                scale = std::max(scale, std::max(std::abs(f[i]), std::abs(w[i])));
            }
            const Float tol = 2e-9 * (1.0 + scale);
            INFO("4v warp case=" << c << " max_abs=" << max_abs << " scale=" << scale);
            REQUIRE(max_translation_residual_n<4>(w) <= tol);
            REQUIRE(max_abs <= tol);
        }
    }

    // 2) Three-vertex (PE) thread-serial & warp-cooperative 9->6 vs full 9x9 EVD
    {
        const std::size_t       vals = std::size_t(PECaseCount) * 81;
        DeviceAllocation<Float> raw_d(vals);
        DeviceAllocation<Float> full_d(vals);
        DeviceAllocation<Float> red_d(vals);
        DeviceAllocation<Float> warp_d(vals);

        generate_pe_cases_kernel<<<1, BlockSize>>>(raw_d.data());
        project_n_cases_kernel<3, false>
            <<<1, BlockSize>>>(raw_d.data(), full_d.data(), PECaseCount);
        project_n_cases_kernel<3, true>
            <<<1, BlockSize>>>(raw_d.data(), red_d.data(), PECaseCount);
        warp_project_n_cases_kernel<3><<<PECaseCount, 32>>>(raw_d.data(), warp_d.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());

        std::vector<Float> full(vals), red(vals), warp(vals);
        CUDA_TOOL_CHECK(cudaMemcpy(full.data(), full_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(red.data(), red_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(warp.data(), warp_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        for(int c = 0; c < PECaseCount; ++c)
        {
            const Float* f     = full.data() + std::size_t(c) * 81;
            const Float* r     = red.data() + std::size_t(c) * 81;
            const Float* w     = warp.data() + std::size_t(c) * 81;
            Float        err_r = 0.0, err_w = 0.0, scale = 0.0;
            for(int i = 0; i < 81; ++i)
            {
                err_r = std::max(err_r, std::abs(f[i] - r[i]));
                err_w = std::max(err_w, std::abs(f[i] - w[i]));
                scale = std::max(scale, std::abs(f[i]));
            }
            const Float tol = 2e-9 * (1.0 + scale);
            INFO("3v case=" << c << " err_r=" << err_r << " err_w=" << err_w
                            << " scale=" << scale);
            REQUIRE(max_translation_residual_n<3>(r) <= tol);
            REQUIRE(max_translation_residual_n<3>(w) <= tol);
            REQUIRE(err_r <= tol);
            REQUIRE(err_w <= tol);
        }
    }

    // 3) Two-vertex (PP) thread-serial & warp-cooperative 6->3 vs full 6x6 EVD
    {
        const std::size_t       vals = std::size_t(PPCaseCount) * 36;
        DeviceAllocation<Float> raw_d(vals);
        DeviceAllocation<Float> full_d(vals);
        DeviceAllocation<Float> red_d(vals);
        DeviceAllocation<Float> warp_d(vals);

        generate_pp_cases_kernel<<<1, BlockSize>>>(raw_d.data());
        project_n_cases_kernel<2, false>
            <<<1, BlockSize>>>(raw_d.data(), full_d.data(), PPCaseCount);
        project_n_cases_kernel<2, true>
            <<<1, BlockSize>>>(raw_d.data(), red_d.data(), PPCaseCount);
        warp_project_n_cases_kernel<2><<<PPCaseCount, 32>>>(raw_d.data(), warp_d.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());

        std::vector<Float> full(vals), red(vals), warp(vals);
        CUDA_TOOL_CHECK(cudaMemcpy(full.data(), full_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(red.data(), red_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(warp.data(), warp_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        for(int c = 0; c < PPCaseCount; ++c)
        {
            const Float* f     = full.data() + std::size_t(c) * 36;
            const Float* r     = red.data() + std::size_t(c) * 36;
            const Float* w     = warp.data() + std::size_t(c) * 36;
            Float        err_r = 0.0, err_w = 0.0, scale = 0.0;
            for(int i = 0; i < 36; ++i)
            {
                err_r = std::max(err_r, std::abs(f[i] - r[i]));
                err_w = std::max(err_w, std::abs(f[i] - w[i]));
                scale = std::max(scale, std::abs(f[i]));
            }
            const Float tol = 2e-9 * (1.0 + scale);
            INFO("2v case=" << c << " err_r=" << err_r << " err_w=" << err_w
                            << " scale=" << scale);
            REQUIRE(max_translation_residual_n<2>(r) <= tol);
            REQUIRE(max_translation_residual_n<2>(w) <= tol);
            REQUIRE(err_r <= tol);
            REQUIRE(err_w <= tol);
        }
    }
}

TEST_CASE("warp_make_spd and warp translation-free PSD stay finite and PSD at extreme scales",
          "[cuda][spd][translation_free_evd]")
{
    constexpr int              Entries = Dof * Dof;
    const std::array<Float, 3> scales  = {1e-200, 1e200, 1.2e308};

    // Build a unit-scale indefinite 12x12 translation-free matrix by calling
    // generate_cases_kernel (case 0 is the synthetic indefinite matrix).
    DeviceAllocation<Float> base_d(std::size_t(CaseCount) * Entries);
    generate_cases_kernel<<<1, BlockSize>>>(base_d.data());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());

    std::vector<Float> base_all(std::size_t(CaseCount) * Entries);
    CUDA_TOOL_CHECK(cudaMemcpy(
        base_all.data(), base_d.data(), base_all.size() * sizeof(Float), cudaMemcpyDeviceToHost));

    // Reference PSD projection at unit scale via the host/device full path.
    DeviceAllocation<Float> unit_in_d(Entries);
    DeviceAllocation<Float> unit_ref_d(Entries);
    CUDA_TOOL_CHECK(cudaMemcpy(
        unit_in_d.data(), base_all.data(), Entries * sizeof(Float), cudaMemcpyHostToDevice));
    warp_project_n_cases_kernel<4><<<1, 32>>>(unit_in_d.data(), unit_ref_d.data());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());
    std::vector<Float> unit_ref(Entries);
    CUDA_TOOL_CHECK(cudaMemcpy(
        unit_ref.data(), unit_ref_d.data(), Entries * sizeof(Float), cudaMemcpyDeviceToHost));

    // Normalize case 0 so its max entry is exactly 1.0 before scaling to 1.2e308.
    Float case0_max = 0.0;
    for(int i = 0; i < Entries; ++i)
        case0_max = std::max(case0_max, std::abs(base_all[i]));
    REQUIRE(case0_max > 0.0);

    DeviceAllocation<Float> scaled_in_d(Entries);
    DeviceAllocation<Float> scaled_out_d(Entries);
    std::vector<Float>      scaled_in(Entries), scaled_out(Entries);

    for(Float target_scale : scales)
    {
        const Float factor = target_scale / case0_max;
        for(int i = 0; i < Entries; ++i)
            scaled_in[i] = base_all[i] * factor;

        CUDA_TOOL_CHECK(cudaMemcpy(
            scaled_in_d.data(), scaled_in.data(), Entries * sizeof(Float), cudaMemcpyHostToDevice));
        warp_project_n_cases_kernel<4>
            <<<1, 32>>>(scaled_in_d.data(), scaled_out_d.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());
        CUDA_TOOL_CHECK(cudaMemcpy(
            scaled_out.data(), scaled_out_d.data(), Entries * sizeof(Float), cudaMemcpyDeviceToHost));

        Float max_rel_err = 0.0;
        Float ref_max     = 0.0;
        for(int i = 0; i < Entries; ++i)
        {
            REQUIRE(std::isfinite(scaled_out[i]));
            const Float expected = unit_ref[i] * factor;
            ref_max              = std::max(ref_max, std::abs(expected));
            max_rel_err = std::max(max_rel_err, std::abs(scaled_out[i] - expected));
        }
        INFO("target_scale=" << target_scale << " max_abs_err=" << max_rel_err
                             << " ref_max=" << ref_max);
        REQUIRE(max_rel_err <= 1e-11 * ref_max);
    }
}

namespace
{
__global__ void warp_make_spd_12_direct_kernel(const Float* in, Float* out, int* sweeps_out)
{
    __shared__ Float A[12 * 12], A2[12 * 12], V[12 * 12], V2[12 * 12];
    __shared__ Float rot[warp_spd_rot_size<12>];
    __shared__ int   part[12];
    __shared__ Float P[12 * 12];
    const int        lane = threadIdx.x;
    for(int e = lane; e < 144; e += 32)
        A[e] = in[e];
    __syncwarp();
    const int sweeps = warp_make_spd<12>(A, A2, V, V2, rot, part, P, lane);
    for(int e = lane; e < 144; e += 32)
        out[e] = P[e];
    if(lane == 0)
        *sweeps_out = sweeps;
}
}  // namespace

TEST_CASE("warp_make_spd handles zero, subnormal, NaN, and Inf inputs cleanly", "[cuda][spd][warp_spd]")
{
    constexpr int           Entries = 144;
    DeviceAllocation<Float> in_d(Entries), out_d(Entries);
    DeviceAllocation<int>   sweeps_d(1);
    std::vector<Float>      in(Entries, 0.0), out(Entries, 0.0);
    int                     sweeps = -1;

    auto run_case = [&]()
    {
        CUDA_TOOL_CHECK(cudaMemcpy(in_d.data(), in.data(), Entries * sizeof(Float), cudaMemcpyHostToDevice));
        warp_make_spd_12_direct_kernel<<<1, 32>>>(
            in_d.data(), out_d.data(), sweeps_d.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());
        CUDA_TOOL_CHECK(cudaMemcpy(out.data(), out_d.data(), Entries * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(&sweeps, sweeps_d.data(), sizeof(int), cudaMemcpyDeviceToHost));
    };

    // 1) Zero matrix exits immediately with 0 sweeps and zero output.
    std::fill(in.begin(), in.end(), 0.0);
    run_case();
    REQUIRE(sweeps == 0);
    for(Float v : out)
        REQUIRE(v == 0.0);

    // 2) Subnormal diagonal indefinite matrix projects negative entry to 0 and keeps positive.
    const Float sub = 1e-312;
    std::fill(in.begin(), in.end(), 0.0);
    in[0]          = sub;
    in[1 + 1 * 12] = -sub;
    in[1 + 0 * 12] = 0.25 * sub;
    in[0 + 1 * 12] = 0.25 * sub;
    run_case();
    REQUIRE(sweeps > 0);
    REQUIRE(std::isfinite(out[0]));
    REQUIRE(out[0] > sub);
    REQUIRE(out[1 + 1 * 12] >= 0.0);
    REQUIRE(out[1 + 0 * 12] == out[0 + 1 * 12]);

    // 3) Matrix containing NaN exits in 0 sweeps while preserving NaN.
    std::fill(in.begin(), in.end(), 0.0);
    in[0]          = 1.0;
    in[5 + 3 * 12] = std::numeric_limits<Float>::quiet_NaN();
    run_case();
    REQUIRE(sweeps == 0);
    REQUIRE(std::isnan(out[5 + 3 * 12]));
    REQUIRE(std::isnan(out[3 + 5 * 12]));

    // 4) Matrix containing +Inf exits in 0 sweeps while preserving +Inf and finite entries.
    std::fill(in.begin(), in.end(), 0.0);
    in[0]          = 2.0;
    in[4 + 4 * 12] = std::numeric_limits<Float>::infinity();
    run_case();
    REQUIRE(sweeps == 0);
    REQUIRE(out[0] == 2.0);
    REQUIRE(std::isinf(out[4 + 4 * 12]));
}

namespace
{
template <int Verts>
struct DenseBlockTripletSink
{
    static constexpr int Dim = 3 * Verts;
    Float*               mat;

    struct SlotWriter
    {
        Float* mat;
        UIPC_DEVICE void write(IndexT row_v, IndexT col_v, const Matrix3x3& block) const
        {
            for(int c = 0; c < 3; ++c)
                for(int r = 0; r < 3; ++r)
                {
                    mat[(3 * row_v + r) + (3 * col_v + c) * Dim] = block(r, c);
                    if(row_v != col_v)
                        mat[(3 * col_v + c) + (3 * row_v + r) * Dim] = block(r, c);
                }
        }
    };

    UIPC_DEVICE SlotWriter operator()(IndexT) const { return SlotWriter{mat}; }
};

__global__ void project_compact_9d_cases_kernel(const Float* raw, Float* projected, int* status, int count)
{
    __shared__ Float workspace_storage[9 * 9 * LanePitch];
    const int        index = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(index >= count)
        return;

    const std::size_t             offset = std::size_t(index) * 144;
    Eigen::Map<const Matrix12x12> M(raw + offset);
    FixedBankSoAMap<9, LanePitch> H9(workspace_storage + threadIdx.x);
    Float                         scale = Float(1);

    Float                    p9_scratch[81];
    DenseBlockTripletSink<4> sink{projected + offset};
    // Exercise non-monotone vertex ordering so both ia <= ib and ia > ib branches run.
    const Vector4i stencil = (index & 1) ? Vector4i{3, 1, 0, 2} : Vector4i{0, 1, 2, 3};
    Matrix12x12 permuted_in;
    for(int a = 0; a < 4; ++a)
        for(int b = 0; b < 4; ++b)
            permuted_in.block<3, 3>(3 * a, 3 * b) =
                M.block<3, 3>(3 * stencil(a), 3 * stencil(b));
    reduce_four_vertex_dense_to_9d_fixed_bank<LanePitch>(permuted_in, H9, scale, false);

    const bool ok = project_four_vertex_9d_fixed_bank_and_write<LanePitch>(
        H9, scale, p9_scratch, stencil, sink, 0);
    bool finite = ok;
    for(int i = 0; i < 144; ++i)
        finite = finite && isfinite(projected[offset + i]);
    status[index] = finite ? 0 : 1;
}

__global__ void project_compact_9d_accum_kernel(
    const Float* m1_raw, const Float* m2_raw, Float* projected, int* status, int count)
{
    __shared__ Float workspace_storage[9 * 9 * LanePitch];
    const int        index = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(index >= count)
        return;

    const std::size_t             offset = std::size_t(index) * 144;
    Eigen::Map<const Matrix12x12> M1(m1_raw + offset);
    Eigen::Map<const Matrix12x12> M2(m2_raw + offset);
    FixedBankSoAMap<9, LanePitch> H9(workspace_storage + threadIdx.x);
    Float                         scale = Float(1);
    reduce_four_vertex_dense_to_9d_fixed_bank<LanePitch>(M1, H9, scale, false);
    reduce_four_vertex_dense_to_9d_fixed_bank<LanePitch>(M2, H9, scale, true);

    Float                    p9_scratch[81];
    DenseBlockTripletSink<4> sink{projected + offset};
    const bool ok = project_four_vertex_9d_fixed_bank_and_write<LanePitch>(
        H9, scale, p9_scratch, Vector4i{0, 1, 2, 3}, sink, 0);
    bool finite = ok;
    for(int i = 0; i < 144; ++i)
        finite = finite && isfinite(projected[offset + i]);
    status[index] = finite ? 0 : 1;
}

__global__ void project_compact_6d_cases_kernel(const Float* raw, Float* projected, int* status, int count)
{
    __shared__ Float workspace_storage[6 * 6 * LanePitch];
    const int        index = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(index >= count)
        return;

    const std::size_t             offset = std::size_t(index) * 81;
    Eigen::Map<const Matrix9x9>   M(raw + offset);
    FixedBankSoAMap<6, LanePitch> H6(workspace_storage + threadIdx.x);

    const Vector3i stencil = (index & 1) ? Vector3i{2, 0, 1} : Vector3i{0, 1, 2};
    Matrix9x9 permuted_in;
    for(int a = 0; a < 3; ++a)
        for(int b = 0; b < 3; ++b)
            permuted_in.block<3, 3>(3 * a, 3 * b) =
                M.block<3, 3>(3 * stencil(a), 3 * stencil(b));

    Float scale = Float(1);
    reduce_three_vertex_dense_to_6d_fixed_bank<LanePitch>(permuted_in, H6, scale);

    Float                    p6_scratch[36];
    DenseBlockTripletSink<3> sink{projected + offset};
    const bool ok = project_three_vertex_6d_fixed_bank_and_write<LanePitch>(
        H6, scale, p6_scratch, stencil, sink, 0);
    bool finite = ok;
    for(int i = 0; i < 81; ++i)
        finite = finite && isfinite(projected[offset + i]);
    status[index] = finite ? 0 : 1;
}

struct PPTestCase
{
    Vector3 P0;
    Vector3 P1;
    Float   kappa;
    Float   d_hat;
    Float   thickness;
};

__global__ void eval_pp_direct_vs_ref_kernel(const PPTestCase* cases,
                                             int               count,
                                             Float*            g_direct,
                                             Float*            g_ref,
                                             Float*            h_direct,
                                             Float*            h_ref)
{
    using namespace sym::codim_ipc_simplex_contact;
    const int idx = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(idx >= count)
        return;

    const PPTestCase tc = cases[idx];
    Vector3          G0;
    Matrix3x3        M_psd;
    PP_barrier_gradient_hessian_psd_direct(
        G0, M_psd, tc.kappa, tc.d_hat, tc.thickness, tc.P0, tc.P1);

    Vector6 G_d;
    G_d.segment<3>(0) = G0;
    G_d.segment<3>(3) = -G0;
    Matrix6x6 H_d;
    H_d.block<3, 3>(0, 0) = M_psd;
    H_d.block<3, 3>(0, 3) = -M_psd;
    H_d.block<3, 3>(3, 0) = -M_psd;
    H_d.block<3, 3>(3, 3) = M_psd;

    Vector6   G_r;
    Matrix6x6 H_r;
    PP_barrier_gradient_hessian(
        G_r, H_r, Vector2i{1, 1}, tc.kappa, tc.d_hat, tc.thickness, tc.P0, tc.P1);
    uipc::backend::cuda::make_spd(H_r);

    for(int i = 0; i < 6; ++i)
    {
        g_direct[idx * 6 + i] = G_d(i);
        g_ref[idx * 6 + i]    = G_r(i);
    }
    for(int c = 0; c < 6; ++c)
        for(int r = 0; r < 6; ++r)
        {
            h_direct[idx * 36 + c * 6 + r] = H_d(r, c);
            h_ref[idx * 36 + c * 6 + r]    = H_r(r, c);
        }
}
}  // namespace

TEST_CASE("compact 9D/6D SPD helpers and direct PP PSD match full EVD including extreme scales",
          "[cuda][contact][normal][translation_free_evd]")
{
    // 1) Compact 9D helper on all PT/EE/synthetic cases with permuted stencils.
    {
        const std::size_t       vals = std::size_t(CaseCount) * 144;
        DeviceAllocation<Float> raw_d(vals), full_d(vals), compact_d(vals);
        DeviceAllocation<int>   full_st_d(CaseCount), compact_st_d(CaseCount);

        generate_cases_kernel<<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
            raw_d.data());
        project_cases_kernel<false>
            <<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
                raw_d.data(), full_d.data(), full_st_d.data());
        project_compact_9d_cases_kernel<<<(CaseCount + BlockSize - 1) / BlockSize, BlockSize>>>(
            raw_d.data(), compact_d.data(), compact_st_d.data(), CaseCount);
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());

        std::vector<Float> full(vals), compact(vals);
        std::vector<int>   compact_st(CaseCount);
        CUDA_TOOL_CHECK(cudaMemcpy(full.data(), full_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(
            compact.data(), compact_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(
            compact_st.data(), compact_st_d.data(), CaseCount * sizeof(int), cudaMemcpyDeviceToHost));

        for(int c = 0; c < CaseCount; ++c)
        {
            REQUIRE(compact_st[c] == 0);
            const Float* f       = full.data() + std::size_t(c) * 144;
            const Float* p       = compact.data() + std::size_t(c) * 144;
            Float        max_abs = 0.0, scale = 0.0;
            for(int i = 0; i < 144; ++i)
            {
                max_abs = std::max(max_abs, std::abs(f[i] - p[i]));
                scale = std::max(scale, std::max(std::abs(f[i]), std::abs(p[i])));
            }
            const Float tol = 2e-9 * (1.0 + scale);
            INFO("compact 9d case=" << c << " max_abs=" << max_abs << " scale=" << scale);
            REQUIRE(max_translation_residual(p) <= tol);
            REQUIRE(max_abs <= tol);
        }
    }

    // 2) Compact 9D overflow + two-term accumulate scaling at +/-1.2e308.
    {
        constexpr int Count              = 4;
        const Float   eigenvalues[Count] = {1.2e308, -1.2e308, 1e300, -1e300};
        Vector12      mode               = Vector12::Zero();
        mode(0) = mode(3) = 0.5;
        mode(6) = mode(9)            = -0.5;
        const Matrix12x12  projector = mode * mode.transpose();
        const std::size_t  vals      = std::size_t(Count) * 144;
        std::vector<Float> m1(vals, 0.0), m2(vals, 0.0);
        for(int idx = 0; idx < Count; ++idx)
        {
            // Split eigenvalue across two terms with drastically different magnitudes:
            // cases 0,1: small term1 + huge term2 (triggers H9 rescaling);
            // cases 2,3: huge term1 + small term2 (keeps term1 scale).
            const Float s1 = (idx < 2) ? Float(1.0) : eigenvalues[idx];
            const Float s2 = (idx < 2) ? eigenvalues[idx] : Float(-1.0);
            for(int c = 0; c < 12; ++c)
                for(int r = 0; r < 12; ++r)
                {
                    m1[std::size_t(idx) * 144 + c * 12 + r] = s1 * projector(r, c);
                    m2[std::size_t(idx) * 144 + c * 12 + r] = s2 * projector(r, c);
                }
        }

        DeviceAllocation<Float> m1_d(vals), m2_d(vals), out_d(vals);
        DeviceAllocation<int>   st_d(Count);
        CUDA_TOOL_CHECK(cudaMemcpy(m1_d.data(), m1.data(), vals * sizeof(Float), cudaMemcpyHostToDevice));
        CUDA_TOOL_CHECK(cudaMemcpy(m2_d.data(), m2.data(), vals * sizeof(Float), cudaMemcpyHostToDevice));
        project_compact_9d_accum_kernel<<<1, BlockSize>>>(
            m1_d.data(), m2_d.data(), out_d.data(), st_d.data(), Count);
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());

        std::vector<Float> out(vals);
        std::vector<int>   st(Count);
        CUDA_TOOL_CHECK(cudaMemcpy(out.data(), out_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(st.data(), st_d.data(), Count * sizeof(int), cudaMemcpyDeviceToHost));

        for(int idx = 0; idx < Count; ++idx)
        {
            REQUIRE(st[idx] == 0);
            const Float mag = std::abs(eigenvalues[idx]);
            const Matrix12x12 expected = (eigenvalues[idx] > 0.0 ? 1.0 : 0.0) * projector;
            const Matrix12x12 actual =
                Eigen::Map<const Matrix12x12>(out.data() + idx * 144) / mag;
            REQUIRE(actual.allFinite());
            REQUIRE((actual - expected).cwiseAbs().maxCoeff() <= 2e-12);
        }
    }

    // 3) Compact 6D helper on PE cases + extreme 1.2e308 scale.
    {
        const std::size_t       vals = std::size_t(PECaseCount) * 81;
        DeviceAllocation<Float> raw_d(vals), full_d(vals), compact_d(vals);
        DeviceAllocation<int>   st_d(PECaseCount);

        generate_pe_cases_kernel<<<1, BlockSize>>>(raw_d.data());
        project_n_cases_kernel<3, false>
            <<<1, BlockSize>>>(raw_d.data(), full_d.data(), PECaseCount);
        project_compact_6d_cases_kernel<<<1, BlockSize>>>(
            raw_d.data(), compact_d.data(), st_d.data(), PECaseCount);
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());

        std::vector<Float> full(vals), compact(vals);
        std::vector<int>   st(PECaseCount);
        CUDA_TOOL_CHECK(cudaMemcpy(full.data(), full_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(
            compact.data(), compact_d.data(), vals * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(st.data(), st_d.data(), PECaseCount * sizeof(int), cudaMemcpyDeviceToHost));

        for(int c = 0; c < PECaseCount; ++c)
        {
            REQUIRE(st[c] == 0);
            const Float* f       = full.data() + std::size_t(c) * 81;
            const Float* p       = compact.data() + std::size_t(c) * 81;
            Float        max_abs = 0.0, scale = 0.0;
            for(int i = 0; i < 81; ++i)
            {
                max_abs = std::max(max_abs, std::abs(f[i] - p[i]));
                scale = std::max(scale, std::max(std::abs(f[i]), std::abs(p[i])));
            }
            const Float tol = 2e-9 * (1.0 + scale);
            REQUIRE(max_translation_residual_n<3>(p) <= tol);
            REQUIRE(max_abs <= tol);
        }

        // Extreme-scale 6D rank-1 projector at +/-1.2e308
        Vector9 mode            = Vector9::Zero();
        mode(0)                 = 1.0 / std::sqrt(2.0);
        mode(3)                 = -1.0 / std::sqrt(2.0);
        const Matrix9x9    proj = mode * mode.transpose();
        std::vector<Float> ext_in(2 * 81), ext_out(2 * 81);
        const Float        evs[2] = {1.2e308, -1.2e308};
        for(int idx = 0; idx < 2; ++idx)
            for(int c = 0; c < 9; ++c)
                for(int r = 0; r < 9; ++r)
                    ext_in[idx * 81 + c * 9 + r] = evs[idx] * proj(r, c);
        DeviceAllocation<Float> ein_d(2 * 81), eout_d(2 * 81);
        DeviceAllocation<int>   est_d(2);
        CUDA_TOOL_CHECK(cudaMemcpy(ein_d.data(), ext_in.data(), 2 * 81 * sizeof(Float), cudaMemcpyHostToDevice));
        project_compact_6d_cases_kernel<<<1, BlockSize>>>(
            ein_d.data(), eout_d.data(), est_d.data(), 2);
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());
        std::vector<int> est(2);
        CUDA_TOOL_CHECK(cudaMemcpy(
            ext_out.data(), eout_d.data(), 2 * 81 * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(est.data(), est_d.data(), 2 * sizeof(int), cudaMemcpyDeviceToHost));
        for(int idx = 0; idx < 2; ++idx)
        {
            REQUIRE(est[idx] == 0);
            const Matrix9x9 actual = Eigen::Map<const Matrix9x9>(ext_out.data() + idx * 81)
                                     / std::abs(evs[idx]);
            const Matrix9x9 expected = (evs[idx] > 0.0 ? 1.0 : 0.0) * proj;
            REQUIRE(actual.allFinite());
            REQUIRE((actual - expected).cwiseAbs().maxCoeff() <= 2e-12);
        }
    }

    // 4) Direct PP barrier PSD Hessian vs full 6x6 make_spd, including axis-aligned near-wall D.
    {
        const std::vector<PPTestCase> cases = {
            // Standard active PP with thickness
            {{0.0, 0.0, 0.0}, {0.03, 0.04, 0.05}, 4.0, 5.0, 0.02},
            // Active PP with zero thickness
            {{0.1, -0.2, 0.3}, {0.11, -0.18, 0.31}, 16.0, 0.5, 0.0},
            // Axis-aligned tiny separation (exact zero x,y components -> tests no Inf*0 NaN)
            {{0.0, 0.0, 0.0}, {0.0, 0.0, 1e-12}, 1e6, 0.1, 0.0},
            // Inactive pair (beyond d_hat)
            {{0.0, 0.0, 0.0}, {2.0, 3.0, 4.0}, 10.0, 0.5, 0.01},
            // Zero kappa
            {{0.0, 0.0, 0.0}, {0.01, 0.0, 0.0}, 0.0, 0.5, 0.0},
        };
        const int                    N = static_cast<int>(cases.size());
        DeviceAllocation<PPTestCase> cases_d(N);
        DeviceAllocation<Float> gd_d(N * 6), gr_d(N * 6), hd_d(N * 36), hr_d(N * 36);
        CUDA_TOOL_CHECK(cudaMemcpy(cases_d.data(), cases.data(), N * sizeof(PPTestCase), cudaMemcpyHostToDevice));
        eval_pp_direct_vs_ref_kernel<<<1, BlockSize>>>(
            cases_d.data(), N, gd_d.data(), gr_d.data(), hd_d.data(), hr_d.data());
        CUDA_TOOL_CHECK(cudaGetLastError());
        CUDA_TOOL_CHECK(cudaDeviceSynchronize());

        std::vector<Float> gd(N * 6), gr(N * 6), hd(N * 36), hr(N * 36);
        CUDA_TOOL_CHECK(cudaMemcpy(gd.data(), gd_d.data(), N * 6 * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(gr.data(), gr_d.data(), N * 6 * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(hd.data(), hd_d.data(), N * 36 * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(hr.data(), hr_d.data(), N * 36 * sizeof(Float), cudaMemcpyDeviceToHost));

        for(int idx = 0; idx < N; ++idx)
        {
            Float g_err = 0.0, g_scale = 0.0;
            for(int i = 0; i < 6; ++i)
            {
                REQUIRE(std::isfinite(gd[idx * 6 + i]));
                g_err = std::max(g_err, std::abs(gd[idx * 6 + i] - gr[idx * 6 + i]));
                g_scale = std::max(g_scale, std::abs(gr[idx * 6 + i]));
            }
            REQUIRE(g_err <= 1e-12 * (1.0 + g_scale));

            Float h_err = 0.0, h_scale = 0.0;
            for(int i = 0; i < 36; ++i)
            {
                REQUIRE(std::isfinite(hd[idx * 36 + i]));
                h_err = std::max(h_err, std::abs(hd[idx * 36 + i] - hr[idx * 36 + i]));
                h_scale = std::max(h_scale, std::abs(hr[idx * 36 + i]));
            }
            INFO("PP case=" << idx << " h_err=" << h_err << " h_scale=" << h_scale);
            REQUIRE(h_err <= 1e-10 * (1.0 + h_scale));
        }
    }
}

namespace
{
template <int Verts>
struct DenseDoubletSink
{
    Float* g;

    struct SlotWriter
    {
        Float*           g;
        UIPC_DEVICE void write(IndexT v, const Vector3& val) const
        {
            g[3 * v + 0] = val(0);
            g[3 * v + 1] = val(1);
            g[3 * v + 2] = val(2);
        }
    };

    UIPC_DEVICE SlotWriter operator()(IndexT) const { return SlotWriter{g}; }
};

__global__ void eval_5d_pt_ee_and_3d_pe_direct_vs_ref_kernel(Float* g_pt_d,
                                                             Float* g_pt_r,
                                                             Float* h_pt_d,
                                                             Float* h_pt_r,
                                                             Float* g_ee_d,
                                                             Float* g_ee_r,
                                                             Float* h_ee_d,
                                                             Float* h_ee_r,
                                                             Float* g_pe_d,
                                                             Float* g_pe_r,
                                                             Float* h_pe_d,
                                                             Float* h_pe_r,
                                                             Float* h_9d_direct,
                                                             int*   zero_evd_ok)
{
    using namespace sym::codim_ipc_simplex_contact;
    __shared__ Float shared_h[9 * 9 * LanePitch];
    const int        idx = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(idx >= 4)
        return;

    const Float kappas[4]      = {0.25, 4.0, 1e6, 10.0};
    const Float d_hats[4]      = {5.0, 2.0, 0.5, 0.05};  // case 3 is inactive
    const Float thicknesses[4] = {0.0, 0.03, 0.01, 0.0};
    const Float kappa          = kappas[idx];
    const Float d_hat          = d_hats[idx];
    const Float thickness      = thicknesses[idx];

    // 1) PT dim == 4 with permuted stencil on odd lanes
    {
        const Vector3 P{0.12, -0.08, 0.09};
        const Vector3 T0{-1.1, -0.9, 0.01};
        const Vector3 T1{1.2, -0.8, -0.02};
        const Vector3 T2{0.05, 1.3, 0.03};
        const Vector4i stencil = (idx & 1) ? Vector4i{3, 1, 0, 2} : Vector4i{0, 1, 2, 3};
        const Vector3 X_ref[4] = {P, T0, T1, T2};

        FixedBankSoAMap<5, LanePitch> M5(shared_h + threadIdx.x);
        DenseDoubletSink<4>           gs{g_pt_d + idx * 12};
        DenseBlockTripletSink<4>      hs{h_pt_d + idx * 144};
        PT_EE_5d_barrier_gradient_hessian_psd_write<false, LanePitch>(
            stencil, P, T0, T1, T2, kappa, d_hat, thickness, M5, gs, 0, hs, 0);

        Vector12    G_r;
        Matrix12x12 H_r;
        PT_barrier_gradient_hessian(
            G_r, H_r, Vector4i{1, 1, 1, 1}, kappa, d_hat, thickness, P, T0, T1, T2);
        uipc::backend::cuda::make_spd(H_r);
        for(int a = 0; a < 4; ++a)
        {
            const int va = stencil(a);
            for(int i = 0; i < 3; ++i)
                g_pt_r[idx * 12 + 3 * va + i] = G_r(3 * a + i);
            for(int b = 0; b < 4; ++b)
            {
                const int vb = stencil(b);
                for(int c = 0; c < 3; ++c)
                    for(int r = 0; r < 3; ++r)
                        h_pt_r[idx * 144 + (3 * va + r) + (3 * vb + c) * 12] =
                            H_r(3 * a + r, 3 * b + c);
            }
        }
        (void)X_ref;
    }

    // 2) Unmollified EE dim == 4 with permuted stencil on odd lanes
    {
        const Vector3 E0{-1.0, 0.1, 0.08};
        const Vector3 E1{1.1, -0.05, 0.11};
        const Vector3 E2{0.05, -1.2, -0.02};
        const Vector3 E3{-0.1, 1.0, 0.01};
        const Vector4i stencil = (idx & 1) ? Vector4i{2, 0, 3, 1} : Vector4i{0, 1, 2, 3};

        FixedBankSoAMap<5, LanePitch> M5(shared_h + threadIdx.x);
        DenseDoubletSink<4>           gs{g_ee_d + idx * 12};
        DenseBlockTripletSink<4>      hs{h_ee_d + idx * 144};
        PT_EE_5d_barrier_gradient_hessian_psd_write<true, LanePitch>(
            stencil, E0, E1, E2, E3, kappa, d_hat, thickness, M5, gs, 0, hs, 0);

        Vector12    G_r;
        Matrix12x12 H_r;
        mollified_EE_barrier_gradient_hessian(
            G_r, H_r, Vector4i{1, 1, 1, 1}, kappa, d_hat, thickness, E0, E1, E2, E3, E0, E1, E2, E3);
        uipc::backend::cuda::make_spd(H_r);
        for(int a = 0; a < 4; ++a)
        {
            const int va = stencil(a);
            for(int i = 0; i < 3; ++i)
                g_ee_r[idx * 12 + 3 * va + i] = G_r(3 * a + i);
            for(int b = 0; b < 4; ++b)
            {
                const int vb = stencil(b);
                for(int c = 0; c < 3; ++c)
                    for(int r = 0; r < 3; ++r)
                        h_ee_r[idx * 144 + (3 * va + r) + (3 * vb + c) * 12] =
                            H_r(3 * a + r, 3 * b + c);
            }
        }
    }

    // 3) PE dim == 3 with permuted stencil on odd lanes
    {
        const Vector3 P{0.15, 0.06, 0.07};
        const Vector3 E0{-1.0, -0.02, 0.01};
        const Vector3 E1{1.2, 0.04, -0.03};
        const Vector3i stencil = (idx & 1) ? Vector3i{2, 0, 1} : Vector3i{0, 1, 2};

        FixedBankSoAMap<3, LanePitch> M3(shared_h + threadIdx.x);
        DenseDoubletSink<3>           gs{g_pe_d + idx * 9};
        DenseBlockTripletSink<3>      hs{h_pe_d + idx * 81};
        PE_3d_barrier_gradient_hessian_psd_write<LanePitch, 3>(
            stencil, Vector3i{0, 1, 2}, P, E0, E1, kappa, d_hat, thickness, M3, gs, 0, hs, 0);

        Vector9   G_r;
        Matrix9x9 H_r;
        PE_barrier_gradient_hessian(
            G_r, H_r, Vector3i{1, 1, 1}, kappa, d_hat, thickness, P, E0, E1);
        uipc::backend::cuda::make_spd(H_r);
        for(int a = 0; a < 3; ++a)
        {
            const int va = stencil(a);
            for(int i = 0; i < 3; ++i)
                g_pe_r[idx * 9 + 3 * va + i] = G_r(3 * a + i);
            for(int b = 0; b < 3; ++b)
            {
                const int vb = stencil(b);
                for(int c = 0; c < 3; ++c)
                    for(int r = 0; r < 3; ++r)
                        h_pe_r[idx * 81 + (3 * va + r) + (3 * vb + c) * 9] =
                            H_r(3 * a + r, 3 * b + c);
            }
        }
    }

    // 4) Zero-matrix fast-exit in selfadjoint_evd_fixed_bank_shared<9, false>
    if(idx == 0)
    {
        FixedBankSoAMap<9, LanePitch> Z9(shared_h + threadIdx.x);
        for(int c = 0; c < 9; ++c)
            for(int r = 0; r < 9; ++r)
                Z9(r, c) = Float(0);
        Vector9    ev;
        const bool ok   = selfadjoint_evd_fixed_bank_shared<9, false>(Z9, ev);
        bool       good = ok;
        for(int i = 0; i < 9; ++i)
            good = good && (ev(i) == Float(0));
        for(int c = 0; c < 9; ++c)
            for(int r = 0; r < 9; ++r)
                good = good && (Z9(r, c) == ((r == c) ? Float(1) : Float(0)));
        *zero_evd_ok = good ? 1 : 0;
    }
    (void)h_9d_direct;
}
}  // namespace

TEST_CASE("exact 5D PT/EE and 3D+1D PE barrier PSD helpers match full EVD",
          "[cuda][contact][normal][translation_free_evd]")
{
    constexpr int           Count = 4;
    DeviceAllocation<Float> g_pt_d(Count * 12), g_pt_r(Count * 12);
    DeviceAllocation<Float> h_pt_d(Count * 144), h_pt_r(Count * 144);
    DeviceAllocation<Float> g_ee_d(Count * 12), g_ee_r(Count * 12);
    DeviceAllocation<Float> h_ee_d(Count * 144), h_ee_r(Count * 144);
    DeviceAllocation<Float> g_pe_d(Count * 9), g_pe_r(Count * 9);
    DeviceAllocation<Float> h_pe_d(Count * 81), h_pe_r(Count * 81);
    DeviceAllocation<int>   zero_evd_ok_d(1);

    eval_5d_pt_ee_and_3d_pe_direct_vs_ref_kernel<<<1, BlockSize>>>(g_pt_d.data(),
                                                                   g_pt_r.data(),
                                                                   h_pt_d.data(),
                                                                   h_pt_r.data(),
                                                                   g_ee_d.data(),
                                                                   g_ee_r.data(),
                                                                   h_ee_d.data(),
                                                                   h_ee_r.data(),
                                                                   g_pe_d.data(),
                                                                   g_pe_r.data(),
                                                                   h_pe_d.data(),
                                                                   h_pe_r.data(),
                                                                   nullptr,
                                                                   zero_evd_ok_d.data());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());

    auto check_pair = [&](const char*                    label,
                          const DeviceAllocation<Float>& d_dev,
                          const DeviceAllocation<Float>& r_dev,
                          int                            stride,
                          Float                          rel_tol)
    {
        std::vector<Float> d(Count * stride), r(Count * stride);
        CUDA_TOOL_CHECK(cudaMemcpy(d.data(), d_dev.data(), d.size() * sizeof(Float), cudaMemcpyDeviceToHost));
        CUDA_TOOL_CHECK(cudaMemcpy(r.data(), r_dev.data(), r.size() * sizeof(Float), cudaMemcpyDeviceToHost));
        for(int idx = 0; idx < Count; ++idx)
        {
            Float max_err = 0.0, scale = 0.0;
            for(int i = 0; i < stride; ++i)
            {
                REQUIRE(std::isfinite(d[idx * stride + i]));
                max_err = std::max(max_err,
                                   std::abs(d[idx * stride + i] - r[idx * stride + i]));
                scale   = std::max(scale, std::abs(r[idx * stride + i]));
            }
            INFO(label << " case=" << idx << " max_err=" << max_err << " scale=" << scale);
            REQUIRE(max_err <= rel_tol * (1.0 + scale));
        }
    };

    check_pair("PT_5d_G", g_pt_d, g_pt_r, 12, 1e-12);
    check_pair("PT_5d_H", h_pt_d, h_pt_r, 144, 1e-10);
    check_pair("EE_5d_G", g_ee_d, g_ee_r, 12, 1e-12);
    check_pair("EE_5d_H", h_ee_d, h_ee_r, 144, 1e-10);
    check_pair("PE_3d_G", g_pe_d, g_pe_r, 9, 1e-12);
    check_pair("PE_3d_H", h_pe_d, h_pe_r, 81, 1e-10);

    int zero_evd_ok = 0;
    CUDA_TOOL_CHECK(cudaMemcpy(&zero_evd_ok, zero_evd_ok_d.data(), sizeof(int), cudaMemcpyDeviceToHost));
    REQUIRE(zero_evd_ok == 1);
}

namespace
{
struct DirectTripletBufferSink
{
    IndexT*    rows;
    IndexT*    cols;
    Matrix3x3* vals;

    struct IntArray
    {
        IndexT*             ptr;
        UIPC_DEVICE IndexT& operator()(IndexT i) const { return ptr[i]; }
    };
    struct ValArray
    {
        Matrix3x3*             ptr;
        UIPC_DEVICE Matrix3x3& operator()(IndexT i) const { return ptr[i]; }
    };
    struct SlotWriter
    {
        IndexT*          rows;
        IndexT*          cols;
        Matrix3x3*       vals;
        IndexT           slot;
        UIPC_DEVICE void write(IndexT r, IndexT c, const Matrix3x3& m) const
        {
            rows[slot] = r;
            cols[slot] = c;
            vals[slot] = m;
        }
    };

    UIPC_DEVICE int2       submatrix_offset() const { return make_int2(0, 0); }
    UIPC_DEVICE IntArray   row_indices() const { return IntArray{rows}; }
    UIPC_DEVICE IntArray   col_indices() const { return IntArray{cols}; }
    UIPC_DEVICE ValArray   values() const { return ValArray{vals}; }
    UIPC_DEVICE SlotWriter operator()(IndexT s) const
    {
        return SlotWriter{rows, cols, vals, s};
    }
};

struct MollifiedEEDirectCase
{
    Vector3  E0, E1, E2, E3;
    Vector3  t0_E0, t0_E1, t0_E2, t0_E3;
    Vector4i stencil;
    Float    kappa;
    Float    d_hat;
    Float    thickness;
};

__global__ void eval_mollified_ee_9d_direct_vs_ref_kernel(const MollifiedEEDirectCase* cases,
                                                          int        count,
                                                          Float*     g_direct,
                                                          Float*     g_ref,
                                                          Float*     h_direct,
                                                          Float*     h_ref,
                                                          IndexT*    tri_rows,
                                                          IndexT*    tri_cols,
                                                          Matrix3x3* tri_vals)
{
    using namespace sym::codim_ipc_simplex_contact;
    __shared__ Float shared_h[9 * 9 * LanePitch];
    const int        idx = int(blockIdx.x * blockDim.x + threadIdx.x);
    if(idx >= count)
        return;

    const MollifiedEEDirectCase tc = cases[idx];
    const Vector4i flag = distance::edge_edge_distance_flag(tc.E0, tc.E1, tc.E2, tc.E3);

    FixedBankSoAMap<9, LanePitch> H9(shared_h + threadIdx.x);
    DenseDoubletSink<4>           gs{g_direct + idx * 12};
    DirectTripletBufferSink hs{tri_rows + idx * 10, tri_cols + idx * 10, tri_vals + idx * 10};
    mollified_EE_barrier_gradient_hessian_9d_direct_write<LanePitch>(tc.stencil,
                                                                     flag,
                                                                     tc.kappa,
                                                                     tc.d_hat,
                                                                     tc.thickness,
                                                                     tc.t0_E0,
                                                                     tc.t0_E1,
                                                                     tc.t0_E2,
                                                                     tc.t0_E3,
                                                                     tc.E0,
                                                                     tc.E1,
                                                                     tc.E2,
                                                                     tc.E3,
                                                                     H9,
                                                                     gs,
                                                                     0,
                                                                     hs,
                                                                     0);

    // Reconstruct dense 12x12 from triplet slots to verify indices + blocks.
    Float* hd = h_direct + idx * 144;
    for(int i = 0; i < 144; ++i)
        hd[i] = Float(0);
    for(int s = 0; s < 10; ++s)
    {
        const IndexT     vr = tri_rows[idx * 10 + s];
        const IndexT     vc = tri_cols[idx * 10 + s];
        const Matrix3x3& B  = tri_vals[idx * 10 + s];
        for(int c = 0; c < 3; ++c)
            for(int r = 0; r < 3; ++r)
            {
                hd[(3 * vr + r) + (3 * vc + c) * 12] = B(r, c);
                if(vr != vc)
                    hd[(3 * vc + c) + (3 * vr + r) * 12] = B(r, c);
            }
    }

    // Reference: original mollified_EE_barrier_gradient_hessian + make_spd (for finite cases)
    if(tc.kappa < Float(1e100))
    {
        Vector12    G_r;
        Matrix12x12 H_r;
        mollified_EE_barrier_gradient_hessian(G_r,
                                              H_r,
                                              flag,
                                              tc.kappa,
                                              tc.d_hat,
                                              tc.thickness,
                                              tc.t0_E0,
                                              tc.t0_E1,
                                              tc.t0_E2,
                                              tc.t0_E3,
                                              tc.E0,
                                              tc.E1,
                                              tc.E2,
                                              tc.E3);
        uipc::backend::cuda::make_spd(H_r);
        for(int a = 0; a < 4; ++a)
        {
            const int va = tc.stencil(a);
            for(int i = 0; i < 3; ++i)
                g_ref[idx * 12 + 3 * va + i] = G_r(3 * a + i);
            for(int b = 0; b < 4; ++b)
            {
                const int vb = tc.stencil(b);
                for(int c = 0; c < 3; ++c)
                    for(int r = 0; r < 3; ++r)
                        h_ref[idx * 144 + (3 * va + r) + (3 * vb + c) * 12] =
                            H_r(3 * a + r, 3 * b + c);
            }
        }
    }
}
}  // namespace

TEST_CASE("direct-to-H9 mollified EE 9D barrier PSD matches full EVD across dim 2/3/4",
          "[cuda][contact][normal][translation_free_evd]")
{
    std::vector<MollifiedEEDirectCase> cases;
    // 0: dim == 4, mollified (nearly parallel skew edges), identity stencil
    cases.push_back({Vector3{-1.0, 0.0, 0.05},
                     Vector3{1.0, 0.02, 0.05},
                     Vector3{-0.9, 0.01, -0.04},
                     Vector3{1.1, 0.01, -0.04},
                     Vector3{-1.0, 0.0, 0.0},
                     Vector3{1.0, 0.0, 0.0},
                     Vector3{0.0, -1.0, 0.0},
                     Vector3{0.0, 1.0, 0.0},
                     Vector4i{0, 1, 2, 3},
                     10.0,
                     1.0,
                     0.01});
    // 1: dim == 4, mollified, permuted stencil
    cases.push_back({Vector3{-1.0, 0.0, 0.05},
                     Vector3{1.0, 0.015, 0.055},
                     Vector3{-0.8, 0.008, -0.04},
                     Vector3{1.2, 0.012, -0.035},
                     Vector3{-1.0, 0.0, 0.0},
                     Vector3{1.0, 0.0, 0.0},
                     Vector3{0.0, -1.0, 0.0},
                     Vector3{0.0, 1.0, 0.0},
                     Vector4i{3, 1, 0, 2},
                     25.0,
                     1.5,
                     0.02});
    // 2: dim == 4, unmollified (orthogonal skew edges), permuted stencil
    cases.push_back({Vector3{-1.0, 0.1, 0.08},
                     Vector3{1.1, -0.05, 0.11},
                     Vector3{0.05, -1.2, -0.02},
                     Vector3{-0.1, 1.0, 0.01},
                     Vector3{-1.0, 0.1, 0.08},
                     Vector3{1.1, -0.05, 0.11},
                     Vector3{0.05, -1.2, -0.02},
                     Vector3{-0.1, 1.0, 0.01},
                     Vector4i{2, 0, 3, 1},
                     4.0,
                     2.0,
                     0.03});
    // 3: dim == 3 (PE active), mollified (nearly parallel overlapping edges)
    cases.push_back({Vector3{0.0, 0.0, 0.06},
                     Vector3{2.0, 0.01, 0.06},
                     Vector3{-1.0, 0.005, -0.04},
                     Vector3{1.0, 0.005, -0.04},
                     Vector3{0.0, 0.0, 0.0},
                     Vector3{2.0, 0.0, 0.0},
                     Vector3{0.0, -1.0, 0.0},
                     Vector3{0.0, 1.0, 0.0},
                     Vector4i{1, 3, 2, 0},
                     8.0,
                     1.2,
                     0.01});
    // 4: dim == 3 (PE active), unmollified
    cases.push_back({Vector3{0.5, 0.05, 0.07},
                     Vector3{2.5, 0.08, 0.09},
                     Vector3{0.0, -1.0, -0.03},
                     Vector3{0.0, 1.0, -0.01},
                     Vector3{0.5, 0.05, 0.07},
                     Vector3{2.5, 0.08, 0.09},
                     Vector3{0.0, -1.0, -0.03},
                     Vector3{0.0, 1.0, -0.01},
                     Vector4i{0, 2, 1, 3},
                     5.0,
                     2.0,
                     0.0});
    // 5: dim == 2 (PP active), mollified (collinear nearly parallel separated edges)
    cases.push_back({Vector3{0.05, 0.0, 0.02},
                     Vector3{2.05, 0.01, 0.02},
                     Vector3{-2.0, 0.005, -0.02},
                     Vector3{-0.05, 0.005, -0.02},
                     Vector3{0.0, 0.0, 0.0},
                     Vector3{2.0, 0.0, 0.0},
                     Vector3{0.0, -1.0, 0.0},
                     Vector3{0.0, 1.0, 0.0},
                     Vector4i{3, 2, 1, 0},
                     12.0,
                     1.0,
                     0.0});
    // 6: dim == 2 (PP active), unmollified
    cases.push_back({Vector3{0.08, 0.0, 0.03},
                     Vector3{2.0, 0.1, 0.04},
                     Vector3{-0.05, -2.0, -0.02},
                     Vector3{-0.04, -0.02, -0.01},
                     Vector3{0.08, 0.0, 0.03},
                     Vector3{2.0, 0.1, 0.04},
                     Vector3{-0.05, -2.0, -0.02},
                     Vector3{-0.04, -0.02, -0.01},
                     Vector4i{2, 3, 0, 1},
                     6.0,
                     1.5,
                     0.01});
    // 7: inactive barrier (D >= d_hat^2)
    cases.push_back({Vector3{-1.0, 0.0, 0.5},
                     Vector3{1.0, 0.02, 0.5},
                     Vector3{-0.9, 0.01, -0.5},
                     Vector3{1.1, 0.01, -0.5},
                     Vector3{-1.0, 0.0, 0.0},
                     Vector3{1.0, 0.0, 0.0},
                     Vector3{0.0, -1.0, 0.0},
                     Vector3{0.0, 1.0, 0.0},
                     Vector4i{0, 1, 2, 3},
                     10.0,
                     0.2,
                     0.0});
    // 8: extreme scale overflow guard (kappa = 1e150)
    cases.push_back({Vector3{-1.0, 0.0, 0.05},
                     Vector3{1.0, 0.02, 0.05},
                     Vector3{-0.9, 0.01, -0.04},
                     Vector3{1.1, 0.01, -0.04},
                     Vector3{-1.0, 0.0, 0.0},
                     Vector3{1.0, 0.0, 0.0},
                     Vector3{0.0, -1.0, 0.0},
                     Vector3{0.0, 1.0, 0.0},
                     Vector4i{3, 1, 0, 2},
                     1e150,
                     1.0,
                     0.01});

    const int Count = static_cast<int>(cases.size());
    DeviceAllocation<MollifiedEEDirectCase> cases_d(Count);
    CUDA_TOOL_CHECK(cudaMemcpy(cases_d.data(),
                               cases.data(),
                               cases.size() * sizeof(MollifiedEEDirectCase),
                               cudaMemcpyHostToDevice));
    DeviceAllocation<Float>     g_d(Count * 12), g_r(Count * 12);
    DeviceAllocation<Float>     h_d(Count * 144), h_r(Count * 144);
    DeviceAllocation<IndexT>    tri_r(Count * 10), tri_c(Count * 10);
    DeviceAllocation<Matrix3x3> tri_v(Count * 10);

    eval_mollified_ee_9d_direct_vs_ref_kernel<<<(Count + BlockSize - 1) / BlockSize, BlockSize>>>(
        cases_d.data(),
        Count,
        g_d.data(),
        g_r.data(),
        h_d.data(),
        h_r.data(),
        tri_r.data(),
        tri_c.data(),
        tri_v.data());
    CUDA_TOOL_CHECK(cudaGetLastError());
    CUDA_TOOL_CHECK(cudaDeviceSynchronize());

    std::vector<Float> gd(Count * 12), gr(Count * 12), hd(Count * 144), hr(Count * 144);
    CUDA_TOOL_CHECK(cudaMemcpy(gd.data(), g_d.data(), gd.size() * sizeof(Float), cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(gr.data(), g_r.data(), gr.size() * sizeof(Float), cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(hd.data(), h_d.data(), hd.size() * sizeof(Float), cudaMemcpyDeviceToHost));
    CUDA_TOOL_CHECK(cudaMemcpy(hr.data(), h_r.data(), hr.size() * sizeof(Float), cudaMemcpyDeviceToHost));

    for(int c = 0; c < Count; ++c)
    {
        for(int i = 0; i < 12; ++i)
            REQUIRE(std::isfinite(gd[c * 12 + i]));
        for(int i = 0; i < 144; ++i)
            REQUIRE(std::isfinite(hd[c * 144 + i]));

        if(cases[c].kappa < Float(1e100))
        {
            Float g_err = 0.0, g_scale = 0.0;
            for(int i = 0; i < 12; ++i)
            {
                g_err = std::max(g_err, std::abs(gd[c * 12 + i] - gr[c * 12 + i]));
                g_scale = std::max(g_scale, std::abs(gr[c * 12 + i]));
            }
            Float h_err = 0.0, h_scale = 0.0;
            for(int i = 0; i < 144; ++i)
            {
                h_err = std::max(h_err, std::abs(hd[c * 144 + i] - hr[c * 144 + i]));
                h_scale = std::max(h_scale, std::abs(hr[c * 144 + i]));
            }
            INFO("mollified_ee_9d_direct case="
                 << c << " g_err=" << g_err << " g_scale=" << g_scale
                 << " h_err=" << h_err << " h_scale=" << h_scale);
            REQUIRE(g_err <= 1e-12 * (1.0 + g_scale));
            REQUIRE(h_err <= 1e-9 * (1.0 + h_scale));
        }
        else
        {
            // Extreme scale: verify translation-free residual is tiny and norm is positive finite.
            Float max_val = 0.0;
            for(int i = 0; i < 144; ++i)
                max_val = std::max(max_val, std::abs(hd[c * 144 + i]));
            REQUIRE(max_val > 1e140);
            REQUIRE(max_translation_residual(hd.data() + c * 144) <= 1e-10 * max_val);
        }
    }
}
