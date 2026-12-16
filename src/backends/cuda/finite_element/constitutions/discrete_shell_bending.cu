/*
 * NVIDIA contributions: shared-workspace PSD projection and gradient-only
 * bending evaluation; launches on the provided stream for the prelaunched FEM
 * assembly and the line-search energy.
 *
 * The NVIDIA notice applies to the contributions described above, not to the
 * pre-existing libuipc or other contributors' code.
 */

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

#include <utils/material_gradient_hessian_launch.h>
#include <finite_element/finite_element_extra_constitution_diff_parm_reporter.h>
#include <finite_element/finite_element_extra_constitution.h>
#include <uipc/builtin/attribute_name.h>
#include <finite_element/constitutions/discrete_shell_bending_function.h>
#include <finite_element/constitutions/bending_parameter_derivatives.h>
#include <finite_element/fem_diff_sim_manager.h>
#include <sim_engine.h>
#include <numbers>
#include <utils/fixed_bank_soa_evd.h>
#include <utils/four_vertex_translation_free_spd.h>
#include <utils/matrix_assembler.h>
#include <kernel_cout.h>

namespace std
{
// hash function for Vector2i
template <>
struct hash<uipc::Vector2i>
{
    size_t operator()(const uipc::Vector2i& v) const
    {
        size_t front = v[0];
        size_t end   = v[1];
        return front << 32 | end;
    }
};
}  // namespace std

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;
    namespace DSB = sym::discrete_shell_bending;
    __global__ void bending_rest_parameters_kernel(
        cuda_tool::CBufferView<Vector4i>          stencils,
        cuda_tool::CBufferView<Float>             stiffness,
        cuda_tool::CBufferView<Vector3i>          parameters,
        cuda_tool::CBufferView<Vector3>           current,
        cuda_tool::CBufferView<Vector3>           rest,
        cuda_tool::CBufferView<IndexT>            fixed,
        cuda_tool::TripletMatrixView<Float, 3, 1> records,
        Float                                     dt)
    {
        const auto work = blockIdx.x * blockDim.x + threadIdx.x;
        if(work >= stencils.size() * 12)
            return;
        const auto e      = work / 12;
        const int  column = work % 12;
        const auto s      = stencils(e);
        const auto p      = parameters(s(column / 3))(column % 3);
        if(p < 0)
            return;
        Vector12 x, y;
        for(int v = 0; v < 4; ++v)
        {
            x.segment<3>(3 * v) = current(s(v));
            y.segment<3>(3 * v) = rest(s(v));
        }
        const Vector12 derivative =
            dt * dt * bending_diff::rest_gradient_column(x, y, stiffness(e), column);
        for(int v = 0; v < 4; ++v)
        {
            Vector3 value = derivative.segment<3>(3 * v);
            if(fixed(s(v)))
                value.setZero();
            records(4 * work + v).write(s(v), p, value);
        }
    }

    __global__ void DiffDiscreteShellBending_refresh_reference_kernel(
        cuda_tool::CBufferView<Vector4i> stencils,
        cuda_tool::CBufferView<Vector3>  rest,
        cuda_tool::BufferView<Float>     lengths,
        cuda_tool::BufferView<Float>     heights,
        cuda_tool::BufferView<Float>     angles,
        cuda_tool::BufferView<Float>     weights)
    {
        const auto i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= stencils.size())
            return;
        const auto s = stencils(i);
        detail::compute_discrete_shell_bending_reference(lengths(i),
                                                         heights(i),
                                                         angles(i),
                                                         weights(i),
                                                         rest(s(0)),
                                                         rest(s(1)),
                                                         rest(s(2)),
                                                         rest(s(3)));
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void DiscreteShellBending_diff_k0_kernel(int      count,
                                                        Capture0 parameters,
                                                        Capture1 kappa_parm_indices,
                                                        Capture2 kappa_stencil_indices,
                                                        Capture3 kappas)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto& kappa = kappas(kappa_stencil_indices(I));
        kappa       = parameters(kappa_parm_indices(I));
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10, typename Capture11, typename Capture12>
    __global__ void DiscreteShellBending_diff_k1_kernel(int count,
                                                        Capture0 diff_kappa_stencil,
                                                        Capture1 diff_kappa_parm_indices,
                                                        Capture2 stencils,
                                                        Capture3 bending_stiffnesses,
                                                        Capture4  theta_bars,
                                                        Capture5  thicknesses,
                                                        Capture6  h_bars,
                                                        Capture7  V_bars,
                                                        Capture8  L0s,
                                                        Capture9  xs,
                                                        Capture10 is_fixed,
                                                        Capture11 pGpPs,
                                                        Capture12 dt)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        IndexT stencils_index = diff_kappa_stencil(I);
        IndexT parm_index     = diff_kappa_parm_indices(I);

        Vector4i idx = stencils(stencils_index);

        Float L0        = L0s(stencils_index);
        Float h_bar     = h_bars(stencils_index);
        Float theta_bar = theta_bars(stencils_index);
        Float V_bar     = V_bars(stencils_index);

        Vector3 x0 = xs(idx[0]);
        Vector3 x1 = xs(idx[1]);
        Vector3 x2 = xs(idx[2]);
        Vector3 x3 = xs(idx[3]);

        Float Vdt2 = V_bar * dt * dt;

        Vector12 pGpKappa;
        DSB::dEdx(pGpKappa, x0, x1, x2, x3, L0, h_bar, theta_bar, Float{1});
        pGpKappa *= Vdt2;

        Vector4i ignore = {
            is_fixed(idx[0]), is_fixed(idx[1]), is_fixed(idx[2]), is_fixed(idx[3])};

        zero_out(pGpKappa, ignore);

        for(int k = 0; k < 4; ++k)  // for each vertex
        {
            auto vI = idx(k);
            auto J  = parm_index;

            pGpPs(I * 4 + k).write(vI, J, pGpKappa.template segment<3>(k * 3));
        }
    }

}  // namespace

namespace
{
    namespace DSB = sym::discrete_shell_bending;

    constexpr SizeT StencilSize     = 4;
    constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;

    __global__ void DiscreteShellBending_do_compute_energy_kernel(
        cuda_tool::BufferView<Vector4i> stencils,
        cuda_tool::BufferView<Float>    bending_stiffnesses,
        cuda_tool::BufferView<Float>    theta_bars,
        cuda_tool::BufferView<Float>    h_bars,
        cuda_tool::BufferView<Float>    V_bars,
        cuda_tool::BufferView<Float>    L0s,
        cuda_tool::CBufferView<Vector3> xs,
        cuda_tool::BufferView<Float>    energies,
        Float                           dt,
        int                             n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector4i stencil   = stencils(I);
        Float    kappa     = bending_stiffnesses(I);
        Float    L0        = L0s(I);
        Float    h_bar     = h_bars(I);
        Float    theta_bar = theta_bars(I);
        Float    V_bar     = V_bars(I);

        Vector3 x0 = xs(stencil[0]);
        Vector3 x1 = xs(stencil[1]);
        Vector3 x2 = xs(stencil[2]);
        Vector3 x3 = xs(stencil[3]);

        Float E     = DSB::E(x0, x1, x2, x3, L0, h_bar, theta_bar, kappa);
        energies(I) = E * V_bar * dt * dt;
    }

    template <bool GradientOnly, bool ProjectHessian = true>
    __global__ void DiscreteShellBending_do_compute_gradient_hessian_kernel(
        cuda_tool::BufferView<Vector4i>        stencils,
        cuda_tool::BufferView<Float>           bending_stiffnesses,
        cuda_tool::BufferView<Float>           theta_bars,
        cuda_tool::BufferView<Float>           h_bars,
        cuda_tool::BufferView<Float>           V_bars,
        cuda_tool::BufferView<Float>           L0s,
        cuda_tool::CBufferView<Vector3>        xs,
        cuda_tool::DoubletVectorView<Float, 3> G3s,
        cuda_tool::TripletMatrixView<Float, 3> H3x3s,
        Float                                  dt,
        int                                    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;
        Vector4i stencil   = stencils(I);
        Float    kappa     = bending_stiffnesses(I);
        Float    L0        = L0s(I);
        Float    h_bar     = h_bars(I);
        Float    theta_bar = theta_bars(I);
        Float    V_bar     = V_bars(I);

        Vector3 x0 = xs(stencil[0]);
        Vector3 x1 = xs(stencil[1]);
        Vector3 x2 = xs(stencil[2]);
        Vector3 x3 = xs(stencil[3]);

        Float Vdt2 = V_bar * dt * dt;

        if constexpr(GradientOnly)
        {
            Vector12 G12;
            DSB::dEdx(G12, x0, x1, x2, x3, L0, h_bar, theta_bar, kappa);
            G12 *= Vdt2;
            DoubletVectorAssembler DVA{G3s};
            DVA.segment<StencilSize>(I * StencilSize).write(stencil, G12);
        }
        else
        {
            Float                    theta;
            Vector12                 dthetadx;
            DihedralAngleGeom<Float> geom;

            dihedral_angle_value_grad(x0, x1, x2, x3, theta, dthetadx, geom);

            Float dEdtheta;
            DSB::dEdtheta(dEdtheta, kappa, theta, theta_bar, L0, h_bar);
            Float ddEddtheta;
            DSB::ddEddtheta(ddEddtheta, kappa, theta, theta_bar, L0, h_bar);

            const Float dEdtheta_s   = dEdtheta * Vdt2;
            const Float ddEddtheta_s = ddEddtheta * Vdt2;

            DoubletVectorAssembler DVA{G3s};
            DVA.segment<StencilSize>(I * StencilSize).write(stencil, dEdtheta_s * dthetadx);

            const int base_slot = I * static_cast<int>(HalfHessianSize);

            auto write_block = [&](int a, int b, int slot, const Matrix3x3& M)
            {
                const int sa = stencil[a];
                const int sb = stencil[b];
                if(sa <= sb)
                    H3x3s(base_slot + slot).write(sa, sb, M);
                else
                    H3x3s(base_slot + slot).write(sb, sa, M.transpose());
            };

            // Flat / zero-gradient fast-path: Hessian is purely rank-1 ddEddtheta_s * g * g^T.
            if(dEdtheta_s == Float(0))
            {
                const Float coeff =
                    ProjectHessian && ddEddtheta_s < Float(0) ? Float(0) : ddEddtheta_s;
                int slot = 0;
#pragma unroll
                for(int a = 0; a < 4; ++a)
                {
                    const Vector3 ga = dthetadx.template segment<3>(3 * a);
#pragma unroll
                    for(int b = a; b < 4; ++b)
                    {
                        const Vector3 gb = dthetadx.template segment<3>(3 * b);
                        write_block(a, b, slot, coeff * (ga * gb.transpose()));
                        ++slot;
                    }
                }
                return;
            }

            if constexpr(!ProjectHessian)
            {
                // General unprojected path: reuse geom intermediates to build the 10 Hessian blocks.
                Matrix3x3 H_blocks[10];
                dihedral_angle_hess_blocks(geom, H_blocks);

                int slot = 0;
#pragma unroll
                for(int a = 0; a < 4; ++a)
                {
                    const Vector3 ga = dthetadx.template segment<3>(3 * a);
#pragma unroll
                    for(int b = a; b < 4; ++b)
                    {
                        const Vector3 gb = dthetadx.template segment<3>(3 * b);
                        write_block(a,
                                    b,
                                    slot,
                                    dEdtheta_s * H_blocks[slot]
                                        + ddEddtheta_s * (ga * gb.transpose()));
                        ++slot;
                    }
                }
                return;
            }
            else
            {
                // Exact 8D local-frame PSD projection.
                // Both g and H_theta vanish identically on the 3 global translations
                // AND on uniform scaling along the hinge axis e0 (4 exact zero modes).
                // In the local orthonormal frame R = [t1, t2, e0h] with
                // t1 = n1 / ||n1||, e0h = e0 / ||e0||, t2 = e0h x t1, and the
                // sparse translation-free vertex basis
                //   v0 = [0, 1, -1, 0]/sqrt(2), v1 = [1, 0, 0, -1]/sqrt(2),
                //   v2 = [1, -1, -1, 1]/2,
                // every term of H = alpha * H_theta + beta * g * g^T lives in the
                // exact 8D orthonormal subspace:
                //   0..2: V3 (x) t1,  3..5: V3 (x) t2,  6..7: (V3 * [u0, u1]) (x) e0h,
                // where (u0, u1) is an orthonormal basis of span(V3^T q1, V3^T q2).
                // This avoids materializing H_blocks[10], eliminates 6 cross products,
                // reduces SMEM from 9x9 (20.7 KB, 4 warps/SM) to 8x8 (16.4 KB, 6 warps/SM),
                // and writes each projected 3x3 block once cleanly.
                constexpr int    SharedLanePitch = 32;
                __shared__ Float shared_h[8 * 8 * SharedLanePitch];
                FixedBankSoAMap<8, SharedLanePitch> A8(shared_h + threadIdx.x);

                const Float   inv_n1 = sqrt(geom.inv_n1Sq);
                const Float   inv_n2 = sqrt(geom.inv_n2Sq);
                const Vector3 e0h    = geom.e0 * geom.inv_e0;
                const Vector3 t1     = geom.n1 * inv_n1;
                const Vector3 t2     = e0h.cross(t1);
                const Vector3 n2h    = geom.n2 * inv_n2;
                const Float   c      = n2h.dot(t1);
                const Float   s      = n2h.dot(t2);

                const Float q10 = -geom.e0norm * inv_n1;
                const Float q11 = geom.d03 * geom.inv_e0 * inv_n1;
                const Float q12 = geom.d01 * geom.inv_e0 * inv_n1;
                const Float q21 = geom.d04 * geom.inv_e0 * inv_n2;
                const Float q22 = geom.d02 * geom.inv_e0 * inv_n2;
                const Float q23 = -geom.e0norm * inv_n2;

                constexpr Float InvSqrt2 = Float(0.70710678118654752440);
                constexpr Float Sqrt2    = Float(1.41421356237309504880);

                // Exact V3^T q1 and V3^T q2 using q10+q11+q12 = 0 and q21+q22+q23 = 0.
                Vector3 tq1((q11 - q12) * InvSqrt2, q10 * InvSqrt2, q10);
                Vector3 tq2((q21 - q22) * InvSqrt2, -q23 * InvSqrt2, q23);

                // Orthonormal basis (u0, u1) of span(tq1, tq2) with one re-orthogonalization
                // pass for sliver-triangle precision.
                Float   r11 = tq1.norm();
                Vector3 u0  = tq1 / r11;
                Float   r12 = u0.dot(tq2);
                Vector3 w2  = tq2 - r12 * u0;
                {
                    const Float corr = u0.dot(w2);
                    w2 -= corr * u0;
                    r12 += corr;
                }
                Float         r22      = w2.norm();
                const Vector3 u1       = w2 / r22;
                const Float   tq2_norm = tq2.norm();

                // Overflow/underflow guard before forming quadratic products in A8.
                const Float ab_max = fmax(fabs(dEdtheta_s), fabs(ddEddtheta_s));
                const Float q_max  = fmax(fmax(r11, tq2_norm), geom.inv_e0);
                if(!(r11 > Float(0) && r22 > Float(0) && isfinite(ab_max)
                     && isfinite(q_max) && ab_max > Float(0) && q_max > Float(0)))
                {
                    int slot = 0;
#pragma unroll
                    for(int a = 0; a < 4; ++a)
                        for(int b = a; b < 4; ++b)
                            write_block(a, b, slot++, Matrix3x3::Zero());
                    return;
                }
                const bool need_rescale =
                    (ab_max > Float(1e100)) || (ab_max < Float(1e-100))
                    || (q_max > Float(1e100)) || (q_max < Float(1e-100));

                Float alpha    = dEdtheta_s;
                Float beta     = ddEddtheta_s;
                Float inv_e0_s = geom.inv_e0;
                if(need_rescale)
                {
                    // Divide directly by ab_max / q_max instead of multiplying by
                    // 1 / ab_max, which overflows DBL_MAX on subnormal derivatives.
                    alpha /= ab_max;
                    beta /= ab_max;
                    tq1 /= q_max;
                    tq2 /= q_max;
                    inv_e0_s /= q_max;
                    r11 /= q_max;
                    r12 /= q_max;
                    r22 /= q_max;
                }

                const Float cs       = c * s;
                const Float c2       = c * c;
                const Float s2       = s * s;
                const Float inv_e0Sq = inv_e0_s * inv_e0_s;

                const Float w_11_q1 = beta;
                const Float w_11_q2 = beta * c2 - Float(2) * alpha * cs;
                const Float w_11_12 = beta * c;
                const Float w_21_q1 = -alpha;
                const Float w_21_q2 = beta * cs - alpha * (s2 - c2);
                const Float w_21_21 = beta * s;
                const Float w_22_q2 = beta * s2 + Float(2) * alpha * cs;

                // Populate exact lower triangle of 8x8 symmetric matrix A8.
                // (0..2, 0..2): (t1, t1)
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
#pragma unroll
                    for(int i = j; i < 3; ++i)
                    {
                        Float v = w_11_q1 * tq1(i) * tq1(j) + w_11_q2 * tq2(i) * tq2(j)
                                  + w_11_12 * (tq1(i) * tq2(j) + tq2(i) * tq1(j));
                        if(i == 0 && j == 0)
                            v -= Float(2) * alpha * cs * inv_e0Sq;
                        A8(i, j) = v;
                    }
                }
                // (3..5, 0..2): (t2, t1)
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
#pragma unroll
                    for(int i = 0; i < 3; ++i)
                    {
                        Float v = w_21_q1 * tq1(i) * tq1(j) + w_21_q2 * tq2(i) * tq2(j)
                                  + w_21_21 * tq2(i) * tq1(j);
                        if(i == 0 && j == 0)
                            v -= Float(2) * alpha * s2 * inv_e0Sq;
                        A8(3 + i, j) = v;
                    }
                }
                // (3..5, 3..5): (t2, t2)
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
#pragma unroll
                    for(int i = j; i < 3; ++i)
                    {
                        Float v = w_22_q2 * tq2(i) * tq2(j);
                        if(i == 0 && j == 0)
                            v += Float(2) * alpha * cs * inv_e0Sq;
                        A8(3 + i, 3 + j) = v;
                    }
                }
                // (6..7, 0..7): only 4 nonzero entries in the entire 2x8 tail.
                const Float fac = Sqrt2 * alpha * inv_e0_s;
                A8(6, 0)        = fac * (r11 + c * r12);
                A8(6, 1)        = Float(0);
                A8(6, 2)        = Float(0);
                A8(6, 3)        = fac * (s * r12);
                A8(6, 4)        = Float(0);
                A8(6, 5)        = Float(0);
                A8(6, 6)        = Float(0);
                A8(7, 0)        = fac * (c * r22);
                A8(7, 1)        = Float(0);
                A8(7, 2)        = Float(0);
                A8(7, 3)        = fac * (s * r22);
                A8(7, 4)        = Float(0);
                A8(7, 5)        = Float(0);
                A8(7, 6)        = Float(0);
                A8(7, 7)        = Float(0);

                Vector<Float, 8> eigen_values;
                selfadjoint_evd_fixed_bank_shared<8, false>(A8, eigen_values);

                if(need_rescale)
                {
                    if((ab_max > Float(1) && q_max < Float(1))
                       || (ab_max < Float(1) && q_max > Float(1)))
                    {
                        const Float mixed = ab_max * q_max;
#pragma unroll
                        for(int k = 0; k < 8; ++k)
                            eigen_values(k) = (eigen_values(k) * mixed) * q_max;
                    }
                    else
                    {
#pragma unroll
                        for(int k = 0; k < 8; ++k)
                            eigen_values(k) = ((eigen_values(k) * ab_max) * q_max) * q_max;
                    }
                }

                // Reconstruct the 6 unique 3x3 blocks W_ij = R * S_ij * R^T of the
                // 9D V3 (x) R representation, then algebraically lift to all 10
                // world-space 3x3 vertex blocks with zero extra multiplies.
                auto compute_P = [&](int row, int col) -> Float
                {
                    Float acc = Float(0);
#pragma unroll
                    for(int k = 0; k < 8; ++k)
                        acc = fma(A8(row, k), eigen_values(k) * A8(col, k), acc);
                    return acc;
                };

                const Float pee00 = compute_P(6, 6);
                const Float pee01 = compute_P(6, 7);
                const Float pee11 = compute_P(7, 7);

                Float pe1[2][3];
                Float pe2[2][3];
#pragma unroll
                for(int i = 0; i < 3; ++i)
                {
                    pe1[0][i] = compute_P(6, i);
                    pe1[1][i] = compute_P(7, i);
                    pe2[0][i] = compute_P(6, 3 + i);
                    pe2[1][i] = compute_P(7, 3 + i);
                }

                Matrix3x3 R;
                R.col(0) = t1;
                R.col(1) = t2;
                R.col(2) = e0h;

                auto build_scaled_W = [&](int i, int j, Float scale) -> Matrix3x3
                {
                    Matrix3x3 S;
                    S(0, 0) = compute_P(i, j);
                    S(1, 1) = compute_P(3 + i, 3 + j);
                    S(1, 0) = compute_P(3 + i, j);
                    S(0, 1) = (i == j) ? S(1, 0) : compute_P(i, 3 + j);

                    const Float s20 = u0(i) * pe1[0][j] + u1(i) * pe1[1][j];
                    const Float s21 = u0(i) * pe2[0][j] + u1(i) * pe2[1][j];
                    S(2, 0)         = s20;
                    S(2, 1)         = s21;
                    if(i == j)
                    {
                        S(0, 2) = s20;
                        S(1, 2) = s21;
                    }
                    else
                    {
                        S(0, 2) = u0(j) * pe1[0][i] + u1(j) * pe1[1][i];
                        S(1, 2) = u0(j) * pe2[0][i] + u1(j) * pe2[1][i];
                    }
                    S(2, 2) = u0(i) * (pee00 * u0(j) + pee01 * u1(j))
                              + u1(i) * (pee01 * u0(j) + pee11 * u1(j));

                    return scale * (R * S * R.transpose());
                };

                constexpr Float HalfInvSqrt2 = Float(0.5) * InvSqrt2;
                const Matrix3x3 A00          = build_scaled_W(0, 0, Float(0.5));
                const Matrix3x3 A11          = build_scaled_W(1, 1, Float(0.5));
                const Matrix3x3 A22 = build_scaled_W(2, 2, Float(0.25));
                const Matrix3x3 A01 = build_scaled_W(0, 1, Float(0.5));
                const Matrix3x3 A02 = build_scaled_W(0, 2, HalfInvSqrt2);
                const Matrix3x3 A12 = build_scaled_W(1, 2, HalfInvSqrt2);

                write_block(0, 0, 0, A11 + A22 + (A12 + A12.transpose()));
                write_block(0, 1, 1, A01.transpose() - A12 + A02.transpose() - A22);
                write_block(0, 2, 2, -A01.transpose() - A12 - A02.transpose() - A22);
                write_block(0, 3, 3, -A11 + A22 + (A12 - A12.transpose()));
                write_block(1, 1, 4, A00 + A22 - (A02 + A02.transpose()));
                write_block(1, 2, 5, -A00 + A22 - (A02 - A02.transpose()));
                write_block(1, 3, 6, -A01 + A02 + A12.transpose() - A22);
                write_block(2, 2, 7, A00 + A22 + (A02 + A02.transpose()));
                write_block(2, 3, 8, A01 - A02 + A12.transpose() - A22);
                write_block(3, 3, 9, A11 + A22 - (A12 + A12.transpose()));
            }
        }
    }
}  // namespace

void launch_discrete_shell_bending_gradient_hessian(const BendingGradientHessianLaunchInfo& info)
{
    int n = (int)info.stencils.size();
    if(n <= 0)
        return;

    if(info.gradient_only)
    {
        auto k = DiscreteShellBending_do_compute_gradient_hessian_kernel<true>;
        k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream>>>(
            info.stencils,
            info.stiffnesses,
            info.theta_bars,
            info.h_bars,
            info.volumes,
            info.rest_lengths,
            info.positions,
            info.gradients,
            info.hessians,
            info.dt,
            n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    else
    {
        auto k =
            info.project_hessian ?
                DiscreteShellBending_do_compute_gradient_hessian_kernel<false, true> :
                DiscreteShellBending_do_compute_gradient_hessian_kernel<false, false>;
        constexpr int BlockSize = 32;
        k<<<(n + BlockSize - 1) / BlockSize, BlockSize, 0, info.stream>>>(
            info.stencils,
            info.stiffnesses,
            info.theta_bars,
            info.h_bars,
            info.volumes,
            info.rest_lengths,
            info.positions,
            info.gradients,
            info.hessians,
            info.dt,
            n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

class DiscreteShellBending final : public FiniteElementExtraConstitution
{
    static constexpr U64   DiscreteShellBendingUID = 17;
    static constexpr SizeT StencilSize             = 4;
    static constexpr SizeT HalfHessianSize = StencilSize * (StencilSize + 1) / 2;
    using Base = FiniteElementExtraConstitution;

  public:
    using Base::Base;
    U64 get_uid() const noexcept override { return DiscreteShellBendingUID; }

    class InitInfo
    {
      public:
        bool        valid_bending() const { return oppo_verts.size() == 2; }
        IndexT      edge_index = -1;
        set<IndexT> oppo_verts;
        Float       stiffness = 0.0;
    };

    vector<Vector4i> h_stencils;  // X0, X1, X2, X3; (X1, X2) is middle edge
    vector<Float>    h_bending_stiffness;
    vector<Float>    h_rest_volumes;
    vector<Float>    h_rest_lengths;
    vector<Float>    h_h_bars;
    vector<Float>    h_theta_bars;
    vector<Float>    h_V_bars;

    cuda_tool::DeviceBuffer<Vector4i> stencils;  // X0, X1, X2, X3; (X1, X2) is middle edge
    cuda_tool::DeviceBuffer<Float> bending_stiffnesses;
    cuda_tool::DeviceBuffer<Float> rest_lengths;
    cuda_tool::DeviceBuffer<Float> h_bars;
    cuda_tool::DeviceBuffer<Float> theta_bars;
    cuda_tool::DeviceBuffer<Float> V_bars;

    virtual void do_build(BuildInfo& info) override {}

    virtual void do_init(FilteredInfo& info) override
    {
        namespace DSB = sym::discrete_shell_bending;

        using ForEachInfo = FiniteElementMethod::ForEachInfo;
        auto geo_slots    = world().scene().geometries();

        list<Vector4i> stencil_list;
        list<Float>    bending_stiffness_list;

        // 1) Retrieve Quad Stencils
        info.for_each(  //
            geo_slots,
            [&](const ForEachInfo& I, geometry::SimplicialComplex& sc)
            {
                unordered_map<Vector2i, InitInfo> stencil_map;  // Edge -> opposite vertices

                auto vertex_offset =
                    sc.meta().find<IndexT>(builtin::backend_fem_vertex_offset);
                UIPC_ASSERT(vertex_offset, "Vertex offset not found, why?");
                auto vertex_offset_v = vertex_offset->view().front();

                auto edges = sc.edges().topo().view();

                for(auto&& [i, e] : enumerate(edges))
                {
                    Vector2i E = e;
                    std::sort(E.begin(), E.end());

                    stencil_map[E].edge_index = i;
                }

                auto triangles = sc.triangles().topo().view();
                for(auto&& t : triangles)
                {
                    Vector3i T = t;
                    std::sort(T.begin(), T.end());

                    Vector2i E01 = {T[0], T[1]};
                    Vector2i E02 = {T[0], T[2]};
                    Vector2i E12 = {T[1], T[2]};

                    // insert opposite vertices
                    stencil_map[E01].oppo_verts.insert(T[2]);
                    stencil_map[E02].oppo_verts.insert(T[1]);
                    stencil_map[E12].oppo_verts.insert(T[0]);
                }

                auto bending_stiffnesses = sc.edges().find<Float>("bending_stiffness");
                UIPC_ASSERT(bending_stiffnesses, "Bending stiffness not found, why?");
                auto bs_view = bending_stiffnesses->view();

                for(auto&& [E, info] : stencil_map)
                {
                    if(info.valid_bending())
                    {
                        // X0, X1, X2, X3; (X1, X2) is middle edge
                        Vector4i stencil{*info.oppo_verts.begin(),    // X0
                                         E(0),                        // X1
                                         E(1),                        // X2
                                         *info.oppo_verts.rbegin()};  // X3

                        // convert to fem vertex index
                        stencil_list.push_back(stencil.array() + vertex_offset_v);

                        Float bs = bs_view[info.edge_index];
                        bending_stiffness_list.push_back(bs);
                    }
                }
            });

        // 2) Setup Invariant Data
        h_stencils.resize(stencil_list.size());
        h_bending_stiffness.resize(stencil_list.size());
        std::ranges::move(stencil_list, h_stencils.begin());
        std::ranges::move(bending_stiffness_list, h_bending_stiffness.begin());

        // 3) Setup Related Data
        span x_bars      = info.rest_positions();
        span thicknesses = info.thicknesses();
        h_rest_lengths.resize(h_stencils.size());
        h_h_bars.resize(h_stencils.size());
        h_theta_bars.resize(h_stencils.size());
        h_V_bars.resize(h_stencils.size());

        for(auto&& [i, stencil] : enumerate(h_stencils))
        {
            Vector3 X0         = x_bars[stencil[0]];
            Vector3 X1         = x_bars[stencil[1]];
            Vector3 X2         = x_bars[stencil[2]];
            Vector3 X3         = x_bars[stencil[3]];
            Float   thickness0 = thicknesses[stencil[0]];
            Float   thickness1 = thicknesses[stencil[1]];
            Float   thickness2 = thicknesses[stencil[2]];
            Float   thickness3 = thicknesses[stencil[3]];

            Float L0, V_bar, h_bar, theta_bar;
            DSB::compute_constants(L0,
                                   h_bar,
                                   theta_bar,
                                   V_bar,  //
                                   X0,
                                   X1,
                                   X2,
                                   X3,  //
                                   thickness0,
                                   thickness1,
                                   thickness2,
                                   thickness3);


            h_rest_lengths[i] = L0;
            h_h_bars[i]       = h_bar;
            h_theta_bars[i]   = theta_bar;
            h_V_bars[i]       = V_bar;
        }

        // 4) Copy to Device
        stencils.resize(h_stencils.size());
        stencils.view().copy_from(h_stencils.data());

        bending_stiffnesses.resize(h_bending_stiffness.size());
        bending_stiffnesses.view().copy_from(h_bending_stiffness.data());

        rest_lengths.resize(h_rest_lengths.size());
        rest_lengths.view().copy_from(h_rest_lengths.data());

        h_bars.resize(h_h_bars.size());
        h_bars.view().copy_from(h_h_bars.data());

        theta_bars.resize(h_theta_bars.size());
        theta_bars.view().copy_from(h_theta_bars.data());

        V_bars.resize(h_V_bars.size());
        V_bars.view().copy_from(h_V_bars.data());
    }

    virtual void do_report_extent(ReportExtentInfo& info) override
    {
        info.energy_count(stencils.size());  // Each quad has 1 energy
        info.gradient_count(stencils.size() * StencilSize);  // Each quad has 4 vertices

        if(info.gradient_only())
            return;

        info.hessian_count(stencils.size() * HalfHessianSize);
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        auto k = DiscreteShellBending_do_compute_energy_kernel;
        int  n = (int)info.energies().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                stencils.view(),
                bending_stiffnesses.view(),
                theta_bars.view(),
                h_bars.view(),
                V_bars.view(),
                rest_lengths.view(),
                info.xs(),
                info.energies(),
                info.dt(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        launch_discrete_shell_bending_gradient_hessian(
            BendingGradientHessianLaunchInfo{stencils.view(),
                                             bending_stiffnesses.view(),
                                             theta_bars.view(),
                                             h_bars.view(),
                                             V_bars.view(),
                                             rest_lengths.view(),
                                             info.xs(),
                                             info.gradients(),
                                             info.hessians(),
                                             info.dt(),
                                             info.gradient_only(),
                                             {},
                                             info.stream(),
                                             !engine().is_backward()});
    }
};


REGISTER_SIM_SYSTEM(DiscreteShellBending);
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
class DiffDiscreteShellBending final : public FiniteElementExtraConstitutionDiffParmReporter
{
  public:
    using Base = FiniteElementExtraConstitutionDiffParmReporter;
    using Base::Base;

    virtual U64 get_uid() const noexcept override { return 17; }

    FiniteElementMethod* fem_method   = nullptr;
    FEMDiffSimManager*   rest_manager = nullptr;
    bool                 has_rest     = false;

    virtual void do_build(BuildInfo& info) override
    {
        fem_method   = &require<FiniteElementMethod>();
        rest_manager = &require<FEMDiffSimManager>();
    }

    DiscreteShellBending& constitution() noexcept
    {
        return static_cast<DiscreteShellBending&>(Base::constitution());
    }

    vector<IndexT> h_diff_kappa_parm_indices;
    vector<IndexT> h_diff_kappa_stencil_indices;

    cuda_tool::DeviceBuffer<IndexT> diff_kappa_parm_indices;
    cuda_tool::DeviceBuffer<IndexT> diff_kappa_stencil_indices;

    virtual void do_init(FilteredInfo& info) override
    {
        using ForEachInfo = FiniteElementMethod::ForEachInfo;

        auto geo_slots = world().scene().geometries();

        list<IndexT> diff_kappa_parm_indices_buffer;
        list<IndexT> diff_kappa_stencil_indices_buffer;

        unordered_map<Vector2i, IndexT> edge_to_stencil;
        for(auto&& [index, stencil] : enumerate(constitution().h_stencils))
        {
            Vector2i edge{stencil(1), stencil(2)};
            if(edge(0) > edge(1))
                std::swap(edge(0), edge(1));
            edge_to_stencil.emplace(edge, static_cast<IndexT>(index));
        }

        info.for_each(
            geo_slots,
            [&](const ForEachInfo& info, geometry::SimplicialComplex& sc) -> auto
            {
                auto diff_kappa = sc.edges().find<IndexT>("diff/bending_stiffness");
                auto topo_view = sc.edges().topo().view();

                if(!diff_kappa)
                    return;

                for(auto&& [diff_kappa_v, E] : zip(diff_kappa->view(), topo_view))
                {
                    Vector2i global_edge = E.array() + info.geo_info().vertex_offset;
                    if(global_edge(0) > global_edge(1))
                        std::swap(global_edge(0), global_edge(1));
                    const auto found = edge_to_stencil.find(global_edge);
                    if(diff_kappa_v >= 0 && found != edge_to_stencil.end())
                    {
                        diff_kappa_stencil_indices_buffer.push_back(found->second);
                        diff_kappa_parm_indices_buffer.push_back(diff_kappa_v);
                    }
                }
            });

        h_diff_kappa_parm_indices.resize(diff_kappa_parm_indices_buffer.size());
        h_diff_kappa_stencil_indices.resize(diff_kappa_stencil_indices_buffer.size());

        std::ranges::move(diff_kappa_parm_indices_buffer,
                          h_diff_kappa_parm_indices.begin());
        std::ranges::move(diff_kappa_stencil_indices_buffer,
                          h_diff_kappa_stencil_indices.begin());

        diff_kappa_parm_indices.copy_from(h_diff_kappa_parm_indices);
        diff_kappa_stencil_indices.copy_from(h_diff_kappa_stencil_indices);
        info.for_each(world().scene().rest_geometries(),
                      [&](const ForEachInfo&, geometry::SimplicialComplex& sc)
                      {
                          if(auto p = sc.vertices().find<Vector3i>("diff/position"))
                              for(const auto& indices : p->view())
                                  has_rest |= indices.maxCoeff() >= 0;
                      });
    }

    void do_validate(DiffParmUpdateInfo&) override
    {
        const auto p = world().scene().diff_sim().parameters().view();
        for(auto index : h_diff_kappa_parm_indices)
            UIPC_ASSERT_THROW(index >= 0 && index < p.size()
                                  && std::isfinite(p[index]) && p[index] >= 0,
                              "Bending stiffness must be finite and nonnegative");
    }

    virtual void do_update(DiffParmUpdateInfo& info) override
    {
        using namespace cuda_tool;

        if(has_rest && constitution().stencils.size())
        {
            auto kernel = DiffDiscreteShellBending_refresh_reference_kernel;
            kernel<<<best_grid_dim(constitution().stencils.size(), kernel), best_block_dim(kernel)>>>(
                constitution().stencils.cview(),
                fem_method->x_bars(),
                constitution().rest_lengths.view(),
                constitution().h_bars.view(),
                constitution().theta_bars.view(),
                constitution().V_bars.view());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }

        {
            const int task_count = static_cast<int>(diff_kappa_stencil_indices.size());
            if(task_count > 0)
            {
                auto kernel = DiscreteShellBending_diff_k0_kernel<
                    std::decay_t<decltype(info.parameters().viewer())>,
                    std::decay_t<decltype(diff_kappa_parm_indices.viewer())>,
                    std::decay_t<decltype(diff_kappa_stencil_indices.viewer())>,
                    std::decay_t<decltype(constitution().bending_stiffnesses.viewer())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.parameters().viewer(),
                    diff_kappa_parm_indices.viewer(),
                    diff_kappa_stencil_indices.viewer(),
                    constitution().bending_stiffnesses.viewer());
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
    }

    virtual void do_report_extent(DiffParmExtentInfo& info) override
    {
        // One stencil has 4 vertices, 12 dof, so 4 * matrix3x1
        info.triplet_count(4 * diff_kappa_stencil_indices.size()
                           + (has_rest ? 48 * constitution().stencils.size() : 0));
    }

    virtual void do_assemble(DiffParmInfo& info) override
    {
        using namespace cuda_tool;
        namespace DSB = sym::discrete_shell_bending;

        if(has_rest && constitution().stencils.size())
        {
            const auto count  = 12 * constitution().stencils.size();
            auto       kernel = bending_rest_parameters_kernel;
            kernel<<<best_grid_dim(count, kernel), best_block_dim(kernel)>>>(
                constitution().stencils.cview(),
                constitution().bending_stiffnesses.cview(),
                rest_manager->rest_parameter_indices(),
                info.xs(),
                info.x_bars(),
                info.is_fixed(),
                info.pGpP().subview(4 * diff_kappa_stencil_indices.size(), 4 * count),
                info.dt());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }

        {
            const int task_count = static_cast<int>(diff_kappa_stencil_indices.size());
            if(task_count > 0)
            {
                auto kernel = DiscreteShellBending_diff_k1_kernel<
                    std::decay_t<decltype(diff_kappa_stencil_indices.viewer())>,
                    std::decay_t<decltype(diff_kappa_parm_indices.viewer())>,
                    std::decay_t<decltype(constitution().stencils.viewer())>,
                    std::decay_t<decltype(constitution().bending_stiffnesses.viewer())>,
                    std::decay_t<decltype(constitution().theta_bars.viewer())>,
                    std::decay_t<decltype(info.thicknesses().viewer())>,
                    std::decay_t<decltype(constitution().h_bars.viewer())>,
                    std::decay_t<decltype(constitution().V_bars.viewer())>,
                    std::decay_t<decltype(constitution().rest_lengths.viewer())>,
                    std::decay_t<decltype(info.xs().viewer())>,
                    std::decay_t<decltype(info.is_fixed().viewer())>,
                    std::decay_t<decltype(info.pGpP().viewer())>,
                    std::decay_t<decltype(info.dt())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    diff_kappa_stencil_indices.viewer(),
                    diff_kappa_parm_indices.viewer(),
                    constitution().stencils.viewer(),
                    constitution().bending_stiffnesses.viewer(),
                    constitution().theta_bars.viewer(),
                    info.thicknesses().viewer(),
                    constitution().h_bars.viewer(),
                    constitution().V_bars.viewer(),
                    constitution().rest_lengths.viewer(),
                    info.xs().viewer(),
                    info.is_fixed().viewer(),
                    info.pGpP().viewer(),
                    info.dt());
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
    }
};

REGISTER_SIM_SYSTEM(DiffDiscreteShellBending);

}  // namespace uipc::backend::cuda
