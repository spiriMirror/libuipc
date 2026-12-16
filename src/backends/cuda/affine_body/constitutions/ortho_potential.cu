/*
 * NVIDIA contributions: shared-workspace material PSD projection and
 * gradient-only launch selection; launches on the provided assembly and energy
 * streams with one-warp launch shapes.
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
#include <affine_body/affine_body_constitution.h>
#include <affine_body/affine_body_dynamics.h>
#include <uipc/common/enumerate.h>
#include <affine_body/abd_energy.h>
#include <affine_body/affine_body_diff_parm_reporter.h>
#include <affine_body/constitutions/diff_volume_function.h>
#include <affine_body/constitutions/ortho_potential_function.h>
#include <affine_body/constitutions/shape_stiffness_adjoint.h>
#include <algorithm/qr_svd.hpp>
#include <utils/make_spd.h>
#include <sim_engine.h>


namespace uipc::backend::cuda
{
namespace
{
    namespace AOP = sym::abd_ortho_potential;

    struct OrthoGradient
    {
        __device__ static void gradient(Vector9& out, const Vector12& q)
        {
            AOP::dEdq(out, Float{1}, q);
        }
    };

    __global__ void ortho_potential_compute_energy_kernel(
        cuda_tool::BufferView<Float>     shape_energies,
        cuda_tool::CBufferView<Vector12> qs,
        cuda_tool::CBufferView<Float>    kappas,
        cuda_tool::CBufferView<Float>    volumes,
        Float                            dt,
        int                              n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        auto& q      = qs(i);
        auto& volume = volumes(i);
        auto  kappa  = kappas(i);
        Float Vdt2   = volume * dt * dt;

        Float E;
        AOP::E(E, kappa, q);

        shape_energies(i) = E * Vdt2;
    }

    __device__ __forceinline__ Matrix3x3 ortho_conjugate_U_Ht_UT(const Matrix3x3& U,
                                                                 const Matrix3x3& Ht)
    {
        Matrix3x3 M;
#pragma unroll
        for(int i = 0; i < 3; ++i)
        {
            const Float u0 = U(i, 0);
            const Float u1 = U(i, 1);
            const Float u2 = U(i, 2);
            M(i, 0)        = u0 * Ht(0, 0) + u1 * Ht(1, 0) + u2 * Ht(2, 0);
            M(i, 1)        = u0 * Ht(0, 1) + u1 * Ht(1, 1) + u2 * Ht(2, 1);
            M(i, 2)        = u0 * Ht(0, 2) + u1 * Ht(1, 2) + u2 * Ht(2, 2);
        }
        Matrix3x3 out;
#pragma unroll
        for(int j = 0; j < 3; ++j)
        {
            const Float u0 = U(j, 0);
            const Float u1 = U(j, 1);
            const Float u2 = U(j, 2);
            out(0, j)      = M(0, 0) * u0 + M(0, 1) * u1 + M(0, 2) * u2;
            out(1, j)      = M(1, 0) * u0 + M(1, 1) * u1 + M(1, 2) * u2;
            out(2, j)      = M(2, 0) * u0 + M(2, 1) * u1 + M(2, 2) * u2;
        }
        return out;
    }

    __device__ __forceinline__ Matrix3x3 ortho_conjugate_U_Ht_UT_sym(const Matrix3x3& U,
                                                                     const Matrix3x3& Ht)
    {
        Matrix3x3 M;
#pragma unroll
        for(int i = 0; i < 3; ++i)
        {
            const Float u0 = U(i, 0);
            const Float u1 = U(i, 1);
            const Float u2 = U(i, 2);
            M(i, 0)        = u0 * Ht(0, 0) + u1 * Ht(0, 1) + u2 * Ht(0, 2);
            M(i, 1)        = u0 * Ht(0, 1) + u1 * Ht(1, 1) + u2 * Ht(1, 2);
            M(i, 2)        = u0 * Ht(0, 2) + u1 * Ht(1, 2) + u2 * Ht(2, 2);
        }
        Matrix3x3 out;
#pragma unroll
        for(int j = 0; j < 3; ++j)
        {
            const Float u0 = U(j, 0);
            const Float u1 = U(j, 1);
            const Float u2 = U(j, 2);
#pragma unroll
            for(int i = 0; i <= j; ++i)
            {
                const Float v = M(i, 0) * u0 + M(i, 1) * u1 + M(i, 2) * u2;
                out(i, j)     = v;
                out(j, i)     = v;
            }
        }
        return out;
    }

    // Analytic PSD-projected 9x9 Hessian of E(B) = kappa * ||B^T B - I||_F^2
    // scaled by Vdt2, where vec(B) = q[3..11] (column-major).
    // Uses the exact closed-form eigensystem in the 3x3 SVD (U, V) basis:
    //   stretch eigenvalues: 4*kappa*(3*s_k^2 - 1)
    //   twist eigenvalues:   4*kappa*(s_i^2 - s_i*s_j + s_j^2 - 1)
    //   flip eigenvalues:    4*kappa*(s_i^2 + s_i*s_j + s_j^2 - 1)
    // Writes directly into the 12x12 body_hessian without 9x9 EVD or shared memory.
    __device__ __forceinline__ void ortho_write_psd_hessian(Matrix12x12&    dst,
                                                            const Vector12& q,
                                                            Float kappa,
                                                            Float Vdt2)
    {
        dst.topRows<3>().setZero();
        dst.block<9, 3>(3, 0).setZero();

        const Float scale4 = Float(4) * kappa * Vdt2;
        if(scale4 == Float(0))
        {
            dst.block<9, 9>(3, 3).setZero();
            return;
        }

        const Matrix3x3 B = Eigen::Map<const Matrix3x3>(q.data() + 3);
        Matrix3x3       U, V;
        Vector3         S;
        math::qr_svd(B, S, U, V);

        const Float s0  = S(0);
        const Float s1  = S(1);
        const Float s2  = S(2);
        const Float s00 = s0 * s0;
        const Float s11 = s1 * s1;
        const Float s22 = s2 * s2;

        const Float ls0 = fmax(Float(0), scale4 * (Float(3) * s00 - Float(1)));
        const Float ls1 = fmax(Float(0), scale4 * (Float(3) * s11 - Float(1)));
        const Float ls2 = fmax(Float(0), scale4 * (Float(3) * s22 - Float(1)));

        const Float s1s2 = s1 * s2;
        const Float s0s2 = s0 * s2;
        const Float s0s1 = s0 * s1;

        const Float tw0 = fmax(Float(0), scale4 * (s11 - s1s2 + s22 - Float(1)));
        const Float fl0 = fmax(Float(0), scale4 * (s11 + s1s2 + s22 - Float(1)));
        const Float tw1 = fmax(Float(0), scale4 * (s00 - s0s2 + s22 - Float(1)));
        const Float fl1 = fmax(Float(0), scale4 * (s00 + s0s2 + s22 - Float(1)));
        const Float tw2 = fmax(Float(0), scale4 * (s00 - s0s1 + s11 - Float(1)));
        const Float fl2 = fmax(Float(0), scale4 * (s00 + s0s1 + s11 - Float(1)));

        const Float a0 = Float(0.5) * (fl0 + tw0);
        const Float b0 = Float(0.5) * (fl0 - tw0);
        const Float a1 = Float(0.5) * (fl1 + tw1);
        const Float b1 = Float(0.5) * (fl1 - tw1);
        const Float a2 = Float(0.5) * (fl2 + tw2);
        const Float b2 = Float(0.5) * (fl2 - tw2);

#pragma unroll
        for(int p = 0; p < 3; ++p)
        {
            const Float vp0 = V(p, 0);
            const Float vp1 = V(p, 1);
            const Float vp2 = V(p, 2);

            Matrix3x3 Ht;
            Ht(0, 0) = ls0 * vp0 * vp0 + a2 * vp1 * vp1 + a1 * vp2 * vp2;
            Ht(1, 1) = a2 * vp0 * vp0 + ls1 * vp1 * vp1 + a0 * vp2 * vp2;
            Ht(2, 2) = a1 * vp0 * vp0 + a0 * vp1 * vp1 + ls2 * vp2 * vp2;
            Ht(0, 1) = b2 * vp0 * vp1;
            Ht(0, 2) = b1 * vp0 * vp2;
            Ht(1, 2) = b0 * vp1 * vp2;
            dst.block<3, 3>(3 + 3 * p, 3 + 3 * p) = ortho_conjugate_U_Ht_UT_sym(U, Ht);

#pragma unroll
            for(int r = p + 1; r < 3; ++r)
            {
                const Float vr0 = V(r, 0);
                const Float vr1 = V(r, 1);
                const Float vr2 = V(r, 2);

                Ht(0, 0) = ls0 * vp0 * vr0 + a2 * vp1 * vr1 + a1 * vp2 * vr2;
                Ht(1, 1) = a2 * vp0 * vr0 + ls1 * vp1 * vr1 + a0 * vp2 * vr2;
                Ht(2, 2) = a1 * vp0 * vr0 + a0 * vp1 * vr1 + ls2 * vp2 * vr2;
                Ht(0, 1) = b2 * vp1 * vr0;
                Ht(1, 0) = b2 * vp0 * vr1;
                Ht(0, 2) = b1 * vp2 * vr0;
                Ht(2, 0) = b1 * vp0 * vr2;
                Ht(1, 2) = b0 * vp2 * vr1;
                Ht(2, 1) = b0 * vp1 * vr2;

                const Matrix3x3 blk = ortho_conjugate_U_Ht_UT(U, Ht);
                dst.block<3, 3>(3 + 3 * p, 3 + 3 * r) = blk;
                dst.block<3, 3>(3 + 3 * r, 3 + 3 * p) = blk.transpose();
            }
        }
    }

    template <bool GradientOnly, bool ProjectHessian = true>
    __global__ void ortho_potential_compute_gradient_hessian_kernel(
        cuda_tool::CBufferView<Vector12>   qs,
        cuda_tool::CBufferView<Float>      volumes,
        cuda_tool::BufferView<Vector12>    gradients,
        cuda_tool::BufferView<Matrix12x12> body_hessian,
        cuda_tool::CBufferView<Float>      kappas,
        Float                              dt,
        int                                n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        Vector12 G = Vector12::Zero();

        const auto& q      = qs(i);
        Float       kappa  = kappas(i);
        const auto& volume = volumes(i);

        Float Vdt2 = volume * dt * dt;

        Vector9 G9;
        AOP::dEdq(G9, kappa, q);
        G.segment<9>(3) = G9 * Vdt2;
        gradients(i)    = G;

        if constexpr(!GradientOnly)
        {
            if constexpr(ProjectHessian)
            {
                ortho_write_psd_hessian(body_hessian(i), q, kappa, Vdt2);
            }
            else
            {
                Matrix12x12& dst = body_hessian(i);
                dst.topRows<3>().setZero();
                dst.block<9, 3>(3, 0).setZero();
                auto H9x9 = dst.block<9, 9>(3, 3);
                AOP::ddEddq(H9x9, kappa * Vdt2, q);
            }
        }
    }

    int cached_ortho_sm_count()
    {
        static thread_local int cached_device = -1;
        static thread_local int cached_sms    = 0;
        int                     device        = 0;
        CUDA_TOOL_CHECK(cudaGetDevice(&device));
        if(device != cached_device || cached_sms <= 0)
        {
            CUDA_TOOL_CHECK(cudaDeviceGetAttribute(
                &cached_sms, cudaDevAttrMultiProcessorCount, device));
            cached_device = device;
        }
        return cached_sms;
    }
}  // namespace

void launch_ortho_potential_gradient_hessian(const OrthoPotentialGradientHessianLaunchInfo& info)
{
    using namespace cuda_tool;
    auto N             = info.qs.size();
    auto gradient_only = info.gradient_only;

    namespace AOP = sym::abd_ortho_potential;

    int n = (int)N;
    if(n <= 0)
        return;

    if(gradient_only)
    {
        auto k = ortho_potential_compute_gradient_hessian_kernel<true>;
        k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream>>>(
            info.qs, info.volumes, info.gradients, info.hessians, info.kappas, info.dt, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    else
    {
        auto k = info.project_hessian ?
                     ortho_potential_compute_gradient_hessian_kernel<false, true> :
                     ortho_potential_compute_gradient_hessian_kernel<false, false>;
        // Spread FP64-heavy analytic 3x3 SVD bodies across SMs when body count
        // is small/moderate; 8..64 threads per block saturates the 1:64 FP64 pipe.
        const int sm_count  = cached_ortho_sm_count();
        const int block_dim = n <= sm_count * 8  ? 8 :
                              n <= sm_count * 16 ? 16 :
                              n <= sm_count * 32 ? 32 :
                                                   64;
        const int grid      = (n + block_dim - 1) / block_dim;
        k<<<grid, block_dim, 0, info.stream>>>(
            info.qs, info.volumes, info.gradients, info.hessians, info.kappas, info.dt, n);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
}

class OrthoPotential final : public AffineBodyConstitution
{
  public:
    static constexpr U64 ConstitutionUID = 1ull;

    using AffineBodyConstitution::AffineBodyConstitution;

    vector<Float> h_kappas;

    cuda_tool::DeviceBuffer<Float> kappas;

    AffineShapeStiffnessAdjoint<OrthoGradient> stiffness_adjoint;

    virtual void do_build(AffineBodyConstitution::BuildInfo& info) override
    {
        if(auto* manager = find<GlobalDiffSimManager>())
            stiffness_adjoint.register_callbacks(
                *manager,
                *this,
                require<AffineBodyDynamics>(),
                kappas,
                world().scene().dt(),
                [this] { return world().scene().diff_sim().parameters().view(); });
    }

    U64 get_uid() const override { return ConstitutionUID; }

    void do_init(AffineBodyDynamics::FilteredInfo& info) override
    {
        using ForEachInfo = AffineBodyDynamics::ForEachInfo;

        // find out constitution coefficients
        h_kappas.resize(info.body_count());
        auto geo_slots = world().scene().geometries();

        info.for_each(
            geo_slots,
            [](geometry::SimplicialComplex& sc)
            { return sc.instances().find<Float>("kappa")->view(); },
            [&](const ForEachInfo& I, Float kappa)
            {
                auto bodyI      = I.global_index();
                h_kappas[bodyI] = kappa;
            });

        auto async_copy = []<typename T>(span<T> src, cuda_tool::DeviceBuffer<T>& dst)
        {
            cuda_tool::BufferLaunch().resize<T>(dst, src.size());
            cuda_tool::BufferLaunch().copy<T>(dst.view(), src.data());
        };

        async_copy(span{h_kappas}, kappas);
        stiffness_adjoint.init(info, world());
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        using namespace cuda_tool;

        auto body_count = info.qs().size();

        namespace AOP = sym::abd_ortho_potential;

        auto k = ortho_potential_compute_energy_kernel;
        int  n = (int)body_count;
        if(n > 0)
        {
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                info.energies(), info.qs(), kappas.cview(), info.volumes(), info.dt(), n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        launch_ortho_potential_gradient_hessian(
            OrthoPotentialGradientHessianLaunchInfo{info.qs(),
                                                    info.volumes(),
                                                    info.gradients(),
                                                    info.hessians(),
                                                    kappas.cview(),
                                                    info.dt(),
                                                    info.gradient_only(),
                                                    info.stream(),
                                                    !engine().is_backward()});
    }
};

REGISTER_SIM_SYSTEM(OrthoPotential);
}  // namespace uipc::backend::cuda
