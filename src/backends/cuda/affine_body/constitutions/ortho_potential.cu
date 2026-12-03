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
#include <utils/make_spd.h>
#include <sim_engine.h>
#include <cuda_tool/eigen/svd.h>
#include <utils/fixed_bank_soa_evd.h>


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

    // Exact closed-form PSD-projected 9x9 Hessian of E(A) = kappa * ||A A^T - I||_F^2
    // via 3x3 SVD A = U * diag(S) * V^T (row-major vec(A) = q[3..11]):
    //   scale modes (u_i v_i^T):               lam = kappa * (12*s_i^2 - 4)
    //   flip  modes (u_i v_j^T + u_j v_i^T)/s2: lam = 4*kappa * (s_i^2 + s_i*s_j + s_j^2 - 1)
    //   twist modes (u_i v_j^T - u_j v_i^T)/s2: lam = 4*kappa * (s_i^2 - s_i*s_j + s_j^2 - 1)
    // Valid for arbitrary (including signed/singular) singular values; needs zero
    // shared memory and zero 9x9 EVD.
    inline __device__ void ortho_potential_hessian_psd_svd(Matrix9x9& H9,
                                                           Float      kappa,
                                                           const Vector12& q,
                                                           Float           Vdt2)
    {
        Matrix3x3 A;
        A(0, 0) = q(3);
        A(0, 1) = q(4);
        A(0, 2) = q(5);
        A(1, 0) = q(6);
        A(1, 1) = q(7);
        A(1, 2) = q(8);
        A(2, 0) = q(9);
        A(2, 1) = q(10);
        A(2, 2) = q(11);

        Matrix3x3 U, V;
        Vector3   S;
        cuda_tool::eigen::svd(A, U, S, V);

        H9.setZero();
        auto add_mode = [&](Float weight, const Float(&e)[9])
        {
#pragma unroll
            for(int r = 0; r < 9; ++r)
            {
                const Float wr = weight * e[r];
#pragma unroll
                for(int c = r; c < 9; ++c)
                    H9(r, c) = fma(wr, e[c], H9(r, c));
            }
        };

#pragma unroll
        for(int i = 0; i < 3; ++i)
        {
            const Float lam = kappa * (Float(12) * S(i) * S(i) - Float(4));
            if(lam > Float(0))
            {
                Float e[9];
#pragma unroll
                for(int r = 0; r < 3; ++r)
#pragma unroll
                    for(int c = 0; c < 3; ++c)
                        e[3 * r + c] = U(r, i) * V(c, i);
                add_mode(lam * Vdt2, e);
            }
        }

        constexpr int pair_i[3] = {0, 0, 1};
        constexpr int pair_j[3] = {1, 2, 2};
#pragma unroll
        for(int p = 0; p < 3; ++p)
        {
            const int   i         = pair_i[p];
            const int   j         = pair_j[p];
            const Float base      = S(i) * S(i) + S(j) * S(j) - Float(1);
            const Float cross     = S(i) * S(j);
            const Float lam_flip  = Float(4) * kappa * (base + cross);
            const Float lam_twist = Float(4) * kappa * (base - cross);
            if(lam_flip > Float(0) || lam_twist > Float(0))
            {
                Float uv_ij[9], uv_ji[9];
#pragma unroll
                for(int r = 0; r < 3; ++r)
#pragma unroll
                    for(int c = 0; c < 3; ++c)
                    {
                        uv_ij[3 * r + c] = U(r, i) * V(c, j);
                        uv_ji[3 * r + c] = U(r, j) * V(c, i);
                    }
                if(lam_flip > Float(0))
                {
                    Float e[9];
#pragma unroll
                    for(int k = 0; k < 9; ++k)
                        e[k] = uv_ij[k] + uv_ji[k];
                    add_mode(Float(0.5) * lam_flip * Vdt2, e);
                }
                if(lam_twist > Float(0))
                {
                    Float e[9];
#pragma unroll
                    for(int k = 0; k < 9; ++k)
                        e[k] = uv_ij[k] - uv_ji[k];
                    add_mode(Float(0.5) * lam_twist * Vdt2, e);
                }
            }
        }

#pragma unroll
        for(int r = 0; r < 9; ++r)
#pragma unroll
            for(int c = r + 1; c < 9; ++c)
                H9(c, r) = H9(r, c);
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
            Matrix12x12 H = Matrix12x12::Zero();
            Matrix9x9   H9;
            if constexpr(ProjectHessian)
            {
                ortho_potential_hessian_psd_svd(H9, kappa, q, Vdt2);
            }
            else
            {
                AOP::ddEddq(H9, kappa, q);
                H9 *= Vdt2;
            }
            H.block<9, 9>(3, 3) = H9;
            body_hessian(i)     = H;
        }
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
        k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream>>>(
            info.qs, info.volumes, info.gradients, info.hessians, info.kappas, info.dt, n);
    }
    else
    {
        auto k = info.project_hessian ?
                     ortho_potential_compute_gradient_hessian_kernel<false, true> :
                     ortho_potential_compute_gradient_hessian_kernel<false, false>;
        k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream>>>(
            info.qs, info.volumes, info.gradients, info.hessians, info.kappas, info.dt, n);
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
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                info.energies(), info.qs(), kappas.cview(), info.volumes(), info.dt(), n);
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
