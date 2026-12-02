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
#include <utils/fixed_bank_soa_evd.h>
#include <utils/warp_spd.h>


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
            // one slot of the pitch per thread of the block
            constexpr int SharedLanePitch = 16;
            UIPC_KERNEL_ASSERT(blockDim.x <= SharedLanePitch,
                               "ortho potential Hessian: %d threads per block, at most %d",
                               (int)blockDim.x,
                               SharedLanePitch);
            __shared__ Float shared_h[9 * 9 * SharedLanePitch];

            FixedBankSoAMap<9, SharedLanePitch> H9x9(shared_h + threadIdx.x);
            AOP::ddEddq(H9x9, kappa, q);

            Matrix12x12 H              = Matrix12x12::Zero();
            auto        H9x9_projected = H.block<9, 9>(3, 3);
            if constexpr(ProjectHessian)
                make_spd_fixed_bank_shared_upper_fma<9>(H9x9, H9x9_projected);
            else
                H9x9_projected = H9x9;
            H9x9_projected *= Vdt2;
            body_hessian(i) = H;
        }
    }

    // One warp per affine body using warp-cooperative cyclic Jacobi PSD
    // projection (warp_make_spd<9>), avoiding single-thread serial EVD when
    // body counts are moderate and SMs would otherwise sit idle.
    __global__ void __launch_bounds__(32)
        ortho_potential_compute_gradient_hessian_warp_kernel(
            cuda_tool::CBufferView<Vector12>   qs,
            cuda_tool::CBufferView<Float>      volumes,
            cuda_tool::BufferView<Vector12>    gradients,
            cuda_tool::BufferView<Matrix12x12> body_hessian,
            cuda_tool::CBufferView<Float>      kappas,
            Float                              dt,
            int                                n)
    {
        const int i = blockIdx.x;
        if(i >= n)
            return;
        const int lane = threadIdx.x;

        __shared__ Float A[9 * 9];
        __shared__ Float A2[9 * 9];
        __shared__ Float V[9 * 9];
        __shared__ Float V2[9 * 9];
        __shared__ Float P[9 * 9];
        __shared__ Float rot[warp_spd_rot_size<9>];
        __shared__ int   part[9];

        const Float Vdt2 = volumes(i) * dt * dt;
        if(lane == 0)
        {
            const auto& q     = qs(i);
            const Float kappa = kappas(i);

            Vector12 G = Vector12::Zero();
            Vector9  G9;
            AOP::dEdq(G9, kappa, q);
            G.segment<9>(3) = G9 * Vdt2;
            gradients(i)    = G;

            Eigen::Map<Matrix9x9> H9x9(A);
            AOP::ddEddq(H9x9, kappa, q);
        }
        __syncwarp();

        warp_make_spd<9>(A, A2, V, V2, rot, part, P, lane);

        Float* dst = body_hessian(i).data();
#pragma unroll
        for(int k = 0; k < 5; ++k)
        {
            const int e = lane + 32 * k;
            if(e < 144)
            {
                const int r = e % 12;
                const int c = e / 12;
                dst[e] = (r >= 3 && c >= 3) ? P[(r - 3) + (c - 3) * 9] * Vdt2 : Float(0);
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
    }
    else if(info.project_hessian && n <= 4 * cached_ortho_sm_count())
    {
        ortho_potential_compute_gradient_hessian_warp_kernel<<<n, 32, 0, info.stream>>>(
            info.qs, info.volumes, info.gradients, info.hessians, info.kappas, info.dt, n);
    }
    else
    {
        constexpr int BlockSize = 16;
        auto          k         = info.project_hessian ?
                                      ortho_potential_compute_gradient_hessian_kernel<false, true> :
                                      ortho_potential_compute_gradient_hessian_kernel<false, false>;
        k<<<(n + BlockSize - 1) / BlockSize, BlockSize, 0, info.stream>>>(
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
