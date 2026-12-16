/*
 * NVIDIA contributions: side-stream launches.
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

#include <sim_system.h>
#include <sim_engine.h>
#include <affine_body/constitutions/arap_function.h>
#include <affine_body/constitutions/shape_stiffness_adjoint.h>
#include <affine_body/affine_body_constitution.h>
#include <affine_body/affine_body_dynamics.h>
#include <uipc/common/enumerate.h>
#include <affine_body/abd_energy.h>
#include <cuda_tool/cuda_tool.h>
#include <utils/make_spd.h>

namespace uipc::backend::cuda
{
namespace
{
    namespace abd_arap = sym::abd_arap;

    struct ArapGradient
    {
        __device__ static void gradient(Vector9& out, const Vector12& q)
        {
            abd_arap::dEdq(out, Float{1}, q);
        }
    };

    __global__ void arap_compute_energy_kernel(cuda_tool::BufferView<Float> shape_energies,
                                               cuda_tool::CBufferView<Vector12> qs,
                                               cuda_tool::CBufferView<Float> kappas,
                                               cuda_tool::CBufferView<Float> volumes,
                                               Float dt,
                                               int   n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        auto& q      = qs(i);
        auto& volume = volumes(i);
        auto  kappa  = kappas(i);

        Float Vdt2 = volume * dt * dt;

        Float E;
        abd_arap::E(E, kappa, q);

        shape_energies(i) = E * Vdt2;
    }

    __global__ void arap_compute_gradient_hessian_kernel(
        cuda_tool::CBufferView<Vector12>   qs,
        cuda_tool::CBufferView<Float>      volumes,
        cuda_tool::BufferView<Vector12>    gradients,
        cuda_tool::BufferView<Matrix12x12> hessians,
        cuda_tool::CBufferView<Float>      kappas,
        Float                              dt,
        bool                               gradient_only,
        bool                               project_hessian,
        int                                n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        Matrix12x12 H = Matrix12x12::Zero();
        Vector12    G = Vector12::Zero();

        const auto& q      = qs(i);
        Float       kappa  = kappas(i);
        const auto& volume = volumes(i);

        Float Vdt2 = volume * dt * dt;

        Vector9 G9;
        abd_arap::dEdq(G9, kappa, q);
        G.segment<9>(3) = G9 * Vdt2;
        gradients(i)    = G;

        if(gradient_only)
            return;

        Matrix9x9 H9x9;
        abd_arap::ddEddq(H9x9, kappa, q, project_hessian);
        H.block<9, 9>(3, 3) = H9x9 * Vdt2;

        hessians(i) = H;
    }
}  // namespace

class ARAP final : public AffineBodyConstitution
{
  public:
    static constexpr U64 ConstitutionUID = 2ull;

    using AffineBodyConstitution::AffineBodyConstitution;

    vector<Float> h_kappas;

    cuda_tool::DeviceBuffer<Float> kappas;

    AffineShapeStiffnessAdjoint<ArapGradient> stiffness_adjoint;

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

        //SizeT bodyI = 0;
        info.for_each(
            geo_slots,
            [](geometry::SimplicialComplex& sc)
            { return sc.instances().find<Float>("kappa")->view(); },
            [&](const ForEachInfo& I, Float kappa)
            { h_kappas[I.global_index()] = kappa; });

        _build_on_device();
        stiffness_adjoint.init(info, world());
    }

    void _build_on_device()
    {
        auto async_copy = []<typename T>(span<T> src, cuda_tool::DeviceBuffer<T>& dst)
        {
            cuda_tool::BufferLaunch().resize<T>(dst, src.size());
            cuda_tool::BufferLaunch().copy<T>(dst.view(), src.data());
        };

        async_copy(span{h_kappas}, kappas);
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        auto body_count = info.qs().size();

        int n = (int)body_count;
        if(n > 0)
        {
            auto k = arap_compute_energy_kernel;
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.energies(), info.qs(), kappas.cview(), info.volumes(), info.dt(), n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        auto N             = info.qs().size();
        auto gradient_only = info.gradient_only();

        int n = (int)N;
        if(n > 0)
        {
            auto k = arap_compute_gradient_hessian_kernel;
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.qs(),
                info.volumes(),
                info.gradients(),
                info.hessians(),
                kappas.cview(),
                info.dt(),
                gradient_only,
                !engine().is_backward(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};

REGISTER_SIM_SYSTEM(ARAP);
}  // namespace uipc::backend::cuda
