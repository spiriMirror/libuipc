/*
 * NVIDIA contributions: side-stream launches and one-warp launch shapes.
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

#include <affine_body/affine_body_kinetic.h>
#include <time_integrator/bdf1_flag.h>
#include <affine_body/affine_body_diff_dof_reporter.h>
#include <affine_body/affine_body_diff_parm_reporter.h>
#include <utils/matrix_unpacker.h>
#include <utils/matrix_assembler.h>
#include <affine_body/utils.h>
#include <kernel_cout.h>
#include <cuda_tool/eigen.h>
#include <affine_body/affine_body_kinetic_diff_parm_reporter.h>
#include <affine_body/affine_body_kinetic.h>
#include <finite_element/finite_element_diff_dof_reporter.h>

#include <cuda_tool/cuda_tool.h>
#include <kernel_cout.h>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1>
    __global__ void AffineBodyBdf1Kinetic_diff_k0_kernel(int      count,
                                                         Capture0 H_k_k_1,
                                                         Capture1 masses,
                                                         cuda_tool::CBufferView<IndexT> dynamic,
                                                         cuda_tool::CBufferView<IndexT> fixed,
                                                         cuda_tool::CBufferView<IndexT> external)
    {
        int bodyI = blockIdx.x * blockDim.x + threadIdx.x;
        if(bodyI >= count)
            return;

        Matrix12x12 H = Matrix12x12::Zero();
        if(!fixed(bodyI) && !external(bodyI))
            H = -(dynamic(bodyI) ? Float{2} : Float{1}) * masses(bodyI).to_mat();

        // unpack 12x12 to 3x3
        TripletMatrixUnpacker MU{H_k_k_1};

        MU.template block<4, 4>(bodyI * 16).write(bodyI * 4, bodyI * 4, H);
    }

    template <typename Capture0, typename Capture1>
    __global__ void AffineBodyBdf1Kinetic_diff_k1_kernel(int      count,
                                                         Capture0 H_k_k_1,
                                                         Capture1 masses,
                                                         cuda_tool::CBufferView<IndexT> dynamic,
                                                         cuda_tool::CBufferView<IndexT> fixed,
                                                         cuda_tool::CBufferView<IndexT> external)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        Matrix12x12 H = Matrix12x12::Zero();
        if(!fixed(I) && !external(I))
            H = -(dynamic(I) ? Float{2} : Float{1}) * masses(I).to_mat();

        TripletMatrixUnpacker MU{H_k_k_1};

        MU.template block<4, 4>(I * 16).write(I * 4, I * 4, H);
    }

    template <typename Capture0, typename Capture1>
    __global__ void AffineBodyBdf1Kinetic_diff_k2_kernel(int      count,
                                                         Capture0 H_k_k_2,
                                                         Capture1 masses,
                                                         cuda_tool::CBufferView<IndexT> dynamic,
                                                         cuda_tool::CBufferView<IndexT> fixed,
                                                         cuda_tool::CBufferView<IndexT> external)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        Matrix12x12 H = Matrix12x12::Zero();
        if(dynamic(I) && !fixed(I) && !external(I))
            H = masses(I).to_mat();

        TripletMatrixUnpacker MU{H_k_k_2};

        MU.template block<4, 4>(I * 16).write(I * 4, I * 4, H);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void AffineBodyBdf1Kinetic_diff_k3_kernel(int      count,
                                                         Capture0 parameters,
                                                         Capture1 v0_parm_indices,
                                                         Capture2 v0_indices,
                                                         Capture3 velocities)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        const Vector12i& v0_parm_index = v0_parm_indices(I);
        auto&            v0_index      = v0_indices(I);
        Vector12         v0            = velocities(v0_index);
        for(int i = 0; i < 12; i++)
        {
            auto parm_i = v0_parm_index(i);
            if(parm_i >= 0)
            {
                v0(i) = parameters(parm_i);
            }
        }
        velocities(v0_index) = v0;
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6>
    __global__ void AffineBodyBdf1Kinetic_diff_k4_kernel(int      count,
                                                         Capture0 v0_indices,
                                                         Capture1 v0_parm_indices,
                                                         Capture2 masses,
                                                         Capture3 is_fixed,
                                                         Capture4 is_dynamic,
                                                         Capture5 pGpP,
                                                         Capture6 dt)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto        index = v0_indices(I);
        const auto& m     = masses(index);

        Vector12i   parm_index = v0_parm_indices(I);
        Matrix12x12 pGpQv;

        if(is_fixed(index) || !is_dynamic(index))
        {
            pGpQv.setZero();
        }
        else
        {
            pGpQv = (-dt) * m.to_mat();
        }

        IndexT max_parm_index = parm_index.maxCoeff();

        UIPC_KERNEL_ASSERT(max_parm_index >= 0,
                           "max_parm_index (%d) < 0, why can it happen?",
                           max_parm_index);

        // unpack 12x12 to 3x1
        TripletMatrixUnpacker MU{pGpP};

        // fill one col every time
        for(int i = 0; i < 12; i++)
        {
            // if parm_i < 0, then igonre this col;

            auto parm_i = parm_index(i);

            if(parm_i >= 0)
            {
                MU.template block<4, 1>(I * 48 + i * 4)
                    .write(index * 4, parm_i, pGpQv.col(i));
            }
            else  // parm to ignore
            {
                // write to a safe place (max_parm_index) with Zero Matrix
                // equivalent to no effect

                MU.template block<4, 1>(I * 48 + i * 4).write(index * 4, max_parm_index, Vector12::Zero());
            }
        }
    }


}  // namespace

namespace
{
    __global__ void affine_body_bdf1_kinetic_compute_energy_kernel(
        cuda_tool::CBufferView<IndexT>              is_fixed,
        cuda_tool::CBufferView<IndexT>              ext_kinetic,
        cuda_tool::CBufferView<Vector12>            qs,
        cuda_tool::CBufferView<Vector12>            q_tildes,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> masses,
        cuda_tool::BufferView<Float>                Ks,
        int                                         n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        auto& K = Ks(i);
        if(is_fixed(i) || ext_kinetic(i))
        {
            K = 0.0;
        }
        else
        {
            const auto& q       = qs(i);
            const auto& q_tilde = q_tildes(i);
            const auto& M       = masses(i);
            Vector12    dq      = q - q_tilde;
            K                   = 0.5 * dq.dot(M * dq);
        }
    }

    __global__ void affine_body_bdf1_kinetic_compute_gradient_hessian_kernel(
        cuda_tool::CBufferView<IndexT>              is_fixed,
        cuda_tool::CBufferView<Vector12>            qs,
        cuda_tool::CBufferView<Vector12>            q_prevs,
        cuda_tool::CBufferView<Vector12>            q_tildes,
        cuda_tool::CBufferView<ABDJacobiDyadicMass> masses,
        cuda_tool::BufferView<Matrix12x12>          hessians,
        cuda_tool::BufferView<Vector12>             gradients,
        bool                                        gradient_only,
        int                                         n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        const auto& q       = qs(i);
        const auto& q_prev  = q_prevs(i);
        const auto& q_tilde = q_tildes(i);
        auto&       G       = gradients(i);
        const auto& M       = masses(i);

        G = M * (q - q_tilde);


        if(is_fixed(i))
        {
            G = Vector12::Zero();
        }

        // cout << "KG(" << i << "): " << G.transpose().eval() << "\n";

        if(gradient_only)
            return;

        hessians(i) = M.to_mat();
    }
}  // namespace

class AffineBodyBDF1Kinetic final : public AffineBodyKinetic
{
  public:
    using AffineBodyKinetic::AffineBodyKinetic;

    virtual void do_build(BuildInfo& info) override
    {
        // need BDF1 flag for BDF1 time integration
        require<BDF1Flag>();
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        int n = (int)info.qs().size();
        if(n > 0)
        {
            auto k = affine_body_bdf1_kinetic_compute_energy_kernel;
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                info.is_fixed().cview(),
                info.external_kinetic().cview(),
                info.qs().cview(),
                info.q_tildes().cview(),
                info.masses().cview(),
                info.energies(),
                n);
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        int n = (int)info.qs().size();
        if(n > 0)
        {
            auto k = affine_body_bdf1_kinetic_compute_gradient_hessian_kernel;
            k<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                info.is_fixed().cview(),
                info.qs().cview(),
                info.q_prevs().cview(),
                info.q_tildes().cview(),
                info.masses().cview(),
                info.hessians(),
                info.gradients(),
                info.gradient_only(),
                n);
        }
    }
};

REGISTER_SIM_SYSTEM(AffineBodyBDF1Kinetic);
}  // namespace uipc::backend::cuda

// TOFIX: 10.9.2025
namespace uipc::backend::cuda
{
// AffineBodyKineticDiffDofReporter
//tex:
//deal with:
//
//$$
//\begin{bmatrix}
//\frac{\partial^2 E^{[k]}}{\partial X^{[k]} \partial X^{[k-2]}} &
//\frac{\partial^2 E^{[k]}}{\partial X^{[k]} \partial X^{[k-1]}}
//\end{bmatrix}
//$$
//
// Note: $$ \frac{\partial^2 E^{[k]}}{\partial X^{[k]} \partial X^{[k]}} $$
// is created directly by the global linear system, so we don't need to deal with it here.


//tex:
//$$
//G^{[k]} = M (q^{[k]} - 2q^{[k-1]} + q^{[k-2]} + G \cdot dt^2)
//$$
//
//$$ H^{[k][k - 1]} = -2M $$
//
//
//$$ H^{[k][k-2]} = M $$
class AffineBodyBDF1KineticDiffDofReporter : public AffineBodyDiffDofReporter
{

  public:
    using AffineBodyDiffDofReporter::AffineBodyDiffDofReporter;

    virtual void do_build(BuildInfo& info) override
    {
        // need BDF1 flag for BDF1 time integration
        require<BDF1Flag>();
    }

    virtual void do_report_extent(DiffDofExtentInfo& info) override
    {
        SizeT triplet_count = 0;
        auto  F             = info.frame();
        auto  body_count    = abd().body_count();

        SizeT M = (12 * 12) / (3 * 3);
        if(F == 2)
        {
            triplet_count = body_count * M;
        }
        else if(F >= 3)
        {
            triplet_count = body_count * M * 2;
        }

        info.triplet_count(triplet_count);
    }

    virtual void do_assemble(DiffDofInfo& info) override
    {
        using namespace cuda_tool;
        auto F          = info.frame();
        auto row_offset = info.dof_offset(F) / 3;
        auto row_count  = info.dof_count(F) / 3;

        auto triplet_offset = 0;

        if(F == 2)
        {
            // H^{[k][k-1]} = -2M

            auto Fm1 = F - 1;

            auto col_count  = info.dof_count(Fm1) / 3;
            auto col_offset = info.dof_offset(Fm1) / 3;

            auto N = abd().body_count();

            UIPC_ASSERT(row_count == col_count, "Now we don't support variant dof across frames");

            auto H = info.H();
            auto H_k_k_1 =
                H.subview(triplet_offset, N * 16).submatrix({row_offset, col_offset}, {row_count, col_count});

            {
                const int task_count = static_cast<int>(N);
                if(task_count > 0)
                {
                    auto kernel = AffineBodyBdf1Kinetic_diff_k0_kernel<
                        std::decay_t<decltype(H_k_k_1.viewer())>,
                        std::decay_t<decltype(abd().body_id_to_abd_mass.cviewer())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        H_k_k_1.viewer(),
                        abd().body_id_to_abd_mass.cviewer(),
                        abd().body_id_to_is_dynamic.cview(),
                        abd().body_id_to_is_fixed.cview(),
                        abd().body_id_to_external_kinetic.cview());
                }
            }

            triplet_offset += N * 16;
        }
        else if(F >= 3)
        {
            // H^{[k][k-1]} = -2M
            {
                auto Fm1 = F - 1;

                auto col_count  = info.dof_count(Fm1) / 3;
                auto col_offset = info.dof_offset(Fm1) / 3;
                auto N          = abd().body_count();

                UIPC_ASSERT(row_count == col_count,
                            "Now we don't support variant dof across frames");

                auto H = info.H();
                auto H_k_k_1 =
                    H.subview(triplet_offset, N * 16)
                        .submatrix({row_offset, col_offset}, {row_count, col_count});

                {
                    const int task_count = static_cast<int>(N);
                    if(task_count > 0)
                    {
                        auto kernel = AffineBodyBdf1Kinetic_diff_k1_kernel<
                            std::decay_t<decltype(H_k_k_1.viewer())>,
                            std::decay_t<decltype(abd().body_id_to_abd_mass.cviewer())>>;
                        kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                            task_count,
                            H_k_k_1.viewer(),
                            abd().body_id_to_abd_mass.cviewer(),
                            abd().body_id_to_is_dynamic.cview(),
                            abd().body_id_to_is_fixed.cview(),
                            abd().body_id_to_external_kinetic.cview());
                    }
                }

                triplet_offset += N * 16;
            }


            // H^{[k][k-2]} = M
            {
                auto Fm2 = F - 2;

                auto col_count  = info.dof_count(Fm2) / 3;
                auto col_offset = info.dof_offset(Fm2) / 3;

                auto N = abd().body_count();

                UIPC_ASSERT(row_count == col_count,
                            "Now we don't support variant dof across frames");

                auto H = info.H();
                auto H_k_k_2 =
                    H.subview(triplet_offset, N * 16)
                        .submatrix({row_offset, col_offset}, {row_count, col_count});

                {
                    const int task_count = static_cast<int>(N);
                    if(task_count > 0)
                    {
                        auto kernel = AffineBodyBdf1Kinetic_diff_k2_kernel<
                            std::decay_t<decltype(H_k_k_2.viewer())>,
                            std::decay_t<decltype(abd().body_id_to_abd_mass.cviewer())>>;
                        kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                            task_count,
                            H_k_k_2.viewer(),
                            abd().body_id_to_abd_mass.cviewer(),
                            abd().body_id_to_is_dynamic.cview(),
                            abd().body_id_to_is_fixed.cview(),
                            abd().body_id_to_external_kinetic.cview());
                    }
                }

                triplet_offset += N * 16;
            }
        }

        UIPC_ASSERT(triplet_offset == info.H().triplet_count(),
                    "triplet count mismatch, triplet_offset ({}) != H.triplet_count ({})",
                    triplet_offset,
                    info.H().triplet_count());
    }
};

REGISTER_SIM_SYSTEM(AffineBodyBDF1KineticDiffDofReporter);


// AffineBodyKineticDiffParmReporter
//tex:
//$$
// \begin{align}
// G =& M (q - \tilde{q}) \\
    // \tilde{q} =& q^n + \dot{q}_0 \cdot dt + ...\\
    // \frac{\partial G}{\partial \dot{q}_0} =& -M \cdot dt
// \end{align}
//$$
class AffineBodyBDF1KineticDiffInitVelocity final : public AffineBodyKineticDiffParmReporter
{
  public:
    using AffineBodyKineticDiffParmReporter::AffineBodyKineticDiffParmReporter;

    AffineBodyDynamics* affine_body_dynamics = nullptr;

    vector<Vector12i> h_v0_parm_indices;
    vector<IndexT>    h_v0_indices;

    cuda_tool::DeviceBuffer<Vector12i> v0_parm_indices;
    cuda_tool::DeviceBuffer<IndexT>    v0_indices;

    virtual void do_build(BuildInfo& info) override
    {
        // need BDF1 flag for BDF1 time integration
        require<BDF1Flag>();
        affine_body_dynamics = &require<AffineBodyDynamics>();
    }

    virtual void do_init() override
    {
        auto geo_slots = world().scene().geometries();

        using ForEachInfo = AffineBodyDynamics::ForEachInfo;

        affine_body_dynamics->for_each(
            geo_slots,
            [&](const ForEachInfo& I, geometry::SimplicialComplex& sc)
            {
                auto diff_velocity = sc.instances().find<Matrix4x4i>("diff/velocity");

                auto body_offset = I.geo_info().body_offset;

                auto diff_velocity_view = diff_velocity ? diff_velocity->view() :
                                                          span<const Matrix4x4i>{};
                for(auto&& [i, diff_parm_index] : enumerate(diff_velocity_view))
                {
                    if(diff_parm_index.maxCoeff() >= 0)  // if any parm index is valid
                    {
                        auto diff_index_of_q_v = transform_indices_to_q(diff_parm_index);
                        h_v0_parm_indices.push_back(diff_index_of_q_v);
                        h_v0_indices.push_back(body_offset + i);
                    }
                }
            });

        v0_parm_indices.resize(h_v0_parm_indices.size());
        v0_parm_indices.view().copy_from(h_v0_parm_indices.data());

        v0_indices.resize(h_v0_indices.size());
        v0_indices.view().copy_from(h_v0_indices.data());
    }

    virtual void do_report_extent(DiffParmExtentInfo& info) override
    {
        // pGpqv0

        auto F = info.frame();

        if(F == 1)  // only at frame 1 we have v0
        {

            SizeT triplet_count = 0;
            // every q_v0 has 12 components, so we have 48 of matrix3x1
            triplet_count += h_v0_parm_indices.size() * 48;
            info.triplet_count(triplet_count);
        }
        else
        {
            info.triplet_count(0);
        }
    }

    virtual void do_update(DiffParmUpdateInfo& info) override
    {
        using namespace cuda_tool;

        {
            const int task_count = static_cast<int>(h_v0_parm_indices.size());
            if(task_count > 0)
            {
                auto kernel = AffineBodyBdf1Kinetic_diff_k3_kernel<
                    std::decay_t<decltype(info.parameters().viewer())>,
                    std::decay_t<decltype(v0_parm_indices.cviewer())>,
                    std::decay_t<decltype(v0_indices.cviewer())>,
                    std::decay_t<decltype(info.q_vs().viewer())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.parameters().viewer(),
                    v0_parm_indices.cviewer(),
                    v0_indices.cviewer(),
                    info.q_vs().viewer());
            }
        }
    }

    virtual void do_assemble(DiffParmInfo& info) override
    {
        using namespace cuda_tool;

        auto F = info.frame();

        if(F == 1)
        {
            {
                const int task_count = static_cast<int>(h_v0_parm_indices.size());
                if(task_count > 0)
                {
                    auto kernel = AffineBodyBdf1Kinetic_diff_k4_kernel<
                        std::decay_t<decltype(v0_indices.cviewer())>,
                        std::decay_t<decltype(v0_parm_indices.cviewer())>,
                        std::decay_t<
                            decltype(affine_body_dynamics->body_masses().cviewer())>,
                        std::decay_t<
                            decltype(affine_body_dynamics->body_is_fixed().cviewer())>,
                        std::decay_t<
                            decltype(affine_body_dynamics->body_is_dynamic().cviewer())>,
                        std::decay_t<decltype(info.pGpP().viewer())>,
                        std::decay_t<decltype(info.dt())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        v0_indices.cviewer(),
                        v0_parm_indices.cviewer(),
                        affine_body_dynamics->body_masses().cviewer(),
                        affine_body_dynamics->body_is_fixed().cviewer(),
                        affine_body_dynamics->body_is_dynamic().cviewer(),
                        info.pGpP().viewer(),
                        info.dt());
                }
            }
        }
        else
        {
            UIPC_ASSERT(info.pGpP().triplet_count() == 0, "frame!=1, no diff parm needed.");
        }
    }
};

REGISTER_SIM_SYSTEM(AffineBodyBDF1KineticDiffInitVelocity);


}  // namespace uipc::backend::cuda
