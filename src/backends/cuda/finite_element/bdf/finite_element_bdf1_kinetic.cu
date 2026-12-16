/*
 * NVIDIA contributions: assembly and energy launches on the provided streams.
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

#include <time_integrator/bdf1_flag.h>
#include <finite_element/finite_element_kinetic.h>
#include <finite_element/finite_element_diff_dof_reporter.h>
#include <finite_element/finite_element_diff_parm_reporter.h>
#include <utils/matrix_assembler.h>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1>
    __global__ void FiniteElementBdf1Kinetic_diff_k0_kernel(int      count,
                                                            Capture0 H_k_k_1,
                                                            Capture1 masses,
                                                            cuda_tool::CBufferView<IndexT> dynamic,
                                                            cuda_tool::CBufferView<IndexT> fixed)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        //tex:
        //$$
        //G^{[2]} = m (x^{[2]} - 2x^{[1]} + x^{[0]} + g \cdot dt^2)
        //$$
        //$$ H^{[2][1]} = -2m $$

        auto        m      = masses(I);
        const Float factor = fixed(I) ? 0 : dynamic(I) ? -2 : -1;
        H_k_k_1(I).write(I, I, factor * m * Matrix3x3::Identity());
    }

    template <typename Capture0, typename Capture1>
    __global__ void FiniteElementBdf1Kinetic_diff_k1_kernel(int      count,
                                                            Capture0 H_k_k_1,
                                                            Capture1 masses,
                                                            cuda_tool::CBufferView<IndexT> dynamic,
                                                            cuda_tool::CBufferView<IndexT> fixed)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        //tex:
        //$$
        //G^{[k]} = m (x^{[k]} - 2x^{[k-1]} + x^{[k-2]} + g \cdot dt^2)
        //$$
        //$$ H^{[k][k-1]} = -2m $$

        auto        m      = masses(I);
        const Float factor = fixed(I) ? 0 : dynamic(I) ? -2 : -1;
        H_k_k_1(I).write(I, I, factor * m * Matrix3x3::Identity());
    }

    template <typename Capture0, typename Capture1>
    __global__ void FiniteElementBdf1Kinetic_diff_k2_kernel(int      count,
                                                            Capture0 H_k_k_2,
                                                            Capture1 masses,
                                                            cuda_tool::CBufferView<IndexT> dynamic,
                                                            cuda_tool::CBufferView<IndexT> fixed)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        //tex:
        //$$
        //G^{[k]} = m (x^{[k]} - 2x^{[k-1]} + x^{[k-2]} + g \cdot dt^2)
        //$$
        //$$ H^{[k][k-2]} = m $$

        auto        m      = masses(I);
        const Float factor = !fixed(I) && dynamic(I) ? 1 : 0;
        H_k_k_2(I).write(I, I, factor * m * Matrix3x3::Identity());
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void FiniteElementBdf1Kinetic_diff_k3_kernel(int      count,
                                                            Capture0 parameters,
                                                            Capture1 v0_parm_indices,
                                                            Capture2 v0_indices,
                                                            Capture3 velocities)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto& v0_parm_index = v0_parm_indices(I);
        auto& v0_index      = v0_indices(I);
        auto& V0            = velocities(v0_index);

        for(int i = 0; i < 3; ++i)
        {
            auto parm_i = v0_parm_index(i);
            if(parm_i >= 0)
            {
                V0(i) = parameters(parm_i);
            }
        }
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6>
    __global__ void FiniteElementBdf1Kinetic_diff_k4_kernel(int      count,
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

        Float    m          = masses(v0_indices(I));
        auto     vert_index = v0_indices(I);
        Vector3i parm_index = v0_parm_indices(I);
        Float    value      = 0.0;

        if(is_fixed(vert_index) || !is_dynamic(vert_index))
        {
            value = 0.0;
        }
        else
        {
            value = -m * dt;
        }

        Matrix3x3 pGpv0 = value * Matrix3x3::Identity();

        auto max_parm_index = max_diff_parm(parm_index);

        UIPC_KERNEL_ASSERT(max_parm_index >= 0,
                           "max_parm_index (%d) < 0, why can it happen?",
                           max_parm_index);

        // fill one col of pGpv0 each time
        for(int i = 0; i < 3; ++i)
        {
            auto parm_i = parm_index(i);
            if(parm_i >= 0)
            {
                pGpP(I * 3 + i).write(vert_index, parm_i, pGpv0.col(i));
            }
            else
            {
                // write to a safe place (max_parm_index) with value 0
                pGpP(I * 3 + i).write(vert_index, max_parm_index, Vector3::Zero());
            }
        }
    }

}  // namespace

namespace
{
    __global__ void FiniteElementBDF1Kinetic_do_compute_energy_kernel(
        cuda_tool::CBufferView<IndexT>  is_fixed,
        cuda_tool::CBufferView<Vector3> xs,
        cuda_tool::CBufferView<Vector3> x_tildes,
        cuda_tool::CBufferView<Float>   masses,
        cuda_tool::BufferView<Float>    Ks,
        int                             n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        auto& K = Ks(i);
        if(is_fixed(i))
        {
            K = 0.0;
        }
        else
        {
            const Vector3& x       = xs(i);
            const Vector3& x_tilde = x_tildes(i);
            Float          M       = masses(i);
            Vector3        dx      = x - x_tilde;
            K                      = 0.5 * M * dx.dot(dx);
        }
    }

    __global__ void FiniteElementBDF1Kinetic_do_compute_gradient_hessian_kernel(
        cuda_tool::CBufferView<IndexT>            is_fixed,
        cuda_tool::CBufferView<Vector3>           xs,
        cuda_tool::CBufferView<Vector3>           x_tildes,
        cuda_tool::CBufferView<Float>             masses,
        cuda_tool::DoubletVectorView<Float, 3>    G3s,
        cuda_tool::TripletMatrixView<Float, 3, 3> H3x3s,
        bool                                      gradient_only,
        int                                       n)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= n)
            return;
        auto& m       = masses(i);
        auto& x       = xs(i);
        auto& x_tilde = x_tildes(i);

        Vector3 G;

        if(is_fixed(i))  // fixed
        {
            G = Vector3::Zero();
        }
        else
        {
            G = m * (x - x_tilde);
        }

        G3s(i).write(i, G);

        if(gradient_only)
            return;

        Matrix3x3 H = masses(i) * Matrix3x3::Identity();
        H3x3s(i).write(i, i, H);
    }
}  // namespace

class FiniteElementBDF1Kinetic final : public FiniteElementKinetic
{
  public:
    using FiniteElementKinetic::FiniteElementKinetic;

    virtual void do_build(BuildInfo& info) override
    {
        // require BDF1 integration flag
        require<BDF1Flag>();
    }

    virtual void do_compute_energy(ComputeEnergyInfo& info) override
    {
        // Compute kinetic energy
        auto k = FiniteElementBDF1Kinetic_do_compute_energy_kernel;
        int  n = (int)info.xs().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.is_fixed().cview(),
                info.xs().cview(),
                info.x_tildes(),
                info.masses().cview(),
                info.energies(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }

    virtual void do_compute_gradient_hessian(ComputeGradientHessianInfo& info) override
    {
        auto k = FiniteElementBDF1Kinetic_do_compute_gradient_hessian_kernel;
        int  n = (int)info.xs().size();
        if(n > 0)
        {
            k<<<cuda_tool::best_grid_dim(n, k), cuda_tool::best_block_dim(k), 0, info.stream()>>>(
                info.is_fixed().cview(),
                info.xs().cview(),
                info.x_tildes(),
                info.masses().cview(),
                info.gradients(),
                info.hessians(),
                info.gradient_only(),
                n);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
};

REGISTER_SIM_SYSTEM(FiniteElementBDF1Kinetic);
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
class FiniteElementBDF1KineticDiffDofReporter final : public FiniteElementDiffDofReporter
{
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


  public:
    using FiniteElementDiffDofReporter::FiniteElementDiffDofReporter;

    virtual void do_build(BuildInfo& info) override {}

    virtual void do_report_extent(DiffDofExtentInfo& info) override
    {
        SizeT triplet_count = 0;
        auto  F             = info.frame();

        if(F == 2)
        {
            auto Fm1      = F - 1;
            triplet_count = info.dof_count(Fm1) / 3;
        }
        else if(F >= 3)
        {
            auto Fm1      = F - 1;
            auto Fm2      = F - 2;
            triplet_count = info.dof_count(Fm1) / 3 + info.dof_count(Fm2) / 3;
        }

        info.triplet_count(triplet_count);
    }

    virtual void do_assemble(DiffDofInfo& info) override
    {
        using namespace cuda_tool;
        auto F          = info.frame();
        auto row_offset = info.dof_offset(F) / 3;
        auto row_count  = info.dof_count(F) / 3;
        auto N          = row_count;

        auto triplet_offset = 0;

        if(F == 2)
        {
            // H^{[k][k-1]} = -2M

            auto Fm1 = F - 1;

            auto col_count  = info.dof_count(Fm1) / 3;
            auto col_offset = info.dof_offset(Fm1) / 3;

            UIPC_ASSERT(row_count == col_count, "Now we don't support variant dof across frames");

            auto H = info.H();
            auto H_k_k_1 =
                H.subview(triplet_offset, col_count)
                    .submatrix({row_offset, col_offset}, {row_count, col_count});

            {
                const int task_count = static_cast<int>(N);
                if(task_count > 0)
                {
                    auto kernel = FiniteElementBdf1Kinetic_diff_k0_kernel<
                        std::decay_t<decltype(H_k_k_1.viewer())>,
                        std::decay_t<decltype(fem().masses.cviewer())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        H_k_k_1.viewer(),
                        fem().masses.cviewer(),
                        fem().is_dynamic.cview(),
                        fem().is_fixed.cview());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }

            triplet_offset = col_count;
        }
        else if(F >= 3)
        {
            // H^{[k][k-1]} = -2M
            {
                auto Fm1 = F - 1;

                auto col_count  = info.dof_count(Fm1) / 3;
                auto col_offset = info.dof_offset(Fm1) / 3;

                UIPC_ASSERT(row_count == col_count,
                            "Now we don't support variant dof across frames");

                auto H = info.H();
                auto H_k_k_1 =
                    H.subview(triplet_offset, col_count)
                        .submatrix({row_offset, col_offset}, {row_count, col_count});

                {
                    const int task_count = static_cast<int>(N);
                    if(task_count > 0)
                    {
                        auto kernel = FiniteElementBdf1Kinetic_diff_k1_kernel<
                            std::decay_t<decltype(H_k_k_1.viewer())>,
                            std::decay_t<decltype(fem().masses.cviewer())>>;
                        kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                            task_count,
                            H_k_k_1.viewer(),
                            fem().masses.cviewer(),
                            fem().is_dynamic.cview(),
                            fem().is_fixed.cview());
                        CUDA_TOOL_CHECK(cudaGetLastError());
                    }
                }

                triplet_offset += col_count;
            }


            // H^{[k][k-2]} = M
            {
                auto Fm2 = F - 2;

                auto col_count  = info.dof_count(Fm2) / 3;
                auto col_offset = info.dof_offset(Fm2) / 3;

                // spdlog::info("F: {}, col_count: {}, col_offset: {}", F, col_count, col_offset);

                UIPC_ASSERT(row_count == col_count,
                            "Now we don't support variant dof across frames");

                auto H = info.H();
                auto H_k_k_2 =
                    H.subview(triplet_offset, col_count)
                        .submatrix({row_offset, col_offset}, {row_count, col_count});

                {
                    const int task_count = static_cast<int>(N);
                    if(task_count > 0)
                    {
                        auto kernel = FiniteElementBdf1Kinetic_diff_k2_kernel<
                            std::decay_t<decltype(H_k_k_2.viewer())>,
                            std::decay_t<decltype(fem().masses.cviewer())>>;
                        kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                            task_count,
                            H_k_k_2.viewer(),
                            fem().masses.cviewer(),
                            fem().is_dynamic.cview(),
                            fem().is_fixed.cview());
                        CUDA_TOOL_CHECK(cudaGetLastError());
                    }
                }

                triplet_offset += col_count;
            }
        }

        UIPC_ASSERT(triplet_offset == info.H().triplet_count(), "triplet count mismatch");
    }
};

REGISTER_SIM_SYSTEM(FiniteElementBDF1KineticDiffDofReporter);

class FiniteElementBDF1KineticDiffParmReporter final : public FiniteElementDiffParmReporter
{
    //tex:
    //$$
    // \begin{align}
    // G =& m (x - \tilde{x}) \\
    // \tilde{x} =& x^n + v_0 \cdot dt + ...\\
    // \frac{\partial G}{\partial v_0} =& -m \cdot dt
    //\end{align}
    //$$
  public:
    using FiniteElementDiffParmReporter::FiniteElementDiffParmReporter;

    FiniteElementMethod* fem = nullptr;

    vector<Vector3i> h_v0_parm_indices;
    vector<IndexT>   h_v0_indices;

    cuda_tool::DeviceBuffer<Vector3i> v0_parm_indices;
    cuda_tool::DeviceBuffer<IndexT>   v0_indices;

    virtual void do_build(BuildInfo& info) override
    {
        fem = &require<FiniteElementMethod>();
        fem->add_kinetic_reporter(this);
    }

    virtual void do_init() override
    {
        auto geo_slots = world().scene().geometries();

        using ForEachInfo = FiniteElementMethod::ForEachInfo;

        fem->for_each(geo_slots,
                      [&](const ForEachInfo& I, geometry::SimplicialComplex& sc)
                      {
                          auto diff_velocity = sc.vertices().find<Vector3i>("diff/velocity");

                          auto diff_velocity_view = diff_velocity ?
                                                        diff_velocity->view() :
                                                        span<const Vector3i>{};
                          for(auto&& [i, diff_parm_index] : enumerate(diff_velocity_view))
                          {
                              if(diff_parm_index.maxCoeff() >= 0)
                              {
                                  auto vert_offset = I.geo_info().vertex_offset;
                                  h_v0_parm_indices.push_back(diff_parm_index);
                                  h_v0_indices.push_back(vert_offset + i);
                              }
                          }
                      });

        v0_parm_indices.resize(h_v0_parm_indices.size());
        v0_parm_indices.view().copy_from(h_v0_parm_indices.data());

        v0_indices.resize(h_v0_indices.size());
        v0_indices.view().copy_from(h_v0_indices.data());
    }

    virtual void do_report_extent(GlobalDiffSimManager::DiffParmExtentInfo& info) override
    {
        // pGpv0

        auto F = info.frame();

        if(F == 1)  // only at frame 1 we have v0
        {
            // every v0 has 3 dof, so we have 3 matrix3x1 for each v0
            info.triplet_count(h_v0_parm_indices.size() * 3);
        }
        else
        {
            info.triplet_count(0);
        }
    }

    virtual void do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info) override
    {
        using namespace cuda_tool;

        {
            const int task_count = static_cast<int>(h_v0_parm_indices.size());
            if(task_count > 0)
            {
                auto kernel = FiniteElementBdf1Kinetic_diff_k3_kernel<
                    std::decay_t<decltype(info.parameters().viewer())>,
                    std::decay_t<decltype(v0_parm_indices.cviewer())>,
                    std::decay_t<decltype(v0_indices.cviewer())>,
                    std::decay_t<decltype(fem->m_impl.vs.viewer())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.parameters().viewer(),
                    v0_parm_indices.cviewer(),
                    v0_indices.cviewer(),
                    fem->m_impl.vs.viewer());
                CUDA_TOOL_CHECK(cudaGetLastError());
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
                    auto kernel = FiniteElementBdf1Kinetic_diff_k4_kernel<
                        std::decay_t<decltype(v0_indices.cviewer())>,
                        std::decay_t<decltype(v0_parm_indices.cviewer())>,
                        std::decay_t<decltype(fem->masses().cviewer())>,
                        std::decay_t<decltype(fem->is_fixed().cviewer())>,
                        std::decay_t<decltype(fem->is_dynamic().cviewer())>,
                        std::decay_t<decltype(info.pGpP().viewer())>,
                        std::decay_t<decltype(info.dt())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        v0_indices.cviewer(),
                        v0_parm_indices.cviewer(),
                        fem->masses().cviewer(),
                        fem->is_fixed().cviewer(),
                        fem->is_dynamic().cviewer(),
                        info.pGpP().viewer(),
                        info.dt());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }
        else
        {
            UIPC_ASSERT(info.pGpP().triplet_count() == 0, "pGpP size mismatch");
        }
    }
};

REGISTER_SIM_SYSTEM(FiniteElementBDF1KineticDiffParmReporter);
}  // namespace uipc::backend::cuda
