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

#include <implicit_geometry/half_plane_vertex_reporter.h>
#include <contact_system/contact_diff_dof_reporter.h>
#include <contact_system/vertex_half_plane_frictional_contact_diff_dof.h>
#include <contact_system/vertex_half_plane_frictional_contact_diff_parm.h>
#include <contact_system/vertex_half_plane_frictional_contact.h>
#include <implicit_geometry/half_plane.h>
#include <contact_system/contact_models/ipc_vertex_half_plane_contact_function.h>
#include <kernel_cout.h>
#include <collision_detection/global_trajectory_filter.h>
#include <contact_system/global_contact_manager.h>
#include <collision_detection/vertex_half_plane_trajectory_filter.h>
#include <utils/make_spd.h>
#include <pipeline/ipc_pipeline_flag.h>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;
    namespace CIC = sym::codim_ipc_contact;
    namespace VHC = sym::ipc_vertex_half_contact;
    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10, typename Capture11, typename Capture12>
    __global__ void IpcVertexHalfPlaneFrictionalContact_diff_k0_kernel(
        int       count,
        Capture0  PHs,
        Capture1  contact_tabular,
        Capture2  contact_ids,
        Capture3  half_plane_contact_ids,
        Capture4  thicknesses,
        Capture5  prev_Ps,
        Capture6  Ps,
        Capture7  half_plane_Ps,
        Capture8  half_plane_Ns,
        Capture9  DiffDof,
        Capture10 d_hats,
        Capture11 dt,
        Capture12 eps_vh)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        Vector2i PH = PHs(I);

        IndexT      vI    = PH(0);
        const Float d_hat = d_hats(vI);
        IndexT      HI    = PH(1);

        Vector3 plane_pos    = half_plane_Ps(HI);
        Vector3 plane_normal = half_plane_Ns(HI);

        Float thickness = thicknesses(vI);

        ContactCoeff coeff =
            contact_tabular(contact_ids(vI), half_plane_contact_ids(HI));
        Float mu    = coeff.mu;
        Float kappa = coeff.kappa;

        Matrix<Float, 2, 3> T;
        Vector3             e1, e2;
        VHC::compute_tan_basis(e1, e2, plane_normal);

        T.row(0) = e1.transpose();
        T.row(1) = e2.transpose();

        Vector3 xn = prev_Ps(vI);
        Vector3 x  = Ps(vI);

        Vector2 tau = T * (x - xn);

        Vector2 dfdtau;
        CIC::dfdtau(dfdtau, eps_vh, tau);


        Matrix2x2 ddfddtau;
        CIC::ddfddtau(ddfddtau, eps_vh, tau);

        Float D;
        VHC::HalfPlaneD(D, xn, plane_pos, plane_normal);
        Vector3 dDdx;
        VHC::dHalfPlaneDdx(dDdx, xn, plane_pos, plane_normal);

        Float N    = CIC::normal_force(kappa, d_hat, thickness, D);
        Float dNdD = CIC::d_normal_force_dD(kappa, d_hat, thickness, D);

        Float dt2 = dt * dt;

        //tex:
        //$$
        //\frac{\partial^2 E}{\partial x_j \partial x^n_k} =
        //
        //\mu \Delta t^2 \left(T^T \frac{\partial f}{\partial \tau} \right) \left(\frac{\partial N^n}{\partial D}\frac{\partial D}{\partial x^n} \right)^T
        //
        //+ \mu \Delta t^2 N^n\left(-T^T\frac{\partial^2 f}{\partial \tau^2} T\right)
        //$$
        Matrix3x3 H = dt2 * mu
                      * ((T.transpose() * dfdtau) * dNdD * dDdx.transpose()
                         + N * (-T.transpose() * ddfddtau * T));

        DiffDof(I).write(vI, vI, H);
    }

    template <typename Capture0,
              typename Capture1,
              typename Capture2,
              typename Capture3,
              typename Capture4,
              typename Capture5,
              typename Capture6,
              typename Capture7,
              typename Capture8,
              typename Capture9,
              typename Capture10,
              typename Capture11,
              typename Capture12,
              typename Capture13,
              typename Capture14>
    __global__ void IpcVertexHalfPlaneFrictionalContact_diff_k1_kernel(
        int       count,
        Capture0  pGpPs,
        Capture1  PHs,
        Capture2  half_plane_Ps,
        Capture3  half_plane_Ns,
        Capture4  contact_tabular,
        Capture5  diff_contact_tabular,
        Capture6  contact_ids,
        Capture7  half_plane_contact_ids,
        Capture8  Ps,
        Capture9  prev_Ps,
        Capture10 thicknesses,
        Capture11 eps_v,
        Capture12 d_hats,
        Capture13 dt,
        Capture14 eps_vh)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        Vector2i PH = PHs(I);

        IndexT      vI    = PH(0);
        const Float d_hat = d_hats(vI);
        IndexT      HI    = PH(1);

        Vector3 plane_pos    = half_plane_Ps(HI);
        Vector3 plane_normal = half_plane_Ns(HI);

        Float thickness = thicknesses(vI);

        ContactCoeff coeff =
            contact_tabular(contact_ids(vI), half_plane_contact_ids(HI));
        Float mu    = coeff.mu;
        Float kappa = coeff.kappa;

        DiffContactCoeff diff_coeff =
            diff_contact_tabular(contact_ids(vI), half_plane_contact_ids(HI));
        Float diff_mu    = diff_coeff.diff_mu;
        Float diff_kappa = diff_coeff.diff_kappa;

        Vector3 pGpkappa = Vector3::Zero();
        Vector3 pGpmu    = Vector3::Zero();


        VHC::PH_friction_pGpkappa_pGpmu(
            pGpkappa, pGpmu, kappa, mu, prev_Ps(vI), Ps(vI), plane_pos, plane_normal, d_hat, thickness, eps_vh);

        pGpmu *= dt * dt;
        pGpkappa *= dt * dt;


        // write `0s` to safe place if diff_mu or diff_kappa is negative
        if(diff_kappa < 0)
        {
            pGpkappa.setZero();
            diff_kappa = 0;
        }

        if(diff_mu < 0)
        {
            pGpmu.setZero();
            diff_mu = 0;
        }

        pGpPs(2 * I + 0).write(vI, diff_kappa, pGpkappa);
        pGpPs(2 * I + 1).write(vI, diff_mu, pGpmu);

        // cout << "pGpmu: " << pGpmu.transpose().eval() << "\n";
    }

}  // namespace

namespace
{
    __global__ void do_compute_energy_kernel(cuda_tool::BufferView<Float> Es,
                                             cuda_tool::CBufferView<Vector2i> PHs,
                                             cuda_tool::CBufferView<Vector3> plane_positions,
                                             cuda_tool::CBufferView<Vector3> plane_normals,
                                             cuda_tool::CDense2D<ContactCoeff> table,
                                             cuda_tool::CBufferView<IndexT> contact_ids,
                                             cuda_tool::CBufferView<Vector3> Ps,
                                             cuda_tool::CBufferView<Vector3> prev_Ps,
                                             cuda_tool::CBufferView<Float> thicknesses,
                                             Float eps_v,
                                             cuda_tool::CBufferView<Float> d_hats,
                                             IndexT half_plane_vertex_offset,
                                             Float  dt,
                                             int    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        using namespace sym::ipc_vertex_half_contact;

        Vector2i PH = PHs(I);

        IndexT vI = PH(0);
        IndexT HI = PH(1);

        Vector3 v      = Ps(vI);
        Vector3 prev_v = prev_Ps(vI);
        Vector3 P      = plane_positions(HI);
        Vector3 N      = plane_normals(HI);

        Float d_hat = d_hats(vI);

        ContactCoeff coeff =
            table(contact_ids(vI), contact_ids(HI + half_plane_vertex_offset));
        Float kt2 = coeff.kappa * dt * dt;
        Float mu  = coeff.mu;

        Float thickness = thicknesses(vI);

        Es(I) = PH_friction_energy(kt2, d_hat, thickness, mu, eps_v * dt, prev_v, v, P, N);
    }

    __global__ void do_assemble_kernel(bool gradient_only,
                                       cuda_tool::DoubletVectorView<Float, 3> Grad,
                                       cuda_tool::TripletMatrixView<Float, 3> Hess,
                                       cuda_tool::CBufferView<Vector2i> PHs,
                                       cuda_tool::CBufferView<Vector3> plane_positions,
                                       cuda_tool::CBufferView<Vector3> plane_normals,
                                       cuda_tool::CDense2D<ContactCoeff> table,
                                       cuda_tool::CBufferView<IndexT> contact_ids,
                                       cuda_tool::CBufferView<Vector3> Ps,
                                       cuda_tool::CBufferView<Vector3> prev_Ps,
                                       cuda_tool::CBufferView<Float> thicknesses,
                                       Float                         eps_v,
                                       cuda_tool::CBufferView<Float> d_hats,
                                       IndexT half_plane_vertex_offset,
                                       Float  dt,
                                       int    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        using namespace sym::ipc_vertex_half_contact;

        Vector2i PH = PHs(I);

        IndexT vI = PH(0);
        IndexT HI = PH(1);

        Vector3 v      = Ps(vI);
        Vector3 prev_v = prev_Ps(vI);
        Vector3 P      = plane_positions(HI);
        Vector3 N      = plane_normals(HI);

        Float d_hat = d_hats(vI);

        ContactCoeff coeff =
            table(contact_ids(vI), contact_ids(HI + half_plane_vertex_offset));
        Float kt2 = coeff.kappa * dt * dt;
        Float mu  = coeff.mu;

        Float thickness = thicknesses(vI);

        Vector3 G;
        if(gradient_only)
        {
            PH_friction_gradient(G, kt2, d_hat, thickness, mu, eps_v * dt, prev_v, v, P, N);
            Grad(I).write(vI, G);
        }
        else
        {
            Matrix3x3 H;
            PH_friction_gradient_hessian(
                G, H, kt2, d_hat, thickness, mu, eps_v * dt, prev_v, v, P, N);
            cuda::make_spd(H);
            Grad(I).write(vI, G);
            Hess(I).write(vI, vI, H);
        }
    }
}  // namespace

class IPCVertexHalfPlaneFrictionalContact final : public VertexHalfPlaneFrictionalContact
{
  public:
    using VertexHalfPlaneFrictionalContact::VertexHalfPlaneFrictionalContact;

    virtual void do_build(BuildInfo& info) override
    {
        require<IPCPipelineFlag>();
        half_plane = &require<HalfPlane>();
    }

    virtual void do_compute_energy(EnergyInfo& info)
    {
        using namespace cuda_tool;
        using namespace sym::ipc_vertex_half_contact;

        if(info.friction_PHs().size() > 0)
            do_compute_energy_kernel<<<
                cuda_tool::best_grid_dim((int)info.friction_PHs().size(), do_compute_energy_kernel),
                cuda_tool::best_block_dim(do_compute_energy_kernel),
                0,
                info.stream()>>>(info.energies().viewer(),
                                 info.friction_PHs().viewer(),
                                 half_plane->positions().viewer(),
                                 half_plane->normals().viewer(),
                                 info.contact_tabular().viewer(),
                                 info.contact_element_ids().viewer(),
                                 info.positions().viewer(),
                                 info.prev_positions().viewer(),
                                 info.thicknesses().viewer(),
                                 info.eps_velocity(),
                                 info.d_hats().viewer(),
                                 info.half_plane_vertex_offset(),
                                 info.dt(),
                                 (int)info.friction_PHs().size());
    }

    virtual void do_assemble(ContactInfo& info) override
    {
        using namespace cuda_tool;
        using namespace sym::ipc_vertex_half_contact;

        if(info.friction_PHs().size())
        {
            do_assemble_kernel<<<cuda_tool::best_grid_dim(
                                     (int)info.friction_PHs().size(), do_assemble_kernel),
                                 cuda_tool::best_block_dim(do_assemble_kernel),
                                 0,
                                 info.stream()>>>(info.gradient_only(),
                                                  info.gradients().viewer(),
                                                  info.hessians().viewer(),
                                                  info.friction_PHs().viewer(),
                                                  half_plane->positions().viewer(),
                                                  half_plane->normals().viewer(),
                                                  info.contact_tabular().viewer(),
                                                  info.contact_element_ids().viewer(),
                                                  info.positions().viewer(),
                                                  info.prev_positions().viewer(),
                                                  info.thicknesses().viewer(),
                                                  info.eps_velocity(),
                                                  info.d_hats().viewer(),
                                                  info.half_plane_vertex_offset(),
                                                  info.dt(),
                                                  (int)info.friction_PHs().size());
        }
    }

    HalfPlane* half_plane = nullptr;
};

REGISTER_SIM_SYSTEM(IPCVertexHalfPlaneFrictionalContact);
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
class IPCVertexHalfPlaneFrictionalContactDiffDof final : public VertexHalfPlaneFrictionalContactDiffDof
{
  public:
    using VertexHalfPlaneFrictionalContactDiffDof::VertexHalfPlaneFrictionalContactDiffDof;

    using Matrix2x3 = Eigen::Matrix<Float, 2, 3>;

    virtual void do_build(BuildInfo&) override
    {
        half_plane          = &require<HalfPlane>();
        half_plane_vertices = &require<HalfPlaneVertexReporter>();
    }

    virtual void do_init(InitInfo&) override {}


    virtual void do_assemble(DiffDofInfo& info) override
    {
        using namespace cuda_tool;
        namespace CIC = sym::codim_ipc_contact;
        namespace VHC = sym::ipc_vertex_half_contact;

        auto half_plane_positions   = half_plane->positions();
        auto half_plane_normals     = half_plane->normals();
        auto half_plane_contact_ids = info.contact_element_ids().subview(
            half_plane_vertices->vertex_offset(), half_plane->positions().size());
        auto eps_vh = info.eps_velocity() * info.dt();

        {
            const int task_count = static_cast<int>(info.friction_PHs().size());
            if(task_count > 0)
            {
                auto kernel = IpcVertexHalfPlaneFrictionalContact_diff_k0_kernel<
                    std::decay_t<decltype(info.friction_PHs().viewer())>,
                    std::decay_t<decltype(info.contact_tabular().viewer())>,
                    std::decay_t<decltype(info.contact_element_ids().viewer())>,
                    std::decay_t<decltype(half_plane_contact_ids.viewer())>,
                    std::decay_t<decltype(info.thicknesses().viewer())>,
                    std::decay_t<decltype(info.prev_positions().viewer())>,
                    std::decay_t<decltype(info.positions().viewer())>,
                    std::decay_t<decltype(half_plane_positions.viewer())>,
                    std::decay_t<decltype(half_plane_normals.viewer())>,
                    std::decay_t<decltype(info.H().viewer())>,
                    std::decay_t<decltype(info.d_hats())>,
                    std::decay_t<decltype(info.dt())>,
                    std::decay_t<decltype(eps_vh)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.friction_PHs().viewer(),
                    info.contact_tabular().viewer(),
                    info.contact_element_ids().viewer(),
                    half_plane_contact_ids.viewer(),
                    info.thicknesses().viewer(),
                    info.prev_positions().viewer(),
                    info.positions().viewer(),
                    half_plane_positions.viewer(),
                    half_plane_normals.viewer(),
                    info.H().viewer(),
                    info.d_hats(),
                    info.dt(),
                    eps_vh);
            }
        }
    }

    HalfPlane*               half_plane          = nullptr;
    HalfPlaneVertexReporter* half_plane_vertices = nullptr;
};

REGISTER_SIM_SYSTEM(IPCVertexHalfPlaneFrictionalContactDiffDof);

class IPCVertexHalfPlaneFrictionalContactDiffParm final : public VertexHalfPlaneFrictionalContactDiffParm
{
  public:
    using VertexHalfPlaneFrictionalContactDiffParm::VertexHalfPlaneFrictionalContactDiffParm;

    using Matrix2x3 = Eigen::Matrix<Float, 2, 3>;

    HalfPlane*               half_plane          = nullptr;
    HalfPlaneVertexReporter* half_plane_vertices = nullptr;

    virtual void do_build(BuildInfo& info) override
    {
        half_plane          = &require<HalfPlane>();
        half_plane_vertices = &require<HalfPlaneVertexReporter>();
    }

    virtual void do_init(InitInfo& info) override {}

    virtual void do_assemble(DiffParmInfo& info) override
    {
        using namespace cuda_tool;
        namespace CIC = sym::codim_ipc_contact;
        namespace VHC = sym::ipc_vertex_half_contact;

        if(info.friction_PHs().size())
        {
            auto eps_vh = info.eps_velocity() * info.dt();

            {
                const int task_count = static_cast<int>(info.friction_PHs().size());
                if(task_count > 0)
                {
                    auto kernel = IpcVertexHalfPlaneFrictionalContact_diff_k1_kernel<
                        std::decay_t<decltype(info.pGpP().viewer())>,
                        std::decay_t<decltype(info.friction_PHs().viewer())>,
                        std::decay_t<decltype(half_plane->positions().viewer())>,
                        std::decay_t<decltype(half_plane->normals().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
                        std::decay_t<decltype(info.diff_contact_tabular().viewer())>,
                        std::decay_t<decltype(info.contact_element_ids().viewer())>,
                        std::decay_t<
                            decltype(info.contact_element_ids()
                                         .subview(half_plane_vertices->vertex_offset(),
                                                  half_plane->positions().size())
                                         .viewer())>,
                        std::decay_t<decltype(info.positions().viewer())>,
                        std::decay_t<decltype(info.prev_positions().viewer())>,
                        std::decay_t<decltype(info.thicknesses().viewer())>,
                        std::decay_t<decltype(info.eps_velocity())>,
                        std::decay_t<decltype(info.d_hats())>,
                        std::decay_t<decltype(info.dt())>,
                        std::decay_t<decltype(eps_vh)>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        info.pGpP().viewer(),
                        info.friction_PHs().viewer(),
                        half_plane->positions().viewer(),
                        half_plane->normals().viewer(),
                        info.contact_tabular().viewer(),
                        info.diff_contact_tabular().viewer(),
                        info.contact_element_ids().viewer(),
                        info.contact_element_ids()
                            .subview(half_plane_vertices->vertex_offset(),
                                     half_plane->positions().size())
                            .viewer(),
                        info.positions().viewer(),
                        info.prev_positions().viewer(),
                        info.thicknesses().viewer(),
                        info.eps_velocity(),
                        info.d_hats(),
                        info.dt(),
                        eps_vh);
                }
            }
        }
    }
};

REGISTER_SIM_SYSTEM(IPCVertexHalfPlaneFrictionalContactDiffParm);
}  // namespace uipc::backend::cuda
