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
#include <cuda_tool/cub.h>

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
            // H = J^T * H2x2 * J is already PSD whenever mu * normal_force >= 0.
            // Keep full 3x3 EVD only as a defensive fallback for non-physical mu < 0.
            if(!(isfinite(mu) && mu >= 0.0 && isfinite(kt2) && kt2 >= 0.0))
                cuda::make_spd(H);
            Grad(I).write(vI, G);
            Hess(I).write(vI, vI, H);
        }
    }

    __global__ void init_al_ph_friction_state_kernel(
        cuda_tool::CBufferView<Vector2i>  PHs,
        cuda_tool::CBufferView<Vector3>   plane_positions,
        cuda_tool::CBufferView<Vector3>   plane_normals,
        cuda_tool::CDense2D<ContactCoeff> table,
        cuda_tool::CBufferView<IndexT>    contact_ids,
        cuda_tool::CBufferView<Vector3>   prev_Ps,
        cuda_tool::CBufferView<Float>     thicknesses,
        cuda_tool::CBufferView<Float>     d_hats,
        cuda_tool::CBufferView<Float>     vert_inv_masses,
        cuda_tool::BufferView<Float>      al_ph_f,
        cuda_tool::BufferView<Vector4>    al_states,
        int*                              al_any_need_check,
        const unsigned long long*         warm_keys,
        const Vector4*                    warm_forces,
        SizeT                             warm_mask,
        Float                             warm_scale,
        IndexT                            half_plane_vertex_offset,
        Float                             eps_vh,
        Float                             dt,
        int                               n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        using namespace sym::codim_ipc_contact;
        using namespace sym::ipc_vertex_half_contact;

        const Vector2i PH = PHs(I);
        const IndexT   vI = PH(0);
        const IndexT   HI = PH(1);

        const Vector3 prev_v    = prev_Ps(vI);
        const Vector3 P         = plane_positions(HI);
        const Vector3 N         = plane_normals(HI);
        const Float   d_hat     = d_hats(vI);
        const Float   thickness = thicknesses(vI);

        const ContactCoeff coeff =
            table(contact_ids(vI), contact_ids(HI + half_plane_vertex_offset));
        const Float kt2 = coeff.kappa * dt * dt;
        const Float mu  = coeff.mu;

        Float prev_D;
        HalfPlaneD(prev_D, prev_v, P, N);
        const Float f = (prev_v - P).dot(N) > thickness ?
                            normal_force(kt2, d_hat, thickness, prev_D) :
                            Float(0);

        al_ph_f(I)    = f;
        const Float r = mu * f;
        const Float inv_m =
            (vI >= 0 && vI < static_cast<IndexT>(vert_inv_masses.size())) ?
                vert_inv_masses(vI) :
                Float(0);
        bool was_capped = false;
        const Float rho = al_friction_init_rho(r, f, d_hat, eps_vh, inv_m, was_capped);

        Vector2 lam = Vector2::Zero();
        if(warm_mask != 0 && rho > Float(0) && r > Float(0))
        {
            const ALWarmKey key = al_ph_pair_key(vI, HI);
            Vector4         force_and_r;
            if(al_ph_warm_lookup(warm_keys, warm_forces, warm_mask, key, force_and_r))
            {
                force_and_r *= warm_scale;
                Vector3 e1, e2;
                compute_tan_basis(e1, e2, N);
                const Vector3 force_w = force_and_r.template head<3>();
                const Vector2 raw_lam(e1.dot(force_w), e2.dot(force_w));
                lam = al_warm_project_lambda(raw_lam, force_w, force_and_r[3], r);
            }
        }

        al_states(I)          = Vector4(lam[0], lam[1], rho, Float(-1.0));
        const bool need_check = was_capped || (lam.squaredNorm() > Float(0));
        if(need_check && al_any_need_check && *al_any_need_check == 0)
            cuda_tool::atomic_exch(al_any_need_check, 1);
    }

    __global__ void do_compute_al_energy_kernel(cuda_tool::BufferView<Float> Es,
                                                cuda_tool::CBufferView<Vector2i> PHs,
                                                cuda_tool::CBufferView<Vector3> plane_normals,
                                                cuda_tool::CDense2D<ContactCoeff> table,
                                                cuda_tool::CBufferView<IndexT> contact_ids,
                                                cuda_tool::CBufferView<Vector3> Ps,
                                                cuda_tool::CBufferView<Vector3> prev_Ps,
                                                cuda_tool::CBufferView<Float> al_ph_f,
                                                cuda_tool::CBufferView<Vector4> al_states,
                                                IndexT half_plane_vertex_offset,
                                                int    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        using namespace sym::codim_ipc_contact;
        using namespace sym::ipc_vertex_half_contact;

        const Vector2i PH = PHs(I);
        const IndexT   vI = PH(0);
        const IndexT   HI = PH(1);

        const Vector3 v      = Ps(vI);
        const Vector3 prev_v = prev_Ps(vI);
        const Vector3 N      = plane_normals(HI);

        const ContactCoeff coeff =
            table(contact_ids(vI), contact_ids(HI + half_plane_vertex_offset));
        const Float   r   = coeff.mu * al_ph_f(I);
        const Vector4 st  = al_states(I);
        const Vector2 lam = st.template head<2>();
        const Float   rho = st[2];

        Vector3 e1, e2;
        compute_tan_basis(e1, e2, N);
        Vector2 tan_dV;
        TR(tan_dV, v, prev_v, e1, e2);

        Es(I) = al_friction_energy(r, rho, lam, tan_dV);
    }

    __global__ void do_assemble_al_kernel(bool gradient_only,
                                          cuda_tool::DoubletVectorView<Float, 3> Grad,
                                          cuda_tool::TripletMatrixView<Float, 3> Hess,
                                          cuda_tool::CBufferView<Vector2i> PHs,
                                          cuda_tool::CBufferView<Vector3> plane_normals,
                                          cuda_tool::CDense2D<ContactCoeff> table,
                                          cuda_tool::CBufferView<IndexT> contact_ids,
                                          cuda_tool::CBufferView<Vector3> Ps,
                                          cuda_tool::CBufferView<Vector3> prev_Ps,
                                          cuda_tool::CBufferView<Float> al_ph_f,
                                          cuda_tool::CBufferView<Vector4> al_states,
                                          IndexT half_plane_vertex_offset,
                                          int    n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        using namespace sym::codim_ipc_contact;
        using namespace sym::ipc_vertex_half_contact;

        const Vector2i PH = PHs(I);
        const IndexT   vI = PH(0);
        const IndexT   HI = PH(1);

        const Vector3 v      = Ps(vI);
        const Vector3 prev_v = prev_Ps(vI);
        const Vector3 N      = plane_normals(HI);

        const ContactCoeff coeff =
            table(contact_ids(vI), contact_ids(HI + half_plane_vertex_offset));
        const Float   r   = coeff.mu * al_ph_f(I);
        const Vector4 st  = al_states(I);
        const Vector2 lam = st.template head<2>();
        const Float   rho = st[2];

        Vector3 e1, e2;
        compute_tan_basis(e1, e2, N);
        Vector2 tan_dV;
        TR(tan_dV, v, prev_v, e1, e2);

        Matrix<Float, 2, 3> J;
        dTRdx(J, v, prev_v, e1, e2);

        Vector2 G2;
        al_friction_gradient(G2, r, rho, lam, tan_dV);
        const Vector3 G = J.transpose() * G2;
        Grad(I).write(vI, G);

        if(!gradient_only)
        {
            Matrix2x2 H2x2;
            al_friction_hessian(H2x2, r, rho, lam, tan_dV);
            const Matrix3x3 H = J.transpose() * H2x2 * J;
            Hess(I).write(vI, vI, H);
        }
    }

    __global__ void update_al_ph_friction_dual_kernel(
        cuda_tool::CBufferView<Vector2i>  PHs,
        cuda_tool::CBufferView<Vector3>   plane_normals,
        cuda_tool::CDense2D<ContactCoeff> table,
        cuda_tool::CBufferView<IndexT>    contact_ids,
        cuda_tool::CBufferView<Vector3>   Ps,
        cuda_tool::CBufferView<Vector3>   prev_Ps,
        cuda_tool::CBufferView<Float>     al_ph_f,
        cuda_tool::BufferView<Vector4>    al_states,
        cuda_tool::BufferView<Float>      al_residuals,
        IndexT                            half_plane_vertex_offset,
        Float                             eps_vh,
        int                               n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        using namespace sym::codim_ipc_contact;
        using namespace sym::ipc_vertex_half_contact;

        const Vector2i PH = PHs(I);
        const IndexT   vI = PH(0);
        const IndexT   HI = PH(1);

        const Vector3 v      = Ps(vI);
        const Vector3 prev_v = prev_Ps(vI);
        const Vector3 N      = plane_normals(HI);

        const ContactCoeff coeff =
            table(contact_ids(vI), contact_ids(HI + half_plane_vertex_offset));
        const Float r = coeff.mu * al_ph_f(I);

        Vector3 e1, e2;
        compute_tan_basis(e1, e2, N);
        Vector2 tan_dV;
        TR(tan_dV, v, prev_v, e1, e2);

        const Vector4 st       = al_states(I);
        Vector2       lam      = st.template head<2>();
        Float         rho      = st[2];
        Float         prev_res = st[3];
        al_residuals(I) = al_friction_dual_update(lam, rho, prev_res, r, eps_vh, tan_dV);
        al_states(I) = Vector4(lam[0], lam[1], rho, prev_res);
    }

    template <bool UsePostDualLambda>
    __global__ void save_al_ph_friction_warm_kernel(
        cuda_tool::CBufferView<Vector2i>  PHs,
        cuda_tool::CBufferView<Vector3>   plane_normals,
        cuda_tool::CDense2D<ContactCoeff> table,
        cuda_tool::CBufferView<IndexT>    contact_ids,
        cuda_tool::CBufferView<Vector3>   Ps,
        cuda_tool::CBufferView<Vector3>   prev_Ps,
        cuda_tool::CBufferView<Float>     al_ph_f,
        cuda_tool::CBufferView<Vector4>   al_states,
        unsigned long long*               warm_keys,
        Vector4*                          warm_forces,
        SizeT                             warm_mask,
        IndexT                            half_plane_vertex_offset,
        int                               n)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= n)
            return;

        using namespace sym::codim_ipc_contact;
        using namespace sym::ipc_vertex_half_contact;

        const Vector4 st  = al_states(I);
        const Float   rho = st[2];
        const Float   f   = al_ph_f(I);
        if(!(rho > Float(0) && f > Float(0) && isfinite(rho) && isfinite(f)))
            return;

        const Vector2i PH = PHs(I);
        const IndexT   vI = PH(0);
        const IndexT   HI = PH(1);

        const ContactCoeff coeff =
            table(contact_ids(vI), contact_ids(HI + half_plane_vertex_offset));
        const Float r = coeff.mu * f;

        const Vector3 N = plane_normals(HI);
        Vector3       e1, e2;
        compute_tan_basis(e1, e2, N);

        Vector2 q = st.template head<2>();
        if constexpr(!UsePostDualLambda)
        {
            Vector2 tan_dV;
            TR(tan_dV, Ps(vI), prev_Ps(vI), e1, e2);
            q += rho * tan_dV;
        }

        const Float q_norm = q.norm();
        if(r > Float(0) && q_norm > Float(0)
           && q_norm < ALFrictionStickSaveRatio * r && isfinite(q_norm))
        {
            const Vector3 force_w = e1 * q[0] + e2 * q[1];
            if(isfinite(force_w[0]) && isfinite(force_w[1]) && isfinite(force_w[2]))
            {
                const ALWarmKey key = al_ph_pair_key(vI, HI);
                const Vector4 force_and_r(force_w[0], force_w[1], force_w[2], r);
                al_ph_warm_insert(warm_keys, warm_forces, warm_mask, key, force_and_r);
            }
        }
    }
}  // namespace

class IPCVertexHalfPlaneFrictionalContact final : public VertexHalfPlaneFrictionalContact
{
  public:
    using VertexHalfPlaneFrictionalContact::VertexHalfPlaneFrictionalContact;

    ~IPCVertexHalfPlaneFrictionalContact() override
    {
        if(al_need_check_ready)
            cudaEventDestroy(al_need_check_ready);
    }

    virtual void do_build(BuildInfo& info) override
    {
        require<IPCPipelineFlag>();
        half_plane = &require<HalfPlane>();
    }

    template <typename T>
    static void loose_resize(cuda_tool::DeviceBuffer<T>& buf, SizeT size, cudaStream_t stream)
    {
        if(size > buf.capacity())
            buf.reserve_discard(static_cast<SizeT>(size * 1.5) + 64, stream);
        buf.resize_discard(size, stream);
    }

    void ensure_al_state(const BaseInfo& info, cudaStream_t stream)
    {
        const SizeT n = info.friction_PHs().size();
        if(n == 0)
        {
            al_state_valid              = false;
            al_dual_updated_since_solve = false;
            return;
        }
        const SizeT tabular_ver = info.contact_tabular_version();
        if(al_state_valid && al_tabular_version == tabular_ver && al_states.size() == n)
        {
            if(al_need_check_ready && !al_need_check_synced && stream != al_init_stream)
                CUDA_TOOL_CHECK(cudaStreamWaitEvent(stream, al_need_check_ready, 0));
            return;
        }

        const Float dt = info.dt();
        const Float dt_ratio =
            (al_warm_valid && al_warm_dt > Float(0)) ? (dt / al_warm_dt) : Float(1.0);
        const Float warm_scale = (isfinite(dt_ratio) && dt_ratio > Float(0)) ?
                                     (dt_ratio * dt_ratio) :
                                     Float(1.0);

        al_tabular_version = tabular_ver;
        loose_resize(al_ph_f, n, stream);
        loose_resize(al_states, n, stream);
        al_any_need_check.resize_discard(1);
        cuda_tool::store_value(al_any_need_check.device_data(), 0, stream);

        const int count = static_cast<int>(n);
        init_al_ph_friction_state_kernel<<<cuda_tool::spread_grid_dim(count), cuda_tool::spread_block_dim, 0, stream>>>(
            info.friction_PHs().viewer(),
            half_plane->positions().viewer(),
            half_plane->normals().viewer(),
            info.contact_tabular().viewer(),
            info.contact_element_ids().viewer(),
            info.prev_positions().viewer(),
            info.thicknesses().viewer(),
            info.d_hats().viewer(),
            info.vert_inv_masses().viewer(),
            al_ph_f.view(),
            al_states.view(),
            al_any_need_check.device_data(),
            al_warm_valid ? al_warm_keys.data() : nullptr,
            al_warm_valid ? al_warm_forces.data() : nullptr,
            al_warm_valid ? al_warm_mask : 0,
            warm_scale,
            info.half_plane_vertex_offset(),
            info.eps_velocity() * dt,
            dt,
            count);
        CUDA_TOOL_CHECK(cudaGetLastError());
        al_any_need_check.enqueue_copy(stream);
        if(!al_need_check_ready)
            CUDA_TOOL_CHECK(cudaEventCreateWithFlags(&al_need_check_ready, cudaEventDisableTiming));
        CUDA_TOOL_CHECK(cudaEventRecord(al_need_check_ready, stream));
        al_init_stream              = stream;
        al_need_check_synced        = false;
        al_state_valid              = true;
        al_dual_updated_since_solve = false;
    }

    virtual void do_reset_al_friction(bool clear_warm_start) override
    {
        al_state_valid              = false;
        al_dual_updated_since_solve = false;
        if(clear_warm_start)
        {
            al_warm_valid = false;
            al_warm_mask  = 0;
            al_warm_dt    = Float(0);
        }
    }

    virtual Float do_update_al_friction(BaseInfo& info, Float eps_vh) override
    {
        if(!info.is_al_friction() || !al_state_valid)
            return Float(0);

        const SizeT n = info.friction_PHs().size();
        if(n == 0 || al_states.size() != n)
            return Float(0);

        if(al_need_check_ready && !al_need_check_synced)
        {
            CUDA_TOOL_CHECK(cudaEventSynchronize(al_need_check_ready));
            al_need_check_synced = true;
        }
        if(al_any_need_check.size() > 0 && al_any_need_check[0] == 0)
            return Float(0);

        cudaStream_t stream = cuda_tool::default_stream();
        loose_resize(al_residuals, n, stream);
        const int count = static_cast<int>(n);
        update_al_ph_friction_dual_kernel<<<cuda_tool::spread_grid_dim(count), cuda_tool::spread_block_dim, 0, stream>>>(
            info.friction_PHs().viewer(),
            half_plane->normals().viewer(),
            info.contact_tabular().viewer(),
            info.contact_element_ids().viewer(),
            info.positions().viewer(),
            info.prev_positions().viewer(),
            al_ph_f.cview(),
            al_states.view(),
            al_residuals.view(),
            info.half_plane_vertex_offset(),
            eps_vh,
            count);
        CUDA_TOOL_CHECK(cudaGetLastError());
        al_dual_updated_since_solve = true;

        al_max_res.resize_discard(1);
        cuda_tool::DeviceReduce(stream).Max(al_residuals.data(), al_max_res.device_data(), n);
        al_max_res.enqueue_copy(stream);
        CUDA_TOOL_CHECK(cudaStreamSynchronize(stream));
        return al_max_res[0];
    }

    virtual void do_save_al_friction_warm_start(BaseInfo& info) override
    {
        if(!info.is_al_friction() || !al_state_valid)
        {
            al_warm_valid = false;
            al_warm_mask  = 0;
            return;
        }
        const SizeT n = info.friction_PHs().size();
        if(n == 0 || al_states.size() != n)
        {
            al_warm_valid = false;
            al_warm_mask  = 0;
            return;
        }

        SizeT active_cap = 256;
        while(active_cap < n * 2)
            active_cap <<= 1;

        cudaStream_t stream = cuda_tool::default_stream();
        if(active_cap > al_warm_keys.size())
        {
            al_warm_keys.resize_discard(active_cap, stream);
            al_warm_forces.resize_discard(active_cap, stream);
        }
        CUDA_TOOL_CHECK(cudaMemsetAsync(
            al_warm_keys.data(), 0, active_cap * sizeof(unsigned long long), stream));

        const SizeT mask   = active_cap - 1;
        const int   count  = static_cast<int>(n);
        auto        launch = [&]<bool UsePostDualLambda>()
        {
            save_al_ph_friction_warm_kernel<UsePostDualLambda>
                <<<cuda_tool::spread_grid_dim(count), cuda_tool::spread_block_dim, 0, stream>>>(
                    info.friction_PHs().viewer(),
                    half_plane->normals().viewer(),
                    info.contact_tabular().viewer(),
                    info.contact_element_ids().viewer(),
                    info.positions().viewer(),
                    info.prev_positions().viewer(),
                    al_ph_f.cview(),
                    al_states.cview(),
                    al_warm_keys.data(),
                    al_warm_forces.data(),
                    mask,
                    info.half_plane_vertex_offset(),
                    count);
            CUDA_TOOL_CHECK(cudaGetLastError());
        };
        if(al_dual_updated_since_solve)
            launch.operator()<true>();
        else
            launch.operator()<false>();

        al_warm_mask  = mask;
        al_warm_dt    = info.dt();
        al_warm_valid = true;
    }

    virtual void do_compute_energy(EnergyInfo& info) override
    {
        using namespace cuda_tool;
        using namespace sym::ipc_vertex_half_contact;

        int n = (int)info.friction_PHs().size();
        if(n > 0)
        {
            if(!info.is_al_friction())
            {
                do_compute_energy_kernel<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                    info.energies().viewer(),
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
                    n);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
            else
            {
                ensure_al_state(info, info.stream());
                do_compute_al_energy_kernel<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                    info.energies().viewer(),
                    info.friction_PHs().viewer(),
                    half_plane->normals().viewer(),
                    info.contact_tabular().viewer(),
                    info.contact_element_ids().viewer(),
                    info.positions().viewer(),
                    info.prev_positions().viewer(),
                    al_ph_f.cview(),
                    al_states.cview(),
                    info.half_plane_vertex_offset(),
                    n);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
    }

    virtual void do_assemble(ContactInfo& info) override
    {
        using namespace cuda_tool;
        using namespace sym::ipc_vertex_half_contact;

        int n = (int)info.friction_PHs().size();
        if(n > 0)
        {
            if(!info.is_al_friction())
            {
                do_assemble_kernel<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                    info.gradient_only(),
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
                    n);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
            else
            {
                ensure_al_state(info, info.stream());
                al_dual_updated_since_solve = false;
                do_assemble_al_kernel<<<cuda_tool::spread_grid_dim(n), cuda_tool::spread_block_dim, 0, info.stream()>>>(
                    info.gradient_only(),
                    info.gradients().viewer(),
                    info.hessians().viewer(),
                    info.friction_PHs().viewer(),
                    half_plane->normals().viewer(),
                    info.contact_tabular().viewer(),
                    info.contact_element_ids().viewer(),
                    info.positions().viewer(),
                    info.prev_positions().viewer(),
                    al_ph_f.cview(),
                    al_states.cview(),
                    info.half_plane_vertex_offset(),
                    n);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
    }

    HalfPlane*                                  half_plane = nullptr;
    cuda_tool::DeviceBuffer<Float>              al_ph_f;
    cuda_tool::DeviceBuffer<Vector4>            al_states;
    cuda_tool::DeviceBuffer<Float>              al_residuals;
    cuda_tool::ReadbackBuffer<Float>            al_max_res;
    cuda_tool::ReadbackBuffer<int>              al_any_need_check;
    cudaEvent_t                                 al_need_check_ready  = nullptr;
    cudaStream_t                                al_init_stream       = nullptr;
    bool                                        al_need_check_synced = false;
    cuda_tool::DeviceBuffer<unsigned long long> al_warm_keys;
    cuda_tool::DeviceBuffer<Vector4>            al_warm_forces;
    SizeT                                       al_warm_mask       = 0;
    Float                                       al_warm_dt         = Float(0);
    SizeT                                       al_tabular_version = ~0ull;
    bool                                        al_warm_valid      = false;
    bool                                        al_state_valid     = false;
    bool al_dual_updated_since_solve                               = false;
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
                CUDA_TOOL_CHECK(cudaGetLastError());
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
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }
    }
};

REGISTER_SIM_SYSTEM(IPCVertexHalfPlaneFrictionalContactDiffParm);
}  // namespace uipc::backend::cuda
