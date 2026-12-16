/*
 * NVIDIA contributions: contact-type dispatch/grouping, optimized Hessian
 * assembly and fused normal-energy launch integration; assembly and energy
 * launches on the provided streams; the prelaunched trial energy and the
 * one-warp-per-block full-Hessian assembly with its reported block count.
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

#include <contact_system/contact_models/codim_ipc_simplex_frictional_contact_function.h>
#include <contact_system/contact_parameter_records.h>
#include <contact_system/simplex_normal_contact_diff_parm.h>
#include <contact_system/simplex_normal_contact.h>
#include <contact_system/contact_models/codim_ipc_simplex_normal_contact_function.h>
#include <contact_system/contact_models/ipc_simplex_normal_contact_energy.h>
#include <contact_system/contact_models/ipc_simplex_normal_contact_assembly.h>
#include <utils/distance/distance_flagged.h>
#include <utils/codim_thickness.h>
#include <utils/fixed_bank_soa_evd.h>
#include <utils/four_vertex_translation_free_spd.h>
#include <utils/translation_free_warp_spd.h>
#include <utils/contact_type_block_layout.h>
#include <kernel_cout.h>
#include <utils/matrix_assembler.h>
#include <utils/primitive_d_hat.h>
#include <pipeline/ipc_pipeline_flag.h>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;
    namespace CIC  = sym::codim_ipc_contact;
    namespace CISC = sym::codim_ipc_simplex_contact;
    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10>
    __global__ void IpcSimplexNormalContact_diff_k0_kernel(int      count,
                                                           Capture0 pGpPs,
                                                           Capture1 table,
                                                           Capture2 diff_table,
                                                           Capture3 contact_ids,
                                                           Capture4 PTs,
                                                           Capture5 Ps,
                                                           Capture6 prev_Ps,
                                                           Capture7 thicknesses,
                                                           Capture8 eps_v,
                                                           Capture9 d_hats,
                                                           Capture10 dt)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        const Vector4i& PT = PTs(I);
        const Float     d_hat =
            PT_d_hat(d_hats(PT(0)), d_hats(PT(1)), d_hats(PT(2)), d_hats(PT(3)));

        Vector4i cids = {contact_ids(PT[0]),
                         contact_ids(PT[1]),
                         contact_ids(PT[2]),
                         contact_ids(PT[3])};

        auto coeff = CIC::PT_contact_coeff(table, cids);

        Float kappa = coeff.kappa;
        Float mu    = coeff.mu;

        Vector12 Xn;
        Xn.template segment<3>(0) = prev_Ps(PT[0]);
        Xn.template segment<3>(3) = prev_Ps(PT[1]);
        Xn.template segment<3>(6) = prev_Ps(PT[2]);
        Xn.template segment<3>(9) = prev_Ps(PT[3]);

        Vector12 X;
        X.template segment<3>(0) = Ps(PT[0]);
        X.template segment<3>(3) = Ps(PT[1]);
        X.template segment<3>(6) = Ps(PT[2]);
        X.template segment<3>(9) = Ps(PT[3]);

        Float thickness = PT_thickness(thicknesses(PT[0]),
                                       thicknesses(PT[1]),
                                       thicknesses(PT[2]),
                                       thicknesses(PT[3]));

        Float dt2    = dt * dt;
        Float eps_vh = eps_v * dt;

        Vector12 pGpkappa;

        CISC::PT_barrier_pGpkappa(pGpkappa, kappa, X, d_hat, thickness);

        pGpkappa *= dt2;

        diff_contact::write_averaged_parameters<1, 4>(
            I, count, pGpPs, diff_table, cids, PT, pGpkappa);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10, typename Capture11>
    __global__ void IpcSimplexNormalContact_diff_k1_kernel(int      count,
                                                           Capture0 pGpPs,
                                                           Capture1 table,
                                                           Capture2 diff_table,
                                                           Capture3 contact_ids,
                                                           Capture4 EEs,
                                                           Capture5 Ps,
                                                           Capture6 prev_Ps,
                                                           Capture7 rest_Ps,
                                                           Capture8 thicknesses,
                                                           Capture9 eps_v,
                                                           Capture10 d_hats,
                                                           Capture11 dt)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        const Vector4i& EE = EEs(I);
        const Float     d_hat =
            EE_d_hat(d_hats(EE(0)), d_hats(EE(1)), d_hats(EE(2)), d_hats(EE(3)));

        Vector4i cids = {contact_ids(EE[0]),
                         contact_ids(EE[1]),
                         contact_ids(EE[2]),
                         contact_ids(EE[3])};

        auto coeff = CIC::EE_contact_coeff(table, cids);

        Float kappa = coeff.kappa;
        Float mu    = coeff.mu;

        Vector12 Xn;
        Xn.template segment<3>(0) = prev_Ps(EE[0]);
        Xn.template segment<3>(3) = prev_Ps(EE[1]);
        Xn.template segment<3>(6) = prev_Ps(EE[2]);
        Xn.template segment<3>(9) = prev_Ps(EE[3]);

        Vector12 X;
        X.template segment<3>(0) = Ps(EE[0]);
        X.template segment<3>(3) = Ps(EE[1]);
        X.template segment<3>(6) = Ps(EE[2]);
        X.template segment<3>(9) = Ps(EE[3]);

        Float thickness = EE_thickness(thicknesses(EE[0]),
                                       thicknesses(EE[1]),
                                       thicknesses(EE[2]),
                                       thicknesses(EE[3]));

        Vector12   pGpkappa;
        const auto flag =
            distance::edge_edge_distance_flag(Ps(EE[0]), Ps(EE[1]), Ps(EE[2]), Ps(EE[3]));
        // The actual mollified energy is linear in kappa. Its derivative is
        // the unit-kappa gradient, including the mollifier-gradient term.
        CISC::mollified_EE_barrier_gradient(pGpkappa,
                                            flag,
                                            Float{1},
                                            d_hat,
                                            thickness,
                                            rest_Ps(EE[0]),
                                            rest_Ps(EE[1]),
                                            rest_Ps(EE[2]),
                                            rest_Ps(EE[3]),
                                            Ps(EE[0]),
                                            Ps(EE[1]),
                                            Ps(EE[2]),
                                            Ps(EE[3]));
        pGpkappa *= dt * dt;

        diff_contact::write_averaged_parameters<2, 4>(
            I, count, pGpPs, diff_table, cids, EE, pGpkappa);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10>
    __global__ void IpcSimplexNormalContact_diff_k2_kernel(int      count,
                                                           Capture0 pGpPs,
                                                           Capture1 table,
                                                           Capture2 diff_table,
                                                           Capture3 contact_ids,
                                                           Capture4 PEs,
                                                           Capture5 Ps,
                                                           Capture6 prev_Ps,
                                                           Capture7 thicknesses,
                                                           Capture8 eps_v,
                                                           Capture9 d_hats,
                                                           Capture10 dt)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        const Vector3i& PE = PEs(I);
        const Float d_hat = PE_d_hat(d_hats(PE(0)), d_hats(PE(1)), d_hats(PE(2)));

        Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};

        auto coeff = CIC::PE_contact_coeff(table, cids);

        Float kappa = coeff.kappa;
        Float mu    = coeff.mu;

        Vector9 Xn;
        Xn.template segment<3>(0) = prev_Ps(PE[0]);
        Xn.template segment<3>(3) = prev_Ps(PE[1]);
        Xn.template segment<3>(6) = prev_Ps(PE[2]);

        Vector9 X;
        X.template segment<3>(0) = Ps(PE[0]);
        X.template segment<3>(3) = Ps(PE[1]);
        X.template segment<3>(6) = Ps(PE[2]);

        Float thickness =
            PE_thickness(thicknesses(PE[0]), thicknesses(PE[1]), thicknesses(PE[2]));

        Float dt2 = dt * dt;

        Vector9 pGpkappa;
        CISC::PE_barrier_pGpkappa(pGpkappa, kappa, X, d_hat, thickness);
        pGpkappa *= dt2;

        diff_contact::write_averaged_parameters<1, 3>(
            I, count, pGpPs, diff_table, cids, PE, pGpkappa);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10>
    __global__ void IpcSimplexNormalContact_diff_k3_kernel(int      count,
                                                           Capture0 pGpPs,
                                                           Capture1 table,
                                                           Capture2 diff_table,
                                                           Capture3 contact_ids,
                                                           Capture4 PPs,
                                                           Capture5 Ps,
                                                           Capture6 prev_Ps,
                                                           Capture7 thicknesses,
                                                           Capture8 eps_v,
                                                           Capture9 d_hats,
                                                           Capture10 dt)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        const Vector2i& PP    = PPs(I);
        const Float     d_hat = PP_d_hat(d_hats(PP(0)), d_hats(PP(1)));

        Vector2i cids = {contact_ids(PP[0]), contact_ids(PP[1])};

        auto coeff = CIC::PP_contact_coeff(table, cids);

        Float kappa = coeff.kappa;
        Float mu    = coeff.mu;

        Vector6 Xn;
        Xn.template segment<3>(0) = prev_Ps(PP[0]);
        Xn.template segment<3>(3) = prev_Ps(PP[1]);

        Vector6 X;
        X.template segment<3>(0) = Ps(PP[0]);
        X.template segment<3>(3) = Ps(PP[1]);

        Float thickness = PP_thickness(thicknesses(PP[0]), thicknesses(PP[1]));

        Float dt2    = dt * dt;
        Float eps_vh = eps_v * dt;

        Vector6 pGpkappa;
        CISC::PP_barrier_pGpkappa(pGpkappa, kappa, X, d_hat, thickness);
        pGpkappa *= dt2;

        diff_contact::write_averaged_parameters<1, 2>(
            I, count, pGpPs, diff_table, cids, PP, pGpkappa);
    }

}  // namespace

namespace
{
    // Single fused zero-spill projected assembly kernel covering PT, EE, PE, PP:
    // - PT dim==4 & warp-uniform unmollified EE dim==4: exact 5D subspace EVD.
    // - Mollified / mixed-warp EE: direct-to-H9 analytical barrier + mollifier
    //   with streaming 9D EVD lift (zero 12x12 HessD[144] / h9_buf[81] local stack).
    // - PE (and PT dim==3): exact 3D+1D subspace EVD.
    // - PP (and PT/PE dim==2): exact 0D closed-form PSD.
    // All four types overlap in one launch with 9x9 shared memory (20.7 KB/CTA).
    __global__ void do_assemble_projected_kernel(
        cuda_tool::CDense2D<ContactCoeff>      table,
        cuda_tool::CBufferView<IndexT>         contact_ids,
        cuda_tool::CBufferView<Vector3>        Ps,
        cuda_tool::CBufferView<Vector3>        rest_Ps,
        cuda_tool::CBufferView<Float>          thicknesses,
        cuda_tool::CBufferView<Float>          d_hats,
        Float                                  dt,
        cuda_tool::CBufferView<Vector4i>       PTs,
        cuda_tool::DoubletVectorView<Float, 3> PT_Gs,
        cuda_tool::TripletMatrixView<Float, 3> PT_Hs,
        cuda_tool::CBufferView<Vector4i>       EEs,
        cuda_tool::DoubletVectorView<Float, 3> EE_Gs,
        cuda_tool::TripletMatrixView<Float, 3> EE_Hs,
        cuda_tool::CBufferView<Vector3i>       PEs,
        cuda_tool::DoubletVectorView<Float, 3> PE_Gs,
        cuda_tool::TripletMatrixView<Float, 3> PE_Hs,
        cuda_tool::CBufferView<Vector2i>       PPs,
        cuda_tool::DoubletVectorView<Float, 3> PP_Gs,
        cuda_tool::TripletMatrixView<Float, 3> PP_Hs,
        IndexT                                 pt_end,
        IndexT                                 ee_offset,
        IndexT                                 ee_end,
        IndexT                                 pe_offset,
        IndexT                                 pe_end,
        IndexT                                 pp_offset,
        int                                    n)
    {
        const int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= n)
            return;

        constexpr int SharedLanePitch = IPCSimplexNormalContactFullHessianBlockSize;
        __shared__ Float shared_h[9 * 9 * SharedLanePitch];

        using namespace sym::codim_ipc_simplex_contact;

        if(idx < pt_end)  // PT
        {
            const int      i    = idx;
            const Vector4i PT   = PTs(i);
            const Vector4i cids = {contact_ids(PT[0]),
                                   contact_ids(PT[1]),
                                   contact_ids(PT[2]),
                                   contact_ids(PT[3])};
            const Float    kt2  = PT_kappa(table, cids) * dt * dt;

            const auto& P  = Ps(PT[0]);
            const auto& T0 = Ps(PT[1]);
            const auto& T1 = Ps(PT[2]);
            const auto& T2 = Ps(PT[3]);

            const Float thickness = PT_thickness(thicknesses(PT(0)),
                                                 thicknesses(PT(1)),
                                                 thicknesses(PT(2)),
                                                 thicknesses(PT(3)));
            const Float d_hat =
                PT_d_hat(d_hats(PT(0)), d_hats(PT(1)), d_hats(PT(2)), d_hats(PT(3)));
            const Vector4i flag = distance::point_triangle_distance_flag(P, T0, T1, T2);
            const IndexT g_off = i * 4;
            const IndexT h_off = i * SimplexNormalContact::PTHalfHessianSize;
            const IndexT dim   = distance::detail::active_count(flag);

            if(dim == 4)
            {
                FixedBankSoAMap<5, SharedLanePitch> M5(shared_h + threadIdx.x);
                if(!PT_EE_5d_barrier_gradient_hessian_psd_write<false, SharedLanePitch>(
                       PT, P, T0, T1, T2, kt2, d_hat, thickness, M5, PT_Gs, g_off, PT_Hs, h_off))
                    write_zero_contact_gradient_hessian<4>(PT, PT_Gs, g_off, PT_Hs, h_off);
            }
            else if(dim == 3)
            {
                const Vector3  verts[4] = {P, T0, T1, T2};
                const Vector3i offs     = distance::detail::pe_from_pt(flag);
                FixedBankSoAMap<3, SharedLanePitch> M3(shared_h + threadIdx.x);
                if(!PE_3d_barrier_gradient_hessian_psd_write<SharedLanePitch, 4>(
                       PT, offs, verts[offs(0)], verts[offs(1)], verts[offs(2)], kt2, d_hat, thickness, M3, PT_Gs, g_off, PT_Hs, h_off))
                    write_zero_contact_gradient_hessian<4>(PT, PT_Gs, g_off, PT_Hs, h_off);
            }
            else
            {
                const Vector3  verts[4] = {P, T0, T1, T2};
                const Vector2i offs     = distance::detail::pp_from_pt(flag);
                PP_embedded_barrier_gradient_hessian_psd_write<4>(
                    PT, offs, verts[offs(0)], verts[offs(1)], kt2, d_hat, thickness, PT_Gs, g_off, PT_Hs, h_off);
            }
        }
        else if(idx < ee_offset)
        {
            return;
        }
        else if(idx < ee_end)  // EE
        {
            const int      i    = idx - ee_offset;
            const Vector4i EE   = EEs(i);
            const Vector4i cids = {contact_ids(EE[0]),
                                   contact_ids(EE[1]),
                                   contact_ids(EE[2]),
                                   contact_ids(EE[3])};
            const Float    kt2  = EE_kappa(table, cids) * dt * dt;

            const auto& E0     = Ps(EE[0]);
            const auto& E1     = Ps(EE[1]);
            const auto& E2     = Ps(EE[2]);
            const auto& E3     = Ps(EE[3]);
            const auto& t0_Ea0 = rest_Ps(EE[0]);
            const auto& t0_Ea1 = rest_Ps(EE[1]);
            const auto& t0_Eb0 = rest_Ps(EE[2]);
            const auto& t0_Eb1 = rest_Ps(EE[3]);

            const Float thickness = EE_thickness(thicknesses(EE(0)),
                                                 thicknesses(EE(1)),
                                                 thicknesses(EE(2)),
                                                 thicknesses(EE(3)));
            const Float d_hat =
                EE_d_hat(d_hats(EE(0)), d_hats(EE(1)), d_hats(EE(2)), d_hats(EE(3)));
            const Vector4i flag = distance::edge_edge_distance_flag(E0, E1, E2, E3);

            Float eps_x;
            distance::edge_edge_mollifier_threshold(
                t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, static_cast<Float>(1e-3), eps_x);
            const Float EECrossSqNorm = (E1 - E0).cross(E3 - E2).squaredNorm();

            const IndexT   g_off = i * 4;
            const IndexT   h_off = i * SimplexNormalContact::EEHalfHessianSize;
            const IndexT   dim   = distance::detail::active_count(flag);
            const bool     fast_5d_ok  = (EECrossSqNorm >= eps_x) && (dim == 4);
            const unsigned active_mask = __activemask();

            if(__all_sync(active_mask, fast_5d_ok))
            {
                FixedBankSoAMap<5, SharedLanePitch> M5(shared_h + threadIdx.x);
                if(!PT_EE_5d_barrier_gradient_hessian_psd_write<true, SharedLanePitch>(
                       EE, E0, E1, E2, E3, kt2, d_hat, thickness, M5, EE_Gs, g_off, EE_Hs, h_off))
                    write_zero_contact_gradient_hessian<4>(EE, EE_Gs, g_off, EE_Hs, h_off);
            }
            else
            {
                FixedBankSoAMap<9, SharedLanePitch> H9(shared_h + threadIdx.x);
                mollified_EE_barrier_gradient_hessian_9d_direct_write<SharedLanePitch>(
                    EE, flag, kt2, d_hat, thickness, t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, E0, E1, E2, E3, H9, EE_Gs, g_off, EE_Hs, h_off);
            }
        }
        else if(idx < pe_offset)
        {
            return;
        }
        else if(idx < pe_end)  // PE
        {
            const int      i    = idx - pe_offset;
            const Vector3i PE   = PEs(i);
            const Vector3i cids = {
                contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            const Float kt2 = PE_kappa(table, cids) * dt * dt;

            const auto& P  = Ps(PE[0]);
            const auto& E0 = Ps(PE[1]);
            const auto& E1 = Ps(PE[2]);

            const Float thickness =
                PE_thickness(thicknesses(PE(0)), thicknesses(PE(1)), thicknesses(PE(2)));
            const Float d_hat = PE_d_hat(d_hats(PE(0)), d_hats(PE(1)), d_hats(PE(2)));
            const Vector3i flag = distance::point_edge_distance_flag(P, E0, E1);
            const IndexT   g_off = i * 3;
            const IndexT   h_off = i * SimplexNormalContact::PEHalfHessianSize;
            const IndexT   dim   = distance::detail::active_count(flag);

            if(dim == 3)
            {
                FixedBankSoAMap<3, SharedLanePitch> M3(shared_h + threadIdx.x);
                if(!PE_3d_barrier_gradient_hessian_psd_write<SharedLanePitch, 3>(
                       PE, Vector3i{0, 1, 2}, P, E0, E1, kt2, d_hat, thickness, M3, PE_Gs, g_off, PE_Hs, h_off))
                    write_zero_contact_gradient_hessian<3>(PE, PE_Gs, g_off, PE_Hs, h_off);
            }
            else
            {
                const Vector3  verts[3] = {P, E0, E1};
                const Vector2i offs     = distance::detail::pp_from_pe(flag);
                PP_embedded_barrier_gradient_hessian_psd_write<3>(
                    PE, offs, verts[offs(0)], verts[offs(1)], kt2, d_hat, thickness, PE_Gs, g_off, PE_Hs, h_off);
            }
        }
        else if(idx < pp_offset)
        {
            return;
        }
        else  // PP
        {
            const int       i    = idx - pp_offset;
            const Vector2i& PP   = PPs(i);
            const Vector2i  cids = {contact_ids(PP[0]), contact_ids(PP[1])};
            const Float     kt2  = PP_kappa(table, cids) * dt * dt;

            const auto& P0 = Ps(PP[0]);
            const auto& P1 = Ps(PP[1]);

            const Float thickness =
                PP_thickness(thicknesses(PP(0)), thicknesses(PP(1)));
            const Float d_hat = PP_d_hat(d_hats(PP(0)), d_hats(PP(1)));

            Vector3   G0;
            Matrix3x3 M_psd;
            PP_barrier_gradient_hessian_psd_direct(G0, M_psd, kt2, d_hat, thickness, P0, P1);
            PP_Gs(i * 2 + 0).write(PP(0), G0);
            PP_Gs(i * 2 + 1).write(PP(1), -G0);
            const IndexT h_off = i * SimplexNormalContact::PPHalfHessianSize;
            const IndexT i0    = PP(0);
            const IndexT i1    = PP(1);
            PP_Hs(h_off + 0).write(i0, i0, M_psd);
            if(i0 <= i1)
                PP_Hs(h_off + 1).write(i0, i1, -M_psd);
            else
                PP_Hs(h_off + 1).write(i1, i0, -M_psd);
            PP_Hs(h_off + 2).write(i1, i1, M_psd);
        }
    }

    template <bool GradientOnly, bool ProjectHessian = true>
    __global__ void do_assemble_kernel(cuda_tool::CDense2D<ContactCoeff> table,
                                       cuda_tool::CBufferView<IndexT> contact_ids,
                                       cuda_tool::CBufferView<Vector3> Ps,
                                       cuda_tool::CBufferView<Vector3> rest_Ps,
                                       cuda_tool::CBufferView<Float> thicknesses,
                                       cuda_tool::CBufferView<Float>    d_hats,
                                       Float                            dt,
                                       cuda_tool::CBufferView<Vector4i> PTs,
                                       cuda_tool::DoubletVectorView<Float, 3> PT_Gs,
                                       cuda_tool::TripletMatrixView<Float, 3> PT_Hs,
                                       cuda_tool::CBufferView<Vector4i> EEs,
                                       cuda_tool::DoubletVectorView<Float, 3> EE_Gs,
                                       cuda_tool::TripletMatrixView<Float, 3> EE_Hs,
                                       cuda_tool::CBufferView<Vector3i> PEs,
                                       cuda_tool::DoubletVectorView<Float, 3> PE_Gs,
                                       cuda_tool::TripletMatrixView<Float, 3> PE_Hs,
                                       cuda_tool::CBufferView<Vector2i> PPs,
                                       cuda_tool::DoubletVectorView<Float, 3> PP_Gs,
                                       cuda_tool::TripletMatrixView<Float, 3> PP_Hs,
                                       IndexT pt_end,
                                       IndexT ee_offset,
                                       IndexT ee_end,
                                       IndexT pe_offset,
                                       IndexT pe_end,
                                       IndexT pp_offset,
                                       int    n)
    {
        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= n)
            return;

        constexpr int SharedLanePitch = IPCSimplexNormalContactFullHessianBlockSize;
        __shared__ Float shared_h[GradientOnly ? 1 : 12 * 12 * SharedLanePitch];
        Float            hess_d_buf[GradientOnly ? 1 : 144];
        Float            h9_buf[GradientOnly ? 1 : 81];

        using namespace sym::codim_ipc_simplex_contact;

        if(idx < pt_end)  // PT
        {
            int      i    = idx;
            Vector4i PT   = PTs(i);
            Vector4i cids = {contact_ids(PT[0]),
                             contact_ids(PT[1]),
                             contact_ids(PT[2]),
                             contact_ids(PT[3])};
            Float    kt2  = PT_kappa(table, cids) * dt * dt;

            const auto& P  = Ps(PT[0]);
            const auto& T0 = Ps(PT[1]);
            const auto& T1 = Ps(PT[2]);
            const auto& T2 = Ps(PT[3]);

            Float thickness = PT_thickness(thicknesses(PT(0)),
                                           thicknesses(PT(1)),
                                           thicknesses(PT(2)),
                                           thicknesses(PT(3)));
            Float d_hat =
                PT_d_hat(d_hats(PT(0)), d_hats(PT(1)), d_hats(PT(2)), d_hats(PT(3)));
            Vector4i flag = distance::point_triangle_distance_flag(P, T0, T1, T2);

            Vector12 G;
            if constexpr(GradientOnly)
            {
                PT_barrier_gradient(G, flag, kt2, d_hat, thickness, P, T0, T1, T2);
                DoubletVectorAssembler DVA{PT_Gs};
                DVA.segment<4>(i * 4).write(PT, G);
            }
            else
            {
                Eigen::Map<Matrix12x12>              HessD(hess_d_buf);
                FixedBankSoAMap<12, SharedLanePitch> H(shared_h + threadIdx.x);
                PT_barrier_gradient_hessian_with_scratch(
                    G, H, HessD, h9_buf, flag, kt2, d_hat, thickness, P, T0, T1, T2);
                DoubletVectorAssembler DVA{PT_Gs};
                DVA.segment<4>(i * 4).write(PT, G);
                TripletMatrixAssembler TMA{PT_Hs};
                TMA.half_block<4>(i * SimplexNormalContact::PTHalfHessianSize).write_expression(PT, H);
            }
        }
        else if(idx < ee_offset)
        {
            return;
        }
        else if(idx < ee_end)  // EE
        {
            int      i    = idx - ee_offset;
            Vector4i EE   = EEs(i);
            Vector4i cids = {contact_ids(EE[0]),
                             contact_ids(EE[1]),
                             contact_ids(EE[2]),
                             contact_ids(EE[3])};
            Float    kt2  = EE_kappa(table, cids) * dt * dt;

            const auto& E0     = Ps(EE[0]);
            const auto& E1     = Ps(EE[1]);
            const auto& E2     = Ps(EE[2]);
            const auto& E3     = Ps(EE[3]);
            const auto& t0_Ea0 = rest_Ps(EE[0]);
            const auto& t0_Ea1 = rest_Ps(EE[1]);
            const auto& t0_Eb0 = rest_Ps(EE[2]);
            const auto& t0_Eb1 = rest_Ps(EE[3]);

            Float thickness = EE_thickness(thicknesses(EE(0)),
                                           thicknesses(EE(1)),
                                           thicknesses(EE(2)),
                                           thicknesses(EE(3)));
            Float d_hat =
                EE_d_hat(d_hats(EE(0)), d_hats(EE(1)), d_hats(EE(2)), d_hats(EE(3)));
            Vector4i flag = distance::edge_edge_distance_flag(E0, E1, E2, E3);

            Vector12 G;
            if constexpr(GradientOnly)
            {
                mollified_EE_barrier_gradient(
                    G, flag, kt2, d_hat, thickness, t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, E0, E1, E2, E3);
                DoubletVectorAssembler DVA{EE_Gs};
                DVA.segment<4>(i * 4).write(EE, G);
            }
            else
            {
                Eigen::Map<Matrix12x12>              HessD(hess_d_buf);
                FixedBankSoAMap<12, SharedLanePitch> H(shared_h + threadIdx.x);
                mollified_EE_barrier_gradient_hessian_with_scratch(
                    G, H, HessD, h9_buf, flag, kt2, d_hat, thickness, t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, E0, E1, E2, E3);
                DoubletVectorAssembler DVA{EE_Gs};
                DVA.segment<4>(i * 4).write(EE, G);
                TripletMatrixAssembler TMA{EE_Hs};
                TMA.half_block<4>(i * SimplexNormalContact::EEHalfHessianSize).write_expression(EE, H);
            }
        }
        else if(idx < pe_offset)
        {
            return;
        }
        else if(idx < pe_end)  // PE
        {
            int      i  = idx - pe_offset;
            Vector3i PE = PEs(i);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            Float kt2 = PE_kappa(table, cids) * dt * dt;

            const auto& P  = Ps(PE[0]);
            const auto& E0 = Ps(PE[1]);
            const auto& E1 = Ps(PE[2]);

            Float thickness =
                PE_thickness(thicknesses(PE(0)), thicknesses(PE(1)), thicknesses(PE(2)));
            Float d_hat = PE_d_hat(d_hats(PE(0)), d_hats(PE(1)), d_hats(PE(2)));
            Vector3i flag = distance::point_edge_distance_flag(P, E0, E1);

            Vector9 G;
            if constexpr(GradientOnly)
            {
                PE_barrier_gradient(G, flag, kt2, d_hat, thickness, P, E0, E1);
                DoubletVectorAssembler DVA{PE_Gs};
                DVA.segment<3>(i * 3).write(PE, G);
            }
            else
            {
                Eigen::Map<Matrix9x9>               HessD(hess_d_buf);
                FixedBankSoAMap<9, SharedLanePitch> H(shared_h + threadIdx.x);
                PE_barrier_gradient_hessian_with_scratch(
                    G, H, HessD, flag, kt2, d_hat, thickness, P, E0, E1);
                DoubletVectorAssembler DVA{PE_Gs};
                DVA.segment<3>(i * 3).write(PE, G);
                TripletMatrixAssembler TMA{PE_Hs};
                TMA.half_block<3>(i * SimplexNormalContact::PEHalfHessianSize).write_expression(PE, H);
            }
        }
        else if(idx < pp_offset)
        {
            return;
        }
        else
        {
            int         i    = idx - pp_offset;
            const auto& PP   = PPs(i);
            Vector2i    cids = {contact_ids(PP[0]), contact_ids(PP[1])};
            Float       kt2  = PP_kappa(table, cids) * dt * dt;

            const auto& P0 = Ps(PP[0]);
            const auto& P1 = Ps(PP[1]);

            Float thickness = PP_thickness(thicknesses(PP(0)), thicknesses(PP(1)));
            Float    d_hat = PP_d_hat(d_hats(PP(0)), d_hats(PP(1)));
            Vector2i flag  = distance::point_point_distance_flag(P0, P1);

            Vector6 G;
            if constexpr(GradientOnly)
            {
                PP_barrier_gradient(G, flag, kt2, d_hat, thickness, P0, P1);
                DoubletVectorAssembler DVA{PP_Gs};
                DVA.segment<2>(i * 2).write(PP, G);
            }
            else
            {
                FixedBankSoAMap<6, SharedLanePitch> H(shared_h + threadIdx.x);
                Eigen::Map<Matrix6x6>               HessD(hess_d_buf);
                PP_barrier_gradient_hessian_with_scratch(
                    G, H, HessD, flag, kt2, d_hat, thickness, P0, P1);
                DoubletVectorAssembler DVA{PP_Gs};
                DVA.segment<2>(i * 2).write(PP, G);
                TripletMatrixAssembler TMA{PP_Hs};
                TMA.half_block<2>(i * SimplexNormalContact::PPHalfHessianSize).write_expression(PP, H);
            }
        }
    }

    int cached_contact_sm_count()
    {
        int device = 0;
        CUDA_TOOL_CHECK(cudaGetDevice(&device));
        static thread_local int cached_device = -1;
        static thread_local int cached_sms    = 0;
        if(device != cached_device || cached_sms <= 0)
        {
            CUDA_TOOL_CHECK(cudaDeviceGetAttribute(
                &cached_sms, cudaDevAttrMultiProcessorCount, device));
            cached_device = device;
        }
        return cached_sms;
    }

    bool use_warp_normal_contact_assembly(SizeT total)
    {
        return total > 0 && total <= static_cast<SizeT>(2 * cached_contact_sm_count());
    }

    // One-warp-per-contact assembly for low contact counts: spreads contacts
    // across SMs and runs translation-free warp-cooperative Jacobi PSD
    // projection + parallel triplet writes.
    __global__ __launch_bounds__(32) void do_assemble_warp_kernel(
        cuda_tool::CDense2D<ContactCoeff>      table,
        cuda_tool::CBufferView<IndexT>         contact_ids,
        cuda_tool::CBufferView<Vector3>        Ps,
        cuda_tool::CBufferView<Vector3>        rest_Ps,
        cuda_tool::CBufferView<Float>          thicknesses,
        cuda_tool::CBufferView<Float>          d_hats,
        Float                                  dt,
        cuda_tool::CBufferView<Vector4i>       PTs,
        cuda_tool::DoubletVectorView<Float, 3> PT_Gs,
        cuda_tool::TripletMatrixView<Float, 3> PT_Hs,
        cuda_tool::CBufferView<Vector4i>       EEs,
        cuda_tool::DoubletVectorView<Float, 3> EE_Gs,
        cuda_tool::TripletMatrixView<Float, 3> EE_Hs,
        cuda_tool::CBufferView<Vector3i>       PEs,
        cuda_tool::DoubletVectorView<Float, 3> PE_Gs,
        cuda_tool::TripletMatrixView<Float, 3> PE_Hs,
        cuda_tool::CBufferView<Vector2i>       PPs,
        cuda_tool::DoubletVectorView<Float, 3> PP_Gs,
        cuda_tool::TripletMatrixView<Float, 3> PP_Hs,
        IndexT                                 pt_count,
        IndexT                                 ee_count,
        IndexT                                 pe_count)
    {
        const int idx  = static_cast<int>(blockIdx.x);
        const int lane = static_cast<int>(threadIdx.x);

        __shared__ Float s_H[144];
        __shared__ Float s_tmp[108];
        // Pack the 5 warp-SPD scratch buffers contiguously so lane 0 can reuse
        // s_work[0..143] for HessD and s_work[144..224] for H9 (zero stack!).
        __shared__ Float s_work[5 * 81];
        Float*           s_A  = s_work;
        Float*           s_A2 = s_work + 81;
        Float*           s_V  = s_work + 162;
        Float*           s_V2 = s_work + 243;
        Float*           s_P  = s_work + 324;
        __shared__ Float s_rot[warp_spd_rot_size<9>];
        __shared__ int   s_part[9];

        using namespace sym::codim_ipc_simplex_contact;

        const IndexT ee_end = pt_count + ee_count;
        const IndexT pe_end = ee_end + pe_count;

        if(idx < pt_count)
        {
            const int      i  = idx;
            const Vector4i PT = PTs(i);
            if(lane == 0)
            {
                Vector4i cids = {contact_ids(PT[0]),
                                 contact_ids(PT[1]),
                                 contact_ids(PT[2]),
                                 contact_ids(PT[3])};
                Float    kt2  = PT_kappa(table, cids) * dt * dt;

                const auto& P  = Ps(PT[0]);
                const auto& T0 = Ps(PT[1]);
                const auto& T1 = Ps(PT[2]);
                const auto& T2 = Ps(PT[3]);

                Float thickness = PT_thickness(thicknesses(PT(0)),
                                               thicknesses(PT(1)),
                                               thicknesses(PT(2)),
                                               thicknesses(PT(3)));
                Float d_hat =
                    PT_d_hat(d_hats(PT(0)), d_hats(PT(1)), d_hats(PT(2)), d_hats(PT(3)));
                Vector4i flag = distance::point_triangle_distance_flag(P, T0, T1, T2);

                Vector12                G;
                Eigen::Map<Matrix12x12> H(s_H);
                Eigen::Map<Matrix12x12> HessD(s_work);
                PT_barrier_gradient_hessian_with_scratch(
                    G, H, HessD, s_work + 144, flag, kt2, d_hat, thickness, P, T0, T1, T2);
                DoubletVectorAssembler DVA{PT_Gs};
                DVA.segment<4>(i * 4).write(PT, G);
            }
            __syncwarp();

            warp_project_four_vertex_translation_free_psd(
                s_H, s_tmp, s_A, s_A2, s_V, s_V2, s_P, s_rot, s_part, lane);

            if(lane < static_cast<int>(SimplexNormalContact::PTHalfHessianSize))
            {
                TripletMatrixAssembler TMA{PT_Hs};
                TMA.half_block<4>(i * SimplexNormalContact::PTHalfHessianSize)
                    .write_slot_from_col_major(PT, s_H, lane);
            }
        }
        else if(idx < ee_end)
        {
            const int      i  = idx - pt_count;
            const Vector4i EE = EEs(i);
            if(lane == 0)
            {
                Vector4i cids = {contact_ids(EE[0]),
                                 contact_ids(EE[1]),
                                 contact_ids(EE[2]),
                                 contact_ids(EE[3])};
                Float    kt2  = EE_kappa(table, cids) * dt * dt;

                const auto& E0     = Ps(EE[0]);
                const auto& E1     = Ps(EE[1]);
                const auto& E2     = Ps(EE[2]);
                const auto& E3     = Ps(EE[3]);
                const auto& t0_Ea0 = rest_Ps(EE[0]);
                const auto& t0_Ea1 = rest_Ps(EE[1]);
                const auto& t0_Eb0 = rest_Ps(EE[2]);
                const auto& t0_Eb1 = rest_Ps(EE[3]);

                Float thickness = EE_thickness(thicknesses(EE(0)),
                                               thicknesses(EE(1)),
                                               thicknesses(EE(2)),
                                               thicknesses(EE(3)));
                Float d_hat =
                    EE_d_hat(d_hats(EE(0)), d_hats(EE(1)), d_hats(EE(2)), d_hats(EE(3)));
                Vector4i flag = distance::edge_edge_distance_flag(E0, E1, E2, E3);

                Vector12                G;
                Eigen::Map<Matrix12x12> H(s_H);
                Eigen::Map<Matrix12x12> HessD(s_work);
                mollified_EE_barrier_gradient_hessian_with_scratch(
                    G, H, HessD, s_work + 144, flag, kt2, d_hat, thickness, t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, E0, E1, E2, E3);
                DoubletVectorAssembler DVA{EE_Gs};
                DVA.segment<4>(i * 4).write(EE, G);
            }
            __syncwarp();

            warp_project_four_vertex_translation_free_psd(
                s_H, s_tmp, s_A, s_A2, s_V, s_V2, s_P, s_rot, s_part, lane);

            if(lane < static_cast<int>(SimplexNormalContact::EEHalfHessianSize))
            {
                TripletMatrixAssembler TMA{EE_Hs};
                TMA.half_block<4>(i * SimplexNormalContact::EEHalfHessianSize)
                    .write_slot_from_col_major(EE, s_H, lane);
            }
        }
        else if(idx < pe_end)
        {
            const int      i  = idx - ee_end;
            const Vector3i PE = PEs(i);
            if(lane == 0)
            {
                Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
                Float kt2 = PE_kappa(table, cids) * dt * dt;

                const auto& P  = Ps(PE[0]);
                const auto& E0 = Ps(PE[1]);
                const auto& E1 = Ps(PE[2]);

                Float thickness = PE_thickness(
                    thicknesses(PE(0)), thicknesses(PE(1)), thicknesses(PE(2)));
                Float d_hat = PE_d_hat(d_hats(PE(0)), d_hats(PE(1)), d_hats(PE(2)));
                Vector3i flag = distance::point_edge_distance_flag(P, E0, E1);

                Vector9               G;
                Eigen::Map<Matrix9x9> H(s_H);
                Eigen::Map<Matrix9x9> HessD(s_work);
                PE_barrier_gradient_hessian_with_scratch(
                    G, H, HessD, flag, kt2, d_hat, thickness, P, E0, E1);
                DoubletVectorAssembler DVA{PE_Gs};
                DVA.segment<3>(i * 3).write(PE, G);
            }
            __syncwarp();

            warp_project_three_vertex_translation_free_psd(
                s_H, s_tmp, s_A, s_A2, s_V, s_V2, s_P, s_rot, s_part, lane);

            if(lane < static_cast<int>(SimplexNormalContact::PEHalfHessianSize))
            {
                TripletMatrixAssembler TMA{PE_Hs};
                TMA.half_block<3>(i * SimplexNormalContact::PEHalfHessianSize)
                    .write_slot_from_col_major(PE, s_H, lane);
            }
        }
        else
        {
            const int      i  = idx - pe_end;
            const Vector2i PP = PPs(i);
            if(lane == 0)
            {
                Vector2i cids = {contact_ids(PP[0]), contact_ids(PP[1])};
                Float    kt2  = PP_kappa(table, cids) * dt * dt;

                const auto& P0 = Ps(PP[0]);
                const auto& P1 = Ps(PP[1]);

                Float thickness = PP_thickness(thicknesses(PP(0)), thicknesses(PP(1)));
                Float d_hat = PP_d_hat(d_hats(PP(0)), d_hats(PP(1)));

                Vector3   G0;
                Matrix3x3 M_psd;
                PP_barrier_gradient_hessian_psd_direct(G0, M_psd, kt2, d_hat, thickness, P0, P1);
                PP_Gs(i * 2 + 0).write(PP(0), G0);
                PP_Gs(i * 2 + 1).write(PP(1), -G0);

                const IndexT h_off = i * SimplexNormalContact::PPHalfHessianSize;
                const IndexT i0 = PP(0);
                const IndexT i1 = PP(1);
                PP_Hs(h_off + 0).write(i0, i0, M_psd);
                if(i0 <= i1)
                    PP_Hs(h_off + 1).write(i0, i1, -M_psd);
                else
                    PP_Hs(h_off + 1).write(i1, i0, -M_psd);
                PP_Hs(h_off + 2).write(i1, i1, M_psd);
            }
        }
    }

}  // namespace

class IPCSimplexNormalContact final : public SimplexNormalContact
{
  public:
    using SimplexNormalContact::SimplexNormalContact;

    virtual void do_build(BuildInfo& info) override
    {
        require<IPCPipelineFlag>();
    }

    // A trial energy is launched by the capacity of the pending active set
    // before the read-back of its counts.
    virtual bool do_report_prelaunch_energy_extent(GlobalContactManager::PrelaunchEnergyExtentInfo& info) override
    {
        const auto& pending = pending_active_set();
        if(!pending.PT_count)
            return false;
        info.pending_energy_count(pending.PTs.size() + pending.EEs.size()
                                  + pending.PEs.size() + pending.PPs.size());
        return true;
    }

    virtual void do_compute_energy(EnergyInfo& info) override
    {
        IPCSimplexNormalContactEnergyLaunchInfo launch_info{
            .contact_tabular     = info.contact_tabular(),
            .contact_element_ids = info.contact_element_ids(),
            .positions           = info.positions(),
            .rest_positions      = info.rest_positions(),
            .thicknesses         = info.thicknesses(),
            .d_hats              = info.d_hats(),
            .PTs                 = info.PTs(),
            .EEs                 = info.EEs(),
            .PEs                 = info.PEs(),
            .PPs                 = info.PPs(),
            .energies            = info.energies(),
            .dt                  = info.dt(),
            .stream              = info.stream()};
        if(info.prelaunch())
        {
            const auto& pending  = pending_active_set();
            launch_info.PTs      = pending.PTs;
            launch_info.EEs      = pending.EEs;
            launch_info.PEs      = pending.PEs;
            launch_info.PPs      = pending.PPs;
            launch_info.PT_count = pending.PT_count;
            launch_info.EE_count = pending.EE_count;
            launch_info.PE_count = pending.PE_count;
            launch_info.PP_count = pending.PP_count;
        }
        launch_ipc_simplex_normal_contact_energy(launch_info);
    }

    virtual SizeT do_report_assembly_blocks() override
    {
        const SizeT total = PTs().size() + EEs().size() + PEs().size() + PPs().size();
        if(use_warp_normal_contact_assembly(total))
            return total;
        return ipc_simplex_normal_contact_full_hessian_blocks(
            PTs().size(), EEs().size(), PEs().size(), PPs().size());
    }

    virtual void do_assemble(ContactInfo& info) override
    {
        launch_ipc_simplex_normal_contact_assembly(IPCSimplexNormalContactAssemblyLaunchInfo{
            .contact_tabular     = info.contact_tabular(),
            .contact_element_ids = info.contact_element_ids(),
            .positions           = info.positions(),
            .rest_positions      = info.rest_positions(),
            .thicknesses         = info.thicknesses(),
            .d_hats              = info.d_hats(),
            .PTs                 = info.PTs(),
            .EEs                 = info.EEs(),
            .PEs                 = info.PEs(),
            .PPs                 = info.PPs(),
            .PT_gradients        = info.PT_gradients(),
            .PT_hessians         = info.PT_hessians(),
            .EE_gradients        = info.EE_gradients(),
            .EE_hessians         = info.EE_hessians(),
            .PE_gradients        = info.PE_gradients(),
            .PE_hessians         = info.PE_hessians(),
            .PP_gradients        = info.PP_gradients(),
            .PP_hessians         = info.PP_hessians(),
            .dt                  = info.dt(),
            .gradient_only       = info.gradient_only(),
            .stream              = info.stream(),
            .project_hessian     = info.project_hessian()});
    }
};

void launch_ipc_simplex_normal_contact_assembly(const IPCSimplexNormalContactAssemblyLaunchInfo& info)
{
    using namespace cuda_tool;
    using namespace sym::codim_ipc_simplex_contact;

    constexpr SizeT IndexMax = static_cast<SizeT>(std::numeric_limits<IndexT>::max());
    UIPC_ASSERT(info.PTs.size() <= IndexMax && info.EEs.size() <= IndexMax
                    && info.PEs.size() <= IndexMax && info.PPs.size() <= IndexMax,
                "Simplex normal contact count exceeds the IndexT limit: PT={}, EE={}, PE={}, PP={}",
                info.PTs.size(),
                info.EEs.size(),
                info.PEs.size(),
                info.PPs.size());

    auto pt_count = static_cast<IndexT>(info.PTs.size());
    auto ee_count = static_cast<IndexT>(info.EEs.size());
    auto pe_count = static_cast<IndexT>(info.PEs.size());
    auto pp_count = static_cast<IndexT>(info.PPs.size());

    const std::uint64_t total_wide =
        static_cast<std::uint64_t>(pt_count) + static_cast<std::uint64_t>(ee_count)
        + static_cast<std::uint64_t>(pe_count) + static_cast<std::uint64_t>(pp_count);
    UIPC_ASSERT(total_wide <= static_cast<std::uint64_t>(IndexMax),
                "Simplex normal contact total {} exceeds the IndexT limit {}",
                total_wide,
                IndexMax);
    const auto total = static_cast<IndexT>(total_wide);

    constexpr int FullHessianBlockSize = IPCSimplexNormalContactFullHessianBlockSize;
    const auto padded_layout = make_contact_type_block_layout<FullHessianBlockSize>(
        pt_count, ee_count, pe_count, pp_count);

    if(total == 0)
        return;

    // Keep all contact types in one launch: rare PT/EE Hessians are
    // individually expensive, and splitting them serializes work that the
    // fused launch overlaps with the dominant PE population. Specialize
    // only the uniform gradient/Hessian branch.
    auto launch = [&]<bool GradientOnly, bool ProjectHessian>()
    {
        auto         k      = do_assemble_kernel<GradientOnly, ProjectHessian>;
        const IndexT pt_end = pt_count;
        const IndexT ee_offset = GradientOnly ? pt_count : padded_layout.ee_offset;
        const IndexT ee_end = ee_offset + ee_count;
        const IndexT pe_offset = GradientOnly ? ee_end : padded_layout.pe_offset;
        const IndexT pe_end = pe_offset + pe_count;
        const IndexT pp_offset = GradientOnly ? pe_end : padded_layout.pp_offset;
        const int launch_size = GradientOnly ? total : padded_layout.padded_total;
        const int block_size = GradientOnly ? cuda_tool::best_block_dim(k) : FullHessianBlockSize;
        const int grid_size = launch_size / block_size + (launch_size % block_size != 0);
        k<<<grid_size, block_size, 0, info.stream>>>(info.contact_tabular.viewer(),
                                                     info.contact_element_ids.viewer(),
                                                     info.positions.viewer(),
                                                     info.rest_positions.viewer(),
                                                     info.thicknesses.viewer(),
                                                     info.d_hats.viewer(),
                                                     info.dt,
                                                     info.PTs.viewer(),
                                                     info.PT_gradients.viewer(),
                                                     info.PT_hessians.viewer(),
                                                     info.EEs.viewer(),
                                                     info.EE_gradients.viewer(),
                                                     info.EE_hessians.viewer(),
                                                     info.PEs.viewer(),
                                                     info.PE_gradients.viewer(),
                                                     info.PE_hessians.viewer(),
                                                     info.PPs.viewer(),
                                                     info.PP_gradients.viewer(),
                                                     info.PP_hessians.viewer(),
                                                     pt_end,
                                                     ee_offset,
                                                     ee_end,
                                                     pe_offset,
                                                     pe_end,
                                                     pp_offset,
                                                     launch_size);
        CUDA_TOOL_CHECK(cudaGetLastError());
    };

    if(info.gradient_only)
        launch.operator()<true, true>();
    else if(info.project_hessian && use_warp_normal_contact_assembly(total))
    {
        do_assemble_warp_kernel<<<total, 32, 0, info.stream>>>(
            info.contact_tabular.viewer(),
            info.contact_element_ids.viewer(),
            info.positions.viewer(),
            info.rest_positions.viewer(),
            info.thicknesses.viewer(),
            info.d_hats.viewer(),
            info.dt,
            info.PTs.viewer(),
            info.PT_gradients.viewer(),
            info.PT_hessians.viewer(),
            info.EEs.viewer(),
            info.EE_gradients.viewer(),
            info.EE_hessians.viewer(),
            info.PEs.viewer(),
            info.PE_gradients.viewer(),
            info.PE_hessians.viewer(),
            info.PPs.viewer(),
            info.PP_gradients.viewer(),
            info.PP_hessians.viewer(),
            pt_count,
            ee_count,
            pe_count);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    else if(info.project_hessian)
    {
        const IndexT pt_end      = pt_count;
        const IndexT ee_offset   = padded_layout.ee_offset;
        const IndexT ee_end      = ee_offset + ee_count;
        const IndexT pe_offset   = padded_layout.pe_offset;
        const IndexT pe_end      = pe_offset + pe_count;
        const IndexT pp_offset   = padded_layout.pp_offset;
        const int    launch_size = padded_layout.padded_total;
        const int    grid_size   = launch_size / FullHessianBlockSize
                              + (launch_size % FullHessianBlockSize != 0);
        do_assemble_projected_kernel<<<grid_size, FullHessianBlockSize, 0, info.stream>>>(
            info.contact_tabular.viewer(),
            info.contact_element_ids.viewer(),
            info.positions.viewer(),
            info.rest_positions.viewer(),
            info.thicknesses.viewer(),
            info.d_hats.viewer(),
            info.dt,
            info.PTs.viewer(),
            info.PT_gradients.viewer(),
            info.PT_hessians.viewer(),
            info.EEs.viewer(),
            info.EE_gradients.viewer(),
            info.EE_hessians.viewer(),
            info.PEs.viewer(),
            info.PE_gradients.viewer(),
            info.PE_hessians.viewer(),
            info.PPs.viewer(),
            info.PP_gradients.viewer(),
            info.PP_hessians.viewer(),
            pt_end,
            ee_offset,
            ee_end,
            pe_offset,
            pe_end,
            pp_offset,
            launch_size);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }
    else
        launch.operator()<false, false>();
}

REGISTER_SIM_SYSTEM(IPCSimplexNormalContact);
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
class IPCSimplexNormalContactDiffParm final : public SimplexNormalContactDiffParm
{
  public:
    using SimplexNormalContactDiffParm::SimplexNormalContactDiffParm;

    // Inherited via SimplexNormalContactDiffParm
    void do_build(BuildInfo& info) override {}

    void do_init(InitInfo&) override {}

    void do_assemble(DiffParmInfo& info) override
    {
        using namespace cuda_tool;
        namespace CIC  = sym::codim_ipc_contact;
        namespace CISC = sym::codim_ipc_simplex_contact;

        auto PT_count = info.friction_PTs().size();
        if(PT_count)
        {
            {
                const int task_count = static_cast<int>(PT_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexNormalContact_diff_k0_kernel<
                        std::decay_t<decltype(info.PT_pGpP().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
                        std::decay_t<decltype(info.diff_contact_tabular().viewer())>,
                        std::decay_t<decltype(info.contact_element_ids().viewer())>,
                        std::decay_t<decltype(info.friction_PTs().viewer())>,
                        std::decay_t<decltype(info.positions().viewer())>,
                        std::decay_t<decltype(info.prev_positions().viewer())>,
                        std::decay_t<decltype(info.thicknesses().viewer())>,
                        std::decay_t<decltype(info.eps_velocity())>,
                        std::decay_t<decltype(info.d_hats())>,
                        std::decay_t<decltype(info.dt())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        info.PT_pGpP().viewer(),
                        info.contact_tabular().viewer(),
                        info.diff_contact_tabular().viewer(),
                        info.contact_element_ids().viewer(),
                        info.friction_PTs().viewer(),
                        info.positions().viewer(),
                        info.prev_positions().viewer(),
                        info.thicknesses().viewer(),
                        info.eps_velocity(),
                        info.d_hats(),
                        info.dt());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }

        auto EE_count = info.friction_EEs().size();
        if(EE_count)
        {
            {
                const int task_count = static_cast<int>(EE_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexNormalContact_diff_k1_kernel<
                        std::decay_t<decltype(info.EE_pGpP().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
                        std::decay_t<decltype(info.diff_contact_tabular().viewer())>,
                        std::decay_t<decltype(info.contact_element_ids().viewer())>,
                        std::decay_t<decltype(info.friction_EEs().viewer())>,
                        std::decay_t<decltype(info.positions().viewer())>,
                        std::decay_t<decltype(info.prev_positions().viewer())>,
                        std::decay_t<decltype(info.rest_positions().viewer())>,
                        std::decay_t<decltype(info.thicknesses().viewer())>,
                        std::decay_t<decltype(info.eps_velocity())>,
                        std::decay_t<decltype(info.d_hats())>,
                        std::decay_t<decltype(info.dt())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        info.EE_pGpP().viewer(),
                        info.contact_tabular().viewer(),
                        info.diff_contact_tabular().viewer(),
                        info.contact_element_ids().viewer(),
                        info.friction_EEs().viewer(),
                        info.positions().viewer(),
                        info.prev_positions().viewer(),
                        info.rest_positions().viewer(),
                        info.thicknesses().viewer(),
                        info.eps_velocity(),
                        info.d_hats(),
                        info.dt());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }

        auto PE_count = info.friction_PEs().size();
        if(PE_count)
        {
            {
                const int task_count = static_cast<int>(PE_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexNormalContact_diff_k2_kernel<
                        std::decay_t<decltype(info.PE_pGpP().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
                        std::decay_t<decltype(info.diff_contact_tabular().viewer())>,
                        std::decay_t<decltype(info.contact_element_ids().viewer())>,
                        std::decay_t<decltype(info.friction_PEs().viewer())>,
                        std::decay_t<decltype(info.positions().viewer())>,
                        std::decay_t<decltype(info.prev_positions().viewer())>,
                        std::decay_t<decltype(info.thicknesses().viewer())>,
                        std::decay_t<decltype(info.eps_velocity())>,
                        std::decay_t<decltype(info.d_hats())>,
                        std::decay_t<decltype(info.dt())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        info.PE_pGpP().viewer(),
                        info.contact_tabular().viewer(),
                        info.diff_contact_tabular().viewer(),
                        info.contact_element_ids().viewer(),
                        info.friction_PEs().viewer(),
                        info.positions().viewer(),
                        info.prev_positions().viewer(),
                        info.thicknesses().viewer(),
                        info.eps_velocity(),
                        info.d_hats(),
                        info.dt());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }

        auto PP_count = info.friction_PPs().size();
        if(PP_count)
        {
            {
                const int task_count = static_cast<int>(PP_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexNormalContact_diff_k3_kernel<
                        std::decay_t<decltype(info.PP_pGpP().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
                        std::decay_t<decltype(info.diff_contact_tabular().viewer())>,
                        std::decay_t<decltype(info.contact_element_ids().viewer())>,
                        std::decay_t<decltype(info.friction_PPs().viewer())>,
                        std::decay_t<decltype(info.positions().viewer())>,
                        std::decay_t<decltype(info.prev_positions().viewer())>,
                        std::decay_t<decltype(info.thicknesses().viewer())>,
                        std::decay_t<decltype(info.eps_velocity())>,
                        std::decay_t<decltype(info.d_hats())>,
                        std::decay_t<decltype(info.dt())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        info.PP_pGpP().viewer(),
                        info.contact_tabular().viewer(),
                        info.diff_contact_tabular().viewer(),
                        info.contact_element_ids().viewer(),
                        info.friction_PPs().viewer(),
                        info.positions().viewer(),
                        info.prev_positions().viewer(),
                        info.thicknesses().viewer(),
                        info.eps_velocity(),
                        info.d_hats(),
                        info.dt());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }
    }
};

REGISTER_SIM_SYSTEM(IPCSimplexNormalContactDiffParm);
}  // namespace uipc::backend::cuda
