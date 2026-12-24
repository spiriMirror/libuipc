/*
 * NVIDIA contributions: contact-type dispatch/grouping, optimized Hessian
 * assembly and fused friction-energy launch integration; assembly and energy
 * launches on the provided streams and the per-frame cache of the lagged
 * friction quantities.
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

#include <contact_system/contact_parameter_records.h>
#include <contact_system/simplex_frictional_contact_diff_dof.h>
#include <contact_system/simplex_frictional_contact_diff_parm.h>
#include <contact_system/contact_models/codim_ipc_simplex_diff_friction_function.h>
#include <contact_system/simplex_frictional_contact.h>
#include <contact_system/contact_models/codim_ipc_simplex_frictional_contact_function.h>
#include <contact_system/contact_models/ipc_simplex_frictional_contact_energy.h>
#include <contact_system/contact_models/ipc_simplex_frictional_contact_assembly.h>
#include <utils/codim_thickness.h>
#include <utils/fixed_bank_soa_evd.h>
#include <utils/contact_type_block_layout.h>
#include <kernel_cout.h>
#include <utils/matrix_assembler.h>
#include <utils/primitive_d_hat.h>
#include <pipeline/ipc_pipeline_flag.h>
#include <cuda_tool/cub.h>


namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;
    namespace DF  = sym::codim_ipc_diff_friction;
    namespace CIC = sym::codim_ipc_contact;
    using namespace sym::codim_ipc_contact;
    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9>
    __global__ void IpcSimplexFrictionalContact_diff_k0_kernel(int      count,
                                                               Capture0 H,
                                                               Capture1 table,
                                                               Capture2 contact_ids,
                                                               Capture3 PTs,
                                                               Capture4 Ps,
                                                               Capture5 prev_Ps,
                                                               Capture6 thicknesses,
                                                               Capture7 eps_v,
                                                               Capture8 d_hats,
                                                               Capture9 dt)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= count)
            return;

        const Vector4i& PT = PTs(i);
        const Float     d_hat =
            PT_d_hat(d_hats(PT(0)), d_hats(PT(1)), d_hats(PT(2)), d_hats(PT(3)));

        Vector4i cids = {contact_ids(PT[0]),
                         contact_ids(PT[1]),
                         contact_ids(PT[2]),
                         contact_ids(PT[3])};

        auto coeff = PT_contact_coeff(table, cids);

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

        Matrix12x12 pGpXn = DF::PT_pGpXn(kappa, mu, eps_vh, d_hat, thickness, X, Xn);

        pGpXn *= dt2;

        TripletMatrixAssembler TMA{H};
        TMA.template block<4, 4>(i * 4 * 4).write(PT, pGpXn);

        // cout << "PT:pGpXn:\n" << pGpXn << "\n";
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10>
    __global__ void IpcSimplexFrictionalContact_diff_k1_kernel(int      count,
                                                               Capture0 H,
                                                               Capture1 table,
                                                               Capture2 contact_ids,
                                                               Capture3 EEs,
                                                               Capture4 Ps,
                                                               Capture5 prev_Ps,
                                                               Capture6 rest_Ps,
                                                               Capture7 eps_v,
                                                               Capture8 thicknesses,
                                                               Capture9  d_hats,
                                                               Capture10 dt)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= count)
            return;

        const Vector4i& EE = EEs(i);
        const Float     d_hat =
            EE_d_hat(d_hats(EE(0)), d_hats(EE(1)), d_hats(EE(2)), d_hats(EE(3)));

        Vector4i cids = {contact_ids(EE[0]),
                         contact_ids(EE[1]),
                         contact_ids(EE[2]),
                         contact_ids(EE[3])};

        auto coeff = EE_contact_coeff(table, cids);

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

        Float eps_x;
        distance::edge_edge_mollifier_threshold<Float>(
            rest_Ps(EE[0]), rest_Ps(EE[1]), rest_Ps(EE[2]), rest_Ps(EE[3]), Float{1e-3}, eps_x);

        Matrix12x12 pGpXn;
        if(distance::need_mollify<Float>(Xn.template segment<3>(0),
                                         Xn.template segment<3>(3),
                                         Xn.template segment<3>(6),
                                         Xn.template segment<3>(9),
                                         eps_x))
        {
            pGpXn.setZero();
        }
        else
        {
            pGpXn = DF::EE_pGpXn(kappa, mu, eps_v * dt, d_hat, thickness, X, Xn);

            // pGpXn.setZero();
        }

        pGpXn *= dt * dt;

        TripletMatrixAssembler TMA{H};
        TMA.template block<4, 4>(i * 4 * 4).write(EE, pGpXn);

        // cout << "EE:pGpXn:\n" << pGpXn << "\n";
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9>
    __global__ void IpcSimplexFrictionalContact_diff_k2_kernel(int      count,
                                                               Capture0 H,
                                                               Capture1 table,
                                                               Capture2 contact_ids,
                                                               Capture3 PEs,
                                                               Capture4 Ps,
                                                               Capture5 prev_Ps,
                                                               Capture6 thicknesses,
                                                               Capture7 eps_v,
                                                               Capture8 d_hats,
                                                               Capture9 dt)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= count)
            return;

        const Vector3i& PE = PEs(i);
        const Float d_hat = PE_d_hat(d_hats(PE(0)), d_hats(PE(1)), d_hats(PE(2)));

        Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};

        auto coeff = PE_contact_coeff(table, cids);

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

        Float dt2    = dt * dt;
        Float eps_vh = eps_v * dt;

        Matrix9x9 pGpXn = DF::PE_pGpXn(kappa, mu, eps_vh, d_hat, thickness, X, Xn);

        pGpXn *= dt2;


        TripletMatrixAssembler TMA{H};
        TMA.template block<3, 3>(i * 3 * 3).write(PE, pGpXn);


        // cout << "PE:pGpXn:\n" << pGpXn << "\n";
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9>
    __global__ void IpcSimplexFrictionalContact_diff_k3_kernel(int      count,
                                                               Capture0 H,
                                                               Capture1 table,
                                                               Capture2 contact_ids,
                                                               Capture3 PPs,
                                                               Capture4 Ps,
                                                               Capture5 prev_Ps,
                                                               Capture6 thicknesses,
                                                               Capture7 eps_v,
                                                               Capture8 d_hats,
                                                               Capture9 dt)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= count)
            return;

        const Vector2i& PP    = PPs(i);
        const Float     d_hat = PP_d_hat(d_hats(PP(0)), d_hats(PP(1)));

        Vector2i cids = {contact_ids(PP[0]), contact_ids(PP[1])};

        auto coeff = PP_contact_coeff(table, cids);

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

        Matrix6x6 pGpXn = DF::PP_pGpXn(kappa, mu, eps_v * dt, d_hat, thickness, X, Xn);

        pGpXn *= dt2;

        TripletMatrixAssembler TMA{H};
        TMA.template block<2, 2>(i * 2 * 2).write(PP, pGpXn);

        // cout << "PP:pGpXn:\n" << pGpXn << "\n";
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10>
    __global__ void IpcSimplexFrictionalContact_diff_k4_kernel(int      count,
                                                               Capture0 pGpPs,
                                                               Capture1 table,
                                                               Capture2 diff_table,
                                                               Capture3 contact_ids,
                                                               Capture4 PTs,
                                                               Capture5 Ps,
                                                               Capture6 prev_Ps,
                                                               Capture7 thicknesses,
                                                               Capture8  eps_v,
                                                               Capture9  d_hats,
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
        Vector12 pGpmu;


        //DF::PT_friction_pGpkappa_pGpmu(
        //    pGpkappa, pGpmu, kappa, mu, X, Xn, d_hat, thickness, eps_vh);

        namespace CIC = sym::codim_ipc_contact;
        Eigen::Matrix<Float, 2, 12> T;
        sym::codim_ipc_diff_friction::PT::TR(T, Xn);

        Vector12 dX  = X - Xn;
        Vector2  tau = T * dX;

        Float D;
        distance::point_triangle_distance2<Float>(Xn.template segment<3>(0),
                                                  Xn.template segment<3>(3),
                                                  Xn.template segment<3>(6),
                                                  Xn.template segment<3>(9),
                                                  D);

        Vector2 pGpkappa2, pGpmu2;
        CIC::d_friction_gradient_d_kappa_mu(
            pGpkappa2, pGpmu2, kappa, mu, tau, eps_vh, d_hat, thickness, D);


        pGpkappa = pGpkappa2.transpose() * T;
        pGpmu    = pGpmu2.transpose() * T;

        pGpkappa *= dt2;
        pGpmu *= dt2;


        diff_contact::write_averaged_parameters<1, 4>(
            I, count, pGpPs, diff_table, cids, PT, pGpkappa, pGpmu);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10, typename Capture11>
    __global__ void IpcSimplexFrictionalContact_diff_k5_kernel(int      count,
                                                               Capture0 pGpPs,
                                                               Capture1 table,
                                                               Capture2 diff_table,
                                                               Capture3 contact_ids,
                                                               Capture4 EEs,
                                                               Capture5 Ps,
                                                               Capture6 prev_Ps,
                                                               Capture7 rest_Ps,
                                                               Capture8 thicknesses,
                                                               Capture9  eps_v,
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

        Float eps_x;

        distance::edge_edge_mollifier_threshold<Float>(
            rest_Ps(EE[0]), rest_Ps(EE[1]), rest_Ps(EE[2]), rest_Ps(EE[3]), Float{1e-3}, eps_x);

        Vector12 pGpkappa;
        Vector12 pGpmu;

        if(distance::need_mollify<Float>(Xn.template segment<3>(0),
                                         Xn.template segment<3>(3),
                                         Xn.template segment<3>(6),
                                         Xn.template segment<3>(9),
                                         eps_x))
        {
            pGpkappa.setZero();
            pGpmu.setZero();
        }
        else
        {
            Float eps_vh = eps_v * dt;

            DF::EE_friction_pGpkappa_pGpmu(
                pGpkappa, pGpmu, kappa, mu, X, Xn, d_hat, thickness, eps_vh);

            auto dt2 = dt * dt;

            pGpkappa *= dt2;
            pGpmu *= dt2;
        }

        diff_contact::write_averaged_parameters<2, 4>(
            I, count, pGpPs, diff_table, cids, EE, pGpkappa, pGpmu);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10>
    __global__ void IpcSimplexFrictionalContact_diff_k6_kernel(int      count,
                                                               Capture0 pGpPs,
                                                               Capture1 table,
                                                               Capture2 diff_table,
                                                               Capture3 contact_ids,
                                                               Capture4 PEs,
                                                               Capture5 Ps,
                                                               Capture6 prev_Ps,
                                                               Capture7 thicknesses,
                                                               Capture8  eps_v,
                                                               Capture9  d_hats,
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

        Float dt2    = dt * dt;
        Float eps_vh = eps_v * dt;

        Vector9 pGpkappa;
        Vector9 pGpmu;

        DF::PE_friction_pGpkappa_pGpmu(pGpkappa, pGpmu, kappa, mu, X, Xn, d_hat, thickness, eps_vh);

        pGpkappa *= dt2;
        pGpmu *= dt2;

        diff_contact::write_averaged_parameters<1, 3>(
            I, count, pGpPs, diff_table, cids, PE, pGpkappa, pGpmu);
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10>
    __global__ void IpcSimplexFrictionalContact_diff_k7_kernel(int      count,
                                                               Capture0 pGpPs,
                                                               Capture1 table,
                                                               Capture2 diff_table,
                                                               Capture3 contact_ids,
                                                               Capture4 PPs,
                                                               Capture5 Ps,
                                                               Capture6 prev_Ps,
                                                               Capture7 thicknesses,
                                                               Capture8  eps_v,
                                                               Capture9  d_hats,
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
        Vector6 pGpmu;

        DF::PP_friction_pGpkappa_pGpmu(pGpkappa, pGpmu, kappa, mu, X, Xn, d_hat, thickness, eps_vh);

        pGpkappa *= dt2;
        pGpmu *= dt2;

        diff_contact::write_averaged_parameters<1, 2>(
            I, count, pGpPs, diff_table, cids, PP, pGpkappa, pGpmu);
    }

}  // namespace

namespace
{
    // Simplex friction Jacobian has exact Kronecker structure J = w^T (x) basis^T,
    // so G_a = w[a] * (basis * G2) and H_{a,b} = (w[a]*w[b]) * (basis * H2x2 * basis^T).
    // Since unscaled H2x2 is PSD, the lifted Hessian is already PSD for finite mu*f > 0
    // and its exact PSD projection is identically zero otherwise, needing zero shared
    // memory and zero full-size EVD.
    template <bool GradientOnly, int K>
    inline __device__ void assemble_kronecker_friction(
        const Eigen::Vector<IndexT, K>& indices,
        const Float (&w)[K],
        const Matrix<Float, 3, 2>&             basis,
        const Vector2&                         tan_rel_dx,
        Float                                  mu,
        Float                                  f,
        Float                                  eps_vh,
        bool                                   mollified,
        cuda_tool::DoubletVectorView<Float, 3> Gs,
        IndexT                                 g_offset,
        cuda_tool::TripletMatrixView<Float, 3> Hs,
        IndexT                                 h_offset)
    {
        using namespace sym::codim_ipc_contact;
        Vector3 g3 = Vector3::Zero();
        if(!mollified)
        {
            Vector2 G2;
            friction_gradient(G2, mu, f, eps_vh, tan_rel_dx);
            g3 = basis * G2;
        }
#pragma unroll
        for(int a = 0; a < K; ++a)
            Gs(g_offset + a).write(indices(a), w[a] * g3);

        if constexpr(!GradientOnly)
        {
            Matrix3x3   M            = Matrix3x3::Zero();
            const Float signed_scale = mu * f;
            if(!mollified && isfinite(signed_scale) && signed_scale > Float(0))
            {
                Matrix2x2 H2x2;
                friction_hessian(H2x2, mu, f, eps_vh, tan_rel_dx);
                M = basis * H2x2 * basis.transpose();
            }
            IndexT off = h_offset;
#pragma unroll
            for(int a = 0; a < K; ++a)
            {
#pragma unroll
                for(int b = a; b < K; ++b)
                {
                    const IndexT L = indices(a) <= indices(b) ? indices(a) : indices(b);
                    const IndexT R = indices(a) <= indices(b) ? indices(b) : indices(a);
                    Hs(off++).write(L, R, (w[a] * w[b]) * M);
                }
            }
        }
    }

    template <bool GradientOnly>
    __global__ void do_assemble_kernel(cuda_tool::CDense2D<ContactCoeff> table,
                                       cuda_tool::CBufferView<IndexT> contact_ids,
                                       cuda_tool::CBufferView<Vector3> Ps,
                                       cuda_tool::CBufferView<Vector3> prev_Ps,
                                       cuda_tool::CBufferView<IPCSimplexFrictionLagged> lagged,
                                       Float                            eps_v,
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
                                       IndexT ee_offset,
                                       IndexT pe_offset,
                                       IndexT pp_offset,
                                       int    n)
    {
        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= n)
            return;

        using namespace sym::codim_ipc_contact;
        const Float eps_vh = eps_v * dt;

        if(idx < ee_offset)
        {
            // PT friction
            int         i     = idx;
            const auto& PT    = PTs(i);
            Vector4i    cids  = {contact_ids(PT[0]),
                                 contact_ids(PT[1]),
                                 contact_ids(PT[2]),
                                 contact_ids(PT[3])};
            auto        coeff = PT_contact_coeff(table, cids);
            Float       mu    = coeff.mu;

            const auto& prev_P  = prev_Ps(PT[0]);
            const auto& prev_T0 = prev_Ps(PT[1]);
            const auto& prev_T1 = prev_Ps(PT[2]);
            const auto& prev_T2 = prev_Ps(PT[3]);
            const auto& P       = Ps(PT[0]);
            const auto& T0      = Ps(PT[1]);
            const auto& T1      = Ps(PT[2]);
            const auto& T2      = Ps(PT[3]);

            const FrictionLagged& L = lagged(idx);
            Float                 f;
            Vector2               beta;
            Matrix<Float, 3, 2>   basis;
            unpack_friction_lagged(L, f, beta, basis);
            Vector2 tan_rel_dx;
            PT_friction_tan_rel_dx(
                tan_rel_dx, basis, beta, prev_P, prev_T0, prev_T1, prev_T2, P, T0, T1, T2);
            const Float w[4] = {Float(1), Float(-1) + beta[0] + beta[1], -beta[0], -beta[1]};
            assemble_kronecker_friction<GradientOnly, 4>(
                PT, w, basis, tan_rel_dx, mu, f, eps_vh, false, PT_Gs, i * 4, PT_Hs, i * SimplexFrictionalContact::PTHalfHessianSize);
        }
        else if(idx < pe_offset)
        {
            // EE friction
            int         i     = idx - ee_offset;
            const auto& EE    = EEs(i);
            Vector4i    cids  = {contact_ids(EE[0]),
                                 contact_ids(EE[1]),
                                 contact_ids(EE[2]),
                                 contact_ids(EE[3])};
            auto        coeff = EE_contact_coeff(table, cids);
            Float       mu    = coeff.mu;

            const Vector3& prev_Ea0 = prev_Ps(EE[0]);
            const Vector3& prev_Ea1 = prev_Ps(EE[1]);
            const Vector3& prev_Eb0 = prev_Ps(EE[2]);
            const Vector3& prev_Eb1 = prev_Ps(EE[3]);
            const Vector3& Ea0      = Ps(EE[0]);
            const Vector3& Ea1      = Ps(EE[1]);
            const Vector3& Eb0      = Ps(EE[2]);
            const Vector3& Eb1      = Ps(EE[3]);

            const FrictionLagged& L          = lagged(idx);
            const bool            mollified  = friction_lagged_mollified(L);
            Float                 f          = Float(0);
            Vector2               gamma      = Vector2::Zero();
            Matrix<Float, 3, 2>   basis      = Matrix<Float, 3, 2>::Zero();
            Vector2               tan_rel_dx = Vector2::Zero();
            if(!mollified)
            {
                unpack_friction_lagged(L, f, gamma, basis);
                EE_friction_tan_rel_dx(
                    tan_rel_dx, basis, gamma, prev_Ea0, prev_Ea1, prev_Eb0, prev_Eb1, Ea0, Ea1, Eb0, Eb1);
            }
            const Float w[4] = {Float(1) - gamma[0], gamma[0], gamma[1] - Float(1), -gamma[1]};
            assemble_kronecker_friction<GradientOnly, 4>(
                EE, w, basis, tan_rel_dx, mu, f, eps_vh, mollified, EE_Gs, i * 4, EE_Hs, i * SimplexFrictionalContact::EEHalfHessianSize);
        }
        else if(idx < pp_offset)
        {
            // PE friction
            int         i  = idx - pe_offset;
            const auto& PE = PEs(i);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            auto  coeff = PE_contact_coeff(table, cids);
            Float mu    = coeff.mu;

            const Vector3& prev_P  = prev_Ps(PE[0]);
            const Vector3& prev_E0 = prev_Ps(PE[1]);
            const Vector3& prev_E1 = prev_Ps(PE[2]);
            const Vector3& P       = Ps(PE[0]);
            const Vector3& E0      = Ps(PE[1]);
            const Vector3& E1      = Ps(PE[2]);

            const FrictionLagged& L = lagged(idx);
            Float                 f;
            Vector2               w_lag;
            Matrix<Float, 3, 2>   basis;
            unpack_friction_lagged(L, f, w_lag, basis);
            const Float eta = w_lag[0];
            Vector2     tan_rel_dx;
            PE_friction_tan_rel_dx(tan_rel_dx, basis, eta, prev_P, prev_E0, prev_E1, P, E0, E1);
            const Float w[3] = {Float(1), eta - Float(1), -eta};
            assemble_kronecker_friction<GradientOnly, 3>(
                PE, w, basis, tan_rel_dx, mu, f, eps_vh, false, PE_Gs, i * 3, PE_Hs, i * SimplexFrictionalContact::PEHalfHessianSize);
        }
        else
        {
            // PP friction
            int         i     = idx - pp_offset;
            const auto& PP    = PPs(i);
            Vector2i    cids  = {contact_ids(PP[0]), contact_ids(PP[1])};
            auto        coeff = PP_contact_coeff(table, cids);
            Float       mu    = coeff.mu;

            const Vector3& prev_P0 = prev_Ps(PP[0]);
            const Vector3& prev_P1 = prev_Ps(PP[1]);
            const Vector3& P0      = Ps(PP[0]);
            const Vector3& P1      = Ps(PP[1]);

            const FrictionLagged& L = lagged(idx);
            Float                 f;
            Vector2               w_lag;
            Matrix<Float, 3, 2>   basis;
            unpack_friction_lagged(L, f, w_lag, basis);
            Vector2 tan_rel_dx;
            PP_friction_tan_rel_dx(tan_rel_dx, basis, prev_P0, prev_P1, P0, P1);
            const Float w[2] = {Float(1), Float(-1)};
            assemble_kronecker_friction<GradientOnly, 2>(
                PP, w, basis, tan_rel_dx, mu, f, eps_vh, false, PP_Gs, i * 2, PP_Hs, i * SimplexFrictionalContact::PPHalfHessianSize);
        }
    }

    template <bool GradientOnly, int K>
    inline __device__ void assemble_kronecker_al_friction(
        const Eigen::Vector<IndexT, K>& indices,
        const Float (&w)[K],
        const Matrix<Float, 3, 2>&             basis,
        const Vector2&                         tan_rel_dx,
        Float                                  r,
        Float                                  rho,
        const Vector2&                         lambda_t,
        bool                                   mollified,
        cuda_tool::DoubletVectorView<Float, 3> Gs,
        IndexT                                 g_offset,
        cuda_tool::TripletMatrixView<Float, 3> Hs,
        IndexT                                 h_offset)
    {
        using namespace sym::codim_ipc_contact;
        Vector3 g3 = Vector3::Zero();
        if(!mollified && isfinite(r) && r > Float(0) && isfinite(rho) && rho > Float(0))
        {
            Vector2 G2;
            al_friction_gradient(G2, r, rho, lambda_t, tan_rel_dx);
            g3 = basis * G2;
        }
#pragma unroll
        for(int a = 0; a < K; ++a)
            Gs(g_offset + a).write(indices(a), w[a] * g3);

        if constexpr(!GradientOnly)
        {
            Matrix3x3 M = Matrix3x3::Zero();
            if(!mollified && isfinite(r) && r > Float(0) && isfinite(rho) && rho > Float(0))
            {
                Matrix2x2 H2x2;
                al_friction_hessian(H2x2, r, rho, lambda_t, tan_rel_dx);
                M = basis * H2x2 * basis.transpose();
            }
            IndexT off = h_offset;
#pragma unroll
            for(int a = 0; a < K; ++a)
            {
#pragma unroll
                for(int b = a; b < K; ++b)
                {
                    const IndexT L = indices(a) <= indices(b) ? indices(a) : indices(b);
                    const IndexT R = indices(a) <= indices(b) ? indices(b) : indices(a);
                    Hs(off++).write(L, R, (w[a] * w[b]) * M);
                }
            }
        }
    }

    template <bool GradientOnly>
    __global__ void do_assemble_al_kernel(
        cuda_tool::CDense2D<ContactCoeff>                table,
        cuda_tool::CBufferView<IndexT>                   contact_ids,
        cuda_tool::CBufferView<Vector3>                  Ps,
        cuda_tool::CBufferView<Vector3>                  prev_Ps,
        cuda_tool::CBufferView<IPCSimplexFrictionLagged> lagged,
        cuda_tool::CBufferView<Vector4>                  al_states,
        cuda_tool::CBufferView<Vector4i>                 PTs,
        cuda_tool::DoubletVectorView<Float, 3>           PT_Gs,
        cuda_tool::TripletMatrixView<Float, 3>           PT_Hs,
        cuda_tool::CBufferView<Vector4i>                 EEs,
        cuda_tool::DoubletVectorView<Float, 3>           EE_Gs,
        cuda_tool::TripletMatrixView<Float, 3>           EE_Hs,
        cuda_tool::CBufferView<Vector3i>                 PEs,
        cuda_tool::DoubletVectorView<Float, 3>           PE_Gs,
        cuda_tool::TripletMatrixView<Float, 3>           PE_Hs,
        cuda_tool::CBufferView<Vector2i>                 PPs,
        cuda_tool::DoubletVectorView<Float, 3>           PP_Gs,
        cuda_tool::TripletMatrixView<Float, 3>           PP_Hs,
        IndexT                                           ee_offset,
        IndexT                                           pe_offset,
        IndexT                                           pp_offset,
        int                                              n)
    {
        int idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= n)
            return;

        using namespace sym::codim_ipc_contact;
        const Vector4 st  = al_states(idx);
        const Vector2 lam = st.template head<2>();
        const Float   rho = st[2];

        if(idx < ee_offset)
        {
            int         i    = idx;
            const auto& PT   = PTs(i);
            Vector4i    cids = {contact_ids(PT[0]),
                                contact_ids(PT[1]),
                                contact_ids(PT[2]),
                                contact_ids(PT[3])};
            const Float mu   = PT_contact_coeff(table, cids).mu;

            const FrictionLagged& L = lagged(idx);
            Float                 f;
            Vector2               beta;
            Matrix<Float, 3, 2>   basis;
            unpack_friction_lagged(L, f, beta, basis);
            Vector2 tan_rel_dx;
            PT_friction_tan_rel_dx(tan_rel_dx,
                                   basis,
                                   beta,
                                   prev_Ps(PT[0]),
                                   prev_Ps(PT[1]),
                                   prev_Ps(PT[2]),
                                   prev_Ps(PT[3]),
                                   Ps(PT[0]),
                                   Ps(PT[1]),
                                   Ps(PT[2]),
                                   Ps(PT[3]));
            const Float w[4] = {Float(1), Float(-1) + beta[0] + beta[1], -beta[0], -beta[1]};
            assemble_kronecker_al_friction<GradientOnly, 4>(
                PT, w, basis, tan_rel_dx, mu * f, rho, lam, false, PT_Gs, i * 4, PT_Hs, i * SimplexFrictionalContact::PTHalfHessianSize);
        }
        else if(idx < pe_offset)
        {
            int         i    = idx - ee_offset;
            const auto& EE   = EEs(i);
            Vector4i    cids = {contact_ids(EE[0]),
                                contact_ids(EE[1]),
                                contact_ids(EE[2]),
                                contact_ids(EE[3])};
            const Float mu   = EE_contact_coeff(table, cids).mu;

            const FrictionLagged& L          = lagged(idx);
            const bool            mollified  = friction_lagged_mollified(L);
            Float                 f          = Float(0);
            Vector2               gamma      = Vector2::Zero();
            Matrix<Float, 3, 2>   basis      = Matrix<Float, 3, 2>::Zero();
            Vector2               tan_rel_dx = Vector2::Zero();
            if(!mollified)
            {
                unpack_friction_lagged(L, f, gamma, basis);
                EE_friction_tan_rel_dx(tan_rel_dx,
                                       basis,
                                       gamma,
                                       prev_Ps(EE[0]),
                                       prev_Ps(EE[1]),
                                       prev_Ps(EE[2]),
                                       prev_Ps(EE[3]),
                                       Ps(EE[0]),
                                       Ps(EE[1]),
                                       Ps(EE[2]),
                                       Ps(EE[3]));
            }
            const Float w[4] = {Float(1) - gamma[0], gamma[0], gamma[1] - Float(1), -gamma[1]};
            assemble_kronecker_al_friction<GradientOnly, 4>(
                EE, w, basis, tan_rel_dx, mu * f, rho, lam, mollified, EE_Gs, i * 4, EE_Hs, i * SimplexFrictionalContact::EEHalfHessianSize);
        }
        else if(idx < pp_offset)
        {
            int         i  = idx - pe_offset;
            const auto& PE = PEs(i);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            const Float mu = PE_contact_coeff(table, cids).mu;

            const FrictionLagged& L = lagged(idx);
            Float                 f;
            Vector2               w_lag;
            Matrix<Float, 3, 2>   basis;
            unpack_friction_lagged(L, f, w_lag, basis);
            const Float eta = w_lag[0];
            Vector2     tan_rel_dx;
            PE_friction_tan_rel_dx(tan_rel_dx,
                                   basis,
                                   eta,
                                   prev_Ps(PE[0]),
                                   prev_Ps(PE[1]),
                                   prev_Ps(PE[2]),
                                   Ps(PE[0]),
                                   Ps(PE[1]),
                                   Ps(PE[2]));
            const Float w[3] = {Float(1), eta - Float(1), -eta};
            assemble_kronecker_al_friction<GradientOnly, 3>(
                PE, w, basis, tan_rel_dx, mu * f, rho, lam, false, PE_Gs, i * 3, PE_Hs, i * SimplexFrictionalContact::PEHalfHessianSize);
        }
        else
        {
            int         i    = idx - pp_offset;
            const auto& PP   = PPs(i);
            Vector2i    cids = {contact_ids(PP[0]), contact_ids(PP[1])};
            const Float mu   = PP_contact_coeff(table, cids).mu;

            const FrictionLagged& L = lagged(idx);
            Float                 f;
            Vector2               w_lag;
            Matrix<Float, 3, 2>   basis;
            unpack_friction_lagged(L, f, w_lag, basis);
            Vector2 tan_rel_dx;
            PP_friction_tan_rel_dx(
                tan_rel_dx, basis, prev_Ps(PP[0]), prev_Ps(PP[1]), Ps(PP[0]), Ps(PP[1]));
            const Float w[2] = {Float(1), Float(-1)};
            assemble_kronecker_al_friction<GradientOnly, 2>(
                PP, w, basis, tan_rel_dx, mu * f, rho, lam, false, PP_Gs, i * 2, PP_Hs, i * SimplexFrictionalContact::PPHalfHessianSize);
        }
    }

}  // namespace

void launch_ipc_simplex_frictional_contact_assembly(const IPCSimplexFrictionalContactAssemblyLaunchInfo& info)
{
    const auto layout = make_contact_type_contiguous_layout<IndexT>(
        info.PTs.size(), info.EEs.size(), info.PEs.size(), info.PPs.size());
    const IndexT total = layout.pp_end;
    if(total == 0)
        return;

    if(info.update_lagged)
        launch_ipc_simplex_frictional_contact_lagged(IPCSimplexFrictionalContactLaggedLaunchInfo{
            .contact_tabular     = info.contact_tabular,
            .contact_element_ids = info.contact_element_ids,
            .prev_positions      = info.prev_positions,
            .rest_positions      = info.rest_positions,
            .thicknesses         = info.thicknesses,
            .d_hats              = info.d_hats,
            .PTs                 = info.PTs,
            .EEs                 = info.EEs,
            .PEs                 = info.PEs,
            .PPs                 = info.PPs,
            .lagged              = info.lagged,
            .dt                  = info.dt,
            .stream              = info.stream});

    // Keep the production contiguous PT | EE | PE | PP dispatch and launch
    // geometry in one place, shared by the system and focused tests.
    auto launch = [&]<bool GradientOnly>()
    {
        auto      k          = do_assemble_kernel<GradientOnly>;
        const int block_size = cuda_tool::spread_block_dim;
        const int grid_size  = cuda_tool::spread_grid_dim(total);
        k<<<grid_size, block_size, 0, info.stream>>>(info.contact_tabular.viewer(),
                                                     info.contact_element_ids.viewer(),
                                                     info.positions.viewer(),
                                                     info.prev_positions.viewer(),
                                                     info.lagged,
                                                     info.eps_velocity,
                                                     info.dt,
                                                     info.PTs.viewer(),
                                                     info.PT_gradients,
                                                     info.PT_hessians,
                                                     info.EEs.viewer(),
                                                     info.EE_gradients,
                                                     info.EE_hessians,
                                                     info.PEs.viewer(),
                                                     info.PE_gradients,
                                                     info.PE_hessians,
                                                     info.PPs.viewer(),
                                                     info.PP_gradients,
                                                     info.PP_hessians,
                                                     layout.pt_end,
                                                     layout.ee_end,
                                                     layout.pe_end,
                                                     total);
        CUDA_TOOL_CHECK(cudaGetLastError());
    };

    if(info.gradient_only)
        launch.operator()<true>();
    else
        launch.operator()<false>();
}

class IPCSimplexFrictionalContact final : public SimplexFrictionalContact
{
  public:
    using SimplexFrictionalContact::SimplexFrictionalContact;

    ~IPCSimplexFrictionalContact() override
    {
        if(al_need_check_ready)
            cudaEventDestroy(al_need_check_ready);
    }

    virtual void do_build(BuildInfo& info) override
    {
        require<IPCPipelineFlag>();
    }

    // Lagged friction quantities of the friction pairs (contiguous PT | EE |
    // PE | PP), recomputed by the first energy or assembly launch after the
    // trajectory filter recorded new friction candidates or the contact
    // tabular changed (the adaptive kappa). Nothing else they depend on
    // (frame-start positions, thickness, d_hat, dt) changes within the frame.
    cuda_tool::DeviceBuffer<IPCSimplexFrictionLagged> lagged;
    SizeT lagged_candidates_version = ~0ull;
    SizeT lagged_tabular_version    = ~0ull;

    // Moreau-Yosida AL friction state (allocated only when contact/friction_model == "al_friction").
    cuda_tool::DeviceBuffer<Vector4>            al_states;
    cuda_tool::DeviceBuffer<Float>              al_residuals;
    cuda_tool::ReadbackBuffer<Float>            al_max_res;
    cuda_tool::ReadbackBuffer<int>              al_any_need_check;
    cudaEvent_t                                 al_need_check_ready  = nullptr;
    cudaStream_t                                al_init_stream       = nullptr;
    bool                                        al_need_check_synced = false;
    cuda_tool::DeviceBuffer<unsigned long long> al_warm_keys;
    cuda_tool::DeviceBuffer<Vector4i>           al_warm_verts;
    cuda_tool::DeviceBuffer<Vector4>            al_warm_forces;
    SizeT                                       al_warm_mask   = 0;
    Float                                       al_warm_dt     = Float(0);
    bool                                        al_warm_valid  = false;
    bool                                        al_state_valid = false;
    bool al_dual_updated_since_solve                           = false;

    template <typename T>
    static void loose_resize(cuda_tool::DeviceBuffer<T>& buf, SizeT size, cudaStream_t stream)
    {
        if(size > buf.capacity())
            buf.reserve_discard(static_cast<SizeT>(size * 1.5) + 64, stream);
        buf.resize_discard(size, stream);
    }

    bool update_lagged(const BaseInfo& info, cudaStream_t stream)
    {
        auto candidates_version = info.friction_candidates_version();
        auto tabular_version    = info.contact_tabular_version();
        if(candidates_version == lagged_candidates_version && tabular_version == lagged_tabular_version)
            return false;
        lagged_candidates_version = candidates_version;
        lagged_tabular_version    = tabular_version;
        const SizeT total = info.friction_PTs().size() + info.friction_EEs().size()
                            + info.friction_PEs().size() + info.friction_PPs().size();
        loose_resize(lagged, total, stream);
        return true;
    }

    void ensure_al_state(const BaseInfo& info, bool update_lagged_flag, cudaStream_t stream)
    {
        const SizeT total = info.friction_PTs().size() + info.friction_EEs().size()
                            + info.friction_PEs().size() + info.friction_PPs().size();
        if(total == 0)
        {
            al_state_valid              = false;
            al_dual_updated_since_solve = false;
            return;
        }
        if(!update_lagged_flag && al_state_valid && al_states.size() == total)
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

        loose_resize(al_states, total, stream);
        al_any_need_check.resize_discard(1);
        cuda_tool::store_value(al_any_need_check.device_data(), 0, stream);
        launch_al_simplex_frictional_contact_lagged_init(ALSimplexFrictionalContactLaggedInitLaunchInfo{
            .contact_tabular     = info.contact_tabular(),
            .contact_element_ids = info.contact_element_ids(),
            .prev_positions      = info.prev_positions(),
            .rest_positions      = info.rest_positions(),
            .thicknesses         = info.thicknesses(),
            .d_hats              = info.d_hats(),
            .vert_inv_masses     = info.vert_inv_masses(),
            .PTs                 = info.friction_PTs(),
            .EEs                 = info.friction_EEs(),
            .PEs                 = info.friction_PEs(),
            .PPs                 = info.friction_PPs(),
            .lagged              = lagged.view(),
            .al_states           = al_states.view(),
            .al_any_need_check   = al_any_need_check.device_data(),
            .warm_keys     = al_warm_valid ? al_warm_keys.data() : nullptr,
            .warm_verts    = al_warm_valid ? al_warm_verts.data() : nullptr,
            .warm_forces   = al_warm_valid ? al_warm_forces.data() : nullptr,
            .warm_mask     = al_warm_valid ? al_warm_mask : 0,
            .warm_scale    = warm_scale,
            .update_lagged = update_lagged_flag,
            .eps_velocity  = info.eps_velocity(),
            .dt            = dt,
            .stream        = stream});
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

        const SizeT total = info.friction_PTs().size() + info.friction_EEs().size()
                            + info.friction_PEs().size() + info.friction_PPs().size();
        if(total == 0 || al_states.size() != total)
            return Float(0);

        // If no contact hit the stiffness ceiling or received a warm-start at
        // frame start, outer pass 0 already satisfies ||u|| <= eps_vh in stick
        // and exact r*u_hat in slip: skip kernel, reduction, and host sync.
        // Synchronize the init copy event once per frame before reading the
        // host flag (no-op when line search already synced the GPU).
        if(al_need_check_ready && !al_need_check_synced)
        {
            CUDA_TOOL_CHECK(cudaEventSynchronize(al_need_check_ready));
            al_need_check_synced = true;
        }
        if(al_any_need_check.size() > 0 && al_any_need_check[0] == 0)
            return Float(0);

        cudaStream_t stream = cuda_tool::default_stream();
        loose_resize(al_residuals, total, stream);
        launch_al_simplex_frictional_contact_dual_update(ALSimplexFrictionalContactDualUpdateLaunchInfo{
            .contact_tabular     = info.contact_tabular(),
            .contact_element_ids = info.contact_element_ids(),
            .positions           = info.positions(),
            .prev_positions      = info.prev_positions(),
            .lagged              = lagged.cview(),
            .PTs                 = info.friction_PTs(),
            .EEs                 = info.friction_EEs(),
            .PEs                 = info.friction_PEs(),
            .PPs                 = info.friction_PPs(),
            .al_states           = al_states.view(),
            .al_residuals        = al_residuals.view(),
            .eps_vh              = eps_vh,
            .stream              = stream});
        al_dual_updated_since_solve = true;
        al_max_res.resize_discard(1);
        cuda_tool::DeviceReduce(stream).Max(al_residuals.data(), al_max_res.device_data(), total);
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
        const SizeT total = info.friction_PTs().size() + info.friction_EEs().size()
                            + info.friction_PEs().size() + info.friction_PPs().size();
        if(total == 0 || al_states.size() != total)
        {
            al_warm_valid = false;
            al_warm_mask  = 0;
            return;
        }

        SizeT active_cap = 256;
        while(active_cap < total * 2)
            active_cap <<= 1;

        cudaStream_t stream = cuda_tool::default_stream();
        if(active_cap > al_warm_keys.size())
        {
            al_warm_keys.resize_discard(active_cap, stream);
            al_warm_verts.resize_discard(active_cap, stream);
            al_warm_forces.resize_discard(active_cap, stream);
        }
        CUDA_TOOL_CHECK(cudaMemsetAsync(
            al_warm_keys.data(), 0, active_cap * sizeof(unsigned long long), stream));

        const SizeT mask = active_cap - 1;
        launch_al_simplex_frictional_contact_save_warm_start(ALSimplexFrictionalContactSaveWarmStartLaunchInfo{
            .contact_tabular      = info.contact_tabular(),
            .contact_element_ids  = info.contact_element_ids(),
            .positions            = info.positions(),
            .prev_positions       = info.prev_positions(),
            .lagged               = lagged.cview(),
            .al_states            = al_states.cview(),
            .PTs                  = info.friction_PTs(),
            .EEs                  = info.friction_EEs(),
            .PEs                  = info.friction_PEs(),
            .PPs                  = info.friction_PPs(),
            .warm_keys            = al_warm_keys.data(),
            .warm_verts           = al_warm_verts.data(),
            .warm_forces          = al_warm_forces.data(),
            .warm_mask            = mask,
            .use_post_dual_lambda = al_dual_updated_since_solve,
            .stream               = stream});
        al_warm_mask  = mask;
        al_warm_dt    = info.dt();
        al_warm_valid = true;
    }

    virtual void do_compute_energy(EnergyInfo& info) override
    {
        bool update = update_lagged(info, info.stream());
        if(!info.is_al_friction())
        {
            launch_ipc_simplex_frictional_contact_energy(IPCSimplexFrictionalContactEnergyLaunchInfo{
                .contact_tabular     = info.contact_tabular(),
                .contact_element_ids = info.contact_element_ids(),
                .positions           = info.positions(),
                .prev_positions      = info.prev_positions(),
                .rest_positions      = info.rest_positions(),
                .thicknesses         = info.thicknesses(),
                .d_hats              = info.d_hats(),
                .PTs                 = info.friction_PTs(),
                .EEs                 = info.friction_EEs(),
                .PEs                 = info.friction_PEs(),
                .PPs                 = info.friction_PPs(),
                .PT_energies         = info.friction_PT_energies(),
                .EE_energies         = info.friction_EE_energies(),
                .PE_energies         = info.friction_PE_energies(),
                .PP_energies         = info.friction_PP_energies(),
                .lagged              = lagged.view(),
                .update_lagged       = update,
                .eps_velocity        = info.eps_velocity(),
                .dt                  = info.dt(),
                .stream              = info.stream()});
            return;
        }

        ensure_al_state(info, update, info.stream());
        launch_al_simplex_frictional_contact_energy(ALSimplexFrictionalContactEnergyLaunchInfo{
            .contact_tabular     = info.contact_tabular(),
            .contact_element_ids = info.contact_element_ids(),
            .positions           = info.positions(),
            .prev_positions      = info.prev_positions(),
            .lagged              = lagged.cview(),
            .al_states           = al_states.cview(),
            .PTs                 = info.friction_PTs(),
            .EEs                 = info.friction_EEs(),
            .PEs                 = info.friction_PEs(),
            .PPs                 = info.friction_PPs(),
            .PT_energies         = info.friction_PT_energies(),
            .EE_energies         = info.friction_EE_energies(),
            .PE_energies         = info.friction_PE_energies(),
            .PP_energies         = info.friction_PP_energies(),
            .stream              = info.stream()});
    }

    virtual void do_assemble(ContactInfo& info) override
    {
        bool update = update_lagged(info, info.stream());
        if(!info.is_al_friction())
        {
            launch_ipc_simplex_frictional_contact_assembly(IPCSimplexFrictionalContactAssemblyLaunchInfo{
                .contact_tabular     = info.contact_tabular(),
                .contact_element_ids = info.contact_element_ids(),
                .positions           = info.positions(),
                .prev_positions      = info.prev_positions(),
                .rest_positions      = info.rest_positions(),
                .thicknesses         = info.thicknesses(),
                .d_hats              = info.d_hats(),
                .PTs                 = info.friction_PTs(),
                .EEs                 = info.friction_EEs(),
                .PEs                 = info.friction_PEs(),
                .PPs                 = info.friction_PPs(),
                .PT_gradients        = info.friction_PT_gradients(),
                .PT_hessians         = info.friction_PT_hessians(),
                .EE_gradients        = info.friction_EE_gradients(),
                .EE_hessians         = info.friction_EE_hessians(),
                .PE_gradients        = info.friction_PE_gradients(),
                .PE_hessians         = info.friction_PE_hessians(),
                .PP_gradients        = info.friction_PP_gradients(),
                .PP_hessians         = info.friction_PP_hessians(),
                .lagged              = lagged.view(),
                .update_lagged       = update,
                .eps_velocity        = info.eps_velocity(),
                .dt                  = info.dt(),
                .gradient_only       = info.gradient_only(),
                .stream              = info.stream()});
            return;
        }

        const auto layout =
            make_contact_type_contiguous_layout<IndexT>(info.friction_PTs().size(),
                                                        info.friction_EEs().size(),
                                                        info.friction_PEs().size(),
                                                        info.friction_PPs().size());
        const IndexT total = layout.pp_end;
        if(total == 0)
            return;

        ensure_al_state(info, update, info.stream());
        al_dual_updated_since_solve = false;

        auto launch = [&]<bool GradientOnly>()
        {
            auto      k          = do_assemble_al_kernel<GradientOnly>;
            const int block_size = cuda_tool::spread_block_dim;
            const int grid_size  = cuda_tool::spread_grid_dim(total);
            k<<<grid_size, block_size, 0, info.stream()>>>(
                info.contact_tabular().viewer(),
                info.contact_element_ids().viewer(),
                info.positions().viewer(),
                info.prev_positions().viewer(),
                lagged.cview(),
                al_states.cview(),
                info.friction_PTs().viewer(),
                info.friction_PT_gradients(),
                info.friction_PT_hessians(),
                info.friction_EEs().viewer(),
                info.friction_EE_gradients(),
                info.friction_EE_hessians(),
                info.friction_PEs().viewer(),
                info.friction_PE_gradients(),
                info.friction_PE_hessians(),
                info.friction_PPs().viewer(),
                info.friction_PP_gradients(),
                info.friction_PP_hessians(),
                layout.pt_end,
                layout.ee_end,
                layout.pe_end,
                total);
            CUDA_TOOL_CHECK(cudaGetLastError());
        };

        if(info.gradient_only())
            launch.operator()<true>();
        else
            launch.operator()<false>();
    }
};

REGISTER_SIM_SYSTEM(IPCSimplexFrictionalContact);
}  // namespace uipc::backend::cuda

namespace uipc::backend::cuda
{
class IPCSimplexFrictionalContactDiffDof final : public SimplexFrictionalContactDiffDof
{
  public:
    using SimplexFrictionalContactDiffDof::SimplexFrictionalContactDiffDof;

    SimSystemSlot<GlobalTrajectoryFilter> global_trajectory_filter;
    SimSystemSlot<GlobalContactManager>   global_contact_manager;
    SimSystemSlot<GlobalVertexManager>    global_vertex_manager;

    virtual void do_build(BuildInfo& info) override {}

    virtual void do_init(InitInfo& info) override {}

    virtual void do_assemble(DiffDofInfo& info) override
    {
        using namespace cuda_tool;
        using namespace sym::codim_ipc_contact;
        namespace DF = sym::codim_ipc_diff_friction;

        // 1) PT

        auto PT_count = info.friction_PTs().size();
        if(PT_count)
        {
            {
                const int task_count = static_cast<int>(PT_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexFrictionalContact_diff_k0_kernel<
                        std::decay_t<decltype(info.PT_H().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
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
                        info.PT_H().viewer(),
                        info.contact_tabular().viewer(),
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


        // 2) EE

        auto EE_count = info.friction_EEs().size();
        if(EE_count)
        {
            {
                const int task_count = static_cast<int>(EE_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexFrictionalContact_diff_k1_kernel<
                        std::decay_t<decltype(info.EE_H().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
                        std::decay_t<decltype(info.contact_element_ids().viewer())>,
                        std::decay_t<decltype(info.friction_EEs().viewer())>,
                        std::decay_t<decltype(info.positions().viewer())>,
                        std::decay_t<decltype(info.prev_positions().viewer())>,
                        std::decay_t<decltype(info.rest_positions().viewer())>,
                        std::decay_t<decltype(info.eps_velocity())>,
                        std::decay_t<decltype(info.thicknesses().viewer())>,
                        std::decay_t<decltype(info.d_hats())>,
                        std::decay_t<decltype(info.dt())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        info.EE_H().viewer(),
                        info.contact_tabular().viewer(),
                        info.contact_element_ids().viewer(),
                        info.friction_EEs().viewer(),
                        info.positions().viewer(),
                        info.prev_positions().viewer(),
                        info.rest_positions().viewer(),
                        info.eps_velocity(),
                        info.thicknesses().viewer(),
                        info.d_hats(),
                        info.dt());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }


        // 3) PE

        auto PE_count = info.friction_PEs().size();
        if(PE_count)
        {
            {
                const int task_count = static_cast<int>(PE_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexFrictionalContact_diff_k2_kernel<
                        std::decay_t<decltype(info.PE_H().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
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
                        info.PE_H().viewer(),
                        info.contact_tabular().viewer(),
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


        // 4) PP
        auto PP_count = info.friction_PPs().size();
        if(PP_count)
        {
            {
                const int task_count = static_cast<int>(PP_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexFrictionalContact_diff_k3_kernel<
                        std::decay_t<decltype(info.PP_H().viewer())>,
                        std::decay_t<decltype(info.contact_tabular().viewer())>,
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
                        info.PP_H().viewer(),
                        info.contact_tabular().viewer(),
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

REGISTER_SIM_SYSTEM(IPCSimplexFrictionalContactDiffDof);


class IPCSimplexFrictionalContactDiffParm final : public SimplexFrictionalContactDiffParm
{
  public:
    using SimplexFrictionalContactDiffParm::SimplexFrictionalContactDiffParm;

    // Inherited via SimplexFrictionalContactDiffParm
    void do_build(BuildInfo& info) override {}

    void do_init(InitInfo&) override {}

    void do_assemble(DiffParmInfo& info) override
    {
        using namespace cuda_tool;
        namespace CIC = sym::codim_ipc_contact;
        namespace DF  = sym::codim_ipc_diff_friction;

        auto PT_count = info.friction_PTs().size();
        if(PT_count)
        {
            {
                const int task_count = static_cast<int>(PT_count);
                if(task_count > 0)
                {
                    auto kernel = IpcSimplexFrictionalContact_diff_k4_kernel<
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
                    auto kernel = IpcSimplexFrictionalContact_diff_k5_kernel<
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
                    auto kernel = IpcSimplexFrictionalContact_diff_k6_kernel<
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
                    auto kernel = IpcSimplexFrictionalContact_diff_k7_kernel<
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

REGISTER_SIM_SYSTEM(IPCSimplexFrictionalContactDiffParm);
}  // namespace uipc::backend::cuda
