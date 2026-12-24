/*
 * NVIDIA contributions: fusion of the existing PT/EE/PE/PP frictional
 * contact-energy launches, contact-type dispatch, launch-interface
 * extraction and zero-work handling.
 *
 * The per-contact energy computations are adapted from libuipc's
 * ipc_simplex_frictional_contact.cu; those pre-existing portions retain
 * their original provenance.
 *
 * The NVIDIA notice below applies to the modifications described above, not
 * to the pre-existing libuipc code.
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

#include <contact_system/contact_models/ipc_simplex_frictional_contact_energy.h>

#include <contact_system/contact_models/codim_ipc_simplex_frictional_contact_function.h>
#include <utils/codim_thickness.h>
#include <utils/primitive_d_hat.h>
#include <utils/contact_type_block_layout.h>

namespace uipc::backend::cuda
{
namespace
{
    __global__ void ipc_simplex_frictional_contact_lagged_kernel(
        cuda_tool::CDense2D<ContactCoeff>               table,
        cuda_tool::CBufferView<IndexT>                  contact_ids,
        cuda_tool::CBufferView<Vector3>                 prev_Ps,
        cuda_tool::CBufferView<Vector3>                 rest_Ps,
        cuda_tool::CBufferView<Float>                   thicknesses,
        cuda_tool::CBufferView<Float>                   d_hats,
        cuda_tool::CBufferView<Vector4i>                PTs,
        cuda_tool::CBufferView<Vector4i>                EEs,
        cuda_tool::CBufferView<Vector3i>                PEs,
        cuda_tool::CBufferView<Vector2i>                PPs,
        cuda_tool::BufferView<IPCSimplexFrictionLagged> lagged,
        Float                                           dt,
        IndexT                                          pt_end,
        IndexT                                          ee_end,
        IndexT                                          pe_end,
        IndexT                                          pp_end)
    {
        IndexT idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= pp_end)
            return;

        using namespace sym::codim_ipc_contact;

        Float               f         = 0.0;
        Vector2             w         = Vector2::Zero();
        Matrix<Float, 3, 2> basis     = Matrix<Float, 3, 2>::Zero();
        bool                mollified = false;

        if(idx < pt_end)
        {
            const auto& PT        = PTs(idx);
            Vector4i    cids      = {contact_ids(PT[0]),
                                     contact_ids(PT[1]),
                                     contact_ids(PT[2]),
                                     contact_ids(PT[3])};
            auto        coeff     = PT_contact_coeff(table, cids);
            Float       kt2       = coeff.kappa * dt * dt;
            Float       thickness = PT_thickness(thicknesses(PT[0]),
                                           thicknesses(PT[1]),
                                           thicknesses(PT[2]),
                                           thicknesses(PT[3]));
            Float       d_hat =
                PT_d_hat(d_hats(PT[0]), d_hats(PT[1]), d_hats(PT[2]), d_hats(PT[3]));
            PT_friction_lagged(f,
                               w,
                               basis,
                               kt2,
                               d_hat,
                               thickness,
                               prev_Ps(PT[0]),
                               prev_Ps(PT[1]),
                               prev_Ps(PT[2]),
                               prev_Ps(PT[3]));
        }
        else if(idx < ee_end)
        {
            const auto&    EE       = EEs(idx - pt_end);
            const Vector3& prev_Ea0 = prev_Ps(EE[0]);
            const Vector3& prev_Ea1 = prev_Ps(EE[1]);
            const Vector3& prev_Eb0 = prev_Ps(EE[2]);
            const Vector3& prev_Eb1 = prev_Ps(EE[3]);

            Float eps_x;
            distance::edge_edge_mollifier_threshold(rest_Ps(EE[0]),
                                                    rest_Ps(EE[1]),
                                                    rest_Ps(EE[2]),
                                                    rest_Ps(EE[3]),
                                                    static_cast<Float>(1e-3),
                                                    eps_x);
            mollified = distance::need_mollify(prev_Ea0, prev_Ea1, prev_Eb0, prev_Eb1, eps_x);
            if(!mollified)
            {
                Vector4i cids      = {contact_ids(EE[0]),
                                      contact_ids(EE[1]),
                                      contact_ids(EE[2]),
                                      contact_ids(EE[3])};
                auto     coeff     = EE_contact_coeff(table, cids);
                Float    kt2       = coeff.kappa * dt * dt;
                Float    thickness = EE_thickness(thicknesses(EE[0]),
                                               thicknesses(EE[1]),
                                               thicknesses(EE[2]),
                                               thicknesses(EE[3]));
                Float    d_hat =
                    EE_d_hat(d_hats(EE[0]), d_hats(EE[1]), d_hats(EE[2]), d_hats(EE[3]));
                EE_friction_lagged(f, w, basis, kt2, d_hat, thickness, prev_Ea0, prev_Ea1, prev_Eb0, prev_Eb1);
            }
        }
        else if(idx < pe_end)
        {
            const auto& PE = PEs(idx - ee_end);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            auto  coeff = PE_contact_coeff(table, cids);
            Float kt2   = coeff.kappa * dt * dt;
            Float thickness =
                PE_thickness(thicknesses(PE[0]), thicknesses(PE[1]), thicknesses(PE[2]));
            Float d_hat = PE_d_hat(d_hats(PE[0]), d_hats(PE[1]), d_hats(PE[2]));
            Float eta;
            PE_friction_lagged(
                f, eta, basis, kt2, d_hat, thickness, prev_Ps(PE[0]), prev_Ps(PE[1]), prev_Ps(PE[2]));
            w[0] = eta;
        }
        else
        {
            const auto& PP    = PPs(idx - pe_end);
            Vector2i    cids  = {contact_ids(PP[0]), contact_ids(PP[1])};
            auto        coeff = PP_contact_coeff(table, cids);
            Float       kt2   = coeff.kappa * dt * dt;
            Float thickness = PP_thickness(thicknesses(PP[0]), thicknesses(PP[1]));
            Float d_hat = PP_d_hat(d_hats(PP[0]), d_hats(PP[1]));
            PP_friction_lagged(
                f, basis, kt2, d_hat, thickness, prev_Ps(PP[0]), prev_Ps(PP[1]));
        }

        FrictionLagged L;
        pack_friction_lagged(L, f, w, basis, mollified);
        lagged(idx) = L;
    }

    __global__ void ipc_simplex_frictional_contact_energy_kernel(
        cuda_tool::CDense2D<ContactCoeff>                table,
        cuda_tool::CBufferView<IndexT>                   contact_ids,
        cuda_tool::CBufferView<Vector3>                  Ps,
        cuda_tool::CBufferView<Vector3>                  prev_Ps,
        cuda_tool::CBufferView<IPCSimplexFrictionLagged> lagged,
        cuda_tool::CBufferView<Vector4i>                 PTs,
        cuda_tool::CBufferView<Vector4i>                 EEs,
        cuda_tool::CBufferView<Vector3i>                 PEs,
        cuda_tool::CBufferView<Vector2i>                 PPs,
        cuda_tool::BufferView<Float>                     PT_Es,
        cuda_tool::BufferView<Float>                     EE_Es,
        cuda_tool::BufferView<Float>                     PE_Es,
        cuda_tool::BufferView<Float>                     PP_Es,
        Float                                            eps_v,
        Float                                            dt,
        IndexT                                           pt_end,
        IndexT                                           ee_end,
        IndexT                                           pe_end,
        IndexT                                           pp_end)
    {
        IndexT idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= pp_end)
            return;

        using namespace sym::codim_ipc_contact;

        const FrictionLagged& L = lagged(idx);

        if(idx < pt_end)
        {
            const IndexT i    = idx;
            const auto&  PT   = PTs(i);
            Vector4i     cids = {contact_ids(PT[0]),
                                 contact_ids(PT[1]),
                                 contact_ids(PT[2]),
                                 contact_ids(PT[3])};
            Float        mu   = PT_contact_coeff(table, cids).mu;
            PT_Es(i)          = PT_friction_energy(L,
                                          mu,
                                          eps_v * dt,
                                          prev_Ps(PT[0]),
                                          prev_Ps(PT[1]),
                                          prev_Ps(PT[2]),
                                          prev_Ps(PT[3]),
                                          Ps(PT[0]),
                                          Ps(PT[1]),
                                          Ps(PT[2]),
                                          Ps(PT[3]));
        }
        else if(idx < ee_end)
        {
            const IndexT i  = idx - pt_end;
            const auto&  EE = EEs(i);
            if(friction_lagged_mollified(L))
                EE_Es(i) = 0;
            else
            {
                Vector4i cids = {contact_ids(EE[0]),
                                 contact_ids(EE[1]),
                                 contact_ids(EE[2]),
                                 contact_ids(EE[3])};
                Float    mu   = EE_contact_coeff(table, cids).mu;
                EE_Es(i)      = EE_friction_energy(L,
                                              mu,
                                              eps_v * dt,
                                              prev_Ps(EE[0]),
                                              prev_Ps(EE[1]),
                                              prev_Ps(EE[2]),
                                              prev_Ps(EE[3]),
                                              Ps(EE[0]),
                                              Ps(EE[1]),
                                              Ps(EE[2]),
                                              Ps(EE[3]));
            }
        }
        else if(idx < pe_end)
        {
            const IndexT i  = idx - ee_end;
            const auto&  PE = PEs(i);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            Float mu = PE_contact_coeff(table, cids).mu;
            PE_Es(i) = PE_friction_energy(L,
                                          mu,
                                          eps_v * dt,
                                          prev_Ps(PE[0]),
                                          prev_Ps(PE[1]),
                                          prev_Ps(PE[2]),
                                          Ps(PE[0]),
                                          Ps(PE[1]),
                                          Ps(PE[2]));
        }
        else
        {
            const IndexT i    = idx - pe_end;
            const auto&  PP   = PPs(i);
            Vector2i     cids = {contact_ids(PP[0]), contact_ids(PP[1])};
            Float        mu   = PP_contact_coeff(table, cids).mu;
            PP_Es(i)          = PP_friction_energy(
                L, mu, eps_v * dt, prev_Ps(PP[0]), prev_Ps(PP[1]), Ps(PP[0]), Ps(PP[1]));
        }
    }

    template <bool ComputeLagged>
    __global__ void al_simplex_frictional_contact_lagged_init_kernel(
        cuda_tool::CDense2D<ContactCoeff>               table,
        cuda_tool::CBufferView<IndexT>                  contact_ids,
        cuda_tool::CBufferView<Vector3>                 prev_Ps,
        cuda_tool::CBufferView<Vector3>                 rest_Ps,
        cuda_tool::CBufferView<Float>                   thicknesses,
        cuda_tool::CBufferView<Float>                   d_hats,
        cuda_tool::CBufferView<Float>                   vert_inv_masses,
        cuda_tool::CBufferView<Vector4i>                PTs,
        cuda_tool::CBufferView<Vector4i>                EEs,
        cuda_tool::CBufferView<Vector3i>                PEs,
        cuda_tool::CBufferView<Vector2i>                PPs,
        cuda_tool::BufferView<IPCSimplexFrictionLagged> lagged,
        cuda_tool::BufferView<Vector4>                  al_states,
        int*                                            al_any_need_check,
        const unsigned long long*                       warm_keys,
        const Vector4i*                                 warm_verts,
        const Vector4*                                  warm_forces,
        SizeT                                           warm_mask,
        Float                                           warm_scale,
        Float                                           dt,
        Float                                           eps_vh,
        IndexT                                          pt_end,
        IndexT                                          ee_end,
        IndexT                                          pe_end,
        IndexT                                          pp_end)
    {
        IndexT idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= pp_end)
            return;

        using namespace sym::codim_ipc_contact;

        Float               f            = Float(0);
        Vector2             w            = Vector2::Zero();
        Matrix<Float, 3, 2> basis        = Matrix<Float, 3, 2>::Zero();
        bool                mollified    = false;
        Float               mu           = Float(0);
        Float               d_hat        = Float(0);
        Float               inv_mass_sum = Float(0);
        ALWarmKey           kind         = 0ULL;
        Vector4i            verts        = Vector4i(-1, -1, -1, -1);

        if constexpr(!ComputeLagged)
        {
            const FrictionLagged& L = lagged(idx);
            mollified               = friction_lagged_mollified(L);
            if(!mollified)
                unpack_friction_lagged(L, f, w, basis);
        }

        auto safe_inv_mass = [&](IndexT v) -> Float
        {
            return (v >= 0 && v < static_cast<IndexT>(vert_inv_masses.size())) ?
                       vert_inv_masses(v) :
                       Float(0);
        };

        if(idx < pt_end)
        {
            const auto& PT    = PTs(idx);
            Vector4i    cids  = {contact_ids(PT[0]),
                                 contact_ids(PT[1]),
                                 contact_ids(PT[2]),
                                 contact_ids(PT[3])};
            auto        coeff = PT_contact_coeff(table, cids);
            mu                = coeff.mu;
            d_hat = PT_d_hat(d_hats(PT[0]), d_hats(PT[1]), d_hats(PT[2]), d_hats(PT[3]));
            if constexpr(ComputeLagged)
            {
                const Float kt2       = coeff.kappa * dt * dt;
                const Float thickness = PT_thickness(thicknesses(PT[0]),
                                                     thicknesses(PT[1]),
                                                     thicknesses(PT[2]),
                                                     thicknesses(PT[3]));
                PT_friction_lagged(f,
                                   w,
                                   basis,
                                   kt2,
                                   d_hat,
                                   thickness,
                                   prev_Ps(PT[0]),
                                   prev_Ps(PT[1]),
                                   prev_Ps(PT[2]),
                                   prev_Ps(PT[3]));
            }
            const Float wt[4] = {Float(1), Float(-1) + w[0] + w[1], -w[0], -w[1]};
#pragma unroll
            for(int a = 0; a < 4; ++a)
                inv_mass_sum += wt[a] * wt[a] * safe_inv_mass(PT[a]);
            kind  = 0ULL;
            verts = PT;
        }
        else if(idx < ee_end)
        {
            const auto& EE = EEs(idx - pt_end);
            if constexpr(ComputeLagged)
            {
                const Vector3& prev_Ea0 = prev_Ps(EE[0]);
                const Vector3& prev_Ea1 = prev_Ps(EE[1]);
                const Vector3& prev_Eb0 = prev_Ps(EE[2]);
                const Vector3& prev_Eb1 = prev_Ps(EE[3]);

                Float eps_x;
                distance::edge_edge_mollifier_threshold(rest_Ps(EE[0]),
                                                        rest_Ps(EE[1]),
                                                        rest_Ps(EE[2]),
                                                        rest_Ps(EE[3]),
                                                        static_cast<Float>(1e-3),
                                                        eps_x);
                mollified =
                    distance::need_mollify(prev_Ea0, prev_Ea1, prev_Eb0, prev_Eb1, eps_x);
                if(!mollified)
                {
                    Vector4i cids  = {contact_ids(EE[0]),
                                      contact_ids(EE[1]),
                                      contact_ids(EE[2]),
                                      contact_ids(EE[3])};
                    auto     coeff = EE_contact_coeff(table, cids);
                    mu             = coeff.mu;
                    d_hat          = EE_d_hat(
                        d_hats(EE[0]), d_hats(EE[1]), d_hats(EE[2]), d_hats(EE[3]));
                    const Float kt2       = coeff.kappa * dt * dt;
                    const Float thickness = EE_thickness(thicknesses(EE[0]),
                                                         thicknesses(EE[1]),
                                                         thicknesses(EE[2]),
                                                         thicknesses(EE[3]));
                    EE_friction_lagged(
                        f, w, basis, kt2, d_hat, thickness, prev_Ea0, prev_Ea1, prev_Eb0, prev_Eb1);
                }
            }
            else if(!mollified)
            {
                Vector4i cids = {contact_ids(EE[0]),
                                 contact_ids(EE[1]),
                                 contact_ids(EE[2]),
                                 contact_ids(EE[3])};
                mu            = EE_contact_coeff(table, cids).mu;
                d_hat = EE_d_hat(d_hats(EE[0]), d_hats(EE[1]), d_hats(EE[2]), d_hats(EE[3]));
            }

            if(!mollified)
            {
                const Float wt[4] = {Float(1) - w[0], w[0], w[1] - Float(1), -w[1]};
#pragma unroll
                for(int a = 0; a < 4; ++a)
                    inv_mass_sum += wt[a] * wt[a] * safe_inv_mass(EE[a]);
            }
            kind  = 1ULL;
            verts = EE;
        }
        else if(idx < pe_end)
        {
            const auto& PE = PEs(idx - ee_end);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            auto coeff = PE_contact_coeff(table, cids);
            mu         = coeff.mu;
            d_hat      = PE_d_hat(d_hats(PE[0]), d_hats(PE[1]), d_hats(PE[2]));
            if constexpr(ComputeLagged)
            {
                const Float kt2       = coeff.kappa * dt * dt;
                const Float thickness = PE_thickness(
                    thicknesses(PE[0]), thicknesses(PE[1]), thicknesses(PE[2]));
                Float eta;
                PE_friction_lagged(
                    f, eta, basis, kt2, d_hat, thickness, prev_Ps(PE[0]), prev_Ps(PE[1]), prev_Ps(PE[2]));
                w[0] = eta;
            }
            const Float eta   = w[0];
            const Float wt[3] = {Float(1), eta - Float(1), -eta};
#pragma unroll
            for(int a = 0; a < 3; ++a)
                inv_mass_sum += wt[a] * wt[a] * safe_inv_mass(PE[a]);
            kind  = 2ULL;
            verts = Vector4i(PE[0], PE[1], PE[2], -1);
        }
        else
        {
            const auto& PP    = PPs(idx - pe_end);
            Vector2i    cids  = {contact_ids(PP[0]), contact_ids(PP[1])};
            auto        coeff = PP_contact_coeff(table, cids);
            mu                = coeff.mu;
            d_hat             = PP_d_hat(d_hats(PP[0]), d_hats(PP[1]));
            if constexpr(ComputeLagged)
            {
                const Float kt2 = coeff.kappa * dt * dt;
                const Float thickness =
                    PP_thickness(thicknesses(PP[0]), thicknesses(PP[1]));
                PP_friction_lagged(
                    f, basis, kt2, d_hat, thickness, prev_Ps(PP[0]), prev_Ps(PP[1]));
            }
            inv_mass_sum = safe_inv_mass(PP[0]) + safe_inv_mass(PP[1]);
            kind         = 3ULL;
            verts        = Vector4i(PP[0], PP[1], -1, -1);
        }

        if constexpr(ComputeLagged)
        {
            FrictionLagged L;
            pack_friction_lagged(L, f, w, basis, mollified);
            lagged(idx) = L;
        }

        if(mollified)
        {
            al_states(idx) = Vector4(Float(0), Float(0), Float(0), Float(-1.0));
            return;
        }

        const Float r          = mu * f;
        bool        was_capped = false;
        const Float rho =
            al_friction_init_rho(r, f, d_hat, eps_vh, inv_mass_sum, was_capped);

        Vector2 lam = Vector2::Zero();
        if(warm_mask != 0 && rho > Float(0) && r > Float(0))
        {
            const ALWarmKey tag = al_simplex_pair_key(kind, verts);
            Vector4         force_and_r;
            if(al_simplex_warm_lookup(warm_keys, warm_verts, warm_forces, warm_mask, tag, verts, force_and_r))
            {
                force_and_r *= warm_scale;
                const Vector3 force_w = force_and_r.template head<3>();
                lam                   = al_warm_project_lambda(
                    basis.transpose() * force_w, force_w, force_and_r[3], r);
            }
        }

        al_states(idx)        = Vector4(lam[0], lam[1], rho, Float(-1.0));
        const bool need_check = was_capped || (lam.squaredNorm() > Float(0));
        if(need_check && al_any_need_check && *al_any_need_check == 0)
            cuda_tool::atomic_exch(al_any_need_check, 1);
    }

    __global__ void al_simplex_frictional_contact_energy_kernel(
        cuda_tool::CDense2D<ContactCoeff>                table,
        cuda_tool::CBufferView<IndexT>                   contact_ids,
        cuda_tool::CBufferView<Vector3>                  Ps,
        cuda_tool::CBufferView<Vector3>                  prev_Ps,
        cuda_tool::CBufferView<IPCSimplexFrictionLagged> lagged,
        cuda_tool::CBufferView<Vector4>                  al_states,
        cuda_tool::CBufferView<Vector4i>                 PTs,
        cuda_tool::CBufferView<Vector4i>                 EEs,
        cuda_tool::CBufferView<Vector3i>                 PEs,
        cuda_tool::CBufferView<Vector2i>                 PPs,
        cuda_tool::BufferView<Float>                     PT_Es,
        cuda_tool::BufferView<Float>                     EE_Es,
        cuda_tool::BufferView<Float>                     PE_Es,
        cuda_tool::BufferView<Float>                     PP_Es,
        IndexT                                           pt_end,
        IndexT                                           ee_end,
        IndexT                                           pe_end,
        IndexT                                           pp_end)
    {
        IndexT idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= pp_end)
            return;

        using namespace sym::codim_ipc_contact;

        const FrictionLagged& L   = lagged(idx);
        const Vector4         st  = al_states(idx);
        const Vector2         lam = st.template head<2>();
        const Float           rho = st[2];
        Float                 f   = Float(0);
        Vector2               w   = Vector2::Zero();
        Matrix<Float, 3, 2>   basis;
        unpack_friction_lagged(L, f, w, basis);

        if(idx < pt_end)
        {
            const IndexT i    = idx;
            const auto&  PT   = PTs(i);
            Vector4i     cids = {contact_ids(PT[0]),
                                 contact_ids(PT[1]),
                                 contact_ids(PT[2]),
                                 contact_ids(PT[3])};
            const Float  mu   = PT_contact_coeff(table, cids).mu;
            Vector2      tan_rel_dx;
            PT_friction_tan_rel_dx(tan_rel_dx,
                                   basis,
                                   w,
                                   prev_Ps(PT[0]),
                                   prev_Ps(PT[1]),
                                   prev_Ps(PT[2]),
                                   prev_Ps(PT[3]),
                                   Ps(PT[0]),
                                   Ps(PT[1]),
                                   Ps(PT[2]),
                                   Ps(PT[3]));
            PT_Es(i) = al_friction_energy(mu * f, rho, lam, tan_rel_dx);
        }
        else if(idx < ee_end)
        {
            const IndexT i  = idx - pt_end;
            const auto&  EE = EEs(i);
            if(friction_lagged_mollified(L))
            {
                EE_Es(i) = Float(0);
            }
            else
            {
                Vector4i    cids = {contact_ids(EE[0]),
                                    contact_ids(EE[1]),
                                    contact_ids(EE[2]),
                                    contact_ids(EE[3])};
                const Float mu   = EE_contact_coeff(table, cids).mu;
                Vector2     tan_rel_dx;
                EE_friction_tan_rel_dx(tan_rel_dx,
                                       basis,
                                       w,
                                       prev_Ps(EE[0]),
                                       prev_Ps(EE[1]),
                                       prev_Ps(EE[2]),
                                       prev_Ps(EE[3]),
                                       Ps(EE[0]),
                                       Ps(EE[1]),
                                       Ps(EE[2]),
                                       Ps(EE[3]));
                EE_Es(i) = al_friction_energy(mu * f, rho, lam, tan_rel_dx);
            }
        }
        else if(idx < pe_end)
        {
            const IndexT i  = idx - ee_end;
            const auto&  PE = PEs(i);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            const Float mu = PE_contact_coeff(table, cids).mu;
            Vector2     tan_rel_dx;
            PE_friction_tan_rel_dx(tan_rel_dx,
                                   basis,
                                   w[0],
                                   prev_Ps(PE[0]),
                                   prev_Ps(PE[1]),
                                   prev_Ps(PE[2]),
                                   Ps(PE[0]),
                                   Ps(PE[1]),
                                   Ps(PE[2]));
            PE_Es(i) = al_friction_energy(mu * f, rho, lam, tan_rel_dx);
        }
        else
        {
            const IndexT i    = idx - pe_end;
            const auto&  PP   = PPs(i);
            Vector2i     cids = {contact_ids(PP[0]), contact_ids(PP[1])};
            const Float  mu   = PP_contact_coeff(table, cids).mu;
            Vector2      tan_rel_dx;
            PP_friction_tan_rel_dx(
                tan_rel_dx, basis, prev_Ps(PP[0]), prev_Ps(PP[1]), Ps(PP[0]), Ps(PP[1]));
            PP_Es(i) = al_friction_energy(mu * f, rho, lam, tan_rel_dx);
        }
    }

    __global__ void al_simplex_frictional_contact_dual_update_kernel(
        cuda_tool::CDense2D<ContactCoeff>                table,
        cuda_tool::CBufferView<IndexT>                   contact_ids,
        cuda_tool::CBufferView<Vector3>                  Ps,
        cuda_tool::CBufferView<Vector3>                  prev_Ps,
        cuda_tool::CBufferView<IPCSimplexFrictionLagged> lagged,
        cuda_tool::CBufferView<Vector4i>                 PTs,
        cuda_tool::CBufferView<Vector4i>                 EEs,
        cuda_tool::CBufferView<Vector3i>                 PEs,
        cuda_tool::CBufferView<Vector2i>                 PPs,
        cuda_tool::BufferView<Vector4>                   al_states,
        cuda_tool::BufferView<Float>                     al_residuals,
        Float                                            eps_vh,
        IndexT                                           pt_end,
        IndexT                                           ee_end,
        IndexT                                           pe_end,
        IndexT                                           pp_end)
    {
        IndexT idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= pp_end)
            return;

        using namespace sym::codim_ipc_contact;

        const FrictionLagged& L = lagged(idx);
        Float                 f = Float(0);
        Vector2               w = Vector2::Zero();
        Matrix<Float, 3, 2>   basis;
        unpack_friction_lagged(L, f, w, basis);

        Float   mu         = Float(0);
        Vector2 tan_rel_dx = Vector2::Zero();

        if(idx < pt_end)
        {
            const auto& PT   = PTs(idx);
            Vector4i    cids = {contact_ids(PT[0]),
                                contact_ids(PT[1]),
                                contact_ids(PT[2]),
                                contact_ids(PT[3])};
            mu               = PT_contact_coeff(table, cids).mu;
            PT_friction_tan_rel_dx(tan_rel_dx,
                                   basis,
                                   w,
                                   prev_Ps(PT[0]),
                                   prev_Ps(PT[1]),
                                   prev_Ps(PT[2]),
                                   prev_Ps(PT[3]),
                                   Ps(PT[0]),
                                   Ps(PT[1]),
                                   Ps(PT[2]),
                                   Ps(PT[3]));
        }
        else if(idx < ee_end)
        {
            if(friction_lagged_mollified(L))
            {
                al_residuals(idx) = Float(0);
                return;
            }
            const auto& EE   = EEs(idx - pt_end);
            Vector4i    cids = {contact_ids(EE[0]),
                                contact_ids(EE[1]),
                                contact_ids(EE[2]),
                                contact_ids(EE[3])};
            mu               = EE_contact_coeff(table, cids).mu;
            EE_friction_tan_rel_dx(tan_rel_dx,
                                   basis,
                                   w,
                                   prev_Ps(EE[0]),
                                   prev_Ps(EE[1]),
                                   prev_Ps(EE[2]),
                                   prev_Ps(EE[3]),
                                   Ps(EE[0]),
                                   Ps(EE[1]),
                                   Ps(EE[2]),
                                   Ps(EE[3]));
        }
        else if(idx < pe_end)
        {
            const auto& PE = PEs(idx - ee_end);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            mu = PE_contact_coeff(table, cids).mu;
            PE_friction_tan_rel_dx(tan_rel_dx,
                                   basis,
                                   w[0],
                                   prev_Ps(PE[0]),
                                   prev_Ps(PE[1]),
                                   prev_Ps(PE[2]),
                                   Ps(PE[0]),
                                   Ps(PE[1]),
                                   Ps(PE[2]));
        }
        else
        {
            const auto& PP   = PPs(idx - pe_end);
            Vector2i    cids = {contact_ids(PP[0]), contact_ids(PP[1])};
            mu               = PP_contact_coeff(table, cids).mu;
            PP_friction_tan_rel_dx(
                tan_rel_dx, basis, prev_Ps(PP[0]), prev_Ps(PP[1]), Ps(PP[0]), Ps(PP[1]));
        }

        const Vector4 st       = al_states(idx);
        Vector2       lam      = st.template head<2>();
        Float         rho      = st[2];
        Float         prev_res = st[3];
        al_residuals(idx) =
            al_friction_dual_update(lam, rho, prev_res, mu * f, eps_vh, tan_rel_dx);
        al_states(idx) = Vector4(lam[0], lam[1], rho, prev_res);
    }

    template <bool UsePostDualLambda>
    __global__ void al_simplex_frictional_contact_save_warm_kernel(
        cuda_tool::CDense2D<ContactCoeff>                table,
        cuda_tool::CBufferView<IndexT>                   contact_ids,
        cuda_tool::CBufferView<Vector3>                  Ps,
        cuda_tool::CBufferView<Vector3>                  prev_Ps,
        cuda_tool::CBufferView<IPCSimplexFrictionLagged> lagged,
        cuda_tool::CBufferView<Vector4>                  al_states,
        cuda_tool::CBufferView<Vector4i>                 PTs,
        cuda_tool::CBufferView<Vector4i>                 EEs,
        cuda_tool::CBufferView<Vector3i>                 PEs,
        cuda_tool::CBufferView<Vector2i>                 PPs,
        unsigned long long*                              warm_keys,
        Vector4i*                                        warm_verts,
        Vector4*                                         warm_forces,
        SizeT                                            warm_mask,
        IndexT                                           pt_end,
        IndexT                                           ee_end,
        IndexT                                           pe_end,
        IndexT                                           pp_end)
    {
        IndexT idx = blockIdx.x * blockDim.x + threadIdx.x;
        if(idx >= pp_end)
            return;

        using namespace sym::codim_ipc_contact;

        const Vector4 st  = al_states(idx);
        const Float   rho = st[2];
        if(!(rho > Float(0) && isfinite(rho)))
            return;

        const FrictionLagged& L = lagged(idx);
        if(friction_lagged_mollified(L))
            return;

        Float               f = Float(0);
        Vector2             w = Vector2::Zero();
        Matrix<Float, 3, 2> basis;
        unpack_friction_lagged(L, f, w, basis);
        if(!(f > Float(0) && isfinite(f)))
            return;

        Float     mu    = Float(0);
        ALWarmKey kind  = 0ULL;
        Vector4i  verts = Vector4i(-1, -1, -1, -1);
        Vector2   q     = st.template head<2>();

        if(idx < pt_end)
        {
            const auto& PT   = PTs(idx);
            Vector4i    cids = {contact_ids(PT[0]),
                                contact_ids(PT[1]),
                                contact_ids(PT[2]),
                                contact_ids(PT[3])};
            mu               = PT_contact_coeff(table, cids).mu;
            kind             = 0ULL;
            verts            = PT;
            if constexpr(!UsePostDualLambda)
            {
                Vector2 tan_rel_dx;
                PT_friction_tan_rel_dx(tan_rel_dx,
                                       basis,
                                       w,
                                       prev_Ps(PT[0]),
                                       prev_Ps(PT[1]),
                                       prev_Ps(PT[2]),
                                       prev_Ps(PT[3]),
                                       Ps(PT[0]),
                                       Ps(PT[1]),
                                       Ps(PT[2]),
                                       Ps(PT[3]));
                q += rho * tan_rel_dx;
            }
        }
        else if(idx < ee_end)
        {
            const auto& EE   = EEs(idx - pt_end);
            Vector4i    cids = {contact_ids(EE[0]),
                                contact_ids(EE[1]),
                                contact_ids(EE[2]),
                                contact_ids(EE[3])};
            mu               = EE_contact_coeff(table, cids).mu;
            kind             = 1ULL;
            verts            = EE;
            if constexpr(!UsePostDualLambda)
            {
                Vector2 tan_rel_dx;
                EE_friction_tan_rel_dx(tan_rel_dx,
                                       basis,
                                       w,
                                       prev_Ps(EE[0]),
                                       prev_Ps(EE[1]),
                                       prev_Ps(EE[2]),
                                       prev_Ps(EE[3]),
                                       Ps(EE[0]),
                                       Ps(EE[1]),
                                       Ps(EE[2]),
                                       Ps(EE[3]));
                q += rho * tan_rel_dx;
            }
        }
        else if(idx < pe_end)
        {
            const auto& PE = PEs(idx - ee_end);
            Vector3i cids = {contact_ids(PE[0]), contact_ids(PE[1]), contact_ids(PE[2])};
            mu    = PE_contact_coeff(table, cids).mu;
            kind  = 2ULL;
            verts = Vector4i(PE[0], PE[1], PE[2], -1);
            if constexpr(!UsePostDualLambda)
            {
                Vector2 tan_rel_dx;
                PE_friction_tan_rel_dx(tan_rel_dx,
                                       basis,
                                       w[0],
                                       prev_Ps(PE[0]),
                                       prev_Ps(PE[1]),
                                       prev_Ps(PE[2]),
                                       Ps(PE[0]),
                                       Ps(PE[1]),
                                       Ps(PE[2]));
                q += rho * tan_rel_dx;
            }
        }
        else
        {
            const auto& PP   = PPs(idx - pe_end);
            Vector2i    cids = {contact_ids(PP[0]), contact_ids(PP[1])};
            mu               = PP_contact_coeff(table, cids).mu;
            kind             = 3ULL;
            verts            = Vector4i(PP[0], PP[1], -1, -1);
            if constexpr(!UsePostDualLambda)
            {
                Vector2 tan_rel_dx;
                PP_friction_tan_rel_dx(
                    tan_rel_dx, basis, prev_Ps(PP[0]), prev_Ps(PP[1]), Ps(PP[0]), Ps(PP[1]));
                q += rho * tan_rel_dx;
            }
        }

        const Float r      = mu * f;
        const Float q_norm = q.norm();
        // Save world-space tangential force ONLY for sticking contacts (||q|| < r);
        // sliding contacts are excluded so they start fresh with zero directional lag.
        if(r > Float(0) && q_norm > Float(0)
           && q_norm < ALFrictionStickSaveRatio * r && isfinite(q_norm))
        {
            const Vector3 force_w = basis * q;
            if(isfinite(force_w[0]) && isfinite(force_w[1]) && isfinite(force_w[2]))
            {
                const ALWarmKey tag = al_simplex_pair_key(kind, verts);
                const Vector4 force_and_r(force_w[0], force_w[1], force_w[2], r);
                al_simplex_warm_insert(
                    warm_keys, warm_verts, warm_forces, warm_mask, tag, verts, force_and_r);
            }
        }
    }
}  // namespace

void launch_ipc_simplex_frictional_contact_lagged(const IPCSimplexFrictionalContactLaggedLaunchInfo& info)
{
    const auto layout = make_contact_type_contiguous_layout<IndexT>(
        info.PTs.size(), info.EEs.size(), info.PEs.size(), info.PPs.size());
    const IndexT pp_end = layout.pp_end;
    if(pp_end == 0)
        return;

    constexpr int BlockSize = 64;
    ipc_simplex_frictional_contact_lagged_kernel<<<pp_end / BlockSize + (pp_end % BlockSize != 0), BlockSize, 0, info.stream>>>(
        info.contact_tabular.viewer(),
        info.contact_element_ids,
        info.prev_positions,
        info.rest_positions,
        info.thicknesses,
        info.d_hats,
        info.PTs,
        info.EEs,
        info.PEs,
        info.PPs,
        info.lagged,
        info.dt,
        layout.pt_end,
        layout.ee_end,
        layout.pe_end,
        pp_end);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

void launch_ipc_simplex_frictional_contact_energy(const IPCSimplexFrictionalContactEnergyLaunchInfo& info)
{
    const auto layout = make_contact_type_contiguous_layout<IndexT>(
        info.PTs.size(), info.EEs.size(), info.PEs.size(), info.PPs.size());
    const IndexT pt_end = layout.pt_end;
    const IndexT ee_end = layout.ee_end;
    const IndexT pe_end = layout.pe_end;
    const IndexT pp_end = layout.pp_end;
    if(pp_end == 0)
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

    constexpr int BlockSize = 64;
    ipc_simplex_frictional_contact_energy_kernel<<<pp_end / BlockSize + (pp_end % BlockSize != 0), BlockSize, 0, info.stream>>>(
        info.contact_tabular.viewer(),
        info.contact_element_ids,
        info.positions,
        info.prev_positions,
        info.lagged,
        info.PTs,
        info.EEs,
        info.PEs,
        info.PPs,
        info.PT_energies,
        info.EE_energies,
        info.PE_energies,
        info.PP_energies,
        info.eps_velocity,
        info.dt,
        pt_end,
        ee_end,
        pe_end,
        pp_end);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

void launch_al_simplex_frictional_contact_lagged_init(const ALSimplexFrictionalContactLaggedInitLaunchInfo& info)
{
    const auto layout = make_contact_type_contiguous_layout<IndexT>(
        info.PTs.size(), info.EEs.size(), info.PEs.size(), info.PPs.size());
    const IndexT pp_end = layout.pp_end;
    if(pp_end == 0)
        return;

    constexpr int BlockSize = 64;
    const int     grid      = pp_end / BlockSize + (pp_end % BlockSize != 0);
    auto          launch    = [&]<bool ComputeLagged>()
    {
        al_simplex_frictional_contact_lagged_init_kernel<ComputeLagged>
            <<<grid, BlockSize, 0, info.stream>>>(info.contact_tabular.viewer(),
                                                  info.contact_element_ids,
                                                  info.prev_positions,
                                                  info.rest_positions,
                                                  info.thicknesses,
                                                  info.d_hats,
                                                  info.vert_inv_masses,
                                                  info.PTs,
                                                  info.EEs,
                                                  info.PEs,
                                                  info.PPs,
                                                  info.lagged,
                                                  info.al_states,
                                                  info.al_any_need_check,
                                                  info.warm_keys,
                                                  info.warm_verts,
                                                  info.warm_forces,
                                                  info.warm_mask,
                                                  info.warm_scale,
                                                  info.dt,
                                                  info.eps_velocity * info.dt,
                                                  layout.pt_end,
                                                  layout.ee_end,
                                                  layout.pe_end,
                                                  pp_end);
        CUDA_TOOL_CHECK(cudaGetLastError());
    };

    if(info.update_lagged)
        launch.operator()<true>();
    else
        launch.operator()<false>();
}

void launch_al_simplex_frictional_contact_energy(const ALSimplexFrictionalContactEnergyLaunchInfo& info)
{
    const auto layout = make_contact_type_contiguous_layout<IndexT>(
        info.PTs.size(), info.EEs.size(), info.PEs.size(), info.PPs.size());
    const IndexT pp_end = layout.pp_end;
    if(pp_end == 0)
        return;

    constexpr int BlockSize = 64;
    al_simplex_frictional_contact_energy_kernel<<<pp_end / BlockSize + (pp_end % BlockSize != 0), BlockSize, 0, info.stream>>>(
        info.contact_tabular.viewer(),
        info.contact_element_ids,
        info.positions,
        info.prev_positions,
        info.lagged,
        info.al_states,
        info.PTs,
        info.EEs,
        info.PEs,
        info.PPs,
        info.PT_energies,
        info.EE_energies,
        info.PE_energies,
        info.PP_energies,
        layout.pt_end,
        layout.ee_end,
        layout.pe_end,
        pp_end);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

void launch_al_simplex_frictional_contact_dual_update(const ALSimplexFrictionalContactDualUpdateLaunchInfo& info)
{
    const auto layout = make_contact_type_contiguous_layout<IndexT>(
        info.PTs.size(), info.EEs.size(), info.PEs.size(), info.PPs.size());
    const IndexT pp_end = layout.pp_end;
    if(pp_end == 0)
        return;

    constexpr int BlockSize = 64;
    al_simplex_frictional_contact_dual_update_kernel<<<pp_end / BlockSize + (pp_end % BlockSize != 0), BlockSize, 0, info.stream>>>(
        info.contact_tabular.viewer(),
        info.contact_element_ids,
        info.positions,
        info.prev_positions,
        info.lagged,
        info.PTs,
        info.EEs,
        info.PEs,
        info.PPs,
        info.al_states,
        info.al_residuals,
        info.eps_vh,
        layout.pt_end,
        layout.ee_end,
        layout.pe_end,
        pp_end);
    CUDA_TOOL_CHECK(cudaGetLastError());
}

void launch_al_simplex_frictional_contact_save_warm_start(const ALSimplexFrictionalContactSaveWarmStartLaunchInfo& info)
{
    const auto layout = make_contact_type_contiguous_layout<IndexT>(
        info.PTs.size(), info.EEs.size(), info.PEs.size(), info.PPs.size());
    const IndexT pp_end = layout.pp_end;
    if(pp_end == 0 || info.warm_mask == 0)
        return;

    constexpr int BlockSize = 64;
    const int     grid      = pp_end / BlockSize + (pp_end % BlockSize != 0);
    auto          launch    = [&]<bool UsePostDualLambda>()
    {
        al_simplex_frictional_contact_save_warm_kernel<UsePostDualLambda>
            <<<grid, BlockSize, 0, info.stream>>>(info.contact_tabular.viewer(),
                                                  info.contact_element_ids,
                                                  info.positions,
                                                  info.prev_positions,
                                                  info.lagged,
                                                  info.al_states,
                                                  info.PTs,
                                                  info.EEs,
                                                  info.PEs,
                                                  info.PPs,
                                                  info.warm_keys,
                                                  info.warm_verts,
                                                  info.warm_forces,
                                                  info.warm_mask,
                                                  layout.pt_end,
                                                  layout.ee_end,
                                                  layout.pe_end,
                                                  pp_end);
        CUDA_TOOL_CHECK(cudaGetLastError());
    };

    if(info.use_post_dual_lambda)
        launch.operator()<true>();
    else
        launch.operator()<false>();
}
}  // namespace uipc::backend::cuda
