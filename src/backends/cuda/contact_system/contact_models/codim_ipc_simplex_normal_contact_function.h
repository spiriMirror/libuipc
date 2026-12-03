/*
 * NVIDIA contributions: templated Hessian outputs for the PT/EE/PE/PP
 * barrier derivative routines, supporting strided PSD-projection workspaces.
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

#pragma once
#include <type_define.h>
#include <contact_system/contact_coeff.h>
#include <contact_system/contact_models/codim_ipc_contact_function.h>
#include <utils/four_vertex_translation_free_spd.h>

namespace uipc::backend::cuda
{
namespace sym::codim_ipc_simplex_contact
{
    inline __device__ Float PT_kappa(const cuda_tool::CDense2D<ContactCoeff>& table,
                                     const Vector4i& cids)
    {
        Float kappa = 0.0;
        for(int j = 1; j < 4; ++j)
        {
            ContactCoeff coeff = table(cids[0], cids[j]);
            kappa += coeff.kappa;
        }
        return kappa / 3.0;
    }

    inline __device__ Float EE_kappa(const cuda_tool::CDense2D<ContactCoeff>& table,
                                     const Vector4i& cids)
    {
        Float kappa = 0.0;
        for(int j = 0; j < 2; ++j)
        {
            for(int k = 2; k < 4; ++k)
            {
                ContactCoeff coeff = table(cids[j], cids[k]);
                kappa += coeff.kappa;
            }
        }
        return kappa / 4.0;
    }

    inline __device__ Float PE_kappa(const cuda_tool::CDense2D<ContactCoeff>& table,
                                     const Vector3i& cids)
    {
        Float kappa = 0.0;
        for(int j = 1; j < 3; ++j)
        {
            ContactCoeff coeff = table(cids[0], cids[j]);
            kappa += coeff.kappa;
        }
        return kappa / 2.0;
    }

    inline __device__ Float PP_kappa(const cuda_tool::CDense2D<ContactCoeff>& table,
                                     const Vector2i& cids)
    {
        ContactCoeff coeff = table(cids[0], cids[1]);
        return coeff.kappa;
    }


    inline __device__ Float PT_barrier_energy(Float          kappa,
                                              Float          d_hat,
                                              Float          thickness,
                                              const Vector3& P,
                                              const Vector3& T0,
                                              const Vector3& T1,
                                              const Vector3& T2)
    {
        using namespace codim_ipc_contact;
        using namespace distance;
        Float D;
        point_triangle_distance2(P, T0, T1, T2, D);
        Float B;
        KappaBarrier(B, kappa, D, d_hat, thickness);
        return B;
    }

    inline __device__ Float PT_barrier_energy(const Vector4i& flag,
                                              Float           kappa,
                                              Float           d_hat,
                                              Float           thickness,
                                              const Vector3&  P,
                                              const Vector3&  T0,
                                              const Vector3&  T1,
                                              const Vector3&  T2)
    {
        using namespace codim_ipc_contact;
        using namespace distance;
        Float D;
        point_triangle_distance2(flag, P, T0, T1, T2, D);
        Float B;
        KappaBarrier(B, kappa, D, d_hat, thickness);
        return B;
    }

    template <typename Hessian>
    inline __device__ void PT_barrier_gradient_hessian(Vector12&      G,
                                                       Hessian&       H,
                                                       Float          kappa,
                                                       Float          d_hat,
                                                       Float          thickness,
                                                       const Vector3& P,
                                                       const Vector3& T0,
                                                       const Vector3& T1,
                                                       const Vector3& T2)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D;
        point_triangle_distance2(P, T0, T1, T2, D);

        Vector12 GradD;
        point_triangle_distance2_gradient(P, T0, T1, T2, GradD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        //tex:
        //$$
        // G = \frac{\partial B}{\partial D} \frac{\partial D}{\partial x}
        //$$
        G = dBdD * GradD;

        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        Matrix12x12 HessD;
        point_triangle_distance2_hessian(P, T0, T1, T2, HessD);

        //tex:
        //$$
        // H = \frac{\partial^2 B}{\partial D^2} \frac{\partial D}{\partial x} \frac{\partial D}{\partial x}^T + \frac{\partial B}{\partial D} \frac{\partial^2 D}{\partial x^2}
        //$$
        H = ddBddD * GradD * GradD.transpose() + dBdD * HessD;
    }

    template <typename Hessian, typename HessScratch>
    inline __device__ void PT_barrier_gradient_hessian_with_scratch(Vector12& G,
                                                                    Hessian&  H,
                                                                    HessScratch& HessD,
                                                                    Float* h9_scratch,
                                                                    const Vector4i& flag,
                                                                    Float kappa,
                                                                    Float d_hat,
                                                                    Float thickness,
                                                                    const Vector3& P,
                                                                    const Vector3& T0,
                                                                    const Vector3& T1,
                                                                    const Vector3& T2)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D;
        point_triangle_distance2(flag, P, T0, T1, T2, D);

        Vector12 GradD;
        point_triangle_distance2_gradient(flag, P, T0, T1, T2, GradD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;

        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        point_triangle_distance2_hessian(flag, P, T0, T1, T2, HessD, h9_scratch);

        H = ddBddD * GradD * GradD.transpose() + dBdD * HessD;
    }

    template <int LanePitch, typename HessScratch>
    inline __device__ void PT_barrier_gradient_hessian_9d_with_scratch(
        Vector12&                      G,
        FixedBankSoAMap<9, LanePitch>& H9,
        Float&                         out_scale,
        HessScratch&                   HessD,
        Float*                         h9_scratch,
        const Vector4i&                flag,
        Float                          kappa,
        Float                          d_hat,
        Float                          thickness,
        const Vector3&                 P,
        const Vector3&                 T0,
        const Vector3&                 T1,
        const Vector3&                 T2)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D;
        point_triangle_distance2(flag, P, T0, T1, T2, D);

        Vector12 GradD;
        point_triangle_distance2_gradient(flag, P, T0, T1, T2, GradD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;

        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        point_triangle_distance2_hessian(flag, P, T0, T1, T2, HessD, h9_scratch);
        HessD = ddBddD * GradD * GradD.transpose() + dBdD * HessD;
        reduce_four_vertex_dense_to_9d_fixed_bank<LanePitch>(HessD, H9, out_scale, false);
    }

    template <typename Hessian>
    inline __device__ void PT_barrier_gradient_hessian(Vector12&       G,
                                                       Hessian&        H,
                                                       const Vector4i& flag,
                                                       Float           kappa,
                                                       Float           d_hat,
                                                       Float          thickness,
                                                       const Vector3& P,
                                                       const Vector3& T0,
                                                       const Vector3& T1,
                                                       const Vector3& T2)
    {
        Matrix12x12 HessD;
        PT_barrier_gradient_hessian_with_scratch(
            G, H, HessD, nullptr, flag, kappa, d_hat, thickness, P, T0, T1, T2);
    }

    inline __device__ void PT_barrier_gradient(Vector12&       G,
                                               const Vector4i& flag,
                                               Float           kappa,
                                               Float           d_hat,
                                               Float           thickness,
                                               const Vector3&  P,
                                               const Vector3&  T0,
                                               const Vector3&  T1,
                                               const Vector3&  T2)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D;
        point_triangle_distance2(flag, P, T0, T1, T2, D);

        Vector12 GradD;
        point_triangle_distance2_gradient(flag, P, T0, T1, T2, GradD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;
    }


    inline __device__ Float mollified_EE_barrier_energy(const Vector4i& flag,
                                                        Float           kappa,
                                                        Float           d_hat,
                                                        Float thickness,
                                                        const Vector3& t0_Ea0,
                                                        const Vector3& t0_Ea1,
                                                        const Vector3& t0_Eb0,
                                                        const Vector3& t0_Eb1,
                                                        const Vector3& Ea0,
                                                        const Vector3& Ea1,
                                                        const Vector3& Eb0,
                                                        const Vector3& Eb1)
    {
        // using mollifier to improve the smoothness of the edge-edge barrier
        using namespace codim_ipc_contact;
        using namespace distance;
        Float D;
        edge_edge_distance2(flag, Ea0, Ea1, Eb0, Eb1, D);
        Float B;
        KappaBarrier(B, kappa, D, d_hat, thickness);

        Float eps_x;
        edge_edge_mollifier_threshold(
            t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, static_cast<Float>(1e-3), eps_x);

        Float ek;
        edge_edge_mollifier(Ea0, Ea1, Eb0, Eb1, eps_x, ek);

        return ek * B;
    }

    template <typename Hessian, typename HessScratch>
    inline __device__ void mollified_EE_barrier_gradient_hessian_with_scratch(
        Vector12&       G,
        Hessian&        H,
        HessScratch&    HessD,
        Float*          h9_scratch,
        const Vector4i& flag,
        Float           kappa,
        Float           d_hat,
        Float           thickness,
        const Vector3&  t0_Ea0,
        const Vector3&  t0_Ea1,
        const Vector3&  t0_Eb0,
        const Vector3&  t0_Eb1,
        const Vector3&  Ea0,
        const Vector3&  Ea1,
        const Vector3&  Eb0,
        const Vector3&  Eb1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D;
        edge_edge_distance2(flag, Ea0, Ea1, Eb0, Eb1, D);

        //tex: $$ \nabla D$$
        Vector12 GradD;
        edge_edge_distance2_gradient(flag, Ea0, Ea1, Eb0, Eb1, GradD);

        //tex: $$ \nabla^2 D$$
        edge_edge_distance2_hessian(flag, Ea0, Ea1, Eb0, Eb1, HessD, h9_scratch);

        //tex: $$ \frac{\partial B}{\partial D} $$
        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        //tex: $$ \frac{\partial^2 B}{\partial D^2} $$
        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        //tex: $$ \nabla B = \frac{\partial B}{\partial D} \nabla D$$
        Vector12 GradB = dBdD * GradD;

        //tex: $$ \epsilon_x $$
        Float eps_x;
        edge_edge_mollifier_threshold(
            t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, static_cast<Float>(1e-3), eps_x);

        Float EECrossSqNorm;
        edge_edge_cross_norm2(Ea0, Ea1, Eb0, Eb1, EECrossSqNorm);

        const bool mollified = (EECrossSqNorm < eps_x);
        Float      ek        = Float(1);
        if(mollified)
            distance::details::EEM(EECrossSqNorm, eps_x, ek);

        // Single lockstep write into H (avoids duplicating the 12x12 Eigen
        // unroll and avoids executing H = ... twice under warp divergence).
        H = (ek * ddBddD) * GradD * GradD.transpose() + (ek * dBdD) * HessD;

        if(!mollified)
        {
            G = GradB;
            return;
        }

        Float B;
        KappaBarrier(B, kappa, D, d_hat, thickness);

        Float q_g;
        Float q_H;
        distance::details::g_EEM(EECrossSqNorm, eps_x, q_g);
        distance::details::H_EEM(EECrossSqNorm, eps_x, q_H);

        //tex: $$\nabla e_k$$
        Vector12 grad_c;
        edge_edge_cross_norm2_gradient(Ea0, Ea1, Eb0, Eb1, grad_c);
        Vector12 Gradek = q_g * grad_c;

        //tex:
        //$$
        // G = \nabla e_k B + e_k \nabla B
        //$$
        G = Gradek * B + ek * GradB;

        //tex: $$ \nabla^2 e_k B + \nabla e_k \nabla B^T + \nabla B \nabla e_k^T + e_k \nabla^2 B$$
        // Reuse HessD for cross-norm2 Hessian to avoid extra 12x12 stack matrices.
        edge_edge_cross_norm2_hessian(Ea0, Ea1, Eb0, Eb1, HessD);
        H += (B * q_g) * HessD + (B * q_H) * grad_c * grad_c.transpose()
             + Gradek * GradB.transpose() + GradB * Gradek.transpose();
    }

    template <int LanePitch, typename HessScratch>
    inline __device__ void mollified_EE_barrier_gradient_hessian_9d_with_scratch(
        Vector12&                      G,
        FixedBankSoAMap<9, LanePitch>& H9,
        Float&                         out_scale,
        HessScratch&                   HessD,
        Float*                         h9_scratch,
        const Vector4i&                flag,
        Float                          kappa,
        Float                          d_hat,
        Float                          thickness,
        const Vector3&                 t0_Ea0,
        const Vector3&                 t0_Ea1,
        const Vector3&                 t0_Eb0,
        const Vector3&                 t0_Eb1,
        const Vector3&                 Ea0,
        const Vector3&                 Ea1,
        const Vector3&                 Eb0,
        const Vector3&                 Eb1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D;
        edge_edge_distance2(flag, Ea0, Ea1, Eb0, Eb1, D);

        Vector12 GradD;
        edge_edge_distance2_gradient(flag, Ea0, Ea1, Eb0, Eb1, GradD);

        edge_edge_distance2_hessian(flag, Ea0, Ea1, Eb0, Eb1, HessD, h9_scratch);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        Vector12 GradB = dBdD * GradD;

        Float eps_x;
        edge_edge_mollifier_threshold(
            t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, static_cast<Float>(1e-3), eps_x);

        Float EECrossSqNorm;
        edge_edge_cross_norm2(Ea0, Ea1, Eb0, Eb1, EECrossSqNorm);

        const bool mollified = (EECrossSqNorm < eps_x);
        Float      ek        = Float(1);
        if(mollified)
            distance::details::EEM(EECrossSqNorm, eps_x, ek);

        HessD = (ek * ddBddD) * GradD * GradD.transpose() + (ek * dBdD) * HessD;
        reduce_four_vertex_dense_to_9d_fixed_bank<LanePitch>(HessD, H9, out_scale, false);

        if(!mollified)
        {
            G = GradB;
            return;
        }

        Float B;
        KappaBarrier(B, kappa, D, d_hat, thickness);

        Float q_g;
        Float q_H;
        distance::details::g_EEM(EECrossSqNorm, eps_x, q_g);
        distance::details::H_EEM(EECrossSqNorm, eps_x, q_H);

        Vector12 grad_c;
        edge_edge_cross_norm2_gradient(Ea0, Ea1, Eb0, Eb1, grad_c);
        Vector12 Gradek = q_g * grad_c;

        G = Gradek * B + ek * GradB;

        edge_edge_cross_norm2_hessian(Ea0, Ea1, Eb0, Eb1, HessD);
        HessD = (B * q_g) * HessD + (B * q_H) * grad_c * grad_c.transpose()
                + Gradek * GradB.transpose() + GradB * Gradek.transpose();
        reduce_four_vertex_dense_to_9d_fixed_bank<LanePitch>(HessD, H9, out_scale, true);
    }

    template <typename Hessian>
    inline __device__ void mollified_EE_barrier_gradient_hessian(Vector12& G,
                                                                 Hessian&  H,
                                                                 const Vector4i& flag,
                                                                 Float kappa,
                                                                 Float d_hat,
                                                                 Float thickness,
                                                                 const Vector3& t0_Ea0,
                                                                 const Vector3& t0_Ea1,
                                                                 const Vector3& t0_Eb0,
                                                                 const Vector3& t0_Eb1,
                                                                 const Vector3& Ea0,
                                                                 const Vector3& Ea1,
                                                                 const Vector3& Eb0,
                                                                 const Vector3& Eb1)
    {
        Matrix12x12 HessD;
        mollified_EE_barrier_gradient_hessian_with_scratch(
            G, H, HessD, nullptr, flag, kappa, d_hat, thickness, t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, Ea0, Ea1, Eb0, Eb1);
    }

    inline __device__ void mollified_EE_barrier_gradient(Vector12&       G,
                                                         const Vector4i& flag,
                                                         Float           kappa,
                                                         Float           d_hat,
                                                         Float thickness,
                                                         const Vector3& t0_Ea0,
                                                         const Vector3& t0_Ea1,
                                                         const Vector3& t0_Eb0,
                                                         const Vector3& t0_Eb1,
                                                         const Vector3& Ea0,
                                                         const Vector3& Ea1,
                                                         const Vector3& Eb0,
                                                         const Vector3& Eb1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D;
        edge_edge_distance2(flag, Ea0, Ea1, Eb0, Eb1, D);

        Vector12 GradD;
        edge_edge_distance2_gradient(flag, Ea0, Ea1, Eb0, Eb1, GradD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        Vector12 GradB = dBdD * GradD;

        Float eps_x;
        edge_edge_mollifier_threshold(
            t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, static_cast<Float>(1e-3), eps_x);

        Float EECrossSqNorm;
        edge_edge_cross_norm2(Ea0, Ea1, Eb0, Eb1, EECrossSqNorm);
        if(EECrossSqNorm >= eps_x)
        {
            G = GradB;
            return;
        }

        Float B;
        KappaBarrier(B, kappa, D, d_hat, thickness);

        Float ek;
        Float q_g;
        distance::details::EEM(EECrossSqNorm, eps_x, ek);
        distance::details::g_EEM(EECrossSqNorm, eps_x, q_g);

        Vector12 Gradek;
        edge_edge_cross_norm2_gradient(Ea0, Ea1, Eb0, Eb1, Gradek);
        Gradek *= q_g;

        G = Gradek * B + ek * GradB;
    }

    inline __device__ Float PE_barrier_energy(const Vector3i& flag,
                                              Float           kappa,
                                              Float           d_hat,
                                              Float           thickness,
                                              const Vector3&  P,
                                              const Vector3&  E0,
                                              const Vector3&  E1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;
        Float D = 0.0;
        point_edge_distance2(flag, P, E0, E1, D);
        Float E = 0.0;
        KappaBarrier(E, kappa, D, d_hat, thickness);
        return E;
    }

    template <typename Hessian, typename HessScratch>
    inline __device__ void PE_barrier_gradient_hessian_with_scratch(Vector9& G,
                                                                    Hessian& H,
                                                                    HessScratch& HessD,
                                                                    const Vector3i& flag,
                                                                    Float kappa,
                                                                    Float d_hat,
                                                                    Float thickness,
                                                                    const Vector3& P,
                                                                    const Vector3& E0,
                                                                    const Vector3& E1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D = 0.0;
        point_edge_distance2(flag, P, E0, E1, D);

        Vector9 GradD;
        point_edge_distance2_gradient(flag, P, E0, E1, GradD);

        point_edge_distance2_hessian(flag, P, E0, E1, HessD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;

        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        H = ddBddD * GradD * GradD.transpose() + dBdD * HessD;
    }

    template <int LanePitch, typename HessScratch>
    inline __device__ void PE_barrier_gradient_hessian_6d_with_scratch(
        Vector9&                       G,
        FixedBankSoAMap<6, LanePitch>& H6,
        Float&                         out_scale,
        HessScratch&                   HessD,
        const Vector3i&                flag,
        Float                          kappa,
        Float                          d_hat,
        Float                          thickness,
        const Vector3&                 P,
        const Vector3&                 E0,
        const Vector3&                 E1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D = 0.0;
        point_edge_distance2(flag, P, E0, E1, D);

        Vector9 GradD;
        point_edge_distance2_gradient(flag, P, E0, E1, GradD);

        point_edge_distance2_hessian(flag, P, E0, E1, HessD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;

        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        HessD = ddBddD * GradD * GradD.transpose() + dBdD * HessD;
        reduce_three_vertex_dense_to_6d_fixed_bank<LanePitch>(HessD, H6, out_scale);
    }

    template <typename Hessian>
    inline __device__ void PE_barrier_gradient_hessian(Vector9&        G,
                                                       Hessian&        H,
                                                       const Vector3i& flag,
                                                       Float           kappa,
                                                       Float           d_hat,
                                                       Float          thickness,
                                                       const Vector3& P,
                                                       const Vector3& E0,
                                                       const Vector3& E1)
    {
        Matrix9x9 HessD;
        PE_barrier_gradient_hessian_with_scratch(
            G, H, HessD, flag, kappa, d_hat, thickness, P, E0, E1);
    }

    inline __device__ void PE_barrier_gradient(Vector9&        G,
                                               const Vector3i& flag,
                                               Float           kappa,
                                               Float           d_hat,
                                               Float           thickness,
                                               const Vector3&  P,
                                               const Vector3&  E0,
                                               const Vector3&  E1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D = 0.0;
        point_edge_distance2(flag, P, E0, E1, D);

        Vector9 GradD;
        point_edge_distance2_gradient(flag, P, E0, E1, GradD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;
    }

    inline __device__ Float PP_barrier_energy(const Vector2i& flag,
                                              Float           kappa,
                                              Float           d_hat,
                                              Float           thickness,
                                              const Vector3&  P0,
                                              const Vector3&  P1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;
        Float D = 0.0;
        point_point_distance2(flag, P0, P1, D);
        Float E = 0.0;
        KappaBarrier(E, kappa, D, d_hat, thickness);
        return E;
    }

    template <typename Hessian, typename HessScratch>
    inline __device__ void PP_barrier_gradient_hessian_with_scratch(Vector6& G,
                                                                    Hessian& H,
                                                                    HessScratch& HessD,
                                                                    const Vector2i& flag,
                                                                    Float kappa,
                                                                    Float d_hat,
                                                                    Float thickness,
                                                                    const Vector3& P0,
                                                                    const Vector3& P1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D = 0.0;
        point_point_distance2(flag, P0, P1, D);

        Vector6 GradD;
        point_point_distance2_gradient(flag, P0, P1, GradD);

        point_point_distance2_hessian(flag, P0, P1, HessD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;

        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        H = ddBddD * GradD * GradD.transpose() + dBdD * HessD;
    }

    // Closed-form exact PSD Hessian for point-point barrier:
    // D = ||P0 - P1||^2, GradD = [2*d; -2*d], HessD = [[2I, -2I], [-2I, 2I]].
    // Thus H = [[M, -M], [-M, M]] with M = 2*dBdD*I + 4*ddBddD*(d*d^T).
    // Its non-zero eigenspace has exact eigenvalues:
    //   2 * (2*dBdD + 4*ddBddD*D) along [d_hat; -d_hat]
    //   2 * (2*dBdD)              perp to d (multiplicity 2).
    // Uses normalized d_hat_vec = d / sqrt(D) so M_psd never divides by D near
    // the barrier wall (preventing Inf * 0 = NaN).
    inline __device__ void PP_barrier_gradient_hessian_psd_direct(Vector3& G0,
                                                                  Matrix3x3& M_psd,
                                                                  Float kappa,
                                                                  Float d_hat,
                                                                  Float thickness,
                                                                  const Vector3& P0,
                                                                  const Vector3& P1)
    {
        using namespace codim_ipc_contact;

        const Vector3 d = P0 - P1;
        const Float   D = d.squaredNorm();

        if(barrier_inactive(D, d_hat, thickness) || kappa == Float(0))
        {
            G0.setZero();
            M_psd.setZero();
            return;
        }

        Float dBdD = Float(0);
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        Float ddBddD = Float(0);
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        G0 = (Float(2) * dBdD) * d;

        const Float alpha       = Float(2) * dBdD;
        const Float beta        = Float(4) * ddBddD;
        const Float lam_perp    = (alpha < Float(0)) ? Float(0) : alpha;
        const Float lam_par_raw = alpha + beta * D;
        const Float lam_par = (lam_par_raw < Float(0)) ? Float(0) : lam_par_raw;

        if(D > Float(0))
        {
            const Vector3 d_unit = d / std::sqrt(D);
            const Float lam_diff = (lam_par_raw >= Float(0) && alpha >= Float(0)) ?
                                       (beta * D) :
                                       (lam_par - lam_perp);
            M_psd = lam_diff * (d_unit * d_unit.transpose());
            M_psd.diagonal().array() += lam_perp;
        }
        else
        {
            M_psd = lam_perp * Matrix3x3::Identity();
        }
    }

    template <int N, typename DoubletView, typename TripletView>
    inline __device__ void write_zero_contact_gradient_hessian(const Eigen::Vector<IndexT, N>& stencil,
                                                               DoubletView& Gs,
                                                               IndexT g_offset,
                                                               TripletView& Hs,
                                                               IndexT h_offset)
    {
        const Vector3   zero_g = Vector3::Zero();
        const Matrix3x3 zero_h = Matrix3x3::Zero();
#pragma unroll
        for(int a = 0; a < N; ++a)
            Gs(g_offset + a).write(stencil(a), zero_g);
        IndexT slot = h_offset;
#pragma unroll
        for(int a = 0; a < N; ++a)
        {
#pragma unroll
            for(int b = a; b < N; ++b)
            {
                const IndexT ia = stencil(a);
                const IndexT ib = stencil(b);
                if(ia <= ib)
                    Hs(slot++).write(ia, ib, zero_h);
                else
                    Hs(slot++).write(ib, ia, zero_h);
            }
        }
    }

    // Write exact PSD PP barrier gradient and Hessian embedded into an N-vertex
    // contact stencil (N = 3 for degenerate PE, N = 4 for degenerate PT/EE).
    template <int N, typename DoubletView, typename TripletView>
    inline __device__ void PP_embedded_barrier_gradient_hessian_psd_write(
        const Eigen::Vector<IndexT, N>& stencil,
        const Vector2i&                 offsets,
        const Vector3&                  P0,
        const Vector3&                  P1,
        Float                           kappa,
        Float                           d_hat,
        Float                           thickness,
        DoubletView&                    Gs,
        IndexT                          g_offset,
        TripletView&                    Hs,
        IndexT                          h_offset)
    {
        Vector3   G0;
        Matrix3x3 M_psd;
        PP_barrier_gradient_hessian_psd_direct(G0, M_psd, kappa, d_hat, thickness, P0, P1);

        const int       o0     = offsets(0);
        const int       o1     = offsets(1);
        const Vector3   zero_g = Vector3::Zero();
        const Matrix3x3 zero_h = Matrix3x3::Zero();
        const Matrix3x3 neg_m  = -M_psd;

#pragma unroll
        for(int a = 0; a < N; ++a)
        {
            if(a == o0)
                Gs(g_offset + a).write(stencil(a), G0);
            else if(a == o1)
                Gs(g_offset + a).write(stencil(a), -G0);
            else
                Gs(g_offset + a).write(stencil(a), zero_g);
        }

        IndexT slot = h_offset;
#pragma unroll
        for(int a = 0; a < N; ++a)
        {
#pragma unroll
            for(int b = a; b < N; ++b)
            {
                const IndexT ia    = stencil(a);
                const IndexT ib    = stencil(b);
                const IndexT r_idx = ia <= ib ? ia : ib;
                const IndexT c_idx = ia <= ib ? ib : ia;
                if((a == o0 && b == o0) || (a == o1 && b == o1))
                    Hs(slot++).write(r_idx, c_idx, M_psd);
                else if((a == o0 && b == o1) || (a == o1 && b == o0))
                    Hs(slot++).write(r_idx, c_idx, neg_m);
                else
                    Hs(slot++).write(r_idx, c_idx, zero_h);
            }
        }
    }

    // Exact 3D+1D subspace PSD projection for point-edge (dim == 3) barrier:
    // D = ||r||^2 with r = (P - E0) - t*(E1 - E0), w = [1, -(1-t), -t], d1 = [0, -1, 1].
    // GradD = 2 * (w \otimes r), HessD = 2*(w*w^T \otimes I_3) - (2/L^2)*q*q^T
    // where q = w \otimes e + d1 \otimes r.
    // The binormal mode (w \otimes e3) decouples analytically with eigenvalue 2*dBdD*||w||^2,
    // leaving an exact 3x3 symmetric eigenproblem in span(w\otimes e2, d1\otimes e2, w\otimes e1).
    // Supports direct 3-vertex PE (TotalVerts = 3) and embedded PE inside PT/EE (TotalVerts = 4).
    template <int LanePitch, int TotalVerts, typename DoubletView, typename TripletView>
    inline __device__ bool PE_3d_barrier_gradient_hessian_psd_write(
        const Eigen::Vector<IndexT, TotalVerts>& stencil,
        const Vector3i&                          offsets,
        const Vector3&                           P,
        const Vector3&                           E0,
        const Vector3&                           E1,
        Float                                    kappa,
        Float                                    d_hat,
        Float                                    thickness,
        FixedBankSoAMap<3, LanePitch>&           M3_ws,
        DoubletView&                             Gs,
        IndexT                                   g_offset,
        TripletView&                             Hs,
        IndexT                                   h_offset)
    {
        using namespace codim_ipc_contact;

        const Vector3 e  = E1 - E0;
        const Float   L2 = e.squaredNorm();
        if(!(L2 > Float(0)))
            return false;

        const Vector3 p_e0 = P - E0;
        const Float   t    = p_e0.dot(e) / L2;
        const Vector3 r    = p_e0 - t * e;
        const Float   D    = r.squaredNorm();

        if(barrier_inactive(D, d_hat, thickness) || kappa == Float(0))
        {
            write_zero_contact_gradient_hessian<TotalVerts>(stencil, Gs, g_offset, Hs, h_offset);
            return true;
        }
        if(!(D > Float(0)))
            return false;

        Float dBdD = Float(0);
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);
        Float ddBddD = Float(0);
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        const Float w[3] = {Float(1), t - Float(1), -t};

        // Map local vertex slot 0..TotalVerts-1 -> PE active index 0..2 (or -1 if inactive).
        int act[TotalVerts];
        if constexpr(TotalVerts == 3)
        {
            act[0] = 0;
            act[1] = 1;
            act[2] = 2;
        }
        else
        {
#pragma unroll
            for(int a = 0; a < TotalVerts; ++a)
                act[a] = -1;
            act[offsets(0)] = 0;
            act[offsets(1)] = 1;
            act[offsets(2)] = 2;
        }

        const Vector3 g_base = (Float(2) * dBdD) * r;
        const Vector3 zero_g = Vector3::Zero();
#pragma unroll
        for(int a = 0; a < TotalVerts; ++a)
        {
            const int ia_pe = act[a];
            if constexpr(TotalVerts == 3)
                Gs(g_offset + a).write(stencil(a), w[ia_pe] * g_base);
            else
                Gs(g_offset + a).write(stencil(a), ia_pe >= 0 ? (w[ia_pe] * g_base) : zero_g);
        }

        const Float   L       = sqrt(L2);
        const Float   inv_L   = Float(1) / L;
        const Vector3 e1h     = e * inv_L;
        const Float   rn      = sqrt(D);
        const Vector3 e2h     = r / rn;
        const Float   gamma2  = fma(w[0], w[0], fma(w[1], w[1], w[2] * w[2]));
        const Float   gamma   = sqrt(gamma2);
        const Float   inv_g   = Float(1) / gamma;
        const Float   what[3] = {w[0] * inv_g, w[1] * inv_g, w[2] * inv_g};

        // d1 = [0, -1, 1]; orthonormalize against what.
        const Float alpha    = what[2] - what[1];
        const Float dp0      = -alpha * what[0];
        const Float dp1      = Float(-1) - alpha * what[1];
        const Float dp2      = Float(1) - alpha * what[2];
        const Float beta2    = fma(dp0, dp0, fma(dp1, dp1, dp2 * dp2));
        const Float inv_beta = rsqrt(beta2);
        const Float beta     = beta2 * inv_beta;
        const Float dhat_v[3] = {dp0 * inv_beta, dp1 * inv_beta, dp2 * inv_beta};

        // Extreme-scale overflow guard before forming M3.
        const Float max_b = fmax(fabs(dBdD), fabs(ddBddD));
        const Float scale = (isfinite(max_b) && max_b > Float(1e100)) ? max_b : Float(1);
        const Float inv_s = (scale != Float(1)) ? (Float(1) / scale) : Float(1);
        const Float dBdD_s   = dBdD * inv_s;
        const Float ddBddD_s = ddBddD * inv_s;

        const Float s  = rn * inv_L;
        const Float c0 = fma(Float(4) * D, ddBddD_s, Float(2) * dBdD_s);
        const Float c1 = Float(-2) * dBdD_s;
        const Float sa = s * alpha;
        const Float sb = s * beta;

        M3_ws(0, 0) = fma(c0, gamma2, c1 * sa * sa);
        M3_ws(1, 0) = c1 * sa * sb;
        M3_ws(2, 0) = c1 * sa * gamma;
        M3_ws(1, 1) = c1 * sb * sb;
        M3_ws(2, 1) = c1 * sb * gamma;
        M3_ws(2, 2) = Float(0);

        Vector3 evals;
        selfadjoint_evd_fixed_bank_shared<3, false>(M3_ws, evals);

        // Reconstruct symmetric P3 (6 unique scalars in registers).
        Float P00 = Float(0), P01 = Float(0), P02 = Float(0);
        Float P11 = Float(0), P12 = Float(0), P22 = Float(0);
#pragma unroll
        for(int k = 0; k < 3; ++k)
        {
            const Float ev = evals(k);
            const Float v0 = M3_ws(0, k);
            const Float v1 = M3_ws(1, k);
            const Float v2 = M3_ws(2, k);
            const Float w0 = ev * v0;
            const Float w1 = ev * v1;
            const Float w2 = ev * v2;
            P00            = fma(v0, w0, P00);
            P01            = fma(v0, w1, P01);
            P02            = fma(v0, w2, P02);
            P11            = fma(v1, w1, P11);
            P12            = fma(v1, w2, P12);
            P22            = fma(v2, w2, P22);
        }

        const Float lam3_raw = Float(2) * dBdD_s * gamma2;
        const Float lam3     = lam3_raw > Float(0) ? lam3_raw : Float(0);
        const Vector3 e3h = (lam3 > Float(0)) ? e1h.cross(e2h) : Vector3::Zero();

        const Matrix3x3 zero_h = Matrix3x3::Zero();
        IndexT          slot   = h_offset;
#pragma unroll
        for(int a = 0; a < TotalVerts; ++a)
        {
            const int pa = act[a];
#pragma unroll
            for(int b = a; b < TotalVerts; ++b)
            {
                const int    pb = act[b];
                const IndexT ia = stencil(a);
                const IndexT ib = stencil(b);
                if constexpr(TotalVerts == 4)
                {
                    if(pa < 0 || pb < 0)
                    {
                        if(ia <= ib)
                            Hs(slot++).write(ia, ib, zero_h);
                        else
                            Hs(slot++).write(ib, ia, zero_h);
                        continue;
                    }
                }
                const Float wa  = what[pa];
                const Float wb  = what[pb];
                const Float da  = dhat_v[pa];
                const Float db  = dhat_v[pb];
                const Float wab = wa * wb;
                const Float c22 =
                    fma(wab, P00, fma(fma(wa, db, da * wb), P01, (da * db) * P11));
                const Float   c21 = fma(wa, P02, da * P12) * wb;
                const Float   c12 = wa * fma(wb, P02, db * P12);
                const Float   c11 = wab * P22;
                const Vector3 rc0 = c11 * e1h + c21 * e2h;
                const Vector3 rc1 = c12 * e1h + c22 * e2h;

                Matrix3x3 H_ab;
                if(lam3 > Float(0))
                {
                    const Float c33 = wab * lam3;
#pragma unroll
                    for(int j = 0; j < 3; ++j)
#pragma unroll
                        for(int i = 0; i < 3; ++i)
                            H_ab(i, j) = fma(c33 * e3h(i),
                                             e3h(j),
                                             fma(rc0(i), e1h(j), rc1(i) * e2h(j)))
                                         * scale;
                }
                else
                {
#pragma unroll
                    for(int j = 0; j < 3; ++j)
#pragma unroll
                        for(int i = 0; i < 3; ++i)
                            H_ab(i, j) = fma(rc0(i), e1h(j), rc1(i) * e2h(j)) * scale;
                }

                if(ia <= ib)
                    Hs(slot++).write(ia, ib, H_ab);
                else
                    Hs(slot++).write(ib, ia, H_ab.transpose());
            }
        }
        return true;
    }

    // Exact 5D subspace PSD projection for dim == 4 point-triangle (IsEE = false)
    // and unmollified dim == 4 edge-edge (IsEE = true) barriers.
    // D = h^2 with h = r0 . n, n = (e1 x e2) / ||e1 x e2||.
    // Every term of GradD and HessD lies strictly inside the 5D orthonormal subspace
    //   span(H4 \otimes n, what \otimes eu, what \otimes ev),
    // reducing the 12x12 PSD projection to an exact 5x5 symmetric EVD with zero
    // local-memory HessD/H_PT/H_EE stack frames.
    template <bool IsEE, int LanePitch, typename DoubletView, typename TripletView>
    inline __device__ bool PT_EE_5d_barrier_gradient_hessian_psd_write(
        const Vector4i&                stencil,
        const Vector3&                 X0,
        const Vector3&                 X1,
        const Vector3&                 X2,
        const Vector3&                 X3,
        Float                          kappa,
        Float                          d_hat,
        Float                          thickness,
        FixedBankSoAMap<5, LanePitch>& M5_ws,
        DoubletView&                   Gs,
        IndexT                         g_offset,
        TripletView&                   Hs,
        IndexT                         h_offset)
    {
        using namespace codim_ipc_contact;
        using namespace four_vertex_translation_free_spd_detail;

        const Vector3 e1 = IsEE ? (X1 - X0) : (X2 - X1);
        const Vector3 e2 = IsEE ? (X3 - X2) : (X3 - X1);
        const Vector3 r0 = IsEE ? (X0 - X2) : (X0 - X1);

        const Vector3 N    = e1.cross(e2);
        const Float   A2   = N.squaredNorm();
        const Float   L1_2 = e1.squaredNorm();
        if(!(A2 > Float(0)) || !(L1_2 > Float(0)))
            return false;

        const Float   inv_A = rsqrt(A2);
        const Float   A     = A2 * inv_A;
        const Vector3 n     = N * inv_A;
        const Float   h     = r0.dot(n);
        const Float   D     = h * h;

        if(barrier_inactive(D, d_hat, thickness) || kappa == Float(0))
        {
            write_zero_contact_gradient_hessian<4>(stencil, Gs, g_offset, Hs, h_offset);
            return true;
        }

        Float dBdD = Float(0);
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);
        Float ddBddD = Float(0);
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        const Float   inv_L1 = rsqrt(L1_2);
        const Float   L1     = L1_2 * inv_L1;
        const Vector3 eu     = e1 * inv_L1;
        const Vector3 ev     = n.cross(eu);

        const Float b1u  = inv_L1;
        const Float b1v  = -e2.dot(eu) * inv_A;
        const Float b2v  = L1 * inv_A;
        const Float r0_u = r0.dot(eu);
        const Float r0_v = r0.dot(ev);

        Float w[4];
        if constexpr(!IsEE)
        {
            const Float beta1 = fma(r0_u, b1u, r0_v * b1v);
            const Float beta2 = r0_v * b2v;
            const Float beta0 = Float(1) - beta1 - beta2;
            w[0]              = Float(1);
            w[1]              = -beta0;
            w[2]              = -beta1;
            w[3]              = -beta2;
        }
        else
        {
            const Float s = -fma(r0_u, b1u, r0_v * b1v);
            const Float t = r0_v * b2v;
            w[0]          = Float(1) - s;
            w[1]          = s;
            w[2]          = t - Float(1);
            w[3]          = -t;
        }

        // Write exact gradient G_a = (2 * h * dBdD * w[a]) * n.
        const Vector3 g_base = (Float(2) * h * dBdD) * n;
#pragma unroll
        for(int a = 0; a < 4; ++a)
            Gs(g_offset + a).write(stencil(a), w[a] * g_base);

        const Float gw2 =
            fma(w[0], w[0], fma(w[1], w[1], fma(w[2], w[2], w[3] * w[3])));
        const Float inv_gw = rsqrt(gw2);
        const Float gw     = gw2 * inv_gw;
        const Float what[4] = {w[0] * inv_gw, w[1] * inv_gw, w[2] * inv_gw, w[3] * inv_gw};

        Float cw0, cw1, cw2;
        four_to_relative(w[0], w[1], w[2], w[3], cw0, cw1, cw2);
        const Float cw[3] = {Float(0.5) * cw0, Float(0.5) * cw1, Float(0.5) * cw2};

        // Constant Hadamard projections c1 = H4^T d1, c2 = H4^T d2.
        constexpr Float c1v[3] = {IsEE ? Float(0) : Float(-1),
                                  IsEE ? Float(-1) : Float(1),
                                  IsEE ? Float(-1) : Float(0)};
        constexpr Float c2v[3] = {
            IsEE ? Float(0) : Float(-1), IsEE ? Float(-1) : Float(0), Float(1)};

        // Extreme-scale overflow guard before forming M5.
        const Float max_b = fmax(fabs(dBdD), fabs(ddBddD));
        const Float scale = (isfinite(max_b) && max_b > Float(1e100)) ? max_b : Float(1);
        const Float inv_s = (scale != Float(1)) ? (Float(1) / scale) : Float(1);
        const Float dBdD_s   = dBdD * inv_s;
        const Float ddBddD_s = ddBddD * inv_s;

        const Float a_s  = fma(Float(4) * D, ddBddD_s, Float(2) * dBdD_s);
        const Float k_s  = Float(2) * h * dBdD_s;
        const Float kh_s = k_s * h;
        const Float kg_s = k_s * gw;
        const Float b11  = fma(b1u, b1u, b1v * b1v);
        const Float b12  = b1v * b2v;
        const Float b22  = b2v * b2v;

#pragma unroll
        for(int col = 0; col < 3; ++col)
        {
#pragma unroll
            for(int row = col; row < 3; ++row)
            {
                const Float geom = fma(b11,
                                       c1v[row] * c1v[col],
                                       fma(b12,
                                           fma(c1v[row], c2v[col], c2v[row] * c1v[col]),
                                           b22 * c2v[row] * c2v[col]));
                M5_ws(row, col)  = fma(a_s, cw[row] * cw[col], -kh_s * geom);
            }
            M5_ws(3, col) = -kg_s * (b1u * c1v[col]);
            M5_ws(4, col) = -kg_s * fma(b1v, c1v[col], b2v * c2v[col]);
        }
        M5_ws(3, 3) = Float(0);
        M5_ws(4, 3) = Float(0);
        M5_ws(4, 4) = Float(0);

        Vector<Float, 5> evals;
        selfadjoint_evd_fixed_bank_shared<5, false>(M5_ws, evals);

        // Reconstruct symmetric P5 (15 unique scalars in registers).
        Float P5[5][5];
#pragma unroll
        for(int c = 0; c < 5; ++c)
        {
#pragma unroll
            for(int r = c; r < 5; ++r)
            {
                Float acc = Float(0);
#pragma unroll
                for(int k = 0; k < 5; ++k)
                    acc = fma(M5_ws(r, k), evals(k) * M5_ws(c, k), acc);
                P5[r][c] = acc;
                P5[c][r] = acc;
            }
        }

        // Lift P5[0..2][0..2] -> Snn[4][4] via two-stage 4-vertex Hadamard transform.
        Float T[4][3];
#pragma unroll
        for(int q = 0; q < 3; ++q)
        {
            Float t0, t1, t2, t3;
            relative_to_four(P5[0][q], P5[1][q], P5[2][q], t0, t1, t2, t3);
            T[0][q] = Float(0.5) * t0;
            T[1][q] = Float(0.5) * t1;
            T[2][q] = Float(0.5) * t2;
            T[3][q] = Float(0.5) * t3;
        }
        Float Snn[4][4];
#pragma unroll
        for(int a = 0; a < 4; ++a)
        {
            Float s0, s1, s2, s3;
            relative_to_four(T[a][0], T[a][1], T[a][2], s0, s1, s2, s3);
            Snn[a][0] = Float(0.5) * s0;
            Snn[a][1] = Float(0.5) * s1;
            Snn[a][2] = Float(0.5) * s2;
            Snn[a][3] = Float(0.5) * s3;
        }

        Float snu[4];
        {
            Float s0, s1, s2, s3;
            relative_to_four(P5[0][3], P5[1][3], P5[2][3], s0, s1, s2, s3);
            snu[0] = Float(0.5) * s0;
            snu[1] = Float(0.5) * s1;
            snu[2] = Float(0.5) * s2;
            snu[3] = Float(0.5) * s3;
        }
        Float snv[4];
        {
            Float s0, s1, s2, s3;
            relative_to_four(P5[0][4], P5[1][4], P5[2][4], s0, s1, s2, s3);
            snv[0] = Float(0.5) * s0;
            snv[1] = Float(0.5) * s1;
            snv[2] = Float(0.5) * s2;
            snv[3] = Float(0.5) * s3;
        }

        const Float Puu = P5[3][3];
        const Float Puv = P5[3][4];
        const Float Pvv = P5[4][4];

        IndexT slot = h_offset;
#pragma unroll
        for(int a = 0; a < 4; ++a)
        {
            const Float wa = what[a];
#pragma unroll
            for(int b = a; b < 4; ++b)
            {
                const Float   wb  = what[b];
                const Float   wab = wa * wb;
                const Vector3 rc0 =
                    Snn[a][b] * n + (wa * snu[b]) * eu + (wa * snv[b]) * ev;
                const Vector3 rc1 =
                    (snu[a] * wb) * n + (wab * Puu) * eu + (wab * Puv) * ev;
                const Vector3 rc2 =
                    (snv[a] * wb) * n + (wab * Puv) * eu + (wab * Pvv) * ev;

                Matrix3x3 H_ab;
#pragma unroll
                for(int j = 0; j < 3; ++j)
#pragma unroll
                    for(int i = 0; i < 3; ++i)
                        H_ab(i, j) =
                            fma(rc0(i), n(j), fma(rc1(i), eu(j), rc2(i) * ev(j))) * scale;

                const IndexT ia = stencil(a);
                const IndexT ib = stencil(b);
                if(ia <= ib)
                    Hs(slot++).write(ia, ib, H_ab);
                else
                    Hs(slot++).write(ib, ia, H_ab.transpose());
            }
        }
        return true;
    }

    // Zero-stack direct-to-H9 mollified (or mixed-warp) EE barrier gradient + PSD
    // Hessian assembly. Builds the 45 lower-triangle entries of Q^T H Q directly
    // in shared memory H9 from exact analytical PP/PE/EE + cross-norm2 formulas
    // (eliminating 12x12 HessD[144], h9_buf[81], H_EE, H_PE3D, H_EECN2, and
    // double Hadamard reductions), then runs 9D EVD + streaming direct lift.
    template <int LanePitch, typename DoubletView, typename TripletView>
    inline __device__ void mollified_EE_barrier_gradient_hessian_9d_direct_write(
        const Vector4i&                stencil,
        const Vector4i&                flag,
        Float                          kappa,
        Float                          d_hat,
        Float                          thickness,
        const Vector3&                 t0_Ea0,
        const Vector3&                 t0_Ea1,
        const Vector3&                 t0_Eb0,
        const Vector3&                 t0_Eb1,
        const Vector3&                 E0,
        const Vector3&                 E1,
        const Vector3&                 E2,
        const Vector3&                 E3,
        FixedBankSoAMap<9, LanePitch>& H9,
        DoubletView&                   Gs,
        IndexT                         g_offset,
        TripletView&                   Hs,
        IndexT                         h_offset)
    {
        using namespace codim_ipc_contact;
        using namespace distance;
        using namespace four_vertex_translation_free_spd_detail;

        const Vector3 verts[4] = {E0, E1, E2, E3};
        const IndexT  dim      = detail::active_count(flag);

        // Compute distance D and geometric ingredients per active dim (2, 3, or 4).
        Float   D     = Float(0);
        Float   w4[4] = {Float(0), Float(0), Float(0), Float(0)};
        Vector3 g_vec = Vector3::Zero();  // GradD_a = w4[a] * g_vec

        // Extra geometric data for dim == 3 (PE) and dim == 4 (EE)
        Float   d1_4[4]  = {Float(0), Float(0), Float(0), Float(0)};
        Vector3 pe_e     = Vector3::Zero();
        Float   pe_invL2 = Float(0);

        Vector3 ee_n  = Vector3::Zero();
        Vector3 ee_b1 = Vector3::Zero();
        Vector3 ee_b2 = Vector3::Zero();
        Float   ee_h  = Float(0);

        if(dim == 2)
        {
            const Vector2i offs = detail::pp_from_ee(flag);
            const Vector3  d    = verts[offs(0)] - verts[offs(1)];
            D                   = d.squaredNorm();
            w4[offs(0)]         = Float(1);
            w4[offs(1)]         = Float(-1);
            g_vec               = Float(2) * d;
        }
        else if(dim == 3)
        {
            const Vector3i offs = detail::pe_from_ee(flag);
            const Vector3& P    = verts[offs(0)];
            const Vector3& P1   = verts[offs(1)];
            const Vector3& P2   = verts[offs(2)];
            pe_e                = P2 - P1;
            const Float L2      = pe_e.squaredNorm();
            pe_invL2            = Float(1) / L2;
            const Vector3 p_e0  = P - P1;
            const Float   t     = p_e0.dot(pe_e) * pe_invL2;
            const Vector3 r     = p_e0 - t * pe_e;
            D                   = r.squaredNorm();
            w4[offs(0)]         = Float(1);
            w4[offs(1)]         = t - Float(1);
            w4[offs(2)]         = -t;
            d1_4[offs(1)]       = Float(-1);
            d1_4[offs(2)]       = Float(1);
            g_vec               = Float(2) * r;
        }
        else
        {
            const Vector3 e1    = E1 - E0;
            const Vector3 e2    = E3 - E2;
            const Vector3 r0    = E0 - E2;
            const Vector3 N     = e1.cross(e2);
            const Float   A2    = N.squaredNorm();
            const Float   inv_A = rsqrt(A2);
            ee_n                = N * inv_A;
            ee_h                = r0.dot(ee_n);
            D                   = ee_h * ee_h;
            ee_b1               = e2.cross(ee_n) * inv_A;
            ee_b2               = ee_n.cross(e1) * inv_A;
            const Float s       = -r0.dot(ee_b1);
            const Float t       = r0.dot(ee_b2);
            w4[0]               = Float(1) - s;
            w4[1]               = s;
            w4[2]               = t - Float(1);
            w4[3]               = -t;
            g_vec               = (Float(2) * ee_h) * ee_n;
        }

        if(barrier_inactive(D, d_hat, thickness) || kappa == Float(0))
        {
            write_zero_contact_gradient_hessian<4>(stencil, Gs, g_offset, Hs, h_offset);
            return;
        }

        Float dBdD = Float(0);
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);
        Float ddBddD = Float(0);
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);

        Float eps_x;
        edge_edge_mollifier_threshold(
            t0_Ea0, t0_Ea1, t0_Eb0, t0_Eb1, static_cast<Float>(1e-3), eps_x);
        const Vector3 e1            = E1 - E0;
        const Vector3 e2            = E3 - E2;
        const Float   EECrossSqNorm = e1.cross(e2).squaredNorm();
        const bool    mollified     = (EECrossSqNorm < eps_x);

        Float   ek  = Float(1);
        Float   B   = Float(0);
        Float   q_g = Float(0);
        Float   q_H = Float(0);
        Vector3 gc1 = Vector3::Zero();
        Vector3 gc2 = Vector3::Zero();
        if(mollified)
        {
            distance::details::EEM(EECrossSqNorm, eps_x, ek);
            KappaBarrier(B, kappa, D, d_hat, thickness);
            distance::details::g_EEM(EECrossSqNorm, eps_x, q_g);
            distance::details::H_EEM(EECrossSqNorm, eps_x, q_H);

            const Float e11 = e1.squaredNorm();
            const Float e22 = e2.squaredNorm();
            const Float e12 = e1.dot(e2);
            gc1             = Float(2) * (e22 * e1 - e12 * e2);
            gc2             = Float(2) * (e11 * e2 - e12 * e1);
        }

        // Write unscaled gradient G_a = ek * dBdD * w4[a] * g_vec + B * q_g * gc_a.
        {
            const Vector3 gb_base = (ek * dBdD) * g_vec;
            if(!mollified)
            {
#pragma unroll
                for(int a = 0; a < 4; ++a)
                    Gs(g_offset + a).write(stencil(a), w4[a] * gb_base);
            }
            else
            {
                const Float   Bqg = B * q_g;
                const Vector3 t1  = Bqg * gc1;
                const Vector3 t2  = Bqg * gc2;
                Gs(g_offset + 0).write(stencil(0), w4[0] * gb_base - t1);
                Gs(g_offset + 1).write(stencil(1), w4[1] * gb_base + t1);
                Gs(g_offset + 2).write(stencil(2), w4[2] * gb_base - t2);
                Gs(g_offset + 3).write(stencil(3), w4[3] * gb_base + t2);
            }
        }

        // Extreme-scale overflow guard before forming H9.
        const Float max_b = fmax(fabs(B), fmax(fabs(dBdD), fabs(ddBddD)));
        const Float scale = (isfinite(max_b) && max_b > Float(1e100)) ? max_b : Float(1);
        const Float inv_s = (scale != Float(1)) ? (Float(1) / scale) : Float(1);
        const Float B_s   = B * inv_s;
        const Float dBdD_s   = dBdD * inv_s;
        const Float ddBddD_s = ddBddD * inv_s;

        // Hadamard transform wt = Q^T * w4 (3 scalars).
        Float wt0, wt1, wt2;
        four_to_relative(w4[0], w4[1], w4[2], w4[3], wt0, wt1, wt2);
        const Float wt[3] = {Float(0.5) * wt0, Float(0.5) * wt1, Float(0.5) * wt2};

        // 1) Write barrier Hessian Q^T * (ek * (ddBddD*g*g^T + dBdD*HessD)) * Q
        //    into lower triangle of H9.
        const Float ek_dB  = ek * dBdD_s;
        const Float ek_ddB = ek * ddBddD_s;

        if(dim == 2)
        {
            const Float alpha = Float(2) * ek_dB;
            const Float beta = ek_ddB;  // g_vec = 2*d -> g_vec * g_vec^T = 4*d*d^T
            Matrix3x3 M;
#pragma unroll
            for(int j = 0; j < 3; ++j)
#pragma unroll
                for(int i = 0; i < 3; ++i)
                    M(i, j) = beta * g_vec(i) * g_vec(j) + (i == j ? alpha : Float(0));

#pragma unroll
            for(int q = 0; q < 3; ++q)
            {
#pragma unroll
                for(int p = q; p < 3; ++p)
                {
                    const Float wpwq = wt[p] * wt[q];
#pragma unroll
                    for(int j = 0; j < 3; ++j)
                    {
                        const int col     = 3 * q + j;
                        const int i_start = (p == q) ? j : 0;
                        for(int i = i_start; i < 3; ++i)
                            H9(3 * p + i, col) = wpwq * M(i, j);
                    }
                }
            }
        }
        else if(dim == 3)
        {
            Float dt0, dt1, dt2;
            four_to_relative(d1_4[0], d1_4[1], d1_4[2], d1_4[3], dt0, dt1, dt2);
            const Float dt[3] = {Float(0.5) * dt0, Float(0.5) * dt1, Float(0.5) * dt2};

            const Float   alpha = Float(2) * ek_dB;
            const Float   qcoef = Float(-2) * ek_dB * pe_invL2;
            const Vector3 r     = Float(0.5) * g_vec;

            Float q9[9];
#pragma unroll
            for(int m = 0; m < 3; ++m)
#pragma unroll
                for(int i = 0; i < 3; ++i)
                    q9[3 * m + i] = fma(wt[m], pe_e(i), dt[m] * r(i));

            Matrix3x3 M;
#pragma unroll
            for(int j = 0; j < 3; ++j)
#pragma unroll
                for(int i = 0; i < 3; ++i)
                    M(i, j) = ek_ddB * g_vec(i) * g_vec(j) + (i == j ? alpha : Float(0));

#pragma unroll
            for(int q = 0; q < 3; ++q)
            {
#pragma unroll
                for(int p = q; p < 3; ++p)
                {
                    const Float wpwq = wt[p] * wt[q];
#pragma unroll
                    for(int j = 0; j < 3; ++j)
                    {
                        const int   col     = 3 * q + j;
                        const Float q_col   = qcoef * q9[col];
                        const int   i_start = (p == q) ? j : 0;
                        for(int i = i_start; i < 3; ++i)
                            H9(3 * p + i, col) =
                                fma(q9[3 * p + i], q_col, wpwq * M(i, j));
                    }
                }
            }
        }
        else  // dim == 4
        {
            constexpr Float c1[3] = {Float(0), Float(-1), Float(-1)};
            constexpr Float c2[3] = {Float(0), Float(-1), Float(1)};

            const Float a_s  = fma(Float(4) * D, ek_ddB, Float(2) * ek_dB);
            const Float k_s  = Float(2) * ee_h * ek_dB;
            const Float kh_s = k_s * ee_h;
            const Float b11  = ee_b1.squaredNorm();
            const Float b12  = ee_b1.dot(ee_b2);
            const Float b22  = ee_b2.squaredNorm();

#pragma unroll
            for(int q = 0; q < 3; ++q)
            {
#pragma unroll
                for(int p = q; p < 3; ++p)
                {
                    const Float geom =
                        fma(b11,
                            c1[p] * c1[q],
                            fma(b12, fma(c1[p], c2[q], c2[p] * c1[q]), b22 * c2[p] * c2[q]));
                    const Float sn = fma(a_s, wt[p] * wt[q], -kh_s * geom);
                    const Vector3 vp = (-k_s * wt[p]) * (c1[q] * ee_b1 + c2[q] * ee_b2);
                    const Vector3 vq = (-k_s * wt[q]) * (c1[p] * ee_b1 + c2[p] * ee_b2);
#pragma unroll
                    for(int j = 0; j < 3; ++j)
                    {
                        const int col     = 3 * q + j;
                        const int i_start = (p == q) ? j : 0;
                        for(int i = i_start; i < 3; ++i)
                        {
                            H9(3 * p + i, col) =
                                fma(sn * ee_n(i),
                                    ee_n(j),
                                    fma(ee_n(i), vq(j), vp(i) * ee_n(j)));
                        }
                    }
                }
            }
        }

        // 2) Add mollifier terms directly into lower triangle of H9 (mode 0 of gc9/Hc9 is zero).
        //    In Hadamard coordinates u1 = -0.5*(e1+e2), u2 = -0.5*(e1-e2),
        //    ||e1 x e2||^2 = 4 ||u1 x u2||^2, so with s = e1+e2, d = e1-e2:
        //      Hc(1,1) = 2*(||d||^2 I - d d^T),
        //      Hc(2,2) = 2*(||s||^2 I - s s^T),
        //      Hc(2,1) = 2*(2 d s^T - s d^T - (s.d) I).
        if(mollified)
        {
            const Vector3 s    = e1 + e2;
            const Vector3 d    = e1 - e2;
            const Float   ss   = s.squaredNorm();
            const Float   dd   = d.squaredNorm();
            const Float   sd   = s.dot(d);
            const Float   Bqg  = B_s * q_g;
            const Float   Bqg2 = Float(2) * Bqg;
            const Float   BqH  = B_s * q_H;

            // gB9[3*m + i] = dBdD_s * wt[m] * g_vec(i)
            // gc9[0..2] = 0, gc9[3..5] = -(gc1 + gc2), gc9[6..8] = -(gc1 - gc2)
            const Vector3 gc_m1 = -(gc1 + gc2);
            const Vector3 gc_m2 = -(gc1 - gc2);
            const Vector3 gB_v  = dBdD_s * g_vec;

            // Cross terms between modes (1, 2) and mode 0: gEk9[r] * gB9[c]
            {
                const Float w0qg = wt[0] * q_g;
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
                    const Float gBc = w0qg * gB_v(j);
#pragma unroll
                    for(int i = 0; i < 3; ++i)
                    {
                        H9(3 + i, j) = fma(gc_m1(i), gBc, H9(3 + i, j));
                        H9(6 + i, j) = fma(gc_m2(i), gBc, H9(6 + i, j));
                    }
                }
            }

            // (1, 1) lower triangle
            {
                const Float w1qg = wt[1] * q_g;
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
                    for(int i = j; i < 3; ++i)
                    {
                        const Float hc = (i == j ? dd : Float(0)) - d(i) * d(j);
                        const Float r1 = BqH * gc_m1(i) * gc_m1(j);
                        const Float cr =
                            w1qg * fma(gc_m1(i), gB_v(j), gB_v(i) * gc_m1(j));
                        H9(3 + i, 3 + j) += fma(Bqg2, hc, r1 + cr);
                    }
                }
            }

            // (2, 1) full 3x3 block
            {
                const Float w1qg = wt[1] * q_g;
                const Float w2qg = wt[2] * q_g;
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
#pragma unroll
                    for(int i = 0; i < 3; ++i)
                    {
                        const Float hc = fma(Float(2) * d(i), s(j), -s(i) * d(j))
                                         - (i == j ? sd : Float(0));
                        const Float r1 = BqH * gc_m2(i) * gc_m1(j);
                        const Float cr =
                            fma(w1qg * gc_m2(i), gB_v(j), (w2qg * gB_v(i)) * gc_m1(j));
                        H9(6 + i, 3 + j) += fma(Bqg2, hc, r1 + cr);
                    }
                }
            }

            // (2, 2) lower triangle
            {
                const Float w2qg = wt[2] * q_g;
#pragma unroll
                for(int j = 0; j < 3; ++j)
                {
                    for(int i = j; i < 3; ++i)
                    {
                        const Float hc = (i == j ? ss : Float(0)) - s(i) * s(j);
                        const Float r1 = BqH * gc_m2(i) * gc_m2(j);
                        const Float cr =
                            w2qg * fma(gc_m2(i), gB_v(j), gB_v(i) * gc_m2(j));
                        H9(6 + i, 6 + j) += fma(Bqg2, hc, r1 + cr);
                    }
                }
            }
        }

        project_four_vertex_9d_fixed_bank_and_write_direct<LanePitch>(
            H9, scale, stencil, Hs, h_offset);
    }

    template <typename Hessian>
    inline __device__ void PP_barrier_gradient_hessian(Vector6&        G,
                                                       Hessian&        H,
                                                       const Vector2i& flag,
                                                       Float           kappa,
                                                       Float           d_hat,
                                                       Float          thickness,
                                                       const Vector3& P0,
                                                       const Vector3& P1)
    {
        Matrix6x6 HessD;
        PP_barrier_gradient_hessian_with_scratch(
            G, H, HessD, flag, kappa, d_hat, thickness, P0, P1);
    }

    inline __device__ void PP_barrier_gradient(Vector6&        G,
                                               const Vector2i& flag,
                                               Float           kappa,
                                               Float           d_hat,
                                               Float           thickness,
                                               const Vector3&  P0,
                                               const Vector3&  P1)
    {
        using namespace codim_ipc_contact;
        using namespace distance;

        Float D = 0.0;
        point_point_distance2(flag, P0, P1, D);

        Vector6 GradD;
        point_point_distance2_gradient(flag, P0, P1, GradD);

        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);

        G = dBdD * GradD;
    }

    inline __device__ void PT_barrier_pGpkappa(
        Vector12& pGpkappa, Float kappa, const Vector12& X, Float d_hat, Float thickness)
    {
        namespace CIC = codim_ipc_contact;
        Float D;
        distance::point_triangle_distance2<Float>(
            X.segment<3>(0), X.segment<3>(3), X.segment<3>(6), X.segment<3>(9), D);
        Vector12 dDdx;
        distance::point_triangle_distance2_gradient<Float>(
            X.segment<3>(0), X.segment<3>(3), X.segment<3>(6), X.segment<3>(9), dDdx);
        Float dBdD = CIC::d_KappaBarrierGradient_d_kappa(D, d_hat, thickness);
        pGpkappa   = dBdD * dDdx;
    }

    inline __device__ void EE_barrier_pGpkappa(
        Vector12& pGpkappa, Float kappa, const Vector12& X, Float d_hat, Float thickness)
    {
        namespace CIC = codim_ipc_contact;
        Float D;
        distance::edge_edge_distance2<Float>(
            X.segment<3>(0), X.segment<3>(3), X.segment<3>(6), X.segment<3>(9), D);
        Vector12 dDdx;
        distance::edge_edge_distance2_gradient<Float>(
            X.segment<3>(0), X.segment<3>(3), X.segment<3>(6), X.segment<3>(9), dDdx);
        Float dBdD = CIC::d_KappaBarrierGradient_d_kappa(D, d_hat, thickness);
        pGpkappa   = dBdD * dDdx;
    }

    inline __device__ void PE_barrier_pGpkappa(
        Vector9& pGpkappa, Float kappa, const Vector9& X, Float d_hat, Float thickness)
    {
        namespace CIC = codim_ipc_contact;
        Float D;
        distance::point_edge_distance2<Float>(
            X.segment<3>(0), X.segment<3>(3), X.segment<3>(6), D);
        Vector9 dDdx;
        distance::point_edge_distance2_gradient<Float>(
            X.segment<3>(0), X.segment<3>(3), X.segment<3>(6), dDdx);
        Float dBdD = CIC::d_KappaBarrierGradient_d_kappa(D, d_hat, thickness);
        pGpkappa   = dBdD * dDdx;
    }

    inline __device__ void PP_barrier_pGpkappa(
        Vector6& pGpkappa, Float kappa, const Vector6& X, Float d_hat, Float thickness)
    {
        namespace CIC = codim_ipc_contact;
        Float D;
        distance::point_point_distance2<Float>(X.segment<3>(0), X.segment<3>(3), D);
        Vector6 dDdx;
        distance::point_point_distance2_gradient<Float>(X.segment<3>(0), X.segment<3>(3), dDdx);
        //tex:
        //$$
        //G = \frac{\partial(\kappa B)} {\partial x} = \kappa \frac{\partial B} {\partial x}
        //$$
        //
        //$$
        //\frac{\partial G}{\partial \kappa} = \frac{\partial B}{\partial x} = (\frac{\partial B}{\partial D}) \frac{\partial D}{\partial x}
        //$$
        Float dBdD = CIC::d_KappaBarrierGradient_d_kappa(D, d_hat, thickness);
        pGpkappa   = dBdD * dDdx;
    }
}  // namespace sym::codim_ipc_simplex_contact
}  // namespace uipc::backend::cuda
