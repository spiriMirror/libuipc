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
