/*
 * NVIDIA contributions: the combined d2Edx2 gradient/Hessian helper and
 * reuse of bending intermediates.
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
#include <finite_element/constitutions/discrete_shell_bending_reference.h>
#include <utils/dihedral_angle.h>
//ref: https://www.cs.columbia.edu/cg/pdfs/10_ds.pdf
namespace uipc::backend::cuda
{
namespace sym::discrete_shell_bending
{
#include "sym/discrete_shell_bending.inl"

    inline UIPC_GENERIC void compute_constants(Float&         L0,
                                               Float&         h_bar,
                                               Float&         theta_bar,
                                               Float&         V_bar,
                                               const Vector3& x0_bar,
                                               const Vector3& x1_bar,
                                               const Vector3& x2_bar,
                                               const Vector3& x3_bar,
                                               Float          thickness0,
                                               Float          thickness1,
                                               Float          thickness2,
                                               Float          thickness3)

    {
        detail::compute_discrete_shell_bending_reference(
            L0, h_bar, theta_bar, V_bar, x0_bar, x1_bar, x2_bar, x3_bar);
    }

    inline UIPC_GENERIC Float E(const Vector3& x0,
                                const Vector3& x1,
                                const Vector3& x2,
                                const Vector3& x3,
                                Float          L0,
                                Float          h_bar,
                                Float          theta_bar,
                                Float          kappa)
    {

        namespace DSB = sym::discrete_shell_bending;
        Float theta;
        dihedral_angle(x0, x1, x2, x3, theta);

        Float R;
        DSB::E(R, kappa, theta, theta_bar, L0, h_bar);

        return R;
    }

    inline UIPC_GENERIC void dEdx(Vector12&      G,
                                  const Vector3& x0,
                                  const Vector3& x1,
                                  const Vector3& x2,
                                  const Vector3& x3,
                                  Float          L0,
                                  Float          h_bar,
                                  Float          theta_bar,
                                  Float          kappa)
    {
        namespace DSB = sym::discrete_shell_bending;
        Float theta;
        dihedral_angle(x0, x1, x2, x3, theta);

        Float dEdtheta;
        DSB::dEdtheta(dEdtheta, kappa, theta, theta_bar, L0, h_bar);

        Vector12 dthetadx;
        dihedral_angle_gradient(x0, x1, x2, x3, dthetadx);

        G = dEdtheta * dthetadx;
    }

    inline UIPC_GENERIC void ddEddx(Matrix12x12&   H,
                                    const Vector3& x0,
                                    const Vector3& x1,
                                    const Vector3& x2,
                                    const Vector3& x3,
                                    Float          L0,
                                    Float          h_bar,
                                    Float          theta_bar,
                                    Float          kappa)
    {
        namespace DSB = sym::discrete_shell_bending;
        Float theta;
        dihedral_angle(x0, x1, x2, x3, theta);

        Float dEdtheta;
        DSB::dEdtheta(dEdtheta, kappa, theta, theta_bar, L0, h_bar);

        Float ddEddtheta;
        DSB::ddEddtheta(ddEddtheta, kappa, theta, theta_bar, L0, h_bar);

        Vector12 dthetadx;
        dihedral_angle_gradient(x0, x1, x2, x3, dthetadx);

        Matrix12x12 ddthetaddx;
        dihedral_angle_hessian(x0, x1, x2, x3, ddthetaddx);


        H = dthetadx * ddEddtheta * dthetadx.transpose() + dEdtheta * ddthetaddx;
    }

    template <typename Hessian>
    inline UIPC_GENERIC void d2Edx2(Vector12&      G,
                                    Hessian&       H,
                                    const Vector3& x0,
                                    const Vector3& x1,
                                    const Vector3& x2,
                                    const Vector3& x3,
                                    Float          L0,
                                    Float          h_bar,
                                    Float          theta_bar,
                                    Float          kappa)
    {
        namespace DSB = sym::discrete_shell_bending;
        Float theta;
        dihedral_angle(x0, x1, x2, x3, theta);

        Float dEdtheta;
        DSB::dEdtheta(dEdtheta, kappa, theta, theta_bar, L0, h_bar);

        Float ddEddtheta;
        DSB::ddEddtheta(ddEddtheta, kappa, theta, theta_bar, L0, h_bar);

        Vector12 dthetadx;
        dihedral_angle_gradient(x0, x1, x2, x3, dthetadx);
        G = dEdtheta * dthetadx;

        Matrix12x12 ddthetaddx;
        dihedral_angle_hessian(x0, x1, x2, x3, ddthetaddx);
        H = dthetadx * ddEddtheta * dthetadx.transpose() + dEdtheta * ddthetaddx;
    }

    template <typename Hessian>
    inline UIPC_GENERIC void d2Edx2_scaled(Vector12&      G,
                                           Hessian&       H,
                                           const Vector3& x0,
                                           const Vector3& x1,
                                           const Vector3& x2,
                                           const Vector3& x3,
                                           Float          L0,
                                           Float          h_bar,
                                           Float          theta_bar,
                                           Float          kappa,
                                           Float          scale)
    {
        namespace DSB = sym::discrete_shell_bending;
        dihedral_angle_fused_energy_derivatives(
            x0,
            x1,
            x2,
            x3,
            G,
            H,
            [&](Float theta, Float& dEdtheta, Float& ddEddtheta)
            {
                DSB::dEdtheta(dEdtheta, kappa, theta, theta_bar, L0, h_bar);
                DSB::ddEddtheta(ddEddtheta, kappa, theta, theta_bar, L0, h_bar);
                dEdtheta *= scale;
                ddEddtheta *= scale;
            });
    }

}  // namespace sym::discrete_shell_bending
}  // namespace uipc::backend::cuda
