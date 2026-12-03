/*
 * NVIDIA contributions: the combined d2Edx2 gradient/Hessian helper and
 * reuse of plastic-bending intermediates.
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
#include <utils/sym_pow.h>
#include <cmath>

namespace uipc::backend::cuda
{
namespace sym::stress_plastic_discrete_shell_bending
{
    template <typename T>
    inline UIPC_GENERIC constexpr T pi()
    {
        return static_cast<T>(3.14159265358979323846264338327950288);
    }

    template <typename T>
    inline UIPC_GENERIC constexpr T plasticity_write_threshold()
    {
        return static_cast<T>(1e-6);
    }

    template <typename T>
    inline UIPC_GENERIC constexpr T dihedral_guard_eps()
    {
        return static_cast<T>(1e-12);
    }

    template <typename T>
    inline UIPC_GENERIC bool is_finite_scalar(T v)
    {
        return isfinite(v);
    }

    template <typename T>
    inline UIPC_GENERIC T abs_value(T v)
    {
        return v < T(0) ? -v : v;
    }

    template <typename T>
    inline UIPC_GENERIC T max_value(T a, T b)
    {
        return a < b ? b : a;
    }

    template <typename T>
    inline UIPC_GENERIC T sign_value(T v)
    {
        return v >= T(0) ? T(1) : T(-1);
    }

    template <typename T>
    inline UIPC_GENERIC bool is_finite_vec3(const Eigen::Matrix<T, 3, 1>& v)
    {
        return is_finite_scalar(v[0]) && is_finite_scalar(v[1])
               && is_finite_scalar(v[2]);
    }

    template <typename T>
    inline UIPC_GENERIC T wrap_angle(T angle)
    {
        constexpr T Pi    = pi<T>();
        constexpr T TwoPi = static_cast<T>(2.0) * Pi;

        while(angle > Pi)
            angle -= TwoPi;

        while(angle < -Pi)
            angle += TwoPi;

        return angle;
    }

    template <typename T>
    inline UIPC_GENERIC T angle_delta(T theta, T theta_bar)
    {
        return wrap_angle(theta - theta_bar);
    }

    template <typename T>
    inline UIPC_GENERIC bool safe_dihedral_angle(const Eigen::Matrix<T, 3, 1>& v0,
                                                 const Eigen::Matrix<T, 3, 1>& v1,
                                                 const Eigen::Matrix<T, 3, 1>& v2,
                                                 const Eigen::Matrix<T, 3, 1>& v3,
                                                 T& theta)
    {
        if(!is_finite_vec3(v0) || !is_finite_vec3(v1) || !is_finite_vec3(v2)
           || !is_finite_vec3(v3))
            return false;

        const Eigen::Matrix<T, 3, 1> n1 = (v1 - v0).cross(v2 - v0);
        const Eigen::Matrix<T, 3, 1> n2 = (v2 - v3).cross(v1 - v3);

        const T n1_sq = n1.squaredNorm();
        const T n2_sq = n2.squaredNorm();
        const T eps   = dihedral_guard_eps<T>();

        if(!is_finite_scalar(n1_sq) || !is_finite_scalar(n2_sq) || n1_sq <= eps || n2_sq <= eps)
            return false;

        const T denom = sqrt(n1_sq * n2_sq);
        if(!is_finite_scalar(denom) || denom <= eps)
            return false;

        T cos_theta = n1.dot(n2) / denom;
        if(!is_finite_scalar(cos_theta))
            return false;

        cos_theta = cos_theta < T(-1) ? T(-1) : cos_theta;
        cos_theta = cos_theta > T(1) ? T(1) : cos_theta;
        theta     = acos(cos_theta);
        if(!is_finite_scalar(theta))
            return false;

        if(n2.cross(n1).dot(v1 - v2) < 0)
            theta = -theta;

        return is_finite_scalar(theta);
    }

    template <typename T>
    inline UIPC_GENERIC bool try_trial_state(T  theta,
                                             T  theta_bar,
                                             T  kappa,
                                             T  L0,
                                             T  h_bar,
                                             T  yield_stress,
                                             T& delta,
                                             T& tau_trial,
                                             T& theta_y,
                                             T& delta_gamma)
    {
        if(!is_finite_scalar(theta) || !is_finite_scalar(theta_bar)
           || !is_finite_scalar(kappa) || !is_finite_scalar(L0)
           || !is_finite_scalar(h_bar) || !is_finite_scalar(yield_stress)
           || yield_stress < T(0) || L0 <= T(0) || h_bar <= T(0))
            return false;

        const T elastic_slope = static_cast<T>(2.0) * kappa * L0 / h_bar;
        if(!is_finite_scalar(elastic_slope) || elastic_slope <= T(0))
            return false;

        delta       = angle_delta(theta, theta_bar);
        tau_trial   = elastic_slope * delta;
        theta_y     = yield_stress / elastic_slope;
        delta_gamma = max_value(abs_value(delta) - theta_y, T(0));

        return is_finite_scalar(delta) && is_finite_scalar(tau_trial)
               && is_finite_scalar(theta_y) && theta_y >= T(0)
               && is_finite_scalar(delta_gamma) && delta_gamma >= T(0);
    }

    template <typename T>
    inline UIPC_GENERIC bool augmented_response_from_angle_delta(
        T delta, T kappa, T L0, T h_bar, T yield_stress, T& energy, T& dEdtheta, T& ddEddtheta)
    {
        energy     = T(0);
        dEdtheta   = T(0);
        ddEddtheta = T(0);

        if(!is_finite_scalar(delta) || !is_finite_scalar(kappa) || !is_finite_scalar(L0)
           || !is_finite_scalar(h_bar) || !is_finite_scalar(yield_stress)
           || yield_stress < T(0) || L0 <= T(0) || h_bar <= T(0))
            return false;

        const T elastic_scale = kappa * L0 / h_bar;
        const T elastic_slope = static_cast<T>(2.0) * elastic_scale;
        if(!is_finite_scalar(elastic_scale) || !is_finite_scalar(elastic_slope)
           || elastic_slope <= T(0))
            return false;

        const T theta_y = yield_stress / elastic_slope;
        if(!is_finite_scalar(theta_y) || theta_y < T(0))
            return false;

        if(abs_value(delta) <= theta_y)
        {
            energy     = elastic_scale * delta * delta;
            dEdtheta   = elastic_slope * delta;
            ddEddtheta = elastic_slope;
        }
        else
        {
            const T delta_gamma = abs_value(delta) - theta_y;
            energy = elastic_scale * theta_y * theta_y + yield_stress * delta_gamma;
            dEdtheta   = sign_value(delta) * yield_stress;
            ddEddtheta = T(0);
        }

        return is_finite_scalar(energy) && is_finite_scalar(dEdtheta)
               && is_finite_scalar(ddEddtheta);
    }

    template <typename T>
    inline UIPC_GENERIC bool update_plastic_state(
        T theta, T& theta_bar, T& yield_stress, T hardening_modulus, T kappa, T L0, T h_bar)
    {
        if(!is_finite_scalar(theta) || !is_finite_scalar(theta_bar)
           || !is_finite_scalar(yield_stress)
           || !is_finite_scalar(hardening_modulus) || hardening_modulus < T(0))
            return false;

        T delta       = T(0);
        T tau_trial   = T(0);
        T theta_y     = T(0);
        T delta_gamma = T(0);
        if(!try_trial_state(theta, theta_bar, kappa, L0, h_bar, yield_stress, delta, tau_trial, theta_y, delta_gamma))
            return false;

        if(delta_gamma <= plasticity_write_threshold<T>())
            return false;

        theta_bar    = wrap_angle(theta_bar + sign_value(delta) * delta_gamma);
        yield_stress = yield_stress + hardening_modulus * delta_gamma;

        return is_finite_scalar(theta_bar) && is_finite_scalar(yield_stress)
               && yield_stress >= T(0);
    }

    template <typename T>
    inline UIPC_GENERIC bool try_angle_delta(const Eigen::Matrix<T, 3, 1>& x0,
                                             const Eigen::Matrix<T, 3, 1>& x1,
                                             const Eigen::Matrix<T, 3, 1>& x2,
                                             const Eigen::Matrix<T, 3, 1>& x3,
                                             T  theta_bar,
                                             T& theta,
                                             T& delta)
    {
        if(!is_finite_scalar(theta_bar))
            return false;

        if(!safe_dihedral_angle(x0, x1, x2, x3, theta))
            return false;

        delta = angle_delta(theta, theta_bar);
        return is_finite_scalar(delta);
    }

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
                                Float          kappa,
                                Float          yield_stress)
    {
        namespace SPDSB = sym::stress_plastic_discrete_shell_bending;
        Float theta     = 0.0;
        Float delta     = 0.0;
        if(!SPDSB::try_angle_delta(x0, x1, x2, x3, theta_bar, theta, delta))
            return 0.0;

        Float energy     = 0.0;
        Float dEdtheta   = 0.0;
        Float ddEddtheta = 0.0;
        if(!SPDSB::augmented_response_from_angle_delta(
               delta, kappa, L0, h_bar, yield_stress, energy, dEdtheta, ddEddtheta))
            return 0.0;

        return energy;
    }

    inline UIPC_GENERIC void dEdx(Vector12&      G,
                                  const Vector3& x0,
                                  const Vector3& x1,
                                  const Vector3& x2,
                                  const Vector3& x3,
                                  Float          L0,
                                  Float          h_bar,
                                  Float          theta_bar,
                                  Float          kappa,
                                  Float          yield_stress)
    {
        namespace SPDSB = sym::stress_plastic_discrete_shell_bending;
        Float theta     = 0.0;
        Float delta     = 0.0;
        if(!SPDSB::try_angle_delta(x0, x1, x2, x3, theta_bar, theta, delta))
        {
            G.setZero();
            return;
        }

        Float energy     = 0.0;
        Float dEdtheta   = 0.0;
        Float ddEddtheta = 0.0;
        if(!SPDSB::augmented_response_from_angle_delta(
               delta, kappa, L0, h_bar, yield_stress, energy, dEdtheta, ddEddtheta))
        {
            G.setZero();
            return;
        }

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
                                    Float          kappa,
                                    Float          yield_stress)
    {
        namespace SPDSB = sym::stress_plastic_discrete_shell_bending;
        Float theta     = 0.0;
        Float delta     = 0.0;
        if(!SPDSB::try_angle_delta(x0, x1, x2, x3, theta_bar, theta, delta))
        {
            H.setZero();
            return;
        }

        Float energy     = 0.0;
        Float dEdtheta   = 0.0;
        Float ddEddtheta = 0.0;
        if(!SPDSB::augmented_response_from_angle_delta(
               delta, kappa, L0, h_bar, yield_stress, energy, dEdtheta, ddEddtheta))
        {
            H.setZero();
            return;
        }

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
                                    Float          kappa,
                                    Float          yield_stress)
    {
        Float theta = 0.0;
        Float delta = 0.0;
        if(!try_angle_delta(x0, x1, x2, x3, theta_bar, theta, delta))
        {
            G.setZero();
            H.setZero();
            return;
        }

        Float energy     = 0.0;
        Float dEdtheta   = 0.0;
        Float ddEddtheta = 0.0;
        if(!augmented_response_from_angle_delta(
               delta, kappa, L0, h_bar, yield_stress, energy, dEdtheta, ddEddtheta))
        {
            G.setZero();
            H.setZero();
            return;
        }

        Vector12 dthetadx;
        dihedral_angle_gradient(x0, x1, x2, x3, dthetadx);
        G = dEdtheta * dthetadx;

        Matrix12x12 ddthetaddx;
        dihedral_angle_hessian(x0, x1, x2, x3, ddthetaddx);
        H = dthetadx * ddEddtheta * dthetadx.transpose() + dEdtheta * ddthetaddx;
    }
}  // namespace sym::stress_plastic_discrete_shell_bending
}  // namespace uipc::backend::cuda
