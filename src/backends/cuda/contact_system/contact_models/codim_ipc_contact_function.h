#include <contact_system/contact_coeff.h>
#include <cuda_tool/eigen.h>
#pragma once
#include <type_define.h>
#include <cuda_tool/cuda_tool.h>
#include <utils/distance.h>
#include <utils/distance/distance_flagged.h>
#include <utils/friction_utils.h>
#include <utils/sym_pow.h>

namespace uipc::backend::cuda
{
namespace sym::codim_ipc_contact
{
#include "sym/codim_ipc_contact.inl"

    // C1 clamping
    inline __device__ void f0(Float x2, Float epsvh, Float& f0)
    {
        if(x2 >= epsvh * epsvh)
        {
            //tex: $$y$$
            f0 = std::sqrt(x2);
        }
        else
        {
            //tex: $$\frac{y^{2}}{\epsilon_{x}} + \frac{1}{3 \epsilon_{x}} - \frac{y^{3}}{3 \epsilon_{x}^{2}}$$
            f0 = x2 * (-std::sqrt(x2) / 3.0 + epsvh) / (epsvh * epsvh) + epsvh / 3.0;
        }
    }

    inline __device__ void f1_div_rel_dx_norm(Float x2, Float epsvh, Float& result)
    {
        if(x2 >= epsvh * epsvh)
        {
            //tex: $$ \frac{1}{y}$$
            result = 1 / std::sqrt(x2);
        }
        else
        {
            //tex: $$ \frac{2 \epsilon_{x} - y}{ \epsilon_{x}^{2}}$$
            result = (-std::sqrt(x2) + 2.0 * epsvh) / (epsvh * epsvh);
        }
    }

    inline __device__ void f2_term(Float x2, Float epsvh, Float& term)
    {
        term = -1 / (epsvh * epsvh);
        // same for x2 >= epsvh * epsvh for C1 clamped friction
    }


    inline __device__ Float friction_energy(Float mu, Float lambda, Float eps_vh, Vector2 tan_rel_x)
    {
        Float f0_val;
        f0(tan_rel_x.squaredNorm(), eps_vh, f0_val);
        return mu * lambda * f0_val;
    }

    inline __device__ void friction_gradient(Vector2& G2, Float mu, Float lambda, Float eps_vh, Vector2 tan_rel_x)
    {
        Float f1_val;
        f1_div_rel_dx_norm(tan_rel_x.squaredNorm(), eps_vh, f1_val);
        G2 = mu * lambda * f1_val * tan_rel_x;
    }

    inline __device__ void make_spd(Matrix2x2& mat)
    {
        Vector2   eigen_values;
        Matrix2x2 eigen_vectors;
        cuda_tool::eigen::template evd(mat, eigen_values, eigen_vectors);
#pragma unroll
        for(int i = 0; i < 2; ++i)
        {
            auto& v = eigen_values(i);
            v       = v < 0.0 ? 0.0 : v;
        }
        mat = eigen_vectors * eigen_values.asDiagonal() * eigen_vectors.transpose();
    };

    inline __device__ void friction_hessian(Matrix2x2& H2x2, Float mu, Float lambda, Float eps_vh, Vector2 tan_rel_x)
    {
        Float sq_norm = tan_rel_x.squaredNorm();
        Float epsvh2  = eps_vh * eps_vh;
        Float f1_div_rel_dx_norm_val;
        f1_div_rel_dx_norm(tan_rel_x.squaredNorm(), eps_vh, f1_div_rel_dx_norm_val);

        if(sq_norm >= epsvh2)
        {

            // no SPD projection needed
            Vector2 ubar(-tan_rel_x[1], tan_rel_x[0]);
            H2x2 = ubar * (mu * lambda * f1_div_rel_dx_norm_val / sq_norm)
                   * ubar.transpose();
        }
        else
        {
            if(sq_norm == 0.0)
            {
                // no SPD projection needed
                H2x2 = (mu * lambda * f1_div_rel_dx_norm_val) * Matrix2x2::Identity();
            }
            else
            {
                Float f2_term_val;
                f2_term(sq_norm, eps_vh, f2_term_val);

                Float relDXNorm = std::sqrt(sq_norm);

                // Analytic eigensystem of f1 * I + (f2 / ||u||) * u * u^T:
                // eigenvalues are f1 (perp to u) and f1 + f2 * ||u|| (along u).
                const Float lam_perp =
                    (f1_div_rel_dx_norm_val < 0.0) ? 0.0 : f1_div_rel_dx_norm_val;
                const Float lam_par_raw = f1_div_rel_dx_norm_val + f2_term_val * relDXNorm;
                const Float lam_par = (lam_par_raw < 0.0) ? 0.0 : lam_par_raw;
                const Float lam_diff =
                    (lam_par_raw >= 0.0 && f1_div_rel_dx_norm_val >= 0.0) ?
                        (f2_term_val * relDXNorm) :
                        (lam_par - lam_perp);
                const Vector2 u_hat = tan_rel_x / relDXNorm;
                const Float   scale = mu * lambda;
                H2x2 = u_hat * (scale * lam_diff) * u_hat.transpose();
                H2x2.diagonal().array() += scale * lam_perp;
            }
        }
    }

    inline __device__ Float normal_force(Float kappa, Float d_hat, Float thickness, Float D)
    {
        using namespace distance;
        if(!(D > thickness * thickness))
            return Float(0);
        Float d = std::sqrt(D);
        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);
        Float dBdd = dBdD * 2.0 * d;
        return -dBdd > Float(0) ? -dBdd : Float(0);
    }


    inline __device__ void dfdtau(Vector2& R, Float eps_vh, Vector2 tan_rel_x)
    {
        Float f1_val;
        f1_div_rel_dx_norm(tan_rel_x.squaredNorm(), eps_vh, f1_val);
        R = f1_val * tan_rel_x;
    }

    inline __device__ void ddfddtau(Matrix2x2& R, Float eps_vh, Vector2 tan_rel_x)
    {
        Float sq_norm = tan_rel_x.squaredNorm();
        Float epsvh2  = eps_vh * eps_vh;
        Float f1_div_rel_dx_norm_val;
        f1_div_rel_dx_norm(tan_rel_x.squaredNorm(), eps_vh, f1_div_rel_dx_norm_val);

        if(sq_norm >= epsvh2)
        {
            // no SPD projection needed
            Vector2 ubar(-tan_rel_x[1], tan_rel_x[0]);
            R = ubar * (f1_div_rel_dx_norm_val / sq_norm) * ubar.transpose();
        }
        else
        {
            if(sq_norm == 0.0)
            {
                // no SPD projection needed
                R = f1_div_rel_dx_norm_val * Matrix2x2::Identity();
            }
            else
            {
                Float f2_term_val;
                f2_term(sq_norm, eps_vh, f2_term_val);

                Float relDXNorm = std::sqrt(sq_norm);

                // Analytic eigensystem of f1 * I + (f2 / ||u||) * u * u^T.
                const Float lam_perp =
                    (f1_div_rel_dx_norm_val < 0.0) ? 0.0 : f1_div_rel_dx_norm_val;
                const Float lam_par_raw = f1_div_rel_dx_norm_val + f2_term_val * relDXNorm;
                const Float lam_par = (lam_par_raw < 0.0) ? 0.0 : lam_par_raw;
                const Float lam_diff =
                    (lam_par_raw >= 0.0 && f1_div_rel_dx_norm_val >= 0.0) ?
                        (f2_term_val * relDXNorm) :
                        (lam_par - lam_perp);
                const Vector2 u_hat = tan_rel_x / relDXNorm;
                R                   = u_hat * lam_diff * u_hat.transpose();
                R.diagonal().array() += lam_perp;
            }
        }
    }

    inline __device__ Float d_normal_force_d_kappa(Float d_hat, Float thickness, Float D)
    {
        // just set kappa to 1.0, cuz it's a constant multiplier
        return normal_force(1.0, d_hat, thickness, D);
    }

    inline __device__ Float d_normal_force_dD(Float kappa, Float d_hat, Float thickness, Float D)
    {
        using namespace distance;
        Float d    = std::sqrt(D);
        Float dDdd = 2.0 * d;
        Float dddD = 0.5 / d;
        Float dBdD;
        dKappaBarrierdD(dBdD, kappa, D, d_hat, thickness);
        Float ddBddD;
        ddKappaBarrierddD(ddBddD, kappa, D, d_hat, thickness);
        Float dNdD = -2.0 * (ddBddD * d + dBdD * dddD);
        return dNdD;
    }

    inline __device__ void d_friction_gradient_d_kappa_mu(Vector2& pGpkappa,
                                                          Vector2& pGpmu,
                                                          Float    kappa,
                                                          Float    mu,
                                                          const Vector2& tau,
                                                          Float          eps_vh,
                                                          Float          d_hat,
                                                          Float thickness,
                                                          Float D)
    {
        Float lambda = normal_force(kappa, d_hat, thickness, D);

        Vector2 _dfdtau;
        dfdtau(_dfdtau, eps_vh, tau);
        //tex:
        //$$
        //\frac{\partial G}{\partial \mu} = N^n \frac{\partial f}{\partial \tau}
        //$$
        pGpmu = lambda * _dfdtau;
        //tex:
        //$$
        //\frac{\partial G}{\partial \kappa} = \mu \frac{\partial N^n}{\partial \kappa} \frac{\partial f}{\partial \tau}
        //$$
        Float dldkappa = d_normal_force_d_kappa(d_hat, thickness, D);
        pGpkappa       = mu * dldkappa * _dfdtau;
    }

    inline __device__ Float d_KappaBarrierGradient_d_kappa(Float D, Float d_hat, Float thickness)
    {
        Float R;
        //tex:
        //$$
        //\frac{\partial G}{\partial \kappa} = \frac{\partial B}{\partial D} \frac{\partial D}{\partial x}
        //$$
        //we just return the $\frac{\partial B}{\partial D}$ here
        //the caller should multiply the $\frac{\partial D}{\partial x}$ by themselves
        dKappaBarrierdD(R, 1.0, D, d_hat, thickness);
        return R;
    }
}  // namespace sym::codim_ipc_contact
}  // namespace uipc::backend::cuda
