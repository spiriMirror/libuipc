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

    // Stiffness ceilings for Moreau-Yosida augmented-Lagrangian Coulomb friction:
    //   rho_T <= max(ALFrictionStiffnessCap * k_base,
    //                ALFrictionNormalStiffnessScale * (f / d_hat))
    // 1) Low-start ALFrictionStiffnessCap * k_base keeps initial cross-body
    //    tangential coupling well-conditioned for FEM/cloth PCG/MAS; cross-frame
    //    lambda_T warm-start handles steady sticking contacts at low stiffness,
    //    while 4x PHR growth boosts only contacts whose stick residual stalls.
    // 2) For every active IPC log-barrier contact (0 < d < d_hat), the normal
    //    barrier Hessian already in the system satisfies B''(d) >= 4.7 * (f / d_hat).
    //    Allowing rho_T up to ALFrictionNormalStiffnessScale * (f / d_hat) keeps
    //    heavily-loaded contacts (e.g. rigid chains under heavy tension) from being
    //    under-penalized below their own normal barrier stiffness.
    constexpr Float ALFrictionStiffnessCap         = Float(250.0);
    constexpr Float ALFrictionNormalStiffnessScale = Float(10.0);
    constexpr Float ALFrictionWarmRadiusRatio      = Float(0.95);
    constexpr Float ALFrictionStickSaveRatio       = Float(0.90);
    constexpr Float ALFrictionWarmMinLoadRatio     = Float(0.5);
    constexpr Float ALFrictionWarmMaxLoadRatio     = Float(2.0);
    constexpr Float ALFrictionWarmMinPlaneCos2     = Float(0.98);

    // Packed 32-byte AoS per-contact AL state: (lambda_t.x, lambda_t.y, rho, prev_res).
    using ALFrictionState = Vector4;
    using ALWarmKey       = unsigned long long;

    inline __device__ ALWarmKey al_splitmix64(ALWarmKey x)
    {
        x += 0x9e3779b97f4a7c15ULL;
        x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
        x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
        return x ^ (x >> 31);
    }

    // Invertible 60-bit permutation on [0, 2^60): masks to 60 bits before each
    // unitriangular right-xorshift and multiplies by odd constants mod 2^60.
    inline __device__ ALWarmKey al_biject60(ALWarmKey x)
    {
        constexpr ALWarmKey mask60 = (1ULL << 60) - 1ULL;
        x &= mask60;
        x = ((x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL) & mask60;
        x = ((x ^ (x >> 27)) * 0x94d049bb133111ebULL) & mask60;
        return (x ^ (x >> 31)) & mask60;
    }

    // Tag layout:
    //   bits [1:0] = kind (0=PT, 1=EE, 2=PE, 3=PP)
    //   bit  [2]   = 0 for exact injective 60-bit key (PE/PP within range),
    //                1 for hashed 4-vertex key (PT/EE or out-of-range indices)
    //   bits [62:3]= 60-bit mixed key / hash (non-zero tag guaranteed in all cases)
    // Exact injective keys allow race-free deduplication in atomicCAS without
    // reading verts_table while the winning thread writes it, preventing high-
    // multiplicity degenerate PP/PE pairs (e.g. 24 identical PPs at an aligned
    // cube corner) from filling consecutive linear-probe slots.
    inline __device__ ALWarmKey al_simplex_pair_key(ALWarmKey kind, const Vector4i& verts)
    {
        const unsigned int v0 = static_cast<unsigned int>(verts[0]);
        const unsigned int v1 = static_cast<unsigned int>(verts[1]);
        if(kind == 3ULL && v0 < (1u << 30) && v1 < (1u << 30))
        {
            const ALWarmKey raw60 =
                (static_cast<ALWarmKey>(v0) << 30) | static_cast<ALWarmKey>(v1);
            return (al_biject60(raw60) << 3) | 3ULL;
        }
        const unsigned int v2 = static_cast<unsigned int>(verts[2]);
        if(kind == 2ULL && v0 < (1u << 20) && v1 < (1u << 20) && v2 < (1u << 20))
        {
            const ALWarmKey raw60 = (static_cast<ALWarmKey>(v0) << 40)
                                    | (static_cast<ALWarmKey>(v1) << 20)
                                    | static_cast<ALWarmKey>(v2);
            return (al_biject60(raw60) << 3) | 2ULL;
        }

        const unsigned int v3 = static_cast<unsigned int>(verts[3]);
        ALWarmKey          h  = al_splitmix64((static_cast<ALWarmKey>(v0) << 32)
                                    | static_cast<ALWarmKey>(v1));
        h ^= al_splitmix64((static_cast<ALWarmKey>(v2) << 32) | static_cast<ALWarmKey>(v3));
        h = al_splitmix64(h ^ (kind * 0x9e3779b97f4a7c15ULL));
        return (h & ~7ULL) | 4ULL | (kind & 3ULL);
    }

    inline __device__ ALWarmKey al_ph_pair_key(IndexT vI, IndexT HI)
    {
        const ALWarmKey key =
            ((static_cast<ALWarmKey>(static_cast<unsigned int>(vI)) << 32)
             | static_cast<ALWarmKey>(static_cast<unsigned int>(HI)))
            + 1ULL;
        return key == 0ULL ? 1ULL : key;
    }

    inline __device__ void al_simplex_warm_insert(ALWarmKey*      keys,
                                                  Vector4i*       verts_table,
                                                  Vector4*        forces_table,
                                                  SizeT           mask,
                                                  ALWarmKey       tag,
                                                  const Vector4i& verts,
                                                  const Vector4&  force_and_r)
    {
        const bool exact_key = ((tag & 4ULL) == 0ULL);
        SizeT      slot      = static_cast<SizeT>(tag >> 3) & mask;
#pragma unroll
        for(int probe = 0; probe < 32; ++probe)
        {
            const ALWarmKey old = atomicCAS(&keys[slot], 0ULL, tag);
            if(old == 0ULL)
            {
                verts_table[slot]  = verts;
                forces_table[slot] = force_and_r;
                return;
            }
            if(exact_key && old == tag)
                return;
            slot = (slot + 1) & mask;
        }
    }

    inline __device__ bool al_simplex_warm_lookup(const ALWarmKey* keys,
                                                  const Vector4i*  verts_table,
                                                  const Vector4*   forces_table,
                                                  SizeT            mask,
                                                  ALWarmKey        tag,
                                                  const Vector4i&  verts,
                                                  Vector4&         force_and_r)
    {
        const bool exact_key = ((tag & 4ULL) == 0ULL);
        SizeT      slot      = static_cast<SizeT>(tag >> 3) & mask;
#pragma unroll
        for(int probe = 0; probe < 32; ++probe)
        {
            const ALWarmKey k = keys[slot];
            if(k == 0ULL)
                return false;
            if(k == tag && (exact_key || verts_table[slot] == verts))
            {
                force_and_r = forces_table[slot];
                return true;
            }
            slot = (slot + 1) & mask;
        }
        return false;
    }

    inline __device__ void al_ph_warm_insert(ALWarmKey*     keys,
                                             Vector4*       forces_table,
                                             SizeT          mask,
                                             ALWarmKey      key,
                                             const Vector4& force_and_r)
    {
        SizeT slot = static_cast<SizeT>(al_splitmix64(key)) & mask;
#pragma unroll
        for(int probe = 0; probe < 32; ++probe)
        {
            const ALWarmKey old = atomicCAS(&keys[slot], 0ULL, key);
            if(old == 0ULL)
            {
                forces_table[slot] = force_and_r;
                return;
            }
            if(old == key)
                return;
            slot = (slot + 1) & mask;
        }
    }

    inline __device__ bool al_ph_warm_lookup(const ALWarmKey* keys,
                                             const Vector4*   forces_table,
                                             SizeT            mask,
                                             ALWarmKey        key,
                                             Vector4&         force_and_r)
    {
        SizeT slot = static_cast<SizeT>(al_splitmix64(key)) & mask;
#pragma unroll
        for(int probe = 0; probe < 32; ++probe)
        {
            const ALWarmKey k = keys[slot];
            if(k == 0ULL)
                return false;
            if(k == key)
            {
                force_and_r = forces_table[slot];
                return true;
            }
            slot = (slot + 1) & mask;
        }
        return false;
    }

    // Apply physical continuity gates before accepting a cross-frame warm-start:
    // 1) Normal load stayed steady (0.5 <= r / prev_r <= 2.0, rejecting impacts/unloading);
    // 2) Contact tangent plane rotated less than ~8 deg (||lam_raw||^2 >= 0.98 ||force_w||^2);
    // 3) Projected multiplier lies strictly inside ALFrictionWarmRadiusRatio * r.
    inline __device__ Vector2 al_warm_project_lambda(const Vector2& raw_lam,
                                                     const Vector3& force_w,
                                                     Float          prev_r,
                                                     Float          r)
    {
        if(!(r > Float(0) && prev_r > Float(0) && isfinite(r) && isfinite(prev_r)
             && isfinite(raw_lam[0]) && isfinite(raw_lam[1])))
        {
            return Vector2::Zero();
        }
        if(r < ALFrictionWarmMinLoadRatio * prev_r || r > ALFrictionWarmMaxLoadRatio * prev_r)
            return Vector2::Zero();

        const Float fw_sq  = force_w.squaredNorm();
        const Float lam_sq = raw_lam.squaredNorm();
        if(!(fw_sq > Float(0) && lam_sq >= ALFrictionWarmMinPlaneCos2 * fw_sq))
            return Vector2::Zero();

        const Float nrm = std::sqrt(lam_sq);
        if(!(nrm > Float(0) && isfinite(nrm)))
            return Vector2::Zero();
        const Float max_r = ALFrictionWarmRadiusRatio * r;
        if(nrm > max_r)
            return (max_r / nrm) * raw_lam;
        return raw_lam;
    }

    inline __device__ Float al_friction_init_rho(
        Float r, Float normal_f, Float d_hat, Float eps_vh, Float inv_mass_sum, bool& was_capped)
    {
        was_capped = false;
        if(!(r > Float(0) && eps_vh > Float(0) && inv_mass_sum > Float(0)
             && isfinite(r) && isfinite(eps_vh) && isfinite(inv_mass_sum)))
        {
            return Float(0);
        }
        const Float rho_target = r / eps_vh;
        Float       rho_cap    = ALFrictionStiffnessCap / inv_mass_sum;
        if(normal_f > Float(0) && d_hat > Float(0) && isfinite(normal_f) && isfinite(d_hat))
        {
            const Float rho_normal_cap =
                ALFrictionNormalStiffnessScale * (normal_f / d_hat);
            if(isfinite(rho_normal_cap) && rho_normal_cap > rho_cap)
                rho_cap = rho_normal_cap;
        }
        if(rho_target > rho_cap)
        {
            was_capped = true;
            return (isfinite(rho_cap) && rho_cap > Float(0)) ? rho_cap : Float(0);
        }
        return (isfinite(rho_target) && rho_target > Float(0)) ? rho_target : Float(0);
    }

    // Non-negative C1 Moreau envelope of exact Coulomb dissipation r * ||u||:
    //   q = lambda_t + rho * u
    //   E = ||q||^2 / (2*rho)                 if ||q|| <= r  (stick)
    //   E = (r / rho) * (||q|| - 0.5 * r)     if ||q|| >  r  (slip)
    inline __device__ Float al_friction_energy(Float          r,
                                               Float          rho,
                                               const Vector2& lambda_t,
                                               const Vector2& tan_rel_x)
    {
        if(!(r > Float(0) && rho > Float(0) && isfinite(r) && isfinite(rho)))
            return Float(0);

        const Vector2 q      = lambda_t + rho * tan_rel_x;
        const Float   q_norm = q.norm();
        if(!isfinite(q_norm))
            return Float(0);
        if(q_norm <= r)
        {
            return Float(0.5) * q_norm * (q_norm / rho);
        }
        return (r / rho) * (q_norm - Float(0.5) * r);
    }

    inline __device__ void al_friction_gradient(
        Vector2& G2, Float r, Float rho, const Vector2& lambda_t, const Vector2& tan_rel_x)
    {
        if(!(r > Float(0) && rho > Float(0) && isfinite(r) && isfinite(rho)))
        {
            G2 = Vector2::Zero();
            return;
        }

        const Vector2 q      = lambda_t + rho * tan_rel_x;
        const Float   q_norm = q.norm();
        if(!isfinite(q_norm))
        {
            G2 = Vector2::Zero();
            return;
        }
        if(q_norm <= r)
        {
            G2 = q;
        }
        else
        {
            G2 = (r / q_norm) * q;
        }
    }

    // Global quadratic majorizer (Huber-Moreau IRLS Hessian) of the Moreau envelope:
    //   H2x2 = min(rho, rho * r / ||q||) * I_2.
    // This is C0-continuous across ||q|| = r, strictly PSD everywhere, vanishes
    // as O(r / ||u||) during fast sliding, and guarantees energy decrease across
    // the stick-slip boundary (eliminating zero-radial-curvature slip-shell overshoot
    // right after dual multiplier updates).
    inline __device__ void al_friction_hessian(Matrix2x2&     H2x2,
                                               Float          r,
                                               Float          rho,
                                               const Vector2& lambda_t,
                                               const Vector2& tan_rel_x)
    {
        if(!(r > Float(0) && rho > Float(0) && isfinite(r) && isfinite(rho)))
        {
            H2x2 = Matrix2x2::Zero();
            return;
        }

        const Vector2 q      = lambda_t + rho * tan_rel_x;
        const Float   q_norm = q.norm();
        if(!isfinite(q_norm))
        {
            H2x2 = Matrix2x2::Zero();
            return;
        }
        const Float scale = (q_norm <= r) ? rho : (rho * (r / q_norm));
        H2x2              = scale * Matrix2x2::Identity();
    }

    // Compute the displacement-equivalent Coulomb complementarity residual,
    // update lambda_t without introducing directional lag on sliding contacts,
    // and conditionally grow rho (PHR rule) if stick contraction stalls.
    inline __device__ Float al_friction_dual_update(Vector2&       lambda_t,
                                                    Float&         rho,
                                                    Float&         prev_res,
                                                    Float          r,
                                                    Float          eps_vh,
                                                    const Vector2& tan_rel_x)
    {
        if(!(r > Float(0) && rho > Float(0) && eps_vh > Float(0) && isfinite(r)
             && isfinite(rho) && isfinite(eps_vh)))
        {
            return Float(0);
        }

        const Vector2 q      = lambda_t + rho * tan_rel_x;
        const Float   q_norm = q.norm();
        const Float   u_norm = tan_rel_x.norm();
        if(!(isfinite(q_norm) && isfinite(u_norm)))
        {
            lambda_t = Vector2::Zero();
            prev_res = Float(-1.0);
            return Float(0);
        }

        Float res = Float(0);
        if(q_norm < r)
        {
            // Stick regime: exact Coulomb condition is u == 0.
            res      = u_norm;
            lambda_t = q;
        }
        else
        {
            // Slip regime: exact Coulomb force is r * u_hat.
            if(u_norm > eps_vh)
            {
                const Vector2 q_hat = q / q_norm;
                const Vector2 u_hat = tan_rel_x / u_norm;
                // Only request another outer pass if the applied force direction
                // lagged significantly behind the current slip direction.
                if(q_hat.dot(u_hat) < Float(0.99))
                {
                    res = u_norm;
                }
            }

            if(rho * u_norm >= r)
            {
                // Actively sliding beyond the unconstrained stick ball:
                // lambda_t = 0 already produces exact Coulomb force r * u_hat
                // with zero directional lag on subsequent iterations.
                lambda_t = Vector2::Zero();
            }
            else if(u_norm > Float(0))
            {
                // Slow slip inside the capped stick ball: align lambda_t directly
                // with u_hat on the Coulomb disk boundary to avoid circular lag.
                lambda_t = (r / u_norm) * tan_rel_x;
            }
            else
            {
                lambda_t = (r / q_norm) * q;
            }
        }

        const Float rho_target = r / eps_vh;
        if(q_norm < r && res > eps_vh && rho < rho_target && prev_res > Float(0)
           && res > Float(0.25) * prev_res)
        {
            const Float rho_next = rho * Float(4.0);
            if(isfinite(rho_next))
            {
                rho = (isfinite(rho_target) && rho_next > rho_target) ? rho_target : rho_next;
            }
            else if(isfinite(rho_target))
            {
                rho = rho_target;
            }
        }
        prev_res = res;

        return res;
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
