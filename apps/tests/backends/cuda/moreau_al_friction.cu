#include <app/app.h>
#include <contact_system/contact_models/codim_ipc_contact_function.h>
#include <contact_system/contact_models/codim_ipc_simplex_frictional_contact_function.h>
#include <contact_system/contact_models/ipc_vertex_half_plane_contact_function.h>
#include <cuda_tool/cuda_tool.h>
#include <cmath>
#include <vector>

namespace moreau_al_friction_test
{
using namespace uipc;
using namespace uipc::backend::cuda;
namespace cuda_tool = uipc::backend::cuda_tool;

struct DerivativeCheckSummary
{
    Float max_rel_grad_err;
    Float max_sym_err;
    Float min_quad_form;
    Float max_majorizer_violation;
    int   checked_cases;
};

template <int K, typename EvalFn>
__device__ void verify_primitive_case(EvalFn eval_fn, const Vector3 x0[K], DerivativeCheckSummary& out)
{
    constexpr int   N = 3 * K;
    constexpr Float h = Float(1e-6);

    Float                      E0 = Float(0);
    Eigen::Vector<Float, N>    G;
    Eigen::Matrix<Float, N, N> H;
    G.setZero();
    H.setZero();
    eval_fn(x0, E0, G, H, true);

    // 1) Central finite-difference check on gradient
    for(int d = 0; d < N; ++d)
    {
        Vector3 xp[K];
        Vector3 xm[K];
        for(int a = 0; a < K; ++a)
        {
            xp[a] = x0[a];
            xm[a] = x0[a];
        }
        xp[d / 3](d % 3) += h;
        xm[d / 3](d % 3) -= h;

        Float                      Ep = Float(0), Em = Float(0);
        Eigen::Vector<Float, N>    dummyG;
        Eigen::Matrix<Float, N, N> dummyH;
        eval_fn(xp, Ep, dummyG, dummyH, false);
        eval_fn(xm, Em, dummyG, dummyH, false);

        const Float fd    = (Ep - Em) / (Float(2.0) * h);
        const Float denom = fmax(Float(1.0), fabs(G(d)));
        const Float err   = fabs(G(d) - fd) / denom;
        if(err > out.max_rel_grad_err)
            out.max_rel_grad_err = err;
    }

    // 2) Exact symmetry check on Hessian
    for(int r = 0; r < N; ++r)
    {
        for(int c = 0; c < N; ++c)
        {
            const Float sym_err = fabs(H(r, c) - H(c, r));
            if(sym_err > out.max_sym_err)
                out.max_sym_err = sym_err;
        }
    }

    // 3) PSD check and global quadratic majorizer check across 16 steps
    //    spanning small, medium, and large steps that cross ||q|| = r.
    const Float scales[4] = {Float(1e-4), Float(3e-3), Float(2.5e-2), Float(1.5e-1)};
    for(int dir_id = 0; dir_id < 4; ++dir_id)
    {
        Eigen::Vector<Float, N> dx_unit;
        for(int d = 0; d < N; ++d)
        {
            const Float phase = Float((dir_id + 1) * (d + 2));
            dx_unit(d) =
                sin(phase * Float(1.37)) - Float(0.5) * cos(phase * Float(0.73));
        }
        const Float nrm = dx_unit.norm();
        if(nrm > Float(0))
            dx_unit /= nrm;

        const Float qf = dx_unit.dot(H * dx_unit);
        if(qf < out.min_quad_form)
            out.min_quad_form = qf;

        for(int s_id = 0; s_id < 4; ++s_id)
        {
            const Eigen::Vector<Float, N> dx = scales[s_id] * dx_unit;
            Vector3                       x1[K];
            for(int a = 0; a < K; ++a)
                x1[a] = x0[a] + dx.template segment<3>(3 * a);

            Float                      E1 = Float(0);
            Eigen::Vector<Float, N>    dummyG;
            Eigen::Matrix<Float, N, N> dummyH;
            eval_fn(x1, E1, dummyG, dummyH, false);

            const Float majorizer = E0 + G.dot(dx) + Float(0.5) * dx.dot(H * dx);
            const Float violation = E1 - majorizer;
            if(violation > out.max_majorizer_violation)
                out.max_majorizer_violation = violation;
        }
    }

    out.checked_cases += 1;
}

template <int K>
__device__ void assemble_dense_kronecker(const Float (&w)[K],
                                         const Matrix<Float, 3, 2>& basis,
                                         const Vector2&             tan_rel_dx,
                                         Float                      r,
                                         Float                      rho,
                                         const Vector2&             lam,
                                         bool                       need_gh,
                                         Float&                     E_out,
                                         Eigen::Vector<Float, 3 * K>& G_out,
                                         Eigen::Matrix<Float, 3 * K, 3 * K>& H_out)
{
    using namespace sym::codim_ipc_contact;
    E_out = al_friction_energy(r, rho, lam, tan_rel_dx);
    if(!need_gh)
        return;

    Vector2 G2;
    al_friction_gradient(G2, r, rho, lam, tan_rel_dx);
    const Vector3 g3 = basis * G2;
    for(int a = 0; a < K; ++a)
        G_out.template segment<3>(3 * a) = w[a] * g3;

    Matrix2x2 H2x2;
    al_friction_hessian(H2x2, r, rho, lam, tan_rel_dx);
    const Matrix3x3 M = basis * H2x2 * basis.transpose();
    for(int a = 0; a < K; ++a)
        for(int b = 0; b < K; ++b)
            H_out.template block<3, 3>(3 * a, 3 * b) = (w[a] * w[b]) * M;
}

__global__ void verify_all_al_primitives_kernel(cuda_tool::BufferView<DerivativeCheckSummary> out_buf,
                                                cuda_tool::BufferView<Float> mollified_out)
{
    using namespace sym::codim_ipc_contact;
    using namespace sym::ipc_vertex_half_contact;

    DerivativeCheckSummary summary{Float(0), Float(0), Float(1e30), Float(0), 0};

    constexpr Float kt2       = Float(5e4);
    constexpr Float d_hat     = Float(0.1);
    constexpr Float thickness = Float(0.01);
    constexpr Float mu        = Float(0.5);
    constexpr Float rho       = Float(200.0);

    // Regimes parameterized by target trial vector q_target = lam + rho * u_target:
    //   0: cold-start stick (lam = 0, ||q|| = 0.35 r)
    //   1: warm-started stick (lam = (0.4 r, -0.3 r), ||q|| = 0.72 r)
    //   2: exact stick-slip boundary (lam = (0.2 r, 0.1 r), ||q|| = 1.00 r)
    //   3: warm-started oblique slip (lam = (-0.5 r, 0.3 r), ||q|| = 2.40 r)
    auto make_regime = [&](Float r, int reg, Vector2& lam, Vector2& u_target)
    {
        Vector2 q_target = Vector2::Zero();
        if(reg == 0)
        {
            lam      = Vector2::Zero();
            q_target = Vector2(Float(0.28) * r, Float(-0.21) * r);
        }
        else if(reg == 1)
        {
            lam      = Vector2(Float(0.40) * r, Float(-0.30) * r);
            q_target = Vector2(Float(0.60) * r, Float(0.40) * r);
        }
        else if(reg == 2)
        {
            lam = Vector2(Float(0.20) * r, Float(0.10) * r);
            q_target = Vector2(Float(0.60) * r, Float(0.80) * r);  // exact ||q|| == r
        }
        else
        {
            lam = Vector2(Float(-0.50) * r, Float(0.30) * r);
            q_target = Vector2(Float(1.92) * r, Float(-1.44) * r);  // ||q|| = 2.4 r
        }
        u_target = (q_target - lam) / rho;
    };

    // 1) PT (K = 4)
    {
        const Vector3       prev[4] = {Vector3(0.15, 0.25, 0.06),
                                       Vector3(-1.0, -1.0, 0.0),
                                       Vector3(1.0, -0.8, 0.02),
                                       Vector3(0.1, 1.1, -0.01)};
        Float               f;
        Vector2             beta;
        Matrix<Float, 3, 2> basis;
        PT_friction_lagged(
            f, beta, basis, kt2, d_hat, thickness, prev[0], prev[1], prev[2], prev[3]);
        const Float r = mu * f;
        const Float w[4] = {Float(1), Float(-1) + beta[0] + beta[1], -beta[0], -beta[1]};

        for(int reg = 0; reg < 4; ++reg)
        {
            Vector2 lam, u_tar;
            make_regime(r, reg, lam, u_tar);
            Vector3 curr[4] = {prev[0] + basis * u_tar + Vector3(0.0, 0.0, 0.002),
                               prev[1],
                               prev[2],
                               prev[3]};
            auto eval_pt = [&](const Vector3                 x[4],
                               Float&                        E,
                               Eigen::Vector<Float, 12>&     G,
                               Eigen::Matrix<Float, 12, 12>& H,
                               bool                          need_gh)
            {
                Vector2 tan_dx;
                PT_friction_tan_rel_dx(
                    tan_dx, basis, beta, prev[0], prev[1], prev[2], prev[3], x[0], x[1], x[2], x[3]);
                assemble_dense_kronecker<4>(w, basis, tan_dx, r, rho, lam, need_gh, E, G, H);
            };
            verify_primitive_case<4>(eval_pt, curr, summary);
        }
    }

    // 2) EE (K = 4, crossing + mollified parallel check)
    {
        const Vector3       prev[4] = {Vector3(-1.0, 0.05, 0.0),
                                       Vector3(1.0, -0.03, 0.01),
                                       Vector3(0.04, -1.0, 0.055),
                                       Vector3(-0.02, 1.0, 0.06)};
        Float               f;
        Vector2             gamma;
        Matrix<Float, 3, 2> basis;
        EE_friction_lagged(
            f, gamma, basis, kt2, d_hat, thickness, prev[0], prev[1], prev[2], prev[3]);
        const Float r = mu * f;
        const Float w[4] = {Float(1) - gamma[0], gamma[0], gamma[1] - Float(1), -gamma[1]};
        const Float w_norm2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2] + w[3] * w[3];

        for(int reg = 0; reg < 4; ++reg)
        {
            Vector2 lam, u_tar;
            make_regime(r, reg, lam, u_tar);
            Vector3 curr[4];
            for(int a = 0; a < 4; ++a)
                curr[a] = prev[a] + (w[a] / w_norm2) * (basis * u_tar);

            auto eval_ee = [&](const Vector3                 x[4],
                               Float&                        E,
                               Eigen::Vector<Float, 12>&     G,
                               Eigen::Matrix<Float, 12, 12>& H,
                               bool                          need_gh)
            {
                Vector2 tan_dx;
                EE_friction_tan_rel_dx(
                    tan_dx, basis, gamma, prev[0], prev[1], prev[2], prev[3], x[0], x[1], x[2], x[3]);
                assemble_dense_kronecker<4>(w, basis, tan_dx, r, rho, lam, need_gh, E, G, H);
            };
            verify_primitive_case<4>(eval_ee, curr, summary);
        }

        // Parallel EE pair must be flagged mollified and yield zero AL state/energy
        const Vector3 par0(-1.0, 0.0, 0.0), par1(1.0, 0.0, 0.0);
        const Vector3 par2(-1.0, 0.0, 0.05), par3(1.0, 0.0, 0.05);
        Float         eps_x = Float(0);
        distance::edge_edge_mollifier_threshold(par0, par1, par2, par3, Float(1e-3), eps_x);
        const bool is_moll = distance::need_mollify(par0, par1, par2, par3, eps_x);
        FrictionLagged L_moll;
        pack_friction_lagged(
            L_moll, Float(0), Vector2::Zero(), Matrix<Float, 3, 2>::Zero(), is_moll);
        mollified_out(0) = friction_lagged_mollified(L_moll) ? Float(1) : Float(0);
        mollified_out(1) =
            al_friction_energy(Float(0), Float(0), Vector2::Zero(), Vector2(1.0, 2.0));
    }

    // 3) PE (K = 3)
    {
        const Vector3       prev[3] = {Vector3(0.2, 0.055, 0.02),
                                       Vector3(-1.0, 0.0, 0.0),
                                       Vector3(1.0, 0.01, -0.01)};
        Float               f;
        Float               eta;
        Matrix<Float, 3, 2> basis;
        PE_friction_lagged(f, eta, basis, kt2, d_hat, thickness, prev[0], prev[1], prev[2]);
        const Float r    = mu * f;
        const Float w[3] = {Float(1), eta - Float(1), -eta};

        for(int reg = 0; reg < 4; ++reg)
        {
            Vector2 lam, u_tar;
            make_regime(r, reg, lam, u_tar);
            Vector3 curr[3] = {prev[0] + basis * u_tar, prev[1], prev[2]};
            auto    eval_pe = [&](const Vector3               x[3],
                               Float&                      E,
                               Eigen::Vector<Float, 9>&    G,
                               Eigen::Matrix<Float, 9, 9>& H,
                               bool                        need_gh)
            {
                Vector2 tan_dx;
                PE_friction_tan_rel_dx(
                    tan_dx, basis, eta, prev[0], prev[1], prev[2], x[0], x[1], x[2]);
                assemble_dense_kronecker<3>(w, basis, tan_dx, r, rho, lam, need_gh, E, G, H);
            };
            verify_primitive_case<3>(eval_pe, curr, summary);
        }
    }

    // 4) PP (K = 2)
    {
        const Vector3 prev[2] = {Vector3(0.1, 0.06, -0.02), Vector3(0.08, 0.01, -0.01)};
        Float               f;
        Matrix<Float, 3, 2> basis;
        PP_friction_lagged(f, basis, kt2, d_hat, thickness, prev[0], prev[1]);
        const Float r    = mu * f;
        const Float w[2] = {Float(1), Float(-1)};

        for(int reg = 0; reg < 4; ++reg)
        {
            Vector2 lam, u_tar;
            make_regime(r, reg, lam, u_tar);
            Vector3 curr[2] = {prev[0] + basis * u_tar, prev[1]};
            auto    eval_pp = [&](const Vector3               x[2],
                               Float&                      E,
                               Eigen::Vector<Float, 6>&    G,
                               Eigen::Matrix<Float, 6, 6>& H,
                               bool                        need_gh)
            {
                Vector2 tan_dx;
                PP_friction_tan_rel_dx(tan_dx, basis, prev[0], prev[1], x[0], x[1]);
                assemble_dense_kronecker<2>(w, basis, tan_dx, r, rho, lam, need_gh, E, G, H);
            };
            verify_primitive_case<2>(eval_pp, curr, summary);
        }
    }

    // 5) PH (K = 1, tilted half-plane normal)
    {
        const Vector3 P(0.0, -0.1, 0.0);
        const Vector3 N      = Vector3(0.2, 0.95, -0.24).normalized();
        const Vector3 prev_v = P + Float(0.055) * N + Vector3(0.3, 0.0, -0.2);
        Float         prev_D;
        HalfPlaneD(prev_D, prev_v, P, N);
        const Float f = normal_force(kt2, d_hat, thickness, prev_D);
        const Float r = mu * f;

        Vector3 e1, e2;
        compute_tan_basis(e1, e2, N);

        for(int reg = 0; reg < 4; ++reg)
        {
            Vector2 lam, u_tar;
            make_regime(r, reg, lam, u_tar);
            Vector3 curr[1] = {prev_v + e1 * u_tar[0] + e2 * u_tar[1] + Float(0.002) * N};
            auto eval_ph = [&](const Vector3               x[1],
                               Float&                      E,
                               Eigen::Vector<Float, 3>&    G,
                               Eigen::Matrix<Float, 3, 3>& H,
                               bool                        need_gh)
            {
                Vector2 tan_dV;
                TR(tan_dV, x[0], prev_v, e1, e2);
                E = al_friction_energy(r, rho, lam, tan_dV);
                if(!need_gh)
                    return;
                Matrix<Float, 2, 3> J;
                dTRdx(J, x[0], prev_v, e1, e2);
                Vector2 G2;
                al_friction_gradient(G2, r, rho, lam, tan_dV);
                G = J.transpose() * G2;
                Matrix2x2 H2x2;
                al_friction_hessian(H2x2, r, rho, lam, tan_dV);
                H = J.transpose() * H2x2 * J;
            };
            verify_primitive_case<1>(eval_ph, curr, summary);
        }
    }

    out_buf(0) = summary;
}

__global__ void stress_warm_hash_insert_kernel(unsigned long long* keys,
                                               Vector4i*           verts_table,
                                               Vector4*            forces_table,
                                               SizeT               mask,
                                               unsigned long long* ph_keys,
                                               Vector4*            ph_forces,
                                               int distinct_count,
                                               int dup_per_key)
{
    using namespace sym::codim_ipc_contact;

    const int tid = blockIdx.x * blockDim.x + threadIdx.x;
    if(tid >= distinct_count * dup_per_key)
        return;

    // Interleave duplicate threads across warps/blocks to maximize atomicCAS contention
    const int k_id = tid % distinct_count;

    ALWarmKey kind  = 0ULL;
    Vector4i  verts = Vector4i(-1, -1, -1, -1);
    if(k_id < 50)
    {
        // High-multiplicity PP pairs (like 24+ duplicates at aligned cube corners)
        kind  = 3ULL;
        verts = Vector4i(100 + k_id * 7, 2000 + k_id * 13, -1, -1);
    }
    else if(k_id < 90)
    {
        // High-multiplicity PE pairs (like 8+ duplicates along aligned cube edges)
        kind = 2ULL;
        verts = Vector4i(300 + k_id * 5, 4000 + k_id * 11, 5000 + k_id * 17, -1);
    }
    else if(k_id < 105)
    {
        kind  = 0ULL;
        verts = Vector4i(k_id, k_id + 100, k_id + 200, k_id + 300);
    }
    else
    {
        kind  = 1ULL;
        verts = Vector4i(k_id + 10, k_id + 20, k_id + 30, k_id + 40);
    }

    const Vector4 force_val(
        Float(k_id + 1), Float(-2 * k_id - 1), Float(0.5 * k_id), Float(100 + k_id));
    if(k_id < 90)
    {
        // Every thread in the 64x duplicate storm inserts PP and PE keys
        const ALWarmKey tag = al_simplex_pair_key(kind, verts);
        al_simplex_warm_insert(keys, verts_table, forces_table, mask, tag, verts, force_val);
    }
    else if(tid < distinct_count)
    {
        // Non-degenerate PT and EE appear once per geometric pair while competing
        // directly against the 64x PP/PE duplicate storm in the same 512-slot table!
        const ALWarmKey tag = al_simplex_pair_key(kind, verts);
        al_simplex_warm_insert(keys, verts_table, forces_table, mask, tag, verts, force_val);
    }

    // All 64x duplicate threads also hammer the PH table
    const ALWarmKey ph_key = al_ph_pair_key(500 + k_id * 3, k_id % 4);
    al_ph_warm_insert(ph_keys, ph_forces, mask, ph_key, force_val);
}

__global__ void stress_warm_hash_verify_kernel(const unsigned long long* keys,
                                               const Vector4i* verts_table,
                                               const Vector4*  forces_table,
                                               SizeT           mask,
                                               const unsigned long long* ph_keys,
                                               const Vector4* ph_forces,
                                               int            distinct_count,
                                               int            table_cap,
                                               cuda_tool::BufferView<int> out_counts)
{
    using namespace sym::codim_ipc_contact;
    if(blockIdx.x != 0 || threadIdx.x != 0)
        return;

    int simplex_hits  = 0;
    int ph_hits       = 0;
    int simplex_slots = 0;
    int ph_slots      = 0;

    for(int s = 0; s < table_cap; ++s)
    {
        if(keys[s] != 0ULL)
            ++simplex_slots;
        if(ph_keys[s] != 0ULL)
            ++ph_slots;
    }

    for(int k_id = 0; k_id < distinct_count; ++k_id)
    {
        ALWarmKey kind  = 0ULL;
        Vector4i  verts = Vector4i(-1, -1, -1, -1);
        if(k_id < 50)
        {
            kind  = 3ULL;
            verts = Vector4i(100 + k_id * 7, 2000 + k_id * 13, -1, -1);
        }
        else if(k_id < 90)
        {
            kind = 2ULL;
            verts = Vector4i(300 + k_id * 5, 4000 + k_id * 11, 5000 + k_id * 17, -1);
        }
        else if(k_id < 105)
        {
            kind  = 0ULL;
            verts = Vector4i(k_id, k_id + 100, k_id + 200, k_id + 300);
        }
        else
        {
            kind  = 1ULL;
            verts = Vector4i(k_id + 10, k_id + 20, k_id + 30, k_id + 40);
        }

        const Vector4 expected(
            Float(k_id + 1), Float(-2 * k_id - 1), Float(0.5 * k_id), Float(100 + k_id));

        Vector4         got = Vector4::Zero();
        const ALWarmKey tag = al_simplex_pair_key(kind, verts);
        if(al_simplex_warm_lookup(keys, verts_table, forces_table, mask, tag, verts, got)
           && (got - expected).norm() < Float(1e-12))
        {
            ++simplex_hits;
        }

        Vector4         got_ph = Vector4::Zero();
        const ALWarmKey ph_key = al_ph_pair_key(500 + k_id * 3, k_id % 4);
        if(al_ph_warm_lookup(ph_keys, ph_forces, mask, ph_key, got_ph)
           && (got_ph - expected).norm() < Float(1e-12))
        {
            ++ph_hits;
        }
    }

    out_counts(0) = simplex_hits;
    out_counts(1) = ph_hits;
    out_counts(2) = simplex_slots;
    out_counts(3) = ph_slots;
}

__global__ void verify_dual_update_and_gates_kernel(cuda_tool::BufferView<Float> out)
{
    using namespace sym::codim_ipc_contact;

    // 1) Stick contraction + conditional 4x PHR growth capped at r / eps_vh
    Vector2     lam(0.0, 0.0);
    Float       rho      = Float(10.0);
    Float       prev_res = Float(-1.0);
    const Float r1       = Float(20.0);
    const Float eps1     = Float(0.2);  // rho_target = 100.0

    // Pass 1: stick (||q|| = 5 < 20), prev_res < 0 -> updates lam, does NOT grow rho yet
    const Float res1 =
        al_friction_dual_update(lam, rho, prev_res, r1, eps1, Vector2(0.5, 0.0));
    out(0) = res1;    // 0.5
    out(1) = lam[0];  // 5.0
    out(2) = rho;     // 10.0

    // Pass 2: stalled stick (||u|| = 0.3 > 0.25 * 0.5, ||q|| = 8 < 20) -> grows rho 4x to 40
    const Float res2 =
        al_friction_dual_update(lam, rho, prev_res, r1, eps1, Vector2(0.3, 0.0));
    out(3) = res2;    // 0.3
    out(4) = lam[0];  // 8.0
    out(5) = rho;     // 40.0

    // Pass 3: stalled stick again (||u|| = 0.25 > eps1 and > 0.25 * 0.3, ||q|| = 18 < 20) -> capped at 100
    const Float res3 =
        al_friction_dual_update(lam, rho, prev_res, r1, eps1, Vector2(0.25, 0.0));
    out(6) = res3;  // 0.25
    out(7) = rho;   // 100.0 (capped at r1 / eps1)

    const Float r      = Float(10.0);
    const Float eps_vh = Float(0.1);

    // 2) Active slip with perpendicular warm-start lag:
    //    lam = (8, 0), rho = 100, u = (0, 0.2) -> q = (8, 20), q_hat.dot(u_hat) = 20/sqrt(464) = 0.928 < 0.99
    //    Must report res = ||u|| = 0.2 AND reset lam = (0, 0) since rho * ||u|| = 20 >= r = 10!
    Vector2     lam_slip(8.0, 0.0);
    Float       rho_slip  = Float(100.0);
    Float       prev_slip = Float(-1.0);
    const Float res_perp  = al_friction_dual_update(
        lam_slip, rho_slip, prev_slip, r, eps_vh, Vector2(0.0, 0.2));
    out(8) = res_perp;  // 0.2 (> eps_vh, triggers outer pass to eliminate lag!)
    out(9) = lam_slip.norm();  // 0.0 (reset cleanly to zero)

    // Next pass in pure +y slip with lam = 0: q = (0, 20) || u = (0, 0.2) -> res == 0
    const Float res_aligned = al_friction_dual_update(
        lam_slip, rho_slip, prev_slip, r, eps_vh, Vector2(0.0, 0.2));
    out(10) = res_aligned;  // 0.0

    // 3) Slow capped slip (rho * ||u|| < r but ||q|| >= r): aligns lam = r * u_hat
    Vector2 lam_slow(8.0, 0.0);
    Float   rho_slow  = Float(10.0);
    Float   prev_slow = Float(-1.0);
    (void)al_friction_dual_update(lam_slow, rho_slow, prev_slow, r, eps_vh, Vector2(0.3, 0.4));
    // u = (0.3, 0.4), ||u|| = 0.5, rho*||u|| = 5 < 10, q = (11, 4), ||q|| > 10 -> lam = 10 * (0.6, 0.8) = (6, 8)
    out(11) = (lam_slow - Vector2(6.0, 8.0)).norm();

    // 4) Warm-start continuity gates: load jump & tangent-plane rotation rejection
    const Vector3 fw(6.0, 0.0, 0.0);
    const Vector2 accepted =
        al_warm_project_lambda(Vector2(6.0, 0.0), fw, Float(10.0), Float(10.0));
    const Vector2 clamped = al_warm_project_lambda(
        Vector2(9.9, 0.0), Vector3(9.9, 0.0, 0.0), Float(10.0), Float(10.0));
    const Vector2 rej_load =
        al_warm_project_lambda(Vector2(6.0, 0.0), fw, Float(10.0), Float(4.0));
    // Rotated plane by 30 deg: projected raw_lam has cos(30 deg) * 6 = 5.196 -> cos^2 = 0.75 < 0.98
    const Vector2 rej_rot =
        al_warm_project_lambda(Vector2(5.1961524, 0.0), fw, Float(10.0), Float(10.0));

    out(12) = (accepted - Vector2(6.0, 0.0)).norm();
    out(13) = fabs(clamped.norm() - ALFrictionWarmRadiusRatio * Float(10.0));
    out(14) = rej_load.norm();
    out(15) = rej_rot.norm();
}
}  // namespace moreau_al_friction_test

TEST_CASE("Moreau-Yosida AL friction derivatives and quadratic majorizer across all 5 primitives",
          "[cuda][ipc][al_friction]")
{
    using namespace uipc;
    namespace cuda_tool = uipc::backend::cuda_tool;

    cuda_tool::DeviceBuffer<moreau_al_friction_test::DerivativeCheckSummary> d_summary(1);
    cuda_tool::DeviceBuffer<Float> d_mollified(2);

    moreau_al_friction_test::verify_all_al_primitives_kernel<<<1, 1>>>(
        d_summary.view(), d_mollified.view());
    CUDA_TOOL_CHECK(cudaGetLastError());

    moreau_al_friction_test::DerivativeCheckSummary h_summary{};
    d_summary.view().copy_to(&h_summary);

    std::vector<Float> h_moll(2, Float(-1));
    d_mollified.view().copy_to(h_moll.data());

    REQUIRE(h_summary.checked_cases == 20);  // 5 primitives x 4 regimes
    CHECK(h_summary.max_rel_grad_err < 1e-6);
    CHECK(h_summary.max_sym_err < 1e-12);
    CHECK(h_summary.min_quad_form >= -1e-12);
    CHECK(h_summary.max_majorizer_violation <= 1e-10);
    CHECK(h_moll[0] == Float(1));
    CHECK(h_moll[1] == Float(0));
}

TEST_CASE("Moreau-Yosida AL warm-start hash table deduplicates high-multiplicity PP/PE/PH pairs",
          "[cuda][ipc][al_friction]")
{
    using namespace uipc;
    namespace cuda_tool = uipc::backend::cuda_tool;

    constexpr int   table_cap      = 512;
    constexpr SizeT mask           = table_cap - 1;
    constexpr int   distinct_count = 120;
    constexpr int   dup_per_key    = 64;

    cuda_tool::DeviceBuffer<unsigned long long> d_keys(table_cap);
    cuda_tool::DeviceBuffer<Vector4i>           d_verts(table_cap);
    cuda_tool::DeviceBuffer<Vector4>            d_forces(table_cap);
    cuda_tool::DeviceBuffer<unsigned long long> d_ph_keys(table_cap);
    cuda_tool::DeviceBuffer<Vector4>            d_ph_forces(table_cap);
    cuda_tool::DeviceBuffer<int>                d_counts(4);

    CUDA_TOOL_CHECK(cudaMemset(d_keys.data(), 0, table_cap * sizeof(unsigned long long)));
    CUDA_TOOL_CHECK(cudaMemset(d_ph_keys.data(), 0, table_cap * sizeof(unsigned long long)));

    const int total_threads = distinct_count * dup_per_key;
    moreau_al_friction_test::stress_warm_hash_insert_kernel<<<(total_threads + 127) / 128, 128>>>(
        d_keys.data(),
        d_verts.data(),
        d_forces.data(),
        mask,
        d_ph_keys.data(),
        d_ph_forces.data(),
        distinct_count,
        dup_per_key);
    CUDA_TOOL_CHECK(cudaGetLastError());

    moreau_al_friction_test::stress_warm_hash_verify_kernel<<<1, 1>>>(
        d_keys.data(),
        d_verts.data(),
        d_forces.data(),
        mask,
        d_ph_keys.data(),
        d_ph_forces.data(),
        distinct_count,
        table_cap,
        d_counts.view());
    CUDA_TOOL_CHECK(cudaGetLastError());

    std::vector<int> h_counts(4, 0);
    d_counts.view().copy_to(h_counts.data());

    // Every single distinct simplex and PH pair survives the 64x duplicate storm,
    // and every 64x duplicate PP/PE/PH collapses into exactly 1 occupied hash slot.
    CHECK(h_counts[0] == distinct_count);
    CHECK(h_counts[1] == distinct_count);
    CHECK(h_counts[2] == distinct_count);
    CHECK(h_counts[3] == distinct_count);
}

TEST_CASE("Moreau-Yosida AL dual update and continuity gates", "[cuda][ipc][al_friction]")
{
    using namespace uipc;
    namespace cuda_tool = uipc::backend::cuda_tool;

    cuda_tool::DeviceBuffer<Float> d_out(16);
    moreau_al_friction_test::verify_dual_update_and_gates_kernel<<<1, 1>>>(d_out.view());
    CUDA_TOOL_CHECK(cudaGetLastError());

    std::vector<Float> h(16, Float(0));
    d_out.view().copy_to(h.data());

    CHECK(h[0] == Catch::Approx(0.5).margin(1e-12));
    CHECK(h[1] == Catch::Approx(5.0).margin(1e-12));
    CHECK(h[2] == Catch::Approx(10.0).margin(1e-12));
    CHECK(h[3] == Catch::Approx(0.3).margin(1e-12));
    CHECK(h[4] == Catch::Approx(8.0).margin(1e-12));
    CHECK(h[5] == Catch::Approx(40.0).margin(1e-12));
    CHECK(h[6] == Catch::Approx(0.25).margin(1e-12));
    CHECK(h[7] == Catch::Approx(100.0).margin(1e-12));
    CHECK(h[8] == Catch::Approx(0.2).margin(1e-12));
    CHECK(h[9] == Catch::Approx(0.0).margin(1e-12));
    CHECK(h[10] == Catch::Approx(0.0).margin(1e-12));
    CHECK(h[11] < 1e-12);
    CHECK(h[12] < 1e-12);
    CHECK(h[13] < 1e-12);
    CHECK(h[14] == Float(0));
    CHECK(h[15] == Float(0));
}
