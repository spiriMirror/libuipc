#pragma once
#include <type_define.h>
#include <utils/distance/point_point.h>
#include <utils/distance/point_edge.h>
#include <utils/distance/point_triangle.h>
#include <utils/distance/edge_edge.h>
#include <cuda_tool/cuda_tool.h>

namespace uipc::backend::cuda::distance
{
namespace detail
{
    template <int N>
    UIPC_GENERIC IndexT active_count(const Vector<IndexT, N>& flag)
    {
        IndexT count = 0;
#pragma unroll
        for(IndexT i = 0; i < N; ++i)
            count += flag[i];
        return count;
    }

    inline UIPC_GENERIC Vector<IndexT, 2> pp_from_pe(const Vector<IndexT, 3>& flag)
    {
        UIPC_KERNEL_ASSERT(detail::active_count(flag) == 2, "active count mismatch");

        Vector<IndexT, 2> offsets;
        if(flag[0] == 0)
        {
            offsets = {1, 2};
        }
        else if(flag[1] == 0)
        {
            offsets = {0, 2};
        }
        else if(flag[2] == 0)
        {
            offsets = {0, 1};
        }
        else
        {
            UIPC_KERNEL_ERROR_WITH_LOCATION(
                "Invalid flag (%d,%d,%d)", flag[0], flag[1], flag[2]);
        }
        return offsets;
    }

    inline UIPC_GENERIC Vector<IndexT, 3> pe_from_pt(const Vector<IndexT, 4>& flag)
    {
        UIPC_KERNEL_ASSERT(detail::active_count(flag) == 3,
                           "active count mismatch, yours=(%d,%d,%d,%d)",
                           flag[0],
                           flag[1],
                           flag[2],
                           flag[3]);

        Vector<IndexT, 3> offsets;
        if(flag[0] == 0)
        {
            offsets = {1, 2, 3};
        }
        else if(flag[1] == 0)
        {
            offsets = {0, 2, 3};
        }
        else if(flag[2] == 0)
        {
            offsets = {0, 1, 3};
        }
        else if(flag[3] == 0)
        {
            offsets = {0, 1, 2};
        }
        else
        {
            UIPC_KERNEL_ERROR_WITH_LOCATION(
                "Invalid flag (%d,%d,%d,%d)", flag[0], flag[1], flag[2], flag[3]);
        }
        return offsets;
    }

    inline UIPC_GENERIC Vector<IndexT, 2> pp_from_pt(const Vector<IndexT, 4>& flag)
    {
        UIPC_KERNEL_ASSERT(detail::active_count(flag) == 2,
                           "active count mismatch, yours=(%d,%d,%d,%d)",
                           flag[0],
                           flag[1],
                           flag[2],
                           flag[3]);

        Vector<IndexT, 2> offsets;
        constexpr IndexT  N = 4;
        constexpr IndexT  M = 2;

        IndexT iM = 0;
#pragma unroll
        for(IndexT iN = 0; iN < N; ++iN)
        {
            if(flag[iN])
            {
                UIPC_KERNEL_ASSERT(iM < M, "active mismatch");
                offsets[iM] = iN;
                ++iM;
            }
        }
        return offsets;
    }

    inline UIPC_GENERIC Vector<IndexT, 3> pe_from_ee(const Vector<IndexT, 4>& flag)
    {
        UIPC_KERNEL_ASSERT(detail::active_count(flag) == 3,
                           "active count mismatch, yours=(%d,%d,%d,%d)",
                           flag[0],
                           flag[1],
                           flag[2],
                           flag[3]);

        Vector<IndexT, 3> offsets;  // [P, E0, E1]
        if(flag[0] == 0)
        {
            offsets = {1, 2, 3};
        }
        else if(flag[1] == 0)
        {
            offsets = {0, 2, 3};
        }
        else if(flag[2] == 0)
        {
            offsets = {3, 0, 1};
        }
        else if(flag[3] == 0)
        {
            offsets = {2, 0, 1};
        }
        return offsets;
    }

    inline UIPC_GENERIC Vector<IndexT, 2> pp_from_ee(const Vector<IndexT, 4>& flag)
    {
        UIPC_KERNEL_ASSERT(detail::active_count(flag) == 2,
                           "active count mismatch, yours=(%d,%d,%d,%d)",
                           flag[0],
                           flag[1],
                           flag[2],
                           flag[3]);

        Vector<IndexT, 2> offsets;
        constexpr IndexT  N = 4;
        constexpr IndexT  M = 2;

        IndexT iM = 0;
#pragma unroll
        for(IndexT iN = 0; iN < N; ++iN)
        {
            if(flag[iN])
            {
                UIPC_KERNEL_ASSERT(iM < M, "active mismatch");
                offsets[iM] = iN;
                ++iM;
            }
        }
        return offsets;
    }
}  // namespace detail


UIPC_GENERIC inline IndexT degenerate_point_triangle(const Vector<IndexT, 4>& flag,
                                                     Vector<IndexT, 4>& offsets)
{
    // collect active indices
    IndexT dim = detail::active_count(flag);
    if(dim == 2)
    {
        offsets.head<2>() = detail::pp_from_pt(flag);
    }
    else if(dim == 3)
    {
        offsets.head<3>() = detail::pe_from_pt(flag);
    }
    else if(dim == 4)
    {
        offsets = {0, 1, 2, 3};
    }
    return dim;
}

UIPC_GENERIC inline IndexT degenerate_edge_edge(const Vector<IndexT, 4>& flag,
                                                Vector<IndexT, 4>& offsets)
{
    // collect active indices
    IndexT dim = detail::active_count(flag);
    if(dim == 2)
    {
        offsets.head<2>() = detail::pp_from_ee(flag);
    }
    else if(dim == 3)
    {
        offsets.head<3>() = detail::pe_from_ee(flag);
    }
    else if(dim == 4)
    {
        offsets = {0, 1, 2, 3};
    }
    return dim;
}

UIPC_GENERIC inline IndexT degenerate_point_edge(const Vector<IndexT, 3>& flag,
                                                 Vector<IndexT, 3>& offsets)
{
    // collect active indices
    IndexT dim = detail::active_count(flag);
    if(dim == 2)
    {
        offsets.head<2>() = detail::pp_from_pe(flag);
    }
    else if(dim == 3)
    {
        offsets = {0, 1, 2};
    }
    return dim;
}

template <typename T>
UIPC_GENERIC Vector<IndexT, 2> point_point_distance_flag(const Eigen::Vector<T, 3>& p0,
                                                         const Eigen::Vector<T, 3>& p1)
{
    return Vector<IndexT, 2>{1, 1};
}

template <typename T>
UIPC_GENERIC Vector<IndexT, 3> point_edge_distance_flag(const Eigen::Vector<T, 3>& p,
                                                        const Eigen::Vector<T, 3>& e0,
                                                        const Eigen::Vector<T, 3>& e1)
{
    Vector<IndexT, 3> F;
    F[0] = 1;

    Vector<T, 3> e  = e1 - e0;
    T            e2 = e.squaredNorm();
    if(e2 <= static_cast<T>(0.0))
    {
        // Degenerate edge -> fallback to point-point against the nearest endpoint.
        T d0 = (p - e0).squaredNorm();
        T d1 = (p - e1).squaredNorm();
        F[1] = (d0 <= d1) ? 1 : 0;
        F[2] = (d0 <= d1) ? 0 : 1;
        return F;
    }
    auto ratio = e.dot(p - e0) / e2;

    F[1] = ratio < 1.0 ? 1 : 0;
    F[2] = ratio > 0.0 ? 1 : 0;

    return F;
}

template <typename T>
UIPC_GENERIC Vector4i point_triangle_distance_flag(const Eigen::Vector<T, 3>& p,
                                                   const Eigen::Vector<T, 3>& t0,
                                                   const Eigen::Vector<T, 3>& t1,
                                                   const Eigen::Vector<T, 3>& t2)
{
    Vector4i F;
    F[0] = 1;

    // clear flags
    F[1] = 0;
    F[2] = 0;
    F[3] = 0;

    //tex:
    // $$ B =
    // \begin{bmatrix}
    // T_1 - T_0 \\
    // T_2 - T_0
    // \end{bmatrix}
    // $$
    Eigen::Matrix<T, 2, 3> basis;
    basis.row(0) = (t1 - t0).transpose();
    basis.row(1) = (t2 - t0).transpose();

    const Eigen::Vector<T, 3> nVec = basis.row(0).cross(basis.row(1));

    Eigen::Matrix<T, 2, 3> param;

    basis.row(1)                        = basis.row(0).cross(nVec);
    Eigen::Matrix<T, 2, 2> basis_basisT = basis * basis.transpose();
    auto                   invBasis = cuda_tool::eigen::inverse(basis_basisT);

    param.col(0) = invBasis * (basis * (p - t0));

    if(param(0, 0) > 0.0 && param(0, 0) < 1.0 && param(1, 0) >= 0.0)
    {
        // PE t0t1
        F[1] = 1;
        F[2] = 1;
    }
    else
    {
        basis.row(0) = (t2 - t1).transpose();

        basis.row(1) = basis.row(0).cross(nVec);

        Eigen::Matrix<T, 2, 2> basis_basisT = basis * basis.transpose();
        auto invBasis = cuda_tool::eigen::inverse(basis_basisT);

        param.col(1) = invBasis * (basis * (p - t1));

        if(param(0, 1) > 0.0 && param(0, 1) < 1.0 && param(1, 1) >= 0.0)
        {
            // PE t1t2
            F[2] = 1;
            F[3] = 1;
        }
        else
        {
            basis.row(0) = (t0 - t2).transpose();

            basis.row(1) = basis.row(0).cross(nVec);

            Eigen::Matrix<T, 2, 2> basis_basisT = basis * basis.transpose();
            auto invBasis = cuda_tool::eigen::inverse(basis_basisT);
            param.col(2)  = invBasis * (basis * (p - t2));

            if(param(0, 2) > 0.0 && param(0, 2) < 1.0 && param(1, 2) >= 0.0)
            {
                // PE t2t0
                F[3] = 1;
                F[1] = 1;
            }
            else
            {
                if(param(0, 0) <= 0.0 && param(0, 2) >= 1.0)
                {
                    // PP t0
                    F[1] = 1;
                }
                else if(param(0, 1) <= 0.0 && param(0, 0) >= 1.0)
                {
                    // PP t1
                    F[2] = 1;
                }
                else if(param(0, 2) <= 0.0 && param(0, 1) >= 1.0)
                {
                    // PP t2
                    F[3] = 1;
                }
                else
                {  // PT
                    F[1] = 1;
                    F[2] = 1;
                    F[3] = 1;
                }
            }
        }
    }

    return F;
}

namespace detail
{
    template <typename T>
    UIPC_GENERIC void update_ee_near_parallel_candidate(const Eigen::Vector<T, 3>& p,
                                                        const Eigen::Vector<T, 3>& s0,
                                                        const Eigen::Vector<T, 3>& s1,
                                                        T&              minD,
                                                        Vector4i&       F,
                                                        const Vector4i& F_pe,
                                                        const Vector4i& F_pp0,
                                                        const Vector4i& F_pp1,
                                                        bool is_initial)
    {
        auto pe_flag = point_edge_distance_flag(p, s0, s1);
        T    d;
        if(pe_flag[1] && pe_flag[2])
            point_edge_distance2(p, s0, s1, d);
        else if(pe_flag[1])
            point_point_distance2(p, s0, d);
        else
            point_point_distance2(p, s1, d);
        if(is_initial || d < minD)
        {
            minD = d;
            if(pe_flag[1] && pe_flag[2])
                F = F_pe;
            else if(pe_flag[1])
                F = F_pp0;
            else
                F = F_pp1;
        }
    }
}  // namespace detail

template <typename T>
UIPC_GENERIC Vector4i edge_edge_distance_flag(const Eigen::Vector<T, 3>& ea0,
                                              const Eigen::Vector<T, 3>& ea1,
                                              const Eigen::Vector<T, 3>& eb0,
                                              const Eigen::Vector<T, 3>& eb1)
{
    Vector4i    F                 = {1, 1, 1, 1};  // default EE
    constexpr T kEeParallelRelTol = static_cast<T>(1e-12);

    Eigen::Vector<T, 3> u  = ea1 - ea0;
    Eigen::Vector<T, 3> v  = eb1 - eb0;
    Eigen::Vector<T, 3> w  = ea0 - eb0;
    T                   a  = u.squaredNorm();  // always >= 0
    T                   b  = u.dot(v);
    T                   c  = v.squaredNorm();  // always >= 0
    T                   d  = u.dot(w);
    T                   e  = v.dot(w);
    T                   D  = a * c - b * b;  // always >= 0
    T                   tD = D;  // tc = tN / tD, default tD = D >= 0
    T                   sN, tN;
    T                   uxv2          = u.cross(v).squaredNorm();
    bool                near_parallel = (uxv2 <= kEeParallelRelTol * a * c);

    // For near-parallel/collinear edges, avoid the dim==4 EE branch (line-line
    // distance). Evaluate typed point-edge candidates (PP/PE) and pick the
    // minimum typed case, following the distance-type idea in C-IPC.
    if(near_parallel)
    {
        T minD = 0;
        detail::update_ee_near_parallel_candidate(
            ea0, eb0, eb1, minD, F, Vector4i{1, 0, 1, 1}, Vector4i{1, 0, 1, 0}, Vector4i{1, 0, 0, 1}, true);
        detail::update_ee_near_parallel_candidate(
            ea1, eb0, eb1, minD, F, Vector4i{0, 1, 1, 1}, Vector4i{0, 1, 1, 0}, Vector4i{0, 1, 0, 1}, false);
        detail::update_ee_near_parallel_candidate(
            eb0, ea0, ea1, minD, F, Vector4i{1, 1, 1, 0}, Vector4i{1, 0, 1, 0}, Vector4i{0, 1, 1, 0}, false);
        detail::update_ee_near_parallel_candidate(
            eb1, ea0, ea1, minD, F, Vector4i{1, 1, 0, 1}, Vector4i{1, 0, 0, 1}, Vector4i{0, 1, 0, 1}, false);
        return F;
    }

    // compute the line parameters of the two closest points
    sN = (b * e - c * d);
    if(sN <= 0.0)
    {  // sc < 0 => the s=0 edge is visible
        tN = e;
        tD = c;

        // PE: Ea0Eb0Eb1

        F[0] = 1;  // Ea0
        F[1] = 0;
        F[2] = 1;  // Eb0
        F[3] = 1;  // Eb1
    }
    else if(sN >= D)
    {  // sc > 1  => the s=1 edge is visible
        tN = e + b;
        tD = c;
        // PE: Ea1Eb0Eb1

        F[0] = 0;
        F[1] = 1;  // Ea1
        F[2] = 1;  // Eb0
        F[3] = 1;  // Eb1
    }
    else
    {
        tN = (a * e - b * d);
        if(tN > 0.0 && tN < tD && u.cross(v).dot(w) == 0.0)
        {
            // avoid coplanar or nearly parallel EE
            if(sN < D / 2)
            {
                tN = e;
                tD = c;
                // PE: Ea0Eb0Eb1
                F[0] = 1;  // Ea0
                F[1] = 0;
                F[2] = 1;  // Eb0
                F[3] = 1;  // Eb1
            }
            else
            {
                tN = e + b;
                tD = c;
                // PE: Ea1Eb0Eb1
                F[0] = 0;
                F[1] = 1;  // Ea1
                F[2] = 1;  // Eb0
                F[3] = 1;  // Eb1
            }
        }
        // else defaultCase stays as EE
    }

    if(tN <= 0.0)
    {  // tc < 0 => the t=0 edge is visible
        // recompute sc for this edge
        if(-d <= 0.0)
        {
            // PP: Ea0Eb0
            F[0] = 1;  // Ea0
            F[1] = 0;
            F[2] = 1;  // Eb0
            F[3] = 0;
        }
        else if(-d >= a)
        {
            // PP: Ea1Eb0
            F[0] = 0;
            F[1] = 1;  // Ea1
            F[2] = 1;  // Eb0
            F[3] = 0;
        }
        else
        {
            // PE: Eb0Ea0Ea1
            F[0] = 1;  // Ea0
            F[1] = 1;  // Ea1
            F[2] = 1;  // Eb0
            F[3] = 0;
        }
    }
    else if(tN >= tD)
    {  // tc > 1  => the t=1 edge is visible
        // recompute sc for this edge
        if((-d + b) <= 0.0)
        {
            // PP: Ea0Eb1
            F[0] = 1;  // Ea0
            F[1] = 0;
            F[2] = 0;
            F[3] = 1;  // Eb1
        }
        else if((-d + b) >= a)
        {
            // PP: Ea1Eb1
            F[0] = 0;
            F[1] = 1;  // Ea1
            F[2] = 0;
            F[3] = 1;  // Eb1
        }
        else
        {
            // PE: Eb1Ea0Ea1
            F[0] = 1;  // Ea0
            F[1] = 1;  // Ea1
            F[2] = 0;
            F[3] = 1;  // Eb1
        }
    }

    return F;
}

template <typename T>
UIPC_GENERIC void point_point_distance2(const Vector2i&            flag,
                                        const Eigen::Vector<T, 3>& a,
                                        const Eigen::Vector<T, 3>& b,
                                        T&                         D)
{
    point_point_distance2(a, b, D);
}

template <typename T>
UIPC_GENERIC void point_edge_distance2(const Vector<IndexT, 3>&   flag,
                                       const Eigen::Vector<T, 3>& p,
                                       const Eigen::Vector<T, 3>& e0,
                                       const Eigen::Vector<T, 3>& e1,
                                       T&                         D)
{
    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {p, e0, e1};

    if(dim == 2)
    {
        Vector2i offsets = detail::pp_from_pe(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];

        point_point_distance2(P0, P1, D);
    }
    else if(dim == 3)
    {
        point_edge_distance2(p, e0, e1, D);
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION("Invalid flag (%d,%d,%d)", flag[0], flag[1], flag[2]);
    }
}

template <typename T>
UIPC_GENERIC void point_triangle_distance2(const Vector4i&            flag,
                                           const Eigen::Vector<T, 3>& p,
                                           const Eigen::Vector<T, 3>& t0,
                                           const Eigen::Vector<T, 3>& t1,
                                           const Eigen::Vector<T, 3>& t2,
                                           T&                         D)
{
    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {p, t0, t1, t2};

    if(dim == 2)
    {
        Vector2i offsets = detail::pp_from_pt(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];

        point_point_distance2(P0, P1, D);
    }
    else if(dim == 3)
    {
        Vector3i offsets = detail::pe_from_pt(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];
        auto&    P2      = P[offsets[2]];

        point_edge_distance2(P0, P1, P2, D);
    }
    else if(dim == 4)
    {
        point_triangle_distance2(p, t0, t1, t2, D);
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION(
            "Invalid flag (%d,%d,%d,%d)", flag[0], flag[1], flag[2], flag[3]);
    }
}

template <typename T>
UIPC_GENERIC void edge_edge_distance2(const Vector4i&            flag,
                                      const Eigen::Vector<T, 3>& ea0,
                                      const Eigen::Vector<T, 3>& ea1,
                                      const Eigen::Vector<T, 3>& eb0,
                                      const Eigen::Vector<T, 3>& eb1,
                                      T&                         D)
{
    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {ea0, ea1, eb0, eb1};

    if(dim == 2)
    {
        Vector2i offsets = detail::pp_from_ee(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];

        point_point_distance2(P0, P1, D);
    }
    else if(dim == 3)
    {
        Vector3i offsets = detail::pe_from_ee(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];
        auto&    P2      = P[offsets[2]];

        point_edge_distance2(P0, P1, P2, D);
    }
    else if(dim == 4)
    {
        edge_edge_distance2(ea0, ea1, eb0, eb1, D);
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION(
            "Invalid flag (%d,%d,%d,%d)", flag[0], flag[1], flag[2], flag[3]);
    }
}

template <typename T>
UIPC_GENERIC void point_point_distance2_gradient(const Vector2i& flag,
                                                 const Eigen::Vector<T, 3>& a,
                                                 const Eigen::Vector<T, 3>& b,
                                                 Eigen::Vector<T, 6>&       G)
{
    G.template segment<3>(0) = 2.0 * (a - b);
    G.template segment<3>(3) = -G.template segment<3>(0);
}

template <typename T>
UIPC_GENERIC void point_edge_distance2_gradient(const Vector<IndexT, 3>&   flag,
                                                const Eigen::Vector<T, 3>& p,
                                                const Eigen::Vector<T, 3>& e0,
                                                const Eigen::Vector<T, 3>& e1,
                                                Eigen::Vector<T, 9>&       G)
{
    G.setZero();

    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {p, e0, e1};

    if(dim == 2)
    {
        Vector2i offsets = detail::pp_from_pe(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];

        Vector<T, 6> G6;
        point_point_distance2_gradient(P0, P1, G6);

#pragma unroll
        for(int i = 0; i < 2; ++i)
            G.segment<3>(offsets[i] * 3) = G6.segment<3>(i * 3);
    }
    else if(dim == 3)
    {
        details::g_PE3D(p[0], p[1], p[2], e0[0], e0[1], e0[2], e1[0], e1[1], e1[2], G.data());
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION("Invalid flag (%d,%d,%d)", flag[0], flag[1], flag[2]);
    }
}

template <typename T>
UIPC_GENERIC void point_triangle_distance2_gradient(const Vector4i& flag,
                                                    const Eigen::Vector<T, 3>& p,
                                                    const Eigen::Vector<T, 3>& t0,
                                                    const Eigen::Vector<T, 3>& t1,
                                                    const Eigen::Vector<T, 3>& t2,
                                                    Eigen::Vector<T, 12>& G)
{
    G.setZero();

    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {p, t0, t1, t2};

    if(dim == 2)
    {
        Vector2i offsets = detail::pp_from_pt(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];

        Vector<T, 6> G6;
        point_point_distance2_gradient(P0, P1, G6);

#pragma unroll
        for(int i = 0; i < 2; ++i)
            G.segment<3>(offsets[i] * 3) = G6.segment<3>(i * 3);
    }
    else if(dim == 3)
    {
        Vector3i offsets = detail::pe_from_pt(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];
        auto&    P2      = P[offsets[2]];

        Vector<T, 9> G9;
        point_edge_distance2_gradient(P0, P1, P2, G9);

#pragma unroll
        for(int i = 0; i < 3; ++i)
            G.segment<3>(offsets[i] * 3) = G9.segment<3>(i * 3);
    }
    else if(dim == 4)
    {
        details::g_PT(
            p[0], p[1], p[2], t0[0], t0[1], t0[2], t1[0], t1[1], t1[2], t2[0], t2[1], t2[2], G.data());
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION(
            "Invalid flag (%d,%d,%d,%d)", flag[0], flag[1], flag[2], flag[3]);
    }
}

template <typename T>
UIPC_GENERIC void edge_edge_distance2_gradient(const Vector4i&            flag,
                                               const Eigen::Vector<T, 3>& ea0,
                                               const Eigen::Vector<T, 3>& ea1,
                                               const Eigen::Vector<T, 3>& eb0,
                                               const Eigen::Vector<T, 3>& eb1,
                                               Eigen::Vector<T, 12>&      G)
{
    G.setZero();

    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {ea0, ea1, eb0, eb1};

    if(dim == 2)
    {
        Vector2i     offsets = detail::pp_from_ee(flag);
        auto&        P0      = P[offsets[0]];
        auto&        P1      = P[offsets[1]];
        Vector<T, 6> G6;
        point_point_distance2_gradient(P0, P1, G6);

#pragma unroll
        for(int i = 0; i < 2; ++i)
            G.segment<3>(offsets[i] * 3) = G6.segment<3>(i * 3);
    }
    else if(dim == 3)
    {
        Vector3i offsets = detail::pe_from_ee(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];
        auto&    P2      = P[offsets[2]];

        Vector<T, 9> G9;
        point_edge_distance2_gradient(P0, P1, P2, G9);

#pragma unroll
        for(int i = 0; i < 3; ++i)
            G.segment<3>(offsets[i] * 3) = G9.segment<3>(i * 3);
    }
    else if(dim == 4)
    {
        details::g_EE(ea0[0],
                      ea0[1],
                      ea0[2],
                      ea1[0],
                      ea1[1],
                      ea1[2],
                      eb0[0],
                      eb0[1],
                      eb0[2],
                      eb1[0],
                      eb1[1],
                      eb1[2],
                      G.data());
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION(
            "Invalid flag (%d,%d,%d,%d)", flag[0], flag[1], flag[2], flag[3]);
    }
}

template <typename T, typename Hessian = Eigen::Matrix<T, 6, 6>>
UIPC_GENERIC void point_point_distance2_hessian(const Vector2i&            flag,
                                                const Eigen::Vector<T, 3>& a,
                                                const Eigen::Vector<T, 3>& b,
                                                Hessian&                   H)
{
    H.setZero();
    H.diagonal().setConstant(2.0);
    H(0, 3) = H(1, 4) = H(2, 5) = H(3, 0) = H(4, 1) = H(5, 2) = -2.0;
}

template <typename T, typename Hessian = Eigen::Matrix<T, 9, 9>>
UIPC_GENERIC void point_edge_distance2_hessian(const Vector<IndexT, 3>&   flag,
                                               const Eigen::Vector<T, 3>& p,
                                               const Eigen::Vector<T, 3>& e0,
                                               const Eigen::Vector<T, 3>& e1,
                                               Hessian&                   H)
{
    H.setZero();

    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {p, e0, e1};

    if(dim == 2)
    {
        Vector2i  offsets = detail::pp_from_pe(flag);
        const int o0      = offsets[0] * 3;
        const int o1      = offsets[1] * 3;
#pragma unroll
        for(int k = 0; k < 3; ++k)
        {
            H(o0 + k, o0 + k) = T(2.0);
            H(o1 + k, o1 + k) = T(2.0);
            H(o0 + k, o1 + k) = T(-2.0);
            H(o1 + k, o0 + k) = T(-2.0);
        }
    }
    else if(dim == 3)
    {
        details::H_PE3D(p[0], p[1], p[2], e0[0], e0[1], e0[2], e1[0], e1[1], e1[2], H.data());
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION("Invalid flag (%d,%d,%d)", flag[0], flag[1], flag[2]);
    }
}

template <typename T, typename Hessian = Eigen::Matrix<T, 12, 12>>
UIPC_GENERIC void point_triangle_distance2_hessian(const Vector4i& flag,
                                                   const Eigen::Vector<T, 3>& p,
                                                   const Eigen::Vector<T, 3>& t0,
                                                   const Eigen::Vector<T, 3>& t1,
                                                   const Eigen::Vector<T, 3>& t2,
                                                   Hessian& H,
                                                   T*       h9_scratch = nullptr)
{
    H.setZero();

    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {p, t0, t1, t2};

    if(dim == 2)
    {
        Vector2i  offsets = detail::pp_from_pt(flag);
        const int o0      = offsets[0] * 3;
        const int o1      = offsets[1] * 3;
#pragma unroll
        for(int k = 0; k < 3; ++k)
        {
            H(o0 + k, o0 + k) = T(2.0);
            H(o1 + k, o1 + k) = T(2.0);
            H(o0 + k, o1 + k) = T(-2.0);
            H(o1 + k, o0 + k) = T(-2.0);
        }
    }
    else if(dim == 3)
    {
        Vector3i offsets = detail::pe_from_pt(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];
        auto&    P2      = P[offsets[2]];

        if(h9_scratch != nullptr)
        {
            details::H_PE3D(
                P0[0], P0[1], P0[2], P1[0], P1[1], P1[2], P2[0], P2[1], P2[2], h9_scratch);
            Eigen::Map<const Eigen::Matrix<T, 9, 9>> H9(h9_scratch);
#pragma unroll
            for(int i = 0; i < 3; ++i)
                for(int j = 0; j < 3; ++j)
                    H.template block<3, 3>(offsets[i] * 3, offsets[j] * 3) =
                        H9.template block<3, 3>(i * 3, j * 3);
        }
        else
        {
            Eigen::Matrix<T, 9, 9> H9;
            point_edge_distance2_hessian(P0, P1, P2, H9);
#pragma unroll
            for(int i = 0; i < 3; ++i)
                for(int j = 0; j < 3; ++j)
                    H.template block<3, 3>(offsets[i] * 3, offsets[j] * 3) =
                        H9.template block<3, 3>(i * 3, j * 3);
        }
    }
    else if(dim == 4)
    {
        details::H_PT(
            p[0], p[1], p[2], t0[0], t0[1], t0[2], t1[0], t1[1], t1[2], t2[0], t2[1], t2[2], H.data());
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION(
            "Invalid flag (%d,%d,%d,%d)", flag[0], flag[1], flag[2], flag[3]);
    }
}

template <typename T, typename Hessian = Eigen::Matrix<T, 12, 12>>
UIPC_GENERIC void edge_edge_distance2_hessian(const Vector4i&            flag,
                                              const Eigen::Vector<T, 3>& ea0,
                                              const Eigen::Vector<T, 3>& ea1,
                                              const Eigen::Vector<T, 3>& eb0,
                                              const Eigen::Vector<T, 3>& eb1,
                                              Hessian&                   H,
                                              T*                         h9_scratch = nullptr)
{
    H.setZero();

    IndexT              dim = detail::active_count(flag);
    Eigen::Vector<T, 3> P[] = {ea0, ea1, eb0, eb1};

    if(dim == 2)
    {
        Vector2i  offsets = detail::pp_from_ee(flag);
        const int o0      = offsets[0] * 3;
        const int o1      = offsets[1] * 3;
#pragma unroll
        for(int k = 0; k < 3; ++k)
        {
            H(o0 + k, o0 + k) = T(2.0);
            H(o1 + k, o1 + k) = T(2.0);
            H(o0 + k, o1 + k) = T(-2.0);
            H(o1 + k, o0 + k) = T(-2.0);
        }
    }
    else if(dim == 3)
    {
        Vector3i offsets = detail::pe_from_ee(flag);
        auto&    P0      = P[offsets[0]];
        auto&    P1      = P[offsets[1]];
        auto&    P2      = P[offsets[2]];

        if(h9_scratch != nullptr)
        {
            details::H_PE3D(
                P0[0], P0[1], P0[2], P1[0], P1[1], P1[2], P2[0], P2[1], P2[2], h9_scratch);
            Eigen::Map<const Eigen::Matrix<T, 9, 9>> H9(h9_scratch);
#pragma unroll
            for(int i = 0; i < 3; ++i)
                for(int j = 0; j < 3; ++j)
                    H.template block<3, 3>(offsets[i] * 3, offsets[j] * 3) =
                        H9.template block<3, 3>(i * 3, j * 3);
        }
        else
        {
            Eigen::Matrix<T, 9, 9> H9;
            point_edge_distance2_hessian(P0, P1, P2, H9);
#pragma unroll
            for(int i = 0; i < 3; ++i)
                for(int j = 0; j < 3; ++j)
                    H.template block<3, 3>(offsets[i] * 3, offsets[j] * 3) =
                        H9.template block<3, 3>(i * 3, j * 3);
        }
    }
    else if(dim == 4)
    {
        details::H_EE(ea0[0],
                      ea0[1],
                      ea0[2],
                      ea1[0],
                      ea1[1],
                      ea1[2],
                      eb0[0],
                      eb0[1],
                      eb0[2],
                      eb1[0],
                      eb1[1],
                      eb1[2],
                      H.data());
    }
    else
    {
        UIPC_KERNEL_ERROR_WITH_LOCATION(
            "Invalid flag (%d,%d,%d,%d)", flag[0], flag[1], flag[2], flag[3]);
    }
}
}  // namespace uipc::backend::cuda::distance
