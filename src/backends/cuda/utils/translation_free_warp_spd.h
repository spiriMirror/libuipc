#pragma once
#include <type_define.h>
#include <utils/four_vertex_translation_free_spd.h>
#include <utils/warp_spd.h>
#include <cfloat>

namespace uipc::backend::cuda
{
namespace translation_free_warp_spd_detail
{
    UIPC_DEVICE inline Float warp_max_abs(const Float* data, int count, int lane)
    {
        Float m = 0;
        for(int e = lane; e < count; e += 32)
            m = fmax(m, fabs(data[e]));
#pragma unroll
        for(int off = 16; off > 0; off >>= 1)
            m = fmax(m, __shfl_xor_sync(0xffffffffu, m, off));
        return m;
    }

    UIPC_DEVICE inline void warp_scale_inplace(Float* data, int count, Float factor, int lane)
    {
        for(int e = lane; e < count; e += 32)
            data[e] *= factor;
        __syncwarp();
    }
}  // namespace translation_free_warp_spd_detail

// Warp-cooperative translation-free PSD projection for a 4-vertex (12x12)
// symmetric Hessian in shared memory (column-major).
// H_full (144) is overwritten in-place with the lifted PSD 12x12 matrix.
// Scratch: tmp[108], A/A2/V/V2/P[81], rot[warp_spd_rot_size<9>], part[9].
UIPC_DEVICE inline void warp_project_four_vertex_translation_free_psd(
    Float* H_full, Float* tmp, Float* A, Float* A2, Float* V, Float* V2, Float* P, Float* rot, int* part, int lane)
{
    using namespace four_vertex_translation_free_spd_detail;
    using namespace translation_free_warp_spd_detail;

    const Float input_scale = warp_max_abs(H_full, 144, lane);
    const bool normalize_input = isfinite(input_scale) && input_scale > DBL_MAX / 8.0;
    if(normalize_input)
        warp_scale_inplace(H_full, 144, Float(1) / input_scale, lane);

    // 1) tmp = H_full * Q (12 x 9, column-major)
    for(int t = lane; t < 36; t += 32)
    {
        const int row  = t / 3;
        const int axis = t % 3;
        Float     r0, r1, r2;
        four_to_relative(H_full[row + axis * 12],
                         H_full[row + (3 + axis) * 12],
                         H_full[row + (6 + axis) * 12],
                         H_full[row + (9 + axis) * 12],
                         r0,
                         r1,
                         r2);
        tmp[row + axis * 12]       = Float(0.5) * r0;
        tmp[row + (3 + axis) * 12] = Float(0.5) * r1;
        tmp[row + (6 + axis) * 12] = Float(0.5) * r2;
    }
    __syncwarp();

    // 2) A = Q^T * tmp (9 x 9, column-major)
    if(lane < 27)
    {
        const int col  = lane / 3;
        const int axis = lane % 3;
        Float     r0, r1, r2;
        four_to_relative(tmp[axis + col * 12],
                         tmp[(3 + axis) + col * 12],
                         tmp[(6 + axis) + col * 12],
                         tmp[(9 + axis) + col * 12],
                         r0,
                         r1,
                         r2);
        A[axis + col * 9]       = Float(0.5) * r0;
        A[(3 + axis) + col * 9] = Float(0.5) * r1;
        A[(6 + axis) + col * 9] = Float(0.5) * r2;
    }
    __syncwarp();

    // 3) 9x9 PSD projection -> P[81]
    warp_make_spd<9>(A, A2, V, V2, rot, part, P, lane);

    // 4) tmp = Q * P (12 x 9, column-major)
    if(lane < 27)
    {
        const int col  = lane / 3;
        const int axis = lane % 3;
        Float     x0, x1, x2, x3;
        relative_to_four(
            P[axis + col * 9], P[(3 + axis) + col * 9], P[(6 + axis) + col * 9], x0, x1, x2, x3);
        tmp[axis + col * 12]       = Float(0.5) * x0;
        tmp[(3 + axis) + col * 12] = Float(0.5) * x1;
        tmp[(6 + axis) + col * 12] = Float(0.5) * x2;
        tmp[(9 + axis) + col * 12] = Float(0.5) * x3;
    }
    __syncwarp();

    // 5) H_full = tmp * Q^T (12 x 12, column-major)
    const Float out_scale = normalize_input ? Float(0.5) * input_scale : Float(0.5);
    for(int t = lane; t < 36; t += 32)
    {
        const int row  = t / 3;
        const int axis = t % 3;
        Float     x0, x1, x2, x3;
        relative_to_four(tmp[row + axis * 12],
                         tmp[row + (3 + axis) * 12],
                         tmp[row + (6 + axis) * 12],
                         x0,
                         x1,
                         x2,
                         x3);
        H_full[row + axis * 12]       = out_scale * x0;
        H_full[row + (3 + axis) * 12] = out_scale * x1;
        H_full[row + (6 + axis) * 12] = out_scale * x2;
        H_full[row + (9 + axis) * 12] = out_scale * x3;
    }
    __syncwarp();
}

// Warp-cooperative translation-free PSD projection for a 3-vertex (9x9)
// symmetric Hessian in shared memory (column-major).
// H_full (81) is overwritten in-place with the lifted PSD 9x9 matrix.
// Scratch: tmp[54], A/A2/V/V2/P[36], rot[warp_spd_rot_size<6>], part[6].
UIPC_DEVICE inline void warp_project_three_vertex_translation_free_psd(
    Float* H_full, Float* tmp, Float* A, Float* A2, Float* V, Float* V2, Float* P, Float* rot, int* part, int lane)
{
    using namespace four_vertex_translation_free_spd_detail;
    using namespace translation_free_warp_spd_detail;

    const Float input_scale = warp_max_abs(H_full, 81, lane);
    const bool normalize_input = isfinite(input_scale) && input_scale > DBL_MAX / 8.0;
    if(normalize_input)
        warp_scale_inplace(H_full, 81, Float(1) / input_scale, lane);

    // 1) tmp = H_full * Q (9 x 6, column-major)
    if(lane < 27)
    {
        const int row  = lane / 3;
        const int axis = lane % 3;
        Float     r0, r1;
        three_to_relative(H_full[row + axis * 9],
                          H_full[row + (3 + axis) * 9],
                          H_full[row + (6 + axis) * 9],
                          r0,
                          r1);
        tmp[row + axis * 9]       = r0;
        tmp[row + (3 + axis) * 9] = r1;
    }
    __syncwarp();

    // 2) A = Q^T * tmp (6 x 6, column-major)
    if(lane < 18)
    {
        const int col  = lane / 3;
        const int axis = lane % 3;
        Float     r0, r1;
        three_to_relative(
            tmp[axis + col * 9], tmp[(3 + axis) + col * 9], tmp[(6 + axis) + col * 9], r0, r1);
        A[axis + col * 6]       = r0;
        A[(3 + axis) + col * 6] = r1;
    }
    __syncwarp();

    // 3) 6x6 PSD projection -> P[36]
    warp_make_spd<6>(A, A2, V, V2, rot, part, P, lane);

    // 4) tmp = Q * P (9 x 6, column-major)
    if(lane < 18)
    {
        const int col  = lane / 3;
        const int axis = lane % 3;
        Float     x0, x1, x2;
        relative_to_three(P[axis + col * 6], P[(3 + axis) + col * 6], x0, x1, x2);
        tmp[axis + col * 9]       = x0;
        tmp[(3 + axis) + col * 9] = x1;
        tmp[(6 + axis) + col * 9] = x2;
    }
    __syncwarp();

    // 5) H_full = tmp * Q^T (9 x 9, column-major)
    const Float out_scale = normalize_input ? input_scale : Float(1);
    if(lane < 27)
    {
        const int row  = lane / 3;
        const int axis = lane % 3;
        Float     x0, x1, x2;
        relative_to_three(tmp[row + axis * 9], tmp[row + (3 + axis) * 9], x0, x1, x2);
        H_full[row + axis * 9]       = out_scale * x0;
        H_full[row + (3 + axis) * 9] = out_scale * x1;
        H_full[row + (6 + axis) * 9] = out_scale * x2;
    }
    __syncwarp();
}

// Warp-cooperative translation-free PSD projection for a 2-vertex (6x6)
// symmetric Hessian in shared memory (column-major).
// H_full (36) is overwritten in-place with the lifted PSD 6x6 matrix.
// Scratch: A/A2/V/V2/P[9], rot[warp_spd_rot_size<3>], part[3].
UIPC_DEVICE inline void warp_project_two_vertex_translation_free_psd(
    Float* H_full, Float* A, Float* A2, Float* V, Float* V2, Float* P, Float* rot, int* part, int lane)
{
    using namespace translation_free_warp_spd_detail;

    const Float input_scale = warp_max_abs(H_full, 36, lane);
    const bool normalize_input = isfinite(input_scale) && input_scale > DBL_MAX / 8.0;
    if(normalize_input)
        warp_scale_inplace(H_full, 36, Float(1) / input_scale, lane);

    // 1) A = Q^T * H_full * Q = 0.5 * (H00 - H01 - H10 + H11) (3 x 3)
    if(lane < 9)
    {
        const int row = lane % 3;
        const int col = lane / 3;
        A[lane]       = Float(0.5)
                  * (H_full[row + col * 6] - H_full[row + (3 + col) * 6]
                     - H_full[(3 + row) + col * 6] + H_full[(3 + row) + (3 + col) * 6]);
    }
    __syncwarp();

    // 2) 3x3 PSD projection -> P[9]
    warp_make_spd<3>(A, A2, V, V2, rot, part, P, lane);

    // 3) H_full = Q * P * Q^T = 0.5 * [[P, -P], [-P, P]]
    const Float out_scale = normalize_input ? Float(0.5) * input_scale : Float(0.5);
    if(lane < 9)
    {
        const int   row                   = lane % 3;
        const int   col                   = lane / 3;
        const Float v                     = out_scale * P[lane];
        H_full[row + col * 6]             = v;
        H_full[row + (3 + col) * 6]       = -v;
        H_full[(3 + row) + col * 6]       = -v;
        H_full[(3 + row) + (3 + col) * 6] = v;
    }
    __syncwarp();
}
}  // namespace uipc::backend::cuda
