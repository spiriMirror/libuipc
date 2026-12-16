#include <affine_body/affine_body_diff_parm_reporter.h>
#include <affine_body/abd_dytopo_effect_receiver.h>
#include <contact_system/global_contact_manager.h>
#include <utils/matrix_assembler.h>
#include <utils/matrix_unpacker.h>
#include <cuda_tool/cub.h>
#include <kernel_cout.h>

namespace uipc::backend::cuda::sym::diff_v2b
{
#include <affine_body/constitutions/sym/diffG12.inl>
}

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5>
    __global__ void AbdDiffContactV2b_diff_k0_kernel(int count,
                                                     Capture0 diff_rest_position,
                                                     Capture1 grad,
                                                     Capture2 is_diff_vert,
                                                     Capture3 is_diff_vert_offsets,
                                                     Capture4 vert_offset,
                                                     Capture5 grad_count)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_vI, g]    = grad(I);
        IndexT          vI       = global_vI - vert_offset;
        const Vector3i& diff_pos = diff_rest_position(vI);

        if(diff_pos.maxCoeff() >= 0)
        {
            is_diff_vert(I) = 1;
        }
        else
        {
            is_diff_vert(I) = 0;
        }

        if(I == 0)
        {
            is_diff_vert_offsets(grad_count) = 0;  // set the last element to 0
        }
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4>
    __global__ void AbdDiffContactV2b_diff_k1_kernel(int      count,
                                                     Capture0 is_diff_vert,
                                                     Capture1 is_diff_vert_offsets,
                                                     Capture2 grad,
                                                     Capture3 diff_vert_contact_gradient,
                                                     Capture4 vert_offset)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_vI, g] = grad(I);
        IndexT vI             = global_vI - vert_offset;

        if(is_diff_vert(I))
        {
            auto offset                        = is_diff_vert_offsets(I);
            diff_vert_contact_gradient(offset) = I;
        }
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5>
    __global__ void AbdDiffContactV2b_diff_k2_kernel(int count,
                                                     Capture0 diff_rest_position,
                                                     Capture1 hessian,
                                                     Capture2 is_diff_vert,
                                                     Capture3 is_diff_vert_offsets,
                                                     Capture4 vert_offset,
                                                     Capture5 hessian_count)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_i, global_j, H] = hessian(I);
        IndexT          vI             = global_i - vert_offset;
        bool            is_diag        = global_i == global_j;
        const Vector3i& diff_pos       = diff_rest_position(vI);

        if(diff_pos.maxCoeff() >= 0 && is_diag)  // only the diagonal elements
        {
            is_diff_vert(I) = 1;
        }
        else
        {
            is_diff_vert(I) = 0;
        }

        if(I == 0)
        {
            is_diff_vert_offsets(hessian_count) = 0;  // set the last element to 0
        }
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4>
    __global__ void AbdDiffContactV2b_diff_k3_kernel(int      count,
                                                     Capture0 is_diff_vert,
                                                     Capture1 is_diff_vert_offsets,
                                                     Capture2 hessian,
                                                     Capture3 diff_vert_contact_hessian,
                                                     Capture4 vert_offset)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_i, global_j, H] = hessian(I);
        IndexT vI                      = global_i - vert_offset;

        if(is_diff_vert(I))
        {
            auto offset                       = is_diff_vert_offsets(I);
            diff_vert_contact_hessian(offset) = I;
        }
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5, typename Capture6, typename Capture7, typename Capture8, typename Capture9, typename Capture10, typename Capture11>
    __global__ void AbdDiffContactV2b_diff_k4_kernel(int      count,
                                                     Capture0 pGpPs,
                                                     Capture1 diff_vert_contact_gradient,
                                                     Capture2 diff_vert_contact_hessian,
                                                     Capture3 diff_vert,
                                                     Capture4 volumes,
                                                     Capture5 diff_rest_position,
                                                     Capture6  contact_gradient,
                                                     Capture7  contact_hessian,
                                                     Capture8  v2b,
                                                     Capture9  Js,
                                                     Capture10 qs,
                                                     Capture11 vert_offset)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        IndexT diff_vert_grad = diff_vert_contact_gradient(I);
        IndexT diff_vert_hess = diff_vert_contact_hessian(I);

        // Because the contact gradient and hessian are sorted by the vertex index
        // so the global_vI should be the same
        // e.g.
        // G[1] -> H[1,1]
        // G[2] -> H[2,2]
        // G[3] -> H[3,3]
        // ...
        auto&& [global_vI, g]          = contact_gradient(diff_vert_grad);
        auto&& [global_i, global_j, H] = contact_hessian(diff_vert_hess);

        UIPC_KERNEL_ASSERT(global_vI == global_i, "global_vI(%d) != global_i(%d)", global_vI, global_i);

        IndexT   vI            = global_vI - vert_offset;
        IndexT   bI            = v2b(vI);
        Vector3i diff_X0       = diff_rest_position(vI);
        IndexT   default_index = safe_diff_parm(diff_X0);

        Matrix<Float, 12, 3> pGpX0;
        sym::diff_v2b::pG12px0(pGpX0, Js(vI).x_bar(), g, H, qs(bI));

        auto row            = bI * 4;
        auto triplet_offset = I * 3 * 3;

        auto TMU = TripletMatrixUnpacker{pGpPs};

        // Every time we write a col of pGpX0
        for(int i = 0; i < diff_X0.size(); ++i)
        {
            IndexT   col;
            Vector12 pGpX0_col;
            if(diff_X0(i) >= 0)
            {
                col       = diff_X0(i);
                pGpX0_col = pGpX0.col(i);

                //cout << " V2B pGpX0[" << diff_X0(i) << "]:\n"
                //     << pGpX0_col.transpose().eval() << "\n";
            }
            else
            {
                col       = default_index;
                pGpX0_col = Vector12::Zero();
            }

            // A col
            // 0_3x1 (ignored)
            // []_{3x1}
            // []_{3x1}
            // []_{3x1}
            TMU.template block<4, 1>(triplet_offset)  // a range from [triplet_offset, triplet_offset + 3) of matrix3x1
                .write(row,  // row start from bI * 4 + 1
                       col,  // col is the parm index
                       pGpX0_col);

            triplet_offset += 4;
        }
    }

}  // namespace

class AbdDiffContactV2B final : public AffineBodyDiffParmReporter
{
  public:
    using AffineBodyDiffParmReporter::AffineBodyDiffParmReporter;
    GlobalContactManager*           contact_manager = nullptr;
    AffineBodyVertexReporter*       vertex_reporter = nullptr;
    ABDDyTopoEffectReceiver*        receiver        = nullptr;
    cuda_tool::DeviceBuffer<IndexT> is_diff_vert;
    cuda_tool::DeviceBuffer<IndexT> is_diff_vert_offsets;

    cuda_tool::DeviceBuffer<IndexT> diff_vert_contact_gradient;
    cuda_tool::DeviceBuffer<IndexT> diff_vert_contact_hessian;

    virtual void do_build(BuildInfo& info) override
    {
        contact_manager = &require<GlobalContactManager>();
        receiver        = &require<ABDDyTopoEffectReceiver>();
        vertex_reporter = &require<AffineBodyVertexReporter>();
    }

    virtual void do_init() override {}

    virtual void do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info) override
    {
    }

    IndexT select_diff_vert_grad(DiffParmExtentInfo& info)
    {
        if(info.diff_vertices().size() == 0)
        {
            diff_vert_contact_gradient.resize(0);
            return 0;
        }

        auto vert_offset = vertex_reporter->vertex_offset();
        auto grad        = receiver->gradients();
        auto grad_count  = receiver->gradients().doublet_count();

        is_diff_vert.resize(grad_count + 1);
        is_diff_vert_offsets.resize(grad_count + 1);  // +1 for the total count

        using namespace cuda_tool;

        {
            const int task_count = static_cast<int>(grad_count);
            if(task_count > 0)
            {
                auto kernel = AbdDiffContactV2b_diff_k0_kernel<
                    std::decay_t<decltype(info.diff_rest_positions().viewer())>,
                    std::decay_t<decltype(grad.viewer())>,
                    std::decay_t<decltype(is_diff_vert.viewer())>,
                    std::decay_t<decltype(is_diff_vert_offsets.viewer())>,
                    std::decay_t<decltype(vert_offset)>,
                    std::decay_t<decltype(grad_count)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.diff_rest_positions().viewer(),
                    grad.viewer(),
                    is_diff_vert.viewer(),
                    is_diff_vert_offsets.viewer(),
                    vert_offset,
                    grad_count);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }

        cuda_tool::DeviceScan().ExclusiveSum(
            is_diff_vert.data(), is_diff_vert_offsets.data(), grad_count + 1);

        IndexT total_count;
        is_diff_vert_offsets.view(grad_count).copy_to(&total_count);

        diff_vert_contact_gradient.resize(total_count);

        spdlog::info("Affine Body Diff Vertices In Contact Gradient: {}", total_count);

        {
            const int task_count = static_cast<int>(grad_count);
            if(task_count > 0)
            {
                auto kernel = AbdDiffContactV2b_diff_k1_kernel<
                    std::decay_t<decltype(is_diff_vert.viewer())>,
                    std::decay_t<decltype(is_diff_vert_offsets.viewer())>,
                    std::decay_t<decltype(grad.viewer())>,
                    std::decay_t<decltype(diff_vert_contact_gradient.viewer())>,
                    std::decay_t<decltype(vert_offset)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    is_diff_vert.viewer(),
                    is_diff_vert_offsets.viewer(),
                    grad.viewer(),
                    diff_vert_contact_gradient.viewer(),
                    vert_offset);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }

        return total_count;
    }
    IndexT select_diff_vert_hessian(DiffParmExtentInfo& info)
    {

        if(info.diff_vertices().size() == 0)
        {
            diff_vert_contact_hessian.resize(0);
            return 0;
        }

        auto vert_offset   = vertex_reporter->vertex_offset();
        auto hessian       = receiver->hessians();
        auto hessian_count = receiver->hessians().triplet_count();

        is_diff_vert.resize(hessian_count + 1);
        is_diff_vert_offsets.resize(hessian_count + 1);  // +1 for the total count

        using namespace cuda_tool;

        {
            const int task_count = static_cast<int>(hessian_count);
            if(task_count > 0)
            {
                auto kernel = AbdDiffContactV2b_diff_k2_kernel<
                    std::decay_t<decltype(info.diff_rest_positions().viewer())>,
                    std::decay_t<decltype(hessian.viewer())>,
                    std::decay_t<decltype(is_diff_vert.viewer())>,
                    std::decay_t<decltype(is_diff_vert_offsets.viewer())>,
                    std::decay_t<decltype(vert_offset)>,
                    std::decay_t<decltype(hessian_count)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.diff_rest_positions().viewer(),
                    hessian.viewer(),
                    is_diff_vert.viewer(),
                    is_diff_vert_offsets.viewer(),
                    vert_offset,
                    hessian_count);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }

        cuda_tool::DeviceScan().ExclusiveSum(
            is_diff_vert.data(), is_diff_vert_offsets.data(), hessian_count + 1);

        IndexT total_count;
        is_diff_vert_offsets.view(hessian_count).copy_to(&total_count);

        diff_vert_contact_hessian.resize(total_count);

        spdlog::info("Affine Body Diff Vertices In Contact Hessian: {}", total_count);

        {
            const int task_count = static_cast<int>(hessian_count);
            if(task_count > 0)
            {
                auto kernel = AbdDiffContactV2b_diff_k3_kernel<
                    std::decay_t<decltype(is_diff_vert.viewer())>,
                    std::decay_t<decltype(is_diff_vert_offsets.viewer())>,
                    std::decay_t<decltype(hessian.viewer())>,
                    std::decay_t<decltype(diff_vert_contact_hessian.viewer())>,
                    std::decay_t<decltype(vert_offset)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    is_diff_vert.viewer(),
                    is_diff_vert_offsets.viewer(),
                    hessian.viewer(),
                    diff_vert_contact_hessian.viewer(),
                    vert_offset);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }

        return total_count;
    }


    virtual void do_report_extent(DiffParmExtentInfo& info) override
    {
        auto count  = select_diff_vert_grad(info);
        auto count_ = select_diff_vert_hessian(info);
        UIPC_ASSERT(count == count_, "grad count({}) != diag hessian count_({})", count, count_);

        // A vertex has 3 components, so we have 3 parameters
        // J.T*G(x) has 12 components
        // so we have 12 rows
        // so the jacobian is a 12x3 matrix => (4 * matrix3x1) * 3
        SizeT triplet_count = count * 4 * 3;
        info.triplet_count(triplet_count);
    }

    virtual void do_assemble(DiffParmInfo& info) override
    {
        using namespace cuda_tool;
        auto count = diff_vert_contact_gradient.size();
        if(count == 0)
            return;

        auto vert_offset      = vertex_reporter->vertex_offset();
        auto contact_gradient = receiver->gradients();
        auto contact_hessian  = receiver->hessians();

        {
            const int task_count = static_cast<int>(count);
            if(task_count > 0)
            {
                auto kernel = AbdDiffContactV2b_diff_k4_kernel<
                    std::decay_t<decltype(info.pGpP().viewer())>,
                    std::decay_t<decltype(diff_vert_contact_gradient.viewer())>,
                    std::decay_t<decltype(diff_vert_contact_hessian.viewer())>,
                    std::decay_t<decltype(info.diff_vertices().viewer())>,
                    std::decay_t<decltype(info.body_volumes().viewer())>,
                    std::decay_t<decltype(info.diff_rest_positions().viewer())>,
                    std::decay_t<decltype(contact_gradient.viewer())>,
                    std::decay_t<decltype(contact_hessian.viewer())>,
                    std::decay_t<decltype(info.v2b().viewer())>,
                    std::decay_t<decltype(info.Js().viewer())>,
                    std::decay_t<decltype(info.qs().viewer())>,
                    std::decay_t<decltype(vert_offset)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    info.pGpP().viewer(),
                    diff_vert_contact_gradient.viewer(),
                    diff_vert_contact_hessian.viewer(),
                    info.diff_vertices().viewer(),
                    info.body_volumes().viewer(),
                    info.diff_rest_positions().viewer(),
                    contact_gradient.viewer(),
                    contact_hessian.viewer(),
                    info.v2b().viewer(),
                    info.Js().viewer(),
                    info.qs().viewer(),
                    vert_offset);
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }
    }
};

// Superseded by ContactAdjointProducts; retained only during integration review.
}  // namespace uipc::backend::cuda
