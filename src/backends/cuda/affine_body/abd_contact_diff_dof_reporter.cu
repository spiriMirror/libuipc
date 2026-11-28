#include <affine_body/abd_contact_diff_dof_reporter.h>
#include <utils/matrix_unpacker.h>
#include <kernel_cout.h>
namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5>
    __global__ void AbdContactDiffDofReporter_diff_k0_kernel(int      count,
                                                             Capture0 pGpXns,
                                                             Capture1 v2b,
                                                             Capture2 Js,
                                                             Capture3 body_is_fixed,
                                                             Capture4 global_vertex_offset,
                                                             Capture5 Hs)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_i, global_j, pGpXn] = pGpXns(I);
        TripletMatrixUnpacker TMU{Hs};

        auto i = global_i - global_vertex_offset;
        auto j = global_j - global_vertex_offset;

        const ABDJacobi& Ji = Js(i);
        const ABDJacobi& Jj = Js(j);

        Matrix12x12 H12;

        auto bodyI = v2b(i);
        auto bodyJ = v2b(j);

        if(body_is_fixed(bodyI) || body_is_fixed(bodyJ))
        {
            H12.setZero();
        }
        else
        {
            H12 = ABDJacobi::JT_H_J(Ji.T(), pGpXn, Jj);
        }


        TMU.template block<4, 4>(I * 4 * 4)  // 16 * matrix3x3
            .write(bodyI * 4,                // bodyI
                   bodyJ * 4,                // bodyJ
                   H12);
    }

    template <typename Capture0, typename Capture1>
    __global__ void AbdContactDiffDofReporter_diff_k1_kernel(int count, Capture0 Hs, Capture1 device_contain_nan)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto ctriplet = Hs(I).read();
        auto i        = ctriplet.row_index;
        auto j        = ctriplet.col_index;
        auto Aij      = ctriplet.value;
        for(int k = 0; k < 3; ++k)
        {
            for(int l = 0; l < 3; ++l)
            {
                if(isnan(Aij(k, l)))
                {
                    printf("NaN detected in triplet %d index %d %d at position (%d, %d)\n",
                           I,
                           i,
                           j,
                           k,
                           l);
                    atomicCAS(device_contain_nan, 0, 1);
                }
            }
        }
    }

}  // namespace

REGISTER_SIM_SYSTEM(ABDContactDiffDofReporter);


void ABDContactDiffDofReporter::do_build(BuildInfo& info)
{
    m_impl.abd             = &require<AffineBodyDynamics>();
    m_impl.vertex_reporter = &require<AffineBodyVertexReporter>();
    m_impl.receiver        = &require<ABDContactDiffDofReceiver>();
}

void ABDContactDiffDofReporter::do_report_extent(GlobalDiffSimManager::DiffDofExtentInfo& info)
{
    auto F = info.frame();

    if(F >= 2)
    {
        // contact hessian matrix is H3x3 of vertex-pair (i,j)
        auto triplet_count = m_impl.receiver->H().triplet_count();

        // affine body contact hessian matrix is H12x12 = J_i^T * H3x3 * J_j
        info.triplet_count(triplet_count * 4 * 4);
    }
    else
    {
        info.triplet_count(0);
    }
}

void ABDContactDiffDofReporter::do_assemble(DiffDofInfo& info)
{
    m_impl.assemble(info);
}

void ABDContactDiffDofReporter::Impl::assemble(DiffDofInfo& info)
{
    using namespace cuda_tool;

    auto global_vertex_offset = vertex_reporter->vertex_offset();

    auto F = info.frame();

    if(F >= 2)
    {
        auto row_offset = info.dof_offset(F) / 3;
        auto col_offset = info.dof_offset(F - 1) / 3;

        auto row_count = info.dof_count(F) / 3;
        auto col_count = info.dof_count(F - 1) / 3;

        UIPC_ASSERT(row_count == col_count, "Now only support same dof count for X and Xn");

        auto pGpXn = receiver->H();
        auto H = info.H().submatrix({row_offset, col_offset}, {row_count, col_count});

        {
            const int task_count = static_cast<int>(pGpXn.triplet_count());
            if(task_count > 0)
            {
                auto kernel = AbdContactDiffDofReporter_diff_k0_kernel<
                    std::decay_t<decltype(pGpXn.viewer())>,
                    std::decay_t<decltype(abd->v2b().cviewer())>,
                    std::decay_t<decltype(abd->Js().viewer())>,
                    std::decay_t<decltype(abd->body_is_fixed().viewer())>,
                    std::decay_t<decltype(global_vertex_offset)>,
                    std::decay_t<decltype(H.viewer())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    pGpXn.viewer(),
                    abd->v2b().cviewer(),
                    abd->Js().viewer(),
                    abd->body_is_fixed().viewer(),
                    global_vertex_offset,
                    H.viewer());
            }
        }

        int* device_contain_nan;
        cudaMalloc(&device_contain_nan, sizeof(int));
        int initial_value = 0;
        cudaMemcpy(device_contain_nan, &initial_value, sizeof(int), cudaMemcpyHostToDevice);
        {
            const int task_count = static_cast<int>(H.triplet_count());
            if(task_count > 0)
            {
                auto kernel =
                    AbdContactDiffDofReporter_diff_k1_kernel<std::decay_t<decltype(H.viewer())>,
                                                             std::decay_t<decltype(device_contain_nan)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count, H.viewer(), device_contain_nan);
            }
        }

        cudaDeviceSynchronize();

        bool host_contain_nan = false;
        cudaMemcpy(&host_contain_nan, device_contain_nan, sizeof(bool), cudaMemcpyDeviceToHost);

        cudaFree(device_contain_nan);

        UIPC_ASSERT(host_contain_nan == false, "NaN detected in SPMV operation");
    }
}
}  // namespace uipc::backend::cuda