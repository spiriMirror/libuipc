#include <finite_element/fem_contact_diff_dof_reporter.h>
#include <utils/matrix_unpacker.h>
#include <kernel_cout.h>
namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void FemContactDiffDofReporter_diff_k0_kernel(int      count,
                                                             Capture0 pGpXns,
                                                             Capture1 global_vertex_offset,
                                                             Capture2 is_fixed,
                                                             Capture3 Hs)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_i, global_j, pGpXn] = pGpXns(I);

        auto i = global_i - global_vertex_offset;
        auto j = global_j - global_vertex_offset;

        if(is_fixed(i) || is_fixed(j))
        {
            Hs(I).write(i, j, Matrix3x3::Zero());
        }
        else
        {
            //tex:
            //$$
            //\frac{\partial G}{\partial X^n} = \frac{\partial^2 E}{\partial X \partial X^n}
            //$$
            Hs(I).write(i, j, pGpXn);
        }
        // cout << pGpXn << "\n";
    }

    template <typename Capture0, typename Capture1>
    __global__ void FemContactDiffDofReporter_diff_k1_kernel(int count, Capture0 pGpXns, Capture1 device_contain_nan)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [i, j, Aij] = pGpXns(I);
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

REGISTER_SIM_SYSTEM(FEMContactDiffDofReporter);


void FEMContactDiffDofReporter::do_build(BuildInfo& info)
{
    m_impl.vertex_reporter = &require<FiniteElementVertexReporter>();
    m_impl.receiver        = &require<FEMContactDiffDofReceiver>();
    m_impl.fem             = &require<FiniteElementMethod>();
}

void FEMContactDiffDofReporter::do_report_extent(DiffDofExtentInfo& info)
{
    auto F = info.frame();

    if(F >= 2)
    {
        auto triplet_count = m_impl.receiver->H().triplet_count();
        info.triplet_count(triplet_count);
    }
    else
    {
        info.triplet_count(0);
    }
}

void FEMContactDiffDofReporter::do_assemble(DiffDofInfo& info)
{
    m_impl.assemble(info);
}
void FEMContactDiffDofReporter::Impl::assemble(DiffDofInfo& info)
{
    using namespace cuda_tool;

    auto global_vertex_offset = vertex_reporter->vertex_offset();

    auto F = info.frame();

    if(F >= 2)
    {
        auto row_offset     = info.dof_offset(F) / 3;
        auto col_dof_offset = info.dof_offset(F - 1) / 3;

        auto row_count = info.dof_count(F) / 3;
        auto col_count = info.dof_count(F - 1) / 3;

        UIPC_ASSERT(row_count == col_count, "Now only support same dof count for X and Xn");

        auto pGpXn = receiver->H();
        auto H = info.H().submatrix({row_offset, col_dof_offset}, {row_count, col_count});

        {
            const int task_count = static_cast<int>(pGpXn.triplet_count());
            if(task_count > 0)
            {
                auto kernel = FemContactDiffDofReporter_diff_k0_kernel<
                    std::decay_t<decltype(pGpXn.viewer())>,
                    std::decay_t<decltype(global_vertex_offset)>,
                    std::decay_t<decltype(fem->is_fixed().viewer())>,
                    std::decay_t<decltype(H.viewer())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    pGpXn.viewer(),
                    global_vertex_offset,
                    fem->is_fixed().viewer(),
                    H.viewer());
            }
        }
        int* device_contain_nan;
        cudaMalloc(&device_contain_nan, sizeof(int));
        int initial_value = 0;
        cudaMemcpy(device_contain_nan, &initial_value, sizeof(int), cudaMemcpyHostToDevice);
        {
            const int task_count = static_cast<int>(pGpXn.triplet_count());
            if(task_count > 0)
            {
                auto kernel = FemContactDiffDofReporter_diff_k1_kernel<
                    std::decay_t<decltype(pGpXn.viewer())>,
                    std::decay_t<decltype(device_contain_nan)>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count, pGpXn.viewer(), device_contain_nan);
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