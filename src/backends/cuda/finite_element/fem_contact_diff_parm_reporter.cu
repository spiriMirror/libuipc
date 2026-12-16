#include <finite_element/fem_contact_diff_parm_reporter.h>
#include <utils/matrix_unpacker.h>
namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void FemContactDiffParmReporter_diff_k0_kernel(int count,
                                                              Capture0 src_pGpPs,
                                                              Capture1 global_vertex_offset,
                                                              Capture2 is_fixed,
                                                              Capture3 dst_pGpPs)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_i, parm_j, pGpP] = src_pGpPs(I);
        TripletMatrixUnpacker TMU{dst_pGpPs};

        auto vertI = global_i - global_vertex_offset;
        auto parmJ = parm_j;

        //tex:
        //$$
        //\frac{\partial G}{\partial P} = \frac{\partial^2 E}{\partial X \partial P}
        //$$

        Vector3 pGpPValue = pGpP;

        // If vertex is fixed, the gradient `G(X)` is always zero
        // so pGpP is zero as well.
        if(is_fixed(vertI))
        {
            pGpPValue.setZero();
        }

        dst_pGpPs(I).write(vertI,     // vertI
                           parmJ,     // parmJ
                           pGpPValue  // pGpP
        );
    }

}  // namespace

REGISTER_SIM_SYSTEM(FEMContactDiffParmReporter);


void FEMContactDiffParmReporter::do_build(BuildInfo& info)
{
    m_impl.vertex_reporter = &require<FiniteElementVertexReporter>();
    m_impl.receiver        = &require<FEMContactDiffParmReceiver>();
    m_impl.fem             = &require<FiniteElementMethod>();
}

void FEMContactDiffParmReporter::do_report_extent(GlobalDiffSimManager::DiffParmExtentInfo& info)
{
    auto triplet_count = m_impl.receiver->pGpP().triplet_count();
    info.triplet_count(triplet_count);  //  3x1 matrix
}

void FEMContactDiffParmReporter::do_assemble(DiffParmInfo& info)
{
    m_impl.assemble(info);
}

void FEMContactDiffParmReporter::do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info)
{
}

void FEMContactDiffParmReporter::do_init() {}

void FEMContactDiffParmReporter::Impl::assemble(DiffParmInfo& info)
{
    using namespace cuda_tool;

    auto global_vertex_offset = vertex_reporter->vertex_offset();

    auto src_pGpP = receiver->pGpP();
    auto dst_pGpP = info.pGpP();

    {
        const int task_count = static_cast<int>(src_pGpP.triplet_count());
        if(task_count > 0)
        {
            auto kernel = FemContactDiffParmReporter_diff_k0_kernel<
                std::decay_t<decltype(src_pGpP.cviewer())>,
                std::decay_t<decltype(global_vertex_offset)>,
                std::decay_t<decltype(fem->is_fixed().viewer())>,
                std::decay_t<decltype(dst_pGpP.viewer())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count,
                src_pGpP.cviewer(),
                global_vertex_offset,
                fem->is_fixed().viewer(),
                dst_pGpP.viewer());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
}
}  // namespace uipc::backend::cuda
