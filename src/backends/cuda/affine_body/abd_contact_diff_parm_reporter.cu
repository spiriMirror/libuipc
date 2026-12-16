#include <affine_body/abd_contact_diff_parm_reporter.h>
#include <utils/matrix_unpacker.h>
#include <kernel_cout.h>

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5>
    __global__ void AbdContactDiffParmReporter_diff_k0_kernel(int count,
                                                              Capture0 contact_pGpPs,
                                                              Capture1 v2b,
                                                              Capture2 Js,
                                                              Capture3 body_is_fixed,
                                                              Capture4 global_vertex_offset,
                                                              Capture5 pGpPs)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [global_i, parm_j, contact_pGpP] = contact_pGpPs(I);
        TripletMatrixUnpacker TMU{pGpPs};

        auto i     = global_i - global_vertex_offset;
        auto parmJ = parm_j;

        const ABDJacobi& Ji = Js(i);

        Vector12 pGpP;

        auto bodyI = v2b(i);


        if(body_is_fixed(bodyI))
        {
            pGpP.setZero();
        }
        else
        {
            pGpP = Ji.T() * contact_pGpP;
        }

        TMU.template block<4, 1>(4 * I).write(  //
            bodyI * 4,                          // i
            parmJ,                              // parmJ
            pGpP                                // pGpP
        );
    }

}  // namespace

REGISTER_SIM_SYSTEM(ABDContactDiffParmReporter);


void ABDContactDiffParmReporter::do_build(BuildInfo& info)
{
    m_impl.abd             = &require<AffineBodyDynamics>();
    m_impl.vertex_reporter = &require<AffineBodyVertexReporter>();
    m_impl.receiver        = &require<ABDContactDiffParmReceiver>();
}

void ABDContactDiffParmReporter::do_report_extent(DiffParmExtentInfo& info)
{
    // contact hessian matrix is H3x3 of vertex-pair (i,j)
    auto triplet_count = m_impl.receiver->pGpP().triplet_count();

    // affine body pGpP is 12x1 matrix J^T * pGpX => 4 * matrix3x1
    info.triplet_count(triplet_count * 4);
}

void ABDContactDiffParmReporter::do_assemble(DiffParmInfo& info)
{
    m_impl.assemble(info);
}

void ABDContactDiffParmReporter::do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info)
{
}

void ABDContactDiffParmReporter::do_init() {}

void ABDContactDiffParmReporter::Impl::assemble(DiffParmInfo& info)
{
    using namespace cuda_tool;

    auto global_vertex_offset = vertex_reporter->vertex_offset();

    auto contact_pGpP = receiver->pGpP();
    auto pGpP         = info.pGpP();

    if(pGpP.triplet_count() == 0)  // ignore empty pGpP
        return;

    UIPC_ASSERT(contact_pGpP.total_triplet_count() > 0,
                "contact_pGpP is empty, but pGpP Count = {}",
                pGpP.triplet_count());

    {
        const int task_count = static_cast<int>(contact_pGpP.triplet_count());
        if(task_count > 0)
        {
            auto kernel = AbdContactDiffParmReporter_diff_k0_kernel<
                std::decay_t<decltype(contact_pGpP.viewer())>,
                std::decay_t<decltype(abd->v2b().cviewer())>,
                std::decay_t<decltype(abd->Js().viewer())>,
                std::decay_t<decltype(abd->body_is_fixed().viewer())>,
                std::decay_t<decltype(global_vertex_offset)>,
                std::decay_t<decltype(pGpP.viewer())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count,
                contact_pGpP.viewer(),
                abd->v2b().cviewer(),
                abd->Js().viewer(),
                abd->body_is_fixed().viewer(),
                global_vertex_offset,
                pGpP.viewer());
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
    }
}
}  // namespace uipc::backend::cuda