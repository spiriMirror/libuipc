#include <diff_sim/learning_rate_reporter.h>
#include <global_geometry/global_vertex_manager.h>
#include <collision_detection/global_trajectory_filter.h>
namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0, typename Capture1, typename Capture2>
    __global__ void PenetrationFreeLearningRate_diff_k0_kernel(int count,
                                                               Capture0 positions,
                                                               Capture1 disp,
                                                               Capture2 prev_positions)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        //
        disp(I) = positions(I) - prev_positions(I);
    }

}  // namespace

class PenetrationFreeLearningRate final : public LearningRateReporter
{
  public:
    using LearningRateReporter::LearningRateReporter;

    GlobalVertexManager*             vertex_manager    = nullptr;
    GlobalTrajectoryFilter*          trajectory_filter = nullptr;
    cuda_tool::DeviceBuffer<Vector3> prev_positions;
    cuda_tool::DeviceBuffer<Vector3> displacements;
    cuda_tool::DeviceBuffer<Vector3> saved_displacements;


    virtual void do_build(BuildInfo& info) override
    {
        vertex_manager    = &require<GlobalVertexManager>();
        trajectory_filter = &require<GlobalTrajectoryFilter>();
    }

    virtual void record_safe_state(RecordSafeStateInfo& info) override
    {
        auto positions = vertex_manager->positions();
        prev_positions.resize(positions.size());
        prev_positions.view().copy_from(positions);
    }

    virtual void report_learning_rate(LearningRateInfo& info) override
    {
        using namespace cuda_tool;

        // 1. Compute Displacements From Previous Positions to Current Positions
        {
            auto positions = vertex_manager->positions();  // new positions
            displacements.resize(positions.size());

            {
                const int task_count = static_cast<int>(positions.size());
                if(task_count > 0)
                {
                    auto kernel = PenetrationFreeLearningRate_diff_k0_kernel<
                        std::decay_t<decltype(positions.viewer())>,
                        std::decay_t<decltype(displacements.viewer())>,
                        std::decay_t<decltype(prev_positions.cviewer())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        positions.viewer(),
                        displacements.viewer(),
                        prev_positions.cviewer());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }
        }

        // 2. Set Displacements to the Vertex Manager
        saved_displacements.resize(vertex_manager->m_impl.displacements.size());
        saved_displacements.view().copy_from(
            vertex_manager->m_impl.displacements.cview());
        vertex_manager->setup_ccd(prev_positions.cview());
        try
        {
            trajectory_filter->detect(1.0);
            const Float alpha = trajectory_filter->filter_toi(1.0);
            vertex_manager->restore_ccd();
            vertex_manager->m_impl.displacements.view().copy_from(
                saved_displacements.cview());
            info.learning_rate(alpha);
        }
        catch(...)
        {
            vertex_manager->restore_ccd();
            vertex_manager->m_impl.displacements.view().copy_from(
                saved_displacements.cview());
            throw;
        }
    }
};

REGISTER_SIM_SYSTEM(PenetrationFreeLearningRate);
}  // namespace uipc::backend::cuda
