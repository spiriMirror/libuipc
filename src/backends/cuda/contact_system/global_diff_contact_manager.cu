#include <sim_engine.h>
#include <uipc/builtin/attribute_name.h>
#include <uipc/geometry/simplicial_complex.h>
#include <diff_sim/derivative_records.h>
#include <contact_system/global_diff_contact_manager.h>
#include <contact_system/contact_diff_dof_reporter.h>
#include <contact_system/contact_diff_dof_receiver.h>
#include <contact_system/contact_diff_parm_receiver.h>
#include <contact_system/contact_diff_parm_reporter.h>
#include <contact_system/global_contact_manager.h>
#include <uipc/common/zip.h>
#include <cuda_tool/cub.h>

namespace uipc::backend
{
template <>
class SimSystemCreator<cuda::GlobalDiffContactManager>
{
  public:
    static U<cuda::GlobalDiffContactManager> create(cuda::SimEngine& engine)
    {
        const auto& info = engine.world().scene().config();

        if(info.find<IndexT>("contact/enable")->view()[0]  // need enable contact
           && info.find<IndexT>("diff_sim/enable")->view()[0])  // need enable diff sim
            return make_unique<cuda::GlobalDiffContactManager>(engine);
        return nullptr;
    }
};
}  // namespace uipc::backend

namespace uipc::backend::cuda
{
namespace
{
    using namespace cuda_tool;

    template <typename Capture0>
    __global__ void GlobalDiffContactManager_diff_k0_kernel(int count, Capture0 mat)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [i, j, Aij] = mat(I);
        for(int k = 0; k < 3; ++k)
        {
            for(int l = 0; l < 3; ++l)
            {
                UIPC_KERNEL_ASSERT(isfinite(Aij(k, l)),
                                   "Nonfinite contact diff-dof Hessian at triplet %d (%d, %d) entry (%d, %d)",
                                   I,
                                   i,
                                   j,
                                   k,
                                   l);
            }
        }
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4>
    __global__ void GlobalDiffContactManager_diff_k1_kernel(int count,
                                                            Capture0 selected_hessian,
                                                            Capture1 last,
                                                            Capture2 bcoo_H,
                                                            Capture3 i_range,
                                                            Capture4 j_range)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [i, j, H] = bcoo_H(I);

        auto in_range = [](int i, const Vector2i& range)
        { return i >= range.x() && i < range.y(); };

        selected_hessian(I) = in_range(i, i_range) && in_range(j, j_range) ? 1 : 0;

        // fill the last one as 0, so that we can calculate the total count
        // during the exclusive scan
        if(I == 0)
            last = 0;
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4, typename Capture5>
    __global__ void GlobalDiffContactManager_diff_k2_kernel(int count,
                                                            Capture0 selected_hessian,
                                                            Capture1 selected_hessian_offsets,
                                                            Capture2 bcoo_H,
                                                            Capture3 dstH,
                                                            Capture4 i_range,
                                                            Capture5 j_range)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        if(selected_hessian(I))
        {
            auto&& [i, j, H] = bcoo_H(I);
            auto offset      = selected_hessian_offsets(I);

            dstH(offset).write(i, j, H);
        }
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3>
    __global__ void GlobalDiffContactManager_diff_k3_kernel(int count,
                                                            Capture0 selected_pGpP,
                                                            Capture1 last,
                                                            Capture2 triplet_pGpP,
                                                            Capture3 i_range)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        auto&& [i, j, pGpP] = triplet_pGpP(I);

        auto in_range = [](int i, const Vector2i& range)
        { return i >= range.x() && i < range.y(); };

        selected_pGpP(I) = in_range(i, i_range) ? 1 : 0;

        // fill the last one as 0, so that we can calculate the total count
        // during the exclusive scan
        if(I == 0)
            last = 0;
    }

    template <typename Capture0, typename Capture1, typename Capture2, typename Capture3, typename Capture4>
    __global__ void GlobalDiffContactManager_diff_k4_kernel(int count,
                                                            Capture0 selected_pGpP,
                                                            Capture1 selected_pGpP_offsets,
                                                            Capture2 triplet_pGpP,
                                                            Capture3 dst_pGpP,
                                                            Capture4 i_range)
    {
        int I = blockIdx.x * blockDim.x + threadIdx.x;
        if(I >= count)
            return;

        if(selected_pGpP(I))
        {
            auto&& [i, j, pGpP] = triplet_pGpP(I);
            auto offset         = selected_pGpP_offsets(I);

            dst_pGpP(offset).write(i, j, pGpP);
        }
    }

}  // namespace

REGISTER_SIM_SYSTEM(GlobalDiffContactManager);

void GlobalDiffContactManager::do_build()
{
    m_impl.global_vertex_manager   = &require<GlobalVertexManager>();
    m_impl.global_contact_manager  = &require<GlobalContactManager>();
    m_impl.global_diff_sim_manager = &require<GlobalDiffSimManager>();
    m_impl.global_diff_sim_manager->on_initialize(this, [this] { init(); });
}

void GlobalDiffContactManager::add_reporter(ContactDiffDofReporter* reporter) noexcept
{
    check_state(SimEngineState::BuildSystems, "add_reporter()");
    UIPC_ASSERT(reporter != nullptr, "reporter is nullptr");
    m_impl.diff_dof_reporters.register_sim_system(*reporter);
}

void GlobalDiffContactManager::add_receiver(ContactDiffDofReceiver* receiver) noexcept
{
    check_state(SimEngineState::BuildSystems, "add_receiver()");
    UIPC_ASSERT(receiver != nullptr, "receiver is nullptr");
    m_impl.diff_dof_receivers.register_sim_system(*receiver);
}

void GlobalDiffContactManager::add_reporter(ContactDiffParmReporter* reporter) noexcept
{
    check_state(SimEngineState::BuildSystems, "add_reporter()");
    UIPC_ASSERT(reporter != nullptr, "reporter is nullptr");
    m_impl.diff_parm_reporters.register_sim_system(*reporter);
}

void GlobalDiffContactManager::add_receiver(ContactDiffParmReceiver* receiver) noexcept
{
    check_state(SimEngineState::BuildSystems, "add_receiver()");
    UIPC_ASSERT(receiver != nullptr, "receiver is nullptr");
    m_impl.diff_parm_receivers.register_sim_system(*receiver);
}

void GlobalDiffContactManager::init()
{
    m_impl.init(world());
}

void GlobalDiffContactManager::compute_diff_contact()
{
    m_impl.assemble_diff_parm();
    m_impl.distribute_diff_parm();
}

void GlobalDiffContactManager::update()
{
    auto& diff_sim = world().scene().diff_sim();

    // because the contact tabular is most of the time small
    // we rebuild it every time
    m_impl.global_contact_manager->m_impl._build_contact_tabular(world());
    m_impl._build_diff_contact_coeff(world());
}

void GlobalDiffContactManager::Impl::init(WorldVisitor& world)
{
    // Geometry-level materials are uniform on every primitive. Reserve a
    // record per material pair only if a per-vertex override is nonuniform.
    for(const auto& slot : world.scene().geometries())
        if(const auto* sc = slot->geometry().as<geometry::SimplicialComplex>())
            if(const auto attr = sc->vertices().find<IndexT>(builtin::contact_element_id))
            {
                const auto ids = attr->view();
                if(!ids.empty()
                   && std::any_of(ids.begin(),
                                  ids.end(),
                                  [&](IndexT id) { return id != ids.front(); }))
                {
                    mixed_vertex_materials = true;
                    break;
                }
            }
    // 0) Build Diff Contact Coeff
    _build_diff_contact_coeff(world);

    // 1) Diff Dof
    diff_dof_reporter_offsets_counts.resize(diff_dof_reporters.view().size());
    {
        auto reporter_view = diff_dof_reporters.view();
        for(auto&& [i, reporter] : enumerate(reporter_view))
            reporter->do_init();

        auto receiver_view = diff_dof_receivers.view();
        classified_H.resize(receiver_view.size());
        for(auto&& [i, receiver] : enumerate(receiver_view))
            receiver->do_init();
    }

    // 2) Diff Parm
    diff_parm_reporter_offsets_counts.resize(diff_parm_reporters.view().size());
    {
        auto reporter_view = diff_parm_reporters.view();
        for(auto&& [i, reporter] : enumerate(reporter_view))
            reporter->do_init();

        auto receiver_view = diff_parm_receivers.view();
        classified_pGpP.resize(receiver_view.size());
        for(auto&& [i, receiver] : enumerate(receiver_view))
            receiver->do_init();
    }
}

void GlobalDiffContactManager::Impl::_build_diff_contact_coeff(WorldVisitor& world)
{
    auto contact_models = world.scene().contact_tabular().contact_models();

    auto attr_topo            = contact_models.find<Vector2i>("topo");
    auto attr_diff_resistance = contact_models.find<IndexT>("diff/resistance");
    auto attr_diff_friction_rate = contact_models.find<IndexT>("diff/friction_rate");
    auto  resistance = contact_models.find<Float>("resistance")->view();
    Float lower      = global_contact_manager->kappa_lower_bound();
    Float upper      = global_contact_manager->kappa_upper_bound();
    if(lower <= 0)
        lower =
            world.scene().config().find<Float>("contact/adaptive/min_kappa")->view()[0];
    if(upper <= 0)
        upper =
            world.scene().config().find<Float>("contact/adaptive/max_kappa")->view()[0];
    const auto resistance_parameter = [&](SizeT row) -> IndexT
    {
        if(!attr_diff_resistance)
            return -1;
        if(row == 0 && !world.scene().contact_tabular().default_model_is_user_set())
            return -1;
        // The optimized input is before the forward clamp. Outside its open
        // interval the effective coefficient is constant. At a kink use zero.
        if(resistance[row] <= lower || resistance[row] >= upper)
            return -1;
        return attr_diff_resistance->view()[row];
    };

    UIPC_ASSERT(attr_topo != nullptr, "topo is not found in contact tabular");

    auto topo_view = attr_topo->view();

    IndexT default_diff_resistance    = -1;
    IndexT default_diff_friction_rate = -1;

    if(attr_diff_resistance)
    {
        auto diff_resistance_view = attr_diff_resistance->view();
        default_diff_resistance   = resistance_parameter(0);
    }

    if(attr_diff_friction_rate)
    {
        auto diff_friction_rate_view = attr_diff_friction_rate->view();
        default_diff_friction_rate   = diff_friction_rate_view[0];
    }

    // if(attr_diff_resistance || attr_diff_friction_rate)
    {
        auto N = world.scene().contact_tabular().element_count();

        h_diff_contact_coeff.assign(N * N,
                                    DiffContactCoeff{.diff_kappa = default_diff_resistance,
                                                     .diff_mu = default_diff_friction_rate});

        if(attr_diff_friction_rate)
        {
            auto diff_friction_rate_view = attr_diff_friction_rate->view();
            for(auto&& [ids, mu] : zip(topo_view, diff_friction_rate_view))
            {

                auto upper                          = ids.x() * N + ids.y();
                h_diff_contact_coeff[upper].diff_mu = mu;
                auto lower                          = ids.y() * N + ids.x();
                h_diff_contact_coeff[lower].diff_mu = mu;
            }
        }

        if(attr_diff_resistance)
        {
            auto diff_resistance_view = attr_diff_resistance->view();
            for(SizeT row = 0; row < topo_view.size(); ++row)
            {
                const auto ids   = topo_view[row];
                const auto kappa = resistance_parameter(row);
                auto       upper = ids.x() * N + ids.y();
                h_diff_contact_coeff[upper].diff_kappa = kappa;
                auto lower                             = ids.y() * N + ids.x();
                h_diff_contact_coeff[lower].diff_kappa = kappa;
            }
        }

        active_coefficient_parameters =
            std::any_of(h_diff_contact_coeff.begin(),
                        h_diff_contact_coeff.end(),
                        [](const DiffContactCoeff& p)
                        { return p.diff_kappa >= 0 || p.diff_mu >= 0; });
        if(active_coefficient_parameters)
        {
            diff_contact_coeff.resize(cuda_tool::Extent2D{N, N});
            diff_contact_coeff.view().copy_from(h_diff_contact_coeff.data());
        }
    }
}

void check_matrix_nan(cuda_tool::CTripletMatrixView<Float, 3, 3> mat)
{
    using namespace cuda_tool;
    const int task_count = static_cast<int>(mat.triplet_count());
    if(task_count == 0)
        return;

    auto kernel =
        GlobalDiffContactManager_diff_k0_kernel<std::decay_t<decltype(mat.viewer())>>;
    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
        task_count, mat.viewer());
    CUDA_TOOL_CHECK(cudaGetLastError());
}

void GlobalDiffContactManager::Impl::assemble_diff_dof()
{
    auto reporter_view = diff_dof_reporters.view();

    // 1) Collect Extent
    auto triplet_counts = diff_dof_reporter_offsets_counts.counts();
    for(auto&& [i, reporter] : enumerate(reporter_view))
    {
        ContactDiffDofExtentInfo extent_info;
        reporter->do_report_extent(extent_info);
        triplet_counts[i] = extent_info.m_triplet_count;
    }

    // 2) Allocate Memory
    diff_dof_reporter_offsets_counts.scan();
    auto total_count = diff_dof_reporter_offsets_counts.total_count();
    auto N           = global_vertex_manager->positions().size();
    triplet_H.resize_discard(N, N, total_count);
    initialize_derivative_records(triplet_H);

    // 3) Assemble
    auto triplet_view    = triplet_H.view();
    auto triplet_offsets = diff_dof_reporter_offsets_counts.offsets();
    for(auto&& [i, reporter] : enumerate(reporter_view))
    {
        ContactDiffDofInfo info;
        auto               offset = triplet_offsets[i];
        auto               count  = triplet_counts[i];

        info.m_H = triplet_view.subview(offset, count);
        reporter->do_assemble(info);
    }
    check_matrix_nan(triplet_H);
}

void GlobalDiffContactManager::Impl::assemble_diff_parm()
{
    const auto parameter_count = global_diff_sim_manager->parameters().size();
    if(!active_coefficient_parameters || parameter_count == 0)
    {
        triplet_pGpP.resize(global_vertex_manager->positions().size(), parameter_count, 0);
        return;
    }

    auto reporter_view = diff_parm_reporters.view();

    // 1) Collect Extent
    auto triplet_counts = diff_parm_reporter_offsets_counts.counts();
    for(auto&& [i, reporter] : enumerate(reporter_view))
    {
        ContactDiffParmExtentInfo extent_info;
        reporter->do_report_extent(extent_info);
        triplet_counts[i] = extent_info.m_triplet_count;
    }

    // 2) Allocate Memory
    diff_parm_reporter_offsets_counts.scan();
    auto total_count = diff_parm_reporter_offsets_counts.total_count();
    auto N           = global_vertex_manager->positions().size();
    triplet_pGpP.resize_discard(N, global_diff_sim_manager->parameters().size(), total_count);
    initialize_derivative_records(triplet_pGpP);

    // 3) Assemble
    auto triplet_view    = triplet_pGpP.view();
    auto triplet_offsets = diff_parm_reporter_offsets_counts.offsets();
    for(auto&& [i, reporter] : enumerate(reporter_view))
    {
        auto                offset = triplet_offsets[i];
        auto                count  = triplet_counts[i];
        ContactDiffParmInfo info{this, triplet_view.subview(offset, count)};

        reporter->do_assemble(info);
    }
}

void GlobalDiffContactManager::Impl::convert_matrix()
{
    matrix_converter_H.convert(triplet_H, bcoo_H);
}

void GlobalDiffContactManager::Impl::distribute_diff_dof()
{
    using namespace cuda_tool;
    auto vertex_count = global_vertex_manager->positions().size();
    for(auto&& [i, receiver] : enumerate(diff_dof_receivers.view()))
    {
        ClassifyInfo info;
        receiver->do_report(info);

        const auto N = bcoo_H.triplet_count();

        auto& dstH = classified_H[i];
        dstH.clear();
        dstH.reshape(vertex_count, vertex_count);

        if(N > 0 && !info.is_empty())
        {
            // +1 for calculate the total count
            loose_resize(selected_hessian, N + 1);
            loose_resize(selected_hessian_offsets, N + 1);

            // select
            {
                const int task_count = static_cast<int>(N);
                if(task_count > 0)
                {
                    auto kernel = GlobalDiffContactManager_diff_k1_kernel<
                        std::decay_t<decltype(selected_hessian.view(0, N).viewer())>,
                        std::decay_t<decltype(VarView<IndexT>{selected_hessian.data() + N}
                                                  .viewer())>,
                        std::decay_t<decltype(bcoo_H.cviewer())>,
                        std::decay_t<decltype(info.hessian_i_range())>,
                        std::decay_t<decltype(info.hessian_j_range())>>;
                    kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                        task_count,
                        selected_hessian.view(0, N).viewer(),
                        VarView<IndexT>{selected_hessian.data() + N}.viewer(),
                        bcoo_H.cviewer(),
                        info.hessian_i_range(),
                        info.hessian_j_range());
                    CUDA_TOOL_CHECK(cudaGetLastError());
                }
            }

            // scan
            DeviceScan().ExclusiveSum(selected_hessian.data(),
                                      selected_hessian_offsets.data(),
                                      selected_hessian.size());

            IndexT h_total_count = 0;
            VarView<IndexT>{selected_hessian_offsets.data() + N}.copy_to(&h_total_count);

            loose_resize_entries(dstH, h_total_count);

            // fill
            if(h_total_count > 0)
            {
                {
                    const int task_count = static_cast<int>(N);
                    if(task_count > 0)
                    {
                        auto kernel = GlobalDiffContactManager_diff_k2_kernel<
                            std::decay_t<decltype(selected_hessian.cviewer())>,
                            std::decay_t<decltype(selected_hessian_offsets.cviewer())>,
                            std::decay_t<decltype(bcoo_H.cviewer())>,
                            std::decay_t<decltype(dstH.viewer())>,
                            std::decay_t<decltype(info.hessian_i_range())>,
                            std::decay_t<decltype(info.hessian_j_range())>>;
                        kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                            task_count,
                            selected_hessian.cviewer(),
                            selected_hessian_offsets.cviewer(),
                            bcoo_H.cviewer(),
                            dstH.viewer(),
                            info.hessian_i_range(),
                            info.hessian_j_range());
                        CUDA_TOOL_CHECK(cudaGetLastError());
                    }
                }
            }
        }

        ClassifiedContactDiffDofInfo classified_info;
        classified_info.m_H = dstH.view();
        receiver->do_receive(classified_info);
    }
}

void GlobalDiffContactManager::Impl::distribute_diff_parm()
{
    using namespace cuda_tool;
    auto       vertex_count = global_vertex_manager->positions().size();
    SizeT      parm_count   = global_diff_sim_manager->parameters().size();
    auto       receivers    = diff_parm_receivers.view();
    const auto N            = triplet_pGpP.triplet_count();

    diff_parm_selections.resize(receivers.size());
    diff_parm_classify_infos.resize(receivers.size());
    diff_parm_selected_counts.resize_discard(receivers.size());

    // 1) Select and scan every active receiver first so all selected counts
    //    come back in a single host synchronization.
    bool has_counts = false;
    for(auto&& [i, receiver] : enumerate(receivers))
    {
        auto& info = diff_parm_classify_infos[i];
        info       = ClassifyInfo{};
        receiver->report(info);

        auto& dst_pGpP = classified_pGpP[i];
        dst_pGpP.clear();
        dst_pGpP.reshape(vertex_count, parm_count);  // extent = (3 * V, P)

        // Publish the empty classified views too, including when a previous
        // update moved the last selected resistance into the clamped range.
        if(N > 0 && !info.is_empty())
        {
            auto& sel = diff_parm_selections[i];

            // +1 for calculating the total count
            loose_resize(sel.selected, N + 1);
            loose_resize(sel.offsets, N + 1);

            const int task_count = static_cast<int>(N);
            auto      kernel     = GlobalDiffContactManager_diff_k3_kernel<
                         std::decay_t<decltype(sel.selected.view(0, N).viewer())>,
                         std::decay_t<decltype(VarView<IndexT>{sel.selected.data() + N}.viewer())>,
                         std::decay_t<decltype(triplet_pGpP.cviewer())>,
                         std::decay_t<decltype(info.gradient_i_range())>>;
            kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                task_count,
                sel.selected.view(0, N).viewer(),
                VarView<IndexT>{sel.selected.data() + N}.viewer(),
                triplet_pGpP.cviewer(),
                info.gradient_i_range());
            CUDA_TOOL_CHECK(cudaGetLastError());

            DeviceScan().ExclusiveSum(
                sel.selected.data(), sel.offsets.data(), sel.selected.size());

            diff_parm_selected_counts.copy_from(i, sel.offsets.cview(N, 1));
            has_counts = true;
        }
    }

    if(has_counts)
    {
        CUDA_TOOL_CHECK(cudaStreamSynchronize(nullptr));
    }

    // 2) Scatter the selected entries and publish each receiver's classified view.
    for(auto&& [i, receiver] : enumerate(receivers))
    {
        const auto& info     = diff_parm_classify_infos[i];
        auto&       dst_pGpP = classified_pGpP[i];

        if(N > 0 && !info.is_empty())
        {
            const IndexT pGpP_total_count = diff_parm_selected_counts[i];
            loose_resize_entries(dst_pGpP, pGpP_total_count);

            if(pGpP_total_count > 0)
            {
                const auto& sel        = diff_parm_selections[i];
                const int   task_count = static_cast<int>(N);
                auto        kernel = GlobalDiffContactManager_diff_k4_kernel<
                           std::decay_t<decltype(sel.selected.cviewer())>,
                           std::decay_t<decltype(sel.offsets.cviewer())>,
                           std::decay_t<decltype(triplet_pGpP.cviewer())>,
                           std::decay_t<decltype(dst_pGpP.viewer())>,
                           std::decay_t<decltype(info.gradient_i_range())>>;
                kernel<<<cuda_tool::best_grid_dim(task_count, kernel), cuda_tool::best_block_dim(kernel)>>>(
                    task_count,
                    sel.selected.cviewer(),
                    sel.offsets.cviewer(),
                    triplet_pGpP.cviewer(),
                    dst_pGpP.viewer(),
                    info.gradient_i_range());
                CUDA_TOOL_CHECK(cudaGetLastError());
            }
        }

        ClassifiedContactDiffParmInfo classified_info;
        classified_info.m_pGpP = dst_pGpP.cview();
        receiver->receive(classified_info);
    }
}
}  // namespace uipc::backend::cuda
