#include <diff_sim/global_diff_sim_manager.h>
#include <diff_sim/adjoint_index_extent.h>
#include <diff_sim/derivative_records.h>
#include <diff_sim/diff_dof_reporter.h>
#include <diff_sim/diff_parm_reporter.h>
#include <linear_system/global_linear_system.h>
#include <algorithm/matrix_converter.h>
#include <sim_engine.h>
#include <utils/offset_count_collection.h>
#include <kernel_cout.h>
#include <diff_sim/enable_grad_feature.h>
#include <diff_sim/global_adjoint_method_replayer.h>
#include <global_geometry/global_vertex_manager.h>
#include <diff_sim/update_parameter_feature.h>
#include <uipc/core/scene.h>
#include <contact_system/global_diff_contact_manager.h>
#include <cmath>
#include <exception>

namespace uipc::backend
{
template <>
class backend::SimSystemCreator<cuda::GlobalDiffSimManager>
{
  public:
    static U<cuda::GlobalDiffSimManager> create(SimEngine& engine)
    {
        auto scene = dynamic_cast<SimEngine&>(engine).world().scene();
        auto diff_sim_enable_attr = scene.config().find<IndexT>("diff_sim/enable");

        if(!diff_sim_enable_attr->view()[0])
        {
            return nullptr;
        }
        return uipc::make_unique<cuda::GlobalDiffSimManager>(engine);
    }
};
}  // namespace uipc::backend

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(GlobalDiffSimManager);

void GlobalDiffSimManager::do_build()
{
    m_impl.initial_dt = world().scene().config().find<Float>("dt")->view()[0];
    m_impl.global_linear_system = &require<GlobalLinearSystem>();
    m_impl.global_adjoint_method_replayer = &require<GlobalAdjointMethodReplayer>();
    m_impl.global_vertex_manager       = &require<GlobalVertexManager>();
    m_impl.sim_engine                  = &engine();
    m_impl.global_diff_contact_manager = find<GlobalDiffContactManager>();

    {
        auto overrider = uipc::make_shared<EnableGradFeatureOverrider>();
        m_impl.enable_grad_feature =
            uipc::make_shared<diff_sim::EnableGradFeature>(overrider);
        features().insert(m_impl.enable_grad_feature);
    }

    {
        auto overrider = uipc::make_shared<UpdateParameterFeatureOverrider>(*this);
        auto feature = uipc::make_shared<diff_sim::UpdateParameterFeature>(overrider);
        features().insert(feature);
    }

    on_write_scene([&] { m_impl.write_scene(world()); });
}

void GlobalDiffSimManager::Impl::init(WorldVisitor& world)
{
    auto& diff_sim  = world.scene().diff_sim();
    auto  parm_view = diff_sim.parameters().view();
    total_parm_count = checked_adjoint_extent(0, parm_view.size(), "Physical parameters");
    committed_parameters.assign(parm_view.begin(), parm_view.end());

    // 1) Copy the parameters to the device
    parameters.resize(total_parm_count);
    parameters.view().copy_from(parm_view.data());

    // 2) Init the diff_parm_reporters
    {
        auto diff_parm_reporter_view = diff_parm_reporters.view();
        for(auto&& [i, R] : enumerate(diff_parm_reporter_view))
        {
            R->m_index = i;
        }

        diff_parm_triplet_offset_count.resize(diff_parm_reporter_view.size());
    }

    // 3) Init the diff_dof_reporters
    {
        auto diff_dof_reporter_view = diff_dof_reporters.view();
        for(auto&& [i, R] : enumerate(diff_dof_reporter_view))
        {
            R->m_index = i;
        }

        diff_dof_triplet_offset_count.resize(diff_dof_reporter_view.size());
    }
    for(auto&& initialize : on_initialize.view())
        initialize();
}

void GlobalDiffSimManager::Impl::update(cuda_tool::CBufferView<Float> parms)
{
    Timer timer{"Update Parameter"};
    UIPC_ASSERT_THROW(sim_engine->frame() == 0,
                      "Recover frame 0 before updating trajectory parameters");
    global_adjoint_method_replayer->invalidate();

    auto& diff_sim = sim_engine->world().scene().diff_sim();

    // 1) Update the parameters
    UIPC_ASSERT_THROW(parms.size() == total_parm_count,
                      "The physical parameter layout is fixed after World initialization");
    const auto& previous  = committed_parameters;
    bool        broadcast = false;
    try
    {
        parameters.view().copy_from(parms);
        parameters.view().copy_to(view(diff_sim.parameters()).data());
        CUDA_TOOL_CHECK(cudaStreamSynchronize(cuda_tool::default_stream()));
        for(Float value : diff_sim.parameters().view())
            UIPC_ASSERT_THROW(std::isfinite(value), "Physical parameters must be finite");
        diff_sim.parameters().broadcast();
        broadcast = true;
        validate_configuration();
        DiffParmUpdateInfo info{this};
        for(auto&& validate : on_parm_validate.view())
            validate(info);
        for(auto&& reporter : diff_parm_reporters.view())
            reporter->validate_diff_parm(info);
    }
    catch(...)
    {
        const auto error = std::current_exception();
        std::ranges::copy(previous, view(diff_sim.parameters()).begin());
        parameters.view().copy_from(previous.data());
        CUDA_TOOL_CHECK(cudaStreamSynchronize(cuda_tool::default_stream()));
        if(broadcast)
            diff_sim.parameters().broadcast();
        apply_current_parameters();
        std::rethrow_exception(error);
    }

    apply_current_parameters();
    const auto accepted = diff_sim.parameters().view();
    committed_parameters.assign(accepted.begin(), accepted.end());
}

void GlobalDiffSimManager::Impl::apply_current_parameters()
{

    // 2) Update the diff_parm_reporters

    if(global_diff_contact_manager)
    {
        global_diff_contact_manager->update();
    }

    auto action_view = on_parm_update.view();
    for(auto&& f : action_view)
    {
        DiffParmUpdateInfo info{this};
        f(info);
    }

    auto diff_parm_reporter_view = diff_parm_reporters.view();
    for(auto&& R : diff_parm_reporter_view)
    {
        DiffParmUpdateInfo info{this};
        R->update_diff_parm(info);
    }

    // Update existing geometry, preserving the resolved contact thresholds.
    global_vertex_manager->m_impl.update_attributes(
        std::max<SizeT>(1, sim_engine->frame()));
    global_adjoint_method_replayer->parameters_applied();
}

void GlobalDiffSimManager::Impl::assemble(SizeT frame)
{
    auto F = frame;

    auto dof_offset = global_adjoint_method_replayer->dof_offset(F);
    auto dof_count  = global_adjoint_method_replayer->dof_count(F);

    auto& diff_sim = sim_engine->world().scene().diff_sim();

    // 1) Assemble the pGpP Triplets
    if(total_parm_count > 0)
    {
        auto diff_parm_reporter_view  = diff_parm_reporters.view();
        auto diff_parm_triplet_counts = diff_parm_triplet_offset_count.counts();

        for(auto&& [i, R] : enumerate(diff_parm_reporter_view))
        {
            DiffParmExtentInfo info{this, R->m_index};
            R->report_extent(info);

            diff_parm_triplet_counts[i] = info.m_triplet_count;
        }

        diff_parm_triplet_offset_count.scan();

        auto M             = dof_offset + dof_count;  // total dof count
        auto N             = total_parm_count;
        auto triplet_count = diff_parm_triplet_offset_count.total_count();

        local_triplet_pGpP.reshape(M / 3, N);
        local_triplet_pGpP.resize_triplets_discard(triplet_count);
        initialize_derivative_records(local_triplet_pGpP);

        for(auto&& R : diff_parm_reporter_view)
        {
            DiffParmInfo info{this, R->m_index};
            R->assemble_diff_parm(info);
        }

        // NOW: Local Triplet is ready
    }
    else
    {
        local_triplet_pGpP.reshape((dof_offset + dof_count) / 3, 0);
        local_triplet_pGpP.resize_triplets(0);
    }

    // 2) Assemble the H Triplets
    {
        auto diff_dof_reporter_view  = diff_dof_reporters.view();
        auto diff_dof_triplet_counts = diff_dof_triplet_offset_count.counts();

        for(auto&& [i, R] : enumerate(diff_dof_reporter_view))
        {
            DiffDofExtentInfo info{this, R->m_index};
            R->report_extent(info);

            diff_dof_triplet_counts[i] = info.m_triplet_count;
        }

        diff_dof_triplet_offset_count.scan();

        auto N             = dof_offset + dof_count;  // total dof count
        auto triplet_count = diff_dof_triplet_offset_count.total_count();

        local_triplet_H.reshape(N / 3, N / 3);
        local_triplet_H.resize_triplets_discard(triplet_count);
        initialize_derivative_records(local_triplet_H);

        for(auto&& R : diff_dof_reporter_view)
        {
            DiffDofInfo info{this, R->m_index};
            R->assemble_diff_dof(info);
        }

        // NOW: Local Triplet is ready
    }
}

void GlobalDiffSimManager::Impl::write_scene(WorldVisitor& world)
{
    auto  sv       = world.scene();
    auto& diff_sim = sv.diff_sim();
    auto  parm     = view(diff_sim.parameters());
    parameters.view().copy_to(parm.data());
}

IndexT GlobalDiffSimManager::dof_offset(SizeT frame) const
{
    return m_impl.global_adjoint_method_replayer->dof_offset(frame);
}

IndexT GlobalDiffSimManager::dof_count(SizeT frame) const
{
    return m_impl.global_adjoint_method_replayer->dof_count(frame);
}

cuda_tool::CBufferView<Float> GlobalDiffSimManager::parameters() const
{
    return m_impl.parameters.view();
}

cuda_tool::CTripletMatrixView<Float, 3, 1> GlobalDiffSimManager::pGipP() const
{
    return m_impl.local_triplet_pGpP;
}

cuda_tool::CTripletMatrixView<Float, 3, 3> GlobalDiffSimManager::Hij() const
{
    return m_impl.local_triplet_H;
}

bool GlobalDiffSimManager::is_grad_enabled() const
{
    return m_impl.enable_grad_feature->is_grad_enabled();
}

void GlobalDiffSimManager::init()
{
    validate_configuration();
    m_impl.init(world());
}

void GlobalDiffSimManager::Impl::validate_configuration() const
{
    const auto scene = sim_engine->world().scene();
    UIPC_ASSERT_THROW(scene.config().find<Float>("dt")->view()[0] == initial_dt,
                      "Differentiable trajectories require the time step set at World initialization; create a new World to change dt");
    if(scene.config().find<IndexT>("contact/enable")->view()[0])
    {
        const auto resistance =
            scene.contact_tabular().contact_models().find<Float>("resistance");
        for(Float value : resistance->view())
            UIPC_ASSERT_THROW(std::isfinite(value) && value >= 0,
                              "Differentiation requires fixed contact stiffness; negative resistance enables unsupported adaptive kappa. Set a finite nonnegative resistance explicitly");
        const auto friction_rate =
            scene.contact_tabular().contact_models().find<Float>("friction_rate");
        if(friction_rate)
        {
            for(Float value : friction_rate->view())
                UIPC_ASSERT_THROW(std::isfinite(value) && value >= 0,
                                  "Differentiable friction rate must be finite and nonnegative");
        }
    }
}

void GlobalDiffSimManager::validate_configuration() const
{
    m_impl.validate_configuration();
}

void GlobalDiffSimManager::assemble(SizeT frame)
{
    m_impl.assemble(frame);
}

void GlobalDiffSimManager::update(cuda_tool::CBufferView<Float> parms)
{
    validate_configuration();
    m_impl.update(parms);
    validate_configuration();
}

void GlobalDiffSimManager::add_reporter(DiffDofReporter* subsystem)
{
    UIPC_ASSERT(subsystem != nullptr, "subsystem is nullptr");
    m_impl.diff_dof_reporters.register_sim_system(*subsystem);
}

void GlobalDiffSimManager::add_reporter(DiffParmReporter* subsystem)
{
    UIPC_ASSERT(subsystem != nullptr, "subsystem is nullptr");
    m_impl.diff_parm_reporters.register_sim_system(*subsystem);
}

void GlobalDiffSimManager::on_parm_update(SimSystem* system,
                                          std::function<void(DiffParmUpdateInfo&)>&& f)
{
    UIPC_ASSERT(system != nullptr, "system is nullptr");
    m_impl.on_parm_update.register_action(*system, std::move(f));
}

void GlobalDiffSimManager::on_parm_validate(SimSystem* system,
                                            std::function<void(DiffParmUpdateInfo&)>&& f)
{
    UIPC_ASSERT(system != nullptr, "system is nullptr");
    m_impl.on_parm_validate.register_action(*system, std::move(f));
}

void GlobalDiffSimManager::on_initialize(SimSystem* system, std::function<void()>&& f)
{
    m_impl.on_initialize.register_action(*system, std::move(f));
}

void GlobalDiffSimManager::on_adjoint_product(SimSystem* system,
                                              std::function<void(const AdjointProductInfo&)>&& f)
{
    m_impl.on_adjoint_product.register_action(*system, std::move(f));
}

void GlobalDiffSimManager::accumulate_products(const AdjointProductInfo& info)
{
    for(auto&& accumulate : m_impl.on_adjoint_product.view())
        accumulate(info);
}

void GlobalDiffSimManager::on_adjoint_rhs(SimSystem* system,
                                          std::function<void(const AdjointRhsInfo&)>&& f)
{
    m_impl.on_adjoint_rhs.register_action(*system, std::move(f));
}

void GlobalDiffSimManager::accumulate_rhs(const AdjointRhsInfo& info)
{
    for(auto&& accumulate : m_impl.on_adjoint_rhs.view())
        accumulate(info);
}

cuda_tool::TripletMatrixView<Float, 3, 1> GlobalDiffSimManager::DiffParmInfo::pGpP() const
{
    auto offset = m_impl->diff_parm_triplet_offset_count.offsets()[m_index];
    auto count  = m_impl->diff_parm_triplet_offset_count.counts()[m_index];
    return m_impl->local_triplet_pGpP.view().subview(offset, count);
}

cuda_tool::TripletMatrixView<Float, 3, 3> GlobalDiffSimManager::DiffDofInfo::H() const
{
    auto offset = m_impl->diff_dof_triplet_offset_count.offsets()[m_index];
    auto count  = m_impl->diff_dof_triplet_offset_count.counts()[m_index];
    return m_impl->local_triplet_H.view().subview(offset, count);
}

SizeT GlobalDiffSimManager::BaseInfo::frame() const
{
    return m_impl->sim_engine->frame();
}

IndexT GlobalDiffSimManager::BaseInfo::dof_offset(SizeT frame) const
{
    return m_impl->global_adjoint_method_replayer->dof_offset(frame);
}

IndexT GlobalDiffSimManager::BaseInfo::dof_count(SizeT frame) const
{
    return m_impl->global_adjoint_method_replayer->dof_count(frame);
}

cuda_tool::CBufferView<Float> GlobalDiffSimManager::DiffParmUpdateInfo::parameters() const noexcept
{
    return m_impl->parameters.view();
}

cuda_tool::BufferView<Vector3> GlobalDiffSimManager::DiffParmUpdateInfo::global_rest_positions() const noexcept
{
    return m_impl->global_vertex_manager->m_impl.rest_positions.view();
}
}  // namespace uipc::backend::cuda
