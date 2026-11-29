#include <diff_sim/global_learning_rate_manager.h>
#include <diff_sim/global_diff_sim_manager.h>
#include <diff_sim/learning_rate_feature.h>
#include <diff_sim/learning_rate_reporter.h>
#include <sim_engine.h>
#include <cmath>
#include <exception>

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(GlobalLearningRateManager);

void GlobalLearningRateManager::do_build()
{
    m_impl.diff_sim_manager = &require<GlobalDiffSimManager>();

    // create the feature
    auto overrider = uipc::make_shared<LearningRateFeatureOverrider>(*this);
    auto feature = uipc::make_shared<diff_sim::LearningRateFeature>(overrider);
    features().insert(feature);
}

Float GlobalLearningRateManager::learning_rate(cuda_tool::CBufferView<Float> aim_parms)
{
    Timer timer{"Compute Learning Rate"};
    UIPC_ASSERT_THROW(engine().frame() == 0, "learning_rate() requires frame 0");
    const auto parameters = m_impl.diff_sim_manager->parameters();
    UIPC_ASSERT_THROW(aim_parms.size() == parameters.size(),
                      "Learning-rate parameter size mismatch");
    m_impl.safe_parameters.resize(parameters.size());
    m_impl.safe_parameters.view().copy_from(parameters);
    // Checkpoint 0 restores motion, not the accepted design.
    m_impl.diff_sim_manager->update(m_impl.safe_parameters.cview());
    for(auto&& reporter : m_impl.learning_rate_reporters.view())
    {
        RecordSafeStateInfo info{&m_impl, aim_parms};
        reporter->record_safe_state(info);
    }
    Float alpha = 1;
    try
    {
        m_impl.diff_sim_manager->update(aim_parms);
        for(auto&& reporter : m_impl.learning_rate_reporters.view())
        {
            LearningRateInfo info{&m_impl, aim_parms};
            reporter->report_learning_rate(info);
            UIPC_ASSERT_THROW(std::isfinite(info.m_learning_rate) && info.m_learning_rate >= 0,
                              "Invalid learning rate {} from {}",
                              info.m_learning_rate,
                              reporter->name());
            alpha = std::min(alpha, info.m_learning_rate);
        }
    }
    catch(...)
    {
        const auto error = std::current_exception();
        m_impl.diff_sim_manager->update(m_impl.safe_parameters.cview());
        std::rethrow_exception(error);
    }
    m_impl.diff_sim_manager->update(m_impl.safe_parameters.cview());
    spdlog::info("Global Learning Rate: {}", alpha);
    return alpha;
}

void GlobalLearningRateManager::add_reporter(LearningRateReporter* reporter)
{
    check_state(SimEngineState::BuildSystems, "add_reporter()");
    UIPC_ASSERT(reporter != nullptr, "nullptr reporter");
    m_impl.learning_rate_reporters.register_sim_system(*reporter);
}

cuda_tool::CBufferView<Float> GlobalLearningRateManager::BaseParameterInfo::aim_parameters() const
{
    return m_aim_parms;
}

cuda_tool::CBufferView<Float> GlobalLearningRateManager::BaseParameterInfo::safe_parameters() const
{
    return m_impl->safe_parameters.cview();
}

void GlobalLearningRateManager::LearningRateInfo::learning_rate(Float rate)
{
    m_learning_rate = rate;
}
}  // namespace uipc::backend::cuda
