#include <affine_body/affine_body_kinetic_diff_parm_reporter.h>
#include <affine_body/affine_body_dynamics.h>

namespace uipc::backend::cuda
{
void AffineBodyKineticDiffParmReporter::do_build(AffineBodyDiffParmReporter::BuildInfo& info)
{
    m_impl.affine_body_dynamics = &require<AffineBodyDynamics>();
    m_impl.affine_body_dynamics->add_reporter(this);

    BuildInfo this_info;
    do_build(this_info);  // let subclass build the reporter
}

void AffineBodyKineticDiffParmReporter::do_update(GlobalDiffSimManager::DiffParmUpdateInfo& info)
{
    DiffParmUpdateInfo this_info{&m_impl, info};
    do_update(this_info);
}

cuda_tool::CBufferView<Float> AffineBodyKineticDiffParmReporter::DiffParmUpdateInfo::parameters() const
{
    return base_info.parameters();
}

cuda_tool::BufferView<Vector12> AffineBodyKineticDiffParmReporter::DiffParmUpdateInfo::q_vs() const
{
    return m_impl->affine_body_dynamics->m_impl.body_id_to_q_v.view();
}
}  // namespace uipc::backend::cuda
