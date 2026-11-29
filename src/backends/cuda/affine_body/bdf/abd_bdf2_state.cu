#include <time_integrator/bdf2_flag.h>
#include <affine_body/bdf/abd_bdf2_state.h>
#include <affine_body/affine_body_dynamics.h>

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(ABDBDF2State);

void ABDBDF2State::do_build()
{
    // just require the affine body dynamics
    m_owner = &require<AffineBodyDynamics>();
    if(auto* bdf2 = find<BDF2Flag>())
    {
        m_active    = true;
        bdf2->m_abd = this;
    }
}

void ABDBDF2State::resize(SizeT size)
{
    m_impl.q_n_1s.resize(size);
    m_impl.q_v_n_1s.resize(size);
}

bool ABDBDF2State::Impl::dump(DumpInfo& info)
{
    auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
    auto frame = info.frame();

    return dump_q_n_1s.dump(fmt::format("{}q_n_1.{}", path, frame), q_n_1s)  //
           && dump_q_v_n_1s.dump(fmt::format("{}qv_n_1.{}", path, frame), q_v_n_1s);
}

bool ABDBDF2State::Impl::try_recover(RecoverInfo& info)
{
    auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
    auto frame = info.frame();

    return dump_q_n_1s.load_records<Vector12>(fmt::format("{}q_n_1.{}", path, frame))  //
           && dump_q_v_n_1s.load_records<Vector12>(fmt::format("{}qv_n_1.{}", path, frame));
}

void ABDBDF2State::Impl::apply_recover(RecoverInfo& info)
{
    dump_q_n_1s.apply_to(q_n_1s);
    dump_q_v_n_1s.apply_to(q_v_n_1s);
}

void ABDBDF2State::Impl::clear_recover(RecoverInfo& info)
{
    dump_q_n_1s.clean_up();
    dump_q_v_n_1s.clean_up();
}

bool ABDBDF2State::do_dump(DumpInfo& info)
{
    return m_impl.dump(info);
}

bool ABDBDF2State::do_try_recover(RecoverInfo& info)
{
    if(!m_impl.try_recover(info))
        return false;
    // An external state write clears both histories. The same empty pair
    // in a checkpoint requests the usual upstream BDF2 startup at its next step.
    const auto positions  = m_impl.dump_q_n_1s.view<Vector12>().size();
    const auto velocities = m_impl.dump_q_v_n_1s.view<Vector12>().size();
    if(positions == 0 && velocities == 0)
        return true;
    return m_active && info.frame() > 0 && positions == m_owner->qs().size()
           && velocities == positions;
}

void ABDBDF2State::do_apply_recover(RecoverInfo& info)
{
    m_impl.apply_recover(info);
}

void ABDBDF2State::do_clear_recover(RecoverInfo& info)
{
    m_impl.clear_recover(info);
}
}  // namespace uipc::backend::cuda
