#include <time_integrator/bdf2_flag.h>
#include <finite_element/bdf/fem_bdf2_state.h>
#include <finite_element/finite_element_method.h>

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(FEMBDF2State);

void FEMBDF2State::do_build()
{
    // just require the finite element method
    m_owner = &require<FiniteElementMethod>();
    if(auto* bdf2 = find<BDF2Flag>())
    {
        m_active    = true;
        bdf2->m_fem = this;
    }
}

void FEMBDF2State::resize(SizeT size)
{
    m_impl.x_n_1s.resize(size);
    m_impl.v_n_1s.resize(size);
}

bool FEMBDF2State::Impl::dump(DumpInfo& info)
{
    auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
    auto frame = info.frame();

    return dump_x_n_1s.dump(fmt::format("{}q_n_1.{}", path, frame), x_n_1s)  //
           && dump_v_n_1s.dump(fmt::format("{}qv_n_1.{}", path, frame), v_n_1s);
}

bool FEMBDF2State::Impl::try_recover(RecoverInfo& info)
{
    auto path  = info.dump_path(UIPC_RELATIVE_SOURCE_FILE);
    auto frame = info.frame();

    return dump_x_n_1s.load_records<Vector3>(fmt::format("{}q_n_1.{}", path, frame))  //
           && dump_v_n_1s.load_records<Vector3>(fmt::format("{}qv_n_1.{}", path, frame));
}

void FEMBDF2State::Impl::apply_recover(RecoverInfo& info)
{
    dump_x_n_1s.apply_to(x_n_1s);
    dump_v_n_1s.apply_to(v_n_1s);
}

void FEMBDF2State::Impl::clear_recover(RecoverInfo& info)
{
    dump_x_n_1s.clean_up();
    dump_v_n_1s.clean_up();
}

bool FEMBDF2State::do_dump(DumpInfo& info)
{
    return m_impl.dump(info);
}

bool FEMBDF2State::do_try_recover(RecoverInfo& info)
{
    if(!m_impl.try_recover(info))
        return false;
    // An external state write clears both histories. The same empty pair
    // in a checkpoint requests the usual upstream BDF2 startup at its next step.
    const auto positions  = m_impl.dump_x_n_1s.view<Vector3>().size();
    const auto velocities = m_impl.dump_v_n_1s.view<Vector3>().size();
    if(positions == 0 && velocities == 0)
        return true;
    return m_active && info.frame() > 0 && positions == m_owner->xs().size()
           && velocities == positions;
}

void FEMBDF2State::do_apply_recover(RecoverInfo& info)
{
    m_impl.apply_recover(info);
}

void FEMBDF2State::do_clear_recover(RecoverInfo& info)
{
    m_impl.clear_recover(info);
}
}  // namespace uipc::backend::cuda
