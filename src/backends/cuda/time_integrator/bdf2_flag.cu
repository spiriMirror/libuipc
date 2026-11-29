#include <time_integrator/bdf2_flag.h>
#include <finite_element/bdf/fem_bdf2_state.h>
#include <affine_body/bdf/abd_bdf2_state.h>
#include <sim_engine.h>

namespace uipc::backend
{
template <>
class backend::SimSystemCreator<cuda::BDF2Flag>
{
  public:
    static U<cuda::BDF2Flag> create(SimEngine& engine)
    {
        auto scene = dynamic_cast<cuda::SimEngine&>(engine).world().scene();
        auto itype_attr = scene.config().find<std::string>("integrator/type");

        if(itype_attr->view()[0] != "bdf2")
        {
            return nullptr;  // Not a BDF2 integrator
        }
        return uipc::make_unique<cuda::BDF2Flag>(engine);
    }
};
}  // namespace uipc::backend

namespace uipc::backend::cuda
{
REGISTER_SIM_SYSTEM(BDF2Flag);
void BDF2Flag::do_build() {}

void BDF2Flag::restart_after_state_write()
{
    if(m_fem)
        m_fem->resize(0);
    if(m_abd)
        m_abd->resize(0);
}
}  // namespace uipc::backend::cuda
