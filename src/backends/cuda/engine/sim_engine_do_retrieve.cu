#include <sim_engine.h>

namespace uipc::backend::cuda
{
void SimEngine::do_retrieve()
{
    if(!try_activate_device())
        return;
    try
    {
        event_write_scene();
    }
    catch(const SimEngineException& e)
    {
        logger::error("SimEngine Retrieve Error: {}", e.what());
        status().push_back(core::EngineStatus::error(e.what()));
    }
}

}  // namespace uipc::backend::cuda
