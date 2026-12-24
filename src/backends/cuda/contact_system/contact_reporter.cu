#include <contact_system/contact_reporter.h>

namespace uipc::backend::cuda
{
void ContactReporter::do_init(InitInfo&) {}

void ContactReporter::do_reset_al_friction(bool) {}

Float ContactReporter::do_update_al_friction(Float)
{
    return Float(0);
}

void ContactReporter::do_save_al_friction_warm_start() {}

void ContactReporter::init()
{
    InitInfo info;
    do_init(info);
}

void ContactReporter::reset_al_friction(bool clear_warm_start)
{
    do_reset_al_friction(clear_warm_start);
}

Float ContactReporter::update_al_friction(Float eps_vh)
{
    return do_update_al_friction(eps_vh);
}

void ContactReporter::save_al_friction_warm_start()
{
    do_save_al_friction_warm_start();
}

void ContactReporter::do_build(DyTopoEffectReporter::BuildInfo& info)
{
    auto& manager = require<GlobalContactManager>();

    BuildInfo this_info;
    do_build(this_info);

    manager.add_reporter(this);
}
}  // namespace uipc::backend::cuda
