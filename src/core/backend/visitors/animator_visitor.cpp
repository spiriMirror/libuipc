#include <uipc/backend/visitors/animator_visitor.h>
#include <uipc/core/animator.h>
#include <uipc/core/internal/scene.h>

namespace uipc::backend
{
AnimatorVisitor::AnimatorVisitor(core::Animator& animator) noexcept
    : m_animator(animator)
{
}

void AnimatorVisitor::init()
{
    m_animator.m_scene.check_animation_mutation();
    for(auto& [id, animation] : m_animator.m_animations)
    {
        animation.init();
    }
}
void AnimatorVisitor::update()
{
    // Callbacks may edit geometry but must not invalidate the iterator or
    // destroy the animation currently invoking them.
    auto& scene = m_animator.m_scene;
    scene.check_animation_mutation();
    struct Reset
    {
        bool& updating;
        ~Reset() { updating = false; }
    } reset{scene.m_updating_animations};
    scene.m_updating_animations = true;
    for(auto& [id, animation] : m_animator.m_animations)
    {
        animation.update();
    }
}
SizeT AnimatorVisitor::substep() noexcept
{
    return m_animator.substep();
}
}  // namespace uipc::backend
