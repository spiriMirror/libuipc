#include <uipc/core/animator.h>
#include <uipc/core/internal/scene.h>
#include <uipc/common/log.h>
#include <algorithm>
namespace uipc::core
{
void Animator::substep(SizeT n)
{
    UIPC_ASSERT_THROW(n > 0, "Animator: Substep must be greater than 0, yours' {}", n);
    m_substep = n;
}

SizeT Animator::substep() const noexcept
{
    return m_substep;
}

SizeT Animator::animation_count() const noexcept
{
    return m_animations.size();
}

bool Animator::has_animation(IndexT id) const noexcept
{
    return m_animations.find(id) != m_animations.end();
}

vector<IndexT> Animator::animation_ids() const
{
    vector<IndexT> ids;
    ids.reserve(m_animations.size());
    for(const auto& [id, _] : m_animations)
    {
        ids.push_back(id);
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

void Animator::insert(Object& obj, Animation::ActionOnUpdate&& on_update)
{
    m_scene.check_animation_mutation();
    UIPC_ASSERT_THROW(m_scene.objects().find(obj.id()).get() == &obj,
                      "Animator: Object {} does not belong to this scene.",
                      obj.id());
    UIPC_ASSERT_THROW(!has_animation(obj.id()),
                      "Animator: Object (name={}, id={}) already has an animation.",
                      obj.name(),
                      obj.id());
    m_animations.emplace(obj.id(), Animation(m_scene, obj, std::move(on_update)));
}

void Animator::erase(IndexT id)
{
    m_scene.check_animation_mutation();
    if constexpr(uipc::RUNTIME_CHECK)
    {
        auto it = m_animations.find(id);
        if(it == m_animations.end())
        {
            UIPC_WARN_WITH_LOCATION("Animator: No animation found for object id={}, ignore.", id);
        }
    }
    m_animations.erase(id);
}

Animator::Animator(internal::Scene& scene) noexcept
    : m_scene(scene)
{
}
}  // namespace uipc::core

namespace fmt
{
appender fmt::formatter<uipc::core::Animator>::format(const uipc::core::Animator& c,
                                                      format_context& ctx) const
{

    fmt::format_to(ctx.out(), "Animations({}):", c.m_animations.size());

    for(auto& [id, animation] : c.m_animations)
    {
        fmt::format_to(ctx.out(), "\n  {}", animation);
    }

    return ctx.out();
}
}  // namespace fmt
