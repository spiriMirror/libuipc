#include <uipc/geometry/attribute_collection.h>
#include <uipc/common/log.h>
#include <uipc/geometry/attribute_debug_info.h>
#include <atomic>

namespace uipc::geometry
{
TimePoint next_attribute_time_point() noexcept
{
    static std::atomic<TimePoint::rep> last_rep{0};
    const auto                         now_rep =
        std::chrono::high_resolution_clock::now().time_since_epoch().count();
    auto prev = last_rep.load(std::memory_order_relaxed);
    while(true)
    {
        const auto next = now_rep > prev ? now_rep : (prev + 1);
        if(last_rep.compare_exchange_weak(prev, next, std::memory_order_relaxed, std::memory_order_relaxed))
        {
            return TimePoint{TimePoint::duration{next}};
        }
    }
}

std::string_view IAttributeSlot::name() const noexcept
{
    return get_name();
}

std::string_view IAttributeSlot::type_name() const noexcept
{
    return attribute().type_name();
}

bool IAttributeSlot::allow_destroy() const noexcept
{
    return get_allow_destroy();
}

bool IAttributeSlot::is_shared() const noexcept
{
    return use_count() != 1;
}

SizeT IAttributeSlot::size() const noexcept
{
    return attribute().size();
}

Json IAttributeSlot::to_json() const
{
    Json j;
    j["name"]      = name();
    j["attribute"] = attribute().to_json();
    return j;
}

Json IAttributeSlot::to_json(SizeT i) const
{
    return attribute().to_json(i);
}

void IAttributeSlot::from_json_array(const Json& j)
{
    rw_access();
    attribute().from_json_array(j);
}

bool IAttributeSlot::is_evolving() const noexcept
{
    return get_is_evolving();
}

void IAttributeSlot::is_evolving(bool v) noexcept
{
    set_is_evolving(v);
}

TimePoint IAttributeSlot::last_modified() const noexcept
{
    return get_last_modified();
}

void IAttributeSlot::make_owned()
{
    if(!is_shared())
        return;
    do_make_owned();
}

SizeT IAttributeSlot::use_count() const
{
    return get_use_count();
}

S<IAttributeSlot> IAttributeSlot::clone(std::string_view name, bool allow_destroy) const
{
    return do_clone(name, allow_destroy);
}

void IAttributeSlot::share_from(const IAttributeSlot& other) noexcept
{
    if(std::addressof(other) == this)
        return;
    last_modified(next_attribute_time_point());
    do_share_from(other);
}

IAttribute& IAttributeSlot::attribute() noexcept
{
    return get_attribute();
}

const IAttribute& IAttributeSlot::attribute() const noexcept
{
    return get_attribute();
}

void IAttributeSlot::rw_access()
{
    last_modified(next_attribute_time_point());
    make_owned();
}

void check_view(const IAttributeSlot* slot)
{
    UIPC_ASSERT_THROW(slot,
                      "You are trying to access a nullptr attribute slot, please check if the attribute name is correct.\n"
                      "The last attribute name (thread local) you tried to find is: {}",
                      AttributeDebugInfo::thread_local_last_not_found_name());
}

void IAttributeSlot::last_modified(const TimePoint& tp)
{
    set_last_modified(tp);
}
}  // namespace uipc::geometry