#include <affine_body/frame_control.h>
#include <uipc/backend/visitors/geometry_visitor.h>
#include <uipc/geometry/geometry.h>
#include <uipc/common/log.h>
#include <charconv>
#include <map>

namespace uipc::backend::cuda
{
class FrameControl::Impl
{
  public:
    struct Entry
    {
        S<const geometry::IAttributeSlot> values, indices;
    };
    std::map<SizeT, Entry> entries;
    vector<SizeT>          frame_numbers;

    template <class Value>
    span<const Value> values(SizeT frame, span<const Value> fallback) const
    {
        const auto found = entries.find(frame);
        if(found == entries.end())
            return fallback;
        const auto* slot = dynamic_cast<const geometry::AttributeSlot<Value>*>(
            found->second.values.get());
        UIPC_ASSERT_THROW(slot && slot->size() == fallback.size(),
                          "Frame control value layout/type changed");
        return slot->view();
    }

    template <class Index>
    S<const geometry::AttributeSlot<Index>> indices(
        SizeT frame, S<const geometry::AttributeSlot<Index>> fallback) const
    {
        const auto found = entries.find(frame);
        if(found == entries.end())
            return fallback;
        const auto& untyped = found->second.indices;
        if(!untyped)
            return nullptr;  // A constant override does not use base parameters.
        auto typed =
            std::dynamic_pointer_cast<const geometry::AttributeSlot<Index>>(untyped);
        UIPC_ASSERT_THROW(typed, "Frame control parameter index type mismatch");
        return typed;
    }
};

FrameControl::FrameControl(geometry::Geometry& geo,
                           std::string_view    collection_name,
                           std::string_view    attribute)
    : m_impl{uipc::make_unique<Impl>()}
{
    vector<std::string>                    names;
    vector<geometry::AttributeCollection*> collections;
    GeometryVisitor{geo}.collect_attribute_collections(names, collections);
    const auto prefix = std::string{attribute} + "/frame/";
    for(SizeT i = 0; i < names.size(); ++i)
    {
        if(names[i] != collection_name)
            continue;
        const auto& collection = *collections[i];
        const auto  base       = collection.find(attribute);
        UIPC_ASSERT_THROW(base, "Missing native control attribute {}", attribute);
        for(const auto& name : collection.names())
        {
            if(!name.starts_with(prefix))
                continue;
            const auto suffix = std::string_view{name}.substr(prefix.size());
            SizeT      frame  = 0;
            const auto parsed =
                std::from_chars(suffix.data(), suffix.data() + suffix.size(), frame);
            const bool valid_frame = parsed.ec == std::errc{}
                                     && parsed.ptr == suffix.data() + suffix.size()
                                     && frame > 0;
            UIPC_ASSERT_THROW(valid_frame,
                              "Invalid frame control attribute {}: frames start at 1",
                              name);
            auto value = collection.find(name);
            UIPC_ASSERT_THROW(value && value->type_name() == base->type_name(),
                              "Frame control {} has the wrong value type",
                              name);
            auto       index = collection.find("diff/" + name);
            const auto inserted =
                m_impl->entries.emplace(frame, Impl::Entry{value, index}).second;
            UIPC_ASSERT_THROW(inserted, "Duplicate frame {} for control {}", frame, attribute);
        }
        for(const auto& [frame, entry] : m_impl->entries)
            m_impl->frame_numbers.push_back(frame);
        return;
    }
    UIPC_ASSERT_THROW(false, "Missing control attribute collection {}", collection_name);
}

FrameControl::~FrameControl()                                      = default;
FrameControl::FrameControl(FrameControl&&) noexcept                = default;
FrameControl&     FrameControl::operator=(FrameControl&&) noexcept = default;
span<const Float> FrameControl::values(SizeT f, span<const Float> v) const
{
    return m_impl->values(f, v);
}
span<const Matrix4x4> FrameControl::values(SizeT f, span<const Matrix4x4> v) const
{
    return m_impl->values(f, v);
}
S<const geometry::AttributeSlot<IndexT>> FrameControl::indices(
    SizeT f, S<const geometry::AttributeSlot<IndexT>> v) const
{
    return m_impl->indices(f, std::move(v));
}
S<const geometry::AttributeSlot<Matrix4x4i>> FrameControl::indices(
    SizeT f, S<const geometry::AttributeSlot<Matrix4x4i>> v) const
{
    return m_impl->indices(f, std::move(v));
}
span<const SizeT> FrameControl::frames() const
{
    return m_impl->frame_numbers;
}
}  // namespace uipc::backend::cuda
