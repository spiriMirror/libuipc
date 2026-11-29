#pragma once
#include <uipc/common/type_define.h>
#include <uipc/common/smart_pointer.h>
#include <uipc/common/span.h>
#include <string_view>

namespace uipc::geometry
{
class Geometry;
template <class T>
class AttributeSlot;
}  // namespace uipc::geometry

namespace uipc::backend::cuda
{
// Host-only frame overrides: "<attribute>/frame/<one-based frame>".
// Parsing and attribute discovery stay outside CUDA translation units.
class FrameControl
{
  public:
    FrameControl(geometry::Geometry&, std::string_view collection, std::string_view attribute);
    ~FrameControl();
    FrameControl(FrameControl&&) noexcept;
    FrameControl& operator=(FrameControl&&) noexcept;
    FrameControl(const FrameControl&)                = delete;
    FrameControl&     operator=(const FrameControl&) = delete;
    span<const Float> values(SizeT frame, span<const Float> fallback) const;
    span<const Matrix4x4> values(SizeT frame, span<const Matrix4x4> fallback) const;
    S<const geometry::AttributeSlot<IndexT>> indices(
        SizeT frame, S<const geometry::AttributeSlot<IndexT>> fallback) const;
    S<const geometry::AttributeSlot<Matrix4x4i>> indices(
        SizeT frame, S<const geometry::AttributeSlot<Matrix4x4i>> fallback) const;
    span<const SizeT> frames() const;

  private:
    class Impl;
    U<Impl> m_impl;
};
}  // namespace uipc::backend::cuda
