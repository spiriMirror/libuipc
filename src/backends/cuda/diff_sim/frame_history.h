#pragma once
#include <type_define.h>
#include <cuda_tool/cuda_tool.h>
#include <uipc/common/log.h>
#include <vector>

namespace uipc::backend::cuda
{
// Immutable frame slices and a separate snapshot of the live forward state.
template <class T>
class FrameHistory
{
  public:
    void record(SizeT frame, cuda_tool::CBufferView<T> values)
    {
        UIPC_ASSERT(frame == m_frames.size() + 1, "Nonconsecutive trajectory recording");
        const auto offset = m_data.size();
        m_data.resize_preserve(offset + values.size());
        m_data.view(offset, values.size()).copy_from(values);
        m_frames.push_back({offset, values.size()});
    }

    cuda_tool::CBufferView<T> at(SizeT frame) const
    {
        UIPC_ASSERT(frame > 0 && frame <= m_frames.size(),
                    "Frame was not recorded for differentiation");
        const auto& range = m_frames[frame - 1];
        return m_data.cview().subview(range.offset, range.count);
    }

    void restore(SizeT frame, cuda_tool::BufferView<T> destination) const
    {
        const auto values = at(frame);
        UIPC_ASSERT(destination.size() == values.size(), "Recorded state layout changed");
        destination.copy_from(values);
    }

    void capture_live(cuda_tool::CBufferView<T> values)
    {
        m_live.resize_discard(values.size());
        m_live.view().copy_from(values);
    }

    void restore_live(cuda_tool::BufferView<T> destination) const
    {
        UIPC_ASSERT(destination.size() == m_live.size(),
                    "Live state layout changed during reverse traversal");
        destination.copy_from(m_live.cview());
    }

    cuda_tool::CBufferView<T> live() const { return m_live.cview(); }

    void clear()
    {
        m_data.clear();
        m_frames.clear();
    }

  private:
    struct Range
    {
        SizeT offset;
        SizeT count;
    };
    // CUDA 12.8 with MSVC 14.44 cannot instantiate the PMR allocator here.
    std::vector<Range>         m_frames;
    cuda_tool::DeviceBuffer<T> m_data;
    cuda_tool::DeviceBuffer<T> m_live;
};
}  // namespace uipc::backend::cuda
