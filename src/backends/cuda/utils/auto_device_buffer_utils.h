#pragma once
#include <type_define.h>
#include <uipc/backend/buffer_view.h>
#include <cuda_tool/cuda_tool.h>
#include <uipc/builtin/backend_name.h>
#include <limits>

namespace uipc::backend::cuda
{
namespace detail
{
    // Public offsets count elements and strides count bytes.
    template <typename T>
    std::byte* arg_buffer_data(const backend::BufferView& view)
    {
        UIPC_ASSERT_THROW(view.backend() == builtin::none || view.backend() == builtin::cuda,
                          "Unsupported buffer backend {}",
                          view.backend());
        UIPC_ASSERT_THROW(view.element_size() == sizeof(T)
                              && view.element_stride() >= sizeof(T),
                          "Expected a buffer of {}-byte elements, got {}",
                          sizeof(T),
                          view.element_size());
        if(view.size() == 0)
            return nullptr;
        const auto stride = view.element_stride();
        const auto max    = std::numeric_limits<backend::HandleT>::max();
        UIPC_ASSERT_THROW(view.handle() != 0 && view.offset() <= (max - view.handle()) / stride,
                          "Invalid buffer handle or element offset");
        const auto address = view.handle() + view.offset() * stride;
        UIPC_ASSERT_THROW(max - address >= sizeof(T) - 1
                              && view.size() - 1 <= (max - address - (sizeof(T) - 1)) / stride,
                          "Buffer extent overflows its address range");
        return reinterpret_cast<std::byte*>(address);
    }

    template <typename T>
    void copy_arg_buffer(void* dst, SizeT dst_stride, const void* src, SizeT src_stride, SizeT count, cudaMemcpyKind kind)
    {
        if(count == 0)
            return;
        auto stream = cuda_tool::default_stream();
        if(src_stride == sizeof(T) && dst_stride == sizeof(T))
            CUDA_TOOL_CHECK(cudaMemcpyAsync(dst, src, count * sizeof(T), kind, stream));
        else
            CUDA_TOOL_CHECK(cudaMemcpy2DAsync(
                dst, dst_stride, src, src_stride, sizeof(T), count, kind, stream));
        if(kind != cudaMemcpyDeviceToDevice)
            CUDA_TOOL_CHECK(cudaStreamSynchronize(stream));
    }
}  // namespace detail

template <typename T>
class InArgBufferView
{
  public:
    InArgBufferView(cuda_tool::DeviceBuffer<T>& buffer)
        : m_buffer{buffer}
    {
    }

    cuda_tool::CBufferView<T> operator()(backend::BufferView view)
    {
        auto* data = detail::arg_buffer_data<T>(view);
        if(view.backend() == builtin::cuda && view.element_stride() == sizeof(T)
           && reinterpret_cast<uintptr_t>(data) % alignof(T) == 0)
            return {reinterpret_cast<const T*>(data), view.size()};
        m_buffer.resize_discard(view.size());
        detail::copy_arg_buffer<T>(m_buffer.view().data(),
                                   sizeof(T),
                                   data,
                                   view.element_stride(),
                                   view.size(),
                                   view.backend() == builtin::cuda ?
                                       cudaMemcpyDeviceToDevice :
                                       cudaMemcpyHostToDevice);
        return m_buffer.cview();
    }

  private:
    cuda_tool::DeviceBuffer<T>& m_buffer;
};

template <typename T>
class OutArgBufferView
{
  public:
    OutArgBufferView(cuda_tool::DeviceBuffer<T>& buffer)
        : m_buffer{buffer}
    {
    }

    cuda_tool::BufferView<T> operator()(backend::BufferView view)
    {
        detail::arg_buffer_data<T>(view);
        m_view = view;
        m_buffer.resize_discard(view.size());
        return m_buffer.view();
    }

    // Publish only after the operation succeeds, including for a CUDA destination.
    void commit()
    {
        auto* dst = detail::arg_buffer_data<T>(m_view);
        detail::copy_arg_buffer<T>(dst,
                                   m_view.element_stride(),
                                   m_buffer.view().data(),
                                   sizeof(T),
                                   m_view.size(),
                                   m_view.backend() == builtin::cuda ?
                                       cudaMemcpyDeviceToDevice :
                                       cudaMemcpyDeviceToHost);
    }

  private:
    cuda_tool::DeviceBuffer<T>& m_buffer;
    backend::BufferView         m_view;
};
}  // namespace uipc::backend::cuda
