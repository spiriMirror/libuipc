/*
 * NVIDIA contributions: PinnedHostBuffer, ReadbackBuffer with mapped
 * read-backs, store_value and the device allocation epoch.
 *
 * The NVIDIA notice applies to the contributions described above, not to the
 * pre-existing libuipc or other contributors' code.
 */

/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#pragma once
#include <cuda_tool/stream.h>
#include <cuda_tool/view.h>
#include <cuda_tool/view_nd.h>
#include <cuda_tool/launch.h>
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <unordered_map>
#include <vector>

namespace uipc::backend::cuda_tool
{
namespace details
{
    template <typename U, typename = void>
    struct has_static_zero : std::false_type
    {
    };

    template <typename U>
    struct has_static_zero<U, std::void_t<decltype(U::Zero())>>
        : std::bool_constant<std::is_convertible_v<decltype(U::Zero()), U>>
    {
    };

    // See device_allocation_epoch().
    inline std::atomic<std::uint64_t> device_allocation_epoch{0};
    inline void                       bump_device_allocation_epoch() noexcept
    {
        device_allocation_epoch.fetch_add(1, std::memory_order_relaxed);
    }

    // Event-gated device buffer pool: avoids synchronous cudaFree GPU-drain
    // stalls when dynamic buffers grow or release during simulation, while
    // keeping every returned pointer immediately safe for all streams
    // (including SideStream::fork_marked and LazySideStream) because blocks
    // are only recycled after their recorded release event has completed.
    class DeviceBufferPool
    {
      public:
        static constexpr size_t kMinBlockBytes       = 256;
        static constexpr size_t kMaxPooledBlockBytes = 128ULL << 20;  // 128 MB
        static constexpr size_t kMaxCachedBytes      = 256ULL << 20;  // 256 MB

        ~DeviceBufferPool() = default;

        void* allocate(size_t bytes, size_t& out_alloc_bytes, int& out_device)
        {
            int dev = 0;
            CUDA_TOOL_CHECK(cudaGetDevice(&dev));
            out_device = dev;

            const bool         capturing = is_any_capture_active();
            const size_t       rounded   = round_up_size(bytes);
            std::vector<void*> deferred_to_free;
            void*              reused_ptr = nullptr;
            if(rounded <= kMaxPooledBlockBytes)
            {
                std::lock_guard lock(m_mutex);
                auto&           dp = m_devices[dev];
                if(!capturing && !dp.deferred_frees.empty())
                    deferred_to_free.swap(dp.deferred_frees);
                drain_pending_locked(dp);

                auto it = dp.ready.lower_bound(rounded);
                if(it != dp.ready.end() && it->first <= rounded + rounded / 2)
                {
                    reused_ptr = it->second.back();
                    it->second.pop_back();
                    out_alloc_bytes = it->first;
                    dp.cached_bytes -= out_alloc_bytes;
                    if(it->second.empty())
                        dp.ready.erase(it);
                }
            }
            else if(!capturing)
            {
                std::lock_guard lock(m_mutex);
                auto            it = m_devices.find(dev);
                if(it != m_devices.end() && !it->second.deferred_frees.empty())
                    deferred_to_free.swap(it->second.deferred_frees);
            }

            free_raw_list(deferred_to_free, dev);
            if(reused_ptr)
                return reused_ptr;

            out_alloc_bytes = rounded;
            void*       ptr = nullptr;
            cudaError_t err = cudaMalloc(&ptr, rounded);
            if(err == cudaErrorMemoryAllocation)
            {
                (void)cudaGetLastError();
                trim_device(dev);
                err = cudaMalloc(&ptr, rounded);
            }
            CUDA_TOOL_CHECK(err);
            return ptr;
        }

        void deallocate(void* ptr, size_t alloc_bytes, int device, cudaStream_t s) noexcept
        {
            if(!ptr)
                return;

            int cur_dev = 0;
            if(cudaGetDevice(&cur_dev) != cudaSuccess)
            {
                (void)cudaGetLastError();
                return;  // CUDA runtime unloading
            }
            const int owner_dev = device >= 0 ? device : cur_dev;

            // Never record pool events onto a capturing stream or issue synchronous
            // cudaFree while thread-local stream capture is active.
            if(is_stream_capturing(s) || is_any_capture_active())
            {
                std::lock_guard lock(m_mutex);
                m_devices[owner_dev].deferred_frees.push_back(ptr);
                return;
            }

            if(alloc_bytes == 0 || alloc_bytes > kMaxPooledBlockBytes || owner_dev != cur_dev)
            {
                free_one_raw(ptr, owner_dev);
                return;
            }
            const int dev = cur_dev;

            std::vector<void*>        to_free;
            std::vector<PendingEntry> pending_to_free;
            {
                std::lock_guard lock(m_mutex);
                auto&           dp = m_devices[dev];
                if(!dp.deferred_frees.empty())
                    to_free.swap(dp.deferred_frees);

                cudaEvent_t ev = nullptr;
                if(!dp.free_events.empty())
                {
                    ev = dp.free_events.back();
                    dp.free_events.pop_back();
                }
                else
                {
                    if(cudaEventCreateWithFlags(&ev, cudaEventDisableTiming) != cudaSuccess)
                    {
                        (void)cudaGetLastError();
                        ev = nullptr;
                    }
                }

                if(!ev)
                {
                    to_free.push_back(ptr);
                }
                else
                {
                    cudaError_t rec_err = cudaEventRecord(ev, s);
                    if(rec_err != cudaSuccess)
                    {
                        (void)cudaGetLastError();
                        dp.free_events.push_back(ev);
                        if(rec_err != cudaErrorCudartUnloading)
                            to_free.push_back(ptr);
                    }
                    else
                    {
                        dp.pending.push_back(PendingEntry{ptr, alloc_bytes, ev});
                        dp.cached_bytes += alloc_bytes;
                        drain_pending_locked(dp);

                        if(dp.cached_bytes > kMaxCachedBytes)
                        {
                            evict_ready_locked(dp, to_free);
                            evict_pending_locked(dp, pending_to_free);
                        }
                    }
                }
            }

            free_raw_list(to_free, dev);
            for(auto& e : pending_to_free)
            {
                if(e.ev)
                {
                    if(cudaEventSynchronize(e.ev) != cudaSuccess)
                        (void)cudaGetLastError();
                    if(cudaEventDestroy(e.ev) != cudaSuccess)
                        (void)cudaGetLastError();
                }
                if(e.ptr)
                    free_one_raw(e.ptr, dev);
            }
        }

        void trim_device(int dev) noexcept
        {
            int cur_dev = -1;
            if(cudaGetDevice(&cur_dev) != cudaSuccess)
            {
                (void)cudaGetLastError();
                return;
            }
            if(is_any_capture_active())
                return;

            std::vector<void*>        ready_to_free;
            std::vector<PendingEntry> pending_to_free;
            std::vector<cudaEvent_t>  events_to_destroy;
            {
                std::lock_guard lock(m_mutex);
                auto            it = m_devices.find(dev);
                if(it == m_devices.end())
                    return;
                auto& dp = it->second;
                ready_to_free.swap(dp.deferred_frees);
                for(auto& [sz, list] : dp.ready)
                {
                    for(void* p : list)
                    {
                        ready_to_free.push_back(p);
                    }
                }
                dp.ready.clear();
                pending_to_free.swap(dp.pending);
                dp.cached_bytes = 0;
                events_to_destroy.swap(dp.free_events);
            }

            const bool switched =
                (dev >= 0 && dev != cur_dev && cudaSetDevice(dev) == cudaSuccess);
            if(!switched)
                (void)cudaGetLastError();

            free_raw_list(ready_to_free, dev);
            for(auto& e : pending_to_free)
            {
                if(e.ev)
                {
                    if(cudaEventSynchronize(e.ev) != cudaSuccess)
                        (void)cudaGetLastError();
                    if(cudaEventDestroy(e.ev) != cudaSuccess)
                        (void)cudaGetLastError();
                }
                if(e.ptr)
                    free_one_raw(e.ptr, dev);
            }
            for(auto ev : events_to_destroy)
            {
                if(cudaEventDestroy(ev) != cudaSuccess)
                    (void)cudaGetLastError();
            }

            if(switched && cudaSetDevice(cur_dev) != cudaSuccess)
                (void)cudaGetLastError();
        }

        void trim_current_device() noexcept
        {
            int dev = 0;
            if(cudaGetDevice(&dev) == cudaSuccess)
                trim_device(dev);
            else
                (void)cudaGetLastError();
        }

      private:
        struct PendingEntry
        {
            void*       ptr   = nullptr;
            size_t      bytes = 0;
            cudaEvent_t ev    = nullptr;
        };

        struct DevicePool
        {
            std::map<size_t, std::vector<void*>> ready;
            std::vector<PendingEntry>            pending;
            std::vector<cudaEvent_t>             free_events;
            std::vector<void*>                   deferred_frees;
            size_t                               cached_bytes = 0;
        };

        static bool is_stream_capturing(cudaStream_t s) noexcept
        {
            cudaStreamCaptureStatus st  = cudaStreamCaptureStatusNone;
            const cudaError_t       err = cudaStreamIsCapturing(s, &st);
            if(err == cudaSuccess)
                return st != cudaStreamCaptureStatusNone;
            (void)cudaGetLastError();
            // Querying the legacy default stream while a blocking stream on the
            // same device is capturing returns cudaErrorStreamCaptureImplicit
            // without invalidating the active capture.
            return err == cudaErrorStreamCaptureImplicit;
        }

        static bool is_any_capture_active() noexcept
        {
            return is_stream_capturing(nullptr) || is_stream_capturing(cudaStreamPerThread);
        }

        void free_one_raw(void* ptr, int dev) noexcept
        {
            if(!ptr)
                return;
            cudaError_t err = cudaFree(ptr);
            if(err != cudaSuccess)
            {
                (void)cudaGetLastError();
                if(err == cudaErrorStreamCaptureUnsupported)
                {
                    std::lock_guard lock(m_mutex);
                    m_devices[dev].deferred_frees.push_back(ptr);
                }
            }
        }

        void free_raw_list(const std::vector<void*>& list, int dev) noexcept
        {
            for(void* p : list)
                free_one_raw(p, dev);
        }

        static size_t round_up_size(size_t bytes) noexcept
        {
            if(bytes <= kMinBlockBytes)
                return kMinBlockBytes;
            if(bytes <= 1024)
                return (bytes + 255) & ~size_t{255};
            unsigned msb = 0;
            size_t   v   = bytes - 1;
            while(v >>= 1)
                ++msb;
            const size_t step = size_t{1} << (msb - 2);
            if(bytes > std::numeric_limits<size_t>::max() - (step - 1))
                return bytes;
            return (bytes + step - 1) & ~(step - 1);
        }

        void drain_pending_locked(DevicePool& dp) noexcept
        {
            size_t write = 0;
            for(size_t i = 0; i < dp.pending.size(); ++i)
            {
                auto&       e = dp.pending[i];
                cudaError_t q = cudaEventQuery(e.ev);
                if(q == cudaSuccess)
                {
                    dp.ready[e.bytes].push_back(e.ptr);
                    dp.free_events.push_back(e.ev);
                }
                else
                {
                    if(q != cudaErrorNotReady)
                        (void)cudaGetLastError();
                    dp.pending[write++] = e;
                }
            }
            dp.pending.resize(write);
        }

        void evict_ready_locked(DevicePool& dp, std::vector<void*>& to_free) noexcept
        {
            while(dp.cached_bytes > kMaxCachedBytes / 2 && !dp.ready.empty())
            {
                auto  it  = std::prev(dp.ready.end());
                void* ptr = it->second.back();
                it->second.pop_back();
                dp.cached_bytes -= it->first;
                to_free.push_back(ptr);
                if(it->second.empty())
                    dp.ready.erase(it);
            }
        }

        void evict_pending_locked(DevicePool& dp, std::vector<PendingEntry>& pending_to_free) noexcept
        {
            size_t drop = 0;
            while(dp.cached_bytes > kMaxCachedBytes && drop < dp.pending.size())
            {
                auto& e = dp.pending[drop++];
                dp.cached_bytes -= e.bytes;
                pending_to_free.push_back(e);
            }
            if(drop > 0)
                dp.pending.erase(dp.pending.begin(),
                                 dp.pending.begin() + static_cast<std::ptrdiff_t>(drop));
        }

        std::mutex                          m_mutex;
        std::unordered_map<int, DevicePool> m_devices;
    };

    // Immortal singleton: avoids static destruction order fiasco with
    // thread_local CUB workspaces and avoids calling CUDA APIs inside Windows
    // DllMain during process teardown. Call trim_device_buffer_pool() to
    // explicitly release cached memory while the CUDA context is active.
    inline DeviceBufferPool& device_buffer_pool()
    {
        static DeviceBufferPool* pool = new DeviceBufferPool();
        return *pool;
    }

    // raw template kernels backing BufferLaunch (no lambda machinery)
    template <typename T>
    __global__ void buffer_fill_kernel(BufferView<T> dst, T value)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= (int)dst.size())
            return;
        dst[i] = value;
    }

    template <typename T>
    __global__ void buffer_copy_kernel(BufferView<T> dst, CBufferView<T> src)
    {
        int i = blockIdx.x * blockDim.x + threadIdx.x;
        if(i >= (int)dst.size())
            return;
        dst[i] = src[i];
    }
}  // namespace details

// Counts every change of the device memory a DeviceVar or DeviceVector holds:
// an allocation, a free and a move to another object. Work recorded with
// buffer pointers (a cached CUDA graph) stays valid while it is unchanged.
inline std::uint64_t device_allocation_epoch() noexcept
{
    return details::device_allocation_epoch.load(std::memory_order_relaxed);
}

// Releases all cached idle/pending buffers held by the current device's
// event-gated DeviceVector pool back to the CUDA runtime.
inline void trim_device_buffer_pool() noexcept
{
    details::device_buffer_pool().trim_current_device();
}

// A single element in device memory (replacement for muda::DeviceVar).
template <typename T>
class DeviceVar
{
  public:
    using value_type = T;
    DeviceVar()
    {
        CUDA_TOOL_CHECK(cudaMalloc(&m_data, sizeof(T)));
        details::bump_device_allocation_epoch();
    }
    explicit DeviceVar(const T& value)
        : DeviceVar()
    {
        copy_from(&value);
    }
    ~DeviceVar()
    {
        if(m_data)
        {
            cudaFree(m_data);
            details::bump_device_allocation_epoch();
        }
    }
    DeviceVar(DeviceVar&& o) noexcept
        : m_data(o.m_data)
    {
        o.m_data = nullptr;
        details::bump_device_allocation_epoch();
    }
    DeviceVar& operator=(DeviceVar&& o) noexcept
    {
        if(this != &o)
        {
            if(m_data)
                cudaFree(m_data);
            m_data   = o.m_data;
            o.m_data = nullptr;
            details::bump_device_allocation_epoch();
        }
        return *this;
    }
    DeviceVar(const DeviceVar&)            = delete;
    DeviceVar& operator=(const DeviceVar&) = delete;
    // value assignment uploads to device memory (muda parity)
    DeviceVar& operator=(const T& value)
    {
        copy_from(value);
        return *this;
    }

    T*       data() { return m_data; }
    const T* data() const { return m_data; }

    VarView<T>  view() { return VarView<T>{m_data}; }
    CVarView<T> cview() const { return CVarView<T>{m_data}; }
    Dense<T>    viewer() { return Dense<T>{m_data}; }
    CDense<T>   cviewer() const { return CDense<T>{m_data}; }
    operator VarView<T>() { return view(); }
    operator CVarView<T>() const { return cview(); }

    void copy_from(const T& value, cudaStream_t s = default_stream())
    {
        CUDA_TOOL_CHECK(cudaMemcpyAsync(m_data, &value, sizeof(T), cudaMemcpyHostToDevice, s));
    }
    void copy_from(const T* host, cudaStream_t s = default_stream())
    {
        CUDA_TOOL_CHECK(cudaMemcpyAsync(m_data, host, sizeof(T), cudaMemcpyHostToDevice, s));
    }
    void copy_from(const DeviceVar& o, cudaStream_t s = default_stream())
    {
        CUDA_TOOL_CHECK(cudaMemcpyAsync(m_data, o.m_data, sizeof(T), cudaMemcpyDeviceToDevice, s));
    }
    void copy_to(T& value, cudaStream_t s = default_stream()) const
    {
        CUDA_TOOL_CHECK(cudaMemcpyAsync(&value, m_data, sizeof(T), cudaMemcpyDeviceToHost, s));
    }
    void copy_to(T* host, cudaStream_t s = default_stream()) const
    {
        CUDA_TOOL_CHECK(cudaMemcpyAsync(host, m_data, sizeof(T), cudaMemcpyDeviceToHost, s));
    }

    void fill(const T& value, cudaStream_t s = default_stream())
    {
        copy_from(value, s);
    }

    // implicit host read-back (D2H copy + sync), mirroring cuda_tool::DeviceVar
    operator T() const
    {
        T v{};
        copy_to(v);
        CUDA_TOOL_CHECK(cudaStreamSynchronize(default_stream()));
        return v;
    }

  private:
    T* m_data = nullptr;
};

// A resizable device array (replacement for cuda_tool::DeviceBuffer / DeviceVector).
template <typename T>
class DeviceVector
{
  public:
    using value_type = T;
    DeviceVector()   = default;
    explicit DeviceVector(size_t n) { resize(n); }
    explicit DeviceVector(size_t n, const T& init) { resize(n, init); }
    explicit DeviceVector(std::initializer_list<T> il)
    {
        copy_from(il.begin(), il.size());
    }
    explicit DeviceVector(span<const T> host)
    {
        copy_from(host.data(), host.size());
    }

    ~DeviceVector() { release(); }
    DeviceVector(DeviceVector&& o) noexcept { move_from(std::move(o)); }
    DeviceVector& operator=(DeviceVector&& o) noexcept
    {
        if(this != &o)
        {
            release();
            move_from(std::move(o));
        }
        return *this;
    }
    DeviceVector(const DeviceVector& o) { copy_from(o); }
    DeviceVector& operator=(const DeviceVector& o)
    {
        if(this != &o)
            copy_from(o);
        return *this;
    }

    size_t   size() const { return m_size; }
    size_t   capacity() const { return m_capacity; }
    T*       data() { return m_data; }
    const T* data() const { return m_data; }

    void resize(size_t n, cudaStream_t s = default_stream())
    {
        size_t old = m_size;
        ensure_capacity_for_resize(n, true, s);
        // muda parity: value-initialize the newly expanded portion
        // (zero for trivially-constructible types, T::Zero() for Eigen matrices/
        // vectors whose default constructor leaves storage uninitialized, T{} otherwise)
        if(n > old)
        {
            if constexpr(std::is_trivially_constructible_v<T>)
            {
                CUDA_TOOL_CHECK(cudaMemsetAsync(m_data + old, 0, (n - old) * sizeof(T), s));
            }
            else if constexpr(details::has_static_zero<T>::value)
            {
                fill(subview(old, n - old), T{T::Zero()}, s);
            }
            else
            {
                static_assert(std::is_constructible_v<T>,
                              "T must be default-constructible for resize()");
                fill(subview(old, n - old), T{}, s);
            }
        }
        m_size = n;
    }
    void resize(size_t n, const T& init, cudaStream_t s = default_stream())
    {
        size_t old = m_size;
        ensure_capacity_for_resize(n, true, s);
        m_size = n;
        if(n > old)
            fill(subview(old, n - old), init, s);
    }

    // Resize regenerated output without preserving or initializing contents.
    // When growth is required, capacity is based on the latest requirement
    // rather than the previous allocation.
    void resize_discard(size_t n, cudaStream_t s = default_stream())
    {
        if(n > m_capacity)
            reallocate(amortized_capacity(n), false, s);
        m_size = n;
    }

    // Preserve the old logical range, but leave the newly exposed range
    // uninitialized. Use resize() when value-initialization is required.
    void resize_preserve(size_t n, cudaStream_t s = default_stream())
    {
        if(n > m_capacity)
            reallocate(amortized_capacity(n), true, s);
        m_size = n;
    }

    void reserve(size_t cap, cudaStream_t s = default_stream())
    {
        if(cap <= m_capacity)
            return;
        reallocate(cap, true, s);
    }

    // Reserve exact capacity for regenerated output without copying the old
    // logical range. The logical size is unchanged.
    void reserve_discard(size_t cap, cudaStream_t s = default_stream())
    {
        if(cap <= m_capacity)
            return;
        reallocate(cap, false, s);
    }

    void reserve_amortized(size_t required, cudaStream_t s = default_stream())
    {
        if(required <= m_capacity)
            return;
        reallocate(amortized_capacity(required), true, s);
    }

    void reserve_discard_amortized(size_t required, cudaStream_t s = default_stream())
    {
        if(required <= m_capacity)
            return;
        reallocate(amortized_capacity(required), false, s);
    }
    void clear() { m_size = 0; }
    // Release onto an explicit live stream owned by the caller.
    void release(cudaStream_t s)
    {
        if(m_data)
        {
            details::device_buffer_pool().deallocate(m_data, m_alloc_bytes, m_device, s);
            details::bump_device_allocation_epoch();
        }
        m_data        = nullptr;
        m_size        = 0;
        m_capacity    = 0;
        m_alloc_bytes = 0;
        m_device      = -1;
    }
    // Never cache raw cudaStream_t handles across calls: side streams may be
    // destroyed via cudaStreamDestroy before ~DeviceVector() runs, and passing
    // a freed CUstream_st* to the CUDA driver causes an access violation.
    void release() { release(default_stream()); }

    // views
    BufferView<T> view(size_t offset = 0, size_t count = ~0ull)
    {
        if(count == ~0ull)
            count = m_size - offset;
        return BufferView<T>{m_data, count, offset};
    }
    CBufferView<T> cview(size_t offset = 0, size_t count = ~0ull) const
    {
        if(count == ~0ull)
            count = m_size - offset;
        return CBufferView<T>{m_data, count, offset};
    }
    // const view() returns the read-only view (cuda_tool::DeviceBuffer parity;
    // used via std::as_const(buf).view())
    CBufferView<T> view(size_t offset = 0, size_t count = ~0ull) const
    {
        return cview(offset, count);
    }
    BufferView<T>  viewer() { return view(); }
    CBufferView<T> cviewer() const { return cview(); }
    operator BufferView<T>() { return view(); }
    operator CBufferView<T>() const { return cview(); }
    BufferView<T> subview(size_t offset, size_t count = ~0ull)
    {
        return view(offset, count);
    }

    // fill
    void fill(const T& value, cudaStream_t s = default_stream())
    {
        fill(view(), value, s);
    }
    void fill(BufferView<T> v, const T& value, cudaStream_t s = default_stream())
    {
        if(v.size() == 0)
            return;
        int n = (int)v.size();
        details::buffer_fill_kernel<<<(n + default_block_dim - 1) / default_block_dim, default_block_dim, 0, s>>>(
            v, value);
        CUDA_TOOL_CHECK(cudaGetLastError());
    }

    // copies
    void copy_from(const DeviceVector& o, cudaStream_t s = default_stream())
    {
        if(this == &o)
            return;
        ensure_capacity_for_resize(o.m_size, false, s);
        m_size = o.m_size;
        if(o.m_size)
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                m_data, o.m_data, m_size * sizeof(T), cudaMemcpyDeviceToDevice, s));
    }
    void copy_from(CBufferView<T> o, cudaStream_t s = default_stream())
    {
        ensure_capacity_for_resize(o.size(), false, s);
        m_size = o.size();
        if(o.size())
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                m_data, o.data(), o.size() * sizeof(T), cudaMemcpyDeviceToDevice, s));
    }
    void copy_from(BufferView<T> o, cudaStream_t s = default_stream())
    {
        copy_from(o.cview(), s);
    }
    void copy_from(const T* host, size_t n, cudaStream_t s = default_stream())
    {
        ensure_capacity_for_resize(n, false, s);
        m_size = n;
        if(n)
            CUDA_TOOL_CHECK(cudaMemcpyAsync(m_data, host, n * sizeof(T), cudaMemcpyHostToDevice, s));
    }
    void copy_from(span<const T> host, cudaStream_t s = default_stream())
    {
        copy_from(host.data(), host.size(), s);
    }

    void copy_to(T* host, cudaStream_t s = default_stream()) const
    {
        if(m_size)
        {
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                host, m_data, m_size * sizeof(T), cudaMemcpyDeviceToHost, s));
            CUDA_TOOL_CHECK(cudaStreamSynchronize(s));
        }
    }
    template <typename Alloc>
    void copy_to(std::vector<T, Alloc>& host, cudaStream_t s = default_stream()) const
    {
        host.resize(m_size);
        copy_to(host.data(), s);
    }

  private:
    void ensure_capacity_for_resize(size_t n, bool preserve, cudaStream_t s)
    {
        if(n <= m_capacity)
            return;
        // First allocation matches the requested size to avoid over-allocating
        // static buffers; subsequent growth amortizes reallocations geometrically.
        const size_t target = m_capacity == 0 ? n : amortized_capacity(n);
        reallocate(target, preserve, s);
    }

    static size_t amortized_capacity(size_t required)
    {
        if(required == 0)
            return 0;

        const size_t growth = std::max(required / 2, size_t{1});
        if(required > std::numeric_limits<size_t>::max() - growth)
            throw std::length_error{"DeviceVector capacity overflow"};
        return required + growth;
    }

    void reallocate(size_t capacity, bool preserve, cudaStream_t s)
    {
        if(capacity > std::numeric_limits<size_t>::max() / sizeof(T))
            throw std::length_error{"DeviceVector allocation size overflow"};

        T*     p           = nullptr;
        size_t alloc_bytes = 0;
        int    device      = -1;
        if(capacity > 0)
            p = static_cast<T*>(details::device_buffer_pool().allocate(
                capacity * sizeof(T), alloc_bytes, device));
        if(preserve && m_data && m_size)
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                p, m_data, m_size * sizeof(T), cudaMemcpyDeviceToDevice, s));
        if(m_data)
            details::device_buffer_pool().deallocate(m_data, m_alloc_bytes, m_device, s);
        m_data        = p;
        m_capacity    = capacity;
        m_alloc_bytes = alloc_bytes;
        m_device      = device;
        details::bump_device_allocation_epoch();
    }

    void move_from(DeviceVector&& o)
    {
        m_data          = o.m_data;
        m_size          = o.m_size;
        m_capacity      = o.m_capacity;
        m_alloc_bytes   = o.m_alloc_bytes;
        m_device        = o.m_device;
        o.m_data        = nullptr;
        o.m_size        = 0;
        o.m_capacity    = 0;
        o.m_alloc_bytes = 0;
        o.m_device      = -1;
        details::bump_device_allocation_epoch();
    }

    T*     m_data        = nullptr;
    size_t m_size        = 0;
    size_t m_capacity    = 0;
    size_t m_alloc_bytes = 0;
    int    m_device      = -1;
};

// muda used DeviceBuffer as a fixed-size array; map it to the same implementation.
template <typename T>
using DeviceBuffer = DeviceVector<T>;

// Page-locked host array for small device-to-host read-backs. A copy into it
// does not block the host (a copy into pageable memory waits for the stream),
// so several read-backs can be enqueued and then waited for with one stream
// synchronization before the host reads the elements.
template <typename T>
class PinnedHostBuffer
{
  public:
    PinnedHostBuffer() = default;
    ~PinnedHostBuffer() { release(); }
    PinnedHostBuffer(const PinnedHostBuffer&)            = delete;
    PinnedHostBuffer& operator=(const PinnedHostBuffer&) = delete;

    // Grows only; the contents are not preserved when the buffer grows.
    void resize_discard(size_t n)
    {
        if(n > m_capacity)
        {
            release();
            CUDA_TOOL_CHECK(cudaMallocHost(reinterpret_cast<void**>(&m_data),
                                           n * sizeof(T)));
            m_capacity = n;
        }
        m_size = n;
    }
    void release()
    {
        if(m_data)
            cudaFreeHost(m_data);
        m_data     = nullptr;
        m_size     = 0;
        m_capacity = 0;
    }

    size_t   size() const noexcept { return m_size; }
    T*       data() noexcept { return m_data; }
    const T* data() const noexcept { return m_data; }
    T&       operator[](size_t i) noexcept { return m_data[i]; }
    const T& operator[](size_t i) const noexcept { return m_data[i]; }

    // Enqueue the copy of `src` into elements [offset, offset + src.size())
    // on `s` without waiting for it.
    void copy_from(size_t offset, CBufferView<T> src, cudaStream_t s = default_stream())
    {
        if(offset + src.size() > m_size)
            throw std::length_error{"PinnedHostBuffer::copy_from: out of range"};
        if(src.size())
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                m_data + offset, src.data(), src.size() * sizeof(T), cudaMemcpyDeviceToHost, s));
    }
    // Enqueue the copy of `src` into the first src.size() elements.
    void copy_from(CBufferView<T> src, cudaStream_t s = default_stream())
    {
        copy_from(0, src, s);
    }

  private:
    T*     m_data     = nullptr;
    size_t m_size     = 0;
    size_t m_capacity = 0;
};

namespace details
{
    // -1: not decided yet (see mapped_readbacks()); 0: copy path; 1: mapped
    inline std::atomic<int> mapped_readbacks{-1};
}  // namespace details

// Whether a ReadbackBuffer may use mapped host memory: the current device
// can map page-locked host memory (cudaDevAttrCanMapHostMemory) into the
// unified address space (cudaDevAttrUnifiedAddressing). Decided once per
// process, at the first call.
inline bool mapped_readbacks()
{
    int mode = details::mapped_readbacks.load(std::memory_order_relaxed);
    if(mode < 0)
    {
        int device = 0, can_map = 0, unified = 0;
        CUDA_TOOL_CHECK(cudaGetDevice(&device));
        CUDA_TOOL_CHECK(cudaDeviceGetAttribute(&can_map, cudaDevAttrCanMapHostMemory, device));
        CUDA_TOOL_CHECK(cudaDeviceGetAttribute(&unified, cudaDevAttrUnifiedAddressing, device));
        mode = (can_map && unified) ? 1 : 0;
        details::mapped_readbacks.store(mode, std::memory_order_relaxed);
    }
    return mode == 1;
}

enum class ReadbackPath
{
    Auto,  // mapped host memory when mapped_readbacks(), else the copy path
    Copy   // always the copy path (tests compare it with the mapped one)
};

// Small values a kernel or a CUB call stores for the host: counts, a TOI, an
// energy total. The producer stores through device_data(); enqueue_copy(s)
// follows it on its stream s, and the host reads data() after synchronizing
// s. On the mapped path device_data() is the device address of page-locked
// host memory allocated with cudaHostAlloc(cudaHostAllocMapped) (cached, not
// write-combined, so host reads are fast): the producer's own stores land in
// host memory, so no copy follows the producer (a device-to-host copy after
// a kernel waits for the copy engine to take over from the kernel, a few
// microseconds on the critical path when the host leads). enqueue_copy() then
// enqueues nothing, and the stream synchronization makes the stores visible:
// the host never polls. On the copy path (a device without mapped host
// memory, or ReadbackPath::Copy) device_data() is
// device memory and enqueue_copy() enqueues the device-to-host copy into a
// page-locked host array, as PinnedHostBuffer::copy_from does. Both paths
// read back the bytes the producer stored.
//
// A host value goes into a read-back slot through store_value() (a
// host-to-device copy into mapped host memory would be undefined behaviour),
// and a device array through copy_from().
template <typename T>
class ReadbackBuffer
{
  public:
    explicit ReadbackBuffer(ReadbackPath path = ReadbackPath::Auto)
        : m_path(path)
    {
    }
    ~ReadbackBuffer() { release(); }
    ReadbackBuffer(const ReadbackBuffer&)            = delete;
    ReadbackBuffer& operator=(const ReadbackBuffer&) = delete;

    // Grows only; the contents are not preserved when the buffer grows.
    void resize_discard(size_t n)
    {
        if(n > m_capacity)
        {
            release();
            m_mapped = m_path == ReadbackPath::Auto && mapped_readbacks();
            if(m_mapped)
            {
                CUDA_TOOL_CHECK(cudaHostAlloc(reinterpret_cast<void**>(&m_host),
                                              n * sizeof(T),
                                              cudaHostAllocMapped));
                CUDA_TOOL_CHECK(cudaHostGetDevicePointer(
                    reinterpret_cast<void**>(&m_device), m_host, 0));
            }
            else
            {
                CUDA_TOOL_CHECK(cudaMallocHost(reinterpret_cast<void**>(&m_host),
                                               n * sizeof(T)));
                CUDA_TOOL_CHECK(cudaMalloc(reinterpret_cast<void**>(&m_device),
                                           n * sizeof(T)));
            }
            m_capacity = n;
            // work recorded with the device address must not outlive it
            details::bump_device_allocation_epoch();
        }
        m_size = n;
    }
    void release()
    {
        if(m_host)
        {
            cudaFreeHost(m_host);
            if(!m_mapped)
                cudaFree(m_device);
            details::bump_device_allocation_epoch();
        }
        m_host     = nullptr;
        m_device   = nullptr;
        m_size     = 0;
        m_capacity = 0;
    }

    bool   mapped() const noexcept { return m_mapped; }
    size_t size() const noexcept { return m_size; }
    // where the producer stores (device-accessible)
    T* device_data() noexcept { return m_device; }
    // the host values: valid after enqueue_copy(s) and a synchronization of s
    T*       data() noexcept { return m_host; }
    const T* data() const noexcept { return m_host; }
    T&       operator[](size_t i) noexcept { return m_host[i]; }
    const T& operator[](size_t i) const noexcept { return m_host[i]; }

    // Follows the producer on its stream `s`: the copy path enqueues the
    // device-to-host copy of every element, the mapped path nothing.
    void enqueue_copy(cudaStream_t s = default_stream())
    {
        if(!m_mapped && m_size)
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                m_host, m_device, m_size * sizeof(T), cudaMemcpyDeviceToHost, s));
    }
    // Instead of enqueue_copy(): enqueue the copy of `src` (device memory
    // another producer wrote) into the host elements [offset, offset +
    // src.size()) on `s`.
    void copy_from(size_t offset, CBufferView<T> src, cudaStream_t s = default_stream())
    {
        if(offset + src.size() > m_size)
            throw std::length_error{"ReadbackBuffer::copy_from: out of range"};
        if(src.size())
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                m_host + offset, src.data(), src.size() * sizeof(T), cudaMemcpyDeviceToHost, s));
    }

  private:
    ReadbackPath m_path;
    bool         m_mapped   = false;
    T*           m_host     = nullptr;
    T*           m_device   = nullptr;
    size_t       m_size     = 0;
    size_t       m_capacity = 0;
};

// Stores the host value `value` at `dst` on `s` without a kernel: `dst` is
// device memory or a ReadbackBuffer's device_data(), which may be mapped
// host memory. With mapped read-backs the copy's direction is inferred from
// the address (UVA): a host-to-device copy into host memory is undefined
// behaviour. A host destination is written before the call returns, so no
// work pending on `s` may still write it.
template <typename T>
void store_value(T* dst, const T& value, cudaStream_t s = default_stream())
{
    CUDA_TOOL_CHECK(cudaMemcpyAsync(
        dst, &value, sizeof(T), mapped_readbacks() ? cudaMemcpyDefault : cudaMemcpyHostToDevice, s));
}

// 2D / 3D dense buffers -----------------------------------------------------
template <typename T>
class DeviceBuffer2D
{
  public:
    DeviceBuffer2D() = default;
    DeviceBuffer2D(Extent2D e) { resize(e); }
    ~DeviceBuffer2D() { release(); }
    DeviceBuffer2D(DeviceBuffer2D&&)                 = default;
    DeviceBuffer2D& operator=(DeviceBuffer2D&&)      = default;
    DeviceBuffer2D(const DeviceBuffer2D&)            = delete;
    DeviceBuffer2D& operator=(const DeviceBuffer2D&) = delete;

    void resize(Extent2D e, cudaStream_t s = default_stream())
    {
        m_extent = e;
        m_buf.resize(e.count(), s);
    }
    void clear()
    {
        m_buf.clear();
        m_extent = Extent2D{};
    }
    void release()
    {
        m_buf.release();
        m_extent = Extent2D{};
    }
    void fill(const T& v, cudaStream_t s = default_stream())
    {
        m_buf.fill(v, s);
    }
    Extent2D extent() const { return m_extent; }
    T*       data() { return m_buf.data(); }
    const T* data() const { return m_buf.data(); }

    Buffer2DView<T>  view() { return Buffer2DView<T>{m_buf.data(), m_extent}; }
    CBuffer2DView<T> cview() const
    {
        return CBuffer2DView<T>{m_buf.data(), m_extent};
    }
    Dense2D<T>  viewer() { return view().viewer(); }
    CDense2D<T> cviewer() const { return cview().cviewer(); }
    operator Buffer2DView<T>() { return view(); }
    operator CBuffer2DView<T>() const { return cview(); }

  private:
    DeviceVector<T> m_buf;
    Extent2D        m_extent;
};

// Stream-ordered buffer operations (replacement for muda::BufferLaunch).
// All device work is done by the raw template kernels above / cudaMemcpyAsync.
class BufferLaunch
{
  public:
    explicit BufferLaunch(cudaStream_t s = default_stream())
        : m_stream(s)
    {
    }

    // fill
    template <typename T>
    BufferLaunch& fill(BufferView<T> dst, const T& value)
    {
        if(dst.size())
        {
            details::buffer_fill_kernel<<<grid_dim_for((int)dst.size()), default_block_dim, 0, m_stream>>>(
                dst, value);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
        return *this;
    }
    template <typename T>
    BufferLaunch& fill(VarView<T> dst, const T& value)
    {
        CUDA_TOOL_CHECK(cudaMemcpyAsync(
            dst.data(), &value, sizeof(T), cudaMemcpyHostToDevice, m_stream));
        return *this;
    }
    template <typename T>
    BufferLaunch& fill(Buffer2DView<T> dst, const T& value)
    {
        return fill(BufferView<T>{dst.data(), dst.extent().count()}, value);
    }

    // device-to-device copy (same size)
    template <typename T>
    BufferLaunch& copy(BufferView<T> dst, CBufferView<T> src)
    {
        if(dst.size() != src.size())
            throw std::runtime_error{"BufferLaunch::copy size mismatch"};
        if(dst.size())
        {
            details::buffer_copy_kernel<<<grid_dim_for((int)dst.size()), default_block_dim, 0, m_stream>>>(
                dst, src);
            CUDA_TOOL_CHECK(cudaGetLastError());
        }
        return *this;
    }
    template <typename T>
    BufferLaunch& copy(VarView<T> dst, CVarView<T> src)
    {
        CUDA_TOOL_CHECK(cudaMemcpyAsync(
            dst.data(), src.data(), sizeof(T), cudaMemcpyDeviceToDevice, m_stream));
        return *this;
    }
    // upload (host -> device)
    template <typename T>
    BufferLaunch& copy(BufferView<T> dst, const T* src)
    {
        if(dst.size())
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                dst.data(), src, dst.size() * sizeof(T), cudaMemcpyHostToDevice, m_stream));
        return *this;
    }
    // download (device -> host)
    template <typename T>
    BufferLaunch& copy(T* dst, CBufferView<T> src)
    {
        if(src.size())
            CUDA_TOOL_CHECK(cudaMemcpyAsync(
                dst, src.data(), src.size() * sizeof(T), cudaMemcpyDeviceToHost, m_stream));
        return *this;
    }

    // container size management (forwarded to the owning buffer)
    template <typename T>
    BufferLaunch& resize(DeviceVector<T>& buf, size_t n)
    {
        buf.resize(n, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& resize(DeviceVector<T>& buf, size_t n, const T& val)
    {
        buf.resize(n, val, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& resize_discard(DeviceVector<T>& buf, size_t n)
    {
        buf.resize_discard(n, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& resize_preserve(DeviceVector<T>& buf, size_t n)
    {
        buf.resize_preserve(n, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& resize(DeviceBuffer2D<T>& buf, Extent2D e)
    {
        buf.resize(e, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& reserve(DeviceVector<T>& buf, size_t cap)
    {
        buf.reserve(cap, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& reserve_discard(DeviceVector<T>& buf, size_t cap)
    {
        buf.reserve_discard(cap, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& reserve_amortized(DeviceVector<T>& buf, size_t required)
    {
        buf.reserve_amortized(required, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& reserve_discard_amortized(DeviceVector<T>& buf, size_t required)
    {
        buf.reserve_discard_amortized(required, m_stream);
        return *this;
    }
    template <typename T>
    BufferLaunch& clear(DeviceVector<T>& buf)
    {
        buf.clear();
        return *this;
    }

    BufferLaunch& wait()
    {
        CUDA_TOOL_CHECK(cudaStreamSynchronize(m_stream));
        return *this;
    }

  private:
    static int grid_dim_for(int n)
    {
        return (n + default_block_dim - 1) / default_block_dim;
    }
    cudaStream_t m_stream;
};

}  // namespace uipc::backend::cuda_tool
