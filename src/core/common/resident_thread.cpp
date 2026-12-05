#include <uipc/common/resident_thread.h>
#include <uipc/common/log.h>
#include <exception>
#include <thread>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <functional>
#include <atomic>

namespace uipc
{
class ResidentThread::Impl
{
    struct State
    {
        std::function<void()>   waiting_task;
        mutable std::mutex      mtx;
        std::condition_variable cv;
        bool                    stop_flag = false;
        std::atomic_bool        done{true};
    };

  public:
    Impl()
        : state(std::make_shared<State>())
    {
        auto s = state;
        worker = std::thread([s] { run(s); });
    }

    ~Impl()
    {
        {
            std::unique_lock<std::mutex> lock(state->mtx);
            state->stop_flag = true;
            state->cv.notify_all();
        }
        if(worker.joinable())
        {
            if(worker.get_id() == std::this_thread::get_id())
                worker.detach();
            else
                worker.join();
        }
    }

    bool post(std::function<void()> task)
    {
        std::unique_lock<std::mutex> lock(state->mtx);
        if(state->waiting_task)
            return false;
        if(task)
        {
            state->waiting_task = std::move(task);
            state->done.store(false, std::memory_order_release);
            state->cv.notify_one();
        }
        return true;
    }

    std::size_t hash() const
    {
        return std::hash<std::thread::id>()(worker.get_id());
    }

    bool is_ready() const
    {
        return state->done.load(std::memory_order_acquire);
    }

  private:
    static void run(const std::shared_ptr<State>& s)
    {
        while(true)
        {
            std::function<void()> local;
            {
                std::unique_lock<std::mutex> lock(s->mtx);
                if(!s->waiting_task)
                {
                    s->done.store(true, std::memory_order_release);
                    s->cv.wait(lock,
                               [&s] {
                                   return s->waiting_task != nullptr || s->stop_flag;
                               });
                    if(s->stop_flag && s->waiting_task == nullptr)
                        break;
                }
                local           = std::move(s->waiting_task);
                s->waiting_task = nullptr;
                s->done.store(false, std::memory_order_release);
            }

            if(local)
            {
                try
                {
                    local();
                }
                catch(const std::exception& e)
                {
                    logger::error("Exception in ResidentThread: {}", e.what());
                }
                catch(...)
                {
                    logger::error("Unknown exception in ResidentThread");
                }
            }
        }
    }

    std::shared_ptr<State> state;
    std::thread            worker;
};

ResidentThread::ResidentThread()
    : m_impl(uipc::make_shared<Impl>())
{
}

SizeT ResidentThread::hash() const
{
    return m_impl->hash();
}

bool ResidentThread::post(std::function<void()> task)
{
    return m_impl->post(task);
}

bool ResidentThread::is_ready() const
{
    return m_impl->is_ready();
}

ResidentThread::~ResidentThread() {}
}  // namespace uipc