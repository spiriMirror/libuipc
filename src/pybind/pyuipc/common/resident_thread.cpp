#include <pyuipc/common/resident_thread.h>
#include <uipc/common/resident_thread.h>

#include <thread>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <functional>
#include <atomic>

namespace pyuipc
{
using namespace uipc;

namespace
{
    struct ResidentThreadDeleter
    {
        void operator()(ResidentThread* p) const noexcept
        {
            if(!p)
                return;
            if(Py_IsInitialized() && PyGILState_Check())
            {
                py::gil_scoped_release release;
                delete p;
            }
            else
            {
                delete p;
            }
        }
    };
}  // namespace

PyResidentThread::PyResidentThread(py::module& m)
{
    auto class_ResidentThread =
        py::class_<ResidentThread, std::unique_ptr<ResidentThread, ResidentThreadDeleter>>(
            m, "ResidentThread", R"(Resident thread for executing Python callables in a separate thread.)");
    class_ResidentThread.def(py::init<>(), R"(Create a new resident thread.)");
    class_ResidentThread.def(
        "post",
        [](ResidentThread& self, py::function func)
        {
            // func must be a callable object with no arguments
            PYUIPC_ASSERT(py::isinstance<py::function>(func), "func must be a callable object");
            auto safe_func =
                std::shared_ptr<py::function>(new py::function(std::move(func)),
                                              [](py::function* p)
                                              {
                                                  if(Py_IsInitialized())
                                                  {
                                                      py::gil_scoped_acquire acquire;
                                                      delete p;
                                                  }
                                              });
            return self.post(
                [safe_func = std::move(safe_func)]()
                {
                    py::gil_scoped_acquire acquire;
                    try
                    {
                        (*safe_func)();
                    }
                    catch(const std::exception& e)
                    {
                        logger::error("Exception in ResidentThread: {}", e.what());
                    }
                });
        },
        py::arg("func"),
        R"(Post a callable to be executed in the resident thread.
Args:
    func: Python callable object (function) with no arguments to execute.
Returns:
    bool: True if the function was successfully posted.)");
    class_ResidentThread.def("is_ready",
                             &ResidentThread::is_ready,
                             R"(Check if the resident thread is ready to accept new tasks.
Returns:
    bool: True if the thread is ready, False otherwise.)");
}
}  // namespace pyuipc
