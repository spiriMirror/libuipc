#include <pyuipc/backend/buffer.h>
#include <uipc/backend/buffer.h>
#include <uipc/common/log.h>

namespace pyuipc::backend
{
using namespace uipc::backend;
PyBuffer::PyBuffer(py::module& m)
{
    // allow add attributes to this class
    auto class_Buffer = py::class_<Buffer>(m, "Buffer", py::dynamic_attr());

    class_Buffer.def(
        py::init(
            [](py::function resize_func, py::function get_buffer_view_func)
            {
                auto make_gil_safe = [](py::function f)
                {
                    return std::shared_ptr<py::function>(new py::function(std::move(f)),
                                                         [](py::function* p)
                                                         {
                                                             if(Py_IsInitialized())
                                                             {
                                                                 py::gil_scoped_acquire acquire;
                                                                 delete p;
                                                             }
                                                         });
                };
                auto safe_resize = make_gil_safe(std::move(resize_func));
                auto safe_view = make_gil_safe(std::move(get_buffer_view_func));
                return Buffer{[safe_resize = std::move(safe_resize)](SizeT size)
                              {
                                  py::gil_scoped_acquire acquire;
                                  try
                                  {
                                      (*safe_resize)(size);
                                  }
                                  catch(const std::exception& e)
                                  {
                                      logger::error(PYUIPC_MSG("Error in resize_func: {}",
                                                               e.what()));
                                  }
                              },
                              [safe_view = std::move(safe_view)]() -> BufferView
                              {
                                  py::gil_scoped_acquire acquire;
                                  BufferView             bv;
                                  try
                                  {
                                      bv = py::cast<BufferView>((*safe_view)());
                                  }
                                  catch(const std::exception& e)
                                  {
                                      logger::error(PYUIPC_MSG("Error in get_buffer_view_func: {}",
                                                               e.what()));
                                  }
                                  return bv;
                              }};
            }),
        py::arg("resize_func"),
        py::arg("get_buffer_view_func"),
        R"(Constructs a Buffer object with provided resize and get_buffer_view functions.
Args:
    resize_func f:(int)->None: Function to resize the buffer.
    get_buffer_view_func f:()->BufferView: Function to retrieve the buffer view.)");

    class_Buffer.def("resize",
                     &Buffer::resize,
                     py::arg("size"),
                     R"(Resize the buffer.
Args:
    size: New size in elements.)");
    class_Buffer.def("view",
                     &Buffer::view,
                     R"(Get a view of the buffer.
Returns:
    BufferView: View of the buffer.)");
}
}  // namespace pyuipc::backend