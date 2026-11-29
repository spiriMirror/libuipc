#pragma once
#include <pyuipc/pyuipc.h>

namespace pyuipc::backend
{
class PyBufferView
{
  public:
    PyBufferView(py::module& m);
};
}  // namespace pyuipc::backend
