#pragma once
#include <pyuipc/pyuipc.h>

namespace pyuipc::geometry
{
void sync_surface_views();

class PyAttributeSlot
{
  public:
    PyAttributeSlot(py::module& m);
};
}  // namespace pyuipc::geometry
