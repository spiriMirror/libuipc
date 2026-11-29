#pragma once
#include <pybind11/pybind11.h>

#if PYBIND11_VERSION_HEX == 0x030100F0  // pybind11 3.1.0
namespace pyuipc
{
struct KeepAliveOnReturn : pybind11::keep_alive<0, 1>
{
};
}  // namespace pyuipc

namespace pybind11::detail
{
template <>
struct process_attribute<pyuipc::KeepAliveOnReturn>
    : process_attribute<keep_alive<0, 1>>
{
    static void postcall(function_call& call, handle result)
    {
        // Skip the failed-overload sentinel before treating the result as a PyObject.
        // See https://github.com/pybind/pybind11/pull/6183.
        if(result && result.ptr() != PYBIND11_TRY_NEXT_OVERLOAD)
            process_attribute<keep_alive<0, 1>>::postcall(call, result);
    }
};
}  // namespace pybind11::detail
#else
namespace pyuipc
{
using KeepAliveOnReturn = pybind11::keep_alive<0, 1>;
}
#endif
