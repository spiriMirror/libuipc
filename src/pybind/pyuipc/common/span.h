#pragma once
#include <pyuipc/pyuipc.h>

namespace pyuipc
{
template <typename T>
auto def_span(py::handle& h, const char* name)
{
    auto class_Span =
        py::class_<span<T>>(h, name, R"(Span class for viewing contiguous sequences of data.)");
    class_Span.def("__len__",
                   &span<T>::size,
                   R"(Get the size of the span.
Returns:
    int: Number of elements.)");
    class_Span.def(
        "__getitem__",
        [](span<T>& s, py::ssize_t i)
        {
            if(i < 0)
                i += static_cast<py::ssize_t>(s.size());
            if(i < 0 || static_cast<size_t>(i) >= s.size())
                throw py::index_error();
            return s[static_cast<size_t>(i)];
        },
        py::arg("index"),
        R"(Get an element by index.
Args:
    index: Element index.
Returns:
    Element value.)");
    class_Span.def(
        "__iter__",
        [](span<T>& s) { return py::make_iterator(s.begin(), s.end()); },
        KeepAliveOnReturn(),
        R"(Create an iterator over the span.
Returns:
    iterator: Iterator over span elements.)");
    if constexpr(!std::is_const_v<T>)
    {
        class_Span.def(
            "__setitem__",
            [](span<T>& s, py::ssize_t i, T v)
            {
                if(i < 0)
                    i += static_cast<py::ssize_t>(s.size());
                if(i < 0 || static_cast<size_t>(i) >= s.size())
                    throw py::index_error();
                s[static_cast<size_t>(i)] = v;
            },
            py::arg("index"),
            py::arg("value"),
            R"(Set an element by index.
Args:
    index: Element index.
    value: Value to set.)");
    }
    return class_Span;
}
}  // namespace pyuipc