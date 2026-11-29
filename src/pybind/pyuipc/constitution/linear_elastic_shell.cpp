#include <pyuipc/constitution/linear_elastic_shell.h>
#include <uipc/constitution/linear_elastic_shell.h>

namespace pyuipc::constitution
{
PyLinearElasticShell::PyLinearElasticShell(py::module& m)
{
    using namespace uipc::constitution;
    py::class_<LinearElasticShell, NeoHookeanShell>(
        m,
        "LinearElasticShell",
        "Small-strain isotropic membrane; not finite-rotation invariant. "
        "apply_to uses ElasticModuli2D, density and one-sided thickness radius.")
        .def(py::init<const Json&>(),
             py::arg("config") = LinearElasticShell::default_config());
}
}  // namespace pyuipc::constitution
