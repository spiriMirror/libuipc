#pragma once
#include <finite_element/constitutions/discrete_shell_bending_function.h>
#include <finite_element/constitutions/shell_parameter_derivatives.h>

namespace uipc::backend::cuda::bending_diff
{
// The native hinge energy is kappa * (3 L^2 / A) * (theta - theta0)^2.
// A is the sum of the two reference triangle areas. Its outer weight is one.
inline UIPC_GENERIC Vector12 rest_gradient_column(const Vector12& x,
                                                  const Vector12& rest,
                                                  Float           kappa,
                                                  int             column)
{
    Float L, h, theta0, weight, theta;
    detail::compute_discrete_shell_bending_reference(L,
                                                     h,
                                                     theta0,
                                                     weight,
                                                     rest.segment<3>(0),
                                                     rest.segment<3>(3),
                                                     rest.segment<3>(6),
                                                     rest.segment<3>(9));
    dihedral_angle<Float>(
        x.segment<3>(0), x.segment<3>(3), x.segment<3>(6), x.segment<3>(9), theta);
    Vector12 dtheta, dtheta0;
    dihedral_angle_gradient<Float>(
        x.segment<3>(0), x.segment<3>(3), x.segment<3>(6), x.segment<3>(9), dtheta);
    dihedral_angle_gradient<Float>(
        rest.segment<3>(0), rest.segment<3>(3), rest.segment<3>(6), rest.segment<3>(9), dtheta0);
    Vector9 first, second;
    first << rest.segment<3>(0), rest.segment<3>(3), rest.segment<3>(6);
    second << rest.segment<3>(9), rest.segment<3>(6), rest.segment<3>(3);
    const Vector9 da = shell_diff::area_gradient(first);
    const Vector9 db = shell_diff::area_gradient(second);
    Vector12      darea;
    darea << da.segment<3>(0), da.segment<3>(3) + db.segment<3>(6),
        da.segment<3>(6) + db.segment<3>(3), db.segment<3>(0);
    const Vector3 edge    = rest.segment<3>(6) - rest.segment<3>(3);
    const Float   dlength = column / 3 == 1 ? -edge(column % 3) / L :
                            column / 3 == 2 ? edge(column % 3) / L :
                                              Float{0};
    const Float   area    = 3 * L * h;
    const Float   metric  = L / h;
    const Float   dmetric = metric * (2 * dlength / L - darea(column) / area);
    return 2 * kappa * ((theta - theta0) * dmetric - metric * dtheta0(column)) * dtheta;
}
}  // namespace uipc::backend::cuda::bending_diff
