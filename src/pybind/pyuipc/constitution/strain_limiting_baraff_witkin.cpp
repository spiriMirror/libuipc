#include <pyuipc/constitution/strain_limiting_baraff_witkin.h>
#include <uipc/constitution/strain_limiting_baraff_witkin.h>

namespace pyuipc::constitution
{
using namespace uipc::constitution;
using namespace uipc::geometry;
PyStrainLimitingBaraffWitkinShell::PyStrainLimitingBaraffWitkinShell(py::module& m)
{
    auto class_StrainLimitingBaraffWitkinShell =
        py::class_<StrainLimitingBaraffWitkinShell, FiniteElementConstitution>(
            m,
            "StrainLimitingBaraffWitkinShell",
            R"(Baraff-Witkin cloth with optional stiffening in tension.

Extra cubic penalty coefficient = base stretch stiffness * strain_rate.
Increasing the base stiffness also increases the penalty in tension. If the base
stiffness already matches the material, pass strain_rate=0.0. The default is 100.
Compression, shear and bending receive no extra penalty.)");

    class_StrainLimitingBaraffWitkinShell.def(
        py::init<const Json&>(),
        py::arg("config") = StrainLimitingBaraffWitkinShell::default_config(),
        R"(Create a StrainLimitingBaraffWitkinShell constitution.
Args:
    config: Configuration dictionary (optional, uses default if not provided).)");

    class_StrainLimitingBaraffWitkinShell.def_static("default_config",
                                                     &StrainLimitingBaraffWitkinShell::default_config,
                                                     R"(Get the default StrainLimitingBaraffWitkinShell configuration.
Returns:
    dict: Default configuration dictionary.)");

    class_StrainLimitingBaraffWitkinShell.def(
        "apply_to",
        [](StrainLimitingBaraffWitkinShell& self,
           SimplicialComplex&               sc,
           const ElasticModuli2D&           stretch_a_moduli,
           const ElasticModuli2D&           stretch_b_moduli,
           const ElasticModuli2D&           shear_moduli,
           Float                            mass_density,
           Float                            thickness,
           Float                            strain_rate)
        {
            self.apply_to(sc, stretch_a_moduli, stretch_b_moduli, shear_moduli, mass_density, thickness, strain_rate);
        },
        py::arg("sc"),
        py::kw_only(),
        py::arg("stretch_a_moduli"),
        py::arg("stretch_b_moduli"),
        py::arg("shear_moduli"),
        py::arg("mass_density") = 2.0e2,
        py::arg("thickness")    = 0.001_m,
        py::arg("strain_rate")  = 100.0,
        R"(Apply independent a-direction, b-direction and shear material parameters.

Extra cubic penalty coefficient = base stretch stiffness * strain_rate.
If the base stiffness already matches the material, pass strain_rate=0.0.
Omitting it selects 100.

Directions a=(1,0), b=(0,1) are fixed in each triangle's existing rest frame.
Ka=Ea*(2*r)/(1-nua^2), Kb=Eb*(2*r)/(1-nub^2); shear uses mu without an
extra thickness factor. The Poisson inputs parameterize coefficients only:
there is no normal-strain coupling or physical transverse Poisson response.
All three moduli arguments are required and keyword-only.

Args:
    sc: SimplicialComplex to apply to.
    stretch_a_moduli: ElasticModuli2D for stretch along rest-frame a.
    stretch_b_moduli: ElasticModuli2D for stretch along rest-frame b.
    shear_moduli: ElasticModuli2D for the independent shear coefficient.
    mass_density: Mass density (default: 200.0).
    thickness: One-sided collision offset r in meters (default: 0.001; full thickness 2r).
    strain_rate: Dimensionless multiplier for the extra penalty in tension.
        Use 0.0 to keep only the base stretch response. Compression is unchanged.)");

    class_StrainLimitingBaraffWitkinShell.def(
        "apply_to",
        [](StrainLimitingBaraffWitkinShell& self,
           SimplicialComplex&               sc,
           const ElasticModuli2D&           stretch_moduli,
           const ElasticModuli2D&           shear_moduli,
           Float                            mass_density,
           Float                            thickness,
           Float                            strain_rate)
        {
            self.apply_to(sc, stretch_moduli, shear_moduli, mass_density, thickness, strain_rate);
        },
        py::arg("sc"),
        py::arg("stretch_moduli"),
        py::arg("shear_moduli"),
        py::arg("mass_density") = 2.0e2,
        py::arg("thickness")    = 0.001_m,
        py::arg("strain_rate")  = 100.0,
        R"(Set stretch and shear independently.

Extra cubic penalty coefficient = base stretch stiffness * strain_rate.
If the base stiffness already matches the material, pass strain_rate=0.0.
Omitting it selects 100.

Both stretch directions share one coefficient. Calling this overload clears
any independent b-direction coefficient previously set on this geometry.

Cloth stiffness convention: stretch = E_stretch*(2*r)/(1-nu_stretch^2),
shear = E_shear/(2*(1+nu_shear)) (thickness-independent); the backend
membrane measure is the triangle area. The stored thickness r is the
one-sided collision offset.

Args:
    sc: SimplicialComplex to apply to.
    stretch_moduli: ElasticModuli2D for base stretch, e.g. ElasticModuli2D.youngs_poisson(1e6, 0.49).
    shear_moduli: ElasticModuli2D for the shear mode (typically much softer, e.g. 1/100 of stretch).
    mass_density: Mass density (default: 200.0).
    thickness: One-sided shell thickness radius r in meters (default: 0.001 m; full material thickness is 2r).
    strain_rate: Dimensionless multiplier for the extra penalty in tension.
        Use 0.0 to keep only the base stretch response. Compression is unchanged.)");

    class_StrainLimitingBaraffWitkinShell.def(
        "apply_to",
        [](StrainLimitingBaraffWitkinShell& self,
           SimplicialComplex&               sc,
           const ElasticModuli2D&           moduli,
           Float                            mass_density,
           Float                            thickness,
           Float                            strain_rate)
        { self.apply_to(sc, moduli, mass_density, thickness, strain_rate); },
        py::arg("sc"),
        py::arg("moduli") = ElasticModuli2D::youngs_poisson(1.0_MPa, 0.49),
        py::arg("mass_density") = 2.0e2,
        py::arg("thickness")    = 0.001_m,
        py::arg("strain_rate")  = 100.0,
        R"(Use one moduli pair for stretch and shear.

Extra cubic penalty coefficient = base stretch stiffness * strain_rate.
If the base stiffness already matches the material, pass strain_rate=0.0.
Omitting it selects 100.

Args:
    sc: SimplicialComplex to apply to.
    moduli: ElasticModuli2D (default: Young's modulus 1.0 MPa, Poisson's ratio 0.49).
    mass_density: Mass density (default: 200.0).
    thickness: One-sided shell thickness radius r in meters (default: 0.001 m; full material thickness is 2r).
    strain_rate: Dimensionless multiplier for the extra penalty in tension.
        Use 0.0 to keep only the base stretch response. Compression is unchanged.)");
}
}  // namespace pyuipc::constitution
