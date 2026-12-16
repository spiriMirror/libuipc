#pragma once
#include <uipc/constitution/finite_element_constitution.h>
#include <uipc/constitution/elastic_moduli.h>
#include <uipc/common/unit.h>

namespace uipc::constitution
{
/// Tensile stiffness (cubic energy term) = base stretch stiffness * strain_rate.
/// This allows softer compression while resisting stretch, helping reduce
/// membrane locking. The default strain_rate is 100.
class UIPC_CONSTITUTION_API StrainLimitingBaraffWitkinShell : public FiniteElementConstitution
{
    using Base = FiniteElementConstitution;

  public:
    StrainLimitingBaraffWitkinShell(const Json& config = default_config()) noexcept;

    /// Set independent stretch along rest-frame axes a=(1,0) and b=(0,1), plus shear.
    /// Each stretch coefficient is E*(2r)/(1-nu^2). The Poisson inputs tune
    /// stiffness without coupling the two normal strains.
    /// @param strain_rate Tensile stiffness (cubic energy term) = base stretch stiffness
    ///        * strain_rate (default 100). Softer compression helps reduce membrane locking.
    void apply_to(geometry::SimplicialComplex& sc,
                  const ElasticModuli2D&       stretch_a_moduli,
                  const ElasticModuli2D&       stretch_b_moduli,
                  const ElasticModuli2D&       shear_moduli,
                  Float                        mass_density = 2e2,
                  Float                        thickness    = 0.001_m,
                  Float                        strain_rate  = 100.0) const;

    /// Set stretch and shear separately. Stretch uses twice the one-sided
    /// collision offset r. Shear is an independently calibrated 2D coefficient.
    /// Both stretch directions share one coefficient. Reapplication clears any
    /// independent b-direction override previously set by the overload above.
    /// @param strain_rate Tensile stiffness (cubic energy term) = base stretch stiffness
    ///        * strain_rate (default 100). Softer compression helps reduce membrane locking.
    void apply_to(geometry::SimplicialComplex& sc,
                  const ElasticModuli2D&       stretch_moduli,
                  const ElasticModuli2D&       shear_moduli,
                  Float                        mass_density = 2e2,
                  Float                        thickness    = 0.001_m,
                  Float                        strain_rate  = 100.0) const;

    /// Use one moduli pair for stretch and shear.
    /// @param strain_rate Tensile stiffness (cubic energy term) = base stretch stiffness
    ///        * strain_rate (default 100). Softer compression helps reduce membrane locking.
    void apply_to(geometry::SimplicialComplex& sc,
                  const ElasticModuli2D& moduli = ElasticModuli2D::youngs_poisson(1.0_MPa, 0.49),
                  Float mass_density = 2e2,
                  Float thickness    = 0.001_m,
                  Float strain_rate  = 100.0) const
    {
        apply_to(sc, moduli, moduli, mass_density, thickness, strain_rate);
    }

    static Json default_config() noexcept;

  protected:
    virtual U64 get_uid() const noexcept override;

  private:
    Json m_config;
};
}  // namespace uipc::constitution
