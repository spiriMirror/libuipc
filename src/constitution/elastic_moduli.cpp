#include <uipc/constitution/elastic_moduli.h>
#include <uipc/constitution/conversion.h>
#include <uipc/common/exception.h>
#include <uipc/common/log.h>
#include <cmath>

namespace uipc::constitution
{
ElasticModuli ElasticModuli::lame(Float lambda, Float mu) noexcept
{
    return ElasticModuli{lambda, mu};
}

ElasticModuli ElasticModuli::youngs_shear(Float E, Float G)
{
    UIPC_ASSERT_THROW(std::isfinite(E) && E > 0 && std::isfinite(G) && G > 0 && E / G < 3,
                      "3D Young's and shear moduli require finite positive E, G and E/G < 3; got E={}, G={}",
                      E,
                      G);
    Float lambda, mu;
    Float poisson;
    EG_to_lame(E, G, lambda, mu, poisson);
    UIPC_ASSERT_THROW(std::isfinite(lambda), "3D Lame modulus overflows for E={}, G={}", E, G);
    return ElasticModuli{lambda, mu};
}

ElasticModuli ElasticModuli::youngs_poisson(Float E, Float nu)
{
    UIPC_ASSERT_THROW(std::isfinite(E) && E >= 0 && nu > -1 && nu < 0.5,
                      "3D Young's modulus must be finite and nonnegative and Poisson's ratio must be in (-1, 0.5); got E={}, nu={}",
                      E,
                      nu);
    Float lambda, mu;
    EP_to_lame(E, nu, lambda, mu);
    UIPC_ASSERT_THROW(std::isfinite(lambda) && std::isfinite(mu),
                      "3D Lame moduli overflow for E={}, nu={}",
                      E,
                      nu);
    return ElasticModuli{lambda, mu};
}

ElasticModuli::ElasticModuli(Float lambda, Float mu) noexcept
    : m_lambda(lambda)
    , m_mu(mu)
{
}

ElasticModuli2D ElasticModuli2D::lame(Float lambda, Float mu) noexcept
{
    return ElasticModuli2D{lambda, mu};
}

ElasticModuli2D ElasticModuli2D::youngs_shear(Float E, Float G)
{
    UIPC_ASSERT_THROW(std::isfinite(E) && E > 0 && std::isfinite(G) && G > 0 && E / G < 4,
                      "2D Young's and shear moduli require finite positive E, G and E/G < 4; got E={}, G={}",
                      E,
                      G);
    Float lambda, mu;
    Float poisson;
    EG_to_lame_2D(E, G, lambda, mu, poisson);
    UIPC_ASSERT_THROW(std::isfinite(lambda), "2D Lame modulus overflows for E={}, G={}", E, G);
    return ElasticModuli2D{lambda, mu};
}

ElasticModuli2D ElasticModuli2D::youngs_poisson(Float E, Float nu)
{
    UIPC_ASSERT_THROW(std::isfinite(E) && E >= 0 && nu > -1 && nu < 1,
                      "2D Young's modulus must be finite and nonnegative and Poisson's ratio must be in (-1, 1); got E={}, nu={}",
                      E,
                      nu);
    Float lambda, mu;
    EP_to_lame_2D(E, nu, lambda, mu);
    UIPC_ASSERT_THROW(std::isfinite(lambda) && std::isfinite(mu),
                      "2D Lame moduli overflow for E={}, nu={}",
                      E,
                      nu);
    return ElasticModuli2D{lambda, mu};
}

ElasticModuli2D::ElasticModuli2D(Float lambda, Float mu) noexcept
    : m_lambda(lambda)
    , m_mu(mu)
{
}
}  // namespace uipc::constitution
