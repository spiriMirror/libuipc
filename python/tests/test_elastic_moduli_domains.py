import pytest

from uipc import Exception as UIPCException
from uipc.constitution import ElasticModuli, ElasticModuli2D


@pytest.mark.parametrize("kind,nu,expected_lambda,expected_mu", [
    (ElasticModuli, -0.5, -500.0, 1000.0),
    (ElasticModuli2D, 0.5, 2000.0 / 3.0, 1000.0 / 3.0),
])
def test_admissible_poisson_ratio(kind, nu, expected_lambda, expected_mu):
    material = kind.youngs_poisson(1000., nu)
    assert material.lambda_() == pytest.approx(expected_lambda)
    assert material.mu() == pytest.approx(expected_mu)


@pytest.mark.parametrize("kind,nu", [
    (ElasticModuli, -1.), (ElasticModuli, 0.5), (ElasticModuli, 0.6),
    (ElasticModuli, float("nan")), (ElasticModuli2D, 1.), (ElasticModuli2D, -1.1),
    (ElasticModuli2D, float("nan")),
])
def test_invalid_poisson_ratio(kind, nu):
    with pytest.raises(UIPCException, match="Poisson"):
        kind.youngs_poisson(1000., nu)


@pytest.mark.parametrize("kind", [ElasticModuli, ElasticModuli2D])
@pytest.mark.parametrize("young", [-1., float("nan"), float("inf")])
def test_invalid_youngs_modulus(kind, young):
    with pytest.raises(UIPCException, match="Young"):
        kind.youngs_poisson(young, 0.25)


@pytest.mark.parametrize("kind,limit", [(ElasticModuli, 3.), (ElasticModuli2D, 4.)])
def test_young_shear_domain_and_large_finite_conversion(kind, limit):
    for young, shear in [(limit, 1.), (1., 0.), (0., 0.), (1., float("nan"))]:
        with pytest.raises(UIPCException):
            kind.youngs_shear(young, shear)
    reference = kind.youngs_shear(2.5, 1.)
    scaled = kind.youngs_shear(2.5e200, 1.e200)
    assert scaled.lambda_() / 1.e200 == pytest.approx(reference.lambda_())
    assert scaled.mu() == 1.e200
