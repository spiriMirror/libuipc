#pragma once
#include <uipc/common/type_define.h>

// ref: https://en.wikipedia.org/wiki/Lam%C3%A9_parameters

namespace uipc::constitution
{
inline void EG_to_lame(Float E, Float G, Float& lambda, Float& mu, Float& poisson)
{
    //tex: $\mu = G$
    mu = G;
    //tex: $\lambda = \frac{G(E-2 G)}{3 G-E}$
    const Float ratio = E / G;
    lambda            = G * ((ratio - 2) / (3 - ratio));

    //tex: $\nu = {\frac {E}{2G}}-1$
    poisson = ratio / 2 - 1;
}

inline void lame_to_EG(Float lambda, Float mu, Float& E, Float& G, Float& poisson)
{
    // ref: https://en.wikipedia.org/wiki/Lam%C3%A9_parameters

    //tex: $G = \mu$
    G = mu;
    //tex: $ E = \frac{G(3 \lambda+2 G)}{\lambda+G}$
    E = G * (3 * lambda + 2 * G) / (lambda + G);
    //tex: $\nu = \frac{\lambda}{2(\lambda+G)}$
    poisson = lambda / (2 * (lambda + G));
}

inline void lame_to_poisson(Float lambda, Float mu, Float& poisson)
{
    //tex: $\nu = \frac{\lambda}{2(\lambda+\mu)}$
    poisson = lambda / (2 * (lambda + mu));
}

inline void EG_to_poisson(Float E, Float G, Float& poisson)
{
    //tex: $\nu = {\frac {E}{2G}}-1$
    poisson = E / (2 * G) - 1;
}

inline void EP_to_lame(Float E, Float poission, Float& lambda, Float& mu)
{
    lambda = E * poission / (1 + poission) / (1 - 2 * poission);
    mu     = E / (2 * (1 + poission));
}

inline void EG_to_lame_2D(Float E, Float G, Float& lambda, Float& mu, Float& poisson)
{
    const Float ratio = E / G;
    lambda            = G * (2 * (ratio - 2) / (4 - ratio));
    mu                = G;
    poisson           = ratio / 2 - 1;
}

inline void EP_to_lame_2D(Float E, Float poisson, Float& lambda, Float& mu)
{
    lambda = E * poisson / ((1 + poisson) * (1 - poisson));
    mu     = E / (2 * (1 + poisson));
}
}  // namespace uipc::constitution
