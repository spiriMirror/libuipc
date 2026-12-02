#pragma once
#include <cmath>
#include <type_traits>

namespace uipc::backend::cuda::sym_math
{
// Exact small-exponent power helpers for SymEigen-generated CUDA .inl kernels.
// Under nvcc + MSVC STL (C++20), std::pow(double, int) lowers to ::pow(double, double)
// and emits non-inlined __internal_accurate_pow calls on every invocation.
template <typename T>
__host__ __device__ inline T sq(const T& x) noexcept
{
#ifdef __CUDA_ARCH__
    if constexpr(std::is_same_v<T, double>)
        return __dmul_rn(x, x);
    else if constexpr(std::is_same_v<T, float>)
        return __fmul_rn(x, x);
#endif
    return x * x;
}

template <typename T>
__host__ __device__ inline T cube(const T& x) noexcept
{
    const T x2 = sq(x);
#ifdef __CUDA_ARCH__
    if constexpr(std::is_same_v<T, double>)
        return __dmul_rn(x2, x);
    else if constexpr(std::is_same_v<T, float>)
        return __fmul_rn(x2, x);
#endif
    return x2 * x;
}

template <typename T>
__host__ __device__ inline T inv(const T& x) noexcept
{
    return T{1} / x;
}

template <typename T>
__host__ __device__ inline T inv_sq(const T& x) noexcept
{
    return T{1} / (x * x);
}

template <typename T>
__host__ __device__ inline T inv_sqrt(const T& x) noexcept
{
    using std::sqrt;
    return T{1} / sqrt(x);
}

template <typename T>
__host__ __device__ inline T inv_sqrt3(const T& x) noexcept
{
    using std::sqrt;
    return T{1} / (x * sqrt(x));
}

template <typename T>
__host__ __device__ inline T pow_3_2(const T& x) noexcept
{
    using std::sqrt;
    return x * sqrt(x);
}

template <typename T>
__host__ __device__ inline T pow_5_2(const T& x) noexcept
{
    using std::sqrt;
    return (x * x) * sqrt(x);
}
}  // namespace uipc::backend::cuda::sym_math
