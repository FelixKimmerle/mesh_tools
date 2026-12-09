#pragma once
// Basic scalar types and small fixed-size vectors used everywhere in mesh_bem.
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace mesh_tools::bem
{

using real = double;
using cplx = std::complex<double>;
using index_t = std::int64_t;

inline constexpr double pi = 3.14159265358979323846264338327950288;
inline constexpr double mu0 = 4e-7 * pi; // vacuum permeability (classic SI value)

template <class T> struct is_complex : std::false_type
{
};
template <class T> struct is_complex<std::complex<T>> : std::true_type
{
};
template <class T> inline constexpr bool is_complex_v = is_complex<T>::value;

inline double conj_if(double x)
{
    return x;
}
inline cplx conj_if(cplx x)
{
    return std::conj(x);
}
inline double abs2(double x)
{
    return x * x;
}
inline double abs2(cplx x)
{
    return std::norm(x);
}

struct Error : std::runtime_error
{
    using std::runtime_error::runtime_error;
};

#define MESH_BEM_CHECK(cond, msg)                                                                                         \
    do                                                                                                                 \
    {                                                                                                                  \
        if (!(cond))                                                                                                   \
            throw ::mesh_tools::bem::Error(std::string("mesh_bem: ") + (msg) + " [" #cond "]");                                     \
    } while (0)

} // namespace mesh_tools::bem
