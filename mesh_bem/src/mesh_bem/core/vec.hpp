#pragma once
// Tiny fixed-size vectors. Deliberately minimal: everything is constexpr/inline so the
// compiler can keep them in registers inside the quadrature loops.
#include "types.hpp"

namespace mesh_tools::bem
{

template <class T, int N> struct Vec
{
    T v[N]{};
    constexpr T& operator[](int i)
    {
        return v[i];
    }
    constexpr const T& operator[](int i) const
    {
        return v[i];
    }
};

using Vec2 = Vec<double, 2>;
using Vec3 = Vec<double, 3>;
using CVec3 = Vec<cplx, 3>;

template <class T, int N> constexpr Vec<T, N> operator+(const Vec<T, N>& a, const Vec<T, N>& b)
{
    Vec<T, N> r;
    for (int i = 0; i < N; ++i)
    {
        r[i] = a[i] + b[i];
    }
    return r;
}
template <class T, int N> constexpr Vec<T, N> operator-(const Vec<T, N>& a, const Vec<T, N>& b)
{
    Vec<T, N> r;
    for (int i = 0; i < N; ++i)
    {
        r[i] = a[i] - b[i];
    }
    return r;
}
template <class T, int N> constexpr Vec<T, N> operator-(const Vec<T, N>& a)
{
    Vec<T, N> r;
    for (int i = 0; i < N; ++i)
    {
        r[i] = -a[i];
    }
    return r;
}
template <class T, int N, class S> constexpr auto operator*(const S& s, const Vec<T, N>& a)
{
    Vec<decltype(s * a[0]), N> r;
    for (int i = 0; i < N; ++i)
    {
        r[i] = s * a[i];
    }
    return r;
}
template <class T, int N, class S> constexpr auto operator*(const Vec<T, N>& a, const S& s)
{
    return s * a;
}
template <class T, int N> constexpr Vec<T, N>& operator+=(Vec<T, N>& a, const Vec<T, N>& b)
{
    for (int i = 0; i < N; ++i)
    {
        a[i] += b[i];
    }
    return a;
}
template <class T, int N> constexpr Vec<T, N>& operator-=(Vec<T, N>& a, const Vec<T, N>& b)
{
    for (int i = 0; i < N; ++i)
    {
        a[i] -= b[i];
    }
    return a;
}
template <class T, class U, int N> constexpr auto dot(const Vec<T, N>& a, const Vec<U, N>& b)
{
    decltype(a[0] * b[0]) s{};
    for (int i = 0; i < N; ++i)
    {
        s += a[i] * b[i];
    }
    return s;
}
template <class T, class U> constexpr auto cross(const Vec<T, 3>& a, const Vec<U, 3>& b)
{
    using R = decltype(a[0] * b[0]);
    return Vec<R, 3>{{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}};
}
template <int N> inline double norm(const Vec<double, N>& a)
{
    return std::sqrt(dot(a, a));
}
template <int N> inline double norm2(const Vec<double, N>& a)
{
    return dot(a, a);
}
template <int N> inline Vec<double, N> normalized(const Vec<double, N>& a)
{
    return (1.0 / norm(a)) * a;
}
inline Vec3 vec3(double x, double y, double z)
{
    return Vec3{{x, y, z}};
}
inline Vec2 vec2(double x, double y)
{
    return Vec2{{x, y}};
}

} // namespace mesh_tools::bem
