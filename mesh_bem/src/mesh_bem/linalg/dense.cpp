#include "dense.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace mesh_tools::bem
{

template <class T> void gemv(const Matrix<T>& A, const T* x, T* y, T alpha, T beta)
{
    const int m = A.rows, n = A.cols;
#pragma omp parallel for schedule(static) if (size_t(m) * n > 200000)
    for (int i = 0; i < m; ++i)
    {
        T s{};
        for (int j = 0; j < n; ++j)
        {
            s += A.data[size_t(j) * m + i] * x[j];
        }
        y[i] = alpha * s + (beta == T(0) ? T(0) : beta * y[i]);
    }
}

template <class T> void gemv_h(const Matrix<T>& A, const T* x, T* y, T alpha, T beta)
{
    const int m = A.rows, n = A.cols;
#pragma omp parallel for schedule(static) if (size_t(m) * n > 200000)
    for (int j = 0; j < n; ++j)
    {
        T s{};
        const T* c = A.col(j);
        for (int i = 0; i < m; ++i)
        {
            s += conj_if(c[i]) * x[i];
        }
        y[j] = alpha * s + (beta == T(0) ? T(0) : beta * y[j]);
    }
}

template <class T> Matrix<T> transpose(const Matrix<T>& A)
{
    Matrix<T> R(A.cols, A.rows);
    for (int j = 0; j < A.cols; ++j)
    {
        for (int i = 0; i < A.rows; ++i)
        {
            R(j, i) = A(i, j);
        }
    }
    return R;
}

template <class T> Matrix<cplx> to_complex(const Matrix<T>& A)
{
    Matrix<cplx> R(A.rows, A.cols);
    for (size_t i = 0; i < A.data.size(); ++i)
    {
        R.data[i] = A.data[i];
    }
    return R;
}

template <class T> double norm2(std::span<const T> x)
{
    double s = 0;
    for (const auto& v : x)
    {
        s += abs2(v);
    }
    return std::sqrt(s);
}

#define MESH_BEM_INST(T)                                                                                                  \
    template void gemv<T>(const Matrix<T>&, const T*, T*, T, T);                                                       \
    template void gemv_h<T>(const Matrix<T>&, const T*, T*, T, T);                                                     \
    template Matrix<T> transpose<T>(const Matrix<T>&);                                                                 \
    template Matrix<cplx> to_complex<T>(const Matrix<T>&);                                                             \
    template double norm2<T>(std::span<const T>);
MESH_BEM_INST(double)
MESH_BEM_INST(cplx)

} // namespace mesh_tools::bem
