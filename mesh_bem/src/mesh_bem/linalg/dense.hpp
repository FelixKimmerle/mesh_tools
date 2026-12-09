#pragma once
// Dense column-major matrices. The factorisations are Eigen's (only dense.cpp includes
// Eigen); for large problems use the H-matrix + GMRES path.
#include <mesh_bem/core/types.hpp>

#include <memory>
#include <span>
#include <vector>

namespace mesh_tools::bem
{

template <class T> struct Matrix
{
    int rows = 0, cols = 0;
    std::vector<T> data;
    Matrix() = default;
    Matrix(int r, int c) : rows(r), cols(c), data(size_t(r) * c)
    {
    }
    T& operator()(int i, int j)
    {
        return data[size_t(j) * rows + i];
    }
    const T& operator()(int i, int j) const
    {
        return data[size_t(j) * rows + i];
    }
    T* col(int j)
    {
        return data.data() + size_t(j) * rows;
    }
    const T* col(int j) const
    {
        return data.data() + size_t(j) * rows;
    }
};

// y = alpha * A x + beta * y
template <class T> void gemv(const Matrix<T>& A, const T* x, T* y, T alpha = T(1), T beta = T(0));
// y = alpha * A^H x + beta * y (conjugate transpose)
template <class T> void gemv_h(const Matrix<T>& A, const T* x, T* y, T alpha = T(1), T beta = T(0));
// C = A * B
template <class T> Matrix<T> matmul(const Matrix<T>& A, const Matrix<T>& B);
template <class T> Matrix<T> transpose(const Matrix<T>& A);
template <class T> Matrix<cplx> to_complex(const Matrix<T>& A);

// LU with partial pivoting (Eigen::PartialPivLU behind a pointer, so this header stays
// free of Eigen)
template <class T> struct LU
{
    std::shared_ptr<const void> impl;
    int n = 0;
    void solve(T* b) const; // in place
    std::vector<T> solve(std::span<const T> b) const;
};

template <class T> LU<T> lu_factor(Matrix<T> A);

// thin Householder QR: A = Q R, Q m x k orthonormal columns, R k x n, k = min(m, n)
template <class T> void qr(const Matrix<T>& A, Matrix<T>& Q, Matrix<T>& R);
// thin SVD: A = U diag(s) V^H, s descending
template <class T> void svd(const Matrix<T>& A, Matrix<T>& U, std::vector<double>& s, Matrix<T>& V);

template <class T> double norm2(std::span<const T> x);

} // namespace mesh_tools::bem
