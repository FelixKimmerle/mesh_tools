#pragma once
// Eigen-backed factorisations (template definitions). Included only by
// dense_eigen_real.cpp / dense_eigen_complex.cpp, which instantiate them.
#include "dense.hpp"

#include <Eigen/Dense>

namespace mesh_tools::bem
{
template <class T> using EMat = Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic>;
template <class T> Eigen::Map<EMat<T>> emap(Matrix<T>& A)
{
    return Eigen::Map<EMat<T>>(A.data.data(), A.rows, A.cols);
}
template <class T> Eigen::Map<const EMat<T>> emap(const Matrix<T>& A)
{
    return Eigen::Map<const EMat<T>>(A.data.data(), A.rows, A.cols);
}

template <class T> Matrix<T> matmul(const Matrix<T>& A, const Matrix<T>& B)
{
    MESH_BEM_CHECK(A.cols == B.rows, "matmul: shape mismatch");
    Matrix<T> C(A.rows, B.cols);
    emap(C).noalias() = emap(A) * emap(B); // blocked, OpenMP-parallel GEMM
    return C;
}

template <class T> struct LUImpl
{
    Eigen::PartialPivLU<EMat<T>> lu;
};

template <class T> LU<T> lu_factor(Matrix<T> A)
{
    MESH_BEM_CHECK(A.rows == A.cols, "LU needs a square matrix");
    LU<T> f;
    auto impl = std::make_shared<LUImpl<T>>();
    impl->lu.compute(emap(A)); // blocked, parallel GEMM updates with OpenMP
    f.impl = impl;
    f.n = A.rows;
    return f;
}

template <class T> void LU<T>::solve(T* b) const
{
    auto* impl = static_cast<const LUImpl<T>*>(this->impl.get());
    Eigen::Map<Eigen::Matrix<T, Eigen::Dynamic, 1>> v(b, n);
    v = impl->lu.solve(v).eval();
}

template <class T> std::vector<T> LU<T>::solve(std::span<const T> b) const
{
    std::vector<T> x(b.begin(), b.end());
    solve(x.data());
    return x;
}

template <class T> void qr(const Matrix<T>& A, Matrix<T>& Q, Matrix<T>& R)
{
    const int m = A.rows, n = A.cols;
    Eigen::HouseholderQR<EMat<T>> h(emap(A));
    const int k = std::min(m, n);
    Q = Matrix<T>(m, k);
    R = Matrix<T>(k, n);
    emap(Q) = h.householderQ() * EMat<T>::Identity(m, k);
    emap(R) = h.matrixQR().topRows(k).template triangularView<Eigen::Upper>();
}

template <class T> void svd(const Matrix<T>& A, Matrix<T>& U, std::vector<double>& s, Matrix<T>& V)
{
    // JacobiSVD: used for the small k x k cores of the H-matrix recompression (k = ACA rank),
    // where it is as fast as BDCSVD (which hands blocks below 16 to Jacobi anyway) and compiles
    // in ~8 s instead of ~30 s per scalar type.
    Eigen::JacobiSVD<EMat<T>, Eigen::ComputeThinU | Eigen::ComputeThinV> sv(emap(A));
    const int k = int(sv.singularValues().size());
    U = Matrix<T>(A.rows, k);
    V = Matrix<T>(A.cols, k);
    emap(U) = sv.matrixU();
    emap(V) = sv.matrixV();
    s.assign(sv.singularValues().data(), sv.singularValues().data() + k);
}

} // namespace mesh_tools::bem
