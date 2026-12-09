#pragma once
// Eigen views of the operator API's results, for consumer code that continues in Eigen:
//
//   #include <mesh_bem/api/eigen.hpp>
//   Eigen::MatrixXcd V = bem::to_eigen(bem::assemble_dense(OperatorKind::SingleLayer, p0, p0));
//   Eigen::SparseMatrix<double> D = bem::to_eigen(bem::divergence_matrix(*rwg, *p0));
//
// Header only (Eigen is heavy to compile; the library itself includes it only in linalg/).
#include <mesh_bem/api/operators.hpp>

#include <Eigen/Dense>
#include <Eigen/Sparse>

namespace mesh_tools::bem
{

// copy of a dense matrix (both column-major)
inline Eigen::MatrixXcd to_eigen(const Matrix<cplx>& M)
{
    return Eigen::Map<const Eigen::MatrixXcd>(M.data.data(), M.rows, M.cols);
}

// sparse matrix from triplets (duplicates summed)
inline Eigen::SparseMatrix<double> to_eigen(const Triplets& t)
{
    std::vector<Eigen::Triplet<double>> e;
    e.reserve(t.v.size());
    for (size_t k = 0; k < t.v.size(); ++k)
    {
        e.emplace_back(t.r[k], t.c[k], t.v[k]);
    }
    Eigen::SparseMatrix<double> A(t.rows, t.cols);
    A.setFromTriplets(e.begin(), e.end());
    return A;
}

} // namespace mesh_tools::bem
