// Explicit instantiation of the Eigen factorisations for double.
#include "dense_eigen.hpp"

namespace mesh_tools::bem
{
template struct LU<double>;
template Matrix<double> matmul<double>(const Matrix<double>&, const Matrix<double>&);
template LU<double> lu_factor<double>(Matrix<double>);
template void qr<double>(const Matrix<double>&, Matrix<double>&, Matrix<double>&);
template void svd<double>(const Matrix<double>&, Matrix<double>&, std::vector<double>&, Matrix<double>&);
} // namespace mesh_tools::bem
