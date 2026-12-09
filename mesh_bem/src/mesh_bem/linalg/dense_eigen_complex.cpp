// Explicit instantiation of the Eigen factorisations for cplx.
#include "dense_eigen.hpp"

namespace mesh_tools::bem
{
template struct LU<cplx>;
template Matrix<cplx> matmul<cplx>(const Matrix<cplx>&, const Matrix<cplx>&);
template LU<cplx> lu_factor<cplx>(Matrix<cplx>);
template void qr<cplx>(const Matrix<cplx>&, Matrix<cplx>&, Matrix<cplx>&);
template void svd<cplx>(const Matrix<cplx>&, Matrix<cplx>&, std::vector<double>&, Matrix<cplx>&);
} // namespace mesh_tools::bem
