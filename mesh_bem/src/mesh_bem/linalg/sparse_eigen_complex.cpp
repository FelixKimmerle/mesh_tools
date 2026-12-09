// Explicit instantiation of the sparse products and near-field preconditioners for cplx.
#include "sparse_eigen.hpp"

namespace mesh_tools::bem
{
template SparseEntries<cplx> sparse_product<cplx>(const SparseEntries<cplx>&, const SparseEntries<cplx>&);
template OpPtr<cplx> near_field_preconditioner<cplx>(const LinearOperator<cplx>&, const std::string&, double);
} // namespace mesh_tools::bem
