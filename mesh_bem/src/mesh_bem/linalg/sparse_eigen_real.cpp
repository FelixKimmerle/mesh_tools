// Explicit instantiation of the sparse products and near-field preconditioners for double.
#include "sparse_eigen.hpp"

namespace mesh_tools::bem
{
template SparseEntries<double> sparse_product<double>(const SparseEntries<double>&, const SparseEntries<double>&);
template OpPtr<double> near_field_preconditioner<double>(const LinearOperator<double>&, const std::string&, double);
} // namespace mesh_tools::bem
