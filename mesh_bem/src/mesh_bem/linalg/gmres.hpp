#pragma once
// Restarted GMRES (Saad & Schultz 1986) with an optional right preconditioner.
// Minimises ||b - A x|| over the Krylov space span{r0, A r0, A^2 r0, ...} using
// Arnoldi with modified Gram–Schmidt and Givens rotations for the small least squares
// problem. See Saad, "Iterative Methods for Sparse Linear Systems", Ch. 6.
#include <mesh_bem/linalg/linear_operator.hpp>

namespace mesh_tools::bem
{

struct GmresOptions
{
    double tol = 1e-8; // relative residual ||b - Ax|| / ||b||
    int restart = 200;
    int max_iter = 2000;
    bool verbose = false;
};

struct GmresResult
{
    int iterations = 0;
    double residual = 0; // final relative residual
    bool converged = false;
    std::vector<double> history;
};

// x: initial guess on input (zeros if empty), solution on output.
// M (optional): right preconditioner, approximates A^{-1}.
template <class T>
GmresResult gmres(const LinearOperator<T>& A, const std::vector<T>& b, std::vector<T>& x, const GmresOptions& opt = {},
                  const LinearOperator<T>* M = nullptr);

} // namespace mesh_tools::bem
