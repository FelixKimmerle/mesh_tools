// Sparse linear algebra through Eigen: products of sparse matrices and the near-field
// preconditioners (incomplete LU with threshold, sparse LU).
#include <mesh_bem/core/profile.hpp>
#include <mesh_bem/linalg/linear_operator.hpp>

#include <Eigen/IterativeLinearSolvers>
#include <Eigen/OrderingMethods>
#include <Eigen/Sparse>
#include <Eigen/SparseLU>

#include <cmath>
#include <cstdio>

namespace mesh_tools::bem
{

namespace
{
template <class T> using ESparse = Eigen::SparseMatrix<T, Eigen::ColMajor, int>;

template <class T> ESparse<T> to_eigen(const SparseEntries<T>& e)
{
    std::vector<Eigen::Triplet<T>> triplets;
    triplets.reserve(e.value.size());
    for (size_t k = 0; k < e.value.size(); ++k)
    {
        triplets.emplace_back(e.row[k], e.col[k], e.value[k]);
    }
    ESparse<T> A(e.rows, e.cols);
    A.setFromTriplets(triplets.begin(), triplets.end()); // duplicates are summed
    A.makeCompressed();
    return A;
}

// Removes the entries with |a_ij| < drop * sqrt(|a_ii| |a_jj|) in place (diagonal kept).
// Duplicates of one position are judged one by one, which is fine for a preconditioner.
template <class T> void drop_small_entries(SparseEntries<T>& e, double drop)
{
    if (drop <= 0)
    {
        return;
    }
    std::vector<double> diagonal(std::max(e.rows, e.cols), 0.0);
    for (size_t k = 0; k < e.value.size(); ++k)
    {
        if (e.row[k] == e.col[k])
        {
            diagonal[e.row[k]] += std::abs(e.value[k]);
        }
    }
    size_t kept = 0;
    for (size_t k = 0; k < e.value.size(); ++k)
    {
        const int i = e.row[k], j = e.col[k];
        if (i == j || std::abs(e.value[k]) >= drop * std::sqrt(diagonal[i] * diagonal[j]))
        {
            e.row[kept] = i;
            e.col[kept] = j;
            e.value[kept] = e.value[k];
            ++kept;
        }
    }
    e.row.resize(kept);
    e.col.resize(kept);
    e.value.resize(kept);
    e.row.shrink_to_fit();
    e.col.shrink_to_fit();
    e.value.shrink_to_fit();
}

// The factorisation lives in a shared_ptr captured by the operator's apply function.
template <class T, class Solver> OpPtr<T> solver_operator(std::shared_ptr<Solver> solver, int n)
{
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = op->cols = n;
    op->apply = [solver, n](const T* x, T* y) {
        Eigen::Map<const Eigen::Matrix<T, Eigen::Dynamic, 1>> in(x, n);
        Eigen::Map<Eigen::Matrix<T, Eigen::Dynamic, 1>> out(y, n);
        out = solver->solve(in);
    };
    return op;
}
} // namespace

template <class T> SparseEntries<T> sparse_product(const SparseEntries<T>& A, const SparseEntries<T>& B)
{
    MESH_BEM_CHECK(A.cols == B.rows, "sparse_product: shape mismatch");
    const ESparse<T> C = (to_eigen(A) * to_eigen(B)).pruned();
    SparseEntries<T> e;
    e.rows = A.rows;
    e.cols = B.cols;
    for (int k = 0; k < C.outerSize(); ++k)
    {
        for (typename ESparse<T>::InnerIterator it(C, k); it; ++it)
        {
            e.add(int(it.row()), int(it.col()), it.value());
        }
    }
    return e;
}

template <class T> OpPtr<T> near_field_preconditioner(const LinearOperator<T>& A, const std::string& kind, double drop)
{
    if (kind == "none" || kind.empty() || !A.near_field)
    {
        return nullptr;
    }
    profile::Scope scope("preconditioner " + kind);
    ESparse<T> S;
    {
        SparseEntries<T> entries;
        {
            profile::Scope gather("gather near field");
            entries = A.near_field();
        }
        drop_small_entries(entries, drop);
        profile::Scope convert("compressed columns");
        S = to_eigen(entries);
    }
    MESH_BEM_CHECK(S.rows() == A.rows && S.cols() == A.cols, "near field has the wrong shape");
    // guard against empty rows (operators without near field): put the identity there
    {
        std::vector<char> has_diagonal(A.rows, 0);
        for (int k = 0; k < S.outerSize(); ++k)
        {
            for (typename ESparse<T>::InnerIterator it(S, k); it; ++it)
            {
                if (it.row() == it.col() && it.value() != T(0))
                {
                    has_diagonal[it.row()] = 1;
                }
            }
        }
        std::vector<Eigen::Triplet<T>> extra;
        for (int i = 0; i < A.rows; ++i)
        {
            if (!has_diagonal[i])
            {
                extra.emplace_back(i, i, T(1));
            }
        }
        if (!extra.empty())
        {
            ESparse<T> D(A.rows, A.cols);
            D.setFromTriplets(extra.begin(), extra.end());
            S += D;
        }
    }
    profile::record_memory("near field", size_t(S.nonZeros()) * (sizeof(T) + sizeof(int)));
    if (kind == "lu")
    {
        auto lu = std::make_shared<Eigen::SparseLU<ESparse<T>, Eigen::COLAMDOrdering<int>>>();
        lu->compute(S);
        MESH_BEM_CHECK(lu->info() == Eigen::Success, "near-field sparse LU failed");
        return solver_operator<T>(lu, A.rows);
    }
    MESH_BEM_CHECK(kind == "ilu", "unknown preconditioner '" + kind + "' (none, ilu, lu)");
    auto ilu = std::make_shared<Eigen::IncompleteLUT<T, int>>();
    // moderate fill: the near field of a BEM matrix is already dense-ish locally, its exact
    // factors would be expensive; this keeps the set-up cheaper than the iterations it saves
    ilu->setDroptol(1e-3);
    ilu->setFillfactor(4);
    {
        profile::Scope factor("factorise");
        ilu->compute(S);
    }
    MESH_BEM_CHECK(ilu->info() == Eigen::Success, "near-field ILU failed");
    return solver_operator<T>(ilu, A.rows);
}

template SparseEntries<double> sparse_product<double>(const SparseEntries<double>&, const SparseEntries<double>&);
template SparseEntries<cplx> sparse_product<cplx>(const SparseEntries<cplx>&, const SparseEntries<cplx>&);
template OpPtr<double> near_field_preconditioner<double>(const LinearOperator<double>&, const std::string&, double);
template OpPtr<cplx> near_field_preconditioner<cplx>(const LinearOperator<cplx>&, const std::string&, double);

} // namespace mesh_tools::bem
