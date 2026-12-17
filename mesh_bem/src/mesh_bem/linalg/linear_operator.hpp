#pragma once
// A linear operator is anything that can compute y = A x. Solvers only need this, so a
// dense matrix, an H-matrix, a sparse matrix or a block system built from several of
// them can all be used interchangeably.
//
// Block systems are assembled "functionally": a BlockOperator is a grid of operators
// with optional scaling; Sparse / injection maps glue the dofs of sub-spaces (e.g. one
// domain's boundary) into the global numbering.
#include <mesh_bem/linalg/dense.hpp>

#include <complex>
#include <functional>
#include <type_traits>
#include <memory>
#include <string>
#include <vector>

namespace mesh_tools::bem
{

// Sparse matrix entries as triplets (duplicates add up).
template <class T> struct SparseEntries
{
    int rows = 0, cols = 0;
    std::vector<int> row, col;
    std::vector<T> value;
    void add(int i, int j, T v)
    {
        row.push_back(i);
        col.push_back(j);
        value.push_back(v);
    }
};

template <class T> struct LinearOperator
{
    int rows = 0, cols = 0;
    // y = A x  (x has `cols` entries, y has `rows` entries, y is overwritten)
    std::function<void(const T* x, T* y)> apply;
    // optional: y = A^T x (transpose, no conjugation; x has `rows` entries, y has `cols`).
    // Set by every operator that can provide it and by the combinators whenever all their
    // parts do; transpose() needs it.
    std::function<void(const T* x, T* y)> apply_transpose;
    // optional: the matrix itself, built from the structure (dense blocks, sparse factors,
    // sums, products) instead of one matvec per column. Set by the combinators below
    // whenever all their parts provide it.
    std::function<Matrix<T>()> dense;
    // optional: the "near field", a sparse matrix close to A in the entries that matter most
    // locally (the dense blocks of an H-matrix, sparse parts exactly). Its incomplete or
    // sparse LU factorisation preconditions GMRES. Set by the combinators when available.
    std::function<SparseEntries<T>()> near_field;
};

template <class T> using OpPtr = std::shared_ptr<const LinearOperator<T>>;

template <class T> OpPtr<T> dense_operator(std::shared_ptr<const Matrix<T>> A)
{
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = A->rows;
    op->cols = A->cols;
    op->apply = [A](const T* x, T* y) { gemv(*A, x, y); };
    op->apply_transpose = [A](const T* x, T* y) {
        if constexpr (std::is_same_v<T, double>)
        {
            gemv_h(*A, x, y);
        }
        else
        {
            // A^T x = conj(A^H conj(x))
            std::vector<T> xc(x, x + A->rows);
            for (auto& v : xc)
            {
                v = std::conj(v);
            }
            gemv_h(*A, xc.data(), y);
            for (int j = 0; j < A->cols; ++j)
            {
                y[j] = std::conj(y[j]);
            }
        }
    };
    op->dense = [A] { return *A; };
    return op;
}

// near field of a dense operator: entries of the matrix whose magnitude is above
// `relative_threshold` times the largest entry of their row (small dense couplings)
template <class T> SparseEntries<T> dense_near_field(const Matrix<T>& A, double relative_threshold);

// Compressed sparse rows, built from triplets (duplicates are summed).
template <class T> struct SparseMatrix
{
    int rows = 0, cols = 0;
    std::vector<int> offsets, cols_idx;
    std::vector<T> values;

    static SparseMatrix from_triplets(int m, int n, const std::vector<int>& r, const std::vector<int>& c,
                                      const std::vector<T>& v);
    void apply(const T* x, T* y) const;           // y = A x
    void apply_transpose(const T* x, T* y) const; // y = A^T x (no conjugation)
    SparseMatrix transposed() const;
};

template <class T> OpPtr<T> sparse_operator(std::shared_ptr<const SparseMatrix<T>> A, bool transpose = false)
{
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = transpose ? A->cols : A->rows;
    op->cols = transpose ? A->rows : A->cols;
    op->apply = [A, transpose](const T* x, T* y) { transpose ? A->apply_transpose(x, y) : A->apply(x, y); };
    op->apply_transpose = [A, transpose](const T* x, T* y) { transpose ? A->apply(x, y) : A->apply_transpose(x, y); };
    op->dense = [A, transpose] {
        Matrix<T> M(transpose ? A->cols : A->rows, transpose ? A->rows : A->cols);
        for (int i = 0; i < A->rows; ++i)
        {
            for (int k = A->offsets[i]; k < A->offsets[i + 1]; ++k)
            {
                (transpose ? M(A->cols_idx[k], i) : M(i, A->cols_idx[k])) += A->values[k];
            }
        }
        return M;
    };
    op->near_field = [A, transpose] {
        SparseEntries<T> e;
        e.rows = transpose ? A->cols : A->rows;
        e.cols = transpose ? A->rows : A->cols;
        for (int i = 0; i < A->rows; ++i)
        {
            for (int k = A->offsets[i]; k < A->offsets[i + 1]; ++k)
            {
                if (transpose)
                {
                    e.add(A->cols_idx[k], i, A->values[k]);
                }
                else
                {
                    e.add(i, A->cols_idx[k], A->values[k]);
                }
            }
        }
        return e;
    };
    return op;
}

// R^T A R: an operator on a subspace, embedded into a bigger space through an index
// map. `rows_map[i]` / `cols_map[j]` give the global index of local row i / column j.
template <class T> OpPtr<T> embedded(OpPtr<T> A, std::vector<int> rows_map, std::vector<int> cols_map, int m, int n);

// sum of operators of the same shape, each with a scalar factor
template <class T> OpPtr<T> sum(std::vector<std::pair<T, OpPtr<T>>> terms);
// A * B
template <class T> OpPtr<T> product(OpPtr<T> A, OpPtr<T> B);

// Block operator: blocks[i][j] maps part j of x to part i of y (nullptr = zero block)
template <class T> OpPtr<T> block_operator(std::vector<std::vector<OpPtr<T>>> blocks);

// A^T (no conjugation); needs A->apply_transpose
template <class T> OpPtr<T> transpose(OpPtr<T> A);

// u v^T (rank one, e.g. the mean-value stabilisation alpha alpha^T); no near field
template <class T> OpPtr<T> rank_one(std::vector<T> u, std::vector<T> v);

// Preconditioner from the near field of A: kind "ilu" (incomplete LU with threshold,
// cheap) or "lu" (sparse LU of the near field, stronger, more memory). Returns nullptr if
// A has no near field or kind is "none". Before the factorisation, entries with
// |a_ij| < drop * sqrt(|a_ii| |a_jj|) are removed: BEM near fields decay only like 1/r, most
// of their entries hardly influence the preconditioner but dominate its cost.
template <class T>
OpPtr<T> near_field_preconditioner(const LinearOperator<T>& A, const std::string& kind, double drop = 1e-3);

// product of two sparse matrices (Eigen)
template <class T> SparseEntries<T> sparse_product(const SparseEntries<T>& A, const SparseEntries<T>& B);

// Dense matrix of any operator: through `dense` if available, else column by column
// (one matvec per column)
template <class T> Matrix<T> to_dense(const LinearOperator<T>& A);

} // namespace mesh_tools::bem
