#pragma once
// Hierarchical matrices with Adaptive Cross Approximation (ACA).
//
// The idea in three sentences: order the dofs so that geometrically close dofs are
// contiguous (a cluster tree), split the matrix recursively into blocks, and stop
// splitting a block t x s once the clusters are far apart compared to their size
// ("admissible":  min(diam t, diam s) <= eta * dist(t, s)). On admissible blocks the
// kernel is smooth, so the block has low numerical rank and ACA finds a factorisation
// U V^T from a few of its rows and columns, without ever computing the whole block.
// Storage and matrix-vector products then cost O(N log N) instead of O(N^2).
//
// References: Bebendorf, "Hierarchical Matrices" (2008), Ch. 1-3; Rjasanow &
// Steinbach, "The Fast Solution of Boundary Integral Equations" (2007), Ch. 3.
#include <mesh_bem/assembly/evaluator.hpp>
#include <mesh_bem/linalg/linear_operator.hpp>

namespace mesh_tools::bem
{

struct ClusterTree
{
    struct Node
    {
        int begin = 0, end = 0; // range in `perm`
        Vec3 lo, hi;            // bounding box (including the dof support radii)
        int child[2] = {-1, -1};
        bool leaf() const
        {
            return child[0] < 0;
        }
        double diameter() const
        {
            return norm(hi - lo);
        }
    };
    std::vector<int> perm;   // perm[k] = original dof index at position k
    std::vector<Node> nodes; // nodes[0] = root
};

ClusterTree build_cluster_tree(const std::vector<Vec3>& points, const std::vector<double>& radius, int leaf_size);

struct HMatrixOptions
{
    // admissibility: min(diam) <= eta * dist. With the global ACA tolerance the ranks of the
    // admissible blocks stay small, so a generous eta (smaller near field) pays off
    double eta = 3.0;
    double eps = 1e-6; // ACA / recompression accuracy (see global_tolerance)
    int leaf_size = 32;
    int max_rank = 400;
    bool recompress = true; // QR + SVD truncation of the ACA factors
    // Admissible blocks with min(rows, cols) below this are computed densely and then
    // compressed: for small blocks one dense evaluation (each pair of cells integrated
    // once) is cheaper than the k (m + n) single entries of ACA, which revisit the same
    // pairs of cells for every row and column (especially for P1 functions). Measured on
    // the 3D eddy current problem (icosphere level 4): 32 is best once ranks are small.
    int aca_min_size = 32;
    // eps relative to the whole matrix (blocks may have an absolute error of eps times the
    // typical near-field entry) instead of relative to each block
    bool global_tolerance = true;
    // near_field() leaves out entries below this fraction of the largest near-field entry
    // of their row / column (they are irrelevant for an incomplete-LU preconditioner)
    double near_field_drop = 1e-3;
};

struct HMatrixStats
{
    int dense_blocks = 0, lowrank_blocks = 0;
    double compression = 0; // stored entries / (rows * cols)
    int max_rank = 0;
    double assembly_seconds = 0;
    std::size_t bytes = 0; // memory of the stored blocks
    int aca_blocks = 0;    // admissible blocks approximated by entry-wise ACA
    int aca_failures = 0;  // ... of which ACA did not converge (evaluated densely instead)
    int aca_rank_sum = 0;  // sum of the ACA ranks (after recompression)
    int zero_blocks = 0;   // admissible blocks dropped because the kernel has decayed
};

template <class T> class HMatrix
{
  public:
    struct Block
    {
        int r0, r1, c0, c1; // ranges in the permuted row / column numbering
        bool low_rank = false;
        bool admissible = false; // far field (low rank or, if it did not compress, dense)
        Matrix<T> D;             // dense block (r1-r0) x (c1-c0)
        Matrix<T> U, V;          // low rank: block = U V^T
    };

    HMatrix(EvaluatorPtr<T> op, const HMatrixOptions& opt = {});

    int rows() const
    {
        return rows_;
    }
    int cols() const
    {
        return cols_;
    }
    void apply(const T* x, T* y) const;           // y = A x (original numbering)
    void apply_transpose(const T* x, T* y) const; // y = A^T x (no conjugation)
    // the inadmissible (near field) blocks in the original numbering, for preconditioning,
    // without entries below HMatrixOptions::near_field_drop
    SparseEntries<T> near_field(bool transposed = false) const;
    const HMatrixStats& stats() const
    {
        return stats_;
    }
    const std::vector<Block>& blocks() const
    {
        return blocks_;
    }
    const ClusterTree& row_tree() const
    {
        return rtree_;
    }
    const ClusterTree& col_tree() const
    {
        return ctree_;
    }

  private:
    void multiply(const T* x, T* y, bool transposed) const;
    int rows_ = 0, cols_ = 0;
    HMatrixOptions opt_;
    ClusterTree rtree_, ctree_;
    std::vector<Block> blocks_;
    HMatrixStats stats_;
};

template <class T> OpPtr<T> hmatrix_operator(std::shared_ptr<const HMatrix<T>> H)
{
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = H->rows();
    op->cols = H->cols();
    op->apply = [H](const T* x, T* y) { H->apply(x, y); };
    op->apply_transpose = [H](const T* x, T* y) { H->apply_transpose(x, y); };
    op->near_field = [H] { return H->near_field(); };
    return op;
}

// the transposed operator A^T of an H-matrix (e.g. the adjoint double layer from the
// double layer: same bilinear form, no second assembly)
template <class T> OpPtr<T> hmatrix_transpose_operator(std::shared_ptr<const HMatrix<T>> H)
{
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = H->cols();
    op->cols = H->rows();
    op->apply = [H](const T* x, T* y) { H->apply_transpose(x, y); };
    op->apply_transpose = [H](const T* x, T* y) { H->apply(x, y); };
    op->near_field = [H] { return H->near_field(true); };
    return op;
}

// ACA with partial pivoting on an m x n block given by row / column callbacks.
// Returns false if it did not converge within max_rank (caller stores the block dense).
template <class T>
bool aca(int m, int n, const std::function<void(int i, T* row)>& get_row,
         const std::function<void(int j, T* col)>& get_col, double eps, int max_rank, Matrix<T>& U, Matrix<T>& V,
         double abs_tol = 0);

} // namespace mesh_tools::bem
