#include "linear_operator.hpp"

#include <algorithm>
#include <numeric>

namespace mesh_tools::bem
{

template <class T>
SparseMatrix<T> SparseMatrix<T>::from_triplets(int m, int n, const std::vector<int>& r, const std::vector<int>& c,
                                               const std::vector<T>& v)
{
    SparseMatrix s;
    s.rows = m;
    s.cols = n;
    std::vector<size_t> order(r.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return r[a] != r[b] ? r[a] < r[b] : c[a] < c[b]; });
    s.offsets.assign(m + 1, 0);
    for (size_t k = 0; k < order.size(); ++k)
    {
        const size_t i = order[k];
        MESH_BEM_CHECK(r[i] >= 0 && r[i] < m && c[i] >= 0 && c[i] < n, "sparse triplet out of range");
        const bool same = !s.cols_idx.empty() && k > 0 && r[order[k - 1]] == r[i] && s.cols_idx.back() == c[i];
        if (same)
        {
            s.values.back() += v[i];
        }
        else
        {
            s.cols_idx.push_back(c[i]);
            s.values.push_back(v[i]);
            ++s.offsets[r[i] + 1];
        }
    }
    for (int i = 0; i < m; ++i)
    {
        s.offsets[i + 1] += s.offsets[i];
    }
    return s;
}

template <class T> void SparseMatrix<T>::apply(const T* x, T* y) const
{
    for (int i = 0; i < rows; ++i)
    {
        T sum{};
        for (int k = offsets[i]; k < offsets[i + 1]; ++k)
        {
            sum += values[k] * x[cols_idx[k]];
        }
        y[i] = sum;
    }
}

template <class T> void SparseMatrix<T>::apply_transpose(const T* x, T* y) const
{
    std::fill(y, y + cols, T{});
    for (int i = 0; i < rows; ++i)
    {
        for (int k = offsets[i]; k < offsets[i + 1]; ++k)
        {
            y[cols_idx[k]] += values[k] * x[i];
        }
    }
}

template <class T> SparseMatrix<T> SparseMatrix<T>::transposed() const
{
    std::vector<int> r, c;
    std::vector<T> v;
    for (int i = 0; i < rows; ++i)
    {
        for (int k = offsets[i]; k < offsets[i + 1]; ++k)
        {
            r.push_back(cols_idx[k]), c.push_back(i), v.push_back(values[k]);
        }
    }
    return from_triplets(cols, rows, r, c, v);
}

template <class T> OpPtr<T> embedded(OpPtr<T> A, std::vector<int> rows_map, std::vector<int> cols_map, int m, int n)
{
    MESH_BEM_CHECK(int(rows_map.size()) == A->rows && int(cols_map.size()) == A->cols, "embedded: map size mismatch");
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = m;
    op->cols = n;
    if (A->dense)
    {
        op->dense = [A, rows_map, cols_map, m, n] {
            const Matrix<T> D = A->dense();
            Matrix<T> M(m, n);
            for (int j = 0; j < D.cols; ++j)
            {
                for (int i = 0; i < D.rows; ++i)
                {
                    M(rows_map[i], cols_map[j]) += D(i, j);
                }
            }
            return M;
        };
    }
    if (A->near_field)
    {
        op->near_field = [A, rows_map, cols_map, m, n] {
            SparseEntries<T> local = A->near_field();
            SparseEntries<T> e;
            e.rows = m;
            e.cols = n;
            for (size_t k = 0; k < local.value.size(); ++k)
            {
                e.add(rows_map[local.row[k]], cols_map[local.col[k]], local.value[k]);
            }
            return e;
        };
    }
    if (A->apply_transpose)
    {
        op->apply_transpose = [A, rows_map, cols_map, n](const T* x, T* y) {
            std::vector<T> xl(rows_map.size()), yl(cols_map.size());
            for (size_t i = 0; i < rows_map.size(); ++i)
            {
                xl[i] = x[rows_map[i]];
            }
            A->apply_transpose(xl.data(), yl.data());
            std::fill(y, y + n, T{});
            for (size_t j = 0; j < cols_map.size(); ++j)
            {
                y[cols_map[j]] += yl[j];
            }
        };
    }
    op->apply = [A, rm = std::move(rows_map), cm = std::move(cols_map), m](const T* x, T* y) {
        std::vector<T> xl(cm.size()), yl(rm.size());
        for (size_t j = 0; j < cm.size(); ++j)
        {
            xl[j] = x[cm[j]];
        }
        A->apply(xl.data(), yl.data());
        std::fill(y, y + m, T{});
        for (size_t i = 0; i < rm.size(); ++i)
        {
            y[rm[i]] += yl[i];
        }
    };
    return op;
}

template <class T> OpPtr<T> sum(std::vector<std::pair<T, OpPtr<T>>> terms)
{
    MESH_BEM_CHECK(!terms.empty(), "sum of no operators");
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = terms[0].second->rows;
    op->cols = terms[0].second->cols;
    for (auto& t : terms)
    {
        MESH_BEM_CHECK(t.second->rows == op->rows && t.second->cols == op->cols, "sum: shape mismatch");
    }
    bool all_dense = true;
    for (auto& t : terms)
    {
        all_dense = all_dense && bool(t.second->dense);
    }
    if (all_dense)
    {
        op->dense = [terms, m = op->rows, n = op->cols] {
            Matrix<T> M(m, n);
            for (const auto& [a, A] : terms)
            {
                const Matrix<T> D = A->dense();
                for (size_t i = 0; i < M.data.size(); ++i)
                {
                    M.data[i] += a * D.data[i];
                }
            }
            return M;
        };
    }
    op->near_field = [terms, m = op->rows, n = op->cols] {
        SparseEntries<T> e;
        e.rows = m;
        e.cols = n;
        for (const auto& [a, A] : terms)
        {
            if (!A->near_field)
            {
                continue; // a part without near field (e.g. a rank one term) is left out
            }
            const SparseEntries<T> part = A->near_field();
            for (size_t k = 0; k < part.value.size(); ++k)
            {
                e.add(part.row[k], part.col[k], a * part.value[k]);
            }
        }
        return e;
    };
    bool all_transpose = true;
    for (auto& t : terms)
    {
        all_transpose = all_transpose && bool(t.second->apply_transpose);
    }
    if (all_transpose)
    {
        op->apply_transpose = [terms, n = op->cols](const T* x, T* y) {
            std::vector<T> tmp(n);
            std::fill(y, y + n, T{});
            for (const auto& [a, A] : terms)
            {
                A->apply_transpose(x, tmp.data());
                for (int j = 0; j < n; ++j)
                {
                    y[j] += a * tmp[j];
                }
            }
        };
    }
    op->apply = [terms = std::move(terms), m = op->rows](const T* x, T* y) {
        std::vector<T> tmp(m);
        std::fill(y, y + m, T{});
        for (const auto& [a, A] : terms)
        {
            A->apply(x, tmp.data());
            for (int i = 0; i < m; ++i)
            {
                y[i] += a * tmp[i];
            }
        }
    };
    return op;
}

template <class T> OpPtr<T> product(OpPtr<T> A, OpPtr<T> B)
{
    MESH_BEM_CHECK(A->cols == B->rows, "product: shape mismatch");
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = A->rows;
    op->cols = B->cols;
    if (A->dense && B->dense)
    {
        op->dense = [A, B] { return matmul(A->dense(), B->dense()); };
    }
    if (A->near_field && B->near_field)
    {
        op->near_field = [A, B] { return sparse_product(A->near_field(), B->near_field()); };
    }
    if (A->apply_transpose && B->apply_transpose)
    {
        op->apply_transpose = [A, B](const T* x, T* y) {
            std::vector<T> tmp(A->cols);
            A->apply_transpose(x, tmp.data());
            B->apply_transpose(tmp.data(), y);
        };
    }
    op->apply = [A, B](const T* x, T* y) {
        std::vector<T> tmp(B->rows);
        B->apply(x, tmp.data());
        A->apply(tmp.data(), y);
    };
    return op;
}

template <class T> OpPtr<T> block_operator(std::vector<std::vector<OpPtr<T>>> blocks)
{
    const size_t nb = blocks.size(), mb = blocks.at(0).size();
    std::vector<int> rsize(nb, -1), csize(mb, -1);
    for (size_t i = 0; i < nb; ++i)
    {
        for (size_t j = 0; j < mb; ++j)
        {
            if (blocks[i][j])
            {
                MESH_BEM_CHECK(rsize[i] < 0 || rsize[i] == blocks[i][j]->rows, "block_operator: row size mismatch");
                MESH_BEM_CHECK(csize[j] < 0 || csize[j] == blocks[i][j]->cols, "block_operator: col size mismatch");
                rsize[i] = blocks[i][j]->rows;
                csize[j] = blocks[i][j]->cols;
            }
        }
    }
    std::vector<int> roff(nb + 1, 0), coff(mb + 1, 0);
    for (size_t i = 0; i < nb; ++i)
    {
        MESH_BEM_CHECK(rsize[i] >= 0, "block_operator: empty block row");
        roff[i + 1] = roff[i] + rsize[i];
    }
    for (size_t j = 0; j < mb; ++j)
    {
        MESH_BEM_CHECK(csize[j] >= 0, "block_operator: empty block column");
        coff[j + 1] = coff[j] + csize[j];
    }
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = roff[nb];
    op->cols = coff[mb];
    bool all_dense = true;
    for (auto& row : blocks)
    {
        for (auto& b : row)
        {
            all_dense = all_dense && (!b || bool(b->dense));
        }
    }
    if (all_dense)
    {
        op->dense = [blocks, roff, coff, nb, mb] {
            Matrix<T> M(roff[nb], coff[mb]);
            for (size_t i = 0; i < nb; ++i)
            {
                for (size_t j = 0; j < mb; ++j)
                {
                    if (blocks[i][j])
                    {
                        const Matrix<T> D = blocks[i][j]->dense();
                        for (int c = 0; c < D.cols; ++c)
                        {
                            for (int r = 0; r < D.rows; ++r)
                            {
                                M(roff[i] + r, coff[j] + c) = D(r, c);
                            }
                        }
                    }
                }
            }
            return M;
        };
    }
    op->near_field = [blocks, roff, coff, nb, mb] {
        SparseEntries<T> e;
        e.rows = roff[nb];
        e.cols = coff[mb];
        for (size_t i = 0; i < nb; ++i)
        {
            for (size_t j = 0; j < mb; ++j)
            {
                if (!blocks[i][j] || !blocks[i][j]->near_field)
                {
                    continue;
                }
                const SparseEntries<T> part = blocks[i][j]->near_field();
                for (size_t k = 0; k < part.value.size(); ++k)
                {
                    e.add(roff[i] + part.row[k], coff[j] + part.col[k], part.value[k]);
                }
            }
        }
        return e;
    };
    bool all_transpose = true;
    for (auto& row : blocks)
    {
        for (auto& b : row)
        {
            all_transpose = all_transpose && (!b || bool(b->apply_transpose));
        }
    }
    if (all_transpose)
    {
        op->apply_transpose = [blocks, roff, coff, nb, mb](const T* x, T* y) {
            std::fill(y, y + coff[mb], T{});
            std::vector<T> tmp;
            for (size_t i = 0; i < nb; ++i)
            {
                for (size_t j = 0; j < mb; ++j)
                {
                    if (blocks[i][j])
                    {
                        tmp.assign(coff[j + 1] - coff[j], T{});
                        blocks[i][j]->apply_transpose(x + roff[i], tmp.data());
                        for (size_t k = 0; k < tmp.size(); ++k)
                        {
                            y[coff[j] + k] += tmp[k];
                        }
                    }
                }
            }
        };
    }
    op->apply = [blocks = std::move(blocks), roff, coff, nb, mb](const T* x, T* y) {
        std::fill(y, y + roff[nb], T{});
        std::vector<T> tmp;
        for (size_t i = 0; i < nb; ++i)
        {
            for (size_t j = 0; j < mb; ++j)
            {
                if (blocks[i][j])
                {
                    tmp.assign(roff[i + 1] - roff[i], T{});
                    blocks[i][j]->apply(x + coff[j], tmp.data());
                    for (size_t k = 0; k < tmp.size(); ++k)
                    {
                        y[roff[i] + k] += tmp[k];
                    }
                }
            }
        }
    };
    return op;
}

template <class T> OpPtr<T> transpose(OpPtr<T> A)
{
    MESH_BEM_CHECK(bool(A->apply_transpose), "transpose: the operator cannot apply its transpose");
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = A->cols;
    op->cols = A->rows;
    op->apply = A->apply_transpose;
    op->apply_transpose = A->apply;
    if (A->dense)
    {
        op->dense = [A] { return mesh_tools::bem::transpose(A->dense()); };
    }
    if (A->near_field)
    {
        op->near_field = [A] {
            SparseEntries<T> part = A->near_field();
            SparseEntries<T> e;
            e.rows = part.cols;
            e.cols = part.rows;
            e.row = std::move(part.col);
            e.col = std::move(part.row);
            e.value = std::move(part.value);
            return e;
        };
    }
    return op;
}

template <class T> OpPtr<T> rank_one(std::vector<T> u, std::vector<T> v)
{
    auto op = std::make_shared<LinearOperator<T>>();
    op->rows = int(u.size());
    op->cols = int(v.size());
    auto apply = [](const std::vector<T>& a, const std::vector<T>& b, const T* x, T* y) {
        T s{};
        for (size_t j = 0; j < b.size(); ++j)
        {
            s += b[j] * x[j];
        }
        for (size_t i = 0; i < a.size(); ++i)
        {
            y[i] = a[i] * s;
        }
    };
    op->apply = [u, v, apply](const T* x, T* y) { apply(u, v, x, y); };
    op->apply_transpose = [u, v, apply](const T* x, T* y) { apply(v, u, x, y); };
    op->dense = [u, v] {
        Matrix<T> M(int(u.size()), int(v.size()));
        for (size_t j = 0; j < v.size(); ++j)
        {
            for (size_t i = 0; i < u.size(); ++i)
            {
                M(int(i), int(j)) = u[i] * v[j];
            }
        }
        return M;
    };
    return op;
}

template <class T> Matrix<T> to_dense(const LinearOperator<T>& A)
{
    if (A.dense)
    {
        return A.dense();
    }
    Matrix<T> M(A.rows, A.cols);
    std::vector<T> e(A.cols);
    for (int j = 0; j < A.cols; ++j)
    {
        e[j] = T(1);
        A.apply(e.data(), M.col(j));
        e[j] = T(0);
    }
    return M;
}

template <class T> SparseEntries<T> dense_near_field(const Matrix<T>& A, double relative_threshold)
{
    SparseEntries<T> e;
    e.rows = A.rows;
    e.cols = A.cols;
    for (int i = 0; i < A.rows; ++i)
    {
        double largest = 0;
        for (int j = 0; j < A.cols; ++j)
        {
            largest = std::max(largest, std::abs(A(i, j)));
        }
        for (int j = 0; j < A.cols; ++j)
        {
            if (std::abs(A(i, j)) >= relative_threshold * largest && A(i, j) != T(0))
            {
                e.add(i, j, A(i, j));
            }
        }
    }
    return e;
}

#define MESH_BEM_INST(T)                                                                                                  \
    template SparseEntries<T> dense_near_field<T>(const Matrix<T>&, double);                                           \
    template struct SparseMatrix<T>;                                                                                   \
    template OpPtr<T> embedded<T>(OpPtr<T>, std::vector<int>, std::vector<int>, int, int);                             \
    template OpPtr<T> sum<T>(std::vector<std::pair<T, OpPtr<T>>>);                                                     \
    template OpPtr<T> product<T>(OpPtr<T>, OpPtr<T>);                                                                  \
    template OpPtr<T> block_operator<T>(std::vector<std::vector<OpPtr<T>>>);                                           \
    template OpPtr<T> transpose<T>(OpPtr<T>);                                                                          \
    template OpPtr<T> rank_one<T>(std::vector<T>, std::vector<T>);                                                     \
    template Matrix<T> to_dense<T>(const LinearOperator<T>&);
MESH_BEM_INST(double)
MESH_BEM_INST(cplx)

} // namespace mesh_tools::bem
