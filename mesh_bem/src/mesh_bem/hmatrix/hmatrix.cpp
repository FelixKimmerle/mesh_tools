#include "hmatrix.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <numeric>
#include <unordered_map>

#include <mesh_bem/core/profile.hpp>

#include <mesh_bem/core/omp.hpp>

namespace mesh_tools::bem
{

// ------------------------------------------------------------------ cluster tree

ClusterTree build_cluster_tree(const std::vector<Vec3>& points, const std::vector<double>& radius, int leaf_size)
{
    ClusterTree t;
    const int n = int(points.size());
    t.perm.resize(n);
    std::iota(t.perm.begin(), t.perm.end(), 0);
    // recursive bisection at the median of the longest box side
    struct Job
    {
        int node;
    };
    t.nodes.push_back({0, n});
    std::vector<int> stack{0};
    while (!stack.empty())
    {
        const int id = stack.back();
        stack.pop_back();
        auto& nd = t.nodes[id];
        Vec3 lo = vec3(1e300, 1e300, 1e300), hi = vec3(-1e300, -1e300, -1e300);
        Vec3 clo = lo, chi = hi; // box of the centers only, for splitting
        for (int k = nd.begin; k < nd.end; ++k)
        {
            const Vec3& p = points[t.perm[k]];
            const double r = radius.empty() ? 0.0 : radius[t.perm[k]];
            for (int d = 0; d < 3; ++d)
            {
                lo[d] = std::min(lo[d], p[d] - r), hi[d] = std::max(hi[d], p[d] + r);
                clo[d] = std::min(clo[d], p[d]), chi[d] = std::max(chi[d], p[d]);
            }
        }
        if (nd.begin == nd.end)
        {
            lo = hi = Vec3{};
        }
        nd.lo = lo, nd.hi = hi;
        if (nd.end - nd.begin <= leaf_size)
        {
            continue;
        }
        int axis = 0;
        for (int d = 1; d < 3; ++d)
        {
            if (chi[d] - clo[d] > chi[axis] - clo[axis])
            {
                axis = d;
            }
        }
        const int mid = (nd.begin + nd.end) / 2;
        std::nth_element(t.perm.begin() + nd.begin, t.perm.begin() + mid, t.perm.begin() + nd.end,
                         [&](int a, int b) { return points[a][axis] < points[b][axis]; });
        const int b = nd.begin, e = nd.end;
        const int c0 = int(t.nodes.size());
        t.nodes.push_back({b, mid});
        t.nodes.push_back({mid, e});
        t.nodes[id].child[0] = c0;
        t.nodes[id].child[1] = c0 + 1;
        stack.push_back(c0);
        stack.push_back(c0 + 1);
    }
    return t;
}

static double box_distance(const ClusterTree::Node& a, const ClusterTree::Node& b)
{
    double s = 0;
    for (int d = 0; d < 3; ++d)
    {
        const double g = std::max({0.0, a.lo[d] - b.hi[d], b.lo[d] - a.hi[d]});
        s += g * g;
    }
    return std::sqrt(s);
}

// ------------------------------------------------------------------ ACA

template <class T>
bool aca(int m, int n, const std::function<void(int, T*)>& get_row, const std::function<void(int, T*)>& get_col,
         double eps, int max_rank, Matrix<T>& U, Matrix<T>& V, double abs_tol)
{
    // abs_tol: absolute bound for the Frobenius error of this block (0: only relative). A
    // row whose largest residual entry is below abs_tol / sqrt(m n) counts as zero.
    const double negligible_entry = abs_tol / std::sqrt(double(m) * n);
    // Columns of U / V are collected in vectors and copied at the end.
    std::vector<std::vector<T>> us, vs;
    std::vector<char> row_used(m, 0), col_used(n, 0);
    std::vector<T> row(n), col(m);
    double frob2 = 0; // ||sum_l u_l v_l^T||_F^2, updated incrementally
    int i_star = 0;
    int tries = 0;
    const int max_k = std::min({max_rank, m, n});
    while (int(us.size()) < max_k)
    {
        // residual row i*: A(i*, :) - sum_l u_l(i*) v_l
        row_used[i_star] = 1;
        get_row(i_star, row.data());
        for (size_t l = 0; l < us.size(); ++l)
        {
            for (int j = 0; j < n; ++j)
            {
                row[j] -= us[l][i_star] * vs[l][j];
            }
        }
        int j_star = -1;
        double best = 0;
        for (int j = 0; j < n; ++j)
        {
            if (!col_used[j] && std::abs(row[j]) > best)
            {
                best = std::abs(row[j]), j_star = j;
            }
        }
        if (j_star < 0 || best <= negligible_entry)
        {
            // zero row: try another unused row; give up after a few
            if (++tries > 8)
            {
                break;
            }
            int next = -1;
            for (int i = 0; i < m; ++i)
            {
                if (!row_used[i])
                {
                    next = i;
                    break;
                }
            }
            if (next < 0)
            {
                break;
            }
            i_star = next;
            continue;
        }
        col_used[j_star] = 1;
        const T pivot = row[j_star];
        std::vector<T> v(n);
        for (int j = 0; j < n; ++j)
        {
            v[j] = row[j] / pivot;
        }
        // residual column j*
        get_col(j_star, col.data());
        for (size_t l = 0; l < us.size(); ++l)
        {
            for (int i = 0; i < m; ++i)
            {
                col[i] -= us[l][i] * vs[l][j_star];
            }
        }
        std::vector<T> u(col.begin(), col.end());
        // ||S_k||^2 = ||S_{k-1}||^2 + 2 Re sum_l (u_l^H u)(v_l^H v) + |u|^2 |v|^2
        double nu = 0, nv = 0;
        for (const auto& a : u)
        {
            nu += abs2(a);
        }
        for (const auto& a : v)
        {
            nv += abs2(a);
        }
        double cross = 0;
        for (size_t l = 0; l < us.size(); ++l)
        {
            T a{}, b{};
            for (int i = 0; i < m; ++i)
            {
                a += conj_if(us[l][i]) * u[i];
            }
            for (int j = 0; j < n; ++j)
            {
                b += conj_if(vs[l][j]) * v[j];
            }
            cross += std::real(a * b);
        }
        frob2 += 2 * cross + nu * nv;
        us.push_back(std::move(u));
        vs.push_back(std::move(v));
        // next pivot row: largest entry of the new column among unused rows
        best = 0;
        i_star = -1;
        for (int i = 0; i < m; ++i)
        {
            if (!row_used[i] && std::abs(us.back()[i]) > best)
            {
                best = std::abs(us.back()[i]), i_star = i;
            }
        }
        if (std::sqrt(nu * nv) <= std::max(eps * std::sqrt(std::abs(frob2)), abs_tol))
        {
            break;
        }
        if (i_star < 0)
        {
            break;
        }
    }
    const int k = int(us.size());
    U = Matrix<T>(m, k);
    V = Matrix<T>(n, k);
    for (int l = 0; l < k; ++l)
    {
        std::copy(us[l].begin(), us[l].end(), U.col(l));
        std::copy(vs[l].begin(), vs[l].end(), V.col(l));
    }
    return k < max_k || k == std::min(m, n);
}

// truncate U V^T to accuracy eps: U V^T = Qu Ru (Qv Rv)^T, SVD of Ru Rv^T
template <class T> static void recompress(Matrix<T>& U, Matrix<T>& V, double eps, double abs_tol = 0)
{
    if (U.cols == 0)
    {
        return;
    }
    Matrix<T> Qu, Ru, Qv, Rv;
    qr(U, Qu, Ru);
    qr(V, Qv, Rv);
    const Matrix<T> C = matmul(Ru, transpose(Rv));
    Matrix<T> W, Z;
    std::vector<double> s;
    svd(C, W, s, Z);
    int k = 0;
    while (k < int(s.size()) && s[k] > std::max(eps * s[0], abs_tol))
    {
        ++k;
    }
    if (k == 0)
    {
        // the whole block is below the tolerance: rank 0
        U = Matrix<T>(U.rows, 0);
        V = Matrix<T>(V.rows, 0);
        return;
    }
    // U V^T = Qu W S Z^H Qv^T = (Qu W S) (Qv conj(Z))^T
    Matrix<T> Wk(W.rows, k), Zk(Z.rows, k);
    for (int l = 0; l < k; ++l)
    {
        for (int i = 0; i < W.rows; ++i)
        {
            Wk(i, l) = W(i, l) * s[l];
        }
    }
    for (int l = 0; l < k; ++l)
    {
        for (int i = 0; i < Z.rows; ++i)
        {
            Zk(i, l) = conj_if(Z(i, l));
        }
    }
    U = matmul(Qu, Wk);
    V = matmul(Qv, Zk);
}

// ------------------------------------------------------------------ H-matrix

template <class T> HMatrix<T>::HMatrix(EvaluatorPtr<T> op, const HMatrixOptions& opt)
{
    profile::Scope scope("H-matrix " + std::to_string(op->rows()) + "x" + std::to_string(op->cols()));
    const auto t0 = std::chrono::steady_clock::now();
    rows_ = op->rows();
    cols_ = op->cols();
    opt_ = opt;
    const Space& te = op->test_space();
    const Space& tr = op->trial_space();
    rtree_ = build_cluster_tree(te.dof_points, te.dof_radius, opt.leaf_size);
    ctree_ = build_cluster_tree(tr.dof_points, tr.dof_radius, opt.leaf_size);

    // block partition: recursive descent over pairs of clusters
    std::vector<std::pair<int, int>> todo{{0, 0}};
    std::vector<std::pair<std::pair<int, int>, bool>> leaves;
    std::vector<double> leaf_distance; // cluster box distance of each leaf block
    while (!todo.empty())
    {
        auto [a, b] = todo.back();
        todo.pop_back();
        const auto& ra = rtree_.nodes[a];
        const auto& cb = ctree_.nodes[b];
        if (ra.begin == ra.end || cb.begin == cb.end)
        {
            continue;
        }
        const double dist = box_distance(ra, cb);
        const bool admissible = std::min(ra.diameter(), cb.diameter()) <= opt.eta * dist;
        if (admissible)
        {
            leaves.push_back({{a, b}, true});
            leaf_distance.push_back(dist);
            continue;
        }
        if (ra.leaf() && cb.leaf())
        {
            leaves.push_back({{a, b}, false});
            leaf_distance.push_back(dist);
            continue;
        }
        // not admissible and not small: refine both clusters (or the one that can be)
        const int na = ra.leaf() ? 1 : 2, nb = cb.leaf() ? 1 : 2;
        for (int i = 0; i < na; ++i)
        {
            for (int j = 0; j < nb; ++j)
            {
                todo.push_back({ra.leaf() ? a : ra.child[i], cb.leaf() ? b : cb.child[j]});
            }
        }
    }

    // ---------------------------------------------------------------- block types
    // Dense evaluation (one pass over cell pairs, below) for inadmissible blocks and for
    // admissible blocks too small for ACA to pay off. The break-even size depends on the
    // price of a single entry: a P0 x P0 entry is one pair of cells, a P1 or RWG entry
    // couples all cells around a node / an edge.
    const bool cheap_entries = te.kind == SpaceKind::P0 && tr.kind == SpaceKind::P0;
    const int aca_min = opt.aca_min_size > 0 ? opt.aca_min_size : (cheap_entries ? 40 : 128);
    const size_t num_blocks = leaves.size();
    blocks_.resize(num_blocks);
    std::vector<char> dense_pass(num_blocks, 0), zero_block(num_blocks, 0);
    const double decay = op->decay_rate();
    for (size_t k = 0; k < num_blocks; ++k)
    {
        const auto& ra = rtree_.nodes[leaves[k].first.first];
        const auto& cb = ctree_.nodes[leaves[k].first.second];
        Block& blk = blocks_[k];
        blk.r0 = ra.begin;
        blk.r1 = ra.end;
        blk.c0 = cb.begin;
        blk.c1 = cb.end;
        blk.admissible = leaves[k].second;
        const int m = ra.end - ra.begin, n = cb.end - cb.begin;
        // decayed kernel: exp(-decay * dist) far below the tolerance, the block is zero
        zero_block[k] = leaves[k].second && decay * leaf_distance[k] > std::log(100.0 / opt.eps);
        dense_pass[k] = !zero_block[k] && (!leaves[k].second || std::min(m, n) < aca_min);
        if (dense_pass[k])
        {
            blk.D = Matrix<T>(m, n);
        }
    }

    // ---------------------------------------------------------------- dense pass
    // Every block is a union of (row leaf x column leaf) tiles. Map each tile of a densely
    // evaluated block to that block, then integrate every pair of cells that touches such a
    // tile exactly once and scatter its local matrix into the blocks.
    {
        profile::Scope dense_scope("near field (cell pairs)");
        auto leaf_index = [](const ClusterTree& tree) {
            std::vector<int> of_position(tree.perm.size(), -1);
            int count = 0;
            for (const auto& node : tree.nodes)
            {
                if (node.leaf() && node.end > node.begin)
                {
                    for (int p = node.begin; p < node.end; ++p)
                    {
                        of_position[p] = count;
                    }
                    ++count;
                }
            }
            return std::make_pair(of_position, count);
        };
        const auto [row_leaf_of_position, num_row_leaves] = leaf_index(rtree_);
        const auto [col_leaf_of_position, num_col_leaves] = leaf_index(ctree_);
        std::vector<int> row_position(rows_), col_position(cols_);
        for (int p = 0; p < rows_; ++p)
        {
            row_position[rtree_.perm[p]] = p;
        }
        for (int p = 0; p < cols_; ++p)
        {
            col_position[ctree_.perm[p]] = p;
        }
        std::unordered_map<std::int64_t, int> tile_block;
        std::vector<std::vector<int>> partner_col_leaves(num_row_leaves);
        std::vector<std::pair<int, int>> col_leaf_range(num_col_leaves); // positions
        for (const auto& node : ctree_.nodes)
        {
            if (node.leaf() && node.end > node.begin)
            {
                col_leaf_range[col_leaf_of_position[node.begin]] = {node.begin, node.end};
            }
        }
        for (size_t k = 0; k < num_blocks; ++k)
        {
            if (!dense_pass[k])
            {
                continue;
            }
            const Block& blk = blocks_[k];
            for (int p = blk.r0; p < blk.r1;)
            {
                const int rl = row_leaf_of_position[p];
                for (int q = blk.c0; q < blk.c1;)
                {
                    const int cl = col_leaf_of_position[q];
                    tile_block[std::int64_t(rl) * num_col_leaves + cl] = int(k);
                    partner_col_leaves[rl].push_back(cl);
                    q = col_leaf_range[cl].second;
                }
                // next row leaf
                const int start = p;
                while (p < blk.r1 && row_leaf_of_position[p] == row_leaf_of_position[start])
                {
                    ++p;
                }
            }
        }
        const int num_test_slots = int(te.cells.size());
        // trial cells touching a column leaf that is paired with a row leaf of a's dofs
        auto candidates_of = [&](int a, std::vector<char>& marked, std::vector<int>& candidates) {
            candidates.clear();
            const int num_test = te.nlocal(a);
            for (int i = 0; i < num_test; ++i)
            {
                const int dof = te.dofs[a][i];
                if (dof < 0)
                {
                    continue;
                }
                for (int cl : partner_col_leaves[row_leaf_of_position[row_position[dof]]])
                {
                    for (int q = col_leaf_range[cl].first; q < col_leaf_range[cl].second; ++q)
                    {
                        for (int b : tr.dof_slots[ctree_.perm[q]])
                        {
                            if (!marked[b])
                            {
                                marked[b] = 1;
                                candidates.push_back(b);
                            }
                        }
                    }
                }
            }
            for (int b : candidates)
            {
                marked[b] = 0;
            }
        };
        // add the local matrix of (a, b) to the dense blocks its entries belong to
        auto scatter = [&](int a, int b, const T* local) {
            const int num_test = te.nlocal(a);
            const int num_trial = tr.nlocal(b);
            for (int i = 0; i < num_test; ++i)
            {
                const int row_dof = te.dofs[a][i];
                if (row_dof < 0)
                {
                    continue;
                }
                const int rp = row_position[row_dof];
                const std::int64_t row_key = std::int64_t(row_leaf_of_position[rp]) * num_col_leaves;
                for (int j = 0; j < num_trial; ++j)
                {
                    const int col_dof = tr.dofs[b][j];
                    if (col_dof < 0)
                    {
                        continue;
                    }
                    const int cp = col_position[col_dof];
                    const auto it = tile_block.find(row_key + col_leaf_of_position[cp]);
                    if (it == tile_block.end())
                    {
                        continue; // this entry belongs to an ACA block
                    }
                    Block& blk = blocks_[it->second];
                    T& entry = blk.D(rp - blk.r0, cp - blk.c0);
                    const T value = local[i * num_trial + j];
                    // two test cells sharing a node write the same entries
                    if constexpr (is_complex_v<T>)
                    {
                        double* parts = reinterpret_cast<double*>(&entry);
#pragma omp atomic
                        parts[0] += value.real();
#pragma omp atomic
                        parts[1] += value.imag();
                    }
                    else
                    {
#pragma omp atomic
                        entry += value;
                    }
                }
            }
        };
        if (!op->offloads())
        {
            // CPU: integrate and scatter pair by pair
#pragma omp parallel
            {
                std::vector<char> marked(tr.cells.size(), 0);
                std::vector<int> candidates;
                T local[16];
#pragma omp for schedule(dynamic, 8)
                for (int a = 0; a < num_test_slots; ++a)
                {
                    candidates_of(a, marked, candidates);
                    for (int b : candidates)
                    {
                        op->local_matrix(a, b, local);
                        scatter(a, b, local);
                    }
                }
            }
        }
        else
        {
            // GPU: batches of about `batch` pairs (test cells in order). The number of
            // candidates per test cell first, then per batch: list the pairs, integrate them
            // (GPU + CPU for the touching ones), scatter on the CPU.
            constexpr size_t batch = size_t(1) << 19;
            std::vector<size_t> num_candidates(num_test_slots + 1, 0);
#pragma omp parallel
            {
                std::vector<char> marked(tr.cells.size(), 0);
                std::vector<int> candidates;
#pragma omp for schedule(dynamic, 8)
                for (int a = 0; a < num_test_slots; ++a)
                {
                    candidates_of(a, marked, candidates);
                    num_candidates[a + 1] = candidates.size();
                }
            }
            std::partial_sum(num_candidates.begin(), num_candidates.end(), num_candidates.begin());
            std::vector<SlotPair> pairs;
            std::vector<T> values;
            for (int a0 = 0; a0 < num_test_slots;)
            {
                int a1 = a0 + 1;
                while (a1 < num_test_slots && num_candidates[a1 + 1] - num_candidates[a0] <= batch)
                {
                    ++a1;
                }
                const size_t base = num_candidates[a0];
                pairs.resize(num_candidates[a1] - base);
                std::optional<profile::Scope> list_scope;
list_scope.emplace("list pairs");
#pragma omp parallel
                {
                    std::vector<char> marked(tr.cells.size(), 0);
                    std::vector<int> candidates;
#pragma omp for schedule(dynamic, 8)
                    for (int a = a0; a < a1; ++a)
                    {
                        candidates_of(a, marked, candidates);
                        for (size_t c = 0; c < candidates.size(); ++c)
                        {
                            pairs[num_candidates[a] - base + c] = {a, candidates[c]};
                        }
                    }
                }
                list_scope.reset();
                values.resize(pairs.size() * local_matrix_capacity);
                {
                    profile::Scope integrate_scope("integrate (GPU + CPU)");
                    op->local_matrices(pairs, values.data());
                }
                std::optional<profile::Scope> scatter_scope;
scatter_scope.emplace("scatter");
#pragma omp parallel for schedule(dynamic, 8)
                for (int a = a0; a < a1; ++a)
                {
                    for (size_t k = num_candidates[a] - base; k < num_candidates[a + 1] - base; ++k)
                    {
                        scatter(a, pairs[k].trial, values.data() + k * local_matrix_capacity);
                    }
                }
                scatter_scope.reset();
                a0 = a1;
            }
        }
    }

    // ---------------------------------------------------------------- tolerance
    // The accuracy target is global, ||A - H||_F <= eps ||A||_F, not per block: a block may
    // have an absolute error of eps * (typical near-field entry) * sqrt(m n). Far blocks of a
    // decaying kernel (eddy currents: exp(-r / delta)) then get rank 0 or 1 instead of the
    // rank that would resolve their own tiny entries to relative accuracy eps.
    double entry_rms = 0;
    if (opt.global_tolerance)
    {
        double sum = 0;
        size_t count = 0;
        for (size_t k = 0; k < num_blocks; ++k)
        {
            if (leaves[k].second)
            {
                continue;
            }
            for (const T& v : blocks_[k].D.data)
            {
                sum += abs2(v);
            }
            count += blocks_[k].D.data.size();
        }
        entry_rms = count ? std::sqrt(sum / count) : 0.0;
    }
    auto block_tolerance = [&](int m, int n) { return opt.eps * entry_rms * std::sqrt(double(m) * n); };

    // ---------------------------------------------------------------- low rank blocks
    // biggest first for load balance
    std::vector<int> order(num_blocks);
    std::iota(order.begin(), order.end(), 0);
    auto block_size = [&](int k) { return size_t(blocks_[k].r1 - blocks_[k].r0) * (blocks_[k].c1 - blocks_[k].c0); };
    std::sort(order.begin(), order.end(), [&](int x, int y) { return block_size(x) > block_size(y); });
    {
        profile::Scope aca_scope("low rank blocks (ACA)");
#pragma omp parallel for schedule(dynamic, 1)
        for (size_t q = 0; q < order.size(); ++q)
        {
            const int k = order[q];
            if (!leaves[k].second)
            {
                continue; // inadmissible: already complete
            }
            Block& blk = blocks_[k];
            if (zero_block[k])
            {
                blk.low_rank = true;
                blk.U = Matrix<T>(blk.r1 - blk.r0, 0);
                blk.V = Matrix<T>(blk.c1 - blk.c0, 0);
#pragma omp atomic
                ++stats_.zero_blocks;
                continue;
            }
            const std::span<const int> I(rtree_.perm.data() + blk.r0, blk.r1 - blk.r0);
            const std::span<const int> J(ctree_.perm.data() + blk.c0, blk.c1 - blk.c0);
            const int m = int(I.size()), n = int(J.size());
            const int cap = std::min(opt.max_rank, std::min(m, n) / 2);
            Matrix<T> U, V;
            bool converged = false;
            if (dense_pass[k])
            {
                // compress the dense block (ACA on stored entries, then QR + SVD)
                const Matrix<T>& D = blk.D;
                auto get_row = [&](int i, T* row) {
                    for (int j = 0; j < n; ++j)
                    {
                        row[j] = D(i, j);
                    }
                };
                auto get_col = [&](int j, T* col) { std::copy(D.col(j), D.col(j) + m, col); };
                converged = cap >= 1 && aca<T>(m, n, get_row, get_col, opt.eps, cap, U, V, block_tolerance(m, n));
            }
            else
            {
                auto get_row = [&](int i, T* row) { op->block(I.subspan(i, 1), J, row); };
                auto get_col = [&](int j, T* col) { op->block(I, J.subspan(j, 1), col); };
                converged = cap >= 1 && aca<T>(m, n, get_row, get_col, opt.eps, cap, U, V, block_tolerance(m, n));
            }
            if (converged && opt.recompress)
            {
                recompress(U, V, opt.eps, block_tolerance(m, n));
            }
            const bool worth_it = converged && size_t(U.cols) * (m + n) < size_t(m) * n;
            if (!dense_pass[k])
            {
#pragma omp atomic
                ++stats_.aca_blocks;
                if (!converged)
                {
#pragma omp atomic
                    ++stats_.aca_failures;
                }
                else
                {
#pragma omp atomic
                    stats_.aca_rank_sum += U.cols;
                }
            }
            if (worth_it)
            {
                blk.low_rank = true;
                blk.U = std::move(U);
                blk.V = std::move(V);
                blk.D = Matrix<T>();
            }
            else if (!dense_pass[k])
            {
                // ACA did not converge (or did not compress) on a large block: evaluate it densely
                blk.D = Matrix<T>(m, n);
                op->block(I, J, blk.D.data.data());
            }
        }
    }

    size_t stored = 0;
    for (const auto& b : blocks_)
    {
        if (b.low_rank)
        {
            ++stats_.lowrank_blocks;
            stored += size_t(b.U.cols) * (b.U.rows + b.V.rows);
            stats_.max_rank = std::max(stats_.max_rank, b.U.cols);
        }
        else
        {
            ++stats_.dense_blocks;
            stored += b.D.data.size();
        }
    }
    stats_.compression = double(stored) / (double(rows_) * cols_);
    stats_.bytes = stored * sizeof(T);
    profile::record_memory("H-matrix " + std::to_string(rows_) + "x" + std::to_string(cols_), stats_.bytes);
    stats_.assembly_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
}

template <class T> SparseEntries<T> HMatrix<T>::near_field(bool transposed) const
{
    // only the true near field (inadmissible blocks): admissible blocks stored densely
    // because they did not compress are far field and would only bloat the preconditioner
    auto is_near = [](const Block& blk) { return !blk.low_rank && !blk.admissible; };
    // largest near-field magnitude in each row and column (original numbering)
    std::vector<double> row_max(rows_, 0.0), col_max(cols_, 0.0);
    for (const Block& blk : blocks_)
    {
        if (!is_near(blk))
        {
            continue;
        }
        for (int j = 0; j < blk.D.cols; ++j)
        {
            for (int i = 0; i < blk.D.rows; ++i)
            {
                const double magnitude = std::abs(blk.D(i, j));
                double& rm = row_max[rtree_.perm[blk.r0 + i]];
                double& cm = col_max[ctree_.perm[blk.c0 + j]];
                rm = std::max(rm, magnitude);
                cm = std::max(cm, magnitude);
            }
        }
    }
    // keep a_ij if |a_ij| >= drop * min(max_k |a_ik|, max_k |a_kj|): the criterion is the
    // same for A and A^T, and entries this small do not change an incomplete factorisation
    const double drop = opt_.near_field_drop;
    auto keep = [&](int r, int c, const T& value) {
        return std::abs(value) >= drop * std::min(row_max[r], col_max[c]);
    };
    size_t count = 0;
    for (int pass = 0; pass < 2; ++pass) // pass 0 counts, pass 1 stores
    {
        SparseEntries<T> e;
        if (pass == 1)
        {
            e.rows = transposed ? cols_ : rows_;
            e.cols = transposed ? rows_ : cols_;
            e.row.reserve(count);
            e.col.reserve(count);
            e.value.reserve(count);
        }
        for (const Block& blk : blocks_)
        {
            if (!is_near(blk))
            {
                continue;
            }
            for (int j = 0; j < blk.D.cols; ++j)
            {
                for (int i = 0; i < blk.D.rows; ++i)
                {
                    const int r = rtree_.perm[blk.r0 + i], c = ctree_.perm[blk.c0 + j];
                    if (!keep(r, c, blk.D(i, j)))
                    {
                        continue;
                    }
                    if (pass == 0)
                    {
                        ++count;
                    }
                    else if (transposed)
                    {
                        e.add(c, r, blk.D(i, j));
                    }
                    else
                    {
                        e.add(r, c, blk.D(i, j));
                    }
                }
            }
        }
        if (pass == 1)
        {
            return e;
        }
    }
    return {};
}

template <class T> void HMatrix<T>::apply(const T* x, T* y) const
{
    multiply(x, y, false);
}

template <class T> void HMatrix<T>::apply_transpose(const T* x, T* y) const
{
    multiply(x, y, true);
}

// y = A x or y = A^T x (no conjugation): permute x into the cluster order, multiply block by
// block with one result buffer per thread, sum the buffers and permute back
template <class T> void HMatrix<T>::multiply(const T* x, T* y, bool transposed) const
{
    const ClusterTree& in_tree = transposed ? rtree_ : ctree_;
    const ClusterTree& out_tree = transposed ? ctree_ : rtree_;
    const int n_in = transposed ? rows_ : cols_, n_out = transposed ? cols_ : rows_;
    std::vector<T> xp(n_in);
    for (int k = 0; k < n_in; ++k)
    {
        xp[k] = x[in_tree.perm[k]];
    }
    const int nt = omp_get_max_threads();
    std::vector<std::vector<T>> yp(nt, std::vector<T>(n_out));
#pragma omp parallel
    {
        auto& yl = yp[omp_get_thread_num()];
        std::vector<T> tmp;
#pragma omp for schedule(dynamic, 4)
        for (size_t b = 0; b < blocks_.size(); ++b)
        {
            const Block& blk = blocks_[b];
            const T* xs = xp.data() + (transposed ? blk.r0 : blk.c0);
            T* ys = yl.data() + (transposed ? blk.c0 : blk.r0);
            if (blk.low_rank)
            {
                // A x = U (V^T x),  A^T x = V (U^T x)
                const Matrix<T>& first = transposed ? blk.U : blk.V;
                const Matrix<T>& second = transposed ? blk.V : blk.U;
                const int k = first.cols;
                tmp.assign(k, T{});
                for (int l = 0; l < k; ++l)
                {
                    const T* column = first.col(l);
                    T s{};
                    for (int j = 0; j < first.rows; ++j)
                    {
                        s += column[j] * xs[j];
                    }
                    tmp[l] = s;
                }
                for (int l = 0; l < k; ++l)
                {
                    const T* column = second.col(l);
                    for (int i = 0; i < second.rows; ++i)
                    {
                        ys[i] += column[i] * tmp[l];
                    }
                }
            }
            else if (!transposed)
            {
                for (int j = 0; j < blk.D.cols; ++j)
                {
                    const T* c = blk.D.col(j);
                    const T xj = xs[j];
                    for (int i = 0; i < blk.D.rows; ++i)
                    {
                        ys[i] += c[i] * xj;
                    }
                }
            }
            else
            {
                for (int j = 0; j < blk.D.cols; ++j)
                {
                    const T* c = blk.D.col(j);
                    T s{};
                    for (int i = 0; i < blk.D.rows; ++i)
                    {
                        s += c[i] * xs[i];
                    }
                    ys[j] += s;
                }
            }
        }
    }
    for (int t = 1; t < nt; ++t)
    {
        for (int i = 0; i < n_out; ++i)
        {
            yp[0][i] += yp[t][i];
        }
    }
    for (int k = 0; k < n_out; ++k)
    {
        y[out_tree.perm[k]] = yp[0][k];
    }
}

template class HMatrix<double>;
template class HMatrix<cplx>;
template bool aca<double>(int, int, const std::function<void(int, double*)>&, const std::function<void(int, double*)>&,
                          double, int, Matrix<double>&, Matrix<double>&, double);
template bool aca<cplx>(int, int, const std::function<void(int, cplx*)>&, const std::function<void(int, cplx*)>&,
                        double, int, Matrix<cplx>&, Matrix<cplx>&, double);

} // namespace mesh_tools::bem
