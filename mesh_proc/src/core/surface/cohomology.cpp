#include "cohomology.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <numbers>
#include <numeric>
#include <stdexcept>
#include <string>

namespace mesh_tools::proc
{

double linking_number(const std::vector<Eigen::Vector3d>& a, const std::vector<Eigen::Vector3d>& b)
{
    // Klenin & Langowski: Gauss linking integral as a sum of signed solid angles of the
    // quadrilaterals spanned by every pair of segments
    double total = 0;
    auto unit = [](const Eigen::Vector3d& v) -> Eigen::Vector3d {
        const double n = v.norm();
        return n > 0 ? Eigen::Vector3d(v / n) : Eigen::Vector3d::Zero();
    };
    auto asin_clamped = [](double x) { return std::asin(std::clamp(x, -1.0, 1.0)); };
    for (size_t i = 0; i < a.size(); ++i)
    {
        const Eigen::Vector3d p1 = a[i], p2 = a[(i + 1) % a.size()];
        for (size_t j = 0; j < b.size(); ++j)
        {
            const Eigen::Vector3d p3 = b[j], p4 = b[(j + 1) % b.size()];
            const Eigen::Vector3d r13 = p3 - p1, r14 = p4 - p1, r23 = p3 - p2, r24 = p4 - p2;
            const Eigen::Vector3d n1 = unit(r13.cross(r14)), n2 = unit(r14.cross(r24)), n3 = unit(r24.cross(r23)),
                                  n4 = unit(r23.cross(r13));
            const double omega = asin_clamped(n1.dot(n2)) + asin_clamped(n2.dot(n3)) + asin_clamped(n3.dot(n4)) +
                                 asin_clamped(n4.dot(n1));
            const double s = (p4 - p3).cross(p2 - p1).dot(r13);
            total += (s > 0 ? 1.0 : (s < 0 ? -1.0 : 0.0)) * omega;
        }
    }
    return total / (4 * std::numbers::pi);
}

Cochain loop_chain(const EdgeLoop& l, size_t nedges)
{
    Cochain c;
    c.value.assign(nedges, 0.0);
    for (size_t k = 0; k < l.edges.size(); ++k)
    {
        c.value[l.edges[k]] += l.orient[k];
    }
    return c;
}

double period(const Cochain& z, const Cochain& chain)
{
    double s = 0;
    for (size_t e = 0; e < z.value.size(); ++e)
    {
        s += z.value[e] * chain.value[e];
    }
    return s;
}

std::vector<Eigen::Vector3d> pushed_loop(const Mesh64& m, const SurfaceTopology& t, const EdgeLoop& l, double offset)
{
    std::vector<Eigen::Vector3d> pts;
    for (int64_t v : l.nodes)
    {
        Eigen::Vector3d n = Eigen::Vector3d::Zero();
        double h = 0;
        int cnt = 0;
        for (int64_t c : t.node_cells[v])
        {
            const CellRef ref = t.cells[c];
            n += cell_measure(m, ref) * cell_normal(m, ref);
            h += cell_diameter(m, ref);
            ++cnt;
        }
        const Eigen::Vector3d x(m.points[3 * v], m.points[3 * v + 1], m.points[3 * v + 2]);
        pts.push_back(x + (offset * h / cnt) * n.normalized());
    }
    return pts;
}

namespace
{
void check(bool ok, const std::string& what)
{
    if (!ok)
    {
        throw std::runtime_error(what);
    }
}
} // namespace

namespace
{
// rational null space of a small integer matrix (rows x cols), as integer vectors
std::vector<std::vector<int>> integer_null_space(std::vector<std::vector<double>> A, int cols)
{
    const int rows = int(A.size());
    std::vector<int> pivot_col;
    int r = 0;
    for (int c = 0; c < cols && r < rows; ++c)
    {
        int p = -1;
        double best = 1e-9;
        for (int i = r; i < rows; ++i)
        {
            if (std::abs(A[i][c]) > best)
            {
                best = std::abs(A[i][c]), p = i;
            }
        }
        if (p < 0)
        {
            continue;
        }
        std::swap(A[r], A[p]);
        const double d = A[r][c];
        for (auto& v : A[r])
        {
            v /= d;
        }
        for (int i = 0; i < rows; ++i)
        {
            if (i != r && std::abs(A[i][c]) > 0)
            {
                const double f = A[i][c];
                for (int j = 0; j < cols; ++j)
                {
                    A[i][j] -= f * A[r][j];
                }
            }
        }
        pivot_col.push_back(c);
        ++r;
    }
    std::vector<std::vector<int>> basis;
    for (int c = 0; c < cols; ++c)
    {
        if (std::find(pivot_col.begin(), pivot_col.end(), c) != pivot_col.end())
        {
            continue;
        }
        std::vector<double> v(cols, 0.0);
        v[c] = 1.0;
        for (size_t k = 0; k < pivot_col.size(); ++k)
        {
            v[pivot_col[k]] = -A[k][c];
        }
        // scale to integers (entries are rationals with small denominators)
        double scale = 1;
        for (int d = 1; d <= 64; ++d)
        {
            bool ok = true;
            for (double x : v)
            {
                ok = ok && std::abs(x * d - std::round(x * d)) < 1e-6;
            }
            if (ok)
            {
                scale = d;
                break;
            }
        }
        std::vector<int> iv(cols);
        for (int j = 0; j < cols; ++j)
        {
            iv[j] = int(std::lround(v[j] * scale));
        }
        basis.push_back(iv);
    }
    return basis;
}
} // namespace

SurfaceCohomology surface_cohomology(const SurfaceTopology& t)
{
    check(t.dim == 3, "surface cohomology needs a surface (triangles / quads)");
    check(t.boundary_edges.empty() && t.nonmanifold_edges.empty(), "surface must be closed and manifold");
    check(t.consistently_oriented, "surface must be consistently oriented");
    SurfaceCohomology s;
    const size_t ne = t.edges.size(), nv = t.num_nodes, nc = t.num_cells();

    // 1. primal spanning forest T (BFS over edges), parent pointers per node
    std::vector<int64_t> parent_edge(nv, -2), parent_node(nv, -1), depth(nv, 0);
    std::vector<char> in_tree(ne, 0);
    std::vector<std::vector<int64_t>> node_edges(nv);
    for (size_t e = 0; e < ne; ++e)
    {
        node_edges[t.edges[e][0]].push_back(int64_t(e));
        node_edges[t.edges[e][1]].push_back(int64_t(e));
    }
    for (size_t root = 0; root < nv; ++root)
    {
        if (parent_edge[root] != -2 || t.node_cells[root].size() == 0)
        {
            continue;
        }
        parent_edge[root] = -1;
        std::deque<int64_t> q{int64_t(root)};
        while (!q.empty())
        {
            const int64_t v = q.front();
            q.pop_front();
            for (int64_t e : node_edges[v])
            {
                const int64_t w = t.edges[e][0] == v ? t.edges[e][1] : t.edges[e][0];
                if (parent_edge[w] != -2)
                {
                    continue;
                }
                parent_edge[w] = e;
                parent_node[w] = v;
                depth[w] = depth[v] + 1;
                in_tree[e] = 1;
                q.push_back(w);
            }
        }
    }
    // 2. dual spanning forest C over faces, crossing only non-tree edges
    std::vector<int64_t> face_parent_edge(nc, -2), face_parent(nc, -1);
    std::vector<char> in_cotree(ne, 0);
    std::vector<int64_t> face_order; // BFS order (for peeling in reverse)
    for (size_t root = 0; root < nc; ++root)
    {
        if (face_parent_edge[root] != -2)
        {
            continue;
        }
        face_parent_edge[root] = -1;
        std::deque<int64_t> q{int64_t(root)};
        while (!q.empty())
        {
            const int64_t f = q.front();
            q.pop_front();
            face_order.push_back(f);
            for (int k = 0; k < t.loops[f].num_nodes; ++k)
            {
                const int64_t e = t.cell_edges[f][k];
                if (in_tree[e])
                {
                    continue;
                }
                for (int64_t g : t.edge_cells[e])
                {
                    if (face_parent_edge[g] == -2)
                    {
                        face_parent_edge[g] = e;
                        face_parent[g] = f;
                        in_cotree[e] = 1;
                        q.push_back(g);
                    }
                }
            }
        }
    }
    // 3. leftover edges -> generator loops: edge (a -> b) + tree path b -> a
    std::vector<int64_t> leftover;
    for (size_t e = 0; e < ne; ++e)
    {
        if (!in_tree[e] && !in_cotree[e])
        {
            leftover.push_back(int64_t(e));
        }
    }
    s.genus = int(leftover.size()) / 2;
    for (int64_t e0 : leftover)
    {
        EdgeLoop l;
        const int64_t a = t.edges[e0][0], b = t.edges[e0][1];
        // path from b up to the common ancestor, then down to a
        std::vector<int64_t> up_b, up_a; // nodes
        int64_t x = b, y = a;
        std::vector<int64_t> eb, ea;
        while (depth[x] > depth[y])
        {
            eb.push_back(parent_edge[x]), up_b.push_back(x), x = parent_node[x];
        }
        while (depth[y] > depth[x])
        {
            ea.push_back(parent_edge[y]), up_a.push_back(y), y = parent_node[y];
        }
        while (x != y)
        {
            eb.push_back(parent_edge[x]), up_b.push_back(x), x = parent_node[x];
            ea.push_back(parent_edge[y]), up_a.push_back(y), y = parent_node[y];
        }
        // loop: a -e0-> b -> ... -> lca -> ... -> a
        l.nodes.push_back(a);
        l.edges.push_back(e0);
        l.orient.push_back(+1);
        int64_t cur = b;
        for (size_t k = 0; k < eb.size(); ++k)
        {
            l.nodes.push_back(cur);
            const int64_t e = eb[k];
            l.edges.push_back(e);
            l.orient.push_back(t.edges[e][0] == cur ? +1 : -1);
            cur = t.edges[e][0] == cur ? t.edges[e][1] : t.edges[e][0];
        }
        for (size_t k = ea.size(); k-- > 0;)
        {
            l.nodes.push_back(cur);
            const int64_t e = ea[k];
            l.edges.push_back(e);
            l.orient.push_back(t.edges[e][0] == cur ? +1 : -1);
            cur = t.edges[e][0] == cur ? t.edges[e][1] : t.edges[e][0];
        }
        check(cur == a, "tree-cotree: loop does not close");
        s.generators.push_back(std::move(l));
    }

    // 4. dual cochains: z_i = 1 on leftover edge i, 0 on the other leftovers and on tree
    //    edges; cotree edges follow from closedness, peeling the dual tree from its leaves
    for (size_t i = 0; i < leftover.size(); ++i)
    {
        Cochain z;
        z.value.assign(ne, 0.0);
        z.value[leftover[i]] = 1.0;
        for (size_t k = face_order.size(); k-- > 0;)
        {
            const int64_t f = face_order[k];
            const int64_t pe = face_parent_edge[f];
            if (pe < 0)
            {
                continue; // the root: its constraint holds automatically on a closed surface
            }
            // sum over the boundary of f of sign * z = 0, solve for the parent edge
            double sum = 0, sp = 0;
            for (int j = 0; j < t.loops[f].num_nodes; ++j)
            {
                const int64_t e = t.cell_edges[f][j];
                if (e == pe)
                {
                    sp = t.cell_edge_sign[f][j];
                }
                else
                {
                    sum += t.cell_edge_sign[f][j] * z.value[e];
                }
            }
            z.value[pe] = -sum / sp;
        }
        s.dual.push_back(std::move(z));
    }
    return s;
}

LoopClassification classify_loops(const Mesh64& m, const SurfaceTopology& t, const SurfaceCohomology& c)
{
    check(c.generators.size() == 2 * size_t(c.genus) && c.dual.size() == c.generators.size(),
          "classify_loops: needs 2g generators and their dual cochains");
    LoopClassification s;
    const size_t ne = t.edges.size();
    const int genus = c.genus;

    // 5. classification by linking numbers of pushed-off copies
    const int n2 = int(c.generators.size());
    std::vector<std::vector<Eigen::Vector3d>> inner, outer;
    for (const auto& l : c.generators)
    {
        inner.push_back(pushed_loop(m, t, l, -0.2));
        outer.push_back(pushed_loop(m, t, l, +0.2));
    }
    s.linking.assign(n2, std::vector<int>(n2, 0));
    std::vector<std::vector<double>> L(n2, std::vector<double>(n2)), LT(n2, std::vector<double>(n2));
    for (int i = 0; i < n2; ++i)
    {
        for (int j = 0; j < n2; ++j)
        {
            const double lk = linking_number(inner[i], outer[j]);
            check(std::abs(lk - std::round(lk)) < 1e-3, "linking number is not an integer: mesh too coarse?");
            s.linking[i][j] = int(std::lround(lk));
            L[i][j] = s.linking[i][j];
            LT[j][i] = s.linking[i][j];
        }
    }
    s.inside_bounding = integer_null_space(LT, n2); // x^T L = 0  <=>  L^T x = 0
    s.outside_bounding = integer_null_space(L, n2); // L y = 0
    check(int(s.inside_bounding.size()) == genus && int(s.outside_bounding.size()) == genus,
          "loop classification failed (unexpected linking matrix)");
    auto chain_of = [&](const std::vector<int>& coeff) {
        Cochain chain;
        chain.value.assign(ne, 0.0);
        for (int j = 0; j < n2; ++j)
        {
            if (coeff[j])
            {
                const Cochain lj = loop_chain(c.generators[j], ne);
                for (size_t e = 0; e < ne; ++e)
                {
                    chain.value[e] += coeff[j] * lj.value[e];
                }
            }
        }
        return chain;
    };
    for (const auto& v : s.inside_bounding)
    {
        s.inside_chains.push_back(chain_of(v));
    }
    for (const auto& v : s.outside_bounding)
    {
        s.outside_chains.push_back(chain_of(v));
    }

    // 6. current fields: Z_a = sum_i c_i z_i with prescribed periods. Since
    //    z_i(generator_j) = delta_ij, the period of Z on a combination x is x . c
    for (int a = 0; a < genus; ++a)
    {
        std::vector<std::vector<double>> M(n2, std::vector<double>(n2 + 1, 0.0));
        for (int b = 0; b < genus; ++b)
        {
            for (int j = 0; j < n2; ++j)
            {
                M[b][j] = s.inside_bounding[b][j];
            }
            M[b][n2] = (a == b) ? 1.0 : 0.0;
            for (int j = 0; j < n2; ++j)
            {
                M[genus + b][j] = s.outside_bounding[b][j];
            }
        }
        // Gaussian elimination with partial pivoting
        for (int c = 0; c < n2; ++c)
        {
            int p = c;
            for (int i = c + 1; i < n2; ++i)
            {
                if (std::abs(M[i][c]) > std::abs(M[p][c]))
                {
                    p = i;
                }
            }
            std::swap(M[c], M[p]);
            check(std::abs(M[c][c]) > 1e-12, "cohomology: singular period system");
            for (int i = 0; i < n2; ++i)
            {
                if (i != c)
                {
                    const double f = M[i][c] / M[c][c];
                    for (int j = c; j <= n2; ++j)
                    {
                        M[i][j] -= f * M[c][j];
                    }
                }
            }
        }
        Cochain Z;
        Z.value.assign(ne, 0.0);
        for (int i = 0; i < n2; ++i)
        {
            const double ci = M[i][n2] / M[i][i];
            for (size_t e = 0; e < ne; ++e)
            {
                Z.value[e] += ci * c.dual[i].value[e];
            }
        }
        s.current_fields.push_back(std::move(Z));
    }
    return s;
}

} // namespace mesh_tools::proc
