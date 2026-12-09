#include "cohomology.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <numeric>

namespace mesh_tools::bem
{

double linking_number(const std::vector<Vec3>& a, const std::vector<Vec3>& b)
{
    // Klenin & Langowski: Gauss linking integral as a sum of signed solid angles of the
    // quadrilaterals spanned by every pair of segments
    double total = 0;
    auto unit = [](const Vec3& v) {
        const double n = norm(v);
        return n > 0 ? (1.0 / n) * v : Vec3{};
    };
    auto asin_clamped = [](double x) { return std::asin(std::clamp(x, -1.0, 1.0)); };
    for (size_t i = 0; i < a.size(); ++i)
    {
        const Vec3 p1 = a[i], p2 = a[(i + 1) % a.size()];
        for (size_t j = 0; j < b.size(); ++j)
        {
            const Vec3 p3 = b[j], p4 = b[(j + 1) % b.size()];
            const Vec3 r13 = p3 - p1, r14 = p4 - p1, r23 = p3 - p2, r24 = p4 - p2;
            const Vec3 n1 = unit(cross(r13, r14)), n2 = unit(cross(r14, r24)), n3 = unit(cross(r24, r23)),
                       n4 = unit(cross(r23, r13));
            const double omega = asin_clamped(dot(n1, n2)) + asin_clamped(dot(n2, n3)) + asin_clamped(dot(n3, n4)) +
                                 asin_clamped(dot(n4, n1));
            const double s = dot(cross(p4 - p3, p2 - p1), r13);
            total += (s > 0 ? 1.0 : (s < 0 ? -1.0 : 0.0)) * omega;
        }
    }
    return total / (4 * pi);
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

std::vector<Vec3> pushed_loop(const Mesh& m, const Topology& t, const EdgeLoop& l, double offset)
{
    std::vector<Vec3> pts;
    for (int v : l.nodes)
    {
        Vec3 n{};
        double h = 0;
        int cnt = 0;
        for (int c : t.node_cells[v])
        {
            n += cell_measure(m, c) * cell_normal(m, c);
            h += cell_diameter(m, c);
            ++cnt;
        }
        pts.push_back(m.nodes[v] + (offset * h / cnt) * normalized(n));
    }
    return pts;
}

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

SurfaceCohomology surface_cohomology(const Mesh& m, const Topology& t)
{
    MESH_BEM_CHECK(m.dim == 3, "surface cohomology needs a 3D surface mesh");
    MESH_BEM_CHECK(t.boundary_edges.empty() && t.nonmanifold_edges.empty(), "surface must be closed and manifold");
    MESH_BEM_CHECK(t.consistently_oriented, "surface must be consistently oriented");
    SurfaceCohomology s;
    const size_t ne = t.edges.size(), nv = m.num_nodes(), nc = m.num_cells();

    // 1. primal spanning forest T (BFS over edges), parent pointers per node
    std::vector<int> parent_edge(nv, -2), parent_node(nv, -1), depth(nv, 0);
    std::vector<char> in_tree(ne, 0);
    std::vector<std::vector<int>> node_edges(nv);
    for (size_t e = 0; e < ne; ++e)
    {
        node_edges[t.edges[e][0]].push_back(int(e));
        node_edges[t.edges[e][1]].push_back(int(e));
    }
    for (size_t root = 0; root < nv; ++root)
    {
        if (parent_edge[root] != -2 || t.node_cells[root].size() == 0)
        {
            continue;
        }
        parent_edge[root] = -1;
        std::deque<int> q{int(root)};
        while (!q.empty())
        {
            const int v = q.front();
            q.pop_front();
            for (int e : node_edges[v])
            {
                const int w = t.edges[e][0] == v ? t.edges[e][1] : t.edges[e][0];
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
    std::vector<int> face_parent_edge(nc, -2), face_parent(nc, -1);
    std::vector<char> in_cotree(ne, 0);
    std::vector<int> face_order; // BFS order (for peeling in reverse)
    for (size_t root = 0; root < nc; ++root)
    {
        if (face_parent_edge[root] != -2)
        {
            continue;
        }
        face_parent_edge[root] = -1;
        std::deque<int> q{int(root)};
        while (!q.empty())
        {
            const int f = q.front();
            q.pop_front();
            face_order.push_back(f);
            for (int k = 0; k < m.nverts(f); ++k)
            {
                const int e = t.cell_edges[f][k];
                if (in_tree[e])
                {
                    continue;
                }
                for (int g : t.edge_cells[e])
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
    std::vector<int> leftover;
    for (size_t e = 0; e < ne; ++e)
    {
        if (!in_tree[e] && !in_cotree[e])
        {
            leftover.push_back(int(e));
        }
    }
    s.genus = int(leftover.size()) / 2;
    for (int e0 : leftover)
    {
        EdgeLoop l;
        const int a = t.edges[e0][0], b = t.edges[e0][1];
        // path from b up to the common ancestor, then down to a
        std::vector<int> up_b, up_a; // nodes
        int x = b, y = a;
        std::vector<int> eb, ea;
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
        int cur = b;
        for (size_t k = 0; k < eb.size(); ++k)
        {
            l.nodes.push_back(cur);
            const int e = eb[k];
            l.edges.push_back(e);
            l.orient.push_back(t.edges[e][0] == cur ? +1 : -1);
            cur = t.edges[e][0] == cur ? t.edges[e][1] : t.edges[e][0];
        }
        for (size_t k = ea.size(); k-- > 0;)
        {
            l.nodes.push_back(cur);
            const int e = ea[k];
            l.edges.push_back(e);
            l.orient.push_back(t.edges[e][0] == cur ? +1 : -1);
            cur = t.edges[e][0] == cur ? t.edges[e][1] : t.edges[e][0];
        }
        MESH_BEM_CHECK(cur == a, "tree-cotree: loop does not close");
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
            const int f = face_order[k];
            const int pe = face_parent_edge[f];
            if (pe < 0)
            {
                continue; // the root: its constraint holds automatically on a closed surface
            }
            // sum over the boundary of f of sign * z = 0, solve for the parent edge
            double sum = 0, sp = 0;
            for (int j = 0; j < m.nverts(f); ++j)
            {
                const int e = t.cell_edges[f][j];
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

    // 5. classification by linking numbers of pushed-off copies
    const int n2 = int(s.generators.size());
    std::vector<std::vector<Vec3>> inner, outer;
    for (const auto& l : s.generators)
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
            MESH_BEM_CHECK(std::abs(lk - std::round(lk)) < 1e-3, "linking number is not an integer: mesh too coarse?");
            s.linking[i][j] = int(std::lround(lk));
            L[i][j] = s.linking[i][j];
            LT[j][i] = s.linking[i][j];
        }
    }
    s.inside_bounding = integer_null_space(LT, n2); // x^T L = 0  <=>  L^T x = 0
    s.outside_bounding = integer_null_space(L, n2); // L y = 0
    MESH_BEM_CHECK(int(s.inside_bounding.size()) == s.genus && int(s.outside_bounding.size()) == s.genus,
                "loop classification failed (unexpected linking matrix)");
    auto chain_of = [&](const std::vector<int>& coeff) {
        Cochain c;
        c.value.assign(ne, 0.0);
        for (int j = 0; j < n2; ++j)
        {
            if (coeff[j])
            {
                const Cochain lj = loop_chain(s.generators[j], ne);
                for (size_t e = 0; e < ne; ++e)
                {
                    c.value[e] += coeff[j] * lj.value[e];
                }
            }
        }
        return c;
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
    for (int a = 0; a < s.genus; ++a)
    {
        std::vector<std::vector<double>> M(n2, std::vector<double>(n2 + 1, 0.0));
        for (int b = 0; b < s.genus; ++b)
        {
            for (int j = 0; j < n2; ++j)
            {
                M[b][j] = s.inside_bounding[b][j];
            }
            M[b][n2] = (a == b) ? 1.0 : 0.0;
            for (int j = 0; j < n2; ++j)
            {
                M[s.genus + b][j] = s.outside_bounding[b][j];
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
            MESH_BEM_CHECK(std::abs(M[c][c]) > 1e-12, "cohomology: singular period system");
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
                Z.value[e] += ci * s.dual[i].value[e];
            }
        }
        s.current_fields.push_back(std::move(Z));
    }
    return s;
}

} // namespace mesh_tools::bem
