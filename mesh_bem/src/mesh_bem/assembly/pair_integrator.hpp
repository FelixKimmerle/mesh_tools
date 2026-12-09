#pragma once
// Galerkin integration over one pair of cells: the innermost template layer of mesh_bem.
//
// For a test cell tau (coordinates x) and a trial cell sigma (coordinates y) we compute
// the local matrix
//
//     A_loc[i][j] = int_tau int_sigma k(x, y, phi_i(x), psi_j(y)) ds_y ds_x
//
// where phi_i / psi_j are the local basis functions and k is given by the Form
// (forms.hpp). Both integrals are pulled back to the reference cells:
//
//     A_loc[i][j] = int_ref int_ref k(...) J_tau(xi) J_sigma(eta) d eta d xi
//
// with the surface elements J = |dx/dxi_1 x dx/dxi_2| (lines: |dx/dxi|).
//
// Three regimes, chosen from the geometry of the pair:
//
//   1. separated cells: the kernel is smooth, a tensor product of two Gauss rules
//      suffices; its order grows as the cells get closer (QuadOptions).
//   2. touching surface cells (3D; common vertex, edge or the same cell): the kernel is
//      singular where x = y. The Sauter–Schwab transformations (quadrature/rules.hpp)
//      map the pair of triangles to [0,1]^4 so that the Jacobian cancels the singularity.
//      Quadrilaterals are split into two reference triangles first, so every combination
//      (triangle/triangle, triangle/quad, quad/quad) uses the same triangle formulas.
//   3. touching segments (2D): Duffy-type rules graded towards the common point handle the
//      log singularity.
//
// Only included by the explicit instantiation units (inst_*.cpp), which fix Form, the
// test cell type and the trial cell type; nothing else in mesh_bem sees these templates.
#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/quad_options.hpp>
#include <mesh_bem/quadrature/rules.hpp>

#include <vector>

namespace mesh_tools::bem
{

namespace detail
{

// the regular (non-singular) rule with `points_per_direction` for a reference cell
inline const quad::Rule2D& regular_rule(CellType type, int points_per_direction)
{
    switch (type)
    {
    case CellType::Seg2:
        return quad::segment(points_per_direction);
    case CellType::Tri3:
        return quad::triangle(2 * points_per_direction - 1); // same polynomial degree as the tensor rules
    case CellType::Quad4:
        return quad::square(points_per_direction);
    }
    return quad::segment(points_per_direction);
}

// Reference triangles covering a cell, as local vertex numbers: a triangle is itself, a
// quad is split along its 0-2 diagonal into (0,1,2) and (0,2,3).
inline int reference_triangles(CellType type, int (*vertices)[3])
{
    vertices[0][0] = 0;
    vertices[0][1] = 1;
    vertices[0][2] = 2;
    if (type == CellType::Quad4)
    {
        vertices[1][0] = 0;
        vertices[1][1] = 2;
        vertices[1][2] = 3;
        return 2;
    }
    return 1;
}

// An affine map from the standard reference triangle {s >= 0, t >= 0, s + t <= 1} onto
// a triangle inside a reference cell: corner_0 + s (corner_1 - corner_0) + t (corner_2 - corner_0)
struct SubTriangleMap
{
    Vec2 corner0, edge1, edge2;
    double jacobian = 1; // |det [edge1 edge2]|, the area scaling of the map

    SubTriangleMap(CellType cell_type, const int* local_vertices)
    {
        corner0 = ref_vertex(cell_type, local_vertices[0]);
        edge1 = ref_vertex(cell_type, local_vertices[1]) - corner0;
        edge2 = ref_vertex(cell_type, local_vertices[2]) - corner0;
        jacobian = std::abs(edge1[0] * edge2[1] - edge1[1] * edge2[0]);
    }
    Vec2 operator()(const Vec2& st) const
    {
        return corner0 + st[0] * edge1 + st[1] * edge2;
    }
};

} // namespace detail

// ------------------------------------------------------------------------- regime 1
template <class Form, class TestCell, class TrialCell>
void integrate_separated_pair(const Form& form, const CellGeo<TestCell>& test_cell, const LocalBasis& test_basis,
                              const CellGeo<TrialCell>& trial_cell, const LocalBasis& trial_basis,
                              const QuadOptions& options, typename Form::T* local_matrix)
{
    // relative distance: centre distance over the larger cell diameter
    const double distance = norm(test_cell.center() - trial_cell.center());
    const double size = std::max(test_cell.diameter(), trial_cell.diameter());
    const double ratio = distance / size;
    const int points =
        ratio >= options.far_ratio ? options.far : (ratio >= options.near_ratio ? options.mid : options.near);
    const quad::Rule2D& test_rule = detail::regular_rule(TestCell::type, points);
    const quad::Rule2D& trial_rule = detail::regular_rule(TrialCell::type, points);

    // geometry and basis values at the trial points, computed once and reused for every
    // test point (thread_local: no allocation per pair)
    thread_local std::vector<PointGeo> trial_points;
    thread_local std::vector<BasisAt> trial_values;
    trial_points.resize(trial_rule.size());
    trial_values.resize(trial_rule.size());
    for (size_t j = 0; j < trial_rule.size(); ++j)
    {
        trial_points[j] = trial_cell.eval(trial_rule.x[j]);
        eval_basis<TrialCell>(trial_basis, trial_rule.x[j], trial_points[j], trial_values[j]);
    }
    BasisAt test_values;
    for (size_t i = 0; i < test_rule.size(); ++i)
    {
        const PointGeo test_point = test_cell.eval(test_rule.x[i]);
        eval_basis<TestCell>(test_basis, test_rule.x[i], test_point, test_values);
        const double test_weight = test_rule.w[i] * test_point.J;
        for (size_t j = 0; j < trial_rule.size(); ++j)
        {
            const double weight = test_weight * trial_rule.w[j] * trial_points[j].J;
            form(test_point, trial_points[j], test_values, trial_values[j], weight, local_matrix);
        }
    }
}

// ------------------------------------------------------------------------- regime 2
// Touching surface cells. `test_nodes` / `trial_nodes` are the global node numbers of the
// cell vertices: equal numbers identify the shared vertices.
template <class Form, class TestCell, class TrialCell>
void integrate_touching_surface_pair(const Form& form, const CellGeo<TestCell>& test_cell, const int* test_nodes,
                                     const LocalBasis& test_basis, const CellGeo<TrialCell>& trial_cell,
                                     const int* trial_nodes, const LocalBasis& trial_basis, const QuadOptions& options,
                                     typename Form::T* local_matrix)
{
    int test_triangles[2][3], trial_triangles[2][3];
    const int num_test_triangles = detail::reference_triangles(TestCell::type, test_triangles);
    const int num_trial_triangles = detail::reference_triangles(TrialCell::type, trial_triangles);
    BasisAt test_values, trial_values;

    for (int a = 0; a < num_test_triangles; ++a)
    {
        for (int b = 0; b < num_trial_triangles; ++b)
        {
            // Renumber the vertices of both sub-triangles so the shared ones come first, in
            // the same order: this is the numbering the Sauter–Schwab formulas expect
            // (vertex: local 0 shared; edge: local 0 and 1 shared; coincident: all).
            int test_order[3], trial_order[3];
            int num_shared = 0;
            bool test_used[3] = {false, false, false}, trial_used[3] = {false, false, false};
            for (int p = 0; p < 3; ++p)
            {
                for (int q = 0; q < 3; ++q)
                {
                    const bool same_node = test_nodes[test_triangles[a][p]] == trial_nodes[trial_triangles[b][q]];
                    if (!test_used[p] && !trial_used[q] && same_node)
                    {
                        test_order[num_shared] = test_triangles[a][p];
                        trial_order[num_shared] = trial_triangles[b][q];
                        test_used[p] = trial_used[q] = true;
                        ++num_shared;
                    }
                }
            }
            int next_test = num_shared, next_trial = num_shared;
            for (int p = 0; p < 3; ++p)
            {
                if (!test_used[p])
                {
                    test_order[next_test++] = test_triangles[a][p];
                }
                if (!trial_used[p])
                {
                    trial_order[next_trial++] = trial_triangles[b][p];
                }
            }
            const detail::SubTriangleMap test_map(TestCell::type, test_order);
            const detail::SubTriangleMap trial_map(TrialCell::type, trial_order);
            const double map_jacobian = test_map.jacobian * trial_map.jacobian;

            auto add_point_pair = [&](const Vec2& test_st, const Vec2& trial_st, double weight) {
                const Vec2 xi = test_map(test_st), eta = trial_map(trial_st);
                const PointGeo x = test_cell.eval(xi), y = trial_cell.eval(eta);
                eval_basis<TestCell>(test_basis, xi, x, test_values);
                eval_basis<TrialCell>(trial_basis, eta, y, trial_values);
                form(x, y, test_values, trial_values, weight * map_jacobian * x.J * y.J, local_matrix);
            };

            if (num_shared == 0)
            {
                // the two halves of neighbouring quads may not touch: close, but regular
                const quad::Rule2D& rule = quad::triangle(2 * options.near - 1);
                for (size_t i = 0; i < rule.size(); ++i)
                {
                    for (size_t j = 0; j < rule.size(); ++j)
                    {
                        add_point_pair(rule.x[i], rule.x[j], rule.w[i] * rule.w[j]);
                    }
                }
                continue;
            }
            const auto adjacency = num_shared == 1   ? quad::Adjacency::Vertex
                                   : num_shared == 2 ? quad::Adjacency::Edge
                                                     : quad::Adjacency::Coincident;
            const quad::PairRule2D& rule = quad::sauter_schwab_triangle(adjacency, options.singular);
            for (size_t k = 0; k < rule.size(); ++k)
            {
                add_point_pair(rule.x[k], rule.y[k], rule.w[k]);
            }
        }
    }
}

// ------------------------------------------------------------------------- regime 3
// Touching segments (2D): the same segment, or a common end point.
template <class Form>
void integrate_touching_segments(const Form& form, const CellGeo<Seg2>& test_cell, const int* test_nodes,
                                 const LocalBasis& test_basis, const CellGeo<Seg2>& trial_cell, const int* trial_nodes,
                                 const LocalBasis& trial_basis, int num_shared, const QuadOptions& options,
                                 typename Form::T* local_matrix)
{
    // The rules put the singular point at parameter 0 on both segments; if the shared
    // node is a segment's second vertex, its parameter runs backwards (xi = 1 - s).
    const bool coincident = num_shared == 2;
    bool reverse_test = false, reverse_trial = false;
    if (!coincident)
    {
        for (int a = 0; a < 2; ++a)
        {
            for (int b = 0; b < 2; ++b)
            {
                if (test_nodes[a] == trial_nodes[b])
                {
                    reverse_test = (a == 1);
                    reverse_trial = (b == 1);
                }
            }
        }
    }
    const auto adjacency = coincident ? quad::Adjacency::Coincident : quad::Adjacency::Vertex;
    const quad::PairRule1D& rule = quad::segment_pair(adjacency, options.singular_2d);
    BasisAt test_values, trial_values;
    for (size_t k = 0; k < rule.size(); ++k)
    {
        const Vec2 xi = vec2(reverse_test ? 1 - rule.x[k] : rule.x[k], 0);
        const Vec2 eta = vec2(reverse_trial ? 1 - rule.y[k] : rule.y[k], 0);
        const PointGeo x = test_cell.eval(xi), y = trial_cell.eval(eta);
        eval_basis<Seg2>(test_basis, xi, x, test_values);
        eval_basis<Seg2>(trial_basis, eta, y, trial_values);
        form(x, y, test_values, trial_values, rule.w[k] * x.J * y.J, local_matrix);
    }
}

// ------------------------------------------------------------------------- dispatch
template <class Form, class TestCell, class TrialCell>
void integrate_pair(const Form& form, const CellGeo<TestCell>& test_cell, const int* test_nodes,
                    const LocalBasis& test_basis, const CellGeo<TrialCell>& trial_cell, const int* trial_nodes,
                    const LocalBasis& trial_basis, const QuadOptions& options, typename Form::T* local_matrix)
{
    using T = typename Form::T;
    for (int i = 0; i < test_basis.n * trial_basis.n; ++i)
    {
        local_matrix[i] = T{};
    }
    int num_shared = 0;
    for (int a = 0; a < TestCell::nv; ++a)
    {
        for (int b = 0; b < TrialCell::nv; ++b)
        {
            if (test_nodes[a] == trial_nodes[b])
            {
                ++num_shared;
            }
        }
    }
    if (num_shared == 0)
    {
        integrate_separated_pair(form, test_cell, test_basis, trial_cell, trial_basis, options, local_matrix);
    }
    else if constexpr (TestCell::type == CellType::Seg2)
    {
        integrate_touching_segments(form, test_cell, test_nodes, test_basis, trial_cell, trial_nodes, trial_basis,
                                    num_shared, options, local_matrix);
    }
    else
    {
        integrate_touching_surface_pair(form, test_cell, test_nodes, test_basis, trial_cell, trial_nodes, trial_basis,
                                        options, local_matrix);
    }
}

} // namespace mesh_tools::bem
