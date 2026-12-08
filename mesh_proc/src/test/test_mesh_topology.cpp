// Tests of element_boundary (sub-elements from the ElementType construction) and
// MeshTopology (unique ids of nodes / edges / faces / elements).
#include "tests.hpp"

#include "core/cell_geometry.hpp"
#include "core/spatial/element_ray.hpp"
#include "core/topology/element_boundary.hpp"
#include "core/topology/element_topology.hpp"
#include "core/topology/mesh_topology.hpp"
#include "parallel/parallel.hpp"

#include <algorithm>
#include <format>
#include <iostream>
#include <set>
#include <string>
#include <vector>

using namespace mesh_tools;
using namespace mesh_tools::proc;

namespace
{

int g_failures = 0;

void check(bool ok, const std::string& what)
{
    if (!ok)
    {
        ++g_failures;
        std::cerr << "  [FAIL] " << what << "\n";
    }
}

std::set<std::vector<int>> node_sets(std::span<const SubElement> subs)
{
    std::set<std::vector<int>> out;
    for (const auto& s : subs)
    {
        std::vector<int> v(s.nodes.begin(), s.nodes.begin() + s.num_nodes);
        std::sort(v.begin(), v.end());
        out.insert(v);
    }
    return out;
}

void test_element_boundary()
{
    using namespace elements;
    struct Expect
    {
        ElementType type;
        size_t facets, edges, vertices;
    };
    for (const Expect& e :
         {Expect{Line, 2, 1, 2}, Expect{Triangle, 3, 3, 3}, Expect{Quad, 4, 4, 4}, Expect{Tet, 4, 6, 4},
          Expect{Pyramid, 5, 8, 5}, Expect{Wedge, 5, 9, 6}, Expect{Hex, 6, 12, 8}})
    {
        const std::string name = e.type.get_friendly_name();
        check(facets(e.type).size() == e.facets, name + ": number of facets");
        check(sub_elements(e.type, 1).size() == e.edges, name + ": number of edges");
        check(sub_elements(e.type, 0).size() == e.vertices, name + ": number of vertices");

        // Same node sets as the hand written tables used for rendering.
        if (e.type.dim == 3)
        {
            std::set<std::vector<int>> table;
            for (const auto& f : element_faces(e.type))
            {
                std::vector<int> v(f.nodes.begin(), f.nodes.begin() + f.num_nodes);
                std::sort(v.begin(), v.end());
                table.insert(v);
            }
            check(table == node_sets(facets(e.type)), name + ": facets match the face table");
        }
        if (e.type.dim >= 2)
        {
            std::set<std::vector<int>> table;
            for (const auto& ed : element_edges(e.type))
            {
                std::vector<int> v{ed.nodes[0], ed.nodes[1]};
                std::sort(v.begin(), v.end());
                table.insert(v);
            }
            check(table == node_sets(sub_elements(e.type, 1)), name + ": edges match the edge table");
        }
    }
    // Facet types of a wedge: 2 triangles and 3 quads; quads are valid quads in prism order.
    size_t tris = 0, quads = 0;
    for (const auto& f : facets(Wedge))
    {
        (f.type == Triangle ? tris : quads) += 1;
    }
    check(tris == 2 && quads == 3, "wedge facets: 2 triangles + 3 quads");
    for (const auto& f : facets(Hex))
    {
        const auto loop = polygon_loop(f); // consecutive loop nodes must share an edge of the hex
        for (size_t k = 0; k < 4; ++k)
        {
            std::vector<int> e{loop[k], loop[(k + 1) % 4]};
            std::sort(e.begin(), e.end());
            check(node_sets(sub_elements(Hex, 1)).contains(e), "hex face loop follows hex edges");
        }
    }
}

Mesh64 hex_grid(int n)
{
    Mesh64 m;
    for (int k = 0; k <= n; ++k)
    {
        for (int j = 0; j <= n; ++j)
        {
            for (int i = 0; i <= n; ++i)
            {
                m.points.insert(m.points.end(), {double(i), double(j), double(k)});
            }
        }
    }
    auto id = [&](int i, int j, int k) { return int64_t(i + (n + 1) * (j + (n + 1) * k)); };
    Mesh64::CellBlock hexes{"hexes", elements::Hex, {}, {}};
    for (int k = 0; k < n; ++k)
    {
        for (int j = 0; j < n; ++j)
        {
            for (int i = 0; i < n; ++i)
            {
                for (int dk = 0; dk < 2; ++dk)
                {
                    for (int dj = 0; dj < 2; ++dj)
                    {
                        for (int di = 0; di < 2; ++di)
                        {
                            hexes.connectivity.push_back(id(i + di, j + dj, k + dk)); // prism order
                        }
                    }
                }
            }
        }
    }
    // A boundary-condition surface: the quads of the bottom (z = 0), and lines along x = 0, y = 0.
    Mesh64::CellBlock bottom{"bottom", elements::Quad, {}, {}};
    for (int j = 0; j < n; ++j)
    {
        for (int i = 0; i < n; ++i)
        {
            bottom.connectivity.insert(bottom.connectivity.end(),
                                       {id(i, j, 0), id(i + 1, j, 0), id(i, j + 1, 0), id(i + 1, j + 1, 0)});
        }
    }
    Mesh64::CellBlock lines{"axis", elements::Line, {}, {}};
    for (int i = 0; i < n; ++i)
    {
        lines.connectivity.insert(lines.connectivity.end(), {id(i, 0, 0), id(i + 1, 0, 0)});
    }
    Mesh64::CellBlock vertex{"corner", elements::Point, {0}, {}};
    m.cell_blocks = {hexes, bottom, lines, vertex};
    return m;
}

void test_topology_counts()
{
    const int n = 5;
    const Mesh64 m = hex_grid(n);
    const MeshTopology t = build_topology(m);
    const size_t hexes = size_t(n) * n * n;
    check(t.num_elements() == hexes + n * n + n + 1, "elements: all cells of all blocks");
    check(t.num_faces() == size_t(3) * n * n * (n + 1), "faces: unique faces of the hex grid");
    check(t.num_edges() == size_t(3) * n * (n + 1) * (n + 1), "edges: unique edges of the hex grid");

    size_t original_faces = 0, boundary = 0, interior = 0;
    for (uint32_t f = 0; f < t.num_faces(); ++f)
    {
        original_faces += t.face_is_original(f);
        (t.face_volumes(f).size() == 1 ? boundary : interior) += 1;
        check(t.face_volumes(f).size() <= 2, "face has at most two volume elements");
    }
    check(original_faces == size_t(n) * n, "faces: the bottom quads are original, the rest induced");
    check(boundary == size_t(6) * n * n, "faces: outer surface faces have one volume element");
    size_t original_edges = 0;
    for (uint32_t e = 0; e < t.num_edges(); ++e)
    {
        original_edges += t.edge_is_original(e);
    }
    check(original_edges == size_t(n), "edges: the axis lines are original");

    // A bottom quad element and the hex below it name the same face.
    const uint32_t quad0 = t.element_id({1, 0});
    const uint32_t hex0 = t.element_id({0, 0});
    const uint32_t face = t.element_faces(quad0).front();
    check(t.face_element(face) == quad0, "original face knows its element");
    check(std::find(t.element_faces(hex0).begin(), t.element_faces(hex0).end(), face) != t.element_faces(hex0).end(),
          "the hex below has the same face id");
    check(t.element_faces(hex0).size() == 6 && t.element_edges(hex0).size() == 12, "hex: 6 face ids, 12 edge ids");
    check(t.element_cell(quad0).block == 1 && t.element_cell(quad0).cell == 0, "element id -> (block, cell)");
    check(t.node_element(0) == t.element_id({3, 0}), "vertex element at node 0");
    check(t.face_edges(face).size() == 4, "a quad face has 4 edges");
    for (uint32_t e : t.face_edges(face))
    {
        check(e != no_id, "face edges are known");
    }
    const std::vector<int64_t> nodes{0, 1, int64_t(n + 1), int64_t(n + 2)};
    check(t.find_face(hex0, nodes) == face, "find_face by node set");

    // Deterministic and independent of the thread count.
    parallel::set_thread_count(1);
    const MeshTopology serial = build_topology(m);
    parallel::set_thread_count(5);
    const MeshTopology par = build_topology(m);
    parallel::set_thread_count(0);
    bool same = serial.num_faces() == par.num_faces() && serial.num_edges() == par.num_edges();
    for (uint32_t f = 0; same && f < serial.num_faces(); ++f)
    {
        same = std::ranges::equal(serial.face_nodes(f), par.face_nodes(f));
    }
    for (uint32_t e = 0; same && e < hexes; ++e)
    {
        same = std::ranges::equal(serial.element_faces(e), par.element_faces(e)) &&
               std::ranges::equal(serial.element_edges(e), par.element_edges(e));
    }
    check(same, "topology: parallel == serial");
    // Ids follow element order: hex 0's faces are the first faces.
    check(*std::min_element(t.element_faces(hex0).begin(), t.element_faces(hex0).end()) == 0,
          "face ids start with the first element");
}

void test_mixed_types()
{
    // A tet and a wedge sharing a triangle, and a pyramid on the wedge's quad.
    Mesh64 m;
    m.points = {0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, -1, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0.5, -1, 0.5};
    m.cell_blocks.push_back({"tet", elements::Tet, {0, 1, 2, 3}, {}});
    m.cell_blocks.push_back({"wedge", elements::Wedge, {0, 1, 2, 4, 5, 6}, {}});
    // wedge quad at y = 0: nodes 0 1 4 5 (prism order 0,1,4,5)
    m.cell_blocks.push_back({"pyr", elements::Pyramid, {0, 1, 4, 5, 7}, {}});
    const MeshTopology t = build_topology(m);
    check(t.num_faces() == 4 + 5 + 5 - 2, "mixed: two shared faces counted once");
    check(t.num_edges() == 6 + 9 + 8 - 3 - 4, "mixed: shared edges counted once");
    size_t shared = 0;
    for (uint32_t f = 0; f < t.num_faces(); ++f)
    {
        shared += t.face_volumes(f).size() == 2;
    }
    check(shared == 2, "mixed: triangle (tet / wedge) and quad (wedge / pyramid) are interior");
}

// face_loops() / edge_node_pairs() number faces and edges like MeshTopology.
void check_local_numbering(const Mesh64& m, const std::string& name)
{
    const MeshTopology t = build_topology(m);
    bool faces_ok = true, edges_ok = true;
    for (uint32_t b = 0; b < m.cell_blocks.size(); ++b)
    {
        const auto& block = m.cell_blocks[b];
        const auto loops = face_loops(block.element_type);
        const auto pairs = edge_node_pairs(block.element_type);
        for (uint64_t c = 0; c < num_cells(block); ++c)
        {
            const uint32_t e = t.element_id({b, c});
            const auto nodes = cell_nodes(block, c);
            const auto faces = t.element_faces(e);
            if (block.element_type.dim >= 2)
            {
                faces_ok = faces_ok && faces.size() == loops.size();
                for (size_t k = 0; faces_ok && k < loops.size(); ++k)
                {
                    std::set<uint32_t> a, ref;
                    for (uint8_t l : loops[k].local_nodes())
                    {
                        a.insert(uint32_t(nodes[l]));
                    }
                    for (uint32_t n : t.face_nodes(faces[k]))
                    {
                        if (n != no_id)
                        {
                            ref.insert(n);
                        }
                    }
                    faces_ok = a == ref;
                }
            }
            const auto edges = t.element_edges(e);
            edges_ok = edges_ok && edges.size() == pairs.size();
            for (size_t k = 0; edges_ok && k < pairs.size(); ++k)
            {
                const auto [x, y] = t.edge_nodes(edges[k]);
                const std::set<uint32_t> a{uint32_t(nodes[pairs[k][0]]), uint32_t(nodes[pairs[k][1]])};
                edges_ok = a == std::set<uint32_t>{x, y};
            }
        }
    }
    check(faces_ok, name + ": face_loops()[k] is MeshTopology::element_faces()[k]");
    check(edges_ok, name + ": edge_node_pairs()[k] is MeshTopology::element_edges()[k]");
}

void test_face_loops()
{
    using namespace elements;
    check_local_numbering(hex_grid(2), "hex grid");
    Mesh64 m;
    m.points = {0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, -1, 0, 0, 1, 1, 0, 1, 0, 1, 1, 0.5, -1, 0.5};
    m.cell_blocks.push_back({"tet", Tet, {0, 1, 2, 3}, {}});
    m.cell_blocks.push_back({"wedge", Wedge, {0, 1, 2, 4, 5, 6}, {}});
    m.cell_blocks.push_back({"pyr", Pyramid, {0, 1, 4, 5, 7}, {}});
    m.cell_blocks.push_back({"tri", Triangle, {0, 1, 2}, {}});
    check_local_numbering(m, "mixed");

    // Loops follow the element's edges.
    for (ElementType type : {Triangle, Quad, Tet, Pyramid, Wedge, Hex})
    {
        bool ok = true;
        const auto edges = node_sets(sub_elements(type, 1));
        for (const FaceLoop& f : face_loops(type))
        {
            for (size_t k = 0; k < f.num_nodes; ++k)
            {
                std::vector<int> e{f.nodes[k], f.nodes[(k + 1) % f.num_nodes]};
                std::sort(e.begin(), e.end());
                ok = ok && edges.contains(e);
            }
        }
        check(ok, std::string(type.get_friendly_name()) + ": face loops follow the edges");
    }
    check(face_loops(Line).empty() && edge_node_pairs(Line).size() == 1 && edge_node_pairs(Point).empty(),
          "lines have one edge and no face, points neither");
}

void test_element_ray()
{
    // Unit hex in prism order; a ray from below through (0.25, 0.5) hits the bottom (z = 0) at t = 1.
    std::vector<Eigen::Vector3f> nodes;
    for (int k = 0; k < 2; ++k)
    {
        for (int j = 0; j < 2; ++j)
        {
            for (int i = 0; i < 2; ++i)
            {
                nodes.emplace_back(float(i), float(j), float(k));
            }
        }
    }
    spatial::Ray ray;
    ray.origin = {0.25f, 0.5f, -1.0f};
    ray.direction = {0.0f, 0.0f, 1.0f};
    const auto loops = face_loops(elements::Hex);
    const auto hit = spatial::intersect_element_faces(ray, loops, nodes);
    check(hit && std::abs(hit->t - 1.0f) < 1e-6f, "element ray: closest face at t = 1");
    if (hit)
    {
        bool bottom = true;
        for (uint8_t l : loops[hit->face].local_nodes())
        {
            bottom = bottom && nodes[l].z() == 0.0f;
        }
        check(bottom, "element ray: the bottom face");
    }
    ray.origin = {2.0f, 0.5f, -1.0f};
    check(!spatial::intersect_element_faces(ray, loops, nodes), "element ray: miss");

    // Cell boxes and edge length of a unit hex grid.
    const Mesh64 g = hex_grid(2);
    const auto boxes = cell_boxes(g, Eigen::Vector3d(1, 1, 1));
    check(boxes.size() == 8 + 4 + 2 + 1, "cell boxes: one per cell of every block");
    check(boxes[0].min == Eigen::Vector3f(-1, -1, -1) && boxes[0].max == Eigen::Vector3f(0, 0, 0),
          "cell boxes: relative to the origin");
    check(std::abs(mean_edge_length(g) - 1.0) < 1e-12, "mean edge length of a unit grid");
}

} // namespace

namespace mesh_tools::test
{

int run_mesh_topology_tests()
{
    g_failures = 0;
    test_element_boundary();
    test_topology_counts();
    test_mixed_types();
    test_face_loops();
    test_element_ray();
    std::cout << (g_failures == 0 ? "All mesh topology tests passed.\n"
                                  : std::format("{} mesh topology check(s) FAILED.\n", g_failures));
    return g_failures;
}

} // namespace mesh_tools::test
