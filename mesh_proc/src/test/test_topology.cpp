#include "tests.hpp"

#include "core/cell_geometry.hpp"
#include "core/spatial/bvh.hpp"
#include "core/surface.hpp"
#include "core/topology/extraction.hpp"
#include "core/triangulation.hpp"
#include "parallel/parallel.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include <format>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace mesh_tools;
using namespace mesh_tools::proc;

namespace
{

int g_failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition)
    {
        ++g_failures;
        std::cerr << "  [FAIL] " << what << "\n";
    }
}

template <typename A, typename B> void check_eq(const A& actual, const B& expected, const std::string& what)
{
    check(actual == static_cast<A>(expected), std::format("{}: expected {}, got {}", what, expected, actual));
}

// nx x ny x nz grid of unit hexes; node (i,j,k) has id i + (nx+1)*(j + (ny+1)*k).
Mesh64 make_hex_grid(int nx, int ny, int nz)
{
    Mesh64 mesh;
    for (int k = 0; k <= nz; ++k)
    {
        for (int j = 0; j <= ny; ++j)
        {
            for (int i = 0; i <= nx; ++i)
            {
                mesh.points.insert(mesh.points.end(), {double(i), double(j), double(k)});
            }
        }
    }

    auto id = [&](int i, int j, int k) { return int64_t(i + (nx + 1) * (j + (ny + 1) * k)); };

    Mesh64::CellBlock block{"hexes", elements::Hex, {}, {}};
    for (int k = 0; k < nz; ++k)
    {
        for (int j = 0; j < ny; ++j)
        {
            for (int i = 0; i < nx; ++i)
            {
                // prism order: x fastest, then y, then z
                for (int dk = 0; dk < 2; ++dk)
                {
                    for (int dj = 0; dj < 2; ++dj)
                    {
                        for (int di = 0; di < 2; ++di)
                        {
                            block.connectivity.push_back(id(i + di, j + dj, k + dk));
                        }
                    }
                }
            }
        }
    }
    mesh.cell_blocks.push_back(std::move(block));
    return mesh;
}

// Every face must point away from the center of its owning 3D cell.
bool faces_point_outward(const Mesh64& mesh, const std::vector<Face>& faces)
{
    for (const auto& f : faces)
    {
        if (mesh.cell_blocks[f.cell.block].element_type.dim != 3)
        {
            continue;
        }
        const Eigen::Vector3d n = polygon_normal(mesh, f.loop());
        const Eigen::Vector3d d = polygon_center(mesh, f.loop()) - cell_center(mesh, f.cell);
        if (n.dot(d) <= 0.0)
        {
            return false;
        }
    }
    return true;
}

void test_reference_elements()
{
    std::cout << "reference elements\n";
    using namespace elements;
    struct Expect
    {
        ElementType type;
        size_t faces, edges;
    };
    const Expect cases[] = {{Point, 0, 0}, {Line, 0, 1},    {Triangle, 1, 3}, {Quad, 1, 4},
                            {Tet, 4, 6},   {Pyramid, 5, 8}, {Wedge, 5, 9},    {Hex, 6, 12}};

    for (const auto& e : cases)
    {
        const std::string name = e.type.get_friendly_name();
        const Mesh64 mesh = generate_primitive_mesh(e.type);

        const auto boundary = extract_visible_topology(mesh, TopologyMode::Boundary);
        const auto per_cell = extract_visible_topology(mesh, TopologyMode::PerCell);

        check_eq(boundary.faces.size(), e.faces, name + " boundary faces");
        check_eq(per_cell.faces.size(), e.faces, name + " cell faces");
        check_eq(boundary.edges.size(), e.edges, name + " boundary edges");
        check_eq(per_cell.edges.size(), e.edges, name + " cell edges");
        check_eq(boundary.nodes.size(), e.type.num_linear_nodes, name + " boundary nodes");
        check_eq(per_cell.nodes.size(), e.type.num_linear_nodes, name + " cell nodes");
        check(faces_point_outward(mesh, boundary.faces), name + " faces oriented outward");

        // Faces of the reference elements are planar and non-degenerate.
        for (const auto& f : boundary.faces)
        {
            check(polygon_normal(mesh, f.loop()).norm() > 0.5, name + " face normal non-degenerate");
        }
    }
}

void test_hex_grid()
{
    std::cout << "hex grid\n";
    {
        const Mesh64 mesh = make_hex_grid(2, 1, 1);
        const auto b = extract_visible_topology(mesh, TopologyMode::Boundary);
        check_eq(b.faces.size(), 10, "2x1x1 boundary faces");
        check_eq(b.edges.size(), 20, "2x1x1 boundary edges");
        check_eq(b.nodes.size(), 12, "2x1x1 boundary nodes");
        check(faces_point_outward(mesh, b.faces), "2x1x1 faces oriented outward");

        const auto p = extract_visible_topology(mesh, TopologyMode::PerCell);
        check_eq(p.faces.size(), 12, "2x1x1 cell faces");
        check_eq(p.edges.size(), 24, "2x1x1 cell edges");
        check_eq(p.nodes.size(), 16, "2x1x1 cell nodes");
    }
    {
        // 3x3x3 grid: boundary = 6 sides * 9 quads; interior node (1,1,1)... are hidden.
        const Mesh64 mesh = make_hex_grid(3, 3, 3);
        const auto b = extract_visible_topology(mesh, TopologyMode::Boundary);
        check_eq(b.faces.size(), 54, "3x3x3 boundary faces");
        check_eq(b.nodes.size(), 64 - 8, "3x3x3 boundary nodes");
        check(faces_point_outward(mesh, b.faces), "3x3x3 faces oriented outward");
    }
}

void test_surface_block_on_volume()
{
    std::cout << "surface block coincident with volume boundary\n";
    Mesh64 mesh = make_hex_grid(1, 1, 1);
    // A boundary-condition quad on the z = 0 side (nodes 0,1,2,3 in prism order).
    mesh.cell_blocks.push_back({"bc", elements::Quad, {0, 1, 2, 3}, {}});

    const auto faces = extract_boundary_faces(mesh);
    check_eq(faces.size(), 6, "no duplicate face for the bc quad");
    size_t from_bc = 0;
    for (const auto& f : faces)
    {
        from_bc += f.cell.block == 1;
    }
    check_eq(from_bc, 1, "bc quad kept instead of the hex face");
}

void test_mixed_volume()
{
    std::cout << "mixed tet / wedge / pyramid\n";
    // Two tets sharing face (0,1,2).
    Mesh64 mesh;
    mesh.points = {0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 0.4, 0.4, -1};
    mesh.cell_blocks.push_back({"tets", elements::Tet, {0, 1, 2, 3, 0, 2, 1, 4}, {}});
    const auto b = extract_visible_topology(mesh, TopologyMode::Boundary);
    check_eq(b.faces.size(), 6, "two tets boundary faces");
    check_eq(b.edges.size(), 9, "two tets boundary edges");
    check(faces_point_outward(mesh, b.faces), "two tets outward (incl. mirrored ordering)");

    const Mesh64 surf = extract_surface(mesh);
    check_eq(surf.cell_blocks.size(), 1, "extract_surface blocks");
    check_eq(surf.cell_blocks[0].connectivity.size(), 18, "extract_surface triangles");
    check(surf.cell_blocks[0].cell_data.count("original_cell_id") == 1, "extract_surface original ids");
}

void test_triangulate()
{
    std::cout << "triangulate\n";
    Mesh64 mesh;
    // Rectangle stretched in x: the 1-2 (prism order) diagonal is not the short one.
    mesh.points = {0, 0, 0, 4, 0, 0, 0, 1, 0, 4, 1, 0};
    Mesh64::CellBlock quads{"quads", elements::Quad, {0, 1, 2, 3}, {}};
    quads.cell_data["id"] = Field{"id", 2, std::vector<int32_t>{7, 8}};
    mesh.cell_blocks.push_back(std::move(quads));

    const Mesh64 tri = triangulate(mesh);
    check_eq(tri.cell_blocks.size(), 1, "triangulate blocks");
    check(tri.cell_blocks[0].element_type == elements::Triangle, "triangulate element type");
    check_eq(tri.cell_blocks[0].connectivity.size(), 6, "triangulate connectivity");
    const auto& id = std::get<std::vector<int32_t>>(tri.cell_blocks[0].cell_data.at("id").data);
    check(id == std::vector<int32_t>{7, 8, 7, 8}, "triangulate repeats cell data");

    // Orientation preserved: both triangles have +z normals.
    const auto& c = tri.cell_blocks[0].connectivity;
    for (size_t t = 0; t < 2; ++t)
    {
        const int64_t loop[3] = {c[3 * t], c[3 * t + 1], c[3 * t + 2]};
        check(polygon_normal(tri, loop).z() > 0.5, "triangulate keeps orientation");
    }

    const auto fan = triangulate_convex_polygon(6);
    check_eq(fan.size(), 4, "fan triangulation count");
}

void test_validation()
{
    std::cout << "validation\n";
    Mesh64 mesh = make_hex_grid(1, 1, 1);
    mesh.cell_blocks[0].connectivity[3] = 99;
    bool threw = false;
    try
    {
        extract_visible_topology(mesh, TopologyMode::Boundary);
    }
    catch (const std::runtime_error&)
    {
        threw = true;
    }
    check(threw, "out-of-range node id rejected");
}

void test_bounds()
{
    std::cout << "bounds\n";
    const Mesh64 mesh = make_hex_grid(2, 3, 4);
    const Aabb box = compute_bounds(mesh);
    check(box.valid(), "bounds valid");
    check(box.max.isApprox(Eigen::Vector3d(2, 3, 4)), "bounds max");
    check(Aabb{}.valid() == false, "empty bounds invalid");

    // Cells and blocks: unit hexes of the 2 x 3 x 4 grid.
    const CellRef first{0, 0};
    const Aabb one = compute_bounds(mesh, std::span(&first, 1));
    check(one.valid() && one.min.isApprox(Eigen::Vector3d::Zero()) && one.max.isApprox(Eigen::Vector3d::Ones()),
          "bounds of one cell");
    const CellRef last{0, num_cells(mesh.cell_blocks[0]) - 1};
    const std::vector<CellRef> two{first, last};
    const Aabb both = compute_bounds(mesh, two);
    check(both.min.isApprox(box.min) && both.max.isApprox(box.max), "bounds of the first and last cell");
    check(!compute_bounds(mesh, std::span<const CellRef>{}).valid(), "bounds of no cells invalid");
    const Aabb block = compute_bounds(mesh, size_t{0});
    check(block.min.isApprox(box.min) && block.max.isApprox(box.max), "bounds of a block");
    bool threw = false;
    try
    {
        const CellRef bad{0, num_cells(mesh.cell_blocks[0])};
        compute_bounds(mesh, std::span(&bad, 1));
    }
    catch (const std::out_of_range&)
    {
        threw = true;
    }
    check(threw, "bounds of a missing cell throw");
}

// Random tets in a jittered grid plus a triangle block on part of the boundary.
Mesh64 make_tet_grid(int n)
{
    Mesh64 m;
    for (int k = 0; k <= n; ++k)
    {
        for (int j = 0; j <= n; ++j)
        {
            for (int i = 0; i <= n; ++i)
            {
                m.points.insert(m.points.end(), {i + 0.1 * std::sin(3.0 * j + k), double(j), double(k)});
            }
        }
    }
    auto id = [&](int i, int j, int k) { return int64_t(i + (n + 1) * (j + (n + 1) * k)); };
    static const int kuhn[6][4][3] = {
        {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {1, 1, 1}}, {{0, 0, 0}, {1, 1, 0}, {0, 1, 0}, {1, 1, 1}},
        {{0, 0, 0}, {0, 1, 0}, {0, 1, 1}, {1, 1, 1}}, {{0, 0, 0}, {0, 1, 1}, {0, 0, 1}, {1, 1, 1}},
        {{0, 0, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}}, {{0, 0, 0}, {1, 0, 1}, {1, 0, 0}, {1, 1, 1}}};
    Mesh64::CellBlock tets{"tets", elements::Tet, {}, {}};
    for (int k = 0; k < n; ++k)
    {
        for (int j = 0; j < n; ++j)
        {
            for (int i = 0; i < n; ++i)
            {
                for (const auto& t : kuhn)
                {
                    for (const auto& v : t)
                    {
                        tets.connectivity.push_back(id(i + v[0], j + v[1], k + v[2]));
                    }
                }
            }
        }
    }
    Mesh64::CellBlock tris{"bottom", elements::Triangle, {}, {}};
    for (int j = 0; j < n; ++j)
    {
        for (int i = 0; i < n; ++i)
        {
            tris.connectivity.insert(tris.connectivity.end(), {id(i, j, 0), id(i + 1, j, 0), id(i + 1, j + 1, 0)});
        }
    }
    m.cell_blocks.push_back(std::move(tets));
    m.cell_blocks.push_back(std::move(tris));
    return m;
}

// Reference boundary extraction (the former sort-based implementation): face counts per key.
size_t reference_boundary_count(const Mesh64& mesh)
{
    std::map<std::array<int64_t, 4>, std::pair<int, int>> faces; // key -> (#3D, #2D)
    for (const auto& block : mesh.cell_blocks)
    {
        for (uint64_t c = 0; c < num_cells(block); ++c)
        {
            for (const auto& lf : element_faces(block.element_type))
            {
                std::array<int64_t, 4> key{-1, -1, -1, -1};
                const auto nodes = cell_nodes(block, c);
                for (uint8_t i = 0; i < lf.num_nodes; ++i)
                {
                    key[i] = nodes[lf.nodes[i]];
                }
                std::sort(key.begin(), key.begin() + lf.num_nodes);
                auto& e = faces[key];
                (block.element_type.dim == 3 ? e.first : e.second)++;
            }
        }
    }
    size_t count = 0;
    for (const auto& [key, e] : faces)
    {
        count += (e.second > 0 || e.first == 1) ? 1 : 0;
    }
    return count;
}

// Boxes of faces (float), for comparing BVH builds.
std::vector<spatial::Aabb> face_boxes(const Mesh64& mesh, const std::vector<Face>& faces)
{
    std::vector<spatial::Aabb> boxes(faces.size());
    for (size_t i = 0; i < faces.size(); ++i)
    {
        for (int64_t node : faces[i].loop())
        {
            boxes[i].extend(point(mesh, node).cast<float>());
        }
    }
    return boxes;
}

void test_parallel_extraction()
{
    const Mesh64 mesh = make_tet_grid(12);
    parallel::set_thread_count(1);
    const auto faces_serial = extract_boundary_faces(mesh);
    const auto edges_serial = extract_unique_edges(mesh, faces_serial);
    const spatial::Bvh bvh_serial(face_boxes(mesh, faces_serial));
    parallel::set_thread_count(7); // odd chunking on purpose
    const auto faces_par = extract_boundary_faces(mesh);
    const auto edges_par = extract_unique_edges(mesh, faces_par);
    const spatial::Bvh bvh_par(face_boxes(mesh, faces_par));
    parallel::set_thread_count(0);

    check_eq(faces_serial.size(), reference_boundary_count(mesh), "boundary faces match the reference");
    bool same_faces = faces_serial.size() == faces_par.size();
    for (size_t i = 0; same_faces && i < faces_serial.size(); ++i)
    {
        same_faces = faces_serial[i].nodes == faces_par[i].nodes && faces_serial[i].cell == faces_par[i].cell;
    }
    check(same_faces, "boundary faces: parallel == serial (same order)");
    bool same_edges = edges_serial.size() == edges_par.size();
    for (size_t i = 0; same_edges && i < edges_serial.size(); ++i)
    {
        same_edges = edges_serial[i].nodes == edges_par[i].nodes;
    }
    check(same_edges, "unique edges: parallel == serial");
    check(std::is_sorted(faces_par.begin(), faces_par.end(),
                         [](const Face& a, const Face& b) {
                             return a.cell.block != b.cell.block ? a.cell.block < b.cell.block
                                                                 : a.cell.cell < b.cell.cell;
                         }),
          "boundary faces in cell order");
    // The triangle block covers the bottom: those faces win over the coincident tet faces.
    size_t from_tris = 0;
    for (const auto& f : faces_par)
    {
        from_tris += f.cell.block == 1;
    }
    check_eq(from_tris, size_t(12 * 12), "surface cells replace coincident volume faces");
    bool same_bvh =
        bvh_serial.nodes().size() == bvh_par.nodes().size() && bvh_serial.primitives() == bvh_par.primitives();
    for (size_t i = 0; same_bvh && i < bvh_serial.nodes().size(); ++i)
    {
        same_bvh = bvh_serial.nodes()[i].first == bvh_par.nodes()[i].first &&
                   bvh_serial.nodes()[i].count == bvh_par.nodes()[i].count;
    }
    check(same_bvh, "BVH: parallel build == serial build");

    const size_t cell_faces = extract_cell_faces(mesh).size();
    check_eq(cell_faces, size_t(6 * 12 * 12 * 12 * 4 + 12 * 12), "per-cell faces");
    const Mesh64 cell_surfaces = extract_cell_surfaces(mesh);
    check_eq(num_cells(cell_surfaces.cell_blocks.at(0)), cell_faces, "extract_cell_surfaces: every face");
}

} // namespace

namespace mesh_tools::test
{

int run_topology_tests()
{
    g_failures = 0;
    test_reference_elements();
    test_hex_grid();
    test_surface_block_on_volume();
    test_mixed_volume();
    test_triangulate();
    test_validation();
    test_bounds();
    test_parallel_extraction();
    std::cout << (g_failures == 0 ? "All topology tests passed.\n"
                                  : std::format("{} topology check(s) FAILED.\n", g_failures));
    return g_failures;
}

} // namespace mesh_tools::test
