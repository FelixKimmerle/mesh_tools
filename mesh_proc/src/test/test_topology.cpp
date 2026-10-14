#include "tests.hpp"

#include "core/cell_geometry.hpp"
#include "core/surface.hpp"
#include "core/topology/extraction.hpp"
#include "core/triangulation.hpp"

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
        for (int j = 0; j <= ny; ++j)
            for (int i = 0; i <= nx; ++i)
                mesh.points.insert(mesh.points.end(), {double(i), double(j), double(k)});

    auto id = [&](int i, int j, int k) { return int64_t(i + (nx + 1) * (j + (ny + 1) * k)); };

    Mesh64::CellBlock block{"hexes", elements::Hex, {}, {}};
    for (int k = 0; k < nz; ++k)
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i)
                // prism order: x fastest, then y, then z
                for (int dk = 0; dk < 2; ++dk)
                    for (int dj = 0; dj < 2; ++dj)
                        for (int di = 0; di < 2; ++di)
                            block.connectivity.push_back(id(i + di, j + dj, k + dk));
    mesh.cell_blocks.push_back(std::move(block));
    return mesh;
}

// Every face must point away from the center of its owning 3D cell.
bool faces_point_outward(const Mesh64& mesh, const std::vector<Face>& faces)
{
    for (const auto& f : faces)
    {
        if (mesh.cell_blocks[f.cell.block].element_type.dim != 3)
            continue;
        const Eigen::Vector3d n = polygon_normal(mesh, f.loop());
        const Eigen::Vector3d d = polygon_center(mesh, f.loop()) - cell_center(mesh, f.cell);
        if (n.dot(d) <= 0.0)
            return false;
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
            check(polygon_normal(mesh, f.loop()).norm() > 0.5, name + " face normal non-degenerate");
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
        from_bc += f.cell.block == 1;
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
    std::cout << (g_failures == 0 ? "All topology tests passed.\n"
                                  : std::format("{} topology check(s) FAILED.\n", g_failures));
    return g_failures;
}

} // namespace mesh_tools::test
