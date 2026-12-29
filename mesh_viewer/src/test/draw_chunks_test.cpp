#include "draw_chunks_test.hpp"

#include "check.hpp"
#include "core/generators/surface_generators.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "render/mesh_geometry.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/scene.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"

#include <algorithm>
#include <cmath>
#include <format>
#include <iostream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace mesh_tools;
using namespace mesh_tools::viewer;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace
{

using Place = std::array<float, 3>;

// n x n x n cubes without those in the middle: a surface outside and one around the cavity.
proc::Mesh64 hollow_cube(int64_t n)
{
    proc::Mesh64 mesh;
    mesh.cell_blocks.push_back({"cubes", ElementType(3, 3), {}, {}});
    const auto node = [n](int64_t x, int64_t y, int64_t z) { return (x * (n + 1) + y) * (n + 1) + z; };
    for (int64_t x = 0; x <= n; ++x)
    {
        for (int64_t y = 0; y <= n; ++y)
        {
            for (int64_t z = 0; z <= n; ++z)
            {
                const double s = 2.0 / double(n);
                mesh.points.insert(mesh.points.end(), {double(x) * s - 1.0, double(y) * s - 1.0, double(z) * s - 1.0});
                const auto inner = [n](int64_t i) { return 3 * i >= n && 3 * i < 2 * n; };
                if (x == n || y == n || z == n || (inner(x) && inner(y) && inner(z)))
                {
                    continue;
                }
                auto& corners = mesh.cell_blocks[0].connectivity;
                for (int64_t k = 0; k < 8; ++k)
                {
                    corners.push_back(node(x + (k >> 2 & 1), y + (k >> 1 & 1), z + (k & 1)));
                }
            }
        }
    }
    return mesh;
}

// Every triangle with points of its own, as in STL files.
proc::Mesh64 separate_triangles(const proc::Mesh64& mesh)
{
    proc::Mesh64 out;
    out.cell_blocks.push_back({"triangles", elements::Triangle, {}, {}});
    for (const int64_t node : mesh.cell_blocks[0].connectivity)
    {
        out.cell_blocks[0].connectivity.push_back(int64_t(out.points.size() / 3));
        const Vector3d p = proc::point(mesh, node);
        out.points.insert(out.points.end(), {p.x(), p.y(), p.z()});
    }
    return out;
}

void flip(proc::Mesh64& triangles, size_t first, size_t end)
{
    auto& corners = triangles.cell_blocks[0].connectivity;
    for (size_t t = first; t < end; ++t)
    {
        std::swap(corners[3 * t], corners[3 * t + 1]);
    }
}

void append(proc::Mesh64& mesh, const proc::Mesh64& other) // as more cells of the first block
{
    const auto offset = int64_t(mesh.points.size() / 3);
    mesh.points.insert(mesh.points.end(), other.points.begin(), other.points.end());
    for (const int64_t node : other.cell_blocks[0].connectivity)
    {
        mesh.cell_blocks[0].connectivity.push_back(node + offset);
    }
}

MeshGeometry geometry_of(const proc::Mesh64& mesh)
{
    return build_mesh_geometry(mesh, proc::TopologyMode::Boundary, Vector3d::Zero());
}

Vector3f unpacked(const std::array<int16_t, 2>& n) // as in display_surface.vert
{
    const float x = float(n[0]) / 32767.0f, y = float(n[1]) / 32767.0f;
    Vector3f v(x, y, 1.0f - std::abs(x) - std::abs(y));
    if (v.z() < 0.0f)
    {
        v.x() = (1.0f - std::abs(y)) * (x < 0.0f ? -1.0f : 1.0f);
        v.y() = (1.0f - std::abs(x)) * (y < 0.0f ? -1.0f : 1.0f);
    }
    return v.normalized();
}

// The same triangles, with the same front, normal and block, and the values of the right corners.
void test_same_faces(const std::string& name, const proc::Mesh64& mesh)
{
    const MeshGeometry g = geometry_of(mesh);
    using Triangle = std::tuple<Place, Place, Place, uint32_t>; // corners from the smallest on, block
    const auto triangle = [](std::array<Place, 3> p, uint32_t block) {
        std::rotate(p.begin(), std::min_element(p.begin(), p.end()), p.end());
        return Triangle{p[0], p[1], p[2], block};
    };
    std::vector<Triangle> expected, drawn;
    for (size_t i = 0; i < g.surface_indices.size(); i += 3)
    {
        const auto at = [&](size_t k) -> const SurfaceVertex& { return g.surface_vertices[g.surface_indices[i + k]]; };
        expected.push_back(triangle({at(0).position, at(1).position, at(2).position}, at(0).block));
    }
    size_t wrong_values = 0, wrong_normals = 0, next = 0;
    for (const DrawChunk& chunk : g.display.chunks)
    {
        check(chunk.first == next, name + ": the chunks follow each other");
        next = chunk.first + chunk.count;
        for (uint32_t i = chunk.first; i < chunk.first + chunk.count; i += 3)
        {
            std::array<Place, 3> p;
            std::array<uint32_t, 3> source;
            for (uint32_t k = 0; k < 3; ++k)
            {
                const uint32_t v = uint32_t(chunk.vertex_offset) + g.display.indices[i + k];
                p[k] = g.display.vertices[v].position;
                source[k] = g.display.source[v];
                wrong_values += g.surface_vertices[source[k]].position != p[k];
            }
            // What the whole face shares comes from the first corner: it has to belong to the face.
            const uint32_t face = g.surface_vertex_face[source[0]];
            const auto [first, end] = g.index_range(face, face + 1);
            bool found = false;
            for (uint32_t t = first; t < end; t += 3)
            {
                const auto at = [&](uint32_t k) { return g.surface_vertices[g.surface_indices[t + k]].position; };
                found = found || triangle({at(0), at(1), at(2)}, 0) == triangle(p, 0);
            }
            wrong_values += !found;
            const auto& n = g.surface_vertices[source[0]].normal;
            const uint32_t v = uint32_t(chunk.vertex_offset) + g.display.indices[i];
            wrong_normals += (unpacked(g.display.vertices[v].normal) - Vector3f(n[0], n[1], n[2])).norm() > 2e-4f;
            drawn.push_back(triangle(p, chunk.block));
        }
    }
    std::sort(expected.begin(), expected.end());
    std::sort(drawn.begin(), drawn.end());
    check(!drawn.empty() && expected == drawn, name + ": the drawn surface has the faces of the mesh");
    check(wrong_values == 0 && wrong_normals == 0,
          std::format("{}: {} wrong values, {} wrong normals", name, wrong_values, wrong_normals));
    if (drawn.size() > 5000)
    {
        const double per_triangle = double(g.display.vertices.size()) / double(drawn.size());
        check(per_triangle < 1.25, std::format("{}: {:.2f} vertices per triangle", name, per_triangle));
    }
}

void test_closed()
{
    const proc::Mesh64 sphere = proc::gen::icosphere(1.0, 4);
    const size_t triangles = sphere.cell_blocks[0].connectivity.size() / 3;
    const auto closed = [](const proc::Mesh64& mesh) { return geometry_of(mesh).closed; };
    check(closed(sphere), "a sphere is closed");
    check(closed(separate_triangles(sphere)), "a sphere of separate triangles is closed");
    check(closed(proc::gen::torus(1.0, 0.3, 60, 30)), "a torus is closed");
    check(closed(proc::gen::box({0, 0, 0}, {1, 2, 3}, 4, 5, 6)), "a box of quads is closed");
    check(closed(hollow_cube(9)), "a cube with a cavity is closed");
    check(!closed(proc::gen::annulus(1.0, 0.5, 20, 20)), "a ring is not closed");

    proc::Mesh64 mesh = sphere;
    flip(mesh, 7, 8);
    check(!closed(mesh), "one flipped face: not closed");
    mesh = sphere;
    flip(mesh, 0, triangles);
    check(!closed(mesh), "inside out: not closed");
    mesh = sphere;
    mesh.cell_blocks[0].connectivity.resize(3 * (triangles - 1));
    check(!closed(mesh), "one missing face: not closed");
    mesh = sphere;
    append(mesh, proc::gen::icosphere(0.5, 3, Vector3d(3, 0, 0)));
    check(closed(mesh), "two spheres are closed");
    flip(mesh, triangles, mesh.cell_blocks[0].connectivity.size() / 3);
    check(!closed(mesh), "two spheres, the small one inside out: not closed");
}

// The picture with everything drawn and with what does not show left out: no difference at all.
void test_same_picture(const VulkanContext& ctx)
{
    constexpr uint32_t size = 360;
    ImageFrame frame(ctx);
    ImGuiLayer imgui(ctx, frame.render_pass());
    ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
    renderer.resize(size, size);

    proc::Mesh64 open = proc::gen::icosphere(1.0, 5);
    flip(open, 100, 140);
    proc::Mesh64 torus = proc::gen::torus(1.0, 0.35, 180, 90);
    std::vector<double> heights, numbers;
    for (size_t i = 0; i < torus.points.size(); i += 3)
    {
        heights.push_back(torus.points[i + 1]);
    }
    for (size_t c = 0; c < torus.cell_blocks[0].connectivity.size() / 3; ++c)
    {
        numbers.push_back(double(c % 7));
    }
    torus.point_data["height"] = Field{"height", 1, DataVariant{heights}};
    torus.cell_blocks[0].cell_data["number"] = Field{"number", 1, DataVariant{numbers}};
    const std::pair<std::string, proc::Mesh64> meshes[] = {
        {"torus", std::move(torus)},
        {"hollow cube", hollow_cube(30)},
        {"box of quads", proc::gen::box({-1, -1, -1}, {1, 1, 1}, 40, 40, 40)},
        {"sphere with flipped faces", std::move(open)}};
    // From outside, close by, in the hole of the torus, inside of the meshes.
    const Vector3f eyes[] = {{0.0f, 0.0f, 4.0f},     {3.0f, 2.0f, 1.0f},   {-30.0f, 20.0f, 12.0f},
                             {1.25f, 1.1f, 0.9f},    {1.06f, 0.4f, 0.2f},  {0.05f, 0.02f, 0.1f},
                             {1.0f, 0.02f, 0.1f},    {0.8f, -0.6f, 0.75f}, {0.0f, 1.012f, 0.31f},
                             {-1.37f, 0.03f, -0.02f}};
    const Vector3f targets[] = {{0.0f, 0.0f, 0.0f}, {0.7f, 0.4f, -0.9f}};

    for (const auto& [name, mesh] : meshes)
    {
        Scene scene(ctx);
        SceneObject& obj = scene.add_mesh(name, mesh, Vector3d(0.0, 0.0, 0.0));
        struct Look
        {
            std::string name;
            std::function<void(View&)> set;
            bool headset = false; // edges fade as seen from between two eyes
        };
        std::vector<Look> looks = {
            {"surface and edges", [](View&) {}},
            {"surface and edges in a headset", [](View&) {}, true},
            {"edges and nodes", [](View& v) { v.settings.show_surface = false, v.settings.show_nodes = true; }},
            {"surface and nodes", [](View& v) { v.settings.show_edges = false, v.settings.show_nodes = true; }},
            {"transparent", [](View& v) { v.settings.surface_opacity = 0.4f; }}};
        if (name == "torus")
        {
            looks.push_back({"point data", [&](View&) { obj.set_color_by(FieldAssociation::Point, "height", 0); }});
            looks.push_back({"cell data", [&](View&) { obj.set_color_by(FieldAssociation::Cell, "number", 0); }});
            looks.push_back({"exploded, cell data", [](View& v) { v.settings.explode.enabled = true; }});
        }
        // (last: from then on the per-cell geometry is there, also for the smallest gap)
        looks.push_back({"exploded", [](View& v) { v.settings.explode.enabled = true; }});
        looks.push_back({"exploded in a headset", [](View& v) { v.settings.explode.enabled = true; }, true});
        looks.push_back(
            {"exploded, nodes", [](View& v) { v.settings.explode.enabled = v.settings.show_nodes = true; }});
        for (const Look& look : looks)
        {
            View view;
            look.set(view);
            const bool exploded = view.settings.explode.enabled;
            view.settings.explode.value = exploded ? view.settings.explode.gap : 0.0f; // (no animation)
            check(!exploded || settle(scene, view.settings), "the scene gets ready");
            View* views[] = {&view};
            size_t different = 0, corners_different = 0, shown = 0;
            for (const Vector3f& eye : eyes)
            {
                for (const Vector3f& target : targets)
                {
                    Frustum f;
                    f.eye = eye.cast<double>();
                    const Vector3f back = (eye - target).normalized();
                    const Vector3f right = Vector3f::UnitY().cross(back).normalized();
                    Eigen::Matrix3f axes;
                    axes << right, back.cross(right), back;
                    f.orientation = Eigen::Quaternionf(axes);
                    f.half = {0.9f, 0.9f};
                    f.center = {0.1f, -0.05f};
                    f.z_near = 0.02f;
                    f.z_far = 100.0f;
                    RoomItems room;
                    if (look.headset)
                    {
                        room.between_eyes = eye + 0.03f * right;
                    }
                    const auto picture = [&](bool skip_hidden, float gap) {
                        renderer.set_skip_hidden(skip_hidden);
                        view.settings.explode.value = gap;
                        scene.sync_views(views);
                        const std::vector<DrawItem> items = scene.draw_items(view);
                        imgui.begin_offscreen_frame(float(size), float(size));
                        ImDrawData* overlays = imgui.end_frame();
                        const FrameUnderlay underlay{renderer.image(), {size, size}, {0, 0}};
                        return frame.render(
                            size, size, overlays,
                            [&](VkCommandBuffer cb) { renderer.record(cb, f, items, {}, {}, view.settings, {}, room); },
                            view.settings.background, {&underlay, 1});
                    };
                    const auto count = [](const RgbaImage& a, const RgbaImage& b, int tolerance) {
                        size_t n = 0;
                        for (size_t i = 0; i < a.rgba.size(); i += 4)
                        {
                            int most = 0;
                            for (size_t c = 0; c < 3; ++c)
                            {
                                most = std::max(most, std::abs(int(a.rgba[i + c]) - int(b.rgba[i + c])));
                            }
                            n += most > tolerance;
                        }
                        return n;
                    };
                    const float gap = exploded ? view.settings.explode.gap : 0.0f;
                    const RgbaImage all = picture(false, gap), some = picture(true, gap);
                    different += count(all, some, 0);
                    for (size_t i = 0; i < all.rgba.size(); i += 4)
                    {
                        shown += all.rgba[i] != all.rgba[0];
                    }
                    if (view.settings.surface_opacity == 1.0f && view.settings.show_surface && !exploded)
                    {
                        // With next to no gap every face is drawn on its own (surface.vert): the same colors.
                        corners_different += count(all, picture(false, 1e-7f), 2);
                    }
                }
            }
            check(shown > 100'000, std::format("{}, {}: there is something to see", name, look.name));
            // (Where a line just grazes the outline of the mesh, a hidden edge may have reached a pixel over it.)
            check(double(different) <= 2e-6 * double(shown),
                  std::format("{}, {}: {} pixels change without what is hidden", name, look.name, different));
            check(double(corners_different) < 1e-3 * double(shown),
                  std::format("{}, {}: {} pixels differ from the surface face by face", name, look.name,
                              corners_different));
        }
    }
    renderer.set_skip_hidden(true);
}

} // namespace

void test_draw_chunks(const VulkanContext& ctx)
{
    std::cout << "drawing big meshes: the same faces, the same picture\n";
    test_same_faces("triangle", proc::gen::icosphere(1.0, 0));
    test_same_faces("sphere", proc::gen::icosphere(1.0, 6));
    test_same_faces("separate triangles", separate_triangles(proc::gen::icosphere(1.0, 2)));
    test_same_faces("box of quads", proc::gen::box({0, 0, 0}, {1, 2, 3}, 40, 50, 60));
    test_same_faces("quads and triangles", proc::gen::cubesphere(1.0, 12, /*mixed=*/true));
    test_same_faces("hollow cube", hollow_cube(12));
    test_closed();
    test_same_picture(ctx);
}
