#include "surface_order_test.hpp"

#include "check.hpp"
#include "core/generators/surface_generators.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "parallel/parallel.hpp"
#include "render/mesh_geometry.hpp"
#include "render/per_cell_geometry.hpp"
#include "render/surface_order.hpp"
#include "render/viewport_renderer.hpp"
#include "scene/scene.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <format>
#include <iostream>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace mesh_tools;
using namespace mesh_tools::viewer;
using Eigen::Matrix4f;
using Eigen::Vector3d;
using Eigen::Vector3f;

namespace
{

Vector3f vec(const std::array<float, 3>& p)
{
    return {p[0], p[1], p[2]};
}

std::shared_ptr<const MeshGeometry> surface_of(const proc::Mesh64& mesh)
{
    return std::make_shared<MeshGeometry>(build_mesh_geometry(mesh, proc::TopologyMode::Boundary, Vector3d::Zero()));
}

std::shared_ptr<const PerCellGeometry> cells_of(const proc::Mesh64& mesh)
{
    return std::make_shared<PerCellGeometry>(mesh, Vector3d::Zero());
}

// Where the GPU puts the vertex that an index stands for.
Vector3f position(const TransparentSurface& surface, uint32_t block, uint32_t index, const SurfacePose& pose,
                  uint32_t object)
{
    Vector3f p;
    if (const auto* cells = dynamic_cast<const PerCellGeometry*>(surface.faces.get())) // (as in shaders/cells.glsl)
    {
        const PerCellBlock& b = cells->blocks()[block];
        const uint32_t per_cell = 3 * b.triangles_per_cell, place = index / per_cell;
        uint32_t slot = index % per_cell / 3, face = 0;
        while (slot + 2 >= b.faces[face].num_nodes)
        {
            slot -= b.faces[face++].num_nodes - 2u;
        }
        const uint32_t cell = cells->draw_order()[b.first_cell + place];
        const auto at = [&](size_t k) {
            const uint32_t node =
                cells->connectivity()[b.first_connectivity + size_t(cell) * b.nodes_per_cell + b.faces[face].nodes[k]];
            return Vector3f(Vector3f::Map(cells->positions().data() + 3 * size_t(node)));
        };
        size_t corner = index % 3;
        if (b.faces[face].num_nodes == 4)
        {
            const bool split02 = (at(2) - at(0)).squaredNorm() <= (at(3) - at(1)).squaredNorm();
            constexpr size_t corners[2][2][3] = {{{0, 1, 3}, {1, 2, 3}}, {{0, 1, 2}, {0, 2, 3}}};
            corner = corners[split02][slot][corner];
        }
        const Vector3f center = Vector3f::Map(cells->centers().data() + 3 * size_t(b.first_cell + cell));
        p = center + pose.shrink * (at(corner) - center);
    }
    else
    {
        const auto& mesh = dynamic_cast<const MeshGeometry&>(*surface.faces);
        if (surface.gap)
        {
            const SurfaceVertex& v = mesh.surface_vertices[index];
            p = vec(v.center) + pose.shrink * (vec(v.position) - vec(v.center));
        }
        else
        {
            p = vec(mesh.display.vertices[index].position);
        }
    }
    return (pose.models[object] * p.homogeneous()).head<3>();
}

// Rays from the eye through the scene: of any two surfaces one after the other, how many are drawn in the
// wrong order (as a fraction)? Also checks that every triangle is there once.
double wrong_order(std::span<const TransparentSurface> surfaces, const SurfacePose& pose, SurfaceSorter& sorter,
                   int rays = 400)
{
    const std::vector<SurfaceDraw> draws = sorter.sort(pose);
    std::vector<Vector3f> corners;
    std::set<std::array<uint32_t, 5>> triangles;
    corners.reserve(sorter.indices().size());
    for (const SurfaceDraw& d : draws)
    {
        for (uint32_t i = d.first; i < d.first + d.count; ++i)
        {
            corners.push_back(position(surfaces[d.object], d.block, sorter.indices()[i], pose, d.object));
        }
        for (uint32_t i = d.first; i < d.first + d.count; i += 3)
        {
            const uint32_t* c = sorter.indices().data() + i;
            triangles.insert({d.object, d.block, c[0], c[1], c[2]});
        }
    }
    check(corners.size() == sorter.indices().size() && triangles.size() == corners.size() / 3,
          "every triangle is drawn once");
    std::mt19937 random(7);
    std::uniform_int_distribution<size_t> any(0, corners.size() / 3 - 1);
    std::vector<Vector3f> directions; // towards a triangle each
    for (int i = 0; i < rays; ++i)
    {
        const Vector3f* c = &corners[3 * any(random)];
        directions.push_back((0.4f * c[0] + 0.35f * c[1] + 0.25f * c[2] - pose.eye).normalized());
    }
    std::vector<std::pair<size_t, size_t>> pairs(directions.size()); // wrong, all
    std::atomic<size_t> missed = 0;
    parallel::for_each_index(
        directions.size(),
        [&](size_t r) {
            std::vector<std::pair<float, size_t>> hits;
            for (size_t t = 0; t < corners.size(); t += 3)
            {
                const Vector3f e1 = corners[t + 1] - corners[t], e2 = corners[t + 2] - corners[t];
                const Vector3f h = directions[r].cross(e2), s = pose.eye - corners[t], q = s.cross(e1);
                const float a = e1.dot(h), u = s.dot(h) / a, v = directions[r].dot(q) / a, d = e2.dot(q) / a;
                if (u > 0.0f && v > 0.0f && u + v < 1.0f && d > 0.0f)
                {
                    hits.emplace_back(-d, t);
                }
            }
            std::sort(hits.begin(), hits.end()); // far ones first
            missed += hits.empty();
            for (size_t i = 1; i < hits.size(); ++i)
            {
                if (hits[i].first - hits[i - 1].first > 1e-4f) // (else they lie on each other)
                {
                    pairs[r].first += hits[i].second < hits[i - 1].second;
                    ++pairs[r].second;
                }
            }
        },
        8);
    size_t wrong = 0, all = 0;
    for (const auto& [w, a] : pairs)
    {
        wrong += w;
        all += a;
    }
    check(missed < directions.size() / 20, "the rays hit something");
    return double(wrong) / double(std::max<size_t>(all, 1));
}

void append(proc::Mesh64& mesh, const proc::Mesh64& other) // its blocks, as more blocks
{
    const auto offset = int64_t(mesh.points.size() / 3);
    mesh.points.insert(mesh.points.end(), other.points.begin(), other.points.end());
    for (const auto& block : other.cell_blocks)
    {
        mesh.cell_blocks.push_back(block);
        for (int64_t& node : mesh.cell_blocks.back().connectivity)
        {
            node += offset;
        }
    }
}

// n x n x n cubes.
proc::Mesh64 cubes(int64_t n)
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
                for (int64_t k = 0; k < 8 && x < n && y < n && z < n; ++k)
                {
                    mesh.cell_blocks[0].connectivity.push_back(node(x + (k >> 2 & 1), y + (k >> 1 & 1), z + (k & 1)));
                }
            }
        }
    }
    return mesh;
}

SurfacePose seen_from(const Vector3f& eye, float shrink = 1.0f, size_t objects = 1)
{
    return {std::vector<Matrix4f>(objects, Matrix4f::Identity()), shrink, eye};
}

void test_sorting()
{
    const Vector3f eyes[] = {{0.0f, 0.0f, 3.0f}, {1.2f, 0.5f, 0.8f}, {0.9f, 0.65f, 0.1f}, {0.1f, 0.2f, 0.05f}};
    const std::pair<std::string, proc::Mesh64> meshes[] = {
        {"sphere", proc::gen::icosphere(1.0, 4)},
        {"torus", proc::gen::torus(1.0, 0.35, 90, 45)},
        {"box of quads", proc::gen::box({-1, -1, -1}, {1, 1, 1}, 5, 6, 7)},
        {"cubes", cubes(4)}};
    for (const auto& [name, mesh] : meshes)
    {
        const TransparentSurface looks[] = {
            {.faces = surface_of(mesh)}, {.faces = surface_of(mesh), .gap = true}, {.faces = cells_of(mesh)}};
        for (const TransparentSurface& look : looks)
        {
            const bool exploded = &look != &looks[0];
            SurfaceSorter sorter({&look, 1});
            check(sorter.indices().size() == 3 * look.faces->triangle_count(), name + ": all triangles");
            for (const Vector3f& eye : eyes)
            {
                const double wrong = wrong_order({&look, 1}, seen_from(eye, exploded ? 0.8f : 1.0f), sorter);
                check(wrong < 0.003, std::format("{}, look {}: {:.2f} % wrong", name, &look - looks, 100.0 * wrong));
            }
        }
    }

    // So fine that neighbors are drawn together: surfaces that lie well apart are still in order.
    const TransparentSurface fine[] = {{.faces = surface_of(proc::gen::torus(1.0, 0.35, 600, 200))}};
    SurfaceSorter sorter(fine);
    const double wrong = wrong_order(fine, seen_from(eyes[1]), sorter, 100);
    check(wrong < 0.02, std::format("a fine mesh: {:.2f} % wrong", 100.0 * wrong));

    // Two objects through each other, and one of them moved, turned and scaled.
    const TransparentSurface two[] = {{.faces = surface_of(proc::gen::torus(1.0, 0.3, 60, 30))},
                                      {.faces = cells_of(proc::gen::icosphere(0.9, 3))}};
    SurfaceSorter both(two);
    SurfacePose pose = seen_from({0.4f, 0.9f, 2.0f}, 0.9f, 2);
    double error = wrong_order(two, pose, both);
    check(error < 0.02, std::format("two objects through each other: {:.2f} % wrong", 100.0 * error));
    pose.models[1].topLeftCorner<3, 3>() =
        1.4f * Eigen::AngleAxisf(0.7f, Vector3f(1.0f, 2.0f, 0.5f).normalized()).toRotationMatrix();
    pose.models[1].topRightCorner<3, 1>() = Vector3f(0.5f, -0.1f, 0.4f);
    error = wrong_order(two, pose, both);
    check(error < 0.02, std::format("... after one has moved: {:.2f} % wrong", 100.0 * error));

    // Blocks: hidden ones are not there; colored ones need draws of their own, but not too many.
    proc::Mesh64 blocks = proc::gen::icosphere(1.0, 5);
    append(blocks, proc::gen::icosphere(1.02, 5));
    append(blocks, proc::gen::icosphere(1.04, 5));
    TransparentSurface layers[] = {{.faces = surface_of(blocks), .block_colors = true}};
    SurfaceSorter many(layers);
    const size_t draws = many.sort(seen_from({0.0f, 0.0f, 3.0f})).size();
    check(draws > 100 && draws <= SurfaceSorter::max_draws, std::format("three layers: {} draws", draws));
    layers[0].block_colors = false;
    check(SurfaceSorter(layers).sort(seen_from({0.0f, 0.0f, 3.0f})).size() == 1, "one color: one draw");
    for (const bool per_cell : {false, true})
    {
        TransparentSurface part[] = {{.faces = layers[0].faces, .block_colors = true, .visible_blocks = {1, 0, 1}}};
        part[0].faces = per_cell ? std::shared_ptr<const FaceGeometry>(cells_of(blocks)) : part[0].faces;
        SurfaceSorter some(part);
        bool hidden = true;
        for (const SurfaceDraw& d : some.sort(seen_from({0.0f, 0.0f, 3.0f})))
        {
            hidden = hidden && d.block != 1;
        }
        check(hidden && some.indices().size() == 2 * part[0].faces->triangle_count(), "a hidden block is not drawn");
    }

    TransparentSurface nothing[] = {{.faces = layers[0].faces, .visible_blocks = {0, 0, 0}}};
    check(SurfaceSorter(nothing).sort(seen_from({0.0f, 0.0f, 3.0f})).empty(), "nothing to sort");
}

// Squares, one behind the other, of size 2 and facing z: a mesh with a value per square.
proc::Mesh64 squares(const std::vector<std::pair<double, double>>& z_and_value)
{
    proc::Mesh64 mesh;
    mesh.cell_blocks.push_back({"squares", elements::Quad, {}, {}});
    std::vector<double> values;
    for (const auto& [z, value] : z_and_value)
    {
        const auto first = int64_t(mesh.points.size() / 3);
        mesh.points.insert(mesh.points.end(), {-1, -1, z, -1, 1, z, 1, -1, z, 1, 1, z});
        for (int64_t k = 0; k < 4; ++k)
        {
            mesh.cell_blocks[0].connectivity.push_back(first + k);
        }
        values.push_back(value);
    }
    mesh.cell_blocks[0].cell_data["value"] = Field{"value", 1, DataVariant{values}};
    return mesh;
}

using Color = std::array<double, 3>;

void test_pictures(const VulkanContext& ctx)
{
    ImageFrame window(ctx);
    const ImGuiLayer ui(ctx, window.render_pass());
    ViewportRenderer renderer(ctx, VK_SAMPLE_COUNT_1_BIT);
    renderer.resize(64, 64);
    View view;
    view.settings.background = {0.0f, 0.0f, 0.0f, 1.0f};
    view.settings.show_edges = false;
    view.settings.lighting = view.settings.tint_back_faces = false;
    view.settings.surface_opacity = 0.5f;
    view.camera.scene_radius = 4.0f;
    View* views[] = {&view};
    const auto middle = [&](const std::vector<DrawItem>& items, const Vector3f& eye) { // color of the pixel
        view.camera.orientation = Eigen::Quaternionf::FromTwoVectors(Vector3f::UnitZ(), eye.normalized());
        view.camera.target = Vector3f::Zero();
        view.camera.distance = eye.norm();
        ctx.immediate_submit(
            [&](VkCommandBuffer cb) { renderer.record(cb, view.camera.frustum(1.0f), items, {}, {}, view.settings); });
        const RgbaImage image = read_image(ctx, renderer.image(), 64, 64, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        const uint8_t* p = image.rgba.data() + 4 * (31 * 64 + 34); // (not on the squares' diagonals)
        return Color{double(p[0]), double(p[1]), double(p[2])};
    };
    const auto over = [](std::initializer_list<Color> far_to_near) {
        Color out{};
        for (const Color& c : far_to_near)
        {
            for (size_t i = 0; i < 3; ++i)
            {
                out[i] = 0.5 * c[i] * 255.0 + 0.5 * out[i];
            }
        }
        return out;
    };
    const auto check_color = [](const Color& is, const Color& expected, const std::string& what) {
        double most = 0.0;
        for (size_t i = 0; i < 3; ++i)
        {
            most = std::max(most, std::abs(is[i] - expected[i]));
        }
        check(most <= 2.5, std::format("{}: {:.0f} {:.0f} {:.0f} instead of {:.0f} {:.0f} {:.0f}", what, is[0], is[1],
                                       is[2], expected[0], expected[1], expected[2]));
    };
    const Vector3f front(0.0f, 0.0f, 9.0f), behind(0.0f, 0.0f, -9.0f);

    // Three objects, in any order.
    {
        Scene scene(ctx);
        const Color colors[] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; // at z = -1, 0, 1
        std::vector<size_t> order = {0, 1, 2};
        for (const size_t i : order)
        {
            scene.add_mesh("square", squares({{double(i) - 1.0, 0.0}}), Vector3d::Zero());
        }
        do
        {
            scene.sync_views(views);
            const std::vector<DrawItem> all = scene.draw_items(view);
            std::vector<DrawItem> items;
            for (const size_t i : order)
            {
                items.push_back(all[i]);
                items.back().color = {float(colors[i][0]), float(colors[i][1]), float(colors[i][2]), 1.0f};
            }
            check_color(middle(items, front), over({colors[0], colors[1], colors[2]}), "three squares from the front");
            check_color(middle(items, behind), over({colors[2], colors[1], colors[0]}), "three squares from behind");
            for (DrawItem& item : items) // the first one comes to the front (somebody has moved it)
            {
                item.model(2, 3) += item.color->at(0) > 0.5f ? 3.0f : 0.0f;
            }
            check_color(middle(items, front), over({colors[1], colors[2], colors[0]}), "one of them has moved");
        } while (std::next_permutation(order.begin(), order.end()));
        ctx.wait_idle();
    }

    // One mesh, colored by data, without and with a gap: the same picture however its cells are numbered.
    const std::vector<std::pair<double, double>> up = {{-1.0, 0.0}, {-0.2, 1.0}, {0.4, 0.3}, {1.0, 0.6}};
    const std::vector<std::pair<double, double>> down(up.rbegin(), up.rend());
    Color seen[3][2][2]; // look, numbering, side
    for (size_t numbering = 0; numbering < 2; ++numbering)
    {
        Scene scene(ctx);
        SceneObject& mesh = scene.add_mesh("squares", squares(numbering == 0 ? up : down), Vector3d::Zero());
        mesh.set_color_by(FieldAssociation::Cell, "value", 0);
        for (size_t look = 0; look < 3; ++look)
        {
            // (while the cells of the exploded view are not there yet, the surface is drawn with a gap)
            view.settings.explode.enabled = look > 0;
            view.settings.explode.value = look > 0 ? view.settings.explode.gap : 0.0f;
            check(look < 2 || settle(scene, view.settings), "the exploded view is there");
            scene.sync_views(views);
            const std::vector<DrawItem> items = scene.draw_items(view);
            check(items.size() == 1 && (items[0].cells != nullptr) == (look == 2), "the look");
            seen[look][numbering][0] = middle(items, front);
            seen[look][numbering][1] = middle(items, behind);
        }
        view.settings.explode = {};
        ctx.wait_idle();
    }
    for (size_t look = 0; look < 3; ++look)
    {
        for (size_t side = 0; side < 2; ++side)
        {
            check_color(seen[look][0][side], seen[0][0][side], std::format("look {}, side {}", look, side));
            check_color(seen[look][1][side], seen[0][0][side], std::format("look {}, side {}, renumbered", look, side));
        }
    }
    check(std::abs(seen[0][0][0][0] - seen[0][0][1][0]) + std::abs(seen[0][0][0][2] - seen[0][0][1][2]) > 10.0,
          "the two sides differ");
}

// Sorting in the background: pictures do not wait, and no list changes while the GPU may be drawing from it.
void test_background(const VulkanContext& ctx)
{
    Scene scene(ctx);
    View view;
    View* views[] = {&view};
    scene.add_mesh("sphere", proc::gen::icosphere(1.0, 5));
    scene.sync_views(views);
    std::vector<DrawItem> items = scene.draw_items(view);
    SurfaceOrder order(ctx);
    const auto eye = [](int i) {
        return Vector3f(3.0f * std::cos(0.1f * float(i)), 0.0f, 3.0f * std::sin(0.1f * float(i)));
    };
    order.update(items, 1.0f, eye(0), /*max_wait_ms=*/0.0);
    check(order.up_to_date() && order.draws().size() == 1, "the first picture waits for its order");
    std::vector<VkBuffer> lists = {order.indices()};
    int late = 0;
    for (int i = 1; i < 60; ++i)
    {
        order.update(items, 1.0f, eye(i), 0.0);
        late += !order.up_to_date();
        lists.push_back(order.indices());
        check(!order.draws().empty(), "there always is an order");
    }
    check(late > 30, std::format("the others take what there is: {} late", late));
    for (int i = 0; i < 1000 && !order.up_to_date(); ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        order.update(items, 1.0f, eye(59), 0.0);
        lists.push_back(order.indices());
    }
    check(order.up_to_date(), "it gets there");
    size_t early = 0;
    for (size_t i = 2; i < lists.size(); ++i) // a list that comes back was not in use in the picture before
    {
        early += lists[i] == lists[i - 2] && lists[i] != lists[i - 1];
    }
    check(early == 0, std::format("{} lists are written while the GPU may read them", early));
    check(std::set<VkBuffer>(lists.begin(), lists.end()).size() <= 4, "a few lists are enough");

    const VkBuffer before = order.indices();
    order.update(items, 1.0f, eye(59) + Vector3f(0.001f, 0.0f, 0.0f), SurfaceOrder::wait, 0.002f);
    check(order.indices() == before && order.up_to_date(), "a trembling head changes nothing");
    order.update(items, 1.0f, eye(59) + Vector3f(0.01f, 0.0f, 0.0f), SurfaceOrder::wait, 0.002f);
    check(order.indices() != before && order.up_to_date(), "a moving one does");
    order.update({}, 1.0f, eye(0));
    check(order.draws().empty() && order.up_to_date(), "no surfaces");
    items[0].faces = nullptr;
    order.update(items, 1.0f, eye(0));
    check(order.draws().empty() && order.up_to_date(), "a surface that cannot be sorted is drawn as it is");
    ctx.wait_idle();
}

} // namespace

void test_surface_order(const VulkanContext& ctx)
{
    std::cout << "transparent surfaces: from far to near\n";
    test_sorting();
    test_pictures(ctx);
    test_background(ctx);
}
