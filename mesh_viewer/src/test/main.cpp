// Offscreen rendering without a window: needs a Vulkan device, no display.
//   mesh_viewer_test [out_dir]           (out_dir: where the rendered PNGs go, for looking at them)
//   mesh_viewer_test --vr-benchmark ...  (no tests: headset_benchmark.hpp)

#include "canvas_test.hpp"
#include "check.hpp"
#include "core/generators/surface_generators.hpp"
#include "draw_chunks_test.hpp"
#include "eye_picture_test.hpp"
#include "headset_benchmark.hpp"
#include "headset_mode_test.hpp"
#include "headset_test.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "open_mesh_test.hpp"
#include "parallax_test.hpp"
#include "picking/gpu_picker.hpp"
#include "picking/ray_picker.hpp"
#include "render/png.hpp"
#include "scene/harmonic_series.hpp"
#include "scene/mesh_info.hpp"
#include "scene/scene.hpp"
#include "scene/selection.hpp"
#include "stereo_test.hpp"
#include "surface_order_test.hpp"
#include "ui/color_legend.hpp"
#include "vulkan/context.hpp"

#include <chrono>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <functional>
#include <iostream>
#include <optional>
#include <set>
#include <string>
#include <thread>
#include <utility>

using namespace mesh_tools;
using namespace mesh_tools::viewer;

namespace
{

const uint8_t* pixel(const RgbaImage& img, uint32_t x, uint32_t y)
{
    return &img.rgba[(size_t(y) * img.width + x) * 4];
}

bool is_background(const RgbaImage& img, uint32_t x, uint32_t y, const std::array<float, 4>& bg)
{
    const uint8_t* p = pixel(img, x, y);
    for (int c = 0; c < 3; ++c)
    {
        if (std::abs(int(p[c]) - int(std::lround(bg[size_t(c)] * 255.0f))) > 2)
        {
            return false;
        }
    }
    return true;
}

// Fraction of non-background pixels in [x0, x1) x [y0, y1).
double coverage(const RgbaImage& img, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1,
                const std::array<float, 4>& bg)
{
    size_t hit = 0;
    for (uint32_t y = y0; y < y1; ++y)
    {
        for (uint32_t x = x0; x < x1; ++x)
        {
            hit += is_background(img, x, y, bg) ? 0 : 1;
        }
    }
    return double(hit) / double(size_t(x1 - x0) * (y1 - y0));
}

// A height map of quads (like terrain): their corners do not lie in one plane, so neither does a cell's center.
proc::Mesh64 bent_quads(int64_t n)
{
    proc::Mesh64 mesh;
    mesh.cell_blocks.push_back({"ground", ElementType(1, 2), {}, {}});
    for (int64_t i = 0; i <= n; ++i)
    {
        for (int64_t j = 0; j <= n; ++j)
        {
            const double x = double(i), y = double(j);
            mesh.points.insert(mesh.points.end(), {x, y, 0.4 * std::sin(0.9 * x) * std::cos(0.8 * y)});
            if (i < n && j < n)
            {
                const int64_t a = i * (n + 1) + j, b = a + n + 1;
                auto& corners = mesh.cell_blocks[0].connectivity;
                corners.insert(corners.end(), {a, b, a + 1, b + 1}); // (the second edge is the first one moved)
            }
        }
    }
    return mesh;
}

// The exploded view of a surface of quads that are not flat: every one is there, from both sides, with the
// color of the side that is seen, and can be picked.
void test_exploded_bent_quads(const VulkanContext& ctx, OffscreenRenderer& renderer,
                              const std::function<void(const RgbaImage&, const std::string&)>& save)
{
    std::cout << "exploded view of quads that are not flat\n";
    constexpr uint32_t size = 300;
    constexpr int64_t n = 12;
    Scene scene(ctx);
    scene.add_mesh("ground", bent_quads(n));
    RayPicker ray_picker;
    GpuPicker gpu_picker(ctx);
    for (const bool above : {true, false})
    {
        View view;
        view.settings.legend = LegendPlacement::Hidden;
        view.settings.show_edges = false;
        view.settings.lighting = false;
        view.settings.background = {0.0f, 0.0f, 0.0f, 1.0f};
        view.settings.surface_color = {0.0f, 1.0f, 0.0f, 1.0f}; // (seen from behind: tinted, less green)
        view.settings.explode.enabled = true;
        view.camera.set_view(above ? ViewPreset::NegZ : ViewPreset::PosZ, /*animate=*/false);
        for (const float opacity : {1.0f, 0.9f})
        {
            view.settings.surface_opacity = opacity;
            const RgbaImage image = renderer.render(scene, view, {}, size, size, /*fit=*/true);
            save(image, std::format("bent_quads_{}_{}.png", above ? "above" : "below",
                                    opacity < 1.0f ? "clear" : "opaque"));
            const std::vector<DrawItem> items = scene.draw_items(view);
            std::set<int64_t> cells;
            int missing = 0, wrong_side = 0, unlike = 0;
            for (uint32_t y = 2; y < size; y += 4)
            {
                for (uint32_t x = 2; x < size; x += 4)
                {
                    PickRequest request;
                    request.pixel = {float(x) + 0.5f, float(y) + 0.5f};
                    request.viewport = {float(size), float(size)};
                    request.camera = &view.camera;
                    request.items = items;
                    request.shrink = 1.0f - view.settings.explode_value();
                    const auto hit = ray_picker.pick(request).hit;
                    const auto same = [&](const std::optional<PickHit>& other) {
                        return other.has_value() == hit.has_value() && (!hit || other->cell == hit->cell);
                    };
                    int around = 0; // neighbor pixels that show the same cell: not at its rim
                    for (const auto& [dx, dy] : {std::pair(1, 0), std::pair(-1, 0), std::pair(0, 1), std::pair(0, -1)})
                    {
                        PickRequest beside = request;
                        beside.pixel += Eigen::Vector2f(float(dx), float(dy));
                        around += same(ray_picker.pick(beside).hit);
                    }
                    if (!hit || around < 4)
                    {
                        continue;
                    }
                    cells.insert(int64_t(hit->cell));
                    const uint8_t* p = pixel(image, x, y);
                    missing += p[0] + p[1] + p[2] < 30;
                    wrong_side += (p[1] > 150) != above;
                    unlike += !same(gpu_picker.pick(request).hit);
                }
            }
            const std::string where = std::format("{}, opacity {}", above ? "from above" : "from below", opacity);
            check(cells.size() == size_t(n * n),
                  std::format("{}: {} of {} cells looked at", where, cells.size(), n * n));
            check(missing == 0, std::format("{}: {} pixels of cells are empty", where, missing));
            check(wrong_side == 0, std::format("{}: {} pixels show the wrong side", where, wrong_side));
            check(unlike == 0, std::format("{}: the GPU picks {} pixels unlike the CPU", where, unlike));
        }
    }
}

} // namespace

int run_tests(int argc, char** argv)
{
    const std::filesystem::path out_dir = argc > 1 ? std::filesystem::path(argv[1]) : std::filesystem::path();
    auto save = [&](const RgbaImage& img, const std::string& name) {
        if (!out_dir.empty())
        {
            std::filesystem::create_directories(out_dir);
            write_png(out_dir / name, img.width, img.height, img.rgba);
        }
    };

    std::cout << "selection: Ctrl+click one level up, Ctrl+A\n";
    {
        using K = SelectionItem;
        Selection s;
        s.set(K::make_cell(7, 1, 42));
        apply_pick(s, std::nullopt, ClickModifiers{.up = true});
        check(s.items == std::vector{K::make_block(7, 1)}, "a cell goes up to its block");
        apply_pick(s, std::nullopt, ClickModifiers{.up = true});
        check(s.items == std::vector{K::make_object(7)}, "a block goes up to its object");
        apply_pick(s, std::nullopt, ClickModifiers{.up = true});
        check(s.items == std::vector{K::make_object(7)}, "an object stays (no level above)");

        SelectAllSource src;
        src.objects = {3, 7, 9};
        src.num_blocks = [](ObjectId id) { return id == 7 ? 2u : 1u; };
        src.num_cells = [](ObjectId, uint32_t block) { return block == 0 ? 4u : 500u; };
        Selection none;
        select_all(none, src, 100);
        check(none.items.size() == 3 && none.primary()->kind == K::Kind::Object, "nothing selected: all objects");
        Selection obj;
        obj.set(K::make_object(7));
        select_all(obj, src, 100);
        check(obj.items.size() == 3 && *obj.primary() == K::make_object(7), "an object: all objects, it stays primary");
        Selection block;
        block.set(K::make_block(7, 1));
        select_all(block, src, 100);
        check(block.items == std::vector{K::make_block(7, 0), K::make_block(7, 1)}, "a block: all blocks of its object");
        Selection cell;
        cell.set(K::make_cell(7, 0, 2));
        check(select_all(cell, src, 100) && cell.items.size() == 4 && *cell.primary() == K::make_cell(7, 0, 2),
              "a cell: all cells of its block");
        Selection big;
        big.set(K::make_cell(7, 1, 2));
        check(!select_all(big, src, 100) && big.items == std::vector{K::make_block(7, 1)},
              "a cell of a block above the limit: the block");
    }

    std::cout << "legend ticks\n";
    {
        const LegendTicks a = legend_ticks(0.0, 0.0010984, 6);
        check(a.exponent == "×10⁻³", "small values share a power of ten: " + a.exponent);
        check(!a.labels.empty() && a.labels.front() == "0.0" && a.labels.back() == "1.0", "labels 0.0 ... 1.0");
        const LegendTicks b = legend_ticks(-1.26831, 1.34982, 5);
        check(b.exponent.empty() && b.labels == std::vector<std::string>{"-1.0", "-0.5", "0.0", "0.5", "1.0"},
              "nice ticks -1.0 ... 1.0 in steps of 0.5");
        const LegendTicks c = legend_ticks(109664, 321380, 5);
        check(c.exponent == "×10⁵" && c.labels.front() == "1.5" && c.labels.back() == "3.0",
              "large values: " + c.labels.front() + " ... " + c.labels.back() + " " + c.exponent);
        const LegendTicks d = legend_ticks(2.0, 2.0, 5);
        check(d.values.size() == 1 && d.labels.front() == "2", "a constant field: one tick");
        for (const auto& t : {a, b, c})
        {
            check(t.values.size() >= 2 && t.values.size() <= 6, "between 2 and max_ticks ticks");
        }
    }

    std::cout << "the size of a mesh\n";
    {
        // Points that nothing uses are not drawn, and do not count. (They would be the middle of the scene.)
        proc::Mesh64 box = proc::gen::box({10.0, 20.0, 30.0}, {12.0, 22.0, 32.0}, 2, 2, 2);
        const proc::Aabb without = describe_mesh(box).bounds;
        box.points.insert(box.points.end(), {0.0, 0.0, 0.0, -500.0, 0.0, 0.0});
        const proc::Aabb with = describe_mesh(box).bounds;
        check((with.center() - Eigen::Vector3d(11.0, 21.0, 31.0)).norm() < 1e-12 && with.radius() == without.radius(),
              "points that no cell uses do not count");
        box.cell_blocks[0].connectivity[3] = 1'000'000;
        std::string error;
        try
        {
            describe_mesh(box);
        }
        catch (const std::exception& e)
        {
            error = e.what();
        }
        check(error.find("out of range") != std::string::npos, "a cell with a point that does not exist: " + error);
        proc::Mesh64 cloud;
        cloud.points = {1.0, 1.0, 1.0, 3.0, 1.0, 1.0};
        check((describe_mesh(cloud).bounds.center() - Eigen::Vector3d(2.0, 1.0, 1.0)).norm() < 1e-12,
              "only points: all of them");
    }

    test_parallax();
    test_stereo();
    test_headset();
#ifdef MESH_VIEWER_VR
    test_headset_application(out_dir); // (with a Vulkan context of its own)
#endif

    VulkanContext ctx({}); // no window: no instance extensions
    test_parallax_rendering(ctx); // (has an ImGui context of its own, so before `renderer`)
    test_canvas(ctx);
    test_draw_chunks(ctx);
    test_eye_picture(ctx);
    test_stereo_rendering(ctx, out_dir);
    test_surface_order(ctx);
    test_open_mesh(ctx);
#ifdef MESH_VIEWER_VR
    test_headset_mode(ctx);
#endif
    Scene scene(ctx);
    OffscreenRenderer renderer(ctx);

    proc::Mesh64 sphere = proc::gen::uv_sphere(48, 24);
    std::vector<double> z(sphere.points.size() / 3), neg_z(sphere.points.size() / 3);
    for (size_t i = 0; i < z.size(); ++i)
    {
        z[i] = sphere.points[3 * i + 2];
        neg_z[i] = -sphere.points[3 * i + 2];
    }
    sphere.point_data["z"] = Field{"z", 1, DataVariant{z}};
    sphere.point_data["neg_z"] = Field{"neg_z", 1, DataVariant{neg_z}};
    SceneObject& obj = scene.add_mesh("sphere", std::move(sphere));

    View view;
    view.settings.legend = LegendPlacement::Overlay; // the checks below look at fixed pixels of the view
    const auto& bg = view.settings.background;
    std::cout << "solid sphere\n";
    const RgbaImage solid = renderer.render(scene, view, {}, 320, 240, /*fit=*/true);
    save(solid, "solid.png");
    check(solid.width == 320 && solid.height == 240 && solid.rgba.size() == 320 * 240 * 4, "image size");
    check(!is_background(solid, 160, 120, bg), "the sphere covers the center");
    check(is_background(solid, 2, 2, bg) && is_background(solid, 317, 237, bg), "corners show the background");
    const double sphere_cover = coverage(solid, 0, 0, 320, 240, bg);
    check(sphere_cover > 0.1 && sphere_cover < 0.8, std::format("sphere covers part of the image ({:.2f})", sphere_cover));

    std::cout << "colored by z, with a legend\n";
    obj.set_color_by(FieldAssociation::Point, "z", 0);
    const RgbaImage colored = renderer.render(scene, view, {}, 320, 240);
    save(colored, "colored.png");
    // Mean colors of patches above and below the equator (single pixels may hit edge lines; where
    // the sphere is exactly differs a little between drivers): warmer at the top (high z).
    auto mean_rgb = [&](uint32_t cx, uint32_t cy) {
        std::array<double, 3> m{};
        int n = 0;
        for (uint32_t y = cy - 5; y <= cy + 5; ++y)
        {
            for (uint32_t x = cx - 8; x <= cx + 8; ++x, ++n)
            {
                for (int c = 0; c < 3; ++c)
                {
                    m[size_t(c)] += pixel(colored, x, y)[c];
                }
            }
        }
        for (double& v : m)
        {
            v /= n;
        }
        return m;
    };
    const auto top = mean_rgb(160, 95), bottom = mean_rgb(160, 150);
    check(top[0] - top[2] > bottom[0] - bottom[2] + 15.0,
          std::format("colors change along z (red - blue: top {:.0f}, bottom {:.0f})", top[0] - top[2],
                      bottom[0] - bottom[2]));
    // The legend is drawn at the right edge; without it this strip is background.
    check(coverage(colored, 300, 40, 320, 200, bg) > coverage(solid, 300, 40, 320, 200, bg) + 0.02,
          "the color legend is drawn");

    std::cout << "legend beside the view\n";
    view.settings.legend = LegendPlacement::Side;
    const RgbaImage side = renderer.render(scene, view, {}, 320, 240);
    save(side, "side.png");
    // the sphere moves left (the view is narrower), the legend is in the strip at the right
    check(coverage(side, 0, 0, 160, 240, bg) > coverage(colored, 0, 0, 160, 240, bg), "the view is narrower");
    check(coverage(side, 230, 40, 320, 200, bg) > 0.02, "the legend is in the strip");
    view.settings.legend = LegendPlacement::Overlay;

    std::cout << "exploded, selection highlight\n";
    view.settings.explode.enabled = true;
    Selection selection;
    selection.set(SelectionItem::make_object(obj.id));
    const RgbaImage exploded = renderer.render(scene, view, selection, 160, 120);
    save(exploded, "exploded.png");
    check(exploded.width == 160 && !is_background(exploded, 80, 60, bg), "a second size, exploded and selected");

    test_exploded_bent_quads(ctx, renderer, save);

    std::cout << "per-viewport coloring (boundary and exploded)\n";
    auto mean_rgb_in = [&](const RgbaImage& img, uint32_t cx, uint32_t cy) {
        std::array<double, 3> m{};
        int n = 0;
        for (uint32_t y = cy - 5; y <= cy + 5; ++y)
        {
            for (uint32_t x = cx - 8; x <= cx + 8; ++x, ++n)
            {
                for (int c = 0; c < 3; ++c)
                {
                    m[size_t(c)] += pixel(img, x, y)[c];
                }
            }
        }
        for (double& v : m)
        {
            v /= n;
        }
        return m;
    };
    for (bool explode_mode : {false, true})
    {
        View v1 = view;
        View v2 = view;
        v1.settings.explode.enabled = explode_mode;
        v2.settings.explode.enabled = explode_mode;
        v1.settings.legend = LegendPlacement::Overlay;
        v2.settings.legend = LegendPlacement::Overlay;
        apply_color_by(v1.edit_color(obj.id, obj.color), *obj.mesh, FieldAssociation::Point, "z", 0, obj.version);
        apply_color_by(v2.edit_color(obj.id, obj.color), *obj.mesh, FieldAssociation::Point, "neg_z", 0, obj.version);
        View* pair[] = {&v1, &v2};
        const RgbaImage split = renderer.render(scene, pair, 2, {}, 640, 240);
        // Left tile (0..320) shows +z (top warmer than bottom); right tile (320..640) shows -z (bottom warmer than top).
        const auto l_top = mean_rgb_in(split, 160, 95), l_bot = mean_rgb_in(split, 160, 150);
        const auto r_top = mean_rgb_in(split, 480, 95), r_bot = mean_rgb_in(split, 480, 150);
        check(l_top[0] - l_top[2] > l_bot[0] - l_bot[2] + 5.0,
              std::format("left view (+z, explode={}) warmer at top (top r-b={:.1f}, bot r-b={:.1f})", explode_mode,
                          l_top[0] - l_top[2], l_bot[0] - l_bot[2]));
        check(r_bot[0] - r_bot[2] > r_top[0] - r_top[2] + 5.0,
              std::format("right view (-z, explode={}) warmer at bottom (bot r-b={:.1f}, top r-b={:.1f})", explode_mode,
                          r_bot[0] - r_bot[2], r_top[0] - r_top[2]));
    }

    std::cout << "lock color range (time series and harmonic complex)\n";
    {
        struct MemorySeriesReader : io::TimeSeriesReader
        {
            DynamicMesh geom;
            std::vector<double> ts;
            std::vector<TimeStep> steps;
            const DynamicMesh& mesh() const override { return geom; }
            size_t num_steps() const override { return steps.size(); }
            const std::vector<double>& times() const override { return ts; }
            TimeStep read_step(size_t s) const override { return steps.at(s); }
            void close() override {}
        };
        auto reader = std::make_shared<MemorySeriesReader>();
        reader->ts = {0.0, 1.0, 2.0};
        const size_t npts = proc::num_points(*obj.mesh);
        for (double scale : {1.0, 3.0, 10.0})
        {
            TimeStep step;
            step.time = scale;
            std::vector<double> vals(npts, 0.0);
            vals[0] = -scale * 0.5;
            vals[1] = scale;
            step.point_data["u"] = Field{"u", 1, std::move(vals)};
            reader->steps.push_back(std::move(step));
        }

        // Real time series: step 0 has [-0.5, 1], step 2 has [-5, 10].
        SceneObject ts_obj;
        ts_obj.id = 9001;
        ts_obj.name = "ts_test";
        auto m0 = std::make_shared<proc::Mesh64>(obj.mesh->without_data());
        apply_time_step(*m0, reader->steps[0]);
        ts_obj.mesh = m0;
        SceneObject::TimeSeriesState ts_state;
        ts_state.reader = reader;
        ts_state.times = reader->ts;
        ts_state.current_step = 0;
        ts_obj.time_series = std::move(ts_state);
        ts_obj.set_color_by(FieldAssociation::Point, "u", 0);
        check(std::abs(ts_obj.color.range.min - (-0.5)) < 1e-9 && std::abs(ts_obj.color.range.max - 1.0) < 1e-9,
              "unlocked time series starts at step 0 range [-0.5, 1]");
        const ValueRange locked_ts = ts_obj.color_range(ts_obj.color, true);
        check(std::abs(locked_ts.min - (-5.0)) < 1e-9 && std::abs(locked_ts.max - 10.0) < 1e-9,
              std::format("locked time series spans global max [-5, 10] (got [{}, {}])", locked_ts.min, locked_ts.max));

        // Harmonic (discretized complex) series: at phase 0 Re(0 + 4i) = 0, but full cycle peaks at [-4, 4].
        auto cm = std::make_shared<proc::Mesh64>(obj.mesh->without_data());
        std::vector<std::complex<double>> cvals(npts, {0.0, 0.0});
        cvals[0] = {1.0, 0.0};
        cvals[1] = {0.0, 4.0};
        cm->point_data["phi"] = Field{"phi", 1, std::move(cvals)};
        auto hreader = std::make_shared<HarmonicSeriesReader>(cm, 8, 50.0);
        SceneObject h_obj;
        h_obj.id = 9002;
        h_obj.name = "harmonic_test";
        auto h0 = std::make_shared<proc::Mesh64>(cm->without_data());
        apply_time_step(*h0, hreader->read_step(0));
        h_obj.mesh = h0;
        SceneObject::TimeSeriesState h_state;
        h_state.reader = hreader;
        h_state.times = hreader->times();
        h_state.current_step = 0;
        h_state.harmonic = true;
        h_state.lock_color_range = true;
        h_obj.time_series = std::move(h_state);
        h_obj.set_color_by(FieldAssociation::Point, "phi", 0);
        check(std::abs(h_obj.color.range.min - (-4.0)) < 1e-9 && std::abs(h_obj.color.range.max - 4.0) < 1e-9,
              std::format("locked harmonic range spans [-4, 4] (got [{}, {}])", h_obj.color.range.min,
                          h_obj.color.range.max));
        const ValueRange unlocked_h = h_obj.color_range(h_obj.color, false);
        check(std::abs(unlocked_h.min - 0.0) < 1e-9 && std::abs(unlocked_h.max - 1.0) < 1e-9,
              std::format("unlocked harmonic step 0 spans [0, 1] (got [{}, {}])", unlocked_h.min, unlocked_h.max));
    }

    std::cout << "time steps that are read ahead\n";
    {
        Scene series(ctx);
        proc::Mesh64 ball = proc::gen::icosphere(1.0, 2);
        std::vector<std::complex<double>> wave;
        for (size_t i = 0; i < ball.points.size(); i += 3)
        {
            wave.push_back(std::polar(1.0, 3.0 * ball.points[i]));
        }
        ball.point_data["wave"] = Field{"wave", 1, std::move(wave)};
        const ObjectId id = series.add_mesh("ball", std::move(ball)).id;
        check(series.animate_harmonic(id, 12), "a harmonic animation");
        SceneObject& shown = *series.find(id);
        SceneObject::TimeSeriesState& state = *shown.time_series;
        View view;
        View* views[] = {&view};
        const auto values = [](const TimeStep& step) {
            return std::get<std::vector<double>>(step.point_data.at("wave").data);
        };
        const auto shows = [&](size_t step) {
            return state.current_step == step &&
                   std::get<std::vector<double>>(shown.mesh->point_data.at("wave").data) ==
                       values(state.reader->read_step(step));
        };
        series.timeline().playing = true;
        const auto play = [&](int steps) { // every one of them
            for (int i = 0; i < steps; ++i)
            {
                const size_t before = state.current_step;
                for (int k = 0; k < 2000 && state.current_step == before; ++k)
                {
                    series.update_time_series(0.01f);
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                series.sync_views(views);
                check(shows((before + 1) % 12), std::format("step {} after {}", state.current_step, before));
            }
        };
        play(2);
        check(state.next.valid() && state.next_index == state.next_step(), "the next step is read ahead");
        state.next.wait();
        check(series.set_time_step(id, 7) && shows(7), "a jump");
        check(state.next.valid() && state.next_index == 8, "then the step after that is read");
        play(1);

        // like the job of a filter
        const std::shared_ptr<const proc::Mesh64> held = shown.mesh;
        const auto held_values = held->point_data;
        play(2);
        check(held != shown.mesh, "somebody who reads the mesh keeps it");
        check(std::get<std::vector<double>>(held->point_data.at("wave").data) ==
                  std::get<std::vector<double>>(held_values.at("wave").data),
              "as it was");
        play(8); // around the end, all of them from the cache
        ctx.wait_idle();
    }

    if (g_failures == 0)
    {
        std::cout << "All offscreen rendering tests passed.\n";
    }
    return g_failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}

int main(int argc, char** argv)
{
    try
    {
#ifdef MESH_VIEWER_VR
        if (argc > 1 && std::string(argv[1]) == "--vr-benchmark")
        {
            return run_headset_benchmark(argc - 2, argv + 2);
        }
#endif
        return run_tests(argc, argv);
    }
    catch (const std::exception& e)
    {
        std::cerr << "FAILED: " << e.what() << "\n"; // e.g. no Vulkan driver: say so instead of aborting silently
        return EXIT_FAILURE;
    }
}
