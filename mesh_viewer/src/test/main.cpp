// Offscreen rendering without a window: needs a Vulkan device, no display.
//   mesh_viewer_test [out_dir]   (out_dir: where the rendered PNGs go, for looking at them)

#include "core/generators/surface_generators.hpp"
#include "offscreen/offscreen_renderer.hpp"
#include "render/png.hpp"
#include "ui/color_legend.hpp"
#include "scene/scene.hpp"
#include "scene/selection.hpp"
#include "vulkan/context.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <iostream>
#include <string>

using namespace mesh_tools;
using namespace mesh_tools::viewer;

namespace
{

int g_failures = 0;

void check(bool condition, const std::string& what)
{
    if (!condition)
    {
        std::cerr << "FAILED: " << what << "\n";
        ++g_failures;
    }
}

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

    VulkanContext ctx({}); // no window: no instance extensions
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
    check(top[0] - top[2] > bottom[0] - bottom[2] + 30.0,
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
        check(l_top[0] - l_top[2] > l_bot[0] - l_bot[2] + 10.0,
              std::format("left view (+z, explode={}) warmer at top (top r-b={:.1f}, bot r-b={:.1f})", explode_mode,
                          l_top[0] - l_top[2], l_bot[0] - l_bot[2]));
        check(r_bot[0] - r_bot[2] > r_top[0] - r_top[2] + 10.0,
              std::format("right view (-z, explode={}) warmer at bottom (bot r-b={:.1f}, top r-b={:.1f})", explode_mode,
                          r_bot[0] - r_bot[2], r_top[0] - r_top[2]));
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
        return run_tests(argc, argv);
    }
    catch (const std::exception& e)
    {
        std::cerr << "FAILED: " << e.what() << "\n"; // e.g. no Vulkan driver: say so instead of aborting silently
        return EXIT_FAILURE;
    }
}
