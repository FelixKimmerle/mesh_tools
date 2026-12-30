#include "open_mesh_test.hpp"

#include "check.hpp"
#include "platform/paths.hpp"
#include "render/view.hpp"
#include "scene/mesh_arrows.hpp"
#include "scene/mesh_folder.hpp"
#include "scene/mesh_loader.hpp"
#include "scene/scene.hpp"
#include "ui/canvas.hpp"
#include "ui/headset_menu.hpp"
#include "ui/imgui_layer.hpp"
#include "vulkan/context.hpp"
#include "vulkan/image_frame.hpp"

#include "core/generators/surface_generators.hpp"
#include "mesh_io.hpp"

#include <chrono>
#include <cmath>
#include <complex>
#include <filesystem>
#include <format>
#include <fstream>
#include <functional>
#include <iostream>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace proc = mesh_tools::proc;
namespace fs = std::filesystem;
using namespace mesh_tools::viewer;
using namespace std::chrono_literals;

namespace
{

// A folder of its own, gone at the end.
struct TemporaryFolder
{
    TemporaryFolder()
    {
        fs::create_directories(path);
    }
    ~TemporaryFolder()
    {
        std::error_code ec;
        fs::remove_all(path, ec);
    }
    TemporaryFolder(const TemporaryFolder&) = delete;
    TemporaryFolder& operator=(const TemporaryFolder&) = delete;

    fs::path path =
        full_path(fs::temp_directory_path()) / std::format("mesh_viewer_test_{:08x}", std::random_device{}());
};

void write_text(const fs::path& path, const std::string& text)
{
    std::ofstream(path) << text;
}

bool wait_for(const std::function<bool()>& done)
{
    const auto end = std::chrono::steady_clock::now() + 10s;
    while (!done())
    {
        if (std::chrono::steady_clock::now() > end)
        {
            return false;
        }
        std::this_thread::sleep_for(1ms);
    }
    return true;
}

bool wait_until_read(MeshFolder& folder)
{
    return wait_for([&] {
        folder.update();
        return !folder.reading();
    });
}

std::string names(const MeshFolder& folder)
{
    std::string out;
    for (const MeshFolder::Entry& entry : folder.entries())
    {
        out += entry.name + (entry.folder ? "/ " : " ");
    }
    return out;
}

void test_folder(const fs::path& dir)
{
    std::cout << "open a mesh: the list of a folder\n";
    const fs::path umlaut = from_utf8("\xc3\xa4.vtu");
    fs::create_directories(dir / "b folder" / "inside");
    fs::create_directories(dir / ".git");
    fs::create_directories(dir / "A.vtu"); // (a folder with such a name is still one)
    write_text(dir / "b folder" / "one.stl", "12345");
    for (const char* name : {"Zebra.vtu", "apple.VTU", "banana.exo", "notes.txt", ".hidden.vtu", "vtu"})
    {
        write_text(dir / name, "x");
    }
    write_text(dir / umlaut, "x");
    std::error_code ec;
    fs::create_symlink(dir / "nowhere.vtu", dir / "broken link.vtu", ec);

    MeshFolder folder(20ms);
    folder.update();
    check(folder.path().empty() && !folder.reading() && folder.entries().empty(), "nothing at first");
    folder.open(dir / "b folder" / ".." / ""); // the same as `dir`
    check(wait_until_read(folder) && folder.path() == dir && folder.problem().empty(), "the folder is read");
    check(names(folder) == "A.vtu/ b folder/ apple.VTU banana.exo Zebra.vtu \xc3\xa4.vtu ",
          "folders first, then meshes: " + names(folder));

    folder.open(folder.entries()[1].path);
    check(folder.path() == dir, "the old list stays until the new one is there");
    check(wait_until_read(folder) && names(folder) == "inside/ one.stl " && folder.entries()[1].size == 5,
          "a folder in it: " + names(folder));
    write_text(dir / "b folder" / "two.stl", "1");
    check(wait_for([&] {
              folder.update();
              return names(folder) == "inside/ one.stl two.stl ";
          }),
          "a new file turns up by itself");
    folder.open(folder.path().parent_path());
    folder.open(dir / "b folder" / "inside");
    check(wait_until_read(folder) && folder.path() == dir / "b folder" / "inside" && folder.entries().empty(),
          "the last one counts");
    folder.open(dir / "missing");
    check(wait_until_read(folder) && folder.path() == dir / "missing" && folder.entries().empty() &&
              folder.problem().starts_with("This folder cannot be read: "),
          "a folder that is gone: " + folder.problem());
    folder.open(folder.path().parent_path());
    check(wait_until_read(folder) && folder.problem().empty() && folder.entries().size() == 6, "and back");
    check(full_path("/").parent_path() == full_path("/") && !full_path("/").has_relative_path(), "the top");
}

bool finish(Scene& scene)
{
    return wait_for([&] {
        scene.update({});
        return scene.pending_imports() == 0;
    });
}

std::string objects(const Scene& scene)
{
    std::string out;
    for (const auto& object : scene.objects())
    {
        out += object->name + " ";
    }
    return out;
}

void test_replace(const VulkanContext& ctx, const fs::path& dir)
{
    std::cout << "open a mesh: instead of what there is\n";
    Scene scene(ctx);
    scene.import_file(dir / "ball.vtu");
    scene.import_file(dir / "plate.vtu");
    check(finish(scene) && scene.objects().size() == 2, "two meshes beside each other: " + objects(scene));
    check(scene.add_filter("Extract Surface", scene.objects()[0]->id) != 0, "and a filter");
    check(wait_for([&] {
              scene.update({});
              return scene.objects().size() == 3;
          }),
          "with its result");

    scene.import_file(dir / "broken.vtu", /*replace=*/true);
    check(scene.objects().size() == 3 && scene.pending_imports() == 1, "everything stays while it is being read");
    check(finish(scene) && scene.objects().size() == 3 && scene.filters().size() == 1, "and if it cannot be read");
    check(scene.import_problem().contains(": broken.vtu"), "it says why: " + scene.import_problem());

    scene.import_file(dir / "ball.vtu", true);
    check(scene.import_problem().empty(), "a new try");
    check(finish(scene) && objects(scene) == "ball.vtu " && scene.filters().empty(),
          "then only the new one is there: " + objects(scene));

    for (int i = 0; i < 5; ++i)
    {
        scene.import_file(dir / "ball.vtu", true);
        scene.import_file(dir / "broken.vtu", true);
        scene.import_file(dir / "plate.vtu", true);
        check(scene.pending_imports() == 1, "only the last one counts");
        std::vector<ObjectId> added;
        check(wait_for([&] {
                  const std::vector<ObjectId> now = scene.update({});
                  added.insert(added.end(), now.begin(), now.end());
                  return !scene.busy();
              }),
              "all are finished");
        check(objects(scene) == "plate.vtu " && added.size() == 1 && scene.contains(added[0]) &&
                  scene.import_problem().empty(),
              "whichever is read first: " + objects(scene));
    }
}

// Presses what is on the menu, somewhere in a row of it.
struct Menu
{
    Menu(const VulkanContext& ctx, Scene& s) : scene(s), canvas(ctx, 1320, 1320, 1.9f)
    {
        status.worn = status.connected = status.enabled = true;
    }
    void draw(int pictures = 1, bool pressed = false)
    {
        for (int i = 0; i < pictures; ++i)
        {
            canvas.set_mouse(at, pressed, 0.0f);
            canvas.draw(1.0 / 72.0, [&] {
                SceneObject* const mesh = scene.colored_object(view, selection);
                SceneObject* const timed = scene.time_object(view, selection);
                const HeadsetMenuActions now = draw_headset_menu(
                    {.settings = settings, .status = status, .view = view, .scene = scene, .folder = folder,
                     .colored = mesh, .arrows = arrows_on(scene, mesh ? mesh->id : 0),
                     .time = timed ? &*timed->time_series : nullptr,
                     .window_in_stereo = stereo}, page);
                opened = now.open ? now.open : opened;
                added = now.open ? now.add : added;
                removed = now.remove ? now.remove : removed;
                closed = closed || now.close;
                if (now.arrows)
                {
                    set_arrows(scene, mesh->id, *now.arrows);
                }
                if (now.select)
                {
                    selection.set(SelectionItem::make_object(*now.select));
                }
            });
        }
    }
    void click(float x, float y)
    {
        at = ImVec2(x, y);
        draw(2);
        draw(2, true);
        draw(2);
    }
    // Down the list until something happens.
    bool click_list(const std::function<bool()>& done, float from = 220.0f, float x = 400.0f)
    {
        for (float y = from; y < 1150.0f; y += 30.0f)
        {
            click(x, y);
            if (done())
            {
                return true;
            }
        }
        return false;
    }

    Scene& scene;
    Canvas canvas;
    headset::HeadsetSettings settings;
    HeadsetStatus status;
    bool stereo = false;
    View view;
    Selection selection;
    MeshFolder folder{20ms};
    HeadsetMenuPage page = HeadsetMenuPage::Scene;
    ImVec2 at{-1.0f, -1.0f};
    std::optional<fs::path> opened;
    bool added = false;
    std::optional<ObjectId> removed;
    bool closed = false;
};

void test_page(const VulkanContext& ctx, const fs::path& dir)
{
    std::cout << "open a mesh: the page of the menu\n";
    ImageFrame image(ctx);
    ImGuiLayer window(ctx, image.render_pass());
    const fs::path inside = dir / "a folder" / "##inside %s";
    fs::create_directories(inside);
    fs::copy_file(dir / "plate.vtu", inside / "##plate %s.vtu");
    Scene scene(ctx);
    Menu menu(ctx, scene);
    menu.settings.mesh_folder = to_utf8(dir);
    for (float x = 20.0f; x < 1300.0f && menu.page != HeadsetMenuPage::Open; x += 40.0f)
    {
        menu.click(x, 55.0f);
    }
    check(menu.page == HeadsetMenuPage::Open && !menu.closed, "a tab of the menu");
    menu.draw();
    check(wait_until_read(menu.folder) && menu.folder.path() == dir, "it begins with the folder of the last time");

    check(menu.click_list([&] { return wait_until_read(menu.folder) && menu.folder.path() == dir / "a folder"; }),
          "a click opens a folder");
    check(!menu.opened, "and nothing else");
    check(menu.click_list([&] { return wait_until_read(menu.folder) && menu.folder.path() == inside; }),
          "a folder with a strange name");
    check(menu.click_list([&] { return menu.opened.has_value(); }) && *menu.opened == inside / "##plate %s.vtu",
          "a click chooses a mesh");
    check(from_utf8(menu.settings.mesh_folder) == inside, "the folder is remembered");
    menu.opened.reset();
    check(!menu.click_list([&] { return menu.opened && menu.added; }, 220.0f, 1200.0f) && menu.opened,
          "without a scene there is nothing to add it to");

    menu.click(80.0f, 145.0f); // Up
    check(wait_until_read(menu.folder) && menu.folder.path() == dir / "a folder", "up");
    menu.click(280.0f, 145.0f);
    check(wait_until_read(menu.folder) && menu.folder.path() == full_path(home_dir()), "home");
    menu.draw(3);

    // where the open mesh is
    scene.load_file(dir / "ball.vtu");
    menu.folder.open(dir);
    check(wait_until_read(menu.folder), "the first folder again");
    Menu other(ctx, scene);
    other.page = HeadsetMenuPage::Open;
    other.settings.mesh_folder = to_utf8(inside);
    other.draw();
    check(wait_until_read(other.folder) && other.folder.path() == dir, "beside the mesh that is open");
    // (below the folder, which has no button)
    check(other.click_list([&] { return other.opened.has_value(); }, 265.0f, 1200.0f) && other.added &&
              *other.opened == dir / "broken.vtu",
          "a button adds a mesh to it");
    check(other.removed == scene.objects()[0]->id, "and one removes the mesh that is open");
    other.opened.reset();
    check(other.click_list([&] { return other.opened == dir / "plate.vtu"; }, 265.0f) && !other.added,
          "a click beside the button opens one instead of it");
    // a long list, long names, no list
    for (int i = 0; i < 300; ++i)
    {
        write_text(dir / "a folder" / std::format("{:03}{}.vtu", i, std::string(size_t(i % 90), 'x')), "x");
    }
    other.folder.open(dir / "a folder");
    check(wait_until_read(other.folder), "many files");
    other.draw(3);
    other.folder.open(dir / "missing");
    check(wait_until_read(other.folder), "no folder");
    other.draw(3);
    scene.import_file(dir / "broken.vtu", true);
    other.draw(3);
    check(finish(scene), "a mesh that cannot be read");
    other.draw(3);
    ctx.wait_idle();
}

// The page about the pictures: its plot, and what can be chosen there.
void test_picture_page(const VulkanContext& ctx)
{
    std::cout << "the menu: the page about the pictures\n";
    ImageFrame image(ctx);
    ImGuiLayer window(ctx, image.render_pass());
    Scene scene(ctx);
    Menu menu(ctx, scene);
    menu.page = HeadsetMenuPage::Picture;
    menu.draw(3); // nothing is known yet
    headset::PictureTimes times;
    menu.status.times = &times;
    menu.draw(3);
    for (int i = 0; i < 900; ++i)
    {
        const bool late = i % 211 == 0;
        times.add({.interval_ms = late ? 27.7 : 13.9,
                   .period_ms = 13.9,
                   .cpu_ms = 1.5 + 0.3 * std::sin(0.1 * i),
                   .gpu_ms = 7.0 + 1.5 * std::sin(0.02 * i) + (late ? 9.0 : 0.0),
                   .window_cpu_ms = i % 2 ? 0.6 : 0.0,
                   .window_gpu_ms = i % 2 ? 1.6 : 0.0,
                   .late = late});
    }
    menu.status.gpu_share = 0.81;
    menu.status.info = {.runtime = "WiVRn 26.11.0", .eye_width = 2200, .eye_height = 2420};
    menu.status.info.rates = {72.0f, 80.0f, 90.0f, 120.0f};
    menu.status.picture_width = 2112;
    menu.status.picture_height = 2320;
    menu.status.pictures_per_second = 72.0;
    menu.status.runtime = {.gpu_ms = 2.1, .encoder_ms = 5.4};
    menu.draw(3);
    std::set<float> rates;
    std::set<headset::CalmLines> calm;
    for (float y = 430.0f; y < 1300.0f; y += 25.0f)
    {
        for (float x = 380.0f; x < 1300.0f; x += 60.0f)
        {
            menu.click(x, y);
            rates.insert(menu.settings.picture_rate);
            calm.insert(menu.settings.calm_lines);
        }
    }
    check(rates == std::set{0.0f, 40.0f, 45.0f, 60.0f, 72.0f, 80.0f, 90.0f, 120.0f}, "all rates can be chosen");
    check(calm.size() == 3, "and what is done about lines that flicker");
    menu.page = HeadsetMenuPage::Moving;
    menu.draw(3);
}

// The page about the data: which mesh, what oscillates, arrows.
void test_data_page(const VulkanContext& ctx)
{
    std::cout << "the menu: the page about the data\n";
    ImageFrame image(ctx);
    ImGuiLayer window(ctx, image.render_pass());
    Scene scene(ctx);
    Menu menu(ctx, scene);
    menu.page = HeadsetMenuPage::Data;
    menu.draw(3); // nothing is open
    const ObjectId plain = scene.add_mesh("no data", proc::gen::uv_sphere(24, 12)).id;
    menu.draw(3);
    proc::Mesh64 mesh = proc::gen::uv_sphere(48, 24);
    std::vector<std::complex<double>> field;
    for (size_t i = 0; i + 2 < mesh.points.size(); i += 3)
    {
        field.insert(field.end(), {std::polar(1.0, 3.0 * mesh.points[i]), 1.0, 0.25});
    }
    mesh.point_data["field"] = mesh_tools::Field{"field", 3, std::move(field)};
    const ObjectId complex = scene.add_mesh("complex", std::move(mesh)).id;
    // Everything on the page, until `done`. (Rows are 75 px apart, and a list that opens covers some of them.)
    const auto click_until = [&](const std::function<bool()>& done, float x, float from, float to) {
        for (float y = from; y < to && !done(); y += 25.0f)
        {
            menu.click(x, y);
            scene.update({});
            scene.update_time_series(0.0f);
        }
        return done();
    };
    const auto chosen = [&] { return scene.colored_object(menu.view, menu.selection); };
    check(!chosen(), "two meshes: it is not clear which is meant");
    menu.click(600.0f, 145.0f);
    check(click_until([&] { return chosen() && chosen()->id == complex; }, 500.0f, 270.0f, 400.0f), "one is chosen");
    menu.draw(2);

    const auto animated = [&] {
        const SceneObject* object = scene.find(complex);
        return object->time_series && object->time_series->harmonic;
    };
    check(click_until(animated, 1100.0f, 200.0f, 400.0f), "its complex field oscillates");
    check(scene.find(complex)->time_series->num_steps() == 48, "smoothly");
    const auto plays = [&] { return scene.find(complex)->time_series->playing; };
    const bool before_click = plays();
    check(click_until([&] { return plays() != before_click; }, 420.0f, 350.0f, 420.0f) && animated(),
          "it can be stopped");

    const Selection meant = std::exchange(menu.selection, {});
    menu.draw(3);
    const bool stopped = plays();
    check(!chosen() && click_until([&] { return plays() != stopped; }, 420.0f, 200.0f, 420.0f),
          "also while no mesh is chosen");
    menu.selection = meant;
    menu.draw(2);

    const auto arrows = [&] { return arrows_on(scene, complex); };
    check(!arrows().filter, "no arrows");
    for (float y = 420.0f; y < 700.0f && !arrows().filter; y += 25.0f)
    {
        for (float below = 60.0f; below < 170.0f && !arrows().filter; below += 25.0f) // the list opens, and is clicked
        {
            menu.click(600.0f, y);
            menu.click(600.0f, y + below);
            menu.click(100.0f, 1250.0f); // (closed again)
        }
    }
    check(arrows().filter && arrows().parameters.field == "field", "then they show the field");
    check(wait_for([&] {
              scene.update({});
              return arrows().glyphs && !arrows().working;
          }) && arrows().glyphs->data->size() > 100,
          "arrows");
    ViewDrawLists lists = scene.draw_lists(menu.view, {});
    check(lists.glyphs.size() == 1 && lists.glyphs[0].object == complex, "which belong to the mesh");
    menu.draw(3);
    const bool before = arrows().parameters.surface_only;
    check(click_until([&] { return arrows().parameters.surface_only != before; }, 1100.0f, 500.0f, 1100.0f),
          "inside of it as well");
    const float opacity = menu.view.settings.surface_opacity;
    check(click_until([&] { return menu.view.settings.surface_opacity != opacity; }, 1200.0f, 720.0f, 1200.0f),
          "where one sees them if the mesh is transparent");
    // Not of another mesh, and gone with their own
    check(!arrows_on(scene, plain).filter, "the other mesh has none");
    set_arrows(scene, complex, {});
    check(!arrows().filter && scene.glyph_objects().empty() && scene.contains(complex), "and off");
    ctx.wait_idle();
}

} // namespace

void test_open_mesh(const VulkanContext& ctx)
{
    const TemporaryFolder own;
    const fs::path list = own.path / "list", meshes = own.path / "meshes";
    fs::create_directories(list);
    fs::create_directories(meshes);
    register_mesh_formats();
    mesh_tools::io::write(proc::gen::uv_sphere(24, 12), (meshes / "ball.vtu").string());
    mesh_tools::io::write(proc::gen::icosphere(3.0, 2), (meshes / "plate.vtu").string());
    write_text(meshes / "broken.vtu", "<VTKFile");
    test_folder(list);
    test_replace(ctx, meshes);
    test_page(ctx, meshes);
    test_picture_page(ctx);
    test_data_page(ctx);
}
