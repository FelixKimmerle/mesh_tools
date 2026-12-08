// nobcpp build of mesh_tools, the same targets as the CMake build:
//
//     c++ -std=c++20 -o nobcpp nobcpp.cpp     (once)
//     ./nobcpp run mesh_viewer
//     ./nobcpp release run mesh_io_test
//     ./nobcpp tree                           what gets built
#include "nobcpp.hpp"

#include "mesh_common/mesh_common_build.hpp"
#include "mesh_io/mesh_io_build.hpp"

int main(int argc, char** argv)
{
    nob::rebuild_self(__FILE__, argc, argv,
                      {"nobcpp.hpp", "mesh_common/mesh_common_build.hpp", "mesh_io/mesh_io_build.hpp"});

    nob::Build b(argc, argv);
    b.build_dir = "build/nob"; // build/ itself belongs to CMake
    b.flags.std = 23;
    b.flags.defines = {"_USE_MATH_DEFINES",
                       "PROJECT_ROOT_DIR=\"" + std::filesystem::current_path().generic_string() + "\""};

    // ---------------------------------------------------------------- mesh_common
    auto common = mesh_tools_build::add_mesh_common(b.scope("mesh_common"), /*with_tests=*/true);

    // ---------------------------------------------------------------- mesh_io
    auto io_targets =
        mesh_tools_build::add_mesh_io(b.scope("mesh_io"), common, {.with_tests = true, .with_python = true});
    auto io = io_targets.core;
    auto zlib = io_targets.zlib;

    // ---------------------------------------------------------------- mesh_proc
    auto eigen_src = b.fetch("eigen", {.url = "https://gitlab.com/libeigen/eigen/-/archive/5.0.1/eigen-5.0.1.tar.gz"});
    auto eigen = b.header_lib("eigen", eigen_src->dir(), /*system=*/true);

    auto proc = b.static_lib("mesh_proc");
    proc->add_sources("mesh_proc/src/core");
    proc->include_dir("mesh_proc/src").link(io).link(eigen);
    b.executable("mesh_proc_test", "mesh_proc/src/test")->link(proc);

    // ---------------------------------------------------------------- mesh_viewer
    // SDL3 and ImGui are always optimized, also in debug builds (like the CMake build)
    auto sdl = b.cmake(
        b.fetch("SDL3", {.git = "https://github.com/libsdl-org/SDL", .ref = "release-3.2.0"}),
        {.targets = {"SDL3::SDL3-static"},
         .options = {"SDL_SHARED=OFF", "SDL_STATIC=ON", "SDL_AUDIO=OFF", "SDL_PIPEWIRE=OFF", "SDL_TEST_LIBRARY=OFF"},
         .build_type = "Release"});
    auto vulkan = b.pkg_config("vulkan");

    auto imgui_src = b.fetch("imgui", {.git = "https://github.com/ocornut/imgui", .ref = "docking"});
    auto filedialog_src =
        b.fetch("imguifiledialog", {.git = "https://github.com/aiekick/ImGuiFileDialog", .ref = "v0.6.8"});
    auto implot_src = b.fetch("implot", {.git = "https://github.com/epezent/implot", .ref = "master"});
    auto imgui = b.static_lib("imgui");
    for (const char* f : {"imgui.cpp", "imgui_demo.cpp", "imgui_draw.cpp", "imgui_tables.cpp", "imgui_widgets.cpp",
                          "backends/imgui_impl_sdl3.cpp", "backends/imgui_impl_vulkan.cpp"})
    {
        imgui->add_source(*imgui_src / f);
    }
    for (const char* f : {"implot.cpp", "implot_items.cpp"})
    {
        imgui->add_source(*implot_src / f);
    }
    imgui->add_source(*filedialog_src / "ImGuiFileDialog.cpp")
        .system_include_dir(imgui_src->dir())
        .system_include_dir(*imgui_src / "backends")
        .system_include_dir(filedialog_src->dir())
        .system_include_dir(implot_src->dir())
        .define("USE_STD_FILESYSTEM", /*public=*/true)
        // ImPlot instantiates every plot function for 10 numeric types by default, which makes
        // implot_items.cpp take ~2 min at -O3 (the whole clean build waits for it); the viewer
        // plots doubles only.
        .define("IMPLOT_CUSTOM_NUMERIC_TYPES=(float)(double)", /*public=*/true)
        .define("NDEBUG");
    imgui->flags.opt = nob::Opt::O3;
    imgui->flags.warnings = nob::Warnings::Off;
    imgui->link(sdl).link(vulkan);

    // shaders are compiled straight into the output directory, next to the executable
    auto shaders = b.custom("shaders");
    // files included by shaders (#include "cells.glsl"): every shader depends on them
    const auto shader_includes = nob::find_files("mesh_viewer/src", {".glsl"});
    for (const auto& shader : nob::find_files("mesh_viewer/src", {".vert", ".frag", ".comp"}))
    {
        auto spv = b.output_dir() / (shader.filename().string() + ".spv");
        std::vector<std::filesystem::path> inputs{shader};
        inputs.insert(inputs.end(), shader_includes.begin(), shader_includes.end());
        shaders->add_command({"glslc", shader.string(), "-o", spv.string()}, inputs, {spv});
    }

    auto viewer = b.executable("mesh_viewer", "mesh_viewer/src");
    // png.cpp (screenshots) uses zlib directly: link it explicitly like the CMake build does,
    // instead of relying on it leaking through mesh_io_core
    viewer->link(common).link(proc).link(zlib).link(imgui).link(shaders);

    return b.run();
}
