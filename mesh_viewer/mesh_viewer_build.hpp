#pragma once

// Reusable nobcpp build definition for mesh_viewer: SDL3, Vulkan, Dear ImGui (+ ImGuiFileDialog),
// ImPlot, the SPIR-V shaders and the executable. Include after "nobcpp.hpp" and the mesh_io /
// mesh_proc build modules and call:
//   mesh_tools_build::add_mesh_viewer(b.scope("path/to/mesh_viewer"), common, io_targets, proc_targets);

#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace mesh_tools_build
{

struct MeshViewerOptions
{
    std::vector<std::string> cmake_options{}; // for SDL3 (e.g. a cross toolchain file)
    // Vulkan when cross-compiling for Windows: headers and an import library (empty: pkg-config
    // on Linux / macOS, %VULKAN_SDK% on Windows)
    std::filesystem::path vulkan_include{};
    std::filesystem::path vulkan_lib{};
};

struct MeshViewerTargets
{
    std::shared_ptr<nob::Target> viewer;
    std::shared_ptr<nob::Target> imgui;
    std::shared_ptr<nob::Target> implot;
    std::shared_ptr<nob::Target> shaders;
};

inline MeshViewerTargets add_mesh_viewer(nob::Scope s, std::shared_ptr<nob::Target> common, const MeshIoTargets& io,
                                         const MeshProcTargets& proc, const MeshViewerOptions& opts = {})
{
    namespace fs = std::filesystem;
    nob::Build& b = s.build();
    const bool target_win = nob::target_windows || b.toolchain().msvc_like();
    MeshViewerTargets out;

    // SDL3 (window, input) and ImGui are always optimized, also in debug builds.
    std::vector<std::string> sdl_opts = {"SDL_SHARED=OFF", "SDL_STATIC=ON", "SDL_AUDIO=OFF", "SDL_PIPEWIRE=OFF",
                                         "SDL_TEST_LIBRARY=OFF"};
    sdl_opts.insert(sdl_opts.end(), opts.cmake_options.begin(), opts.cmake_options.end());
    auto sdl = b.cmake(b.fetch("SDL3", {.git = "https://github.com/libsdl-org/SDL", .ref = "release-3.2.0"}),
                       {.targets = {"SDL3::SDL3-static"}, .options = std::move(sdl_opts), .build_type = "Release"});

    std::shared_ptr<nob::Target> vulkan;
    std::string glslc_exe = "glslc";
    if (!opts.vulkan_include.empty())
    {
        vulkan = b.header_lib("vulkan", opts.vulkan_include, /*system=*/true);
        if (fs::exists(opts.vulkan_lib))
        {
            vulkan->add_object(opts.vulkan_lib);
        }
    }
    else if (nob::target_windows)
    {
        const char* sdk_env = std::getenv("VULKAN_SDK");
        if (sdk_env && *sdk_env)
        {
            const fs::path sdk(sdk_env);
            vulkan = b.header_lib("vulkan", sdk / "Include", /*system=*/true);
            vulkan->add_object(sdk / "Lib" / "vulkan-1.lib");
            if (fs::exists(sdk / "Bin" / "glslc.exe"))
            {
                glslc_exe = (sdk / "Bin" / "glslc.exe").string();
            }
        }
        else
        {
            vulkan = b.header_lib("vulkan");
        }
    }
    else
    {
        vulkan = b.pkg_config("vulkan");
    }

    auto imgui_src = b.fetch("imgui", {.git = "https://github.com/ocornut/imgui", .ref = "docking"});
    auto filedialog_src =
        b.fetch("imguifiledialog", {.git = "https://github.com/aiekick/ImGuiFileDialog", .ref = "v0.6.8"});
    auto implot_src = b.fetch("implot", {.git = "https://github.com/epezent/implot", .ref = "master"});

    out.imgui = b.static_lib("imgui");
    for (const char* f : {"imgui.cpp", "imgui_demo.cpp", "imgui_draw.cpp", "imgui_tables.cpp", "imgui_widgets.cpp",
                          "backends/imgui_impl_sdl3.cpp", "backends/imgui_impl_vulkan.cpp"})
    {
        out.imgui->add_source(*imgui_src / f);
    }
    out.imgui->add_source(*filedialog_src / "ImGuiFileDialog.cpp")
        .system_include_dir(imgui_src->dir())
        .system_include_dir(*imgui_src / "backends")
        .system_include_dir(filedialog_src->dir())
        .define("USE_STD_FILESYSTEM", /*public=*/true)
        .define("NDEBUG");
    out.imgui->flags.opt = nob::Opt::O3;
    out.imgui->flags.warnings = nob::Warnings::Off;
    out.imgui->link(sdl).link(vulkan);

    // ImPlot instantiates every plot function for each numeric type (10 by default:
    // implot_items.cpp alone took ~2 min at -O3). The viewer plots doubles; int is kept for
    // counts / ids. At -O1 the file compiles in ~12 s instead of ~28 s (-O3) and plotting a few
    // thousand points stays far below a millisecond.
    out.implot = b.static_lib("implot");
    for (const char* f : {"implot.cpp", "implot_items.cpp"})
    {
        out.implot->add_source(*implot_src / f);
    }
    out.implot->system_include_dir(implot_src->dir())
        .define("IMPLOT_CUSTOM_NUMERIC_TYPES=(double)(int)", /*public=*/true)
        .define("NDEBUG");
    out.implot->flags.opt = nob::Opt::O1;
    out.implot->flags.warnings = nob::Warnings::Off;
    out.implot->link(out.imgui);

    // shaders are compiled straight into the output directory, next to the executable; every
    // shader depends on all included .glsl files (#include "cells.glsl")
    out.shaders = b.custom("shaders");
    const auto shader_includes = nob::find_files(s.path("src"), {".glsl"});
    for (const auto& shader : nob::find_files(s.path("src"), {".vert", ".frag", ".comp"}))
    {
        auto spv = b.output_dir() / (shader.filename().string() + ".spv");
        std::vector<fs::path> inputs{shader};
        inputs.insert(inputs.end(), shader_includes.begin(), shader_includes.end());
        out.shaders->add_command({glslc_exe, shader.string(), "-o", spv.string()}, inputs, {spv});
    }

    out.viewer = s.executable("mesh_viewer", "src");
    if (target_win && !nob::target_windows)
    {
        out.viewer->output_name = "mesh_viewer.exe";
    }
    // png.cpp (screenshots) uses zlib directly: link it explicitly instead of relying on it
    // leaking through mesh_io_core.
    out.viewer->link(common).link(proc.core).link(io.zlib).link(out.imgui).link(out.implot).link(out.shaders);
    return out;
}

} // namespace mesh_tools_build
