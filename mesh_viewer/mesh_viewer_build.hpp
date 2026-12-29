#pragma once

// Reusable nobcpp build definition for mesh_viewer: SDL3, Vulkan, OpenXR, Dear ImGui (+ ImGuiFileDialog),
// ImPlot, the SPIR-V shaders and the executable. Include after "nobcpp.hpp" and the mesh_io /
// mesh_proc build modules and call:
//   mesh_tools_build::add_mesh_viewer(b.scope("path/to/mesh_viewer"), common, io_targets, proc_targets);

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace mesh_tools_build
{

struct MeshViewerOptions
{
    std::vector<std::string> cmake_options{}; // for SDL3 and OpenXR (e.g. a cross toolchain file)
    // Vulkan when cross-compiling for Windows: headers and an import library (empty: pkg-config
    // on Linux / macOS, %VULKAN_SDK% on Windows)
    std::filesystem::path vulkan_include{};
    std::filesystem::path vulkan_lib{};
};

struct MeshViewerTargets
{
    std::shared_ptr<nob::Target> tracking; // head tracking for the parallax view
    std::shared_ptr<nob::Target> core;   // everything but main.cpp: the app, the Python module, tests
    std::shared_ptr<nob::Target> viewer; // the app
    std::shared_ptr<nob::Target> test;
    std::shared_ptr<nob::Target> python; // the Python module mesh_viewer._core
    std::shared_ptr<nob::Target> imgui;
    std::shared_ptr<nob::Target> implot;
    std::shared_ptr<nob::Target> shaders;
};

// A binary file as a C++ source that defines `<name>_data` (uint64_t words) and `<name>_size` (bytes),
// so programs do not have to find it at run time. (#embed needs newer compilers; whole words compile
// much faster than bytes.) Written again only when the file is newer.
inline std::filesystem::path embed_file(const std::filesystem::path& file, const std::filesystem::path& out,
                                        const std::string& name_space, const std::string& name)
{
    namespace fs = std::filesystem;
    if (fs::exists(out) && fs::last_write_time(out) > fs::last_write_time(file))
    {
        return out;
    }
    std::ifstream in(file, std::ios::binary);
    const std::vector<char> bytes{std::istreambuf_iterator<char>(in), {}};
    std::vector<std::uint64_t> words((bytes.size() + 7) / 8);
    std::copy(bytes.begin(), bytes.end(), reinterpret_cast<char*>(words.data()));
    std::ostringstream text;
    text << "// generated from " << file.filename().string() << " (mesh_viewer_build.hpp)\n"
         << "#include <cstddef>\n#include <cstdint>\nnamespace " << name_space << "\n{\nextern const std::uint64_t "
         << name << "_data[];\nextern const std::size_t " << name << "_size;\nconst std::size_t " << name
         << "_size = " << bytes.size() << ";\nconst std::uint64_t " << name << "_data[] = {" << std::hex;
    for (std::size_t i = 0; i < words.size(); ++i)
    {
        text << (i % 8 == 0 ? "\n" : "") << "0x" << words[i] << "u,";
    }
    text << "\n};\n}\n";
    fs::create_directories(out.parent_path());
    std::ofstream(out, std::ios::binary) << text.str();
    return out;
}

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

    // OpenXR (VR headsets): its loader looks for the headset's runtime only when VR is switched on, so
    // nothing has to be installed. Used by headset_session.cpp alone. The programs link it, not mesh_viewer_core:
    // the tests bring a loader of their own (test/fake_headset.cpp).
    const bool with_vr = b.flag("vr", true, "mesh_viewer: VR headsets (fetches and builds the OpenXR loader)");
    std::shared_ptr<nob::Target> openxr;
    fs::path openxr_include;
    if (with_vr)
    {
        std::vector<std::string> openxr_opts = {"DYNAMIC_LOADER=OFF", "BUILD_API_LAYERS=OFF", "BUILD_TESTS=OFF",
                                                "BUILD_CONFORMANCE_TESTS=OFF", "BUILD_WITH_SYSTEM_JSONCPP=OFF"};
        openxr_opts.insert(openxr_opts.end(), opts.cmake_options.begin(), opts.cmake_options.end());
        if (target_win)
        {
            openxr_opts.push_back("CMAKE_PROJECT_OPENXR_INCLUDE=" +
                                  fs::absolute(s.path("third_party/openxr_static_runtime.cmake")).generic_string());
        }
        const auto openxr_src =
            b.fetch("openxr", {.git = "https://github.com/KhronosGroup/OpenXR-SDK", .ref = "release-1.1.60"});
        openxr = b.cmake(openxr_src, {.targets = {"OpenXR::openxr_loader"}, .options = std::move(openxr_opts),
                                      .package = "OpenXR", .build_type = "Release"});
        openxr_include = fs::absolute(*openxr_src / "include"); // (else relative to the scope)
    }

    // Vulkan: only the headers. The loader (libvulkan.so.1 / vulkan-1.dll) is opened at run time
    // by volk, so the programs and the Python module load without a Vulkan driver and say what is
    // missing when they need one (vulkan/loader.hpp).
    std::shared_ptr<nob::Target> vulkan;
    std::string glslc_exe = "glslc";
    if (!opts.vulkan_include.empty())
    {
        vulkan = b.header_lib("vulkan", opts.vulkan_include, /*system=*/true);
    }
    else if (nob::target_windows)
    {
        const char* sdk_env = std::getenv("VULKAN_SDK");
        if (sdk_env && *sdk_env)
        {
            const fs::path sdk(sdk_env);
            vulkan = b.header_lib("vulkan", sdk / "Include", /*system=*/true);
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
        vulkan = b.header_lib("vulkan"); // /usr/include/vulkan
    }
    auto volk_src = b.fetch("volk", {.git = "https://github.com/zeux/volk", .ref = "vulkan-sdk-1.4.363.0"});
    auto volk = b.static_lib("volk");
    volk->add_source(s.path("third_party/volk_impl.cpp")).system_include_dir(volk_src->dir(), /*public=*/true);
    volk->define("VK_NO_PROTOTYPES", /*public=*/true);
    volk->flags.warnings = nob::Warnings::Off;
    volk->link(vulkan);
    if (!target_win)
    {
        volk->link_lib("dl"); // dlopen (part of libc only since glibc 2.34)
    }

    auto imgui_src = b.fetch("imgui", {.git = "https://github.com/ocornut/imgui", .ref = "docking"});
    auto filedialog_src =
        b.fetch("imguifiledialog", {.git = "https://github.com/aiekick/ImGuiFileDialog", .ref = "v0.6.8"});
    auto implot_src = b.fetch("implot", {.git = "https://github.com/epezent/implot", .ref = "master"});

    out.imgui = b.static_lib("imgui");
    for (const char* f : {"imgui.cpp", "imgui_draw.cpp", "imgui_tables.cpp", "imgui_widgets.cpp",
                          "backends/imgui_impl_sdl3.cpp", "backends/imgui_impl_vulkan.cpp"})
    {
        out.imgui->add_source(*imgui_src / f);
    }
    out.imgui->add_source(*filedialog_src / "ImGuiFileDialog.cpp")
        .system_include_dir(imgui_src->dir())
        .system_include_dir(*imgui_src / "backends")
        .system_include_dir(filedialog_src->dir())
        .include_dir(s.path("src"))
        .define("USE_STD_FILESYSTEM", /*public=*/true)
        .define("CUSTOM_IMGUIFILEDIALOG_CONFIG=\"ui/file_dialog_config.hpp\"", /*public=*/true)
        .define("NDEBUG");
    out.imgui->flags.opt = nob::Opt::O3;
    out.imgui->flags.warnings = nob::Warnings::Off;
    out.imgui->define("IMGUI_IMPL_VULKAN_USE_VOLK"); // the backend calls Vulkan through volk too
    out.imgui->link(sdl).link(volk);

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
    // glslc (Vulkan SDK / shaderc) by default; glslangValidator where only that is installed (the
    // manylinux containers of the wheel builds: RHEL's glslang package). The shaders enable
    // GL_GOOGLE_include_directive themselves, so both compile them alike.
    auto on_path = [](const char* exe) {
        return nob::run_capture({"sh", "-c", std::string("command -v ") + exe}).exit_code == 0;
    };
    const bool use_glslang = !nob::target_windows && !target_win && glslc_exe == "glslc" && !on_path("glslc") &&
                             on_path("glslangValidator");
    const auto shader_includes = nob::find_files(s.path("src"), {".glsl"});
    // The Python package (mesh_viewer/shaders) gets its own copy.
    const bool with_python = static_cast<bool>(io.py.nanobind);
    const fs::path package_dir = python_output_dir(b) / "mesh_viewer";
    for (const auto& shader : nob::find_files(s.path("src"), {".vert", ".frag", ".comp"}))
    {
        std::vector<fs::path> inputs{shader};
        inputs.insert(inputs.end(), shader_includes.begin(), shader_includes.end());
        for (const fs::path& dir : {b.output_dir(), package_dir / "shaders"})
        {
            if (dir != b.output_dir() && !with_python)
            {
                continue;
            }
            auto spv = dir / (shader.filename().string() + ".spv");
            if (use_glslang)
            {
                out.shaders->add_command({"glslangValidator", "-V", "-q", shader.string(), "-o", spv.string()},
                                         inputs, {spv});
            }
            else
            {
                out.shaders->add_command({glslc_exe, shader.string(), "-o", spv.string()}, inputs, {spv});
            }
        }
    }

    // Head tracking (parallax view): camera and neural networks. Always optimized, also in debug
    // builds: 40 times slower it could not follow anybody.
    out.tracking = s.static_lib("mesh_viewer_tracking");
    out.tracking->add_sources("src/tracking", {.recursive = true});
    out.tracking->add_source(embed_file(s.path("src/tracking/models/face_models.bin"),
                                        fs::absolute(b.build_dir) / "generated" / "face_models.cpp",
                                        "mesh_tools::viewer::tracking", "face_models"));
    out.tracking->include_dir("src");
    out.tracking->system_include_dir(*filedialog_src / "stb"); // stb_image (the camera's JPEG images)
    out.tracking->flags.opt = nob::Opt::O3;
    out.tracking->link(common).link(proc.core).link(sdl);

    // The viewer without main(): the app, the Python module and the tests link it.
    out.core = s.static_lib("mesh_viewer_core");
    out.core->add_sources("src", {.recursive = true,
                                  .exclude = {"main.cpp", "test/*", "python/*", "tracking/*",
                                              with_vr ? "immersive/headset/headset_session_none.cpp"
                                                      : "immersive/headset/headset_session.cpp"}});
    out.core->include_dir("src");
    // png.cpp (screenshots) uses zlib directly: link it explicitly instead of relying on it
    // leaking through mesh_io_core.
    out.core->link(common).link(proc.core).link(io.zlib).link(out.imgui).link(out.implot).link(out.shaders);
    out.core->link(out.tracking);
    if (openxr)
    {
        out.core->system_include_dir(openxr_include);
    }

    out.viewer = s.executable("mesh_viewer");
    out.viewer->add_source("src/main.cpp");
    if (target_win && !nob::target_windows)
    {
        out.viewer->output_name = "mesh_viewer.exe";
    }
    out.viewer->link(out.core);
    if (openxr)
    {
        out.viewer->link(openxr);
    }
    if (target_win)
    {
        // the icon and the manifest: rc.exe of the Windows SDK, or LLVM's when cross-compiling
        const fs::path assets = s.path("assets");
        const fs::path res = fs::absolute(b.output_dir() / "mesh_viewer.res"); // (else relative to the scope)
        out.viewer->add_command({nob::target_windows ? "rc" : "llvm-rc", "/nologo", "/i", assets.string(), "/fo",
                                 res.string(), (assets / "mesh_viewer.rc").string()},
                                {assets / "mesh_viewer.rc", assets / "mesh_viewer.ico", assets / "mesh_viewer.manifest"}, {res});
        out.viewer->add_object(res);
    }

    // Offscreen rendering without a window (needs a Vulkan device, no display).
    out.test = s.executable("mesh_viewer_test");
    out.test->add_sources("src/test",
                          {.exclude = with_vr ? std::vector<std::string>{}
                                              : std::vector<std::string>{"headset_mode_test.cpp",
                                                                         "headset_benchmark.cpp", "fake_headset.cpp"}});
    if (with_vr)
    {
        out.test->define("MESH_VIEWER_VR").system_include_dir(openxr_include);
    }
    if (target_win && !nob::target_windows)
    {
        out.test->output_name = "mesh_viewer_test.exe";
    }
    out.test->link(out.core);

    // Python: the package mesh_viewer (src/python/mesh_viewer/*.py, copied, with its shaders and
    // fonts) and the extension module mesh_viewer._core, next to mesh_io / mesh_proc / mesh_bem.
    if (with_python)
    {
        out.python = add_python_module(s, io.py, "mesh_viewer_python", "mesh_viewer/_core", "src/python");
        out.python->link(out.core);
        if (openxr)
        {
            out.python->link(openxr);
        }
        for (const auto& e : fs::directory_iterator(s.path("src/python/mesh_viewer")))
        {
            if (e.is_regular_file() && e.path().extension() == ".py")
            {
                out.python->add_copy(fs::path("src/python/mesh_viewer") / e.path().filename(),
                                     package_dir / e.path().filename());
            }
        }
        out.python->add_copy("src/python/mesh_viewer/py.typed", package_dir / "py.typed");
        // (a missing font falls back to ImGui's default font)
        for (const char* font : {"IoskeleyMonoNerdFontMono-Regular.ttf"})
        {
            if (fs::exists(s.path("../res") / font))
            {
                out.python->add_copy(fs::path("../res") / font, package_dir / "res" / font);
            }
        }
    }
    return out;
}

} // namespace mesh_tools_build
