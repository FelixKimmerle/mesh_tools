// nobcpp build of mesh_tools:
//
//     c++ -std=c++20 -o nobcpp nobcpp.cpp     (once)
//     ./nobcpp run mesh_viewer
//     ./nobcpp release run mesh_io_test
//     ./nobcpp --win build mesh_common_test mesh_io_test mesh_proc_test mesh_viewer
//     ./nobcpp tree                           what gets built
#if defined(_WIN32) && !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS
#endif
#include "nobcpp.hpp"

#include "mesh_common/mesh_common_build.hpp"
#include "mesh_io/mesh_io_build.hpp"
#include "mesh_proc/mesh_proc_build.hpp"
// after mesh_io / mesh_proc: use their target structs
#include "mesh_bem/mesh_bem_build.hpp"
#include "mesh_viewer/mesh_viewer_build.hpp"

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <sstream>

namespace
{

namespace fs = std::filesystem;

std::string default_xwin_dir()
{
    if (const char* env = std::getenv("XWIN_DIR"); env && *env)
    {
        return env;
    }
    if (const char* home = std::getenv("HOME"); home && *home)
    {
        return (fs::path(home) / ".cache/xwin").string();
    }
    return ".cache/xwin";
}

fs::path newest_subdir(const fs::path& dir)
{
    std::vector<fs::path> entries;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(dir, ec))
    {
        if (e.is_directory())
        {
            entries.push_back(e.path());
        }
    }
    std::sort(entries.begin(), entries.end());
    return entries.empty() ? fs::path{} : entries.back();
}

fs::path find_arch_dir(const fs::path& parent)
{
    for (const char* arch : {"x64", "x86_64", "amd64"})
    {
        if (fs::is_directory(parent / arch))
        {
            return parent / arch;
        }
    }
    return {};
}

void write_if_changed(const fs::path& path, const std::string& content)
{
    if (fs::exists(path))
    {
        std::ifstream in(path, std::ios::binary);
        std::ostringstream ss;
        ss << in.rdbuf();
        if (ss.str() == content)
        {
            return;
        }
    }
    fs::create_directories(path.parent_path());
    std::ofstream out(path, std::ios::binary);
    out << content;
}

struct WinCrossEnv
{
    fs::path toolchain_file;
    fs::path vulkan_include;
    fs::path vulkan_lib;
};

// Configures clang-cl + lld-link + xwin cross-compilation on Linux.
WinCrossEnv setup_win_cross(nob::Build& b, const std::string& xwin_str)
{
    const fs::path xwin = fs::absolute(xwin_str);
    const fs::path vc_ver = newest_subdir(xwin / "VC/Tools/MSVC");
    const fs::path sdk_ver = newest_subdir(xwin / "Windows Kits/10/Lib");
    const fs::path vc_lib = find_arch_dir(vc_ver / "lib");
    const fs::path ucrt_lib = find_arch_dir(sdk_ver / "ucrt");
    const fs::path um_lib = find_arch_dir(sdk_ver / "um");

    if (vc_lib.empty() || ucrt_lib.empty() || um_lib.empty())
    {
        nob::console().error("xwin sysroot not found or incomplete at '" + xwin.string() +
                             "'. Run: xwin --accept-license --arch x86_64 splat --use-winsysroot-style --output " +
                             xwin.string());
        std::exit(1);
    }

    const fs::path sdk_inc = newest_subdir(xwin / "Windows Kits/10/Include");
    const fs::path meta_dir = fs::absolute(b.build_dir) / "_xwin";
    fs::create_directories(meta_dir);

    const std::string xwin_g = xwin.generic_string();
    const std::string vc_g = vc_lib.generic_string();
    const std::string ucrt_g = ucrt_lib.generic_string();
    const std::string um_g = um_lib.generic_string();

    // Small Wine wrapper so CMake cross-compilation can run build-time code generators (e.g. HDF5).
    const fs::path wine_wrap = meta_dir / "wine_run.sh";
    const fs::path wine_prefix = meta_dir / "wineprefix";
    fs::create_directories(wine_prefix);
    write_if_changed(wine_wrap, "#!/bin/sh\nexport WINEPREFIX=\"" + wine_prefix.generic_string() +
                                    "\"\nexport WINEDEBUG=-all\nexec wine \"$@\"\n");
    fs::permissions(wine_wrap, fs::perms::owner_all | fs::perms::group_read | fs::perms::group_exec,
                    fs::perm_options::replace);

    // Stub InstallRequiredSystemLibraries.cmake when cross-compiling from Linux: CMake's built-in
    // module queries host Visual Studio registry keys (VS_17_DIR, etc.) which don't exist on Linux.
    const fs::path cmake_mods = meta_dir / "cmake_modules";
    write_if_changed(cmake_mods / "InstallRequiredSystemLibraries.cmake", "# Cross-compiling stub\n");

    // Generate a CMake toolchain file so fetched CMake dependencies (zlib, HDF5, netCDF, SEACAS, SDL3)
    // and nobcpp's own CMake probe step all cross-compile cleanly for Windows x86_64.
    // Note: keep quotes out of *_FLAGS_INIT because HDF5 embeds flags inside C string literals
    // (H5build_settings.c); LIB and INCLUDE env vars handle paths containing spaces ("Windows Kits").
    const fs::path tc_file = meta_dir / "toolchain.cmake";
    std::ostringstream tc;
    tc << "set(CMAKE_SYSTEM_NAME Windows)\n"
       << "set(CMAKE_SYSTEM_PROCESSOR AMD64)\n"
       << "set(CMAKE_C_COMPILER clang-cl)\n"
       << "set(CMAKE_CXX_COMPILER clang-cl)\n"
       << "set(CMAKE_LINKER lld-link)\n"
       << "set(CMAKE_AR llvm-lib)\n"
       << "set(CMAKE_RC_COMPILER llvm-rc)\n"
       << "list(PREPEND CMAKE_MODULE_PATH \"" << cmake_mods.generic_string() << "\")\n"
       << "set(CMAKE_IGNORE_PREFIX_PATH \"/usr;/usr/local\")\n"
       << "set(CMAKE_CROSSCOMPILING_EMULATOR \"" << wine_wrap.generic_string() << "\")\n"
       << "set(CMAKE_C_FLAGS_INIT \"-fuse-ld=lld -Wno-unused-command-line-argument "
          "-Wno-error=incompatible-pointer-types -winsysroot "
       << xwin_g << "\")\n"
       << "set(CMAKE_CXX_FLAGS_INIT \"-fuse-ld=lld -Wno-unused-command-line-argument -winsysroot " << xwin_g << "\")\n";
    if (!sdk_inc.empty())
    {
        tc << "set(CMAKE_RC_FLAGS_INIT \"/I \\\"" << (vc_ver / "include").generic_string() << "\\\" /I \\\""
           << (sdk_inc / "um").generic_string() << "\\\" /I \\\"" << (sdk_inc / "shared").generic_string()
           << "\\\" /I \\\"" << (sdk_inc / "ucrt").generic_string() << "\\\"\")\n";
    }
    write_if_changed(tc_file, tc.str());

#if !defined(_WIN32)
    setenv("CMAKE_TOOLCHAIN_FILE", tc_file.c_str(), 1);
    const std::string env_lib = vc_g + ";" + ucrt_g + ";" + um_g;
    setenv("LIB", env_lib.c_str(), 1);
    if (!sdk_inc.empty())
    {
        const std::string env_inc = (vc_ver / "include").generic_string() + ";" + (sdk_inc / "ucrt").generic_string() +
                                    ";" + (sdk_inc / "shared").generic_string() + ";" +
                                    (sdk_inc / "um").generic_string() + ";" + (sdk_inc / "winrt").generic_string() +
                                    ";" + (sdk_inc / "cppwinrt").generic_string();
        setenv("INCLUDE", env_inc.c_str(), 1);
    }
#endif

    // Generate a standard Windows vulkan-1.lib import library from Wine's vulkan-1.dll exports.
    const fs::path vk_lib = meta_dir / "vulkan-1.lib";
    if (!fs::exists(vk_lib))
    {
        // Arch: /usr/lib/wine, Debian / Ubuntu: /usr/lib/x86_64-linux-gnu/wine
        fs::path wine_vk = "/usr/lib/wine/x86_64-windows/vulkan-1.dll";
        if (!fs::exists(wine_vk))
        {
            wine_vk = "/usr/lib/x86_64-linux-gnu/wine/x86_64-windows/vulkan-1.dll";
        }
        if (fs::exists(wine_vk))
        {
            auto exports = nob::run_capture({"llvm-readobj", "--coff-exports", wine_vk.string()});
            if (exports.exit_code == 0)
            {
                const fs::path def_file = meta_dir / "vulkan-1.def";
                std::ostringstream def;
                def << "LIBRARY vulkan-1.dll\nEXPORTS\n";
                for (const std::string& line : nob::split(exports.output, '\n'))
                {
                    const size_t pos = line.find("Name:");
                    if (pos != std::string::npos)
                    {
                        std::string sym = line.substr(pos + 5);
                        sym.erase(0, sym.find_first_not_of(" \t\r\n"));
                        sym.erase(sym.find_last_not_of(" \t\r\n") + 1);
                        if (!sym.empty())
                        {
                            def << "  " << sym << "\n";
                        }
                    }
                }
                write_if_changed(def_file, def.str());
                auto gen = nob::run_capture(
                    {"llvm-dlltool", "-m", "i386:x86-64", "-d", def_file.string(), "-l", vk_lib.string()});
                if (gen.exit_code != 0)
                {
                    nob::console().warning("failed to generate vulkan-1.lib via llvm-dlltool: " + gen.output);
                }
            }
        }
    }

    // Expose only <vulkan/...> and <vk_video/...> without leaking Linux /usr/include glibc headers.
    const fs::path vk_inc = meta_dir / "vulkan_include";
    fs::create_directories(vk_inc);
    for (const char* dir : {"vulkan", "vk_video"})
    {
        const fs::path src = fs::path("/usr/include") / dir;
        const fs::path dst = vk_inc / dir;
        std::error_code ec;
        if (fs::is_directory(src) && !fs::exists(dst, ec))
        {
            fs::create_directory_symlink(src, dst, ec);
        }
    }

    b.default_compiler({"clang-cl -fuse-ld=lld -Wno-unused-command-line-argument"});
    b.flags.compile_flags = {"-winsysroot", xwin.string(), "/MT"};
    b.flags.link_flags = {"/LIBPATH:" + vc_lib.string(), "/LIBPATH:" + ucrt_lib.string(),
                          "/LIBPATH:" + um_lib.string()};
    return {tc_file, vk_inc, vk_lib};
}

} // namespace

int main(int argc, char** argv)
{
    nob::rebuild_self(__FILE__, argc, argv,
                      {"nobcpp.hpp", "mesh_common/mesh_common_build.hpp", "mesh_io/mesh_io_build.hpp",
                       "mesh_proc/mesh_proc_build.hpp", "mesh_bem/mesh_bem_build.hpp",
                       "mesh_viewer/mesh_viewer_build.hpp"});

    nob::Build b(argc, argv);
    b.build_dir = "build/nob";

    const bool cross_win =
        !nob::target_windows &&
        b.flag("win", false, "cross-compile for Windows x86_64 with clang-cl + xwin", /*affects_build_dir=*/true);
    const std::string xwin_dir = b.option("xwin", default_xwin_dir(), "path to xwin winsysroot (for --win)");
    const std::string win_py_default =
        std::getenv("WIN_PYTHON_DIR") ? std::string(std::getenv("WIN_PYTHON_DIR")) : (b.build_dir + "/_xwin/python");
    const std::string win_py_dir =
        b.option("win-python", win_py_default, "Windows CPython root (include/ + libs/) for --win mesh_io.pyd");

    WinCrossEnv win_env;
    std::vector<std::string> extra_cmake_opts;
    if (cross_win)
    {
        win_env = setup_win_cross(b, xwin_dir);
        extra_cmake_opts.push_back("CMAKE_TOOLCHAIN_FILE=" + win_env.toolchain_file.generic_string());
    }

    const bool target_win = nob::target_windows || cross_win || b.toolchain().msvc_like();
    const std::string root_dir = (cross_win ? "Z:" : "") + std::filesystem::current_path().generic_string();

    b.flags.std = 23;
    b.flags.defines = {"_USE_MATH_DEFINES", "PROJECT_ROOT_DIR=\"" + root_dir + "\""};
    if (target_win)
    {
        b.flags.defines.push_back("NOMINMAX");
        b.flags.defines.push_back("WIN32_LEAN_AND_MEAN");
        b.flags.defines.push_back("_CRT_SECURE_NO_WARNINGS");
        if (b.toolchain().family == nob::Family::ClangCl)
        {
            // SDL 3.2.0 SDL_endian.h defines a Clang-11 workaround for _m_prefetch that collides
            // with Clang 23's builtin unless __PRFCHWINTRIN_H is already defined.
            b.flags.defines.push_back("__PRFCHWINTRIN_H");
        }
    }

    // ---------------------------------------------------------------- mesh_common
    auto common = mesh_tools_build::add_mesh_common(b.scope("mesh_common"), /*with_tests=*/true);

    // ---------------------------------------------------------------- mesh_io
    const bool has_win_py = cross_win && std::filesystem::is_directory(std::filesystem::path(win_py_dir) / "include");
    auto io_targets = mesh_tools_build::add_mesh_io(b.scope("mesh_io"), common,
                                                    {.with_tests = true,
                                                     .with_python = !cross_win || has_win_py,
                                                     .python_prefix = has_win_py ? win_py_dir : std::string{},
                                                     .cmake_options = extra_cmake_opts});

    // ---------------------------------------------------------------- mesh_proc
    auto proc_targets = mesh_tools_build::add_mesh_proc(b.scope("mesh_proc"), io_targets);

    // ---------------------------------------------------------------- mesh_bem
    auto bem_targets = mesh_tools_build::add_mesh_bem(b.scope("mesh_bem"), io_targets, proc_targets);

    // ---------------------------------------------------------------- mesh_viewer
    auto viewer_targets = mesh_tools_build::add_mesh_viewer(b.scope("mesh_viewer"), common, io_targets, proc_targets,
                                      {.cmake_options = extra_cmake_opts,
                                       .vulkan_include = cross_win ? win_env.vulkan_include : fs::path{},
                                       .vulkan_lib = cross_win ? win_env.vulkan_lib : fs::path{}});

    // ---------------------------------------------------------------- Python type stubs
    // .pyi files next to the extension modules (mesh_bem / mesh_viewer also carry py.typed).
    if (io_targets.py.nanobind && !cross_win)
    {
        mesh_tools_build::add_python_stubs(
            b, io_targets.py,
            {{io_targets.python, "mesh_io", "mesh_io", "mesh_io"},
             {proc_targets.python, "mesh_proc", "mesh_proc", "mesh_proc/__init__"},
             {proc_targets.python, "mesh_proc", "mesh_proc.generate", "mesh_proc/generate"},
             {bem_targets.python, "mesh_bem/_core", "mesh_bem._core", "mesh_bem/_core"},
             {viewer_targets.python, "mesh_viewer/_core", "mesh_viewer._core", "mesh_viewer/_core"}});
    }

    // ---------------------------------------------------------------- examples
    // the whole pipeline in C++ (TUTORIAL.ipynb): a template for own tools
    auto example = b.executable("mesh_tools_example", "examples/cpp_pipeline");
    if (cross_win)
    {
        example->output_name = "mesh_tools_example.exe";
    }
    example->link(bem_targets.core);

    return b.run();
}
