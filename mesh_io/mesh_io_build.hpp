#pragma once

// Reusable nobcpp build definition for mesh_io (C++ core, tests, and Python module).
// Include after "nobcpp.hpp" and call:
//   auto io = mesh_tools_build::add_mesh_io(b.scope("path/to/mesh_io"), common);

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <utility>

namespace mesh_tools_build
{

// What another nanobind extension needs to be built like mesh_io's: the same nanobind
// library (one copy, so modules can share types) and the interpreter's details.
struct PythonInfo
{
    std::shared_ptr<nob::Target> nanobind; // null: no Python development headers found
    std::string ext_suffix;                // e.g. ".cpython-314-x86_64-linux-gnu.so"
    std::string libs_dir;                  // Windows: directory of python3XX.lib
    std::string lib_name;                  // Windows: python3XX
    std::filesystem::path shared_include;  // mesh_io/src/python_shared (nb_numpy.hpp, ...)
    std::string python;                    // the interpreter the modules are built for
    std::filesystem::path stubgen;         // nanobind's stub generator (src/stubgen.py): .pyi files
};

// Python modules go into their own directory next to the executables, so PYTHONPATH can point
// at it without a module ever colliding with an executable of the same name.
inline std::filesystem::path python_output_dir(nob::Build& b)
{
    return b.output_dir() / "python";
}

// A Python module to write a .pyi stub for (add_python_stubs()).
struct PythonStub
{
    std::shared_ptr<nob::Target> target; // the extension module (null: skipped)
    std::string file;                    // its file below python_output_dir() without suffix ("mesh_bem/_core")
    std::string module;                  // what to import ("mesh_proc.generate")
    std::string stub;                    // the stub below python_output_dir() without .pyi
};

// .pyi type stubs next to built extension modules (nanobind's stubgen imports each one), so
// editors complete and type-check them. A module with submodules gets a package of stubs
// (mesh_proc/__init__.pyi, mesh_proc/generate.pyi): a directory without an __init__.py next to
// the extension does not hide it at run time.
inline std::shared_ptr<nob::Target> add_python_stubs(nob::Build& b, const PythonInfo& py,
                                                     const std::vector<PythonStub>& modules)
{
    auto stubs = b.custom("python_stubs");
    const std::filesystem::path py_dir = python_output_dir(b);
    // stubgen through stubgen_tidy.py: readable NumPy types (NDArray[numpy.int64] instead of nanobind's
    // Annotated[ArrayLike, dict(...)]); __FILE__ is relative to the working directory of the build
    const std::filesystem::path tidy =
        std::filesystem::absolute(std::filesystem::path(__FILE__).parent_path() / "src/python_shared/stubgen_tidy.py");
    // Every module file as input of every stub: the commands wait for all links, as a module imports others
    // when it is loaded (mesh_proc imports mesh_io, whose file may still be being written otherwise).
    std::vector<std::filesystem::path> inputs{tidy};
    for (const PythonStub& m : modules)
    {
        if (m.target)
        {
            inputs.push_back(py_dir / (m.file + py.ext_suffix));
        }
    }
    for (const PythonStub& m : modules)
    {
        if (!m.target)
        {
            continue;
        }
        const std::filesystem::path pyi = py_dir / (m.stub + ".pyi");
        stubs->add_command({py.python, tidy.string(), py.stubgen.string(), "-q", "-i", py_dir.string(), "-m", m.module,
                            "-o", pyi.string()},
                           inputs, {pyi});
        stubs->link(m.target);
    }
    return stubs;
}

// A nanobind extension module: target `target_name`, sources from `src_dir`, imported as
// `module_name` (a dotted path like "pkg/_core" puts it into a package directory) from
// python_output_dir(). Link the libraries it binds yourself.
inline std::shared_ptr<nob::Target> add_python_module(nob::Scope s, const PythonInfo& py,
                                                      const std::string& target_name, const std::string& module_name,
                                                      const std::filesystem::path& src_dir)
{
    nob::Build& b = s.build();
    const bool gcc_like = !b.toolchain().msvc_like();
    const bool target_win = nob::target_windows || !gcc_like;
    auto module = s.shared_lib(target_name, src_dir);
    module->output_name = "python/" + module_name + py.ext_suffix;
    if (gcc_like)
    {
        module->flags.compile_flags = {"-fvisibility=hidden"};
        if (nob::target_apple)
        {
            module->flags.link_flags = {"-undefined", "dynamic_lookup"};
        }
        else if (target_win)
        {
            if (!py.libs_dir.empty() && !py.lib_name.empty())
            {
                module->flags.link_flags = {"-L" + py.libs_dir};
                module->link_lib(py.lib_name);
            }
        }
        else
        {
            // Keep statically linked zlib / exodus symbols hidden from the Python
            // process so they cannot collide with system zlib-ng or VTK's exodus.
            module->flags.link_flags = {"-Wl,--exclude-libs,ALL"};
        }
    }
    else
    {
        module->flags.compile_flags = {"/bigobj"};
        if (!py.libs_dir.empty() && !py.lib_name.empty())
        {
            module->flags.link_flags = {"/LIBPATH:" + py.libs_dir};
            module->link_lib(py.lib_name);
        }
    }
    module->link(py.nanobind);
    if (!py.shared_include.empty())
    {
        module->include_dir(py.shared_include, /*public=*/false);
    }
    return module;
}

struct MeshIoTargets
{
    std::shared_ptr<nob::Target> core;
    std::shared_ptr<nob::Target> zlib;
    std::shared_ptr<nob::Target> hdf5;
    std::shared_ptr<nob::Target> netcdf;
    std::shared_ptr<nob::Target> exodus;
    std::shared_ptr<nob::Target> test;
    std::shared_ptr<nob::Target> python;
    PythonInfo py; // for other extension modules (empty nanobind: none built)
};

struct MeshIoOptions
{
    bool with_tests = true;
    bool with_python = true;
    bool with_exodus = true; // default of the --exodus / --no-exodus flag
    std::string python_prefix{};
    std::vector<std::string> cmake_options{};
};

inline MeshIoTargets add_mesh_io(nob::Scope s, std::shared_ptr<nob::Target> common, MeshIoOptions opts = {})
{
    nob::Build& b = s.build();
    const bool gcc_like = !b.toolchain().msvc_like();
    const bool target_win = nob::target_windows || !gcc_like;

    MeshIoTargets out;

    // zlib 1.3.1 installs no CMake package, CMake's FindZLIB finds it in the install dir.
    std::vector<std::string> zlib_opts = opts.cmake_options;
    out.zlib = b.cmake(b.fetch("zlib", {.git = "https://github.com/madler/zlib", .ref = "v1.3.1"}),
                       {.targets = {"ZLIB::ZLIB"},
                        .options = std::move(zlib_opts),
                        .package = "ZLIB",
                        .probe_variables = {"ZLIB_USE_STATIC_LIBS=ON"},
                        .build_type = "Release"});

    // Exodus II needs SEACAS Exodus, netCDF-c and HDF5 (minutes to build from source).
    // --no-exodus leaves them out: the Exodus II extensions stay unregistered.
    const bool with_exodus = b.flag("exodus", opts.with_exodus, "Exodus II support (builds HDF5, netCDF-c and SEACAS)",
                                    /*affects_build_dir=*/true);
    if (with_exodus)
    {
        auto write_cmake_hook = [&](const char* name, const std::string& content) -> std::string {
            const std::filesystem::path p = std::filesystem::absolute(b.build_dir) / "_deps" / name;
            std::filesystem::create_directories(p.parent_path());
            std::string existing;
            if (std::ifstream in(p, std::ios::binary); in)
            {
                existing.assign(std::istreambuf_iterator<char>(in), {});
            }
            if (existing != content)
            {
                std::ofstream out(p, std::ios::binary);
                out << content;
            }
            return p.generic_string();
        };

        // HDF5 1.14.6's CMakeFilters.cmake exports $<LINK_ONLY:ZLIB::ZLIB> without find_dependency(ZLIB),
        // which breaks downstream try_compile calls (e.g. netcdf-c). Pre-configuring H5_ZLIB_HEADER and
        // LINK_LIBS with the concrete static library path avoids that target-export issue everywhere.
        const std::string hdf5_zlib_cmake =
            write_cmake_hook("hdf5_zlib.cmake", "set(ZLIB_USE_STATIC_LIBS ON)\n"
                                                "find_package(ZLIB REQUIRED)\n"
                                                "set(H5_ZLIB_HEADER \"zlib.h\")\n"
                                                "set(H5_ZLIB_INCLUDE_DIRS \"${ZLIB_INCLUDE_DIRS}\")\n"
                                                "set(LINK_LIBS \"${ZLIB_LIBRARIES}\")\n");

        // HDF5 + netCDF-c + Sandia SEACAS Exodus II: built statically from source so Exodus II
        // (including NetCDF-4 zlib compression) works identically on Linux, Windows, and macOS
        // with zero external system libraries.
        std::vector<std::string> hdf5_opts = {"BUILD_SHARED_LIBS=OFF",
                                              "ONLY_SHARED_LIBS=OFF",
                                              "BUILD_TESTING=OFF",
                                              "HDF5_BUILD_EXAMPLES=OFF",
                                              "HDF5_BUILD_TOOLS=OFF",
                                              "HDF5_BUILD_UTILS=OFF",
                                              "HDF5_BUILD_CPP_LIB=OFF",
                                              "HDF5_BUILD_FORTRAN=OFF",
                                              "HDF5_BUILD_JAVA=OFF",
                                              "HDF5_BUILD_HL_LIB=ON",
                                              "HDF5_ENABLE_Z_LIB_SUPPORT=ON",
                                              "HDF5_ENABLE_SZIP_SUPPORT=OFF",
                                              "HDF5_ENABLE_THREADSAFE=OFF",
                                              "HDF5_NO_PACKAGES=ON",
                                              "ZLIB_USE_STATIC_LIBS=ON",
                                              "CMAKE_PROJECT_HDF5_INCLUDE=" + hdf5_zlib_cmake};
        hdf5_opts.insert(hdf5_opts.end(), opts.cmake_options.begin(), opts.cmake_options.end());
        out.hdf5 = b.cmake(b.fetch("hdf5", {.git = "https://github.com/HDFGroup/hdf5", .ref = "hdf5_1.14.6"}),
                           {.targets = {"hdf5-static", "hdf5_hl-static"},
                            .options = std::move(hdf5_opts),
                            .package = "HDF5",
                            .components = {"C", "HL"},
                            .probe_variables = {"HDF5_USE_STATIC_LIBRARIES=ON", "ZLIB_USE_STATIC_LIBS=ON"},
                            .build_type = "Release",
                            .depends = {out.zlib}});

        // netcdf-c bundles a legacy FindZLIB.cmake that ignores ZLIB_USE_STATIC_LIBS and picks zlib.lib
        // (DLL import lib) over zlibstatic.lib on Windows; pre-seed ZLIB_LIBRARY to the static archive.
        const std::string netcdf_zlib_cmake =
            write_cmake_hook("netcdf_zlib.cmake", "find_library(ZLIB_LIBRARY NAMES zlibstatic libz.a z PATHS "
                                                  "${CMAKE_PREFIX_PATH} PATH_SUFFIXES lib NO_DEFAULT_PATH)\n");

        std::vector<std::string> nc_opts = {"BUILD_SHARED_LIBS=OFF",
                                            "NETCDF_BUILD_UTILITIES=OFF",
                                            "NETCDF_ENABLE_TESTS=OFF",
                                            "NETCDF_ENABLE_EXAMPLES=OFF",
                                            "NETCDF_ENABLE_DAP=OFF",
                                            "NETCDF_ENABLE_BYTERANGE=OFF",
                                            "NETCDF_ENABLE_NCZARR=OFF",
                                            "NETCDF_ENABLE_PLUGINS=OFF",
                                            "NETCDF_ENABLE_HDF5=ON",
                                            "NETCDF_ENABLE_FILTER_TESTING=OFF",
                                            "NETCDF_ENABLE_FILTER_SZIP=OFF",
                                            "NETCDF_ENABLE_FILTER_BZ2=OFF",
                                            "NETCDF_ENABLE_FILTER_BLOSC=OFF",
                                            "NETCDF_ENABLE_FILTER_ZSTD=OFF",
                                            "NETCDF_ENABLE_LIBXML2=OFF",
                                            "HDF5_USE_STATIC_LIBRARIES=ON",
                                            "CMAKE_PROJECT_netCDF_INCLUDE=" + netcdf_zlib_cmake};
        if (b.toolchain().family == nob::Family::ClangCl && nob::target_windows)
        {
            nc_opts.push_back("CMAKE_C_FLAGS_INIT=-Wno-error=incompatible-pointer-types");
        }
        nc_opts.insert(nc_opts.end(), opts.cmake_options.begin(), opts.cmake_options.end());
        out.netcdf = b.cmake(b.fetch("netcdf-c", {.git = "https://github.com/Unidata/netcdf-c", .ref = "v4.9.3"}),
                             {.targets = {"netCDF::netcdf"},
                              .options = std::move(nc_opts),
                              .package = "netCDF",
                              .probe_variables = {"HDF5_USE_STATIC_LIBRARIES=ON", "ZLIB_USE_STATIC_LIBS=ON"},
                              .build_type = "Release",
                              .depends = {out.zlib, out.hdf5}});

        // netcdf-c 4.9.3's netCDFConfig.cmake references hdf5::hdf5_hl without calling find_dependency(HDF5).
        const std::string seacas_hdf5_cmake =
            write_cmake_hook("seacas_hdf5.cmake", "set(HDF5_USE_STATIC_LIBRARIES ON)\n"
                                                  "find_package(HDF5 COMPONENTS C HL REQUIRED)\n");

        std::vector<std::string> exo_opts = {"Seacas_ENABLE_SEACASExodus=ON",
                                             "Seacas_ENABLE_SEACASExodus_for=OFF",
                                             "Seacas_ENABLE_SEACASExoIIv2for32=OFF",
                                             "Seacas_ENABLE_Fortran=OFF",
                                             "Seacas_SKIP_FORTRANCINTERFACE_VERIFY_TEST=ON",
                                             "Seacas_ENABLE_TESTS=OFF",
                                             "SEACASExodus_ENABLE_SHARED=OFF",
                                             "Netcdf_FORCE_MODERN=ON",
                                             "HDF5_USE_STATIC_LIBRARIES=ON",
                                             "ZLIB_USE_STATIC_LIBS=ON",
                                             "CMAKE_PROJECT_Seacas_INCLUDE=" + seacas_hdf5_cmake,
                                             "TPL_ENABLE_Netcdf=ON",
                                             "TPL_ENABLE_MPI=OFF",
                                             "TPL_ENABLE_X11=OFF",
                                             "TPL_ENABLE_Matio=OFF",
                                             "TPL_ENABLE_CGNS=OFF",
                                             "TPL_ENABLE_HDF5=OFF",
                                             "TPL_ENABLE_Pnetcdf=OFF"};
        exo_opts.insert(exo_opts.end(), opts.cmake_options.begin(), opts.cmake_options.end());
        out.exodus = b.cmake(b.fetch("seacas", {.git = "https://github.com/sandialabs/seacas", .ref = "v2026-08-11"}),
                             {.targets = {"SEACASExodus::all_libs"},
                              .options = std::move(exo_opts),
                              .package = "SEACASExodus",
                              .probe_variables = {"HDF5_USE_STATIC_LIBRARIES=ON", "ZLIB_USE_STATIC_LIBS=ON"},
                              .build_type = "Release",
                              .depends = {out.zlib, out.hdf5, out.netcdf}});
    }

    if (with_exodus)
    {
        out.core = s.static_lib("mesh_io_core", "src/core");
        out.core->link(out.zlib).link(out.exodus).link(out.netcdf).link(out.hdf5).link(common);
    }
    else
    {
        out.core = s.static_lib("mesh_io_core");
        out.core->add_sources(std::filesystem::path("src/core"), {.exclude = {"formats/io_exodus.cpp"}});
        out.core->define("MESH_IO_NO_EXODUS", /*is_public=*/true);
        out.core->link(out.zlib).link(common);
    }

    const bool build_tests = b.flag("tests", opts.with_tests, "build mesh_io C++ tests");
    if (build_tests && std::filesystem::is_directory(s.path("src/test")))
    {
        out.test = s.executable("mesh_io_test");
        out.test->add_sources(
            std::filesystem::path("src/test"),
            {.exclude = with_exodus ? std::vector<std::string>{} : std::vector<std::string>{"test_exodus.cpp"}});
        if (target_win && !nob::target_windows)
        {
            out.test->output_name = "mesh_io_test.exe";
        }
        out.test->link(out.core);
    }

    // Python extension module (nanobind).
    // Pass --python=/path/to/python to target a specific interpreter / venv, or --no-python-module to skip.
    const bool build_python = b.flag("python-module", opts.with_python, "build the mesh_io Python extension");
    const std::string py_exe =
        b.option("python", nob::target_windows ? "python" : "python3", "Python executable for the mesh_io extension");
    if (build_python)
    {
        std::string py_include;
        std::string py_ext_suffix;
        std::string py_libs_dir;
        std::string py_lib_name;
        int py_minor = 0;
        bool py_free_threaded = false;

        if (!opts.python_prefix.empty())
        {
            const std::filesystem::path root = std::filesystem::absolute(opts.python_prefix);
            const std::filesystem::path inc = root / "include";
            const std::filesystem::path libs = root / "libs";
            if (std::filesystem::is_directory(inc) && std::filesystem::is_directory(libs))
            {
                std::error_code ec;
                for (const auto& entry : std::filesystem::directory_iterator(libs, ec))
                {
                    const std::string stem = entry.path().stem().string();
                    if (entry.path().extension() == ".lib" && stem.starts_with("python3") && stem.size() > 7 &&
                        stem.size() > py_lib_name.size())
                    {
                        py_lib_name = stem;
                    }
                }
                if (!py_lib_name.empty())
                {
                    py_include = inc.string();
                    py_libs_dir = libs.string();
                    py_ext_suffix = ".cp" + py_lib_name.substr(6) + "-win_amd64.pyd";
                }
            }
        }
        else
        {
            auto python = nob::run_capture({py_exe, "-c",
                                            "import sys, sysconfig, pathlib\n"
                                            "print(sysconfig.get_paths()['include'])\n"
                                            "print(sysconfig.get_config_var('EXT_SUFFIX') or '.so')\n"
                                            "print(str(pathlib.Path(sys.base_prefix) / 'libs'))\n"
                                            "print(f'python{sys.version_info.major}{sys.version_info.minor}')\n"
                                            "print(sys.version_info.minor if sys.version_info.major == 3 else 0)\n"
                                            "print(int(bool(sysconfig.get_config_var('Py_GIL_DISABLED'))))\n"});
            if (python.exit_code == 0)
            {
                auto lines = nob::split(python.output, '\n');
                for (auto& line : lines)
                {
                    while (!line.empty() && (line.back() == '\r' || line.back() == '\n'))
                    {
                        line.pop_back();
                    }
                }
                if (lines.size() >= 2 && !lines[0].empty())
                {
                    py_include = lines[0];
                    py_ext_suffix = lines[1];
                    if (lines.size() >= 4)
                    {
                        py_libs_dir = lines[2];
                        py_lib_name = lines[3];
                    }
                    if (lines.size() >= 6)
                    {
                        py_minor = std::atoi(lines[4].c_str());
                        py_free_threaded = lines[5] == "1";
                    }
                }
            }
        }

        // The stable ABI (Python >= 3.12, not free-threaded): the limited C API, so one module works for
        // every later Python version too (wheels tagged abi3); file names *.abi3.so, on Windows the
        // version-independent python3.lib.
        const bool stable_abi = !py_include.empty() && py_minor >= 12 && !py_free_threaded &&
                                b.flag("stable-abi", true, "Python modules for the stable ABI (Python >= 3.12)");
        if (stable_abi)
        {
            if (target_win)
            {
                py_ext_suffix = ".pyd";
                py_lib_name = "python3";
            }
            else
            {
                py_ext_suffix = ".abi3.so";
            }
        }

        if (!py_include.empty())
        {
            auto nanobind_src =
                b.fetch("nanobind", {.git = "https://github.com/wjakob/nanobind", .ref = "v2.5.0", .submodules = true});
            auto nanobind = b.static_lib("nanobind");
            // Same files as nanobind's CMake build (nb_combined.cpp is outdated).
            nanobind->add_sources(*nanobind_src / "src", {.recursive = false, .exclude = {"nb_combined.cpp"}});
            nanobind->system_include_dir(*nanobind_src / "include")
                .system_include_dir(*nanobind_src / "ext/robin_map/include")
                .system_include_dir(py_include);
            nanobind->flags.opt = nob::Opt::Os; // like nanobind's own build, it's big
            if (stable_abi)
            {
                nanobind->define("Py_LIMITED_API=0x030C0000", /*public=*/true); // nanobind's STABLE_ABI
            }
            nanobind->flags.warnings = nob::Warnings::Off;
            if (gcc_like)
            {
                nanobind->flags.compile_flags = {"-fvisibility=hidden", "-fno-strict-aliasing"};
            }
            else
            {
                nanobind->flags.compile_flags = {"/bigobj"};
            }

            out.py = {.nanobind = nanobind,
                      .ext_suffix = py_ext_suffix,
                      .libs_dir = py_libs_dir,
                      .lib_name = py_lib_name,
                      .shared_include = std::filesystem::absolute(s.path("src/python_shared")),
                      .python = py_exe,
                      .stubgen = nanobind_src->dir() / "src" / "stubgen.py"};
            out.python = add_python_module(s, out.py, "mesh_io", "mesh_io", "src/python");
            out.python->link(out.core);
        }
    }

    return out;
}

} // namespace mesh_tools_build
