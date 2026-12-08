#pragma once

// Reusable nobcpp build definition for mesh_io (C++ core, tests, and Python module).
// Include after "nobcpp.hpp" and call:
//   auto io = mesh_tools_build::add_mesh_io(b.scope("path/to/mesh_io"), common);

#include <filesystem>
#include <memory>
#include <string>

namespace mesh_tools_build
{

struct MeshIoTargets
{
    std::shared_ptr<nob::Target> core;
    std::shared_ptr<nob::Target> zlib;
    std::shared_ptr<nob::Target> exodus;
    std::shared_ptr<nob::Target> test;
    std::shared_ptr<nob::Target> python;
};

struct MeshIoOptions
{
    bool with_tests = true;
    bool with_python = true;
    bool with_exodus = true;
};

inline MeshIoTargets add_mesh_io(nob::Scope s, std::shared_ptr<nob::Target> common, MeshIoOptions opts = {})
{
    nob::Build& b = s.build();
    const bool gcc_like = !b.toolchain().msvc_like();

    MeshIoTargets out;

    // zlib 1.3.1 installs no CMake package, CMake's FindZLIB finds it in the install dir.
    out.zlib = b.cmake(b.fetch("zlib", {.git = "https://github.com/madler/zlib", .ref = "v1.3.1"}),
                       {.targets = {"ZLIB::ZLIB"},
                        .package = "ZLIB",
                        .probe_variables = {"ZLIB_USE_STATIC_LIBS=ON"},
                        .build_type = "Release"});

    out.core = s.static_lib("mesh_io_core", "src/core");
    out.core->link(out.zlib).link(common);

    if (opts.with_exodus)
    {
        // Exodus II (Sandia SEACAS): C library built on top of system NetCDF.
        out.exodus = b.cmake(b.fetch("seacas", {.git = "https://github.com/sandialabs/seacas", .ref = "v2026-08-11"}),
                             {.targets = {"SEACASExodus::all_libs"},
                              .options = {"Seacas_ENABLE_SEACASExodus=ON", "Seacas_ENABLE_SEACASExodus_for=OFF",
                                          "Seacas_ENABLE_SEACASExoIIv2for32=OFF", "Seacas_ENABLE_Fortran=OFF",
                                          "Seacas_SKIP_FORTRANCINTERFACE_VERIFY_TEST=ON", "Seacas_ENABLE_TESTS=OFF",
                                          "SEACASExodus_ENABLE_SHARED=OFF", "TPL_ENABLE_Netcdf=ON",
                                          "TPL_ENABLE_MPI=OFF", "TPL_ENABLE_X11=OFF", "TPL_ENABLE_Matio=OFF",
                                          "TPL_ENABLE_CGNS=OFF", "TPL_ENABLE_HDF5=OFF", "TPL_ENABLE_Pnetcdf=OFF"},
                              .package = "SEACASExodus",
                              .build_type = "Release"});
        out.core->link(out.exodus);
    }

    const bool build_tests = b.flag("tests", opts.with_tests, "build mesh_io C++ tests");
    if (build_tests && std::filesystem::is_directory(s.path("src/test")))
    {
        out.test = s.executable("mesh_io_test", "src/test");
        out.test->link(out.core);
    }

    // Python extension module (nanobind).
    // Pass --python=/path/to/python to target a specific interpreter / venv, or --no-python to skip.
    const bool build_python = b.flag("python-module", opts.with_python, "build the mesh_io Python extension");
    const std::string py_exe =
        b.option("python", nob::target_windows ? "python" : "python3", "Python executable for the mesh_io extension");
    if (build_python)
    {
        auto python = nob::run_capture({py_exe, "-c",
                                        "import sys, sysconfig, pathlib\n"
                                        "print(sysconfig.get_paths()['include'])\n"
                                        "print(sysconfig.get_config_var('EXT_SUFFIX') or '.so')\n"
                                        "print(str(pathlib.Path(sys.base_prefix) / 'libs'))\n"
                                        "print(f'python{sys.version_info.major}{sys.version_info.minor}')\n"});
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
                auto nanobind_src = b.fetch(
                    "nanobind", {.git = "https://github.com/wjakob/nanobind", .ref = "v2.5.0", .submodules = true});
                auto nanobind = b.static_lib("nanobind");
                // Same files as nanobind's CMake build (nb_combined.cpp is outdated).
                nanobind->add_sources(*nanobind_src / "src", {.recursive = false, .exclude = {"nb_combined.cpp"}});
                nanobind->system_include_dir(*nanobind_src / "include")
                    .system_include_dir(*nanobind_src / "ext/robin_map/include")
                    .system_include_dir(lines.at(0));
                nanobind->flags.opt = nob::Opt::Os; // like nanobind's own build, it's big
                nanobind->flags.warnings = nob::Warnings::Off;
                if (gcc_like)
                {
                    nanobind->flags.compile_flags = {"-fvisibility=hidden", "-fno-strict-aliasing"};
                }
                else
                {
                    nanobind->flags.compile_flags = {"/bigobj"};
                }

                auto module = s.shared_lib("mesh_io", "src/python");
                module->output_name = "mesh_io" + lines.at(1);
                if (gcc_like)
                {
                    module->flags.compile_flags = {"-fvisibility=hidden"};
                    if (nob::target_apple)
                    {
                        module->flags.link_flags = {"-undefined", "dynamic_lookup"};
                    }
                    else if (nob::target_windows)
                    {
                        if (lines.size() >= 4 && !lines[2].empty() && !lines[3].empty())
                        {
                            module->flags.link_flags = {"-L" + lines[2]};
                            module->link_lib(lines[3]);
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
                    if (lines.size() >= 4 && !lines[2].empty() && !lines[3].empty())
                    {
                        module->flags.link_flags = {"/LIBPATH:" + lines[2]};
                        module->link_lib(lines[3]);
                    }
                }
                module->link(nanobind).link(out.core);
                out.python = module;
            }
        }
    }

    return out;
}

} // namespace mesh_tools_build
