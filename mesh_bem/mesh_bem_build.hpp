#pragma once

// Reusable nobcpp build definition for mesh_bem (library, CLI, tests, benchmarks, examples,
// Python module). Include after "nobcpp.hpp", "mesh_io_build.hpp" and "mesh_proc_build.hpp":
//   auto bem = mesh_tools_build::add_mesh_bem(b.scope("path/to/mesh_bem"), io, proc);
//
// Options (./nobcpp help):
//   --gpu=auto|hip|cuda|off   near-field offload; auto: HIP if ROCm is found, else CUDA if
//                             nvcc is found, else off (so no GPU toolkit is ever required)
//   --gpu-arch=               gfx1201, gfx1100, ... (HIP, default: the GPU in this machine, an
//                             error if there is none) or 61, 86, ... (CUDA, default: the GPU in this
//                             machine, without one nvcc's own default)
//   --cuda-host-cxx=          host compiler for nvcc (default: $CUDAHOSTCXX, conda's g++ next to nvcc)
//   --no-openmp               serial assembly / H-matrix
//   --blas=openblas|mkl       Eigen forwards dense GEMM / LU / QR / SVD to it

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace mesh_tools_build
{

struct MeshBemTargets
{
    std::shared_ptr<nob::Target> core;
    std::shared_ptr<nob::Target> gpu; // null without a GPU backend
    std::shared_ptr<nob::Target> cli;
    std::shared_ptr<nob::Target> test;
    std::shared_ptr<nob::Target> python;
    std::string gpu_backend; // "hip", "cuda" or "off"
};

struct MeshBemOptions
{
    bool with_tests = true;    // mesh_bem_test, mesh_bem_bench, mesh_bem_scaling_study
    bool with_examples = true; // mesh_bem_example_NN_name
    bool with_python = true;   // needs mesh_io's Python module (the same nanobind)
};

namespace detail
{

inline std::string getenv_str(const char* name)
{
    const char* v = std::getenv(name);
    return v ? v : "";
}

// Architecture of the first AMD GPU in this machine ("gfx1201"; the one gpu.hpp uses), or "" if
// ROCm finds none. The tools print one line per GPU.
inline std::string detect_hip_arch(const std::filesystem::path& rocm)
{
    for (const char* tool :
         {"lib/llvm/bin/amdgpu-arch", "bin/amdgpu-arch", "lib/llvm/bin/offload-arch", "bin/offload-arch"})
    {
        if (!std::filesystem::exists(rocm / tool))
        {
            continue;
        }
        for (const std::string& line : nob::split(nob::run_capture({(rocm / tool).string()}).output, '\n'))
        {
            if (line.starts_with("gfx"))
            {
                return line.substr(0, line.find_last_not_of(" \t\r") + 1);
            }
        }
    }
    return "";
}

// Oldest architecture of the NVIDIA GPUs in this machine ("61" for compute capability 6.1), or ""
// if there is none. The oldest: newer GPUs run its code too (the driver compiles the embedded PTX
// at the first start), older ones than the target can't.
inline std::string detect_cuda_arch()
{
    const nob::ProcessResult r = nob::run_capture({"nvidia-smi", "--query-gpu=compute_cap", "--format=csv,noheader"});
    int oldest = 0;
    if (r.exit_code == 0)
    {
        for (const std::string& line : nob::split(r.output, '\n'))
        {
            int major = 0, minor = 0;
            if (std::sscanf(line.c_str(), "%d.%d", &major, &minor) == 2 && major > 0 &&
                (oldest == 0 || major * 10 + minor < oldest))
            {
                oldest = major * 10 + minor;
            }
        }
    }
    return oldest ? std::to_string(oldest) : "";
}

// Adds the .cu language (HIP or CUDA) and returns the static library of the device code, or
// null when `gpu` resolves to off. src/gpu/*.cu is one source for both vendors
// (src/gpu/gpu_compat.hpp); it sees only mesh_bem/gpu/gpu.hpp (plain C++17), so nvcc's host
// compiler may be older than the one building the rest.
inline std::shared_ptr<nob::Target> add_bem_gpu(nob::Scope s, std::string& gpu)
{
    namespace fs = std::filesystem;
    nob::Build& b = s.build();
    std::string arch =
        b.option("gpu-arch", "", "mesh_bem GPU architecture: gfx1201, gfx1100, ... (hip) or 61, 86, ... (cuda)");
    const std::string host_cxx =
        b.option("cuda-host-cxx", "", "host compiler for nvcc (default: $CUDAHOSTCXX, conda's g++ next to nvcc)");

    const fs::path rocm = !getenv_str("ROCM_PATH").empty() ? fs::path(getenv_str("ROCM_PATH")) : fs::path("/opt/rocm");
    const fs::path hipcc = rocm / "bin/hipcc";
    fs::path nvcc;
    for (const std::string& root :
         {getenv_str("CUDA_PATH"), getenv_str("CUDA_HOME"), std::string("/opt/cuda"), std::string("/usr/local/cuda")})
    {
        if (!root.empty() && fs::exists(fs::path(root) / "bin/nvcc"))
        {
            nvcc = fs::path(root) / "bin/nvcc";
            break;
        }
    }
    if (nvcc.empty() && !nob::target_windows && nob::run_capture({"nvcc", "--version"}).exit_code == 0)
    {
        nvcc = nob::split(nob::run_capture({"sh", "-c", "command -v nvcc"}).output, '\n').at(0);
    }

    if (gpu == "auto")
    {
        gpu = fs::exists(hipcc) ? "hip" : (!nvcc.empty() ? "cuda" : "off");
    }
    if (gpu != "hip" && gpu != "cuda" && gpu != "off")
    {
        nob::warn_once("unknown --gpu=" + gpu + " (auto, hip, cuda, off): building mesh_bem without GPU support");
        gpu = "off";
    }
    if (gpu == "cuda" && nvcc.empty())
    {
        nob::warn_once("--gpu=cuda: nvcc not found (set CUDA_PATH or PATH): building mesh_bem without GPU support");
        gpu = "off";
    }
    if (gpu == "off")
    {
        return nullptr;
    }

    const std::string src_include = "-I" + fs::absolute(s.path("src")).generic_string();
    auto lib = s.static_lib("mesh_bem_gpu");
    if (gpu == "hip")
    {
        if (arch.empty())
        {
            arch = detect_hip_arch(rocm);
        }
        if (arch.empty())
        {
            // no default: kernels for another chip build fine and only fail at run time
            nob::console().error("mesh_bem: ROCm found at '" + rocm.string() +
                                 "' but no AMD GPU: name the target with --gpu-arch=gfx1201 (gfx1100, ...), or build "
                                 "with --gpu=cuda or --gpu=off");
            std::exit(1);
        }
        b.add_language({.extensions = {".cu"},
                        .compiler = {hipcc.string()},
                        .flags = {"-x", "hip", "--offload-arch=" + arch, "--rocm-path=" + rocm.string(), "-std=c++20",
                                  "-O3", src_include, "-Wno-unused-result"},
                        .inherit_flags = false});
        lib->public_flags.link_flags.insert(lib->public_flags.link_flags.end(),
                                            {"-L" + (rocm / "lib").string(), "-Wl,-rpath," + (rocm / "lib").string()});
        lib->link_lib("amdhip64");
    }
    else
    {
        if (arch.empty())
        {
            arch = detect_cuda_arch();
        }
        const fs::path cuda_root = nvcc.parent_path().parent_path();
        // -ccbin goes into the flags: nobcpp recognises nvcc by the last word of the compiler
        // command (to pass -Xcompiler=-fPIC instead of -fPIC)
        std::vector<std::string> flags = {"-x", "cu", "-std=c++20", "-O3", src_include, "-Wno-deprecated-gpu-targets"};
        if (!arch.empty())
        {
            flags.push_back("-arch=sm_" + arch);
        }
        std::string ccbin = !host_cxx.empty() ? host_cxx : getenv_str("CUDAHOSTCXX");
        if (ccbin.empty() && fs::exists(nvcc.parent_path() / "x86_64-conda-linux-gnu-g++"))
        {
            ccbin = (nvcc.parent_path() / "x86_64-conda-linux-gnu-g++").string();
        }
        if (!ccbin.empty())
        {
            flags.insert(flags.end(), {"-ccbin", ccbin});
        }
        b.add_language({.extensions = {".cu"}, .compiler = {nvcc.string()}, .flags = flags, .inherit_flags = false});
        // static runtime: the binaries need only the driver (libcuda) at run time
        for (const fs::path& dir : {cuda_root / "lib64", cuda_root / "lib", cuda_root / "targets/x86_64-linux/lib"})
        {
            if (fs::exists(dir / "libcudart_static.a"))
            {
                lib->public_flags.link_flags.push_back("-L" + dir.string());
                break;
            }
        }
        lib->link_lib("cudart_static").link_lib("dl").link_lib("rt").link_lib("pthread");
    }
    lib->add_sources(std::filesystem::path("src/gpu"));
    return lib;
}

} // namespace detail

inline MeshBemTargets add_mesh_bem(nob::Scope s, const MeshIoTargets& io, const MeshProcTargets& proc,
                                   MeshBemOptions opts = {})
{
    namespace fs = std::filesystem;
    nob::Build& b = s.build();
    const bool gcc_like = !b.toolchain().msvc_like();
    const bool target_win = nob::target_windows || !gcc_like;

    // OpenMP: GCC / Clang, and natively on Windows (clang-cl / cl with the LLVM OpenMP runtime of Visual
    // Studio, libomp140); not in the Linux cross build for Windows (its sysroot has no OpenMP runtime)
    const bool clang_cl = b.toolchain().family == nob::Family::ClangCl;
    const bool openmp =
        b.flag("openmp", gcc_like || nob::target_windows, "mesh_bem: parallel assembly / H-matrix with OpenMP");
    const std::string blas =
        b.option("blas", "", "mesh_bem: BLAS/LAPACK behind Eigen's dense kernels: openblas, mkl (default: Eigen)");
    std::string gpu = b.option("gpu", target_win ? "off" : "auto", "mesh_bem GPU offload: auto, hip, cuda, off",
                               /*affects_build_dir=*/true);

    MeshBemTargets out;

    // the library's own warning level; designated initialisers that leave members at their
    // defaults are the intended style
    auto style = [&](const std::shared_ptr<nob::Target>& t) {
        t->flags.warnings = nob::Warnings::Extra;
        if (gcc_like)
        {
            t->flags.compile_flags.push_back("-Wno-missing-field-initializers");
        }
    };
    auto exe = [&](const std::string& name, const fs::path& dir) {
        auto t = s.executable(name, dir);
        if (target_win && !nob::target_windows)
        {
            t->output_name = name + ".exe";
        }
        style(t);
        t->link(out.core);
        return t;
    };

    // One static library; every explicit template instantiation has its own translation unit
    // (src/mesh_bem/assembly/inst_*.cpp), so a change to one kernel only recompiles the units
    // that instantiate it. Eigen is included only by src/mesh_bem/linalg/*.cpp.
    out.core = s.static_lib("mesh_bem_core", "src/mesh_bem");
    out.core->include_dir("src", /*public=*/true);
    out.core->link(proc.core).link(io.core).link(proc.eigen);
    style(out.core);
    if (blas == "openblas")
    {
        out.core->link(b.pkg_config("openblas")).link(b.pkg_config("lapacke"));
        out.core->define("EIGEN_USE_BLAS");
        out.core->define("EIGEN_USE_LAPACKE");
    }
    else if (blas == "mkl")
    {
        out.core->link(b.pkg_config("mkl-dynamic-lp64-gomp"));
        out.core->define("EIGEN_USE_MKL_ALL");
    }
    else if (!blas.empty())
    {
        nob::warn_once("unknown --blas=" + blas + " (openblas, mkl): using Eigen's own kernels");
    }
    if (openmp && gcc_like)
    {
        out.core->public_flags.compile_flags.push_back("-fopenmp");
        out.core->public_flags.link_flags.push_back("-fopenmp");
    }
    else if (openmp && clang_cl)
    {
        // clang-cl compiles OpenMP with /openmp but does not link its runtime: LLVM's libomp, next to
        // the clang-cl in use (Visual Studio ships it: Tools/Llvm/x64/lib/libomp.lib, bin/libomp.dll)
        fs::path libomp;
        for (const std::string& line : nob::split(nob::run_capture({"clang-cl", "--version"}).output, '\n'))
        {
            if (line.rfind("InstalledDir:", 0) == 0)
            {
                std::string dir = line.substr(13);
                dir.erase(0, dir.find_first_not_of(" \t"));
                dir.erase(dir.find_last_not_of(" \t\r") + 1);
                libomp = fs::path(dir).parent_path() / "lib" / "libomp.lib";
            }
        }
        if (!libomp.empty() && fs::exists(libomp))
        {
            out.core->public_flags.compile_flags.push_back("/openmp");
            out.core->public_flags.link_flags.push_back(libomp.string());
        }
        else
        {
            nob::warn_once("mesh_bem: no libomp.lib next to clang-cl: serial assembly (no OpenMP)");
        }
    }
    else if (openmp)
    {
        // cl: the object files name the runtime (libomp.lib -> libomp140.x86_64.dll) for the linker
        out.core->public_flags.compile_flags.push_back("/openmp:llvm");
    }
    // the hot loops are templates: unrolling pays off there
    if (gcc_like && b.profile_active("release"))
    {
        out.core->flags.compile_flags.push_back("-funroll-loops");
    }

    out.gpu = detail::add_bem_gpu(s, gpu);
    out.gpu_backend = gpu;
    if (out.gpu)
    {
        out.core->define("MESH_BEM_GPU=1");
        out.core->link(out.gpu);
    }

    out.cli = exe("mesh_bem", "src/cli");

    if (opts.with_tests)
    {
        out.test = exe("mesh_bem_test", "src/test");
        exe("mesh_bem_bench", "src/bench");
        exe("mesh_bem_scaling_study", "src/scaling_study");
    }

    // examples/NN_name/main.cpp -> mesh_bem_example_NN_name
    if (opts.with_examples)
    {
        std::vector<fs::path> dirs;
        for (const auto& e : fs::directory_iterator(s.path("examples")))
        {
            if (e.is_directory() && fs::exists(e.path() / "main.cpp"))
            {
                dirs.push_back(e.path());
            }
        }
        std::sort(dirs.begin(), dirs.end());
        for (const auto& dir : dirs)
        {
            exe("mesh_bem_example_" + dir.filename().string(), fs::path("examples") / dir.filename());
        }
    }

    // Python: the package mesh_bem (src/python/mesh_bem/*.py, copied) with the extension module
    // mesh_bem._core, both into python_output_dir() next to mesh_io and mesh_proc, so
    // PYTHONPATH=build/nob/<profile>/python imports all of them. Built with mesh_io's nanobind, so
    // mesh_io.Mesh is shared between the modules.
    if (opts.with_python && io.py.nanobind)
    {
        out.python = add_python_module(s, io.py, "mesh_bem_python", "mesh_bem/_core", "src/python");
        out.python->link(out.core);
        // the package with its subpackages (mesh_bem.drivers)
        std::vector<fs::path> py_files;
        const fs::path package = s.path("src/python/mesh_bem");
        for (const auto& e : fs::recursive_directory_iterator(package))
        {
            if (e.is_regular_file() && e.path().extension() == ".py")
            {
                py_files.push_back(fs::relative(e.path(), package));
            }
        }
        std::sort(py_files.begin(), py_files.end());
        for (const auto& f : py_files)
        {
            out.python->add_copy(fs::path("src/python/mesh_bem") / f, python_output_dir(b) / "mesh_bem" / f);
        }
        out.python->add_copy("src/python/mesh_bem/py.typed", python_output_dir(b) / "mesh_bem" / "py.typed");
    }
    return out;
}

} // namespace mesh_tools_build
