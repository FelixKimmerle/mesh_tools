#pragma once
// GPU offload of regular Galerkin cell pairs (3D Laplace / Helmholtz / Maxwell forms).
//
// This header is the whole interface between mesh_bem and the device code: it is plain C++
// (no mesh_bem, CUDA or HIP headers, C++17), so it is compiled both by the host compiler
// (core library) and by hipcc / nvcc (src/gpu/pair_engine.cu). One source file serves AMD
// (HIP, e.g. RX 9070 XT, gfx1201) and NVIDIA (CUDA, e.g. GTX 1080 Ti, sm_61), see
// src/gpu/gpu_compat.hpp.
//
// Division of work (see FormEvaluator::local_matrices):
//   - the CPU builds per-cell quadrature tables with the same rules and basis functions the
//     CPU integrator uses (far / mid / near order), so CPU and GPU results agree to round-off;
//   - the GPU integrates all pairs, one thread per pair: separated pairs with the tensor
//     rules from the tables, touching pairs with the Sauter–Schwab rules (geometry and basis
//     functions of a triangle are affine in the reference coordinates, the CPU sends their
//     coefficients);
//   - the CPU lists the pairs and scatters the local matrices into the matrix.
//
// Without a GPU backend (build option --gpu=off) or without a usable device, available()
// is false and everything runs on the CPU. MESH_BEM_GPU=0 in the environment, or
// set_enabled(false), switch the offload off at run time.
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace mesh_tools::bem::gpu
{

// a device is present and the offload is enabled (MESH_BEM_GPU / set_enabled)
bool enabled();
void set_enabled(bool on);
// a device is present (independent of set_enabled)
bool available();
// "HIP: AMD Radeon RX 9070 XT (gfx1201)", "CUDA: NVIDIA GeForce GTX 1080 Ti (sm_61)" or why not
std::string device_info();
// the backend compiled in: "hip", "cuda" or "off"
const char* backend();

// Minimum number of regular pairs in a batch for the GPU to be used (smaller batches cost
// more in launch and transfer latency than they save). MESH_BEM_GPU_MIN_PAIRS overrides.
std::size_t min_pairs();

// Quadrature tables of one space: for every slot (cell of the space) and every rule (0 far,
// 1 mid, 2 near) the points [offset[s], offset[s+1]) with, per point, `stride()` doubles:
//     x[3] n[3] w  val[nlocal] vec[3 nlocal] div[nlocal]
// (w = rule weight times surface element; basis values as in BasisAt).
struct SpaceTable
{
    int num_slots = 0;
    int nlocal = 0;
    std::vector<double> center;   // 3 per slot
    std::vector<double> diameter; // 1 per slot
    std::vector<int> offset[3];
    std::vector<double> points[3];
    int stride() const
    {
        return 7 + 5 * nlocal;
    }
    // For touching pairs, per slot `cell_stride()` doubles: the triangle x(xi) = v0 + xi_0 t0 +
    // xi_1 t1 as v0[3] t0[3] t1[3] n[3] J, then per local function the affine coefficients
    // f(xi) = A + xi_0 B + xi_1 C of val (A B C), vec (A[3] B[3] C[3]) and the constant div;
    // and the 3 global node numbers per slot (equal numbers: shared vertices).
    std::vector<double> cells;
    std::vector<int> nodes;
    int cell_stride() const
    {
        return 13 + 13 * nlocal;
    }
};

enum class Form : int
{
    SL,
    DL,
    ADL,
    HS,
    EFIE,
    MFIE,
    VSL
}; // same order as mesh_tools::bem::FormKind

struct OperatorDesc
{
    Form form = Form::SL;
    bool helmholtz = false; // G = exp(i k r) / (4 pi r), else 1 / (4 pi r)
    double k_re = 0, k_im = 0;
    // Evaluate kernel and form in single precision for pairs of the far rule (accumulated in
    // double). Off by default; MESH_BEM_GPU_FP32_FAR=1 switches it on.
    bool fp32_far = false;
    // Sauter–Schwab rules for triangles sharing a vertex, an edge, all vertices: 5 doubles per
    // point (x0 x1 y0 y1 w). Empty: touching pairs are not offloaded.
    std::vector<double> singular_rules[3];
};

// Device resident tables and buffers for one operator (one test / trial space pair).
// Not thread safe: one batch at a time.
class PairEngine
{
  public:
    // nullptr if the combination is not supported on the GPU (e.g. mixed cell types)
    static std::unique_ptr<PairEngine> create(const OperatorDesc& desc, const SpaceTable& test,
                                              const SpaceTable& trial);
    virtual ~PairEngine() = default;

    // scalars (doubles) per pair in the results: nlocal_test * nlocal_trial, times 2 if complex
    virtual int result_stride() const = 0;

    // Start computing the local matrices of count[0] + ... + count[3] pairs, given as slot
    // numbers and sorted by kind: count[0] far, count[1] mid, count[2] near pairs (separated),
    // then count[3] touching pairs. Returns at once; the inputs are copied before returning.
    virtual void submit(const int* test_slots, const int* trial_slots, const std::size_t count[4]) = 0;
    // whether touching pairs can be submitted (OperatorDesc::singular_rules given)
    virtual bool singular() const = 0;
    // Wait for the batch; the results (row-major local matrices, complex as re/im pairs) stay
    // valid until the next submit.
    virtual const double* wait() = 0;
};

} // namespace mesh_tools::bem::gpu
