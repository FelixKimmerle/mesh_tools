#pragma once
// Matrix-free access to a discretised boundary integral operator: any block of
// entries (rows = test dofs, cols = trial dofs) or the full dense matrix. This is the
// interface between the template world (forms, cells, kernels) and everything above it
// (dense solvers, ACA / H-matrices, Python): it is not a template on the form.
#include <mesh_bem/assembly/quad_options.hpp>
#include <mesh_bem/linalg/dense.hpp>
#include <mesh_bem/space/space.hpp>

#include <memory>
#include <span>

namespace mesh_tools::bem
{

// a pair of slots (cells of the test / trial space), the unit of Galerkin integration
struct SlotPair
{
    int test = 0, trial = 0;
};

// Local matrices of many pairs per call hold this many entries per pair (4 x 4 at most).
constexpr int local_matrix_capacity = 16;

template <class T> class Evaluator
{
  public:
    virtual ~Evaluator() = default;
    virtual int rows() const = 0;
    virtual int cols() const = 0;
    // out: column-major |I| x |J|
    virtual void block(std::span<const int> I, std::span<const int> J, T* out) const = 0;
    // full matrix, parallel over test cells
    virtual Matrix<T> dense() const = 0;
    // the local matrix of one pair of cells (slots of the test / trial space), row major
    // test_space().nlocal(test_slot) x trial_space().nlocal(trial_slot): the unit of work
    // that every assembly strategy distributes
    virtual void local_matrix(int test_slot, int trial_slot, T* out) const = 0;
    // The local matrices of many pairs: pair k at out + local_matrix_capacity * k (layout as
    // local_matrix). Parallel inside (call it from serial code). Implementations that offload
    // to a GPU (offloads() true) integrate the separated pairs there and the touching pairs
    // on the CPU at the same time; callers then gather pairs in large batches.
    virtual void local_matrices(std::span<const SlotPair> pairs, T* out) const
    {
        const std::ptrdiff_t n = std::ptrdiff_t(pairs.size());
#pragma omp parallel for schedule(dynamic, 64)
        for (std::ptrdiff_t k = 0; k < n; ++k)
        {
            local_matrix(pairs[k].test, pairs[k].trial, out + local_matrix_capacity * k);
        }
    }
    // whether local_matrices() uses a GPU (assembly loops then switch to batches)
    virtual bool offloads() const
    {
        return false;
    }
    // exponential decay rate of the kernel, |G(r)| ~ exp(-decay_rate r) (Im k for Helmholtz
    // kernels with complex wave number, 0 otherwise): blocks of far apart clusters whose
    // kernel has decayed below the tolerance are exactly zero for the H-matrix
    virtual double decay_rate() const
    {
        return 0.0;
    }
    virtual const Space& test_space() const = 0;
    virtual const Space& trial_space() const = 0;
};

template <class T> using EvaluatorPtr = std::shared_ptr<const Evaluator<T>>;

// What to discretise. `k` is the wave number for Helmholtz / Maxwell kernels
// (-Laplace u - k^2 u = 0, Im k >= 0); for eddy currents k^2 = -i omega mu sigma.
enum class KernelKind
{
    Laplace,
    Helmholtz
};
enum class OperatorKind
{
    SingleLayer,
    DoubleLayer,
    AdjointDoubleLayer,
    Hypersingular,
    MaxwellEFIE,      // sum G (k^2 phi.psi - div phi div psi)        on RWG x RWG
    MaxwellMFIE,      // sum grad_x G . (psi(y) x phi(x))             on RWG x RWG
    VectorSingleLayer // G phi . psi on RWG x RWG (Laplace or Helmholtz)
};

struct OperatorSpec
{
    OperatorKind op = OperatorKind::SingleLayer;
    KernelKind kernel = KernelKind::Laplace;
    cplx k = 0;
    QuadOptions quad{};
};

std::string to_string(OperatorKind k);
OperatorKind operator_kind_from_string(const std::string& s);

// Laplace operators are real; complex() wraps them for mixed systems.
EvaluatorPtr<double> make_real_operator(const OperatorSpec& spec, SpacePtr test, SpacePtr trial);
EvaluatorPtr<cplx> make_complex_operator(const OperatorSpec& spec, SpacePtr test, SpacePtr trial);
EvaluatorPtr<cplx> complexify(EvaluatorPtr<double> e);

// sparse mass matrix <phi_i, psi_j> as triplets (P0/P1 scalar product, RWG.RWG,
// or the "rotated" pairing <phi, psi x n> for RWG x RWG when `twisted`)
struct Triplets
{
    int rows = 0, cols = 0;
    std::vector<int> r, c;
    std::vector<double> v;
};
Triplets mass_matrix(const Space& test, const Space& trial, bool twisted = false);

} // namespace mesh_tools::bem
