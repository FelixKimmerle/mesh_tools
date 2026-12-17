// Python bindings of the building blocks a formulation is composed from: operators as
// composable handles (the matrices stay in C++), compression choice, sparse couplings,
// cohomology fields, solvers, coil potentials and line functionals. The Python package adds
// the operator arithmetic (+, -, *, @, .T) on top of these functions (mesh_bem/__init__.py).
//
//   surf = mesh_bem.Surface(mesh)
//   rwg, p1 = surf.RWG(), surf.P1()
//   A = mesh_bem.assemble("vector_single_layer", rwg, rwg, k=0, compression=mesh_bem.HMatrix(eps=1e-6))
//   T = mesh_bem.gradient_matrix(p1, rwg)          # an Operator (sparse, in C++)
//   S = T.T @ A @ T                                # an Operator, nothing assembled again
//   x, info = mesh_bem.gmres(S, b, M=mesh_bem.preconditioner(S, "ilu"))
#include "docs.hpp"
#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/assembly/fast_potential.hpp>
#include <mesh_bem/assembly/potential.hpp>
#include <mesh_bem/linalg/gmres.hpp>
#include <mesh_bem/reference/analytic.hpp>
#include <mesh_bem/transmission/problem.hpp>

#include <nb_numpy.hpp>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/complex.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <chrono>
#include <format>
#include <numbers>
#include <optional>

namespace nb = nanobind;
using namespace mesh_tools::bem;
using mesh_tools::python::to_numpy;
using namespace nb::literals;

namespace
{

using CArray1 = nb::ndarray<const cplx, nb::ndim<1>, nb::c_contig, nb::device::cpu>;
using RArray2 = nb::ndarray<const double, nb::ndim<2>, nb::c_contig, nb::device::cpu>;

// a composable linear operator (matrices, H-matrices, sparse maps, sums, products, blocks)
struct Operator
{
    OpPtr<cplx> op;
    std::shared_ptr<const HMatrix<cplx>> hmatrix; // set if assembled as an H-matrix (statistics)
};

Operator wrap(OpPtr<cplx> op)
{
    return Operator{std::move(op)};
}

std::vector<cplx> to_vector(const CArray1& a)
{
    return std::vector<cplx>(a.data(), a.data() + a.shape(0));
}

std::vector<Vec3> points_from(const RArray2& p)
{
    MESH_BEM_CHECK(p.shape(1) == 3, "points must have shape (n, 3)");
    std::vector<Vec3> out(p.shape(0));
    for (size_t i = 0; i < p.shape(0); ++i)
    {
        out[i] = vec3(p(i, 0), p(i, 1), p(i, 2));
    }
    return out;
}

nb::ndarray<nb::numpy, cplx> dense_numpy(Matrix<cplx> M)
{
    auto* data = new std::vector<cplx>(std::move(M.data));
    nb::capsule owner(data, [](void* p) noexcept { delete static_cast<std::vector<cplx>*>(p); });
    size_t shape[2] = {size_t(M.rows), size_t(M.cols)};
    int64_t strides[2] = {1, int64_t(M.rows)}; // column-major
    return nb::ndarray<nb::numpy, cplx>(data->data(), 2, shape, owner, strides);
}

// a field function (C++) as a Python callable f(points: (n, 3)) -> (n, 3) complex
nb::object field_callable(FieldFn fn)
{
    return nb::cpp_function([fn = std::move(fn)](RArray2 pts) {
        const auto x = points_from(pts);
        std::vector<cplx> out(3 * x.size());
        for (size_t i = 0; i < x.size(); ++i)
        {
            const CVec3 v = fn(x[i]);
            out[3 * i] = v[0], out[3 * i + 1] = v[1], out[3 * i + 2] = v[2];
        }
        return to_numpy(std::move(out), {x.size(), 3});
    });
}

FieldPotential field_potential_from(const std::string& s)
{
    if (s == "single_layer")
    {
        return FieldPotential::SingleLayer;
    }
    if (s == "double_layer")
    {
        return FieldPotential::DoubleLayer;
    }
    if (s == "vector_single_layer")
    {
        return FieldPotential::VectorSingleLayer;
    }
    if (s == "curl_vector_single_layer")
    {
        return FieldPotential::CurlVectorSingleLayer;
    }
    if (s == "gradient_single_layer")
    {
        return FieldPotential::GradientSingleLayer;
    }
    if (s == "normal_single_layer")
    {
        return FieldPotential::NormalSingleLayer;
    }
    throw Error("unknown potential '" + s + "' (single_layer, double_layer, vector_single_layer, "
                "curl_vector_single_layer, gradient_single_layer, normal_single_layer)");
}

nb::ndarray<nb::numpy, cplx> cvec3_numpy(const std::vector<CVec3>& v)
{
    std::vector<cplx> flat(3 * v.size());
    for (size_t i = 0; i < v.size(); ++i)
    {
        flat[3 * i] = v[i][0], flat[3 * i + 1] = v[i][1], flat[3 * i + 2] = v[i][2];
    }
    return to_numpy(std::move(flat), {v.size(), 3});
}

struct GmresInfo
{
    int iterations = 0;
    double residual = 0;
    bool converged = false;
    double seconds = 0;
    std::vector<double> history;
};

} // namespace

namespace
{
// Python field functions as batch functions: f(points (n, 3)) -> (n,) or (n, 3) complex
nb::ndarray<nb::numpy, double> points_array(std::span<const Vec3> x)
{
    std::vector<double> flat(3 * x.size());
    for (size_t i = 0; i < x.size(); ++i)
    {
        flat[3 * i] = x[i][0], flat[3 * i + 1] = x[i][1], flat[3 * i + 2] = x[i][2];
    }
    return to_numpy(std::move(flat), {x.size(), 3});
}

ScalarBatchFn python_scalar_batch(nb::callable f)
{
    return [f](std::span<const Vec3> x, std::span<cplx> values) {
        nb::module_ np = nb::module_::import_("numpy");
        auto a = nb::cast<nb::ndarray<cplx, nb::c_contig, nb::device::cpu>>(
            np.attr("ascontiguousarray")(f(points_array(x)), "dtype"_a = np.attr("complex128")).attr("ravel")());
        MESH_BEM_CHECK(a.shape(0) == x.size(), "scalar field function must return n values");
        std::copy(a.data(), a.data() + x.size(), values.begin());
    };
}

BatchFieldFn python_vector_batch(nb::callable f)
{
    return [f](std::span<const Vec3> x, std::span<CVec3> values) {
        nb::module_ np = nb::module_::import_("numpy");
        auto a = nb::cast<nb::ndarray<cplx, nb::c_contig, nb::device::cpu>>(
            np.attr("ascontiguousarray")(f(points_array(x)), "dtype"_a = np.attr("complex128")));
        MESH_BEM_CHECK(a.ndim() == 2 && a.shape(0) == x.size() && a.shape(1) == 3,
                       "field function must return an array of shape (n, 3)");
        for (size_t i = 0; i < x.size(); ++i)
        {
            values[i] = CVec3{a.data()[3 * i], a.data()[3 * i + 1], a.data()[3 * i + 2]};
        }
    };
}
} // namespace

void bind_building_blocks(nb::module_& m)
{
    // --- compression ---
    nb::class_<Compression>(m, "Compression",
                            "How an assembled operator is stored: Dense() or HMatrix(...) (cluster tree, "
                            "eta-admissibility, ACA + QR/SVD recompression in the admissible blocks).")
        .def_prop_ro("kind", [](const Compression& c) {
            return std::string(c.kind == Compression::Kind::Dense ? "dense" : "hmatrix");
        })
        .def_prop_ro("eps", [](const Compression& c) { return c.hmatrix.eps; })
        .def_prop_ro("eta", [](const Compression& c) { return c.hmatrix.eta; })
        .def("__repr__", [](const Compression& c) {
            if (c.kind == Compression::Kind::Dense)
            {
                return std::string("Dense()");
            }
            return std::format("HMatrix(eps={:g}, eta={:g}, leaf_size={}, max_rank={}, aca_min_size={})", c.hmatrix.eps,
                               c.hmatrix.eta, c.hmatrix.leaf_size, c.hmatrix.max_rank, c.hmatrix.aca_min_size);
        });
    m.def(
        "Dense", [] { return Compression::dense(); }, "Store assembled operators as dense matrices (LU-friendly).");
    m.def(
        "HMatrix",
        [](double eps, double eta, int leaf_size, int max_rank, int aca_min_size, bool recompress) {
            HMatrixOptions o;
            o.eps = eps, o.eta = eta, o.leaf_size = leaf_size, o.max_rank = max_rank;
            o.aca_min_size = aca_min_size, o.recompress = recompress;
            return Compression::hmat(o);
        },
        "eps"_a = 1e-6, "eta"_a = 3.0, "leaf_size"_a = 32, "max_rank"_a = 400, "aca_min_size"_a = 32,
        "recompress"_a = true,
        "Store assembled operators as H-matrices: admissible blocks (min diam <= eta * dist) by ACA with "
        "accuracy eps (relative to the whole matrix), recompressed by QR + SVD; blocks smaller than "
        "aca_min_size are computed densely and then compressed.");

    // --- operators ---
    nb::class_<Operator>(m, "Operator",
                         "A linear operator held in C++: an assembled boundary integral operator (dense or "
                         "H-matrix), a sparse coupling, or a sum / product / block of them. Compose with "
                         "+, -, scalar *, @ and .T; apply to vectors with @. Nothing is copied or re-assembled "
                         "when composing.")
        .def_prop_ro("shape", [](const Operator& a) { return std::make_tuple(a.op->rows, a.op->cols); })
        .def_prop_ro("has_dense", [](const Operator& a) { return bool(a.op->dense); })
        .def_prop_ro("has_transpose", [](const Operator& a) { return bool(a.op->apply_transpose); })
        .def_prop_ro("has_near_field", [](const Operator& a) { return bool(a.op->near_field); })
        .def_prop_ro(
            "hmatrix_stats",
            [](const Operator& a) -> nb::object {
                if (!a.hmatrix)
                {
                    return nb::none();
                }
                const auto s = a.hmatrix->stats();
                nb::dict d;
                d["compression"] = s.compression;
                d["memory_mb"] = s.bytes / 1048576.0;
                d["max_rank"] = s.max_rank;
                return d;
            },
            "compression (stored / dense entries), memory_mb and max_rank if assembled as an H-matrix, else None")
        .def(
            "_apply",
            [](const Operator& a, CArray1 x) {
                MESH_BEM_CHECK(int(x.shape(0)) == a.op->cols, "Operator @ x: x has the wrong length");
                std::vector<cplx> y(a.op->rows);
                {
                    nb::gil_scoped_release release;
                    a.op->apply(x.data(), y.data());
                }
                return to_numpy(std::move(y), {size_t(a.op->rows)});
            },
            "x"_a, "y = A x for a contiguous complex vector")
        .def(
            "_apply_transpose",
            [](const Operator& a, CArray1 x) {
                MESH_BEM_CHECK(bool(a.op->apply_transpose), "this operator cannot apply its transpose");
                MESH_BEM_CHECK(int(x.shape(0)) == a.op->rows, "Operator.T @ x: x has the wrong length");
                std::vector<cplx> y(a.op->cols);
                {
                    nb::gil_scoped_release release;
                    a.op->apply_transpose(x.data(), y.data());
                }
                return to_numpy(std::move(y), {size_t(a.op->cols)});
            },
            "x"_a)
        .def(
            "dense",
            [](const Operator& a) {
                Matrix<cplx> M;
                {
                    nb::gil_scoped_release release;
                    M = to_dense(*a.op);
                }
                return dense_numpy(std::move(M));
            },
            "The full matrix as a NumPy array (from the structure if possible, else one matvec per column).")
        .def(
            "_near_field",
            [](const Operator& a) {
                MESH_BEM_CHECK(bool(a.op->near_field), "this operator has no near field");
                const auto e = a.op->near_field();
                return nb::make_tuple(to_numpy(e.value, {e.value.size()}), to_numpy(e.row, {e.row.size()}),
                                      to_numpy(e.col, {e.col.size()}), nb::make_tuple(e.rows, e.cols));
            },
            "(data, rows, cols, shape) of the near field (H-matrix dense blocks, sparse parts exactly)");

    m.def(
        "assemble",
        [](const std::string& op, SpacePtr test, SpacePtr trial, cplx k, const Compression& compression,
           int singular_order) {
            QuadOptions q;
            if (singular_order > 0)
            {
                q.singular = singular_order;
            }
            nb::gil_scoped_release release;
            const OperatorKind kind = operator_kind_from_string(op);
            if (compression.kind == Compression::Kind::HMatrix)
            {
                auto H = assemble_hmatrix(kind, test, trial, k, compression.hmatrix, q);
                return Operator{hmatrix_operator<cplx>(H), H};
            }
            return wrap(assemble(kind, test, trial, k, compression, q));
        },
        "operator"_a, "test"_a, "trial"_a, "k"_a = cplx(0.0), "compression"_a = Compression::hmat(),
        "singular_order"_a = 0,
        "Galerkin operator (test x trial) of a boundary integral operator as an Operator. k = 0: Laplace "
        "G = 1/(4 pi r); else Helmholtz G = exp(i k r)/(4 pi r), Im k >= 0 (a conductor: k = "
        "wavenumber_from_k2(-1j * omega * mu * sigma)). Operators: single_layer (V), double_layer (K), "
        "adjoint_double_layer (Kp), hypersingular (W), vector_single_layer, maxwell_efie, maxwell_mfie.");

    m.def(
        "_op_sum",
        [](const std::vector<std::pair<cplx, Operator>>& terms) {
            std::vector<std::pair<cplx, OpPtr<cplx>>> t;
            for (const auto& [a, A] : terms)
            {
                t.emplace_back(a, A.op);
            }
            return wrap(sum(std::move(t)));
        },
        "terms"_a);
    m.def(
        "_op_product", [](const Operator& a, const Operator& b) { return wrap(product(a.op, b.op)); }, "a"_a, "b"_a);
    m.def(
        "_op_transpose", [](const Operator& a) { return wrap(transpose(a.op)); }, "a"_a);
    m.def(
        "_op_block",
        [](const std::vector<std::vector<std::optional<Operator>>>& blocks) {
            std::vector<std::vector<OpPtr<cplx>>> b;
            for (const auto& row : blocks)
            {
                auto& r = b.emplace_back();
                for (const auto& x : row)
                {
                    r.push_back(x ? x->op : nullptr);
                }
            }
            return wrap(block_operator(std::move(b)));
        },
        "blocks"_a);
    m.def(
        "rank_one",
        [](CArray1 u, CArray1 v, bool diagonal_near_field) {
            auto r = rank_one(to_vector(u), to_vector(v));
            if (!diagonal_near_field)
            {
                return wrap(r);
            }
            // the diagonal u_i v_i as its near field (keeps a near-field preconditioner of a
            // stabilised singular operator regular)
            auto op = std::make_shared<LinearOperator<cplx>>(*r);
            op->near_field = [uu = to_vector(u), vv = to_vector(v)] {
                SparseEntries<cplx> e;
                e.rows = int(uu.size()), e.cols = int(vv.size());
                for (size_t i = 0; i < std::min(uu.size(), vv.size()); ++i)
                {
                    if (uu[i] * vv[i] != cplx(0))
                    {
                        e.add(int(i), int(i), uu[i] * vv[i]);
                    }
                }
                return e;
            };
            return wrap(op);
        },
        "u"_a, "v"_a, "diagonal_near_field"_a = false,
        "The rank-one operator u v^T (e.g. the mean-value stabilisation alpha alpha^T); diagonal_near_field: "
        "its diagonal counts as near field (for near-field preconditioners of stabilised operators).");
    m.def(
        "_op_dense",
        [](nb::ndarray<const cplx, nb::ndim<2>, nb::device::cpu> a, bool near_field) {
            auto M = std::make_shared<Matrix<cplx>>(int(a.shape(0)), int(a.shape(1)));
            for (size_t j = 0; j < a.shape(1); ++j)
            {
                for (size_t i = 0; i < a.shape(0); ++i)
                {
                    (*M)(int(i), int(j)) = a(i, j);
                }
            }
            auto op = std::make_shared<LinearOperator<cplx>>(*dense_operator<cplx>(M));
            if (near_field) // all nonzero entries (small dense couplings, e.g. handle rows / columns)
            {
                op->near_field = [M] { return dense_near_field(*M, 0.0); };
            }
            return wrap(op);
        },
        "a"_a, "near_field"_a = false);
    m.def(
        "_op_sparse",
        [](int rows, int cols, nb::ndarray<const int64_t, nb::ndim<1>, nb::c_contig> r,
           nb::ndarray<const int64_t, nb::ndim<1>, nb::c_contig> c, CArray1 v) {
            std::vector<int> ri(r.data(), r.data() + r.shape(0)), ci(c.data(), c.data() + c.shape(0));
            return wrap(sparse_operator(std::make_shared<const SparseMatrix<cplx>>(
                SparseMatrix<cplx>::from_triplets(rows, cols, ri, ci, to_vector(v)))));
        },
        "rows"_a, "cols"_a, "r"_a, "c"_a, "v"_a);

    // --- sparse couplings as operators ---
    m.def(
        "mass", [](const Space& a, const Space& b, bool twisted) { return wrap(sparse(mass(a, b, twisted))); },
        "test"_a, "trial"_a, "twisted"_a = false,
        "<phi_i, psi_j> (test x trial) as a sparse Operator; RWG x RWG twisted: <phi_i, psi_j x n>.");
    m.def(
        "gradient_matrix", [](const Space& p1, const Space& rwg) { return wrap(sparse(gradient_matrix(p1, rwg))); },
        "p1"_a, "rwg"_a,
        "Surface gradient P1 -> edge circulations (RWG dofs x P1 dofs): psi(n1) - psi(n0) (the matrix T of the E-phi system).");
    m.def(
        "divergence_matrix", [](const Space& rwg, const Space& p0) { return wrap(sparse(divergence_matrix(rwg, p0))); },
        "rwg"_a, "p0"_a, "Surface divergence RWG -> P0 (P0 dofs x RWG dofs).");
    m.def(
        "domain_traces",
        [](const Space& p1, const Space& p0, int id) {
            const DomainTraces d = domain_traces(p1, p0, id);
            nb::dict out;
            out["q1"] = d.q1, out["q0"] = d.q0;
            out["P1"] = wrap(sparse(d.P1)), out["P0"] = wrap(sparse(d.P0));
            out["cell_ids"] = to_numpy(std::vector<int>(d.boundary.cell_ids), {d.boundary.cell_ids.size()});
            out["sign"] = to_numpy(std::vector<int>(d.boundary.sign), {d.boundary.sign.size()});
            return out;
        },
        "p1"_a, "p0"_a, "domain"_a,
        "The traces of one domain on its own boundary (normals out of the domain): dict with q1, q0 (P1 / P0 "
        "spaces of the boundary), P1 (skeleton P1 x q1, 0/1) and P0 (skeleton P0 x q0, the cell signs) as sparse "
        "Operators, cell_ids and sign of the boundary cells. Empty spaces if the domain has no boundary.");
    m.def(
        "scalar_load",
        [](const Space& s, nb::callable f) {
            const auto v = scalar_load(s, python_scalar_batch(f));
            return to_numpy(v, {v.size()});
        },
        "space"_a, "field"_a, "<f, phi_j> for a scalar function f(points (n, 3)) -> (n,) on a P0 / P1 space.");
    m.def(
        "normal_load",
        [](const Space& s, nb::callable F) {
            const auto v = normal_load(s, python_vector_batch(F));
            return to_numpy(v, {v.size()});
        },
        "space"_a, "field"_a,
        "<F . n, phi_j> for a vector function F(points (n, 3)) -> (n, 3) on a P0 / P1 space (n the mesh normal; "
        "for F = grad u the normal derivative).");
    m.def(
        "cochain_matrix",
        [](const nb::dict& cohomology, const Space& rwg) {
            SurfaceCohomology coh;
            coh.genus = nb::cast<int>(cohomology["genus"]);
            const auto dual = nb::cast<nb::ndarray<const double, nb::ndim<2>, nb::c_contig, nb::device::cpu>>(
                cohomology["dual"]);
            const size_t ne = rwg.topo->edges.size();
            MESH_BEM_CHECK(dual.shape(0) == 2 * size_t(coh.genus) && (dual.shape(0) == 0 || dual.shape(1) == ne),
                           "cochain_matrix: 'dual' must be (2g, edges) of this surface");
            for (size_t i = 0; i < dual.shape(0); ++i)
            {
                coh.dual.push_back({std::vector<double>(dual.data() + i * ne, dual.data() + (i + 1) * ne)});
            }
            return wrap(sparse(cochain_matrix(coh, rwg)));
        },
        "cohomology"_a, "rwg"_a,
        "The dual cochains of mesh_proc.surface_cohomology(mesh) as RWG coefficients (rwg dofs x 2g), a "
        "sparse Operator: closed, non-exact circulations / divergence-free current sheets.");

    // --- solvers ---
    nb::class_<LU<cplx>>(m, "LU", "A dense LU factorisation (Eigen, partial pivoting).")
        .def_prop_ro("n", [](const LU<cplx>& f) { return f.n; })
        .def(
            "solve",
            [](const LU<cplx>& f, CArray1 b) {
                MESH_BEM_CHECK(int(b.shape(0)) == f.n, "LU.solve: b has the wrong length");
                std::vector<cplx> x = to_vector(b);
                f.solve(x.data());
                return to_numpy(std::move(x), {size_t(f.n)});
            },
            "b"_a, "x = A^-1 b");
    m.def(
        "lu_factor",
        [](const Operator& a) {
            nb::gil_scoped_release release;
            return lu_factor(to_dense(*a.op));
        },
        "a"_a, "Dense LU factorisation of an operator (its dense matrix is formed first).");
    m.def(
        "preconditioner",
        [](const Operator& a, const std::string& kind, double drop) -> std::optional<Operator> {
            OpPtr<cplx> M;
            {
                nb::gil_scoped_release release;
                M = near_field_preconditioner(*a.op, kind, drop);
            }
            if (!M)
            {
                return std::nullopt;
            }
            return wrap(M);
        },
        "a"_a, "kind"_a = "ilu", "drop"_a = 1e-3,
        "Right preconditioner from the near field of an operator: 'ilu' (incomplete LU, cheap) or 'lu' "
        "(sparse LU, stronger). Entries below drop * sqrt(|a_ii a_jj|) are left out. None if the operator "
        "has no near field or kind is 'none'.");
    nb::class_<GmresInfo>(m, "GmresInfo", "Convergence of a GMRES solve.")
        .def_ro("iterations", &GmresInfo::iterations)
        .def_ro("residual", &GmresInfo::residual)
        .def_ro("converged", &GmresInfo::converged)
        .def_ro("seconds", &GmresInfo::seconds)
        .def_ro("history", &GmresInfo::history)
        .def("__repr__", [](const GmresInfo& i) {
            return "GmresInfo(iterations=" + std::to_string(i.iterations) + ", residual=" +
                   std::to_string(i.residual) + ", converged=" + (i.converged ? "True" : "False") + ")";
        });
    m.def(
        "gmres",
        [](const Operator& a, CArray1 b, std::optional<Operator> M, double tol, int restart, int max_iter,
           std::optional<CArray1> x0, bool verbose) {
            MESH_BEM_CHECK(int(b.shape(0)) == a.op->rows, "gmres: b has the wrong length");
            GmresOptions o;
            o.tol = tol, o.restart = restart, o.max_iter = max_iter, o.verbose = verbose;
            std::vector<cplx> rhs = to_vector(b), x;
            if (x0)
            {
                x = to_vector(*x0);
            }
            GmresInfo info;
            {
                nb::gil_scoped_release release;
                const auto t0 = std::chrono::steady_clock::now();
                const auto r = gmres(*a.op, rhs, x, o, M ? M->op.get() : nullptr);
                info.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
                info.iterations = r.iterations, info.residual = r.residual, info.converged = r.converged;
                info.history = r.history;
            }
            return std::make_pair(to_numpy(std::move(x), {size_t(a.op->cols)}), info);
        },
        "a"_a, "b"_a, "M"_a = nb::none(), "tol"_a = 1e-8, "restart"_a = 200, "max_iter"_a = 2000,
        "x0"_a = nb::none(), "verbose"_a = false,
        "Restarted GMRES with an optional right preconditioner M (see preconditioner()). Returns (x, info).");

    // --- excitation ---
    m.def(
        "line_mesh_coil_potential", [](const Mesh& line_mesh, cplx current) {
            return field_callable(line_mesh_coil_potential(line_mesh, current));
        },
        "mesh"_a, "current"_a = cplx(1.0),
        "Vector potential A(pts) of all line (Seg2) cells of a mesh carrying `current`, with curl A = H "
        "(no mu0: the physical vector potential is mu0 times this).");

    // --- line functionals and field evaluation ---
    m.def(
        "rwg_line_functionals",
        [](const Space& rwg, RArray2 points, RArray2 dl) {
            const auto x = points_from(points), t = points_from(dl);
            RwgLineFunctionals f;
            {
                nb::gil_scoped_release release;
                f = rwg_line_functionals(rwg, x, t);
            }
            return nb::make_tuple(to_numpy(f.sl, {f.sl.size()}), to_numpy(f.curl, {f.curl.size()}));
        },
        "rwg"_a, "points"_a, "dl"_a,
        "Line functionals of the Laplace vector potentials of the RWG functions along a curve off the "
        "surface (points x_p, dl_p = weight * tangent): (sl, curl) with sl[j] = sum_p dl_p . int G phi_j and "
        "curl[j] = sum_p dl_p . int grad_x G x phi_j (Faraday's law along a loop in the air).");
    m.def(
        "evaluate_potentials",
        [](const std::vector<std::tuple<std::string, SpacePtr, CArray1>>& terms, RArray2 points, cplx k, bool fast,
           double eps) {
            std::vector<SpacePtr> spaces;
            std::vector<std::vector<cplx>> coeffs;
            std::vector<FieldPotential> kinds;
            for (const auto& [kind, space, c] : terms)
            {
                kinds.push_back(field_potential_from(kind));
                spaces.push_back(space);
                MESH_BEM_CHECK(int(c.shape(0)) == space->ndofs, "evaluate_potentials: coefficients of the wrong length");
                coeffs.push_back(to_vector(c));
            }
            std::vector<PotentialTerm> t;
            for (size_t i = 0; i < kinds.size(); ++i)
            {
                t.push_back({kinds[i], spaces[i].get(), &coeffs[i]});
            }
            const auto x = points_from(points);
            FastPotentialOptions o;
            o.fast = fast, o.eps = eps;
            std::vector<std::vector<CVec3>> r;
            {
                nb::gil_scoped_release release;
                r = evaluate_vector_potentials(k == cplx(0) ? KernelKind::Laplace : KernelKind::Helmholtz, k, t, x, o);
            }
            nb::list out;
            for (const auto& v : r)
            {
                std::vector<cplx> flat(3 * v.size());
                for (size_t i = 0; i < v.size(); ++i)
                {
                    flat[3 * i] = v[i][0], flat[3 * i + 1] = v[i][1], flat[3 * i + 2] = v[i][2];
                }
                out.append(to_numpy(std::move(flat), {v.size(), 3}));
            }
            return out;
        },
        "terms"_a, "points"_a, "k"_a = cplx(0.0), "fast"_a = true, "eps"_a = 1e-7,
        "Layer potentials at points off the surface, all terms in one pass (ACA far field, adaptive near "
        "field): terms = [(kind, space, coefficients), ...] with kind single_layer, double_layer (scalar, "
        "component 0), vector_single_layer, curl_vector_single_layer (RWG), gradient_single_layer, "
        "normal_single_layer (P0 / P1). Returns one (n, 3) complex array per term.");

    // --- analytic references ---
    namespace ref = mesh_tools::bem::reference;
    nb::module_ r = m.def_submodule("reference", "Analytic reference solutions of 3D eddy current problems.");
    nb::class_<ref::SphereSolution>(r, "SphereSolution",
                                    "Conducting permeable sphere in a coaxial source field: exterior coefficients A_l "
                                    "(source) and B_l (reaction) of psi = sum (A_l r^l + B_l r^(-l-1)) P_l(cos theta).")
        .def_ro("a", &ref::SphereSolution::a)
        .def_ro("k", &ref::SphereSolution::k)
        .def_prop_ro(
            "A", [](const ref::SphereSolution& s) { return to_numpy(s.A, {s.A.size()}); }, nb::rv_policy::move)
        .def_prop_ro(
            "B", [](const ref::SphereSolution& s) { return to_numpy(s.B, {s.B.size()}); }, nb::rv_policy::move)
        .def_prop_ro("losses", &ref::SphereSolution::losses, "time-averaged Ohmic losses [W]")
        .def(
            "psi_reaction", [](const ref::SphereSolution& s, RArray2 x) {
                const auto v = s.psi_reaction(points_from(x));
                return to_numpy(v, {v.size()});
            },
            "points"_a, "reaction scalar potential at points outside the sphere")
        .def(
            "H_reaction", [](const ref::SphereSolution& s, RArray2 x) { return cvec3_numpy(s.H_reaction(points_from(x))); },
            "points"_a, "reaction field H_r = -grad psi_r [A/m] at points outside the sphere")
        .def(
            "surface_traces",
            [](const ref::SphereSolution& s, RArray2 x) {
                std::vector<CVec3> E, H;
                s.surface_traces(points_from(x), E, H);
                return nb::make_tuple(cvec3_numpy(E), cvec3_numpy(H));
            },
            "points"_a, "(E_t, H_t): tangential total E (e_phi) and H (e_theta) on r = a at the points' directions");
    r.def("sphere_in_uniform_field", &ref::sphere_in_uniform_field, "a"_a, "sigma"_a, "mu_r"_a, "omega"_a, "H0"_a,
          "mu0"_a = 4e-7 * std::numbers::pi, "L"_a = 1, "Sphere (radius a) in the uniform field H0 e_z.");
    r.def("sphere_in_loop_coil", &ref::sphere_in_loop_coil, "a"_a, "sigma"_a, "mu_r"_a, "omega"_a, "R"_a, "z0"_a,
          "I"_a, "mu0"_a = 4e-7 * std::numbers::pi, "L"_a = 60,
          "Sphere (radius a) and a coaxial circular loop (radius R, plane z = z0, current I counter-clockwise "
          "about +z).");
    nb::class_<ref::RingCircuit>(r, "RingCircuit", "Thin ring in an axial field: circuit model.")
        .def_ro("current", &ref::RingCircuit::current)
        .def_ro("losses", &ref::RingCircuit::losses)
        .def_ro("R_dc", &ref::RingCircuit::R_dc)
        .def_ro("L", &ref::RingCircuit::L);
    r.def("ring_in_axial_field", &ref::ring_in_axial_field, "R"_a, "r"_a, "sigma"_a, "omega"_a, "H0"_a,
          "mu0"_a = 4e-7 * std::numbers::pi,
          "Thin torus (major R, minor r) in the axial field H0: I = -i w mu0 H0 pi R^2 / (R_dc + i w L).");
}
