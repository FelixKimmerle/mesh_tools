// The building blocks the drivers compose formulations from: operators stored dense or as
// H-matrices, transposes, sums, products, blocks, rank-one terms, sparse couplings, the
// cohomology matrix, the Helmholtz vector single layer and the analytic references.
#include "test.hpp"

#include <mesh_bem/api/operators.hpp>
#include <mesh_bem/kernel/kernels.hpp>
#include <mesh_bem/linalg/gmres.hpp>
#include <mesh_bem/mesh/generators.hpp>
#include <mesh_bem/reference/analytic.hpp>

#include <numbers>
#include <random>

using namespace mesh_tools::bem;

namespace
{
double max_abs(const Matrix<cplx>& M)
{
    double m = 0;
    for (const auto& v : M.data)
    {
        m = std::max(m, std::abs(v));
    }
    return m;
}

double max_diff(const Matrix<cplx>& A, const Matrix<cplx>& B)
{
    double m = 0;
    for (size_t i = 0; i < A.data.size(); ++i)
    {
        m = std::max(m, std::abs(A.data[i] - B.data[i]));
    }
    return m;
}

std::vector<cplx> random_vector(int n, unsigned seed)
{
    std::mt19937 g(seed);
    std::normal_distribution<double> d;
    std::vector<cplx> x(n);
    for (auto& v : x)
    {
        v = cplx(d(g), d(g));
    }
    return x;
}

struct Torus
{
    MeshPtr mesh = std::make_shared<Mesh>(gen::torus(1.0, 0.3, 24, 8));
    std::shared_ptr<const Topology> topo = std::make_shared<Topology>(build_topology(*mesh));
    SpacePtr p0 = make_space(mesh, SpaceKind::P0, {}, topo);
    SpacePtr p1 = make_space(mesh, SpaceKind::P1, {}, topo);
    SpacePtr rwg = make_space(mesh, SpaceKind::RWG, {}, topo);
};
} // namespace

TEST(building_blocks_dense_and_hmatrix_compose_alike)
{
    const Torus t;
    const OpPtr<cplx> T = sparse(gradient_matrix(*t.p1, *t.rwg));
    for (const auto& c : {Compression::dense(), Compression::hmat({.eps = 1e-9})})
    {
        const auto A = assemble(OperatorKind::VectorSingleLayer, t.rwg, t.rwg, 0, c);
        const auto C = assemble(OperatorKind::MaxwellMFIE, t.rwg, t.rwg, 0, c);
        // T^T (A + C - C^T) T, composed and from the dense parts
        const auto S = product(transpose(T), product(sum<cplx>({{1.0, A}, {1.0, C}, {-1.0, transpose(C)}}), T));
        const Matrix<cplx> Td = to_dense(*T), Ad = to_dense(*A), Cd = to_dense(*C);
        Matrix<cplx> mid = Ad;
        for (int j = 0; j < mid.cols; ++j)
        {
            for (int i = 0; i < mid.rows; ++i)
            {
                mid(i, j) += Cd(i, j) - Cd(j, i);
            }
        }
        const Matrix<cplx> ref = matmul(transpose(Td), matmul(mid, Td));
        CHECK(max_diff(to_dense(*S), ref) < 1e-12 * max_abs(ref));
        // apply and apply_transpose of the composition
        const auto x = random_vector(S->cols, 1);
        std::vector<cplx> y(S->rows), yt(S->cols), yr(S->rows, 0.0), ytr(S->cols, 0.0);
        S->apply(x.data(), y.data());
        S->apply_transpose(x.data(), yt.data());
        double ny = 0, err = 0, errt = 0;
        for (int i = 0; i < S->rows; ++i)
        {
            for (int j = 0; j < S->cols; ++j)
            {
                yr[i] += ref(i, j) * x[j];
                ytr[j] += ref(i, j) * x[i];
            }
        }
        for (int i = 0; i < S->rows; ++i)
        {
            ny = std::max(ny, std::abs(yr[i]));
            err = std::max(err, std::abs(y[i] - yr[i]));
            errt = std::max(errt, std::abs(yt[i] - ytr[i]));
        }
        CHECK(err < 1e-12 * ny && errt < 1e-12 * ny);
    }
}

TEST(building_blocks_block_and_rank_one)
{
    const Torus t;
    const OpPtr<cplx> T = sparse(gradient_matrix(*t.p1, *t.rwg));
    const auto a = basis_integrals(*t.p1);
    const std::vector<cplx> ac(a.begin(), a.end());
    const auto R = rank_one(ac, ac);
    const auto B = block_operator<cplx>({{nullptr, T}, {transpose(T), R}});
    CHECK(B->rows == t.rwg->ndofs + t.p1->ndofs && bool(B->apply_transpose));
    const Matrix<cplx> Bd = to_dense(*B);
    // symmetric by construction
    CHECK(max_diff(Bd, transpose(Bd)) == 0.0);
    // the rank-one block holds a_i a_j
    CHECK(std::abs(Bd(t.rwg->ndofs + 3, t.rwg->ndofs + 5) - ac[3] * ac[5]) < 1e-15);
}

TEST(building_blocks_helmholtz_vector_single_layer)
{
    // EFIE = k^2 VSL - D^T V D (the divergence of the RWG functions is cell-constant)
    const Torus t;
    const cplx k(0.7, 0.4);
    const auto c = Compression::dense();
    const Matrix<cplx> E = to_dense(*assemble(OperatorKind::MaxwellEFIE, t.rwg, t.rwg, k, c));
    const Matrix<cplx> A = to_dense(*assemble(OperatorKind::VectorSingleLayer, t.rwg, t.rwg, k, c));
    const Matrix<cplx> V = to_dense(*assemble(OperatorKind::SingleLayer, t.p0, t.p0, k, c));
    const Matrix<cplx> D = to_dense(*sparse(divergence_matrix(*t.rwg, *t.p0)));
    const Matrix<cplx> DVD = matmul(transpose(D), matmul(V, D));
    Matrix<cplx> ref = A;
    for (size_t i = 0; i < ref.data.size(); ++i)
    {
        ref.data[i] = k * k * A.data[i] - DVD.data[i];
    }
    CHECK(max_diff(E, ref) < 1e-12 * max_abs(E));
}

TEST(building_blocks_cochain_matrix)
{
    const Torus t;
    const auto coh = surface_cohomology(*t.mesh, *t.topo);
    const auto Z = to_dense(*sparse(cochain_matrix(coh, *t.rwg)));
    CHECK(Z.cols == 2 && Z.rows == t.rwg->ndofs);
    // read as RWG fluxes, the dual cochains are divergence free
    const auto DZ = matmul(to_dense(*sparse(divergence_matrix(*t.rwg, *t.p0))), Z);
    CHECK(max_abs(DZ) < 1e-12);
    // and not gradients: they have period 1 on their own generator
    for (int i = 0; i < 2; ++i)
    {
        double period = 0;
        const auto& g = coh.generators[i];
        for (size_t e = 0; e < g.edges.size(); ++e)
        {
            for (int d = 0; d < t.rwg->ndofs; ++d)
            {
                if (t.rwg->parent_id[d] == g.edges[e])
                {
                    period += g.orient[e] * Z(d, i).real();
                }
            }
        }
        CHECK_NEAR(period, 1.0, 1e-12);
    }
}

TEST(building_blocks_gmres_with_near_field_preconditioner)
{
    const auto mesh = std::make_shared<Mesh>(gen::icosphere(1.0, 3));
    const auto p0 = make_space(mesh, SpaceKind::P0);
    const auto V = assemble(OperatorKind::SingleLayer, p0, p0, 0, Compression::hmat());
    const auto M = near_field_preconditioner(*V, "ilu");
    CHECK(M != nullptr);
    std::vector<cplx> b(p0->ndofs, 1.0), x;
    const auto r = gmres(*V, b, x, {.tol = 1e-10}, M.get());
    CHECK(r.converged);
    const auto lu = lu_factor(to_dense(*V));
    const auto x2 = lu.solve(std::span<const cplx>(b));
    double err = 0, nx = 0;
    for (size_t i = 0; i < x.size(); ++i)
    {
        err = std::max(err, std::abs(x[i] - x2[i]));
        nx = std::max(nx, std::abs(x2[i]));
    }
    CHECK(err < 1e-6 * nx);
}

TEST(building_blocks_analytic_references)
{
    namespace ref = mesh_tools::bem::reference;
    const double a = 0.05, sigma = 1e6, w = 2 * std::numbers::pi * 2000, mu0 = 4e-7 * std::numbers::pi;
    // the general sphere solution at l = 1, mu_r = 1 is Landau & Lifshitz's dipole
    const auto s = ref::sphere_in_uniform_field(a, sigma, 1.0, w, 1.0);
    const cplx ka = s.k * a;
    const cplx D = -0.5 * a * a * a * (1.0 - 3.0 / (ka * ka) + 3.0 / (ka * std::tan(ka)));
    CHECK(std::abs(s.B[1] - D) < 1e-14 * std::abs(D));
    CHECK_NEAR(s.losses(), -2 * std::numbers::pi * w * mu0 * D.imag(), 1e-12 * s.losses());
    // permeable sphere in a loop coil: losses 626.3 W (multipole series)
    const auto k = ref::sphere_in_loop_coil(0.05, 2e6, 10.0, 2 * std::numbers::pi * 1e4, 0.065, 0.0, 1e3);
    CHECK(k.losses() > 620 && k.losses() < 630);
    // the reaction field is the gradient of the reaction potential
    const Vec3 x = vec3(0.03, 0.02, 0.09), h = vec3(1e-6, 0, 0);
    const auto psi = k.psi_reaction({x - h, x + h});
    const auto H = k.H_reaction({x});
    CHECK(std::abs(H[0][0] + (psi[1] - psi[0]) / 2e-6) < 1e-6 * std::abs(H[0][0]));
}
