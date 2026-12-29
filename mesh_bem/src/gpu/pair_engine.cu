// GPU integration of separated Galerkin cell pairs: the device side of mesh_bem/gpu/gpu.hpp.
// Compiled by hipcc (AMD) or nvcc (NVIDIA) from this one source, see gpu_compat.hpp.
//
// One thread integrates one pair of cells: a double loop over the quadrature points of the
// test and the trial cell, read from the per-cell tables the CPU built (same rules and basis
// values as the CPU integrator). The forms are the ones of assembly/forms.hpp, written as
//
//     A_ij += c1 * t1_ij + c2 * t2_ij
//
// with complex (Helmholtz) or real (Laplace) coefficients c and real basis products t:
//
//   SL    c1 = w G                    t1 = val_i val_j
//   DL    c1 = -w G'/r (d . n_y)      t1 = val_i val_j
//   ADL   c1 =  w G'/r (d . n_x)      t1 = val_i val_j
//   HS    c1 = w G, c2 = -w G k^2 (n_x . n_y)       t1 = curl_i . curl_j, t2 = val_i val_j
//   EFIE  c1 = w G k^2, c2 = -w G                   t1 = vec_i . vec_j,   t2 = div_i div_j
//   VSL   c1 = w G                    t1 = vec_i . vec_j
//   MFIE  c1 = w G'/r                 t1 = d . (vec_j x vec_i)
//
// Precision: geometry (d = x - y) always in double; kernel and form in the template type R
// (double, or float for the far rule when OperatorDesc::fp32_far); the sum over the trial
// points in R, the sum over the test points in double.
#include "gpu_compat.hpp"

#include <mesh_bem/gpu/gpu.hpp>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <type_traits>

namespace mesh_tools::bem::gpu
{

// ------------------------------------------------------------------------- device math
namespace
{

template <class R> struct Cx
{
    R re, im;
};

__device__ inline void sin_cos(double x, double* s, double* c)
{
    sincos(x, s, c);
}
__device__ inline void sin_cos(float x, float* s, float* c)
{
    sincosf(x, s, c);
}
__device__ inline double exp_(double x)
{
    return exp(x);
}
__device__ inline float exp_(float x)
{
    return expf(x);
}

struct Side
{
    const double* points[3];
    const int* offset[3];
    int stride;
};

// per cell data for the singular pairs (see SpaceTable::cells)
struct CellSide
{
    const double* cells;
    const int* nodes;
    int stride;
};

struct Params
{
    Side test, trial;
    CellSide test_cells, trial_cells;
    const double* singular_rule[3]; // vertex, edge, coincident: x0 x1 y0 y1 w per point
    int singular_size[3];
    double k_re, k_im;   // wave number
    double k2_re, k2_im; // k^2
};

constexpr double inv_4pi = 0.07957747154594766788; // 1 / (4 pi)

// One point of a table, converted to R. NL local functions.
template <int NL, class R> struct Point
{
    double x[3];
    R n[3];
    R w;
    R val[NL];
    R vec[NL][3];
    R div[NL];
};

template <Form F, int NL, class R> __device__ inline void load_point(const double* p, Point<NL, R>& out)
{
    out.x[0] = p[0], out.x[1] = p[1], out.x[2] = p[2];
    out.w = R(p[6]);
    if constexpr (F == Form::ADL || F == Form::DL || F == Form::HS)
    {
        out.n[0] = R(p[3]), out.n[1] = R(p[4]), out.n[2] = R(p[5]);
    }
    const double* val = p + 7;
    const double* vec = val + NL;
    const double* div = vec + 3 * NL;
#pragma unroll
    for (int i = 0; i < NL; ++i)
    {
        out.val[i] = R(val[i]);
        out.vec[i][0] = R(vec[3 * i]), out.vec[i][1] = R(vec[3 * i + 1]), out.vec[i][2] = R(vec[3 * i + 2]);
        out.div[i] = R(div[i]);
    }
}

// Adds the integrand of one pair of points (x on the test, y on the trial cell) with weight w
// to sum (NT x NR, row major; imaginary parts only for Helmholtz).
template <Form F, bool H, int NT, int NR, class R>
__device__ inline void add_point_pair(const Point<NT, R>& x, const Point<NR, R>& y, R w, R kr, R ki, R k2r, R k2i,
                                      R* sum_re, R* sum_im)
{
    const R d0 = R(x.x[0] - y.x[0]), d1 = R(x.x[1] - y.x[1]), d2 = R(x.x[2] - y.x[2]);
    const R r2 = d0 * d0 + d1 * d1 + d2 * d2;
    // graded singular rules can place points so close that x - y cancels to zero
    if (r2 == R(0))
    {
        return;
    }
    const R r = sqrt(r2);
    const R inv_r = R(1) / r;
    // G and G'/r
    R G_re, G_im = 0, dG_re, dG_im = 0;
    if constexpr (H)
    {
        R s, c;
        sin_cos(kr * r, &s, &c);
        const R mag = exp_(-ki * r) * R(inv_4pi) * inv_r;
        G_re = mag * c, G_im = mag * s;
        // dG/r = G (i k - 1/r) / r
        const R f_re = -ki - inv_r, f_im = kr;
        dG_re = (G_re * f_re - G_im * f_im) * inv_r;
        dG_im = (G_re * f_im + G_im * f_re) * inv_r;
    }
    else
    {
        G_re = R(inv_4pi) * inv_r;
        dG_re = -G_re * inv_r * inv_r;
    }
    R c1_re, c1_im, c2_re = 0, c2_im = 0;
    if constexpr (F == Form::SL || F == Form::VSL)
    {
        c1_re = w * G_re, c1_im = w * G_im;
    }
    else if constexpr (F == Form::DL)
    {
        const R s = -w * (d0 * y.n[0] + d1 * y.n[1] + d2 * y.n[2]);
        c1_re = s * dG_re, c1_im = s * dG_im;
    }
    else if constexpr (F == Form::ADL)
    {
        const R s = w * (d0 * x.n[0] + d1 * x.n[1] + d2 * x.n[2]);
        c1_re = s * dG_re, c1_im = s * dG_im;
    }
    else if constexpr (F == Form::HS)
    {
        c1_re = w * G_re, c1_im = w * G_im;
        const R nn = x.n[0] * y.n[0] + x.n[1] * y.n[1] + x.n[2] * y.n[2];
        // -c1 k^2 nn
        c2_re = -(c1_re * k2r - c1_im * k2i) * nn;
        c2_im = -(c1_re * k2i + c1_im * k2r) * nn;
    }
    else if constexpr (F == Form::EFIE)
    {
        const R g_re = w * G_re, g_im = w * G_im;
        c1_re = g_re * k2r - g_im * k2i;
        c1_im = g_re * k2i + g_im * k2r;
        c2_re = -g_re, c2_im = -g_im;
    }
    else // MFIE
    {
        c1_re = w * dG_re, c1_im = w * dG_im;
    }
#pragma unroll
    for (int i = 0; i < NT; ++i)
    {
#pragma unroll
        for (int j = 0; j < NR; ++j)
        {
            R t1, t2 = 0;
            if constexpr (F == Form::SL || F == Form::DL || F == Form::ADL)
            {
                t1 = x.val[i] * y.val[j];
            }
            else if constexpr (F == Form::HS)
            {
                t1 = x.vec[i][0] * y.vec[j][0] + x.vec[i][1] * y.vec[j][1] + x.vec[i][2] * y.vec[j][2];
                t2 = x.val[i] * y.val[j];
            }
            else if constexpr (F == Form::EFIE || F == Form::VSL)
            {
                t1 = x.vec[i][0] * y.vec[j][0] + x.vec[i][1] * y.vec[j][1] + x.vec[i][2] * y.vec[j][2];
                if constexpr (F == Form::EFIE)
                {
                    t2 = x.div[i] * y.div[j];
                }
            }
            else // MFIE: d . (psi_j x phi_i)
            {
                const R* u = y.vec[j];
                const R* v = x.vec[i];
                t1 = d0 * (u[1] * v[2] - u[2] * v[1]) + d1 * (u[2] * v[0] - u[0] * v[2]) +
                     d2 * (u[0] * v[1] - u[1] * v[0]);
            }
            sum_re[i * NR + j] += c1_re * t1 + c2_re * t2;
            if constexpr (H)
            {
                sum_im[i * NR + j] += c1_im * t1 + c2_im * t2;
            }
        }
    }
}

template <int NT, int NR>
__device__ inline void store(double* out, unsigned long long k, bool helmholtz, const double* acc_re,
                             const double* acc_im)
{
    if (helmholtz)
    {
        double* o = out + k * (2 * NT * NR);
#pragma unroll
        for (int e = 0; e < NT * NR; ++e)
        {
            o[2 * e] = acc_re[e];
            o[2 * e + 1] = acc_im[e];
        }
    }
    else
    {
        double* o = out + k * (NT * NR);
#pragma unroll
        for (int e = 0; e < NT * NR; ++e)
        {
            o[e] = acc_re[e];
        }
    }
}

// Several lanes (threads) can share one pair, each summing a slice of the quadrature points:
// pairs with many points (near and singular rules) would otherwise leave the GPU with too few,
// too long threads. The block holds block_size / LANES pairs; the partial sums meet in shared
// memory and the first lane of each pair adds them up and stores the result.
constexpr int block_size = 128;

template <int NT, int NR, int LANES>
__device__ inline void reduce_and_store(double* out, unsigned long long k, bool active, bool helmholtz,
                                        double* acc_re, double* acc_im)
{
    if constexpr (LANES == 1)
    {
        if (active)
        {
            store<NT, NR>(out, k, helmholtz, acc_re, acc_im);
        }
    }
    else
    {
        __shared__ double partial[block_size][2 * NT * NR];
#pragma unroll
        for (int e = 0; e < NT * NR; ++e)
        {
            partial[threadIdx.x][2 * e] = acc_re[e];
            partial[threadIdx.x][2 * e + 1] = acc_im[e];
        }
        __syncthreads();
        if (active && threadIdx.x % LANES == 0)
        {
            for (int l = 1; l < LANES; ++l)
            {
#pragma unroll
                for (int e = 0; e < NT * NR; ++e)
                {
                    acc_re[e] += partial[threadIdx.x + l][2 * e];
                    acc_im[e] += partial[threadIdx.x + l][2 * e + 1];
                }
            }
            store<NT, NR>(out, k, helmholtz, acc_re, acc_im);
        }
    }
}

// separated pairs: tensor rule from the per-cell point tables
template <Form F, bool H, int NT, int NR, class R, int LANES>
__global__ void pair_kernel(Params p, int rule, const int* __restrict__ test_slots, const int* __restrict__ trial_slots,
                            unsigned long long n, double* __restrict__ out)
{
    const unsigned long long thread = (unsigned long long)blockIdx.x * blockDim.x + threadIdx.x;
    const unsigned long long k = thread / LANES;
    const int lane = int(thread % LANES);
    const bool active = k < n;
    const R kr = R(p.k_re), ki = R(p.k_im), k2r = R(p.k2_re), k2i = R(p.k2_im);

    double acc_re[NT * NR], acc_im[NT * NR];
#pragma unroll
    for (int e = 0; e < NT * NR; ++e)
    {
        acc_re[e] = 0, acc_im[e] = 0;
    }
    if (active)
    {
        const int a = test_slots[k], b = trial_slots[k];
        const int t_begin = p.test.offset[rule][a], t_end = p.test.offset[rule][a + 1];
        const int r_begin = p.trial.offset[rule][b], r_end = p.trial.offset[rule][b + 1];
        const double* tp = p.test.points[rule];
        const double* rp = p.trial.points[rule];
        if constexpr (LANES == 1)
        {
            // test points outer: partial sums over the trial points in R, then in double
            for (int ti = t_begin; ti < t_end; ++ti)
            {
                Point<NT, R> x;
                load_point<F>(tp + size_t(ti) * p.test.stride, x);
                R sum_re[NT * NR], sum_im[NT * NR];
#pragma unroll
                for (int e = 0; e < NT * NR; ++e)
                {
                    sum_re[e] = 0, sum_im[e] = 0;
                }
                for (int ri = r_begin; ri < r_end; ++ri)
                {
                    Point<NR, R> y;
                    load_point<F>(rp + size_t(ri) * p.trial.stride, y);
                    add_point_pair<F, H, NT, NR, R>(x, y, x.w * y.w, kr, ki, k2r, k2i, sum_re, sum_im);
                }
#pragma unroll
                for (int e = 0; e < NT * NR; ++e)
                {
                    acc_re[e] += double(sum_re[e]);
                    acc_im[e] += double(sum_im[e]);
                }
            }
        }
        else
        {
            // the lanes share the flattened (test point, trial point) index range
            static_assert(std::is_same_v<R, double>, "split pairs are evaluated in double precision");
            const int num_trial = r_end - r_begin;
            const int total = (t_end - t_begin) * num_trial;
            for (int idx = lane; idx < total; idx += LANES)
            {
                const int ti = t_begin + idx / num_trial, ri = r_begin + idx % num_trial;
                Point<NT, double> x;
                Point<NR, double> y;
                load_point<F>(tp + size_t(ti) * p.test.stride, x);
                load_point<F>(rp + size_t(ri) * p.trial.stride, y);
                add_point_pair<F, H, NT, NR, double>(x, y, x.w * y.w, p.k_re, p.k_im, p.k2_re, p.k2_im, acc_re,
                                                     acc_im);
            }
        }
    }
    reduce_and_store<NT, NR, LANES>(out, k, active, H, acc_re, acc_im);
}

// a point of a triangle from its affine data (SpaceTable::cells) at reference coordinates xi
template <int NL> __device__ inline void cell_point(const double* c, double xi0, double xi1, Point<NL, double>& out)
{
#pragma unroll
    for (int d = 0; d < 3; ++d)
    {
        out.x[d] = c[d] + xi0 * c[3 + d] + xi1 * c[6 + d];
        out.n[d] = c[9 + d];
    }
    out.w = c[12]; // surface element J
#pragma unroll
    for (int i = 0; i < NL; ++i)
    {
        const double* f = c + 13 + 13 * i;
        out.val[i] = f[0] + xi0 * f[1] + xi1 * f[2];
#pragma unroll
        for (int d = 0; d < 3; ++d)
        {
            out.vec[i][d] = f[3 + d] + xi0 * f[6 + d] + xi1 * f[9 + d];
        }
        out.div[i] = f[12];
    }
}

// vertex v of the reference triangle (0,0), (1,0), (0,1)
__device__ inline void ref_vertex(int v, double& u, double& w)
{
    u = v == 1 ? 1.0 : 0.0;
    w = v == 2 ? 1.0 : 0.0;
}

// Touching pairs of triangles: Sauter–Schwab rules as integrate_touching_surface_pair does
// them (shared vertices first and in the same order, affine maps onto the renumbered
// reference triangles), always in double precision.
template <Form F, bool H, int NT, int NR, int LANES>
__global__ void singular_kernel(Params p, int, const int* __restrict__ test_slots, const int* __restrict__ trial_slots,
                                unsigned long long n, double* __restrict__ out)
{
    const unsigned long long thread = (unsigned long long)blockIdx.x * blockDim.x + threadIdx.x;
    const unsigned long long k = thread / LANES;
    const int lane = int(thread % LANES);
    const bool active = k < n;
    double acc_re[NT * NR], acc_im[NT * NR];
#pragma unroll
    for (int e = 0; e < NT * NR; ++e)
    {
        acc_re[e] = 0, acc_im[e] = 0;
    }
    if (active)
    {
    const int a = test_slots[k], b = trial_slots[k];
    const int* tn = p.test_cells.nodes + 3 * size_t(a);
    const int* rn = p.trial_cells.nodes + 3 * size_t(b);
    const double* tc = p.test_cells.cells + size_t(a) * p.test_cells.stride;
    const double* rc = p.trial_cells.cells + size_t(b) * p.trial_cells.stride;

    int test_order[3], trial_order[3];
    int num_shared = 0;
    bool test_used[3] = {false, false, false}, trial_used[3] = {false, false, false};
    for (int u = 0; u < 3; ++u)
    {
        for (int v = 0; v < 3; ++v)
        {
            if (!test_used[u] && !trial_used[v] && tn[u] == rn[v])
            {
                test_order[num_shared] = u;
                trial_order[num_shared] = v;
                test_used[u] = trial_used[v] = true;
                ++num_shared;
            }
        }
    }
    int next_test = num_shared, next_trial = num_shared;
    for (int u = 0; u < 3; ++u)
    {
        if (!test_used[u])
        {
            test_order[next_test++] = u;
        }
        if (!trial_used[u])
        {
            trial_order[next_trial++] = u;
        }
    }
    // affine maps of the reference triangle onto the renumbered ones
    double tc0[2], te1[2], te2[2], rc0[2], re1[2], re2[2], q0, q1;
    ref_vertex(test_order[0], tc0[0], tc0[1]);
    ref_vertex(test_order[1], q0, q1);
    te1[0] = q0 - tc0[0], te1[1] = q1 - tc0[1];
    ref_vertex(test_order[2], q0, q1);
    te2[0] = q0 - tc0[0], te2[1] = q1 - tc0[1];
    ref_vertex(trial_order[0], rc0[0], rc0[1]);
    ref_vertex(trial_order[1], q0, q1);
    re1[0] = q0 - rc0[0], re1[1] = q1 - rc0[1];
    ref_vertex(trial_order[2], q0, q1);
    re2[0] = q0 - rc0[0], re2[1] = q1 - rc0[1];
    const double map_jacobian = fabs(te1[0] * te2[1] - te1[1] * te2[0]) * fabs(re1[0] * re2[1] - re1[1] * re2[0]);
    const double scale = map_jacobian * tc[12] * rc[12];
    if (num_shared > 0)
    {
        const double* rule = p.singular_rule[num_shared - 1];
        const int size = p.singular_size[num_shared - 1];
        for (int q = lane; q < size; q += LANES)
        {
            const double* r = rule + 5 * q;
            Point<NT, double> x;
            Point<NR, double> y;
            cell_point<NT>(tc, tc0[0] + r[0] * te1[0] + r[1] * te2[0], tc0[1] + r[0] * te1[1] + r[1] * te2[1], x);
            cell_point<NR>(rc, rc0[0] + r[2] * re1[0] + r[3] * re2[0], rc0[1] + r[2] * re1[1] + r[3] * re2[1], y);
            add_point_pair<F, H, NT, NR, double>(x, y, r[4] * scale, p.k_re, p.k_im, p.k2_re, p.k2_im, acc_re,
                                                 acc_im);
        }
    }
    }
    reduce_and_store<NT, NR, LANES>(out, k, active, H, acc_re, acc_im);
}

using Launcher = void (*)(const Params&, int rule, const int*, const int*, unsigned long long, double*, gpuStream_t);

// lanes per pair: 1 for the far rule (few points), more for the mid / near / singular rules
constexpr int mid_lanes = 4, near_lanes = 16, singular_lanes = 32;

template <class Kernel> void run_kernel(Kernel kernel, int lanes, const Params& p, int rule, const int* ts,
                                        const int* rs, unsigned long long n, double* out, gpuStream_t stream)
{
    const unsigned long long threads = n * lanes;
    const unsigned grid = unsigned((threads + block_size - 1) / block_size);
    kernel<<<grid, block_size, 0, stream>>>(p, rule, ts, rs, n, out);
    GPU_CHECK(gpuGetLastError());
}

// R = void: the singular kernel (double precision)
template <Form F, bool H, int NT, int NR, class R>
void launch(const Params& p, int rule, const int* ts, const int* rs, unsigned long long n, double* out,
            gpuStream_t stream)
{
    if constexpr (std::is_void_v<R>)
    {
        run_kernel(singular_kernel<F, H, NT, NR, singular_lanes>, singular_lanes, p, rule, ts, rs, n, out, stream);
    }
    else if constexpr (std::is_same_v<R, float>)
    {
        run_kernel(pair_kernel<F, H, NT, NR, float, 1>, 1, p, rule, ts, rs, n, out, stream);
    }
    else if (rule == 0)
    {
        run_kernel(pair_kernel<F, H, NT, NR, double, 1>, 1, p, rule, ts, rs, n, out, stream);
    }
    else if (rule == 1)
    {
        run_kernel(pair_kernel<F, H, NT, NR, double, mid_lanes>, mid_lanes, p, rule, ts, rs, n, out, stream);
    }
    else
    {
        run_kernel(pair_kernel<F, H, NT, NR, double, near_lanes>, near_lanes, p, rule, ts, rs, n, out, stream);
    }
}

// the instantiated combinations: scalar forms on P0 (1) / P1 (3) triangles, vector forms on
// RWG triangles (3)
template <Form F, bool H, class R> Launcher pick_n(int nt, int nr)
{
    constexpr bool vector_form = F == Form::EFIE || F == Form::MFIE || F == Form::VSL;
    if constexpr (vector_form)
    {
        if (nt == 3 && nr == 3)
        {
            return launch<F, H, 3, 3, R>;
        }
        return nullptr;
    }
    else
    {
        if (nt == 1 && nr == 1)
        {
            return launch<F, H, 1, 1, R>;
        }
        if (nt == 1 && nr == 3)
        {
            return launch<F, H, 1, 3, R>;
        }
        if (nt == 3 && nr == 1)
        {
            return launch<F, H, 3, 1, R>;
        }
        if (nt == 3 && nr == 3)
        {
            return launch<F, H, 3, 3, R>;
        }
        return nullptr;
    }
}

template <bool H, class R> Launcher pick_form(Form f, int nt, int nr)
{
    switch (f)
    {
    case Form::SL:
        return pick_n<Form::SL, H, R>(nt, nr);
    case Form::DL:
        return pick_n<Form::DL, H, R>(nt, nr);
    case Form::ADL:
        return pick_n<Form::ADL, H, R>(nt, nr);
    case Form::HS:
        return pick_n<Form::HS, H, R>(nt, nr);
    case Form::EFIE:
        return pick_n<Form::EFIE, H, R>(nt, nr);
    case Form::MFIE:
        return pick_n<Form::MFIE, H, R>(nt, nr);
    case Form::VSL:
        return pick_n<Form::VSL, H, R>(nt, nr);
    }
    return nullptr;
}

template <class R> Launcher pick(const OperatorDesc& d, int nt, int nr)
{
    return d.helmholtz ? pick_form<true, R>(d.form, nt, nr) : pick_form<false, R>(d.form, nt, nr);
}

// ------------------------------------------------------------------------- device state
struct DeviceState
{
    std::once_flag once;
    int count = 0;
    std::string info;
};

__global__ void try_kernel(int* out)
{
    *out = 42;
}

// Computes something tiny on the GPU. What its properties do not tell shows here, above all kernels that were compiled
// for another GPU. Returns what is wrong, or nothing.
std::string try_device()
{
    int* out = nullptr;
    int result = 0;
    gpuError_t error = gpuMalloc(reinterpret_cast<void**>(&out), sizeof(int));
    if (error == gpuSuccess)
    {
        try_kernel<<<1, 1>>>(out);
        error = gpuGetLastError();
    }
    if (error == gpuSuccess)
    {
        error = gpuMemcpy(&result, out, sizeof(int), gpuMemcpyDeviceToHost);
    }
    if (out)
    {
        (void)gpuFree(out);
    }
    if (error != gpuSuccess)
    {
        return gpuGetErrorString(error);
    }
    return result == 42 ? "" : "wrong results";
}

DeviceState& device()
{
    static DeviceState s;
    std::call_once(s.once, [] {
        if (gpuGetDeviceCount(&s.count) != gpuSuccess || s.count <= 0)
        {
            s.count = 0;
            (void)gpuGetLastError();
            s.info = std::string("none (") + MESH_BEM_GPU_BACKEND + " runtime found no device)";
            return;
        }
        gpuDeviceProp_t prop;
        if (gpuGetDeviceProperties(&prop, 0) != gpuSuccess)
        {
            s.count = 0;
            s.info = "none (device properties unavailable)";
            return;
        }
#if defined(__HIP__) || defined(__HIPCC__)
        // Chips that can retry page faults ("xnack") say in their name whether they do ("gfx90c:xnack-"). With some
        // Linux drivers integrated ones do not, and HIP then aborts the whole program at the first copy to them.
        const std::string arch = prop.gcnArchName;
        if (arch.rfind("gfx9", 0) == 0 && arch.find(":xnack") == std::string::npos)
        {
            s.count = 0;
            s.info = std::string("none (HIP cannot use ") + prop.name + ", " + arch + ": its xnack mode is unknown)";
            return;
        }
        s.info = std::string("HIP: ") + prop.name + " (" + prop.gcnArchName + ", " +
                 std::to_string(prop.totalGlobalMem >> 20) + " MB)";
#else
        s.info = std::string("CUDA: ") + prop.name + " (sm_" + std::to_string(prop.major) +
                 std::to_string(prop.minor) + ", " + std::to_string(prop.totalGlobalMem >> 20) + " MB)";
#endif
        if (const std::string problem = try_device(); !problem.empty())
        {
            s.count = 0;
            s.info = "none (" + s.info + " does not run this program's kernels: " + problem + ")";
        }
    });
    return s;
}

bool env_flag(const char* name, bool fallback)
{
    const char* v = std::getenv(name);
    if (!v || !*v)
    {
        return fallback;
    }
    return !(std::strcmp(v, "0") == 0 || std::strcmp(v, "off") == 0 || std::strcmp(v, "false") == 0);
}

bool& enabled_flag()
{
    static bool on = env_flag("MESH_BEM_GPU", true);
    return on;
}

template <class T> struct DeviceBuffer
{
    T* ptr = nullptr;
    size_t capacity = 0;
    void reserve(size_t n)
    {
        if (n <= capacity)
        {
            return;
        }
        release();
        GPU_CHECK(gpuMalloc(reinterpret_cast<void**>(&ptr), n * sizeof(T)));
        capacity = n;
    }
    void upload(const T* data, size_t n)
    {
        reserve(n);
        if (n)
        {
            GPU_CHECK(gpuMemcpy(ptr, data, n * sizeof(T), gpuMemcpyHostToDevice));
        }
    }
    void release()
    {
        if (ptr)
        {
            (void)gpuFree(ptr);
        }
        ptr = nullptr;
        capacity = 0;
    }
    ~DeviceBuffer()
    {
        release();
    }
};

template <class T> struct HostBuffer
{
    T* ptr = nullptr;
    size_t capacity = 0;
    void reserve(size_t n)
    {
        if (n <= capacity)
        {
            return;
        }
        release();
        GPU_CHECK(gpuHostAlloc(reinterpret_cast<void**>(&ptr), n * sizeof(T)));
        capacity = n;
    }
    void release()
    {
        if (ptr)
        {
            (void)gpuFreeHost(ptr);
        }
        ptr = nullptr;
        capacity = 0;
    }
    ~HostBuffer()
    {
        release();
    }
};

struct SideBuffers
{
    DeviceBuffer<double> points[3];
    DeviceBuffer<int> offset[3];
    DeviceBuffer<double> cells;
    DeviceBuffer<int> nodes;
    int stride = 0, cell_stride = 0;
    void upload(const SpaceTable& t)
    {
        stride = t.stride();
        cell_stride = t.cell_stride();
        for (int q = 0; q < 3; ++q)
        {
            points[q].upload(t.points[q].data(), t.points[q].size());
            offset[q].upload(t.offset[q].data(), t.offset[q].size());
        }
        cells.upload(t.cells.data(), t.cells.size());
        nodes.upload(t.nodes.data(), t.nodes.size());
    }
    CellSide cell_side() const
    {
        return {cells.ptr, nodes.ptr, cell_stride};
    }
    Side side() const
    {
        Side s;
        for (int q = 0; q < 3; ++q)
        {
            s.points[q] = points[q].ptr;
            s.offset[q] = offset[q].ptr;
        }
        s.stride = stride;
        return s;
    }
};

class Engine final : public PairEngine
{
  public:
    Engine(const OperatorDesc& d, const SpaceTable& test, const SpaceTable& trial, Launcher fp64, Launcher far,
           Launcher singular)
        : fp64_(fp64), far_(far), singular_(singular), form_(d.form), nt_(test.nlocal), nr_(trial.nlocal)
    {
        test_.upload(test);
        const bool same = &test == &trial;
        if (!same)
        {
            trial_.upload(trial);
        }
        params_.test = test_.side();
        params_.trial = same ? test_.side() : trial_.side();
        params_.test_cells = test_.cell_side();
        params_.trial_cells = same ? test_.cell_side() : trial_.cell_side();
        for (int q = 0; q < 3; ++q)
        {
            rules_[q].upload(d.singular_rules[q].data(), d.singular_rules[q].size());
            params_.singular_rule[q] = rules_[q].ptr;
            params_.singular_size[q] = int(d.singular_rules[q].size() / 5);
            if (d.singular_rules[q].empty() || test.cells.empty() || trial.cells.empty())
            {
                singular_ = nullptr;
            }
        }
        params_.k_re = d.k_re;
        params_.k_im = d.k_im;
        params_.k2_re = d.k_re * d.k_re - d.k_im * d.k_im;
        params_.k2_im = 2 * d.k_re * d.k_im;
        stride_ = test.nlocal * trial.nlocal * (d.helmholtz ? 2 : 1);
        GPU_CHECK(gpuStreamCreate(&stream_));
        timing_ = env_flag("MESH_BEM_GPU_TIMING", false);
        if (timing_)
        {
            for (auto& e : events_)
            {
                GPU_CHECK(gpuEventCreate(&e));
            }
        }
    }
    ~Engine() override
    {
        if (timing_)
        {
            const char* names[4] = {"far", "mid", "near", "touching"};
            std::fprintf(stderr, "GPU kernel time per rule (form %d, %d x %d):", int(form_), nt_, nr_);
            for (int r = 0; r < 4; ++r)
            {
                std::fprintf(stderr, "  %s %.3fs (%zu pairs)", names[r], seconds_[r], pairs_[r]);
            }
            std::fprintf(stderr, "\n");
            for (auto& e : events_)
            {
                (void)gpuEventDestroy(e);
            }
        }
        (void)gpuStreamDestroy(stream_);
    }
    int result_stride() const override
    {
        return stride_;
    }
    bool singular() const override
    {
        return singular_ != nullptr;
    }
    void submit(const int* test_slots, const int* trial_slots, const size_t count[4]) override
    {
        if (count[3] && !singular_)
        {
            throw std::runtime_error("PairEngine: touching pairs submitted without singular rules");
        }
        const size_t n = count[0] + count[1] + count[2] + count[3];
        n_ = n;
        if (n == 0)
        {
            return;
        }
        host_slots_.reserve(2 * n);
        std::memcpy(host_slots_.ptr, test_slots, n * sizeof(int));
        std::memcpy(host_slots_.ptr + n, trial_slots, n * sizeof(int));
        host_out_.reserve(n * stride_);
        slots_.reserve(2 * n);
        out_.reserve(n * stride_);
        GPU_CHECK(gpuMemcpyAsync(slots_.ptr, host_slots_.ptr, 2 * n * sizeof(int), gpuMemcpyHostToDevice, stream_));
        size_t begin = 0;
        for (int rule = 0; rule < 4; ++rule)
        {
            if (count[rule])
            {
                const Launcher l = rule == 0 ? far_ : (rule == 3 ? singular_ : fp64_);
                if (timing_)
                {
                    GPU_CHECK(gpuEventRecord(events_[0], stream_));
                }
                l(params_, rule, slots_.ptr + begin, slots_.ptr + n + begin, count[rule], out_.ptr + begin * stride_,
                  stream_);
                if (timing_)
                {
                    float ms = 0;
                    GPU_CHECK(gpuEventRecord(events_[1], stream_));
                    GPU_CHECK(gpuEventSynchronize(events_[1]));
                    GPU_CHECK(gpuEventElapsedTime(&ms, events_[0], events_[1]));
                    seconds_[rule] += ms / 1000.0;
                    pairs_[rule] += count[rule];
                }
            }
            begin += count[rule];
        }
        GPU_CHECK(gpuMemcpyAsync(host_out_.ptr, out_.ptr, n * stride_ * sizeof(double), gpuMemcpyDeviceToHost,
                                 stream_));
    }
    const double* wait() override
    {
        if (n_)
        {
            GPU_CHECK(gpuStreamSynchronize(stream_));
        }
        return host_out_.ptr;
    }

  private:
    Launcher fp64_, far_, singular_;
    Form form_;
    int nt_, nr_;
    bool timing_ = false;
    gpuEvent_t events_[2]{};
    double seconds_[4] = {0, 0, 0, 0};
    size_t pairs_[4] = {0, 0, 0, 0};
    SideBuffers test_, trial_;
    DeviceBuffer<double> rules_[3];
    Params params_{};
    int stride_ = 0;
    size_t n_ = 0;
    gpuStream_t stream_{};
    HostBuffer<int> host_slots_;
    HostBuffer<double> host_out_;
    DeviceBuffer<int> slots_;
    DeviceBuffer<double> out_;
};

} // namespace

// ------------------------------------------------------------------------- interface
bool available()
{
    return device().count > 0;
}

bool enabled()
{
    return enabled_flag() && available();
}

void set_enabled(bool on)
{
    enabled_flag() = on;
}

std::string device_info()
{
    return device().info;
}

const char* backend()
{
    return MESH_BEM_GPU_BACKEND;
}

std::size_t min_pairs()
{
    static const std::size_t n = [] {
        const char* v = std::getenv("MESH_BEM_GPU_MIN_PAIRS");
        return v && *v ? std::size_t(std::strtoull(v, nullptr, 10)) : std::size_t(4096);
    }();
    return n;
}

std::unique_ptr<PairEngine> PairEngine::create(const OperatorDesc& desc, const SpaceTable& test,
                                               const SpaceTable& trial)
{
    if (!enabled())
    {
        return nullptr;
    }
    const Launcher fp64 = pick<double>(desc, test.nlocal, trial.nlocal);
    const bool fp32_far = desc.fp32_far || env_flag("MESH_BEM_GPU_FP32_FAR", false);
    const Launcher far = fp32_far ? pick<float>(desc, test.nlocal, trial.nlocal) : fp64;
    const Launcher singular = pick<void>(desc, test.nlocal, trial.nlocal);
    if (!fp64 || !far)
    {
        return nullptr;
    }
    return std::make_unique<Engine>(desc, test, trial, fp64, far, singular);
}

} // namespace mesh_tools::bem::gpu
