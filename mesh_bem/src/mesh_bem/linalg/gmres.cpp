#include "gmres.hpp"

#include <cmath>
#include <cstdio>

namespace mesh_tools::bem
{

namespace
{
// Vector kernels, parallel with OpenMP for long vectors. Complex reductions are done on
// the real and imaginary parts separately (OpenMP has no complex reduction).
constexpr long parallel_threshold = 20000;

template <class T> T dotc(const std::vector<T>& a, const std::vector<T>& b) // a^H b
{
    const long n = long(a.size());
    if constexpr (is_complex_v<T>)
    {
        double re = 0, im = 0;
#pragma omp parallel for reduction(+ : re, im) if (n > parallel_threshold)
        for (long i = 0; i < n; ++i)
        {
            const T p = std::conj(a[i]) * b[i];
            re += p.real();
            im += p.imag();
        }
        return T(re, im);
    }
    else
    {
        double sum = 0;
#pragma omp parallel for reduction(+ : sum) if (n > parallel_threshold)
        for (long i = 0; i < n; ++i)
        {
            sum += a[i] * b[i];
        }
        return sum;
    }
}

template <class T> double nrm(const std::vector<T>& a)
{
    const long n = long(a.size());
    double sum = 0;
#pragma omp parallel for reduction(+ : sum) if (n > parallel_threshold)
    for (long i = 0; i < n; ++i)
    {
        sum += abs2(a[i]);
    }
    return std::sqrt(sum);
}

// y += alpha x
template <class T> void axpy(T alpha, const std::vector<T>& x, std::vector<T>& y)
{
    const long n = long(x.size());
#pragma omp parallel for if (n > parallel_threshold)
    for (long i = 0; i < n; ++i)
    {
        y[i] += alpha * x[i];
    }
}

// Givens rotation zeroing b in (a, b): [c s; -conj(s) c] with real c
template <class T> void givens(const T& a, const T& b, double& c, T& s)
{
    const double na = std::abs(a), nb = std::abs(b);
    if (nb == 0)
    {
        c = 1, s = 0;
        return;
    }
    if (na == 0)
    {
        c = 0, s = conj_if(b) / nb;
        return;
    }
    const double r = std::hypot(na, nb);
    c = na / r;
    s = (a / na) * conj_if(b) / r;
}
} // namespace

template <class T>
GmresResult gmres(const LinearOperator<T>& A, const std::vector<T>& b, std::vector<T>& x, const GmresOptions& opt,
                  const LinearOperator<T>* M)
{
    const int n = A.rows;
    MESH_BEM_CHECK(A.rows == A.cols && int(b.size()) == n, "gmres: shape mismatch");
    if (x.empty())
    {
        x.assign(n, T{});
    }
    GmresResult res;
    const double bnorm = nrm(b);
    if (bnorm == 0)
    {
        std::fill(x.begin(), x.end(), T{});
        res.converged = true;
        return res;
    }
    std::vector<T> r(n), w(n), z(n);
    const int m = opt.restart;
    while (res.iterations < opt.max_iter)
    {
        // r = b - A x
        A.apply(x.data(), r.data());
        for (int i = 0; i < n; ++i)
        {
            r[i] = b[i] - r[i];
        }
        double beta = nrm(r);
        res.residual = beta / bnorm;
        if (res.residual < opt.tol)
        {
            res.converged = true;
            break;
        }
        std::vector<std::vector<T>> V(1, r);
        for (auto& v : V[0])
        {
            v /= beta;
        }
        std::vector<std::vector<T>> H; // columns of the Hessenberg matrix
        std::vector<double> cs;
        std::vector<T> sn, g{T(beta)};
        int j = 0;
        for (; j < m && res.iterations < opt.max_iter; ++j, ++res.iterations)
        {
            // w = A M v_j
            if (M)
            {
                M->apply(V[j].data(), z.data());
                A.apply(z.data(), w.data());
            }
            else
            {
                A.apply(V[j].data(), w.data());
            }
            std::vector<T> h(j + 2);
            for (int i = 0; i <= j; ++i) // modified Gram–Schmidt
            {
                h[i] = dotc(V[i], w);
                axpy(-h[i], V[i], w);
            }
            h[j + 1] = nrm(w);
            // apply the previous rotations to the new column, then a new one
            for (int i = 0; i < j; ++i)
            {
                const T t = cs[i] * h[i] + sn[i] * h[i + 1];
                h[i + 1] = -conj_if(sn[i]) * h[i] + cs[i] * h[i + 1];
                h[i] = t;
            }
            double c;
            T s;
            givens(h[j], h[j + 1], c, s);
            cs.push_back(c);
            sn.push_back(s);
            h[j] = c * h[j] + s * h[j + 1];
            h[j + 1] = 0;
            g.push_back(-conj_if(s) * g[j]);
            g[j] = c * g[j];
            H.push_back(h);
            res.residual = std::abs(g[j + 1]) / bnorm;
            res.history.push_back(res.residual);
            if (opt.verbose)
            {
                std::printf("gmres %4d  %.3e\n", res.iterations + 1, res.residual);
            }
            const double hn = std::abs(H[j][j]);
            if (res.residual < opt.tol || hn == 0)
            {
                ++j, ++res.iterations;
                break;
            }
            V.emplace_back(w);
            const double wn = nrm(w);
            for (auto& v : V.back())
            {
                v /= wn;
            }
        }
        // solve the triangular system H y = g, x += M V y
        std::vector<T> y(j);
        for (int i = j - 1; i >= 0; --i)
        {
            T s = g[i];
            for (int k = i + 1; k < j; ++k)
            {
                s -= H[k][i] * y[k];
            }
            y[i] = s / H[i][i];
        }
        std::fill(w.begin(), w.end(), T{});
        for (int i = 0; i < j; ++i)
        {
            axpy(y[i], V[i], w);
        }
        if (M)
        {
            M->apply(w.data(), z.data());
            w.swap(z);
        }
        for (int k = 0; k < n; ++k)
        {
            x[k] += w[k];
        }
        if (res.residual < opt.tol)
        {
            // confirm with the true residual
            A.apply(x.data(), r.data());
            for (int i = 0; i < n; ++i)
            {
                r[i] = b[i] - r[i];
            }
            res.residual = nrm(r) / bnorm;
            res.converged = res.residual < 10 * opt.tol;
            break;
        }
    }
    return res;
}

template GmresResult gmres<double>(const LinearOperator<double>&, const std::vector<double>&, std::vector<double>&,
                                   const GmresOptions&, const LinearOperator<double>*);
template GmresResult gmres<cplx>(const LinearOperator<cplx>&, const std::vector<cplx>&, std::vector<cplx>&,
                                 const GmresOptions&, const LinearOperator<cplx>*);

} // namespace mesh_tools::bem
