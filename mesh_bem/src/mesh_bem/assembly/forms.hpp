#pragma once
// Galerkin bilinear forms: the integrand for one pair of points (x on the test cell,
// y on the trial cell). A form adds w * k(x, y, phi_i(x), psi_j(y)) to A[i * ny + j].
//
//   SL    single layer            G phi psi
//   DL    double layer            dG/dn_y phi psi
//   ADL   adjoint double layer    dG/dn_x phi psi
//   HS    hypersingular (integrated by parts, Nedelec):
//                                 G (curl phi . curl psi - k^2 n_x.n_y phi psi)
//   EFIE  Maxwell single layer    G (k^2 phi.psi - div phi div psi)        (RWG)
//   MFIE  Maxwell double layer    grad_x G . (psi(y) x phi(x))             (RWG)
//   VSL   vector single layer     G phi . psi                              (RWG)
#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/kernel/kernels.hpp>

namespace mesh_tools::bem
{

enum class FormKind
{
    SL,
    DL,
    ADL,
    HS,
    EFIE,
    MFIE,
    VSL
};

inline const char* form_name(FormKind kind)
{
    switch (kind)
    {
    case FormKind::SL:
        return "single layer";
    case FormKind::DL:
        return "double layer";
    case FormKind::ADL:
        return "adjoint double layer";
    case FormKind::HS:
        return "hypersingular";
    case FormKind::EFIE:
        return "Maxwell EFIE";
    case FormKind::MFIE:
        return "Maxwell MFIE";
    case FormKind::VSL:
        return "vector single layer";
    }
    return "?";
}

// One bilinear form for one kernel. `operator()` is called once per quadrature point pair
// (x on the test cell, y on the trial cell) and adds
//     weight * k(x, y, phi_i(x), psi_j(y))     to   local_matrix[i * num_trial + j]
// for all local test functions i and trial functions j.
//
// Notation (as in the kernels, kernel/kernels.hpp):
//     d = x - y,  r = |d|,  G(r) the fundamental solution,
//     dG_over_r = G'(r) / r  so that  grad_x G = dG_over_r * d  and  grad_y G = -dG_over_r * d
template <class Kernel, FormKind Kind> struct Form
{
    using kernel_type = Kernel;
    using T = typename Kernel::T; // double (Laplace) or complex (Helmholtz)
    static constexpr FormKind kind = Kind;
    static constexpr int dim = Kernel::dim;
    Kernel kernel;

    void operator()(const PointGeo& x, const PointGeo& y, const BasisAt& test, const BasisAt& trial, double weight,
                    T* local_matrix) const
    {
        const Vec3 d = x.x - y.x;
        const double r = norm(d);
        // Graded singular rules can place points so close that x - y cancels to zero in
        // floating point; such points carry negligible weight.
        if (r == 0.0)
        {
            return;
        }
        T G, dG_over_r;
        kernel.eval(r, G, dG_over_r);
        const int num_test = test.n, num_trial = trial.n;
        auto entry = [&](int i, int j) -> T& { return local_matrix[i * num_trial + j]; };

        if constexpr (Kind == FormKind::SL)
        {
            // single layer:  G(x, y) phi(x) psi(y)
            const T factor = weight * G;
            for (int i = 0; i < num_test; ++i)
            {
                for (int j = 0; j < num_trial; ++j)
                {
                    entry(i, j) += factor * (test.val[i] * trial.val[j]);
                }
            }
        }
        else if constexpr (Kind == FormKind::DL)
        {
            // double layer:  dG/dn_y = n_y . grad_y G = -dG_over_r (d . n_y)
            const T factor = -weight * dG_over_r * dot(d, y.n);
            for (int i = 0; i < num_test; ++i)
            {
                for (int j = 0; j < num_trial; ++j)
                {
                    entry(i, j) += factor * (test.val[i] * trial.val[j]);
                }
            }
        }
        else if constexpr (Kind == FormKind::ADL)
        {
            // adjoint double layer:  dG/dn_x = dG_over_r (d . n_x)
            const T factor = weight * dG_over_r * dot(d, x.n);
            for (int i = 0; i < num_test; ++i)
            {
                for (int j = 0; j < num_trial; ++j)
                {
                    entry(i, j) += factor * (test.val[i] * trial.val[j]);
                }
            }
        }
        else if constexpr (Kind == FormKind::HS)
        {
            // hypersingular operator after integration by parts (Nedelec 1982):
            //   G [ curl_G phi(x) . curl_G psi(y) - k^2 (n_x . n_y) phi(x) psi(y) ]
            // (`vec` holds the surface curl of scalar basis functions, 2D: d/ds)
            const T factor = weight * G;
            const T normal_factor = factor * kernel.k2 * dot(x.n, y.n);
            for (int i = 0; i < num_test; ++i)
            {
                for (int j = 0; j < num_trial; ++j)
                {
                    entry(i, j) +=
                        factor * dot(test.vec[i], trial.vec[j]) - normal_factor * (test.val[i] * trial.val[j]);
                }
            }
        }
        else if constexpr (Kind == FormKind::EFIE)
        {
            // Maxwell single layer ("EFIE" form):  G [ k^2 phi . psi - div phi div psi ]
            const T factor = weight * G;
            const T vector_factor = factor * kernel.k2;
            for (int i = 0; i < num_test; ++i)
            {
                for (int j = 0; j < num_trial; ++j)
                {
                    entry(i, j) +=
                        vector_factor * dot(test.vec[i], trial.vec[j]) - factor * (test.div[i] * trial.div[j]);
                }
            }
        }
        else if constexpr (Kind == FormKind::VSL)
        {
            // vector single layer:  G phi . psi
            const T factor = weight * G;
            for (int i = 0; i < num_test; ++i)
            {
                for (int j = 0; j < num_trial; ++j)
                {
                    entry(i, j) += factor * dot(test.vec[i], trial.vec[j]);
                }
            }
        }
        else if constexpr (Kind == FormKind::MFIE)
        {
            // Maxwell double layer ("MFIE" form):  grad_x G . (psi(y) x phi(x))
            const T factor = weight * dG_over_r;
            for (int i = 0; i < num_test; ++i)
            {
                for (int j = 0; j < num_trial; ++j)
                {
                    entry(i, j) += factor * dot(d, cross(trial.vec[j], test.vec[i]));
                }
            }
        }
    }
};

} // namespace mesh_tools::bem
