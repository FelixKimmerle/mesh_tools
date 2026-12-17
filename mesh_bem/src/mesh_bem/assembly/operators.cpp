#include <memory>
#include <mesh_bem/assembly/basis.hpp>
#include <mesh_bem/assembly/inst.hpp>
#include <mesh_bem/quadrature/rules.hpp>

#include <map>

namespace mesh_tools::bem
{

std::string to_string(OperatorKind k)
{
    switch (k)
    {
    case OperatorKind::SingleLayer:
        return "single_layer";
    case OperatorKind::DoubleLayer:
        return "double_layer";
    case OperatorKind::AdjointDoubleLayer:
        return "adjoint_double_layer";
    case OperatorKind::Hypersingular:
        return "hypersingular";
    case OperatorKind::MaxwellEFIE:
        return "maxwell_efie";
    case OperatorKind::MaxwellMFIE:
        return "maxwell_mfie";
    case OperatorKind::VectorSingleLayer:
        return "vector_single_layer";
    }
    return "?";
}

OperatorKind operator_kind_from_string(const std::string& s)
{
    for (auto k : {OperatorKind::SingleLayer, OperatorKind::DoubleLayer, OperatorKind::AdjointDoubleLayer,
                   OperatorKind::Hypersingular, OperatorKind::MaxwellEFIE, OperatorKind::MaxwellMFIE,
                   OperatorKind::VectorSingleLayer})
    {
        if (to_string(k) == s)
        {
            return k;
        }
    }
    static const std::map<std::string, OperatorKind> alias = {
        {"V", OperatorKind::SingleLayer},         {"K", OperatorKind::DoubleLayer},
        {"Kp", OperatorKind::AdjointDoubleLayer}, {"W", OperatorKind::Hypersingular},
        {"efie", OperatorKind::MaxwellEFIE},      {"mfie", OperatorKind::MaxwellMFIE}};
    auto it = alias.find(s);
    if (it != alias.end())
    {
        return it->second;
    }
    throw Error("unknown operator '" + s + "'");
}

EvaluatorPtr<double> make_real_operator(const OperatorSpec& spec, SpacePtr test, SpacePtr trial)
{
    MESH_BEM_CHECK(spec.kernel == KernelKind::Laplace, "only Laplace operators are real");
    if (test->mesh->dim == 2)
    {
        return inst::laplace2(spec.op, test, trial, spec.quad);
    }
    return inst::laplace3(spec.op, test, trial, spec.quad);
}

namespace
{
class ComplexView final : public Evaluator<cplx>
{
  public:
    explicit ComplexView(EvaluatorPtr<double> e) : e_(std::move(e))
    {
    }
    int rows() const override
    {
        return e_->rows();
    }
    int cols() const override
    {
        return e_->cols();
    }
    const Space& test_space() const override
    {
        return e_->test_space();
    }
    const Space& trial_space() const override
    {
        return e_->trial_space();
    }
    void block(std::span<const int> I, std::span<const int> J, cplx* out) const override
    {
        std::vector<double> tmp(I.size() * J.size());
        e_->block(I, J, tmp.data());
        for (size_t i = 0; i < tmp.size(); ++i)
        {
            out[i] = tmp[i];
        }
    }
    Matrix<cplx> dense() const override
    {
        return to_complex(e_->dense());
    }
    void local_matrix(int test_slot, int trial_slot, cplx* out) const override
    {
        double values[16];
        e_->local_matrix(test_slot, trial_slot, values);
        const int count = test_space().nlocal(test_slot) * trial_space().nlocal(trial_slot);
        for (int i = 0; i < count; ++i)
        {
            out[i] = values[i];
        }
    }
    void local_matrices(std::span<const SlotPair> pairs, cplx* out) const override
    {
        // uninitialised: local_matrices writes every entry that is read below
        const auto values = std::make_unique_for_overwrite<double[]>(pairs.size() * local_matrix_capacity);
        e_->local_matrices(pairs, values.get());
        const std::ptrdiff_t n = std::ptrdiff_t(pairs.size());
#pragma omp parallel for schedule(static)
        for (std::ptrdiff_t k = 0; k < n; ++k)
        {
            const int count = test_space().nlocal(pairs[k].test) * trial_space().nlocal(pairs[k].trial);
            const double* src = values.get() + k * local_matrix_capacity;
            cplx* dst = out + k * local_matrix_capacity;
            for (int i = 0; i < count; ++i)
            {
                dst[i] = src[i];
            }
        }
    }
    bool offloads() const override
    {
        return e_->offloads();
    }

  private:
    EvaluatorPtr<double> e_;
};
} // namespace

EvaluatorPtr<cplx> complexify(EvaluatorPtr<double> e)
{
    return std::make_shared<ComplexView>(std::move(e));
}

EvaluatorPtr<cplx> make_complex_operator(const OperatorSpec& spec, SpacePtr test, SpacePtr trial)
{
    if (spec.op == OperatorKind::MaxwellEFIE || spec.op == OperatorKind::MaxwellMFIE ||
        (spec.op == OperatorKind::VectorSingleLayer && spec.kernel != KernelKind::Laplace))
    {
        return inst::maxwell3(spec.op, spec.k, test, trial, spec.quad);
    }
    if (spec.kernel == KernelKind::Laplace)
    {
        return complexify(make_real_operator(spec, test, trial));
    }
    if (test->mesh->dim == 2)
    {
        return inst::helmholtz2(spec.op, spec.k, test, trial, spec.quad);
    }
    return inst::helmholtz3(spec.op, spec.k, test, trial, spec.quad);
}

namespace
{
template <class C> void mass_cell(const Space& te, int sx, const Space& tr, int sy, bool twisted, Triplets& out)
{
    const Mesh& m = *te.mesh;
    const int c = te.cells[sx];
    const auto g = cell_geo<C>(m, c);
    const LocalBasis bx = local_basis(te, sx), by = local_basis(tr, sy);
    double A[16] = {};
    const auto rule = [&]() -> std::pair<const std::vector<Vec2>*, const std::vector<double>*> {
        if constexpr (C::type == CellType::Tri3)
        {
            const auto& r = quad::triangle(4);
            return {&r.x, &r.w};
        }
        else if constexpr (C::type == CellType::Quad4)
        {
            const auto& r = quad::square(3);
            return {&r.x, &r.w};
        }
        else
        {
            static const quad::Rule2D r = [] {
                quad::Rule2D q;
                const auto& g1 = quad::gauss_legendre(3);
                for (size_t i = 0; i < g1.size(); ++i)
                {
                    q.x.push_back(vec2(g1.x[i], 0)), q.w.push_back(g1.w[i]);
                }
                return q;
            }();
            return {&r.x, &r.w};
        }
    }();
    BasisAt vx, vy;
    for (size_t k = 0; k < rule.first->size(); ++k)
    {
        const Vec2 xi = (*rule.first)[k];
        const PointGeo p = g.eval(xi);
        eval_basis<C>(bx, xi, p, vx);
        eval_basis<C>(by, xi, p, vy);
        const double w = (*rule.second)[k] * p.J;
        for (int i = 0; i < bx.n; ++i)
        {
            for (int j = 0; j < by.n; ++j)
            {
                double v;
                if (te.is_vector() && tr.is_vector())
                {
                    v = twisted ? dot(vx.vec[i], cross(vy.vec[j], p.n)) : dot(vx.vec[i], vy.vec[j]);
                }
                else
                {
                    v = vx.val[i] * vy.val[j];
                }
                A[i * by.n + j] += w * v;
            }
        }
    }
    for (int i = 0; i < bx.n; ++i)
    {
        for (int j = 0; j < by.n; ++j)
        {
            if (bx.dof[i] >= 0 && by.dof[j] >= 0 && A[i * by.n + j] != 0)
            {
                out.r.push_back(bx.dof[i]);
                out.c.push_back(by.dof[j]);
                out.v.push_back(A[i * by.n + j]);
            }
        }
    }
}
} // namespace

Triplets mass_matrix(const Space& te, const Space& tr, bool twisted)
{
    MESH_BEM_CHECK(te.mesh == tr.mesh, "mass matrix: spaces on different meshes");
    MESH_BEM_CHECK(te.is_vector() == tr.is_vector(), "mass matrix: scalar x vector space");
    Triplets t;
    t.rows = te.ndofs;
    t.cols = tr.ndofs;
    for (size_t sx = 0; sx < te.cells.size(); ++sx)
    {
        const int c = te.cells[sx];
        const int sy = tr.slot_of_cell[c];
        if (sy < 0)
        {
            continue;
        }
        switch (te.mesh->types[c])
        {
        case CellType::Seg2:
            mass_cell<Seg2>(te, int(sx), tr, sy, twisted, t);
            break;
        case CellType::Tri3:
            mass_cell<Tri3>(te, int(sx), tr, sy, twisted, t);
            break;
        case CellType::Quad4:
            mass_cell<Quad4>(te, int(sx), tr, sy, twisted, t);
            break;
        }
    }
    return t;
}

} // namespace mesh_tools::bem
