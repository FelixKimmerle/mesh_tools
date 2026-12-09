// Explicit instantiations: Helmholtz2 forms.
#include <mesh_bem/assembly/form_evaluator.hpp>
#include <mesh_bem/assembly/inst.hpp>

namespace mesh_tools::bem::inst
{
EvaluatorPtr<cplx> helmholtz2(OperatorKind op, cplx kk, SpacePtr test, SpacePtr trial, const QuadOptions& q)
{
    const Helmholtz2 k(kk);
    switch (op)
    {
    case OperatorKind::SingleLayer:
        return std::make_shared<FormEvaluator<Form<Helmholtz2, FormKind::SL>>>(Form<Helmholtz2, FormKind::SL>{k}, test,
                                                                               trial, q);
    case OperatorKind::DoubleLayer:
        return std::make_shared<FormEvaluator<Form<Helmholtz2, FormKind::DL>>>(Form<Helmholtz2, FormKind::DL>{k}, test,
                                                                               trial, q);
    case OperatorKind::AdjointDoubleLayer:
        return std::make_shared<FormEvaluator<Form<Helmholtz2, FormKind::ADL>>>(Form<Helmholtz2, FormKind::ADL>{k},
                                                                                test, trial, q);
    case OperatorKind::Hypersingular:
        return std::make_shared<FormEvaluator<Form<Helmholtz2, FormKind::HS>>>(Form<Helmholtz2, FormKind::HS>{k}, test,
                                                                               trial, q);
    default:
        throw Error("helmholtz2: operator not available");
    }
}
} // namespace mesh_tools::bem::inst
