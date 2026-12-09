// Explicit instantiations: Helmholtz3 forms.
#include <mesh_bem/assembly/form_evaluator.hpp>
#include <mesh_bem/assembly/inst.hpp>

namespace mesh_tools::bem::inst
{
EvaluatorPtr<cplx> helmholtz3(OperatorKind op, cplx kk, SpacePtr test, SpacePtr trial, const QuadOptions& q)
{
    const Helmholtz3 k(kk);
    switch (op)
    {
    case OperatorKind::SingleLayer:
        return std::make_shared<FormEvaluator<Form<Helmholtz3, FormKind::SL>>>(Form<Helmholtz3, FormKind::SL>{k}, test,
                                                                               trial, q);
    case OperatorKind::DoubleLayer:
        return std::make_shared<FormEvaluator<Form<Helmholtz3, FormKind::DL>>>(Form<Helmholtz3, FormKind::DL>{k}, test,
                                                                               trial, q);
    case OperatorKind::AdjointDoubleLayer:
        return std::make_shared<FormEvaluator<Form<Helmholtz3, FormKind::ADL>>>(Form<Helmholtz3, FormKind::ADL>{k},
                                                                                test, trial, q);
    case OperatorKind::Hypersingular:
        return std::make_shared<FormEvaluator<Form<Helmholtz3, FormKind::HS>>>(Form<Helmholtz3, FormKind::HS>{k}, test,
                                                                               trial, q);
    default:
        throw Error("helmholtz3: operator not available");
    }
}
} // namespace mesh_tools::bem::inst
