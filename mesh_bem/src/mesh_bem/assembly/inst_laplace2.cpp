// Explicit instantiations: 2D Laplace forms on segments.
#include <mesh_bem/assembly/form_evaluator.hpp>
#include <mesh_bem/assembly/inst.hpp>

namespace mesh_tools::bem::inst
{
EvaluatorPtr<double> laplace2(OperatorKind op, SpacePtr test, SpacePtr trial, const QuadOptions& q)
{
    const Laplace2 k{};
    switch (op)
    {
    case OperatorKind::SingleLayer:
        return std::make_shared<FormEvaluator<Form<Laplace2, FormKind::SL>>>(Form<Laplace2, FormKind::SL>{k}, test,
                                                                             trial, q);
    case OperatorKind::DoubleLayer:
        return std::make_shared<FormEvaluator<Form<Laplace2, FormKind::DL>>>(Form<Laplace2, FormKind::DL>{k}, test,
                                                                             trial, q);
    case OperatorKind::AdjointDoubleLayer:
        return std::make_shared<FormEvaluator<Form<Laplace2, FormKind::ADL>>>(Form<Laplace2, FormKind::ADL>{k}, test,
                                                                              trial, q);
    case OperatorKind::Hypersingular:
        return std::make_shared<FormEvaluator<Form<Laplace2, FormKind::HS>>>(Form<Laplace2, FormKind::HS>{k}, test,
                                                                             trial, q);
    default:
        throw Error("laplace2: operator not available");
    }
}
} // namespace mesh_tools::bem::inst
