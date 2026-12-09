// Explicit instantiations: 3D Laplace forms on {Tri3, Quad4}^2.
#include <mesh_bem/assembly/form_evaluator.hpp>
#include <mesh_bem/assembly/inst.hpp>

namespace mesh_tools::bem::inst
{
EvaluatorPtr<double> laplace3(OperatorKind op, SpacePtr test, SpacePtr trial, const QuadOptions& q)
{
    const Laplace3 k{};
    switch (op)
    {
    case OperatorKind::SingleLayer:
        return std::make_shared<FormEvaluator<Form<Laplace3, FormKind::SL>>>(Form<Laplace3, FormKind::SL>{k}, test,
                                                                             trial, q);
    case OperatorKind::DoubleLayer:
        return std::make_shared<FormEvaluator<Form<Laplace3, FormKind::DL>>>(Form<Laplace3, FormKind::DL>{k}, test,
                                                                             trial, q);
    case OperatorKind::AdjointDoubleLayer:
        return std::make_shared<FormEvaluator<Form<Laplace3, FormKind::ADL>>>(Form<Laplace3, FormKind::ADL>{k}, test,
                                                                              trial, q);
    case OperatorKind::Hypersingular:
        return std::make_shared<FormEvaluator<Form<Laplace3, FormKind::HS>>>(Form<Laplace3, FormKind::HS>{k}, test,
                                                                             trial, q);
    case OperatorKind::VectorSingleLayer:
        return std::make_shared<FormEvaluator<Form<Laplace3, FormKind::VSL>>>(Form<Laplace3, FormKind::VSL>{k}, test,
                                                                              trial, q);
    default:
        throw Error("laplace3: operator not available");
    }
}
} // namespace mesh_tools::bem::inst
