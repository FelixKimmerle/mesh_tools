// Explicit instantiations: Maxwell (EFIE / MFIE) forms and the vector single layer on RWG,
// complex wave number.
#include <mesh_bem/assembly/form_evaluator.hpp>
#include <mesh_bem/assembly/inst.hpp>

namespace mesh_tools::bem::inst
{
EvaluatorPtr<cplx> maxwell3(OperatorKind op, cplx kk, SpacePtr test, SpacePtr trial, const QuadOptions& q)
{
    MESH_BEM_CHECK(test->kind == SpaceKind::RWG && trial->kind == SpaceKind::RWG, "Maxwell operators need RWG spaces");
    const Helmholtz3 k(kk);
    if (op == OperatorKind::MaxwellEFIE)
    {
        return std::make_shared<FormEvaluator<Form<Helmholtz3, FormKind::EFIE>>>(Form<Helmholtz3, FormKind::EFIE>{k},
                                                                                 test, trial, q);
    }
    if (op == OperatorKind::MaxwellMFIE)
    {
        return std::make_shared<FormEvaluator<Form<Helmholtz3, FormKind::MFIE>>>(Form<Helmholtz3, FormKind::MFIE>{k},
                                                                                 test, trial, q);
    }
    if (op == OperatorKind::VectorSingleLayer)
    {
        // Helmholtz vector single layer G_k phi . psi (A^kappa of the E-based eddy current coupling)
        return std::make_shared<FormEvaluator<Form<Helmholtz3, FormKind::VSL>>>(Form<Helmholtz3, FormKind::VSL>{k},
                                                                                test, trial, q);
    }
    throw Error("maxwell3: operator not available");
}
} // namespace mesh_tools::bem::inst
