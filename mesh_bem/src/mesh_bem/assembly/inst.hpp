#pragma once
// Factories implemented in the explicit instantiation units. Each inst_*.cpp compiles
// one family of forms; adding a kernel means adding one such file.
#include <mesh_bem/assembly/evaluator.hpp>

namespace mesh_tools::bem::inst
{
EvaluatorPtr<double> laplace3(OperatorKind op, SpacePtr test, SpacePtr trial, const QuadOptions& q);
EvaluatorPtr<cplx> helmholtz3(OperatorKind op, cplx k, SpacePtr test, SpacePtr trial, const QuadOptions& q);
EvaluatorPtr<cplx> maxwell3(OperatorKind op, cplx k, SpacePtr test, SpacePtr trial, const QuadOptions& q);
EvaluatorPtr<double> laplace2(OperatorKind op, SpacePtr test, SpacePtr trial, const QuadOptions& q);
EvaluatorPtr<cplx> helmholtz2(OperatorKind op, cplx k, SpacePtr test, SpacePtr trial, const QuadOptions& q);
} // namespace mesh_tools::bem::inst
