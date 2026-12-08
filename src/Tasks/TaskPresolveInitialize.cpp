/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveInitialize.h"

#include "../Enums.h"
#include "../Output.h"
#include "../Settings.h"

#include "../Model/Problem.h"

namespace SHOT
{

TaskPresolveInitialize::TaskPresolveInitialize(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
{
}

TaskPresolveInitialize::~TaskPresolveInitialize() = default;

void TaskPresolveInitialize::run()
{
    auto& problem = record->problem;

    bool isSolvedByMIPSolver = TaskPresolveInitialize::isSolvedByMIPSolver(env, problem);

    record->useFBBT = env->settings->getSetting<bool>("Presolve.FeasibilityBased.Use") && !isSolvedByMIPSolver;

    // Optimality-based bound tightening of the reformulated problem tightens the auxiliary variables of the
    // reformulations, whose bounds are otherwise only from feasibility-based bound tightening
    record->useOBBT = env->settings->getSetting<bool>("Presolve.OptimalityBased.Use") && !isSolvedByMIPSolver
        && (!problem->properties.isReformulated
            || env->settings->getSetting<bool>("Presolve.OptimalityBased.ReformulatedProblem"))
        && problem->properties.numberOfNonlinearVariables > 0;

    record->numberOfContradictionsBefore = problem->numberOfBoundContradictions;

    // The reductions change the structure of the problem, which is only allowed in the presolved problem when it is a
    // copy, and not in the problem given by the user or in the reformulated problem, which has its own reformulations
    bool isPresolvedCopy = !record->isDuringSolution && !problem->properties.isReformulated
        && problem == env->presolvedProblem && problem != env->problem;

    record->useFoldFixedVariables
        = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.FoldFixedVariables.Use");
    record->useRedundantConstraints
        = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.RedundantConstraints.Use");
    record->useBigM = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.BigM.Use");
    record->useProportionalVariables
        = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.ProportionalVariables.Use");

    // Fixing a variable by monotonicity removes feasible points
    record->useMonotonicity = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.Monotonicity.Use")
        && env->settings->getSetting<int>("Presolve.DualReductions")
            != static_cast<int>(ES_PresolveDualReductions::None);

    if(!record->useFBBT)
        return;

    // Updating implicit variable bounds from signomials and nonlinear expressions
    auto infiniteInterval = Interval(-SHOT_DBL_MAX, SHOT_DBL_MAX);

    if(problem->objectiveFunction->properties.hasSignomialTerms)
    {
        for(auto& ST :
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(problem->objectiveFunction)->signomialTerms)
        {
            for(auto& SE : ST->elements)
                SE->tightenBounds(infiniteInterval);
        }
    }

    if(problem->objectiveFunction->properties.hasNonlinearExpression)
    {
        std::dynamic_pointer_cast<NonlinearObjectiveFunction>(problem->objectiveFunction)
            ->nonlinearExpression->tightenBounds(infiniteInterval);
    }
}

bool TaskPresolveInitialize::isSolvedByMIPSolver(EnvironmentPtr env, ProblemPtr problem)
{
    auto quadraticStrategy = static_cast<ES_QuadraticProblemStrategy>(
        env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"));

    return (problem->properties.isLPProblem || problem->properties.isMILPProblem
        || (problem->properties.isMIQPProblem && quadraticStrategy != ES_QuadraticProblemStrategy::Nonlinear)
        || (problem->properties.isMIQCQPProblem && quadraticStrategy != ES_QuadraticProblemStrategy::Nonlinear));
}

std::string TaskPresolveInitialize::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
