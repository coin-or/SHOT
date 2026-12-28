/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveInitialize.h"

#include "../Callback.h"
#include "../Enums.h"
#include "../Output.h"
#include "../Settings.h"

#include "../Model/Problem.h"
#include "../Model/ScopedArtificialBoundRelaxation.h"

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

    record->useFBBT = env->settings->getSetting<bool>("Presolve.FeasibilityBased.Use");

    // Optimality-based bound tightening of the reformulated problem tightens the auxiliary variables of the
    // reformulations, whose bounds are otherwise only from feasibility-based bound tightening
    record->useOBBT = env->settings->getSetting<bool>("Presolve.OptimalityBased.Use")
        && (!problem->properties.isReformulated
            || env->settings->getSetting<bool>("Presolve.OptimalityBased.ReformulatedProblem"))
        && problem->properties.numberOfNonlinearVariables > 0;

    record->numberOfContradictionsBefore = problem->numberOfBoundContradictions;
    problem->firstBoundContradiction.reset();

    // The reductions change the structure of the problem, which is only allowed in the presolved problem when it is a
    // copy, and not in the problem given by the user or in the reformulated problem, which has its own reformulations
    bool isPresolvedCopy = !record->isDuringSolution && !problem->properties.isReformulated
        && problem == env->presolvedProblem && problem != env->problem;

    record->useFoldFixedVariables
        = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.FoldFixedVariables.Use");
    record->useRedundantConstraints
        = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.RedundantConstraints.Use");
    record->useBigM = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.BigM.Use");
    record->useProbing = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.Probing.Use");
    record->useProportionalVariables
        = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.ProportionalVariables.Use");
    record->useDefinedExpressions
        = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.DefinedExpressions.Use");

    // A bound or a cut on a variable substituted by a nonlinear definition, given by a callback in the variables of the
    // original problem, cannot be translated to the variables that replaced it
    bool isSubstitutionUsed = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.Substitution.Use");
    bool hasCallbackOnEliminatedVariables = env->callbacks->isActive(E_CallbackLocation::BoundTightening)
        || env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection);

    record->useSubstitution = isSubstitutionUsed && !hasCallbackOnEliminatedVariables;

    // Moving a variable of the objective onto its defining constraint removes the feasible points not on it, which are
    // worse. It is only used when the objective is asked for as an objective function and not as an epigraph.
    record->useOneSidedSubstitution = record->useSubstitution
        && env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.EpigraphStrategy")
            == static_cast<int>(ES_ObjectiveEpigraphStrategy::ObjectiveFunction)
        && env->settings->getSetting<int>("Presolve.DualReductions")
            != static_cast<int>(ES_PresolveDualReductions::None);

    if(record->useSubstitution)
    {
        record->initialBounds.clear();
        record->initialBounds.reserve(problem->allVariables.size());

        for(auto& V : problem->allVariables)
        {
            record->initialBounds.emplace_back(V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound,
                V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
        }
    }

    if(isSubstitutionUsed && hasCallbackOnEliminatedVariables)
    {
        env->output->outputInfo("  Substitution in presolve is not used, since a callback for bound tightening or "
                                "hyperplane selection is active.");
    }

    // The callbacks reduce the same problem as SHOT's reductions
    record->useCallback = isPresolvedCopy && env->callbacks->isActive(E_CallbackLocation::Presolve);

    // Fixing a variable by monotonicity removes feasible points, which can be the only ones that fulfil the cuts of a
    // hyperplane selection callback, since presolve does not know them
    bool isMonotonicityUsed = isPresolvedCopy && env->settings->getSetting<bool>("Presolve.Monotonicity.Use")
        && env->settings->getSetting<int>("Presolve.DualReductions")
            != static_cast<int>(ES_PresolveDualReductions::None);
    bool hasCallbackWithConstraints = env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection);

    record->useMonotonicity = isMonotonicityUsed && !hasCallbackWithConstraints;

    if(isMonotonicityUsed && hasCallbackWithConstraints)
    {
        env->output->outputInfo(
            "  Fixing variables by monotonicity in presolve is not used, since a callback for hyperplane selection is "
            "active.");
    }

    if(!record->useFBBT)
        return;

    // Updating implicit variable bounds from signomials and nonlinear expressions
    auto infiniteInterval = Interval(-SHOT_DBL_MAX, SHOT_DBL_MAX);
    ScopedArtificialBoundRelaxation artificialBoundRelaxation(problem);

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

    // Feasibility-based bound tightening does not use an element of a signomial term in a constraint if the bounds of
    // the other elements contain zero, so the domains of the powers, e.g., x >= 0 for x^0.5, are used here
    for(auto& C : problem->nonlinearConstraints)
    {
        for(auto& ST : C->signomialTerms)
        {
            for(auto& SE : ST->elements)
                SE->tightenBounds(infiniteInterval);
        }
    }
}

std::string TaskPresolveInitialize::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
