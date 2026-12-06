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

    auto quadraticStrategy = static_cast<ES_QuadraticProblemStrategy>(
        env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"));

    // Do not do bound tightening on problems solved by MIP solver
    bool isSolvedByMIPSolver = problem->properties.isLPProblem || problem->properties.isMILPProblem
        || (problem->properties.isMIQPProblem && quadraticStrategy != ES_QuadraticProblemStrategy::Nonlinear)
        || (problem->properties.isMIQCQPProblem && quadraticStrategy != ES_QuadraticProblemStrategy::Nonlinear);

    record->useFBBT
        = env->settings->getSetting<bool>("Model.BoundTightening.FeasibilityBased.Use") && !isSolvedByMIPSolver;

    // Optimality-based bound tightening of the reformulated problem tightens the auxiliary variables of the
    // reformulations, whose bounds are otherwise only from feasibility-based bound tightening
    record->useOBBT = env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.Use")
        && !isSolvedByMIPSolver
        && (!problem->properties.isReformulated
            || env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.ReformulatedProblem"))
        && problem->properties.numberOfNonlinearVariables > 0;

    if(record->useFBBT || record->useOBBT || env->callbacks->isActive(E_CallbackLocation::BoundTightening))
    {
        env->output->outputInfo("");
        env->output->outputInfo(problem->properties.isReformulated
                ? " Performing bound tightening on reformulated problem."
                : " Performing bound tightening on original problem.");
    }

    record->numberOfContradictionsBefore = problem->numberOfBoundContradictions;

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

std::string TaskPresolveInitialize::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
