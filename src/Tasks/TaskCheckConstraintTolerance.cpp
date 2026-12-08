/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskCheckConstraintTolerance.h"

#include "../Enums.h"
#include "../Iteration.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>

namespace SHOT
{

TaskCheckConstraintTolerance::TaskCheckConstraintTolerance(EnvironmentPtr envPtr, std::string taskIDTrue)
    : TaskBase(envPtr), taskIDIfTrue(taskIDTrue)
{
}

TaskCheckConstraintTolerance::~TaskCheckConstraintTolerance() = default;

void TaskCheckConstraintTolerance::run()
{
    auto currIter = env->results->getCurrentIteration();

    if(currIter->solutionPoints.size() == 0)
        return;

    if(env->reformulatedProblem->properties.isMIQPProblem || env->reformulatedProblem->properties.isQPProblem)
        return;

    auto constraintTolerance = env->settings->getSetting<double>("Termination.ConstraintTolerance") + 1e-10;
    auto objectiveTolerance = env->settings->getSetting<double>("Termination.ObjectiveConstraintTolerance") + 1e-10;

    auto objectiveValueDifference
        = std::abs(env->problem->objectiveFunction->calculateValue(currIter->solutionPoints.at(0).point)
            - currIter->objectiveValue);

    // A variable that presolve has substituted by a nonlinear definition makes linear constraints and a linear
    // objective of the original problem nonlinear in the dual problem, so a solution of the dual problem need not
    // fulfil them
    auto& presolvedProblem = env->presolvedProblem;
    bool hasNonlinearDefinitions = presolvedProblem
        && std::any_of(presolvedProblem->eliminatedVariables.begin(), presolvedProblem->eliminatedVariables.end(),
            [](const PresolveSubstitution& S) { return (!S.isAffine()); });

    bool isObjectiveNonlinear
        = env->problem->objectiveFunction->properties.classification >= E_ObjectiveFunctionClassification::Quadratic
        || (hasNonlinearDefinitions
            && presolvedProblem->objectiveFunction->properties.classification
                >= E_ObjectiveFunctionClassification::Quadratic);

    // Checks it the nonlinear objective is fulfilled
    if(isObjectiveNonlinear && objectiveValueDifference > objectiveTolerance)
    {
        env->output->outputDebug(
            fmt::format("        Nonlinear objective termination tolerance not fulfilled. Deviation {} > {}.",
                objectiveValueDifference, objectiveTolerance));
        return;
    }
    else
    {
        env->output->outputDebug(
            fmt::format("        Nonlinear objective termination tolerance fulfilled. Deviation {} <= {}.",
                objectiveValueDifference, objectiveTolerance));
    }

    if(hasNonlinearDefinitions
        && !env->problem->areLinearConstraintsFulfilled(currIter->solutionPoints.at(0).point, constraintTolerance))
    {
        return;
    }

    // Checks if the quadratic constraints are fulfilled to tolerance
    if(!env->problem->areQuadraticConstraintsFulfilled(currIter->solutionPoints.at(0).point, constraintTolerance))
    {
        return;
    }

    // Checks if the nonlinear constraints are fulfilled to tolerance
    if(!env->problem->areNonlinearConstraintsFulfilled(currIter->solutionPoints.at(0).point, constraintTolerance))
    {
        return;
    }

    if(env->problem->properties.isDiscrete)
    {
        if(currIter->solutionStatus == E_ProblemSolutionStatus::Optimal && currIter->isDualProblemDiscrete)
        {
            env->results->terminationReason = E_TerminationReason::ConstraintTolerance;
            env->tasks->setNextTask(taskIDIfTrue);
            env->results->terminationReasonDescription = "Terminated since nonlinear constraint tolerance met.";
        }
    }
    else
    {
        if(currIter->solutionStatus == E_ProblemSolutionStatus::Optimal)
        {
            env->results->terminationReason = E_TerminationReason::ConstraintTolerance;
            env->tasks->setNextTask(taskIDIfTrue);
            env->results->terminationReasonDescription = "Terminated since nonlinear constraint tolerance met.";
        }
    }

    return;
}

std::string TaskCheckConstraintTolerance::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT