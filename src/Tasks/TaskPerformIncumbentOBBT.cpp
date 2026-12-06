/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPerformIncumbentOBBT.h"

#include "../Output.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Timing.h"

#include "../Model/OBBTRelaxation.h"
#include "../Model/Problem.h"

#include "TaskConditional.h"
#include "TaskPerformFBBT.h"
#include "TaskPresolveOBBTRound.h"
#include "TaskPushBoundsToDualProblem.h"
#include "TaskSequential.h"

#include <cmath>

namespace SHOT
{

TaskPerformIncumbentOBBT::TaskPerformIncumbentOBBT(EnvironmentPtr envPtr)
    : TaskBase(envPtr), record(std::make_shared<PresolveRecord>())
{
    auto tPerformFBBT = std::make_shared<TaskPerformFBBT>(env, record, "Feasibility-based after optimality-based");

    auto tightenBoundsSequence = std::make_shared<TaskSequential>(env);
    tightenBoundsSequence->addTasks({ std::make_shared<TaskPresolveOBBTRound>(env, record),
        std::make_shared<TaskConditional>(
            env, [this] { return (record->useFBBT && record->numberOfTightenedBoundsInOBBTRound > 0); }, tPerformFBBT,
            nullptr),
        std::make_shared<TaskPushBoundsToDualProblem>(env, record) });
    tightenBounds = tightenBoundsSequence;

    // Bound tightening before the solution process has used this cutoff already, if it had one. An objective bound
    // from feasibility-based bound tightening is also a cutoff of the dual problems, but it is not used there.
    if(env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.Use"))
        lastCutoff = getCutoff();
}

TaskPerformIncumbentOBBT::~TaskPerformIncumbentOBBT() = default;

void TaskPerformIncumbentOBBT::run()
{
    if(!env->results->hasPrimalSolution()
        || numberOfRuns >= env->settings->getSetting<int>("Model.BoundTightening.OptimalityBased.Incumbent.MaxRuns"))
        return;

    auto givenCutoff = getCutoff();

    if(!givenCutoff)
        return;

    double cutoff = *givenCutoff;

    if(lastCutoff)
    {
        double improvement
            = env->problem->objectiveFunction->properties.isMinimize ? *lastCutoff - cutoff : cutoff - *lastCutoff;

        // The same measure as the relative objective gap
        if(improvement
            < env->settings->getSetting<double>("Model.BoundTightening.OptimalityBased.Incumbent.MinImprovement")
                * (1e-10 + std::abs(cutoff)))
            return;
    }

    env->timing->startTimer("BoundTightening");

    numberOfRuns++;
    lastCutoff = cutoff;

    env->output->outputDebug(fmt::format(
        "        Performing optimality-based bound tightening again, since the primal bound has improved to {}.",
        cutoff));

    // The record of the earlier run is replaced, so that the tasks start from the beginning
    *record = PresolveRecord();
    record->problem = env->presolvedProblem;
    record->cutoff = cutoff;
    record->isSummaryShown = false;
    record->useFBBT = env->settings->getSetting<bool>("Model.BoundTightening.FeasibilityBased.Use");
    record->useOBBT = true;
    record->numberOfContradictionsBefore = record->problem->numberOfBoundContradictions;

    tightenBounds->run();

    env->timing->stopTimer("BoundTightening");

    // A row in the iteration output, like those of the primal NLP problems
    env->report->outputIterationDetail(numberOfRuns, "OBBT", env->timing->getElapsedTime("Total"),
        record->numberOfTightenedVariablesInOBBTRound, record->numberOfUpdatedDualVariables,
        env->results->getCurrentDualBound(), env->results->getPrimalBound(),
        env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap(), NAN, -1, NAN,
        E_IterationLineType::BoundTightening, true);
}

std::optional<double> TaskPerformIncumbentOBBT::getCutoff()
{
    bool isMinimize = env->problem->objectiveFunction->properties.isMinimize;
    std::optional<double> cutoff;

    if(env->results->hasPrimalSolution())
        cutoff = env->results->getPrimalBound();

    if(env->settings->getSetting<bool>("Dual.MIP.CutOff.UseInitialValue"))
    {
        double initialValue = env->settings->getSetting<double>("Dual.MIP.CutOff.InitialValue");

        if(!cutoff || (isMinimize ? initialValue < *cutoff : initialValue > *cutoff))
            cutoff = initialValue;
    }

    if(cutoff && std::abs(*cutoff) >= OBBTRelaxation::infiniteBound)
        cutoff.reset();

    return (cutoff);
}

bool TaskPerformIncumbentOBBT::isUsed(EnvironmentPtr env)
{
    return (env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.Incumbent.Use")
        && env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.UseObjectiveCutoff")
        && env->problem->properties.numberOfNonlinearVariables > 0);
}

std::string TaskPerformIncumbentOBBT::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
