/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "PresolveStrategy.h"

#include "../Callback.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include "../Tasks/TaskBoundTighteningCallback.h"
#include "../Tasks/TaskConditional.h"
#include "../Tasks/TaskGoto.h"
#include "../Tasks/TaskPerformFBBT.h"
#include "../Tasks/TaskPresolveFinalize.h"
#include "../Tasks/TaskPresolveInitialPOA.h"
#include "../Tasks/TaskPresolveInitialize.h"
#include "../Tasks/TaskPresolveOBBTRound.h"

#include <utility>

namespace SHOT
{

PresolveStrategy::PresolveStrategy(EnvironmentPtr envPtr, ProblemPtr problem, VectorDouble startingPoint)
    : env(std::move(envPtr)), tasks(std::make_shared<TaskHandler>(env)), record(std::make_shared<PresolveRecord>())
{
    record->problem = std::move(problem);
    record->startingPoint = std::move(startingPoint);

    auto presolveRecord = record;
    auto environment = env;

    auto tInitialPOA = std::make_shared<TaskConditional>(
        env, [environment, presolveRecord]
        { return (TaskPresolveInitialPOA::isUsed(environment, presolveRecord->problem)); },
        std::make_shared<TaskPresolveInitialPOA>(env, presolveRecord), nullptr);
    tasks->addTask(tInitialPOA, "InitialPOA");

    tasks->addTask(std::make_shared<TaskPresolveInitialize>(env, presolveRecord), "Initialize");

    auto tFBBT = std::make_shared<TaskConditional>(
        env, [presolveRecord] { return (presolveRecord->useFBBT); },
        std::make_shared<TaskPerformFBBT>(env, presolveRecord), nullptr);
    tasks->addTask(tFBBT, "FBBT");

    // The rounds of optimality-based bound tightening, each followed by feasibility-based bound tightening if it
    // tightened a bound. Another round, whose relaxation has the envelopes over the tightened bounds, only follows a
    // round that tightened a bound and was not stopped, e.g., by the time limit or a contradiction.
    auto tOBBT = std::make_shared<TaskConditional>(
        env,
        [environment, presolveRecord]
        {
            return (presolveRecord->useOBBT
                && presolveRecord->OBBTRound < environment->settings->getSetting<int>("Presolve.OBBT.MaxRounds"));
        },
        std::make_shared<TaskPresolveOBBTRound>(env, presolveRecord), nullptr);
    tasks->addTask(tOBBT, "OBBT");

    auto tOBBTFBBT = std::make_shared<TaskConditional>(
        env,
        [presolveRecord]
        {
            return (presolveRecord->useOBBT && presolveRecord->useFBBT
                && presolveRecord->numberOfTightenedBoundsInOBBTRound > 0);
        },
        std::make_shared<TaskPerformFBBT>(env, presolveRecord, "Feasibility-based after optimality-based"), nullptr);
    tasks->addTask(tOBBTFBBT, "OBBTFBBT");

    auto tNextOBBTRound = std::make_shared<TaskConditional>(
        env,
        [environment, presolveRecord]
        {
            return (presolveRecord->useOBBT && presolveRecord->numberOfTightenedBoundsInOBBTRound > 0
                && presolveRecord->isOBBTRoundCompleted
                && presolveRecord->problem->numberOfBoundContradictions <= presolveRecord->numberOfContradictionsBefore
                && presolveRecord->OBBTRound < environment->settings->getSetting<int>("Presolve.OBBT.MaxRounds"));
        },
        std::make_shared<TaskGoto>(env, "OBBT", tasks), nullptr);
    tasks->addTask(tNextOBBTRound, "NextOBBTRound");

    // The callbacks are also called when SHOT's bound tightening is disabled
    auto tCallback = std::make_shared<TaskConditional>(
        env, [environment] { return (environment->callbacks->isActive(E_CallbackLocation::BoundTightening)); },
        std::make_shared<TaskBoundTighteningCallback>(env, presolveRecord), nullptr);
    tasks->addTask(tCallback, "Callback");

    auto tCallbackFBBT = std::make_shared<TaskConditional>(
        env,
        [environment, presolveRecord]
        {
            return (presolveRecord->isTightenedByCallback && presolveRecord->useFBBT
                && environment->settings->getSetting<bool>("Presolve.FBBT.UseAfterCallback"));
        },
        std::make_shared<TaskPerformFBBT>(env, presolveRecord, "Feasibility-based after callback"), nullptr);
    tasks->addTask(tCallbackFBBT, "CallbackFBBT");

    tasks->addTask(std::make_shared<TaskPresolveFinalize>(env, presolveRecord), "Finalize");
}

PresolveStrategy::~PresolveStrategy() = default;

void PresolveStrategy::run()
{
    // E.g., bound tightening of the original problem has shown that the problem is infeasible, so tightening the
    // reformulated problem shows nothing more
    if(env->results->isInfeasibilityProven)
        return;

    env->timing->startTimer("Presolve");
    double startTime = env->timing->getElapsedTime("Presolve");

    tasks->run();

    env->timing->stopTimer("Presolve");

    // Also when a task has terminated the task list, e.g., a callback that has terminated SHOT
    auto summary = record->getSummary();
    summary.time = env->timing->getElapsedTime("Presolve") - startTime;

    if(record->problem->properties.isReformulated)
        env->presolveSummary.reformulatedProblem = summary;
    else
        env->presolveSummary.originalProblem = summary;

    env->solutionStatistics.presolveTime = env->timing->getElapsedTime("Presolve");
}

} // namespace SHOT
