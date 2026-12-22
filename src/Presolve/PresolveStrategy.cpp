/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "PresolveStrategy.h"

#include "../Callback.h"
#include "../Debug/RunRecord.h"
#include "../Output.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/OSiLWriter.h"
#include "../Model/Problem.h"

#include "../Tasks/TaskBoundTighteningCallback.h"
#include "../Tasks/TaskConditional.h"
#include "../Tasks/TaskGoto.h"
#include "../Tasks/TaskPerformFeasibilityBasedBoundTightening.h"
#include "../Tasks/TaskPresolveApplyEdits.h"
#include "../Tasks/TaskPresolveFinalize.h"
#include "../Tasks/TaskPresolveFoldFixedVariables.h"
#include "../Tasks/TaskPresolveInitialPOA.h"
#include "../Tasks/TaskPresolveInitialize.h"
#include "../Tasks/TaskPresolveOptimalityBasedBoundTighteningRound.h"
#include "../Tasks/TaskPresolveBigM.h"
#include "../Tasks/TaskPresolveCallback.h"
#include "../Tasks/TaskPresolveMonotonicity.h"
#include "../Tasks/TaskPresolveProbing.h"
#include "../Tasks/TaskPresolveProportionalVariables.h"
#include "../Tasks/TaskPresolveDefinedExpressions.h"
#include "../Tasks/TaskPresolveSubstitution.h"
#include "../Tasks/TaskPresolveRedundantConstraints.h"
#include "../Tasks/TaskPresolveStartRound.h"
#include "../Tasks/TaskSequential.h"

#include <sstream>
#include <utility>

namespace SHOT
{

PresolveStrategy::PresolveStrategy(EnvironmentPtr envPtr, ProblemPtr problem, VectorDouble startingPoint)
    : env(std::move(envPtr))
    , tasks(std::make_shared<TaskHandler>(env, "presolve"))
    , record(std::make_shared<PresolveRecord>())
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
        std::make_shared<TaskPerformFeasibilityBasedBoundTightening>(env, presolveRecord), nullptr);
    tasks->addTask(tFBBT, "FBBT");

    // The rounds of optimality-based bound tightening, each followed by feasibility-based bound tightening if it
    // tightened a bound. Another round, whose relaxation has the envelopes over the tightened bounds, only follows a
    // round that tightened a bound and was not stopped, e.g., by the time limit or a contradiction, and only if SHOT
    // has not been terminated, e.g., by a callback.
    auto tOBBT = std::make_shared<TaskConditional>(
        env,
        [environment, presolveRecord]
        {
            return (presolveRecord->useOBBT
                && presolveRecord->OBBTRound
                    < environment->settings->getSetting<int>("Presolve.OptimalityBased.MaxRounds"));
        },
        std::make_shared<TaskPresolveOptimalityBasedBoundTighteningRound>(env, presolveRecord), nullptr);
    tasks->addTask(tOBBT, "OBBT");

    auto tOBBTFBBT = std::make_shared<TaskConditional>(
        env,
        [presolveRecord]
        {
            return (presolveRecord->useOBBT && presolveRecord->useFBBT
                && presolveRecord->numberOfTightenedBoundsInOBBTRound > 0);
        },
        std::make_shared<TaskPerformFeasibilityBasedBoundTightening>(
            env, presolveRecord, "Feasibility-based after optimality-based"),
        nullptr);
    tasks->addTask(tOBBTFBBT, "OBBTFBBT");

    auto tNextOBBTRound = std::make_shared<TaskConditional>(
        env,
        [environment, presolveRecord]
        {
            return (presolveRecord->useOBBT && presolveRecord->numberOfTightenedBoundsInOBBTRound > 0
                && presolveRecord->isOBBTRoundCompleted
                && presolveRecord->problem->numberOfBoundContradictions <= presolveRecord->numberOfContradictionsBefore
                && presolveRecord->OBBTRound
                    < environment->settings->getSetting<int>("Presolve.OptimalityBased.MaxRounds")
                && !environment->tasks->isTerminated());
        },
        std::make_shared<TaskGoto>(env, "OBBT", tasks), nullptr);
    tasks->addTask(tNextOBBTRound, "NextOBBTRound");

    // The callbacks are also called when SHOT's bound tightening is disabled. The bounds they propose are applied as
    // edits after the callbacks have returned.
    auto callbackBuffer = std::make_shared<PresolveEditBuffer>();

    auto afterCallback = [environment, presolveRecord](const PresolveEditResult& result)
    {
        environment->output->outputDebug(
            fmt::format("  - Callback: {} variables tightened.", result.numberOfTightenedVariables));

        if(result.numberOfTightenedVariables == 0)
            return;

        presolveRecord->isTightenedByCallback = true;

        // As in the bound tightening of the reformulated problem, the bounds of its original variables are also
        // bounds in the original problem
        presolveRecord->problem->copyTightenedBoundsToOriginalProblem();
    };

    auto tCallback = std::make_shared<TaskSequential>(env);
    tCallback->addTask(std::make_shared<TaskBoundTighteningCallback>(env, presolveRecord, callbackBuffer));
    tCallback->addTask(std::make_shared<TaskPresolveApplyEdits>(env, presolveRecord, callbackBuffer, afterCallback));

    tasks->addTask(
        std::make_shared<TaskConditional>(
            env, [environment] { return (environment->callbacks->isActive(E_CallbackLocation::BoundTightening)); },
            tCallback, nullptr),
        "Callback");

    auto tCallbackFBBT = std::make_shared<TaskConditional>(
        env,
        [environment, presolveRecord]
        {
            return (presolveRecord->isTightenedByCallback && presolveRecord->useFBBT
                && environment->settings->getSetting<bool>("Presolve.FeasibilityBased.UseAfterCallback"));
        },
        std::make_shared<TaskPerformFeasibilityBasedBoundTightening>(
            env, presolveRecord, "Feasibility-based after callback"),
        nullptr);
    tasks->addTask(tCallbackFBBT, "CallbackFBBT");

    // The reductions, in rounds that are repeated while a round changes the problem, at most Presolve.MaxRounds times.
    // Feasibility-based bound tightening is part of the rounds from the second one, since the first follows the
    // bound tightening above. A reduction computes its changes as edits, which are then applied, so that the next
    // reduction sees the changed problem. They stop when the bounds show that the problem is infeasible.
    auto isReducing = [environment, presolveRecord]
    {
        return (presolveRecord->useReductions()
            && presolveRecord->problem->numberOfBoundContradictions <= presolveRecord->numberOfContradictionsBefore
            && !environment->tasks->isTerminated());
    };

    tasks->addTask(std::make_shared<TaskConditional>(
                       env, isReducing, std::make_shared<TaskPresolveStartRound>(env, presolveRecord), nullptr),
        "Round");

    tasks->addTask(std::make_shared<TaskConditional>(
                       env, [isReducing, presolveRecord]
                       { return (isReducing() && presolveRecord->useFBBT && presolveRecord->round > 1); },
                       std::make_shared<TaskPerformFeasibilityBasedBoundTightening>(env, presolveRecord), nullptr),
        "RoundFBBT");

    auto addReduction = [&](const std::string& name, bool PresolveRecord::* isUsed, auto createTask,
                            TaskPresolveApplyEdits::AfterApply afterApply = nullptr)
    {
        auto buffer = std::make_shared<PresolveEditBuffer>();
        auto reduction = std::make_shared<TaskSequential>(env);
        reduction->addTask(createTask(buffer));
        reduction->addTask(std::make_shared<TaskPresolveApplyEdits>(env, presolveRecord, buffer, afterApply));

        tasks->addTask(std::make_shared<TaskConditional>(
                           env, [isReducing, presolveRecord, isUsed]
                           { return (isReducing() && presolveRecord->round > 0 && (*presolveRecord).*isUsed); },
                           reduction, nullptr),
            name);
    };

    // Probing, big-M tightening and monotonicity fix variables, and substitutions transfer bounds, which count as
    // tightened bounds. A binary variable that can take neither value, or a constraint left without variables that is
    // not fulfilled, is counted in the bound contradictions of the problem, which show that it is infeasible.
    auto afterReduction = [presolveRecord](const PresolveEditResult& result)
    { presolveRecord->result.numberOfTightenedVariables += result.numberOfTightenedVariables; };

    addReduction(
        "ProportionalVariables", &PresolveRecord::useProportionalVariables, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveProportionalVariables>(env, presolveRecord, buffer)); }, afterReduction);

    // After the affine substitutions, so that a definition has the variables that remain
    addReduction(
        "Substitution", &PresolveRecord::useSubstitution, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveSubstitution>(env, presolveRecord, buffer)); }, afterReduction);

    // After substitution, which removes a definition whose variable it can eliminate, so that the definitions kept
    // replace their expressions elsewhere instead
    addReduction("DefinedExpressions", &PresolveRecord::useDefinedExpressions, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveDefinedExpressions>(env, presolveRecord, buffer)); });

    addReduction("FoldFixedVariables", &PresolveRecord::useFoldFixedVariables, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveFoldFixedVariables>(env, presolveRecord, buffer)); });

    addReduction("RedundantConstraints", &PresolveRecord::useRedundantConstraints,
        [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveRedundantConstraints>(env, presolveRecord, buffer)); });

    // Before big-M tightening, which then uses the bounds that probing tightens
    addReduction(
        "Probing", &PresolveRecord::useProbing, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveProbing>(env, presolveRecord, buffer)); },
        [afterReduction, presolveRecord](const PresolveEditResult& result)
        {
            afterReduction(result);
            presolveRecord->numberOfAddedProbingConstraints += result.numberOfAddedConstraints;
        });

    addReduction(
        "BigM", &PresolveRecord::useBigM, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveBigM>(env, presolveRecord, buffer)); }, afterReduction);

    // Last in the round, so that the next round folds the fixed variables, and removing redundant constraints before
    // can leave fewer constraints that keep a variable from moving
    addReduction(
        "Monotonicity", &PresolveRecord::useMonotonicity, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveMonotonicity>(env, presolveRecord, buffer)); }, afterReduction);

    // After SHOT's own reductions, so that the callbacks see what they have changed in the round
    addReduction(
        "PresolveCallback", &PresolveRecord::useCallback, [&](const PresolveEditBufferPtr& buffer)
        { return (std::make_shared<TaskPresolveCallback>(env, presolveRecord, buffer)); }, afterReduction);

    tasks->addTask(std::make_shared<TaskConditional>(
                       env,
                       [isReducing, environment, presolveRecord]
                       {
                           return (isReducing() && presolveRecord->isChangedInRound
                               && presolveRecord->round < environment->settings->getSetting<int>("Presolve.MaxRounds"));
                       },
                       std::make_shared<TaskGoto>(env, "Round", tasks), nullptr),
        "NextRound");

    tasks->addTask(std::make_shared<TaskPresolveFinalize>(env, presolveRecord), "Finalize");
}

PresolveStrategy::~PresolveStrategy() = default;

void PresolveStrategy::run()
{
    // E.g., bound tightening of the original problem has shown that the problem is infeasible, so tightening the
    // reformulated problem shows nothing more
    if(env->results->isInfeasibilityProven)
        return;

    // Read before the timer starts, so that all the time it runs is in the time of the summary
    double startTime = env->timing->getElapsedTime("Presolve");
    ScopedTimer presolveTimer(env->timing, "Presolve");

    // Also for the bounds copied to the original problem after the tasks
    ScopedBoundChangeContext boundChangeContext(getBoundChangeLog(env), "presolve", "");

    tasks->run();

    // The bounds of the presolved problem hold for every solution of the problem given by the user, or, from
    // optimality-based bound tightening with an objective cutoff, for every solution better than the cutoff, and are
    // used there as well, e.g., when primal solutions are checked. Those from before a reduction that only keeps some
    // optimal solutions, e.g., a variable fixed by monotonicity, are the ones that hold.
    if(record->problem == env->presolvedProblem && env->problem && env->problem != env->presolvedProblem)
        record->problem->copyGlobalBoundsTo(env->problem);

    presolveTimer.stop();

    // Also when a task has terminated the task list, e.g., a callback that has terminated SHOT
    auto summary = record->getSummary();
    summary.time = env->timing->getElapsedTime("Presolve") - startTime;

    if(record->problem->properties.isReformulated)
    {
        env->presolveSummary.reformulatedProblem = summary;
    }
    else
    {
        // Copying the problem is part of presolving it
        summary.time += env->presolveSummary.copyTime;
        env->presolveSummary.originalProblem = summary;
    }

    env->solutionStatistics.presolveTime = env->timing->getElapsedTime("Presolve");
    env->report->outputPresolveReport(summary, record->problem);

    // The problem that is solved, in a format that SHOT and other solvers read
    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        writeDebugProblemOSiL(env, record->problem,
            record->problem->properties.isReformulated ? "reformulatedproblem.osil" : "presolvedproblem.osil");

        // The presolved problem as originalproblem.txt, to compare the two. The reformulated problem is written to
        // reformulatedproblem.txt before its presolve.
        if(!record->problem->properties.isReformulated)
        {
            std::stringstream problemText;
            problemText << record->problem;

            Utilities::writeStringToFile(
                env->settings->getSetting<std::string>("Output.Debug.Path") + "/presolvedproblem.txt",
                problemText.str());
        }
    }
}

} // namespace SHOT
