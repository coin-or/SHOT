/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskRepairInfeasibleDualProblem.h"

#include "../DualSolver.h"
#include "../MIPSolver/IMIPSolver.h"
#include "../Output.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>

namespace SHOT
{

TaskRepairInfeasibleDualProblem::TaskRepairInfeasibleDualProblem(
    EnvironmentPtr envPtr, std::string taskIDTrue, std::string taskIDFalse)
    : TaskBase(envPtr), taskIDIfTrue(taskIDTrue), taskIDIfFalse(taskIDFalse)
{
}

TaskRepairInfeasibleDualProblem::~TaskRepairInfeasibleDualProblem() = default;

void TaskRepairInfeasibleDualProblem::run()
{
    ScopedTimer dualTimer(env->timing, "DualStrategy");

    auto currIter = env->results->getCurrentIteration();

    if(currIter->solutionStatus != E_ProblemSolutionStatus::Infeasible)
    {
        env->tasks->setNextTask(taskIDIfFalse);
        return;
    }

    if(env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate
        >= env->settings->getSetting<int>("Dual.MIP.InfeasibilityRepair.IterationLimit"))
    {
        // Without a primal solution, SHOT would stop and report the problem as infeasible, although the cuts of the
        // nonconvex constraints in the dual problem can cut off its feasible points. These are then removed instead,
        // also when they have already been removed Dual.MIP.InfeasibilityRepair.CutResetLimit times, so that SHOT
        // only stops when the dual problem is infeasible without them
        if(!env->results->hasPrimalSolution() && resetCutsOfNonconvexConstraints(currIter))
            return;

        env->tasks->setNextTask(taskIDIfFalse);
        return;
    }

    // The repair relaxes the cuts that are cheapest to relax, often those just generated, and the cuts generated in
    // the next solutions of the dual problem then make it infeasible again, so that repairing goes on without progress.
    // The solutions differ each time, so this does not show in a comparison of them. After
    // Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset repairs without a primal improvement, the cuts of the
    // nonconvex constraints are therefore removed, so that the dual problem is solved with the valid constraints only
    // and the cuts are generated anew
    if(env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate
        >= env->settings->getSetting<int>("Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset"))
    {
        if(env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate
                < env->settings->getSetting<int>("Dual.MIP.InfeasibilityRepair.CutResetLimit")
            && resetCutsOfNonconvexConstraints(currIter))
        {
            return;
        }

        // When the cuts have already been removed Dual.MIP.InfeasibilityRepair.CutResetLimit times, or there are none,
        // an objective reduction cut is added instead. It needs a primal solution. Without one, the dual problem would
        // stay infeasible until no more cuts can be added, so the repair continues instead, and the cuts are removed
        // again after a failed repair or Dual.MIP.InfeasibilityRepair.IterationLimit repairs
        if(env->results->hasPrimalSolution())
        {
            currIter->forceObjectiveReductionCut = true;
            env->tasks->setNextTask(taskIDIfFalse);

            env->report->outputIterationDetail(totRepairTries, "REP-LOOP", env->timing->getElapsedTime("Total"),
                currIter->numberOfInfeasibilityRepairedConstraints, 0, 0, env->dualSolver->cutOffToUse, 0, 0, 0, 0,
                currIter->maxDeviation, E_IterationLineType::DualRepair, true);

            return;
        }
    }

    auto currentSolutionLimit = env->dualSolver->MIPSolver->getSolutionLimit();

    currIter->hasInfeasibilityRepairBeenPerformed = true;

    // The repair may not use more than the time left
    double repairTimeLimit = std::max(0.0,
        std::min(env->settings->getSetting<double>("Dual.MIP.InfeasibilityRepair.TimeLimit"),
            env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total")));
    env->dualSolver->MIPSolver->setTimeLimit(repairTimeLimit);

    // Otherwise repair problem might not be solved to optimality
    env->dualSolver->MIPSolver->setSolutionLimit(2100000000);

    std::stringstream tmpType;
    tmpType << "REP";

    double startTime = env->timing->getElapsedTime("Total");
    bool isRepaired = env->dualSolver->MIPSolver->repairInfeasibility();
    double usedTime = env->timing->getElapsedTime("Total") - startTime;

    if(usedTime > repairTimeLimit + std::max(5.0, 0.1 * repairTimeLimit))
    {
        env->output->outputDebug(fmt::format("        The MIP solver used {:.1f} s on the infeasibility repair in "
                                             "iteration {}, although its time limit was {:.1f} s.",
            usedTime, currIter->iterationNumber, repairTimeLimit));
    }

    if(isRepaired)
    {
        env->tasks->setNextTask(taskIDIfTrue);
        env->solutionStatistics.hasInfeasibilityRepairBeenPerformedSincePrimalImprovement = true;
        env->solutionStatistics.numberOfSuccessfulDualRepairsPerformed++;

        currIter->wasInfeasibilityRepairSuccessful = true;
        tmpType << "-SUCC";
    }
    else if(mainRepairTries < 2 && env->results->hasPrimalSolution())
    {
        // The dual problem is solved again with the cutoff at the primal bound, in case a tighter cutoff made it
        // infeasible, which needs a primal solution
        currIter->wasInfeasibilityRepairSuccessful = false;
        env->solutionStatistics.numberOfUnsuccessfulDualRepairsPerformed++;

        env->dualSolver->cutOffToUse = env->results->getPrimalBound();
        env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate = 0;
        env->tasks->setNextTask(taskIDIfTrue);
        mainRepairTries++;
        tmpType << "-F-" << mainRepairTries;
    }
    else if((env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate
                    < env->settings->getSetting<int>("Dual.MIP.InfeasibilityRepair.CutResetLimit")
                || !env->results->hasPrimalSolution())
        && env->dualSolver->removeCutsOfNonconvexConstraints() > 0)
    {
        // The repair can fail, e.g., when the MIP solver does not solve the relaxation within its time limit. Since
        // the dual problem was feasible without the cuts of the nonconvex constraints, which can cut off feasible
        // points, these are then removed, as after Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset repairs. The
        // row is labelled REP-FRESET, so that it can be told apart from the REP-RESET rows of those. Without a primal
        // solution, this is also done after Dual.MIP.InfeasibilityRepair.CutResetLimit removals, as SHOT would
        // otherwise stop and report the problem as infeasible, although it may only be infeasible with these cuts
        currIter->wasInfeasibilityRepairSuccessful = false;
        env->solutionStatistics.numberOfUnsuccessfulDualRepairsPerformed++;
        env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate++;
        env->solutionStatistics.numberOfCutResetsPerformed++;
        env->solutionStatistics.hasInfeasibilityRepairBeenPerformedSincePrimalImprovement = true;

        env->dualSolver->cutOffToUse = env->results->getPrimalBound();
        env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate = 0;
        env->tasks->setNextTask(taskIDIfTrue);
        mainRepairTries = 0;
        tmpType << "-FRESET";
    }
    else
    {
        currIter->wasInfeasibilityRepairSuccessful = false;
        env->solutionStatistics.numberOfUnsuccessfulDualRepairsPerformed++;

        env->tasks->setNextTask(taskIDIfFalse);
        mainRepairTries++;
        tmpType << "-F-" << mainRepairTries;
    }

    totRepairTries++;

    env->dualSolver->MIPSolver->setSolutionLimit(currentSolutionLimit);

    env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate++;
    env->results->solutionIsGlobal = false;

    env->report->outputIterationDetail(totRepairTries, tmpType.str(), env->timing->getElapsedTime("Total"),
        currIter->numberOfInfeasibilityRepairedConstraints, 0, 0, env->dualSolver->cutOffToUse, 0, 0, 0, 0,
        currIter->maxDeviation, E_IterationLineType::DualRepair, true);
}

// Removes the cuts of the nonconvex constraints instead of repairing the infeasible dual problem, so that it is solved
// with the valid constraints only and the cuts are generated anew. Returns false when there are no such cuts
bool TaskRepairInfeasibleDualProblem::resetCutsOfNonconvexConstraints(IterationPtr currIter)
{
    if(env->dualSolver->removeCutsOfNonconvexConstraints() == 0)
        return (false);

    env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate++;
    env->solutionStatistics.numberOfCutResetsPerformed++;
    env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate = 0;
    env->solutionStatistics.hasInfeasibilityRepairBeenPerformedSincePrimalImprovement = true;
    env->results->solutionIsGlobal = false;
    env->tasks->setNextTask(taskIDIfTrue);

    totRepairTries++;

    env->report->outputIterationDetail(totRepairTries, "REP-RESET", env->timing->getElapsedTime("Total"), 0, 0, 0,
        env->dualSolver->cutOffToUse, 0, 0, 0, 0, currIter->maxDeviation, E_IterationLineType::DualRepair, true);

    return (true);
}

std::string TaskRepairInfeasibleDualProblem::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT