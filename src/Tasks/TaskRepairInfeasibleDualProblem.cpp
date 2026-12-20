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
        env->tasks->setNextTask(taskIDIfFalse);
        return;
    }

    // Loop detection
    if(auto optional = env->results->getLastFeasibleIteration();
        env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate > 1 && optional)
    {
        bool noNewSolutions = true;

        for(auto& SCURR : currIter->solutionPoints)
        {
            bool solutionFound = false;

            for(auto& SFEAS : optional->get()->solutionPoints)
            {
                if(SCURR.hashValue == SFEAS.hashValue)
                {
                    solutionFound = true;
                    break;
                }
            }

            if(!solutionFound)
            {
                noNewSolutions = false;
                break;
            }
        }

        if(noNewSolutions)
        {
            // The repair relaxes the cuts that are cheapest to relax, which are often those just generated in the
            // solution the dual problem then gives again, so that it loops between the same solutions. The cuts of
            // the nonconvex constraints are then removed, so that the dual problem is solved with the valid
            // constraints only and the cuts are generated anew
            if(env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate
                    < env->settings->getSetting<int>("Dual.MIP.InfeasibilityRepair.CutResetLimit")
                && env->dualSolver->removeCutsOfNonconvexConstraints() > 0)
            {
                env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate++;
                env->solutionStatistics.numberOfCutResetsPerformed++;
                env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate = 0;
                env->solutionStatistics.hasInfeasibilityRepairBeenPerformedSincePrimalImprovement = true;
                env->results->solutionIsGlobal = false;
                env->tasks->setNextTask(taskIDIfTrue);

                totRepairTries++;

                env->report->outputIterationDetail(totRepairTries, "REP-RESET", env->timing->getElapsedTime("Total"), 0,
                    0, 0, env->dualSolver->cutOffToUse, 0, 0, 0, 0, currIter->maxDeviation,
                    E_IterationLineType::DualRepair, true);

                return;
            }

            // An objective reduction cut needs a primal solution. Without one, the dual problem would stay infeasible
            // until no more cuts can be added, so the repair continues instead, within
            // Dual.MIP.InfeasibilityRepair.IterationLimit
            if(env->results->hasPrimalSolution())
            {
                currIter->forceObjectiveReductionCut = true;
                env->tasks->setNextTask(taskIDIfFalse);

                std::stringstream tmpType;
                tmpType << "REP-LOOP";

                env->report->outputIterationDetail(totRepairTries, tmpType.str(), env->timing->getElapsedTime("Total"),
                    currIter->numberOfInfeasibilityRepairedConstraints, 0, 0, env->dualSolver->cutOffToUse, 0, 0, 0, 0,
                    currIter->maxDeviation, E_IterationLineType::DualRepair, true);

                return;
            }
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
    else if(env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate
            < env->settings->getSetting<int>("Dual.MIP.InfeasibilityRepair.CutResetLimit")
        && env->dualSolver->removeCutsOfNonconvexConstraints() > 0)
    {
        // The repair can fail, e.g., when the MIP solver does not solve the relaxation within its time limit. Since
        // the dual problem was feasible without the cuts of the nonconvex constraints, which can cut off feasible
        // points, these are then removed, as when the repair loops
        currIter->wasInfeasibilityRepairSuccessful = false;
        env->solutionStatistics.numberOfUnsuccessfulDualRepairsPerformed++;
        env->solutionStatistics.numberOfCutResetsSinceLastPrimalUpdate++;
        env->solutionStatistics.numberOfCutResetsPerformed++;
        env->solutionStatistics.hasInfeasibilityRepairBeenPerformedSincePrimalImprovement = true;

        env->dualSolver->cutOffToUse = env->results->getPrimalBound();
        env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate = 0;
        env->tasks->setNextTask(taskIDIfTrue);
        mainRepairTries = 0;
        tmpType << "-RESET";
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

std::string TaskRepairInfeasibleDualProblem::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT