/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskCheckIterationError.h"

#include "../DualSolver.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/Problem.h"

namespace SHOT
{

TaskCheckIterationError::TaskCheckIterationError(
    EnvironmentPtr envPtr, std::string taskIDTrue, std::string taskIDForcedReductionCut)
    : TaskBase(envPtr), taskIDIfTrue(taskIDTrue), taskIDForcedReductionCut(taskIDForcedReductionCut)
{
}

TaskCheckIterationError::~TaskCheckIterationError() = default;

void TaskCheckIterationError::run()
{
    auto currIter = env->results->getCurrentIteration();

    // Always also check whether we actually got a solution in the current interation
    if(currIter->solutionStatus == E_ProblemSolutionStatus::Error /* && currIter->solutionPoints.size() == 0*/)
    {
        env->results->terminationReason = E_TerminationReason::Error;
        env->tasks->setNextTask(taskIDIfTrue);
        env->results->terminationReasonDescription = "Terminated since an error occured when solving the dual problem.";
    }
    // A dual problem that is infeasible with the cutoff can give a dual bound that closes the gap, and the problem is
    // then solved instead of infeasible
    else if(currIter->solutionStatus == E_ProblemSolutionStatus::Infeasible && currIter->solutionPoints.size() == 0
        && (env->results->isAbsoluteObjectiveGapToleranceMet() || env->results->isRelativeObjectiveGapToleranceMet()))
    {
    }
    else if(currIter->solutionStatus == E_ProblemSolutionStatus::Infeasible && currIter->solutionPoints.size() == 0)
    {
        // A reduction cut excludes the objective values that are not better than the reduced cutoff, so the dual
        // problem being infeasible afterwards only means that no better solution was found, not that the problem is
        // infeasible
        if(env->solutionStatistics.hasReductionCutBeenAddedSincePrimalImprovement)
        {
            env->results->terminationReason = E_TerminationReason::ObjectiveStagnation;
            env->results->terminationReasonDescription
                = "Terminated since the dual problem is infeasible after an objective reduction cut.";
        }
        // With a primal solution, the problem is not infeasible, but the cuts, e.g., of nonconvex constraints, have
        // cut away the solutions that are not worse than it
        else if(env->results->hasPrimalSolution())
        {
            env->results->terminationReason = E_TerminationReason::ObjectiveStagnation;
            env->results->terminationReasonDescription
                = "Terminated since the dual problem is infeasible, although a primal solution has been found.";
        }
        else if(env->problem->hasArtificialBounds())
        {
            env->results->terminationReason = E_TerminationReason::NumericIssues;
            env->results->terminationReasonDescription
                = "Terminated since the dual problem is infeasible while artificial variable bounds remain.";
        }
        else
        {
            env->results->terminationReason = E_TerminationReason::InfeasibleProblem;
            env->results->terminationReasonDescription = "Terminated since the dual problem is infeasible.";

            // Without a primal solution, the infeasibility repair (TaskRepairInfeasibleDualProblem) removes the cuts of
            // the nonconvex constraints, which can cut off feasible points, instead of giving up. When it gives up,
            // after a failed repair or Dual.MIP.InfeasibilityRepair.IterationLimit repairs, the dual problem is
            // therefore infeasible without such cuts, which the description says
            int repairs = env->solutionStatistics.numberOfDualRepairsSinceLastPrimalUpdate;

            if(currIter->hasInfeasibilityRepairBeenPerformed && !currIter->wasInfeasibilityRepairSuccessful)
            {
                env->results->terminationReasonDescription = "Terminated since the dual problem is infeasible and its "
                                                             "repair failed, with no cuts of nonconvex constraints to "
                                                             "remove.";
            }
            else if(repairs > 0
                && repairs >= env->settings->getSetting<int>("Dual.MIP.InfeasibilityRepair.IterationLimit"))
            {
                env->results->terminationReasonDescription
                    = fmt::format("Terminated since the dual problem is infeasible after {} repairs, with no cuts of "
                                  "nonconvex constraints to remove (Dual.MIP.InfeasibilityRepair.IterationLimit).",
                        repairs);
            }
        }

        // The infeasibility repair (TaskRepairInfeasibleDualProblem) sets forceObjectiveReductionCut (REP-LOOP) when
        // the cuts of the nonconvex constraints can no longer be removed and a primal solution exists. In that
        // situation the problem being locally infeasible doesn't necessarily mean the algorithm is done, so give the
        // reduction-cut chain a chance instead of going straight to finalizing on a problem
        if(currIter->forceObjectiveReductionCut && !taskIDForcedReductionCut.empty())
            env->tasks->setNextTask(taskIDForcedReductionCut);
        else
            env->tasks->setNextTask(taskIDIfTrue);
    }
    // Solution points of an unbounded relaxation are used to find cuts, while an exact dual problem that is unbounded
    // shows that the problem is unbounded even if the MIP solver has found solutions to it
    else if(currIter->solutionStatus == E_ProblemSolutionStatus::Unbounded
        && (currIter->solutionPoints.size() == 0 || env->dualSolver->isDualProblemExact()))
    {
        env->tasks->setNextTask(taskIDIfTrue);

        if(env->dualSolver->isDualProblemExact())
        {
            env->results->terminationReason = E_TerminationReason::UnboundedProblem;
            env->results->terminationReasonDescription = "Terminated since the dual problem is unbounded.";
        }
        // The problem itself can still be bounded
        else
        {
            env->results->terminationReason = E_TerminationReason::NoDualCutsAdded;
            env->results->terminationReasonDescription
                = "Terminated since the dual problem, which is a relaxation, is unbounded and gives no point to add "
                  "cuts in.";
        }
    }
    // The relaxation of a problem with discrete variables only gives cuts and bounds, so numerical trouble in it ends
    // the relaxation in the next iteration (RelaxationStrategyStandard) instead of the solution
    else if(currIter->solutionStatus == E_ProblemSolutionStatus::Numeric && currIter->solutionPoints.size() == 0
        && env->problem->properties.isDiscrete && !currIter->isMIP())
    {
        env->output->outputDebug("        Numerical trouble in the relaxed dual problem, so the relaxation is ended.");
    }
    else if(currIter->solutionStatus == E_ProblemSolutionStatus::Numeric && currIter->solutionPoints.size() == 0)
    {
        env->results->terminationReason = E_TerminationReason::NumericIssues;
        env->tasks->setNextTask(taskIDIfTrue);
        env->results->terminationReasonDescription
            = "Terminated due to numerical issues when solving the dual problem.";
    }
}

std::string TaskCheckIterationError::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT
