/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <optional>
#include <string>

#include "../Presolve/PresolveRecord.h"

namespace SHOT
{

// Optimality-based bound tightening of the presolved problem during the solution process, when the primal bound has
// improved enough since the last time. The primal bound is the objective cutoff of the relaxation, so the bounds hold
// for every solution at least as good. The tightened bounds are propagated to the reformulated problem and the dual
// problem in the MIP solver. The tightening is done by the presolve tasks for one round of optimality-based and
// feasibility-based bound tightening, followed by TaskPushBoundsToDualProblem, with a presolve record of its own.
class TaskPerformIncumbentOptimalityBasedBoundTightening : public TaskBase
{
public:
    TaskPerformIncumbentOptimalityBasedBoundTightening(EnvironmentPtr envPtr);
    ~TaskPerformIncumbentOptimalityBasedBoundTightening() override;

    void run() override;
    std::string getType() override;

    // Whether the task is used in the solution strategies with a dual problem solved in iterations, i.e., not in the
    // single-tree strategy, whose dual problem is not changed during its solution
    static bool isUsed(EnvironmentPtr env);

private:
    // The cutoff of the last optimality-based bound tightening, in the sense of the original problem
    std::optional<double> lastCutoff;

    int numberOfRuns = 0;

    PresolveRecordPtr record;
    TaskPtr tightenBounds;

    // The primal bound, or the cutoff given by the user if it is better, in the sense of the original problem. This is
    // not the cutoff of the dual problems, which a primal reduction cut can move past the primal bound, so that bounds
    // from it could exclude the optimal solutions.
    std::optional<double> getCutoff();
};

} // namespace SHOT
