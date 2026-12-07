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

#include "../Structs.h"

namespace SHOT
{

// Optimality-based bound tightening: the variables are minimized and maximized over an LP relaxation of the problem,
// which has its linear constraints and McCormick envelopes of its quadratic constraints. The relaxation is solved by an
// auxiliary instance of the MIP solver, whose objective function is replaced for each solve.
class TaskPerformOptimalityBasedBoundTightening : public TaskBase
{
public:
    // The objective value of the starting point, if it is feasible, can be the cutoff of the relaxation
    TaskPerformOptimalityBasedBoundTightening(
        EnvironmentPtr envPtr, ProblemPtr source, VectorDouble startingPoint = { });
    ~TaskPerformOptimalityBasedBoundTightening() override;
    void run() override;
    std::string getType() override;

    // A variable with both bounds tightened counts once in numberOfTightenedVariables and twice in
    // numberOfTightenedBounds
    int numberOfTightenedVariables = 0;
    int numberOfTightenedBounds = 0;

    // An LP problem was reported infeasible. This stops the tightening, but it does not show that the problem is
    // infeasible, since the status of a badly scaled LP problem is not reliable.
    bool isStoppedByInfeasibleLP = false;

    // Whether all variables were done, i.e., the tightening was not stopped, e.g., by the time limit
    bool isCompleted = false;

    // The round, which is shown in the output, and the time of the earlier rounds, which counts against the time
    // limit of optimality-based bound tightening
    int round = 1;
    double timeOfEarlierRounds = 0.0;

    // The time of this round
    double time = 0.0;

    // The objective cutoff in the sense of the source problem, which is used instead of the cutoff of the dual
    // problems, e.g., during the solution process, where a primal reduction cut can move that one past the primal bound
    std::optional<double> givenCutoff;

    // The timer that counts the time, or the presolve timer of the problem if empty
    std::string timer;

    // The LP problems solved, and why the tightening stopped before all variables were done, or empty if they were
    int numberOfSolves = 0;
    std::string stopReason;

    // The objective cutoff of the relaxation, in the sense of the original problem, if one was used
    std::optional<double> objectiveCutoff;

private:
    ProblemPtr sourceProblem;
    VectorDouble startingPoint;

    // The objective value of the starting point, e.g., given to Solver::setStartingPoint() or the initial values of an
    // AMPL or GAMS model, if it fulfills the bounds, the integrality and the constraints of the problem within the
    // primal tolerances
    std::optional<double> getStartingPointObjectiveValue();

    // The problem whose sense the objective cutoff and the starting point are in
    ProblemPtr getOriginalProblem();
};

} // namespace SHOT
