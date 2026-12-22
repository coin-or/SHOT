/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include "../Structs.h"

namespace SHOT
{

// The state shared by the tasks of one run of a presolve task list: what the tasks work on, which tightenings are
// used, and what they have done. A task list run during the solution process, e.g., optimality-based bound tightening
// after the primal bound has improved, has a record of its own.
struct PresolveRecord
{
    // The problem that is tightened, e.g., the original or the reformulated problem
    ProblemPtr problem;

    // A starting point, whose objective value can be the cutoff of optimality-based bound tightening
    VectorDouble startingPoint;

    // The objective cutoff of optimality-based bound tightening, in the sense of the original problem, instead of the
    // one from the starting point or the dual problem, e.g., the primal bound during the solution process
    std::optional<double> cutoff;

    // Whether the tasks are run during the solution process, e.g., optimality-based bound tightening after the primal
    // bound has improved. Their time then counts as bound tightening during the solution, and not as presolve.
    bool isDuringSolution = false;

    // The tightenings used, set by TaskPresolveInitialize
    bool useFBBT = false;
    bool useOBBT = false;

    // The reductions used, which change the structure of the problem and are therefore only performed on the
    // presolved problem when it is a copy of the problem given by the user, set by TaskPresolveInitialize
    bool useFoldFixedVariables = false;
    bool useRedundantConstraints = false;
    bool useBigM = false;
    bool useProbing = false;
    bool useProportionalVariables = false;
    bool useMonotonicity = false;
    bool useSubstitution = false;
    bool useDefinedExpressions = false;

    // Whether substitution also uses a one-sided constraint that defines the only other occurrence of a variable in
    // the objective, i.e., the antiepigraph form min t s.t. t >= f(x) becomes min f(x)
    bool useOneSidedSubstitution = false;

    // Whether the callbacks at the Presolve location are called in each round
    bool useCallback = false;

    // The bounds of the variables when the tasks started, with an artificial bound as infinite, set by
    // TaskPresolveInitialize when substitution is used. A bound tightened since is implied by the constraints, so a
    // variable defined by an equality is only substituted if its definition is within these bounds. An edit that
    // removes a constraint or substitutes a variable can make a bound the only place of what a constraint implied, and
    // TaskPresolveApplyEdits then sets the bounds here to the current ones.
    std::vector<std::pair<double, double>> initialBounds;

    bool useReductions() const
    {
        return (useFoldFixedVariables || useRedundantConstraints || useBigM || useProbing || useProportionalVariables
            || useMonotonicity || useSubstitution || useDefinedExpressions || useCallback);
    }

    // The current round of the reductions, and whether it has changed the problem
    int round = 0;
    bool isChangedInRound = false;

    // The number of bound contradictions of the problem before the tasks were run
    int numberOfContradictionsBefore = 0;

    // The combined result of the tightenings
    BoundTighteningResult result;

    // The last round of optimality-based bound tightening: its number, its results, and the time of all rounds
    int OBBTRound = 0;
    int numberOfTightenedVariablesInOBBTRound = 0;
    int numberOfTightenedBoundsInOBBTRound = 0;
    bool isOBBTRoundCompleted = false;
    double OBBTTime = 0.0;

    // The time of probing in all rounds, which Presolve.Probing.TimeLimit limits
    double probingTime = 0.0;
    int numberOfAddedProbingConstraints = 0;

    bool isTightenedByOBBT = false;
    bool isTightenedByCallback = false;

    // The number of variables whose bounds were tightened in the dual problem
    int numberOfUpdatedDualVariables = 0;

    // The steps run, in order, which the presolve report shows
    std::vector<PresolveStep> steps;

    // The first contradiction, which shows that the problem is infeasible
    std::optional<BoundContradiction> firstContradiction;

    // The bounds of the objective function after the tightening, in the sense of the problem
    std::optional<double> objectiveLowerBound;
    std::optional<double> objectiveUpperBound;

    // What the tasks have done to the problem, without the time of the task list
    PresolveProblemSummary getSummary() const
    {
        PresolveProblemSummary summary;
        summary.isPerformed = true;
        summary.steps = steps;
        summary.numberOfTightenedVariables = result.numberOfTightenedVariables;
        summary.numberOfContradictions = result.numberOfContradictions;
        summary.outcome = result.getOutcome();
        summary.firstContradiction = firstContradiction;
        summary.objectiveLowerBound = objectiveLowerBound;
        summary.objectiveUpperBound = objectiveUpperBound;
        summary.numberOfRounds = round;

        for(auto& S : steps)
        {
            summary.numberOfFoldedVariables += S.numberOfFoldedVariables;
            summary.numberOfRemovedConstraints += S.numberOfRemovedConstraints;
            summary.numberOfRemovedConstraintSides += S.numberOfRemovedConstraintSides;
            summary.numberOfTightenedCoefficients += S.numberOfTightenedCoefficients;
            summary.numberOfSubstitutedVariables += S.numberOfSubstitutedVariables;
            summary.numberOfReplacedExpressions += S.numberOfReplacedExpressions;
        }

        return (summary);
    }
};

using PresolveRecordPtr = std::shared_ptr<PresolveRecord>;

} // namespace SHOT
