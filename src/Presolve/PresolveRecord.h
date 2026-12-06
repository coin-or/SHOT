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

    // Whether the tasks show their results on the info log, or only on the debug log, e.g., during the solution process
    bool isSummaryShown = true;

    // The tightenings used, set by TaskPresolveInitialize
    bool useFBBT = false;
    bool useOBBT = false;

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

    bool isTightenedByOBBT = false;
    bool isTightenedByCallback = false;

    // The number of variables whose bounds were tightened in the dual problem
    int numberOfUpdatedDualVariables = 0;
};

using PresolveRecordPtr = std::shared_ptr<PresolveRecord>;

} // namespace SHOT
