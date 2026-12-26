/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Environment.h"
#include "../Structs.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace SHOT
{
// Creates starting points for the fixed-integer NLP problem of one integer assignment, for the feasibility-directed
// restarts of the fixed-integer strategy: seeds are complemented with bounded perturbations, moved toward the feasible
// set with constraint-consensus steps, deduplicated and ranked by their constraint violation. The points have the size
// of the reformulated problem, as the candidates of the fixed-integer strategy, while only the variables of the
// problem of the NLP problem are changed.
class FeasibilityRestarts
{
public:
    FeasibilityRestarts(EnvironmentPtr envPtr, ProblemPtr sourceProblem);

    // Whether a nonconvex constraint or objective function has a nonlinear term in which a continuous variable remains
    // when the discrete variables are fixed, so that the fixed-integer NLP problem can be nonconvex. Terms such as a
    // product of a binary and a continuous variable become linear, while the convexity is only known for the whole
    // function, so the check can also hold for a fixed-integer problem that is convex.
    bool canFixedProblemBeNonconvex() { return (isFixedProblemNonconvex); }

    // At most numberOfStarts starting points for the variables fixed to the given values. The seeds are tried first,
    // followed by perturbations of the first seed. A point within the scaled distance of one of the tried starts or of
    // a selected point is skipped, as is a point where a constraint or the objective function has no finite value.
    std::vector<VectorDouble> createStarts(const VectorInteger& fixedVariableIndexes,
        const VectorDouble& fixedVariableValues, const std::vector<VectorDouble>& seeds,
        const std::vector<VectorDouble>& triedStarts, int numberOfStarts);

    // The largest violation of a constraint of the problem in the point, each divided by max(1, |bound|); nullopt if a
    // constraint has no finite value in the point
    std::optional<double> calculateScaledViolation(const VectorDouble& point);

    // Constraint-consensus steps, as in Ibrahim and Chinneck, from the point: in each step, every violated constraint
    // gives the Newton step to its bound along its gradient, in the variables that are not fixed, and each variable
    // moves by the average of the steps of the constraints it is in, within its bounds. Returns the point with the
    // smallest scaled violation, which is the given point if no step reduces it.
    VectorDouble takeConsensusSteps(const VectorDouble& point, const std::vector<bool>& isFixed, int maxSteps);

    // The number of consensus steps taken, for the statistics
    int numberOfConsensusSteps = 0;

private:
    EnvironmentPtr env;
    ProblemPtr problem;

    bool isFixedProblemNonconvex = false;

    // Whether the variables of each constraint, as in problem->numericConstraints, are all fixed, which is updated for
    // each assignment, since the steps cannot change the value of such a constraint
    std::vector<bool> hasOnlyFixedVariables;

    // For the deterministic perturbations, which are then the same on all platforms
    uint64_t randomState = 0x9E3779B97F4A7C15ull;
    double getNextRandomNumber();

    VectorDouble perturb(const VectorDouble& point, const std::vector<bool>& isFixed);

    bool hasFiniteObjectiveValue(const VectorDouble& point);

    // Whether two points are within the scaled distance in the variables that are not fixed
    bool areSamePoints(const VectorDouble& first, const VectorDouble& second, const std::vector<bool>& isFixed);

    // The scaled violation of each constraint with a variable that is not fixed, and nullopt if a constraint has no
    // finite value
    std::optional<double> calculateScaledViolation(const VectorDouble& point, bool onlyWithFreeVariables);
};
} // namespace SHOT
