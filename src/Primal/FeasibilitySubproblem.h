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
#include "../Model/Variables.h"

#include <optional>
#include <vector>

namespace SHOT
{
class INLPSolver;

// The feasibility subproblem of an integer assignment whose fixed-integer NLP problem is infeasible: the quadratic and
// nonlinear constraints of the reformulated problem get slack variables, and their L1, L2 or L-infinity norm is
// minimized with the discrete variables fixed. The linear constraints stay, since the MIP solution fulfills them. For
// convex constraints, the cutting planes of the violated constraints in the solution exclude the assignment.
class FeasibilitySubproblem
{
public:
    FeasibilitySubproblem(EnvironmentPtr envPtr);
    ~FeasibilitySubproblem();

    // Creates the problem and its NLP solver; false if the subproblem cannot be used
    bool initialize();

    // Solves the subproblem with the discrete variables fixed to the rounded values of the point, which has the size
    // of the reformulated problem and is also the starting point. Returns the solution in the variables of the
    // reformulated problem, or nullopt if the NLP solver did not find one.
    std::optional<VectorDouble> solve(const VectorDouble& point, double timeLimit);

    // The norm of the slack variables in the last solution
    double getNormValue() { return (normValue); }

private:
    EnvironmentPtr env;
    ProblemPtr problem;
    std::shared_ptr<INLPSolver> NLPSolver;

    VectorInteger discreteVariableIndexes;

    // The slack variables of each constraint with them, with the coefficient of the slack in the constraint
    struct Slack
    {
        NumericConstraintPtr constraint;
        VariablePtr variable;
        double coefficient;
    };

    std::vector<Slack> slacks;
    VariablePtr maximumSlack;

    double normValue = SHOT_DBL_MAX;
};
} // namespace SHOT
