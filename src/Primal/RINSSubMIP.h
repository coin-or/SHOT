/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <memory>
#include <set>
#include <vector>

#include "../Enums.h"
#include "../Environment.h"
#include "../Structs.h"

namespace SHOT
{

class IntegerAssignmentSolver;

// The sub-MIP problem of RINS: the dual problem's linear part with the variables outside the neighborhood fixed at the
// incumbent's values and the primal bound as cutoff. It has its own MIP solver, so the dual problem is not changed.
class RINSSubMIP
{
public:
    // An integer assignment and the solution it is from
    struct Solution
    {
        VectorDouble assignment;
        VectorDouble point;
    };

    RINSSubMIP(EnvironmentPtr envPtr, std::shared_ptr<IntegerAssignmentSolver> solver);
    ~RINSSubMIP();

    // Creates the problem with the dual problem's cuts, and returns false if it cannot be created
    bool create();

    // Fixes the discrete variables that are not free and sets the primal bound as cutoff
    void restrict(const VectorDouble& incumbentAssignment, const VectorInteger& freeVariables);

    // Excludes an assignment in the neighborhood with an integer cut, and returns whether the cut was created
    bool exclude(const VectorDouble& assignment);

    // Returns at most maxAssignments solutions with new assignments in the neighborhood, best first
    std::vector<Solution> solve(
        const std::set<VectorDouble>& excludedAssignments, size_t maxAssignments, double timeLimit);

    E_ProblemSolutionStatus getStatus() const { return (status); }

private:
    EnvironmentPtr env;
    std::shared_ptr<IntegerAssignmentSolver> assignmentSolver;
    VectorInteger discreteVariableIndexes;

    MIPSolverPtr MIPSolver;
    E_ProblemSolutionStatus status = E_ProblemSolutionStatus::None;

    // The neighborhood given to restrict()
    VectorDouble neighborhoodIncumbent;
    VectorInteger neighborhoodFreeVariables;
};
} // namespace SHOT
