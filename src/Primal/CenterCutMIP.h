/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <cmath>
#include <memory>
#include <optional>

#include "../Enums.h"
#include "../Environment.h"
#include "../Structs.h"

namespace SHOT
{

class IntegerAssignmentSolver;
struct MIPSolverCapabilities;

// The MIP problem of the center-cut heuristic: the linear and quadratic constraints, the bounds and the integrality of
// the reformulated problem, and the global cuts of the dual problem shifted inward by a common radius, which is
// maximized. Its solution is the point of the outer approximation farthest from the cuts. With an objective target, the
// objective function is also limited by a value between that of a center and the dual bound, so that the center is a
// point with a better objective value. It has its own MIP solver, so the dual problem is not changed.
class CenterCutMIP
{
public:
    // An integer assignment, the solution it is from, the radius, i.e., the smallest distance of the solution to the
    // cuts, and the objective value of the solution in the sense of minimization of the reformulated problem
    struct Solution
    {
        VectorDouble assignment;
        VectorDouble point;
        double radius;
        double objectiveValue;
    };

    CenterCutMIP(EnvironmentPtr envPtr, std::shared_ptr<IntegerAssignmentSolver> solver);
    ~CenterCutMIP();

    // Creates the problem without cuts, and returns false if it cannot be created
    bool create();

    // Adds the global cuts of the dual problem generated since the last call, and returns their number
    int addCuts();

    // Excludes an assignment with an integer cut, and returns whether the cut was created
    bool exclude(const VectorDouble& assignment);

    // Limits the objective function to the value Primal.CenterCut.ObjectiveTarget of the way from the objective value
    // of a center, as in Solution, to the dual bound, and returns false if the problem has no objective target or the
    // dual bound is not finite or not below the objective value
    bool setObjectiveTarget(double centerObjectiveValue);

    void relaxObjectiveTarget();

    // The last objective target, in the sense of the original problem
    double getObjectiveTarget() const { return (objectiveTarget); }

    std::optional<Solution> solve(double timeLimit);

    E_ProblemSolutionStatus getStatus() const { return (status); }

    int getNumberOfCuts() const { return (numberOfCuts); }

private:
    EnvironmentPtr env;
    std::shared_ptr<IntegerAssignmentSolver> assignmentSolver;
    VectorInteger discreteVariableIndexes;

    MIPSolverPtr MIPSolver;
    E_ProblemSolutionStatus status = E_ProblemSolutionStatus::None;

    int radiusIndex = -1;

    // The variable that bounds the objective function in the sense of minimization, -1 without an objective target
    int targetIndex = -1;
    bool isTargetActive = false;
    double objectiveTarget = NAN;

    // Adds the variable that bounds the objective function and its row, if the objective function is linear, or
    // quadratic and convex and the MIP solver supports convex quadratic constraints
    void addObjectiveTargetRow(ProblemPtr problem, const MIPSolverCapabilities& capabilities);

    // The index of the next hyperplane in DualSolver::generatedHyperplanes to add, and the number added
    size_t nextHyperplane = 0;
    int numberOfCuts = 0;
};
} // namespace SHOT
