/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <memory>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "../Structs.h"

namespace SHOT
{

class INLPSolver;
class IntegerAssignmentSolver;

// NLP diving for the first primal solution when the fixed-integer NLP problems give none. It solves the NLP problem
// with integrality relaxed, bounds some of the discrete variables with fractional values toward an integer, and repeats
// this from the last solution until all discrete variables have integer values. The fixed-integer NLP problem is then
// solved for this assignment. Unlike the feasibility pump, it keeps the objective function and needs no MIP problem.
class TaskNLPDiving : public TaskBase
{
public:
    TaskNLPDiving(EnvironmentPtr envPtr);
    ~TaskNLPDiving() override;

    void run() override;
    std::string getType() override;

private:
    // A discrete variable that is bounded toward an integer: from below by the value if isUp, and otherwise from above
    struct Rounding
    {
        int variableIndex;
        double value;
        bool isUp;
        bool isMIPValueInDirection;
        double distance;
    };

    bool isCallNeeded();

    // Creates the NLP solver and the fixed-integer NLP problems, and returns false if diving cannot be used
    bool createDive();

    // Gives the variables their bounds in the reformulated problem, which may have been tightened since the last call
    void resetBounds();

    void setBounds(int variableIndex, double lowerBound, double upperBound);

    // Bounds the variable as given by the rounding, or to the other side of its fractional value
    void applyRounding(const Rounding& rounding, bool isReversed);

    // The discrete variables with fractional values, the ones to bound first at the beginning
    std::vector<Rounding> getRoundings(const VectorDouble& point, const VectorDouble& MIPPoint);

    // Solves the NLP problem with the current bounds, and returns its solution. Sets NLPStatus
    std::optional<VectorDouble> solveNLPProblem(const VectorDouble& startingPoint, double timeLimit);

    bool isInitialized = false;
    bool isUsable = true;

    // Whether the NLP problem without additional bounds has been solved in any call
    bool hasSolvedRelaxedNLP = false;

    int numberOfFixedNLPsAtLastCall = 0;

    // Has its own variable bounds, so the reformulated problem is not changed
    std::shared_ptr<INLPSolver> NLPSolver;
    E_NLPSolutionStatus NLPStatus = E_NLPSolutionStatus::Error;

    // The bounds of all variables in the NLP problem
    VectorDouble lowerBounds;
    VectorDouble upperBounds;

    // The assignments that the fixed-integer NLP problems have been solved for in all calls
    std::set<VectorDouble> assignments;

    // For the starting point and the fixed-integer NLP problems
    std::shared_ptr<IntegerAssignmentSolver> assignmentSolver;
};
} // namespace SHOT
