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

class IntegerAssignmentSolver;

// RINS in the multi-tree strategy when the primal bound has stalled: the discrete variables that agree with the
// incumbent in the recent MIP solutions are fixed, a sub-MIP problem gives assignments for the others, and the
// fixed-integer NLP problems are solved for these.
class TaskPrimalSearchRINS : public TaskBase
{
public:
    TaskPrimalSearchRINS(EnvironmentPtr envPtr);
    ~TaskPrimalSearchRINS() override;

    void run() override;
    std::string getType() override;

private:
    bool isCallNeeded();

    // The incumbent with the auxiliary variables of the reformulated problem
    std::optional<VectorDouble> getIncumbent();

    // The assignments of the MIP solutions of the last Primal.RINS.Iterations iterations
    std::vector<VectorDouble> getRecentAssignments();

    bool isInitialized = false;
    bool isUsable = true;

    std::optional<double> lastPrimalBound;
    int iterationOfLastImprovement = 0;

    // Doubled after each call without improvement
    std::optional<int> iterationOfLastCall;
    int callInterval = 0;

    // Halved after each sub-MIP problem that reaches its time limit without an assignment
    double maxFreeShare = 1.0;

    // The neighborhood of the last call, which is not searched again
    VectorDouble lastIncumbentAssignment;
    VectorInteger lastFreeVariables;

    // The assignments of all calls
    std::set<VectorDouble> assignments;

    std::shared_ptr<IntegerAssignmentSolver> assignmentSolver;
    size_t numberOfDiscreteVariables = 0;
};
} // namespace SHOT
