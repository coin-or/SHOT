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
#include <set>
#include <string>
#include <vector>

#include "../Structs.h"

namespace SHOT
{

class CenterCutMIP;
class IntegerAssignmentSolver;

// The center-cut heuristic when there is no primal solution: a MIP problem gives the integer assignment of the point
// farthest from the cuts of the dual problem, and the fixed-integer NLP problems are solved for it. It is a task of the
// multi-tree strategy, and is run in the lazy-constraint callbacks of the single-tree strategy.
class TaskPrimalSearchCenterCut : public TaskBase
{
public:
    TaskPrimalSearchCenterCut(EnvironmentPtr envPtr);
    ~TaskPrimalSearchCenterCut() override;

    void run() override;

    // Runs after the MIP solutions of the single-tree strategy, which are not in the iterations, have been excluded
    void run(const std::vector<SolutionPoint>& dualSolutions);

    std::string getType() override;

private:
    bool isCallNeeded();

    // Excludes the assignments of the MIP solutions of the iterations since the last call, and returns their number
    int excludeDualAssignments();

    bool isInitialized = false;
    bool isUsable = true;

    int numberOfFixedNLPsAtLastCall = 0;

    // The iterations whose MIP solutions have been excluded
    size_t numberOfExcludedIterations = 0;

    // The MIP solutions given by the single-tree strategy whose assignments have not been excluded
    std::vector<VectorDouble> dualSolutionPoints;

    // The excluded assignments
    std::set<VectorDouble> assignments;

    std::shared_ptr<IntegerAssignmentSolver> assignmentSolver;
    std::shared_ptr<CenterCutMIP> centerCutMIP;
};
} // namespace SHOT
