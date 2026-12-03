/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <string>

#include "../Structs.h"

namespace SHOT
{

// Optimality-based bound tightening: the variables are minimized and maximized over an LP relaxation of the problem,
// which has its linear constraints and McCormick envelopes of its quadratic constraints. The relaxation is solved by an
// auxiliary instance of the MIP solver, whose objective function is replaced for each solve.
class TaskPerformOBBT : public TaskBase
{
public:
    TaskPerformOBBT(EnvironmentPtr envPtr, ProblemPtr source);
    ~TaskPerformOBBT() override;
    void run() override;
    std::string getType() override;

    // A variable with both bounds tightened counts once in numberOfTightenedVariables and twice in
    // numberOfTightenedBounds
    int numberOfTightenedVariables = 0;
    int numberOfTightenedBounds = 0;

    // An LP problem was reported infeasible. This stops the tightening, but it does not show that the problem is
    // infeasible, since the status of a badly scaled LP problem is not reliable.
    bool isStoppedByInfeasibleLP = false;

private:
    ProblemPtr sourceProblem;
};

} // namespace SHOT
