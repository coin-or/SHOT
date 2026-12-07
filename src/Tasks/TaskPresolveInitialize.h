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

#include "../Presolve/PresolveRecord.h"

namespace SHOT
{

// Chooses the bound tightenings used for the problem of the presolve record, and tightens the variable bounds implied
// by the domains of the nonlinear functions in the objective function
class TaskPresolveInitialize : public TaskBase
{
public:
    TaskPresolveInitialize(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord);
    ~TaskPresolveInitialize() override;

    void run() override;
    std::string getType() override;

    // Whether the problem is solved by the MIP solver, so that its bounds are not tightened
    static bool isSolvedByMIPSolver(EnvironmentPtr env, ProblemPtr problem);

private:
    PresolveRecordPtr record;
};

} // namespace SHOT
