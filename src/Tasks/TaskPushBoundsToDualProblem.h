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

// Passes the bounds of the original problem, e.g., tightened during the solution process, to the reformulated problem,
// and the bounds of the reformulated problem that have been tightened to the dual problem in the MIP solver. Nothing is
// passed to the MIP solver if the tightening, or the copying and propagation in the reformulated problem, found a
// contradiction.
class TaskPushBoundsToDualProblem : public TaskBase
{
public:
    TaskPushBoundsToDualProblem(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord);
    ~TaskPushBoundsToDualProblem() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
};

} // namespace SHOT
