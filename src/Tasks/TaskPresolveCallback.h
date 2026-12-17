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

#include "../Presolve/PresolveEditBuffer.h"
#include "../Presolve/PresolveRecord.h"

namespace SHOT
{

// Calls the callbacks at the Presolve location in a round of the reductions and writes their actions as edits to the
// buffer, which TaskPresolveApplyEdits applies to the problem of the presolve record. An action whose guarantee
// Presolve.DualReductions does not allow is left out, together with the actions after it. No action is applied if one
// that is to keep every feasible point cuts off a starting point that is feasible in the original problem.
class TaskPresolveCallback : public TaskBase
{
public:
    TaskPresolveCallback(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveCallback() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
