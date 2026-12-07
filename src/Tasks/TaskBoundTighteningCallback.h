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

// Calls the callbacks at the BoundTightening location and writes the bounds they propose as edits to the buffer, which
// TaskPresolveApplyEdits applies to the problem of the presolve record
class TaskBoundTighteningCallback : public TaskBase
{
public:
    TaskBoundTighteningCallback(
        EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskBoundTighteningCallback() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
