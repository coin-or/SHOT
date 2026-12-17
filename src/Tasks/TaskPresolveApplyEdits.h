/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <functional>
#include <string>
#include <vector>

#include "../Presolve/PresolveEditBuffer.h"
#include "../Presolve/PresolveRecord.h"

namespace SHOT
{

// Applies the edits that a presolve task has written to its buffer to the problem of the presolve record, records the
// step of the task in the report, and empties the buffer. The edits are applied in the order the task gave them, and
// an edit whose precondition no longer holds is rejected.
class TaskPresolveApplyEdits : public TaskBase
{
public:
    // What to do after the edits have been applied, e.g., to record what the task has done in the record
    using AfterApply = std::function<void(const PresolveEditResult&)>;

    TaskPresolveApplyEdits(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer,
        AfterApply afterApply = nullptr);
    ~TaskPresolveApplyEdits() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
    AfterApply afterApply;

    // By edit, the variables whose bounds may be the only place of what a constraint implied once the edit is applied
    std::vector<std::vector<int>> getBoundCarriers();

    // Sets the initial bounds of substitution of these variables to their current bounds, for the applied edits
    void updateInitialBounds(const PresolveEditResult& result, const std::vector<std::vector<int>>& boundCarriers);
};

} // namespace SHOT
