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

// Finds the constraints of the problem of the presolve record that the bounds of the variables imply, and writes edits
// to the buffer that remove them, or only the side that is implied, e.g., the lower side of a convex constraint
// L <= f(x) <= U, which then becomes convex.
class TaskPresolveRedundantConstraints : public TaskBase
{
public:
    TaskPresolveRedundantConstraints(
        EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveRedundantConstraints() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
