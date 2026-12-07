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

// Finds the fixed variables in the nonlinear terms of the problem of the presolve record, and writes an edit for each
// to the buffer, which replaces the variable by its value there, e.g., x * y with x = 2 becomes 2 * y. The constraints
// and the objective function are then classified again, so that, e.g., a nonlinear constraint can become linear.
class TaskPresolveFoldFixedVariables : public TaskBase
{
public:
    TaskPresolveFoldFixedVariables(
        EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveFoldFixedVariables() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
