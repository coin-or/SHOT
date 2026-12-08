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

// Fixes variables of the problem of the presolve record at a bound when moving them towards it keeps every constraint
// fulfilled and does not make the objective worse, which the signs of the derivatives over the bounds of the
// variables show. A constraint f(x) <= U whose derivative in x_j is nonnegative allows x_j to decrease, and one with
// two sides, or a derivative whose sign is unknown, allows neither. If the objective strictly improves towards the
// bound, every optimal solution has the variable there; otherwise, e.g., when the variable is not in the objective,
// at least one optimal solution does. These remove feasible points, so they need Presolve.DualReductions, and the
// fixed bounds are not used in the problem given by the user.
class TaskPresolveMonotonicity : public TaskBase
{
public:
    TaskPresolveMonotonicity(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveMonotonicity() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
