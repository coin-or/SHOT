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

// Finds linear equalities a_j * x_j + a_k * x_k = c in the problem of the presolve record, where x_j or x_k is in a
// nonlinear term, and writes edits to the buffer that substitute x_k = alpha * x_j + beta, with alpha = -a_j / a_k and
// beta = c / a_k, in all constraints and the objective, and remove the equality. The bounds of x_k become bounds of
// x_j. Merged terms can make the problem smaller and remove nonconvexity, e.g., x1 * x2 + x2 * x3 with x1 = x2 and
// x3 = 1 - x2 becomes x2. A continuous variable is eliminated rather than an integer one, and an integer one only with
// an integer factor and offset. A variable in a monomial or signomial term is not eliminated, since the term would
// become an expression. Each variable is in at most one pair in a round, so that chains are composed in later
// rounds.
class TaskPresolveProportionalVariables : public TaskBase
{
public:
    TaskPresolveProportionalVariables(
        EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveProportionalVariables() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
