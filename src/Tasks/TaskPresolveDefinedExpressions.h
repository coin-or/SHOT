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

// Finds equalities d * x_k + q * h(y) = c whose only linear term is x_k and whose nonlinear part is a single quadratic,
// monomial or signomial term or a nonlinear expression h(y), and whose h(y) also occurs in another constraint or the
// objective. Each such h(y) is then replaced by (c - d * x_k) / q there, e.g., x_7 = x_3 * x_4 makes
// x_3 * x_4 + x_1 <= 10 the linear x_7 + x_1 <= 10, and the equality is kept. When several equalities define the same
// h(y), the first one is used, so the others become linear equalities between the defined variables. The feasible set
// is unchanged.
class TaskPresolveDefinedExpressions : public TaskBase
{
public:
    TaskPresolveDefinedExpressions(
        EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveDefinedExpressions() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
