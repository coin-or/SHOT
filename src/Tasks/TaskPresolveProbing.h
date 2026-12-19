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

// Probes binary variables of the problem of the presolve record with feasibility-based bound tightening, also through
// the nonlinear constraints, which the MIP solver only sees as linearizations. A binary variable is fixed to 0 and to 1
// in two trial boxes, and the bounds are propagated through the constraints whose variables change, at most
// Presolve.Probing.MaxRowVisits times for each value. A value whose box shows a contradiction fixes the variable to
// the other value, e.g., -2 * z <= x <= 2 * z forces x = 0 for z = 0, which contradicts x^2 >= 1, and the variables
// then get the bounds of the box of that value. If both values are feasible, the variables get the bounds of the union
// of the two boxes. These bounds hold for every feasible point. With a positive MaxConditionalRows budget, differing
// bounds in the two boxes can also produce linear constraints between the binary and a continuous variable. Only the
// binary variables that share a constraint with a variable in a nonlinear term are probed, at most
// Presolve.Probing.MaxVariables of them, those whose variables are in the most nonlinear terms first.
class TaskPresolveProbing : public TaskBase
{
public:
    TaskPresolveProbing(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveProbing() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
