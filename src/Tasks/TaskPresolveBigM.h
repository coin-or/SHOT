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

// Tightens big-M coefficients of binary variables in one-sided nonlinear constraints g(x) + a * z <= U of the problem
// of the presolve record, where z is binary and only in the linear terms. With G an upper bound of g over the bounds of
// the variables, z = 0 requires g <= min(U, G) and z = 1 requires g <= min(U - a, G), and the constraint is rewritten
// with these right-hand sides. E.g., g + 8 * z <= 10 with g <= 6 becomes g + 4 * z <= 6. If a value of z leaves no
// room for g, z is fixed to the other value. A constraint with only a lower side is held by the problem with an upper
// side. The MIP solver cannot do this, since it only sees the linearizations of g.
class TaskPresolveBigM : public TaskBase
{
public:
    TaskPresolveBigM(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveBigM() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
