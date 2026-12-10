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

// Substitutes a continuous variable x_k defined by a nonlinear equality d * x_k + h(y) = c in the problem of the
// presolve record, i.e., replaces x_k by (c - h(y)) / d in the constraints and the objective, and removes the equality.
// x_k may only be in linear terms, and the values of (c - h(y)) / d over the bounds of y have to be within the bounds
// of x_k, so that no bound constraint is needed. A substitution is only used if it does not make a convex constraint or
// objective nonconvex, e.g., t = x^2 in t <= 4 gives the convex x^2 <= 4 but in t >= 1 the nonconvex x^2 >= 1, and if
// copying h(y) into the functions of x_k adds at most Presolve.Substitution.MaxGrowth terms and expression nodes.
// When PresolveRecord::useOneSidedSubstitution is set, a one-sided constraint d * x_k + h(y) <= c (or >= c) also
// defines x_k if x_k is only in it and in the linear terms of the objective, which gets worse when x_k moves away from
// the side, e.g., min t s.t. t >= f(x) becomes min f(x). This only removes feasible points that are not optimal.
class TaskPresolveSubstitution : public TaskBase
{
public:
    TaskPresolveSubstitution(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer);
    ~TaskPresolveSubstitution() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    PresolveEditBufferPtr buffer;
};

} // namespace SHOT
