/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Environment.h"
#include "../Structs.h"

#include "PresolveRecord.h"

namespace SHOT
{

// The presolve of a problem as a list of tasks with a task handler of its own, built like the solution strategies.
// The tasks share a presolve record. Today the presolve is the bound tightening: the initial polyhedral outer
// approximation, feasibility-based and optimality-based bound tightening, and the BoundTightening callbacks. It is
// run for the original problem in Solver::setProblem() and for the reformulated problem in TaskReformulateProblem.
class PresolveStrategy
{
public:
    // The starting point, if any, can give the objective cutoff of optimality-based bound tightening
    PresolveStrategy(EnvironmentPtr envPtr, ProblemPtr problem, VectorDouble startingPoint = { });
    ~PresolveStrategy();

    void run();

    PresolveRecordPtr getRecord() const { return (record); }

private:
    EnvironmentPtr env;
    TaskHandlerPtr tasks;
    PresolveRecordPtr record;
};

} // namespace SHOT
