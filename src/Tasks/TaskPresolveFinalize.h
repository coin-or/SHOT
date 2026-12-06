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

#include "../Presolve/PresolveRecord.h"

namespace SHOT
{

// Concludes the presolve: marks the problem as infeasible if bound tightening has emptied the domain of a variable,
// and uses the bounds of the objective function as a dual bound and a cutoff
class TaskPresolveFinalize : public TaskBase
{
public:
    TaskPresolveFinalize(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord);
    ~TaskPresolveFinalize() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;

    // Marks the problem as infeasible when bound tightening has emptied the domain of a variable
    void terminateIfInfeasible();

    // Uses the bounds of the objective function over the variable bounds as a dual bound and a cutoff
    void updateObjectiveBounds();
};

} // namespace SHOT
