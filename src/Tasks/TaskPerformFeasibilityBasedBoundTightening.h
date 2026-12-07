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

// Feasibility-based bound tightening of the problem of the presolve record
class TaskPerformFeasibilityBasedBoundTightening : public TaskBase
{
public:
    TaskPerformFeasibilityBasedBoundTightening(
        EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, std::string FBBTDescription = "Feasibility-based");
    ~TaskPerformFeasibilityBasedBoundTightening() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
    std::string description;
};

} // namespace SHOT
