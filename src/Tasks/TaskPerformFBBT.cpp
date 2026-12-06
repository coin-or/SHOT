/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPerformFBBT.h"

#include "../Model/Problem.h"

#include <utility>

namespace SHOT
{

TaskPerformFBBT::TaskPerformFBBT(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, std::string FBBTDescription)
    : TaskBase(envPtr), record(std::move(presolveRecord)), description(std::move(FBBTDescription))
{
}

TaskPerformFBBT::~TaskPerformFBBT() = default;

void TaskPerformFBBT::run() { record->result += record->problem->doFBBT(description, record->isSummaryShown); }

std::string TaskPerformFBBT::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
