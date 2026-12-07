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

// One round of optimality-based bound tightening of the problem of the presolve record. The round number and the time
// of the earlier rounds are taken from the record, and the results of the round are written to it.
class TaskPresolveOptimalityBasedBoundTighteningRound : public TaskBase
{
public:
    TaskPresolveOptimalityBasedBoundTighteningRound(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord);
    ~TaskPresolveOptimalityBasedBoundTighteningRound() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
};

} // namespace SHOT
