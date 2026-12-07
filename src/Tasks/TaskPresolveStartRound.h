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

// Starts a round of the presolve reductions, which are repeated while a round changes the problem
class TaskPresolveStartRound : public TaskBase
{
public:
    TaskPresolveStartRound(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord);
    ~TaskPresolveStartRound() override;

    void run() override;
    std::string getType() override;

private:
    PresolveRecordPtr record;
};

} // namespace SHOT
