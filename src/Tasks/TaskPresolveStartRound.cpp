/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveStartRound.h"

#include "../Debug/RunRecord.h"
#include "../Output.h"

#include <utility>

namespace SHOT
{

TaskPresolveStartRound::TaskPresolveStartRound(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
{
}

TaskPresolveStartRound::~TaskPresolveStartRound() = default;

void TaskPresolveStartRound::run()
{
    record->round++;

    if(auto boundChangeLog = getBoundChangeLog(env))
        boundChangeLog->setRound(record->round);

    if(env->output->isPhaseLogActive())
        env->output->outputPhase(fmt::format("Presolve round {}", record->round));

    record->isChangedInRound = false;
}

std::string TaskPresolveStartRound::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
