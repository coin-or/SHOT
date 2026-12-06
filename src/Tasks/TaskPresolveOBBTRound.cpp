/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveOBBTRound.h"

#include "TaskPerformOBBT.h"

#include <utility>

namespace SHOT
{

TaskPresolveOBBTRound::TaskPresolveOBBTRound(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
{
}

TaskPresolveOBBTRound::~TaskPresolveOBBTRound() = default;

void TaskPresolveOBBTRound::run()
{
    record->OBBTRound++;

    TaskPerformOBBT taskPerformOBBT(env, record->problem, record->startingPoint);
    taskPerformOBBT.round = record->OBBTRound;
    taskPerformOBBT.timeOfEarlierRounds = record->OBBTTime;
    taskPerformOBBT.givenCutoff = record->cutoff;
    taskPerformOBBT.isSummaryShown = record->isSummaryShown;
    taskPerformOBBT.run();

    record->OBBTTime += taskPerformOBBT.time;
    record->numberOfTightenedVariablesInOBBTRound = taskPerformOBBT.numberOfTightenedVariables;
    record->numberOfTightenedBoundsInOBBTRound = taskPerformOBBT.numberOfTightenedBounds;
    record->isOBBTRoundCompleted = taskPerformOBBT.isCompleted;

    record->isTightenedByOBBT = record->isTightenedByOBBT || taskPerformOBBT.numberOfTightenedBounds > 0;
    record->result.numberOfTightenedVariables += taskPerformOBBT.numberOfTightenedVariables;
}

std::string TaskPresolveOBBTRound::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
