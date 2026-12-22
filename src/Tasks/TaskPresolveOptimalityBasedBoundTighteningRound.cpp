/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveOptimalityBasedBoundTighteningRound.h"

#include "TaskPerformOptimalityBasedBoundTightening.h"

#include "../Debug/RunRecord.h"
#include "../Model/Problem.h"
#include "../Output.h"

#include <utility>

namespace SHOT
{

TaskPresolveOptimalityBasedBoundTighteningRound::TaskPresolveOptimalityBasedBoundTighteningRound(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
{
}

TaskPresolveOptimalityBasedBoundTighteningRound::~TaskPresolveOptimalityBasedBoundTighteningRound() = default;

void TaskPresolveOptimalityBasedBoundTighteningRound::run()
{
    record->OBBTRound++;

    if(auto boundChangeLog = getBoundChangeLog(env))
        boundChangeLog->setRound(record->OBBTRound);

    if(env->output->isPhaseLogActive())
        env->output->outputPhase(fmt::format("Optimality-based bound tightening round {}", record->OBBTRound));

    TaskPerformOptimalityBasedBoundTightening taskPerformOBBT(env, record->problem, record->startingPoint);
    taskPerformOBBT.round = record->OBBTRound;
    taskPerformOBBT.timeOfEarlierRounds = record->OBBTTime;
    taskPerformOBBT.givenCutoff = record->cutoff;

    if(record->isDuringSolution)
        taskPerformOBBT.timer = "BoundTighteningDuringSolution";

    int contradictionsBefore = record->problem->numberOfBoundContradictions;
    taskPerformOBBT.run();

    record->OBBTTime += taskPerformOBBT.time;
    record->numberOfTightenedVariablesInOBBTRound = taskPerformOBBT.numberOfTightenedVariables;
    record->numberOfTightenedBoundsInOBBTRound = taskPerformOBBT.numberOfTightenedBounds;
    record->isOBBTRoundCompleted = taskPerformOBBT.isCompleted;

    record->isTightenedByOBBT = record->isTightenedByOBBT || taskPerformOBBT.numberOfTightenedBounds > 0;
    record->result.numberOfTightenedVariables += taskPerformOBBT.numberOfTightenedVariables;

    PresolveStep step;
    step.type = E_PresolveStepType::OptimalityBased;
    step.description
        = (record->OBBTRound > 1) ? fmt::format("Optimality-based, round {}", record->OBBTRound) : "Optimality-based";
    step.numberOfTightenedVariables = taskPerformOBBT.numberOfTightenedVariables;
    step.numberOfPasses = taskPerformOBBT.numberOfSolves;
    step.numberOfContradictions = record->problem->numberOfBoundContradictions - contradictionsBefore;
    step.stopReason = taskPerformOBBT.stopReason;
    step.objectiveCutoff = taskPerformOBBT.objectiveCutoff;
    step.time = taskPerformOBBT.time;
    record->steps.push_back(step);

    record->problem->setBoundContradictionTechnique(contradictionsBefore, step.description);
}

std::string TaskPresolveOptimalityBasedBoundTighteningRound::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
