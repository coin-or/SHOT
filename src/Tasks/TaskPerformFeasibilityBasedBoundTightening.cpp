/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPerformFeasibilityBasedBoundTightening.h"

#include "../Model/Problem.h"
#include "../Presolve/FeasibilityBasedBoundTightening.h"

#include <utility>

namespace SHOT
{

TaskPerformFeasibilityBasedBoundTightening::TaskPerformFeasibilityBasedBoundTightening(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, std::string FBBTDescription)
    : TaskBase(envPtr), record(std::move(presolveRecord)), description(std::move(FBBTDescription))
{
}

TaskPerformFeasibilityBasedBoundTightening::~TaskPerformFeasibilityBasedBoundTightening() = default;

void TaskPerformFeasibilityBasedBoundTightening::run()
{
    auto result = FeasibilityBasedBoundTightening::run(
        record->problem, record->isDuringSolution ? "BoundTighteningDuringSolution" : "");
    record->result += result;

    PresolveStep step;
    step.type = E_PresolveStepType::FeasibilityBased;
    step.description = description;
    step.numberOfTightenedVariables = result.numberOfTightenedVariables;
    step.numberOfPasses = result.numberOfPasses;
    step.numberOfContradictions = result.numberOfContradictions;
    step.stopReason = result.isInterrupted ? "time limit" : "";
    step.time = result.time;
    step.round = record->round;

    record->problem->setBoundContradictionTechnique(
        record->problem->numberOfBoundContradictions - result.numberOfContradictions, description);

    if(result.hasNewlyTightenedVariable)
        record->isChangedInRound = true;

    // Omit uneventful later rounds, keeping interruptions even when they produced no tightening.
    if(step.round <= 1 || result.numberOfTightenedVariables > 0 || result.numberOfContradictions > 0
        || result.isInterrupted)
        record->steps.push_back(step);
}

std::string TaskPerformFeasibilityBasedBoundTightening::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
