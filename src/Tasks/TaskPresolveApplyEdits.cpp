/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveApplyEdits.h"

#include "../Output.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <cassert>
#include <utility>

namespace SHOT
{

TaskPresolveApplyEdits::TaskPresolveApplyEdits(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer, AfterApply afterApply)
    : TaskBase(envPtr)
    , record(std::move(presolveRecord))
    , buffer(std::move(editBuffer))
    , afterApply(std::move(afterApply))
{
}

TaskPresolveApplyEdits::~TaskPresolveApplyEdits() = default;

void TaskPresolveApplyEdits::run()
{
    auto& problem = record->problem;

#ifndef NDEBUG
    // A task that computes edits only reads the problem
    if(buffer->problemState && *buffer->problemState != problem->getStateHash())
    {
        env->output->outputError(" A presolve task has changed the problem instead of giving its changes as edits.");
        assert(false);
    }
#endif

    double startTime = env->timing->getElapsedTime("Total");

    auto result = problem->applyPresolveEdits(buffer->edits);

    if(result.numberOfAppliedEdits > 0)
        record->isChangedInRound = true;

    // A step in a later round of the reductions is only shown if it has changed the problem
    if(buffer->hasStep && (buffer->step.round <= 1 || result.numberOfAppliedEdits > 0))
    {
        buffer->step.numberOfTightenedVariables = result.numberOfTightenedVariables;
        buffer->step.numberOfFoldedVariables = result.numberOfFoldedVariables;
        buffer->step.numberOfRemovedConstraints = result.numberOfRemovedConstraints;
        buffer->step.numberOfRemovedConstraintSides = result.numberOfRemovedConstraintSides;
        buffer->step.numberOfTightenedCoefficients = result.numberOfChangedCoefficients;
        buffer->step.numberOfSubstitutedVariables = result.numberOfSubstitutedVariables;
        buffer->step.numberOfAddedConstraints = result.numberOfAddedConstraints;
        buffer->step.time += env->timing->getElapsedTime("Total") - startTime;
        record->steps.push_back(buffer->step);
    }

    if(result.numberOfRejectedEdits > 0)
        env->output->outputDebug(fmt::format("  - {} presolve edits were rejected.", result.numberOfRejectedEdits));

    if(afterApply)
        afterApply(result);

    buffer->clear();
}

std::string TaskPresolveApplyEdits::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
