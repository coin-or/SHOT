/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskBoundTighteningCallback.h"

#include "../Callback.h"
#include "../Output.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <utility>

namespace SHOT
{

TaskBoundTighteningCallback::TaskBoundTighteningCallback(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskBoundTighteningCallback::~TaskBoundTighteningCallback() = default;

void TaskBoundTighteningCallback::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

    auto context = std::make_shared<BoundTighteningContext>(env, problem);
    env->callbacks->invoke(*context);

    // The actions have been discarded if a callback failed
    auto& lowerBounds = context->getProposedVariableLowerBounds();
    auto& upperBounds = context->getProposedVariableUpperBounds();

    // The context reports a missing bound as infinite, which SHOT stores as the largest double
    for(size_t i = 0; i < lowerBounds.size(); i++)
    {
        buffer->edits.push_back(PresolveEdit::tightenVariableBounds(
            static_cast<int>(i), std::max(lowerBounds[i], SHOT_DBL_MIN), std::min(upperBounds[i], SHOT_DBL_MAX)));
    }

    context->invalidate();

    buffer->step.type = E_PresolveStepType::Callback;
    buffer->step.description = "Callback";
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    buffer->hasStep = true;
}

std::string TaskBoundTighteningCallback::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
