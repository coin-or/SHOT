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

TaskBoundTighteningCallback::TaskBoundTighteningCallback(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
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

    int numberOfTightenedVariables = 0;

    // The context reports a missing bound as infinite, which SHOT stores as the largest double
    for(size_t i = 0; i < lowerBounds.size(); i++)
    {
        auto bound = Interval(std::max(lowerBounds[i], SHOT_DBL_MIN), std::min(upperBounds[i], SHOT_DBL_MAX));

        if(problem->allVariables[i]->tightenBounds(bound))
            numberOfTightenedVariables++;
    }

    context->invalidate();

    PresolveStep step;
    step.type = E_PresolveStepType::Callback;
    step.description = "Callback";
    step.numberOfTightenedVariables = numberOfTightenedVariables;
    step.time = env->timing->getElapsedTime("Total") - startTime;
    record->steps.push_back(step);

    env->output->outputDebug(fmt::format("  - Callback: {} variables tightened.", numberOfTightenedVariables));

    if(numberOfTightenedVariables == 0)
        return;

    record->isTightenedByCallback = true;

    // As in the bound tightening of the reformulated problem, the bounds of its original variables are also bounds in
    // the original problem
    problem->copyTightenedBoundsToOriginalProblem();
}

std::string TaskBoundTighteningCallback::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
