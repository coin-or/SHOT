/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveCallback.h"

#include "../Callback.h"
#include "../Enums.h"
#include "../Output.h"
#include "../Settings.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <utility>

namespace SHOT
{

TaskPresolveCallback::TaskPresolveCallback(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveCallback::~TaskPresolveCallback() = default;

void TaskPresolveCallback::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

    auto dualReductions
        = static_cast<ES_PresolveDualReductions>(env->settings->getSetting<int>("Presolve.DualReductions"));

    auto context = std::make_shared<PresolveContext>(env, problem, record->round);
    env->callbacks->invoke(*context);

    // The actions have been discarded if a callback failed
    int numberOfDisallowed = 0;

    for(auto& edit : context->getEdits())
    {
        bool isAllowed = edit.reductionClass == E_PresolveReductionClass::Equivalent
            || (edit.reductionClass == E_PresolveReductionClass::AllOptima
                && dualReductions != ES_PresolveDualReductions::None)
            || (edit.reductionClass == E_PresolveReductionClass::OneOptimum
                && dualReductions == ES_PresolveDualReductions::OneOptimum);

        if(!isAllowed)
        {
            numberOfDisallowed++;
            continue;
        }

        buffer->edits.push_back(edit);
    }

    context->invalidate();

    if(numberOfDisallowed > 0)
    {
        env->output->outputInfo(fmt::format("  {} {} of a Presolve callback not applied, since Presolve.DualReductions "
                                            "does not allow removing the optimal solutions they remove.",
            numberOfDisallowed, numberOfDisallowed == 1 ? "action" : "actions"));
    }

    buffer->step.type = E_PresolveStepType::Callback;
    buffer->step.description = "Presolve callback";
    buffer->step.round = record->round;
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    buffer->hasStep = true;
}

std::string TaskPresolveCallback::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
