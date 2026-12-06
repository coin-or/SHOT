/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskGoto.h"

#include "../Output.h"
#include "../TaskHandler.h"

namespace SHOT
{

TaskGoto::TaskGoto(EnvironmentPtr envPtr, std::string taskID, const TaskHandlerPtr& handler)
    : TaskBase(envPtr), gotoTaskID(taskID), taskHandler(handler), isHandlerGiven(handler != nullptr)
{
}

TaskGoto::~TaskGoto() = default;

void TaskGoto::run()
{
    auto handler = isHandlerGiven ? taskHandler.lock() : env->tasks;

    if(!handler)
    {
        env->output->outputError("Could not go to task " + gotoTaskID + ", since its task handler no longer exists.");
        return;
    }

    try
    {
        handler->setNextTask(gotoTaskID);
    }
    catch(TaskExceptionNotFound&)
    {
        env->output->outputError("Could not find task: " + gotoTaskID);
    }
}

std::string TaskGoto::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT