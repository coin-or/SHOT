/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskHandler.h"

#include "Output.h"

#include "Debug/RunRecord.h"

#include <algorithm>
#include <utility>

namespace SHOT
{

TaskHandler::TaskHandler(EnvironmentPtr envPtr, std::string stageName) : stage(std::move(stageName))
{
    env = envPtr;

    nextTask = taskIDMap.begin();
}

void TaskHandler::addTask(TaskPtr task, std::string taskID)
{
    taskIDMap.emplace_back(taskID, task);

    if(nextTask == taskIDMap.end())
    {
        nextTask = taskIDMap.begin();
    }

    // Checks if this task has been added previously, otherwise adds it to the list of all tasks
    bool found = (std::find(allTasks.begin(), allTasks.end(), task) != allTasks.end());

    if(!found)
        allTasks.push_back(task);
}

bool TaskHandler::getNextTask(TaskPtr& task)
{
    while(nextTask != taskIDMap.end() && !nextTask->second->isActive())
        nextTask++;

    if(nextTask == taskIDMap.end())
        return (false);

    task = (nextTask->second);

    if(env->output->isPhaseLogActive())
        env->output->outputPhase("Task " + nextTask->first);

    if(auto boundChangeLog = getBoundChangeLog(env); boundChangeLog && boundChangeLog->isActive())
        boundChangeLog->setTask(stage, nextTask->first);

    // The solution is finalized from the FinalizeSolution task until SHOT terminates, unless a final reduction cut in
    // it returns to the main loop
    finalizing = (nextTask->first == "FinalizeSolution" || (finalizing && nextTask->first == "Terminate"));

    nextTask++;

    return (true);
}

void TaskHandler::setNextTask(std::string taskID)
{
    bool isFound = false;

    for(auto it = taskIDMap.begin(); it != taskIDMap.end(); ++it)
    {
        if(it->first == taskID)
        {
            nextTask = it;
            isFound = true;
            break;
        }
    }

    if(!isFound)
    {
        // Cannot find the specified task
        TaskExceptionNotFound e(env, taskID);
        throw(e);
    }
}

void TaskHandler::run()
{
    TaskPtr task;

    // The tasks give the technique of the bound changes until they are finished
    ScopedBoundChangeContext boundChangeContext(getBoundChangeLog(env), stage, "");

    while(getNextTask(task))
    {
#ifdef SIMPLE_OUTPUT_CHARS
        env->output->outputTrace("---- Started task:  " + task->getType());
        task->run();
        env->output->outputTrace("---- Finished task: " + task->getType());
#else
        env->output->outputTrace("┌─── Started task:  " + task->getType());
        task->run();
        env->output->outputTrace("└─── Finished task: " + task->getType());
#endif
    }
}

void TaskHandler::clearTasks()
{
    taskIDMap.clear();
    nextTask = taskIDMap.end();
    finalizing = false;
}

TaskPtr TaskHandler::getTask(std::string taskID)
{
    for(auto& it : taskIDMap)
    {
        if(it.first == taskID)
        {
            return (it.second);
        }
    }

    // Cannot find the specified task
    TaskExceptionNotFound e(env, taskID);
    throw(e);
}
} // namespace SHOT