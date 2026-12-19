/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <atomic>
#include <list>
#include <string>
#include <utility>

#include "Tasks/TaskBase.h"
#include "Tasks/TaskException.h"

namespace SHOT
{
class TaskBase;

class TaskHandler
{
public:
    // The stage names the bound changes of the tasks in the debug mode, e.g., presolve
    TaskHandler(EnvironmentPtr envPtr, std::string stageName = "solve");
    ~TaskHandler() = default;

    void addTask(TaskPtr task, std::string taskID);
    bool getNextTask(TaskPtr& task);
    void setNextTask(std::string taskID);
    void clearTasks();

    TaskPtr getTask(std::string taskID);

    /// Runs the tasks from the next one until none is left, with a trace line before and after each
    void run();

    void terminate() { terminated = true; }
    inline bool isTerminated() const { return terminated; }

    /// Whether the solution is being finalized, i.e., the FinalizeSolution task or the Terminate task after it runs
    inline bool isFinalizing() const { return finalizing; }

private:
    std::list<std::pair<std::string, TaskPtr>>::iterator nextTask;
    std::list<std::pair<std::string, TaskPtr>> taskIDMap;
    std::list<TaskPtr> allTasks;

    EnvironmentPtr env;
    std::string stage;

    // Atomic, so that tasks running in parallel can read it
    std::atomic<bool> terminated = false;
    bool finalizing = false;
};
}