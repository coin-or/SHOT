/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <memory>
#include <string>

namespace SHOT
{
class TaskGoto : public TaskBase
{
public:
    // The task is looked up in the given task handler, or in env->tasks when it runs if none is given. The handler can
    // hold this task, so it is not kept alive by it.
    TaskGoto(EnvironmentPtr envPtr, std::string taskID, const TaskHandlerPtr& handler = nullptr);
    ~TaskGoto() override;

    void run() override;
    std::string getType() override;

private:
    std::string gotoTaskID;
    std::weak_ptr<TaskHandler> taskHandler;
    bool isHandlerGiven;
};
} // namespace SHOT