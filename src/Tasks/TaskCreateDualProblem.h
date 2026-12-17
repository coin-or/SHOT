/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include "TaskCreateMIPProblem.h"

namespace SHOT
{
class TaskCreateDualProblem : public TaskBase
{
public:
    TaskCreateDualProblem(EnvironmentPtr envPtr);
    ~TaskCreateDualProblem() override;

    void run() override;
    std::string getType() override;

    // Whether the dual problem was created, which it is not when the time limit was reached before
    bool isDualProblemCreated() const { return (!isTimeLimitReachedBeforeCreation); }

private:
    std::shared_ptr<TaskCreateMIPProblem> taskCreateMIPProblem;

    // Whether the time limit had been reached before the dual problem was created, so that it was not created
    bool isTimeLimitReachedBeforeCreation = false;
};
} // namespace SHOT