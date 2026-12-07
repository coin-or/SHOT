/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveFoldFixedVariables.h"

#include "../Timing.h"

#include "../Model/IntervalDerivatives.h"
#include "../Model/Problem.h"

#include <algorithm>
#include <set>
#include <utility>

namespace SHOT
{

TaskPresolveFoldFixedVariables::TaskPresolveFoldFixedVariables(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveFoldFixedVariables::~TaskPresolveFoldFixedVariables() = default;

void TaskPresolveFoldFixedVariables::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    // An artificial bound is not a bound of the problem, and a semicontinuous variable with equal bounds can still be
    // zero
    std::set<VariablePtr> candidates;

    for(auto& V : problem->allVariables)
    {
        if(!V->properties.isNonlinear || V->lowerBound != V->upperBound || V->properties.hasArtificialLowerBound
            || V->properties.hasArtificialUpperBound || V->properties.type == E_VariableType::Semicontinuous
            || V->properties.type == E_VariableType::Semiinteger || V == problem->auxiliaryObjectiveVariable
            || V == problem->antiEpigraphObjectiveVariable || problem->isEliminated(V->getIndex()))
            continue;

        candidates.insert(V);
    }

    // A nonlinear expression that is not defined everywhere in the box, e.g., log(x) with x = 0, would become an
    // undefined constant, so its fixed variables are not folded
    if(!candidates.empty())
    {
        const auto& box = problem->getVariableBounds();

        auto excludeIfUndefined = [&](const NonlinearExpressionPtr& expression, const Variables& variables)
        {
            if(!expression
                || std::none_of(variables.begin(), variables.end(),
                    [&candidates](const VariablePtr& V) { return (candidates.count(V) > 0); }))
                return;

            if(calculateIntervalDerivatives(expression, box, 0).isDefinedOnBox)
                return;

            for(auto& V : variables)
                candidates.erase(V);
        };

        for(auto& C : problem->nonlinearConstraints)
        {
            if(!C->properties.hasNonalgebraicPart)
                excludeIfUndefined(C->nonlinearExpression, C->variablesInNonlinearExpression);
        }

        if(auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(problem->objectiveFunction);
            objective && !objective->properties.hasNonalgebraicPart)
            excludeIfUndefined(objective->nonlinearExpression, objective->variablesInNonlinearExpression);
    }

    for(auto& V : problem->allVariables)
    {
        if(candidates.count(V) == 0)
            continue;

        auto edit = PresolveEdit::foldFixedVariable(V->getIndex());
        edit.reason = "fold the fixed variable " + V->name;
        buffer->edits.push_back(edit);
    }

    buffer->step.type = E_PresolveStepType::FoldFixedVariables;
    buffer->step.description = "Fixed variables folded";
    buffer->step.round = record->round;
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    buffer->hasStep = true;
}

std::string TaskPresolveFoldFixedVariables::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
