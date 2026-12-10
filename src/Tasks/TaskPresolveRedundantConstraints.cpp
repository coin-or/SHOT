/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveRedundantConstraints.h"

#include "../Settings.h"
#include "../Timing.h"

#include "../Model/IntervalDerivatives.h"
#include "../Model/Problem.h"

#include <cmath>
#include <utility>

namespace SHOT
{

TaskPresolveRedundantConstraints::TaskPresolveRedundantConstraints(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveRedundantConstraints::~TaskPresolveRedundantConstraints() = default;

void TaskPresolveRedundantConstraints::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    double absoluteTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Absolute");
    double relativeTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Relative");

    // The values are not rounded outwards, so a side is only implied with a margin
    auto margin = [&](double bound) { return (absoluteTolerance + relativeTolerance * std::abs(bound)); };

    // An artificial bound is not a bound of the problem, and SHOT can remove it during the solution process, but not
    // restore a removed constraint
    IntervalVector box;
    box.reserve(problem->allVariables.size());

    for(auto& V : problem->allVariables)
    {
        box.emplace_back(V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound,
            V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
    }

    for(auto& C : problem->numericConstraints)
    {
        if(C->properties.isPresolveProtected || C->properties.hasNonalgebraicPart)
            continue;

        bool hasLowerSide = (C->valueLHS > SHOT_DBL_MIN);
        bool hasUpperSide = (C->valueRHS < SHOT_DBL_MAX);

        // A function that is not defined everywhere in the box also restricts the variables to where it is defined,
        // e.g., sqrt(x) <= 2 with x in [-1, 1] also gives x >= 0
        auto derivatives = C->calculateIntervalDerivatives(box, 0);

        if(!derivatives.isDefinedOnBox)
            continue;

        // An equality is only implied if its function is constant over the box, e.g., if all its variables are fixed,
        // so it is removed if the function stays within the margin of the right-hand side
        if(C->valueLHS == C->valueRHS)
        {
            if(derivatives.value.l() >= C->valueRHS - margin(C->valueRHS)
                && derivatives.value.u() <= C->valueRHS + margin(C->valueRHS))
            {
                auto edit = PresolveEdit::removeConstraint(C);
                edit.reason = "remove the equality " + C->name + ", which is constant over the bounds";
                buffer->edits.push_back(edit);
            }

            continue;
        }

        bool isLowerSideImplied = !hasLowerSide || derivatives.value.l() >= C->valueLHS + margin(C->valueLHS);
        bool isUpperSideImplied = !hasUpperSide || derivatives.value.u() <= C->valueRHS - margin(C->valueRHS);

        if(isLowerSideImplied && isUpperSideImplied)
        {
            auto edit = PresolveEdit::removeConstraint(C);
            edit.reason = "remove the redundant constraint " + C->name;
            buffer->edits.push_back(edit);
        }
        else if(isLowerSideImplied && hasLowerSide)
        {
            auto edit = PresolveEdit::removeConstraintSide(C, E_ConstraintSide::Lower);
            edit.reason = "remove the redundant lower side of " + C->name;
            buffer->edits.push_back(edit);
        }
        else if(isUpperSideImplied && hasUpperSide)
        {
            auto edit = PresolveEdit::removeConstraintSide(C, E_ConstraintSide::Upper);
            edit.reason = "remove the redundant upper side of " + C->name;
            buffer->edits.push_back(edit);
        }
    }

    buffer->step.type = E_PresolveStepType::RedundantConstraints;
    buffer->step.description = "Redundant constraints";
    buffer->step.round = record->round;
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    buffer->hasStep = true;
}

std::string TaskPresolveRedundantConstraints::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
