/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveApplyEdits.h"

#include "../Output.h"
#include "../Timing.h"

#include "../Debug/RunRecord.h"
#include "../Model/Problem.h"

#include <algorithm>
#include <cassert>
#include <utility>

namespace SHOT
{

TaskPresolveApplyEdits::TaskPresolveApplyEdits(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer, AfterApply afterApply)
    : TaskBase(envPtr)
    , record(std::move(presolveRecord))
    , buffer(std::move(editBuffer))
    , afterApply(std::move(afterApply))
{
}

TaskPresolveApplyEdits::~TaskPresolveApplyEdits() = default;

void TaskPresolveApplyEdits::run()
{
    auto& problem = record->problem;

#ifndef NDEBUG
    // A task that computes edits only reads the problem
    if(buffer->problemState && *buffer->problemState != problem->getStateHash())
    {
        env->output->outputError(" A presolve task has changed the problem instead of giving its changes as edits.");
        assert(false);
    }
#endif

    double startTime = env->timing->getElapsedTime("Total");

    // The variables whose bounds an edit may make the only place of what a constraint implied, by the edit
    std::vector<std::vector<int>> boundCarriers;

    if(!record->initialBounds.empty())
        boundCarriers = getBoundCarriers();

    int contradictionsBefore = problem->numberOfBoundContradictions;
    auto result = problem->applyPresolveEdits(buffer->edits);

    if(buffer->hasStep)
        problem->setBoundContradictionTechnique(contradictionsBefore, buffer->step.description);

    // A known solution that the edits cut off is found with the edit
    if(auto reference = getReferenceSolution(env); reference && reference->isActive())
        reference->checkPresolveEdits(env, problem, buffer->edits, result);

    if(!record->initialBounds.empty())
        updateInitialBounds(result, boundCarriers);

    if(result.numberOfAppliedEdits > 0)
        record->isChangedInRound = true;

    // Keep later rounds that changed the problem or encountered a contradiction.
    if(buffer->hasStep && (buffer->step.round <= 1 || result.numberOfAppliedEdits > 0 || result.isInfeasible))
    {
        buffer->step.numberOfContradictions = result.isInfeasible ? 1 : 0;
        buffer->step.numberOfTightenedVariables = result.numberOfTightenedVariables;
        buffer->step.numberOfFoldedVariables = result.numberOfFoldedVariables;
        buffer->step.numberOfRemovedConstraints = result.numberOfRemovedConstraints;
        buffer->step.numberOfRemovedConstraintSides = result.numberOfRemovedConstraintSides;
        buffer->step.numberOfTightenedCoefficients = result.numberOfChangedCoefficients;
        buffer->step.numberOfSubstitutedVariables = result.numberOfSubstitutedVariables;
        buffer->step.numberOfReplacedExpressions = result.numberOfReplacedExpressions;
        buffer->step.numberOfAddedConstraints = result.numberOfAddedConstraints;
        buffer->step.time += env->timing->getElapsedTime("Total") - startTime;
        record->steps.push_back(buffer->step);
    }

    if(result.numberOfRejectedEdits > 0)
        env->output->outputDebug(fmt::format("  - {} presolve edits were rejected.", result.numberOfRejectedEdits));

    if(afterApply)
        afterApply(result);

    buffer->clear();
}

std::vector<std::vector<int>> TaskPresolveApplyEdits::getBoundCarriers()
{
    std::vector<std::vector<int>> carriers(buffer->edits.size());

    for(size_t i = 0; i < buffer->edits.size(); i++)
    {
        const auto& edit = buffer->edits[i];

        switch(edit.type)
        {
        case E_PresolveEditType::RemoveConstraint:
        case E_PresolveEditType::RemoveConstraintSide:
        case E_PresolveEditType::SubstituteDefinition:
            // The removed constraint, or the definition moved into the other functions, may have implied the bounds
            // of its variables
            if(edit.constraint)
            {
                for(auto& V : *edit.constraint->getGradientSparsityPattern())
                    carriers[i].push_back(V->getIndex());
            }

            break;
        case E_PresolveEditType::SubstituteVariable:
            // The bounds of the substituted variable are moved to the representative
            if(edit.representativeIndex >= 0)
                carriers[i].push_back(edit.representativeIndex);

            break;
        default:
            break;
        }
    }

    return (carriers);
}

void TaskPresolveApplyEdits::updateInitialBounds(
    const PresolveEditResult& result, const std::vector<std::vector<int>>& boundCarriers)
{
    auto& problem = record->problem;

    for(size_t i = 0; i < boundCarriers.size() && i < result.statuses.size(); i++)
    {
        if(result.statuses[i] != E_PresolveEditStatus::Applied)
            continue;

        // The current bounds are no longer only implied by the constraints, so a substitution has to keep them
        for(int index : boundCarriers[i])
        {
            auto position = static_cast<size_t>(index);

            if(position >= record->initialBounds.size())
                continue;

            auto& V = problem->allVariables[position];
            auto& [lowerBound, upperBound] = record->initialBounds[position];
            lowerBound = std::max(lowerBound, V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound);
            upperBound = std::min(upperBound, V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
        }
    }
}

std::string TaskPresolveApplyEdits::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
