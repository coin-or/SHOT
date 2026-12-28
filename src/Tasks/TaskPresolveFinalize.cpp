/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveFinalize.h"

#include "../DualSolver.h"
#include "../Results.h"
#include "../Settings.h"

#include "../MIPSolver/MIPSolverBase.h"
#include "../Model/Problem.h"
#include "../Model/ScopedArtificialBoundRelaxation.h"

#include <utility>

namespace SHOT
{

TaskPresolveFinalize::TaskPresolveFinalize(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
{
}

TaskPresolveFinalize::~TaskPresolveFinalize() = default;

void TaskPresolveFinalize::run()
{
    // Also the contradictions found outside FBBT, e.g., by the implicit bounds of the objective function
    record->result.numberOfContradictions
        = record->problem->numberOfBoundContradictions - record->numberOfContradictionsBefore;

    if(record->result.numberOfContradictions > 0)
        record->firstContradiction = record->problem->firstBoundContradiction;

    if(record->result.getOutcome() == E_BoundTighteningOutcome::Infeasible)
        terminateIfInfeasible();

    // The objective bounds also follow from the bounds given by a callback when SHOT's bound tightening is disabled.
    // They are not needed when the problem is infeasible.
    if((record->useFBBT || record->isTightenedByOBBT || record->isTightenedByCallback)
        && !env->results->isInfeasibilityProven)
        updateObjectiveBounds();
}

void TaskPresolveFinalize::terminateIfInfeasible()
{
    if(!env->settings->getSetting<bool>("Presolve.TerminateIfInfeasible") || env->problem->hasArtificialBounds()
        || record->problem->hasArtificialBounds())
        return;

    // Solver::solveProblem() then finalizes the solution without solving the problem
    env->results->isInfeasibilityProven = true;
    env->results->terminationReason = E_TerminationReason::InfeasibleProblem;
    env->results->terminationReasonDescription
        = "Terminated since bound tightening shows that the problem is infeasible.";
}

void TaskPresolveFinalize::updateObjectiveBounds()
{
    auto objectiveBoundsAfter = record->problem->objectiveFunction->getBounds(); // To get objecive variable bounds
    record->objectiveLowerBound = objectiveBoundsAfter.l();
    record->objectiveUpperBound = objectiveBoundsAfter.u();

    // record->problem is either env->problem or env->reformulatedProblem, and the latter's objective can
    // have a different direction than env->problem's (e.g. a maximize objective reformulated into an
    // equivalent minimize one, with its expression negated to match). objectiveBoundsAfter is then an
    // interval of the *negated* function, so translate it back to env->problem's sense (negating and
    // swapping l()/u()) before using it as a DualSolution value or cutoff, both of which are always
    // interpreted in env->problem's sense.
    bool sourceIsSignReversed
        = record->problem->objectiveFunction->direction != env->problem->objectiveFunction->direction;

    // A huge interval upper bound is also an unsafe cutoff row, even when the objective variable itself is unbounded
    // in the MIP model. Keep the interval in the problem, but only pass its numerically useful sides to the solver.
    auto getOriginalSenseBounds = [&](const Interval& bounds)
    {
        auto boundsForSolver = MIPSolverBase::getAuxiliaryVariableBoundsForSolver(bounds.l(), bounds.u(), SHOT_DBL_MAX);

        return (sourceIsSignReversed ? Interval(-boundsForSolver.second, -boundsForSolver.first)
                                     : Interval(boundsForSolver.first, boundsForSolver.second));
    };

    auto originalSenseBounds = getOriginalSenseBounds(objectiveBoundsAfter);
    auto cutOffBounds = originalSenseBounds;

    // The dual bound is reset if the artificial bounds are removed, but the cutoff is not. There may also be no
    // feasible point within the artificial bounds, and the largest objective value there is then not a cutoff.
    ScopedArtificialBoundRelaxation relaxation(record->problem);

    if(relaxation.isActive())
    {
        try
        {
            cutOffBounds = getOriginalSenseBounds(record->problem->objectiveFunction->getBounds());
        }
        catch(IntervalError&)
        {
            cutOffBounds = Interval(SHOT_DBL_MIN, SHOT_DBL_MAX);
        }
    }

    relaxation.restore();

    if(env->problem->objectiveFunction->properties.isMinimize)
    {
        DualSolution sol = { { }, E_DualSolutionSource::MIPSolverBound, originalSenseBounds.l(), 0, false };
        env->dualSolver->addDualSolutionCandidate(sol);

        if(cutOffBounds.u() < env->dualSolver->cutOffToUse) // Update MIP cutoff
        {
            env->dualSolver->cutOffToUse = cutOffBounds.u();
            env->dualSolver->useCutOff = true;
        }
    }
    else if(env->problem->objectiveFunction->properties.isMaximize)
    {
        DualSolution sol = { { }, E_DualSolutionSource::MIPSolverBound, originalSenseBounds.u(), 0, false };
        env->dualSolver->addDualSolutionCandidate(sol);

        if(cutOffBounds.l() > env->dualSolver->cutOffToUse) // Update MIP cutoff
        {
            env->dualSolver->cutOffToUse = cutOffBounds.l();
            env->dualSolver->useCutOff = true;
        }
    }
}

std::string TaskPresolveFinalize::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
