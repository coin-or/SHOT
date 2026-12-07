/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveFinalize.h"

#include "../DualSolver.h"
#include "../Output.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"

#include "../MIPSolver/MIPSolverBase.h"
#include "../Model/Problem.h"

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

    env->report->outputPresolveReport(record->steps, record->problem->properties.isReformulated);

    // What the reductions changed in the presolved problem, compared with the problem given by the user
    if(record->round > 0 && env->problem && env->problem != record->problem)
    {
        auto& original = env->problem->properties;
        auto& presolved = record->problem->properties;

        if(original.numberOfNumericConstraints != presolved.numberOfNumericConstraints
            || original.getClassification() != presolved.getClassification())
        {
            env->output->outputInfo(fmt::format("  - Presolved problem: {} -> {} constraints, {} -> {}",
                original.numberOfNumericConstraints, presolved.numberOfNumericConstraints,
                original.getClassification(), presolved.getClassification()));
        }
    }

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
    if(!env->settings->getSetting<bool>("Presolve.TerminateIfInfeasible"))
    {
        env->output->outputWarning("  - Bound tightening shows that the problem is infeasible, but SHOT continues "
                                   "since Presolve.TerminateIfInfeasible is off.");
        return;
    }

    // An artificial bound is not a bound of the problem, so a bound contradicting it shows nothing
    if(env->problem->hasArtificialBounds() || record->problem->hasArtificialBounds())
    {
        env->output->outputInfo("  - Bound tightening gives bounds that would empty the domains of variables, but "
                                "this does not show that the problem is infeasible, since there are artificial "
                                "bounds.");
        return;
    }

    env->output->outputInfo("  - Bound tightening shows that the problem is infeasible.");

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

    env->output->outputInfo(
        fmt::format("  - Objective bounds: [{:g}, {:g}]", objectiveBoundsAfter.l(), objectiveBoundsAfter.u()));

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
    auto boundsForSolver = MIPSolverBase::getAuxiliaryVariableBoundsForSolver(
        objectiveBoundsAfter.l(), objectiveBoundsAfter.u(), SHOT_DBL_MAX);
    Interval originalSenseBounds = sourceIsSignReversed ? Interval(-boundsForSolver.second, -boundsForSolver.first)
                                                        : Interval(boundsForSolver.first, boundsForSolver.second);

    if(env->problem->objectiveFunction->properties.isMinimize)
    {
        DualSolution sol = { { }, E_DualSolutionSource::MIPSolverBound, originalSenseBounds.l(), 0, false };
        env->dualSolver->addDualSolutionCandidate(sol);

        if(originalSenseBounds.u() < env->dualSolver->cutOffToUse) // Update MIP cutoff
        {
            env->dualSolver->cutOffToUse = originalSenseBounds.u();
            env->dualSolver->useCutOff = true;
        }
    }
    else if(env->problem->objectiveFunction->properties.isMaximize)
    {
        DualSolution sol = { { }, E_DualSolutionSource::MIPSolverBound, originalSenseBounds.u(), 0, false };
        env->dualSolver->addDualSolutionCandidate(sol);

        if(originalSenseBounds.l() > env->dualSolver->cutOffToUse) // Update MIP cutoff
        {
            env->dualSolver->cutOffToUse = originalSenseBounds.l();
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
