/** getCurrentDualBound() getCurrentDualBound() getCurrentDualBound()
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPerformBoundTightening.h"

#include "../Callback.h"
#include "../DualSolver.h"
#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverBase.h"
#include "../Output.h"
#include "../PrimalSolver.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Solver.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/Problem.h"
#include "../NLPSolver/INLPSolver.h"

#include "../NLPSolver/NLPSolverSHOT.h"

#include "TaskPerformOBBT.h"

namespace SHOT
{

TaskPerformBoundTightening::TaskPerformBoundTightening(EnvironmentPtr envPtr, ProblemPtr source, VectorDouble point)
    : TaskBase(envPtr), startingPoint(std::move(point))
{
    env->timing->startTimer("BoundTightening");

    sourceProblem = source;

    env->timing->stopTimer("BoundTightening");
}

TaskPerformBoundTightening::~TaskPerformBoundTightening() = default;

void TaskPerformBoundTightening::run()
{
    // E.g., bound tightening of the original problem has shown that the problem is infeasible, so tightening the
    // reformulated problem shows nothing more
    if(env->results->isInfeasibilityProven)
        return;

    env->timing->startTimer("BoundTightening");

    if(env->settings->getSetting<bool>("Model.BoundTightening.InitialPOA.Use") && env->reformulatedProblem
        && (sourceProblem->properties.numberOfNonlinearConstraints > 0
            || sourceProblem->objectiveFunction->properties.classification
                > E_ObjectiveFunctionClassification::Quadratic))
        createPOA();

    auto quadraticStrategy = static_cast<ES_QuadraticProblemStrategy>(
        env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"));

    // Do not do bound tightening on problems solved by MIP solver
    bool isSolvedByMIPSolver = sourceProblem->properties.isLPProblem || sourceProblem->properties.isMILPProblem
        || (sourceProblem->properties.isMIQPProblem && quadraticStrategy != ES_QuadraticProblemStrategy::Nonlinear)
        || (sourceProblem->properties.isMIQCQPProblem && quadraticStrategy != ES_QuadraticProblemStrategy::Nonlinear);

    bool performBoundTightening
        = env->settings->getSetting<bool>("Model.BoundTightening.FeasibilityBased.Use") && !isSolvedByMIPSolver;

    // Optimality-based bound tightening of the reformulated problem tightens the auxiliary variables of the
    // reformulations, whose bounds are otherwise only from feasibility-based bound tightening
    bool performOBBT = env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.Use")
        && !isSolvedByMIPSolver
        && (!sourceProblem->properties.isReformulated
            || env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.ReformulatedProblem"))
        && sourceProblem->properties.numberOfNonlinearVariables > 0;

    if(performBoundTightening || performOBBT || env->callbacks->isActive(E_CallbackLocation::BoundTightening))
    {
        env->output->outputInfo("");
        env->output->outputInfo(sourceProblem->properties.isReformulated
                ? " Performing bound tightening on reformulated problem."
                : " Performing bound tightening on original problem.");
    }

    int numberOfContradictionsBefore = sourceProblem->numberOfBoundContradictions;

    if(performBoundTightening)
    {
        // Updating implicit variable bounds from signomials and nonlinear expressions

        auto infiniteInterval = Interval(-SHOT_DBL_MAX, SHOT_DBL_MAX);

        if(sourceProblem->objectiveFunction->properties.hasSignomialTerms)
        {
            for(auto& ST :
                std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)->signomialTerms)
            {
                for(auto& SE : ST->elements)
                    SE->tightenBounds(infiniteInterval);
            }
        }

        if(sourceProblem->objectiveFunction->properties.hasNonlinearExpression)
        {
            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction)
                ->nonlinearExpression->tightenBounds(infiniteInterval);
        }

        result += sourceProblem->doFBBT();
    }

    bool isTightenedByOBBT = false;

    if(performOBBT)
    {
        int maxRounds = env->settings->getSetting<int>("Model.BoundTightening.OptimalityBased.MaxRounds");
        double timeOfEarlierRounds = 0.0;

        for(int round = 1; round <= maxRounds; round++)
        {
            TaskPerformOBBT taskPerformOBBT(env, sourceProblem, startingPoint);
            taskPerformOBBT.round = round;
            taskPerformOBBT.timeOfEarlierRounds = timeOfEarlierRounds;
            taskPerformOBBT.run();
            timeOfEarlierRounds += taskPerformOBBT.time;

            bool isTightenedInRound = taskPerformOBBT.numberOfTightenedBounds > 0;
            isTightenedByOBBT = isTightenedByOBBT || isTightenedInRound;
            result.numberOfTightenedVariables += taskPerformOBBT.numberOfTightenedVariables;

            // The tightened bounds are propagated to the other variables
            if(isTightenedInRound && performBoundTightening)
                result += sourceProblem->doFBBT("Feasibility-based after optimality-based");

            // Another round, whose relaxation has the envelopes over the tightened bounds, only follows a round that
            // tightened a bound and was not stopped, e.g., by the time limit or a contradiction
            if(!isTightenedInRound || !taskPerformOBBT.isCompleted
                || sourceProblem->numberOfBoundContradictions > numberOfContradictionsBefore)
                break;
        }
    }

    bool isTightenedByCallback = applyBoundsFromCallbacks();

    if(isTightenedByCallback && performBoundTightening
        && env->settings->getSetting<bool>("Model.BoundTightening.FeasibilityBased.UseAfterCallback"))
        result += sourceProblem->doFBBT("Feasibility-based after callback");

    // Also the contradictions found outside FBBT, e.g., by the implicit bounds of the objective function above
    result.numberOfContradictions = sourceProblem->numberOfBoundContradictions - numberOfContradictionsBefore;

    if(result.getOutcome() == E_BoundTighteningOutcome::Infeasible)
        terminateIfInfeasible();

    // The objective bounds also follow from the bounds given by a callback when SHOT's bound tightening is disabled.
    // They are not needed when the problem is infeasible.
    if((performBoundTightening || isTightenedByOBBT || isTightenedByCallback) && !env->results->isInfeasibilityProven)
        updateObjectiveBounds();

    env->timing->stopTimer("BoundTightening");
}

bool TaskPerformBoundTightening::applyBoundsFromCallbacks()
{
    if(!env->callbacks->isActive(E_CallbackLocation::BoundTightening))
        return (false);

    auto context = std::make_shared<BoundTighteningContext>(env, sourceProblem);
    env->callbacks->invoke(*context);

    // The actions have been discarded if a callback failed
    auto& lowerBounds = context->getProposedVariableLowerBounds();
    auto& upperBounds = context->getProposedVariableUpperBounds();

    int numberOfTightenedVariables = 0;

    // The context reports a missing bound as infinite, which SHOT stores as the largest double
    for(size_t i = 0; i < lowerBounds.size(); i++)
    {
        auto bound = Interval(std::max(lowerBounds[i], SHOT_DBL_MIN), std::min(upperBounds[i], SHOT_DBL_MAX));

        if(sourceProblem->allVariables[i]->tightenBounds(bound))
            numberOfTightenedVariables++;
    }

    context->invalidate();

    if(numberOfTightenedVariables == 0)
        return (false);

    env->output->outputInfo(fmt::format("  - Callback: {} variables tightened.", numberOfTightenedVariables));

    // As in the bound tightening of the reformulated problem, the bounds of its original variables are also bounds in
    // the original problem
    sourceProblem->copyTightenedBoundsToOriginalProblem();

    return (true);
}

void TaskPerformBoundTightening::terminateIfInfeasible()
{
    if(!env->settings->getSetting<bool>("Model.BoundTightening.TerminateIfInfeasible"))
    {
        env->output->outputWarning("  - Bound tightening shows that the problem is infeasible, but SHOT continues "
                                   "since Model.BoundTightening.TerminateIfInfeasible is off.");
        return;
    }

    // An artificial bound is not a bound of the problem, so a bound contradicting it shows nothing
    if(env->problem->hasArtificialBounds() || sourceProblem->hasArtificialBounds())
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

void TaskPerformBoundTightening::updateObjectiveBounds()
{
    auto objectiveBoundsAfter = sourceProblem->objectiveFunction->getBounds(); // To get objecive variable bounds
    env->output->outputInfo(
        fmt::format("  - Objective bounds are: [{:g}, {:g}]", objectiveBoundsAfter.l(), objectiveBoundsAfter.u()));

    // sourceProblem is either env->problem or env->reformulatedProblem, and the latter's objective can
    // have a different direction than env->problem's (e.g. a maximize objective reformulated into an
    // equivalent minimize one, with its expression negated to match). objectiveBoundsAfter is then an
    // interval of the *negated* function, so translate it back to env->problem's sense (negating and
    // swapping l()/u()) before using it as a DualSolution value or cutoff, both of which are always
    // interpreted in env->problem's sense.
    bool sourceIsSignReversed
        = sourceProblem->objectiveFunction->direction != env->problem->objectiveFunction->direction;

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

std::string TaskPerformBoundTightening::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

std::shared_ptr<NLPSolverSHOT> TaskPerformBoundTightening::createPOASolver(ProblemPtr problem)
{
    auto solver = std::make_shared<NLPSolverSHOT>(env, problem);

    // The generated hyperplanes are instead added as linear constraints to the source problem in createPOA()
    solver->reuseHyperplanes = false;

    // The objective function of the relaxation is not the one of the source problem, so its cutoff does not apply
    solver->useCutOff = false;

    solver->updateSetting("Termination.ConstraintTolerance",
        env->settings->getSetting<double>("Model.BoundTightening.InitialPOA.ConstraintTolerance"));
    solver->updateSetting("Termination.ObjectiveConstraintTolerance",
        env->settings->getSetting<double>("Model.BoundTightening.InitialPOA.ObjectiveConstraintTolerance"));

    solver->updateSetting("Termination.DualStagnation.ConstraintTolerance",
        env->settings->getSetting<double>("Model.BoundTightening.InitialPOA.StagnationConstraintTolerance"));
    solver->updateSetting("Termination.DualStagnation.IterationLimit",
        env->settings->getSetting<int>("Model.BoundTightening.InitialPOA.StagnationIterationLimit"));

    solver->updateSetting("Termination.IterationLimit",
        env->settings->getSetting<int>("Model.BoundTightening.InitialPOA.IterationLimit"));

    solver->updateSetting("Termination.ObjectiveGap.Absolute",
        env->settings->getSetting<double>("Model.BoundTightening.InitialPOA.ObjectiveGapAbsolute"));
    solver->updateSetting("Termination.ObjectiveGap.Relative",
        env->settings->getSetting<double>("Model.BoundTightening.InitialPOA.ObjectiveGapRelative"));

    solver->updateSetting(
        "Dual.CutStrategy", env->settings->getSetting<int>("Model.BoundTightening.InitialPOA.CutStrategy"));

    solver->updateSetting(
        "Dual.ESH.InteriorPoint.UsePrimalSolution", static_cast<int>(ES_AddPrimalPointAsInteriorPoint::KeepOriginal));

    return (solver);
}

double TaskPerformBoundTightening::getPOATimeLeft()
{
    double timeLeft = env->settings->getSetting<double>("Model.BoundTightening.InitialPOA.TimeLimit")
        - env->timing->getElapsedTime("BoundTighteningPOA");

    // The outer approximation is generated when the problem is set, so it also stops at the time limit of the solver
    timeLeft = std::min(
        timeLeft, env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total"));

    return (std::max(0.0, timeLeft));
}

void TaskPerformBoundTightening::solvePOAProblem(std::shared_ptr<NLPSolverSHOT> solver)
{
    for(auto& V : sourceProblem->allVariables)
    {
        solver->updateVariableLowerBound(V->getIndex(), V->lowerBound);
        solver->updateVariableUpperBound(V->getIndex(), V->upperBound);
    }

    // The time limit is shared by all the problems solved for the outer approximation
    solver->updateSetting("Termination.TimeLimit", getPOATimeLeft());

    // TODO handle return code?
    solver->solveProblem();
}

void TaskPerformBoundTightening::addPOACuts(std::shared_ptr<NLPSolverSHOT> solver,
    const std::map<std::string, NonlinearConstraintPtr>& convexConstraints, std::set<std::string>& constraintsWithCuts,
    int& hyperplaneCounter)
{
    auto solverDualSolver = solver->solver->getEnvironment()->dualSolver;

    // The solver generating the outer approximation reformulates the problem it is given, so the constraint
    // indices of its hyperplanes are not the ones of the problem the linearizations are added to: a constraint
    // index from it identifies another constraint here, or none at all. The constraints are matched by name
    // instead, and the cut is then generated from the matched constraint of the relaxation, so it is a valid
    // linearization of it even if the function it was generated for is not the same one. Only cuts for convex
    // constraints are valid everywhere, so no others are reused. Cuts for the objective function are not reused
    // either, since the objective function of the relaxation is not the one of the source problem.
    for(auto& HP : solverDualSolver->generatedHyperplanes)
    {
        auto newHP = std::make_shared<ConstraintHyperplane>();

        if(auto sourceHP = std::dynamic_pointer_cast<ConstraintHyperplane>(HP->sourceHyperplane))
        {
            if(!sourceHP->isGlobal)
                continue;

            auto match = convexConstraints.find(sourceHP->sourceConstraint->name);

            if(match == convexConstraints.end())
                continue;

            // The variables of this problem are the first ones of the reformulated problem the point comes from
            if((int)sourceHP->generatedPoint.size() < sourceProblem->properties.numberOfVariables)
                continue;

            newHP->source = sourceHP->source;
            newHP->sourceConstraint = match->second;
            newHP->generatedPoint = VectorDouble(sourceHP->generatedPoint.begin(),
                sourceHP->generatedPoint.begin() + sourceProblem->properties.numberOfVariables);
            newHP->isGlobal = sourceHP->isGlobal;

            auto optional = solverDualSolver->MIPSolver->createHyperplaneTerms(newHP);

            if(!optional)
                continue;

            auto tmpPair = optional.value();
            bool isOk = true;

            for(auto& E : tmpPair.first)
            {
                if(E.second != E.second) // Check for NaN
                {
                    env->output->outputError(
                        "        Warning: hyperplane not generated, NaN found in linear terms for variable "
                        + env->problem->getVariable(E.first)->name);

                    isOk = false;
                    break;
                }
            }

            if(!isOk)
                continue;

            // The cuts are scaled as those of the dual problem, since a cut generated where a variable is close to a
            // singularity, e.g., of x^2/y for y close to zero, can have such large coefficients that the MIP solver
            // returns a solution that is not optimal
            MIPSolverBase::scaleHyperplaneTerms(tmpPair);

            auto linearConstraint = std::make_shared<LinearConstraint>(
                fmt::format("initPOA_{}_{}", newHP->sourceConstraint->name, hyperplaneCounter), SHOT_DBL_MIN,
                -tmpPair.second);

            linearConstraint->properties.classification = E_ConstraintClassification::Linear;
            linearConstraint->properties.convexity = E_Convexity::Linear;
            linearConstraint->properties.monotonicity = E_Monotonicity::Unknown;

            for(auto& E : tmpPair.first)
                linearConstraint->add(std::make_shared<LinearTerm>(E.second, sourceProblem->getVariable(E.first)));

            hyperplaneCounter++;
            constraintsWithCuts.insert(match->first);

            sourceProblem->add(std::move(linearConstraint));
        }
    }
}

void TaskPerformBoundTightening::createPOA()
{
    env->timing->startTimer("BoundTighteningPOA");

    // Copying the problem and creating the solver is not worth it when no time is left to solve it
    if(getPOATimeLeft() <= 0.0)
    {
        env->output->outputInfo(" Initial polyhedral outer approximation not generated since the time limit has been "
                                "reached.");
        env->timing->stopTimer("BoundTighteningPOA");
        return;
    }

    env->output->outputInfo(" Generating initial polyhedral outer approximation of nonlinear feasible set.");

    std::set<std::string> constraintsWithCuts;
    int hyperplaneCounter = 0;

    // The solver is only created here, since the task is also created for the original problem, which the MIP
    // solver may not be able to handle, e.g. with quadratic constraints for Cbc
    relaxedProblem = sourceProblem->createCopy(env, true, true);

    // Only the convex constraints are part of the relaxation, and the cuts generated for them are valid everywhere.
    // The constraints are taken from the relaxation and not from the source problem: of a constraint L <= f(x) <= U
    // in the source problem, e.g. an equality constraint, the relaxation has the side that is convex, as a constraint
    // with only an upper bound. A cut generated from the constraint in the source problem would be for the side that
    // is violated in the point, which is the nonconvex side for a point fulfilling the convex one. The variables have
    // the same indices in both problems, so the cut can be added to the source problem.
    std::map<std::string, NonlinearConstraintPtr> convexConstraints;

    for(auto& C : relaxedProblem->nonlinearConstraints)
    {
        if(C->properties.convexity <= E_Convexity::Convex && C->valueLHS == SHOT_DBL_MIN)
            convexConstraints.emplace(C->name, C);
    }

    try
    {
        POASolver = createPOASolver(relaxedProblem);
    }
    catch(Exception& e)
    {
        env->output->outputWarning(
            fmt::format("  - Initial polyhedral outer approximation not generated: {}", e.what()));
        env->timing->stopTimer("BoundTighteningPOA");
        return;
    }

    solvePOAProblem(POASolver);
    addPOACuts(POASolver, convexConstraints, constraintsWithCuts, hyperplaneCounter);

    auto& interiorPts = POASolver->solver->getEnvironment()->dualSolver->interiorPts;
    env->dualSolver->interiorPointCandidates.reserve(
        env->dualSolver->interiorPointCandidates.size() + interiorPts.size());

    for(auto& PT : interiorPts)
        env->dualSolver->interiorPointCandidates.push_back(PT);

    // The objective function only steers the cuts to where its optimum is, so the convex constraints without cuts
    // are also approximated by minimizing and maximizing the variables in their nonlinear terms
    auto variablesInConstraint = [](const NonlinearConstraintPtr& constraint)
    {
        std::set<int> indexes;

        for(auto& QT : constraint->quadraticTerms)
        {
            indexes.insert(QT->firstVariable->getIndex());
            indexes.insert(QT->secondVariable->getIndex());
        }

        for(auto& V : constraint->variablesInMonomialTerms)
            indexes.insert(V->getIndex());

        for(auto& V : constraint->variablesInSignomialTerms)
            indexes.insert(V->getIndex());

        for(auto& V : constraint->variablesInNonlinearExpression)
            indexes.insert(V->getIndex());

        return (indexes);
    };

    std::set<int> directionalVariables;

    for(auto& [name, constraint] : convexConstraints)
    {
        if(constraintsWithCuts.count(name) == 0)
        {
            auto indexes = variablesInConstraint(constraint);
            directionalVariables.insert(indexes.begin(), indexes.end());
        }
    }

    int maxDirectionalSolves = env->settings->getSetting<int>("Model.BoundTightening.InitialPOA.DirectionalSolves");
    int numberOfDirectionalSolves = 0;

    for(int variableIndex : directionalVariables)
    {
        for(auto direction : { E_ObjectiveFunctionDirection::Minimize, E_ObjectiveFunctionDirection::Maximize })
        {
            if(numberOfDirectionalSolves >= maxDirectionalSolves || getPOATimeLeft() <= 0.0)
                break;

            // The variable is skipped if the constraints it is in have gotten cuts from the previous solves
            bool isInConstraintWithoutCuts = false;

            for(auto& [name, constraint] : convexConstraints)
            {
                if(constraintsWithCuts.count(name) == 0 && variablesInConstraint(constraint).count(variableIndex) > 0)
                {
                    isInConstraintWithoutCuts = true;
                    break;
                }
            }

            if(!isInConstraintWithoutCuts)
                break;

            auto directionalProblem = relaxedProblem->createCopy(env, false, false);

            auto objective = std::make_shared<LinearObjectiveFunction>(direction);
            objective->add(std::make_shared<LinearTerm>(1.0, directionalProblem->getVariable(variableIndex)));
            directionalProblem->add(std::move(objective));
            directionalProblem->updateProperties();

            std::shared_ptr<NLPSolverSHOT> directionalSolver;

            try
            {
                directionalSolver = createPOASolver(directionalProblem);
            }
            catch(Exception& e)
            {
                env->output->outputWarning(fmt::format("  - Directional solve for the initial polyhedral outer "
                                                       "approximation not performed: {}",
                    e.what()));
                continue;
            }

            solvePOAProblem(directionalSolver);
            addPOACuts(directionalSolver, convexConstraints, constraintsWithCuts, hyperplaneCounter);

            numberOfDirectionalSolves++;
        }
    }

    if(hyperplaneCounter > 0)
    {
        sourceProblem->properties.numberOfAddedLinearizations = hyperplaneCounter;
        sourceProblem->properties.numberOfNumericConstraints
            = static_cast<int>(sourceProblem->numericConstraints.size());
        sourceProblem->properties.numberOfLinearConstraints = static_cast<int>(sourceProblem->linearConstraints.size());
    }

    env->timing->stopTimer("BoundTighteningPOA");

    env->output->outputInfo(fmt::format("  - {} linear constraints generated in {:.2f} s ({} directional solves).",
        hyperplaneCounter, env->timing->getElapsedTime("BoundTighteningPOA"), numberOfDirectionalSolves));
}

} // namespace SHOT
