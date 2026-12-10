/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveInitialPOA.h"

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

namespace SHOT
{

TaskPresolveInitialPOA::TaskPresolveInitialPOA(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
{
}

TaskPresolveInitialPOA::~TaskPresolveInitialPOA() = default;

void TaskPresolveInitialPOA::run()
{
    sourceProblem = record->problem;

    // The outer approximation is reported as a step of the presolve of the problem it is added to
    PresolveStep step;
    step.type = E_PresolveStepType::InitialPOA;
    step.description = "Initial outer approximation";

    double startTime = env->timing->getElapsedTime("PresolveInitialPOA");
    createPOA(step);
    step.time = env->timing->getElapsedTime("PresolveInitialPOA") - startTime;

    record->steps.push_back(step);
}

bool TaskPresolveInitialPOA::isUsed(EnvironmentPtr env, ProblemPtr problem)
{
    return (env->settings->getSetting<bool>("Presolve.InitialPOA.Use") && env->reformulatedProblem
        && (problem->properties.numberOfNonlinearConstraints > 0
            || problem->objectiveFunction->properties.classification > E_ObjectiveFunctionClassification::Quadratic));
}

std::string TaskPresolveInitialPOA::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

std::shared_ptr<NLPSolverSHOT> TaskPresolveInitialPOA::createPOASolver(ProblemPtr problem)
{
    auto solver = std::make_shared<NLPSolverSHOT>(env, problem);

    // The generated hyperplanes are instead added as linear constraints to the source problem in createPOA()
    solver->reuseHyperplanes = false;

    // The objective function of the relaxation is not the one of the source problem, so its cutoff does not apply
    solver->useCutOff = false;

    solver->updateSetting("Termination.ConstraintTolerance",
        env->settings->getSetting<double>("Presolve.InitialPOA.ConstraintTolerance"));
    solver->updateSetting("Termination.ObjectiveConstraintTolerance",
        env->settings->getSetting<double>("Presolve.InitialPOA.ObjectiveConstraintTolerance"));

    solver->updateSetting("Termination.DualStagnation.ConstraintTolerance",
        env->settings->getSetting<double>("Presolve.InitialPOA.StagnationConstraintTolerance"));
    solver->updateSetting("Termination.DualStagnation.IterationLimit",
        env->settings->getSetting<int>("Presolve.InitialPOA.StagnationIterationLimit"));

    solver->updateSetting(
        "Termination.IterationLimit", env->settings->getSetting<int>("Presolve.InitialPOA.IterationLimit"));

    solver->updateSetting("Termination.ObjectiveGap.Absolute",
        env->settings->getSetting<double>("Presolve.InitialPOA.ObjectiveGapAbsolute"));
    solver->updateSetting("Termination.ObjectiveGap.Relative",
        env->settings->getSetting<double>("Presolve.InitialPOA.ObjectiveGapRelative"));

    solver->updateSetting("Dual.CutStrategy", env->settings->getSetting<int>("Presolve.InitialPOA.CutStrategy"));

    solver->updateSetting(
        "Dual.ESH.InteriorPoint.UsePrimalSolution", static_cast<int>(ES_AddPrimalPointAsInteriorPoint::KeepOriginal));

    return (solver);
}

double TaskPresolveInitialPOA::getPOATimeLeft()
{
    double timeLeft = env->settings->getSetting<double>("Presolve.InitialPOA.TimeLimit")
        - env->timing->getElapsedTime("PresolveInitialPOA");

    // The outer approximation is generated when the problem is set, so it also stops at the time limit of the solver
    timeLeft = std::min(
        timeLeft, env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total"));

    return (std::max(0.0, timeLeft));
}

void TaskPresolveInitialPOA::solvePOAProblem(std::shared_ptr<NLPSolverSHOT> solver)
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

void TaskPresolveInitialPOA::addPOACuts(std::shared_ptr<NLPSolverSHOT> solver,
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

void TaskPresolveInitialPOA::createPOA(PresolveStep& step)
{
    env->timing->startTimer("PresolveInitialPOA");

    // Copying the problem and creating the solver is not worth it when no time is left to solve it
    if(getPOATimeLeft() <= 0.0)
    {
        step.stopReason = "time limit";
        env->timing->stopTimer("PresolveInitialPOA");
        return;
    }

    env->output->outputDebug("  Generating initial polyhedral outer approximation of nonlinear feasible set.");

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
        step.stopReason = "error";
        env->timing->stopTimer("PresolveInitialPOA");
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

    int maxDirectionalSolves = env->settings->getSetting<int>("Presolve.InitialPOA.DirectionalSolves");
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

    step.numberOfAddedLinearizations = hyperplaneCounter;
    step.numberOfDirectionalSolves = numberOfDirectionalSolves;

    if(getPOATimeLeft() <= 0.0)
        step.stopReason = "time limit";

    env->timing->stopTimer("PresolveInitialPOA");
}

} // namespace SHOT
