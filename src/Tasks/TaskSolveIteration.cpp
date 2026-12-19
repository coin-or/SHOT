/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskSolveIteration.h"

#include "../DualSolver.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverBase.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <optional>

namespace SHOT
{

TaskSolveIteration::TaskSolveIteration(EnvironmentPtr envPtr) : TaskBase(envPtr)
{
    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        for(auto& V : env->reformulatedProblem->allVariables)
        {
            variableNames.push_back(V->name);
        }

        if(env->dualSolver->hasObjectiveVariableOnlyInMIPSolver())
        {
            variableNames.push_back("shot_dual_objvar");
        }
    }
}

TaskSolveIteration::~TaskSolveIteration() = default;

void TaskSolveIteration::run()
{
    if(!env->report->firstIterationHeaderPrinted)
    {
        env->report->outputPreReport();
        env->report->outputIterationDetailHeader();
    }

    ScopedTimer dualTimer(env->timing, "DualStrategy");
    auto currIter = env->results->getCurrentIteration();

    bool isMinimization
        = env->reformulatedProblem->objectiveFunction->direction == E_ObjectiveFunctionDirection::Minimize;

    // The reformulated problem's objective can have a different direction than the original problem's (e.g. a
    // maximize objective reformulated into an equivalent minimize one); raw values read off the MIP/LP solver are
    // in the reformulated problem's sense, while DualSolver/Results interpret DualSolution values in the
    // original problem's sense, so they need to be translated here.
    double objectiveSignFactor
        = (env->reformulatedProblem->objectiveFunction->direction == env->problem->objectiveFunction->direction) ? 1.0
                                                                                                                 : -1.0;

    env->dualSolver->relaxCutsViolatedByPrimalSolutions();

    if(env->dualSolver->useCutOff && !currIter->MIPSolutionLimitUpdated)
    {
        env->dualSolver->cutOffInMIPSolver = env->dualSolver->cutOffToUse;

        double cutOffValue;
        double cutOffValueConstraint;

        // cutOffToUse is a primal bound in the original problem's sense; translate it into the reformulated
        // problem's sense before using it to bound the reformulated MIP's own objective/objective variable.
        double reformulatedCutOff = objectiveSignFactor * env->dualSolver->cutOffToUse;

        if(isMinimization)
        {
            cutOffValue = reformulatedCutOff + env->settings->getSetting<double>("Dual.MIP.CutOff.Tolerance");
            cutOffValueConstraint = reformulatedCutOff;
        }
        else
        {
            cutOffValue = reformulatedCutOff - env->settings->getSetting<double>("Dual.MIP.CutOff.Tolerance");
            cutOffValueConstraint = reformulatedCutOff;
        }

        env->output->outputDebug(fmt::format("        Setting cutoff value to {}.", reformulatedCutOff));

        env->dualSolver->MIPSolver->setCutOff(cutOffValue);

        if(env->reformulatedProblem->objectiveFunction->properties.classification
            != E_ObjectiveFunctionClassification::Quadratic)
            env->dualSolver->MIPSolver->setCutOffAsConstraint(cutOffValueConstraint);
    }

    // The cutoff in the original problem's sense, if one is used when solving. It is not set again when only the
    // solution limit has been updated, but the one set in an earlier iteration is still used by the MIP solver
    std::optional<double> usedCutOff = env->dualSolver->cutOffInMIPSolver;

    if(env->dualSolver->MIPSolver->hasDualAuxiliaryObjectiveVariable()
        && env->settings->getSetting<bool>("Dual.MIP.UpdateObjectiveBounds") && !currIter->MIPSolutionLimitUpdated)
    {
        // The bounds are in the original problem's sense, and the objective variable in the reformulated problem's
        double dualBound = objectiveSignFactor * env->results->getCurrentDualBound();
        double primalBound = objectiveSignFactor * env->results->getPrimalBound();

        auto currBounds = env->dualSolver->MIPSolver->getCurrentVariableBounds(
            env->dualSolver->MIPSolver->getDualAuxiliaryObjectiveVariableIndex());

        // The bounds are only tightened, also when there is no dual or primal bound yet
        auto newLB = std::max(isMinimization ? dualBound : primalBound, currBounds.first);
        auto newUB = std::min(isMinimization ? primalBound : dualBound, currBounds.second);

        auto bounds = MIPSolverBase::getAuxiliaryVariableBoundsForSolver(
            newLB, newUB, env->dualSolver->MIPSolver->getUnboundedVariableBoundValue());

        if(newLB <= newUB && (bounds.first > currBounds.first || bounds.second < currBounds.second))
        {
            env->dualSolver->MIPSolver->updateVariableBound(
                env->dualSolver->MIPSolver->getDualAuxiliaryObjectiveVariableIndex(), bounds.first, bounds.second);
            env->output->outputDebug(fmt::format(
                "        Bounds for nonlinear objective function updated to {} and {}", bounds.first, bounds.second));
        }
    }

    // The previous MIP solution is cut off by the hyperplanes added since, but with its discrete values fixed the LP
    // over the current cuts often is feasible, and then gives an incumbent with an objective value close to the
    // previous dual bound. Added before the primal start, since Gurobi may change the number of starts.
    if(env->settings->getSetting<bool>("Dual.MIP.UseDualSolutionStart")
        && static_cast<ES_TreeStrategy>(env->settings->getSetting<int>("Dual.TreeStrategy"))
            == ES_TreeStrategy::MultiTree
        && env->dualSolver->MIPSolver->getDiscreteVariableStatus() && env->results->getNumberOfIterations() > 1)
    {
        auto prevIter = env->results->getPreviousIteration();

        if(prevIter->isMIP() && !prevIter->solutionPoints.empty())
        {
            auto& prevPoint = prevIter->solutionPoints.at(0).point;

            VectorInteger startIndexes;
            VectorDouble startValues;
            VectorString startNames;

            for(auto& VARS : { env->reformulatedProblem->binaryVariables, env->reformulatedProblem->integerVariables,
                    env->reformulatedProblem->semiintegerVariables })
            {
                for(auto& V : VARS)
                {
                    startIndexes.push_back(V->getIndex());
                    startValues.push_back(std::round(prevPoint.at(V->getIndex())));
                    startNames.push_back(V->name);
                }
            }

            if(!startIndexes.empty())
            {
                env->dualSolver->MIPSolver->addPartialMIPStart(startIndexes, startValues);

                if(env->settings->getSetting<bool>("Output.Debug.Enable"))
                {
                    auto filename = fmt::format("{}/dualiter{}_mipstart_dual.txt",
                        env->settings->getSetting<std::string>("Output.Debug.Path"), currIter->iterationNumber - 1);
                    Utilities::saveVariablePointVectorToFile(startValues, startNames, filename);
                }
            }
        }
    }

    if(env->dualSolver->MIPSolver->getDiscreteVariableStatus() && env->results->hasPrimalSolution())
    {
        auto primalSol = env->results->primalSolution;
        assert(primalSol.size() == static_cast<size_t>(env->problem->properties.numberOfVariables));

        env->reformulatedProblem->augmentAuxiliaryVariableValues(primalSol);

        if(env->dualSolver->hasObjectiveVariableOnlyInMIPSolver())
        {
            primalSol.push_back(env->results->getPrimalBound());
        }

        env->dualSolver->MIPSolver->addMIPStart(primalSol);

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename = fmt::format("{}/dualiter{}_mipstart.txt",
                env->settings->getSetting<std::string>("Output.Debug.Path"), currIter->iterationNumber - 1);
            Utilities::saveVariablePointVectorToFile(primalSol, variableNames, filename);
        }
    }

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        auto filename = fmt::format("{}/dualiter{}_problem",
            env->settings->getSetting<std::string>("Output.Debug.Path"), currIter->iterationNumber - 1);

        env->dualSolver->MIPSolver->writeProblemToDebugFiles(filename);
    }

    if(env->reformulatedProblem->properties.isLPProblem || env->reformulatedProblem->properties.isMILPProblem
        || env->reformulatedProblem->properties.isMIQPProblem)
    {
        env->dualSolver->MIPSolver->setSolutionLimit(2100000000);
    }

    // Only the time spent in the MIP solver is measured, separately for MIP problems and for relaxed or continuous ones
    std::string solverTimer
        = (env->dualSolver->MIPSolver->getDiscreteVariableStatus() && env->reformulatedProblem->properties.isDiscrete)
        ? "DualProblemsDiscrete"
        : "DualProblemsRelaxed";

    // The time limit is set before each solve, since the problem may be solved again, e.g., after removing artificial
    // bounds
    auto solveDualProblem = [&]()
    {
        // The MIP solver can use more time than it has been given, e.g., when it does not check its time limit often
        // enough
        double timeLeft
            = env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total");
        double startTime = env->timing->getElapsedTime("Total");

        env->dualSolver->MIPSolver->setTimeLimit(timeLeft);

        if(env->output->isPhaseLogActive())
            env->output->outputPhase(fmt::format("Solve dual problem in iteration {}", currIter->iterationNumber));

        env->timing->startTimer(solverTimer);
        auto status = env->dualSolver->MIPSolver->solveProblem();
        env->timing->stopTimer(solverTimer);

        // In debug mode, the solutions are checked against SHOT's copy of the MIP
        if(auto solver = std::dynamic_pointer_cast<MIPSolverBase>(env->dualSolver->MIPSolver))
            solver->checkSolutionsAgainstModelCopy(env->results->getCurrentIteration()->iterationNumber);

        double usedTime = env->timing->getElapsedTime("Total") - startTime;

        if(usedTime > std::max(timeLeft, 0.0) + std::max(5.0, 0.1 * std::max(timeLeft, 0.0)))
        {
            env->output->outputDebug(
                fmt::format("        The MIP solver used {:.1f} s on the dual problem in iteration "
                            "{}, although {:.1f} s were left of the time limit.",
                    usedTime, currIter->iterationNumber, std::max(timeLeft, 0.0)));
        }

        return (status);
    };

    env->output->outputDebug("        Solving dual problem.");
    auto solStatus = solveDualProblem();

    // Must update the pointer to the current iteration if we use the lazy
    // strategy since new iterations have been created when solving
    if(env->dualSolver->isSingleTree)
    {
        currIter = env->results->getCurrentIteration();
    }
    else // Must update the node stats if multi-tree strategy (otherwise it is
         // done in the callbacks)
    {
        currIter->numberOfExploredNodes = env->dualSolver->MIPSolver->getNumberOfExploredNodes();
        env->solutionStatistics.numberOfExploredNodes += currIter->numberOfExploredNodes;
        env->solutionStatistics.numberOfOpenNodes = currIter->numberOfOpenNodes;
    }

    currIter->solutionStatus = solStatus;

    env->output->outputDebug(fmt::format("        Dual problem solved with return code: {}", (int)solStatus));

    auto sols = env->dualSolver->MIPSolver->getAllVariableSolutions();

    // A solution with a variable at a bound that has only replaced a missing bound of the problem does not show what
    // the optimal objective value is, since the problem may be unbounded or have its optimum beyond the bound. The
    // bounds are then removed and the problem is solved again, which is valid also for a relaxation since it only
    // becomes larger. In a single-tree solve, the callback has interrupted the MIP solver and recorded the variables.
    auto resolveProblem = [&]()
    {
        solStatus = solveDualProblem();

        if(env->dualSolver->isSingleTree)
            currIter = env->results->getCurrentIteration();

        currIter->solutionStatus = solStatus;
        env->output->outputDebug(fmt::format("        Dual problem solved again with return code: {}", (int)solStatus));

        sols = env->dualSolver->MIPSolver->getAllVariableSolutions();
    };

    while(true)
    {
        auto variables = env->dualSolver->variablesAtArtificialBounds;
        env->dualSolver->variablesAtArtificialBounds.clear();

        if(sols.size() > 0)
        {
            for(auto& V : env->problem->getVariablesAtArtificialBounds(sols.at(0).point))
            {
                if(std::find(variables.begin(), variables.end(), V) == variables.end())
                    variables.push_back(V);
            }
        }

        if(variables.size() == 0)
            break;

        env->dualSolver->removeArtificialBounds(variables);
        resolveProblem();
    }

    // Artificial bounds restrict the relaxation, so infeasibility does not prove infeasibility of the original
    // problem, with or without an incumbent or cutoff. Remove them before drawing that conclusion.
    if(solStatus == E_ProblemSolutionStatus::Infeasible && sols.size() == 0 && env->results->solutionIsGlobal
        && !currIter->hasInfeasibilityRepairBeenPerformed && env->problem->hasArtificialBounds())
    {
        std::vector<VariablePtr> variables;

        for(auto& V : env->problem->allVariables)
        {
            if(V->properties.hasArtificialLowerBound || V->properties.hasArtificialUpperBound)
                variables.push_back(V);
        }

        env->dualSolver->removeArtificialBounds(variables);
        resolveProblem();
    }

    bool isSolutionAtArtificialBound
        = sols.size() > 0 && env->problem->getVariablesAtArtificialBounds(sols.at(0).point).size() > 0;

    if(sols.size() > 0)
    {
        env->output->outputDebug(fmt::format("        Number of solutions in solution pool: {} ", sols.size()));

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto debugPath = env->settings->getSetting<std::string>("Output.Debug.Path");

            for(size_t i = 0; i < sols.size(); i++)
            {
                auto filename = fmt::format("{}/dualiter{}_solpt_{}.txt", debugPath, currIter->iterationNumber - 1, i);
                Utilities::saveVariablePointVectorToFile(sols.at(i).point, variableNames, filename);
            }

            for(size_t i = 0; i < sols.size(); i++)
            {
                auto filename
                    = fmt::format("{}/dualiter{}_solinfo_{}.txt", debugPath, currIter->iterationNumber - 1, i);
                auto filecontents
                    = fmt::format("objective function value\t\t{}\nmax constr. dev. ([index]: value)\t[{}]: {}\n",
                        sols.at(i).objectiveValue, sols.at(i).maxDeviation.index, sols.at(i).maxDeviation.value);
                Utilities::writeStringToFile(filename, filecontents);
            }
        }

        currIter->objectiveValue = env->dualSolver->MIPSolver->getObjectiveValue();

        // A variable eliminated by presolve is an unused column of the dual problem, whose value is given by the
        // variable that replaced it, e.g., for the points given to the callbacks
        if(env->presolvedProblem && env->presolvedProblem->hasEliminatedVariables())
        {
            for(auto& SOL : sols)
                env->presolvedProblem->recoverEliminatedVariables(SOL.point);
        }

        currIter->solutionPoints = sols;

        if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
        {
            auto mostDevConstr = env->reformulatedProblem->getMaxNumericConstraintValue(
                sols.at(0).point, env->reformulatedProblem->nonlinearConstraints);

            currIter->maxDeviationConstraint = mostDevConstr.constraint->getIndex();
            currIter->maxDeviation = mostDevConstr.normalizedValue;

            if(env->settings->getSetting<bool>("Output.Debug.Enable"))
            {
                auto filename = fmt::format("{}/dualiter{}_mostdev.txt",
                    env->settings->getSetting<std::string>("Output.Debug.Path"), currIter->iterationNumber - 1);
                auto filecontents = fmt::format("most dev. constraint ([index]: value)\t[{}]: {}\n",
                    currIter->maxDeviationConstraint, currIter->maxDeviation);

                Utilities::writeStringToFile(filename, filecontents);
            }
        }
        else
        {
            currIter->maxDeviationConstraint = -1;
            currIter->maxDeviation = 0.0;
        }

        if(isSolutionAtArtificialBound)
        {
            env->output->outputDebug(
                "        Dual bound ignored since the solution is at an artificial bound of a variable.");
        }
        else if(!env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed)
        {
            double currentDualBound = objectiveSignFactor * env->dualSolver->MIPSolver->getDualObjectiveValue();

            if(currIter->isMIP())
            {
                // The objective value of the solution is only a valid dual bound if the dual problem has been solved
                // to proven optimality. The MIP solvers however also report optimality when their own gap tolerance
                // has been met, in which case the optimal value can be anywhere between the bound reported by the
                // solver and the objective value of its solution, so the reported bound is used in both cases.
                auto source = (currIter->solutionStatus == E_ProblemSolutionStatus::Optimal)
                    ? E_DualSolutionSource::MIPSolutionOptimal
                    : E_DualSolutionSource::MIPSolverBound;

                DualSolution sol = { sols.at(0).point, source, currentDualBound, currIter->iterationNumber, false };
                env->dualSolver->addDualSolutionCandidate(sol);
            }
            else
            {
                DualSolution sol = { sols.at(0).point, E_DualSolutionSource::LPSolution, currentDualBound,
                    currIter->iterationNumber, false };
                env->dualSolver->addDualSolutionCandidate(sol);
            }
        }
    }
    else
    {
        env->output->outputDebug("        Dual solver reports no solutions found.");

        // If the dual problem is a relaxation of the problem, which it is as long as all cuts are valid everywhere
        // and it has not been repaired, it being infeasible with the cutoff shows that no solution is better than the
        // cutoff. The cutoff is then a dual bound, which e.g. closes the gap when it is the primal bound. Artificial
        // bounds restrict the problem, so the dual problem is then not a relaxation.
        bool hasArtificialBounds = env->problem->hasArtificialBounds();

        if(solStatus == E_ProblemSolutionStatus::Infeasible && usedCutOff && env->results->solutionIsGlobal
            && !currIter->hasInfeasibilityRepairBeenPerformed && env->results->hasPrimalSolution()
            && !hasArtificialBounds)
        {
            env->output->outputDebug(
                fmt::format("        Dual problem infeasible with the cutoff, so {} is a dual bound.", *usedCutOff));

            DualSolution sol
                = { { }, E_DualSolutionSource::InfeasibleWithCutOff, *usedCutOff, currIter->iterationNumber, false };
            env->dualSolver->addDualSolutionCandidate(sol);
        }
        // The bound returned by the MIP solver is not valid for the original problem if the dual problem has been
        // repaired, e.g. by replacing its objective function with a constant one
        else if(!currIter->hasInfeasibilityRepairBeenPerformed)
        {
            DualSolution sol = { { }, E_DualSolutionSource::MIPSolverBound,
                objectiveSignFactor * env->dualSolver->MIPSolver->getDualObjectiveValue(), currIter->iterationNumber,
                false };
            env->dualSolver->addDualSolutionCandidate(sol);
        }
        else
        {
            env->output->outputDebug("        Dual bound ignored since the dual problem has been repaired.");
        }
    }

    currIter->usedMIPSolutionLimit = env->dualSolver->MIPSolver->getSolutionLimit();

    // Update solution stats
    if(currIter->isDualProblemDiscrete && currIter->solutionStatus == E_ProblemSolutionStatus::Optimal)
    {
        if(env->reformulatedProblem->properties.isMIQPProblem)
        {
            env->solutionStatistics.numberOfProblemsOptimalMIQP++;
        }
        else if(env->reformulatedProblem->properties.isMIQCQPProblem)
        {
            env->solutionStatistics.numberOfProblemsOptimalMIQCQP++;
        }
        else
        {
            env->solutionStatistics.numberOfProblemsOptimalMILP++;
        }
    }
    else if(!currIter->isDualProblemDiscrete)
    {
        if(env->reformulatedProblem->properties.isMIQPProblem)
        {
            env->solutionStatistics.numberOfProblemsQP++;
        }
        else if(env->reformulatedProblem->properties.isMIQCQPProblem)
        {
            env->solutionStatistics.numberOfProblemsQCQP++;
        }
        else
        {
            env->solutionStatistics.numberOfProblemsLP++;
        }
    }
    else if(currIter->isDualProblemDiscrete
        && (currIter->solutionStatus == E_ProblemSolutionStatus::SolutionLimit
            || currIter->solutionStatus == E_ProblemSolutionStatus::TimeLimit
            || currIter->solutionStatus == E_ProblemSolutionStatus::NodeLimit
            || currIter->solutionStatus == E_ProblemSolutionStatus::Abort))
    {

        if(env->reformulatedProblem->properties.isMIQPProblem)
        {
            env->solutionStatistics.numberOfProblemsFeasibleMIQP++;
        }
        else if(env->reformulatedProblem->properties.isMIQCQPProblem)
        {
            env->solutionStatistics.numberOfProblemsFeasibleMIQCQP++;
        }
        else
        {
            env->solutionStatistics.numberOfProblemsFeasibleMILP++;
        }
    }
}

std::string TaskSolveIteration::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT
