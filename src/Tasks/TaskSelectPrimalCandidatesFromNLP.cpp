/** getCurrentDualBound() getCurrentDualBound() getCurrentDualBound()
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskSelectPrimalCandidatesFromNLP.h"

#include "../DualSolver.h"
#include "../Debug/RunRecord.h"
#include "../MIPSolver/IMIPSolver.h"
#include "../Output.h"
#include "../PrimalSolver.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Solver.h"
#include "../TaskHandler.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/Problem.h"
#include "../NLPSolver/INLPSolver.h"

#include "../Primal/FeasibilityRestarts.h"
#include "../Primal/FeasibilitySubproblem.h"
#include "../Tasks/TaskSelectHyperplanesESH.h"
#include "../Tasks/TaskSelectHyperplanesECP.h"

#ifdef HAS_CONOPT
#include "../NLPSolver/NLPSolverConopt.h"
#endif

#ifdef HAS_IPOPT
#include "../NLPSolver/NLPSolverIpoptRelaxed.h"
#endif

#ifdef HAS_GAMS
#include "../NLPSolver/NLPSolverGAMS.h"
#include "../ModelingSystem/ModelingSystemGAMS.h"
#endif

#ifdef HAS_UNO
#include "../NLPSolver/NLPSolverUno.h"
#endif

#include "../NLPSolver/NLPSolverSHOT.h"

#include <algorithm>
#include <chrono>
#include <numeric>
#include <optional>

namespace SHOT
{

std::vector<ES_PrimalNLPProblemSource> TaskSelectPrimalCandidatesFromNLP::getSelectedProblemSources(
    const EnvironmentPtr& env)
{
    auto source
        = static_cast<ES_PrimalNLPProblemSource>(env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"));

    if(source == ES_PrimalNLPProblemSource::Both)
        return { ES_PrimalNLPProblemSource::OriginalProblem, ES_PrimalNLPProblemSource::ReformulatedProblem };

    return { source };
}

std::string TaskSelectPrimalCandidatesFromNLP::getProblemSourceName(ES_PrimalNLPProblemSource source)
{
    switch(source)
    {
    case ES_PrimalNLPProblemSource::OriginalProblem:
        return ("Original");
    case ES_PrimalNLPProblemSource::ReformulatedProblem:
        return ("Reformulated");
    case ES_PrimalNLPProblemSource::PresolvedProblem:
        return ("Presolved");
    case ES_PrimalNLPProblemSource::Both:
        break;
    }

    return ("Both");
}

TaskSelectPrimalCandidatesFromNLP::TaskSelectPrimalCandidatesFromNLP(
    EnvironmentPtr envPtr, ES_PrimalNLPProblemSource source, bool isFinalPolish)
    : TaskBase(envPtr), isFinalPolish(isFinalPolish), problemSource(source)
{
    ScopedTimer primalTimer(env->timing, "PrimalStrategy");
    ScopedTimer nlpTimer(env->timing, "PrimalBoundStrategyNLP");

    // Without presolve, the presolved problem is the original problem
    if(problemSource == ES_PrimalNLPProblemSource::PresolvedProblem && !env->isPresolved)
        problemSource = ES_PrimalNLPProblemSource::OriginalProblem;

    if(problemSource == ES_PrimalNLPProblemSource::ReformulatedProblem)
        sourceProblem = env->reformulatedProblem;
    else if(problemSource == ES_PrimalNLPProblemSource::PresolvedProblem)
        sourceProblem = env->presolvedProblem;
    else
        sourceProblem = env->problem;

    // The task is created when the problem is set, and creating the NLP solver, e.g., the Ipopt problem, takes time on
    // a large problem. No NLP problem is solved when the time limit has been reached, so the solver is not created
    if(env->timing->getElapsedTime("Total") >= env->settings->getSetting<double>("Termination.TimeLimit"))
    {
        env->output->outputDebug(" NLP solver not created since the time limit has been reached");
        return;
    }

    switch(static_cast<ES_PrimalNLPSolver>(env->settings->getSetting<int>("Primal.FixedInteger.Solver")))
    {

#ifdef HAS_IPOPT
    case(ES_PrimalNLPSolver::Ipopt):
    {
        env->results->usedPrimalNLPSolver = ES_PrimalNLPSolver::Ipopt;
        NLPSolver = std::make_shared<NLPSolverIpoptRelaxed>(env, sourceProblem);
        break;
    }
#endif

#ifdef HAS_GAMS
    case(ES_PrimalNLPSolver::GAMS):
    {
        // GAMS only has the original problem model
        sourceProblem = env->problem;
        problemSource = ES_PrimalNLPProblemSource::OriginalProblem;

        env->results->usedPrimalNLPSolver = ES_PrimalNLPSolver::GAMS;
        auto GAMSSolver = std::make_shared<NLPSolverGAMS>(env,
            (std::dynamic_pointer_cast<ModelingSystemGAMS>(env->modelingSystem))->modelingObject,
            (std::dynamic_pointer_cast<ModelingSystemGAMS>(env->modelingSystem))->auditLicensing);
        env->results->usedPrimalGAMSNLPSolver = GAMSSolver->getSelectedSolverName();
        NLPSolver = GAMSSolver;

        break;
    }
#endif

#ifdef HAS_CONOPT
    case ES_PrimalNLPSolver::Conopt:
        env->results->usedPrimalNLPSolver = ES_PrimalNLPSolver::Conopt;

        try
        {
            NLPSolver = std::make_shared<NLPSolverConopt>(env, sourceProblem);
        }
        catch(const std::exception& e)
        {
            env->output->outputWarning(fmt::format(
                " Could not initialize CONOPT as the fixed-integer NLP solver, disabling this primal heuristic: {}",
                e.what()));
            NLPSolver = nullptr;
        }

        break;
#endif
#ifdef HAS_UNO
    case(ES_PrimalNLPSolver::Uno):
    {
        env->results->usedPrimalNLPSolver = ES_PrimalNLPSolver::Uno;

        try
        {
            NLPSolver = std::make_shared<NLPSolverUno>(env, sourceProblem);
        }
        catch(const std::exception& e)
        {
            env->output->outputWarning(fmt::format(
                " Could not initialize Uno as the fixed-integer NLP solver, disabling this primal heuristic: {}",
                e.what()));
            NLPSolver = nullptr;
        }

        break;
    }
#endif

    case(ES_PrimalNLPSolver::SHOT):
    {
        env->results->usedPrimalNLPSolver = ES_PrimalNLPSolver::SHOT;

        try
        {
            auto SHOTSolver = std::make_shared<NLPSolverSHOT>(env, sourceProblem);

            // The hyperplanes of the nested solver are mapped to the main reformulated problem, whose auxiliary
            // variables are not in a nested solver reformulating the original problem itself
            if(!usesReformulatedProblem())
                SHOTSolver->reuseHyperplanes = false;

            NLPSolver = SHOTSolver;
        }
        catch(const std::exception& e)
        {
            env->output->outputWarning(fmt::format(
                " Could not initialize SHOT as the fixed-integer NLP solver, disabling this primal heuristic: {}",
                e.what()));
            NLPSolver = nullptr;
        }

        break;
    }

    default:
        // We should never get here since there is a check in Solver.cpp that makes sure that the correct solver is used
        break;
    }

    if(!NLPSolver)
    {
        return;
    }

    env->results->usedPrimalNLPSolverDescription = NLPSolver->getSolverDescription();

    for(auto& V : sourceProblem->binaryVariables)
    {
        discreteVariableIndexes.push_back(V->getIndex());
    }

    for(auto& V : sourceProblem->integerVariables)
    {
        discreteVariableIndexes.push_back(V->getIndex());
    }

    for(auto& V : sourceProblem->semiintegerVariables)
    {
        discreteVariableIndexes.push_back(V->getIndex());
    }

    hasNondiscreteSpecialOrderedSetVariables = sourceProblem->hasNondiscreteSpecialOrderedSetVariables();

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        for(auto& V : sourceProblem->allVariables)
        {
            variableNames.push_back(V->name);
        }
    }

    for(auto& V : sourceProblem->allVariables)
    {
        NLPSolver->updateVariableLowerBound(V->getIndex(), V->lowerBound);
        NLPSolver->updateVariableUpperBound(V->getIndex(), V->upperBound);
    }

    // The restarts are starting points for the continuous variables, so they need the warm start, and only a nonconvex
    // fixed-integer NLP problem can have other local solutions
    if(!isFinalPolish && env->settings->getSetting<bool>("Primal.FixedInteger.Restarts.Use")
        && env->settings->getSetting<bool>("Primal.FixedInteger.Warmstart") && !discreteVariableIndexes.empty())
    {
        feasibilityRestarts = std::make_shared<FeasibilityRestarts>(env, sourceProblem);

        if(!feasibilityRestarts->canFixedProblemBeNonconvex())
        {
            env->output->outputDebug(fmt::format(" No feasibility-directed restarts for the {} problem, since its "
                                                 "fixed-integer NLP problems are convex.",
                Utilities::getProblemSourceDescription(problemSource)));
            feasibilityRestarts = nullptr;
        }
    }
}

TaskSelectPrimalCandidatesFromNLP::~TaskSelectPrimalCandidatesFromNLP() = default;

void TaskSelectPrimalCandidatesFromNLP::run()
{
    if(!NLPSolver)
        return;

    // A local NLP solver started from a given point, e.g. the starting point of the model, often finds a much better
    // solution than from the solutions of the dual problem, where e.g. 1/|x_i - x_j| may be infinite
    if(env->settings->getSetting<bool>("Primal.FixedInteger.UseStartingPoint"))
    {
        for(auto& P : env->primalSolver->startingPointsForNLP)
        {
            auto objectiveValue = env->problem->objectiveFunction->calculateValue(P);
            env->primalSolver->addFixedNLPCandidate(
                P, E_PrimalNLPSource::StartingPoint, objectiveValue, 0, PairIndexValue(-1, 0.0));

            if(feasibilityRestarts)
                givenStartingPoints.push_back(P);
        }
    }

    env->primalSolver->startingPointsForNLP.clear();

    if(env->primalSolver->fixedPrimalNLPCandidates.size() == 0)
    {
        env->solutionStatistics.numberOfIterationsWithoutNLPCallMIP++;
        return;
    }

    // A closed gap means there is nothing left for this heuristic to find during a search. The final polish is
    // the opposite case: it runs precisely because the search is over, and refines a point whose objective has
    // converged even though the point itself may still be some way off.
    if(env->results->getRelativeGlobalObjectiveGap() < 1e-10 && !isFinalPolish)
    {
        env->solutionStatistics.numberOfIterationsWithoutNLPCallMIP++;
        return;
    }

    ScopedTimer primalTimer(env->timing, "PrimalStrategy");
    ScopedTimer nlpTimer(env->timing, "PrimalBoundStrategyNLP");

    solveFixedNLP();

    return;
}

bool TaskSelectPrimalCandidatesFromNLP::hasFiniteFunctionValues(const VectorDouble& point)
{
    if(!std::isfinite(sourceProblem->objectiveFunction->calculateValue(point)))
        return (false);

    for(auto& C : sourceProblem->quadraticConstraints)
    {
        if(!std::isfinite(C->calculateFunctionValue(point)))
            return (false);
    }

    for(auto& C : sourceProblem->nonlinearConstraints)
    {
        if(!std::isfinite(C->calculateFunctionValue(point)))
            return (false);
    }

    return (true);
}

void TaskSelectPrimalCandidatesFromNLP::updateFrequencies(bool isSuccessful)
{
    int iterationSetting = env->settings->getSetting<int>("Primal.FixedInteger.Frequency.Iteration");
    double timeSetting = env->settings->getSetting<double>("Primal.FixedInteger.Frequency.Time");

    int iterations = env->solutionStatistics.fixedNLPIterationFrequency.value_or(iterationSetting);
    double time = env->solutionStatistics.fixedNLPTimeFrequency.value_or(timeSetting);

    if(isSuccessful)
    {
        // Rounded down, since the number of iterations would otherwise not decrease below 50
        iterations = std::max((int)std::floor(0.98 * iterations), std::max(1, (int)std::ceil(0.1 * iterationSetting)));
        time = std::max(0.9 * time, 0.1 * timeSetting);
    }
    else
    {
        iterations = std::min((int)std::ceil(1.02 * iterations), 10 * iterationSetting);
        time = std::min(1.1 * time, 10 * timeSetting);
    }

    env->solutionStatistics.fixedNLPIterationFrequency = iterations;
    env->solutionStatistics.fixedNLPTimeFrequency = time;

    env->output->outputDebug(
        fmt::format("         Iteration frequency updated to {} and time frequency updated to {}", iterations, time));
}

std::string TaskSelectPrimalCandidatesFromNLP::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

bool TaskSelectPrimalCandidatesFromNLP::solveFixedNLP()
{
    env->output->outputDebug("        Solving fixed NLP problem:");

    if(env->primalSolver->fixedPrimalNLPCandidates.size() == 0)
    {
        env->output->outputDebug("         No candidate points available.");
        env->solutionStatistics.numberOfIterationsWithoutNLPCallMIP++;
        return (false);
    }

    auto started = std::chrono::steady_clock::now();
    solveFixedNLPCandidates(env->primalSolver->fixedPrimalNLPCandidates);
    fixedNLPTime += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();

    // Only in the multi-tree strategy for now, since the single-tree strategy solves the NLP problems in a callback
    // of the MIP solver, and only during the search: the task is also run when the solution is finalized
    if(feasibilityRestarts && env->results->usedSolutionStrategy == E_SolutionStrategy::MultiTree
        && env->results->terminationReason == E_TerminationReason::NotTerminated)
        solveFeasibilityRestarts(env->primalSolver->fixedPrimalNLPCandidates);

    return (true);
}

E_NLPSolutionStatus TaskSelectPrimalCandidatesFromNLP::solveFixedNLPCandidates(
    const std::vector<PrimalFixedNLPCandidate>& candidates, double timeLimit)
{
    auto currIter = env->results->getCurrentIteration();

    auto solvestatus = E_NLPSolutionStatus::Error;

    int counter = 0;

    // In debug mode, each NLP call is written to primalnlp_summary.csv and summarized in the run record
    bool isCallRecorded = env->runRecord && env->settings->getSetting<bool>("Output.Debug.Enable");

    candidateOutcomes.clear();

    for(auto& CAND : candidates)
    {
        // The continuous values of a candidate of the exhaustive search are not a starting point, see
        // TaskEnumerateFixedIntegerCombinations::createCandidate()
        bool isEnumeration = (CAND.sourceType == E_PrimalNLPSource::Enumeration);

        // The candidates of other primal strategies, i.e., the exhaustive search, the feasibility pump, NLP diving,
        // RINS, the center-cut heuristic and the feasibility-directed restarts, add no cuts and change neither the call
        // frequency nor the used candidates of the fixed-integer strategy. The restarts solve an assignment again from
        // other starts: their solutions would add cuts of nonconvex constraints at more points, after which the dual
        // bound is no longer global.
        bool isFixedIntegerStrategyCandidate = (CAND.sourceType != E_PrimalNLPSource::Enumeration
            && CAND.sourceType != E_PrimalNLPSource::FeasibilityPump && CAND.sourceType != E_PrimalNLPSource::NLPDiving
            && CAND.sourceType != E_PrimalNLPSource::FeasibilityRestart && CAND.sourceType != E_PrimalNLPSource::RINS
            && CAND.sourceType != E_PrimalNLPSource::CenterCut);

        // This task can process several candidates in one SHOT iteration. Stop before starting another NLP once
        // the overall deadline has passed; the main iteration's time-limit check has not run yet.
        if(env->timing->getElapsedTime("Total") >= env->settings->getSetting<double>("Termination.TimeLimit"))
            return E_NLPSolutionStatus::TimeLimit;

        VectorInteger fixedVariableIndexes;
        VectorDouble fixedVariableValues;
        getFixedVariables(CAND.point, fixedVariableIndexes, fixedVariableValues);

        int sizeOfVariableVector = sourceProblem->properties.numberOfVariables;

        VectorInteger startingPointIndexes(sizeOfVariableVector);
        VectorDouble startingPointValues(sizeOfVariableVector);

        // Sets the starting point of the discrete variables to their fixed values
        if(!isEnumeration && env->settings->getSetting<bool>("Primal.FixedInteger.Warmstart"))
        {
            for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
            {
                startingPointIndexes.at(discreteVariableIndexes.at(k)) = discreteVariableIndexes.at(k);
                startingPointValues.at(discreteVariableIndexes.at(k)) = fixedVariableValues.at(k);
            }
        }

        bool useContinuousWarmstart
            = !isEnumeration && env->settings->getSetting<bool>("Primal.FixedInteger.Warmstart");

        // The continuous values of a MIP solution can be so large, e.g., at the artificial bounds of unbounded
        // variables, that the functions cannot be evaluated in the point, and the NLP solver would fail immediately
        if(useContinuousWarmstart)
        {
            VectorDouble warmstartPoint(CAND.point);

            for(size_t k = 0; k < fixedVariableIndexes.size(); k++)
                warmstartPoint.at(fixedVariableIndexes.at(k)) = fixedVariableValues.at(k);

            if(!hasFiniteFunctionValues(warmstartPoint))
            {
                env->output->outputDebug("         Not using warm start for continuous variables, since the "
                                         "functions do not have finite values in the candidate solution.");
                useContinuousWarmstart = false;
            }
        }

        if(isEnumeration || !useContinuousWarmstart)
        {
            // Only the discrete variables have a starting point, so that the solution does not depend on the
            // previous NLP problem solved
            NLPSolver->clearStartingPoint();
            NLPSolver->setStartingPoint(fixedVariableIndexes, fixedVariableValues);
        }
        else
        {
            env->output->outputDebug(
                "         Setting warm start for continuous variable to candidate solution value.");

            for(auto& V : sourceProblem->realVariables)
            {
                startingPointIndexes.at(V->getIndex()) = V->getIndex();
                startingPointValues.at(V->getIndex()) = CAND.point.at(V->getIndex());
            }

            for(size_t k = discreteVariableIndexes.size(); k < fixedVariableIndexes.size(); k++)
                startingPointValues.at(fixedVariableIndexes.at(k)) = 0.0;

            if(env->settings->getSetting<bool>("Output.Debug.Enable"))
            {
                auto filename = fmt::format("{}/primalnlp{}_warmstart_{}.txt",
                    env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1, counter);

                Utilities::saveVariablePointVectorToFile(startingPointValues, variableNames, filename);
            }

            NLPSolver->setStartingPoint(startingPointIndexes, startingPointValues);
        }

        NLPSolver->fixVariables(fixedVariableIndexes, fixedVariableValues);

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            std::string filename = env->settings->getSetting<std::string>("Output.Debug.Path") + "/primalnlp"
                + std::to_string(currIter->iterationNumber) + "_" + std::to_string(counter);
            NLPSolver->saveProblemToFile(filename + ".txt");
            NLPSolver->saveOptionsToFile(filename + ".osrl");
        }

        NLPSolver->setTimeLimit(timeLimit);

        // The calls of this candidate, which are recorded when their source and the acceptance of the solution are
        // known
        std::vector<NLPCall> calls;

        auto solveAndRecord = [&](const std::string& start, int retryOf)
        {
            auto started = std::chrono::steady_clock::now();
            auto status = NLPSolver->solveProblem();
            std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;

            env->solutionStatistics.numberOfProblemsFixedNLP++;

            auto& statistics = env->solutionStatistics.fixedNLPStatistics[problemSource];
            statistics.numberOfProblems++;
            statistics.time += elapsed.count();

            if(status == E_NLPSolutionStatus::Optimal || status == E_NLPSolutionStatus::Feasible)
                statistics.numberOfProblemsWithSolution++;

            if(!isCallRecorded)
                return (status);

            NLPCall call;
            call.call = env->solutionStatistics.numberOfProblemsFixedNLP;
            call.iteration = currIter->iterationNumber;
            call.candidate = counter + 1;
            call.numberOfCandidates = static_cast<int>(candidates.size());
            call.problem = Utilities::getProblemSourceDescription(problemSource);
            call.solver = env->results->usedPrimalNLPSolverDescription;
            call.start = start;
            call.numberOfFixedVariables = static_cast<int>(fixedVariableIndexes.size());
            call.fixedValuesHash = NLPCallLog::hashFixedValues(fixedVariableIndexes, fixedVariableValues);
            call.status = status;
            call.iterations = NLPSolver->getNumberOfIterations();
            call.time = elapsed.count();
            call.retryOf = retryOf;

            // The solution, if any, before the variables are unfixed
            auto solution = NLPSolver->getSolution();

            if(solution.size() >= static_cast<size_t>(sourceProblem->properties.numberOfVariables) && !solution.empty())
            {
                call.objectiveValue = NLPSolver->getObjectiveValue();
                call.maximumViolation = 0.0;

                if(auto mostDeviating = sourceProblem->getMostDeviatingNumericConstraint(solution))
                {
                    call.maximumViolation = std::max(0.0, mostDeviating->normalizedValue);
                    call.maximumViolationConstraint = mostDeviating->constraint->name;
                }
            }

            calls.push_back(call);
            return (status);
        };

        solvestatus = solveAndRecord(useContinuousWarmstart ? "candidate" : "discrete", 0);

        // The continuous values of a MIP solution can be far from where the NLP solver is able to converge, e.g., at
        // the artificial bounds of unbounded variables, so a failure is retried with only the discrete variables in
        // the starting point. This includes local infeasibility, which depends on the starting point and the rounding
        // of the warm start: the same fixed NLP problem can end in local infeasibility on one platform and in a failed
        // restoration phase on another. A start of the restarts is not a MIP solution, and the NLP problem of its
        // assignment has already been solved without it.
        if((solvestatus == E_NLPSolutionStatus::Error || solvestatus == E_NLPSolutionStatus::Infeasible)
            && useContinuousWarmstart && CAND.sourceType != E_PrimalNLPSource::FeasibilityRestart
            && env->timing->getElapsedTime("Total") < env->settings->getSetting<double>("Termination.TimeLimit"))
        {
            env->output->outputDebug(
                "         Retrying fixed NLP problem without warm start for continuous variables.");

            NLPSolver->clearStartingPoint();
            NLPSolver->setStartingPoint(fixedVariableIndexes, fixedVariableValues);

            solvestatus = solveAndRecord("discrete", env->solutionStatistics.numberOfProblemsFixedNLP);
        }

        // An infeasible assignment of the fixed-integer strategy gets the feasibility subproblem, whose solution is a
        // starting point if it fulfills the nonlinear constraints, since the NLP solver then stopped in a local
        // infeasibility
        if(solvestatus == E_NLPSolutionStatus::Infeasible && isFixedIntegerStrategyCandidate
            && env->settings->getSetting<bool>("Primal.FixedInteger.FeasibilitySubproblem.Use")
            && env->timing->getElapsedTime("Total") < env->settings->getSetting<double>("Termination.TimeLimit"))
        {
            if(auto start = solveFeasibilitySubproblem(CAND.point, timeLimit))
            {
                env->output->outputDebug(
                    "         Retrying fixed NLP problem from the solution of the feasibility subproblem.");

                VectorInteger startIndexes(start->size());
                std::iota(startIndexes.begin(), startIndexes.end(), 0);

                NLPSolver->clearStartingPoint();
                NLPSolver->setStartingPoint(startIndexes, *start);

                env->solutionStatistics.numberOfFeasibilitySubproblemRetries++;
                solvestatus
                    = solveAndRecord("feasibility subproblem", env->solutionStatistics.numberOfProblemsFixedNLP);
            }
        }

        // The solution with relaxed bounds and its objective value, if there is none with the exact bounds
        std::optional<std::pair<VectorDouble, double>> relaxedSolution;

        // The NLP solver can also relax the bounds of the fixed variables, and the solution can use this. E.g., x can
        // be positive in x <= 10000 b, where the binary variable b is fixed to zero but is 1e-8 in the solution. The
        // solution is then rejected as a primal solution, or has an objective value that is too good. The exact bounds
        // are also used in the following NLP problems, since they often have the same constraints.
        if((solvestatus == E_NLPSolutionStatus::Optimal || solvestatus == E_NLPSolutionStatus::Feasible)
            && env->timing->getElapsedTime("Total") < env->settings->getSetting<double>("Termination.TimeLimit"))
        {
            auto solution = NLPSolver->getSolution();
            double objectiveValue = NLPSolver->getObjectiveValue();

            if(violatesLinearConstraints(solution) && NLPSolver->disableBoundRelaxation())
            {
                env->output->outputDebug(
                    "         Solving the fixed NLP problem again without relaxed variable bounds, "
                    "since its solution violates a linear constraint with the integer values.");

                VectorInteger startIndexes(solution.size());
                std::iota(startIndexes.begin(), startIndexes.end(), 0);
                NLPSolver->setStartingPoint(startIndexes, solution);

                auto exactStatus = solveAndRecord("solution", env->solutionStatistics.numberOfProblemsFixedNLP);

                // The problem is harder to solve with the exact bounds. The first solution is then still a candidate,
                // and the integer values are not infeasible.
                if(exactStatus == E_NLPSolutionStatus::Optimal || exactStatus == E_NLPSolutionStatus::Feasible)
                    solvestatus = exactStatus;
                else
                    relaxedSolution = { std::move(solution), objectiveValue };
            }
        }

        NLPSolver->unfixVariables();

        bool isAccepted = false;
        bool isPrimalImprovement = false;

        // O, R or P, for the original, reformulated or presolved problem
        std::string source = getProblemSourceName(problemSource).substr(0, 1);

        std::string sourceDesc;
        std::string candidateSource;

        switch(CAND.sourceType)
        {
        case E_PrimalNLPSource::FirstSolution:
            env->output->outputDebug("         Source from candidate point is first MIP solution point.");
            sourceDesc = "SOLPT-" + source;
            candidateSource = "best dual solution";
            break;
        case E_PrimalNLPSource::FeasibleSolution:
            env->output->outputDebug("         Source from candidate point is MIP solution pool.");
            sourceDesc = "FEASP-" + source;
            candidateSource = "feasible starting point";
            break;
        case E_PrimalNLPSource::InfeasibleSolution:
            env->output->outputDebug("         Source from candidate point is infeasible MIP solution.");
            sourceDesc = "POOL-" + source;
            candidateSource = "dual pool point violating the nonlinear constraints";
            break;
        case E_PrimalNLPSource::SmallestDeviationSolution:
            env->output->outputDebug(
                "         Source from candidate point is MIP solution with smallest nonlinear error.");
            sourceDesc = "SMDEV-" + source;
            candidateSource = "dual solution with the smallest nonlinear constraint deviation";
            break;
        case E_PrimalNLPSource::FirstSolutionNewDualBound:
            env->output->outputDebug(
                "         Source from candidate point is first MIP solution point which gave dual bound update.");
            sourceDesc = "NEWDB-" + source;
            candidateSource = isFinalPolish ? "dual solution selected for final polishing"
                                            : "best dual solution associated with a dual-bound update";
            break;
        case E_PrimalNLPSource::Enumeration:
            env->output->outputDebug(
                "         Source from candidate point is the exhaustive search of the discrete variables.");
            sourceDesc = "ENUM-" + source;
            candidateSource = "enumerated discrete assignment";
            break;
        case E_PrimalNLPSource::StartingPoint:
            env->output->outputDebug("         Source from candidate point is a given starting point.");
            sourceDesc = "START-" + source;
            candidateSource = "given starting point";
            break;
        case E_PrimalNLPSource::FeasibilityPump:
            env->output->outputDebug("         Source from candidate point is the feasibility pump.");
            sourceDesc = "PUMP-" + source;
            candidateSource = "integer assignment of the feasibility pump";
            break;
        case E_PrimalNLPSource::NLPDiving:
            env->output->outputDebug("         Source from candidate point is NLP diving.");
            sourceDesc = "DIVE-" + source;
            candidateSource = "integer assignment of NLP diving";
            break;
        case E_PrimalNLPSource::FeasibilityRestart:
            env->output->outputDebug("         Source from candidate point is a feasibility-directed restart.");
            sourceDesc = "RSTRT-" + source;
            candidateSource = "feasibility-directed restart";
            break;
        case E_PrimalNLPSource::RINS:
            env->output->outputDebug("         Source from candidate point is RINS.");
            sourceDesc = "RINS-" + source;
            candidateSource = "integer assignment of the RINS sub-MIP problem";
            break;
        case E_PrimalNLPSource::CenterCut:
            env->output->outputDebug("         Source from candidate point is the center-cut heuristic.");
            sourceDesc = "CCUT-" + source;
            candidateSource = "integer assignment of the center-cut MIP problem";
            break;
        default:
            break;
        }

        // All points of the final polish are shown with the same name, whichever solution they come from
        if(isFinalPolish)
            sourceDesc = "FINAL-" + source;

        env->output->outputDebug(fmt::format("        NLP solve #{} (SHOT iteration {}), start {}/{}: {} ({} problem).",
            env->solutionStatistics.numberOfProblemsFixedNLP, currIter->iterationNumber, counter + 1, candidates.size(),
            candidateSource, Utilities::getProblemSourceDescription(problemSource)));

        switch(solvestatus)
        {
        case E_NLPSolutionStatus::Optimal:
            env->output->outputDebug(fmt::format(
                "         Optimal solution {} found to fixed NLP problem.", NLPSolver->getObjectiveValue()));
            break;

        case E_NLPSolutionStatus::Feasible:
            env->output->outputDebug(fmt::format(
                "         Feasible solution {} found to fixed NLP problem.", NLPSolver->getObjectiveValue()));
            break;

        case E_NLPSolutionStatus::Infeasible:
            env->output->outputDebug("         Fixed NLP problem is infeasible.");
            break;

        case E_NLPSolutionStatus::Unbounded:
            env->output->outputDebug("         Fixed NLP problem is unbounded.");
            break;

        case E_NLPSolutionStatus::TimeLimit:
            env->output->outputDebug("         Time limit hit when solving fixed NLP problem.");
            break;

        case E_NLPSolutionStatus::IterationLimit:
            env->output->outputDebug("         Iteration limit hit when solving fixed NLP problem.");
            break;

        case E_NLPSolutionStatus::Error:
            env->output->outputDebug("         Error ocurred when solving fixed NLP problem.");
            break;

        default:

            break;
        }

        if(solvestatus == E_NLPSolutionStatus::Feasible || solvestatus == E_NLPSolutionStatus::Optimal)
        {
            double tmpObj = relaxedSolution ? relaxedSolution->second : NLPSolver->getObjectiveValue();
            auto variableSolution = relaxedSolution ? relaxedSolution->first : NLPSolver->getSolution();

            auto primalSource = E_PrimalSolutionSource::NLPFixedIntegers;

            if(CAND.sourceType == E_PrimalNLPSource::FeasibilityPump)
                primalSource = E_PrimalSolutionSource::FeasibilityPump;
            else if(CAND.sourceType == E_PrimalNLPSource::NLPDiving)
                primalSource = E_PrimalSolutionSource::NLPDiving;
            else if(CAND.sourceType == E_PrimalNLPSource::FeasibilityRestart)
                primalSource = E_PrimalSolutionSource::FeasibilityRestart;
            else if(CAND.sourceType == E_PrimalNLPSource::RINS)
                primalSource = E_PrimalSolutionSource::RINS;
            else if(CAND.sourceType == E_PrimalNLPSource::CenterCut)
                primalSource = E_PrimalSolutionSource::CenterCut;

            bool hadPrimalSolution = env->results->hasPrimalSolution();
            double previousPrimalBound = env->results->getPrimalBound();
            int previousNumberOfPrimalSolutions = env->solutionStatistics.numberOfFoundPrimalSolutions;

            isAccepted = env->primalSolver->addPrimalSolutionCandidate(
                variableSolution, primalSource, currIter->iterationNumber);

            isPrimalImprovement = isAccepted && env->results->hasPrimalSolution()
                && (!hadPrimalSolution || env->results->getPrimalBound() != previousPrimalBound);

            // An accepted solution that was already known is not a new primal solution
            if(env->solutionStatistics.numberOfFoundPrimalSolutions > previousNumberOfPrimalSolutions)
                env->solutionStatistics.fixedNLPStatistics[problemSource].numberOfPrimalSolutions++;

            if(isPrimalImprovement)
                env->solutionStatistics.fixedNLPStatistics[problemSource].numberOfPrimalImprovements++;

            if(!calls.empty())
            {
                // The solution with relaxed bounds is from the call before the last one
                auto& call = relaxedSolution ? calls.at(calls.size() - 2) : calls.back();
                call.isAccepted = isAccepted;
                call.primalCandidate = env->primalSolver->getLastCandidateNumber();
            }

            if(sourceProblem->properties.numberOfNonlinearConstraints > 0
                || sourceProblem->properties.numberOfQuadraticConstraints > 0)
            {
                auto mostDevConstr = sourceProblem->getMostDeviatingNonlinearOrQuadraticConstraint(variableSolution);

                env->output->outputDebug(fmt::format("         Max error {} from nonlinear or quadratic constraint {}.",
                    mostDevConstr->normalizedValue, mostDevConstr->constraint->name));

                env->report->outputIterationDetail(env->solutionStatistics.numberOfProblemsFixedNLP,
                    ("NLP" + sourceDesc), env->timing->getElapsedTime("Total"), currIter->numHyperplanesAdded,
                    currIter->totNumHyperplanes, env->results->getCurrentDualBound(), env->results->getPrimalBound(),
                    env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap(),
                    tmpObj, mostDevConstr->constraint->getIndex(), mostDevConstr->normalizedValue,
                    E_IterationLineType::PrimalNLP);
            }
            else
            {
                env->report->outputIterationDetail(env->solutionStatistics.numberOfProblemsFixedNLP,
                    ("NLP" + sourceDesc), env->timing->getElapsedTime("Total"), currIter->numHyperplanesAdded,
                    currIter->totNumHyperplanes, env->results->getCurrentDualBound(), env->results->getPrimalBound(),
                    env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap(),
                    tmpObj,
                    -1, // Not shown
                    0.0, // Not shown
                    E_IterationLineType::PrimalNLP);
            }

            // A convex fixed-integer problem can still contain a better solution if the NLP point was only feasible,
            // or if its optimum was rejected as a primal solution. Nonconvex problems keep the cut to avoid cycling.
            if(isFixedIntegerStrategyCandidate && env->settings->getSetting<bool>("Dual.HyperplaneCuts.UseIntegerCuts")
                && sourceProblem->properties.numberOfDiscreteVariables > 0)
            {
                if(env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex
                    || (solvestatus == E_NLPSolutionStatus::Optimal && isAccepted))
                    createIntegerCut(CAND.point);
                else
                    env->output->outputDebug(
                        "         No integer cut: the convex fixed NLP has no accepted optimal solution.");
            }

            if(isFixedIntegerStrategyCandidate
                && env->settings->getSetting<bool>("Primal.FixedInteger.CreateInfeasibilityCut"))
                createInfeasibilityCut(variableSolution);

            if(isFixedIntegerStrategyCandidate
                && env->settings->getSetting<bool>("Primal.FixedInteger.CreateSupportingHyperplanes"))
                createSupportingHyperplanes(variableSolution, CAND.point, CAND.objValue);
        }
        else if(solvestatus == E_NLPSolutionStatus::Error || solvestatus == E_NLPSolutionStatus::Unbounded
            || solvestatus == E_NLPSolutionStatus::Infeasible)
        {
            env->report->outputIterationDetail(env->solutionStatistics.numberOfProblemsFixedNLP, ("NLP" + sourceDesc),
                env->timing->getElapsedTime("Total"), currIter->numHyperplanesAdded, currIter->totNumHyperplanes,
                env->results->getCurrentDualBound(), env->results->getPrimalBound(),
                env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap(), NAN, -1,
                NAN, E_IterationLineType::PrimalNLP);

            // Add integer cut. Otherwise the MIP solver can return the same infeasible integer combination again, e.g.,
            // when the cuts of a nonconvex constraint in it cannot cut off the solution point.
            if(solvestatus == E_NLPSolutionStatus::Infeasible && isFixedIntegerStrategyCandidate
                && env->settings->getSetting<bool>("Dual.HyperplaneCuts.UseIntegerCuts")
                && sourceProblem->properties.numberOfDiscreteVariables > 0)
                createIntegerCut(CAND.point);
        }
        else if(sourceProblem->properties.numberOfNonlinearConstraints > 0
            || sourceProblem->properties.numberOfQuadraticConstraints > 0)
        {
            double tmpObj = NLPSolver->getObjectiveValue();

            auto variableSolution = NLPSolver->getSolution();

            if(variableSolution.size() > 0)
            {
                auto mostDevConstr = sourceProblem->getMostDeviatingNonlinearOrQuadraticConstraint(variableSolution);

                if(isFixedIntegerStrategyCandidate
                    && env->settings->getSetting<bool>("Primal.FixedInteger.CreateInfeasibilityCut"))
                    createInfeasibilityCut(variableSolution);

                env->report->outputIterationDetail(env->solutionStatistics.numberOfProblemsFixedNLP,
                    ("NLP" + sourceDesc), env->timing->getElapsedTime("Total"), currIter->numHyperplanesAdded,
                    currIter->totNumHyperplanes, env->results->getCurrentDualBound(), env->results->getPrimalBound(),
                    env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap(),
                    tmpObj, mostDevConstr->constraint->getIndex(), mostDevConstr->normalizedValue,
                    E_IterationLineType::PrimalNLP);
            }
            else
            {
                env->report->outputIterationDetail(env->solutionStatistics.numberOfProblemsFixedNLP,
                    ("NLP" + sourceDesc), env->timing->getElapsedTime("Total"), currIter->numHyperplanesAdded,
                    currIter->totNumHyperplanes, env->results->getCurrentDualBound(), env->results->getPrimalBound(),
                    env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap(), NAN,
                    -1, NAN, E_IterationLineType::PrimalNLP);
            }
        }
        else
        {

            auto variableSolution = NLPSolver->getSolution();

            if(variableSolution.size() > 0)
            {
                env->report->outputIterationDetail(env->solutionStatistics.numberOfProblemsFixedNLP,
                    ("NLP" + sourceDesc), env->timing->getElapsedTime("Total"), currIter->numHyperplanesAdded,
                    currIter->totNumHyperplanes, env->results->getCurrentDualBound(), env->results->getPrimalBound(),
                    env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap(), NAN,
                    -1, NAN, E_IterationLineType::PrimalNLP);
            }
        }

        // The source without the problem, which has a column of its own
        for(auto& call : calls)
        {
            call.source = sourceDesc.substr(0, sourceDesc.rfind('-'));
            env->runRecord->addNLPCall(call);
        }

        if(feasibilityRestarts)
            candidateOutcomes.push_back({ solvestatus, isPrimalImprovement,
                relaxedSolution ? relaxedSolution->first : NLPSolver->getSolution() });

        // The other primal strategies are not calls of the fixed-integer strategy, so they do not change when this is
        // called the next time, and they decide themselves which candidates have been used
        if(!isFixedIntegerStrategyCandidate)
        {
            counter++;
            continue;
        }

        if(env->settings->getSetting<bool>("Primal.FixedInteger.Frequency.Dynamic"))
            updateFrequencies(
                solvestatus == E_NLPSolutionStatus::Optimal || solvestatus == E_NLPSolutionStatus::Feasible);

        env->solutionStatistics.numberOfIterationsWithoutNLPCallMIP = 0;
        env->solutionStatistics.timeLastFixedNLPCall = env->timing->getElapsedTime("Total");
        counter++;

        env->primalSolver->usedPrimalNLPCandidates.push_back(CAND);
    }

    return (solvestatus);
}

void TaskSelectPrimalCandidatesFromNLP::getFixedVariables(
    const VectorDouble& point, VectorInteger& indexes, VectorDouble& values)
{
    indexes = discreteVariableIndexes;
    values.clear();
    values.reserve(discreteVariableIndexes.size());

    for(auto I : discreteVariableIndexes)
        values.push_back(std::round(point.at(I)));

    // The variables of the special ordered sets that are not chosen in the candidate are fixed to zero as well,
    // since the NLP solver does not know the sets, and its solution would otherwise not fulfill them
    if(sourceProblem->properties.numberOfSpecialOrderedSets > 0)
    {
        auto zeroVariables = sourceProblem->getSpecialOrderedSetZeroVariables(point);
        indexes.insert(indexes.end(), zeroVariables.begin(), zeroVariables.end());
        values.resize(indexes.size(), 0.0);
    }
}

bool TaskSelectPrimalCandidatesFromNLP::violatesLinearConstraints(VectorDouble solution)
{
    if(sourceProblem->properties.numberOfLinearConstraints == 0)
        return (false);

    for(auto I : discreteVariableIndexes)
        solution.at(I) = std::round(solution.at(I));

    return (sourceProblem->getMaxNumericConstraintValue(solution, sourceProblem->linearConstraints).error
        > env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint"));
}

void TaskSelectPrimalCandidatesFromNLP::solveFeasibilityRestarts(const std::vector<PrimalFixedNLPCandidate>& candidates)
{
    // The outcomes are replaced when the restarts are solved
    auto outcomes = candidateOutcomes;

    int maxStartsPerCall = env->settings->getSetting<int>("Primal.FixedInteger.Restarts.MaxStartsPerCall");
    int maxStartsPerAssignment = env->settings->getSetting<int>("Primal.FixedInteger.Restarts.MaxStartsPerAssignment");
    double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");
    double timeLimit = env->settings->getSetting<double>("Termination.TimeLimit");
    double maxTimeShare = env->settings->getSetting<double>("Primal.FixedInteger.Restarts.MaxTimeShare");
    double sign = sourceProblem->objectiveFunction->properties.isMinimize ? 1.0 : -1.0;

    // The restarts of this call, with creating their starts, may use the time the share leaves
    auto callStarted = std::chrono::steady_clock::now();

    auto isOverBudget = [&]()
    {
        std::chrono::duration<double> callTime = std::chrono::steady_clock::now() - callStarted;
        return (env->solutionStatistics.feasibilityRestartTotalTime + callTime.count() >= maxTimeShare * fixedNLPTime);
    };

    if(isOverBudget())
    {
        env->output->outputDebug(
            fmt::format("        Feasibility-directed restarts: no restarts, since their time {} s "
                        "has reached the share {} of the other fixed NLP problems' time {} s.",
                env->solutionStatistics.feasibilityRestartTotalTime, maxTimeShare, fixedNLPTime));
        return;
    }

    size_t candidateSize = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);
    size_t problemSize = static_cast<size_t>(sourceProblem->properties.numberOfVariables);

    struct Assignment
    {
        VectorInteger indexes;
        VectorDouble values;
        std::vector<size_t> candidates;
        bool isResolved = false;

        // Where the NLP solver came closest to a solution: its scaled constraint violation, and then its objective
        // value for a minimization problem
        double violation = SHOT_DBL_MAX;
        double objectiveValue = SHOT_DBL_MAX;
    };

    std::vector<Assignment> assignments;

    for(size_t i = 0; i < candidates.size() && i < outcomes.size(); i++)
    {
        auto& CAND = candidates[i];

        // Only the assignments of the dual solutions; the given starting points have rounded values, and the other
        // primal strategies decide themselves what to do with their assignments
        if(CAND.sourceType == E_PrimalNLPSource::StartingPoint || CAND.sourceType == E_PrimalNLPSource::Enumeration
            || CAND.sourceType == E_PrimalNLPSource::FeasibilityPump || CAND.sourceType == E_PrimalNLPSource::NLPDiving
            || CAND.sourceType == E_PrimalNLPSource::FeasibilityRestart)
            continue;

        VectorInteger indexes;
        VectorDouble values;
        getFixedVariables(CAND.point, indexes, values);

        auto assignment = std::find_if(assignments.begin(), assignments.end(),
            [&](const Assignment& A) { return (A.indexes == indexes && A.values == values); });

        if(assignment == assignments.end())
        {
            assignments.push_back({ indexes, values, { }, false, SHOT_DBL_MAX, SHOT_DBL_MAX });
            assignment = std::prev(assignments.end());
        }

        assignment->candidates.push_back(i);
        assignment->isResolved = assignment->isResolved || outcomes[i].isPrimalImprovement;

        if(outcomes[i].solution.size() < problemSize)
            continue;

        if(auto violation = feasibilityRestarts->calculateScaledViolation(outcomes[i].solution))
        {
            double objectiveValue = sign * sourceProblem->objectiveFunction->calculateValue(outcomes[i].solution);

            if(!std::isfinite(objectiveValue))
                objectiveValue = SHOT_DBL_MAX;

            double scaledViolation = std::max(*violation, tolerance);

            if(scaledViolation < assignment->violation
                || (scaledViolation == assignment->violation && objectiveValue < assignment->objectiveValue))
            {
                assignment->violation = scaledViolation;
                assignment->objectiveValue = objectiveValue;
            }
        }
    }

    // An assignment that improved the primal bound needs no restart, and one whose budget is used leaves the restarts
    // of the call to the others
    assignments.erase(std::remove_if(assignments.begin(), assignments.end(),
                          [&](const Assignment& A)
                          {
                              auto used = restartsPerAssignment.find(A.values);
                              return (A.isResolved
                                  || (used != restartsPerAssignment.end() && used->second >= maxStartsPerAssignment));
                          }),
        assignments.end());

    if(assignments.empty())
        return;

    std::stable_sort(assignments.begin(), assignments.end(),
        [](const Assignment& first, const Assignment& second)
        {
            if(first.violation != second.violation)
                return (first.violation < second.violation);

            return (first.objectiveValue < second.objectiveValue);
        });

    // A point of the reformulated problem, as the candidates; the auxiliary variables are calculated for a point of
    // the original problem
    auto toCandidatePoint = [&](VectorDouble point) -> std::optional<VectorDouble>
    {
        if(point.size() > candidateSize)
            point.resize(candidateSize);
        else if(point.size() < candidateSize)
        {
            if(point.size() != static_cast<size_t>(env->problem->properties.numberOfVariables))
                return (std::nullopt);

            env->reformulatedProblem->augmentAuxiliaryVariableValues(point);

            if(point.size() != candidateSize)
                return (std::nullopt);
        }

        return (point);
    };

    auto currIter = env->results->getCurrentIteration();
    int remainingStarts = maxStartsPerCall;
    bool isCalled = false;

    for(auto& A : assignments)
    {
        if(remainingStarts <= 0 || env->timing->getElapsedTime("Total") >= timeLimit || env->tasks->isTerminated()
            || isOverBudget())
            break;

        int& usedStarts = restartsPerAssignment[A.values];
        int numberOfStarts = std::min(remainingStarts, maxStartsPerAssignment - usedStarts);

        if(numberOfStarts <= 0)
            continue;

        auto started = std::chrono::steady_clock::now();

        // The starts of the candidates are seeds, the first of which is also perturbed, as are the points where the
        // NLP solver stopped. Both have been tried, so the starts must differ from them.
        std::vector<VectorDouble> seeds;
        std::vector<VectorDouble> triedStarts;

        for(auto I : A.candidates)
        {
            seeds.push_back(candidates[I].point);
            triedStarts.push_back(candidates[I].point);
        }

        for(auto I : A.candidates)
        {
            if(outcomes[I].solution.size() < problemSize)
                continue;

            VectorDouble point(candidates[I].point);
            std::copy(outcomes[I].solution.begin(), outcomes[I].solution.begin() + problemSize, point.begin());
            seeds.push_back(point);
            triedStarts.push_back(point);
        }

        // The other dual solutions with the same assignment, which the batch did not use, e.g., because of its limit
        if(currIter)
        {
            for(auto& S : currIter->solutionPoints)
            {
                auto point = toCandidatePoint(S.point);

                if(!point)
                    continue;

                VectorInteger indexes;
                VectorDouble values;
                getFixedVariables(*point, indexes, values);

                if(indexes == A.indexes && values == A.values)
                    seeds.push_back(*point);
            }
        }

        for(auto& P : givenStartingPoints)
        {
            if(auto point = toCandidatePoint(P))
                seeds.push_back(*point);
        }

        int stepsBefore = feasibilityRestarts->numberOfConsensusSteps;
        auto starts = feasibilityRestarts->createStarts(A.indexes, A.values, seeds, triedStarts, numberOfStarts);

        std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;
        env->solutionStatistics.feasibilityRestartTime += elapsed.count();
        env->solutionStatistics.numberOfFeasibilityRestartConsensusSteps
            += feasibilityRestarts->numberOfConsensusSteps - stepsBefore;

        env->output->outputDebug(
            fmt::format("        Feasibility-directed restarts: {} starting points from {} seeds for "
                        "an assignment that did not improve the primal bound.",
                starts.size(), seeds.size()));

        if(starts.empty())
        {
            // The same seeds would give no starts again
            usedStarts = maxStartsPerAssignment;
            continue;
        }

        env->solutionStatistics.numberOfFeasibilityRestartAssignments++;
        isCalled = true;

        // One start at a time, so that the time share is checked before each but the first, since creating the
        // starts has taken its time already; the share then limits the next calls
        for(auto& P : starts)
        {
            if((&P != &starts.front() && isOverBudget()) || env->timing->getElapsedTime("Total") >= timeLimit
                || env->tasks->isTerminated())
                break;

            usedStarts++;
            remainingStarts--;

            solveFixedNLPCandidates(
                { env->primalSolver->createFixedNLPCandidate(P, E_PrimalNLPSource::FeasibilityRestart, NAN,
                    currIter ? currIter->iterationNumber : -1, PairIndexValue(-1, NAN)) });

            env->solutionStatistics.numberOfFeasibilityRestartStarts += static_cast<int>(candidateOutcomes.size());
            env->solutionStatistics.numberOfFeasibilityRestartSuccessfulStarts
                += static_cast<int>(std::count_if(candidateOutcomes.begin(), candidateOutcomes.end(),
                    [](const CandidateOutcome& O) { return (O.isPrimalImprovement); }));
        }
    }

    if(isCalled)
        env->solutionStatistics.numberOfFeasibilityRestartCalls++;

    env->solutionStatistics.feasibilityRestartTotalTime
        += std::chrono::duration<double>(std::chrono::steady_clock::now() - callStarted).count();
}

void TaskSelectPrimalCandidatesFromNLP::createInfeasibilityCut(const VectorDouble variableSolution)
{
    env->output->outputDebug("         Adding infeasibility cut from fixed NLP solution.");

    SolutionPoint tmpSolPt;
    tmpSolPt.point = variableSolution;
    tmpSolPt.objectiveValue = sourceProblem->objectiveFunction->calculateValue(variableSolution);
    tmpSolPt.iterFound = env->results->getCurrentIteration()->iterationNumber;

    if(auto mostDevConstr = sourceProblem->getMostDeviatingNonlinearOrQuadraticConstraint(variableSolution);
        mostDevConstr)
        tmpSolPt.maxDeviation = PairIndexValue(mostDevConstr->constraint->getIndex(), mostDevConstr->normalizedValue);

    if(!usesReformulatedProblem()) // Need to calculate values for the auxiliary variables in this
                                   // case
    {
        if((int)tmpSolPt.point.size() < env->reformulatedProblem->properties.numberOfVariables)
            env->reformulatedProblem->augmentAuxiliaryVariableValues(tmpSolPt.point);

        assert(tmpSolPt.point.size() == static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables));
    }

    std::vector<SolutionPoint> solutionPoints(1);
    solutionPoints.at(0) = tmpSolPt;

    if(!taskSelectHPPts)
    {
        if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
            == ES_HyperplaneCutStrategy::ESH)
            taskSelectHPPts = std::make_shared<TaskSelectHyperplanesESH>(env);
        else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
            == ES_HyperplaneCutStrategy::ECP)
            taskSelectHPPts = std::make_shared<TaskSelectHyperplanesECP>(env);
    }

    if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
        == ES_HyperplaneCutStrategy::ESH)
    {
        std::dynamic_pointer_cast<TaskSelectHyperplanesESH>(taskSelectHPPts)->run(solutionPoints);
    }
    else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
        == ES_HyperplaneCutStrategy::ECP)
    {
        std::dynamic_pointer_cast<TaskSelectHyperplanesECP>(taskSelectHPPts)->run(solutionPoints);
    }
}

std::optional<VectorDouble> TaskSelectPrimalCandidatesFromNLP::solveFeasibilitySubproblem(
    const VectorDouble& point, double timeLimit)
{
    VectorDouble candidatePoint = point;

    if(candidatePoint.size() < static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables))
        env->reformulatedProblem->augmentAuxiliaryVariableValues(candidatePoint);

    // Only an assignment with cutting planes to give is tried: if the point violates linear constraints, e.g., a
    // rounded starting point, the subproblem is usually infeasible too, and without a violated convex constraint
    // there is no valid cutting plane in its solution
    double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");
    auto candidateValues = env->reformulatedProblem->getAllDeviatingNonlinearConstraints(candidatePoint, tolerance);

    bool isConvexConstraintViolated = std::any_of(candidateValues.begin(), candidateValues.end(),
        [](const auto& NCV) { return (NCV.constraint->properties.convexity <= E_Convexity::Convex); });

    if(!isConvexConstraintViolated
        || !env->reformulatedProblem->areLinearConstraintsFulfilled(
            candidatePoint, env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint")))
    {
        env->solutionStatistics.numberOfSkippedFeasibilitySubproblems++;
        env->output->outputDebug("         Feasibility subproblem skipped: the point violates linear constraints or "
                                 "no convex nonlinear constraint.");
        return (std::nullopt);
    }

    if(!isFeasibilitySubproblemCreated)
    {
        isFeasibilitySubproblemCreated = true;
        feasibilitySubproblem = std::make_shared<FeasibilitySubproblem>(env);

        if(!feasibilitySubproblem->initialize())
            feasibilitySubproblem = nullptr;
    }

    if(!feasibilitySubproblem)
        return (std::nullopt);

    auto solution = feasibilitySubproblem->solve(candidatePoint,
        std::min(timeLimit, env->settings->getSetting<double>("Primal.FixedInteger.FeasibilitySubproblem.TimeLimit")));

    if(!solution)
        return (std::nullopt);

    // For convex constraints, the cutting planes of those violated in the solution exclude the assignment, since it
    // minimizes their violation. A cutting plane of a nonconvex constraint could cut away feasible solutions.
    auto constraintValues = env->reformulatedProblem->getAllDeviatingNonlinearConstraints(*solution, tolerance);
    auto pointHashes = env->dualSolver->calculateHashes(*solution);

    int addedCuts = 0;

    for(auto& NCV : constraintValues)
    {
        if(NCV.constraint->properties.convexity > E_Convexity::Convex)
            continue;

        if(std::isnan(NCV.error) || std::isnan(NCV.normalizedValue))
            continue;

        if(env->dualSolver->hasHyperplaneBeenAdded(pointHashes, NCV.constraint->getIndex()))
            continue;

        auto generationPoint = env->dualSolver->getHyperplaneGenerationPoint(*solution, NCV.constraint);

        if(!generationPoint)
            continue;

        auto hyperplane = std::make_shared<ConstraintHyperplane>();
        hyperplane->sourceConstraint = NCV.constraint;
        hyperplane->generatedPoint = *generationPoint;
        hyperplane->isGlobal = true;
        hyperplane->source = E_HyperplaneSource::FeasibilitySubproblem;

        env->dualSolver->addHyperplane(hyperplane);
        addedCuts++;
    }

    env->solutionStatistics.numberOfFeasibilitySubproblemCuts += addedCuts;

    env->output->outputDebug(fmt::format("         Feasibility subproblem: {} violated nonlinear constraints, {} cuts.",
        constraintValues.size(), addedCuts));

    if(!constraintValues.empty() || !env->reformulatedProblem->areQuadraticConstraintsFulfilled(*solution, tolerance))
        return (std::nullopt);

    // The variables of the original problem come first in the reformulated problem
    solution->resize(sourceProblem->properties.numberOfVariables);
    return (solution);
}

void TaskSelectPrimalCandidatesFromNLP::createSupportingHyperplanes(
    const VectorDouble& variableSolution, const VectorDouble& dualSolution, double dualObjectiveValue)
{
    auto objective = env->reformulatedProblem->objectiveFunction;

    // As in the dual strategy, only an objective function that is not quadratic is linearized
    bool isObjectiveNonlinear = objective->properties.classification > E_ObjectiveFunctionClassification::Quadratic;

    if((env->reformulatedProblem->properties.numberOfNonlinearConstraints == 0 && !isObjectiveNonlinear)
        || variableSolution.empty())
        return;

    VectorDouble point = variableSolution;

    // The auxiliary variables get the values of the terms they replace, so that the constraints defining them, e.g.,
    // the epigraph constraint of a nonlinear objective, are active in the point
    if(!usesReformulatedProblem())
    {
        if((int)point.size() < env->reformulatedProblem->properties.numberOfVariables)
            env->reformulatedProblem->augmentAuxiliaryVariableValues(point);

        assert(point.size() == static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables));
    }

    // The root search in ESH and the cutting planes in ECP only use the constraints violated in the point. In a
    // solution of the fixed-integer NLP problem, the constraints that limit it are instead active, and since a
    // convex constraint is linearized in a point on its boundary, the hyperplane supports its feasible set there.
    auto activeTolerance
        = env->settings->getSetting<double>("Primal.FixedInteger.SupportingHyperplanes.ActiveTolerance");
    bool onlyViolated = env->settings->getSetting<bool>("Primal.FixedInteger.SupportingHyperplanes.OnlyViolated");
    bool useNonconvex = env->settings->getSetting<bool>("Primal.FixedInteger.SupportingHyperplanes.Nonconvex");
    int maxHyperplanes
        = std::min(env->settings->getSetting<int>("Primal.FixedInteger.SupportingHyperplanes.MaxPerSolution"),
            env->settings->getSetting<int>("Dual.HyperplaneCuts.MaxPerIteration"));

    auto constraintValues = env->reformulatedProblem->getAllDeviatingNonlinearConstraints(point, -activeTolerance);
    std::sort(constraintValues.begin(), constraintValues.end(), std::greater<NumericConstraintValue>());

    auto pointHashes = env->dualSolver->calculateHashes(point);

    // The dual solution the integer assignment comes from is not available for all candidates, e.g., a given
    // starting point, and the hyperplanes are then kept in the order of the constraint values
    bool hasDualSolution = dualSolution.size() >= point.size();

    // How much a hyperplane cuts away of the dual solution; the dual solution does not contain the auxiliary
    // objective variable of the dual problem, whose value is the objective value of the dual solution
    auto calculateViolation = [&](const HyperplanePtr& hyperplane) -> std::optional<double>
    {
        auto terms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane);

        if(!terms)
            return (std::nullopt);

        double violation = terms->second;

        for(auto& T : terms->first)
            violation
                += T.second * ((size_t)T.first < dualSolution.size() ? dualSolution[T.first] : dualObjectiveValue);

        if(!std::isfinite(violation))
            return (std::nullopt);

        return (violation);
    };

    // The hyperplanes are ranked by how much they cut away of the dual solution, since those that do not cut it away
    // do not change the next dual problem there, and with many active constraints they make it larger
    std::vector<std::pair<double, HyperplanePtr>> hyperplanes;

    for(auto& NCV : constraintValues)
    {
        // A linearization of a nonconvex constraint can cut away feasible solutions, so it is only used when
        // requested, and as the hyperplanes of the dual strategy, it is then not global and can be relaxed later
        bool isConvex = NCV.constraint->properties.convexity <= E_Convexity::Convex;

        if(!isConvex && !useNonconvex)
            continue;

        if(std::isnan(NCV.error) || std::isnan(NCV.normalizedValue))
            continue;

        if(env->dualSolver->hasHyperplaneBeenAdded(pointHashes, NCV.constraint->getIndex()))
            continue;

        auto generationPoint = env->dualSolver->getHyperplaneGenerationPoint(point, NCV.constraint);

        if(!generationPoint)
            continue;

        auto hyperplane = std::make_shared<ConstraintHyperplane>();
        hyperplane->sourceConstraint = NCV.constraint;
        hyperplane->generatedPoint = *generationPoint;
        hyperplane->isGlobal = isConvex;
        hyperplane->source = E_HyperplaneSource::FixedIntegerNLPSolution;

        double violation = 0.0;

        if(hasDualSolution)
        {
            auto hyperplaneViolation = calculateViolation(hyperplane);

            if(!hyperplaneViolation || (onlyViolated && *hyperplaneViolation <= 0.0))
                continue;

            violation = *hyperplaneViolation;
        }

        hyperplanes.emplace_back(violation, hyperplane);
    }

    if(hasDualSolution)
        std::stable_sort(hyperplanes.begin(), hyperplanes.end(),
            [](const auto& first, const auto& second) { return (first.first > second.first); });

    // The objective function is always active in the solution, so its hyperplane goes first
    bool isObjectiveConvex = objective->properties.convexity == E_Convexity::Linear
        || (objective->properties.isMinimize && objective->properties.convexity == E_Convexity::Convex)
        || (objective->properties.isMaximize && objective->properties.convexity == E_Convexity::Concave);

    if(isObjectiveNonlinear && (isObjectiveConvex || useNonconvex))
    {
        if(auto generationPoint = env->dualSolver->getObjectiveHyperplaneGenerationPoint(point))
        {
            auto hyperplane = std::make_shared<ObjectiveHyperplane>();
            hyperplane->generatedPoint = *generationPoint;
            hyperplane->objectiveFunctionValue = objective->calculateValue(*generationPoint);
            hyperplane->isGlobal = isObjectiveConvex;
            hyperplane->source = E_HyperplaneSource::FixedIntegerNLPSolution;

            auto violation = hasDualSolution ? calculateViolation(hyperplane) : std::optional<double>(0.0);

            if(violation && (!onlyViolated || !hasDualSolution || *violation > 0.0))
                hyperplanes.insert(hyperplanes.begin(), { *violation, hyperplane });
        }
    }

    int addedHyperplanes = 0;

    for(auto& HP : hyperplanes)
    {
        if(addedHyperplanes >= maxHyperplanes)
            break;

        env->dualSolver->addHyperplane(HP.second);
        addedHyperplanes++;
    }

    env->output->outputDebug(fmt::format("         Added {} supporting hyperplanes in the fixed NLP solution, {} "
                                         "constraints within the active tolerance, {} candidates.",
        addedHyperplanes, constraintValues.size(), hyperplanes.size()));
}

void TaskSelectPrimalCandidatesFromNLP::createIntegerCut(VectorDouble variableSolution)
{
    // The fixed NLP problem also has the choices in the special ordered sets fixed, but an integer cut can only
    // exclude the combination of the discrete variables, and would then also exclude the other choices in the sets
    if(hasNondiscreteSpecialOrderedSetVariables)
    {
        env->output->outputDebug("         No integer cut: the discrete variables do not determine the choices in the "
                                 "special ordered sets.");
        return;
    }

    bool withinBounds = true;

    assert(variableSolution.size() == env->reformulatedProblem->variableLowerBounds.size());
    assert(variableSolution.size() == env->reformulatedProblem->variableUpperBounds.size());

    // Verify that solution is within bounds: if the difference is small project to the bound, otherwise do not add
    // integer cut
    for(size_t i = 0; i < variableSolution.size(); i++)
    {
        if(variableSolution[i] < env->reformulatedProblem->variableLowerBounds[i])
        {
            if(variableSolution[i] > env->reformulatedProblem->variableLowerBounds[i] - 1e-8)
                variableSolution[i] = env->reformulatedProblem->variableLowerBounds[i];
            else
            {
                withinBounds = false;
                break;
            }
        }

        if(variableSolution[i] > env->reformulatedProblem->variableUpperBounds[i])
        {
            if(variableSolution[i] < env->reformulatedProblem->variableUpperBounds[i] + 1e-8)
                variableSolution[i] = env->reformulatedProblem->variableUpperBounds[i];
            else
            {
                withinBounds = false;
                break;
            }
        }
    }

    if(!withinBounds)
    {
        env->output->outputDebug("         Can not add integer cut since solution is not within variable bounds.");
        return;
    }

    IntegerCut integerCut;
    integerCut.source = E_IntegerCutSource::NLPFixedInteger;
    integerCut.variableValues.reserve(discreteVariableIndexes.size());

    integerCut.variableIndexes = discreteVariableIndexes;

    for(auto& I : discreteVariableIndexes)
        integerCut.variableValues.push_back(static_cast<int>(std::round(variableSolution.at(I))));

    env->dualSolver->addIntegerCut(integerCut);
}

} // namespace SHOT
