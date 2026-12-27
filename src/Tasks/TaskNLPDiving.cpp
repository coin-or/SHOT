/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskNLPDiving.h"

#include "../Output.h"
#include "../PrimalSolver.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include "../NLPSolver/INLPSolver.h"

#ifdef HAS_IPOPT
#include "../NLPSolver/NLPSolverIpoptRelaxed.h"
#endif

#include "../Primal/IntegerAssignmentSolver.h"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace SHOT
{

TaskNLPDiving::TaskNLPDiving(EnvironmentPtr envPtr) : TaskBase(envPtr) { }

TaskNLPDiving::~TaskNLPDiving() = default;

bool TaskNLPDiving::isCallNeeded()
{
    if(!isUsable || env->results->hasPrimalSolution() || env->tasks->isTerminated())
        return (false);

    if(env->solutionStatistics.numberOfNLPDivingCalls >= env->settings->getSetting<int>("Primal.NLPDiving.MaxCalls"))
        return (false);

    if(env->timing->getElapsedTime("Total") >= env->settings->getSetting<double>("Termination.TimeLimit"))
        return (false);

    return (env->solutionStatistics.numberOfProblemsFixedNLP - numberOfFixedNLPsAtLastCall
        >= env->settings->getSetting<int>("Primal.NLPDiving.FixedNLPAttempts"));
}

bool TaskNLPDiving::createDive()
{
    isInitialized = true;

#ifdef HAS_IPOPT
    // The NLP problem is solved with the NLP solver of the fixed-integer NLP problems, which currently has to be Ipopt
    if(static_cast<ES_PrimalNLPSolver>(env->settings->getSetting<int>("Primal.FixedInteger.Solver"))
        != ES_PrimalNLPSolver::Ipopt)
    {
        env->output->outputInfo(" NLP diving not used: it needs Ipopt as Primal.FixedInteger.Solver.");
        return (false);
    }

    assignmentSolver = std::make_shared<IntegerAssignmentSolver>(env);

    if(assignmentSolver->getDiscreteVariableIndexes().empty())
        return (false);

    try
    {
        NLPSolver = std::make_shared<NLPSolverIpoptRelaxed>(env, env->reformulatedProblem);
    }
    catch(const std::exception& e)
    {
        env->output->outputWarning(
            fmt::format(" NLP diving not used: the NLP solver could not be created: {}", e.what()));
        return (false);
    }

    return (assignmentSolver->initialize());
#else
    env->output->outputInfo(" NLP diving not used: it needs Ipopt.");
    return (false);
#endif
}

void TaskNLPDiving::resetBounds()
{
    lowerBounds = env->reformulatedProblem->getVariableLowerBounds();
    upperBounds = env->reformulatedProblem->getVariableUpperBounds();

    for(size_t i = 0; i < lowerBounds.size(); i++)
        setBounds(static_cast<int>(i), lowerBounds[i], upperBounds[i]);
}

void TaskNLPDiving::setBounds(int variableIndex, double lowerBound, double upperBound)
{
    lowerBounds[variableIndex] = lowerBound;
    upperBounds[variableIndex] = upperBound;

    NLPSolver->updateVariableLowerBound(variableIndex, lowerBound);
    NLPSolver->updateVariableUpperBound(variableIndex, upperBound);
}

void TaskNLPDiving::applyRounding(const Rounding& rounding, bool isReversed)
{
    int I = rounding.variableIndex;

    if(!isReversed)
    {
        if(rounding.isUp)
            setBounds(I, rounding.value, upperBounds[I]);
        else
            setBounds(I, lowerBounds[I], rounding.value);
    }
    else
    {
        if(rounding.isUp)
            setBounds(I, lowerBounds[I], rounding.value - 1.0);
        else
            setBounds(I, rounding.value + 1.0, upperBounds[I]);
    }
}

std::vector<TaskNLPDiving::Rounding> TaskNLPDiving::getRoundings(
    const VectorDouble& point, const VectorDouble& MIPPoint)
{
    double integerTolerance = env->settings->getSetting<double>("Primal.Tolerance.Integer");

    std::vector<Rounding> roundings;

    for(auto I : assignmentSolver->getDiscreteVariableIndexes())
    {
        // The NLP solution can be outside the bounds by the tolerance of the NLP solver
        double value = std::clamp(point[I], lowerBounds[I], upperBounds[I]);

        if(std::abs(value - std::round(value)) <= integerTolerance)
            continue;

        double fraction = value - std::floor(value);
        bool isMIPValueAbove = std::round(MIPPoint[I]) > value;

        // Close to the middle between two integers, the NLP solution gives no direction, and the one of the MIP
        // solution is used
        bool isUp = (std::abs(fraction - 0.5) <= 0.1) ? isMIPValueAbove : (fraction > 0.5);

        roundings.push_back({ I, isUp ? std::ceil(value) : std::floor(value), isUp, isUp == isMIPValueAbove,
            isUp ? 1.0 - fraction : fraction });
    }

    // First the variables where the MIP solution is in the same direction, and then those closest to the integer
    std::stable_sort(roundings.begin(), roundings.end(),
        [](const Rounding& first, const Rounding& second)
        {
            if(first.isMIPValueInDirection != second.isMIPValueInDirection)
                return (first.isMIPValueInDirection);

            return (first.distance < second.distance);
        });

    return (roundings);
}

std::optional<VectorDouble> TaskNLPDiving::solveNLPProblem(const VectorDouble& startingPoint, double timeLimit)
{
    VectorInteger indexes(startingPoint.size());

    for(size_t i = 0; i < indexes.size(); i++)
        indexes[i] = static_cast<int>(i);

    NLPSolver->clearStartingPoint();
    NLPSolver->setStartingPoint(indexes, startingPoint);
    NLPSolver->setTimeLimit(timeLimit);

    auto started = std::chrono::steady_clock::now();
    NLPStatus = NLPSolver->solveProblem();
    std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;

    env->solutionStatistics.numberOfNLPDivingNLPs++;
    env->solutionStatistics.NLPDivingNLPTime += elapsed.count();

    if(NLPStatus != E_NLPSolutionStatus::Optimal && NLPStatus != E_NLPSolutionStatus::Feasible)
    {
        env->output->outputDebug(fmt::format("   NLP diving: NLP problem not solved in {:.3f} s, status {}.",
            elapsed.count(), static_cast<int>(NLPStatus)));
        return (std::nullopt);
    }

    auto solution = NLPSolver->getSolution();

    if(solution.size() < startingPoint.size())
        return (std::nullopt);

    solution.resize(startingPoint.size());

    env->output->outputDebug(
        fmt::format("   NLP diving: NLP problem solved in {:.3f} s, objective {:.6g}, fractionality {:.3g}.",
            elapsed.count(), NLPSolver->getObjectiveValue(), assignmentSolver->getFractionality(solution)));

    return (solution);
}

void TaskNLPDiving::run()
{
    if(!isCallNeeded())
        return;

    ScopedTimer primalTimer(env->timing, "PrimalStrategy");
    ScopedTimer divingTimer(env->timing, "PrimalBoundStrategyNLPDiving");

    if(!isInitialized)
        isUsable = createDive();

    if(!isUsable)
        return;

    auto MIPPoint = assignmentSolver->selectStartingPoint();

    if(!MIPPoint)
        return;

    env->solutionStatistics.numberOfNLPDivingCalls++;

    double startTime = env->timing->getElapsedTime("Total");
    double callTimeLimit = env->settings->getSetting<double>("Primal.NLPDiving.TimeLimit");
    double NLPTimeLimit = env->settings->getSetting<double>("Primal.NLPDiving.NLPTimeLimit");
    double batchFraction = env->settings->getSetting<double>("Primal.NLPDiving.BatchFraction");
    int maxNLPs = env->settings->getSetting<int>("Primal.NLPDiving.MaxNLPs");

    auto getTimeLeft = [&]()
    {
        double elapsed = env->timing->getElapsedTime("Total");
        return (std::min(callTimeLimit - (elapsed - startTime),
            env->settings->getSetting<double>("Termination.TimeLimit") - elapsed));
    };

    int numberOfNLPs = 0;
    int numberOfReversals = 0;
    std::string endReason;

    // Returns why no more NLP problems can be solved in this call, or an empty string
    auto getLimitReached = [&]() -> std::string
    {
        if(env->tasks->isTerminated() || getTimeLeft() <= 0.0)
            return ("time limit");

        if(numberOfNLPs >= maxNLPs)
            return ("NLP limit");

        return ("");
    };

    auto solve = [&](const VectorDouble& startingPoint)
    {
        numberOfNLPs++;
        return (solveNLPProblem(startingPoint, std::min(NLPTimeLimit, getTimeLeft())));
    };

    resetBounds();

    double timeLeft = getTimeLeft();

    // The last NLP solution of the dive
    auto point = solve(*MIPPoint);
    bool isIntegral = false;

    if(point)
    {
        hasSolvedRelaxedNLP = true;
    }
    else
    {
        endReason = "relaxed NLP problem not solved";

        // Diving is turned off if the relaxed NLP problem reaches its own time limit, and not the time left of the
        // call, before it has been solved in any call. Otherwise, a later call may still solve it, since its starting
        // point differs between calls
        if(!hasSolvedRelaxedNLP && NLPStatus == E_NLPSolutionStatus::TimeLimit && NLPTimeLimit < timeLeft)
        {
            isUsable = false;
            endReason = "relaxed NLP problem at its time limit and not solved before, not called again";
        }
    }

    while(point)
    {
        auto roundings = getRoundings(*point, *MIPPoint);

        if(roundings.empty())
        {
            isIntegral = true;
            endReason = "integral NLP solution";
            break;
        }

        endReason = getLimitReached();

        if(!endReason.empty())
            break;

        auto batchSize = static_cast<size_t>(std::ceil(batchFraction * static_cast<double>(roundings.size())));
        roundings.resize(std::clamp<size_t>(batchSize, 1, roundings.size()));

        auto previousLowerBounds = lowerBounds;
        auto previousUpperBounds = upperBounds;

        for(auto& R : roundings)
            applyRounding(R, false);

        env->output->outputDebug(fmt::format("   NLP diving: {} discrete variables bounded.", roundings.size()));

        auto nextPoint = solve(*point);

        if(!nextPoint)
        {
            // More bounds do not make an NLP problem that takes too long easier in the time left
            endReason
                = (NLPStatus == E_NLPSolutionStatus::TimeLimit) ? "NLP problem at its time limit" : getLimitReached();

            if(!endReason.empty())
                break;

            // At least one variable of the batch has to be on the other side of its fractional value if the NLP problem
            // is infeasible. This is most likely the last one, so the others get their previous bounds
            for(auto& R : roundings)
                setBounds(R.variableIndex, previousLowerBounds[R.variableIndex], previousUpperBounds[R.variableIndex]);

            applyRounding(roundings.back(), true);

            numberOfReversals++;
            env->solutionStatistics.numberOfNLPDivingReversals++;
            env->output->outputDebug("   NLP diving: last batch reversed.");

            nextPoint = solve(*point);

            if(!nextPoint)
            {
                endReason = "NLP problem not solved after a reversal";
                break;
            }
        }

        point = nextPoint;
    }

    bool isSuccessful = false;

    // A dive that ended early gives the rounded assignment of its last NLP solution
    if(point && !env->tasks->isTerminated() && getTimeLeft() > 0.0)
    {
        auto assignment = assignmentSolver->getAssignment(*point);
        auto candidate = assignmentSolver->createCandidate(assignment, *point, E_PrimalNLPSource::NLPDiving);

        // An integral NLP solution is feasible up to the tolerances, so it is a better starting point than the dual
        // solution that the fixed-integer strategy may have tried the same assignment from
        bool isTested
            = !isIntegral && env->primalSolver->hasFixedNLPCandidateBeenTested(candidate.discreteVariablePointHashes);

        if(isTested || !assignments.insert(assignment).second)
        {
            endReason += ", assignment already tried";
        }
        else if(assignmentSolver->solveFixedNLPProblems(candidate, getTimeLeft()))
        {
            isSuccessful = true;
            endReason += ", primal solution found";
        }
        else
        {
            endReason += ", no primal solution";
        }
    }

    if(isSuccessful)
        env->solutionStatistics.numberOfNLPDivingSuccessfulCalls++;

    numberOfFixedNLPsAtLastCall = env->solutionStatistics.numberOfProblemsFixedNLP;

    env->output->outputInfo(fmt::format(" NLP diving call {}: {} NLP problems and {} reversals in {:.2f} s, {}.",
        env->solutionStatistics.numberOfNLPDivingCalls, numberOfNLPs, numberOfReversals,
        env->timing->getElapsedTime("Total") - startTime, endReason));
}

std::string TaskNLPDiving::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT
