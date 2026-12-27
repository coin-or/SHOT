/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPrimalSearchRINS.h"

#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/ObjectiveFunction.h"
#include "../Model/Problem.h"

#include "../Primal/IntegerAssignmentSolver.h"
#include "../Primal/RINSNeighborhood.h"
#include "../Primal/RINSSubMIP.h"

#include <algorithm>
#include <chrono>

namespace SHOT
{

TaskPrimalSearchRINS::TaskPrimalSearchRINS(EnvironmentPtr envPtr) : TaskBase(envPtr)
{
    callInterval = env->settings->getSetting<int>("Primal.RINS.StallIterations");
    maxFreeShare = 1.0 - env->settings->getSetting<double>("Primal.RINS.MinFixedShare");
}

TaskPrimalSearchRINS::~TaskPrimalSearchRINS() = default;

bool TaskPrimalSearchRINS::isCallNeeded()
{
    if(!isUsable || !env->results->hasPrimalSolution())
        return (false);

    auto currIter = env->results->getCurrentIteration();
    double primalBound = env->results->getPrimalBound();

    if(!lastPrimalBound || primalBound != *lastPrimalBound)
    {
        lastPrimalBound = primalBound;
        iterationOfLastImprovement = currIter->iterationNumber;
    }

    if(!currIter->isMIP() || currIter->solutionPoints.empty())
        return (false);

    // Counted from the last improvement or the last call, whichever is later
    int iterationsSinceChange = currIter->iterationNumber - iterationOfLastImprovement;

    if(iterationOfLastCall)
        iterationsSinceChange = std::min(iterationsSinceChange, currIter->iterationNumber - *iterationOfLastCall);

    if(iterationsSinceChange < callInterval)
        return (false);

    double elapsed = env->timing->getElapsedTime("Total");

    if(elapsed >= env->settings->getSetting<double>("Termination.TimeLimit"))
        return (false);

    return (env->timing->getElapsedTime("PrimalBoundStrategyRINS")
        <= env->settings->getSetting<double>("Primal.RINS.MaxTimeShare") * elapsed);
}

std::optional<VectorDouble> TaskPrimalSearchRINS::getIncumbent()
{
    auto point = env->results->primalSolution;

    if(point.size() != static_cast<size_t>(env->problem->properties.numberOfVariables))
        return (std::nullopt);

    env->reformulatedProblem->augmentAuxiliaryVariableValues(point);

    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);

    if(point.size() < numberOfVariables)
        return (std::nullopt);

    point.resize(numberOfVariables);

    return (point);
}

std::vector<VectorDouble> TaskPrimalSearchRINS::getRecentAssignments()
{
    std::vector<VectorDouble> recentAssignments;

    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);
    auto numberOfIterations = static_cast<size_t>(env->settings->getSetting<int>("Primal.RINS.Iterations"));
    auto& iterations = env->results->iterations;

    for(size_t i = iterations.size() > numberOfIterations ? iterations.size() - numberOfIterations : 0;
        i < iterations.size(); i++)
    {
        // LP iterations have no assignments
        if(!iterations[i]->isMIP())
            continue;

        for(auto& SOLPT : iterations[i]->solutionPoints)
        {
            if(SOLPT.point.size() >= numberOfVariables)
                recentAssignments.push_back(assignmentSolver->getAssignment(SOLPT.point));
        }
    }

    return (recentAssignments);
}

void TaskPrimalSearchRINS::run()
{
    if(!isCallNeeded())
        return;

    ScopedTimer primalTimer(env->timing, "PrimalStrategy");
    ScopedTimer RINSTimer(env->timing, "PrimalBoundStrategyRINS");

    if(!isInitialized)
    {
        isInitialized = true;
        assignmentSolver = std::make_shared<IntegerAssignmentSolver>(env);
        numberOfDiscreteVariables = assignmentSolver->getDiscreteVariableIndexes().size();
        isUsable = numberOfDiscreteVariables > 0 && assignmentSolver->initialize();

        if(!isUsable)
            return;
    }

    auto incumbent = getIncumbent();

    if(!incumbent)
        return;

    // Free are the variables that differ from the incumbent in a recent MIP solution, at most maxFreeShare of them
    auto incumbentAssignment = assignmentSolver->getAssignment(*incumbent);
    auto recentAssignments = getRecentAssignments();

    auto maxFree = std::max(
        static_cast<size_t>(1), static_cast<size_t>(maxFreeShare * static_cast<double>(numberOfDiscreteVariables)));
    auto freeVariables = selectRINSFreeVariables(incumbentAssignment, recentAssignments, maxFree);

    if(freeVariables.empty() || (incumbentAssignment == lastIncumbentAssignment && freeVariables == lastFreeVariables))
        return;

    lastIncumbentAssignment = incumbentAssignment;
    lastFreeVariables = freeVariables;

    auto currIter = env->results->getCurrentIteration();
    iterationOfLastCall = currIter->iterationNumber;

    auto& statistics = env->solutionStatistics;
    statistics.numberOfRINSCalls++;

    double freeShare = static_cast<double>(freeVariables.size()) / static_cast<double>(numberOfDiscreteVariables);
    statistics.RINSMeanFreeVariableShare
        += (freeShare - statistics.RINSMeanFreeVariableShare) / statistics.numberOfRINSCalls;

    auto started = std::chrono::steady_clock::now();
    double startTime = env->timing->getElapsedTime("Total");
    double callTimeLimit = env->settings->getSetting<double>("Primal.RINS.TimeLimit");

    auto getTimeLeft = [&]()
    {
        double elapsed = env->timing->getElapsedTime("Total");
        return (std::min(callTimeLimit - (elapsed - startTime),
            env->settings->getSetting<double>("Termination.TimeLimit") - elapsed));
    };

    double primalBoundBefore = env->results->getPrimalBound();
    std::string endReason;
    size_t numberOfAssignments = 0;

    // The assignments in the neighborhood that the fixed-integer NLP problems were already solved for
    std::set<VectorDouble> excludedAssignments;
    excludedAssignments.insert(incumbentAssignment);

    for(auto& A : recentAssignments)
    {
        if(isInRINSNeighborhood(A, incumbentAssignment, freeVariables))
            excludedAssignments.insert(A);
    }

    for(auto& A : assignments)
    {
        if(isInRINSNeighborhood(A, incumbentAssignment, freeVariables))
            excludedAssignments.insert(A);
    }

    RINSSubMIP subMIP(env, assignmentSolver);

    if(!subMIP.create())
    {
        // It would fail again in the next call
        isUsable = false;
        endReason = "no sub-MIP problem, not called again";
    }
    else
    {
        subMIP.restrict(incumbentAssignment, freeVariables);

        int numberOfCuts = 0;

        for(auto& A : excludedAssignments)
        {
            if(subMIP.exclude(A))
                numberOfCuts++;
        }

        env->output->outputDebug(
            fmt::format("   RINS: {} discrete variables free, {} of {} excluded assignments cut off.",
                freeVariables.size(), numberOfCuts, excludedAssignments.size()));

        // Solved again with the new assignments excluded, since a MIP solver may give only one solution
        auto maxAssignments = static_cast<size_t>(env->settings->getSetting<int>("Primal.RINS.MaxAssignments"));
        double MIPTimeLimit = env->settings->getSetting<double>("Primal.RINS.MIPTimeLimit");
        double MIPTimeBefore = statistics.RINSSubMIPTime;

        while(numberOfAssignments < maxAssignments)
        {
            double MIPTimeLeft = std::min(MIPTimeLimit - (statistics.RINSSubMIPTime - MIPTimeBefore), getTimeLeft());

            if(env->tasks->isTerminated() || MIPTimeLeft <= 0.0)
                break;

            auto solutions = subMIP.solve(excludedAssignments, maxAssignments - numberOfAssignments, MIPTimeLeft);

            if(solutions.empty())
            {
                endReason = fmt::format("no new assignment, sub-MIP status {}", static_cast<int>(subMIP.getStatus()));

                // A smaller neighborhood in the next call
                if(numberOfAssignments == 0 && subMIP.getStatus() == E_ProblemSolutionStatus::TimeLimit)
                    maxFreeShare /= 2.0;

                break;
            }

            for(auto& S : solutions)
            {
                if(env->tasks->isTerminated() || getTimeLeft() <= 0.0)
                    break;

                assignments.insert(S.assignment);
                excludedAssignments.insert(S.assignment);
                subMIP.exclude(S.assignment);
                numberOfAssignments++;
                statistics.numberOfRINSAssignments++;

                assignmentSolver->solveFixedNLPProblems(
                    assignmentSolver->createCandidate(S.assignment, S.point, E_PrimalNLPSource::RINS), getTimeLeft());
            }

            // The next call has the new incumbent
            if(env->results->getPrimalBound() != primalBoundBefore || getTimeLeft() <= 0.0)
                break;
        }
    }

    double primalBound = env->results->getPrimalBound();
    bool isImproved = env->problem->objectiveFunction->properties.isMinimize ? primalBound < primalBoundBefore
                                                                             : primalBound > primalBoundBefore;

    if(isImproved)
    {
        statistics.numberOfRINSSuccessfulCalls++;
        callInterval = env->settings->getSetting<int>("Primal.RINS.StallIterations");
        endReason = "primal bound improved";
    }
    else
    {
        callInterval *= 2;

        if(endReason.empty())
            endReason = "no improvement";
    }

    std::chrono::duration<double> callTime = std::chrono::steady_clock::now() - started;

    env->output->outputInfo(
        fmt::format(" RINS call {}: {} of {} discrete variables free, {} assignments in {:.2f} s, {}.",
            statistics.numberOfRINSCalls, freeVariables.size(), numberOfDiscreteVariables, numberOfAssignments,
            callTime.count(), endReason));
}

std::string TaskPrimalSearchRINS::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT
