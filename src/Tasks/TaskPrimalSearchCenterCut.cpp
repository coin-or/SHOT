/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPrimalSearchCenterCut.h"

#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include "../Primal/CenterCutMIP.h"
#include "../Primal/IntegerAssignmentSolver.h"

#include <algorithm>
#include <chrono>

namespace SHOT
{

TaskPrimalSearchCenterCut::TaskPrimalSearchCenterCut(EnvironmentPtr envPtr) : TaskBase(envPtr) { }

TaskPrimalSearchCenterCut::~TaskPrimalSearchCenterCut() = default;

bool TaskPrimalSearchCenterCut::isCallNeeded()
{
    if(!isUsable || env->results->hasPrimalSolution())
        return (false);

    if(env->solutionStatistics.numberOfCenterCutCalls >= env->settings->getSetting<int>("Primal.CenterCut.MaxCalls"))
        return (false);

    if(!env->results->getCurrentIteration()->isMIP())
        return (false);

    if(env->timing->getElapsedTime("Total") >= env->settings->getSetting<double>("Termination.TimeLimit"))
        return (false);

    return (env->solutionStatistics.numberOfProblemsFixedNLP - numberOfFixedNLPsAtLastCall
        >= env->settings->getSetting<int>("Primal.CenterCut.FixedNLPAttempts"));
}

int TaskPrimalSearchCenterCut::excludeDualAssignments()
{
    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);
    auto& iterations = env->results->iterations;
    int numberOfExcluded = 0;

    for(auto& point : dualSolutionPoints)
    {
        auto assignment = assignmentSolver->getAssignment(point);

        if(assignments.insert(assignment).second && centerCutMIP->exclude(assignment))
            numberOfExcluded++;
    }

    dualSolutionPoints.clear();

    for(; numberOfExcludedIterations < iterations.size(); numberOfExcludedIterations++)
    {
        // LP iterations have no assignments
        if(!iterations[numberOfExcludedIterations]->isMIP())
            continue;

        for(auto& SOLPT : iterations[numberOfExcludedIterations]->solutionPoints)
        {
            if(SOLPT.point.size() < numberOfVariables)
                continue;

            auto assignment = assignmentSolver->getAssignment(SOLPT.point);

            if(assignments.insert(assignment).second && centerCutMIP->exclude(assignment))
                numberOfExcluded++;
        }
    }

    return (numberOfExcluded);
}

void TaskPrimalSearchCenterCut::run(const std::vector<SolutionPoint>& dualSolutions)
{
    // Without a primal solution, as other points are not needed
    if(!isUsable || env->results->hasPrimalSolution())
        return;

    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);

    for(auto& SOLPT : dualSolutions)
    {
        if(SOLPT.point.size() >= numberOfVariables)
            dualSolutionPoints.push_back(SOLPT.point);
    }

    run();
}

void TaskPrimalSearchCenterCut::run()
{
    if(!isCallNeeded())
        return;

    ScopedTimer primalTimer(env->timing, "PrimalStrategy");
    ScopedTimer centerCutTimer(env->timing, "PrimalBoundStrategyCenterCut");

    if(!isInitialized)
    {
        isInitialized = true;
        assignmentSolver = std::make_shared<IntegerAssignmentSolver>(env);

        isUsable = !assignmentSolver->getDiscreteVariableIndexes().empty() && assignmentSolver->initialize();

        if(isUsable)
        {
            centerCutMIP = std::make_shared<CenterCutMIP>(env, assignmentSolver);
            isUsable = centerCutMIP->create();
        }

        if(!isUsable)
        {
            env->output->outputInfo(" Center-cut heuristic not used: its MIP problem could not be created.");
            return;
        }
    }

    // Without cuts, the radius would only be limited by its bound
    int numberOfNewCuts = centerCutMIP->addCuts();

    if(centerCutMIP->getNumberOfCuts() == 0)
        return;

    auto& statistics = env->solutionStatistics;
    statistics.numberOfCenterCutCalls++;
    statistics.numberOfCenterCutCuts = centerCutMIP->getNumberOfCuts();

    // The assignments of the dual problem are those that the fixed-integer strategy tries
    int numberOfExcluded = excludeDualAssignments();

    auto started = std::chrono::steady_clock::now();
    double startTime = env->timing->getElapsedTime("Total");
    double callTimeLimit = env->settings->getSetting<double>("Primal.CenterCut.TimeLimit");

    auto getTimeLeft = [&]()
    {
        double elapsed = env->timing->getElapsedTime("Total");
        return (std::min(callTimeLimit - (elapsed - startTime),
            env->settings->getSetting<double>("Termination.TimeLimit") - elapsed));
    };

    std::string endReason;
    double radius = 0.0;
    double MIPTimeLimit = env->settings->getSetting<double>("Primal.CenterCut.MIPTimeLimit");
    double minRadius = env->settings->getSetting<double>("Primal.CenterCut.MinRadius");

    std::string targetDescription;

    auto solution = centerCutMIP->solve(std::min(MIPTimeLimit, getTimeLeft()));

    // With a target between the objective value of the center and the dual bound, the center has a better objective
    // value, if the problem has one with the target. Its assignment is tried first, then that of the center without the
    // target.
    std::vector<CenterCutMIP::Solution> centers;

    if(solution && solution->radius >= minRadius && centerCutMIP->setObjectiveTarget(solution->objectiveValue))
    {
        targetDescription = fmt::format(", objective target {:.6g}", centerCutMIP->getObjectiveTarget());

        std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;
        double timeLimit = std::min(MIPTimeLimit - elapsed.count(), getTimeLeft());

        auto targetSolution
            = (timeLimit > 0.0 && !env->tasks->isTerminated()) ? centerCutMIP->solve(timeLimit) : std::nullopt;
        centerCutMIP->relaxObjectiveTarget();

        if(targetSolution && targetSolution->radius >= minRadius
            && targetSolution->objectiveValue < solution->objectiveValue)
        {
            centers.push_back(*targetSolution);
            statistics.numberOfCenterCutTargetCenters++;
        }
        else
        {
            targetDescription += " (no center)";
        }
    }

    if(!solution)
    {
        endReason = fmt::format("no MIP solution, status {}", static_cast<int>(centerCutMIP->getStatus()));
    }
    else if(solution->radius < minRadius)
    {
        radius = solution->radius;

        // Without the objective target, which is only used for a center. The cuts and excluded assignments only make
        // the largest radius smaller, so later calls would not find a center either.
        if(centerCutMIP->getStatus() == E_ProblemSolutionStatus::Optimal)
        {
            isUsable = false;
            endReason = "no center, heuristic stopped";
        }
        else
        {
            endReason = "no center found";
        }
    }
    else
    {
        centers.push_back(*solution);
        radius = centers.front().radius;
        endReason = "assignments already tried";

        for(size_t i = 0; i < centers.size(); i++)
        {
            auto& center = centers[i];

            // Possible if the integer cut could not be created, or for the same assignment with and without the target
            if(!assignments.insert(center.assignment).second)
                continue;

            double timeLeft = getTimeLeft();

            if(env->tasks->isTerminated() || timeLeft <= 0.0)
                break;

            centerCutMIP->exclude(center.assignment);
            statistics.numberOfCenterCutAssignments++;
            endReason = "no primal solution";

            if(assignmentSolver->solveFixedNLPProblems(
                   assignmentSolver->createCandidate(center.assignment, center.point, E_PrimalNLPSource::CenterCut),
                   timeLeft))
            {
                bool isTargetCenter = centers.size() > 1 && i == 0;
                statistics.numberOfCenterCutSuccessfulCalls++;

                if(isTargetCenter)
                    statistics.numberOfCenterCutTargetSuccessfulCalls++;

                endReason = isTargetCenter ? "primal solution found with the target" : "primal solution found";
                break;
            }
        }
    }

    numberOfFixedNLPsAtLastCall = statistics.numberOfProblemsFixedNLP;

    std::chrono::duration<double> callTime = std::chrono::steady_clock::now() - started;

    env->output->outputInfo(
        fmt::format(" Center-cut call {}: {} cuts ({} new), {} assignments excluded{}, radius {:.4g} in {:.2f} s, {}.",
            statistics.numberOfCenterCutCalls, centerCutMIP->getNumberOfCuts(), numberOfNewCuts, numberOfExcluded,
            targetDescription, radius, callTime.count(), endReason));
}

std::string TaskPrimalSearchCenterCut::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT
