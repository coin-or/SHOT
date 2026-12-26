/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskFeasibilityPump.h"

#include "TaskCreateMIPProblem.h"
#include "TaskSelectPrimalCandidatesFromNLP.h"

#include "../DualSolver.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../PrimalSolver.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverCapabilities.h"
#include "../MIPSolver/MIPSolverFactory.h"

#include "../Model/ObjectiveFunction.h"
#include "../Model/Problem.h"

#include "../NLPSolver/INLPSolver.h"

#ifdef HAS_IPOPT
#include "../NLPSolver/NLPSolverIpoptRelaxed.h"
#endif

#include <algorithm>
#include <chrono>
#include <cmath>

namespace SHOT
{

TaskFeasibilityPump::TaskFeasibilityPump(EnvironmentPtr envPtr) : TaskBase(envPtr), randomGenerator(1) { }

TaskFeasibilityPump::~TaskFeasibilityPump() = default;

bool TaskFeasibilityPump::isCallNeeded()
{
    if(!isUsable || env->results->hasPrimalSolution())
        return (false);

    if(env->solutionStatistics.numberOfFeasibilityPumpCalls
        >= env->settings->getSetting<int>("Primal.FeasibilityPump.MaxCalls"))
        return (false);

    if(env->timing->getElapsedTime("Total") >= env->settings->getSetting<double>("Termination.TimeLimit"))
        return (false);

    return (env->solutionStatistics.numberOfProblemsFixedNLP - numberOfFixedNLPsAtLastCall
        >= env->settings->getSetting<int>("Primal.FeasibilityPump.FixedNLPAttempts"));
}

bool TaskFeasibilityPump::createPump()
{
    isInitialized = true;

#ifdef HAS_IPOPT
    // The NLP problem is solved with the NLP solver of the fixed-integer NLP problems, which currently has to be Ipopt
    if(static_cast<ES_PrimalNLPSolver>(env->settings->getSetting<int>("Primal.FixedInteger.Solver"))
        != ES_PrimalNLPSolver::Ipopt)
    {
        env->output->outputInfo(" Feasibility pump not used: it needs Ipopt as Primal.FixedInteger.Solver.");
        return (false);
    }

    for(auto& V : env->reformulatedProblem->allVariables)
    {
        if(V->properties.type == E_VariableType::Binary)
        {
            discreteVariableIndexes.push_back(V->getIndex());
        }
        else if(V->properties.type == E_VariableType::Integer)
        {
            discreteVariableIndexes.push_back(V->getIndex());
            areAllDiscreteVariablesBinary = false;
        }
    }

    if(discreteVariableIndexes.empty())
        return (false);

    // The objective function sum (x_i - a_i)^2 = sum x_i^2 - 2 a_i x_i + a_i^2 over the discrete variables, where a is
    // the assignment. Only the linear terms and the constant change with it, so the Hessian keeps its structure
    NLPProblem = env->reformulatedProblem->createCopy(env, true, false, false);
    distanceObjective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

    for(auto I : discreteVariableIndexes)
    {
        auto variable = NLPProblem->getVariable(I);
        distanceObjective->add(std::make_shared<QuadraticTerm>(1.0, variable, variable));

        auto term = std::make_shared<LinearTerm>(0.0, variable);
        distanceObjective->add(term);
        distanceTerms.push_back(term);
    }

    NLPProblem->add(distanceObjective);
    NLPProblem->updateProperties();

    try
    {
        NLPSolver = std::make_shared<NLPSolverIpoptRelaxed>(env, NLPProblem);
    }
    catch(const std::exception& e)
    {
        env->output->outputWarning(
            fmt::format(" Feasibility pump not used: the NLP solver could not be created: {}", e.what()));
        return (false);
    }

    auto NLPProblemSource
        = static_cast<ES_PrimalNLPProblemSource>(env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"));

    if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
        || NLPProblemSource == ES_PrimalNLPProblemSource::ReformulatedProblem)
        fixedNLPTasks.push_back(std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, true));

    if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
        || NLPProblemSource == ES_PrimalNLPProblemSource::OriginalProblem)
        fixedNLPTasks.push_back(std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, false));

    fixedNLPTasks.erase(
        std::remove_if(fixedNLPTasks.begin(), fixedNLPTasks.end(), [](auto& T) { return (!T->hasNLPSolver()); }),
        fixedNLPTasks.end());

    return (!fixedNLPTasks.empty());
#else
    env->output->outputInfo(" Feasibility pump not used: it needs Ipopt.");
    return (false);
#endif
}

bool TaskFeasibilityPump::createMIPProblem()
{
    // The objective function is replaced in each round. A copy of the problem without it is used, since a quadratic
    // objective function cannot be replaced with a linear one in the MIP solver
    auto problem = env->reformulatedProblem->createCopy(env, false, false, false);
    problem->add(std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize));
    problem->updateProperties();

    MIPSolver = createMIPSolver(env, env->results->usedMIPSolver);

    if(!MIPSolver || !MIPSolver->initializeProblem())
    {
        MIPSolver = nullptr;
        return (false);
    }

    try
    {
        auto capabilities = getMIPSolverCapabilities(env->results->usedMIPSolver);
        TaskCreateMIPProblem(env, MIPSolver, problem, capabilities.value()).run();
    }
    catch(const std::exception& e)
    {
        env->output->outputDebug(fmt::format("  Feasibility pump: the MIP problem could not be created: {}", e.what()));
        MIPSolver = nullptr;
        return (false);
    }

    // Only the cuts that are valid for the whole problem, e.g., not those of nonconvex constraints
    int numberOfCuts = 0;

    for(auto& HP : env->dualSolver->generatedHyperplanes)
    {
        if(HP->sourceHyperplane->isGlobal && MIPSolver->createHyperplane(HP->sourceHyperplane))
            numberOfCuts++;
    }

    // The integer cuts exclude assignments that the fixed-integer NLP problems have been solved for
    int numberOfIntegerCuts = 0;

    for(auto IC : env->dualSolver->generatedIntegerCuts)
    {
        if(MIPSolver->createIntegerCut(IC))
            numberOfIntegerCuts++;
    }

    MIPSolver->setSolutionLimit(2100000000);

    env->output->outputDebug(
        fmt::format("  Feasibility pump: MIP problem created with {} of {} cuts and {} integer cuts.", numberOfCuts,
            env->dualSolver->generatedHyperplanes.size(), numberOfIntegerCuts));

    return (true);
}

std::optional<VectorDouble> TaskFeasibilityPump::selectStartingPoint()
{
    auto& solutions = env->results->getCurrentIteration()->solutionPoints;
    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);

    std::optional<size_t> best;

    for(size_t i = 0; i < solutions.size(); i++)
    {
        if(solutions[i].point.size() < numberOfVariables)
            continue;

        if(!best || solutions[i].maxDeviation.value < solutions[*best].maxDeviation.value)
            best = i;
    }

    if(!best)
        return (std::nullopt);

    auto& point = solutions[*best].point;
    return (VectorDouble(point.begin(), point.begin() + static_cast<long>(numberOfVariables)));
}

VectorDouble TaskFeasibilityPump::getAssignment(const VectorDouble& point)
{
    VectorDouble assignment;
    assignment.reserve(discreteVariableIndexes.size());

    for(auto I : discreteVariableIndexes)
        assignment.push_back(std::round(point[I]));

    return (assignment);
}

double TaskFeasibilityPump::getFractionality(const VectorDouble& point)
{
    double fractionality = 0.0;

    for(auto I : discreteVariableIndexes)
        fractionality = std::max(fractionality, std::abs(point[I] - std::round(point[I])));

    return (fractionality);
}

double TaskFeasibilityPump::getSquaredDistance(const VectorDouble& point, const VectorDouble& assignment)
{
    double distance = 0.0;

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
        distance += std::pow(point[discreteVariableIndexes[k]] - assignment[k], 2);

    return (distance);
}

bool TaskFeasibilityPump::perturbAssignment(const VectorDouble& point, VectorDouble& assignment)
{
    // As the restart of the feasibility pump for MILP problems: a binary variable is flipped if its distance to the
    // point plus max(r, 0), with r uniform in [-0.3, 0.7], is more than one half. The uniform value is computed from
    // the generator directly, since the distributions of the standard library differ between implementations
    int numberOfFlips = 0;

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
    {
        auto variable = env->reformulatedProblem->getVariable(discreteVariableIndexes[k]);
        double randomShift = static_cast<double>(randomGenerator()) / 4294967296.0 - 0.3;

        if(variable->properties.type != E_VariableType::Binary)
            continue;

        if(std::abs(point[discreteVariableIndexes[k]] - assignment[k]) + std::max(randomShift, 0.0) > 0.5)
        {
            assignment[k] = 1.0 - assignment[k];
            numberOfFlips++;
        }
    }

    env->output->outputDebug(fmt::format("   Feasibility pump: stalled, {} binary variables flipped.", numberOfFlips));

    return (numberOfFlips > 0);
}

std::optional<VectorDouble> TaskFeasibilityPump::solveNLPProblem(
    const VectorDouble& assignment, const VectorDouble& startingPoint, double timeLimit)
{
    double constant = 0.0;

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
    {
        distanceTerms[k]->coefficient = -2.0 * assignment[k];
        constant += assignment[k] * assignment[k];
    }

    distanceObjective->constant = constant;

    VectorInteger indexes(startingPoint.size());

    for(size_t i = 0; i < indexes.size(); i++)
        indexes[i] = static_cast<int>(i);

    NLPSolver->clearStartingPoint();
    NLPSolver->setStartingPoint(indexes, startingPoint);
    NLPSolver->setTimeLimit(timeLimit);

    auto started = std::chrono::steady_clock::now();
    auto status = NLPSolver->solveProblem();
    std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;
    NLPStatus = status;

    env->solutionStatistics.numberOfFeasibilityPumpNLPs++;
    env->solutionStatistics.feasibilityPumpNLPTime += elapsed.count();

    if(status != E_NLPSolutionStatus::Optimal && status != E_NLPSolutionStatus::Feasible)
    {
        env->output->outputDebug(
            fmt::format("   Feasibility pump: NLP problem not solved, status {}.", static_cast<int>(status)));
        return (std::nullopt);
    }

    auto solution = NLPSolver->getSolution();

    if(solution.size() < startingPoint.size())
        return (std::nullopt);

    solution.resize(startingPoint.size());

    env->output->outputDebug(fmt::format(
        "   Feasibility pump: NLP problem solved in {:.3f} s, squared distance {:.6g}, fractionality {:.3g}.",
        elapsed.count(), NLPSolver->getObjectiveValue(), getFractionality(solution)));

    return (solution);
}

std::optional<VectorDouble> TaskFeasibilityPump::solveMIPProblem(const VectorDouble& point, double timeLimit)
{
    // The L1 distance to the point: for a binary variable |y - x| = x + (1 - 2x) y, and for an integer variable whose
    // closest value to x is at a bound, y - x or x - y. An integer variable between its bounds has no term
    std::vector<PairIndexValue> terms;
    double constant = 0.0;

    for(auto I : discreteVariableIndexes)
    {
        auto variable = env->reformulatedProblem->getVariable(I);
        double value = point[I];

        if(variable->properties.type == E_VariableType::Binary)
        {
            terms.emplace_back(I, 1.0 - 2.0 * value);
            constant += value;
        }
        else if(std::round(value) <= variable->lowerBound)
        {
            terms.emplace_back(I, 1.0);
            constant -= value;
        }
        else if(std::round(value) >= variable->upperBound)
        {
            terms.emplace_back(I, -1.0);
            constant += value;
        }
    }

    if(!MIPSolver->replaceLinearObjective(terms, true, constant))
        return (std::nullopt);

    MIPSolver->setTimeLimit(timeLimit);

    // The MIP solver may modify an infeasible problem and mark this in the current iteration, which belongs to the
    // dual problem, so the flag is restored afterwards
    auto currIter = env->results->getCurrentIteration();
    bool isDualProblemRepaired = currIter->hasInfeasibilityRepairBeenPerformed;
    currIter->hasInfeasibilityRepairBeenPerformed = false;

    auto started = std::chrono::steady_clock::now();
    auto status = MIPSolver->solveProblem();
    std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;

    bool isRepaired = currIter->hasInfeasibilityRepairBeenPerformed;
    currIter->hasInfeasibilityRepairBeenPerformed = isDualProblemRepaired;

    env->solutionStatistics.numberOfFeasibilityPumpMIPs++;
    env->solutionStatistics.feasibilityPumpMIPTime += elapsed.count();

    if(isRepaired || MIPSolver->getNumberOfSolutions() <= 0)
    {
        env->output->outputDebug(
            fmt::format("   Feasibility pump: MIP problem gave no solution, status {}.", static_cast<int>(status)));
        return (std::nullopt);
    }

    auto solution = MIPSolver->getVariableSolution(0);

    if(solution.size() < point.size())
        return (std::nullopt);

    solution.resize(point.size());

    env->output->outputDebug(
        fmt::format("   Feasibility pump: MIP problem solved in {:.3f} s, status {}, distance {:.6g}.", elapsed.count(),
            static_cast<int>(status), MIPSolver->getObjectiveValue()));

    return (solution);
}

bool TaskFeasibilityPump::excludeAssignment(const VectorDouble& assignment)
{
    IntegerCut cut;
    cut.variableIndexes = discreteVariableIndexes;
    cut.areAllVariablesBinary = areAllDiscreteVariablesBinary;

    for(auto value : assignment)
        cut.variableValues.push_back(static_cast<int>(value));

    return (MIPSolver->createIntegerCut(cut));
}

bool TaskFeasibilityPump::solveFixedNLPProblems(
    const VectorDouble& assignment, const VectorDouble& point, double timeLimit)
{
    VectorDouble candidatePoint(point);

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
        candidatePoint[discreteVariableIndexes[k]] = assignment[k];

    auto candidate = env->primalSolver->createFixedNLPCandidate(candidatePoint, E_PrimalNLPSource::FeasibilityPump, NAN,
        env->results->getCurrentIteration()->iterationNumber, PairIndexValue(-1, 0.0));

    double startTime = env->timing->getElapsedTime("Total");

    for(auto& T : fixedNLPTasks)
    {
        double timeLeft = timeLimit - (env->timing->getElapsedTime("Total") - startTime);

        if(timeLeft <= 0.0 || env->tasks->isTerminated())
            break;

        T->solveFixedNLPCandidates(
            { candidate }, std::min(timeLeft, env->settings->getSetting<double>("Primal.FixedInteger.TimeLimit")));

        if(env->results->hasPrimalSolution())
            return (true);
    }

    return (false);
}

void TaskFeasibilityPump::run()
{
    if(!isCallNeeded())
        return;

    ScopedTimer primalTimer(env->timing, "PrimalStrategy");
    ScopedTimer pumpTimer(env->timing, "PrimalBoundStrategyFeasibilityPump");

    if(!isInitialized)
        isUsable = createPump();

    if(!isUsable)
        return;

    auto startingPoint = selectStartingPoint();

    if(!startingPoint)
        return;

    env->solutionStatistics.numberOfFeasibilityPumpCalls++;

    double startTime = env->timing->getElapsedTime("Total");
    double callTimeLimit = env->settings->getSetting<double>("Primal.FeasibilityPump.TimeLimit");

    auto getTimeLeft = [&]()
    {
        double elapsed = env->timing->getElapsedTime("Total");
        return (std::min(callTimeLimit - (elapsed - startTime),
            env->settings->getSetting<double>("Termination.TimeLimit") - elapsed));
    };

    std::string endReason = "round limit";
    int rounds = 0;
    int perturbations = 0;
    bool isSuccessful = false;

    if(!createMIPProblem())
    {
        endReason = "no MIP problem";
    }
    else
    {
        VectorDouble point = *startingPoint;
        VectorDouble assignment = getAssignment(point);

        // The fixed-integer NLP problems have been solved for the starting assignment
        assignments.clear();
        assignments.insert(assignment);

        int maxRounds = env->settings->getSetting<int>("Primal.FeasibilityPump.MaxRounds");
        int maxPerturbations = env->settings->getSetting<int>("Primal.FeasibilityPump.MaxPerturbations");
        int stallRounds = env->settings->getSetting<int>("Primal.FeasibilityPump.StallRounds");
        double MIPTimeLimit = env->settings->getSetting<double>("Primal.FeasibilityPump.MIPTimeLimit");
        double NLPTimeLimit = env->settings->getSetting<double>("Primal.FeasibilityPump.NLPTimeLimit");

        // The smallest squared distance of an NLP solution to its assignment since the start or the last
        // perturbation, and the rounds since it fell by 1 %. The absolute term makes a distance that is already
        // close to zero no progress, e.g., when the NLP solution returns to an integral point that has been tried
        double smallestDistance = SHOT_DBL_MAX;
        int roundsWithoutProgress = 0;

        for(rounds = 0; rounds < maxRounds;)
        {
            if(env->tasks->isTerminated() || getTimeLeft() <= 0.0)
            {
                endReason = "time limit";
                break;
            }

            rounds++;
            env->solutionStatistics.numberOfFeasibilityPumpRounds++;

            double timeLeft = getTimeLeft();
            auto NLPPoint = solveNLPProblem(assignment, point, std::min(NLPTimeLimit, timeLeft));

            if(!NLPPoint)
            {
                endReason = "NLP problem not solved";

                // A first NLP problem that reaches its own time limit, and not the time left of the call, turns the
                // feasibility pump off. The target and the starting point differ between calls, so a later call may
                // still solve its first NLP problem within the limit
                if(rounds == 1 && NLPStatus == E_NLPSolutionStatus::TimeLimit && NLPTimeLimit < timeLeft)
                {
                    isUsable = false;
                    endReason = "first NLP problem at its time limit, not called again";
                }

                break;
            }

            point = *NLPPoint;

            double distance = getSquaredDistance(point, assignment);

            if(distance < 0.99 * smallestDistance - 1e-9)
            {
                smallestDistance = distance;
                roundsWithoutProgress = 0;
            }
            else
            {
                roundsWithoutProgress++;
            }

            // After a stall, the next NLP problem has the perturbed assignment, which is not tried itself
            if(stallRounds > 0 && roundsWithoutProgress >= stallRounds)
            {
                if(perturbations >= maxPerturbations || !perturbAssignment(point, assignment))
                {
                    endReason = "stall";
                    break;
                }

                perturbations++;
                env->solutionStatistics.numberOfFeasibilityPumpPerturbations++;
                smallestDistance = SHOT_DBL_MAX;
                roundsWithoutProgress = 0;
                continue;
            }

            // An integral NLP solution is a new assignment itself
            auto nextAssignment = getAssignment(point);

            if(getFractionality(point) > env->settings->getSetting<double>("Primal.Tolerance.Integer")
                || assignments.count(nextAssignment) > 0)
            {
                auto MIPPoint = solveMIPProblem(point, std::min(MIPTimeLimit, getTimeLeft()));

                if(!MIPPoint)
                {
                    endReason = "MIP problem not solved";
                    break;
                }

                nextAssignment = getAssignment(*MIPPoint);

                // A repeated assignment is excluded once, and the MIP problem solved again
                if(assignments.count(nextAssignment) > 0)
                {
                    if(!excludeAssignment(nextAssignment))
                    {
                        endReason = "cycle";
                        break;
                    }

                    MIPPoint = solveMIPProblem(point, std::min(MIPTimeLimit, getTimeLeft()));

                    if(!MIPPoint)
                    {
                        endReason = "MIP problem not solved";
                        break;
                    }

                    nextAssignment = getAssignment(*MIPPoint);

                    if(assignments.count(nextAssignment) > 0)
                    {
                        endReason = "cycle";
                        break;
                    }
                }
            }

            assignments.insert(nextAssignment);
            assignment = nextAssignment;

            if(solveFixedNLPProblems(assignment, point, getTimeLeft()))
            {
                isSuccessful = true;
                endReason = "primal solution found";
                break;
            }
        }
    }

    if(isSuccessful)
        env->solutionStatistics.numberOfFeasibilityPumpSuccessfulCalls++;

    // The MIP problem is created again in the next call, with the cuts added until then
    MIPSolver = nullptr;
    numberOfFixedNLPsAtLastCall = env->solutionStatistics.numberOfProblemsFixedNLP;

    env->output->outputInfo(fmt::format(" Feasibility pump call {}: {} rounds and {} perturbations in {:.2f} s, {}.",
        env->solutionStatistics.numberOfFeasibilityPumpCalls, rounds, perturbations,
        env->timing->getElapsedTime("Total") - startTime, endReason));
}

std::string TaskFeasibilityPump::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT
