/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "RINSSubMIP.h"

#include "IntegerAssignmentSolver.h"
#include "RINSNeighborhood.h"

#include "../DualSolver.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverCapabilities.h"
#include "../MIPSolver/MIPSolverFactory.h"

#include "../Model/ObjectiveFunction.h"
#include "../Model/Problem.h"

#include "../Tasks/TaskCreateMIPProblem.h"

#include <algorithm>
#include <chrono>

namespace SHOT
{

RINSSubMIP::RINSSubMIP(EnvironmentPtr envPtr, std::shared_ptr<IntegerAssignmentSolver> solver)
    : env(envPtr), assignmentSolver(solver)
{
    discreteVariableIndexes = assignmentSolver->getDiscreteVariableIndexes();
}

RINSSubMIP::~RINSSubMIP() = default;

bool RINSSubMIP::create()
{
    MIPSolver = createMIPSolver(env, env->results->usedMIPSolver);

    if(!MIPSolver || !MIPSolver->initializeProblem())
    {
        MIPSolver = nullptr;
        return (false);
    }

    try
    {
        auto capabilities = getMIPSolverCapabilities(env->results->usedMIPSolver);
        TaskCreateMIPProblem(env, MIPSolver, env->reformulatedProblem, capabilities.value()).run();
    }
    catch(const std::exception& e)
    {
        env->output->outputDebug(fmt::format("  RINS: the sub-MIP problem could not be created: {}", e.what()));
        MIPSolver = nullptr;
        return (false);
    }

    // Cuts of nonconvex constraints are only valid near their points; the removed ones are skipped
    bool useNonconvexCuts = env->settings->getSetting<bool>("Primal.RINS.UseNonconvexCuts");
    int numberOfCuts = 0;
    int numberOfNonconvexCuts = 0;

    for(auto& HP : env->dualSolver->generatedHyperplanes)
    {
        if(HP->sourceHyperplane->isGlobal)
        {
            MIPSolver->createHyperplane(HP->sourceHyperplane);
            numberOfCuts++;
        }
        else if(useNonconvexCuts && !HP->isRemoved)
        {
            MIPSolver->createHyperplane(HP->sourceHyperplane);
            numberOfCuts++;
            numberOfNonconvexCuts++;
        }
    }

    env->output->outputDebug(fmt::format("  RINS: the sub-MIP problem has {} of {} cuts, {} of nonconvex constraints",
        numberOfCuts, env->dualSolver->generatedHyperplanes.size(), numberOfNonconvexCuts));

    // Excludes the assignments that the fixed-integer NLP problems were solved for
    for(auto IC : env->dualSolver->generatedIntegerCuts)
        MIPSolver->createIntegerCut(IC);

    MIPSolver->setSolutionLimit(2100000000);

    return (true);
}

void RINSSubMIP::restrict(const VectorDouble& incumbentAssignment, const VectorInteger& freeVariables)
{
    neighborhoodIncumbent = incumbentAssignment;
    neighborhoodFreeVariables = freeVariables;

    size_t next = 0;

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
    {
        if(next < freeVariables.size() && freeVariables[next] == static_cast<int>(k))
        {
            next++;
            continue;
        }

        // Not with IMIPSolver::fixVariables(), which also relaxes the integrality
        MIPSolver->updateVariableBound(discreteVariableIndexes[k], incumbentAssignment[k], incumbentAssignment[k]);
    }

    // The primal bound in the sense of the reformulated objective function, as in the dual problem
    double objectiveSignFactor
        = (env->reformulatedProblem->objectiveFunction->direction == env->problem->objectiveFunction->direction) ? 1.0
                                                                                                                 : -1.0;
    double cutOff = objectiveSignFactor * env->results->getPrimalBound();

    MIPSolver->setCutOff(cutOff);

    if(env->reformulatedProblem->objectiveFunction->properties.classification
        != E_ObjectiveFunctionClassification::Quadratic)
        MIPSolver->setCutOffAsConstraint(cutOff);
}

bool RINSSubMIP::exclude(const VectorDouble& assignment)
{
    // The fixed variables have the incumbent's values, so the cut needs only the free ones
    IntegerCut cut;
    cut.areAllVariablesBinary = true;

    for(auto k : neighborhoodFreeVariables)
    {
        cut.variableIndexes.push_back(discreteVariableIndexes[k]);
        cut.variableValues.push_back(static_cast<int>(assignment[k]));

        if(env->reformulatedProblem->getVariable(discreteVariableIndexes[k])->properties.type != E_VariableType::Binary)
            cut.areAllVariablesBinary = false;
    }

    return (MIPSolver->createIntegerCut(cut));
}

std::vector<RINSSubMIP::Solution> RINSSubMIP::solve(
    const std::set<VectorDouble>& excludedAssignments, size_t maxAssignments, double timeLimit)
{
    std::vector<Solution> solutions;

    MIPSolver->setTimeLimit(timeLimit);

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        MIPSolver->writeProblemToDebugFiles(
            fmt::format("{}/rins_call{}_submip{}", env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->solutionStatistics.numberOfRINSCalls, env->solutionStatistics.numberOfRINSSubMIPs));
    }

    // A repair of the sub-MIP problem would be marked in the dual problem's iteration
    auto currIter = env->results->getCurrentIteration();
    bool isDualProblemRepaired = currIter->hasInfeasibilityRepairBeenPerformed;
    currIter->hasInfeasibilityRepairBeenPerformed = false;

    auto started = std::chrono::steady_clock::now();
    status = MIPSolver->solveProblem();
    std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;

    bool isRepaired = currIter->hasInfeasibilityRepairBeenPerformed;
    currIter->hasInfeasibilityRepairBeenPerformed = isDualProblemRepaired;

    env->solutionStatistics.numberOfRINSSubMIPs++;
    env->solutionStatistics.RINSSubMIPTime += elapsed.count();

    if(status == E_ProblemSolutionStatus::TimeLimit)
        env->solutionStatistics.numberOfRINSSubMIPTimeLimits++;

    if(isRepaired || MIPSolver->getNumberOfSolutions() <= 0)
    {
        env->output->outputDebug(fmt::format("   RINS: sub-MIP problem gave no solution in {:.3f} s, status {}{}.",
            elapsed.count(), static_cast<int>(status), isRepaired ? ", repaired" : ""));
        return (solutions);
    }

    auto points = MIPSolver->getAllVariableSolutions();

    // The objective values are those of the reformulated problem
    bool isMinimization = env->reformulatedProblem->objectiveFunction->properties.isMinimize;

    std::stable_sort(points.begin(), points.end(), [&](const SolutionPoint& a, const SolutionPoint& b)
        { return (isMinimization ? a.objectiveValue < b.objectiveValue : a.objectiveValue > b.objectiveValue); });

    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);
    std::set<VectorDouble> found;
    int numberOfExcluded = 0;
    int numberOfOutside = 0;

    for(auto& P : points)
    {
        if(solutions.size() >= maxAssignments)
            break;

        if(P.point.size() < numberOfVariables)
            continue;

        auto assignment = assignmentSolver->getAssignment(P.point);

        if(!found.insert(assignment).second)
            continue;

        // Possible if the integer cut could not be created
        if(excludedAssignments.count(assignment) > 0)
        {
            numberOfExcluded++;
            continue;
        }

        if(!isInRINSNeighborhood(assignment, neighborhoodIncumbent, neighborhoodFreeVariables))
        {
            numberOfOutside++;
            continue;
        }

        VectorDouble point(P.point.begin(), P.point.begin() + static_cast<long>(numberOfVariables));
        solutions.push_back({ assignment, point });
    }

    env->output->outputDebug(fmt::format("   RINS: sub-MIP problem solved in {:.3f} s, status {}, {} solutions with {} "
                                         "assignments: {} new, {} excluded, {} outside the neighborhood.",
        elapsed.count(), static_cast<int>(status), points.size(), found.size(), solutions.size(), numberOfExcluded,
        numberOfOutside));

    return (solutions);
}
} // namespace SHOT
