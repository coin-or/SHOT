/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "CenterCutMIP.h"

#include "IntegerAssignmentSolver.h"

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

#include <chrono>
#include <cmath>

namespace SHOT
{

CenterCutMIP::CenterCutMIP(EnvironmentPtr envPtr, std::shared_ptr<IntegerAssignmentSolver> solver)
    : env(envPtr), assignmentSolver(solver)
{
    discreteVariableIndexes = assignmentSolver->getDiscreteVariableIndexes();
}

CenterCutMIP::~CenterCutMIP() = default;

bool CenterCutMIP::create()
{
    // A copy with the radius as an extra variable after those of the reformulated problem, so that the cuts of the
    // dual problem have the same variable indexes, and with the radius as objective instead of the original one
    auto problem = env->reformulatedProblem->createCopy(env, false, false, true);

    auto radius = std::make_shared<Variable>("shot_center_radius", E_VariableType::Real, 0.0,
        env->settings->getSetting<double>("Primal.CenterCut.MaxRadius"));
    problem->add(radius);
    radiusIndex = radius->getIndex();

    auto capabilities = getMIPSolverCapabilities(env->results->usedMIPSolver);

    if(!capabilities)
        return (false);

    if(env->settings->getSetting<bool>("Primal.CenterCut.UseObjectiveTarget"))
        addObjectiveTargetRow(problem, capabilities.value());

    // The objective variable of a nonlinear objective function is an ordinary variable here, with the cuts of its
    // constraint, since the objective is the radius
    problem->auxiliaryObjectiveVariable = nullptr;

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
    objective->add(std::make_shared<LinearTerm>(1.0, radius));
    problem->add(objective);
    problem->updateProperties();

    MIPSolver = createMIPSolver(env, env->results->usedMIPSolver);

    if(!MIPSolver || !MIPSolver->initializeProblem())
    {
        MIPSolver = nullptr;
        return (false);
    }

    try
    {
        TaskCreateMIPProblem(env, MIPSolver, problem, capabilities.value()).run();
    }
    catch(const std::exception& e)
    {
        env->output->outputDebug(fmt::format("  Center-cut: the MIP problem could not be created: {}", e.what()));
        MIPSolver = nullptr;
        return (false);
    }

    MIPSolver->setSolutionLimit(2100000000);

    return (true);
}

void CenterCutMIP::addObjectiveTargetRow(ProblemPtr problem, const MIPSolverCapabilities& capabilities)
{
    auto objective = std::dynamic_pointer_cast<LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction);

    // A nonlinear objective function is only in the objective of the dual problem, with its own cuts
    if(!objective || objective->properties.classification > E_ObjectiveFunctionClassification::Quadratic)
        return;

    auto quadraticObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective);
    bool hasQuadraticTerms = quadraticObjective && quadraticObjective->quadraticTerms.size() > 0;

    // A quadratic objective function becomes a quadratic constraint, which must be convex
    if(hasQuadraticTerms
        && (!capabilities.convexQuadraticConstraints
            || objective->properties.convexity
                != (objective->properties.isMinimize ? E_Convexity::Convex : E_Convexity::Concave)))
        return;

    if(objective->linearTerms.size() == 0 && !hasQuadraticTerms)
        return;

    // The row s f(x) + |c| r - t <= 0, where s is 1 for minimization and -1 for maximization, so that the target is an
    // upper bound of t. As the cuts, the linear part is shifted by the radius, so that the center is also away from
    // the target. The quadratic part is not shifted, since its gradient changes.
    double sign = objective->properties.isMinimize ? 1.0 : -1.0;

    auto target = std::make_shared<Variable>("shot_center_objective", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
    problem->add(target);
    targetIndex = target->getIndex();

    LinearTerms linearTerms;
    double squaredNorm = 0.0;

    for(auto& T : objective->linearTerms)
    {
        linearTerms.add(
            std::make_shared<LinearTerm>(sign * T->coefficient, problem->getVariable(T->variable->getIndex())));
        squaredNorm += T->coefficient * T->coefficient;
    }

    if(!hasQuadraticTerms && squaredNorm > 0.0)
        linearTerms.add(std::make_shared<LinearTerm>(std::sqrt(squaredNorm), problem->getVariable(radiusIndex)));

    linearTerms.add(std::make_shared<LinearTerm>(-1.0, target));

    if(hasQuadraticTerms)
    {
        QuadraticTerms quadraticTerms;

        for(auto& T : quadraticObjective->quadraticTerms)
        {
            quadraticTerms.add(std::make_shared<QuadraticTerm>(sign * T->coefficient,
                problem->getVariable(T->firstVariable->getIndex()),
                problem->getVariable(T->secondVariable->getIndex())));
        }

        auto row = std::make_shared<QuadraticConstraint>(
            "shot_center_objective_target", linearTerms, quadraticTerms, SHOT_DBL_MIN, -sign * objective->constant);
        problem->add(row);
    }
    else
    {
        auto row = std::make_shared<LinearConstraint>(
            "shot_center_objective_target", linearTerms, SHOT_DBL_MIN, -sign * objective->constant);
        problem->add(row);
    }
}

bool CenterCutMIP::setObjectiveTarget(double centerObjectiveValue)
{
    if(targetIndex < 0)
        return (false);

    // The dual bound is in the sense of the original problem, the target in that of minimizing the objective function
    // of the reformulated problem
    double sign
        = ((env->reformulatedProblem->objectiveFunction->direction == env->problem->objectiveFunction->direction)
                  ? 1.0
                  : -1.0)
        * (env->reformulatedProblem->objectiveFunction->properties.isMinimize ? 1.0 : -1.0);

    double dualBound = sign * env->results->getCurrentDualBound();

    if(!std::isfinite(dualBound) || std::abs(dualBound) >= MIPSolver->getUnboundedVariableBoundValue()
        || dualBound >= centerObjectiveValue)
        return (false);

    double target = centerObjectiveValue
        - env->settings->getSetting<double>("Primal.CenterCut.ObjectiveTarget") * (centerObjectiveValue - dualBound);

    MIPSolver->updateVariableUpperBound(targetIndex, target);
    isTargetActive = true;
    objectiveTarget = sign * target;

    return (true);
}

void CenterCutMIP::relaxObjectiveTarget()
{
    if(targetIndex >= 0 && isTargetActive)
        MIPSolver->updateVariableUpperBound(targetIndex, MIPSolver->getUnboundedVariableBoundValue());

    isTargetActive = false;
}

int CenterCutMIP::addCuts()
{
    int numberOfAdded = 0;
    auto& hyperplanes = env->dualSolver->generatedHyperplanes;

    for(; nextHyperplane < hyperplanes.size(); nextHyperplane++)
    {
        // Cuts of nonconvex constraints are only valid near their points
        auto& HP = hyperplanes[nextHyperplane]->sourceHyperplane;

        if(!HP->isGlobal)
            continue;

        // The cuts given by the user are kept as they are
        if(std::dynamic_pointer_cast<ExternalHyperplane>(HP))
        {
            if(MIPSolver->createHyperplane(HP))
                numberOfAdded++;

            continue;
        }

        // The objective function is not in the problem
        if(!std::dynamic_pointer_cast<ConstraintHyperplane>(HP))
            continue;

        auto terms = MIPSolver->createHyperplaneTerms(HP);

        if(!terms)
            continue;

        // The cut a'x + b <= 0 becomes a'x + |a| r + b <= 0, so that a point fulfilling it is at least the distance r
        // from the cut
        double squaredNorm = 0.0;
        bool isFinite = std::isfinite(terms->second);

        for(auto& E : terms->first)
        {
            squaredNorm += E.second * E.second;
            isFinite = isFinite && std::isfinite(E.second);
        }

        if(!isFinite || squaredNorm <= 0.0)
            continue;

        terms->first[radiusIndex] = std::sqrt(squaredNorm);

        if(MIPSolver->addLinearConstraint(
               terms->first, terms->second, fmt::format("center_cut_{}", numberOfCuts + numberOfAdded), false, false)
            >= 0)
            numberOfAdded++;
    }

    numberOfCuts += numberOfAdded;

    return (numberOfAdded);
}

bool CenterCutMIP::exclude(const VectorDouble& assignment)
{
    IntegerCut cut;
    cut.areAllVariablesBinary = true;

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
    {
        cut.variableIndexes.push_back(discreteVariableIndexes[k]);
        cut.variableValues.push_back(static_cast<int>(assignment[k]));

        if(env->reformulatedProblem->getVariable(discreteVariableIndexes[k])->properties.type != E_VariableType::Binary)
            cut.areAllVariablesBinary = false;
    }

    return (MIPSolver->createIntegerCut(cut));
}

std::optional<CenterCutMIP::Solution> CenterCutMIP::solve(double timeLimit)
{
    MIPSolver->setTimeLimit(timeLimit);

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        MIPSolver->writeProblemToDebugFiles(
            fmt::format("{}/centercut_call{}", env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->solutionStatistics.numberOfCenterCutCalls));
    }

    // A repair of this problem would be marked in the dual problem's iteration
    auto currIter = env->results->getCurrentIteration();
    bool isDualProblemRepaired = currIter->hasInfeasibilityRepairBeenPerformed;
    currIter->hasInfeasibilityRepairBeenPerformed = false;

    auto started = std::chrono::steady_clock::now();
    status = MIPSolver->solveProblem();
    std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - started;

    bool isRepaired = currIter->hasInfeasibilityRepairBeenPerformed;
    currIter->hasInfeasibilityRepairBeenPerformed = isDualProblemRepaired;

    env->solutionStatistics.centerCutMIPTime += elapsed.count();

    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);

    if(isRepaired || MIPSolver->getNumberOfSolutions() <= 0)
    {
        env->output->outputDebug(fmt::format("   Center-cut: MIP problem gave no solution in {:.3f} s, status {}{}.",
            elapsed.count(), static_cast<int>(status), isRepaired ? ", repaired" : ""));
        return (std::nullopt);
    }

    auto solution = MIPSolver->getVariableSolution(0);

    if(solution.size() <= static_cast<size_t>(radiusIndex))
        return (std::nullopt);

    double radius = solution[radiusIndex];
    solution.resize(numberOfVariables);

    double objectiveValue = (env->reformulatedProblem->objectiveFunction->properties.isMinimize ? 1.0 : -1.0)
        * env->reformulatedProblem->objectiveFunction->calculateValue(solution);

    env->output->outputDebug(fmt::format("   Center-cut: MIP problem solved in {:.3f} s, status {}, radius {}.",
        elapsed.count(), static_cast<int>(status), radius));

    return (Solution { assignmentSolver->getAssignment(solution), solution, radius, objectiveValue });
}
} // namespace SHOT
