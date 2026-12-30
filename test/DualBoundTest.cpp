/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

/* Regression tests for the validity of dual bounds reported by the MIP backends
   and by the convex bounding task. A dual bound that does not come from a
   successfully solved relaxation may cut off the optimum of the original
   problem, as happened for the MINLPLib instance uselinear. */

#include "../src/Solver.h"
#include "../src/DualSolver.h"
#include "../src/PrimalSolver.h"
#include "../src/Environment.h"
#include "../src/Iteration.h"
#include "../src/Results.h"
#include "../src/Settings.h"
#include "../src/Structs.h"

#include "../src/Model/Constraints.h"
#include "../src/Model/NonlinearExpressions.h"
#include "../src/Model/ObjectiveFunction.h"
#include "../src/Model/Problem.h"
#include "../src/Model/Terms.h"
#include "../src/Model/Variables.h"

#include "../src/MIPSolver/IMIPSolver.h"
#include "../src/Presolve/FeasibilityBasedBoundTightening.h"
#include "../src/Tasks/TaskCreateMIPProblem.h"
#include "../src/Tasks/TaskInitializeRootsearch.h"
#include "../src/Tasks/TaskAddPrimalReductionCut.h"
#include "../src/Tasks/TaskPerformConvexBounding.h"
#include "../src/Tasks/TaskCheckIterationError.h"
#include "../src/Tasks/TaskSelectHyperplanesECP.h"
#include "../src/Tasks/TaskSelectHyperplanesESH.h"
#include "../src/TaskHandler.h"
#include "../src/DualSolver.h"
#include "../src/Utilities.h"
#include "TestSolverCommon.h"

#ifdef HAS_CBC
#include "../src/MIPSolver/MIPSolverCbc.h"
#endif
#ifdef HAS_CPLEX
#include "../src/MIPSolver/MIPSolverCplex.h"
#endif
#ifdef HAS_GUROBI
#include "../src/MIPSolver/MIPSolverGurobi.h"
#endif
#ifdef HAS_HIGHS
#include "../src/MIPSolver/MIPSolverHighs.h"
#endif
#ifdef HAS_SCIP
#include "../src/MIPSolver/MIPSolverSCIP.h"
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <random>
#include <set>
#include <string>

using namespace SHOT;

namespace
{

enum class ModelKind
{
    Bounded,
    Unbounded,
    Infeasible
};

// Builds a small pure-MIP model with a known optimum of -2.75 (minimization),
// or a variant that is unbounded or infeasible instead.
std::shared_ptr<Solver> makeSolver(ES_MIPSolver mipSolver, ModelKind kind, bool minimize)
{
    auto solver = std::shared_ptr<Solver>(createTestSolver());
    auto env = solver->getEnvironment();

    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // Otherwise, presolve shows that the infeasible variant is infeasible, before the dual problem is solved
    if(kind == ModelKind::Infeasible)
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);

    double unbounded = (kind == ModelKind::Unbounded) ? 1e50 : 3.0;

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -unbounded, unbounded);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, b });

    if(kind == ModelKind::Infeasible)
    {
        // x >= 1 together with x <= -1 has no feasible point
        auto c1 = std::make_shared<LinearConstraint>("c1", 1.0, SHOT_DBL_MAX);
        c1->add(std::make_shared<LinearTerm>(1.0, x));
        auto c2 = std::make_shared<LinearConstraint>("c2", SHOT_DBL_MIN, -1.0);
        c2->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(c1);
        problem->add(c2);
    }

    auto objective = std::make_shared<LinearObjectiveFunction>(
        minimize ? E_ObjectiveFunctionDirection::Minimize : E_ObjectiveFunctionDirection::Maximize);
    objective->add(std::make_shared<LinearTerm>(minimize ? 1.0 : -1.0, x));
    objective->add(std::make_shared<LinearTerm>(minimize ? -0.75 : 0.75, b));
    objective->constant = 0.0;
    problem->add(objective);
    problem->finalize();

    if(!solver->setProblem(problem))
        return nullptr;

    env->results->usedMIPSolver = mipSolver;
    return solver;
}

MIPSolverPtr makeBackend(EnvironmentPtr env, ES_MIPSolver mipSolver)
{
    MIPSolverPtr backend;

    switch(mipSolver)
    {
#ifdef HAS_CBC
    case ES_MIPSolver::Cbc:
        backend = std::make_shared<MIPSolverCbc>(env);
        break;
#endif
#ifdef HAS_CPLEX
    case ES_MIPSolver::Cplex:
        backend = std::make_shared<MIPSolverCplex>(env);
        break;
#endif
#ifdef HAS_GUROBI
    case ES_MIPSolver::Gurobi:
        backend = std::make_shared<MIPSolverGurobi>(env);
        break;
#endif
#ifdef HAS_HIGHS
    case ES_MIPSolver::Highs:
        backend = std::make_shared<MIPSolverHighs>(env);
        break;
#endif
#ifdef HAS_SCIP
    case ES_MIPSolver::SCIP:
        backend = std::make_shared<MIPSolverSCIP>(env);
        break;
#endif
    default:
        break;
    }

    return backend;
}

std::string name(ES_MIPSolver mipSolver)
{
    switch(mipSolver)
    {
    case ES_MIPSolver::Cbc:
        return "Cbc";
    case ES_MIPSolver::Cplex:
        return "Cplex";
    case ES_MIPSolver::Gurobi:
        return "Gurobi";
    case ES_MIPSolver::Highs:
        return "Highs";
    case ES_MIPSolver::SCIP:
        return "SCIP";
    default:
        return "unknown";
    }
}

// A backend must not report a dual bound for a relaxation it did not solve.
bool testUnsuccessfulSolveGivesNoBound(ES_MIPSolver mipSolver, ModelKind kind)
{
    bool passed = true;

    for(bool minimize : { true, false })
    {
        auto solver = makeSolver(mipSolver, kind, minimize);

        if(!solver)
        {
            std::cout << "Could not create problem for " << name(mipSolver) << '\n';
            return false;
        }

        auto env = solver->getEnvironment();
        auto backend = makeBackend(env, mipSolver);

        if(!backend->initializeProblem())
        {
            std::cout << "Could not initialize " << name(mipSolver) << '\n';
            return false;
        }

        TaskCreateMIPProblem(env, backend, env->reformulatedProblem, getMIPSolverCapabilities(mipSolver).value()).run();

        auto status = backend->solveProblem();
        double bound = backend->getDualObjectiveValue();
        double noBound = minimize ? SHOT_DBL_MIN : SHOT_DBL_MAX;

        if(status == E_ProblemSolutionStatus::Optimal || status == E_ProblemSolutionStatus::Feasible)
        {
            std::cout << name(mipSolver) << ": expected an unsuccessful solve, got status " << static_cast<int>(status)
                      << '\n';
            passed = false;
        }
        else if(bound != noBound)
        {
            std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)") << ": reported dual bound " << bound
                      << " for a relaxation with status " << static_cast<int>(status) << ", expected no bound\n";
            passed = false;
        }
    }

    return passed;
}

// The dual bound of a problem that is stopped by the time limit must not be better than the optimal value, neither for
// an LP problem nor for the relaxation in the root node of a MIP problem. The problem has many more constraints than
// variables, as a dual problem with many cuts, so that presolve in the MIP solver can replace the LP problem by its
// dual.
bool testInterruptedSolveGivesValidBound(ES_MIPSolver mipSolver)
{
    bool passed = true;

    const int numberOfVariables = 200;
    const int numberOfConstraints = 8000;

    for(bool isDiscrete : { false, true })
    {
        for(bool minimize : { true, false })
        {
            auto solver = std::shared_ptr<Solver>(createTestSolver());
            auto env = solver->getEnvironment();
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            env->results->usedMIPSolver = mipSolver;

            double sign = minimize ? 1.0 : -1.0;

            // The same problem is created for each time limit, so that no solver continues from an earlier solution
            auto createBackend = [&]() -> MIPSolverPtr
            {
                std::mt19937 generator(1);
                auto random = [&] { return (static_cast<double>(generator() % 1000) / 1000.0); };

                auto backend = makeBackend(env, mipSolver);

                if(!backend->initializeProblem())
                    return (nullptr);

                for(int i = 0; i < numberOfVariables; i++)
                    backend->addVariable("x" + std::to_string(i),
                        isDiscrete ? E_VariableType::Integer : E_VariableType::Real, 0.0, 1000.0, 0.0);

                backend->initializeObjective();

                for(int i = 0; i < numberOfVariables; i++)
                    backend->addLinearTermToObjective(-sign * (1.0 + random()), i);

                backend->finalizeObjective(minimize);

                for(int j = 0; j < numberOfConstraints; j++)
                {
                    backend->initializeConstraint();

                    std::set<int> indexes = { j % numberOfVariables };

                    while(indexes.size() < 3)
                        indexes.insert(static_cast<int>(generator() % numberOfVariables));

                    for(int i : indexes)
                        backend->addLinearTermToConstraint(0.1 + random(), i);

                    backend->finalizeConstraint("c" + std::to_string(j), SHOT_DBL_MIN, 100.0 + 10.0 * random());
                }

                if(!backend->finalizeProblem())
                    return (nullptr);

                backend->initializeSolverSettings();
                backend->activateDiscreteVariables(isDiscrete);
                backend->setSolutionLimit(2100000000);

                return (backend);
            };

            // The optimal value of the LP problem is known from a solution without a limit. For the MIP problem, which
            // is not solved to optimality, a bound can at least not be better than the value of a feasible solution.
            auto backend = createBackend();

            if(!backend)
            {
                std::cout << "Could not create the problem for " << name(mipSolver) << '\n';
                return (false);
            }

            backend->setTimeLimit(isDiscrete ? 0.3 : 60.0);

            auto startTime = std::chrono::steady_clock::now();
            auto status = backend->solveProblem();
            double solutionTime = std::chrono::duration<double>(std::chrono::steady_clock::now() - startTime).count();

            if(!isDiscrete && status != E_ProblemSolutionStatus::Optimal)
            {
                std::cout << name(mipSolver) << ": the LP problem was not solved, the status is "
                          << static_cast<int>(status) << '\n';
                return (false);
            }

            // The point where all variables are zero is feasible
            double referenceValue = (backend->getNumberOfSolutions() > 0) ? backend->getObjectiveValue(0) : 0.0;

            int numberOfInterruptions = 0;
            int numberOfBounds = 0;

            for(double fraction : { 0.1, 0.25, 0.4, 0.55, 0.7, 0.85 })
            {
                backend = createBackend();
                backend->setTimeLimit(fraction * solutionTime);
                status = backend->solveProblem();

                if(status == E_ProblemSolutionStatus::Optimal)
                    continue;

                numberOfInterruptions++;
                double bound = backend->getDualObjectiveValue();

                if(bound != (minimize ? SHOT_DBL_MIN : SHOT_DBL_MAX))
                    numberOfBounds++;

                if(sign * (bound - referenceValue) > 1e-4 * std::max(1.0, std::abs(referenceValue)))
                {
                    std::cout << name(mipSolver) << (isDiscrete ? " (MIP, " : " (LP, ") << (minimize ? "min)" : "max)")
                              << ": reported dual bound " << bound << " with status " << static_cast<int>(status)
                              << " although there is a solution with the value " << referenceValue << '\n';
                    passed = false;
                }
            }

            std::cout << name(mipSolver) << (isDiscrete ? " (MIP, " : " (LP, ") << (minimize ? "min)" : "max)") << ": "
                      << numberOfInterruptions << " interrupted, " << numberOfBounds << " with a dual bound, "
                      << solutionTime << " s without a limit\n";
        }
    }

    return (passed);
}

// Convex bounding must not publish a global dual bound from a bounding problem
// that the backend could not solve, or that it silently modified to make
// bounded. It must also leave the main iteration's repair state alone.
bool testConvexBoundingRejectsUnboundedModel(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool minimize : { true, false })
    {
        auto solver = makeSolver(mipSolver, ModelKind::Unbounded, minimize);

        if(!solver)
        {
            std::cout << "Could not create problem for " << name(mipSolver) << '\n';
            return false;
        }

        auto env = solver->getEnvironment();

        // Satisfy the preconditions of the task without running a full solve
        env->solutionStatistics.numberOfHyperplanesWithConvexSource = 1;
        env->solutionStatistics.numberOfHyperplanesWithNonconvexSource = 1;
        solver->updateSetting("Dual.ConvexBounding.IdleIterations", 0);
        env->results->createIteration();

        double dualBoundBefore = env->results->getGlobalDualBound();

        TaskPerformConvexBounding(env).run();

        double dualBoundAfter = env->results->getGlobalDualBound();

        if(dualBoundAfter != dualBoundBefore)
        {
            std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)")
                      << ": convex bounding published dual bound " << dualBoundAfter
                      << " from an unbounded bounding problem (was " << dualBoundBefore << ")\n";
            passed = false;
        }

        if(env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed)
        {
            std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)")
                      << ": convex bounding changed the main iteration's repair state\n";
            passed = false;
        }

        if(env->results->hasPrimalSolution())
        {
            std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)")
                      << ": convex bounding accepted a primal solution from an unbounded bounding problem\n";
            passed = false;
        }
    }

    return passed;
}

// A hyperplane must be detected as already added when it is generated again in (almost) the same point for the
// same constraint, but not for another constraint or point, or for an objective cut with another objective value.
bool testDuplicateHyperplanesAreDetected(ES_MIPSolver mipSolver)
{
    // Only the two linear constraints of the model are needed, the problem is never solved
    auto solver = makeSolver(mipSolver, ModelKind::Infeasible, true);

    if(!solver)
    {
        std::cout << "Could not create problem for " << name(mipSolver) << '\n';
        return false;
    }

    auto env = solver->getEnvironment();

    // Duplicates are not checked in single-tree mode, since lazy constraints are not always added
    solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
    env->results->createIteration();

    auto& constraints = env->reformulatedProblem->numericConstraints;

    if(constraints.size() < 2)
    {
        std::cout << name(mipSolver) << ": expected two constraints in the reformulated problem, got "
                  << constraints.size() << '\n';
        return false;
    }

    bool passed = true;

    auto check = [&](bool condition, const std::string& description)
    {
        if(!condition)
        {
            std::cout << name(mipSolver) << ": " << description << '\n';
            passed = false;
        }
    };

    auto dualSolver = env->dualSolver;
    int firstIndex = constraints[0]->getIndex();
    int secondIndex = constraints[1]->getIndex();

    VectorDouble point(env->reformulatedProblem->properties.numberOfVariables, 1.0);
    VectorDouble otherPoint = point;
    otherPoint[0] = 2.0;

    auto createConstraintHyperplane = [&](NumericConstraintPtr constraint)
    {
        auto hyperplane = std::make_shared<ConstraintHyperplane>();
        hyperplane->source = E_HyperplaneSource::External;
        hyperplane->sourceConstraint = constraint;
        hyperplane->generatedPoint = point;
        hyperplane->isGlobal = true;
        return hyperplane;
    };

    auto createObjectiveHyperplane = [&](double objectiveValue)
    {
        auto hyperplane = std::make_shared<ObjectiveHyperplane>();
        hyperplane->source = E_HyperplaneSource::External;
        hyperplane->generatedPoint = point;
        hyperplane->objectiveFunctionValue = objectiveValue;
        hyperplane->isGlobal = true;
        return hyperplane;
    };

    // The same point, but differing by an amount of the size of a rounding error
    VectorDouble roundedPoint = point;
    roundedPoint[0] += 1e-15;

    check(!dualSolver->hasHyperplaneBeenAdded(point, firstIndex), "hyperplane detected before it was generated");

    dualSolver->addGeneratedHyperplane(createConstraintHyperplane(constraints[0]));

    check(dualSolver->hasHyperplaneBeenAdded(point, firstIndex), "generated hyperplane not detected");
    check(dualSolver->hasHyperplaneBeenAdded(roundedPoint, firstIndex),
        "hyperplane in an almost identical point not detected");
    check(!dualSolver->hasHyperplaneBeenAdded(point, secondIndex), "hyperplane detected for another constraint");
    check(!dualSolver->hasHyperplaneBeenAdded(otherPoint, firstIndex), "hyperplane detected for another point");

    auto waitingListSize = dualSolver->hyperplaneWaitingList.size();

    dualSolver->addHyperplane(createConstraintHyperplane(constraints[0]));
    check(dualSolver->hyperplaneWaitingList.size() == waitingListSize, "duplicate hyperplane added to waiting list");

    dualSolver->addHyperplane(createConstraintHyperplane(constraints[1]));
    check(dualSolver->hyperplaneWaitingList.size() == waitingListSize + 1,
        "hyperplane for another constraint not added to waiting list");

    // Objective cuts in the same point are different cuts if their objective values differ
    dualSolver->addGeneratedHyperplane(createObjectiveHyperplane(1.0));
    waitingListSize = dualSolver->hyperplaneWaitingList.size();

    dualSolver->addHyperplane(createObjectiveHyperplane(1.0));
    check(dualSolver->hyperplaneWaitingList.size() == waitingListSize,
        "duplicate objective hyperplane added to waiting list");

    dualSolver->addHyperplane(createObjectiveHyperplane(2.0));
    check(dualSolver->hyperplaneWaitingList.size() == waitingListSize + 1,
        "objective hyperplane with another objective value not added to waiting list");

    return passed;
}

// The objective value of a solution to the dual problem is only a valid dual bound if the problem was solved to
// proven optimality. The MIP solvers also report optimality when their own gap tolerance has been met, so a loose
// gap tolerance must not result in a dual bound that has passed the known optimal value.
bool testDualBoundWithLooseGapTolerance(ES_MIPSolver mipSolver)
{
    const std::string problemFile = "data/instances/MINLP-convex-small/nvs12.osil";
    const double optimalValue = -481.2;

    auto solver = std::shared_ptr<Solver>(createTestSolver());

    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Termination.ObjectiveGap.Relative", 0.05);
    solver->updateSetting("Termination.TimeLimit", 60.0);

    if(!solver->setProblem(problemFile))
    {
        std::cout << name(mipSolver) << ": could not read " << problemFile << '\n';
        return false;
    }

    if(!solver->solveProblem())
    {
        std::cout << name(mipSolver) << ": could not solve " << problemFile << '\n';
        return false;
    }

    auto env = solver->getEnvironment();
    double dualBound = env->results->getGlobalDualBound();
    double tolerance = 1e-4 * std::max(1.0, std::abs(optimalValue));

    bool passed = env->problem->objectiveFunction->properties.isMinimize ? dualBound <= optimalValue + tolerance
                                                                         : dualBound >= optimalValue - tolerance;

    if(!passed)
    {
        std::cout << name(mipSolver) << ": dual bound " << dualBound << " has passed the optimal value " << optimalValue
                  << '\n';
    }

    return passed;
}

// The optimal value lies between the dual and the primal bound, so a dual bound candidate can only pass the primal
// bound by numerical error. A candidate that passes it by more is not a bound for the problem and must not be
// accepted, since that would close the objective gap by force.
bool testDualBoundCandidatePastPrimalBound(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool minimize : { true, false })
    {
        auto solver = makeSolver(mipSolver, ModelKind::Bounded, minimize);

        if(!solver)
        {
            std::cout << "Could not create problem for " << name(mipSolver) << '\n';
            return false;
        }

        auto env = solver->getEnvironment();
        env->results->createIteration();

        const double primalValue = minimize ? 10.0 : -10.0;

        PrimalSolution primalSolution;
        primalSolution.point = VectorDouble(env->reformulatedProblem->properties.numberOfVariables, 0.0);
        primalSolution.sourceType = E_PrimalSolutionSource::MIPSolutionPool;
        primalSolution.sourceDescription = "test";
        primalSolution.objValue = primalValue;
        primalSolution.iterFound = 0;
        primalSolution.maxIntegerToleranceError = 0.0;

        env->results->addPrimalSolution(primalSolution);

        auto addCandidate = [&](double objValue)
        {
            DualSolution candidate = { VectorDouble { }, E_DualSolutionSource::MIPSolverBound, objValue, 0, false };
            env->dualSolver->addDualSolutionCandidate(candidate);
            env->dualSolver->checkDualSolutionCandidates();
        };

        auto check = [&](const std::string& description, double expected)
        {
            double dualBound = env->results->getCurrentDualBound();

            if(std::abs(dualBound - expected) > 1e-8)
            {
                std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)") << ": " << description
                          << ", dual bound is " << dualBound << " instead of " << expected << '\n';
                passed = false;
            }
        };

        // A bound on the correct side of the primal bound is used as it is
        double validBound = minimize ? primalValue - 1.0 : primalValue + 1.0;
        addCandidate(validBound);
        check("a valid dual bound was not accepted", validBound);

        // Passing the primal bound by more than numerical error means the candidate is not a valid bound. The
        // difference is kept within the relative objective gap tolerance, since that is the window in which the
        // candidate used to be accepted as the primal bound.
        addCandidate(minimize ? primalValue + 0.005 : primalValue - 0.005);
        check("a dual bound past the primal bound was accepted", validBound);

        // Passing it by numerical error only means that the primal solution is optimal
        addCandidate(minimize ? primalValue + 1e-12 : primalValue - 1e-12);
        check("a dual bound within numerical error of the primal bound was not accepted", primalValue);
    }

    return passed;
}

// Two points that differ in variables of small magnitude, e.g. binary ones, must not be taken for the same point
// when the point also holds a variable of large magnitude, since that variable would otherwise dominate the hash.
bool testHyperplanesDifferingInSmallVariables(ES_MIPSolver mipSolver)
{
    // Only the constraints of the model are needed, the problem is never solved
    auto solver = makeSolver(mipSolver, ModelKind::Infeasible, true);

    if(!solver)
    {
        std::cout << "Could not create problem for " << name(mipSolver) << '\n';
        return false;
    }

    auto env = solver->getEnvironment();

    // Duplicates are not checked in single-tree mode, since lazy constraints are not always added
    solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
    env->results->createIteration();

    auto& constraints = env->reformulatedProblem->numericConstraints;

    if(constraints.size() < 2)
    {
        std::cout << name(mipSolver) << ": expected two constraints in the reformulated problem, got "
                  << constraints.size() << '\n';
        return false;
    }

    bool passed = true;

    auto check = [&](bool condition, const std::string& description)
    {
        if(!condition)
        {
            std::cout << name(mipSolver) << ": " << description << '\n';
            passed = false;
        }
    };

    // A point holding a variable of large magnitude next to variables of the magnitude of binary ones
    VectorDouble point { 1.01e9, 1.0, 0.0, 0.5, 0.25, 3.0 };

    auto hyperplane = std::make_shared<ConstraintHyperplane>();
    hyperplane->source = E_HyperplaneSource::External;
    hyperplane->sourceConstraint = constraints[0];
    hyperplane->generatedPoint = point;
    hyperplane->isGlobal = true;

    env->dualSolver->addGeneratedHyperplane(hyperplane);

    int firstIndex = constraints[0]->getIndex();
    int secondIndex = constraints[1]->getIndex();

    check(env->dualSolver->hasHyperplaneBeenAdded(point, firstIndex), "the same point was not detected");
    check(!env->dualSolver->hasHyperplaneBeenAdded(point, secondIndex),
        "the point was detected for another "
        "constraint");

    // Changing the variable of large magnitude by an amount that is insignificant for it keeps the same point
    VectorDouble rounded = point;
    rounded[0] += 1e-11;
    check(env->dualSolver->hasHyperplaneBeenAdded(rounded, firstIndex),
        "a point differing within rounding error was not detected");

    // Two binary variables differing makes it another point, also when the variable of large magnitude changes
    VectorDouble flipped = point;
    flipped[0] -= 0.0558;
    flipped[1] = 0.0;
    flipped[2] = 1.0;
    check(!env->dualSolver->hasHyperplaneBeenAdded(flipped, firstIndex),
        "a point differing in variables of small magnitude was taken for the same point");

    return passed;
}

// A dual bound that has passed the primal bound can only be valid within numerical error. Setting one that has
// passed it by more must not move the dual bound to the primal bound, since the objective gap would then be closed
// on a bound that does not hold for the problem.
bool testDualBoundPastPrimalBoundIsNotUsed(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool minimize : { true, false })
    {
        auto solver = makeSolver(mipSolver, ModelKind::Bounded, minimize);

        if(!solver)
        {
            std::cout << "Could not create problem for " << name(mipSolver) << '\n';
            return false;
        }

        auto env = solver->getEnvironment();
        env->results->createIteration();

        const double primalValue = minimize ? 10.0 : -10.0;

        PrimalSolution primalSolution;
        primalSolution.point = VectorDouble(env->reformulatedProblem->properties.numberOfVariables, 0.0);
        primalSolution.sourceType = E_PrimalSolutionSource::MIPSolutionPool;
        primalSolution.sourceDescription = "test";
        primalSolution.objValue = primalValue;
        primalSolution.iterFound = 0;
        primalSolution.maxIntegerToleranceError = 0.0;

        env->results->addPrimalSolution(primalSolution);

        auto check = [&](const std::string& description, double expected)
        {
            double dualBound = env->results->getCurrentDualBound();

            if(std::abs(dualBound - expected) > 1e-8)
            {
                std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)") << ": " << description
                          << ", dual bound is " << dualBound << " instead of " << expected << '\n';
                passed = false;
            }
        };

        // A bound on the correct side of the primal bound is used as it is
        double validBound = minimize ? primalValue - 1.0 : primalValue + 1.0;
        env->results->setDualBound(validBound);
        check("a valid dual bound was not used", validBound);

        // Passing the primal bound by more than numerical error means the value is not a bound for the problem
        env->results->setDualBound(minimize ? primalValue + 0.005 : primalValue - 0.005);
        check("a dual bound past the primal bound was used", validBound);

        // Passing it by numerical error only means that the primal solution is optimal
        env->results->setDualBound(minimize ? primalValue + 1e-12 : primalValue - 1e-12);
        check("a dual bound within numerical error of the primal bound was not used", primalValue);
    }

    return passed;
}

bool testGlobalDualBoundIsCappedByThePrimalBound(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool minimize : { true, false })
    {
        auto solver = makeSolver(mipSolver, ModelKind::Bounded, minimize);

        if(!solver)
        {
            std::cout << "Could not create problem for " << name(mipSolver) << '\n';
            return false;
        }

        auto env = solver->getEnvironment();
        env->results->createIteration();

        const double dualValue = minimize ? 5.0 : -5.0;
        const double primalValue = minimize ? 4.0 : -4.0;

        env->results->setDualBound(dualValue);

        // An integer cut leaves the dual problem without a relaxation of the original problem, so the global dual
        // bound is no longer updated from it
        env->results->solutionIsGlobal = false;

        env->results->setPrimalBound(primalValue);

        double globalDualBound = env->results->getGlobalDualBound();

        if(std::abs(globalDualBound - primalValue) > 1e-8)
        {
            std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)") << ": the global dual bound is "
                      << globalDualBound << " although the primal bound " << primalValue << " has passed it\n";
            passed = false;
        }

        if(std::abs(env->results->getCurrentDualBound() - primalValue) > 1e-8)
        {
            std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)") << ": the dual bound is "
                      << env->results->getCurrentDualBound() << " although the primal bound " << primalValue
                      << " has passed it\n";
            passed = false;
        }
    }

    return passed;
}

// A primal bound that passes a global dual bound by more than the objective gap tolerances shows that the dual bound
// was not valid, which is reported, while numerical error and a dual bound that is not global are not reported
bool testPrimalBoundPassingGlobalDualBoundIsReported(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool minimize : { true, false })
    {
        for(bool isGlobal : { true, false })
        {
            auto solver = makeSolver(mipSolver, ModelKind::Bounded, minimize);

            if(!solver)
            {
                std::cout << "Could not create problem for " << name(mipSolver) << '\n';
                return false;
            }

            auto env = solver->getEnvironment();
            env->results->createIteration();
            env->results->solutionIsGlobal = isGlobal;

            auto check = [&](const std::string& description, bool expected)
            {
                if(env->results->hasPrimalBoundPassedGlobalDualBound != expected)
                {
                    std::cout << name(mipSolver) << (minimize ? " (min)" : " (max)")
                              << (isGlobal ? " (global)" : " (not global)") << ": " << description << '\n';
                    passed = false;
                }
            };

            env->results->setDualBound(minimize ? 5.0 : -5.0);

            // Within the objective gap tolerances, the primal bound passes the dual bound by numerical error only
            env->results->setPrimalBound(minimize ? 5.0 - 1e-6 : -5.0 + 1e-6);
            check("a primal bound within the gap tolerances was reported", false);

            env->results->setPrimalBound(minimize ? 4.0 : -4.0);
            check(isGlobal ? "a primal bound past the dual bound was not reported"
                           : "a primal bound past a dual bound that is not global was reported",
                isGlobal);
        }
    }

    return passed;
}

bool testIntegerCutsDifferingInSmallVariables(ES_MIPSolver mipSolver)
{
    // Only the model is needed, the problem is never solved
    auto solver = makeSolver(mipSolver, ModelKind::Infeasible, true);

    if(!solver)
    {
        std::cout << "Could not create problem for " << name(mipSolver) << '\n';
        return false;
    }

    auto env = solver->getEnvironment();
    env->results->createIteration();

    bool passed = true;

    auto check = [&](bool condition, const std::string& description)
    {
        if(!condition)
        {
            std::cout << name(mipSolver) << ": " << description << '\n';
            passed = false;
        }
    };

    // A point holding a variable of large magnitude next to variables of the magnitude of binary ones
    IntegerCut first;
    first.variableIndexes = { 0, 1, 2 };
    first.variableValues = { 1000000000, 1, 0 };
    first.pointHashes = Utilities::calculateHashes(first.variableValues);

    env->dualSolver->addGeneratedIntegerCut(first);

    check(env->dualSolver->hasIntegerCutBeenAdded(first), "an integer cut was not found again");

    // The same point except for one variable of small magnitude, which is a different integer combination
    IntegerCut second = first;
    second.variableValues = { 1000000000, 0, 0 };
    second.pointHashes = Utilities::calculateHashes(second.variableValues);

    check(!env->dualSolver->hasIntegerCutBeenAdded(second),
        "an integer cut differing in a variable of small magnitude was taken for one already added");

    // The same point except for a difference of one in the variable of large magnitude, which the hashes do not see
    IntegerCut third = first;
    third.variableValues = { 999999999, 1, 0 };
    third.pointHashes = Utilities::calculateHashes(third.variableValues);

    check(!env->dualSolver->hasIntegerCutBeenAdded(third),
        "an integer cut differing in a variable of large magnitude was taken for one already added");

    // A fixed integer candidate is compared in the same way
    PrimalFixedNLPCandidate candidate;
    candidate.point = { 1000000000.0, 1.0, 0.0 };
    candidate.discreteVariablePointHashes = Utilities::calculateHashes(candidate.point);

    env->primalSolver->usedPrimalNLPCandidates.push_back(candidate);

    check(env->primalSolver->hasFixedNLPCandidateBeenTested(candidate.discreteVariablePointHashes),
        "a used candidate for the fixed integer search was not found again");

    VectorDouble otherPoint { 1000000000.0, 0.0, 0.0 };

    check(!env->primalSolver->hasFixedNLPCandidateBeenTested(Utilities::calculateHashes(otherPoint)),
        "a candidate differing in a variable of small magnitude was taken for one already used");

    return passed;
}

bool testFixedNLPCandidatesRoundDiscreteValues(ES_MIPSolver mipSolver)
{
    auto solver = makeSolver(mipSolver, ModelKind::Bounded, true);

    if(!solver)
    {
        std::cout << "Could not create problem for " << name(mipSolver) << '\n';
        return false;
    }

    auto env = solver->getEnvironment();
    env->results->createIteration();

    bool passed = true;

    auto check = [&](bool condition, const std::string& description)
    {
        if(!condition)
        {
            std::cout << name(mipSolver) << ": " << description << '\n';
            passed = false;
        }
    };

    // The binary variable is just below one, within the integer tolerance of a MIP solver
    auto used = env->primalSolver->createFixedNLPCandidate(
        { 0.5, 0.9999999 }, E_PrimalNLPSource::FirstSolution, 0.0, 0, PairIndexValue { -1, 0.0 });

    env->primalSolver->usedPrimalNLPCandidates.push_back(used);

    auto same = env->primalSolver->createFixedNLPCandidate(
        { 0.5, 1.0 }, E_PrimalNLPSource::FirstSolution, 0.0, 0, PairIndexValue { -1, 0.0 });

    check(env->primalSolver->hasFixedNLPCandidateBeenTested(same.discreteVariablePointHashes),
        "a candidate with a binary value just below one was not taken for the same integer combination as one");

    auto other = env->primalSolver->createFixedNLPCandidate(
        { 0.5, 0.0 }, E_PrimalNLPSource::FirstSolution, 0.0, 0, PairIndexValue { -1, 0.0 });

    check(!env->primalSolver->hasFixedNLPCandidateBeenTested(other.discreteVariablePointHashes),
        "a candidate with a binary value of zero was taken for the same integer combination as one");

    return passed;
}

std::vector<ES_MIPSolver> compiledSolvers()
{
    std::vector<ES_MIPSolver> solvers;
#ifdef HAS_CBC
    solvers.push_back(ES_MIPSolver::Cbc);
#endif
#ifdef HAS_CPLEX
    solvers.push_back(ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    solvers.push_back(ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_HIGHS
    solvers.push_back(ES_MIPSolver::Highs);
#endif
#ifdef HAS_SCIP
    solvers.push_back(ES_MIPSolver::SCIP);
#endif
    return solvers;
}

// The tests of the bookkeeping of the dual and primal solvers and of the results never solve a MIP problem. The MIP
// solver is only created when the problem is set, so these tests are run with one MIP solver
ES_MIPSolver anyCompiledSolver() { return compiledSolvers().front(); }

}

// After cuts of nonconvex constraints, the dual problem is no longer a relaxation. A dual bound from convex bounding is
// still global, but must not make the dual problem a relaxation again, and when it closes the gap, no reduction cut is
// added.
bool testConvexBoundingBoundKeepsDualProblemNonGlobal(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool minimize : { true, false })
    {
        auto solver = makeSolver(mipSolver, ModelKind::Bounded, minimize);

        if(!solver)
        {
            std::cout << "Could not create problem for " << name(mipSolver) << '\n';
            return false;
        }

        auto env = solver->getEnvironment();
        env->results->createIteration();
        std::string direction = minimize ? " (min)" : " (max)";

        env->results->solutionIsGlobal = false;

        // The objective value of x = -3, b = 1 is -3.75 when minimizing and 3.75 when maximizing
        env->primalSolver->addPrimalSolutionCandidate({ -3.0, 1.0 }, E_PrimalSolutionSource::NLPFixedIntegers, 0);
        env->primalSolver->checkPrimalSolutionCandidates();

        if(!env->results->hasPrimalSolution())
        {
            std::cout << name(mipSolver) << direction << ": the primal solution was not accepted\n";
            passed = false;
            continue;
        }

        const double convexBound = minimize ? -3.7505 : 3.7505;
        const double mainBound = minimize ? -3.7502 : 3.7502;

        env->results->setDualBound(convexBound, true);

        if(env->results->solutionIsGlobal)
        {
            std::cout << name(mipSolver) << direction
                      << ": a bound from convex bounding made the dual problem a relaxation again\n";
            passed = false;
        }

        // A later bound of the main dual problem is not global
        env->results->setDualBound(mainBound);

        if(std::abs(env->results->getGlobalDualBound() - convexBound) > 1e-10)
        {
            std::cout << name(mipSolver) << direction << ": the global dual bound is "
                      << env->results->getGlobalDualBound() << " instead of " << convexBound << '\n';
            passed = false;
        }

        if(!env->results->isAbsoluteObjectiveGapToleranceMet())
        {
            std::cout << name(mipSolver) << direction << ": the gap is not closed by the global dual bound\n";
            passed = false;
            continue;
        }

        auto taskIfTrue = std::make_shared<TaskAddPrimalReductionCut>(env, "True", "False");
        auto taskIfFalse = std::make_shared<TaskAddPrimalReductionCut>(env, "True", "False");
        env->tasks->clearTasks();
        env->tasks->addTask(taskIfTrue, "True");
        env->tasks->addTask(taskIfFalse, "False");

        double cutOff = env->dualSolver->cutOffToUse;
        int reductions = env->solutionStatistics.numberOfPrimalReductionsPerformed;

        TaskAddPrimalReductionCut(env, "True", "False").run();

        TaskPtr nextTask;
        env->tasks->getNextTask(nextTask);

        if(nextTask != taskIfFalse || env->dualSolver->cutOffToUse != cutOff
            || env->solutionStatistics.numberOfPrimalReductionsPerformed != reductions)
        {
            std::cout << name(mipSolver) << direction
                      << ": a reduction cut was added although the global dual bound closes the gap\n";
            passed = false;
        }
    }

    return passed;
}

// The convex bounding problem is a relaxation of the problem without a cutoff, so it being infeasible proves that the
// problem is infeasible, also when the dual problem is no longer a relaxation, unless variables have artificial bounds.
bool testInfeasibleConvexBoundingProvesInfeasibility(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool hasArtificialBound : { false, true })
    {
        auto solver = makeSolver(mipSolver, ModelKind::Infeasible, true);

        if(!solver)
        {
            std::cout << "Could not create problem for " << name(mipSolver) << '\n';
            return false;
        }

        auto env = solver->getEnvironment();
        std::string variant = hasArtificialBound ? " (artificial bound)" : "";

        // Satisfy the preconditions of the task without running a full solve
        env->solutionStatistics.numberOfHyperplanesWithConvexSource = 1;
        env->solutionStatistics.numberOfHyperplanesWithNonconvexSource = 1;
        solver->updateSetting("Dual.ConvexBounding.IdleIterations", 0);
        env->results->createIteration();
        env->results->solutionIsGlobal = false;

        if(hasArtificialBound)
            env->problem->allVariables.at(0)->properties.hasArtificialUpperBound = true;

        auto taskFinalize = std::make_shared<TaskAddPrimalReductionCut>(env, "FinalizeSolution", "FinalizeSolution");
        env->tasks->clearTasks();
        env->tasks->addTask(taskFinalize, "FinalizeSolution");

        TaskPerformConvexBounding(env).run();

        TaskPtr nextTask;
        bool hasNextTask = env->tasks->getNextTask(nextTask);
        bool isProven = env->results->isInfeasibilityProven;

        if(hasArtificialBound)
        {
            if(isProven || env->results->terminationReason != E_TerminationReason::NotTerminated)
            {
                std::cout << name(mipSolver) << variant
                          << ": an infeasible bounding problem with artificial bounds proved infeasibility\n";
                passed = false;
            }

            continue;
        }

        if(!isProven || env->results->terminationReason != E_TerminationReason::InfeasibleProblem || !hasNextTask
            || nextTask != taskFinalize)
        {
            std::cout << name(mipSolver) << ": an infeasible bounding problem did not terminate as infeasible\n";
            passed = false;
        }

        if(env->results->getModelReturnStatus() != E_ModelReturnStatus::InfeasibleGlobal)
        {
            std::cout << name(mipSolver) << ": the problem is not reported as globally infeasible\n";
            passed = false;
        }
    }

    return passed;
}

// An integer cut at a value strictly between the bounds of an integer variable adds two auxiliary variables to the dual
// problem. The relaxation strategy then switches the discrete variables off and on again, which must also handle them.
bool testIntegerCutVariablesSurviveRelaxation(ES_MIPSolver mipSolver)
{
    auto solver = std::shared_ptr<Solver>(createTestSolver());
    auto env = solver->getEnvironment();

    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // Minimize x - z with x in [0, 3] and the integer z in [0, 5], where x >= z / 2, with the optimum -2.5 at z = 5
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 3.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Integer, 0.0, 5.0);
    problem->add({ x, z });

    auto c1 = std::make_shared<LinearConstraint>("c1", 0.0, SHOT_DBL_MAX);
    c1->add(std::make_shared<LinearTerm>(1.0, x));
    c1->add(std::make_shared<LinearTerm>(-0.5, z));
    problem->add(c1);

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, z));
    problem->add(objective);
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not create problem for " << name(mipSolver) << '\n';
        return false;
    }

    env->results->usedMIPSolver = mipSolver;
    env->results->createIteration();

    auto backend = makeBackend(env, mipSolver);

    if(!backend->initializeProblem())
    {
        std::cout << "Could not initialize " << name(mipSolver) << '\n';
        return false;
    }

    TaskCreateMIPProblem(env, backend, env->reformulatedProblem, getMIPSolverCapabilities(mipSolver).value()).run();

    int zIndex = -1;

    for(auto& V : env->reformulatedProblem->allVariables)
    {
        if(V->name == "z")
            zIndex = V->getIndex();
    }

    // Excludes z = 2, which is strictly between the bounds of z
    IntegerCut cut;
    cut.variableIndexes = { zIndex };
    cut.variableValues = { 2 };

    try
    {
        if(!backend->createIntegerCut(cut))
        {
            std::cout << name(mipSolver) << ": the integer cut was not created\n";
            return false;
        }

        backend->activateDiscreteVariables(false);
        backend->activateDiscreteVariables(true);
        backend->setSolutionLimit(2100000000);

        auto status = backend->solveProblem();

        if(status != E_ProblemSolutionStatus::Optimal || std::abs(backend->getObjectiveValue() + 2.5) > 1e-6)
        {
            std::cout << name(mipSolver) << ": the problem with the integer cut was not solved to the optimum -2.5\n";
            return false;
        }
    }
    catch(std::exception& e)
    {
        std::cout << name(mipSolver) << ": switching the discrete variables after an integer cut failed: " << e.what()
                  << '\n';
        return false;
    }

    return true;
}

struct IntegerCutTestVariable
{
    std::string name;
    E_VariableType type;
    double lowerBound;
    double upperBound;
    double cost;
};

// Minimizes the costs of the variables and cuts off the given combinations of values one at a time. After each cut,
// the optimum must be the given value, so that the cut excludes exactly its combination
bool testIntegerCutsExcludeTheirCombination(ES_MIPSolver mipSolver,
    const std::vector<IntegerCutTestVariable>& variables, const std::vector<VectorInteger>& excludedCombinations,
    const VectorDouble& expectedObjectives, bool areAllVariablesBinary)
{
    auto solver = std::shared_ptr<Solver>(createTestSolver());
    auto env = solver->getEnvironment();

    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // Otherwise, presolve fixes the variables at their lower bounds, since the objective increases with them
    solver->updateSetting("Presolve.Monotonicity.Use", false);

    auto problem = std::make_shared<Problem>(env);
    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

    for(auto& V : variables)
    {
        auto variable = std::make_shared<Variable>(V.name, V.type, V.lowerBound, V.upperBound);
        problem->add(variable);
        objective->add(std::make_shared<LinearTerm>(V.cost, variable));
    }

    problem->add(objective);
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not create problem for " << name(mipSolver) << '\n';
        return false;
    }

    env->results->usedMIPSolver = mipSolver;
    env->results->createIteration();

    auto backend = makeBackend(env, mipSolver);

    if(!backend->initializeProblem())
    {
        std::cout << "Could not initialize " << name(mipSolver) << '\n';
        return false;
    }

    // HiGHS's callback checks the solution limit of the dual solver's MIP solver
    env->dualSolver->MIPSolver = backend;

    TaskCreateMIPProblem(env, backend, env->reformulatedProblem, getMIPSolverCapabilities(mipSolver).value()).run();
    backend->setTimeLimit(10.0);
    backend->setSolutionLimit(2100000000);

    VectorInteger indexes;

    for(auto& V : variables)
    {
        for(auto& R : env->reformulatedProblem->allVariables)
        {
            if(R->name == V.name)
                indexes.push_back(R->getIndex());
        }
    }

    for(size_t i = 0; i < excludedCombinations.size(); i++)
    {
        IntegerCut cut;
        cut.variableIndexes = indexes;
        cut.variableValues = excludedCombinations[i];
        cut.areAllVariablesBinary = areAllVariablesBinary;

        if(!backend->createIntegerCut(cut))
        {
            std::cout << name(mipSolver) << ": the integer cut was not created\n";
            return false;
        }

        auto status = backend->solveProblem();

        if(status != E_ProblemSolutionStatus::Optimal)
        {
            std::cout << name(mipSolver) << ": with " << i + 1 << " integer cuts, the status is "
                      << static_cast<int>(status) << " instead of optimal\n";
            return false;
        }

        if(std::abs(backend->getObjectiveValue() - expectedObjectives[i]) > 1e-6)
        {
            std::cout << name(mipSolver) << ": with " << i + 1 << " integer cuts, the objective value is "
                      << backend->getObjectiveValue() << " instead of " << expectedObjectives[i] << '\n';
            return false;
        }
    }

    return true;
}

// An integer cut for binary variables only excludes exactly its combination of values, also when some of the values are
// zero. The optimum of b1 + 2*b2 + 4*b3 is at (0, 0, 0), then at (1, 0, 0), (0, 1, 0) and (1, 1, 0).
bool testBinaryIntegerCutsExcludeTheirCombination(ES_MIPSolver mipSolver)
{
    std::vector<IntegerCutTestVariable> variables = { { "b1", E_VariableType::Binary, 0.0, 1.0, 1.0 },
        { "b2", E_VariableType::Binary, 0.0, 1.0, 2.0 }, { "b3", E_VariableType::Binary, 0.0, 1.0, 4.0 } };

    return testIntegerCutsExcludeTheirCombination(
        mipSolver, variables, { { 0, 0, 0 }, { 1, 0, 0 }, { 0, 1, 0 } }, { 1.0, 2.0, 3.0 }, true);
}

// An integer cut for general integer variables excludes exactly its combination of values, with values at the lower
// and upper bounds and between them. The optimum of z1 + 4*z2 + 16*b with z1 and z2 in {0, ..., 3} and the binary b is
// at (0, 0, 0), then at (1, 0, 0), (2, 0, 0), (3, 0, 0), (0, 1, 0) and (1, 1, 0).
bool testGeneralIntegerCutsExcludeTheirCombination(ES_MIPSolver mipSolver)
{
    std::vector<IntegerCutTestVariable> variables = { { "z1", E_VariableType::Integer, 0.0, 3.0, 1.0 },
        { "z2", E_VariableType::Integer, 0.0, 3.0, 4.0 }, { "b", E_VariableType::Binary, 0.0, 1.0, 16.0 } };

    return testIntegerCutsExcludeTheirCombination(mipSolver, variables,
        { { 0, 0, 0 }, { 1, 0, 0 }, { 2, 0, 0 }, { 3, 0, 0 }, { 0, 1, 0 } }, { 1.0, 2.0, 3.0, 4.0, 5.0 }, false);
}

enum class CutStrategy
{
    ESHMaxFunction,
    ESHIndividualConstraints,
    ECP
};

// A cut of a convex constraint is globally valid in any point, but a cut of a nonconvex constraint is not. ESH and ECP
// first generate cuts for the convex constraints only, and for the nonconvex ones only if that gives no cuts. With the
// root search on the max function, a nonconvex constraint can have a larger value than the convex ones in the external
// point, and its linearization must then not be selected as a global cut, or the dual bound is reported as valid and
// the solution as globally optimal. The interior and solution points are given directly, so the test does not depend
// on the solution path of a MIP solver.
bool testCutsAreGlobalOnlyForConvexConstraints(CutStrategy strategy, bool violateConvexConstraint)
{
    auto solver = std::shared_ptr<Solver>(createTestSolver());
    auto env = solver->getEnvironment();

    std::string description;

    switch(strategy)
    {
    case CutStrategy::ESHMaxFunction:
        description = "ESH, max function";
        break;
    case CutStrategy::ESHIndividualConstraints:
        description = "ESH, individual constraints";
        break;
    case CutStrategy::ECP:
        description = "ECP";
        break;
    }

    description += violateConvexConstraint ? ", convex constraint violated" : ", only nonconvex constraints violated";

    solver->updateSetting("Dual.ESH.Rootsearch.UseMaxFunction", strategy == CutStrategy::ESHMaxFunction);
    solver->updateSetting(
        "Model.Reformulation.Constraint.PartitionNonlinearTerms", static_cast<int>(ES_PartitionNonlinearSums::Never));
    // Bound tightening on the nonconvex constraints would move the solution points below outside the variable bounds,
    // and the bounds from optimality-based bound tightening make the convex constraint redundant
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    solver->updateSetting("Presolve.RedundantConstraints.Use", false);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // Maximize x + y with x, y in [0, 3] subject to the convex exp(x) + exp(y) <= 4 and the nonconvex x * exp(y) <= 0.5
    // and y * exp(x) <= 0.5
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 3.0);
    problem->add({ x, y });

    auto variable = [](const VariablePtr& V) { return std::make_shared<ExpressionVariable>(V); };
    auto exponential = [&](const VariablePtr& V) { return std::make_shared<ExpressionExp>(variable(V)); };

    problem->add(std::make_shared<NonlinearConstraint>(
        "convex", std::make_shared<ExpressionSum>(exponential(x), exponential(y)), SHOT_DBL_MIN, 4.0));
    problem->add(std::make_shared<NonlinearConstraint>(
        "nonconvex1", std::make_shared<ExpressionProduct>(variable(x), exponential(y)), SHOT_DBL_MIN, 0.5));
    problem->add(std::make_shared<NonlinearConstraint>(
        "nonconvex2", std::make_shared<ExpressionProduct>(variable(y), exponential(x)), SHOT_DBL_MIN, 0.5));

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(objective);
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << description << ": could not create problem\n";
        return false;
    }

    // The points below are given in x and y only
    if(env->reformulatedProblem->properties.numberOfVariables != 2)
    {
        std::cout << description << ": the reformulated problem has "
                  << env->reformulatedProblem->properties.numberOfVariables << " variables instead of 2\n";
        return false;
    }

    env->results->createIteration();

    // All three constraints are violated in (1.5, 1.5). The root search on the convex constraint ends near
    // (ln 2, ln 2), where the value of both nonconvex constraints is about 0.89 and that of the convex one about 0.
    // In (1, 0.2) only the nonconvex constraints are violated, and the convex one is fulfilled on the whole line
    // segment from the origin.
    SolutionPoint solutionPoint;
    solutionPoint.point = violateConvexConstraint ? VectorDouble { 1.5, 1.5 } : VectorDouble { 1.0, 0.2 };

    if(strategy == CutStrategy::ECP)
    {
        TaskSelectHyperplanesECP(env).run({ solutionPoint });
    }
    else
    {
        TaskInitializeRootsearch(env).run();

        // The origin is strictly inside all three constraints
        auto interiorPoint = std::make_shared<InteriorPoint>();
        interiorPoint->point = { 0.0, 0.0 };
        env->dualSolver->interiorPts.push_back(interiorPoint);

        TaskSelectHyperplanesESH(env).run({ solutionPoint });
    }

    bool passed = true;
    int numberOfHyperplanes = 0;

    for(auto& HP : env->dualSolver->hyperplaneWaitingList)
    {
        auto hyperplane = std::dynamic_pointer_cast<ConstraintHyperplane>(HP);

        if(!hyperplane)
            continue;

        numberOfHyperplanes++;

        bool isConvex = hyperplane->sourceConstraint->properties.convexity <= E_Convexity::Convex;

        if(isConvex != violateConvexConstraint)
        {
            std::cout << description << ": a cut of the " << (isConvex ? "convex" : "nonconvex") << " constraint "
                      << hyperplane->sourceConstraint->name << " was generated\n";
            passed = false;
        }

        if(hyperplane->isGlobal != isConvex)
        {
            std::cout << description << ": a cut of the " << (isConvex ? "convex" : "nonconvex") << " constraint "
                      << hyperplane->sourceConstraint->name << " is " << (hyperplane->isGlobal ? "" : "not ")
                      << "marked as global\n";
            passed = false;
        }
    }

    if(numberOfHyperplanes == 0)
    {
        std::cout << description << ": no cuts were generated\n";
        passed = false;
    }

    return passed;
}

// Without bound tightening, the initial polyhedral outer approximation of x^2/y <= z generates cuts close to y = 0,
// where their coefficients are very large. Unless they are scaled, the MIP solver can return a solution of the first
// dual problem that is not optimal, and the solution is then taken as globally optimal.
bool testInitialPOACutsWithLargeCoefficients(ES_MIPSolver mipSolver)
{
    const double expectedObjective = -1.2071067837918394;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Termination.TimeLimit", 30.0);
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    solver->updateSetting("Presolve.InitialPOA.Use", true);

    if(!solver->setProblem("data/instances/minlp_tests_jl/nlp-cvx_204_010.jl.nl") || !solver->solveProblem())
    {
        std::cout << name(mipSolver) << ": could not solve the problem\n";
        return false;
    }

    double primalBound = solver->getPrimalBound();
    double dualBound = solver->getGlobalDualBound();

    if(dualBound > expectedObjective + 1e-3 || std::abs(primalBound - expectedObjective) > 1e-2)
    {
        std::cout << name(mipSolver) << ": the bounds [" << dualBound << ", " << primalBound
                  << "] do not agree with the optimum " << expectedObjective << '\n';
        return false;
    }

    return true;
}

// With Dual.MIP.UpdateObjectiveBounds, the bounds of the objective variable in the dual problem, which is minimized,
// are updated with the dual and primal bounds, which for a maximization problem are those of the maximized objective
bool testUpdatedObjectiveBounds(ES_MIPSolver mipSolver, const std::string& filename, double expectedObjective)
{
    auto solver = createTestSolver();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Termination.TimeLimit", 30.0);
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Dual.MIP.UpdateObjectiveBounds", true);

    if(!solver->setProblem(filename) || !solver->solveProblem())
    {
        std::cout << name(mipSolver) << ", " << filename << ": could not solve the problem\n";
        return false;
    }

    double primalBound = solver->getPrimalBound();

    if(std::abs(primalBound - expectedObjective) > 1e-2)
    {
        std::cout << name(mipSolver) << ", " << filename << ": the primal bound " << primalBound
                  << " is not the optimum " << expectedObjective << '\n';
        return false;
    }

    return true;
}

// A MIP solver may return a value slightly below a lower bound of zero, within its feasibility tolerance. When the
// variable is the denominator of a nonlinear constraint, the constraint is then fulfilled by a large margin, so the
// point would be accepted as a primal solution and no cut would be generated. Projected onto the bounds, it violates
// the constraint.
bool testPointsAreProjectedOntoVariableBounds(ES_MIPSolver mipSolver)
{
    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    if(!solver->setProblem("data/instances/minlp_tests_jl/nlp-cvx_204_010.jl.nl"))
    {
        std::cout << "Could not read the problem\n";
        return false;
    }

    auto problem = solver->getEnvironment()->reformulatedProblem;

    bool passed = true;

    auto check = [&](bool condition, const std::string& description)
    {
        if(!condition)
        {
            std::cout << name(mipSolver) << ": " << description << '\n';
            passed = false;
        }
    };

    // The point of the relaxation where the variable in the denominator is below its lower bound of zero
    VectorDouble point { 0.707105225075729, 0.707108337327129, -7.9853901269189e-11 };

    // Backends without quadratic constraint support introduce auxiliary variables for the square terms.
    // Their defining constraints are fulfilled at equality after augmenting the point.
    problem->augmentAuxiliaryVariableValues(point);

    auto unprojected = problem->getMaxNumericConstraintValue(point, problem->nonlinearConstraints);

    check(unprojected.normalizedValue <= 0.0,
        "the nonlinear constraint is not fulfilled before the projection, so the test does not cover the case");

    problem->projectOntoVariableBounds(point);

    check(point[0] == 0.707105225075729 && point[1] == 0.707108337327129,
        "values within the variable bounds were changed by the projection");
    check(point[2] == 0.0, "the value below the lower bound was not projected onto the bound");

    auto projected = problem->getMaxNumericConstraintValue(point, problem->nonlinearConstraints);

    // The constraint is infinite at the bound, which also fails a test for fulfillment if it is NaN
    check(!(projected.normalizedValue <= 0.0), "the projected point fulfills the nonlinear constraint");

    return passed;
}

bool testInfeasibilityWithArtificialBounds(ES_MIPSolver mipSolver)
{
    for(bool upperBound : { false, true })
    {
        auto solver = std::shared_ptr<Solver>(createTestSolver());
        auto env = solver->getEnvironment();
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        solver->updateSetting("Presolve.InitialPOA.Use", false);
        solver->updateSetting("Termination.TimeLimit", 5.0);

        // The feasible point is beyond an artificial integer bound, and no incumbent or cutoff is available.
        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -1.0, 1.0);
        x->properties.hasArtificialLowerBound = !upperBound;
        x->properties.hasArtificialUpperBound = upperBound;
        problem->add(x);
        double sign = upperBound ? 1.0 : -1.0;
        auto constraint = std::make_shared<LinearConstraint>("outside_artificial_bound", 2.0, SHOT_DBL_MAX);
        constraint->add(std::make_shared<LinearTerm>(sign, x));
        problem->add(constraint);
        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(sign, x));
        problem->add(objective);
        problem->finalize();

        if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution()
            || std::abs(solver->getPrimalBound() - 2.0) > 1e-6 || std::abs(solver->getGlobalDualBound() - 2.0) > 1e-6
            || env->problem->hasArtificialBounds()
            || solver->getModelReturnStatus() != E_ModelReturnStatus::OptimalGlobal)
        {
            std::cout << name(mipSolver) << ": an artificial bound prevented finding the optimum beyond it\n";
            return false;
        }
    }

    // If artificial bounds remain at termination, infeasibility of the restricted dual problem proves nothing.
    for(bool artificialBound : { false, true })
    {
        auto solver = makeSolver(mipSolver, ModelKind::Infeasible, true);
        if(!solver)
            return false;
        auto env = solver->getEnvironment();
        env->problem->allVariables.at(0)->properties.hasArtificialUpperBound = artificialBound;
        env->results->createIteration();
        env->results->getCurrentIteration()->solutionStatus = E_ProblemSolutionStatus::Infeasible;
        auto finalize = std::make_shared<TaskAddPrimalReductionCut>(env, "Finalize", "Finalize");
        env->tasks->clearTasks();
        env->tasks->addTask(finalize, "Finalize");
        TaskCheckIterationError(env, "Finalize", "").run();

        auto expected = artificialBound ? E_TerminationReason::NumericIssues : E_TerminationReason::InfeasibleProblem;
        if(solver->getTerminationReason() != expected)
        {
            std::cout << name(mipSolver) << ": incorrect infeasibility conclusion with artificial bound "
                      << artificialBound << '\n';
            return false;
        }
    }

    return true;
}

// The artificial bounds of integer variables are removed when a dual solution is at one of them. Bounds derived from
// them in bound tightening would remain, and cut off an optimum beyond them.
bool testNoBoundsAreDerivedFromArtificialBounds(ES_MIPSolver mipSolver)
{
    bool passed = true;

    auto check = [&](bool condition, const std::string& description)
    {
        if(!condition)
        {
            std::cout << name(mipSolver) << ": " << description << '\n';
            passed = false;
        }
    };

    for(bool hasNonlinearConstraint : { false, true })
    {
        // Minimize x + 2z with y1 = x + 10, y2 = x + y1, x >= -600 from 2x - v >= -1200 with 0 <= v, and
        // z >= exp(-y2/100 - 5), where all integer variables have the artificial bounds [-100, 100]
        auto solver = std::shared_ptr<Solver>(createTestSolver());
        auto env = solver->getEnvironment();
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);
        solver->updateSetting("Termination.TimeLimit", 20.0);

        auto problem = std::make_shared<Problem>(env);

        auto addArtificiallyBounded = [&](const std::string& variableName)
        {
            auto variable = std::make_shared<Variable>(variableName, E_VariableType::Integer, -100.0, 100.0);
            variable->properties.hasArtificialLowerBound = true;
            variable->properties.hasArtificialUpperBound = true;
            problem->add(variable);
            return (variable);
        };

        auto x = addArtificiallyBounded("x");
        auto y1 = addArtificiallyBounded("y1");
        auto y2 = addArtificiallyBounded("y2");
        auto v = std::make_shared<Variable>("v", E_VariableType::Real, 0.0, 1.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 1000.0);
        problem->add(v);
        problem->add(z);

        auto addLinearConstraint = [&](const std::string& constraintName, double lhs, double rhs,
                                       const std::vector<std::pair<double, VariablePtr>>& terms)
        {
            auto constraint = std::make_shared<LinearConstraint>(constraintName, lhs, rhs);

            for(auto& [coefficient, variable] : terms)
                constraint->add(std::make_shared<LinearTerm>(coefficient, variable));

            problem->add(constraint);
        };

        addLinearConstraint("sum1", 10.0, 10.0, { { 1.0, y1 }, { -1.0, x } });
        addLinearConstraint("sum2", 0.0, 0.0, { { 1.0, y2 }, { -1.0, x }, { -1.0, y1 } });
        addLinearConstraint("lower", -1200.0, SHOT_DBL_MAX, { { 2.0, x }, { -1.0, v } });

        if(hasNonlinearConstraint)
        {
            auto argument = std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionConstant>(-0.01), std::make_shared<ExpressionVariable>(y2)),
                std::make_shared<ExpressionConstant>(-5.0));
            auto constraint = std::make_shared<NonlinearConstraint>(
                "exponential", std::make_shared<ExpressionExp>(argument), SHOT_DBL_MIN, 0.0);
            constraint->add(std::make_shared<LinearTerm>(-1.0, z));
            problem->add(constraint);
        }

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        objective->add(std::make_shared<LinearTerm>(2.0, z));
        problem->add(objective);
        problem->finalize();

        // The optimum by enumeration
        double optimum = SHOT_DBL_MAX;

        for(int value = -600; value <= 100; value++)
        {
            double zValue = hasNonlinearConstraint ? std::exp(-0.01 * (2.0 * value + 10.0) - 5.0) : 0.0;

            if(zValue <= 1000.0)
                optimum = std::min(optimum, value + 2.0 * zValue);
        }

        check(solver->setProblem(problem), "the problem could not be set");

        for(auto& P : { env->problem, env->reformulatedProblem })
        {
            auto y1Bound = P->getVariable(y1->getIndex())->getBound();
            auto y2Bound = P->getVariable(y2->getIndex())->getBound();
            check(y1Bound.l() <= -100.0 && y1Bound.u() >= 100.0 && y2Bound.l() <= -100.0 && y2Bound.u() >= 100.0,
                "a bound of an integer variable was derived from the artificial bound of another");
        }

        check(solver->solveProblem() && solver->hasPrimalSolution(), "no solution was found");
        check(std::abs(solver->getPrimalBound() - optimum) < 1e-2,
            "the primal bound is " + std::to_string(solver->getPrimalBound()) + " and not " + std::to_string(optimum));
        check(solver->getGlobalDualBound() <= optimum + 1e-2, "the dual bound is past the optimum");
    }

    // A bound that does not depend on an artificial one still replaces it: x <= 40 gives y <= 50
    {
        auto solver = std::shared_ptr<Solver>(createTestSolver());
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -100.0, 40.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Integer, -100.0, 100.0);
        x->properties.hasArtificialLowerBound = true;
        y->properties.hasArtificialLowerBound = true;
        y->properties.hasArtificialUpperBound = true;
        problem->add(x);
        problem->add(y);

        auto constraint = std::make_shared<LinearConstraint>("sum", 10.0, 10.0);
        constraint->add(std::make_shared<LinearTerm>(1.0, y));
        constraint->add(std::make_shared<LinearTerm>(-1.0, x));
        problem->add(constraint);

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<LinearTerm>(1.0, y));
        problem->add(objective);
        problem->finalize();

        FeasibilityBasedBoundTightening::run(problem);

        check(
            y->upperBound == 50.0 && !y->properties.hasArtificialUpperBound && y->properties.hasUpperBoundBeenTightened,
            "a valid bound did not replace the artificial one");
        check(y->lowerBound == -100.0 && y->properties.hasArtificialLowerBound
                && !y->properties.hasLowerBoundBeenTightened && x->lowerBound == -100.0
                && x->properties.hasArtificialLowerBound,
            "the artificial lower bounds were not given back");
        check(problem->getVariableLowerBounds()[y->getIndex()] == -100.0
                && problem->getVariableUpperBounds()[y->getIndex()] == 50.0,
            "the bound vectors of the problem were not updated");
    }

    // A bound beyond the artificial ones is not applied, so that the variable keeps a domain until they are removed
    {
        auto solver = std::shared_ptr<Solver>(createTestSolver());
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -100.0, 100.0);
        x->properties.hasArtificialLowerBound = true;
        x->properties.hasArtificialUpperBound = true;
        problem->add(x);

        auto constraint = std::make_shared<LinearConstraint>("beyond", SHOT_DBL_MIN, -600.0);
        constraint->add(std::make_shared<LinearTerm>(2.0, x));
        problem->add(constraint);

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);
        problem->finalize();

        FeasibilityBasedBoundTightening::run(problem);

        check(x->lowerBound == -100.0 && x->upperBound == 100.0 && x->properties.hasArtificialLowerBound
                && x->properties.hasArtificialUpperBound,
            "a bound beyond the artificial ones was applied");
    }

    return passed;
}

// The artificial bounds of integer variables can be removed during the solution, so a function that is only convex
// within them must not be regarded as convex.
bool testConvexityDoesNotDependOnArtificialBounds(ES_MIPSolver mipSolver)
{
    bool passed = true;

    auto check = [&](bool condition, const std::string& description)
    {
        if(!condition)
        {
            std::cout << name(mipSolver) << ": " << description << '\n';
            passed = false;
        }
    };

    // The optimum is at x = -600, in the concave part of the powers, and has a value of about -178
    auto f = [](double x) { return (std::pow(0.01 * x + 1.5, 3.0) + std::pow(0.01 * x + 1.4, 3.0)); };
    double optimum = SHOT_DBL_MAX;

    for(int value = -600; value <= 100; value++)
        optimum = std::min(optimum, f(value) - 0.018 * value);

    for(bool isArtificial : { true, false })
    {
        // Minimize y - 0.018x with y >= (0.01x + 1.5)^3 + (0.01x + 1.4)^3 and x >= -600 from 2x - v >= -1200, where the
        // powers are only convex for x >= -140. The lower bound -100 of x is either artificial or a bound of the
        // problem.
        auto solver = std::shared_ptr<Solver>(createTestSolver());
        auto env = solver->getEnvironment();
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Termination.TimeLimit", isArtificial ? 3.0 : 30.0);

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -100.0, 100.0);
        x->properties.hasArtificialLowerBound = isArtificial;
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1000.0, 1000.0);
        auto v = std::make_shared<Variable>("v", E_VariableType::Real, 0.0, 1.0);
        problem->add(x);
        problem->add(y);
        problem->add(v);

        auto createCube = [&](double constant)
        {
            auto base = std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionConstant>(0.01), std::make_shared<ExpressionVariable>(x)),
                std::make_shared<ExpressionConstant>(constant));
            return (std::make_shared<ExpressionPower>(base, std::make_shared<ExpressionConstant>(3.0)));
        };

        auto powers = std::make_shared<NonlinearConstraint>(
            "powers", std::make_shared<ExpressionSum>(createCube(1.5), createCube(1.4)), SHOT_DBL_MIN, 0.0);
        powers->add(std::make_shared<LinearTerm>(-1.0, y));
        problem->add(powers);

        auto lower = std::make_shared<LinearConstraint>("lower", -1200.0, SHOT_DBL_MAX);
        lower->add(std::make_shared<LinearTerm>(2.0, x));
        lower->add(std::make_shared<LinearTerm>(-1.0, v));
        problem->add(lower);

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, y));
        objective->add(std::make_shared<LinearTerm>(-0.018, x));
        problem->add(objective);
        problem->finalize();

        check(x->lowerBound == -100.0 && x->properties.hasArtificialLowerBound == isArtificial,
            "the bound was not given back after the convexity was determined");

        check(solver->setProblem(problem), "the problem could not be set");

        auto expected = isArtificial ? E_ProblemConvexity::Nonconvex : E_ProblemConvexity::Convex;

        for(auto& P : { env->problem, env->reformulatedProblem })
            check(P->properties.convexity == expected,
                isArtificial ? "a problem that is only convex within an artificial bound was regarded as convex"
                             : "a problem that is convex within its bounds was not regarded as convex");

        solver->solveProblem();

        if(isArtificial)
            check(solver->getGlobalDualBound() <= optimum + 1e-2,
                "the dual bound " + std::to_string(solver->getGlobalDualBound()) + " is past the optimum "
                    + std::to_string(optimum));
        else
            check(solver->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal,
                "the convex problem was not solved to optimality");
    }

    // The convexity of signomial terms is stored when they are added, i.e., with the artificial bounds: x1^3 + x2^3
    // is only convex for nonnegative variables
    for(bool isArtificial : { true, false })
    {
        auto solver = std::shared_ptr<Solver>(createTestSolver());
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = std::make_shared<Problem>(env);
        SignomialTerms terms;

        for(auto variableName : { "x1", "x2" })
        {
            auto variable = std::make_shared<Variable>(variableName, E_VariableType::Integer, 1.0, 100.0);
            variable->properties.hasArtificialLowerBound = isArtificial;
            problem->add(variable);
            terms.add(std::make_shared<SignomialTerm>(
                1.0, SignomialElements { std::make_shared<SignomialElement>(variable, 3.0) }));
        }

        check(terms.getConvexity() == E_Convexity::Convex, "the terms are not convex within the bounds");

        auto constraint = std::make_shared<NonlinearConstraint>("signomial", SHOT_DBL_MIN, 1000.0);
        constraint->add(terms);
        problem->add(constraint);

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, problem->allVariables[0]));
        problem->add(objective);
        problem->finalize();

        check((constraint->properties.convexity == E_Convexity::Convex) == !isArtificial,
            "the convexity of signomial terms depends on an artificial bound");
    }

    return passed;
}

// The artificial bounds of integer variables can be removed during the solution, so a point beyond them that is
// feasible in the problem must also be feasible in the reformulated problem, except for the bounds of the variables
// themselves.
bool testReformulationDoesNotDependOnArtificialBounds(ES_MIPSolver mipSolver)
{
    bool passed = true;

    for(bool useAllReformulations : { false, true })
    {
        auto check = [&](bool condition, const std::string& description)
        {
            if(!condition)
            {
                std::cout << name(mipSolver) << (useAllReformulations ? " with all reformulations: " : ": ")
                          << description << '\n';
                passed = false;
            }
        };

        auto solver = std::shared_ptr<Solver>(createTestSolver());
        auto env = solver->getEnvironment();
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        if(useAllReformulations)
        {
            for(std::string function : { "Constraint", "ObjectiveFunction" })
            {
                for(std::string terms : { "PartitionNonlinearTerms", "PartitionQuadraticTerms" })
                    solver->updateSetting("Model.Reformulation." + function + "." + terms,
                        static_cast<int>(ES_PartitionNonlinearSums::Always));
            }

            solver->updateSetting(
                "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
            solver->updateSetting("Model.Reformulation.Quadratics.ExtractStrategy",
                static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractToEqualityConstraintIfNonconvex));
            solver->updateSetting("Model.Reformulation.Bilinear.AddConvexEnvelope", true);
        }

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -10.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Integer, -10.0, 10.0);
        auto p = std::make_shared<Variable>("p", E_VariableType::Integer, 1.0, 10.0);
        auto q = std::make_shared<Variable>("q", E_VariableType::Integer, 1.0, 10.0);
        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, -1e7, 1e7);

        for(auto& V : { x, y })
        {
            V->properties.hasArtificialLowerBound = true;
            V->properties.hasArtificialUpperBound = true;
        }

        for(auto& V : { p, q })
            V->properties.hasArtificialUpperBound = true;

        for(auto& V : { x, y, p, q, b, z })
            problem->add(V);

        VectorDouble point { -50.0, 60.0, 70.0, 80.0, 1.0, 1e6 };

        auto createSum = [&](double firstCoefficient, double secondCoefficient)
        {
            return (std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionConstant>(firstCoefficient), std::make_shared<ExpressionVariable>(x)),
                std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionConstant>(secondCoefficient), std::make_shared<ExpressionVariable>(y))));
        };

        // exp(-0.1x + 0.01y) + exp(0.01x + 0.1y) <= z
        auto exponentials = std::make_shared<NonlinearConstraint>("exponentials",
            std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(createSum(-0.1, 0.01)),
                std::make_shared<ExpressionExp>(createSum(0.01, 0.1))),
            SHOT_DBL_MIN, 0.0);
        exponentials->add(std::make_shared<LinearTerm>(-1.0, z));
        problem->add(exponentials);

        // |x + y| + |x - 2y| >= 100, where the absolute values also need upper bounds
        problem->add(std::make_shared<NonlinearConstraint>("absolute",
            std::make_shared<ExpressionSum>(std::make_shared<ExpressionAbs>(createSum(1.0, 1.0)),
                std::make_shared<ExpressionAbs>(createSum(1.0, -2.0))),
            100.0, SHOT_DBL_MAX));

        // bx + by + xy + x^2 + y^2 <= z
        auto quadratic = std::make_shared<QuadraticConstraint>("quadratic", SHOT_DBL_MIN, 0.0);
        quadratic->add(std::make_shared<QuadraticTerm>(1.0, b, x));
        quadratic->add(std::make_shared<QuadraticTerm>(1.0, b, y));
        quadratic->add(std::make_shared<QuadraticTerm>(1.0, x, y));
        quadratic->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        quadratic->add(std::make_shared<QuadraticTerm>(1.0, y, y));
        quadratic->add(std::make_shared<LinearTerm>(-1.0, z));
        problem->add(quadratic);

        // p^1.5 + p^1.2 q^1.2 <= z and -p^0.5 q^0.3 <= -2
        auto createSignomial = [&](double coefficient, double firstPower, double secondPower)
        {
            SignomialElements elements { std::make_shared<SignomialElement>(p, firstPower) };

            if(secondPower != 0.0)
                elements.push_back(std::make_shared<SignomialElement>(q, secondPower));

            return (std::make_shared<SignomialTerm>(coefficient, elements));
        };

        auto signomials = std::make_shared<NonlinearConstraint>("signomials", SHOT_DBL_MIN, 0.0);
        signomials->add(createSignomial(1.0, 1.5, 0.0));
        signomials->add(createSignomial(1.0, 1.2, 1.2));
        signomials->add(std::make_shared<LinearTerm>(-1.0, z));
        problem->add(signomials);

        auto product = std::make_shared<NonlinearConstraint>("product", SHOT_DBL_MIN, -2.0);
        product->add(createSignomial(-1.0, 0.5, 0.3));
        problem->add(product);

        // Minimize z + exp(0.1x) + exp(-0.1x + 0.01y)
        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, z));
        objective->add(std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(createSum(0.1, 0.0)),
            std::make_shared<ExpressionExp>(createSum(-0.1, 0.01))));
        problem->add(objective);
        problem->finalize();

        for(auto& C : problem->numericConstraints)
            check(C->isFulfilled(point), "the point is not feasible in the constraint " + C->name);

        check(solver->setProblem(problem), "the problem could not be set");

        auto reformulated = env->reformulatedProblem;

        for(auto& V : { x, y, p, q })
        {
            for(auto& P : { env->problem, reformulated })
            {
                auto bound = P->getVariable(V->getIndex())->getBound();
                check(bound.l() == V->lowerBound && bound.u() == 10.0,
                    "the bounds of " + V->name + " were not given back after the reformulation");
            }
        }

        reformulated->augmentAuxiliaryVariableValues(point);
        check(point.size() > 6, "no auxiliary variables were created");

        for(auto& V : reformulated->auxiliaryVariables)
        {
            double value = point[V->getIndex()];
            double tolerance = 1e-6 * std::max(1.0, std::abs(value));
            check(value >= V->lowerBound - tolerance && value <= V->upperBound + tolerance,
                "the value " + std::to_string(value) + " of " + V->name + " is not within its bounds ["
                    + std::to_string(V->lowerBound) + ", " + std::to_string(V->upperBound) + "]");
        }

        for(auto& C : reformulated->numericConstraints)
        {
            auto value = C->calculateNumericValue(point);
            check(value.error <= 1e-6 * std::max(1.0, std::abs(value.functionValue)),
                "the point is not feasible in the reformulated constraint " + C->name + " with the error "
                    + std::to_string(value.error));
        }
    }

    return passed;
}

// The optimal solution is beyond the artificial bounds of an integer variable, or there is no feasible point within
// them. When they have been removed, the exponential functions are not finite in the solutions of the dual problem.
bool testOptimumBeyondArtificialBounds(ES_MIPSolver mipSolver)
{
    bool passed = true;

    // The strategy is only used by the solvers that support both
    for(auto strategy : { ES_TreeStrategy::SingleTree, ES_TreeStrategy::MultiTree })
    {
        for(bool isFeasibleWithinBounds : { true, false })
        {
            for(auto direction : { E_ObjectiveFunctionDirection::Minimize, E_ObjectiveFunctionDirection::Maximize })
            {
                auto solver = std::shared_ptr<Solver>(createTestSolver());
                auto env = solver->getEnvironment();
                solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
                solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
                solver->updateSetting("Dual.TreeStrategy", static_cast<int>(strategy));
                solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms",
                    static_cast<int>(ES_PartitionNonlinearSums::Never));
                solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
                solver->updateSetting("Termination.TimeLimit", 5.0);

                auto problem = std::make_shared<Problem>(env);
                auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -1000.0, 1000.0);
                auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 1.0);
                x->properties.hasArtificialLowerBound = true;
                x->properties.hasArtificialUpperBound = true;
                problem->add({ x, w });

                // x + w >= -6000 or x + w <= -7000
                auto constraint = std::make_shared<LinearConstraint>("sum",
                    isFeasibleWithinBounds ? -6000.0 : SHOT_DBL_MIN, isFeasibleWithinBounds ? SHOT_DBL_MAX : -7000.0);
                constraint->add(std::make_shared<LinearTerm>(1.0, x));
                constraint->add(std::make_shared<LinearTerm>(1.0, w));
                problem->add(constraint);

                // Minimize exp(-0.001x - 3) + exp(0.0005x) + 0.001x + w, or maximize the negative of it
                double sign = (direction == E_ObjectiveFunctionDirection::Minimize) ? 1.0 : -1.0;

                auto createExponential = [&](double coefficient, double constant) -> NonlinearExpressionPtr
                {
                    return (std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(sign),
                        std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(
                            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(coefficient),
                                std::make_shared<ExpressionVariable>(x)),
                            std::make_shared<ExpressionConstant>(constant)))));
                };

                auto objective = std::make_shared<NonlinearObjectiveFunction>(direction);
                objective->add(std::make_shared<LinearTerm>(sign * 0.001, x));
                objective->add(std::make_shared<LinearTerm>(sign, w));
                objective->add(
                    std::make_shared<ExpressionSum>(createExponential(-0.001, -3.0), createExponential(0.0005, 0.0)));
                problem->add(objective);
                problem->updateProperties();
                problem->finalize();

                // The function is convex, so the best value is found by going through the feasible integer values
                // with w = 0
                double optimum = SHOT_DBL_MAX;

                for(int value = isFeasibleWithinBounds ? -6000 : -9000;
                    value <= (isFeasibleWithinBounds ? 6000 : -7000); value++)
                    optimum
                        = std::min(optimum, std::exp(-0.001 * value - 3.0) + std::exp(0.0005 * value) + 0.001 * value);

                optimum *= sign;

                bool isSolved = solver->setProblem(problem) && solver->solveProblem() && solver->hasPrimalSolution();

                bool isOptimal = isSolved && std::abs(solver->getPrimalBound() - optimum) < 0.01
                    && std::abs(solver->getGlobalDualBound() - optimum) < 0.01
                    && solver->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal;

                if(!isOptimal)
                {
                    std::cout << name(mipSolver) << (sign > 0.0 ? ", minimization" : ", maximization")
                              << (strategy == ES_TreeStrategy::SingleTree ? ", single-tree" : ", multi-tree")
                              << (isFeasibleWithinBounds ? "" : " without feasible points within the bounds")
                              << ": the bounds are " << solver->getGlobalDualBound() << " and "
                              << solver->getPrimalBound() << " instead of " << optimum << '\n';
                    passed = false;
                }
            }
        }
    }

    // Not solved correctly by the MIP solver of HiGHS, and CPLEX can end with an error
    if(mipSolver == ES_MIPSolver::Highs || mipSolver == ES_MIPSolver::Cplex)
        return passed;

    // Without its artificial bounds, the badly scaled dual problem can wrongly be reported as infeasible:
    // minimize y + 5e-10x subject to exp(-5e-10x - 5) <= y and x >= -1.4e10, where the optimal value is -4
    auto solver = std::shared_ptr<Solver>(createTestSolver());
    auto env = solver->getEnvironment();
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Termination.TimeLimit", 5.0);

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -2e9, 2e9);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
    x->properties.hasArtificialLowerBound = true;
    x->properties.hasArtificialUpperBound = true;
    problem->add({ x, y });

    auto exponential = std::make_shared<NonlinearConstraint>("exponential",
        std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionConstant>(-5e-10), std::make_shared<ExpressionVariable>(x)),
            std::make_shared<ExpressionConstant>(-5.0))),
        SHOT_DBL_MIN, 0.0);
    exponential->add(std::make_shared<LinearTerm>(-1.0, y));
    problem->add(exponential);

    auto lowerLimit = std::make_shared<LinearConstraint>("limit", -1.4e10, SHOT_DBL_MAX);
    lowerLimit->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(lowerLimit);

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, y));
    objective->add(std::make_shared<LinearTerm>(5e-10, x));
    problem->add(objective);
    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution()
        || std::abs(solver->getPrimalBound() + 4.0) > 0.01 || std::abs(solver->getGlobalDualBound() + 4.0) > 0.01)
    {
        std::cout << name(mipSolver) << ", badly scaled problem: the bounds are " << solver->getGlobalDualBound()
                  << " and " << solver->getPrimalBound() << " instead of -4\n";
        passed = false;
    }

    return passed;
}

// The dual problem is unbounded when the artificial bounds of two integer variables that share a constraint have been
// removed, and the problems solved to find a point for cuts must neither fail nor give an invalid dual bound
bool testUnboundedDualProblemWithNonlinearObjective(ES_MIPSolver mipSolver)
{
    bool passed = true;

    // The strategy is only used by the solvers that support both
    for(auto strategy : { ES_TreeStrategy::SingleTree, ES_TreeStrategy::MultiTree })
    {
        for(double sign : { 1.0, -1.0 })
        {
            auto solver = std::shared_ptr<Solver>(createTestSolver());
            auto env = solver->getEnvironment();
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
            solver->updateSetting("Dual.TreeStrategy", static_cast<int>(strategy));
            solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms",
                static_cast<int>(ES_PartitionNonlinearSums::Never));
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Termination.TimeLimit", 5.0);

            auto problem = std::make_shared<Problem>(env);
            auto x = std::make_shared<Variable>("x", E_VariableType::Integer, -1000.0, 1000.0);
            auto z = std::make_shared<Variable>("z", E_VariableType::Integer, -1000.0, 1000.0);
            auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 1.0);

            for(auto& V : { x, z })
            {
                V->properties.hasArtificialLowerBound = true;
                V->properties.hasArtificialUpperBound = true;
            }

            problem->add({ x, z, w });

            auto constraint = std::make_shared<LinearConstraint>("sum", -6000.0, SHOT_DBL_MAX);
            constraint->add(std::make_shared<LinearTerm>(1.0, x));
            constraint->add(std::make_shared<LinearTerm>(1.0, z));
            constraint->add(std::make_shared<LinearTerm>(1.0, w));
            problem->add(constraint);

            // Minimize exp(-0.001x - 3) + 0.001x + exp(0.0005z) + exp(-0.001z - 3) + 0.001z + w, or maximize the
            // negative of it
            auto createExponential
                = [&](const VariablePtr& variable, double coefficient, double constant) -> NonlinearExpressionPtr
            {
                return (std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(sign),
                    std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(
                        std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(coefficient),
                            std::make_shared<ExpressionVariable>(variable)),
                        std::make_shared<ExpressionConstant>(constant)))));
            };

            auto objective = std::make_shared<NonlinearObjectiveFunction>(
                sign > 0.0 ? E_ObjectiveFunctionDirection::Minimize : E_ObjectiveFunctionDirection::Maximize);
            objective->add(std::make_shared<LinearTerm>(sign * 0.001, x));
            objective->add(std::make_shared<LinearTerm>(sign * 0.001, z));
            objective->add(std::make_shared<LinearTerm>(sign, w));
            objective->add(std::make_shared<ExpressionSum>(createExponential(x, -0.001, -3.0),
                std::make_shared<ExpressionSum>(
                    createExponential(z, 0.0005, 0.0), createExponential(z, -0.001, -3.0))));
            problem->add(objective);
            problem->updateProperties();
            problem->finalize();

            // The constraint is active in the optimal solution, where w = 0
            double optimum = SHOT_DBL_MAX;

            for(int value = -4000; value <= -2000; value++)
            {
                double other = -6000.0 - value;
                optimum = std::min(optimum,
                    std::exp(-0.001 * value - 3.0) + 0.001 * value + std::exp(0.0005 * other)
                        + std::exp(-0.001 * other - 3.0) + 0.001 * other);
            }

            bool isSolved = solver->setProblem(problem) && solver->solveProblem() && solver->hasPrimalSolution();
            double dualBound = sign * solver->getGlobalDualBound();
            double primalBound = sign * solver->getPrimalBound();

            // CPLEX gives points where the exponential functions are not finite, so the cuts found do not bound the
            // dual problem, and only the validity of the bounds is checked
            bool canGapRemain = mipSolver == ES_MIPSolver::Cplex;
            bool areBoundsValid = isSolved && dualBound < optimum + 1e-6 && primalBound > optimum - 1e-6;
            bool isGapClosed = dualBound > optimum - 0.01 && primalBound < optimum + 0.01;

            if(!areBoundsValid || (!isGapClosed && !canGapRemain))
            {
                std::cout << name(mipSolver) << (sign > 0.0 ? ", minimization" : ", maximization")
                          << (strategy == ES_TreeStrategy::SingleTree ? ", single-tree" : ", multi-tree")
                          << ": the bounds are " << dualBound << " and " << primalBound << " instead of " << optimum
                          << '\n';
                passed = false;
            }
        }
    }

    return passed;
}

int DualBoundTest(int argc, char* argv[])
{
    int choice = 1;

    if(argc > 1 && sscanf(argv[1], "%d", &choice) != 1)
    {
        std::cout << "Couldn't parse that input as a number\n";
        return -1;
    }

    bool passed = true;

    switch(choice)
    {
    case 1:
        std::cout << "Starting test that an infeasible dual problem gives no dual bound:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testUnsuccessfulSolveGivesNoBound(mipSolver, ModelKind::Infeasible) && passed;
        std::cout << "Finished test that an infeasible dual problem gives no dual bound.\n";
        break;
    case 2:
        std::cout << "Starting test that an unbounded dual problem gives no dual bound:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testUnsuccessfulSolveGivesNoBound(mipSolver, ModelKind::Unbounded) && passed;
        std::cout << "Finished test that an unbounded dual problem gives no dual bound.\n";
        break;
    case 3:
        std::cout << "Starting test that convex bounding rejects an unbounded bounding problem:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testConvexBoundingRejectsUnboundedModel(mipSolver) && passed;
        std::cout << "Finished test that convex bounding rejects an unbounded bounding problem.\n";
        break;
    case 4:
        std::cout << "Starting test that duplicate hyperplanes are detected:\n";
        passed = testDuplicateHyperplanesAreDetected(anyCompiledSolver());
        std::cout << "Finished test that duplicate hyperplanes are detected.\n";
        break;
    case 5:
        std::cout << "Starting test that a loose gap tolerance does not give an invalid dual bound:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testDualBoundWithLooseGapTolerance(mipSolver) && passed;
        std::cout << "Finished test that a loose gap tolerance does not give an invalid dual bound.\n";
        break;
    case 6:
        std::cout << "Starting test that a dual bound past the primal bound is not accepted:\n";
        passed = testDualBoundCandidatePastPrimalBound(anyCompiledSolver());
        std::cout << "Finished test that a dual bound past the primal bound is not accepted.\n";
        break;
    case 7:
        std::cout << "Starting test that points differing in variables of small magnitude are kept apart:\n";
        passed = testHyperplanesDifferingInSmallVariables(anyCompiledSolver());
        std::cout << "Finished test that points differing in variables of small magnitude are kept apart.\n";
        break;
    case 8:
        std::cout << "Starting test that a dual bound past the primal bound is not used:\n";
        passed = testDualBoundPastPrimalBoundIsNotUsed(anyCompiledSolver());
        std::cout << "Finished test that a dual bound past the primal bound is not used.\n";
        break;
    case 9:
        std::cout << "Starting test that the global dual bound is capped by the primal bound:\n";
        passed = testGlobalDualBoundIsCappedByThePrimalBound(anyCompiledSolver());
        std::cout << "Finished test that the global dual bound is capped by the primal bound.\n";
        break;
    case 10:
        std::cout << "Starting test that integer cuts differing in variables of small magnitude are kept apart:\n";
        passed = testIntegerCutsDifferingInSmallVariables(anyCompiledSolver());
        std::cout << "Finished test that integer cuts differing in variables of small magnitude are kept apart.\n";
        break;
    case 11:
        std::cout << "Starting test that a bound from convex bounding keeps the dual problem non-global:\n";
        passed = testConvexBoundingBoundKeepsDualProblemNonGlobal(anyCompiledSolver());
        std::cout << "Finished test that a bound from convex bounding keeps the dual problem non-global.\n";
        break;
    case 12:
        std::cout << "Starting test that an infeasible convex bounding problem proves infeasibility:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testInfeasibleConvexBoundingProvesInfeasibility(mipSolver) && passed;
        std::cout << "Finished test that an infeasible convex bounding problem proves infeasibility.\n";
        break;
    case 13:
        std::cout << "Starting test that the variables of integer cuts survive the relaxation strategy:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testIntegerCutVariablesSurviveRelaxation(mipSolver) && passed;
        std::cout << "Finished test that the variables of integer cuts survive the relaxation strategy.\n";
        break;
    case 14:
        std::cout << "Starting test that a primal bound past a global dual bound is reported:\n";
        passed = testPrimalBoundPassingGlobalDualBoundIsReported(anyCompiledSolver());
        std::cout << "Finished test that a primal bound past a global dual bound is reported.\n";
        break;
    case 15:
        std::cout << "Starting test that cuts are global only for convex constraints:\n";
        for(auto strategy : { CutStrategy::ESHMaxFunction, CutStrategy::ESHIndividualConstraints, CutStrategy::ECP })
        {
            for(bool violateConvexConstraint : { true, false })
                passed = testCutsAreGlobalOnlyForConvexConstraints(strategy, violateConvexConstraint) && passed;
        }
        std::cout << "Finished test that cuts are global only for convex constraints.\n";
        break;
    case 16:
        std::cout << "Starting test that initial outer approximation cuts with large coefficients are scaled:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testInitialPOACutsWithLargeCoefficients(mipSolver) && passed;
        std::cout << "Finished test that initial outer approximation cuts with large coefficients are scaled.\n";
        break;
    case 17:
        std::cout << "Starting test that the objective bounds are updated in the sense of the dual problem:\n";
        for(auto mipSolver : compiledSolvers())
        {
            passed = testUpdatedObjectiveBounds(
                         mipSolver, "data/instances/minlp_tests_jl/nlp-cvx_109_010.jl.nl", 0.6931471805599453)
                && passed;
            passed = testUpdatedObjectiveBounds(
                         mipSolver, "data/instances/minlp_tests_jl/nlp-cvx_204_010.jl.nl", -1.2071067837918394)
                && passed;
        }
        std::cout << "Finished test that the objective bounds are updated in the sense of the dual problem.\n";
        break;
    case 18:
        std::cout << "Starting test that fixed integer candidates round the values of discrete variables:\n";
        passed = testFixedNLPCandidatesRoundDiscreteValues(anyCompiledSolver());
        std::cout << "Finished test that fixed integer candidates round the values of discrete variables.\n";
        break;
    case 19:
        std::cout << "Starting test that points are projected onto the variable bounds:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testPointsAreProjectedOntoVariableBounds(mipSolver) && passed;
        std::cout << "Finished test that points are projected onto the variable bounds.\n";
        break;
    case 20:
        std::cout << "Starting test for infeasibility with artificial bounds:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testInfeasibilityWithArtificialBounds(mipSolver) && passed;
        std::cout << "Finished test for infeasibility with artificial bounds.\n";
        break;
    case 21:
        std::cout << "Starting test that binary integer cuts exclude their combination:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testBinaryIntegerCutsExcludeTheirCombination(mipSolver) && passed;
        std::cout << "Finished test that binary integer cuts exclude their combination.\n";
        break;
    case 22:
        std::cout << "Starting test that general integer cuts exclude their combination:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testGeneralIntegerCutsExcludeTheirCombination(mipSolver) && passed;
        std::cout << "Finished test that general integer cuts exclude their combination.\n";
        break;
    case 23:
        std::cout << "Starting test that no bounds are derived from artificial bounds:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testNoBoundsAreDerivedFromArtificialBounds(mipSolver) && passed;
        std::cout << "Finished test that no bounds are derived from artificial bounds.\n";
        break;
    case 24:
        std::cout << "Starting test that the convexity does not depend on artificial bounds:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testConvexityDoesNotDependOnArtificialBounds(mipSolver) && passed;
        std::cout << "Finished test that the convexity does not depend on artificial bounds.\n";
        break;
    case 25:
        std::cout << "Starting test that the reformulation does not depend on artificial bounds:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testReformulationDoesNotDependOnArtificialBounds(mipSolver) && passed;
        std::cout << "Finished test that the reformulation does not depend on artificial bounds.\n";
        break;
    case 26:
        std::cout << "Starting test with the optimum beyond the artificial bounds:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testOptimumBeyondArtificialBounds(mipSolver) && passed;
        std::cout << "Finished test with the optimum beyond the artificial bounds.\n";
        break;
    case 27:
        std::cout << "Starting test that the dual bounds of interrupted problems are valid:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testInterruptedSolveGivesValidBound(mipSolver) && passed;
        std::cout << "Finished test that the dual bounds of interrupted problems are valid.\n";
        break;
    case 28:
        std::cout << "Starting test with an unbounded dual problem and a nonlinear objective:\n";
        for(auto mipSolver : compiledSolvers())
            passed = testUnboundedDualProblemWithNonlinearObjective(mipSolver) && passed;
        std::cout << "Finished test with an unbounded dual problem and a nonlinear objective.\n";
        break;
    default:
        passed = false;
        std::cout << "Test #" << choice << " does not exist!\n";
    }

    return passed ? 0 : -1;
}
