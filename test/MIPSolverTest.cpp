/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

// Tests that do not depend on the MIP solver. CTest runs each of them once for every compiled MIP solver, which is
// given in SHOT_TEST_MIP_SOLVER (see test/TestSolverCommon.h).

#include "../src/Callback.h"
#include "../src/DualSolver.h"
#include "../src/Environment.h"
#include "../src/Results.h"
#include "../src/Solver.h"
#include "../src/Utilities.h"

#include "../src/MIPSolver/IMIPSolver.h"
#include "../src/Model/ObjectiveFunction.h"
#include "../src/Model/Problem.h"
#include "../src/Tasks/TaskAddIntegerCuts.h"

#include "MIPSolverTestCommon.h"
#include "TestSolverCommon.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

using namespace SHOT;

namespace
{

// Solves the problem and checks that the optimal objective value is between the dual and primal bounds, and that the
// results can be written in the OSrL and trace formats
bool solveAndCheckBounds(const std::string& filename, double correctObjectiveValue)
{
    auto solver = createTestSolver();

    // A time limit so that a test that does not converge cannot stop the test suite
    solver->updateSetting("Termination.TimeLimit", 60.0);

    try
    {
        if(!solver->setProblem(filename))
            return (false);
    }
    catch(Exception& e)
    {
        std::cout << "Error: " << e.what() << '\n';
        return (false);
    }

    solver->solveProblem();

    bool passed = true;

    if(!Utilities::writeStringToFile("result.osrl", solver->getResultsOSrL()))
    {
        std::cout << "Could not write results to OSrL file.\n";
        passed = false;
    }

    if(!Utilities::writeStringToFile("trace.trc", solver->getResultsTrace()))
    {
        std::cout << "Could not write results to trace file.\n";
        passed = false;
    }

    if(solver->getPrimalSolutions().empty())
    {
        std::cout << "No primal solution was found.\n";
        return (false);
    }

    double primalBound = solver->getPrimalBound();
    double dualBound = solver->getGlobalDualBound();
    bool isMinimize = solver->getOriginalProblem()->objectiveFunction->properties.isMinimize;

    std::cout << "Bounds [dual, primal]: [" << dualBound << ", " << primalBound << "], optimum "
              << correctObjectiveValue << '\n';

    if(isMinimize ? (correctObjectiveValue > primalBound + 1e-5 || correctObjectiveValue < dualBound - 1e-5)
                  : (correctObjectiveValue < primalBound - 1e-5 || correctObjectiveValue > dualBound + 1e-5))
    {
        std::cout << "The optimal objective value is not within the bounds.\n";
        passed = false;
    }

    return (passed);
}

// Terminates in the third iteration from a termination callback
bool terminationCallbackTest(const std::string& filename)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    // A time limit so that a test that does not converge cannot stop the test suite
    solver->updateSetting("Termination.TimeLimit", 60.0);

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));

    if(!solver->setProblem(filename))
    {
        std::cout << "Error while reading problem\n";
        return (false);
    }

    solver->registerCallback<TerminationCheckContext>(
        [](TerminationCheckContext& context)
        {
            std::cout << "Callback activated at iteration " << context.getIterationNumber() << ".\n";

            if(context.getIterationNumber() == 3)
            {
                std::cout << "Terminating.\n";
                context.terminate();
            }
        });

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving problem\n";
        return (false);
    }

    if(env->results->getNumberOfIterations() != 3)
    {
        std::cout << "The solver did not terminate in the third iteration, but after "
                  << env->results->getNumberOfIterations() << " iterations.\n";
        return (false);
    }

    if(env->results->terminationReason != E_TerminationReason::UserAbort)
    {
        std::cout << "Termination reason is not UserAbort as expected\n";
        return (false);
    }

    return (true);
}

// Solves a problem whose fixed-integer NLP problems are infeasible, so that integer cuts are added, and checks that
// cuts were added and that the bounds are on the correct side of the optimal objective value. The problems may be
// nonconvex and are stopped by the limits, so the optimum itself is not required.
bool solveWithIntegerCuts(const std::string& filename, double optimalObjective)
{
    auto solver = createTestSolver();

    // The integer cuts are added in the first iterations; the limits stop the problems that do not converge
    solver->updateSetting("Termination.IterationLimit", 8);
    solver->updateSetting("Termination.TimeLimit", 10.0);
    // One thread, so that the solution path does not depend on the other tests that are run at the same time
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    // The rows from probing can tighten the relaxation so much that no integer cuts are added within the limits
    solver->updateSetting("Presolve.Probing.MaxConditionalRows", 0);

    try
    {
        if(!solver->setProblem(filename))
            return false;
    }
    catch(Exception& e)
    {
        std::cout << "Error: " << e.what() << '\n';
        return false;
    }

    solver->solveProblem();

    auto env = solver->getEnvironment();
    bool passed = true;

    if(env->dualSolver->generatedIntegerCuts.empty())
    {
        std::cout << filename << ": no integer cuts were added\n";
        passed = false;
    }

    // Without a primal solution, the primal bound is infinite and on the correct side
    double primalBound = solver->getPrimalBound();
    double dualBound = solver->getGlobalDualBound();
    double tolerance = 1e-4 * std::max(1.0, std::abs(optimalObjective));
    bool isMinimize = env->problem->objectiveFunction->properties.isMinimize;

    if(isMinimize ? primalBound < optimalObjective - tolerance : primalBound > optimalObjective + tolerance)
    {
        std::cout << filename << ": the primal bound " << primalBound << " is better than the optimum "
                  << optimalObjective << '\n';
        passed = false;
    }

    if(isMinimize ? dualBound > optimalObjective + tolerance : dualBound < optimalObjective - tolerance)
    {
        std::cout << filename << ": the dual bound " << dualBound << " is past the optimum " << optimalObjective
                  << '\n';
        passed = false;
    }

    return passed;
}
// Adds integer cuts that exclude values at the lower bound, in the interior and at the upper bound of two integer
// variables whose lower bounds are not zero, and requires that the MIP solver finds the optimum of the remaining
// points. Without the cuts, min y + z with integer y in [1, 3] and z in [-2, 2] has the optimum -1 at (1, -2). The
// cuts exclude y = 1, z = -2, (2, -1) and (3, -1), so the optimum is 2 at (2, 0) only.
bool integerCutsAtVariableBounds()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    // Otherwise, the presolve fixes the variables at the optimum, since the objective increases with both
    solver->updateSetting("Presolve.DualReductions", 0);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = std::make_shared<Problem>(env);
    auto y = std::make_shared<Variable>("y", E_VariableType::Integer, 1.0, 3.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Integer, -2.0, 2.0);
    problem->add({ y, z });
    auto constraint = std::make_shared<LinearConstraint>("sum", -5.0, SHOT_DBL_MAX);
    constraint->add(std::make_shared<LinearTerm>(1.0, y));
    constraint->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(constraint);
    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, y));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(objective);
    problem->finalize();

    if(!solver->setProblem(problem))
        return (false);

    env->results->createIteration();

    auto addCut = [&](const VectorInteger& variableIndexes, const VectorInteger& variableValues)
    {
        IntegerCut cut;
        cut.variableIndexes = variableIndexes;
        cut.variableValues = variableValues;
        env->dualSolver->addIntegerCut(cut);
    };

    addCut({ y->getIndex() }, { 1 });
    addCut({ z->getIndex() }, { -2 });
    addCut({ y->getIndex(), z->getIndex() }, { 2, -1 });
    addCut({ y->getIndex(), z->getIndex() }, { 3, -1 });

    TaskAddIntegerCuts(env).run();

    auto backend = env->dualSolver->MIPSolver;
    backend->setTimeLimit(10.0);
    backend->setSolutionLimit(2100000000);
    auto status = backend->solveProblem();
    auto point = backend->getVariableSolution(0);
    bool passed = status == E_ProblemSolutionStatus::Optimal && point.size() >= 2
        && std::abs(point[y->getIndex()] - 2.0) < 1e-6 && std::abs(point[z->getIndex()]) < 1e-6;

    std::cout << "Status " << static_cast<int>(status) << ", objective " << backend->getObjectiveValue();

    if(point.size() >= 2)
        std::cout << " at (" << point[y->getIndex()] << ", " << point[z->getIndex()] << ")";

    std::cout << '\n';

    return (passed);
}
} // namespace

int MIPSolverTest(int argc, char* argv[])
{
    int choice = 1;

    if(argc > 1)
    {
        if(sscanf(argv[1], "%d", &choice) != 1)
        {
            printf("Couldn't parse that input as a number\n");
            return -1;
        }
    }

    bool passed = true;

    switch(choice)
    {
    case 1:
        std::cout << "Starting test to solve a MINLP problem." << std::endl;
        passed = solveAndCheckBounds("data/tls2.osil", 5.3);
        break;
    case 2:
        std::cout << "Starting test to solve a problem with semicontinuous variables." << std::endl;
        passed = solveAndCheckBounds("data/meanvarxsc.osil", 14.36923211);
        break;
    case 3:
        std::cout << "Starting test to solve the nonconvex maximization problem ncvx_max_div.nl." << std::endl;
        passed = solveAndCheckBounds("data/ncvx_max_div.nl", 13.0);
        break;
    case 4:
        std::cout << "Starting test to solve the nonconvex minimization problem ncvx_min_div.nl." << std::endl;
        passed = solveAndCheckBounds("data/ncvx_min_div.nl", -13.0);
        break;
    case 5:
        std::cout << "Starting test to solve the nonconvex maximization problem ncvx_max_ndiv.nl." << std::endl;
        passed = solveAndCheckBounds("data/ncvx_max_ndiv.nl", 13.0);
        break;
    case 6:
        std::cout << "Starting test to solve the nonconvex minimization problem ncvx_min_ndiv.nl." << std::endl;
        passed = solveAndCheckBounds("data/ncvx_min_ndiv.nl", -13.0);
        break;
    case 7:
        std::cout << "Starting test of the termination callback." << std::endl;
        passed = terminationCallbackTest("data/tls2.osil");
        break;
    case 8:
        std::cout << "Starting test of callbacks giving primal solutions and dual bounds with the multi-tree strategy."
                  << std::endl;
        passed = externalDualBoundCallbackTest("data/synthes1.osil", 5.0, ES_TreeStrategy::MultiTree);
        break;
    case 9:
        std::cout << "Starting test of integer cuts in gear.osil." << std::endl;
        passed = solveWithIntegerCuts("data/gear.osil", 0.0);
        break;
    case 10:
        std::cout << "Starting test of integer cuts in windfac.osil." << std::endl;
        passed = solveWithIntegerCuts("data/windfac.osil", 0.254487);
        break;
    case 11:
        std::cout << "Starting test of integer cuts in ex1252a.osil." << std::endl;
        passed = solveWithIntegerCuts("data/ex1252a.osil", 128893.741);
        break;
    case 12:
        std::cout << "Starting test of integer cuts at the bounds of integer variables." << std::endl;
        passed = integerCutsAtVariableBounds();
        break;
    default:
        passed = false;
        std::cout << "Test #" << choice << " does not exist!\n";
    }

    std::cout << (passed ? "Test passed." : "Test failed.") << std::endl;

    return passed ? 0 : -1;
}
