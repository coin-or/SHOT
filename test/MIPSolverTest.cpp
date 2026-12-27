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
#include "../src/MIPSolver/MIPSolutionCheck.h"

#include "../src/Model/ObjectiveFunction.h"
#include "../src/Model/Problem.h"
#include "../src/Tasks/TaskAddIntegerCuts.h"

#include "MIPSolverTestCommon.h"
#include "TestSolverCommon.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <functional>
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
// Checks points with known violations against a copy of a MIP with the variables x in [0, 10], integer y in [0, 5],
// binary z, semicontinuous s in {0} or [2, 4], and a, b, c in [0, 1] in an SOS1 of a and b and an SOS2 of a, b and c,
// with the rows x + y <= 4 and 100 x - 100 z <= 0, an integer cut that excludes y = 2, the objective x + 2 y + 1 and
// the cutoff row x + 2 y + 1 <= 9
bool checkMIPSolutionCheck()
{
    MIPSolutionCheck copy;

    copy.setVariable(0, "x", E_VariableType::Real, 0.0, 10.0);
    copy.setVariable(1, "y", E_VariableType::Integer, 0.0, 5.0);
    copy.setVariable(2, "z", E_VariableType::Binary, 0.0, 1.0);
    copy.setVariable(3, "s", E_VariableType::Semicontinuous, 0.0, 4.0, 2.0);
    copy.setVariable(4, "a", E_VariableType::Real, 0.0, 1.0);
    copy.setVariable(5, "b", E_VariableType::Real, 0.0, 1.0);
    copy.setVariable(6, "c", E_VariableType::Real, 0.0, 1.0);

    copy.addObjectiveLinearTerm(0, 1.0);
    copy.addObjectiveLinearTerm(1, 2.0);
    copy.setObjectiveConstant(1.0);

    copy.beginRow();
    copy.addRowLinearTerm(0, 1.0);
    copy.addRowLinearTerm(1, 1.0);
    copy.endRow("sum", -SHOT_DBL_MAX, 4.0);

    copy.setRow(0, "large", { { 0, 100.0 }, { 2, -100.0 } }, -SHOT_DBL_MAX, 0.0);
    copy.setRow(1, "IC0_4", { { 1, 1.0 } }, -SHOT_DBL_MAX, SHOT_DBL_MAX);
    copy.addIntegerCut(1, { 1 }, { 2 });
    copy.setCutOffRow(2, true, 9.0);

    copy.addSpecialOrderedSet(E_SOSType::One, { 4, 5 }, { });
    // The weights order the SOS2 as a, b, c
    copy.addSpecialOrderedSet(E_SOSType::Two, { 6, 4, 5 }, { 3.0, 1.0, 2.0 });

    double tolerance = 1e-6;
    bool passed = true;

    auto check = [&](const std::string& description, const VectorDouble& point, double reportedObjective,
                     bool checkIntegrality, const std::function<bool(const MIPSolutionViolations&)>& isExpected)
    {
        auto violations = copy.check(point, reportedObjective, checkIntegrality, tolerance, 1e-5);
        bool isPassed = isExpected(violations);

        std::cout << "  " << description << ": rows " << violations.numberOfViolatedRows << " (" << violations.row
                  << " by " << violations.rowViolation << "), bounds " << violations.numberOfViolatedBounds
                  << ", fractional " << violations.numberOfFractionalVariables << ", SOS "
                  << violations.numberOfViolatedSOS << ", integer cuts " << violations.numberOfViolatedIntegerCuts
                  << ", unchecked rows " << violations.numberOfUncheckedRows << ", objective difference "
                  << violations.objectiveDifference << (isPassed ? "" : "  FAILED") << '\n';

        passed = passed && isPassed;
    };

    auto hasNoViolations = [&](const MIPSolutionViolations& V)
    {
        return (V.numberOfViolatedRows == 0 && V.numberOfViolatedBounds == 0 && V.numberOfFractionalVariables == 0
            && V.numberOfViolatedSOS == 0 && V.numberOfViolatedIntegerCuts == 0 && V.numberOfUncheckedRows == 0
            && V.isObjectiveChecked && V.objectiveDifference <= tolerance);
    };

    check("Feasible point", { 1.0, 3.0, 1.0, 2.5, 0.0, 1.0, 0.0 }, 8.0, true, hasNoViolations);

    // The violation of x + y <= 4 is relative to the bound, and larger than that of the cutoff row
    check("Rows violated", { 1.0, 4.0, 1.0, 0.0, 0.0, 0.0, 0.0 }, 10.0, true, [](const MIPSolutionViolations& V)
        { return (V.numberOfViolatedRows == 2 && std::abs(V.rowViolation - 0.25) < 1e-12 && V.row == "sum"); });

    check("Bound violated", { 11.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0 }, 12.0, true,
        [](const MIPSolutionViolations& V)
        {
            return (
                V.numberOfViolatedBounds == 1 && V.boundVariable == "x" && std::abs(V.boundViolation - 0.1) < 1e-12);
        });

    // A value within the bound tolerance does not violate the row with the large coefficient
    check("Point within the bound tolerance", { 0.0, 3.0, -5e-8, 0.0, 0.0, 0.0, 0.0 }, 7.0, true, hasNoViolations);

    check("Fractional integer variable", { 0.0, 2.5, 0.0, 0.0, 0.0, 0.0, 0.0 }, 6.0, true,
        [](const MIPSolutionViolations& V)
        { return (V.numberOfFractionalVariables == 1 && V.integerVariable == "y" && V.numberOfViolatedRows == 0); });

    check("Fractional integer variable in the relaxation", { 0.0, 2.5, 0.0, 0.0, 0.0, 0.0, 0.0 }, 6.0, false,
        [](const MIPSolutionViolations& V) { return (V.numberOfFractionalVariables == 0); });

    check("Semicontinuous variable between zero and its semibound", { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 }, 1.0, true,
        [](const MIPSolutionViolations& V) { return (V.numberOfViolatedBounds == 1 && V.boundVariable == "s"); });

    check("Semicontinuous variable between zero and its semibound in the relaxation",
        { 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0 }, 1.0, false, hasNoViolations);

    // a and b violate the SOS1, and a and c, which are not adjacent, the SOS2
    check("SOS violated", { 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.5 }, 1.0, true,
        [](const MIPSolutionViolations& V) { return (V.numberOfViolatedSOS == 1); });

    check("SOS1 and SOS2 violated", { 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.5 }, 1.0, true,
        [](const MIPSolutionViolations& V) { return (V.numberOfViolatedSOS == 2); });

    check("Integer cut violated", { 0.0, 2.0, 0.0, 0.0, 0.0, 0.0, 0.0 }, 5.0, true,
        [](const MIPSolutionViolations& V) { return (V.numberOfViolatedIntegerCuts == 1); });

    check("Objective differs", { 1.0, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0 }, 9.0, true,
        [](const MIPSolutionViolations& V)
        {
            return (std::abs(V.objectiveAtPoint - 8.0) < 1e-12 && std::abs(V.objectiveDifference - 1.0 / 8.0) < 1e-12);
        });

    // A solver may return only the values of the problem's variables: the rows, SOS constraints and the objective with
    // the others are not checked
    check("Point without the last variables", { 1.0, 3.0 }, 0.0, true,
        [](const MIPSolutionViolations& V)
        {
            return (V.numberOfUncheckedRows == 3 && V.numberOfViolatedRows == 0 && V.numberOfViolatedSOS == 0
                && V.isObjectiveChecked && std::abs(V.objectiveDifference - 1.0) < 1e-12);
        });

    check("Point without the objective's variables", { 1.0 }, 0.0, true,
        [](const MIPSolutionViolations& V) { return (!V.isObjectiveChecked && V.objectiveDifference == 0.0); });

    // The infeasibility repair relaxes the integer cut by changing its row, and a new cutoff changes the cutoff row
    copy.setRowLowerBound(1, -1.0);
    copy.setCutOffRowValue(2, true, 20.0);

    check("Integer cut relaxed and cutoff increased", { 2.0, 2.0, 1.0, 0.0, 0.0, 0.0, 0.0 }, 7.0, true,
        [](const MIPSolutionViolations& V)
        { return (V.numberOfViolatedIntegerCuts == 0 && V.numberOfViolatedRows == 1 && V.row == "large"); });

    // A changed objective, e.g. in the minimax problem of the interior point search, is used for the objective
    copy.replaceLinearObjective({ PairIndexValue(0, 3.0) }, 0.0);

    check("Linear objective replaced", { 1.0, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0 }, 3.0, true,
        [](const MIPSolutionViolations& V) { return (std::abs(V.objectiveDifference) < 1e-12); });

    return (passed);
}

// Solves a problem in debug mode, in which the MIP solutions are checked against SHOT's copy of the MIP, and requires
// that the run record has MIP solutions and that none violates the copy
bool solveWithMIPSolutionCheck(const std::string& filename)
{
    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_mip_solution_check_");
    auto solver = createTestSolver();

    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Termination.TimeLimit", 30.0);
    solver->updateSetting("Termination.IterationLimit", 30);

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

    std::ifstream file(debugDirectory + "/summary.json");
    auto record = nlohmann::json::parse(file, nullptr, false);

    if(record.is_discarded() || !record.contains("runs") || record["runs"].empty())
    {
        std::cout << filename << ": no run record in " << debugDirectory << '\n';
        return (false);
    }

    auto check = record["runs"].back()["mip_solution_check"];
    int numberOfSolutions = check.value("solutions", 0);
    int numberOfSolutionsWithViolations = check.value("solutions_with_violations", -1);

    std::cout << filename << ": " << numberOfSolutions << " MIP solutions checked, " << numberOfSolutionsWithViolations
              << " with violations " << check["first_violations"].dump() << '\n';

    return (numberOfSolutions > 0 && numberOfSolutionsWithViolations == 0);
}

// A problem with a constant objective function, as when presolve has fixed all variables. The objective value of the
// solution that gives the cutoff can differ from the constant by rounding, which must not make the problem infeasible
bool cutOffWithConstantObjective()
{
    bool passed = true;

    for(bool isMinimize : { true, false })
    {
        for(double difference : { 0.0, 1e-15, -1e-15 })
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

            auto problem = std::make_shared<Problem>(env);
            auto x = std::make_shared<Variable>("x", E_VariableType::Real, 1.0, 1.0);
            auto y = std::make_shared<Variable>("y", E_VariableType::Real, 2.0, 2.0);
            problem->add(Variables { x, y });
            problem->add(std::make_shared<LinearObjectiveFunction>(
                isMinimize ? E_ObjectiveFunctionDirection::Minimize : E_ObjectiveFunctionDirection::Maximize, -5.5988));
            problem->finalize();

            if(!solver->setProblem(problem))
            {
                std::cout << "  The problem could not be set.\n";
                return (false);
            }

            auto mipSolver = env->dualSolver->MIPSolver;
            mipSolver->setTimeLimit(10.0);
            mipSolver->setSolutionLimit(2100000000);
            mipSolver->setCutOffAsConstraint(-5.5988 + difference);

            auto status = mipSolver->solveProblem();

            if(status != E_ProblemSolutionStatus::Optimal)
            {
                std::cout << "  " << (isMinimize ? "Minimization" : "Maximization") << " with the cutoff differing by "
                          << difference << " gives the status " << static_cast<int>(status) << ".\n";
                passed = false;
            }
        }
    }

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
    case 13:
        std::cout << "Starting test of checking MIP solutions against SHOT's copy of the MIP." << std::endl;
        passed = checkMIPSolutionCheck();
        break;
    case 14:
        std::cout << "Starting test of the MIP solution check in debug mode." << std::endl;
        passed = solveWithMIPSolutionCheck("data/tls2.osil") && solveWithMIPSolutionCheck("data/meanvarxsc.osil")
            && solveWithMIPSolutionCheck("data/ex1252a.osil");
        break;
    case 15:
        std::cout << "Starting test of a cutoff for a constant objective function." << std::endl;
        passed = cutOffWithConstantObjective();
        break;
    default:
        passed = false;
        std::cout << "Test #" << choice << " does not exist!\n";
    }

    std::cout << (passed ? "Test passed." : "Test failed.") << std::endl;

    return passed ? 0 : -1;
}
