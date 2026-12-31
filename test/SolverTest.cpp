/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "../src/Solver.h"
#include "../src/DualSolver.h"
#include "../src/Environment.h"
#include "../src/MIPSolver/IMIPSolver.h"
#include "../src/MIPSolver/MIPSolverCapabilities.h"
#include "../src/NLPSolver/NLPSolverSHOT.h"
#include "../src/PrimalSolver.h"
#include "../src/Results.h"
#include "../src/Settings.h"
#include "../src/Structs.h"
#include "../src/TaskHandler.h"
#include "../src/Timing.h"
#include "../src/Utilities.h"
#include "../src/BoundHistory.h"
#include "../src/Callback.h"
#include "../src/Debug/NLPCallLog.h"
#include "../src/Debug/BoundChangeLog.h"
#include "../src/Debug/CutLog.h"
#include "../src/Debug/PrimalCandidateLog.h"
#include "../src/Debug/ReferenceSolution.h"
#include "../src/Debug/RunRecord.h"
#include "../src/Model/Simplifications.h"

#include "../src/Model/Variables.h"
#include "../src/Model/Terms.h"
#include "../src/Model/Constraints.h"
#include "../src/Model/NonlinearExpressions.h"
#include "../src/Model/Problem.h"
#include "../src/Model/ObjectiveFunction.h"

#include "../src/ModelingSystem/ModelingSystemOSiL.h"
#include "../src/ModelingSystem/ModelingSystemAMPL.h"

#include "../src/Presolve/PresolveStrategy.h"
#include "../src/Tasks/TaskReformulateProblem.h"
#include "../src/Tasks/TaskSelectPrimalCandidatesFromNLP.h"
#include "../src/Tasks/TaskCalculateSolutionChangeNorm.h"
#include "../src/Tasks/TaskConditional.h"
#include "../src/Tasks/TaskGoto.h"
#include "../src/Tasks/TaskSequential.h"
#include "../src/Iteration.h"

#include "spdlog/sinks/ostream_sink.h"
#include "TestSolverCommon.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <regex>

#include <nlohmann/json.hpp>

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>

using namespace SHOT;

bool ReadProblem(std::string filename)
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    if(solver->setProblem(filename))
    {
        passed = true;
    }
    else
    {
        passed = false;
    }

    return passed;
}

bool SolveProblem(std::string filename)
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    if(solver->setProblem(filename))
    {
        passed = true;
    }
    else
    {
        passed = false;
    }

    if(passed == false)
        return passed;

    solver->solveProblem();
    std::string osrl = solver->getResultsOSrL();
    std::string trace = solver->getResultsTrace();
    if(!SHOT::Utilities::writeStringToFile("result.osrl", osrl))
    {
        std::cout << "Could not write results to OSrL file." << std::endl;
        passed = false;
    }

    if(!SHOT::Utilities::writeStringToFile("trace.trc", trace))
    {
        std::cout << "Could not write results to trace file." << std::endl;
        passed = false;
    }

    if(solver->getPrimalSolutions().size() > 0)
    {
        std::cout << std::endl << "Objective value: " << solver->getPrimalSolution().objValue << std::endl;
    }
    else
    {
        passed = false;
    }

    return passed;
}

bool TestGradient(const std::string& problemFile)
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();

    // A time limit so that a test that does not converge cannot stop the test suite
    solver->updateSetting("Termination.TimeLimit", 60.0);

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

    std::cout << "Reading problem:  " << problemFile << '\n';

    if(!solver->setProblem(problemFile))
    {
        std::cout << "Error while reading problem";
        return false;
    }

    VectorDouble point;

    // A point inside the bounds; variables without an upper bound are put one above their lower bound
    for(auto& V : env->problem->allVariables)
        point.push_back((V->lowerBound + std::min(V->upperBound, V->lowerBound + 2.0)) / 2.0);

    std::cout << "Point to evaluate gradients in:\n";
    Utilities::displayVector(point);

    for(auto& C : env->problem->numericConstraints)
    {
        std::cout << "\nCalculating gradient for constraint:\t" << C << ":\n";

        auto gradient = C->calculateGradient(point, false);

        for(auto const& G : gradient)
            std::cout << G.first->name << ":  " << G.second << '\n';

        // The gradient agrees with central differences
        for(auto& V : env->problem->allVariables)
        {
            double step = 1e-6;
            VectorDouble forward(point), backward(point);
            forward[V->getIndex()] += step;
            backward[V->getIndex()] -= step;
            double difference = (C->calculateFunctionValue(forward) - C->calculateFunctionValue(backward)) / (2 * step);
            double derivative = gradient.count(V) ? gradient[V] : 0.0;

            if(std::abs(derivative - difference) > 1e-5 * std::max(1.0, std::abs(difference)))
            {
                std::cout << "FAILED: the derivative of " << C->name << " with respect to " << V->name << " is "
                          << derivative << ", expected " << difference << '\n';
                passed = false;
            }
        }
    }

    return passed;
}

// Forward declarations — defined later in this file
static std::pair<std::unique_ptr<SHOT::Solver>, std::shared_ptr<SHOT::Environment>> MakeEx1223bSolver(
    bool forceNonlinear = false, const std::function<void(SHOT::Solver&)>& beforeSetProblem = nullptr);

bool TestCallbackESHInteriorPoint();

bool CreateAndSolveProblem()
{
    bool passed = true;
    bool callbackPassed = true;

    auto solverEnv = MakeEx1223bSolver();
    auto& solver = solverEnv.first;
    auto& env = solverEnv.second;
    solver->updateSetting("Output.Debug.Enable", true);
    auto problem = env->problem;

    // Writing the problem to console
    std::cout << '\n';
    std::cout << "Problem created:\n\n";
    std::cout << env->problem << '\n';

    // Writing the reformulated problem to console
    std::cout << '\n';
    std::cout << "Reformulated problem created:\n\n";
    std::cout << env->reformulatedProblem << '\n';

    // Solving the problem
    if(!solver->solveProblem() || solver->getPrimalSolutions().empty())
    {
        std::cout << "Could not solve the problem\n";
        return (false);
    }

    std::cout << std::endl << "Objective value: " << solver->getPrimalSolution().objValue << std::endl;

    // An ordinary solve ends by a gap or the constraint tolerance, and not as a user abort, also when SHOT interrupts
    // the dual solver itself
    if(env->results->terminationReason != E_TerminationReason::AbsoluteGap
        && env->results->terminationReason != E_TerminationReason::RelativeGap
        && env->results->terminationReason != E_TerminationReason::ConstraintTolerance)
    {
        std::cout << "Unexpected termination reason: " << env->results->terminationReasonDescription << '\n';
        return (false);
    }

    // The interrupted dual problem must still be accounted for in the statistics
    auto& stats = env->solutionStatistics;
    int solvedDiscreteDualProblems = stats.numberOfProblemsOptimalMILP + stats.numberOfProblemsFeasibleMILP
        + stats.numberOfProblemsOptimalMIQP + stats.numberOfProblemsFeasibleMIQP + stats.numberOfProblemsOptimalMIQCQP
        + stats.numberOfProblemsFeasibleMIQCQP;

    if(solvedDiscreteDualProblems == 0)
    {
        std::cout << "No discrete dual problems were counted in the solution statistics\n";
        return (false);
    }

    std::cout << "Now trying to reuse the created problem while recreating the solver instance with a callback "
                 "activating everytime a new primal solution is found.\n\n";

    auto reformulatedProblem = env->reformulatedProblem; // Since this is a shared pointer it will not be deleted

    solver = nullptr;
    env = nullptr;

    // Will now do a test to see if we can add a primal solution callback to the solver
    // and reuse the problem instance without problems.

    // Need to reinitialize the SHOT solver class and update the environment
    solver = createTestSolver();
    env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // Resetting our problem objects
    solver->setProblem(problem, reformulatedProblem);

    // Registers a callback that is activated every time a new primal solution is found
    solver->registerCallback<NewPrimalSolutionContext>(
        [&env, &callbackPassed](NewPrimalSolutionContext& solution)
        {
            std::cout << "We have a new primal solution: " << solution.getObjectiveValue()
                      << " found at iteration: " << solution.getIterationNumber() << ". In total we now have "
                      << env->solutionStatistics.numberOfFoundPrimalSolutions << " solutions.\n";

            std::cout << "Primal solution point:\n";
            Utilities::displayVector(solution.getPoint());

            if(solution.getObjectiveValue() == env->results->getPrimalBound())
            {
                std::cout << "Ok, new primal solution has been saved successfully. " << solution.getObjectiveValue()
                          << ".\n";
            }
            else
            {
                std::cout << "Error: new primal solution not saved successfully!\n";
                callbackPassed = false;
            }
        });

    // Solving the problem
    solver->solveProblem();

    if(solver->getPrimalSolutions().size() > 0)
        std::cout << std::endl << "Objective value: " << solver->getPrimalSolution().objValue << std::endl;
    else
        passed = false;

    if(!passed || !callbackPassed)
        std::cout << "Could not resolve the problem!\n";
    else
        std::cout << "Could reuse the problem instance without problem!\n";

    std::cout << "Now trying to have two callbacks, one that prints out the primal solution and one that is "
                 "terminating after one primal solution has been found\n\n";

    solver = nullptr;
    env = nullptr;

    // Will now do a test to see if we can add a primal solution callback to the solver
    // and reuse the problem instance without problems.

    // Need to reinitialize the SHOT solver class and update the environment
    solver = createTestSolver();
    env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // Resetting our problem objects
    solver->setProblem(problem, reformulatedProblem);

    // Registers a callback that is activated every time a new primal solution is found
    solver->registerCallback<NewPrimalSolutionContext>(
        [&env, &callbackPassed](NewPrimalSolutionContext& solution)
        {
            std::cout << "We have a new primal solution: " << solution.getObjectiveValue()
                      << " found at iteration: " << solution.getIterationNumber() << ". In total we now have "
                      << env->solutionStatistics.numberOfFoundPrimalSolutions << " solutions.\n";

            std::cout << "Primal solution point:\n";
            Utilities::displayVector(solution.getPoint());

            if(solution.getObjectiveValue() == env->results->getPrimalBound())
            {
                std::cout << "Ok, new primal solution has been saved successfully. " << solution.getObjectiveValue()
                          << ".\n";
            }
            else
            {
                std::cout << "Error: new primal solution not saved successfully!\n";
                callbackPassed = false;
            }
        });

    // Registers a callback that terminates if we have found at least one primal solution
    solver->registerCallback<TerminationCheckContext>(
        [](TerminationCheckContext& context)
        {
            std::cout << "Termination callback - iteration: " << context.getIterationNumber() << "\n";

            // If we have found one primal solution, we terminate the solver
            if(context.getIterationNumber() > 0 && context.getSolutionStatistics().numberOfFoundPrimalSolutions > 0)
            {
                std::cout << "Termination callback activated. We have found at least one solution.\n";
                context.terminate();
            }
            else
            {
                std::cout << "Termination callback activated. We have not found a primal solution yet.\n";
            }
        });

    // Solving the problem
    solver->solveProblem();

    if(solver->getPrimalSolutions().size() > 0)
        std::cout << std::endl << "Objective value: " << solver->getPrimalSolution().objValue << std::endl;
    else
        passed = false;

    if(!passed || !callbackPassed)
        std::cout << "Could not resolve the problem!\n";
    else
        std::cout << "Could reuse the problem instance without problem!\n";

    return (passed && callbackPassed);
}

bool TestCallbackUserTermination()
{
    bool passed = true;

    // Initializing the SHOT solver class
    auto [solver, env] = MakeEx1223bSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Critical));
    solver->updateSetting("Output.Debug.Enable", true);

    // Writing the problem to console
    std::cout << '\n';
    std::cout << "Problem created:\n\n";
    std::cout << env->problem << '\n';

    // Writing the reformulated problem to console
    std::cout << '\n';
    std::cout << "Reformulated problem created:\n\n";
    std::cout << env->reformulatedProblem << '\n';

    // Track termination
    int iterationCount = 0;
    bool terminationRequested = false;

    // Register user termination check
    solver->registerCallback<TerminationCheckContext>(
        [&iterationCount, &terminationRequested](TerminationCheckContext& context)
        {
            iterationCount++;

            std::cout << "User termination check called (call #" << iterationCount << ", solver iteration "
                      << context.getIterationNumber() << ")" << std::endl;

            // Terminate after 3 checks
            if(iterationCount >= 3)
            {
                std::cout << "User termination check requesting termination" << std::endl;
                terminationRequested = true;
                context.terminate();
            }
        });

    // Set high iteration limit so termination comes from our callback
    env->settings->updateSetting("Termination.IterationLimit", 100);

    // Solve the problem
    solver->solveProblem();

    // Verify that our termination callback was effective
    if(terminationRequested)
    {
        std::cout << "User termination was successfully requested" << std::endl;
        passed = true;
    }
    else
    {
        std::cout << "User termination was not requested (unexpected)" << std::endl;
        passed = false;
    }

    // A termination requested through the callback must be reported as a user abort
    if(passed && env->results->terminationReason != E_TerminationReason::UserAbort)
    {
        std::cout << "Termination reason is not UserAbort as expected" << std::endl;
        passed = false;
    }

    if(!passed)
        std::cout << "Could not terminate problem with callback!\n";
    else
        std::cout << "Could terminate problem with callback!\n";

    return passed;
}

bool TestCallbackExternalHyperplane()
{
    bool passed = true;

    auto solver = createTestSolver();

    // Contains the environment variable unique to the created solver instance
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Model.Convexity.AssumeConvex", true);
    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting(
        "Model.Reformulation.Constraint.PartitionQuadraticTerms", static_cast<int>(ES_PartitionNonlinearSums::Never));
    solver->updateSetting("Dual.Relaxation.Use", false);
    solver->updateSetting("Dual.CutStrategy", static_cast<int>(ES_HyperplaneCutStrategy::OnlyExternal));
    solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));

    // Initializing a SHOT problem class
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "ex1223b";

    // Creating the variables
    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Integer, 0.0, 3.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Integer, 1.0, 3.0);

    // All variables are nonlinear, so need to add expression variables as well
    auto nl_x1 = std::make_shared<ExpressionVariable>(x1);
    auto nl_x2 = std::make_shared<ExpressionVariable>(x2);

    // Adding the variables to the problem
    problem->add({ x1, x2 });

    // Creating the objective function
    // minimize -x1 -2x2

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    problem->add(objective);

    objective->add(std::make_shared<LinearTerm>(-1.0, x1));
    objective->add(std::make_shared<LinearTerm>(-2.0, x2));

    // Creating the constraint e1: 0.1 e^x2 + x1^2 + x2 <= 10;
    auto e1 = std::make_shared<NonlinearConstraint>("e1", SHOT_DBL_MIN, 10.0);
    e1->add(std::make_shared<QuadraticTerm>(1.0, x1, x1));
    e1->add(std::make_shared<LinearTerm>(1.0, x2));

    e1->add(std::make_shared<ExpressionProduct>(
        std::make_shared<ExpressionConstant>(0.1), std::make_shared<ExpressionExp>(nl_x2)));
    problem->add(e1);

    // Creating the constraint e2: e^x1 / x2  <= 3;
    auto e2 = std::make_shared<NonlinearConstraint>("e2", SHOT_DBL_MIN, 3.0);

    e2->add(std::make_shared<ExpressionDivide>(std::make_shared<ExpressionExp>(nl_x1), nl_x2));
    problem->add(e2);

    // Finalize the problem object (after this no changes should be made)
    problem->updateProperties();
    problem->finalize();
    solver->setProblem(problem, problem);

    // Writing the problem to console
    std::cout << '\n';
    std::cout << "Problem created:\n\n";
    std::cout << env->problem << '\n';

    // Writing the reformulated problem to console
    std::cout << '\n';
    std::cout << "Reformulated problem created:\n\n";
    std::cout << env->reformulatedProblem << '\n';

    // Register external hyperplane callback
    solver->registerCallback<HyperplaneSelectionContext>(
        [&env](HyperplaneSelectionContext& context)
        {
            std::cout << "External hyperplane callback called at iteration " << context.getIterationNumber()
                      << std::endl;
            std::cout << "Current dual bound: " << context.getDualBound() << std::endl;
            std::cout << "Current primal bound: " << context.getPrimalBound() << std::endl;
            std::cout << "Number of solution points: " << context.getSolutionPoints().size() << std::endl;

            int numberOfHyperplanes = 0;

            // Example: Add a simple cutting plane if we have solution points
            if(!context.getSolutionPoints().empty() && context.getIterationNumber() > 0)
            {
                for(const auto& solPoint : context.getSolutionPoints())
                {
                    std::cout << "\nSolution point: \n";
                    Utilities::displayVector(solPoint.point);

                    // The constraint with the largest error, read from the problem, since setProblem() can replace
                    // or rewrite the constraints it was given
                    auto constraint = std::dynamic_pointer_cast<NumericConstraint>(
                        context.getReformulatedProblem()->getConstraint(solPoint.maxDeviation.index));

                    double funcValue = constraint->calculateFunctionValue(solPoint.point) - constraint->valueRHS;
                    auto gradient = constraint->calculateGradient(solPoint.point, false);

                    // This is just an example - in practice you'd generate meaningful hyperplanes
                    ExternalHyperplane hyperplane;

                    double constant = funcValue;
                    constant += (-gradient[env->reformulatedProblem->getVariable(0)]) * solPoint.point.at(0);
                    constant += (-gradient[env->reformulatedProblem->getVariable(1)]) * solPoint.point.at(1);

                    // Set hyperplane properties
                    hyperplane.variableIndexes = { 0, 1 }; // x1, x2
                    hyperplane.variableCoefficients.emplace_back() = gradient[env->reformulatedProblem->getVariable(0)];
                    hyperplane.variableCoefficients.emplace_back() = gradient[env->reformulatedProblem->getVariable(1)];
                    hyperplane.rhsValue = -constant; // RHS
                    hyperplane.isGlobal = true;
                    hyperplane.description = fmt::format("hyp_{}", context.getIterationNumber());
                    hyperplane.source = E_HyperplaneSource::External;

                    context.addHyperplane(hyperplane);
                    numberOfHyperplanes++;

                    std::cout << "Generated hyperplane variable coefficients: \n";
                    Utilities::displayVector(hyperplane.variableCoefficients);
                    std::cout << "RHS value: " << hyperplane.rhsValue << std::endl;

                    break; // Only add one hyperplane per iterations
                }
            }

            std::cout << "Added " << numberOfHyperplanes << " external hyperplanes" << std::endl;
        });

    solver->solveProblem();

    auto filename = "dualiter_problem.lp";

    env->dualSolver->MIPSolver->writeProblemToFile(filename);

    if(solver->getPrimalSolutions().size() > 0)
    {
        std::cout << "Solution found: \n";
        std::cout << std::endl << "Objective value: " << solver->getPrimalSolution().objValue << std::endl;
        std::cout << std::endl << "Solution point: \n";
        Utilities::displayVector(solver->getPrimalSolution().point);

        if(solver->getPrimalSolution().objValue == -8 && solver->getPrimalSolution().point.size() == 2
            && solver->getPrimalSolution().point[0] == 2 && solver->getPrimalSolution().point[1] == 3)
        {
            std::cout << "Ok, solution is correct!" << std::endl;
            passed = true;
        }
        else
        {
            std::cout << "Error: solution is not correct!" << std::endl;
            passed = false;
        }
    }
    else
    {
        passed = false;
    }

    return passed;
}

// The ex1223b MINLP instance, finalized but not given to a solver
static ProblemPtr MakeEx1223bProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "ex1223b";

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 10.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 10.0);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.0, 10.0);
    auto b4 = std::make_shared<Variable>("b4", E_VariableType::Binary);
    auto b5 = std::make_shared<Variable>("b5", E_VariableType::Binary);
    auto b6 = std::make_shared<Variable>("b6", E_VariableType::Binary);
    auto b7 = std::make_shared<Variable>("b7", E_VariableType::Binary);

    auto nl_x1 = std::make_shared<ExpressionVariable>(x1);
    auto nl_x2 = std::make_shared<ExpressionVariable>(x2);
    auto nl_x3 = std::make_shared<ExpressionVariable>(x3);
    auto nl_b4 = std::make_shared<ExpressionVariable>(b4);
    auto nl_b5 = std::make_shared<ExpressionVariable>(b5);
    auto nl_b6 = std::make_shared<ExpressionVariable>(b6);
    auto nl_b7 = std::make_shared<ExpressionVariable>(b7);

    problem->add({ x1, x2, x3, b4, b5, b6, b7 });

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    problem->add(objective);
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-1), nl_b4)));
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-2), nl_b5)));
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-1), nl_b6)));
    objective->add(std::make_shared<ExpressionNegate>(std::make_shared<ExpressionLog>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(1), nl_b7))));
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-1), nl_x1)));
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-2), nl_x2)));
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-3), nl_x3)));

    auto e1 = std::make_shared<LinearConstraint>("e1", SHOT_DBL_MIN, 5.0);
    e1->add(std::make_shared<LinearTerm>(1.0, x1));
    e1->add(std::make_shared<LinearTerm>(1.0, x2));
    e1->add(std::make_shared<LinearTerm>(1.0, x3));
    e1->add(std::make_shared<LinearTerm>(1.0, b4));
    e1->add(std::make_shared<LinearTerm>(1.0, b5));
    e1->add(std::make_shared<LinearTerm>(1.0, b6));
    problem->add(e1);

    auto e2 = std::make_shared<QuadraticConstraint>("e2", SHOT_DBL_MIN, 5.5);
    e2->add(std::make_shared<QuadraticTerm>(1.0, b6, b6));
    e2->add(std::make_shared<QuadraticTerm>(1.0, x1, x1));
    e2->add(std::make_shared<QuadraticTerm>(1.0, x2, x2));
    e2->add(std::make_shared<QuadraticTerm>(1.0, x3, x3));
    problem->add(e2);

    auto e3 = std::make_shared<LinearConstraint>("e3", SHOT_DBL_MIN, 1.2);
    e3->add(std::make_shared<LinearTerm>(1.0, x1));
    e3->add(std::make_shared<LinearTerm>(1.0, b4));
    problem->add(e3);

    auto e4 = std::make_shared<LinearConstraint>("e4", SHOT_DBL_MIN, 1.8);
    e4->add(std::make_shared<LinearTerm>(1.0, x2));
    e4->add(std::make_shared<LinearTerm>(1.0, b5));
    problem->add(e4);

    auto e5 = std::make_shared<LinearConstraint>("e5", SHOT_DBL_MIN, 2.5);
    e5->add(std::make_shared<LinearTerm>(1.0, x3));
    e5->add(std::make_shared<LinearTerm>(1.0, b6));
    problem->add(e5);

    auto e6 = std::make_shared<LinearConstraint>("e6", SHOT_DBL_MIN, 1.2);
    e6->add(std::make_shared<LinearTerm>(1.0, x1));
    e6->add(std::make_shared<LinearTerm>(1.0, b7));
    problem->add(e6);

    auto e7 = std::make_shared<QuadraticConstraint>("e7", SHOT_DBL_MIN, 1.64);
    e7->add(std::make_shared<QuadraticTerm>(1.0, b5, b5));
    e7->add(std::make_shared<QuadraticTerm>(1.0, x2, x2));
    problem->add(e7);

    auto e8 = std::make_shared<QuadraticConstraint>("e8", SHOT_DBL_MIN, 4.25);
    e8->add(std::make_shared<QuadraticTerm>(1.0, b6, b6));
    e8->add(std::make_shared<QuadraticTerm>(1.0, x3, x3));
    problem->add(e8);

    auto e9 = std::make_shared<QuadraticConstraint>("e9", SHOT_DBL_MIN, 4.64);
    e9->add(std::make_shared<QuadraticTerm>(1.0, b5, b5));
    e9->add(std::make_shared<QuadraticTerm>(1.0, x3, x3));
    problem->add(e9);

    simplifyNonlinearExpressions(problem, true, true, true);
    problem->updateProperties();
    problem->finalize();

    return (problem);
}

// Build the ex1223b MINLP instance inline and return a ready-to-use solver + environment.
// Reused by multiple tests.
static std::pair<std::unique_ptr<SHOT::Solver>, std::shared_ptr<SHOT::Environment>> MakeEx1223bSolver(
    bool forceNonlinear, const std::function<void(SHOT::Solver&)>& beforeSetProblem)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    if(forceNonlinear)
        solver->updateSetting(
            "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));

    auto problem = MakeEx1223bProblem(env);

    // E.g., registering callbacks that are called in setProblem()
    if(beforeSetProblem)
        beforeSetProblem(*solver);

    solver->setProblem(problem);

    return { std::move(solver), env };
}

bool TestCallbackPrimalCandidateSelection()
{
    bool passed = true;

    // ── Sub-test 1: callback fires at least once ───────────────────────────
    std::cout << "\nSub-test 1: PrimalCandidateCheck callback fires\n";
    {
        auto [solver, env] = MakeEx1223bSolver();
        int candidateCount = 0;

        solver->registerCallback<PrimalCandidateCheckContext>(
            [&candidateCount](PrimalCandidateCheckContext& candidate)
            {
                candidateCount++;
                std::cout << "  Candidate #" << candidateCount << "  obj=" << candidate.getObjectiveValue()
                          << "  iter=" << candidate.getIterationNumber() << "\n";
                // The candidate is accepted since it is not rejected
            });

        solver->solveProblem();

        if(candidateCount >= 1)
        {
            std::cout << "  OK: callback fired " << candidateCount << " time(s)\n";
        }
        else
        {
            std::cout << "  FAIL: callback never fired\n";
            passed = false;
        }
    }

    // ── Sub-test 2: returning false prevents all primal solutions ──────────
    std::cout << "\nSub-test 2: rejecting every candidate blocks all primal solutions\n";
    {
        auto [solver, env] = MakeEx1223bSolver();
        // Cap iterations so the test terminates quickly
        solver->updateSetting("Termination.IterationLimit", 10);
        int rejectedCount = 0;

        solver->registerCallback<PrimalCandidateCheckContext>(
            [&rejectedCount](PrimalCandidateCheckContext& candidate)
            {
                rejectedCount++;
                std::cout << "  Rejecting candidate obj=" << candidate.getObjectiveValue() << "\n";
                candidate.rejectCandidate(); // reject everything
            });

        solver->solveProblem();

        if(rejectedCount >= 1 && solver->getPrimalSolutions().empty())
        {
            std::cout << "  OK: rejected " << rejectedCount << " candidate(s), no primal solution recorded\n";
        }
        else
        {
            std::cout << "  FAIL: rejectedCount=" << rejectedCount
                      << "  primalSolutions=" << solver->getPrimalSolutions().size() << "\n";
            passed = false;
        }
    }

    // ── Sub-test 3: selective rejection reduces number of incumbents ───────
    std::cout << "\nSub-test 3: selective rejection reduces accepted incumbents\n";
    {
        // Run A: accept all
        int acceptedA = 0;
        {
            auto [solver, env] = MakeEx1223bSolver();
            solver->registerCallback<PrimalCandidateCheckContext>([](PrimalCandidateCheckContext&) { });
            solver->registerCallback<NewPrimalSolutionContext>(
                [&acceptedA](NewPrimalSolutionContext&) { acceptedA++; });
            solver->solveProblem();
        }

        // Run B: reject candidates with obj > 5
        int acceptedB = 0;
        {
            auto [solver, env] = MakeEx1223bSolver();
            solver->registerCallback<PrimalCandidateCheckContext>(
                [](PrimalCandidateCheckContext& candidate)
                {
                    if(candidate.getObjectiveValue() > 5.0)
                        candidate.rejectCandidate();
                });
            solver->registerCallback<NewPrimalSolutionContext>(
                [&acceptedB](NewPrimalSolutionContext&) { acceptedB++; });
            solver->solveProblem();
        }

        std::cout << "  Accept-all incumbents: " << acceptedA << "  Selective incumbents: " << acceptedB << "\n";

        if(acceptedB <= acceptedA)
        {
            std::cout << "  OK: selective rejection did not produce more incumbents\n";
        }
        else
        {
            std::cout << "  FAIL: selective rejection produced MORE incumbents than accept-all\n";
            passed = false;
        }
    }

    if(!passed)
        std::cout << "\nTestCallbackPrimalCandidateSelection FAILED\n";
    else
        std::cout << "\nTestCallbackPrimalCandidateSelection PASSED\n";

    return passed;
}

bool TestCallbackESHInteriorPoint()
{
    bool passed = true;

    // ── Phase 1: Solve ex1223b with default ESH strategy and capture the interior point ──
    std::cout << "\nPhase 1: Solving ex1223b with default ESH strategy to obtain an interior point\n";

    VectorDouble capturedInteriorPoint;
    double phase1ObjValue = SHOT_DBL_MAX;

    {
        auto [solver, env] = MakeEx1223bSolver(true); // force nonlinear strategy so TaskFindInteriorPoint runs

        solver->solveProblem();

        if(solver->getPrimalSolutions().empty())
        {
            std::cout << "Phase 1 FAILED: could not find a primal solution\n";
            return false;
        }

        phase1ObjValue = solver->getPrimalSolution().objValue;
        std::cout << "Phase 1 primal objective: " << phase1ObjValue << "\n";

        if(env->dualSolver->interiorPts.empty())
        {
            std::cout << "Phase 1 FAILED: no interior points found by internal strategy\n";
            return false;
        }

        capturedInteriorPoint = env->dualSolver->interiorPts[0]->point;

        std::cout << "Captured interior point (first " << capturedInteriorPoint.size() << " variables):\n";
        Utilities::displayVector(capturedInteriorPoint);
    }

    // ── Phase 2a: Verify callback fires during normal ESH ──
    std::cout << "\nPhase 2a: Verify ESH interior point callback fires during normal ESH\n";
    {
        auto [solver, env] = MakeEx1223bSolver(true); // force nonlinear strategy so TaskFindInteriorPoint runs
        bool callbackFired = false;
        size_t pointsReceived = 0;

        solver->registerCallback<InteriorPointSearchContext>(
            [&](InteriorPointSearchContext& context)
            {
                callbackFired = true;
                pointsReceived = context.getInteriorPoints().size();
                std::cout << "  ESH interior point callback fired with " << pointsReceived << " current point(s)\n";
                // No points are set, so the current points are kept
            });

        solver->solveProblem();

        if(!callbackFired)
        {
            std::cout << "Phase 2a FAILED: ESH interior point callback was not fired\n";
            passed = false;
        }
        else if(pointsReceived == 0)
        {
            std::cout << "Phase 2a FAILED: callback fired but received no interior points\n";
            passed = false;
        }
        else
        {
            std::cout << "Phase 2a PASSED: callback fired with " << pointsReceived << " interior point(s)\n";
        }
    }

    // ── Phase 2b: Solve with OnlyExternal strategy + inject captured point via callback ──
    std::cout << "\nPhase 2b: Solving with ESH.InteriorPoint.Strategy=OnlyExternal and injecting captured point\n";
    {
        auto [solver, env] = MakeEx1223bSolver(true); // force nonlinear strategy so TaskFindInteriorPoint runs

        solver->updateSetting(
            "Dual.ESH.InteriorPoint.Strategy", static_cast<int>(ES_ESHInteriorPointStrategy::OnlyExternal));

        bool callbackFired = false;

        solver->registerCallback<InteriorPointSearchContext>(
            [&](InteriorPointSearchContext& context)
            {
                callbackFired = true;
                std::cout << "  ESH interior point callback fired (OnlyExternal strategy)\n";
                std::cout << "  interior points from callback: " << context.getInteriorPoints().size()
                          << " (should be 0)\n";
                // Use the captured point from Phase 1
                context.setInteriorPoints({ capturedInteriorPoint });
            });

        solver->solveProblem();

        if(!callbackFired)
        {
            std::cout << "Phase 2b FAILED: callback was not fired\n";
            passed = false;
        }
        else if(solver->getPrimalSolutions().empty())
        {
            std::cout << "Phase 2b FAILED: no primal solution found\n";
            passed = false;
        }
        else
        {
            double phase2ObjValue = solver->getPrimalSolution().objValue;
            std::cout << "Phase 2b primal objective: " << phase2ObjValue << "\n";

            const double tol = 1e-4;
            if(std::abs(phase2ObjValue - phase1ObjValue) <= tol + tol * std::abs(phase1ObjValue))
            {
                std::cout << "Phase 2b PASSED: objective matches Phase 1 within tolerance\n";
            }
            else
            {
                std::cout << "Phase 2b FAILED: objective " << phase2ObjValue << " differs from Phase 1 ("
                          << phase1ObjValue << ") by more than tolerance\n";
                passed = false;
            }
        }
    }

    if(!passed)
        std::cout << "\nTestCallbackESHInteriorPoint FAILED\n";
    else
        std::cout << "\nTestCallbackESHInteriorPoint PASSED\n";

    return passed;
}

struct FirstPrimalSolution
{
    VectorDouble point;
    double objectiveValue;
    E_PrimalSolutionSource source;
};

// The first primal solution found while solving, which is the starting point if it is feasible
static std::optional<FirstPrimalSolution> SolveAndGetFirstPrimalSolution(SHOT::Solver& solver)
{
    std::optional<FirstPrimalSolution> firstSolution;

    solver.registerCallback<NewPrimalSolutionContext>(
        [&firstSolution](NewPrimalSolutionContext& context)
        {
            if(!firstSolution)
                firstSolution
                    = FirstPrimalSolution { context.getPoint(), context.getObjectiveValue(), context.getSource() };
        });

    solver.solveProblem();

    return (firstSolution);
}

bool TestAMPLInitialValues()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

    if(!solver->setProblem("data/ncvx_min_div.nl"))
    {
        std::cout << "  Could not load data/ncvx_min_div.nl\n";
        return false;
    }

    // ncvx_min_div.nl: x1 segment gives var 2 = 1.0; vars 0,1 have no initial value so get lb (0.5, 0.1)
    auto startingPoint = solver->getStartingPoint();

    if(startingPoint.size() != 3)
    {
        std::cout << fmt::format("  The starting point has {} values, expected 3\n", startingPoint.size());
        return false;
    }

    bool passed = std::abs(startingPoint[0] - 0.5) < 1e-10 && std::abs(startingPoint[1] - 0.1) < 1e-10
        && std::abs(startingPoint[2] - 1.0) < 1e-10;

    std::cout << fmt::format("  Starting point: ({}, {}, {})", startingPoint[0], startingPoint[1], startingPoint[2]);
    if(passed)
        std::cout << " - correct\n";
    else
        std::cout << fmt::format(" - FAILED, expected (0.5, 0.1, 1.0)\n");

    // 0 constraints => initial point is always feasible and accepted as the first primal solution
    auto firstSolution = SolveAndGetFirstPrimalSolution(*solver);

    if(!firstSolution || firstSolution->source != E_PrimalSolutionSource::ExternalPrimalSolution)
    {
        std::cout << "  The first primal solution is not the starting point\n";
        return false;
    }

    auto& pt = firstSolution->point;
    if(std::abs(pt[0] - 0.5) > 1e-10 || std::abs(pt[1] - 0.1) > 1e-10 || std::abs(pt[2] - 1.0) > 1e-10)
    {
        std::cout << fmt::format(
            "  First primal solution ({}, {}, {}) - FAILED, expected (0.5, 0.1, 1.0)\n", pt[0], pt[1], pt[2]);
        passed = false;
    }

    return passed;
}

bool TestAMPLInitialValuesOutOfBounds()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

    if(!solver->setProblem("data/ncvx_min_div_oob.nl"))
    {
        std::cout << "  Could not load data/ncvx_min_div_oob.nl\n";
        return false;
    }

    // x3 segment: var 0=0.8 (ub=0.6), var 1=0.05 (lb=0.1), var 2=2.0 (ub=1.0)
    // all three are out of bounds and should be projected to {0.6, 0.1, 1.0} when the point is added as a solution
    auto firstSolution = SolveAndGetFirstPrimalSolution(*solver);

    if(!firstSolution || firstSolution->source != E_PrimalSolutionSource::ExternalPrimalSolution)
    {
        std::cout << "  No primal solution found from out-of-bounds initial values\n";
        return false;
    }

    auto& pt = firstSolution->point;
    bool passed = std::abs(pt[0] - 0.6) < 1e-10 && std::abs(pt[1] - 0.1) < 1e-10 && std::abs(pt[2] - 1.0) < 1e-10;

    std::cout << fmt::format("  Raw initial values: (0.8, 0.05, 2.0)\n");
    std::cout << fmt::format("  Projected point:    ({}, {}, {})", pt[0], pt[1], pt[2]);
    if(passed)
        std::cout << " - correct\n";
    else
        std::cout << fmt::format(" - FAILED, expected (0.6, 0.1, 1.0)\n");

    return passed;
}

// Verifies that an ordinary solve is never reported as a user abort. The dual solver is interrupted by SHOT itself
// whenever a termination criterion is met in a callback, and that interruption used to be indistinguishable from a
// termination requested by the user.
// The dual bound of a convex problem must be closed even when a constraint is infinite outside its domain. The
// perspective x^2/z of nlp-cvx_204_010 is infinite where z is zero, and both the interior point search and the
// generation of the hyperplanes ended up in such a point: no interior point was found, the hyperplanes generated
// in the solution point had infinite coefficients and were thrown away, and the solve stopped with the dual bound
// -2 for the optimum -1.207 and the message that no additional dual cuts can be added. Note that the instance
// tests accept that outcome, since they only require the optimum to lie between the bounds.
bool TestDualBoundOfPerspectiveConstraint()
{
    const double expectedObjective = -1.2071067837918394;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Critical));
    solver->updateSetting("Termination.TimeLimit", 30.0);

    if(!solver->setProblem("data/instances/minlp_tests_jl/nlp-cvx_204_010.jl.nl"))
    {
        std::cout << "Could not set problem!\n";
        return (false);
    }

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving problem\n";
        return (false);
    }

    if(env->results->terminationReason != E_TerminationReason::AbsoluteGap
        && env->results->terminationReason != E_TerminationReason::RelativeGap)
    {
        std::cout << "The objective gap was not closed: " << env->results->terminationReasonDescription << '\n';
        return (false);
    }

    double primalBound = solver->getPrimalBound();
    double dualBound = solver->getGlobalDualBound();

    std::cout << "  Objective bounds are [" << dualBound << ", " << primalBound << "], the optimum is "
              << expectedObjective << '\n';

    if(std::abs(primalBound - expectedObjective) > 1e-2 || std::abs(dualBound - expectedObjective) > 1e-2)
    {
        std::cout << "The bounds do not agree with the optimum.\n";
        return (false);
    }

    return (true);
}

// A constraint whose nonlinear or quadratic terms only involve fixed variables holds nothing nonlinear once those
// terms are folded into the constant, and must be classified as the linear constraint it has become. Leaving it
// among the nonlinear or quadratic constraints puts it in a class it does not belong to, where it is counted in
// none of them and, in the nl case, is carried along with no variables left in its expression.
bool TestConstraintClassesForFixedVariables(const std::string& problemFile)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Critical));

    if(!solver->setProblem(problemFile))
    {
        std::cout << "Error while reading " << problemFile << '\n';
        return (false);
    }

    bool passed = true;

    for(auto& problem : { env->problem, env->reformulatedProblem })
    {
        auto& properties = problem->properties;

        if(properties.numberOfNumericConstraints
            != properties.numberOfLinearConstraints + properties.numberOfQuadraticConstraints
                + properties.numberOfNonlinearConstraints)
        {
            std::cout << "The constraint classes do not add up to the number of constraints: "
                      << properties.numberOfNumericConstraints << " != " << properties.numberOfLinearConstraints
                      << " + " << properties.numberOfQuadraticConstraints << " + "
                      << properties.numberOfNonlinearConstraints << '\n';
            passed = false;
        }

        for(auto& C : problem->nonlinearConstraints)
        {
            if(C->properties.hasNonlinearExpression && C->variablesInNonlinearExpression.size() == 0)
            {
                std::cout << "Constraint " << C->name << " is nonlinear but its expression has no variables\n";
                passed = false;
            }
        }
    }

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving " << problemFile << '\n';
        return (false);
    }

    double objectiveValue = env->results->getPrimalBound();

    if(std::abs(objectiveValue - 1.0) > 1e-6)
    {
        std::cout << "Expected an objective value of 1, got " << objectiveValue << '\n';
        passed = false;
    }

    return passed;
}

bool TestCallbackGenericContext()
{
    bool passed = true;

    // A callback registered for two locations is called at exactly those locations, with the context classes for
    // them
    auto [solver, env] = MakeEx1223bSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    std::set<E_CallbackLocation> locations;
    bool contextClassesMatch = true;
    bool boundContextMatches = true;
    int boundEvents = 0;

    solver->registerCallback(E_CallbackLocation::PrimalCandidateCheck | E_CallbackLocation::TerminationCheck,
        [&locations, &contextClassesMatch](CallbackContext& context)
        {
            locations.insert(context.getLocation());

            auto candidate = context.as<PrimalCandidateCheckContext>();
            auto termination = context.as<TerminationCheckContext>();

            // Exactly one of the classes is that of the location
            if((candidate != nullptr) == (termination != nullptr))
                contextClassesMatch = false;

            if(context.as<NewPrimalSolutionContext>() != nullptr)
                contextClassesMatch = false;

            if(candidate != nullptr && candidate->getPoint().size() != 7)
                contextClassesMatch = false;
        });

    solver->registerCallback<BoundsUpdatedContext>(
        [&](BoundsUpdatedContext& context)
        {
            boundEvents++;
            if(context.getLocation() != E_CallbackLocation::BoundsUpdated || !context.hasChanged()
                || context.isPrimalBoundChanged() != (context.getPreviousPrimalBound() != context.getPrimalBound())
                || context.isDualBoundChanged() != (context.getPreviousDualBound() != context.getDualBound())
                || context.isGlobalDualBoundChanged()
                    != (context.getPreviousGlobalDualBound() != context.getGlobalDualBound()))
                boundContextMatches = false;
        });

    solver->solveProblem();

    std::set<E_CallbackLocation> expectedLocations
        = { E_CallbackLocation::PrimalCandidateCheck, E_CallbackLocation::TerminationCheck };

    if(locations != expectedLocations)
    {
        std::cout << "The callback was not called at exactly the locations it was registered for\n";
        passed = false;
    }

    if(!contextClassesMatch)
    {
        std::cout << "The class of a context was not that of its location\n";
        passed = false;
    }

    if(boundEvents == 0 || !boundContextMatches)
    {
        std::cout << "The bound update callback did not report the changed bounds correctly\n";
        passed = false;
    }

    return passed;
}

bool TestCallbackFailure()
{
    bool passed = true;

    // An exception in a callback discards the actions of the callbacks at that location, stops all callbacks and
    // SHOT, and is rethrown by solveProblem()
    auto [solver, env] = MakeEx1223bSolver(true); // the nonlinear strategy has the PrimalCandidateSearch location
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    bool failed = false;
    int callsAfterFailure = 0;
    int laterCallbackCalls = 0;

    auto locations = E_CallbackLocation::PrimalCandidateSearch | E_CallbackLocation::NewPrimalSolution
        | E_CallbackLocation::TerminationCheck;

    solver->registerCallback(locations,
        [&failed, &callsAfterFailure](CallbackContext& context)
        {
            if(failed)
            {
                callsAfterFailure++;
                return;
            }

            if(auto search = context.as<PrimalCandidateSearchContext>())
            {
                // A feasible solution is queued, but must be discarded since the callback fails
                search->addPrimalSolution(VectorDouble(7, 0.0));
                failed = true;
                throw std::runtime_error("the callback failed");
            }
        });

    solver->registerCallback(locations,
        [&failed, &callsAfterFailure, &laterCallbackCalls](CallbackContext& context)
        {
            if(context.getLocation() == E_CallbackLocation::PrimalCandidateSearch)
                laterCallbackCalls++;

            if(failed)
                callsAfterFailure++;
        });

    bool exceptionRethrown = false;

    try
    {
        solver->solveProblem();
    }
    catch(const std::runtime_error& e)
    {
        exceptionRethrown = (std::string(e.what()) == "the callback failed");
    }

    if(!failed || !exceptionRethrown)
    {
        std::cout << "The exception of the callback was not rethrown by solveProblem()\n";
        passed = false;
    }

    if(laterCallbackCalls != 0 || callsAfterFailure != 0)
    {
        std::cout << "Callbacks were called after the failure: " << laterCallbackCalls << " at the failing location, "
                  << callsAfterFailure << " in total\n";
        passed = false;
    }

    if(env->results->terminationReason != E_TerminationReason::Error)
    {
        std::cout << "The termination reason is not Error\n";
        passed = false;
    }

    for(auto& S : env->results->primalSolutions)
    {
        if(S.sourceType == E_PrimalSolutionSource::ExternalPrimalSolution)
        {
            std::cout << "The solution queued by the failing callback was added\n";
            passed = false;
        }
    }

    return passed;
}

// The variables of the model are x1, x2, x3 in [0, 10] and the binaries b4, ..., b7. Bound tightening gives x1 <= 1.2,
// x2 <= 1.8 and x3 <= 2.5, and the optimum 4.5796 is at x = (0.2, 0.8, 1.908) and b = (1, 1, 0, 1).
bool TestCallbackBoundTightening()
{
    bool passed = true;

    auto silence = [](SHOT::Solver& solver)
    { solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off)); };

    // The callback is called once for the original and once for the reformulated problem, with SHOT's bounds
    {
        std::vector<bool> isReformulated;
        std::vector<VectorDouble> upperBounds;
        bool problemsMatch = true;

        auto [solver, env] = MakeEx1223bSolver(false,
            [&](SHOT::Solver& setupSolver)
            {
                silence(setupSolver);
                setupSolver.registerCallback<BoundTighteningContext>(
                    [&](BoundTighteningContext& context)
                    {
                        isReformulated.push_back(context.isReformulatedProblem());
                        upperBounds.push_back(context.getVariableUpperBounds());

                        // The first call tightens the presolved problem, a copy of the original problem
                        auto expected = context.isReformulatedProblem() ? context.getReformulatedProblem()
                                                                        : context.getPresolvedProblem();

                        if(!expected || context.getProblem() != expected
                            || context.getProblem() == context.getOriginalProblem()
                            || (!context.isReformulatedProblem() && context.getReformulatedProblem())
                            || (int)context.getVariableLowerBounds().size() != expected->properties.numberOfVariables)
                            problemsMatch = false;
                    });
            });

        if(isReformulated != std::vector<bool> { false, true } || !problemsMatch)
        {
            std::cout << "  The callback was not called for the original and then the reformulated problem\n";
            passed = false;
        }
        else if(std::abs(upperBounds[0][0] - 1.2) > 1e-8 || std::abs(upperBounds[1][0] - 1.2) > 1e-8)
        {
            std::cout << "  The callback did not get the bounds from SHOT's bound tightening\n";
            passed = false;
        }
    }

    // Without SHOT's bound tightening, the callback gets the bounds of the model, and only its own bounds are used.
    // The bounds of x1, x2 and x3, which share constraints, cut off the optimum
    {
        double modelUpperBound = 0.0;
        VectorDouble reformulatedLowerBounds;
        VectorDouble reformulatedUpperBounds;
        VectorDouble proposedLowerBounds;

        auto [solver, env] = MakeEx1223bSolver(false,
            [&](SHOT::Solver& setupSolver)
            {
                silence(setupSolver);
                setupSolver.updateSetting("Presolve.FeasibilityBased.Use", false);
                setupSolver.registerCallback<BoundTighteningContext>(
                    [&](BoundTighteningContext& context)
                    {
                        if(context.isReformulatedProblem())
                        {
                            reformulatedLowerBounds = context.getVariableLowerBounds();
                            reformulatedUpperBounds = context.getVariableUpperBounds();
                            context.setVariableBounds(1, 0.0, 0.5); // also a bound in the original problem
                            return;
                        }

                        modelUpperBound = context.getVariableUpperBounds()[0];
                        context.setVariableBounds(0, -std::numeric_limits<double>::infinity(), 0.5);
                        context.setVariableBounds(2, 0.2, 1.5);
                        context.setVariableBounds(2, 0.0, 1.4); // intersected with the bounds proposed before
                        context.setVariableBounds(3, 0.3, 1.0); // rounded to [1, 1]
                        proposedLowerBounds = context.getProposedVariableLowerBounds();
                    });
            });

        if(modelUpperBound != 10.0)
        {
            std::cout << "  The callback did not get the bounds of the model without bound tightening\n";
            passed = false;
        }

        if(proposedLowerBounds.size() != 7 || proposedLowerBounds[2] != 0.2 || proposedLowerBounds[3] != 1.0)
        {
            std::cout << "  The proposed bounds were not intersected or rounded\n";
            passed = false;
        }

        if(reformulatedUpperBounds.size() < 7 || reformulatedLowerBounds[0] != 0.0 || reformulatedUpperBounds[0] != 0.5
            || reformulatedLowerBounds[2] != 0.2 || reformulatedUpperBounds[2] != 1.4
            || reformulatedLowerBounds[3] != 1.0)
        {
            std::cout << "  The reformulated problem does not have the bounds given by the callback\n";
            passed = false;
        }

        if(env->problem->getVariableUpperBound(1) != 0.5 || env->reformulatedProblem->getVariableUpperBound(1) != 0.5)
        {
            std::cout << "  The bound given for the reformulated problem is not in both problems\n";
            passed = false;
        }

        solver->solveProblem();

        if(!solver->hasPrimalSolution())
        {
            std::cout << "  No primal solution was found with the bounds given by the callback\n";
            passed = false;
        }
        else
        {
            auto solution = solver->getPrimalSolution().point;

            if(solution[0] > 0.5 + 1e-6 || solution[1] > 0.5 + 1e-6 || solution[2] > 1.4 + 1e-6
                || solution[2] < 0.2 - 1e-6 || solution[3] < 1.0 - 1e-6 || solver->getPrimalBound() < 4.58)
            {
                std::cout << fmt::format(
                    "  The solution with the primal bound {} is not in the bounds given by the callback\n",
                    solver->getPrimalBound());
                passed = false;
            }
        }
    }

    // The objective bounds over the bounds given by the callback are used also without SHOT's bound tightening: the
    // objective is 20 with all variables fixed to zero
    {
        auto [solver, env] = MakeEx1223bSolver(false,
            [&](SHOT::Solver& setupSolver)
            {
                silence(setupSolver);
                setupSolver.updateSetting("Presolve.FeasibilityBased.Use", false);
                setupSolver.registerCallback<BoundTighteningContext>(
                    [&](BoundTighteningContext& context)
                    {
                        if(!context.isReformulatedProblem())
                            context.setVariableBounds(VectorDouble(7, 0.0), VectorDouble(7, 0.0));
                    });
            });

        if(std::abs(env->dualSolver->cutOffToUse - 20.0) > 1e-8)
        {
            std::cout << fmt::format(
                "  The cutoff is {}, not the objective bound 20 given by the bounds\n", env->dualSolver->cutOffToUse);
            passed = false;
        }
    }

    // Bound tightening is repeated after the callback only with UseAfterCallback: with b4 = 1, the constraint
    // x1 + b4 <= 1.2 gives x1 <= 0.2. Only the original problem is tightened, since the bound tightening of the
    // reformulated problem would find the bound as well
    for(bool useAfterCallback : { false, true })
    {
        SHOT::Solver solver;
        applyTestMIPSolver(solver);
        auto env = solver.getEnvironment();
        silence(solver);
        solver.updateSetting("Presolve.FeasibilityBased.UseAfterCallback", useAfterCallback);
        solver.registerCallback<BoundTighteningContext>(
            [](BoundTighteningContext& context) { context.setVariableBounds(3, 1.0, 1.0); });

        env->problem = MakeEx1223bProblem(env);
        PresolveStrategy(env, env->problem).run();

        double expectedUpperBound = useAfterCallback ? 0.2 : 1.2;

        if(std::abs(env->problem->getVariableUpperBound(0) - expectedUpperBound) > 1e-8)
        {
            std::cout << fmt::format("  The upper bound of x1 is {}, expected {} with UseAfterCallback = {}\n",
                env->problem->getVariableUpperBound(0), expectedUpperBound, useAfterCallback);
            passed = false;
        }
    }

    // Invalid bounds throw, and so does setProblem() if the callback does not catch the exception
    {
        int numberOfInvalidBoundsRejected = 0;
        bool exceptionRethrown = false;

        try
        {
            MakeEx1223bSolver(false,
                [&](SHOT::Solver& solver)
                {
                    silence(solver);
                    solver.registerCallback<BoundTighteningContext>(
                        [&](BoundTighteningContext& context)
                        {
                            auto rejects = [&](const std::function<void()>& action)
                            {
                                try
                                {
                                    action();
                                }
                                catch(const std::invalid_argument&)
                                {
                                    numberOfInvalidBoundsRejected++;
                                }
                            };

                            rejects([&]() { context.setVariableBounds(0, 1.0, 0.5); });
                            rejects([&]() { context.setVariableBounds(0, std::nan(""), 0.5); });
                            rejects([&]() { context.setVariableBounds(7, 0.0, 0.5); });
                            rejects([&]() { context.setVariableBounds(VectorDouble(6, 0.0), VectorDouble(6, 0.0)); });
                            rejects([&]() { context.setVariableBounds(3, 0.2, 0.8); }); // empty after rounding

                            // Does not intersect the bounds after bound tightening, x1 <= 1.2
                            context.setVariableBounds(0, 2.0, 3.0);
                        });
                });
        }
        catch(const std::invalid_argument&)
        {
            exceptionRethrown = true;
        }

        if(numberOfInvalidBoundsRejected != 5 || !exceptionRethrown)
        {
            std::cout << fmt::format(
                "  {} of 5 invalid bounds were rejected, and the exception was {}rethrown by setProblem()\n",
                numberOfInvalidBoundsRejected, exceptionRethrown ? "" : "not ");
            passed = false;
        }
    }

    return passed;
}

bool TestPrimalSolutionPool()
{
    bool passed = true;

    // The solution pool keeps the best solutions, sorted with the incumbent first, and only a solution better than
    // the incumbent changes the primal bound
    auto [solver, env] = MakeEx1223bSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Output.SaveNumberOfSolutions", 3);

    auto makeSolution = [](double objectiveValue, double firstValue)
    {
        PrimalSolution solution;
        solution.point = VectorDouble(7, 0.0);
        solution.point[0] = firstValue;
        solution.objValue = objectiveValue;
        solution.sourceType = E_PrimalSolutionSource::ExternalPrimalSolution;
        return (solution);
    };

    auto check = [&passed, &checkEnv = env](const std::string& step, std::vector<double> expectedObjectives,
                     double expectedIncumbentFirstValue)
    {
        auto& pool = checkEnv->results->primalSolutions;

        std::vector<double> objectives;
        for(auto& S : pool)
            objectives.push_back(S.objValue);

        if(objectives != expectedObjectives)
        {
            std::cout << step << ": the objective values in the solution pool are not the expected ones\n";
            passed = false;
            return;
        }

        if(checkEnv->results->getPrimalBound() != expectedObjectives.front()
            || checkEnv->results->primalSolution.at(0) != expectedIncumbentFirstValue
            || pool.front().point.at(0) != expectedIncumbentFirstValue)
        {
            std::cout << step << ": the incumbent or the primal bound is not the expected one\n";
            passed = false;
        }
    };

    env->results->addPrimalSolution(makeSolution(10.0, 1.0));
    check("First solution", { 10.0 }, 1.0);

    env->results->addPrimalSolution(makeSolution(12.0, 2.0));
    check("Worse solution", { 10.0, 12.0 }, 1.0);

    // Better than the worst solution but worse than the incumbent: added to the pool, but not the incumbent
    env->solutionStatistics.hasReductionCutBeenAddedSincePrimalImprovement = true;
    env->results->addPrimalSolution(makeSolution(11.0, 3.0));
    check("Solution between the best and the worst", { 10.0, 11.0, 12.0 }, 1.0);

    if(!env->solutionStatistics.hasReductionCutBeenAddedSincePrimalImprovement)
    {
        std::cout << "A solution that is not an improvement was counted as one\n";
        passed = false;
    }

    // The pool is full and the solution is worse than all in it
    env->results->addPrimalSolution(makeSolution(13.0, 4.0));
    check("Worse solution with a full pool", { 10.0, 11.0, 12.0 }, 1.0);

    // A new incumbent replaces the worst solution
    env->results->addPrimalSolution(makeSolution(9.0, 5.0));
    check("Better solution with a full pool", { 9.0, 10.0, 11.0 }, 5.0);

    if(env->solutionStatistics.hasReductionCutBeenAddedSincePrimalImprovement)
    {
        std::cout << "An improvement of the primal bound was not counted as one\n";
        passed = false;
    }

    // A solution with the same objective value as the incumbent but a smaller constraint error replaces it
    auto moreAccurate = makeSolution(9.0, 6.0);
    moreAccurate.maxDeviatingConstraintLinear = PairIndexValue(-1, 0.0);
    moreAccurate.maxDeviatingConstraintQuadratic = PairIndexValue(-1, 0.0);
    moreAccurate.maxDeviatingConstraintNonlinear = PairIndexValue(-1, 0.0);
    env->results->addPrimalSolution(moreAccurate);
    check("More accurate solution", { 9.0, 9.0, 10.0 }, 6.0);

    // The objective values are only compared up to a relative tolerance of 1e-10. In a full pool of two, the incumbent
    // has the objective value 9 and the error 5, and the other solution an almost equal objective value and the
    // error 1. A solution with the same objective value as the other one and the error 3 replaces the incumbent,
    // although it is neither better nor more accurate than the worst solution in the pool
    auto [solver2, env2] = MakeEx1223bSolver();
    solver2->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver2->updateSetting("Output.SaveNumberOfSolutions", 2);

    auto withError = [&makeSolution](double objectiveValue, double firstValue, double error)
    {
        auto solution = makeSolution(objectiveValue, firstValue);
        solution.maxDeviatingConstraintLinear = PairIndexValue(-1, error);
        solution.maxDeviatingConstraintQuadratic = PairIndexValue(-1, error);
        solution.maxDeviatingConstraintNonlinear = PairIndexValue(-1, error);
        return (solution);
    };

    double almostNine = 9.0 + 1e-10;

    env2->results->addPrimalSolution(withError(almostNine, 1.0, 1.0));
    env2->results->addPrimalSolution(withError(9.0, 2.0, 5.0));
    env2->results->addPrimalSolution(withError(almostNine, 3.0, 3.0));

    auto& pool = env2->results->primalSolutions;

    if(pool.size() != 2 || pool.front().point.at(0) != 3.0 || env2->results->primalSolution.at(0) != 3.0
        || pool.back().point.at(0) != 2.0)
    {
        std::cout << "A more accurate solution with an almost equal objective value did not replace the incumbent in "
                     "a full pool\n";
        passed = false;
    }

    return passed;
}

// Checks a reformulated problem at points of the original problem: the values of the auxiliary variables are
// calculated from the point, the constraints added by the reformulation must then be fulfilled, and every original
// constraint must have the same value as the constraints with its name in the reformulated problem
static bool CheckAuxiliaryVariableValues(
    ProblemPtr problem, ProblemPtr reformulatedProblem, const std::vector<VectorDouble>& points)
{
    bool passed = true;

    for(auto& originalPoint : points)
    {
        auto point = originalPoint;
        reformulatedProblem->augmentAuxiliaryVariableValues(point);

        for(auto& C : reformulatedProblem->numericConstraints)
        {
            bool isOriginalConstraint
                = std::any_of(problem->numericConstraints.begin(), problem->numericConstraints.end(),
                    [&C](auto& O) { return (O->name == C->name || O->name + "_rf" == C->name); });

            // Rows added by probing are cuts, which the points do not need to fulfill, and not definitions of
            // auxiliary variables
            if(isOriginalConstraint || C->name.rfind("presolve_probe_", 0) == 0)
                continue;

            auto value = C->calculateNumericValue(point);

            if(value.error > 1e-8)
            {
                std::cout << "The auxiliary constraint " << C->name << " is violated by " << value.error
                          << " at the calculated values of the auxiliary variables\n";
                passed = false;
            }
        }

        for(auto& O : problem->numericConstraints)
        {
            double originalValue = O->calculateNumericValue(originalPoint).normalizedValue;
            double reformulatedValue = SHOT_DBL_MIN;

            // The lower side of a nonlinear constraint with both bounds is a constraint of its own
            for(auto& C : reformulatedProblem->numericConstraints)
            {
                if(C->name == O->name || C->name == O->name + "_rf")
                    reformulatedValue = std::max(reformulatedValue, C->calculateNumericValue(point).normalizedValue);
            }

            if(std::abs(originalValue - reformulatedValue) > 1e-8)
            {
                std::cout << "The constraint " << O->name << " has the value " << originalValue
                          << " in the original problem but " << reformulatedValue << " in the reformulated one\n";
                passed = false;
            }
        }

        if(!passed)
        {
            std::cout << "Point:\n";
            Utilities::displayVector(originalPoint);
            return (false);
        }
    }

    return (passed);
}

// Sums of products of binaries with common factors. The first constraint is b1 * b2 * (2 b3 - b4 + 3 b5 + b6)
// multiplied out, the second b2 * b7 * (2 b3 - b4 + 3 b5 + b6), which shares the inner sum, and the third the first one
// again and a product that shares no binary with the others.
static ProblemPtr MakeFactoredBinaryMonomialProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "factoredbinarymonomials";

    Variables b;

    for(int i = 1; i <= 12; i++)
        b.push_back(std::make_shared<Variable>("b" + std::to_string(i), E_VariableType::Binary));

    problem->add(b);

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

    for(int i = 0; i < 12; i++)
        objective->add(std::make_shared<LinearTerm>(-1.0 - 0.1 * i, b[i]));

    problem->add(objective);

    std::vector<std::pair<int, double>> innerSum
        = { { 2, 2.0 }, { 3, -1.0 }, { 4, 3.0 }, { 5, 1.0 }, { 7, 1.0 }, { 8, 1.0 }, { 10, 2.0 }, { 11, -2.0 } };

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 1.0);
    auto c2 = std::make_shared<NonlinearConstraint>("c2", -0.5, 2.0);
    auto c3 = std::make_shared<NonlinearConstraint>("c3", SHOT_DBL_MIN, 2.5);

    for(auto [index, coefficient] : innerSum)
    {
        c1->add(std::make_shared<MonomialTerm>(coefficient, Variables({ b[0], b[1], b[index] })));
        c2->add(std::make_shared<MonomialTerm>(coefficient, Variables({ b[1], b[6], b[index] })));
        c3->add(std::make_shared<MonomialTerm>(coefficient, Variables({ b[0], b[1], b[index] })));
    }

    c3->add(std::make_shared<MonomialTerm>(2.0, Variables({ b[7], b[8], b[9] })));

    problem->add(c1);
    problem->add(c2);
    problem->add(c3);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestFactoredBinaryMonomials()
{
    bool passed = true;

    std::vector<VectorDouble> points;

    for(int i = 0; i < 4096; i++)
    {
        VectorDouble point(12);

        for(int j = 0; j < 12; j++)
            point[j] = double((i >> j) & 1);

        points.push_back(point);
    }

    // The problem has 17 distinct products of binaries, so they are not factored with a larger minimum
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Model.Reformulation.Monomials.FactorMinimumProducts", 18);

        if(!solver->setProblem(MakeFactoredBinaryMonomialProblem(env)))
        {
            std::cout << "Could not set the problem\n";
            return (false);
        }

        auto factored
            = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::BinaryMonomialFactor)
                  .size();
        auto monomials
            = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::BinaryMonomial).size();

        if(factored != 0 || monomials != 17)
        {
            std::cout << "With at least 18 products required, the reformulation has " << factored
                      << " factored products and " << monomials << " binary monomials, but should have 0 and 17\n";
            passed = false;
        }
    }

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Model.Reformulation.Monomials.FactorMinimumProducts", 17);

    auto problem = MakeFactoredBinaryMonomialProblem(env);

    // The optimum, by enumerating the binary points
    double optimum = SHOT_DBL_MAX;

    for(auto& point : points)
    {
        bool isFeasible = std::all_of(problem->numericConstraints.begin(), problem->numericConstraints.end(),
            [&point](auto& C) { return (C->calculateNumericValue(point).error <= 1e-9); });

        if(isFeasible)
            optimum = std::min(optimum, problem->objectiveFunction->calculateValue(point));
    }

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    // c1: b2 * (2 b3 - b4 + 3 b5 + b6 + b8 + b9 + 2 b11 - 2 b12) and b1 times it; c2: b7 times the same inner sum
    // and b2 times that, also in its lower side with the opposite sign; c3 shares the product of c1 and has one
    // product of binaries
    auto factored
        = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::BinaryMonomialFactor).size();
    auto monomials
        = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::BinaryMonomial).size();

    // b1 and b2 of c1, and b2 and b7 of c2, are factored out of the positive and the negative parts of the inner sum
    // separately
    if(factored != 8 || monomials != 1)
    {
        std::cout << "The reformulation has " << factored << " factored products and " << monomials
                  << " binary monomials, but should have 8 and 1\n";
        passed = false;
    }

    if(!CheckAuxiliaryVariableValues(problem, env->reformulatedProblem, points))
        passed = false;

    if(!solver->solveProblem() || env->results->primalSolution.size() == 0)
    {
        std::cout << "Could not solve the problem\n";
        return (false);
    }

    double objective = env->results->getPrimalBound();

    if(std::abs(objective - optimum) > 1e-6)
    {
        std::cout << "The objective is " << objective << " but the optimum is " << optimum << '\n';
        passed = false;
    }

    return passed;
}

// Two SOS1 sets that share a binary, with a variable of each sign and one with only a negative lower bound. A variable
// without a finite upper bound is added to the first set if unbounded is true.
static ProblemPtr MakeSpecialOrderedSet1Problem(EnvironmentPtr env, bool unbounded)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "sos1";

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 3.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, -2.0, 2.0);
    auto b3 = std::make_shared<Variable>("b3", E_VariableType::Binary, 0.0, 1.0);
    auto x4 = std::make_shared<Variable>("x4", E_VariableType::Real, 0.0, 4.0);
    auto x5 = std::make_shared<Variable>("x5", E_VariableType::Real, -1.0, 0.0);

    Variables variables { x1, x2, b3, x4, x5 };

    for(auto& V : variables)
        problem->add(V);

    // Maximize 2 x1 - 3 x2 + 4 b3 + x4 - 2 x5 subject to x1 + x4 <= 5
    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
    VectorDouble coefficients { 2.0, -3.0, 4.0, 1.0, -2.0 };

    for(size_t i = 0; i < variables.size(); i++)
        objective->add(std::make_shared<LinearTerm>(coefficients[i], variables[i]));

    auto constraint = std::make_shared<LinearConstraint>("c1", SHOT_DBL_MIN, 5.0);
    constraint->add(std::make_shared<LinearTerm>(1.0, x1));
    constraint->add(std::make_shared<LinearTerm>(1.0, x4));
    problem->add(constraint);

    Variables firstSet { x1, x2, b3 };

    if(unbounded)
    {
        auto x6 = std::make_shared<Variable>("x6", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
        problem->add(x6);
        objective->add(std::make_shared<LinearTerm>(-1.0, x6));
        firstSet.push_back(x6);
    }

    problem->add(objective);
    problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::One, firstSet, VectorDouble { }));
    problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::One, Variables { b3, x4, x5 }, VectorDouble { }));

    problem->finalize();

    return (problem);
}

bool TestSpecialOrderedSet1Binaries()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    bool isSupported
        = getMIPSolverCapabilities(static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver")))->SOS1;

    auto problem = MakeSpecialOrderedSet1Problem(env, false);

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    // Without SOS1 support, x1, x2, x4 and x5 get binaries, and b3 is its own
    auto binaries
        = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::SpecialOrderedSet1).size();
    auto sets = env->reformulatedProblem->specialOrderedSets.size();

    if(binaries != (isSupported ? 0 : 4) || sets != (isSupported ? 2 : 0))
    {
        std::cout << "The reformulated problem has " << binaries << " SOS1 binaries and " << sets
                  << " special ordered sets\n";
        passed = false;
    }

    // The points that fulfill both sets
    std::vector<VectorDouble> points;

    for(double x1 : { 0.0, 1.5, 3.0 })
    {
        for(double x2 : { -2.0, 0.0, 1.0 })
        {
            for(double b3 : { 0.0, 1.0 })
            {
                for(double x4 : { 0.0, 2.0, 4.0 })
                {
                    for(double x5 : { -1.0, -0.5, 0.0 })
                    {
                        int first = (x1 != 0.0) + (x2 != 0.0) + (b3 != 0.0);
                        int second = (b3 != 0.0) + (x4 != 0.0) + (x5 != 0.0);

                        if(first <= 1 && second <= 1)
                            points.push_back(VectorDouble { x1, x2, b3, x4, x5 });
                    }
                }
            }
        }
    }

    if(!CheckAuxiliaryVariableValues(problem, env->reformulatedProblem, points))
        passed = false;

    // The first set gives at most 6 with x1 = 3 or x2 = -2, and the second at most 4 with x4 = 4, which x1 = 3 does
    // not allow; b3 = 1 uses both sets for 4
    if(!solver->solveProblem() || env->results->primalSolution.size() == 0
        || std::abs(env->results->getPrimalBound() - 10.0) > 1e-6)
    {
        std::cout << "The objective is " << env->results->getPrimalBound() << " but the optimum is 10\n";
        passed = false;
    }

    // Without finite bounds, the set can only be given to a MIP solver with SOS1 support
    auto unboundedSolver = createTestSolver();
    unboundedSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    if(unboundedSolver->setProblem(MakeSpecialOrderedSet1Problem(unboundedSolver->getEnvironment(), true))
        != isSupported)
    {
        std::cout << "The problem with an unbounded variable in a set was "
                  << (isSupported ? "not accepted" : "accepted") << '\n';
        passed = false;
    }

    return passed;
}

// Binary and continuous monomials sharing variables, in two constraints and the objective
static ProblemPtr MakeMonomialProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "monomials";

    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary);
    auto b3 = std::make_shared<Variable>("b3", E_VariableType::Binary);
    auto b4 = std::make_shared<Variable>("b4", E_VariableType::Binary);
    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, -1.0, 2.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 1.0);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.0, 1.0);
    auto y1 = std::make_shared<Variable>("y1", E_VariableType::Real, -2.0, 1.0);

    problem->add({ b1, b2, b3, b4, x1, x2, x3, y1 });

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, b1));
    objective->add(std::make_shared<LinearTerm>(-1.0, b2));
    objective->add(std::make_shared<LinearTerm>(-1.0, b3));
    objective->add(std::make_shared<LinearTerm>(-1.0, b4));
    objective->add(std::make_shared<MonomialTerm>(1.0, Variables({ x1, x2, x3 })));
    objective->add(std::make_shared<MonomialTerm>(0.5, Variables({ x2, x3, y1 })));
    problem->add(objective);

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 3.5);
    c1->add(std::make_shared<MonomialTerm>(3.0, Variables({ b1, b2, b3 })));
    c1->add(std::make_shared<MonomialTerm>(1.0, Variables({ x1, x2, x3 })));
    c1->add(std::make_shared<MonomialTerm>(-2.0, Variables({ x2, x3, y1 })));
    problem->add(c1);

    auto c2 = std::make_shared<NonlinearConstraint>("c2", SHOT_DBL_MIN, 1.2);
    c2->add(std::make_shared<MonomialTerm>(1.0, Variables({ b2, b3, b4 })));
    c2->add(std::make_shared<MonomialTerm>(-0.5, Variables({ b1, b2, b3 })));
    c2->add(std::make_shared<MonomialTerm>(2.0, Variables({ x1, x2, y1 })));
    c2->add(std::make_shared<MonomialTerm>(1.0, Variables({ x1, x3, y1 })));
    problem->add(c2);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestAuxiliaryVariablesOfMonomials()
{
    bool passed = true;

    // All binary assignments, each combined with continuous values in the interior and at the bounds
    std::vector<VectorDouble> points;

    for(int i = 0; i < 16; i++)
    {
        VectorDouble binaries = { double(i & 1), double((i >> 1) & 1), double((i >> 2) & 1), double((i >> 3) & 1) };

        for(auto continuous : { VectorDouble { 0.3, 0.7, 0.9, -1.5 }, VectorDouble { 2.0, 1.0, 1.0, 1.0 },
                VectorDouble { -1.0, 0.0, 1.0, -2.0 } })
        {
            auto point = binaries;
            point.insert(point.end(), continuous.begin(), continuous.end());
            points.push_back(point);
        }
    }

    for(auto formulation : { ES_ReformulationBinaryMonomials::Simple, ES_ReformulationBinaryMonomials::CostaLiberti })
    {
        for(auto partitioning : { ES_PartitionNonlinearSums::Always, ES_PartitionNonlinearSums::IfConvex,
                ES_PartitionNonlinearSums::Never })
        {
            std::cout << "Binary monomial formulation " << static_cast<int>(formulation)
                      << " and partitioning strategy " << static_cast<int>(partitioning) << '\n';

            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Model.Reformulation.Monomials.Formulation", static_cast<int>(formulation));
            solver->updateSetting(
                "Model.Reformulation.Constraint.PartitionNonlinearTerms", static_cast<int>(partitioning));
            solver->updateSetting(
                "Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms", static_cast<int>(partitioning));

            auto problem = MakeMonomialProblem(env);

            if(!solver->setProblem(problem))
            {
                std::cout << "Could not set the problem\n";
                return (false);
            }

            if(env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::BinaryMonomial).size()
                == 0)
            {
                std::cout << "The binary monomials were not reformulated\n";
                passed = false;
            }

            if(!CheckAuxiliaryVariableValues(problem, env->reformulatedProblem, points))
                passed = false;

            // The monomials are nonconvex, so only the feasibility of the solution is checked
            if(!solver->solveProblem() || env->results->primalSolution.size() == 0)
            {
                std::cout << "Could not solve the problem\n";
                passed = false;
                continue;
            }

            auto& primalPoint = env->results->primalSolution;

            // A primal solution is accepted when it fulfills the linear constraints within the linear tolerance and
            // the others within the nonlinear one
            for(auto& C : problem->numericConstraints)
            {
                double tolerance = (C->properties.classification == E_ConstraintClassification::Linear)
                    ? env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint")
                    : env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

                if(C->calculateNumericValue(primalPoint).error > tolerance)
                {
                    std::cout << "The solution violates " << C->name << '\n';
                    passed = false;
                }
            }
        }
    }

    return passed;
}

// Products of binary, integer and continuous variables sharing variables, in two constraints and the objective; the
// bounds include L < -U, L > 0 and U < 0
static ProblemPtr MakeBinaryProductProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "binaryproducts";

    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary);
    auto i1 = std::make_shared<Variable>("i1", E_VariableType::Integer, -2.0, 3.0);
    auto i2 = std::make_shared<Variable>("i2", E_VariableType::Integer, -3.0, -1.0);
    auto i3 = std::make_shared<Variable>("i3", E_VariableType::Integer, 1.0, 4.0);
    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, -10.0, 1.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 2.0, 5.0);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, -4.0, -1.0);

    problem->add({ b1, b2, i1, i2, i3, x1, x2, x3 });

    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x1));
    objective->add(std::make_shared<LinearTerm>(1.0, x3));
    objective->add(std::make_shared<QuadraticTerm>(-3.0, b1, x1));
    objective->add(std::make_shared<QuadraticTerm>(2.0, b2, x1));
    objective->add(std::make_shared<QuadraticTerm>(-1.0, b1, x2));
    objective->add(std::make_shared<QuadraticTerm>(1.5, b2, x3));
    objective->add(std::make_shared<QuadraticTerm>(1.0, i1, b1));
    objective->add(std::make_shared<QuadraticTerm>(-2.0, b2, i1));
    objective->add(std::make_shared<QuadraticTerm>(1.0, b1, i2));
    objective->add(std::make_shared<QuadraticTerm>(0.5, i1, i3));
    problem->add(objective);

    auto c1 = std::make_shared<QuadraticConstraint>("c1", -3.0, SHOT_DBL_MAX);
    c1->add(std::make_shared<QuadraticTerm>(1.0, b1, i1));
    c1->add(std::make_shared<QuadraticTerm>(1.0, b1, i2));
    c1->add(std::make_shared<QuadraticTerm>(1.0, b2, i1));
    problem->add(c1);

    auto c2 = std::make_shared<QuadraticConstraint>("c2", SHOT_DBL_MIN, 4.0);
    c2->add(std::make_shared<QuadraticTerm>(1.0, i1, b2));
    c2->add(std::make_shared<QuadraticTerm>(-1.0, b2, i3));
    c2->add(std::make_shared<QuadraticTerm>(1.0, i1, i3));
    problem->add(c2);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestAuxiliaryVariablesOfBinaryProducts()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting(
        "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
    solver->updateSetting(
        "Model.Reformulation.Bilinear.IntegerFormulation", static_cast<int>(ES_ReformulateBilinearInteger::Yes));

    auto problem = MakeBinaryProductProblem(env);

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    // All binary assignments, with integer and continuous values at the bounds and in the interior; x1 = -5 with
    // b = 0 is below -U for x1 in [-10, 1]
    std::vector<VectorDouble> points;

    for(int i = 0; i < 4; i++)
    {
        for(auto other : { VectorDouble { -2.0, -3.0, 1.0, -5.0, 3.0, -2.0 },
                VectorDouble { 3.0, -1.0, 4.0, 1.0, 2.0, -4.0 }, VectorDouble { 0.0, -2.0, 2.0, -10.0, 5.0, -1.0 } })
        {
            VectorDouble point = { double(i & 1), double((i >> 1) & 1) };
            point.insert(point.end(), other.begin(), other.end());
            points.push_back(point);
        }
    }

    return (CheckAuxiliaryVariableValues(problem, env->reformulatedProblem, points));
}

// Exponentials, signomials and monomials that are partitioned, where the same term is in several constraints and the
// objective with different coefficients and signs, so that the auxiliary variables are shared
static ProblemPtr MakeSharedPartitioningProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "sharedpartitioning";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.2, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.2, 3.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.2, 3.0);

    problem->add({ x, y, z });

    auto exp = [](VariablePtr variable, double factor)
    {
        return std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(factor),
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(variable)));
    };

    auto signomial
        = [](double coefficient, VariablePtr first, double firstPower, VariablePtr second, double secondPower)
    {
        return std::make_shared<SignomialTerm>(coefficient,
            SignomialElements({ std::make_shared<SignomialElement>(first, firstPower),
                std::make_shared<SignomialElement>(second, secondPower) }));
    };

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    objective->add(std::make_shared<ExpressionSum>(exp(y, 1.0), exp(z, 0.5)));
    problem->add(objective);

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 10.0);
    c1->add(std::make_shared<ExpressionSum>(exp(x, 1.0), exp(y, 1.0)));
    problem->add(c1);

    auto c2 = std::make_shared<NonlinearConstraint>("c2", SHOT_DBL_MIN, 15.0);
    c2->add(std::make_shared<ExpressionSum>(exp(x, 2.0), exp(z, 1.0)));
    problem->add(c2);

    // The negated exponential is in a constraint of the type >=, and needs its own auxiliary variable
    auto c3 = std::make_shared<NonlinearConstraint>("c3", 3.0, SHOT_DBL_MAX);
    c3->add(std::make_shared<ExpressionSum>(exp(x, 1.0), exp(z, 1.0)));
    problem->add(c3);

    auto c4 = std::make_shared<NonlinearConstraint>("c4", SHOT_DBL_MIN, 20.0);
    c4->add(signomial(3.0, x, -1.0, y, -0.5));
    c4->add(signomial(1.0, x, -1.0, z, -2.0));
    problem->add(c4);

    auto c5 = std::make_shared<NonlinearConstraint>("c5", SHOT_DBL_MIN, 12.0);
    c5->add(signomial(1.0, y, -0.5, x, -1.0));
    c5->add(signomial(0.5, z, -2.0, x, -1.0));
    problem->add(c5);

    auto c6 = std::make_shared<NonlinearConstraint>("c6", SHOT_DBL_MIN, 9.0);
    c6->add(std::make_shared<MonomialTerm>(1.0, Variables({ x, y, z })));
    c6->add(std::make_shared<MonomialTerm>(2.0, Variables({ y, z, x })));
    c6->add(std::make_shared<MonomialTerm>(-1.0, Variables({ x, y, x })));
    problem->add(c6);

    auto c7 = std::make_shared<NonlinearConstraint>("c7", SHOT_DBL_MIN, 6.0);
    c7->add(std::make_shared<MonomialTerm>(3.0, Variables({ z, x, y })));
    c7->add(std::make_shared<MonomialTerm>(-2.0, Variables({ x, x, y })));
    problem->add(c7);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestAuxiliaryVariablesOfSharedPartitioning()
{
    bool passed = true;

    std::vector<VectorDouble> points;

    for(double x : { 0.2, 1.3, 3.0 })
    {
        for(double y : { 0.2, 0.7, 3.0 })
        {
            for(double z : { 0.2, 2.1, 3.0 })
                points.push_back({ x, y, z });
        }
    }

    for(auto partitioning : { ES_PartitionNonlinearSums::Always, ES_PartitionNonlinearSums::IfConvex })
    {
        std::cout << "Partitioning strategy " << static_cast<int>(partitioning) << '\n';

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Model.Reformulation.Constraint.PartitionNonlinearTerms", static_cast<int>(partitioning));
        solver->updateSetting(
            "Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms", static_cast<int>(partitioning));

        auto problem = MakeSharedPartitioningProblem(env);

        if(!solver->setProblem(problem))
        {
            std::cout << "Could not set the problem\n";
            return (false);
        }

        if(!CheckAuxiliaryVariableValues(problem, env->reformulatedProblem, points))
            passed = false;
    }

    return (passed);
}

// Two convex quadratic constraints sharing variables, where x3, x4 and b are separate from the other variables, so that
// their components of the decompositions only have one variable
static ProblemPtr MakeDecompositionProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "decomposition";

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, -2.0, 3.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, -2.0, 3.0);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, -2.0, 3.0);
    auto x4 = std::make_shared<Variable>("x4", E_VariableType::Real, -2.0, 3.0);
    auto x5 = std::make_shared<Variable>("x5", E_VariableType::Real, -2.0, 3.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary);

    problem->add({ x1, x2, x3, x4, x5, b });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    for(auto& V : { x1, x2, x3, x4, x5 })
        objective->add(std::make_shared<LinearTerm>(-1.0, V));
    objective->add(std::make_shared<LinearTerm>(-2.0, b));
    problem->add(objective);

    auto c1 = std::make_shared<QuadraticConstraint>("c1", SHOT_DBL_MIN, 10.0);
    c1->add(std::make_shared<QuadraticTerm>(1.0, x1, x1));
    c1->add(std::make_shared<QuadraticTerm>(1.0, x2, x2));
    c1->add(std::make_shared<QuadraticTerm>(1.0, x1, x2));
    c1->add(std::make_shared<QuadraticTerm>(2.0, x3, x3));
    c1->add(std::make_shared<QuadraticTerm>(1.0, x4, x4));
    c1->add(std::make_shared<QuadraticTerm>(3.0, b, b));
    problem->add(c1);

    auto c2 = std::make_shared<QuadraticConstraint>("c2", SHOT_DBL_MIN, 4.0);
    c2->add(std::make_shared<LinearTerm>(-1.0, x1));
    c2->add(std::make_shared<QuadraticTerm>(1.0, x3, x3));
    c2->add(std::make_shared<QuadraticTerm>(1.0, x5, x5));
    c2->add(std::make_shared<QuadraticTerm>(1.0, x3, x5));
    c2->add(std::make_shared<QuadraticTerm>(0.5, x4, x4));
    problem->add(c2);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestAuxiliaryVariablesOfDecompositions()
{
    bool passed = true;

    std::vector<VectorDouble> points;

    for(double x1 : { -2.0, 0.5, 3.0 })
    {
        for(double x2 : { -1.5, 2.0 })
        {
            for(double x3 : { -2.0, 0.3, 3.0 })
            {
                for(double x4 : { -0.7, 2.5 })
                {
                    for(double x5 : { -2.0, 1.1 })
                    {
                        for(double b : { 0.0, 1.0 })
                            points.push_back({ x1, x2, x3, x4, x5, b });
                    }
                }
            }
        }
    }

    for(auto method :
        { ES_QuadraticDecomposition::EigenValueDecomposition, ES_QuadraticDecomposition::LDLDecomposition })
    {
        for(auto formulation : { ES_QuadraticDecompositionFormulation::CoefficientReformulated,
                ES_QuadraticDecompositionFormulation::CoefficientRemains })
        {
            std::cout << "Decomposition " << static_cast<int>(method) << " with formulation "
                      << static_cast<int>(formulation) << '\n';

            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting(
                "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
            solver->updateSetting("Model.Reformulation.Quadratics.Decomposition.Method", static_cast<int>(method));
            solver->updateSetting(
                "Model.Reformulation.Quadratics.Decomposition.Formulation", static_cast<int>(formulation));

            auto problem = MakeDecompositionProblem(env);

            if(!solver->setProblem(problem))
            {
                std::cout << "Could not set the problem\n";
                return (false);
            }

            // The components of x3 and x4 in c1 have only one variable, and get no variable for the component
            int numberOfComponents = 0;

            for(auto& V : env->reformulatedProblem->auxiliaryVariables)
            {
                if(V->name.rfind("q_evd_", 0) == 0 || V->name.rfind("q_ldl_", 0) == 0)
                    numberOfComponents++;
            }

            if(numberOfComponents > 4)
            {
                std::cout << "Expected at most four components with several variables, got " << numberOfComponents
                          << '\n';
                passed = false;
            }

            if(!CheckAuxiliaryVariableValues(problem, env->reformulatedProblem, points))
                passed = false;
        }
    }

    return (passed);
}

// A point from Ipopt can exceed the variable bounds by its bound relaxation, and projecting it to the bounds can then
// violate a linear constraint with large coefficients, as in oil2 in MINLPLib
bool TestPrimalSolutionSlightlyOutsideBounds()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // The bound tightening would give a the upper bound 3.9 from e1, after which a would be projected as well, and so
    // would substituting x = 0.5 * a, which moves the bounds of x to a
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    solver->updateSetting("Presolve.ProportionalVariables.Use", false);

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "boundrelaxation";

    auto a = std::make_shared<Variable>("a", E_VariableType::Real, 0.0, 10.0);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.95);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.1, 3.0);
    problem->add({ a, x, z });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(objective);

    // x is in both linear constraints, and a in the linear and the nonlinear one
    auto e1 = std::make_shared<LinearConstraint>("e1", 0.0, 0.0);
    e1->add(std::make_shared<LinearTerm>(-500.0, a));
    e1->add(std::make_shared<LinearTerm>(1000.0, x));
    problem->add(e1);

    auto e2 = std::make_shared<LinearConstraint>("e2", SHOT_DBL_MIN, 5.0);
    e2->add(std::make_shared<LinearTerm>(1.0, x));
    e2->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(e2);

    // z^2 + exp(a) = 1 + exp(3.9) = 50.4 at the points
    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 60.0);
    c1->add(std::make_shared<ExpressionSum>(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(z)),
        std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(a))));
    problem->add(c1);

    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    auto makeSolution = [](double excess)
    {
        PrimalSolution solution;
        double xValue = 1.95 + excess;
        solution.point = { 2.0 * xValue, xValue, 1.0 };
        solution.sourceType = E_PrimalSolutionSource::NLPFixedIntegers;
        solution.objValue = -xValue + 1.0;
        solution.iterFound = 1;
        return (solution);
    };

    // 1e-8 is the bound relaxation of Ipopt, and projecting x would violate e1 by 1000 * 1e-8 = 1e-5
    if(!env->primalSolver->checkPrimalSolutionPoint(makeSolution(1.95e-8)))
    {
        std::cout << "A point exceeding a bound by the bound relaxation of Ipopt was not accepted\n";
        passed = false;
    }

    // A larger excess is still projected, after which e1 is violated
    if(env->primalSolver->checkPrimalSolutionPoint(makeSolution(1e-3)))
    {
        std::cout << "A point exceeding a bound by 1e-3 was accepted, although its projection violates e1\n";
        passed = false;
    }

    return (passed);
}

// An NLP solver can return the value of a fixed integer variable slightly outside its bounds, e.g., 1e-17 above the
// upper bound 0. The projection must move such a variable to the nearest integer within its bounds, and not to an
// integer one step further, which violates the linear constraints with these variables
bool TestPrimalSolutionIntegerProjectionToBounds()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "integerprojection";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.0);
    auto y1 = std::make_shared<Variable>("y1", E_VariableType::Integer, 0.0, 0.0);
    auto y2 = std::make_shared<Variable>("y2", E_VariableType::Integer, 0.0, 3.0);
    auto y3 = std::make_shared<Variable>("y3", E_VariableType::Integer, 2.0, 4.0);
    // s is zero or in [2, 4]
    auto s = std::make_shared<Variable>("s", E_VariableType::Semiinteger, 0.0, 4.0, 2.0);
    problem->add({ x, y1, y2, y3, s });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    // y1 projected to -1 violates e1, y2 projected to 1 and y3 and s projected to 3 violate e2 and e3
    auto e1 = std::make_shared<LinearConstraint>("e1", SHOT_DBL_MIN, 0.0);
    e1->add(std::make_shared<LinearTerm>(1.0, x));
    e1->add(std::make_shared<LinearTerm>(-1.0, y1));
    problem->add(e1);

    auto e2 = std::make_shared<LinearConstraint>("e2", SHOT_DBL_MIN, 2.0);
    e2->add(std::make_shared<LinearTerm>(1.0, y2));
    e2->add(std::make_shared<LinearTerm>(1.0, y3));
    e2->add(std::make_shared<LinearTerm>(-1.0, x));
    problem->add(e2);

    auto e3 = std::make_shared<LinearConstraint>("e3", SHOT_DBL_MIN, 2.0);
    e3->add(std::make_shared<LinearTerm>(1.0, y2));
    e3->add(std::make_shared<LinearTerm>(1.0, s));
    problem->add(e3);

    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    PrimalSolution solution;
    solution.point = { 0.0, 1e-17, -1e-10, 2.0 - 1e-10, 2.0 - 1e-10 };
    solution.sourceType = E_PrimalSolutionSource::NLPFixedIntegers;
    solution.objValue = 0.0;
    solution.iterFound = 1;

    if(!env->primalSolver->checkPrimalSolutionPoint(solution))
    {
        std::cout << "A point with integer variables slightly outside their bounds was not accepted\n";
        passed = false;
    }

    return (passed);
}

// An NLP solver can return the value of a fixed binary variable slightly outside its bounds, since it relaxes them,
// e.g., 1 - 1e-8 for the bounds [1, 1]. The projection must move such a variable to its bound, and not to the other
// value, which violates the linear constraints with these variables or reports a wrong value of a variable that only
// appears in constraints that have become constant
bool TestPrimalSolutionBinaryProjectionToBounds()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "binaryprojection";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 1.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 0.0);
    auto b3 = std::make_shared<Variable>("b3", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, b1, b2, b3 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    // b1 projected to 0 and b2 projected to 1 violate e2
    auto e1 = std::make_shared<LinearConstraint>("e1", 1.0, 1.0);
    e1->add(std::make_shared<LinearTerm>(1.0, b1));
    e1->add(std::make_shared<LinearTerm>(1.0, b2));
    e1->add(std::make_shared<LinearTerm>(1.0, b3));
    problem->add(e1);

    auto e2 = std::make_shared<LinearConstraint>("e2", SHOT_DBL_MIN, 0.0);
    e2->add(std::make_shared<LinearTerm>(1.0, x));
    e2->add(std::make_shared<LinearTerm>(-1.0, b1));
    e2->add(std::make_shared<LinearTerm>(1.0, b2));
    problem->add(e2);

    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    PrimalSolution solution;
    solution.point = { 0.0, 1.0 - 1e-8, 1e-9, 0.0 };
    solution.sourceType = E_PrimalSolutionSource::NLPFixedIntegers;
    solution.objValue = 0.0;
    solution.iterFound = 1;

    if(!env->primalSolver->checkPrimalSolutionPoint(solution))
    {
        std::cout << "A point with binary variables slightly outside their bounds was not accepted\n";
        return (false);
    }

    auto point = env->results->primalSolution;

    if(point.size() != 4 || point[1] != 1.0 || point[2] != 0.0)
    {
        std::cout << "The binary variables were not projected to their bounds\n";
        passed = false;
    }

    return (passed);
}

bool TestStrategySelectionForNonconvexQuadraticProblems()
{
#ifdef HAS_GUROBI
    for(bool discrete : { false, true })
    {
        for(int quadraticType : { 1, 2, 3 }) // Nonconvex objective, constraints, or both
        {
            for(int quadraticStrategy : { -1, 0, 1, 2, 3 }) // Recommended settings, then each explicit strategy
            {
                auto solver = createTestSolver();
                auto env = solver->getEnvironment();
                solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
                solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Gurobi));
                solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
                solver->updateSetting("Primal.FixedInteger.Use", false);
                solver->updateSetting("Primal.PolishSolution.NumberOfPoints", 0);
                solver->updateSetting("Termination.TimeLimit", 10.0);

                // Otherwise, the variables of the nonconvex quadratic terms are fixed where the objective is monotone
                // in them, and the problem is no longer nonconvex
                solver->updateSetting("Presolve.Monotonicity.Use", false);

                if(quadraticStrategy >= 0)
                    solver->updateSetting("Model.Reformulation.Quadratics.Strategy", quadraticStrategy);

                auto problem = std::make_shared<Problem>(env);
                problem->name = "nonconvexquadraticstrategy";
                auto type = discrete ? E_VariableType::Integer : E_VariableType::Real;
                auto x = std::make_shared<Variable>("x", type, 0.0, 2.0);
                auto y = std::make_shared<Variable>("y", type, 0.0, 2.0);
                problem->add(x);
                problem->add(y);
                if(quadraticType & 1)
                {
                    auto objective
                        = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
                    objective->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
                    objective->add(std::make_shared<QuadraticTerm>(-1.0, y, y));
                    problem->add(objective);
                }
                else
                {
                    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
                    objective->add(std::make_shared<LinearTerm>(-1.0, x));
                    objective->add(std::make_shared<LinearTerm>(-1.0, y));
                    problem->add(objective);
                }
                if(quadraticType & 2)
                {
                    for(int i : { 1, 2 })
                    {
                        auto constraint = std::make_shared<QuadraticConstraint>(
                            "quadratic" + std::to_string(i), SHOT_DBL_MIN, -static_cast<double>(i));
                        constraint->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
                        constraint->add(std::make_shared<QuadraticTerm>(-static_cast<double>(i), y, y));
                        problem->add(constraint);
                    }
                }
                problem->finalize();
                if(!solver->setProblem(problem))
                    return false;

                bool direct = quadraticStrategy == -1 || quadraticStrategy == 3
                    || (quadraticType == 1 && quadraticStrategy >= 1);
                auto expected = direct ? (quadraticType & 2 ? E_SolutionStrategy::MIQCQP : E_SolutionStrategy::MIQP)
                                       : (discrete ? E_SolutionStrategy::MultiTree : E_SolutionStrategy::NLP);

                if(env->results->usedSolutionStrategy != expected)
                {
                    std::cout << "Incorrect strategy for nonconvex quadratic type " << quadraticType << ", discrete "
                              << discrete << ", quadratic strategy " << quadraticStrategy << '\n';
                    return false;
                }
                if(direct)
                {
                    double expectedObjective = quadraticType & 1 ? -8.0 : -4.0;
                    if(!solver->solveProblem() || solver->getPrimalSolutions().empty()
                        || std::abs(solver->getPrimalSolution().objValue - expectedObjective) > 1e-6
                        || std::abs(solver->getGlobalDualBound() - expectedObjective) > 1e-6
                        || solver->getModelReturnStatus() != E_ModelReturnStatus::OptimalGlobal)
                    {
                        std::cout << "Direct nonconvex quadratic solve failed for type " << quadraticType
                                  << ", discrete " << discrete << '\n';
                        return false;
                    }
                    if(!env->problem->numericConstraints.empty())
                    {
                        auto deviation = env->problem->getMaxNumericConstraintValue(
                            solver->getPrimalSolution().point, env->problem->numericConstraints);
                        if(!std::isfinite(deviation.error) || deviation.error > 1e-6)
                        {
                            std::cout << "Direct nonconvex quadratic solve returned an infeasible point\n";
                            return false;
                        }
                    }
                }
            }
        }
    }
#endif
    return true;
}

// Squares in the objective function and the constraints, also inside nonlinear expressions, so that the partitioning of
// the quadratic terms in each is decided by the PartitionQuadraticTerms setting of the constraints or the objective
// function. The objective function only has squares of u and v, and the constraints only of x, y and z.
static ProblemPtr MakeQuadraticPartitioningProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "quadraticpartitioning";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 3.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -2.0, 3.0);
    auto u = std::make_shared<Variable>("u", E_VariableType::Real, -2.0, 3.0);
    auto v = std::make_shared<Variable>("v", E_VariableType::Real, -2.0, 3.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);

    problem->add({ x, y, z, u, v, b });

    auto square = [](VariablePtr variable)
    {
        return std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionVariable>(variable), std::make_shared<ExpressionVariable>(variable));
    };

    auto exp = [](VariablePtr variable, double factor)
    {
        return std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(factor),
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(variable)));
    };

    // The squares of u and v are products in a nonlinear sum of the objective function
    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y));
    objective->add(std::make_shared<LinearTerm>(0.3, b));
    objective->add(std::make_shared<ExpressionSum>(square(u), square(v), exp(z, 0.5)));
    problem->add(objective);

    // Squares as quadratic terms in a nonlinear constraint
    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 6.0);
    c1->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    c1->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    c1->add(exp(z, 1.0));
    problem->add(c1);

    // Squares inside the nonlinear expression of a constraint
    auto c2 = std::make_shared<NonlinearConstraint>("c2", SHOT_DBL_MIN, 8.0);
    c2->add(std::make_shared<ExpressionSum>(square(x), square(z), exp(y, 1.0)));
    problem->add(c2);

    // Squares in a quadratic constraint
    auto c3 = std::make_shared<QuadraticConstraint>("c3", SHOT_DBL_MIN, 5.0);
    c3->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    c3->add(std::make_shared<QuadraticTerm>(2.0, y, y));
    problem->add(c3);

    auto c4 = std::make_shared<LinearConstraint>("c4", 1.0, SHOT_DBL_MAX);
    c4->add(std::make_shared<LinearTerm>(1.0, u));
    c4->add(std::make_shared<LinearTerm>(1.0, v));
    c4->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(c4);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

// Model.Reformulation.Constraint.PartitionQuadraticTerms and ObjectiveFunction.PartitionQuadraticTerms decide
// independently whether the squares in the constraints and in the objective function are partitioned, also when they
// are in nonlinear expressions, and all combinations give the same optimal solution. The squares in the nonlinear
// expressions are extracted as quadratic terms, when the problem is set or when it is reformulated, also with
// Model.Reformulation.Quadratics.ExtractStrategy = DoNotExtract.
bool TestQuadraticPartitioningSettings()
{
    bool passed = true;

    std::vector<VectorDouble> points
        = { { 0.5, -1.0, 0.2, 1.0, 0.5, 0.0 }, { -2.0, 3.0, -2.0, 3.0, -2.0, 1.0 }, { 1.2, 0.7, -0.4, 0.0, 1.0, 1.0 } };

    std::optional<double> referenceObjectiveValue;

    for(auto extractStrategy :
        { ES_QuadraticTermsExtractStrategy::ExtractTermsToSame, ES_QuadraticTermsExtractStrategy::DoNotExtract })
    {
        for(auto constraintStrategy : { ES_PartitionNonlinearSums::Always, ES_PartitionNonlinearSums::IfConvex,
                ES_PartitionNonlinearSums::Never })
        {
            for(auto objectiveStrategy : { ES_PartitionNonlinearSums::Always, ES_PartitionNonlinearSums::IfConvex,
                    ES_PartitionNonlinearSums::Never })
            {
                std::cout << "Quadratics.ExtractStrategy " << static_cast<int>(extractStrategy)
                          << ", Constraint.PartitionQuadraticTerms " << static_cast<int>(constraintStrategy)
                          << " and ObjectiveFunction.PartitionQuadraticTerms " << static_cast<int>(objectiveStrategy)
                          << '\n';

                auto solver = createTestSolver();
                auto env = solver->getEnvironment();
                solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
                solver->updateSetting(
                    "Model.Reformulation.Constraint.PartitionQuadraticTerms", static_cast<int>(constraintStrategy));
                solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms",
                    static_cast<int>(objectiveStrategy));
                // The nonlinear sums are partitioned, so that their squares are partitioned or kept by the settings
                // above
                solver->updateSetting("Model.Reformulation.Constraint.PartitionNonlinearTerms",
                    static_cast<int>(ES_PartitionNonlinearSums::Always));
                solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms",
                    static_cast<int>(ES_PartitionNonlinearSums::Always));

                auto problem = MakeQuadraticPartitioningProblem(env);

                if(!solver->setProblem(problem))
                {
                    std::cout << "Could not set the problem\n";
                    return (false);
                }

                auto hasSquareVariable = [&](const std::string& name)
                {
                    return (std::any_of(env->reformulatedProblem->auxiliaryVariables.begin(),
                        env->reformulatedProblem->auxiliaryVariables.end(),
                        [&](auto& V) { return (V->name == name); }));
                };

                // The squares are convex, so IfConvex partitions them as well
                bool constraintSquaresPartitioned = (constraintStrategy != ES_PartitionNonlinearSums::Never);
                bool objectiveSquaresPartitioned = (objectiveStrategy != ES_PartitionNonlinearSums::Never);

                for(auto& name : { "s_sq_x", "s_sq_y", "s_sq_z" })
                {
                    if(hasSquareVariable(name) != constraintSquaresPartitioned)
                    {
                        std::cout << "The square variable " << name
                                  << (constraintSquaresPartitioned ? " is missing" : " exists") << '\n';
                        passed = false;
                    }
                }

                for(auto& name : { "s_sq_u", "s_sq_v" })
                {
                    if(hasSquareVariable(name) != objectiveSquaresPartitioned)
                    {
                        std::cout << "The square variable " << name
                                  << (objectiveSquaresPartitioned ? " is missing" : " exists") << '\n';
                        passed = false;
                    }
                }

                if(!CheckAuxiliaryVariableValues(problem, env->reformulatedProblem, points))
                    passed = false;

                if(!solver->solveProblem() || !env->results->hasPrimalSolution())
                {
                    std::cout << "Could not solve the problem\n";
                    passed = false;
                    continue;
                }

                double objectiveValue = env->results->getPrimalBound();
                std::cout << "  Objective value " << objectiveValue << '\n';

                if(!referenceObjectiveValue)
                    referenceObjectiveValue = objectiveValue;
                else if(std::abs(objectiveValue - *referenceObjectiveValue)
                    > 1e-3 * std::max(1.0, std::abs(objectiveValue)))
                {
                    std::cout << "The objective value differs from " << *referenceObjectiveValue << '\n';
                    passed = false;
                }
            }
        }
    }
    return passed;
}

// The supporting hyperplanes in the feasible fixed-integer NLP solutions of a convex MINLP problem must not change the
// optimal solution, and they are only created when the option is on and the limit is positive
bool TestSupportingHyperplanesInFixedIntegerNLPSolutions()
{
    bool passed = true;

    struct Configuration
    {
        bool use;
        bool onlyViolated;
        int maxPerSolution;
    };

    std::optional<double> referenceObjectiveValue;

    for(auto configuration : { Configuration { false, false, 50 }, Configuration { true, false, 50 },
            Configuration { true, true, 50 }, Configuration { true, false, 0 } })
    {
        std::cout << "CreateSupportingHyperplanes " << configuration.use << ", OnlyViolated "
                  << configuration.onlyViolated << " and MaxPerSolution " << configuration.maxPerSolution << '\n';

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
        solver->updateSetting("Primal.FixedInteger.CreateSupportingHyperplanes", configuration.use);
        solver->updateSetting("Primal.FixedInteger.SupportingHyperplanes.OnlyViolated", configuration.onlyViolated);
        solver->updateSetting("Primal.FixedInteger.SupportingHyperplanes.MaxPerSolution", configuration.maxPerSolution);
        // The hyperplanes are added in the next iteration, also after a MIP problem stopped by the solution limit,
        // since the next optimal MIP solution can otherwise close the gap while they are still on the waiting list
        solver->updateSetting("Dual.HyperplaneCuts.Delay", false);
        // The rows from probing can give a solution path without fixed-integer NLP solutions
        solver->updateSetting("Presolve.Probing.MaxConditionalRows", 0);

        if(!solver->setProblem("data/synthes1.osil"))
        {
            std::cout << "Could not load data/synthes1.osil\n";
            return (false);
        }

        if(env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex)
        {
            std::cout << "The problem is not convex\n";
            return (false);
        }

        solver->solveProblem();

        if(!solver->hasPrimalSolution() || solver->getModelReturnStatus() != E_ModelReturnStatus::OptimalGlobal)
        {
            std::cout << "The problem was not solved to optimality\n";
            passed = false;
            continue;
        }

        auto numberOfHyperplanes = std::count_if(env->dualSolver->generatedHyperplanes.begin(),
            env->dualSolver->generatedHyperplanes.end(), [](const GeneratedHyperplanePtr& HP)
            { return (HP->sourceHyperplane->source == E_HyperplaneSource::FixedIntegerNLPSolution); });

        std::cout << "  Objective value " << env->results->getPrimalBound() << ", " << numberOfHyperplanes
                  << " supporting hyperplanes in fixed-integer NLP solutions\n";

        // Without the filter, the NLP solutions give hyperplanes for the active constraints, at least for the
        // epigraph or the active nonlinear constraints in the first one
        bool expectHyperplanes = configuration.use && configuration.maxPerSolution > 0 && !configuration.onlyViolated;

        if((!configuration.use || configuration.maxPerSolution == 0) && numberOfHyperplanes > 0)
        {
            std::cout << "Supporting hyperplanes were created, although they are turned off\n";
            passed = false;
        }
        else if(expectHyperplanes && numberOfHyperplanes == 0)
        {
            std::cout << "No supporting hyperplanes were created\n";
            passed = false;
        }

        double objectiveValue = env->results->getPrimalBound();

        if(!referenceObjectiveValue)
            referenceObjectiveValue = objectiveValue;
        else if(std::abs(objectiveValue - *referenceObjectiveValue)
            > 1e-3 * std::max(1.0, std::abs(*referenceObjectiveValue)))
        {
            std::cout << "The objective value differs from " << *referenceObjectiveValue << '\n';
            passed = false;
        }
    }

    return passed;
}

bool TestSupportingHyperplanesForObjectiveAndNonconvexFunctions()
{
    bool passed = true;

    struct Configuration
    {
        std::string problemFile;
        bool use;
        bool useNonconvex;
    };

    // ex1223 is convex with a nonlinear objective function also in the reformulated problem, and ex1252a is nonconvex
    // with nonconvex constraints active in the fixed-integer NLP solutions
    for(auto configuration : { Configuration { "data/instances/MINLP-convex/ex1223.osil", false, false },
            Configuration { "data/instances/MINLP-convex/ex1223.osil", true, false },
            Configuration { "data/instances/MINLP-nonconvex/ex1252a.osil", true, false },
            Configuration { "data/instances/MINLP-nonconvex/ex1252a.osil", true, true } })
    {
        std::cout << configuration.problemFile << ": CreateSupportingHyperplanes " << configuration.use
                  << ", Nonconvex " << configuration.useNonconvex << '\n';

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        // The nonconvex problem is not solved, but the hyperplanes are added in the first fixed-integer NLP solutions
        solver->updateSetting("Termination.TimeLimit", 3.0);
        solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
        // Otherwise the hyperplanes are not added while the MIP solution limit is used, and the convex problem can be
        // solved before that with some MIP solvers
        solver->updateSetting("Dual.HyperplaneCuts.Delay", false);
        // Otherwise, the fixed-integer NLP problem of the convex problem may only be solved in the last iteration,
        // e.g., with a MIP solver without quadratic support, and the hyperplanes from its solution are then not added
        solver->updateSetting("Primal.FixedInteger.CallStrategy", static_cast<int>(ES_PrimalNLPStrategy::AlwaysUse));
        solver->updateSetting("Primal.FixedInteger.CreateSupportingHyperplanes", configuration.use);
        solver->updateSetting("Primal.FixedInteger.SupportingHyperplanes.Nonconvex", configuration.useNonconvex);

        if(!solver->setProblem(configuration.problemFile))
        {
            std::cout << "Could not load " << configuration.problemFile << '\n';
            return (false);
        }

        bool isConvex = env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex;

        if(isConvex
            && env->reformulatedProblem->objectiveFunction->properties.classification
                <= E_ObjectiveFunctionClassification::Quadratic)
        {
            std::cout << "The objective function of the reformulated problem is not nonlinear\n";
            return (false);
        }

        solver->solveProblem();

        if(!solver->hasPrimalSolution())
        {
            std::cout << "No primal solution found\n";
            passed = false;
            continue;
        }

        int objectiveHyperplanes = 0;
        int nonglobalHyperplanes = 0;

        for(auto& HP : env->dualSolver->generatedHyperplanes)
        {
            if(HP->sourceHyperplane->source != E_HyperplaneSource::FixedIntegerNLPSolution)
                continue;

            if(std::dynamic_pointer_cast<ObjectiveHyperplane>(HP->sourceHyperplane))
                objectiveHyperplanes++;

            if(!HP->sourceHyperplane->isGlobal)
                nonglobalHyperplanes++;
        }

        std::cout << "  Objective value " << env->results->getPrimalBound() << ", " << objectiveHyperplanes
                  << " objective and " << nonglobalHyperplanes
                  << " nonglobal hyperplanes in fixed-integer NLP solutions\n";

        if(isConvex && solver->getModelReturnStatus() != E_ModelReturnStatus::OptimalGlobal)
        {
            std::cout << "The convex problem was not solved to optimality\n";
            passed = false;
        }

        if(isConvex && configuration.use && objectiveHyperplanes == 0)
        {
            std::cout << "No hyperplanes for the convex objective function were created\n";
            passed = false;
        }

        if(!configuration.use && objectiveHyperplanes > 0)
        {
            std::cout << "Hyperplanes were created, although they are turned off\n";
            passed = false;
        }

        if(!configuration.useNonconvex && nonglobalHyperplanes > 0)
        {
            std::cout << "Hyperplanes for nonconvex functions were created, although they are turned off\n";
            passed = false;
        }

        if(!isConvex && configuration.useNonconvex && nonglobalHyperplanes == 0)
        {
            std::cout << "No hyperplanes for nonconvex functions were created\n";
            passed = false;
        }
    }

    return passed;
}

bool TestSolutionChangeNorm()
{
    bool passed = true;

    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    if(!solver->setProblem("data/tls2.osil"))
    {
        std::cout << "  FAILED: could not read the problem.\n";
        return false;
    }

    auto env = solver->getEnvironment();
    auto task = std::make_unique<TaskCalculateSolutionChangeNorm>(env);

    // Three iterations where the dual problem is a relaxation, with the hyperplanes of the last two generated
    // three units apart, which is 3/4 relative to the last point
    VectorDouble firstPoint(env->reformulatedProblem->properties.numberOfVariables, 0.0);
    VectorDouble secondPoint = firstPoint;
    VectorDouble thirdPoint = firstPoint;
    secondPoint.at(0) = 1.0;
    thirdPoint.at(0) = 4.0;

    for(auto& point : { firstPoint, secondPoint, thirdPoint })
    {
        env->results->createIteration();
        auto iteration = env->results->getCurrentIteration();
        iteration->isDualProblemDiscrete = false;
        iteration->hyperplanePoints.push_back(point);
    }

    task->run();

    double distance = env->results->getCurrentIteration()->boundaryDistance;

    if(std::abs(distance - 0.75) > 1e-9)
    {
        std::cout << "  FAILED: the distance between the last two hyperplane points is " << distance
                  << " instead of 0.75.\n";
        passed = false;
    }

    // An iteration without hyperplanes is skipped, so the distance is taken to the last one that has any, here
    // two units relative to a point of norm 6
    env->results->createIteration();
    auto emptyIteration = env->results->getCurrentIteration();
    emptyIteration->isDualProblemDiscrete = false;

    env->results->createIteration();
    auto lastIteration = env->results->getCurrentIteration();
    lastIteration->isDualProblemDiscrete = false;
    VectorDouble lastPoint = firstPoint;
    lastPoint.at(0) = 6.0;
    lastIteration->hyperplanePoints.push_back(lastPoint);

    task->run();

    if(std::abs(lastIteration->boundaryDistance - 2.0 / 6.0) > 1e-9)
    {
        std::cout << "  FAILED: the iteration without hyperplanes was not skipped, the distance is "
                  << lastIteration->boundaryDistance << " instead of 1/3.\n";
        passed = false;
    }

    // Without any hyperplanes of its own an iteration has no distance
    env->results->createIteration();
    auto iterationWithoutPoints = env->results->getCurrentIteration();
    iterationWithoutPoints->isDualProblemDiscrete = false;

    task->run();

    if(iterationWithoutPoints->boundaryDistance != SHOT_DBL_MAX)
    {
        std::cout << "  FAILED: an iteration without hyperplanes was given the distance "
                  << iterationWithoutPoints->boundaryDistance << ".\n";
        passed = false;
    }

    if(passed)
        std::cout << "  The distance is calculated between the points the hyperplanes were generated in.\n";

    return passed;
}

// When the time limit has been reached before the dual problem is created, e.g., while reading and reformulating a
// large problem, the MIP problem is neither created nor solved, and the solve ends on the time limit with one
// iteration, so that the results and the solution files are written as when the limit is reached in an iteration
bool TestTimeLimitReachedBeforeDualProblem()
{
    bool passed = true;

    for(auto treeStrategy : { ES_TreeStrategy::SingleTree, ES_TreeStrategy::MultiTree })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Dual.TreeStrategy", static_cast<int>(treeStrategy));
        solver->updateSetting("Termination.TimeLimit", 0.0);

        std::string strategy = (treeStrategy == ES_TreeStrategy::SingleTree) ? "single-tree" : "multi-tree";

        if(!solver->setProblem("data/synthes1.osil") || !solver->solveProblem())
        {
            std::cout << "Error while solving problem with the " << strategy << " strategy\n";
            passed = false;
            continue;
        }

        auto& stats = env->solutionStatistics;
        int solvedDualProblems = stats.numberOfProblemsLP + stats.numberOfProblemsQP + stats.numberOfProblemsQCQP
            + stats.numberOfProblemsOptimalMILP + stats.numberOfProblemsFeasibleMILP + stats.numberOfProblemsOptimalMIQP
            + stats.numberOfProblemsFeasibleMIQP + stats.numberOfProblemsOptimalMIQCQP
            + stats.numberOfProblemsFeasibleMIQCQP;

        if(env->results->terminationReason != E_TerminationReason::TimeLimit)
        {
            std::cout << "The " << strategy
                      << " strategy did not end on the time limit: " << env->results->terminationReasonDescription
                      << '\n';
            passed = false;
        }

        if(solvedDualProblems != 0)
        {
            std::cout << "The " << strategy << " strategy solved " << solvedDualProblems << " dual problems\n";
            passed = false;
        }

        if(env->results->getNumberOfIterations() != 1)
        {
            std::cout << "The " << strategy << " strategy has " << env->results->getNumberOfIterations()
                      << " iterations instead of one\n";
            passed = false;
        }

        if(solver->getResultsOSrL().empty() || solver->getResultsTrace().empty())
        {
            std::cout << "The " << strategy << " strategy wrote no results\n";
            passed = false;
        }
    }

    return (passed);
}

// Counts how many times it has been run
class TaskCountRuns : public TaskBase
{
public:
    TaskCountRuns(EnvironmentPtr envPtr) : TaskBase(envPtr) { }

    void run() override { numberOfRuns++; }
    std::string getType() override { return "TaskCountRuns"; }

    int numberOfRuns = 0;
};

// Deactivated tasks are skipped by the task handler, also when it is set to continue from one of them, and by
// TaskSequential, and they are run again when activated
bool TestTaskDeactivation()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    auto taskA = std::make_shared<TaskCountRuns>(env);
    auto taskB = std::make_shared<TaskCountRuns>(env);
    auto taskC = std::make_shared<TaskCountRuns>(env);

    TaskHandler handler(env);
    handler.addTask(taskA, "A");
    handler.addTask(taskB, "B");
    handler.addTask(taskC, "C");

    auto runAll = [&handler]()
    {
        TaskPtr task;

        while(handler.getNextTask(task))
            task->run();
    };

    handler.getTask("B")->deactivate();
    runAll();

    if(taskA->numberOfRuns != 1 || taskB->numberOfRuns != 0 || taskC->numberOfRuns != 1)
    {
        std::cout << "The task handler did not skip the deactivated task\n";
        passed = false;
    }

    handler.setNextTask("B");
    runAll();

    if(taskA->numberOfRuns != 1 || taskB->numberOfRuns != 0 || taskC->numberOfRuns != 2)
    {
        std::cout << "The task handler did not continue after the deactivated task it was set to\n";
        passed = false;
    }

    taskB->activate();
    handler.setNextTask("A");
    runAll();

    if(taskA->numberOfRuns != 2 || taskB->numberOfRuns != 1 || taskC->numberOfRuns != 3)
    {
        std::cout << "The task handler did not run the activated task\n";
        passed = false;
    }

    auto sequence = std::make_shared<TaskSequential>(env);
    sequence->addTask(taskA);
    sequence->addTask(taskB);
    sequence->addTask(taskC);

    taskA->deactivate();
    taskC->deactivate();
    sequence->run();

    if(taskA->numberOfRuns != 2 || taskB->numberOfRuns != 2 || taskC->numberOfRuns != 3)
    {
        std::cout << "TaskSequential did not skip the deactivated tasks\n";
        passed = false;
    }

    return (passed);
}

// A conditional task without a task for the outcome of its condition does nothing, and a goto task given a task
// handler of its own moves that handler, e.g., for the rounds of a presolve, without keeping it alive
// min x + 2y + z + w s.t. exp(x) + y^2 <= 5, the redundant x + y <= 10 and -100 <= x - y <= 100, and z = x, with w only
// in the objective. A Presolve callback removes the redundant constraint and side, substitutes z, adds a valid cut,
// tightens a bound and fixes w with a guarantee that only keeps one optimal solution.
static ProblemPtr MakePresolveCallbackProblem(const EnvironmentPtr& env)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -3.0, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -3.0, 3.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -10.0, 10.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 1.0);
    problem->add(Variables { x, y, z, w });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(2.0, y));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    objective->add(std::make_shared<LinearTerm>(1.0, w));
    problem->add(objective);

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 5.0);
    c1->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    c1->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));
    problem->add(c1);

    auto c2 = std::make_shared<LinearConstraint>("c2", SHOT_DBL_MIN, 10.0);
    c2->add(std::make_shared<LinearTerm>(1.0, x));
    c2->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(c2);

    auto c3 = std::make_shared<LinearConstraint>("c3", 0.0, 0.0);
    c3->add(std::make_shared<LinearTerm>(1.0, z));
    c3->add(std::make_shared<LinearTerm>(-1.0, x));
    problem->add(c3);

    auto c4 = std::make_shared<LinearConstraint>("c4", -100.0, 100.0);
    c4->add(std::make_shared<LinearTerm>(1.0, x));
    c4->add(std::make_shared<LinearTerm>(-1.0, y));
    problem->add(c4);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestPresolveCallback()
{
    bool passed = true;

    auto findConstraint = [](const ProblemPtr& problem, const std::string& name) -> NumericConstraintPtr
    {
        for(auto& C : problem->numericConstraints)
        {
            if(C->name == name)
                return (C);
        }

        return (nullptr);
    };

    auto setup = [](SHOT::Solver& solver)
    {
        solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver.updateSetting("Presolve.ProportionalVariables.Use", false);
        solver.updateSetting("Presolve.RedundantConstraints.Use", false);
        solver.updateSetting("Presolve.Monotonicity.Use", false);
    };

    std::optional<double> objectiveWithoutCallback;

    {
        SHOT::Solver solver;
        applyTestMIPSolver(solver);
        setup(solver);

        if(!solver.setProblem(MakePresolveCallbackProblem(solver.getEnvironment())) || !solver.solveProblem()
            || !solver.hasPrimalSolution())
        {
            std::cout << "  The problem could not be solved without a callback.\n";
            return (false);
        }

        objectiveWithoutCallback = solver.getPrimalBound();
    }

    for(int dualReductions : { 1, 2 })
    {
        SHOT::Solver solver;
        applyTestMIPSolver(solver);
        auto env = solver.getEnvironment();
        setup(solver);
        solver.updateSetting("Presolve.DualReductions", dualReductions);

        std::vector<int> rounds;
        bool isInvalidRejected = false;

        solver.registerCallback<PresolveContext>(
            [&](PresolveContext& context)
            {
                rounds.push_back(context.getRound());

                if(context.getRound() != 1)
                    return;

                auto problem = context.getProblem();
                int c2 = -1;
                int c4 = -1;

                for(auto& C : problem->numericConstraints)
                {
                    if(C->name == "c2")
                        c2 = C->getIndex();
                    else if(C->name == "c4")
                        c4 = C->getIndex();
                }

                context.removeConstraint(c2);
                context.removeConstraintSide(c4, E_ConstraintSide::Lower);
                context.substituteVariable(2, 0, 1.0, 0.0);
                context.addLinearConstraint({ 0, 1 }, { 1.0, 1.0 }, -6.0, std::numeric_limits<double>::infinity());
                context.setVariableBounds(1, -3.0, 2.0);
                context.fixVariable(3, 0.0, E_PresolveReductionClass::OneOptimum);

                try
                {
                    context.fixVariable(0, 100.0);
                }
                catch(const std::invalid_argument&)
                {
                    isInvalidRejected = true;
                }
            });

        if(!solver.setProblem(MakePresolveCallbackProblem(env)))
        {
            std::cout << "  The problem could not be set with a callback.\n";
            return (false);
        }

        auto presolved = solver.getPresolvedProblem();
        auto c4 = findConstraint(presolved, "c4");
        bool isAdded = std::any_of(presolved->numericConstraints.begin(), presolved->numericConstraints.end(),
            [](const NumericConstraintPtr& C) { return (C->name.rfind("callback_1", 0) == 0); });
        bool isFixed = presolved->allVariables[3]->upperBound == 0.0;

        if(rounds.size() < 2 || rounds[0] != 1 || rounds[1] != 2 || !isInvalidRejected
            || findConstraint(presolved, "c2") || !c4 || c4->valueLHS > SHOT_DBL_MIN || !isAdded
            || !presolved->isEliminated(2) || presolved->allVariables[1]->upperBound != 2.0
            || isFixed != (dualReductions == 2) || solver.getOriginalProblem()->allVariables[1]->upperBound != 2.0)
        {
            std::cout << fmt::format("  The callback was called in {} rounds, and the presolved problem with "
                                     "Presolve.DualReductions = {} is not as expected:\n",
                rounds.size(), dualReductions);
            std::cout << *presolved << '\n';
            passed = false;
        }

        bool hasStep = false;

        // The removed constraints are c2 and c3, which defines the substituted variable
        for(auto& step : solver.getPresolveSummary().originalProblem.steps)
        {
            if(step.type == E_PresolveStepType::Callback && step.round == 1 && step.numberOfAddedConstraints == 1
                && step.numberOfRemovedConstraints == 2 && step.numberOfRemovedConstraintSides == 1
                && step.numberOfSubstitutedVariables == 1)
                hasStep = true;
        }

        if(!hasStep)
        {
            std::cout << "  The presolve summary has no step of the callback with its changes.\n";
            passed = false;
        }

        if(!solver.solveProblem() || !solver.hasPrimalSolution())
        {
            std::cout << "  The problem could not be solved with a callback.\n";
            return (false);
        }

        auto point = solver.getPrimalSolution().point;

        if(std::abs(solver.getPrimalBound() - *objectiveWithoutCallback) > 1e-4 || std::abs(point[2] - point[0]) > 1e-8)
        {
            std::cout << fmt::format("  The objective value is {} with the callback and {} without, and z - x = {}.\n",
                solver.getPrimalBound(), *objectiveWithoutCallback, point[2] - point[0]);
            passed = false;
        }
    }

    // A failing callback makes setProblem() throw, and its actions are not applied
    {
        SHOT::Solver solver;
        applyTestMIPSolver(solver);
        setup(solver);
        bool isThrown = false;

        solver.registerCallback<PresolveContext>(
            [](PresolveContext& context)
            {
                context.fixVariable(3, 0.0);
                throw std::runtime_error("failing presolve callback");
            });

        try
        {
            solver.setProblem(MakePresolveCallbackProblem(solver.getEnvironment()));
        }
        catch(const std::runtime_error& error)
        {
            isThrown = std::string(error.what()) == "failing presolve callback";
        }

        if(!isThrown || solver.getEnvironment()->presolvedProblem->allVariables[3]->upperBound != 1.0)
        {
            std::cout << "  A failing Presolve callback did not make setProblem() throw, or its action was applied.\n";
            passed = false;
        }
    }

    return (passed);
}

// The guarantee of the bounds of a Presolve callback decides whether they go to the original problem: bounds that hold
// for every feasible point do, unless they are given after an action that only keeps some optimal solutions, since they
// can depend on it. An action that Presolve.DualReductions does not allow is not applied, nor are the actions after it.
// An action that is to keep every feasible point but cuts off a feasible starting point makes SHOT apply no action.
bool TestPresolveCallbackBoundGuarantee()
{
    bool passed = true;

    // Feasibility-based bound tightening gives x <= ln(5) and y <= sqrt(5 - exp(-3)) from c1, so the bounds of the
    // callbacks below are tighter
    auto setProblem =
        [](int dualReductions, std::function<void(PresolveContext&)> callback, const VectorDouble& startingPoint = { })
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.ProportionalVariables.Use", false);
        solver->updateSetting("Presolve.RedundantConstraints.Use", false);
        solver->updateSetting("Presolve.Monotonicity.Use", false);
        solver->updateSetting("Presolve.DualReductions", dualReductions);

        solver->registerCallback<PresolveContext>(
            [callback](PresolveContext& context)
            {
                if(context.getRound() == 1)
                    callback(context);
            });

        if(!startingPoint.empty())
            solver->setStartingPoint(startingPoint);

        if(!solver->setProblem(MakePresolveCallbackProblem(solver->getEnvironment())))
            solver.reset();

        return (solver);
    };

    auto upperBound = [](const ProblemPtr& problem, int index) { return (problem->allVariables[index]->upperBound); };
    auto lowerBound = [](const ProblemPtr& problem, int index) { return (problem->allVariables[index]->lowerBound); };

    // An equivalent bound on y before a fixing of w that keeps one optimal solution, and one on x after it
    auto boundsAroundFixing = [](PresolveContext& context)
    {
        context.setVariableBounds(1, -3.0, 2.0);
        context.fixVariable(3, 0.0, E_PresolveReductionClass::OneOptimum);
        context.setVariableBounds(0, -3.0, 1.0);
    };

    for(int dualReductions : { 1, 2 })
    {
        auto solver = setProblem(dualReductions, boundsAroundFixing);

        if(!solver)
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto original = solver->getOriginalProblem();
        bool isFixingApplied = (dualReductions == 2);

        if(upperBound(presolved, 1) != 2.0 || upperBound(original, 1) != 2.0)
        {
            std::cout << fmt::format("  With Presolve.DualReductions = {}, the bound on y given before the fixing is "
                                     "{} in the presolved and {} in the original problem instead of 2.\n",
                dualReductions, upperBound(presolved, 1), upperBound(original, 1));
            passed = false;
        }

        if((upperBound(presolved, 3) == 0.0) != isFixingApplied || (upperBound(presolved, 0) == 1.0) != isFixingApplied)
        {
            std::cout << fmt::format("  With Presolve.DualReductions = {}, the fixing of w and the bound on x after it "
                                     "give the upper bounds {} and {} in the presolved problem.\n",
                dualReductions, upperBound(presolved, 3), upperBound(presolved, 0));
            passed = false;
        }

        if(upperBound(original, 3) != 1.0 || upperBound(original, 0) <= 1.0)
        {
            std::cout << fmt::format("  With Presolve.DualReductions = {}, the fixing of w or the bound on x after it "
                                     "went to the original problem, with the upper bounds {} and {}.\n",
                dualReductions, upperBound(original, 3), upperBound(original, 0));
            passed = false;
        }
    }

    // A bound that only keeps one optimal solution, which a larger y never is
    for(int dualReductions : { 1, 2 })
    {
        auto solver = setProblem(dualReductions, [](PresolveContext& context)
            { context.setVariableBounds(1, -3.0, 1.5, E_PresolveReductionClass::OneOptimum); });

        if(!solver)
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        if((upperBound(solver->getPresolvedProblem(), 1) == 1.5) != (dualReductions == 2)
            || upperBound(solver->getOriginalProblem(), 1) <= 1.5)
        {
            std::cout << fmt::format(
                "  With Presolve.DualReductions = {}, a bound on y that keeps one optimal solution "
                "gives the upper bound {} in the presolved and {} in the original problem.\n",
                dualReductions, upperBound(solver->getPresolvedProblem(), 1),
                upperBound(solver->getOriginalProblem(), 1));
            passed = false;
        }
    }

    // A bound w >= 0.6 that is to hold for every feasible point cuts off the feasible starting point with w = 0.5, so
    // no action is applied. With an infeasible starting point, where y^2 + exp(x) > 5, the actions are applied.
    auto boundsCuttingOffPoint = [](PresolveContext& context)
    {
        context.setVariableBounds(1, -3.0, 2.0);
        context.setVariableBounds(3, 0.6, 1.0);
    };

    for(bool isFeasible : { true, false })
    {
        auto solver = setProblem(2, boundsCuttingOffPoint,
            isFeasible ? VectorDouble { 0.0, 0.0, 0.0, 0.5 } : VectorDouble { 0.0, 3.0, 0.0, 0.5 });

        if(!solver)
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        bool isApplied = (upperBound(presolved, 1) == 2.0 && lowerBound(presolved, 3) == 0.6);
        bool isNotApplied = (upperBound(presolved, 1) > 2.0 && lowerBound(presolved, 3) == 0.0);

        if(isFeasible ? !isNotApplied : !isApplied)
        {
            std::cout << fmt::format(
                "  With a {} starting point, the bounds of the callback give y <= {} and w >= {} in "
                "the presolved problem.\n",
                isFeasible ? "feasible" : "infeasible", upperBound(presolved, 1), lowerBound(presolved, 3));
            passed = false;
        }
    }

    return (passed);
}

bool TestTaskConditionalAndGoto()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    auto taskTrue = std::make_shared<TaskCountRuns>(env);
    bool condition = false;

    auto conditional = std::make_shared<TaskConditional>(env, [&condition] { return (condition); }, taskTrue, nullptr);
    conditional->run();
    condition = true;
    conditional->run();

    // The task for a false condition was not set at all
    auto conditionalWithoutFalseTask = std::make_shared<TaskConditional>(env);
    conditionalWithoutFalseTask->setCondition([] { return (false); });
    conditionalWithoutFalseTask->setTaskIfTrue(taskTrue);
    conditionalWithoutFalseTask->run();

    if(taskTrue->numberOfRuns != 1)
    {
        std::cout << fmt::format("The conditional task ran its task {} times, expected once\n", taskTrue->numberOfRuns);
        passed = false;
    }

    // A loop over A that runs it three times, followed by C, in a task handler that is not env->tasks
    auto handler = std::make_shared<TaskHandler>(env);
    auto taskA = std::make_shared<TaskCountRuns>(env);
    auto taskC = std::make_shared<TaskCountRuns>(env);

    handler->addTask(taskA, "A");
    handler->addTask(
        std::make_shared<TaskConditional>(
            env, [taskA] { return (taskA->numberOfRuns < 3); }, std::make_shared<TaskGoto>(env, "A", handler), nullptr),
        "Loop");
    handler->addTask(taskC, "C");
    handler->run();

    if(taskA->numberOfRuns != 3 || taskC->numberOfRuns != 1)
    {
        std::cout << fmt::format("The loop with a goto task ran A {} times and C {} times, expected 3 and 1\n",
            taskA->numberOfRuns, taskC->numberOfRuns);
        passed = false;
    }

    std::weak_ptr<TaskHandler> weakHandler = handler;
    handler.reset();

    if(!weakHandler.expired())
    {
        std::cout << "The goto task kept its task handler alive\n";
        passed = false;
    }

    return (passed);
}

// A starting point given with Solver::setStartingPoint() is checked when it is set and is the first primal
// solution when the problem is solved. The point given last is used. A point given before setProblem() is kept for
// the problem, whose size setProblem() checks, and a point given after it is removed by a later setProblem().
bool TestStartingPoint()
{
    bool passed = true;

    bool isAcceptedBeforeProblem = false;
    auto [solverWithPoint, envWithPoint] = MakeEx1223bSolver(false,
        [&isAcceptedBeforeProblem](SHOT::Solver& S)
        {
            S.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            isAcceptedBeforeProblem = S.setStartingPoint(VectorDouble(7, 0.0));
        });

    if(!isAcceptedBeforeProblem || solverWithPoint->getStartingPoint() != VectorDouble(7, 0.0))
    {
        std::cout << "  A starting point given before the problem was set is not its starting point\n";
        passed = false;
    }

    SHOT::Solver solverWithWrongSize;
    solverWithWrongSize.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    if(!solverWithWrongSize.setStartingPoint(VectorDouble(6, 0.0))
        || solverWithWrongSize.setProblem(MakeEx1223bProblem(solverWithWrongSize.getEnvironment())))
    {
        std::cout << "  A starting point with the wrong number of values given before the problem was not rejected\n";
        passed = false;
    }

    auto [solver, env] = MakeEx1223bSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    if(solver->setStartingPoint(VectorDouble(6, 0.0)))
    {
        std::cout << "  A starting point with the wrong number of values was accepted\n";
        passed = false;
    }

    VectorDouble pointWithNaN(7, 0.0);
    pointWithNaN[2] = std::numeric_limits<double>::quiet_NaN();

    if(solver->setStartingPoint(pointWithNaN))
    {
        std::cout << "  A starting point with a NaN value was accepted\n";
        passed = false;
    }

    // The point with all values zero is feasible with the objective value 1 + 4 + 1 + 1 + 4 + 9 = 20, which is
    // worse than the optimum 4.58, so it is only the first primal solution if it is given to the solver
    VectorDouble replacedPoint(7, 0.0);
    replacedPoint[0] = 0.5;

    if(!solver->setStartingPoint(replacedPoint) || !solver->setStartingPoint(VectorDouble(7, 0.0)))
    {
        std::cout << "  A valid starting point was not accepted\n";
        passed = false;
    }

    if(solver->getStartingPoint() != VectorDouble(7, 0.0))
    {
        std::cout << "  The starting point is not the one given last\n";
        passed = false;
    }

    auto firstSolution = SolveAndGetFirstPrimalSolution(*solver);

    if(!firstSolution || firstSolution->source != E_PrimalSolutionSource::ExternalPrimalSolution
        || firstSolution->point != VectorDouble(7, 0.0) || std::abs(firstSolution->objectiveValue - 20.0) > 1e-8)
    {
        std::cout << "  The first primal solution is not the starting point\n";
        passed = false;
    }

    if(std::abs(solver->getPrimalBound() - 4.5796) > 1e-3)
    {
        std::cout << fmt::format("  The primal bound is {}, expected 4.5796\n", solver->getPrimalBound());
        passed = false;
    }

    // A problem without a modeling system has no starting point of its own
    auto [otherSolver, otherEnv] = MakeEx1223bSolver();

    if(!otherSolver->getStartingPoint().empty())
    {
        std::cout << "  A problem without a modeling system has a starting point\n";
        passed = false;
    }

    return passed;
}

// A problem with the constraints exp(y1)/y2 + exp(y2)/y1 <= 8 and -10 <= -exp(y2)/y1 - y1^2, which share variables.
// Both are convex, the second one since its function is concave and it only has a lower bound, but their convexity
// is not detected.
static std::pair<std::unique_ptr<SHOT::Solver>, std::shared_ptr<SHOT::Environment>> MakeUserConvexitySolver(
    bool specifyConvexity, bool assumeConvex)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Model.Convexity.AssumeConvex", assumeConvex);

    // Partitioning the sums would introduce auxiliary constraints whose convexity is not known
    solver->updateSetting(
        "Model.Reformulation.Constraint.PartitionNonlinearTerms", static_cast<int>(ES_PartitionNonlinearSums::Always));

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "userconvexity";

    auto y1 = std::make_shared<Variable>("y1", E_VariableType::Real, 0.5, 2.0);
    auto y2 = std::make_shared<Variable>("y2", E_VariableType::Integer, 1.0, 3.0);
    problem->add({ y1, y2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, y1));
    objective->add(std::make_shared<LinearTerm>(-2.0, y2));
    problem->add(objective);

    auto nl_y1 = std::make_shared<ExpressionVariable>(y1);
    auto nl_y2 = std::make_shared<ExpressionVariable>(y2);

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 8.0);
    c1->add(std::make_shared<ExpressionSum>(
        std::make_shared<ExpressionDivide>(std::make_shared<ExpressionExp>(nl_y1), nl_y2),
        std::make_shared<ExpressionDivide>(std::make_shared<ExpressionExp>(nl_y2), nl_y1)));

    auto c2 = std::make_shared<NonlinearConstraint>("c2", -10.0, SHOT_DBL_MAX);
    c2->add(std::make_shared<QuadraticTerm>(-1.0, y1, y1));
    c2->add(std::make_shared<ExpressionNegate>(
        std::make_shared<ExpressionDivide>(std::make_shared<ExpressionExp>(nl_y2), nl_y1)));

    if(specifyConvexity)
    {
        c1->setFunctionConvexity(E_Convexity::Convex);
        c2->setFunctionConvexity(E_Convexity::Concave);
    }

    problem->add(c1);
    problem->add(c2);

    problem->updateProperties();
    problem->finalize();
    solver->setProblem(problem);

    return { std::move(solver), env };
}

bool TestUserSpecifiedConvexity()
{
    bool passed = true;

    auto expect = [&](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  " << message << '\n';
            passed = false;
        }
    };

    auto [detectedSolver, detectedEnv] = MakeUserConvexitySolver(false, false);

    // Otherwise the test does not show that the specified convexity is used
    expect(detectedEnv->problem->properties.convexity == E_ProblemConvexity::Nonconvex,
        "The convexity of the constraints is detected, so the test problem must be changed");
    expect(detectedSolver->getUserSpecifiedConvexityDescription().empty(),
        "There is a message about user-specified convexity, although none has been specified");

    detectedSolver->solveProblem();

    expect(detectedEnv->reformulatedProblem->properties.numberOfAuxiliaryVariables > 0,
        "The constraints are not partitioned, so the test problem must be changed");

    auto [solver, env] = MakeUserConvexitySolver(true, false);

    for(auto& C : env->problem->numericConstraints)
    {
        expect(C->properties.convexity == E_Convexity::Convex, fmt::format("Constraint {} is not convex", C->name));
    }

    // The lower bound of c2 has been moved to the right-hand side by negating its function
    auto c2 = *std::find_if(env->problem->numericConstraints.begin(), env->problem->numericConstraints.end(),
        [](const NumericConstraintPtr& C) { return (C->name == "c2"); });
    expect(c2->properties.userFunctionConvexity == E_Convexity::Convex
            && c2->properties.functionConvexity == E_Convexity::Convex,
        "The specified convexity of the function of c2 has not been negated with the function");

    expect(env->problem->properties.convexity == E_ProblemConvexity::Convex, "The problem is not convex");
    expect(env->problem->properties.numberOfUserSpecifiedConvexConstraints == 2,
        "The number of constraints with user-specified convexity is not 2");

    solver->solveProblem();

    expect(env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex,
        "The reformulated problem is not convex");
    expect(env->reformulatedProblem->properties.numberOfAuxiliaryVariables == 0,
        "The constraints with user-specified convexity have been partitioned");

    for(auto& C : env->reformulatedProblem->numericConstraints)
    {
        expect(C->properties.convexity == E_Convexity::Convex,
            fmt::format("Constraint {} of the reformulated problem is not convex", C->name));
    }

    expect(
        solver->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal, "The solution is not globally optimal");
    expect(std::abs(solver->getPrimalBound() - detectedSolver->getPrimalBound()) < 1e-4,
        fmt::format("The primal bound {} differs from the one without the specified convexity, {}",
            solver->getPrimalBound(), detectedSolver->getPrimalBound()));

    auto description = solver->getUserSpecifiedConvexityDescription();
    expect(description.find("2 constraints") != std::string::npos,
        fmt::format("The message about user-specified convexity is wrong: '{}'", description));
    expect(solver->getResultsOSrL().find("UserSpecifiedConvexity") != std::string::npos,
        "The OSrL results do not tell that the convexity has been specified by the user");

    auto [assumedSolver, assumedEnv] = MakeUserConvexitySolver(false, true);
    expect(assumedSolver->getUserSpecifiedConvexityDescription().find("whole problem") != std::string::npos,
        "The message does not tell that the whole problem has been assumed to be convex");

    try
    {
        std::make_shared<NonlinearConstraint>("c", SHOT_DBL_MIN, 0.0)->setFunctionConvexity(E_Convexity::Linear);
        expect(false, "Specifying a linear function convexity did not throw");
    }
    catch(const std::invalid_argument&)
    {
    }

    return passed;
}

// A problem with the objective function exp(y1)/y2 + exp(y2)/y1 - y1 - 2*y2, whose terms share variables, and a linear
// constraint. The objective function is convex, but its convexity is not detected. When maximizing, its negation is.
static std::pair<std::unique_ptr<SHOT::Solver>, std::shared_ptr<SHOT::Environment>> MakeUserObjectiveConvexitySolver(
    bool specifyConvexity, bool maximize, ES_ObjectiveEpigraphStrategy epigraphStrategy)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy", static_cast<int>(epigraphStrategy));

    // Partitioning the sums would introduce auxiliary constraints whose convexity is not known
    solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms",
        static_cast<int>(ES_PartitionNonlinearSums::Always));
    solver->updateSetting(
        "Model.Reformulation.Constraint.PartitionNonlinearTerms", static_cast<int>(ES_PartitionNonlinearSums::Always));

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "userobjectiveconvexity";

    auto y1 = std::make_shared<Variable>("y1", E_VariableType::Real, 0.5, 2.0);
    auto y2 = std::make_shared<Variable>("y2", E_VariableType::Integer, 1.0, 3.0);
    problem->add({ y1, y2 });

    double sign = maximize ? -1.0 : 1.0;

    auto objective = std::make_shared<NonlinearObjectiveFunction>(
        maximize ? E_ObjectiveFunctionDirection::Maximize : E_ObjectiveFunctionDirection::Minimize);

    if(specifyConvexity)
        objective->setFunctionConvexity(maximize ? E_Convexity::Concave : E_Convexity::Convex);

    auto nl_y1 = std::make_shared<ExpressionVariable>(y1);
    auto nl_y2 = std::make_shared<ExpressionVariable>(y2);

    objective->add(std::make_shared<LinearTerm>(-sign, y1));
    objective->add(std::make_shared<LinearTerm>(-2.0 * sign, y2));
    objective->add(std::make_shared<ExpressionSum>(
        std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(sign),
            std::make_shared<ExpressionDivide>(std::make_shared<ExpressionExp>(nl_y1), nl_y2)),
        std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(sign),
            std::make_shared<ExpressionDivide>(std::make_shared<ExpressionExp>(nl_y2), nl_y1))));
    problem->add(objective);

    auto c1 = std::make_shared<LinearConstraint>("c1", SHOT_DBL_MIN, 4.0);
    c1->add(std::make_shared<LinearTerm>(1.0, y1));
    c1->add(std::make_shared<LinearTerm>(1.0, y2));
    problem->add(c1);

    problem->updateProperties();
    problem->finalize();
    solver->setProblem(problem);

    return { std::move(solver), env };
}

bool TestUserSpecifiedObjectiveConvexity()
{
    bool passed = true;

    auto expect = [&](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  " << message << '\n';
            passed = false;
        }
    };

    for(bool maximize : { false, true })
    {
        for(auto epigraphStrategy :
            { ES_ObjectiveEpigraphStrategy::Unchanged, ES_ObjectiveEpigraphStrategy::EpigraphConstraint })
        {
            auto description = fmt::format(
                "{}, epigraph strategy {}: ", maximize ? "Maximize" : "Minimize", static_cast<int>(epigraphStrategy));

            auto [detectedSolver, detectedEnv] = MakeUserObjectiveConvexitySolver(false, maximize, epigraphStrategy);

            // Otherwise the test does not show that the specified convexity is used
            expect(detectedEnv->problem->properties.convexity == E_ProblemConvexity::Nonconvex,
                description + "The convexity of the objective function is detected, so the test must be changed");

            detectedSolver->solveProblem();

            // One auxiliary variable is the objective variable of the epigraph constraint
            int numberOfAuxiliaryVariables
                = (epigraphStrategy == ES_ObjectiveEpigraphStrategy::EpigraphConstraint) ? 1 : 0;

            expect(detectedEnv->reformulatedProblem->properties.numberOfAuxiliaryVariables > numberOfAuxiliaryVariables,
                description + "The objective function is not partitioned, so the test must be changed");

            auto [solver, env] = MakeUserObjectiveConvexitySolver(true, maximize, epigraphStrategy);

            expect(env->problem->properties.convexity == E_ProblemConvexity::Convex,
                description + "The problem is not convex");
            expect(env->problem->properties.isObjectiveConvexityUserSpecified,
                description + "The objective function is not regarded as convex since specified by the user");

            solver->solveProblem();

            expect(env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex,
                description + "The reformulated problem is not convex");
            expect(env->reformulatedProblem->properties.numberOfAuxiliaryVariables == numberOfAuxiliaryVariables,
                description + "The objective function with user-specified convexity has been partitioned");
            expect(solver->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal,
                description + "The solution is not globally optimal");
            expect(std::abs(solver->getPrimalBound() - detectedSolver->getPrimalBound()) < 1e-4,
                description
                    + fmt::format("The primal bound {} differs from the one without the specified convexity, {}",
                        solver->getPrimalBound(), detectedSolver->getPrimalBound()));
            expect(solver->getUserSpecifiedConvexityDescription().find("the objective function") != std::string::npos,
                description + "The message does not tell that the convexity of the objective function is specified");
        }
    }

    try
    {
        std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize)
            ->setFunctionConvexity(E_Convexity::Unknown);
        expect(false, "Specifying an unknown convexity of the objective function did not throw");
    }
    catch(const std::invalid_argument&)
    {
    }

    return passed;
}

// The components of an environment refer back to it, so the environment is only freed if the solver breaks these
// references when it is destroyed
// A point that violates the constraint x1^2 + x2^2 <= 2 by 1e-6 is accepted with the primal tolerances and has a
// better objective value than the feasible optimum (1, 1) of min -x1 - x2. After the search, the solution that fulfils
// the constraints to Termination.ConstraintTolerance replaces it if the objective values are within the termination
// gap tolerances, and is otherwise put back in the solution pool of two solutions, from which two better points that
// violate the constraint have removed it.
bool TestAccuratePrimalSolution()
{
    bool passed = true;

    auto makeSolver = []()
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Output.SaveNumberOfSolutions", 2);

        auto problem = std::make_shared<SHOT::Problem>(env);
        problem->name = "accurateprimal";

        auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 2.0);
        auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 2.0);
        problem->add({ x1, x2 });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(-1.0, x1));
        objective->add(std::make_shared<LinearTerm>(-1.0, x2));
        problem->add(objective);

        auto constraint = std::make_shared<QuadraticConstraint>("c", SHOT_DBL_MIN, 2.0);
        constraint->add(std::make_shared<QuadraticTerm>(1.0, x1, x1));
        constraint->add(std::make_shared<QuadraticTerm>(1.0, x2, x2));
        problem->add(constraint);

        problem->updateProperties();
        problem->finalize();
        solver->setProblem(problem);

        return std::make_pair(std::move(solver), env);
    };

    double inaccurateValue = 1.0 + 2.5e-7;
    double inaccurateObjective = -2.0 * inaccurateValue;

    for(double accurateValue : { 1.0, 0.5 })
    {
        auto [solver, env] = makeSolver();

        env->primalSolver->addPrimalSolutionCandidate(
            VectorDouble { accurateValue, accurateValue }, E_PrimalSolutionSource::NLPFixedIntegers, 0);
        env->primalSolver->addPrimalSolutionCandidate(
            VectorDouble { 1.0 + 1e-7, 1.0 + 1e-7 }, E_PrimalSolutionSource::MIPSolutionPool, 0);
        env->primalSolver->addPrimalSolutionCandidate(
            VectorDouble { inaccurateValue, inaccurateValue }, E_PrimalSolutionSource::MIPSolutionPool, 0);

        if(std::abs(solver->getPrimalBound() - inaccurateObjective) > 1e-12)
        {
            std::cout << fmt::format("  The point violating the constraint by 1e-6 is not the incumbent, the primal "
                                     "bound is {}\n",
                solver->getPrimalBound());
            passed = false;
            continue;
        }

        env->results->useAccuratePrimalSolution();

        // The objective value -1 of (0.5, 0.5) is not within the gap tolerances of the incumbent
        double expected = (accurateValue == 1.0) ? -2.0 : inaccurateObjective;

        if(std::abs(solver->getPrimalBound() - expected) > 1e-12
            || std::abs(env->results->primalSolutions.front().objValue - expected) > 1e-12)
        {
            std::cout << fmt::format("  With the feasible point ({0}, {0}), the primal bound is {1}, expected {2}\n",
                accurateValue, solver->getPrimalBound(), expected);
            passed = false;
        }

        // The bound history gives the swap as the source of the change, and the solution keeps its own source
        auto history = solver->getBoundHistory();
        auto swapSource = E_PrimalSolutionSource::AccurateIncumbent;
        bool isSwapRecorded
            = !history.empty() && history.back().primalSource == swapSource && history.back().primalBound == expected;

        if(isSwapRecorded != (accurateValue == 1.0)
            || (accurateValue == 1.0
                && env->results->primalSolutions.front().sourceType != E_PrimalSolutionSource::NLPFixedIntegers))
        {
            std::cout << fmt::format(
                "  With the feasible point ({0}, {0}), the swap is {1}recorded in the bound history, or the solution "
                "lost its source\n",
                accurateValue, isSwapRecorded ? "" : "not ");
            passed = false;
        }

        auto& pool = env->results->primalSolutions;

        if(pool.size() != 2
            || std::none_of(pool.begin(), pool.end(), [accurateValue](const PrimalSolution& S)
                { return (S.point == VectorDouble { accurateValue, accurateValue }); }))
        {
            std::cout << fmt::format(
                "  With the feasible point ({0}, {0}), it is not in the solution pool of two solutions\n",
                accurateValue);
            passed = false;
        }
    }

    return passed;
}

bool TestEnvironmentReleased()
{
    bool passed = true;

    auto expect = [&](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  " << message << '\n';
            passed = false;
        }
    };

    std::weak_ptr<Environment> withoutProblem;
    {
        auto solver = createTestSolver();
        withoutProblem = solver->getEnvironment();
    }
    expect(withoutProblem.expired(), "The environment of a solver without a problem is not freed");

    std::weak_ptr<Environment> notSolved;
    {
        auto [solver, env] = MakeUserConvexitySolver(false, false);
        notSolved = env;
    }
    expect(notSolved.expired(), "The environment of a solver whose problem has not been solved is not freed");

    std::weak_ptr<Environment> solved;
    {
        auto [solver, env] = MakeUserConvexitySolver(false, false);
        solver->solveProblem();
        solved = env;
    }
    expect(solved.expired(), "The environment of a solver that has solved its problem is not freed");

    // A problem used after its solver has been destroyed keeps its environment until the problem is freed
    std::weak_ptr<Environment> keptByProblem;
    ProblemPtr problem;
    {
        auto [solver, env] = MakeUserConvexitySolver(false, false);
        solver->solveProblem();
        problem = env->problem;
        keptByProblem = env;
    }
    expect(!keptByProblem.expired(), "The environment of a problem that is still used has been freed");
    expect(problem->getVariable(0)->name == "y1", "The problem cannot be used after its solver has been destroyed");

    problem.reset();
    expect(keptByProblem.expired(), "The environment of a problem is not freed with the problem");

    return passed;
}

// The cutting planes of the interior point search are added to the dual problem before its first iteration
bool TestReuseOfInteriorPointCuttingPlanes()
{
    const double expectedObjective = 6.00975909;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Critical));
    solver->updateSetting("Termination.TimeLimit", 30.0);
    solver->updateSetting("Dual.ESH.InteriorPoint.CuttingPlane.Reuse", true);

    if(!solver->setProblem("data/synthes1.osil"))
    {
        std::cout << "Could not set problem!\n";
        return (false);
    }

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving problem\n";
        return (false);
    }

    double primalBound = solver->getPrimalBound();

    std::cout << "  The primal bound is " << primalBound << ", the optimum is " << expectedObjective << '\n';

    if(std::abs(primalBound - expectedObjective) > 1e-2)
    {
        std::cout << "The primal bound does not agree with the optimum.\n";
        return (false);
    }

    return (true);
}

// The values in the OSrL file must be written with all significant digits, so that a solution with a value smaller
// than 1e-6 is not written as zero
bool TestPrecisionOfOSrLSolution()
{
    const double lowerBound = 1.2345678912345e-7;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = std::make_shared<Problem>(env);
    problem->name = "osrlprecision";
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, lowerBound, 1.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Integer, 0.0, 3.0);
    problem->add(Variables { x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(objective);
    problem->finalize();

    if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution())
    {
        std::cout << "The problem could not be solved\n";
        return (false);
    }

    auto solution = solver->getPrimalSolution();
    std::string osrl = solver->getResultsOSrL();

    // The value of the first element with the given start tag, e.g., <var idx="0" name="x">
    auto valueOf = [&](const std::string& startTag) -> std::optional<double>
    {
        auto start = osrl.find(startTag);

        if(start == std::string::npos)
            return (std::nullopt);

        start += startTag.size();
        return (std::stod(osrl.substr(start, osrl.find('<', start) - start)));
    };

    auto variableValue = valueOf("name=\"x\">");
    auto objectiveValue = valueOf("<obj idx=\"-1\">");

    std::cout << "  The solution has x = " << solution.point[0] << " and objective value " << solution.objValue
              << ", the OSrL file " << variableValue.value_or(NAN) << " and " << objectiveValue.value_or(NAN) << '\n';

    if(!variableValue || std::abs(*variableValue - solution.point[0]) > 1e-12 * std::abs(solution.point[0]))
    {
        std::cout << "The value of x in the OSrL file is not the one of the solution\n";
        return (false);
    }

    if(!objectiveValue || std::abs(*objectiveValue - solution.objValue) > 1e-12 * std::abs(solution.objValue))
    {
        std::cout << "The objective value in the OSrL file is not the one of the solution\n";
        return (false);
    }

    return (true);
}

// A problem whose objective function has two monomial terms or two signomial terms that share variables, and a linear
// constraint. With the epigraph constraint, the terms of the objective function are partitioned in a constraint that
// has not been added to the problem, which crashed when the bounds of the terms were calculated.
static ProblemPtr MakeObjectiveTermsProblem(EnvironmentPtr env, bool signomial)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = signomial ? "epigraphsignomials" : "epigraphmonomials";

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    auto constraint = std::make_shared<LinearConstraint>("c1", 3.0, SHOT_DBL_MAX);

    if(signomial)
    {
        auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 1.0, 4.0);
        auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 1.0, 2.0);
        problem->add(Variables { x1, x2 });

        // x1^1.5 * x2^0.5 + 2 * x1^0.5 / x2
        objective->add(std::make_shared<SignomialTerm>(1.0,
            SignomialElements(
                { std::make_shared<SignomialElement>(x1, 1.5), std::make_shared<SignomialElement>(x2, 0.5) })));
        objective->add(std::make_shared<SignomialTerm>(2.0,
            SignomialElements(
                { std::make_shared<SignomialElement>(x1, 0.5), std::make_shared<SignomialElement>(x2, -1.0) })));

        constraint->add(std::make_shared<LinearTerm>(1.0, x1));
        constraint->add(std::make_shared<LinearTerm>(1.0, x2));
    }
    else
    {
        auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, -1.0, 2.0);
        auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 1.0);
        auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.0, 1.0);
        auto y1 = std::make_shared<Variable>("y1", E_VariableType::Integer, -2.0, 1.0);
        problem->add(Variables { x1, x2, x3, y1 });

        // x1*x2*x3 + 0.5*x2*x3*y1
        objective->add(std::make_shared<MonomialTerm>(1.0, Variables({ x1, x2, x3 })));
        objective->add(std::make_shared<MonomialTerm>(0.5, Variables({ x2, x3, y1 })));

        constraint->add(std::make_shared<LinearTerm>(1.0, x2));
        constraint->add(std::make_shared<LinearTerm>(2.0, x3));
    }

    problem->add(objective);
    problem->add(constraint);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestEpigraphOfPartitionedObjectiveTerms()
{
    bool passed = true;

    for(bool signomial : { false, true })
    {
        auto partitioningType = signomial ? E_AuxiliaryVariableType::SignomialTermsPartitioning
                                          : E_AuxiliaryVariableType::MonomialTermsPartitioning;

        // Solved without the epigraph constraint for the reference objective value
        auto referenceSolver = createTestSolver();
        referenceSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        referenceSolver->updateSetting("Termination.TimeLimit", 30.0);
        referenceSolver->setProblem(MakeObjectiveTermsProblem(referenceSolver->getEnvironment(), signomial));
        referenceSolver->solveProblem();

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Termination.TimeLimit", 30.0);
        solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy",
            static_cast<int>(ES_ObjectiveEpigraphStrategy::EpigraphConstraint));
        solver->updateSetting("Model.Reformulation.Constraint.PartitionNonlinearTerms",
            static_cast<int>(ES_PartitionNonlinearSums::Always));

        // The linear constraint fixes the variables of the monomial terms, which folding them would make linear, and
        // the objective is monotone in some of them, which would fix them
        solver->updateSetting("Presolve.FoldFixedVariables.Use", false);
        solver->updateSetting("Presolve.Monotonicity.Use", false);

        if(!solver->setProblem(MakeObjectiveTermsProblem(env, signomial)))
        {
            std::cout << "The problem could not be set.\n";
            return false;
        }

        // The auxiliary variables of the two terms have the bounds of the terms divided by their coefficients
        std::vector<Interval> expectedBounds = signomial
            ? std::vector<Interval> { Interval(1.0, 8.0 * std::sqrt(2.0)), Interval(0.5, 2.0) }
            : std::vector<Interval> { Interval(-1.0, 2.0), Interval(-2.0, 1.0) };

        auto auxiliaryVariables = env->reformulatedProblem->getAuxiliaryVariablesOfType(partitioningType);

        if(auxiliaryVariables.size() != expectedBounds.size())
        {
            std::cout << "The objective function has " << auxiliaryVariables.size()
                      << " partitioning variables instead of " << expectedBounds.size() << ".\n";
            passed = false;
        }
        else
        {
            for(size_t i = 0; i < expectedBounds.size(); i++)
            {
                if(std::abs(auxiliaryVariables[i]->lowerBound - expectedBounds[i].l()) > 1e-8
                    || std::abs(auxiliaryVariables[i]->upperBound - expectedBounds[i].u()) > 1e-8)
                {
                    std::cout << "The bounds [" << auxiliaryVariables[i]->lowerBound << ", "
                              << auxiliaryVariables[i]->upperBound << "] of " << auxiliaryVariables[i]->name
                              << " are not the bounds [" << expectedBounds[i].l() << ", " << expectedBounds[i].u()
                              << "] of its term.\n";
                    passed = false;
                }
            }
        }

        solver->solveProblem();

        if(!env->results->hasPrimalSolution()
            || std::abs(solver->getPrimalBound() - referenceSolver->getPrimalBound()) > 1e-4)
        {
            std::cout << "The primal bound " << solver->getPrimalBound()
                      << " is not the one without the epigraph constraint, " << referenceSolver->getPrimalBound()
                      << ".\n";
            passed = false;
        }

        if(solver->getGlobalDualBound() > solver->getPrimalBound() + 1e-4)
        {
            std::cout << "The dual bound " << solver->getGlobalDualBound() << " is past the primal bound "
                      << solver->getPrimalBound() << ".\n";
            passed = false;
        }
    }

    return passed;
}

// A problem with the bilinear terms x1*i + x2*i - x1*j in a nonlinear objective function, where the integer variable i
// has artificial bounds, as a problem reader gives an integer variable without bounds, and j has bounds. With the
// extraction of quadratic terms to auxiliary variables, i was discretized with one binary variable for each value
// between its artificial bounds, which used up all memory with the default bounds of +-2e9. Here they are +-1000.
static ProblemPtr MakeIntegerBilinearArtificialBoundsProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "integerbilinearartificialbounds";

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 1.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 1.0);
    auto i = std::make_shared<Variable>("i", E_VariableType::Integer, -1000.0, 1000.0);
    i->properties.hasArtificialLowerBound = true;
    i->properties.hasArtificialUpperBound = true;
    auto j = std::make_shared<Variable>("j", E_VariableType::Integer, 0.0, 3.0);
    problem->add(Variables { x1, x2, i, j });

    // x1*i + x2*i - x1*j + 0.1*exp(x1)
    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<QuadraticTerm>(1.0, x1, i));
    objective->add(std::make_shared<QuadraticTerm>(1.0, x2, i));
    objective->add(std::make_shared<QuadraticTerm>(-1.0, x1, j));
    objective->add(std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(0.1),
        std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x1))));
    problem->add(objective);

    // i >= -2 as a constraint, so that i keeps its artificial bounds without bound tightening
    auto c1 = std::make_shared<LinearConstraint>("c1", -2.0, SHOT_DBL_MAX);
    c1->add(std::make_shared<LinearTerm>(1.0, i));
    problem->add(c1);

    auto c2 = std::make_shared<LinearConstraint>("c2", 1.0, SHOT_DBL_MAX);
    c2->add(std::make_shared<LinearTerm>(1.0, x1));
    c2->add(std::make_shared<LinearTerm>(1.0, x2));
    problem->add(c2);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

bool TestIntegerBilinearTermArtificialBounds()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Termination.TimeLimit", 30.0);
    solver->updateSetting("Model.Reformulation.Quadratics.ExtractStrategy",
        static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractToEqualityConstraintIfNonconvex));
    solver->updateSetting(
        "Model.Reformulation.Bilinear.IntegerFormulation", static_cast<int>(ES_ReformulateBilinearInteger::Yes));
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);

    // Otherwise, the variables of the bilinear terms are fixed where the objective is monotone in them
    solver->updateSetting("Presolve.Monotonicity.Use", false);

    if(!solver->setProblem(MakeIntegerBilinearArtificialBoundsProblem(env)))
    {
        std::cout << "The problem could not be set.\n";
        return false;
    }

    auto integerBilinear
        = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::IntegerBilinear);
    auto continuousBilinear
        = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::ContinuousBilinear);

    // Only x1*j is discretized, through j, and x1*i and x2*i get the continuous formulation, since i has artificial
    // bounds
    if(integerBilinear.size() != 1 || continuousBilinear.size() != 2)
    {
        std::cout << "There are " << integerBilinear.size() << " integer and " << continuousBilinear.size()
                  << " continuous bilinear auxiliary variables instead of 1 and 2.\n";
        passed = false;
    }

    // Presolve tightens the artificial lower bound of i to -2 from c1, so it is a valid bound in the problem given by
    // the user, which is not removed when the dual problem has its solutions there
    auto variableI = env->problem->getVariable(2);

    if(variableI->lowerBound == -2.0 && variableI->properties.hasArtificialLowerBound)
    {
        std::cout << "The lower bound -2 of i, tightened by presolve, is still marked as artificial.\n";
        passed = false;
    }

    if(env->reformulatedProblem->properties.numberOfBinaryVariables > 4)
    {
        std::cout << "The reformulated problem has " << env->reformulatedProblem->properties.numberOfBinaryVariables
                  << " binary variables, so the integer variable with artificial bounds has been discretized.\n";
        passed = false;
    }

    solver->solveProblem();

    // The optimum is at x1 = x2 = 1, i = -2 and j = 3
    double optimum = -7.0 + 0.1 * std::exp(1.0);

    if(!env->results->hasPrimalSolution() || std::abs(solver->getPrimalBound() - optimum) > 1e-4)
    {
        std::cout << "The primal bound " << solver->getPrimalBound() << " is not the optimum " << optimum << ".\n";
        passed = false;
    }

    if(solver->getGlobalDualBound() > optimum + 1e-4)
    {
        std::cout << "The dual bound " << solver->getGlobalDualBound() << " is past the optimum " << optimum << ".\n";
        passed = false;
    }

    // An integer cut must not use an artificial bound of i, since it would still exclude the values past the bound
    // after the bound is removed, and after the removal, i has no bounds that give a usable big-M. The lower bound -2
    // is a valid bound from presolve, at which i is in the cut without a big-M.
    auto createIntegerCut = [&](int valueOfI)
    {
        IntegerCut integerCut;
        integerCut.variableIndexes = { 2, 3 };
        integerCut.variableValues = { valueOfI, 3 };
        return (env->dualSolver->MIPSolver->createIntegerCut(integerCut));
    };

    auto checkIntegerCuts = [&](const std::string& when)
    {
        if(variableI->lowerBound == -2.0 && !createIntegerCut(-2))
        {
            std::cout << "The integer cut for i = -2 and j = 3 was not created " << when << ".\n";
            passed = false;
        }

        for(int valueOfI : { 0, 1000 })
        {
            if(createIntegerCut(valueOfI))
            {
                std::cout << "The integer cut for i = " << valueOfI << " and j = 3 was created " << when
                          << ", with i in [" << env->reformulatedProblem->getVariable(2)->lowerBound << ", "
                          << env->reformulatedProblem->getVariable(2)->upperBound << "].\n";
                passed = false;
            }
        }
    };

    // With some MIP solvers, the dual problem has had a solution at the artificial upper bound of i, so it has already
    // been removed
    checkIntegerCuts(variableI->properties.hasArtificialUpperBound ? "with the artificial upper bound of i"
                                                                   : "after the artificial upper bound was removed");
    env->dualSolver->removeArtificialBounds({ variableI });
    checkIntegerCuts("after the artificial upper bound was removed");

    return passed;
}

bool TestIntegerBilinearDiscretizationValues()
{
    bool passed = true;
    auto expect = [&](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  " << message << '\n';
            passed = false;
        }
    };

    for(auto bounds : { std::pair(-2.0, 2.0), std::pair(3.0, 7.0), std::pair(-7.0, -3.0), std::pair(-125.0, 124.0) })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Termination.TimeLimit", 10.0);
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);

        // Otherwise, the variables of the bilinear terms are fixed where the objective is monotone in them
        solver->updateSetting("Presolve.Monotonicity.Use", false);
        solver->updateSetting("Model.Reformulation.Quadratics.ExtractStrategy",
            static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractToEqualityConstraintIfNonconvex));
        solver->updateSetting(
            "Model.Reformulation.Bilinear.IntegerFormulation", static_cast<int>(ES_ReformulateBilinearInteger::Yes));
        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 1.0);
        auto i = std::make_shared<Variable>("i", E_VariableType::Integer, bounds.first, bounds.second);
        problem->add({ x, y, i });
        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<QuadraticTerm>(1.0, x, i));
        objective->add(std::make_shared<QuadraticTerm>(1.0, y, i));
        objective->add(std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(0.1),
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x))));
        problem->add(objective);
        problem->finalize();
        expect(solver->setProblem(problem), "Could not reformulate the integer bilinear problem.");
        auto reformulated = env->reformulatedProblem;
        const auto count = static_cast<size_t>(bounds.second - bounds.first + 1.0);
        expect(static_cast<size_t>(reformulated->properties.numberOfBinaryVariables) == count,
            "Products sharing an integer variable did not share one set of binaries.");
        expect(reformulated->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::IntegerBilinear).size() == 2,
            "The two bilinear products were not both discretized.");

        // Check integer values and interpolation throughout the domain, including both ends.
        for(double value = bounds.first; value <= bounds.second; value += 0.25)
        {
            VectorDouble point = { 0.3, 0.8, value };
            reformulated->augmentAuxiliaryVariableValues(point);
            double sum = 0.0;
            size_t nonzero = 0;

            for(auto& binary : reformulated->auxiliaryVariables)
            {
                if(binary->properties.type != E_VariableType::Binary)
                    continue;

                double weight = point.at(binary->getIndex());
                expect(std::isfinite(weight) && weight >= 0.0 && weight <= 1.0,
                    "A discretization weight was not finite or outside [0, 1].");
                sum += weight;
                nonzero += weight != 0.0;
            }

            expect(sum == 1.0 && nonzero == (value == std::floor(value) ? 1 : 2),
                "Discretization weights did not interpolate between adjacent integers.");
            expect(reformulated->areNumericConstraintsFulfilled(point, 1e-6),
                "Augmented point violates the reformulation constraints.");
            expect(std::abs(reformulated->objectiveFunction->calculateValue(point)
                       - problem->objectiveFunction->calculateValue(point))
                    < 1e-8,
                "The reformulation changed the objective value.");
        }

        if(count <= 5)
        {
            expect(solver->solveProblem(), "Could not solve the discretized problem.");
            double optimum = bounds.first < 0.0 ? 2.0 * bounds.first + 0.1 * std::exp(1.0) : 0.1;
            expect(solver->hasPrimalSolution() && std::abs(solver->getPrimalBound() - optimum) < 1e-5
                    && std::abs(solver->getGlobalDualBound() - optimum) < 1e-5
                    && solver->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal,
                "Discretization changed the optimum or termination status.");
        }

        auto copy = reformulated->createCopy(env, false, false, true);
        VectorDouble point = { 0.3, 0.8, bounds.first + 0.25 };
        reformulated->augmentAuxiliaryVariableValues(point);
        expect(copy->areNumericConstraintsFulfilled(point, 1e-6)
                && std::abs(copy->objectiveFunction->calculateValue(point)
                       - reformulated->objectiveFunction->calculateValue(point))
                    < 1e-8,
            "Copying a reformulated problem changed its constraints or objective.");

        for(auto& auxiliary : reformulated->auxiliaryVariables)
        {
            if(auxiliary->properties.type == E_VariableType::Binary)
            {
                auto interval = auxiliary->calculate(
                    IntervalVector { Interval(0.0, 1.0), Interval(0.0, 1.0), Interval(bounds.first, bounds.second) });
                expect(isValidInterval(interval) && interval.l() >= 0.0 && interval.u() <= 1.0,
                    "Discretization interval bounds were outside [0, 1].");
                expect(std::isnan(
                           auxiliary->calculate(VectorDouble { 0.3, 0.8, std::numeric_limits<double>::quiet_NaN() })),
                    "A non-finite source value was hidden by the discretization.");
            }
        }
    }

    return passed;
}

// MC++ converted the number of periods in the interval cosine and tangent to an int, which overflowed for bounds larger
// than about 6.7e9 and gave wrong intervals: on arm64, e.g., cos([-1e12, -1e11]) in [0.37, 0.88], and on x86-64 also
// cos([-1e20, 1]) in [-0.99, 0.54]. Bound tightening then used them, and SHOT reported a wrong optimum.
bool TestTrigonometricIntervalsWithLargeBounds()
{
    bool passed = true;

    auto expect = [&](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  " << message << '\n';
            passed = false;
        }
    };

    for(auto [lowerBound, upperBound] : { std::pair(-1e12, -1e11), std::pair(-1e20, 1.0) })
    {
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, lowerBound, upperBound);
        auto description = fmt::format("y in [{}, {}]: ", lowerBound, upperBound);

        for(auto [name, bounds] :
            { std::pair("cos", std::make_shared<ExpressionCos>(std::make_shared<ExpressionVariable>(y))->getBounds()),
                std::pair(
                    "sin", std::make_shared<ExpressionSin>(std::make_shared<ExpressionVariable>(y))->getBounds()) })
        {
            expect(bounds.l() == -1.0 && bounds.u() == 1.0,
                description
                    + fmt::format("{}(y) has the bounds [{}, {}] instead of [-1, 1]", name, bounds.l(), bounds.u()));
        }

        auto tangent = std::make_shared<ExpressionTan>(std::make_shared<ExpressionVariable>(y))->getBounds();
        expect(tangent.l() == SHOT_DBL_MIN && tangent.u() == SHOT_DBL_MAX,
            description
                + fmt::format("tan(y) has the bounds [{}, {}] instead of being unbounded", tangent.l(), tangent.u()));
    }

    // min z s.t. z >= cos(y) + 0.5 * sin(y), whose minimum is -sqrt(1.25)
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Termination.TimeLimit", 30.0);

    auto problem = std::make_shared<Problem>(env);
    problem->name = "trigonometriclargebounds";

    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1e12, -1e11);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -10.0, 10.0);
    problem->add(Variables { y, z });

    auto constraint = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 0.0);
    constraint->add(std::make_shared<LinearTerm>(-1.0, z));
    constraint->add(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionCos>(std::make_shared<ExpressionVariable>(y)),
            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(0.5),
                std::make_shared<ExpressionSin>(std::make_shared<ExpressionVariable>(y)))));
    problem->add(constraint);

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(objective);

    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  The problem could not be set.\n";
        return false;
    }

    // Bound tightening on the problem gives z >= the lower bound of cos(y) + 0.5 * sin(y)
    expect(env->problem->getVariable(1)->lowerBound <= -std::sqrt(1.25) + 1e-6,
        fmt::format("Bound tightening gives z >= {}, which cuts off the optimum {}",
            env->problem->getVariable(1)->lowerBound, -std::sqrt(1.25)));

    solver->solveProblem();

    expect(solver->getGlobalDualBound() <= -std::sqrt(1.25) + 1e-4,
        fmt::format("The dual bound {} is past the optimum {}", solver->getGlobalDualBound(), -std::sqrt(1.25)));

    return passed;
}

// MIP recovery and its callbacks can return points that violate the original linear constraints, even before the
// iteration is marked repaired. Check both candidate entry points without relying on a particular backend's numerics.
bool TestMIPPrimalLinearConstraintValidation()
{
    bool passed = true;

    for(auto source : { E_PrimalSolutionSource::MIPSolutionPool, E_PrimalSolutionSource::MIPCallback })
    {
        // No iteration, an unrepaired iteration (including callbacks during recovery), and a repaired iteration.
        for(int iterationState : { 0, 1, 2 })
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Presolve.FeasibilityBased.Use", false);

            auto problem = std::make_shared<Problem>(env);
            problem->name = "mipprimalvalidation";
            auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
            auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
            problem->add(Variables { x, y });

            auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
            objective->add(std::make_shared<LinearTerm>(1.0, x));
            objective->add(std::make_shared<LinearTerm>(1.0, y));
            problem->add(objective);

            auto equality = std::make_shared<LinearConstraint>("equality", 10.0, 10.0);
            equality->add(std::make_shared<LinearTerm>(1.0, x));
            equality->add(std::make_shared<LinearTerm>(1.0, y));
            problem->add(equality);

            auto inequality = std::make_shared<LinearConstraint>("inequality", SHOT_DBL_MIN, 0.0);
            inequality->add(std::make_shared<LinearTerm>(1.0, x));
            inequality->add(std::make_shared<LinearTerm>(-1.0, y));
            problem->add(inequality);
            problem->updateProperties();
            problem->finalize();

            if(!solver->setProblem(problem))
                return false;

            // Some backends disable trust while setting the problem. Exercise the bypass explicitly.
            solver->updateSetting("Primal.Tolerance.TrustLinearConstraintValues", true);
            if(iterationState > 0)
            {
                env->results->createIteration();
                env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = (iterationState == 2);
            }

            auto expect = [&](bool condition, const std::string& message)
            {
                if(!condition)
                {
                    std::cout << "  Source " << static_cast<int>(source) << ", iteration state " << iterationState
                              << ": " << message << '\n';
                    passed = false;
                }
            };

            expect(!env->primalSolver->addPrimalSolutionCandidate(VectorDouble { 0.0, 0.0 }, source, 1),
                "An infeasible candidate was reported accepted");
            expect(!env->results->hasPrimalSolution(), "Accepted a point violating the linear equality");

            SolutionPoint candidate;
            candidate.point = { 10.0, 0.0 };
            candidate.iterFound = 1;
            expect(!env->primalSolver->addPrimalSolutionCandidate(candidate, source),
                "An infeasible solution point was reported accepted");
            expect(!env->results->hasPrimalSolution(), "Accepted a point violating the linear inequality");
            expect(env->solutionStatistics.numberOfFoundPrimalSolutions == 0,
                "An infeasible candidate updated the primal solution statistics");

            expect(env->primalSolver->addPrimalSolutionCandidate(VectorDouble { 4.0, 6.0 }, source, 1),
                "A feasible candidate was reported rejected");
            expect(env->results->hasPrimalSolution() && env->results->getPrimalBound() == 10.0,
                "A feasible candidate did not become the incumbent");

            candidate.point = { 0.0, 0.0 };
            expect(!env->primalSolver->addPrimalSolutionCandidate(candidate, source),
                "An infeasible replacement was reported accepted");
            expect(env->results->getPrimalBound() == 10.0 && env->results->primalSolution == VectorDouble({ 4.0, 6.0 }),
                "An infeasible candidate replaced the incumbent or its bound");
            expect(env->solutionStatistics.numberOfFoundPrimalSolutions == 1,
                "An infeasible candidate was added to the solution pool");
            candidate.point = { 4.0, 6.0 };
            expect(env->primalSolver->addPrimalSolutionCandidate(candidate, source),
                "An already known feasible point was reported rejected");
        }
    }

    return passed;
}

#ifdef HAS_IPOPT
// Rejecting a fixed-NLP point must not exclude its integer combination from a convex problem. A merely feasible
// NLP point is also insufficient, while nonconvex problems retain the cuts that prevent repeated combinations.
bool TestIntegerCutsAfterFixedNLPCandidateCheck()
{
    bool passed = true;
    auto optionsFile = Utilities::createTemporaryDirectory("SHOT_fixed_nlp_cuts_") + "/feasible.opt";
    if(!Utilities::writeStringToFile(optionsFile, "acceptable_iter 1\nacceptable_tol 1e20\ntol 1e-14\n"))
        return false;

    for(bool convex : { true, false })
    {
        for(bool feasibleOnly : { false, true })
        {
            for(bool reject : { false, true })
            {
                auto solver = createTestSolver();
                auto env = solver->getEnvironment();
                solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
                solver->updateSetting("Termination.TimeLimit", 10.0);
                solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
                solver->updateSetting("Presolve.FeasibilityBased.Use", false);

                // Otherwise, the variables are fixed where the constraints and the objective are monotone in them, and
                // no integer cut is needed
                solver->updateSetting("Presolve.Monotonicity.Use", false);
                solver->updateSetting("Presolve.InitialPOA.Use", false);
                solver->updateSetting("Model.Reformulation.Quadratics.Strategy",
                    static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
                solver->updateSetting("Dual.HyperplaneCuts.UseIntegerCuts", true);
                solver->updateSetting("Primal.FixedInteger.CreateInfeasibilityCut", false);
                solver->updateSetting("Primal.FixedInteger.CreateSupportingHyperplanes", false);
                if(feasibleOnly)
                    solver->updateSetting("Subsolver.Ipopt.OptionsFile", optionsFile);

                auto problem = std::make_shared<Problem>(env);
                problem->name = "fixednlpintegercuts";
                auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.25, 2.0);
                auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
                problem->add(Variables { x, b });
                auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
                objective->add(std::make_shared<QuadraticTerm>(convex ? 1.0 : -1.0, x, x));
                objective->add(std::make_shared<LinearTerm>(1.0, b));
                problem->add(objective);
                problem->updateProperties();
                problem->finalize();

                if(!solver->setProblem(problem))
                    return false;

                int candidateChecks = 0;
                solver->registerCallback<PrimalCandidateCheckContext>(
                    [&](PrimalCandidateCheckContext& context)
                    {
                        candidateChecks++;
                        if(reject)
                            context.rejectCandidate();
                    });

                env->results->createIteration();
                TaskSelectPrimalCandidatesFromNLP task(env, ES_PrimalNLPProblemSource::OriginalProblem);
                auto candidate = env->primalSolver->createFixedNLPCandidate(
                    { 1.0, 0.0 }, E_PrimalNLPSource::FirstSolution, convex ? 1.0 : -1.0, 1, PairIndexValue(-1, 0.0));
                auto status = task.solveFixedNLPCandidates({ candidate });

                auto expect = [&](bool condition, const std::string& message)
                {
                    if(!condition)
                    {
                        std::cout << "  Convex=" << convex << ", feasible only=" << feasibleOnly
                                  << ", reject=" << reject << ": " << message << '\n';
                        passed = false;
                    }
                };

                expect(status == (feasibleOnly ? E_NLPSolutionStatus::Feasible : E_NLPSolutionStatus::Optimal),
                    "Unexpected fixed-NLP status " + std::to_string(static_cast<int>(status)));
                expect(candidateChecks == 1, "The candidate-check callback did not run exactly once");
                expect(
                    env->results->hasPrimalSolution() == !reject, "The point was not accepted/rejected as requested");
                expect((env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex) == convex,
                    "Unexpected reformulated convexity");
                size_t expectedCuts = (!convex || (!reject && !feasibleOnly)) ? 1 : 0;
                expect(env->dualSolver->integerCutWaitingList.size() == expectedCuts,
                    "Expected " + std::to_string(expectedCuts) + " integer cuts, got "
                        + std::to_string(env->dualSolver->integerCutWaitingList.size()));
            }
        }
    }

    return passed;
}
#endif

// The same squares occur in the objective and a constraint, so their auxiliary variables are shared. Their interval
// bounds can be huge even though the optimum is small; those bounds must not destabilize the MIP relaxation.
bool TestLargeAuxiliaryBounds()
{
    bool passed = true;
    std::vector<ES_MIPSolver> backends;
#ifdef HAS_CPLEX
    backends.push_back(ES_MIPSolver::Cplex);
#endif
#ifdef HAS_HIGHS
    backends.push_back(ES_MIPSolver::Highs);
#endif
#ifdef HAS_GUROBI
    backends.push_back(ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    backends.push_back(ES_MIPSolver::Cbc);
#endif

    for(auto backend : backends)
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(backend));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 10.0);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);
        solver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        solver->updateSetting("Presolve.InitialPOA.Use", false);
        solver->updateSetting("Model.Reformulation.Quadratics.Strategy", 1);
        solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy", 2);
        solver->updateSetting("Subsolver.SHOT.UseFBBT", false);

        auto problem = std::make_shared<Problem>(env);
        problem->name = "largeauxiliarybounds";
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, 0.0, 2e9);
        auto y = std::make_shared<Variable>("y", E_VariableType::Integer, 0.0, 2e9);
        problem->add(Variables { x, y });

        auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<QuadraticTerm>(2.0, x, x));
        objective->add(std::make_shared<QuadraticTerm>(2.0, y, y));
        objective->add(std::make_shared<LinearTerm>(-8.0, x));
        objective->add(std::make_shared<LinearTerm>(-4.0, y));
        problem->add(objective);

        auto constraint = std::make_shared<QuadraticConstraint>("c1", SHOT_DBL_MIN, 16.0);
        constraint->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        constraint->add(std::make_shared<QuadraticTerm>(3.0, y, y));
        problem->add(constraint);
        problem->updateProperties();
        problem->finalize();

        if(!solver->setProblem(problem))
            return false;

        auto expect = [&](bool condition, const std::string& message)
        {
            if(!condition)
            {
                std::cout << "  Backend " << static_cast<int>(backend) << ": " << message << '\n';
                passed = false;
            }
        };

        bool hasUnsafeBound = false;
        int largeAuxiliaries = 0;
        double infinity = env->dualSolver->MIPSolver->getUnboundedVariableBoundValue();
        for(auto& variable : env->reformulatedProblem->allVariables)
        {
            auto bounds = env->dualSolver->MIPSolver->getCurrentVariableBounds(variable->getIndex());
            if(!variable->properties.isAuxiliary)
            {
                expect(bounds.first == variable->lowerBound && bounds.second == variable->upperBound,
                    "An original variable's bounds were changed");
                continue;
            }

            if(variable->upperBound >= 1e15 && variable->lowerBound != variable->upperBound)
            {
                largeAuxiliaries++;
                if(bounds.second < infinity)
                {
                    hasUnsafeBound = true;
                    expect(false,
                        fmt::format("Unsafe finite upper bound {} on {} (infinity {})", bounds.second, variable->name,
                            infinity));
                }
                expect(bounds.first == variable->lowerBound, "A useful auxiliary lower bound was changed");
            }
        }
        expect(largeAuxiliaries >= 2, "The test did not create multiple large auxiliary bounds");
        expect(env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::SquareTermsPartitioning)
                    .size()
                == 2,
            "The square auxiliaries were not shared between the objective and constraint");
        expect(x->upperBound == 2e9 && y->upperBound == 2e9, "The problem's original bounds were changed");

        if(hasUnsafeBound)
            continue;

        solver->solveProblem();
        // The objective is 2*(x-2)^2 + 2*(y-1)^2 - 10, and (2,1) fulfills the quadratic constraint.
        expect(solver->hasPrimalSolution() && std::abs(solver->getPrimalBound() + 10.0) <= 1e-4,
            "The optimum was not found");
        expect(std::abs(solver->getGlobalDualBound() + 10.0) <= 1e-3,
            "The global dual bound is incorrect: " + std::to_string(solver->getGlobalDualBound()));
        expect(solver->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal,
            "The result was not proved globally optimal");

        // A fixed-NLP solve updates all column bounds after model creation. Its large auxiliary bounds must stay
        // relaxed as well, including when the subsolver's bound tightening is disabled.
        NLPSolverSHOT nested(env, env->reformulatedProblem);
        nested.reuseHyperplanes = false;
        nested.useCutOff = false;
        nested.fixVariables({ x->getIndex(), y->getIndex() }, { 2.0, 1.0 });
        auto status = nested.solveProblem();
        expect(status == E_NLPSolutionStatus::Optimal && std::abs(nested.getObjectiveValue() + 10.0) <= 1e-4,
            "The nested SHOT solver did not find the fixed problem's optimum");
        auto nestedEnv = nested.solver->getEnvironment();
        for(auto& variable : nestedEnv->reformulatedProblem->allVariables)
        {
            if(variable->properties.isAuxiliary && variable->upperBound >= 1e15
                && variable->lowerBound != variable->upperBound)
            {
                auto bounds = nestedEnv->dualSolver->MIPSolver->getCurrentVariableBounds(variable->getIndex());
                expect(bounds.second >= infinity, "A nested solve restored a large finite auxiliary bound");
            }
        }

        // Two products share an integer factor. Feasible graph points with products beyond the solver's exact
        // integer range must remain representable on both sides of zero.
        auto productSolver = createTestSolver();
        auto productEnv = productSolver->getEnvironment();
        productSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        productSolver->updateSetting("Dual.MIP.Solver", static_cast<int>(backend));
        productSolver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        productSolver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
        productSolver->updateSetting("Termination.TimeLimit", 5.0);
        productSolver->updateSetting("Presolve.FeasibilityBased.Use", false);
        productSolver->updateSetting("Presolve.InitialPOA.Use", false);
        productSolver->updateSetting("Model.Reformulation.Quadratics.Strategy", 0);
        productSolver->updateSetting("Model.Reformulation.Quadratics.ExtractStrategy", 2);
        productSolver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy", 2);

        auto productProblem = std::make_shared<Problem>(productEnv);
        auto px = std::make_shared<Variable>("x", E_VariableType::Integer, -2e9, 2e9);
        auto py = std::make_shared<Variable>("y", E_VariableType::Integer, 1.0, 2e9);
        auto pz = std::make_shared<Variable>("z", E_VariableType::Integer, 1.0, 2e9);
        auto fixed = std::make_shared<Variable>("fixed", E_VariableType::Real, 1e16, 1e16);
        productProblem->add(Variables { px, py, pz, fixed });
        auto productObjective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        productObjective->add(std::make_shared<QuadraticTerm>(1.0, px, py));
        productObjective->add(std::make_shared<QuadraticTerm>(1.0, px, pz));
        productProblem->add(productObjective);
        productProblem->updateProperties();
        productProblem->finalize();
        if(!productSolver->setProblem(productProblem))
            return false;

        auto fixedBounds = productEnv->dualSolver->MIPSolver->getCurrentVariableBounds(fixed->getIndex());
        expect(fixedBounds.first == 1e16 && fixedBounds.second == 1e16, "A large original fixed value was relaxed");
        int products = 0;
        for(auto& variable : productEnv->reformulatedProblem->auxiliaryVariables)
        {
            if(variable->properties.auxiliaryType == E_AuxiliaryVariableType::ContinuousBilinear)
            {
                products++;
                expect(variable->properties.type == E_VariableType::Real, "A large product kept explicit integrality");
                auto bounds = productEnv->dualSolver->MIPSolver->getCurrentVariableBounds(variable->getIndex());
                expect(bounds.first <= -infinity && bounds.second >= infinity,
                    "Large positive or negative product bounds were retained");
                for(double sign : { -1.0, 1.0 })
                {
                    double value = variable->calculate(VectorDouble { sign * 1e9, 1e9, 2e9, 1e16 });
                    expect(value >= bounds.first && value <= bounds.second,
                        "A feasible large product was excluded by solver bounds");
                }
            }
        }
        expect(products == 2, "The test did not extract both shared bilinear products");

        // This first relaxation is unbounded because its product/objective columns have no outer cuts yet. Recovery
        // must use the solver's relaxed bounds, rather than the finite interval bounds still stored in the problem.
        productEnv->results->createIteration();
        productEnv->dualSolver->MIPSolver->setTimeLimit(2.0);
        auto recoveryStatus = productEnv->dualSolver->MIPSolver->solveProblem();
        expect(recoveryStatus == E_ProblemSolutionStatus::Feasible || recoveryStatus == E_ProblemSolutionStatus::Optimal
                || recoveryStatus == E_ProblemSolutionStatus::SolutionLimit,
            "The unbounded relaxation did not produce a recovery point");
        expect(productEnv->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed,
            "The unbounded relaxation was not marked repaired");
    }

    return passed;
}

bool TestLargeAuxiliaryBoundInstances()
{
    bool passed = true;
    std::vector<ES_MIPSolver> backends;
#ifdef HAS_CPLEX
    backends.push_back(ES_MIPSolver::Cplex);
#endif
#ifdef HAS_HIGHS
    backends.push_back(ES_MIPSolver::Highs);
#endif

    for(auto backend : backends)
    {
        for(bool useFBBT : { false, true })
        {
            for(auto name : { "st_test3", "st_test4" })
            {
                auto solver = createTestSolver();
                auto env = solver->getEnvironment();
                solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
                solver->updateSetting("Dual.MIP.Solver", static_cast<int>(backend));
                solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
                solver->updateSetting("Termination.TimeLimit", 10.0);
                solver->updateSetting("Presolve.FeasibilityBased.Use", useFBBT);
                solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy", 2);
                if(std::string(name) == "st_test3")
                    solver->updateSetting("Model.Reformulation.Quadratics.Strategy", 1);

                if(!solver->setProblem(std::string("data/instances/MIQCQP-convex/") + name + ".osil")
                    || !solver->solveProblem())
                    return false;

                if(!solver->hasPrimalSolution() || std::abs(solver->getPrimalBound() + 7.0) > 1e-4
                    || !(std::abs(solver->getGlobalDualBound() + 7.0) <= 1e-3)
                    || solver->getModelReturnStatus() != E_ModelReturnStatus::OptimalGlobal)
                {
                    std::cout << "  " << name << ", backend " << static_cast<int>(backend) << ", FBBT=" << useFBBT
                              << ": expected optimal bounds of -7, got [" << solver->getGlobalDualBound() << ", "
                              << solver->getPrimalBound() << "]\n";
                    passed = false;
                }
                for(auto& solution : solver->getPrimalSolutions())
                {
                    auto deviation
                        = env->problem->getMaxNumericConstraintValue(solution.point, env->problem->linearConstraints);
                    if(deviation.error > 1e-6)
                    {
                        std::cout << "  " << name << ": infeasible primal point\n";
                        passed = false;
                    }
                }
            }
        }
    }

    return passed;
}

bool TestScaledDualInfeasibilityRecovery()
{
    std::vector<ES_MIPSolver> backends;
#ifdef HAS_GUROBI
    backends.push_back(ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    backends.push_back(ES_MIPSolver::Cbc);
#endif
    for(auto backend : backends)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(backend));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        // The first fixed NLP problems are badly scaled, and with the rounding of another BLAS library or processor,
        // Ipopt does not find a primal solution from them. It then solves another one up to its default of 3000
        // iterations, which takes most of the time limit on a slow machine. The test is of the dual problem, so the
        // NLP problems are limited by iterations, and the time limit is only a safeguard, since the time depends on the
        // load of the machine.
        solver->updateSetting("Primal.FixedInteger.IterationLimit", 200);
        solver->updateSetting("Termination.TimeLimit", 60.0);

        // The debug log is written to the folder that CI uploads, so that a slow or failed run shows where the time
        // is spent.
        std::string logFile = "../Testing/Temporary/ScaledDualInfeasibilityRecovery_"
            + std::to_string(static_cast<int>(backend)) + ".log";
        solver->setLogFile(logFile);
        solver->updateSetting("Output.File.LogLevel", static_cast<int>(E_LogLevel::Debug));

        auto start = std::chrono::steady_clock::now();
        bool isSolved = solver->setProblem("data/instances/MINLP-convex/ravempb.osil") && solver->solveProblem();
        double wallTime = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

        std::cout << "Backend " << static_cast<int>(backend) << ": solved in " << wallTime << " s, log in " << logFile
                  << std::endl;

        if(!isSolved || !solver->hasPrimalSolution())
            return false;

        constexpr double reference = 269590.2;
        constexpr double tolerance = 0.3;
        if(solver->getTerminationReason() == E_TerminationReason::InfeasibleProblem
            || solver->getTerminationReason() == E_TerminationReason::Error
            || std::abs(solver->getPrimalBound() - reference) > tolerance
            || !std::isfinite(solver->getGlobalDualBound()) || solver->getGlobalDualBound() > reference + tolerance)
        {
            std::cout << "Backend " << static_cast<int>(backend) << ": recovery returned incorrect bounds ["
                      << solver->getGlobalDualBound() << ", " << solver->getPrimalBound() << "]\n";
            return false;
        }

        auto problem = solver->getOriginalProblem();
        auto point = solver->getPrimalSolution().point;
        if(!problem->areLinearConstraintsFulfilled(point, 1e-6)
            || !problem->areQuadraticConstraintsFulfilled(point, 1e-5)
            || !problem->areNonlinearConstraintsFulfilled(point, 1e-5)
            || !problem->areVariableBoundsFulfilled(point, 1e-6)
            || !problem->areIntegralityConstraintsFulfilled(point, 1e-5))
            return false;
    }
    return true;
}

bool TestBilinearLinearizationWithHugeBounds()
{
    for(bool binary : { false, true })
        for(bool assumeConvex : { false, true })
            for(int extraction : { 2, 3 })
                for(double bound : { 10.0, 1e50 })
                {
                    auto solver = createTestSolver();
                    auto env = solver->getEnvironment();
                    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
                    solver->updateSetting("Presolve.FeasibilityBased.Use", false);

                    // Otherwise, the variables of the bilinear terms are fixed where the objective is monotone in them
                    solver->updateSetting("Presolve.Monotonicity.Use", false);
                    solver->updateSetting("Model.Reformulation.Quadratics.ExtractStrategy", extraction);
                    solver->updateSetting("Model.Convexity.AssumeConvex", assumeConvex);
                    solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy", 0);
                    solver->updateSetting("Model.Reformulation.Constraint.PartitionQuadraticTerms", 0);
                    solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms", 0);

                    auto problem = std::make_shared<Problem>(env);
                    auto i = std::make_shared<Variable>(
                        "i", binary ? E_VariableType::Binary : E_VariableType::Integer, 0.0, binary ? 1.0 : 3.0);
                    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, bound);
                    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, bound);
                    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 1.0);
                    problem->add(Variables { i, x, y, z });

                    // Two products share the discrete factor and recur in both polynomial and nested nonlinear
                    // expressions.
                    auto objective
                        = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
                    objective->add(std::make_shared<QuadraticTerm>(2.0, i, x));
                    objective->add(std::make_shared<QuadraticTerm>(-3.0, i, y));
                    objective->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(z)));
                    problem->add(objective);
                    auto constraint = std::make_shared<NonlinearConstraint>("polynomial", SHOT_DBL_MIN, 100.0);
                    constraint->add(std::make_shared<QuadraticTerm>(1.0, i, x));
                    constraint->add(std::make_shared<QuadraticTerm>(1.0, i, y));
                    constraint->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(z)));
                    problem->add(constraint);
                    auto sum = std::make_shared<ExpressionSum>();
                    sum->children = { std::make_shared<ExpressionConstant>(1.0),
                        std::make_shared<ExpressionProduct>(
                            std::make_shared<ExpressionVariable>(i), std::make_shared<ExpressionVariable>(x)),
                        std::make_shared<ExpressionProduct>(
                            std::make_shared<ExpressionVariable>(i), std::make_shared<ExpressionVariable>(y)) };
                    auto nested = std::make_shared<NonlinearConstraint>("nested", 0.0, SHOT_DBL_MAX);
                    nested->add(std::make_shared<ExpressionLog>(sum));
                    problem->add(nested);
                    problem->finalize();
                    if(!solver->setProblem(problem))
                        return false;

                    auto reformulated = solver->getReformulatedProblem();
                    auto linearized
                        = reformulated->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::IntegerBilinear).size()
                        + reformulated->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::BinaryContinuousBilinear)
                              .size();
                    if((bound > 1e15
                           && (linearized != 0
                               || reformulated->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::ContinuousBilinear)
                                       .size()
                                   != 0))
                        || (bound < 1e15 && linearized != 2))
                    {
                        std::cout << "Unexpected bilinear auxiliary count " << linearized << " for bound " << bound
                                  << ", binary " << binary << ", extraction " << extraction << ", AssumeConvex "
                                  << assumeConvex << '\n';
                        return false;
                    }

                    VectorDouble point { binary ? 1.0 : 2.0, 2.0, 3.0, 0.25 };
                    double originalObjective = solver->getOriginalProblem()->objectiveFunction->calculateValue(point);
                    reformulated->augmentAuxiliaryVariableValues(point);
                    if(std::abs(reformulated->objectiveFunction->calculateValue(point) - originalObjective) > 1e-6
                        || !reformulated->areNumericConstraintsFulfilled(point, 1e-6))
                        return false;

                    for(auto& row : reformulated->linearConstraints)
                        for(auto& term : row->linearTerms)
                            if(!std::isfinite(term->coefficient) || std::abs(term->coefficient) >= 1e15)
                                return false;
                }
    return true;
}

// A system of equations without an objective, e.g., a GAMS CNS model or the OSiL file GAMS writes for it, is solved by
// minimizing zero
bool SolveConstrainedNonlinearSystem(const std::string& filename)
{
    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Termination.TimeLimit", 30.0);

    if(!solver->setProblem(filename))
    {
        std::cout << "The problem without an objective could not be read.\n";
        return false;
    }

    auto problem = solver->getOriginalProblem();

    if(!problem->objectiveFunction || problem->objectiveFunction->direction != E_ObjectiveFunctionDirection::Minimize)
    {
        std::cout << "The problem without an objective did not get an objective to minimize.\n";
        return false;
    }

    if(!solver->solveProblem() || !solver->hasPrimalSolution())
    {
        std::cout << "No solution was found to the system of equations.\n";
        return false;
    }

    auto point = solver->getPrimalSolution().point;

    if(std::abs(solver->getPrimalBound()) > 1e-10 || std::abs(problem->objectiveFunction->calculateValue(point)) > 1e-10
        || !problem->areNumericConstraintsFulfilled(point, 1e-5) || !problem->areVariableBoundsFulfilled(point, 1e-6)
        || std::abs(point[0] * point[1] - 1.0) > 1e-5
        || std::abs(point[0] * point[0] + point[1] * point[1] - 4.0) > 1e-5)
    {
        std::cout << "The solution (" << point[0] << ", " << point[1] << ") with objective value "
                  << solver->getPrimalBound() << " does not solve the system of equations.\n";
        return false;
    }

    return true;
}

// A nested scope or an early return with the same timer does not stop the timer of the enclosing scope, and a timer
// that is started is stopped when its scope is left
bool TestNestedScopedTimers()
{
    bool passed = true;
    auto timing = std::make_shared<Timing>();
    timing->createTimer("Outer", "outer");
    auto isRunning = [&]()
    {
        double elapsed = timing->getElapsedTime("Outer");
        auto start = std::chrono::steady_clock::now();

        while(std::chrono::steady_clock::now() - start < std::chrono::milliseconds(2))
        {
        }

        return (timing->getElapsedTime("Outer") > elapsed);
    };

    auto nestedReturn = [&]()
    {
        ScopedTimer timer(timing, "Outer");
        return;
    };

    {
        ScopedTimer outer(timing, "Outer");

        {
            ScopedTimer inner(timing, "Outer");
        }

        nestedReturn();

        if(!isRunning())
        {
            std::cout << "  FAIL: The timer was stopped by a nested scope." << std::endl;
            passed = false;
        }

        try
        {
            ScopedTimer inner(timing, "Outer");
            throw std::runtime_error("test");
        }
        catch(std::exception&)
        {
        }

        if(!isRunning())
        {
            std::cout << "  FAIL: The timer was stopped by a nested scope left by an exception." << std::endl;
            passed = false;
        }
    }

    if(isRunning())
    {
        std::cout << "  FAIL: The timer is still running after its scope." << std::endl;
        passed = false;
    }

    {
        ScopedTimer outer(timing, "Outer");
        outer.stop();

        if(isRunning())
        {
            std::cout << "  FAIL: The timer is still running after it was stopped." << std::endl;
            passed = false;
        }
    }

    return passed;
}

// A problem built through the API is finalized by setProblem() if it has not been. The variables have empty names and
// the constraints the same name, which Cbc does not accept in its model, so Cbc is given unique names instead.
bool TestSetProblemFinalizesProblemWithUnnamedVariables()
{
    bool passed = true;

    std::vector<ES_MIPSolver> backends;
#ifdef HAS_CBC
    backends.push_back(ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    backends.push_back(ES_MIPSolver::Highs);
#endif

    for(auto backend : backends)
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(backend));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = std::make_shared<Problem>(env);

        auto x = std::make_shared<Variable>("", E_VariableType::Real, 0.0, 4.0);
        auto y = std::make_shared<Variable>("", E_VariableType::Integer, 0.0, 4.0);
        auto z = std::make_shared<Variable>("", E_VariableType::Integer, 0.0, 4.0);
        problem->add({ x, y, z });

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto nl_y = std::make_shared<ExpressionVariable>(y);

        // minimize (x - 1.5)^2 + exp(0.5 y) - y + z
        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        problem->add(objective);
        objective->add(std::make_shared<ExpressionSquare>(
            std::make_shared<ExpressionSum>(nl_x, std::make_shared<ExpressionConstant>(-1.5))));
        objective->add(std::make_shared<ExpressionExp>(
            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(0.5), nl_y)));
        objective->add(std::make_shared<LinearTerm>(-1.0, y));
        objective->add(std::make_shared<LinearTerm>(1.0, z));

        auto c1 = std::make_shared<LinearConstraint>("c", 2.0, SHOT_DBL_MAX);
        c1->add(std::make_shared<LinearTerm>(1.0, x));
        c1->add(std::make_shared<LinearTerm>(1.0, y));
        problem->add(c1);

        auto c2 = std::make_shared<LinearConstraint>("c", SHOT_DBL_MIN, 6.0);
        c2->add(std::make_shared<LinearTerm>(1.0, x));
        c2->add(std::make_shared<LinearTerm>(1.0, y));
        c2->add(std::make_shared<LinearTerm>(1.0, z));
        problem->add(c2);

        if(!solver->setProblem(problem))
        {
            std::cout << "  FAIL: setProblem() failed with MIP solver " << static_cast<int>(backend) << std::endl;
            passed = false;
            continue;
        }

        if(!problem->hasBeenFinalized() || problem->properties.numberOfVariables != 3)
        {
            std::cout << "  FAIL: The problem was not finalized by setProblem()." << std::endl;
            passed = false;
            continue;
        }

        solver->solveProblem();

        // The optimum is x = 1.5, y = 1 and z = 0
        double optimum = std::exp(0.5) - 1.0;

        if(solver->getModelReturnStatus() != E_ModelReturnStatus::OptimalGlobal
            || std::abs(solver->getPrimalBound() - optimum) > 1e-4)
        {
            std::cout << "  FAIL: MIP solver " << static_cast<int>(backend) << " gave the primal bound "
                      << solver->getPrimalBound() << " instead of " << optimum << std::endl;
            passed = false;
        }
    }

    return passed;
}

// A MIP solver accepts a binary variable within its integer tolerance of 0 or 1, e.g., 1e-6, and a continuous variable
// bounded by a multiple of it can then be positive. A primal solution must not have an objective value better than the
// optimal one because of this: the discrete variables are set to the integers if the constraints are still fulfilled,
// and a point from a line search is not used otherwise. A point from the MIP solver is kept as it is.
bool TestPrimalSolutionDiscreteVariablesWithinTolerance()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "integertolerance";

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 2.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 2.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x1, x2, b1, b2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x1));
    objective->add(std::make_shared<LinearTerm>(-1.0, x2));
    objective->add(std::make_shared<LinearTerm>(5.0, b1));
    objective->add(std::make_shared<LinearTerm>(6.0, b2));
    problem->add(objective);

    auto e1 = std::make_shared<LinearConstraint>("e1", SHOT_DBL_MIN, 0.0);
    e1->add(std::make_shared<LinearTerm>(1.0, x1));
    e1->add(std::make_shared<LinearTerm>(-2.0, b1));
    problem->add(e1);

    auto e2 = std::make_shared<LinearConstraint>("e2", SHOT_DBL_MIN, 0.0);
    e2->add(std::make_shared<LinearTerm>(1.0, x2));
    e2->add(std::make_shared<LinearTerm>(-2.0, b2));
    problem->add(e2);

    auto e3 = std::make_shared<LinearConstraint>("e3", SHOT_DBL_MIN, 1.0);
    e3->add(std::make_shared<LinearTerm>(1.0, b1));
    e3->add(std::make_shared<LinearTerm>(1.0, b2));
    problem->add(e3);

    // x1^2 + x2^2 <= 4
    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 4.0);
    c1->add(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x1)),
            std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x2))));
    problem->add(c1);

    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    auto makeSolution = [](VectorDouble point, E_PrimalSolutionSource source)
    {
        PrimalSolution solution;
        solution.point = point;
        solution.sourceType = source;
        solution.objValue = -point[0] - point[1] + 5.0 * point[2] + 6.0 * point[3];
        solution.iterFound = 1;
        return (solution);
    };

    // The binary variables can be set to 0 and 1, and the objective value is then that of the integer point
    if(!env->primalSolver->checkPrimalSolutionPoint(
           makeSolution({ 0.0, 1.9, 1e-6, 1.0 - 1e-6 }, E_PrimalSolutionSource::MIPCallback)))
    {
        std::cout << "A point whose binary variables can be set to 0 and 1 was not accepted\n";
        return (false);
    }

    auto point = env->results->primalSolution;

    if(point.size() != 4 || point[2] != 0.0 || point[3] != 1.0)
    {
        std::cout << "The binary variables were not set to 0 and 1\n";
        passed = false;
    }

    if(std::abs(env->results->getPrimalBound() - 4.1) > 1e-12)
    {
        std::cout << "The primal bound is " << std::setprecision(17) << env->results->getPrimalBound()
                  << " instead of 4.1\n";
        passed = false;
    }

    // With b1 = 0, e1 is violated by x1 = 2e-6, and the objective value would be 4.1 - 3e-6 without b1 = 0
    VectorDouble fractionalPoint = { 2e-6, 1.9, 1e-6, 1.0 - 1e-6 };

    if(env->primalSolver->checkPrimalSolutionPoint(makeSolution(fractionalPoint, E_PrimalSolutionSource::Rootsearch)))
    {
        std::cout << "A point from a line search whose binary variables cannot be set to 0 and 1 was accepted\n";
        passed = false;
    }

    if(!env->primalSolver->checkPrimalSolutionPoint(makeSolution(fractionalPoint, E_PrimalSolutionSource::MIPCallback)))
    {
        std::cout << "A point from the MIP solver whose binary variables cannot be set to 0 and 1 was not accepted\n";
        passed = false;
    }

    return (passed);
}

// The iterations hidden by the iteration detail are written to the console and the log file with the log level Debug.
// The console and the file of the same solve are compared, since the shown iterations depend on the solution time.
bool TestIterationOutputWithDebugLogLevel()
{
    bool passed = true;
    std::string logFile = "iteration_output_debug.log";

    // Returns the iteration rows written to the console and to the log file
    auto solve = [&](E_LogLevel consoleLogLevel, E_LogLevel fileLogLevel)
    {
        std::ostringstream console;
        auto solver = std::make_unique<Solver>(std::make_shared<spdlog::sinks::ostream_sink_mt>(console));
        applyTestMIPSolver(*solver);
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(consoleLogLevel));
        solver->updateSetting("Output.File.LogLevel", static_cast<int>(fileLogLevel));
        // The rows of the console and the log file are compared within the same solve, which need not finish. The
        // iteration limit ends it, with hidden iterations with every MIP solver; with a time limit, a solve slowed
        // down by other tests could end before any iteration is hidden, which only happens within 2 s of a shown one.
        solver->updateSetting("Termination.IterationLimit", 15);
        solver->updateSetting("Termination.TimeLimit", 30.0);
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);

        std::remove(logFile.c_str());
        solver->setLogFile(logFile);

        if(!solver->setProblem("data/tls2.osil"))
        {
            std::cout << "  FAIL: Could not load tls2.osil." << std::endl;
            passed = false;
            return std::make_pair(VectorString(), VectorString());
        }

        solver->solveProblem();
        solver.reset();

        std::regex row(R"(^ +[0-9]+: )");

        auto getRows = [&](std::istream& stream)
        {
            VectorString rows;
            std::string line;

            while(std::getline(stream, line))
            {
                // On Windows, the lines written to the console stream end with a carriage return
                if(!line.empty() && line.back() == '\r')
                    line.pop_back();

                if(std::regex_search(line, row))
                    rows.push_back(line);
            }

            return rows;
        };

        std::istringstream consoleStream(console.str());
        std::ifstream fileStream(logFile);

        return std::make_pair(getRows(consoleStream), getRows(fileStream));
    };

    // Whether the rows of the output with the log level Info are all of the other output and the other has more rows
    auto showsHiddenRows = [](const VectorString& infoRows, const VectorString& debugRows)
    {
        if(infoRows.empty() || infoRows.size() >= debugRows.size())
            return false;

        size_t index = 0;

        for(const auto& debugRow : debugRows)
        {
            if(index < infoRows.size() && debugRow == infoRows[index])
                index++;
        }

        return index == infoRows.size();
    };

    auto [consoleRows, fileRows] = solve(E_LogLevel::Info, E_LogLevel::Debug);
    std::cout << "  Console Info and file Debug: " << consoleRows.size() << " and " << fileRows.size()
              << " iteration rows." << std::endl;

    if(!showsHiddenRows(consoleRows, fileRows))
    {
        std::cout << "  FAIL: The log file with the log level Debug should contain the iterations shown on the console "
                     "and those that are hidden."
                  << std::endl;
        passed = false;
    }

    std::tie(consoleRows, fileRows) = solve(E_LogLevel::Debug, E_LogLevel::Info);
    std::cout << "  Console Debug and file Info: " << consoleRows.size() << " and " << fileRows.size()
              << " iteration rows." << std::endl;

    if(!showsHiddenRows(fileRows, consoleRows))
    {
        std::cout << "  FAIL: The console with the log level Debug should contain the iterations in the log file and "
                     "those that are hidden."
                  << std::endl;
        passed = false;
    }

    std::remove(logFile.c_str());
    return passed;
}

// Perspective cuts for convex constraints whose variables a binary switches off: min t1 + t2 + b + 10y - 2z with
// x1^2 + x2^2 <= t1, exp(x1) - 1 <= t2, z + b - log(1 + x1 + x2) <= 1, x1 + x2 + y >= 2, and x1 <= 3b, x2 <= 3b,
// z <= 2b. All the variables of the logarithmic constraint are switched off, as in a big-M formulation of a process
// unit. The optimum is at b = 1 with 4*x1 + exp(x1) = 4, x2 = 2 - x1 and z = log(3). A perspective cut must be
// fulfilled where the constraint is, both where the binary is one and where it is zero and the switched variables are
// zero, and it must cut off more than the usual cut in a point with a fractional binary.
bool TestPerspectiveCuts()
{
    bool passed = true;

    auto createProblem = [](EnvironmentPtr env)
    {
        auto problem = std::make_shared<Problem>(env);

        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 3.0);
        auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 3.0);
        auto t1 = std::make_shared<Variable>("t1", E_VariableType::Real, 0.0, 100.0);
        auto t2 = std::make_shared<Variable>("t2", E_VariableType::Real, 0.0, 100.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 2.0);
        problem->add({ b, x1, x2, t1, t2, y, z });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, t1));
        objective->add(std::make_shared<LinearTerm>(1.0, t2));
        objective->add(std::make_shared<LinearTerm>(1.0, b));
        objective->add(std::make_shared<LinearTerm>(10.0, y));
        objective->add(std::make_shared<LinearTerm>(-2.0, z));
        problem->add(objective);

        LinearTerms squareTerms;
        squareTerms.add(std::make_shared<LinearTerm>(-1.0, t1));
        auto squares = std::make_shared<NonlinearConstraint>("squares", squareTerms,
            std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x1)),
                std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x2))),
            SHOT_DBL_MIN, 0.0);
        problem->add(squares);

        LinearTerms exponentialTerms;
        exponentialTerms.add(std::make_shared<LinearTerm>(-1.0, t2));
        auto exponential = std::make_shared<NonlinearConstraint>("exponential", exponentialTerms,
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x1)), SHOT_DBL_MIN, 1.0);
        problem->add(exponential);

        LinearTerms productionTerms;
        productionTerms.add(std::make_shared<LinearTerm>(1.0, z));
        productionTerms.add(std::make_shared<LinearTerm>(1.0, b));
        auto production = std::make_shared<NonlinearConstraint>("production", productionTerms,
            std::make_shared<ExpressionNegate>(std::make_shared<ExpressionLog>(
                std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(1.0),
                    std::make_shared<ExpressionVariable>(x1), std::make_shared<ExpressionVariable>(x2)))),
            SHOT_DBL_MIN, 1.0);
        problem->add(production);

        auto demand = std::make_shared<LinearConstraint>("demand", 2.0, SHOT_DBL_MAX);
        demand->add(std::make_shared<LinearTerm>(1.0, x1));
        demand->add(std::make_shared<LinearTerm>(1.0, x2));
        demand->add(std::make_shared<LinearTerm>(1.0, y));
        problem->add(demand);

        for(auto& x : { x1, x2 })
        {
            auto onOff = std::make_shared<LinearConstraint>("onOff_" + x->name, SHOT_DBL_MIN, 0.0);
            onOff->add(std::make_shared<LinearTerm>(1.0, x));
            onOff->add(std::make_shared<LinearTerm>(-3.0, b));
            problem->add(onOff);
        }

        auto onOffZ = std::make_shared<LinearConstraint>("onOff_z", SHOT_DBL_MIN, 0.0);
        onOffZ->add(std::make_shared<LinearTerm>(1.0, z));
        onOffZ->add(std::make_shared<LinearTerm>(-2.0, b));
        problem->add(onOffZ);

        problem->finalize();
        return (problem);
    };

    std::vector<std::pair<ES_MIPSolver, std::string>> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.emplace_back(ES_MIPSolver::Cplex, "CPLEX");
#endif
#ifdef HAS_GUROBI
    mipSolvers.emplace_back(ES_MIPSolver::Gurobi, "Gurobi");
#endif
#ifdef HAS_CBC
    mipSolvers.emplace_back(ES_MIPSolver::Cbc, "Cbc");
#endif
#ifdef HAS_HIGHS
    mipSolvers.emplace_back(ES_MIPSolver::Highs, "HiGHS");
#endif
#ifdef HAS_SCIP
    mipSolvers.emplace_back(ES_MIPSolver::SCIP, "SCIP");
#endif

    double x1Optimal = 0.5616215836900172;
    double optimum
        = x1Optimal * x1Optimal + (2.0 - x1Optimal) * (2.0 - x1Optimal) + std::exp(x1Optimal) - 2.0 * std::log(3.0);

    for(auto& [mipSolver, name] : mipSolvers)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Dual.HyperplaneCuts.UsePerspectiveCuts", true);
        solver->updateSetting("Termination.TimeLimit", 30.0);

        if(!solver->setProblem(createProblem(solver->getEnvironment())) || !solver->solveProblem())
        {
            std::cout << "  FAILED: the problem could not be solved with " << name << ".\n";
            passed = false;
            continue;
        }

        auto env = solver->getEnvironment();
        auto primalSolutions = solver->getPrimalSolutions();
        double dualBound = env->results->getCurrentDualBound();

        std::cout << "  " << name << ": objective "
                  << (primalSolutions.empty() ? SHOT_DBL_MAX : primalSolutions[0].objValue) << ", dual bound "
                  << dualBound << " (expected " << optimum << "), " << env->dualSolver->perspectiveSwitches.size()
                  << " constraints with perspective cuts.\n";

        if(primalSolutions.empty() || std::abs(primalSolutions[0].objValue - optimum) > 1e-3
            || std::abs(dualBound - optimum) > 5e-3)
        {
            std::cout << "  FAILED: the objective or dual bound with " << name << " is not the optimum.\n";
            passed = false;
        }

        // The exponential and logarithmic constraints are never given to the MIP solver, so they have cuts with every
        // MIP solver, and the logarithmic one has only switched variables
        bool isAllSwitchedConstraintFound = false;

        for(auto& [index, perspectiveSwitch] : env->dualSolver->perspectiveSwitches)
            isAllSwitchedConstraintFound = isAllSwitchedConstraintFound || perspectiveSwitch.areAllVariablesSwitched;

        if(env->dualSolver->perspectiveSwitches.size() < 2 || !isAllSwitchedConstraintFound)
        {
            std::cout << "  FAILED: no constraint with perspective cuts was found with " << name << ".\n";
            passed = false;
            continue;
        }

        auto problem = env->reformulatedProblem;
        int numberOfVariables = problem->properties.numberOfVariables;
        auto switches = env->dualSolver->perspectiveSwitches;

        for(auto& [constraintIndex, perspectiveSwitch] : switches)
        {
            auto constraint = problem->getConstraint(constraintIndex);
            auto numericConstraint = std::dynamic_pointer_cast<NumericConstraint>(constraint);
            int binaryIndex = perspectiveSwitch.binary->getIndex();

            for(double binaryValue : { 0.25, 0.5, 1.0 })
            {
                // A point with x = x0 + 1.5 * b in the switched variables, and the midpoints of the bounds otherwise
                VectorDouble point(numberOfVariables);

                for(auto& V : problem->allVariables)
                    point[V->getIndex()] = 0.5 * (V->lowerBound + std::min(V->upperBound, 100.0));

                point[binaryIndex] = binaryValue;

                for(size_t k = 0; k < perspectiveSwitch.variables.size(); k++)
                    point[perspectiveSwitch.variables[k]->getIndex()]
                        = perspectiveSwitch.offValues[k] + 1.5 * binaryValue;

                auto hyperplane = std::make_shared<ConstraintHyperplane>();
                hyperplane->source = E_HyperplaneSource::MIPOptimalRootsearch;
                hyperplane->sourceConstraint = numericConstraint;
                hyperplane->generatedPoint = point;

                auto terms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane);

                env->dualSolver->perspectiveSwitches.clear();
                auto usualTerms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane);
                env->dualSolver->perspectiveSwitches = switches;

                if(!terms || !usualTerms)
                {
                    std::cout << "  FAILED: no cut was created for " << constraint->name << " with " << name << ".\n";
                    passed = false;
                    continue;
                }

                auto cutValue = [](const std::pair<std::map<int, double>, double>& cut, const VectorDouble& x)
                {
                    double value = cut.second;

                    for(auto& [index, coefficient] : cut.first)
                        value += coefficient * x[index];

                    return (value);
                };

                // The perspective cut cuts off at least as much as the usual cut, and more for a fractional binary
                double perspectiveValue = cutValue(*terms, point);
                double usualValue = cutValue(*usualTerms, point);

                if(perspectiveValue < usualValue - 1e-9 || (binaryValue < 1.0 && perspectiveValue <= usualValue + 1e-6))
                {
                    std::cout << "  FAILED: the perspective cut of " << constraint->name << " in b = " << binaryValue
                              << " has the value " << perspectiveValue << ", and the usual cut " << usualValue
                              << ", with " << name << ".\n";
                    passed = false;
                }

                // The cut underestimates the constraint function where the binary is one. Where it is zero and the
                // switched variables are zero, it is fulfilled if the constraint is, and it is at most the constraint
                // function if not all the variables are switched off.
                for(int i = 0; i <= 10; i++)
                {
                    for(double onValue : { 0.0, 1.0 })
                    {
                        VectorDouble testPoint = point;
                        testPoint[binaryIndex] = perspectiveSwitch.isOffWhenOne ? 1.0 - onValue : onValue;

                        for(size_t k = 0; k < perspectiveSwitch.variables.size(); k++)
                        {
                            double onPointValue = perspectiveSwitch.onBounds[k].first
                                + (perspectiveSwitch.onBounds[k].second - perspectiveSwitch.onBounds[k].first)
                                    * ((i + 3 * k) % 11) / 10.0;

                            testPoint[perspectiveSwitch.variables[k]->getIndex()]
                                = onValue == 1.0 ? onPointValue : perspectiveSwitch.offValues[k];
                        }

                        for(size_t k = 0; k < perspectiveSwitch.linearVariables.size(); k++)
                        {
                            auto V = perspectiveSwitch.linearVariables[k];
                            testPoint[V->getIndex()] = onValue == 1.0
                                ? 0.5 * (V->lowerBound + std::min(V->upperBound, 100.0)) * (i % 3)
                                : perspectiveSwitch.linearOffValues[k];
                        }

                        double functionValue
                            = numericConstraint->calculateFunctionValue(testPoint) - numericConstraint->valueRHS;

                        if(onValue == 0.0 && perspectiveSwitch.areAllVariablesSwitched)
                            functionValue = std::max(functionValue, 0.0);

                        if(cutValue(*terms, testPoint) > functionValue + 1e-6)
                        {
                            std::cout << "  FAILED: the perspective cut of " << constraint->name
                                      << " is not valid in a point with b = " << testPoint[binaryIndex] << " with "
                                      << name << ".\n";
                            passed = false;
                        }
                    }
                }
            }
        }
    }

    return passed;
}

// Perspective cuts for a convex objective function whose variables a binary switches off: min exp(x1 + x2) - 4*x1
// - 3*x2 + 2b with x1^2 + x2^2 <= 4, x1 <= 3b and x2 <= 3b. The exponential is kept as the objective function, and
// its linear argument is an auxiliary variable that the binary switches off through its defining equality. The
// optimum is 6 - 4*log(4) at b = 1, x1 = log(4) and x2 = 0, while b = 0 gives 1. A cut of the objective function
// must underestimate it where the binary is one and where it is zero and the switched variables are zero, and it
// must cut off more than the usual cut in a point with a fractional binary.
bool TestPerspectiveObjectiveCuts()
{
    bool passed = true;

    auto createProblem = [](EnvironmentPtr env)
    {
        auto problem = std::make_shared<Problem>(env);

        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 3.0);
        auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 3.0);
        problem->add({ b, x1, x2 });

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(-4.0, x1));
        objective->add(std::make_shared<LinearTerm>(-3.0, x2));
        objective->add(std::make_shared<LinearTerm>(2.0, b));
        objective->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionVariable>(x1), std::make_shared<ExpressionVariable>(x2))));
        problem->add(objective);

        auto squares = std::make_shared<NonlinearConstraint>("squares", LinearTerms(),
            std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x1)),
                std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x2))),
            SHOT_DBL_MIN, 4.0);
        problem->add(squares);

        for(auto& x : { x1, x2 })
        {
            auto onOff = std::make_shared<LinearConstraint>("onOff_" + x->name, SHOT_DBL_MIN, 0.0);
            onOff->add(std::make_shared<LinearTerm>(1.0, x));
            onOff->add(std::make_shared<LinearTerm>(-3.0, b));
            problem->add(onOff);
        }

        problem->finalize();
        return (problem);
    };

    std::vector<std::pair<ES_MIPSolver, std::string>> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.emplace_back(ES_MIPSolver::Cplex, "CPLEX");
#endif
#ifdef HAS_GUROBI
    mipSolvers.emplace_back(ES_MIPSolver::Gurobi, "Gurobi");
#endif
#ifdef HAS_CBC
    mipSolvers.emplace_back(ES_MIPSolver::Cbc, "Cbc");
#endif
#ifdef HAS_HIGHS
    mipSolvers.emplace_back(ES_MIPSolver::Highs, "HiGHS");
#endif
#ifdef HAS_SCIP
    mipSolvers.emplace_back(ES_MIPSolver::SCIP, "SCIP");
#endif

    double optimum = 6.0 - 4.0 * std::log(4.0);

    for(auto& [mipSolver, name] : mipSolvers)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Dual.HyperplaneCuts.UsePerspectiveCuts", true);
        solver->updateSetting("Termination.TimeLimit", 30.0);

        if(!solver->setProblem(createProblem(solver->getEnvironment())) || !solver->solveProblem())
        {
            std::cout << "  FAILED: the problem could not be solved with " << name << ".\n";
            passed = false;
            continue;
        }

        auto env = solver->getEnvironment();
        auto primalSolutions = solver->getPrimalSolutions();
        double dualBound = env->results->getCurrentDualBound();

        std::cout << "  " << name << ": objective "
                  << (primalSolutions.empty() ? SHOT_DBL_MAX : primalSolutions[0].objValue) << ", dual bound "
                  << dualBound << " (expected " << optimum << ").\n";

        if(primalSolutions.empty() || std::abs(primalSolutions[0].objValue - optimum) > 1e-3
            || std::abs(dualBound - optimum) > 5e-3)
        {
            std::cout << "  FAILED: the objective or dual bound with " << name << " is not the optimum.\n";
            passed = false;
        }

        auto switches = env->dualSolver->perspectiveSwitches;
        auto objectiveSwitch = switches.find(-1);

        if(objectiveSwitch == switches.end())
        {
            std::cout << "  FAILED: the objective function has no perspective cuts with " << name << ".\n";
            passed = false;
            continue;
        }

        auto problem = env->reformulatedProblem;
        auto objective = problem->objectiveFunction;
        int numberOfVariables = problem->properties.numberOfVariables;
        const auto& perspectiveSwitch = objectiveSwitch->second;
        int binaryIndex = perspectiveSwitch.binary->getIndex();

        // The cut is L(x) - mu <= 0 for the objective variable mu, which is not a variable of the reformulated
        // problem, so the cut is checked as the underestimator L(x) of the objective function
        auto underestimatorValue = [&](const std::pair<std::map<int, double>, double>& cut, const VectorDouble& x)
        {
            double value = cut.second;

            for(auto& [index, coefficient] : cut.first)
            {
                if(index < numberOfVariables)
                    value += coefficient * x[index];
            }

            return (value);
        };

        for(double binaryValue : { 0.25, 0.5, 1.0 })
        {
            VectorDouble point(numberOfVariables);

            for(auto& V : problem->allVariables)
                point[V->getIndex()] = 0.5 * (V->lowerBound + V->upperBound);

            point[binaryIndex] = binaryValue;

            for(size_t k = 0; k < perspectiveSwitch.variables.size(); k++)
                point[perspectiveSwitch.variables[k]->getIndex()] = perspectiveSwitch.offValues[k] + 1.2 * binaryValue;

            auto hyperplane = std::make_shared<ObjectiveHyperplane>();
            hyperplane->source = E_HyperplaneSource::ObjectiveCuttingPlane;
            hyperplane->generatedPoint = point;
            hyperplane->objectiveFunctionValue = objective->calculateValue(point);

            auto terms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane);

            env->dualSolver->perspectiveSwitches.clear();
            auto usualTerms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane);
            env->dualSolver->perspectiveSwitches = switches;

            if(!terms || !usualTerms)
            {
                std::cout << "  FAILED: no objective cut was created with " << name << ".\n";
                passed = false;
                continue;
            }

            double perspectiveValue = underestimatorValue(*terms, point);
            double usualValue = underestimatorValue(*usualTerms, point);

            if(perspectiveValue < usualValue - 1e-9 || (binaryValue < 1.0 && perspectiveValue <= usualValue + 1e-6))
            {
                std::cout << "  FAILED: the perspective cut of the objective function in b = " << binaryValue
                          << " has the value " << perspectiveValue << ", and the usual cut " << usualValue << ", with "
                          << name << ".\n";
                passed = false;
            }

            for(int i = 0; i <= 10; i++)
            {
                for(double onValue : { 0.0, 1.0 })
                {
                    VectorDouble testPoint = point;
                    testPoint[binaryIndex] = perspectiveSwitch.isOffWhenOne ? 1.0 - onValue : onValue;

                    for(size_t k = 0; k < perspectiveSwitch.variables.size(); k++)
                    {
                        double onPointValue = perspectiveSwitch.onBounds[k].first
                            + (perspectiveSwitch.onBounds[k].second - perspectiveSwitch.onBounds[k].first)
                                * ((i + 3 * k) % 11) / 10.0;

                        testPoint[perspectiveSwitch.variables[k]->getIndex()]
                            = onValue == 1.0 ? onPointValue : perspectiveSwitch.offValues[k];
                    }

                    if(underestimatorValue(*terms, testPoint) > objective->calculateValue(testPoint) + 1e-6)
                    {
                        std::cout << "  FAILED: the perspective cut of the objective function is not valid in a point "
                                     "with b = "
                                  << testPoint[binaryIndex] << " with " << name << ".\n";
                        passed = false;
                    }
                }
            }
        }
    }

    return passed;
}

bool TestBoundHistory()
{
    bool passed = true;

    auto expect = [&passed](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  FAILED: " << message << std::endl;
            passed = false;
        }
    };

    auto isClose = [](double first, double second) { return (std::abs(first - second) <= 1e-12); };
    double notSet = std::numeric_limits<double>::quiet_NaN();
    double infinite = std::numeric_limits<double>::infinity();

    // The gap function is symmetric, so it is the same for minimization and maximization problems
    expect(BoundHistory::getGapFunctionValue(10.0, 10.0) == 0.0, "equal bounds do not give the gap 0");
    expect(BoundHistory::getGapFunctionValue(0.0, 0.0) == 0.0, "bounds that are both 0 do not give the gap 0");
    expect(isClose(BoundHistory::getGapFunctionValue(10.0, 5.0), 0.5), "the gap of 10 and 5 is not 0.5");
    expect(isClose(BoundHistory::getGapFunctionValue(5.0, 10.0), 0.5), "the gap of 5 and 10 is not 0.5");
    expect(isClose(BoundHistory::getGapFunctionValue(-10.0, -5.0), 0.5), "the gap of -10 and -5 is not 0.5");
    expect(BoundHistory::getGapFunctionValue(5.0, -5.0) == 1.0, "bounds of different signs do not give the gap 1");
    expect(BoundHistory::getGapFunctionValue(5.0, 0.0) == 1.0, "a bound 0 and a bound 5 do not give the gap 1");
    expect(BoundHistory::getGapFunctionValue(SHOT_DBL_MAX, 5.0) == 1.0, "SHOT_DBL_MAX does not give the gap 1");
    expect(BoundHistory::getGapFunctionValue(5.0, SHOT_DBL_MIN) == 1.0, "SHOT_DBL_MIN does not give the gap 1");
    expect(BoundHistory::getGapFunctionValue(infinite, 5.0) == 1.0, "an infinite bound does not give the gap 1");
    expect(BoundHistory::getGapFunctionValue(notSet, 5.0) == 1.0, "a bound that is not set does not give the gap 1");

    BoundHistory history;
    expect(history.getPrimalDualIntegral(2.0) == 2.0, "the gap is not 1 before any bounds are recorded");

    // Gap 1 on [0, 2], 0.5 on [2, 4] and 0 from 4
    history.record(1.0, notSet, SHOT_DBL_MIN, SHOT_DBL_MIN, 0);
    history.record(2.0, 10.0, 5.0, 5.0, 1);
    expect(isClose(history.getPrimalDualIntegral(3.0), 2.5), "the integral after the last bounds is wrong");
    history.record(4.0, 10.0, 10.0, 10.0, 2);
    expect(isClose(history.getPrimalDualIntegral(5.0), 3.0), "the integral of a known sequence of bounds is wrong");
    expect(history.getCurrentGap() == 0.0, "the gap of the last bounds is not 0");

    history.record(4.5, 10.0, 10.0, 10.0, 3);
    expect(history.getEvents().size() == 3, "bounds that have not changed are recorded");

    BoundHistory missingBounds;
    missingBounds.record(1.0, notSet, notSet, notSet, 0);
    missingBounds.record(2.0, SHOT_DBL_MAX, SHOT_DBL_MIN, SHOT_DBL_MIN, 0);
    expect(missingBounds.getEvents().size() == 1, "missing bounds of different values are recorded as changes");

    // A time before the last one is moved to it
    history.record(3.0, 10.0, 10.0, 9.0, 3);
    expect(history.getEvents().size() == 4 && history.getEvents().back().time == 4.0,
        "a time before the last one is not moved to it");
    expect(isClose(history.getPrimalDualIntegral(5.0), 3.0), "a time before the last one changes the integral");

    history.finish(6.0);
    expect(history.isFinished() && history.getEndTime() == 6.0, "the end time is not kept");

    history.record(7.0, 10.0, 8.0, 8.0, 4);
    expect(!history.isFinished(), "bounds recorded after the end do not continue the history");
    expect(isClose(history.getPrimalDualIntegral(8.0), 3.2), "the integral after continuing the history is wrong");

    history.clear();
    expect(history.getEvents().empty() && !history.isFinished() && history.getPrimalDualIntegral(2.0) == 2.0,
        "clearing does not forget the bounds");

    // The source of a primal solution is only kept where the primal bound changes
    BoundHistory sources;
    sources.record(1.0, notSet, 5.0, 5.0, 0, E_PrimalSolutionSource::NLPFixedIntegers);
    sources.record(2.0, 10.0, 5.0, 5.0, 1, E_PrimalSolutionSource::MIPSolutionPool);
    sources.record(3.0, 10.0, 6.0, 6.0, 2, E_PrimalSolutionSource::NLPFixedIntegers);
    sources.record(4.0, 9.0, 6.0, 6.0, 3, E_PrimalSolutionSource::NLPFixedIntegers);
    sources.record(5.0, 8.0, 7.0, 7.0, 4);

    auto& sourceEvents = sources.getEvents();
    expect(sourceEvents.size() == 5, "the history with sources does not have five changes");

    if(sourceEvents.size() == 5)
    {
        expect(!sourceEvents[0].primalSource.has_value(), "a missing primal bound has a source");
        expect(sourceEvents[1].primalSource == E_PrimalSolutionSource::MIPSolutionPool,
            "the source of the first primal bound is not kept");
        expect(!sourceEvents[2].primalSource.has_value(), "a change of only the dual bound has a primal source");
        expect(sourceEvents[3].primalSource == E_PrimalSolutionSource::NLPFixedIntegers,
            "the source of a better primal bound is not kept");
        expect(!sourceEvents[4].primalSource.has_value(), "a primal bound without a source has one");
    }

    expect(BoundHistory::getPrimalSourceName(E_PrimalSolutionSource::NLPFixedIntegers) == "NLPFixedIntegers"
            && BoundHistory::getPrimalSourceName(E_PrimalSolutionSource::ExternalPrimalSolution)
                == "ExternalPrimalSolution",
        "the names of the sources of primal solutions are not those of the enumeration");

    // The gaps to the references are those of the gap function, and 0 for a bound that passes its reference
    expect(BoundHistory::getPrimalReferenceGap(9.0, 10.0, true) == 0.0
            && isClose(BoundHistory::getPrimalReferenceGap(12.5, 10.0, true), 0.2)
            && isClose(BoundHistory::getPrimalReferenceGap(9.0, 10.0, false), 0.1)
            && BoundHistory::getPrimalReferenceGap(11.0, 10.0, false) == 0.0
            && BoundHistory::getPrimalReferenceGap(SHOT_DBL_MAX, 10.0, true) == 1.0
            && BoundHistory::getPrimalReferenceGap(notSet, 10.0, true) == 1.0,
        "the gaps of primal bounds to their reference are wrong");
    expect(BoundHistory::getDualReferenceGap(11.0, 10.0, true) == 0.0
            && isClose(BoundHistory::getDualReferenceGap(5.0, 10.0, true), 0.5)
            && isClose(BoundHistory::getDualReferenceGap(12.5, 10.0, false), 0.2)
            && BoundHistory::getDualReferenceGap(9.0, 10.0, false) == 0.0
            && BoundHistory::getDualReferenceGap(SHOT_DBL_MIN, 10.0, true) == 1.0
            && BoundHistory::getDualReferenceGap(SHOT_DBL_MAX, 10.0, false) == 1.0,
        "the gaps of dual bounds to their reference are wrong");

    // Without references there are no reference integrals
    BoundHistory references;
    references.record(1.0, notSet, SHOT_DBL_MIN, SHOT_DBL_MIN, 0);
    references.record(2.0, 20.0, 5.0, 5.0, 1);
    references.record(4.0, 12.5, 10.0, 10.0, 2);
    expect(!references.getPrimalIntegral(5.0) && !references.getDualIntegral(5.0)
            && !references.getCurrentPrimalReferenceGap() && !references.getCurrentDualReferenceGap(),
        "a history without references has reference integrals");

    // References set after the bounds are recorded give the integrals over the bounds so far. The primal gap is 1 on
    // [0, 2], 0.5 on [2, 4] and 0.2 from 4, and the dual gap 1 on [0, 2], 0.5 on [2, 4] and 0 from 4
    references.setReferences(10.0, 10.0, true);
    expect(references.getPrimalIntegral(5.0) && isClose(*references.getPrimalIntegral(5.0), 3.2),
        "the primal integral of the bounds recorded before the reference is wrong");
    expect(references.getDualIntegral(5.0) && isClose(*references.getDualIntegral(5.0), 3.0),
        "the dual integral of the bounds recorded before the reference is wrong");
    expect(isClose(references.getPrimalDualIntegral(5.0), 3.7), "the references change the primal-dual integral");
    expect(!references.hasPrimalBoundPassedPrimalReference() && !references.hasDualBoundPassedDualReference()
            && !references.hasDualBoundPassedPrimalReference(),
        "bounds that do not pass the references are found to pass them");

    // A primal bound better than its reference has the gap 0 and shows that the reference was not optimal
    references.record(6.0, 9.0, 10.0, 10.0, 3);
    expect(isClose(*references.getPrimalIntegral(7.0), 3.4) && references.getCurrentPrimalReferenceGap() == 0.0,
        "the primal integral after passing the reference is wrong");
    expect(references.hasPrimalBoundPassedPrimalReference() && !references.hasDualBoundPassedPrimalReference(),
        "a primal bound that passes its reference is not found");

    // A dual bound past the reference of the primal bound is not valid, and past its own reference has the gap 0
    references.record(8.0, 9.0, 11.0, 11.0, 4);
    expect(references.hasDualBoundPassedPrimalReference() && references.hasDualBoundPassedDualReference()
            && isClose(*references.getDualIntegral(9.0), 3.0),
        "a dual bound past the references is not found");

    // Setting the same references again gives the same integrals, as summed when the bounds were recorded
    double primalIntegral = *references.getPrimalIntegral(9.0);
    double dualIntegral = *references.getDualIntegral(9.0);
    references.setReferences(10.0, 10.0, true);
    expect(isClose(*references.getPrimalIntegral(9.0), primalIntegral)
            && isClose(*references.getDualIntegral(9.0), dualIntegral)
            && references.hasDualBoundPassedPrimalReference(),
        "the integrals computed again with the references differ from those summed when recording");

    // Only the reference that is given has an integral
    references.setReferences(std::nullopt, 10.0, true);
    expect(!references.getPrimalIntegral(9.0) && references.getDualIntegral(9.0)
            && !references.hasDualBoundPassedPrimalReference(),
        "a history with only a dual reference has a primal integral");

    // A bound within the tolerance of its reference does not pass it
    BoundHistory tolerance;
    tolerance.setReferences(10.0, 10.0, true);
    tolerance.record(1.0, 10.0 - 1e-9, 10.0 + 1e-9, 10.0 + 1e-9, 1);
    expect(!tolerance.hasPrimalBoundPassedPrimalReference() && !tolerance.hasDualBoundPassedDualReference()
            && !tolerance.hasDualBoundPassedPrimalReference(),
        "bounds within the tolerance of the references are found to pass them");

    // For a maximization problem, a better primal bound is larger and a dual bound past the reference smaller
    BoundHistory maximization;
    maximization.setReferences(10.0, 10.0, false);
    maximization.record(1.0, 8.0, 12.5, 12.5, 1);
    maximization.record(2.0, 11.0, 9.0, 9.0, 2);
    expect(isClose(*maximization.getPrimalIntegral(3.0), 1.0 + 0.2) && isClose(*maximization.getDualIntegral(3.0), 1.2)
            && maximization.hasPrimalBoundPassedPrimalReference() && maximization.hasDualBoundPassedPrimalReference(),
        "the reference integrals of a maximization problem are wrong");

    references.clear();
    expect(!references.getPrimalReference() && !references.getDualReference() && !references.getPrimalIntegral(1.0),
        "clearing does not forget the references");

    return passed;
}

bool TestPrimalDualIntegral()
{
    bool passed = true;

    auto expect = [&passed](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  FAILED: " << message << std::endl;
            passed = false;
        }
    };

    // A bound that has not been set (NaN) and one that is SHOT_DBL_MAX or SHOT_DBL_MIN are all missing
    auto isMissing = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };
    auto isSame = [&isMissing](double first, double second)
    { return (first == second || (isMissing(first) && isMissing(second))); };

    // The history ends at termination, its times do not decrease and it ends with the reported bounds
    auto checkHistory = [&](const EnvironmentPtr& env, const std::string& name)
    {
        auto& history = env->results->boundHistory;
        auto& events = history.getEvents();
        double endTime = history.getEndTime();
        double integral = env->results->getPrimalDualIntegral();

        expect(history.isFinished(), "the history has not ended when " + name + " is solved");
        expect(!events.empty(), "no bounds are recorded for " + name);
        expect(integral >= 0.0 && integral <= endTime + 1e-9,
            fmt::format("the integral {} of {} is not in [0, {}]", integral, name, endTime));

        for(size_t i = 1; i < events.size(); i++)
            expect(events[i].time >= events[i - 1].time, "the times of the bounds of " + name + " decrease");

        // Every primal bound comes from a solution, so each change of it has the source of the solution
        for(size_t i = 0; i < events.size(); i++)
        {
            double previousPrimal = i == 0 ? std::numeric_limits<double>::quiet_NaN() : events[i - 1].primalBound;
            bool primalChanged = !isSame(events[i].primalBound, previousPrimal);

            expect(events[i].primalSource.has_value() == primalChanged,
                fmt::format(
                    "the change {} of the bounds of {} {} a primal source", i, name, primalChanged ? "lacks" : "has"));
        }

        if(!events.empty())
        {
            expect(events.back().time <= endTime, "bounds of " + name + " are recorded after the end time");
            expect(isSame(events.back().primalBound, env->results->currentPrimalBound)
                    && isSame(events.back().globalDualBound, env->results->globalDualBound)
                    && isSame(events.back().currentDualBound, env->results->currentDualBound),
                "the last recorded bounds of " + name + " are not the reported ones");
        }
    };

    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    auto env = solver->getEnvironment();

    if(!solver->setProblem("data/tls2.osil") || !solver->solveProblem())
    {
        std::cout << "  FAILED: could not solve tls2.osil." << std::endl;
        return (false);
    }

    checkHistory(env, "tls2");

    expect(env->results->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal, "tls2 is not solved");
    expect(env->results->getAveragePrimalDualGap() < 1.0 && env->results->getAveragePrimalDualGap() > 0.0,
        fmt::format(
            "the average gap {} of a solved problem is not in (0, 1)", env->results->getAveragePrimalDualGap()));

    expect(solver->getPrimalDualIntegral() == env->results->getPrimalDualIntegral()
            && solver->getAveragePrimalDualGap() == env->results->getAveragePrimalDualGap()
            && solver->getPrimalDualIntegralTime() == env->results->getPrimalDualIntegralTime()
            && solver->getPrimalDualIntegralTime() == env->results->boundHistory.getEndTime()
            && solver->getBoundHistory().size() == env->results->boundHistory.getEvents().size(),
        "the getters of the solver do not give the integral, its time and the bound history of the results");

    std::string osrl = solver->getResultsOSrL();
    expect(osrl.find("\"PrimalDualIntegral\"") != std::string::npos
            && osrl.find("\"AveragePrimalDualGap\"") != std::string::npos,
        "the primal-dual integral is not in the OSrL");

    // A new problem starts a new history, with the time of the new solution
    if(!solver->setProblem("data/tls2.osil"))
    {
        std::cout << "  FAILED: could not set tls2.osil again." << std::endl;
        return (false);
    }

    expect(!env->results->boundHistory.isFinished(), "setting a new problem does not start a new history");

    for(auto& event : env->results->boundHistory.getEvents())
    {
        expect(event.time <= env->timing->getElapsedTime("Total") + 1e-9,
            "the history of a new problem has bounds from the earlier solution time");
    }

    // The problem is solved again from the start, with the history of the new solution
    expect(solver->solveProblem(), "tls2.osil cannot be solved again");
    checkHistory(env, "tls2 solved again");
    expect(env->results->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal, "tls2 is not solved again");

    // Without a primal solution the gap is 1 throughout, so the integral is the solution time
    auto infeasibleSolver = createTestSolver();
    auto infeasibleEnv = infeasibleSolver->getEnvironment();

    auto problem = std::make_shared<Problem>(infeasibleEnv);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, b });

    // x >= 1 together with x + b <= -1 has no feasible point
    auto c1 = std::make_shared<LinearConstraint>("c1", 1.0, SHOT_DBL_MAX);
    c1->add(std::make_shared<LinearTerm>(1.0, x));
    auto c2 = std::make_shared<LinearConstraint>("c2", SHOT_DBL_MIN, -1.0);
    c2->add(std::make_shared<LinearTerm>(1.0, x));
    c2->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(c1);
    problem->add(c2);

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(objective);
    problem->finalize();

    if(!infeasibleSolver->setProblem(problem))
    {
        std::cout << "  FAILED: could not set the infeasible problem." << std::endl;
        return (false);
    }

    infeasibleSolver->solveProblem();
    checkHistory(infeasibleEnv, "the infeasible problem");

    double endTime = infeasibleEnv->results->boundHistory.getEndTime();
    expect(std::abs(infeasibleEnv->results->getPrimalDualIntegral() - endTime) <= 1e-9 * std::max(1.0, endTime),
        fmt::format("the integral {} of an infeasible problem is not the solution time {}",
            infeasibleEnv->results->getPrimalDualIntegral(), endTime));
    // The integral is a sum over the intervals between the bounds, so it can differ from the time by rounding
    expect(std::abs(infeasibleEnv->results->getAveragePrimalDualGap() - 1.0) <= 1e-9,
        "the average gap of an infeasible problem is not 1");

    return passed;
}

// The primal and dual integrals against references of the bounds, in the report, the OSrL, bounds.csv and the API
bool TestReferenceIntegrals()
{
    bool passed = true;

    auto expect = [&passed](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  FAILED: " << message << std::endl;
            passed = false;
        }
    };

    auto solve = [](const std::optional<double>& primalReference,
                     const std::optional<double>& dualReference) -> std::shared_ptr<Solver>
    {
        auto solver = createTestSolver();
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);

        if(!solver->setProblem("data/tls2.osil"))
            return (nullptr);

        // The references are read when the problem is solved, so they can be set after the problem
        if(primalReference)
            solver->updateSetting("Output.BoundHistory.ReferencePrimalBound", *primalReference);

        if(dualReference)
            solver->updateSetting("Output.BoundHistory.ReferenceDualBound", *dualReference);

        if(!solver->solveProblem())
            return (nullptr);

        return (solver);
    };

    // The last row of bounds.csv, split at the commas
    auto getLastCSVRow = [](const std::shared_ptr<Solver>& solver)
    {
        auto csv = solver->getEnvironment()->results->getBoundHistoryCSV();
        auto lines = Utilities::splitStringByCharacter(csv, '\n');
        std::vector<std::string> columns;

        if(lines.empty())
            return (columns);

        std::stringstream row(lines.back().empty() && lines.size() > 1 ? lines[lines.size() - 2] : lines.back());

        for(std::string column; std::getline(row, column, ',');)
            columns.push_back(column);

        // A last empty column is not returned by getline
        while(columns.size() < 12)
            columns.emplace_back();

        return (columns);
    };

    auto unreferenced = solve(std::nullopt, std::nullopt);

    if(!unreferenced)
    {
        std::cout << "  FAILED: could not solve tls2.osil." << std::endl;
        return (false);
    }

    double optimum = unreferenced->getPrimalBound();
    auto unreferencedRow = getLastCSVRow(unreferenced);

    expect(!unreferenced->getPrimalIntegral() && !unreferenced->getAveragePrimalGap()
            && !unreferenced->getDualIntegral() && !unreferenced->getAverageDualGap(),
        "a problem solved without references has reference integrals");
    expect(unreferenced->getResultsOSrL().find("\"PrimalIntegral\"") == std::string::npos,
        "the OSrL has a primal integral without a reference");
    expect(unreferencedRow.size() == 12 && unreferencedRow[8].empty() && unreferencedRow[11].empty(),
        "the reference columns of bounds.csv are not empty without a reference");

    // With the optimum as both references, the reference gaps are at most the primal-dual gap
    auto optimal = solve(optimum, optimum);

    if(!optimal)
    {
        std::cout << "  FAILED: could not solve tls2.osil with the references." << std::endl;
        return (false);
    }

    auto env = optimal->getEnvironment();
    double integral = optimal->getPrimalDualIntegral();
    auto primalIntegral = optimal->getPrimalIntegral();
    auto dualIntegral = optimal->getDualIntegral();

    expect(primalIntegral && dualIntegral, "the reference integrals are missing with references");

    if(primalIntegral && dualIntegral)
    {
        expect(*primalIntegral > 0.0 && *primalIntegral <= integral + 1e-9,
            fmt::format("the primal integral {} is not in (0, {}]", *primalIntegral, integral));
        expect(*dualIntegral > 0.0 && *dualIntegral <= integral + 1e-9,
            fmt::format("the dual integral {} is not in (0, {}]", *dualIntegral, integral));
        expect(optimal->getAveragePrimalGap() && *optimal->getAveragePrimalGap() >= 0.0
                && *optimal->getAveragePrimalGap() <= 1.0 && optimal->getAverageDualGap()
                && *optimal->getAverageDualGap() >= 0.0 && *optimal->getAverageDualGap() <= 1.0,
            "the average reference gaps are not in [0, 1]");

        auto row = getLastCSVRow(optimal);
        expect(row.size() == 12 && !row[9].empty() && !row[11].empty()
                && std::abs(std::stod(row[9]) - *primalIntegral) <= 1e-9 * std::max(1.0, *primalIntegral)
                && std::abs(std::stod(row[11]) - *dualIntegral) <= 1e-9 * std::max(1.0, *dualIntegral),
            "the last row of bounds.csv does not have the reference integrals");
    }

    expect(env->results->isDualBoundIntegralReliable()
            && !env->results->boundHistory.hasPrimalBoundPassedPrimalReference()
            && !env->results->boundHistory.hasDualBoundPassedDualReference(),
        "the optimum as the reference is found to be passed");

    std::string osrl = optimal->getResultsOSrL();
    expect(osrl.find("\"PrimalIntegral\"") != std::string::npos && osrl.find("\"AverageDualGap\"") != std::string::npos,
        "the reference integrals are not in the OSrL");

    // A primal reference worse than the optimum is passed, and its gap is 0 at the end
    auto worse = solve(optimum + 1.0, std::nullopt);
    expect(worse && worse->getPrimalIntegral() && !worse->getDualIntegral()
            && worse->getEnvironment()->results->boundHistory.hasPrimalBoundPassedPrimalReference()
            && worse->getEnvironment()->results->boundHistory.getCurrentPrimalReferenceGap() == 0.0,
        "a primal reference worse than the optimum is not passed");

    // A primal reference better than the optimum is passed by the valid dual bound, which then looks invalid
    auto better = solve(optimum - 1.0, std::nullopt);
    expect(better && better->getEnvironment()->results->boundHistory.hasDualBoundPassedPrimalReference()
            && !better->getEnvironment()->results->isDualBoundIntegralReliable(),
        "a dual bound past the primal reference does not make the integrals unreliable");

    return passed;
}

// A solver that sets a problem and solves it twice, and then sets another problem twice, writes four runs to the run
// record in the debug directory, each with its state. The second problem is not solved, since solving another problem
// with a solver that has solved one does not terminate.
bool TestRunRecordOfSeveralRuns()
{
    bool passed = true;

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_run_record_");
    auto recordFile = debugDirectory + "/summary.json";

    auto [solver, env] = MakeEx1223bSolver(false,
        [&](SHOT::Solver& S)
        {
            S.updateSetting("Output.Debug.Enable", true);
            S.updateSetting("Output.Debug.Path", debugDirectory);
        });

    auto readRuns = [&]()
    {
        std::ifstream file(recordFile);
        auto record = nlohmann::json::parse(file, nullptr, false);

        if(record.is_discarded() || record.value("schema_version", 0) != 1 || !record.contains("runs"))
        {
            std::cout << "  FAILED: " << recordFile << " is not a run record.\n";
            passed = false;
            return (nlohmann::json::array());
        }

        return (record["runs"]);
    };

    auto check = [&](const std::string& description, size_t numberOfRuns, const std::string& lastState)
    {
        auto runs = readRuns();

        std::cout << "  " << description << ": " << runs.size() << " runs";

        if(!runs.empty())
        {
            std::cout << ", the last " << runs.back().value("state", "") << " in phase "
                      << runs.back().value("phase", "");
        }

        std::cout << '\n';

        if(runs.size() != numberOfRuns || runs.back().value("state", "") != lastState
            || runs.back().value("number", 0) != static_cast<int>(numberOfRuns))
        {
            std::cout << "  FAILED: expected " << numberOfRuns << " runs, the last " << lastState << ".\n";
            passed = false;
        }
    };

    check("After setting the problem", 1, "running");

    solver->solveProblem();
    check("After solving", 1, "finished");

    solver->solveProblem();
    check("After solving again", 2, "finished");

    solver->setProblem(MakeEx1223bProblem(env));
    check("After setting another problem", 3, "running");

    solver->setProblem(MakeEx1223bProblem(env));
    check("After setting it again", 4, "running");

    auto runs = readRuns();

    if(runs.size() == 4 && runs[2].value("state", "") != "superseded")
    {
        std::cout << "  FAILED: the run replaced by setting the problem again is not superseded.\n";
        passed = false;
    }

    if(runs.size() == 4
        && (runs[0]["termination"].is_null() || runs[0]["problem"]["original"].is_null()
            || runs[0]["solvers"]["mip"].is_null()))
    {
        std::cout << "  FAILED: a finished run lacks its termination, problem or MIP solver.\n";
        passed = false;
    }

    // A solved run has its bounds and the primal-dual integral up to its end. A run that has only set the problem has
    // the integral so far, and no primal bound yet, also when an earlier problem of the solver had one.
    if(runs.size() == 4)
    {
        auto& bounds = runs[0]["bounds"];
        double integral = bounds.value("primal_dual_integral", -1.0);
        double integralTime = bounds.value("integral_time", -1.0);
        double averageGap = bounds.value("average_primal_dual_gap", -1.0);

        if(!bounds["primal"].is_number() || !bounds["global_dual"].is_number() || integral < 0.0
            || integral > integralTime + 1e-9 || averageGap < 0.0 || averageGap > 1.0
            || bounds["first_primal_time"].is_null() || bounds.value("changes", 0) == 0
            || !bounds.value("integral_is_reliable", false) || bounds["primal_changes_by_source"].empty())
        {
            std::cout << "  FAILED: the bounds of a solved run are not complete: " << bounds.dump() << '\n';
            passed = false;
        }

        auto& setBounds = runs[3]["bounds"];

        if(!setBounds["primal"].is_null() || !setBounds["first_primal_time"].is_null()
            || !setBounds["primal_changes_by_source"].empty()
            || setBounds.value("primal_dual_integral", -1.0) > setBounds.value("integral_time", -1.0) + 1e-9
            || setBounds.value("primal_dual_integral", -1.0) < 0.0)
        {
            std::cout << "  FAILED: the bounds of a run that has only set the problem are wrong: " << setBounds.dump()
                      << '\n';
            passed = false;
        }
    }

    if(fs::filesystem::exists(recordFile + ".tmp"))
    {
        std::cout << "  FAILED: the temporary file of the run record was left.\n";
        passed = false;
    }

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

bool TestBoundHistoryFile()
{
    bool passed = true;

    auto expect = [&passed](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  FAILED: " << message << std::endl;
            passed = false;
        }
    };

    std::string fileName = "bound_history_test.csv";
    std::remove(fileName.c_str());

    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.BoundHistory.Path", fileName);
    auto env = solver->getEnvironment();

    if(!solver->setProblem("data/tls2.osil") || !solver->solveProblem())
    {
        std::cout << "  FAILED: could not solve tls2.osil." << std::endl;
        return (false);
    }

    std::ifstream file(fileName);
    VectorString lines;
    std::string line;

    while(std::getline(file, line))
        lines.push_back(line);

    if(lines.empty())
    {
        std::cout << "  FAILED: the bound history was not written to " << fileName << "." << std::endl;
        return (false);
    }

    expect(lines[0]
            == "time,primalBound,globalDualBound,currentDualBound,iteration,gap,integral,primalSource,primalGap,"
               "primalIntegral,dualGap,dualIntegral",
        "the header of the bound history is " + lines[0]);

    // A row for each change of the bounds and one at the end time
    expect(lines.size() == env->results->boundHistory.getEvents().size() + 2,
        fmt::format("the bound history has {} rows for {} changes", lines.size() - 1,
            env->results->boundHistory.getEvents().size()));

    double previousTime = 0.0;
    VectorString lastFields;
    auto& events = env->results->boundHistory.getEvents();

    for(size_t i = 1; i < lines.size(); i++)
    {
        // The last fields, the gaps to the references and their integrals, are empty without references, which
        // getline does not give as fields
        if(std::count(lines[i].begin(), lines[i].end(), ',') != 11 || lines[i].substr(lines[i].size() - 4) != ",,,,")
        {
            expect(false, "the row " + lines[i] + " does not have 12 fields with the last four empty");
            continue;
        }

        VectorString fields;
        std::stringstream stream(lines[i]);
        std::string field;

        while(std::getline(stream, field, ','))
            fields.push_back(field);

        std::string source = fields.size() > 7 ? fields[7] : "";
        std::string expectedSource = i <= events.size() && events[i - 1].primalSource
            ? BoundHistory::getPrimalSourceName(*events[i - 1].primalSource)
            : "";
        expect(source == expectedSource,
            fmt::format("the source of the primal solution in the row {} is not '{}'", lines[i], expectedSource));

        double rowTime = std::stod(fields[0]);
        expect(rowTime >= previousTime, "the times of the bound history decrease at " + lines[i]);
        previousTime = rowTime;
        lastFields = fields;
    }

    // The problem is minimized, so the primal bound is missing before the first solution
    expect(lines.size() > 1 && lines[1].find(",inf,") != std::string::npos,
        "the first row " + lines[1] + " does not have a missing primal bound");

    if(lastFields.size() >= 7)
    {
        double endTime = env->results->boundHistory.getEndTime();
        double integral = env->results->getPrimalDualIntegral();

        expect(std::abs(std::stod(lastFields[0]) - endTime) <= 1e-9 * std::max(1.0, endTime),
            "the last row is not at the end time " + std::to_string(endTime));
        expect(std::abs(std::stod(lastFields[6]) - integral) <= 1e-9 * std::max(1.0, integral),
            "the integral of the last row is not the primal-dual integral " + std::to_string(integral));
    }

    file.close();
    std::remove(fileName.c_str());

    return passed;
}

// Splits a line of a CSV file into its fields, with quoted fields as written by the NLP call log
VectorString SplitCSVLine(const std::string& line)
{
    VectorString fields(1);
    bool isQuoted = false;

    for(size_t i = 0; i < line.size(); i++)
    {
        char c = line[i];

        if(isQuoted && c == '"' && i + 1 < line.size() && line[i + 1] == '"')
        {
            fields.back() += '"';
            i++;
        }
        else if(c == '"')
            isQuoted = !isQuoted;
        else if(c == ',' && !isQuoted)
            fields.emplace_back();
        else
            fields.back() += c;
    }

    return (fields);
}

// Reads the lines of a CSV file, each split into its fields
std::vector<VectorString> ReadCSVFile(const std::string& filename)
{
    std::vector<VectorString> lines;
    std::ifstream file(filename);
    std::string line;

    while(std::getline(file, line))
        lines.push_back(SplitCSVLine(line));

    return (lines);
}

// The NLP call log writes one line per call with the run, quotes fields with commas and quotes, leaves unknown values
// empty, and summarizes the calls of a run: the retries, the accepted solutions, the calls by status, the time, the
// iterations and the slowest call. Setting the directory again starts a new file.
bool TestNLPCallLog()
{
    bool passed = true;

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_nlp_call_log_");
    auto filename = debugDirectory + "/primalnlp_summary.csv";

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    VectorInteger indexes { 0, 2 };

    if(NLPCallLog::hashFixedValues(indexes, { 1.0, 3.0 }) != NLPCallLog::hashFixedValues(indexes, { 1.0000001, 3.0 }))
        fail("the hash differs for values that round to the same integers.");

    if(NLPCallLog::hashFixedValues(indexes, { 1.0, 3.0 }) == NLPCallLog::hashFixedValues(indexes, { 3.0, 1.0 }))
        fail("the hash is the same for other values.");

    NLPCallLog callLog;
    callLog.setDirectory(debugDirectory);
    callLog.beginRun(1);

    NLPCall first;
    first.call = 1;
    first.iteration = 3;
    first.candidate = 1;
    first.numberOfCandidates = 2;
    first.source = "SOLPT";
    first.problem = "reformulated";
    first.solver = "Ipopt 3.14 (with \"ma27\", one, two)";
    first.start = "candidate";
    first.numberOfFixedVariables = 2;
    first.fixedValuesHash = NLPCallLog::hashFixedValues(indexes, { 1.0, 3.0 });
    first.status = E_NLPSolutionStatus::Error;
    first.time = 0.5;
    callLog.add(first);

    NLPCall retry = first;
    retry.call = 2;
    retry.start = "discrete";
    retry.status = E_NLPSolutionStatus::Optimal;
    retry.objectiveValue = 12.5;
    retry.maximumViolation = 1e-9;
    retry.maximumViolationConstraint = "e1";
    retry.iterations = 14;
    retry.time = 2.0;
    retry.retryOf = 1;
    retry.isAccepted = true;
    callLog.add(retry);

    NLPCall second = first;
    second.call = 3;
    second.candidate = 2;
    second.status = E_NLPSolutionStatus::Infeasible;
    second.iterations = 30;
    second.time = 1.0;
    second.isAccepted = false;
    second.primalCandidate = 7;
    callLog.add(second);

    auto& summary = callLog.getSummary();

    std::cout << "  Summary: " << summary.numberOfCalls << " calls, " << summary.numberOfRetries << " retries, "
              << summary.numberOfAcceptedSolutions << " accepted, " << summary.totalIterations << " iterations, "
              << summary.totalTime << " s, slowest call " << summary.slowestCall << '\n';

    if(summary.numberOfCalls != 3 || summary.numberOfRetries != 1 || summary.numberOfAcceptedSolutions != 1
        || summary.totalIterations != 44 || std::abs(summary.totalTime - 3.5) > 1e-12 || summary.slowestCall != 2
        || summary.slowestCallIteration != 3 || summary.slowestCallStatus != "optimal"
        || summary.numberOfCallsByStatus.at("error") != 1 || summary.numberOfCallsByStatus.at("optimal") != 1
        || summary.numberOfCallsByStatus.at("infeasible") != 1)
    {
        fail("the summary does not have the expected values.");
    }

    // The summary of a new run starts again, while its calls are added to the same file
    callLog.beginRun(2);
    callLog.add(second);

    if(callLog.getSummary().numberOfCalls != 1)
        fail("the summary of the second run does not start again.");

    auto lines = ReadCSVFile(filename);

    for(auto& line : lines)
    {
        for(size_t i = 0; i < line.size(); i++)
            std::cout << (i > 0 ? " | " : "  ") << line[i];

        std::cout << '\n';
    }

    if(lines.size() != 5 || lines[0].size() != 20 || lines[0][0] != "run" || lines[0][18] != "accepted"
        || lines[0][19] != "primal_candidate")
        fail("the file does not have a header and a line per call.");
    else
    {
        for(auto& line : lines)
        {
            if(line.size() != lines[0].size())
                fail("a line does not have a field per column.");
        }

        // The unknown objective value, violation and iterations of the failed call are empty, as is its acceptance
        if(lines[1][7] != first.solver || lines[1][11] != "error" || !lines[1][12].empty() || !lines[1][13].empty()
            || !lines[1][15].empty() || !lines[1][17].empty() || !lines[1][18].empty())
        {
            fail("the failed call does not have its solver and empty unknown fields.");
        }

        if(lines[2][1] != "2" || lines[2][8] != "discrete" || lines[2][11] != "optimal" || lines[2][12] != "12.5"
            || lines[2][14] != "e1" || lines[2][15] != "14" || lines[2][17] != "1" || lines[2][18] != "yes")
        {
            fail("the retry does not have its values.");
        }

        if(lines[3][18] != "no" || lines[3][19] != "7" || lines[4][0] != "2")
            fail("the rejected solution or the run of the second run is wrong.");
    }

    // Another directory starts another file, and an empty directory stops the writing
    auto otherDirectory = Utilities::createTemporaryDirectory("SHOT_nlp_call_log_other_");
    callLog.setDirectory(otherDirectory);
    callLog.add(first);
    callLog.setDirectory("");
    callLog.add(first);

    if(ReadCSVFile(otherDirectory + "/primalnlp_summary.csv").size() != 2 || ReadCSVFile(filename).size() != 5)
        fail("another directory does not start another file, or an empty one does not stop the writing.");

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);
    fs::filesystem::remove_all(otherDirectory, error);

    return (passed);
}

// A problem solved in debug mode has a line per fixed-integer NLP call in primalnlp_summary.csv, and the run record
// summarizes the same calls
bool TestNLPCallSummaryOfSolve()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_nlp_call_summary_");
    auto solver = createTestSolver();

    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Termination.TimeLimit", 60.0);

    if(!solver->setProblem("data/tls2.osil"))
        return (false);

    solver->solveProblem();

    auto env = solver->getEnvironment();
    auto lines = ReadCSVFile(debugDirectory + "/primalnlp_summary.csv");
    int numberOfCalls = static_cast<int>(lines.size()) - 1;

    std::cout << "  " << numberOfCalls << " NLP calls in the file, " << env->solutionStatistics.numberOfProblemsFixedNLP
              << " solved\n";

    if(numberOfCalls <= 0 || numberOfCalls != env->solutionStatistics.numberOfProblemsFixedNLP)
        fail("the file does not have a line per NLP call.");

    bool hasAcceptedSolution = false;

    for(int i = 1; i <= numberOfCalls; i++)
    {
        auto& line = lines[i];

        if(line.size() != lines[0].size() || line[1] != std::to_string(i) || line[7].empty()
            || (line[6] != "original" && line[6] != "reformulated"))
        {
            fail("line " + std::to_string(i) + " does not have its call, problem and solver.");
            continue;
        }

        if(line[18] == "yes")
            hasAcceptedSolution = true;
    }

    if(!hasAcceptedSolution)
        fail("no NLP solution was accepted.");

    std::ifstream file(debugDirectory + "/summary.json");
    auto record = nlohmann::json::parse(file, nullptr, false);

    if(record.is_discarded() || !record.contains("runs") || record["runs"].empty())
        fail("there is no run record.");
    else
    {
        auto calls = record["runs"].back()["nlp_calls"];

        std::cout << "  Run record: " << calls.dump() << '\n';

        if(calls.value("calls", 0) != numberOfCalls || calls["slowest"].is_null()
            || calls.value("accepted_solutions", 0) == 0)
            fail("the run record does not summarize the NLP calls.");
    }

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// The primal candidate log writes one line per candidate with the run, quotes a detail with a comma, names the file of
// a saved solution, and summarizes the candidates of a run by outcome and by source. Setting the directory again
// starts a new file.
bool TestPrimalCandidateLog()
{
    bool passed = true;

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_primal_candidate_log_");
    auto filename = debugDirectory + "/primal_candidates.csv";

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    PrimalCandidateLog candidateLog;
    candidateLog.setDirectory(debugDirectory);
    candidateLog.beginRun(1);

    PrimalCandidate rejected;
    rejected.iteration = 2;
    rejected.source = E_PrimalSolutionSource::Rootsearch;
    rejected.objectiveValue = 3.25;
    rejected.outcome = E_PrimalCandidateOutcome::NonlinearConstraintViolated;
    rejected.detail = "c1, the first: 2.000e-03 > 1e-06";
    rejected.isRounded = true;
    rejected.maximumIntegerError = 0.25;

    PrimalCandidate incumbent;
    incumbent.iteration = 3;
    incumbent.source = E_PrimalSolutionSource::NLPFixedIntegers;
    incumbent.objectiveValue = 4.5;
    incumbent.isAccepted = true;
    incumbent.outcome = E_PrimalCandidateOutcome::NewIncumbent;
    incumbent.isProjectedOntoBounds = true;
    incumbent.solutionNumber = 1;

    PrimalCandidate duplicate = incumbent;
    duplicate.outcome = E_PrimalCandidateOutcome::Duplicate;
    duplicate.isProjectedOntoBounds = false;
    duplicate.solutionNumber = 0;

    if(candidateLog.add(rejected) != 1 || candidateLog.add(incumbent) != 2 || candidateLog.add(duplicate) != 3)
        fail("the candidates are not numbered from one.");

    auto& summary = candidateLog.getSummary();

    if(summary.numberOfCandidates != 3 || summary.numberOfAcceptedCandidates != 2
        || summary.numberOfProjectedCandidates != 1 || summary.numberOfRoundedCandidates != 1
        || summary.numberOfCandidatesByOutcome.at("nonlinear constraint violated") != 1
        || summary.numberOfCandidatesByOutcome.at("new incumbent") != 1
        || summary.numberOfCandidatesByOutcome.at("duplicate") != 1
        || summary.numberOfCandidatesBySource.at("line search") != std::make_pair(1, 0)
        || summary.numberOfCandidatesBySource.at("NLP fixed") != std::make_pair(2, 2))
    {
        fail("the summary does not have the expected values.");
    }

    // The summary and the numbering of a new run start again, while its candidates are added to the same file
    candidateLog.beginRun(2);

    if(candidateLog.add(rejected) != 1 || candidateLog.getSummary().numberOfCandidates != 1)
        fail("the summary or the numbering of the second run does not start again.");

    auto lines = ReadCSVFile(filename);

    for(auto& line : lines)
    {
        for(size_t i = 0; i < line.size(); i++)
            std::cout << (i > 0 ? " | " : "  ") << line[i];

        std::cout << '\n';
    }

    if(lines.size() != 5 || lines[0].size() != 12 || lines[0][0] != "run" || lines[0][6] != "outcome"
        || lines[0][11] != "solution_file")
    {
        fail("the file does not have a header and a line per candidate.");
    }
    else
    {
        for(auto& line : lines)
        {
            if(line.size() != lines[0].size())
                fail("a line does not have a field per column.");
        }

        if(lines[1][2] != "2" || lines[1][3] != "line search" || lines[1][4] != "3.25" || lines[1][5] != "no"
            || lines[1][6] != "nonlinear constraint violated" || lines[1][7] != rejected.detail || lines[1][8] != "no"
            || lines[1][9] != "yes" || lines[1][10] != "2.500e-01" || !lines[1][11].empty())
        {
            fail("the rejected candidate does not have its values.");
        }

        if(lines[2][5] != "yes" || lines[2][6] != "new incumbent" || lines[2][8] != "yes"
            || lines[2][11] != "primal_solpt1.txt")
        {
            fail("the accepted candidate does not have its values.");
        }

        if(lines[3][6] != "duplicate" || !lines[3][11].empty() || lines[4][0] != "2" || lines[4][1] != "1")
            fail("the duplicate or the candidate of the second run is wrong.");
    }

    // Another directory starts another file, and an empty directory stops the writing
    auto otherDirectory = Utilities::createTemporaryDirectory("SHOT_primal_candidate_log_other_");
    candidateLog.setDirectory(otherDirectory);
    candidateLog.add(rejected);
    candidateLog.setDirectory("");
    candidateLog.add(rejected);

    if(ReadCSVFile(otherDirectory + "/primal_candidates.csv").size() != 2 || ReadCSVFile(filename).size() != 5)
        fail("another directory does not start another file, or an empty one does not stop the writing.");

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);
    fs::filesystem::remove_all(otherDirectory, error);

    return (passed);
}

// The primal solver gives each candidate in debug mode the reason for rejecting it, with the violated constraint, or
// what it did with an accepted one: a new incumbent, a solution added to the solution pool, one not saved since the
// pool is full, or a duplicate
bool TestPrimalCandidateOutcomes()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_primal_candidate_outcomes_");
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Output.SaveNumberOfSolutions", 2);
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "primalcandidates";

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 2.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 2.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x1, x2, b1, b2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x1));
    objective->add(std::make_shared<LinearTerm>(-1.0, x2));
    objective->add(std::make_shared<LinearTerm>(5.0, b1));
    objective->add(std::make_shared<LinearTerm>(6.0, b2));
    problem->add(objective);

    // x1 <= 2 b1 and x2 <= 2 b2
    auto e1 = std::make_shared<LinearConstraint>("e1", SHOT_DBL_MIN, 0.0);
    e1->add(std::make_shared<LinearTerm>(1.0, x1));
    e1->add(std::make_shared<LinearTerm>(-2.0, b1));
    problem->add(e1);

    auto e2 = std::make_shared<LinearConstraint>("e2", SHOT_DBL_MIN, 0.0);
    e2->add(std::make_shared<LinearTerm>(1.0, x2));
    e2->add(std::make_shared<LinearTerm>(-2.0, b2));
    problem->add(e2);

    // x1^2 + x2^2 <= 4
    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 4.0);
    c1->add(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x1)),
            std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x2))));
    problem->add(c1);

    problem->updateProperties();
    problem->finalize();

    // A callback rejects the external points
    solver->registerCallback<PrimalCandidateCheckContext>(
        [](PrimalCandidateCheckContext& context)
        {
            if(context.getSource() == E_PrimalSolutionSource::ExternalPrimalSolution)
                context.rejectCandidate();
        });

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    // The candidates of setting the problem, if any, are after the header
    auto filename = debugDirectory + "/primal_candidates.csv";
    size_t numberOfEarlierLines = std::max(ReadCSVFile(filename).size(), size_t(1));

    auto check = [&](VectorDouble point, E_PrimalSolutionSource source)
    {
        PrimalSolution solution;
        solution.point = point;
        solution.sourceType = source;
        solution.objValue = -point[0] - point[1] + 5.0 * point[2] + 6.0 * point[3];
        solution.iterFound = 1;
        env->primalSolver->checkPrimalSolutionPoint(solution);
    };

    auto mip = E_PrimalSolutionSource::MIPCallback;

    check({ 0.0, 1.9, 0.0, 1.0 }, mip); // 4.1, the first incumbent
    check({ 0.0, 1.9, 0.0, 1.0 }, mip); // the same point
    check({ 0.0, 1.0, 0.0, 1.0 }, mip); // 5, worse than the incumbent
    check({ 0.0, 2.5, 0.0, 1.0 }, mip); // 4 after projecting x2 to its bound, a new incumbent
    check({ 0.0, 0.5, 0.0, 1.0 }, mip); // 5.5, worse than the solutions in the full pool
    check({ 2e-6, 1.9, 1e-6, 1.0 - 1e-6 }, E_PrimalSolutionSource::Rootsearch); // e1 is violated with b1 = 0
    check({ 1.0, 0.0, 0.0, 0.0 }, mip); // e1 is violated
    check({ 2.0, 2.0, 1.0, 1.0 }, mip); // c1, a quadratic constraint, is violated
    env->primalSolver->addPrimalSolutionCandidate(
        VectorDouble { 0.0, 1.5, 0.0, 1.0 }, E_PrimalSolutionSource::ExternalPrimalSolution, 0);

    auto lines = ReadCSVFile(filename);

    for(size_t i = numberOfEarlierLines; i < lines.size(); i++)
    {
        for(size_t j = 0; j < lines[i].size(); j++)
            std::cout << (j > 0 ? " | " : "  ") << lines[i][j];

        std::cout << '\n';
    }

    // The outcome, whether the candidate is accepted, the start of the detail and the solution file of each candidate
    std::vector<std::tuple<std::string, std::string, std::string, std::string>> expected { { "new incumbent", "yes", "",
                                                                                               "primal_solpt1.txt" },
        { "duplicate", "yes", "", "" }, { "added to pool", "yes", "incumbent 4.1", "primal_solpt2.txt" },
        { "new incumbent", "yes", "incumbent 4.1", "primal_solpt3.txt" }, { "pool full", "yes", "incumbent 4", "" },
        { "integers not snappable", "no", "e1: ", "" }, { "linear constraint violated", "no", "e1: ", "" },
        { "quadratic constraint violated", "no", "c1: ", "" },
        { "rejected by callback", "no", "PrimalCandidateCheck", "" } };

    if(lines.size() != numberOfEarlierLines + expected.size())
    {
        fail("the file does not have a line per candidate.");
        return (false);
    }

    for(size_t i = 0; i < expected.size(); i++)
    {
        auto& line = lines[numberOfEarlierLines + i];
        auto& [outcome, accepted, detail, solutionFile] = expected[i];

        if(line.size() != 12 || line[6] != outcome || line[5] != accepted || line[7].rfind(detail, 0) != 0
            || line[11] != solutionFile)
        {
            fail("candidate " + std::to_string(i + 1) + " is not " + outcome + ".");
        }
        else if(!solutionFile.empty() && !fs::filesystem::exists(debugDirectory + "/" + solutionFile))
            fail("the solution file " + solutionFile + " does not exist.");
    }

    // The projected point has the objective value at its bound
    auto& projected = lines[numberOfEarlierLines + 3];

    if(projected.size() == 12 && (projected[4] != "4" || projected[8] != "yes"))
        fail("the projected candidate does not have the objective value at the bound or is not marked projected.");

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// A problem solved in debug mode has a line per primal solution candidate in primal_candidates.csv, the run record
// summarizes the same candidates, and an NLP call whose solution was given to the primal solver refers to its line
bool TestPrimalCandidateSummaryOfSolve()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_primal_candidate_summary_");
    auto solver = createTestSolver();

    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Termination.TimeLimit", 60.0);

    if(!solver->setProblem("data/tls2.osil"))
        return (false);

    solver->solveProblem();

    auto env = solver->getEnvironment();
    auto lines = ReadCSVFile(debugDirectory + "/primal_candidates.csv");
    int numberOfCandidates = static_cast<int>(lines.size()) - 1;
    int numberOfAcceptedCandidates = 0;
    int numberOfSavedSolutions = 0;

    for(int i = 1; i <= numberOfCandidates; i++)
    {
        auto& line = lines[i];

        if(line.size() != lines[0].size() || line[1] != std::to_string(i))
        {
            fail("line " + std::to_string(i) + " does not have its fields or its number.");
            continue;
        }

        if(line[5] == "yes")
            numberOfAcceptedCandidates++;

        if(!line[11].empty())
        {
            numberOfSavedSolutions++;

            if(!fs::filesystem::exists(debugDirectory + "/" + line[11]))
                fail("the solution file " + line[11] + " does not exist.");
        }
    }

    std::cout << "  " << numberOfCandidates << " candidates, " << numberOfAcceptedCandidates << " accepted, "
              << numberOfSavedSolutions << " saved, " << env->solutionStatistics.numberOfFoundPrimalSolutions
              << " found\n";

    if(numberOfCandidates <= 0 || numberOfSavedSolutions != env->solutionStatistics.numberOfFoundPrimalSolutions)
        fail("the file does not have a line per candidate with the saved solutions.");

    // Each NLP solution given to the primal solver refers to its candidate, which comes from the NLP solver and has
    // the same acceptance
    auto calls = ReadCSVFile(debugDirectory + "/primalnlp_summary.csv");
    int numberOfReferences = 0;

    for(size_t i = 1; i < calls.size(); i++)
    {
        if(calls[i].size() != 20 || calls[i][19].empty())
            continue;

        numberOfReferences++;
        int candidate = std::stoi(calls[i][19]);

        if(candidate < 1 || candidate > numberOfCandidates || lines[candidate][3] != "NLP fixed"
            || lines[candidate][5] != calls[i][18])
        {
            fail("NLP call " + calls[i][1] + " does not refer to its candidate.");
        }
    }

    if(numberOfReferences == 0)
        fail("no NLP call refers to a candidate.");

    std::ifstream file(debugDirectory + "/summary.json");
    auto record = nlohmann::json::parse(file, nullptr, false);

    if(record.is_discarded() || !record.contains("runs") || record["runs"].empty())
        fail("there is no run record.");
    else
    {
        auto candidates = record["runs"].back()["primal_candidates"];

        std::cout << "  Run record: " << candidates.dump() << '\n';

        int numberBySource = 0;

        for(auto& source : candidates["sources"])
            numberBySource += source.value("candidates", 0);

        if(candidates.value("candidates", 0) != numberOfCandidates
            || candidates.value("accepted", 0) != numberOfAcceptedCandidates || numberBySource != numberOfCandidates)
        {
            fail("the run record does not summarize the candidates.");
        }
    }

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// The bound change log writes one line per change with its context, skips changes below 1e-9, only counts temporary
// changes, marks bounds set during a copy as copied, restores the context of a scope, and summarizes the changes of a
// run by kind, problem and technique. Setting the directory again starts a new file.
bool TestBoundChangeLog()
{
    bool passed = true;

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_bound_change_log_");
    auto filename = debugDirectory + "/bounds_changes.csv";

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto changeLog = std::make_shared<BoundChangeLog>();

    BoundChange change;
    change.problem = "presolved";
    change.variable = "x1";
    change.oldLowerBound = 0.0;
    change.oldUpperBound = 10.0;
    change.newLowerBound = 1.0;
    change.newUpperBound = 10.0;

    // Without a directory, nothing is recorded and a cause is not set
    {
        ScopedBoundChangeCause cause(changeLog, "unused");
        changeLog->add(change);
    }

    if(changeLog->getSummary().numberOfChanges != 0)
        fail("a change is recorded without a directory.");

    changeLog->setDirectory(debugDirectory);
    changeLog->beginRun(1);

    {
        ScopedBoundChangeContext context(changeLog, "presolve", "");
        changeLog->setTask("presolve", "FBBT");
        changeLog->setRound(2);

        {
            ScopedBoundChangeCause cause(changeLog, "e1, the first");
            changeLog->add(change);
        }

        // A change below 1e-9 relative to the bound is not recorded
        BoundChange tiny = change;
        tiny.newLowerBound = 1e-10;
        changeLog->add(tiny);

        {
            ScopedTemporaryBoundChanges temporary(changeLog);
            changeLog->add(change);
        }

        {
            ScopedBoundChangeCopy copy(changeLog, "presolved");
            BoundChange copied = change;
            copied.problem = "original";
            copied.kind = E_BoundChangeKind::Set;
            changeLog->add(copied);
        }

        BoundChange contradiction = change;
        contradiction.newLowerBound = 20.0;
        contradiction.newUpperBound = 30.0;
        contradiction.kind = E_BoundChangeKind::Contradiction;
        changeLog->add(contradiction);
    }

    // The context of the scope has ended
    BoundChange set = change;
    set.problem = "reformulated";
    set.kind = E_BoundChangeKind::Set;
    set.newUpperBound = 1e100;
    changeLog->add(set);

    auto& summary = changeLog->getSummary();

    if(summary.numberOfChanges != 4 || summary.numberOfTemporaryChanges != 1
        || summary.numberOfChangesByKind.at("tightened") != 1 || summary.numberOfChangesByKind.at("copied") != 1
        || summary.numberOfChangesByKind.at("contradiction") != 1 || summary.numberOfChangesByKind.at("set") != 1
        || summary.numberOfChangesByProblem.at("presolved") != 2 || summary.numberOfChangesByProblem.at("original") != 1
        || summary.numberOfChangesByTechnique.at("FBBT") != 3 || summary.numberOfChangesByTechnique.at("setup") != 1)
    {
        fail("the summary does not have the expected values.");
    }

    // The summary and the numbering of a new run start again, while its changes are added to the same file
    changeLog->beginRun(2);
    changeLog->add(change);

    if(changeLog->getSummary().numberOfChanges != 1)
        fail("the summary of the second run does not start again.");

    auto lines = ReadCSVFile(filename);

    for(auto& line : lines)
    {
        for(size_t i = 0; i < line.size(); i++)
            std::cout << (i > 0 ? " | " : "  ") << line[i];

        std::cout << '\n';
    }

    if(lines.size() != 6 || lines[0].size() != 13 || lines[0][0] != "run" || lines[0][12] != "cause")
        fail("the file does not have a header and a line per change.");
    else
    {
        for(auto& line : lines)
        {
            if(line.size() != lines[0].size())
                fail("a line does not have a field per column.");
        }

        if(lines[1][1] != "1" || lines[1][2] != "presolved" || lines[1][3] != "presolve" || lines[1][4] != "2"
            || lines[1][5] != "FBBT" || lines[1][6] != "x1" || lines[1][7] != "0" || lines[1][8] != "10"
            || lines[1][9] != "1" || lines[1][10] != "10" || lines[1][11] != "tightened"
            || lines[1][12] != "e1, the first")
        {
            fail("the tightened bound does not have its values.");
        }

        if(lines[2][2] != "original" || lines[2][11] != "copied" || lines[2][12] != "from presolved")
            fail("the copied bound does not have its kind and cause.");

        if(lines[3][9] != "20" || lines[3][10] != "30" || lines[3][11] != "contradiction" || !lines[3][12].empty())
            fail("the contradiction does not have the bound that was not applied, or keeps the cause of a scope.");

        if(lines[4][3] != "setup" || !lines[4][5].empty() || lines[4][4] != "0" || lines[4][10] != "1e+100"
            || lines[4][11] != "set")
        {
            fail("the context of the scope is not restored after it.");
        }

        if(lines[5][0] != "2" || lines[5][1] != "1")
            fail("the change of the second run does not have its run and number.");
    }

    // Another directory starts another file, and an empty directory stops the recording
    auto otherDirectory = Utilities::createTemporaryDirectory("SHOT_bound_change_log_other_");
    changeLog->setDirectory(otherDirectory);
    changeLog->add(change);
    changeLog->setDirectory("");
    changeLog->add(change);

    if(ReadCSVFile(otherDirectory + "/bounds_changes.csv").size() != 2 || ReadCSVFile(filename).size() != 6
        || changeLog->getSummary().numberOfChanges != 2)
    {
        fail("another directory does not start another file, or an empty one does not stop the recording.");
    }

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);
    fs::filesystem::remove_all(otherDirectory, error);

    return (passed);
}

// A problem solved in debug mode has a line per bound change in bounds_changes.csv, from the tasks that made them, and
// the run record summarizes the same changes. A tightened bound is not looser than before and has a cause, and a bound
// that would empty the domain of a variable, or one set through the problem, is recorded as well.
bool TestBoundChangesOfSolve()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_bound_changes_");
    auto solver = createTestSolver();

    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Termination.TimeLimit", 60.0);

    if(!solver->setProblem("data/tls2.osil"))
        return (false);

    solver->solveProblem();

    auto env = solver->getEnvironment();
    auto filename = debugDirectory + "/bounds_changes.csv";
    auto lines = ReadCSVFile(filename);
    int numberOfChanges = static_cast<int>(lines.size()) - 1;
    std::set<std::string> techniques;
    std::set<std::string> kinds;

    for(int i = 1; i <= numberOfChanges; i++)
    {
        auto& line = lines[i];

        if(line.size() != 13 || line[1] != std::to_string(i)
            || (line[2] != "original" && line[2] != "presolved" && line[2] != "reformulated"))
        {
            fail("line " + std::to_string(i) + " does not have its fields, its number or its problem.");
            continue;
        }

        techniques.insert(line[5]);
        kinds.insert(line[11]);

        if(line[11] == "tightened"
            && (std::stod(line[9]) < std::stod(line[7]) || std::stod(line[10]) > std::stod(line[8])
                || line[12].empty()))
        {
            fail("the tightened bound on line " + std::to_string(i) + " is looser than before or has no cause.");
        }

        if(line[11] == "copied" && line[12].rfind("from ", 0) != 0)
            fail("the copied bound on line " + std::to_string(i) + " does not name the problem it is from.");
    }

    std::cout << "  " << numberOfChanges << " changes from";

    for(auto& technique : techniques)
        std::cout << " '" << technique << "'";

    std::cout << '\n';

    if(numberOfChanges <= 0 || !techniques.count("FBBT") || !techniques.count("Probing") || !kinds.count("tightened")
        || !kinds.count("copied"))
    {
        fail("the file does not have the bounds from feasibility-based bound tightening and probing, and the copies.");
    }

    std::ifstream file(debugDirectory + "/summary.json");
    auto record = nlohmann::json::parse(file, nullptr, false);

    if(record.is_discarded() || !record.contains("runs") || record["runs"].empty())
        fail("there is no run record.");
    else
    {
        auto changes = record["runs"].back()["bound_changes"];

        std::cout << "  Run record: " << changes.dump() << '\n';

        if(changes.value("changes", 0) != numberOfChanges || changes.value("temporary", 0) <= 0)
            fail("the run record does not summarize the changes, or has no temporary ones from probing.");
    }

    // A bound that would empty the domain of a variable is recorded with that bound, and a bound set through the
    // problem as set
    auto variable = env->problem->allVariables.at(0);
    double upperBound = variable->upperBound;
    variable->tightenBounds(Interval(upperBound + 10.0, upperBound + 20.0));
    env->problem->setVariableBounds(variable->getIndex(), variable->lowerBound, upperBound + 1.0);

    lines = ReadCSVFile(filename);

    if(static_cast<int>(lines.size()) != numberOfChanges + 3)
        fail("the contradiction and the set bound are not recorded.");
    else
    {
        auto& contradiction = lines[lines.size() - 2];
        auto& set = lines.back();

        if(contradiction[2] != "original" || contradiction[6] != variable->name || contradiction[11] != "contradiction"
            || std::stod(contradiction[9]) != upperBound + 10.0)
        {
            fail("the contradiction does not have its problem, variable and bound.");
        }

        if(set[11] != "set" || std::stod(set[10]) != upperBound + 1.0)
            fail("the set bound does not have its kind and bound.");
    }

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// The lines of a text file
std::vector<std::string> ReadTextLines(const std::string& filename)
{
    std::vector<std::string> lines;
    std::ifstream file(filename);
    std::string line;

    while(std::getline(file, line))
        lines.push_back(line);

    return (lines);
}

bool TestCutLog()
{
    bool passed = true;

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_cut_log_");
    auto filename = debugDirectory + "/cuts.csv";

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto getName = [](size_t index) { return (std::string(1, static_cast<char>('a' + index))); };

    CutLog cutLog;

    Cut cut;
    cut.iteration = 3;
    cut.task = "AddHPs";
    cut.name = "H_RS_REL_e1_0";
    cut.kind = "hyperplane";
    cut.source = CutLog::getSourceName(E_HyperplaneSource::LPRelaxedRootsearch);
    cut.constraint = "e1";
    cut.constraintValue = 1e-10;
    cut.isGlobal = true;

    // Without a directory, nothing is recorded or written
    if(cutLog.add(cut) != 0 || cutLog.addPoint({ 1.0, 2.0 }, getName) != 0 || cutLog.getSummary().numberOfCuts != 0)
        fail("a cut or a point is recorded without a directory.");

    cutLog.setDirectory(debugDirectory);
    cutLog.beginRun(1);

    // A point with the same values has the same number, and is written once
    int firstPoint = cutLog.addPoint({ 1.0, 2.0 }, getName);
    int samePoint = cutLog.addPoint({ 1.0, 2.0 }, getName);
    int otherPoint = cutLog.addPoint({ 1.0, 2.5 }, getName);

    if(firstPoint != 1 || samePoint != 1 || otherPoint != 2)
        fail("the points do not have the expected numbers.");

    auto pointLines = ReadTextLines(debugDirectory + "/cutpoints/1.txt");

    if(pointLines.size() != 2 || pointLines[0] != "a 1" || pointLines[1] != "b 2")
        fail("the point is not written with the names of the variables.");

    // A zero coefficient is not a term, and the right-hand side is that of sum(a_i x_i) <= -c
    cut.point = firstPoint;
    CutLog::setTerms(cut, { { 0, -2.0 }, { 1, 0.0 }, { 2, 4e6 } }, -3.0);

    if(cut.numberOfTerms != 2 || cut.smallestCoefficient != 2.0 || cut.largestCoefficient != 4e6
        || cut.rightHandSide != 3.0)
    {
        fail("the terms of the cut do not have the expected values.");
    }

    if(cutLog.add(cut) != 1)
        fail("the first cut does not have the number 1.");

    Cut lazyCut;
    lazyCut.iteration = 4;
    lazyCut.task = "SolveIter";
    lazyCut.name = "LAZY0_HP, the first";
    lazyCut.kind = "objective hyperplane";
    lazyCut.source = CutLog::getSourceName(E_HyperplaneSource::ObjectiveRootsearch);
    lazyCut.isLazy = true;
    lazyCut.point = otherPoint;
    lazyCut.status = "not finite";
    CutLog::setTerms(lazyCut, { { 0, 1.0 }, { 1, 10.0 } }, 1.0);

    if(cutLog.add(lazyCut) != 2)
        fail("the second cut does not have the number 2.");

    auto& summary = cutLog.getSummary();

    if(summary.numberOfCuts != 2 || summary.numberOfLazyCuts != 1 || summary.numberOfPoints != 2
        || summary.numberOfCutsByKind.at("hyperplane") != 1
        || summary.numberOfCutsByKind.at("objective hyperplane") != 1 || summary.numberOfCutsByStatus.at("added") != 1
        || summary.numberOfCutsByStatus.at("not finite") != 1 || summary.largestCoefficientRatio != 2e6
        || summary.cutWithLargestCoefficientRatio != 1)
    {
        fail("the summary does not have the expected values.");
    }

    // A new run starts the summary and the numbering of the cuts again, but the points of the directory are kept
    cutLog.beginRun(2);

    if(cutLog.getSummary().numberOfCuts != 0 || cutLog.addPoint({ 1.0, 2.0 }, getName) != 1
        || cutLog.addPoint({ 5.0 }, getName) != 3)
    {
        fail("the second run does not start the summary again, or does not keep the points.");
    }

    Cut integerCut;
    integerCut.kind = "integer cut";
    integerCut.numberOfTerms = 3;
    integerCut.status = "not created";

    if(cutLog.add(integerCut) != 1)
        fail("the cut of the second run does not have the number 1.");

    auto lines = ReadCSVFile(filename);

    for(auto& line : lines)
    {
        for(size_t i = 0; i < line.size(); i++)
            std::cout << (i > 0 ? " | " : "  ") << line[i];

        std::cout << '\n';
    }

    if(lines.size() != 4 || lines[0].size() != 17 || lines[0][0] != "run" || lines[0][16] != "status")
        fail("the file does not have a header and a line per cut.");
    else
    {
        for(auto& line : lines)
        {
            if(line.size() != lines[0].size())
                fail("a line does not have a field per column.");
        }

        if(lines[1][0] != "1" || lines[1][1] != "1" || lines[1][2] != "3" || lines[1][3] != "AddHPs"
            || lines[1][4] != "H_RS_REL_e1_0" || lines[1][5] != "hyperplane" || lines[1][6] != "LP relaxed root search"
            || lines[1][7] != "false" || lines[1][8] != "e1" || lines[1][9] != "1e-10" || lines[1][10] != "1"
            || lines[1][11] != "2" || lines[1][12] != "2" || lines[1][13] != "4000000" || lines[1][14] != "3"
            || lines[1][15] != "true" || lines[1][16] != "added")
        {
            fail("the first cut does not have its values.");
        }

        if(lines[2][4] != "LAZY0_HP, the first" || lines[2][7] != "true" || !lines[2][8].empty() || !lines[2][9].empty()
            || lines[2][10] != "2" || lines[2][16] != "not finite")
        {
            fail("the lazy cut does not have its values, or the empty constraint value is not empty.");
        }

        if(lines[3][0] != "2" || lines[3][1] != "1" || lines[3][5] != "integer cut" || !lines[3][10].empty()
            || lines[3][11] != "3" || !lines[3][12].empty() || !lines[3][14].empty())
        {
            fail("the integer cut of the second run does not have its values.");
        }
    }

    // Another directory starts another file and the numbering of the points, and an empty directory stops the
    // recording
    auto otherDirectory = Utilities::createTemporaryDirectory("SHOT_cut_log_other_");
    cutLog.setDirectory(otherDirectory);

    if(cutLog.addPoint({ 1.0, 2.0 }, getName) != 1)
        fail("the points of another directory are not numbered from one.");

    cutLog.add(cut);
    cutLog.setDirectory("");
    cutLog.add(cut);

    if(ReadCSVFile(otherDirectory + "/cuts.csv").size() != 2 || ReadCSVFile(filename).size() != 4)
        fail("another directory does not start another file, or an empty one does not stop the recording.");

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);
    fs::filesystem::remove_all(otherDirectory, error);

    return (passed);
}

// A problem solved in debug mode has a line per cut in cuts.csv, and the run record summarizes the same cuts. A
// hyperplane names its constraint and has its generating point in cutpoints/, where a root search does not find the
// constraint fulfilled by more than a tolerance, and a lazy cut has the name it has in lazycuts.txt.
bool TestCutsOfSolve()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_cuts_");
    auto solver = createTestSolver();

    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Termination.TimeLimit", 60.0);

    if(!solver->setProblem("data/tls2.osil"))
        return (false);

    solver->solveProblem();

    auto env = solver->getEnvironment();
    auto lines = ReadCSVFile(debugDirectory + "/cuts.csv");
    int numberOfCuts = static_cast<int>(lines.size()) - 1;
    int numberOfLazyCuts = 0;
    int numberOfAddedHyperplanes = 0;
    std::set<std::string> lazyCutNames;

    for(auto& line : ReadTextLines(debugDirectory + "/lazycuts.txt"))
        lazyCutNames.insert(line.substr(0, line.find(':')));

    auto numberOfVariables = env->reformulatedProblem->allVariables.size();

    for(int i = 1; i <= numberOfCuts; i++)
    {
        auto& line = lines[i];
        auto number = std::to_string(i);

        if(line.size() != 17 || line[0] != "1" || line[1] != number)
        {
            fail("line " + number + " does not have its fields or its number.");
            continue;
        }

        if(line[7] == "true")
        {
            numberOfLazyCuts++;

            if(!line[4].empty() && !lazyCutNames.count(line[4]))
                fail("the lazy cut on line " + number + " does not have its name in lazycuts.txt.");
        }

        if(line[5] != "hyperplane" || line[16] != "added")
            continue;

        numberOfAddedHyperplanes++;

        if(line[8].empty() || line[9].empty() || line[10].empty() || line[11] == "0")
        {
            fail("the hyperplane on line " + number + " does not have its constraint, its value, a point or terms.");
            continue;
        }

        // A hyperplane of a root search or a cutting plane is generated where the constraint is not fulfilled, while
        // that in a fixed-integer NLP solution can be of a constraint that is nearly active there
        if(line[6] != "fixed integer NLP solution" && std::stod(line[9]) < -1e-6)
            fail("the hyperplane on line " + number + " is generated in a point that fulfills its constraint.");

        if(ReadTextLines(debugDirectory + "/cutpoints/" + line[10] + ".txt").size() != numberOfVariables)
            fail("the point of the hyperplane on line " + number + " does not have a value per variable.");
    }

    std::cout << "  " << numberOfCuts << " cuts, " << numberOfLazyCuts << " lazy and " << numberOfAddedHyperplanes
              << " added hyperplanes\n";

    if(numberOfAddedHyperplanes <= 0)
        fail("the file has no added hyperplanes.");

    std::ifstream file(debugDirectory + "/summary.json");
    auto record = nlohmann::json::parse(file, nullptr, false);

    if(record.is_discarded() || !record.contains("runs") || record["runs"].empty())
        fail("there is no run record.");
    else
    {
        auto cuts = record["runs"].back()["cuts"];

        std::cout << "  Run record: " << cuts.dump() << '\n';

        if(cuts.value("cuts", 0) != numberOfCuts || cuts.value("lazy", 0) != numberOfLazyCuts
            || cuts.value("points", 0) <= 0)
        {
            fail("the run record does not summarize the cuts.");
        }
    }

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// When the repair of an infeasible dual problem fails, the cuts of the nonconvex constraints are removed, as after
// Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset repairs, instead of terminating. Without time for the repair,
// every repair fails.
bool TestCutResetAfterFailedRepair()
{
    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Dual.MIP.InfeasibilityRepair.TimeLimit", 0.0);
    solver->updateSetting("Termination.TimeLimit", 20.0);

    if(!solver->setProblem("data/windfac.osil"))
    {
        std::cout << "  FAILED: could not read windfac.osil." << std::endl;
        return (false);
    }

    solver->solveProblem();

    auto env = solver->getEnvironment();
    auto& statistics = env->solutionStatistics;
    bool passed = true;

    if(statistics.numberOfUnsuccessfulDualRepairsPerformed == 0)
    {
        std::cout << "  FAILED: no repair failed, so the test does not cover a failed repair." << std::endl;
        passed = false;
    }

    if(statistics.numberOfCutResetsPerformed == 0)
    {
        std::cout << "  FAILED: the cuts of the nonconvex constraints were not removed after "
                  << statistics.numberOfUnsuccessfulDualRepairsPerformed << " failed repairs." << std::endl;
        passed = false;
    }

    if(!solver->hasPrimalSolution())
    {
        std::cout << "  FAILED: no primal solution was found." << std::endl;
        passed = false;
    }

    std::string osrl = solver->getResultsOSrL();

    if(osrl.find("\"NumberOfCutResetsPerformed\"") == std::string::npos)
    {
        std::cout << "  FAILED: the OSrL file lacks the number of cut resets." << std::endl;
        passed = false;
    }

    return (passed);
}

// Adds a cut through the callback in each of the first maxCuts iterations that requires a variable to be below its
// lower bound, so that the next dual problem is infeasible with every MIP solver. A cut from the callback that is not
// global is relaxed and removed like the cuts of nonconvex constraints. Since the cut also cuts off the primal
// solutions, Dual.MIP.InfeasibilityRepair.RelaxCutsViolatedByPrimal is turned off, which would relax it to them before
// the dual problem is solved. Returns false when no variable has a finite lower bound
bool registerInfeasibleCutCallback(std::unique_ptr<Solver>& solver, int maxCuts, int& addedCuts)
{
    VariablePtr boundedVariable;

    for(auto& V : solver->getEnvironment()->reformulatedProblem->allVariables)
    {
        if(V->lowerBound > SHOT_DBL_MIN)
        {
            boundedVariable = V;
            break;
        }
    }

    if(!boundedVariable)
    {
        std::cout << "  FAILED: no variable with a finite lower bound." << std::endl;
        return (false);
    }

    solver->updateSetting("Dual.MIP.InfeasibilityRepair.RelaxCutsViolatedByPrimal", false);

    solver->registerCallback<HyperplaneSelectionContext>(
        [boundedVariable, maxCuts, &addedCuts](HyperplaneSelectionContext& context)
        {
            if(addedCuts >= maxCuts)
                return;

            ExternalHyperplane hyperplane;
            hyperplane.variableIndexes = { boundedVariable->getIndex() };
            hyperplane.variableCoefficients = { 1.0 };
            hyperplane.rhsValue = boundedVariable->lowerBound - 1.0;
            hyperplane.isGlobal = false;
            hyperplane.description = "below the lower bound";
            hyperplane.source = E_HyperplaneSource::External;

            context.addHyperplane(hyperplane);
            addedCuts++;
        });

    return (true);
}

// The cuts of the nonconvex constraints are removed instead of repairing an infeasible dual problem after
// Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset repairs without a primal improvement. With 0, the first infeasible
// dual problem is not repaired; with more repairs than are made, the cuts are only removed after failed repairs.
// Whether the dual problems of the instance become infeasible depends on the MIP solver and on the time, so a cut from
// the callback makes them infeasible in the first two iterations.
bool TestRepairsBeforeCutReset()
{
    bool passed = true;

    for(int repairsBeforeReset : { 0, 1000 })
    {
        auto solver = createTestSolver();
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset", repairsBeforeReset);
        solver->updateSetting("Dual.MIP.InfeasibilityRepair.TimeLimit", 2.0);
        solver->updateSetting("Termination.IterationLimit", 20);
        solver->updateSetting("Termination.TimeLimit", 10.0);

        if(!solver->setProblem("data/ex1252a.osil"))
        {
            std::cout << "  FAILED: could not read ex1252a.osil." << std::endl;
            return (false);
        }

        auto env = solver->getEnvironment();
        int addedCuts = 0;

        if(!registerInfeasibleCutCallback(solver, 2, addedCuts))
            return (false);

        solver->solveProblem();

        auto& statistics = env->solutionStatistics;
        int resets = statistics.numberOfCutResetsPerformed;
        int failedRepairs = statistics.numberOfUnsuccessfulDualRepairsPerformed;
        int repairs = statistics.numberOfSuccessfulDualRepairsPerformed + failedRepairs;

        std::cout << "  RepairsBeforeCutReset = " << repairsBeforeReset << ": " << addedCuts
                  << " infeasible cuts added, " << repairs << " repairs, " << failedRepairs << " failed, " << resets
                  << " cut resets." << std::endl;

        if(addedCuts == 0)
        {
            std::cout << "  FAILED: the callback added no cut, so no dual problem was made infeasible." << std::endl;
            passed = false;
        }

        if(repairsBeforeReset == 0 && resets <= failedRepairs)
        {
            std::cout << "  FAILED: no cut reset without a failed repair, so an infeasible dual problem was repaired "
                         "although no repairs are allowed before the cuts are removed."
                      << std::endl;
            passed = false;
        }

        if(repairsBeforeReset > 0 && repairs == 0)
        {
            std::cout << "  FAILED: no infeasible dual problem was repaired." << std::endl;
            passed = false;
        }

        if(repairsBeforeReset > 0 && resets > failedRepairs)
        {
            std::cout << "  FAILED: the cuts were removed after successful repairs, although more repairs are allowed "
                         "than were made."
                      << std::endl;
            passed = false;
        }
    }

    return (passed);
}

// Without a primal solution, a failed repair, or Dual.MIP.InfeasibilityRepair.IterationLimit repairs, remove the cuts
// of the nonconvex constraints also after Dual.MIP.InfeasibilityRepair.CutResetLimit removals, since SHOT would
// otherwise stop and report the feasible problem as infeasible, although the dual problem may only be infeasible with
// these cuts. A cut from the callback makes the dual problem infeasible in every iteration, and with the limit 0, no
// time for the repair and no primal heuristics, the repairs fail, or with MIP solvers that repair also without time,
// reach the iteration limit of the repair before a primal solution is found. Since no cuts may be removed within the
// limit 0, each removal is one beyond it.
bool TestCutResetWithoutPrimalSolution()
{
    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Dual.MIP.InfeasibilityRepair.CutResetLimit", 0);
    solver->updateSetting("Dual.MIP.InfeasibilityRepair.IterationLimit", 3);
    solver->updateSetting("Dual.MIP.InfeasibilityRepair.TimeLimit", 0.0);
    solver->updateSetting("Primal.FixedInteger.Use", false);
    solver->updateSetting("Primal.Rootsearch.Use", false);
    solver->updateSetting("Termination.IterationLimit", 50);
    solver->updateSetting("Termination.TimeLimit", 10.0);

    if(!solver->setProblem("data/windfac.osil"))
    {
        std::cout << "  FAILED: could not read windfac.osil." << std::endl;
        return (false);
    }

    int addedCuts = 0;

    if(!registerInfeasibleCutCallback(solver, std::numeric_limits<int>::max(), addedCuts))
        return (false);

    solver->solveProblem();

    auto env = solver->getEnvironment();
    auto& statistics = env->solutionStatistics;
    int failedRepairs = statistics.numberOfUnsuccessfulDualRepairsPerformed;
    int repairs = statistics.numberOfSuccessfulDualRepairsPerformed + failedRepairs;
    int resets = statistics.numberOfCutResetsPerformed;

    std::cout << "  " << addedCuts << " infeasible cuts added, " << repairs << " repairs, " << failedRepairs
              << " failed, " << resets << " cut resets. " << env->results->terminationReasonDescription << std::endl;

    bool passed = true;

    if(env->results->terminationReason == E_TerminationReason::InfeasibleProblem)
    {
        std::cout << "  FAILED: the feasible problem was reported as infeasible." << std::endl;
        passed = false;
    }

    if(resets == 0)
    {
        std::cout << "  FAILED: the cuts were not removed beyond the limit after a failed repair or the iteration "
                     "limit of the repair."
                  << std::endl;
        passed = false;
    }

    return (passed);
}

// iterations.csv gives the number of cuts of nonconvex constraints in the dual problem after each row, which the repair
// can remove, so that a stop as infeasible after the repair shows whether any were left. The callback makes the dual
// problems of the first two iterations infeasible, and with no repairs before the cuts are removed, these are removed
// at once
bool TestNumberOfNonconvexCuts()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_nonconvex_cuts_");
    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset", 0);
    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Termination.IterationLimit", 20);
    solver->updateSetting("Termination.TimeLimit", 10.0);

    if(!solver->setProblem("data/ex1252a.osil"))
    {
        std::cout << "  FAILED: could not read ex1252a.osil." << std::endl;
        return (false);
    }

    int addedCuts = 0;

    if(!registerInfeasibleCutCallback(solver, 2, addedCuts))
        return (false);

    solver->solveProblem();

    auto lines = ReadCSVFile(debugDirectory + "/iterations.csv");
    int numberOfResets = 0;
    int maxCutsBeforeReset = 0;

    if(lines.empty() || lines.front().size() != 21 || lines.front()[20] != "nonconvex_cuts")
        fail("iterations.csv does not have the column nonconvex_cuts.");

    for(size_t i = 1; i < lines.size(); i++)
    {
        auto& line = lines[i];

        // The minimax problem of the interior point search is not the dual problem
        if(line.size() == 21 && line[5] == "interior point" && line[20].empty())
            continue;

        if(line.size() != 21 || line[20].empty())
        {
            fail(fmt::format("line {} does not have the number of cuts of nonconvex constraints.", i));
            continue;
        }

        int cuts = std::stoi(line[20]);

        if(line[4] == "REP-RESET")
        {
            numberOfResets++;

            if(cuts != 0)
                fail(fmt::format("the removal of the cuts on line {} leaves {} cuts.", i, cuts));
        }
        else if(numberOfResets == 0)
        {
            maxCutsBeforeReset = std::max(maxCutsBeforeReset, cuts);
        }
    }

    std::cout << "  " << addedCuts << " infeasible cuts added, " << numberOfResets << " cut removals, at most "
              << maxCutsBeforeReset << " cuts of nonconvex constraints before the first." << std::endl;

    if(numberOfResets == 0)
        fail("the cuts of the nonconvex constraints were not removed.");

    if(maxCutsBeforeReset == 0)
        fail("no row before the first removal has cuts of nonconvex constraints.");

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// Problems solved one after the other on one solver are each solved from the start: the primal solutions, bounds,
// iterations and the bound history of an earlier problem are not kept when a new problem is set
bool TestSolvingSeveralProblems()
{
    bool passed = true;

    auto expect = [&passed](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  FAILED: " << message << std::endl;
            passed = false;
        }
    };

    auto solver = createTestSolver();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    auto env = solver->getEnvironment();

    // A new problem has no primal solution, no bounds and no iterations before it is solved
    auto checkNewProblem = [&](const std::string& name)
    {
        expect(!env->results->hasPrimalSolution() && !solver->hasPrimalSolution(),
            "the primal solutions of an earlier problem are kept for " + name);
        expect(std::abs(env->results->getPrimalBound()) == SHOT_DBL_MAX,
            fmt::format("{} has the primal bound {} of an earlier problem", name, env->results->getPrimalBound()));
        expect(std::abs(env->results->getGlobalDualBound()) == SHOT_DBL_MAX,
            fmt::format(
                "{} has the global dual bound {} of an earlier problem", name, env->results->getGlobalDualBound()));
        expect(env->results->getNumberOfIterations() == 0, "the iterations of an earlier problem are kept for " + name);

        bool hasEarlierPrimal
            = std::any_of(env->results->boundHistory.getEvents().begin(), env->results->boundHistory.getEvents().end(),
                [](const BoundHistoryEvent& event) { return (std::abs(event.primalBound) < SHOT_DBL_MAX); });
        expect(!hasEarlierPrimal, "the bound history of " + name + " has the primal bound of an earlier problem");
    };

    auto checkSolved = [&](const std::string& name, double optimum)
    {
        expect(solver->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal, name + " is not solved");
        expect(std::abs(solver->getPrimalBound() - optimum) <= 1e-3 * std::max(1.0, std::abs(optimum)),
            fmt::format("the primal bound {} of {} is not its optimum {}", solver->getPrimalBound(), name, optimum));
        expect(std::abs(solver->getGlobalDualBound() - optimum) <= 1e-3 * std::max(1.0, std::abs(optimum)),
            fmt::format("the dual bound {} of {} is not its optimum {}", solver->getGlobalDualBound(), name, optimum));
    };

    // A problem from a file, a problem given as an object and the first problem again, the last to see that a second
    // solve of the same problem ends
    if(!solver->setProblem("data/synthes1.osil") || !solver->solveProblem())
    {
        std::cout << "  FAILED: could not solve synthes1.osil." << std::endl;
        return (false);
    }

    checkSolved("synthes1", 6.0097589);

    if(!solver->setProblem(MakeEx1223bProblem(env)))
    {
        std::cout << "  FAILED: could not set ex1223b after synthes1." << std::endl;
        return (false);
    }

    checkNewProblem("ex1223b");

    if(!solver->solveProblem())
    {
        std::cout << "  FAILED: could not solve ex1223b after synthes1." << std::endl;
        return (false);
    }

    checkSolved("ex1223b", 4.5795824);

    if(!solver->setProblem("data/synthes1.osil"))
    {
        std::cout << "  FAILED: could not set synthes1.osil again." << std::endl;
        return (false);
    }

    checkNewProblem("synthes1 set again");

    if(!solver->solveProblem())
    {
        std::cout << "  FAILED: could not solve synthes1.osil again." << std::endl;
        return (false);
    }

    checkSolved("synthes1 solved again", 6.0097589);

    return passed;
}

// A known solution given as the reference solution is checked against the bounds, the reformulated problem, the cuts,
// the dual bound and the result, and none of them cuts it off. An incomplete or infeasible reference is not checked.
// A bound and a cut that exclude the reference are found, the first with the stage, the technique and the variable,
// and Output.Debug.StopOnReferenceViolation stops SHOT with an error there.
bool TestReferenceSolution()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto directory = Utilities::createTemporaryDirectory("SHOT_reference_solution_");
    auto problemFile = std::string("data/tls2.osil");

    // The optimal solution of the problem is the reference
    VectorDouble solution;
    VectorString names;

    {
        auto solver = createTestSolver();
        solver->updateSetting("Termination.TimeLimit", 60.0);

        if(!solver->setProblem(problemFile))
            return (false);

        solver->solveProblem();

        auto env = solver->getEnvironment();

        if(!env->results->hasPrimalSolution())
        {
            fail("the problem has no solution to use as the reference.");
            return (false);
        }

        solution = env->results->primalSolution;

        for(auto& V : env->problem->allVariables)
            names.push_back(V->name);
    }

    auto writeReference = [&](const std::string& filename, const VectorDouble& values, size_t numberOfValues)
    {
        std::ofstream file(filename);
        file << "# The optimal solution\n" << std::setprecision(17);

        for(size_t i = 0; i < numberOfValues; i++)
            file << names[i] << ' ' << values[i] << '\n';
    };

    auto referenceFile = directory + "/reference.txt";
    writeReference(referenceFile, solution, solution.size());

    auto printStages = [](const std::shared_ptr<ReferenceSolution>& reference)
    {
        std::cout << "  Reference " << reference->getStatus() << ": " << reference->getStatusDescription() << '\n';

        for(auto& [name, stage] : reference->getStages())
        {
            std::cout << "    " << name << ": " << stage.numberOfChecks << " checks, " << stage.numberOfViolations
                      << " violations, " << stage.numberOfSuspiciousViolations << " suspicious, "
                      << stage.numberOfSkippedChecks << " skipped" << (stage.firstViolation.empty() ? "" : ": ")
                      << stage.firstViolation << '\n';
        }
    };

    auto getStage = [](const std::shared_ptr<ReferenceSolution>& reference, const std::string& name)
    {
        auto stage = reference->getStages().find(name);
        return (stage == reference->getStages().end() ? ReferenceSolution::Stage() : stage->second);
    };

    // No stage cuts off the optimal solution, and the run record has the checks
    {
        auto debugDirectory = directory + "/debug";
        auto solver = createTestSolver();
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting("Output.Debug.Enable", true);
        solver->updateSetting("Output.Debug.Path", debugDirectory);
        solver->updateSetting("Output.Debug.ReferenceSolution", referenceFile);

        if(!solver->setProblem(problemFile))
            return (false);

        solver->solveProblem();

        auto reference = getReferenceSolution(solver->getEnvironment());
        printStages(reference);

        if(!reference->isActive() || !reference->isLifted())
            fail("the optimal solution is not checked, or not lifted to the reformulated problem.");

        for(auto& name : { "bounds", "reformulation", "cuts", "dual bound" })
        {
            auto stage = getStage(reference, name);

            if(stage.numberOfChecks <= 0 || stage.numberOfViolations > 0 || stage.numberOfSuspiciousViolations > 0)
                fail(std::string("the stage ") + name + " is not checked, or cuts off the optimal solution.");
        }

        std::ifstream file(debugDirectory + "/summary.json");
        auto record = nlohmann::json::parse(file, nullptr, false);

        if(record.is_discarded() || !record.contains("runs") || record["runs"].empty())
            fail("there is no run record.");
        else
        {
            auto checks = record["runs"].back()["reference_solution"];

            if(checks.value("status", "") != "valid" || !checks["stages"].contains("cuts")
                || checks["stages"]["cuts"].value("violations", -1) != 0)
            {
                fail("the run record does not have the checks of the reference.");
            }
        }

        // The evaluation of the reference, with a line per variable of the original problem with the input and the
        // current bounds, and the reformulated problem
        auto lines = ReadTextLines(debugDirectory + "/reference_evaluation.csv");
        auto countLines = [&lines](const std::string& start)
        {
            return (std::count_if(
                lines.begin(), lines.end(), [&start](const std::string& line) { return (line.rfind(start, 0) == 0); }));
        };

        auto numberOfVariables = static_cast<long>(solver->getEnvironment()->problem->allVariables.size());

        if(lines.empty() || lines.front() != "problem,kind,name,value,lower,upper,violation"
            || countLines("original,objective,") != 1 || countLines("original,variable,") != numberOfVariables
            || countLines("original,current bounds,") != numberOfVariables || countLines("reformulated,objective,") != 1
            || countLines("reformulated,constraint,") <= 0)
        {
            fail("reference_evaluation.csv does not have the evaluation of the reference.");
        }
    }

    // An incomplete or infeasible reference is not checked
    {
        auto incompleteFile = directory + "/incomplete.txt";
        writeReference(incompleteFile, solution, solution.size() - 1);

        auto infeasibleFile = directory + "/infeasible.txt";
        auto infeasible = solution;

        for(auto& value : infeasible)
            value += 0.25;

        writeReference(infeasibleFile, infeasible, infeasible.size());

        for(auto& [filename, expectedStatus] : std::vector<std::pair<std::string, std::string>> {
                { incompleteFile, "unreadable" }, { infeasibleFile, "invalid" } })
        {
            auto solver = createTestSolver();
            solver->updateSetting("Output.Debug.ReferenceSolution", filename);

            if(!solver->setProblem(problemFile))
                return (false);

            auto reference = getReferenceSolution(solver->getEnvironment());
            printStages(reference);

            if(reference->getStatus() != expectedStatus || reference->isActive() || !reference->getStages().empty())
                fail("the reference " + filename + " is checked, or does not have the status " + expectedStatus + ".");
        }
    }

    // A bound that excludes the reference stops SHOT at the stage of the bounds
    {
        auto solver = createTestSolver();
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting("Output.Debug.ReferenceSolution", referenceFile);
        solver->updateSetting("Output.Debug.StopOnReferenceViolation", true);

        std::string excludedVariable;

        solver->registerCallback<BoundTighteningContext>(
            [&](BoundTighteningContext& context)
            {
                if(context.isReformulatedProblem() || !excludedVariable.empty())
                    return;

                // A binary variable that is not fixed is fixed at the other value than in the reference
                auto& lowerBounds = context.getVariableLowerBounds();
                auto& upperBounds = context.getVariableUpperBounds();

                for(size_t i = 0; i < solution.size(); i++)
                {
                    if(lowerBounds[i] == 0.0 && upperBounds[i] == 1.0 && names[i][0] == 'b')
                    {
                        double value = 1.0 - std::round(solution[i]);
                        context.setVariableBounds(static_cast<int>(i), value, value);
                        excludedVariable = names[i];
                        return;
                    }
                }
            });

        if(!solver->setProblem(problemFile))
            return (false);

        solver->solveProblem();

        auto env = solver->getEnvironment();
        auto reference = getReferenceSolution(env);
        printStages(reference);

        std::cout << "  Termination: " << env->results->terminationReasonDescription << '\n';

        auto stage = getStage(reference, "bounds");

        // The bounds that follow from it are counted as well, but only the first is described
        if(excludedVariable.empty() || stage.numberOfViolations < 1
            || stage.firstViolation.find(excludedVariable) == std::string::npos
            || stage.firstViolation.find("BoundTightening callback") == std::string::npos)
        {
            fail("the bound that excludes the reference is not found with its stage and variable.");
        }

        if(!reference->isStopped() || env->results->terminationReason != E_TerminationReason::Error
            || env->results->terminationReasonDescription.find("reference solution is cut off at the stage bounds")
                == std::string::npos)
        {
            fail("SHOT does not stop with an error at the bound that excludes the reference.");
        }
    }

    // A cut that excludes the reference is found, and the dual bound that passes the objective value of the reference
    {
        auto solver = createTestSolver();
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
        solver->updateSetting("Output.Debug.ReferenceSolution", referenceFile);

        auto debugDirectory = directory + "/debugcut";
        solver->updateSetting("Output.Debug.Enable", true);
        solver->updateSetting("Output.Debug.Path", debugDirectory);

        bool isCutAdded = false;

        // The first continuous variable is larger than in the reference
        size_t index = 0;

        while(index < names.size() && names[index][0] != 'x')
            index++;

        solver->registerCallback<HyperplaneSelectionContext>(
            [&](HyperplaneSelectionContext& context)
            {
                if(isCutAdded)
                    return;

                ExternalHyperplane hyperplane;
                hyperplane.variableIndexes = { static_cast<int>(index) };
                hyperplane.variableCoefficients = { -1.0 };
                hyperplane.rhsValue = -(solution[index] + 1.0);
                hyperplane.isGlobal = true;
                hyperplane.description = "excluding";
                hyperplane.source = E_HyperplaneSource::External;

                context.addHyperplane(hyperplane);
                isCutAdded = true;
            });

        if(!solver->setProblem(problemFile))
            return (false);

        solver->solveProblem();

        auto reference = getReferenceSolution(solver->getEnvironment());
        printStages(reference);

        auto stage = getStage(reference, "cuts");

        if(!isCutAdded || stage.numberOfViolations != 1 || stage.firstViolation.find("external") != 0
            || stage.firstViolation.find("excluding") == std::string::npos)
        {
            fail("the cut that excludes the reference is not found.");
        }

        // The violation names the row of the cut in the first MIP problem with it
        std::string prefix = "external cut ";
        auto cutName
            = stage.firstViolation.substr(prefix.size(), stage.firstViolation.find(' ', prefix.size()) - prefix.size());
        auto fileStart = stage.firstViolation.find("first in ");
        auto fileEnd = stage.firstViolation.find(')', fileStart);

        if(fileStart == std::string::npos || fileEnd == std::string::npos)
            fail("the violation does not name the MIP problem with the cut.");
        else
        {
            fileStart += std::string("first in ").size();
            auto problemLines
                = ReadTextLines(debugDirectory + "/" + stage.firstViolation.substr(fileStart, fileEnd - fileStart));

            // Cplex writes the rows as name#index
            auto isRow = [&cutName](const std::string& line)
            {
                auto first = line.find_first_not_of(' ');
                auto next = first + cutName.size();

                return (first != std::string::npos && line.compare(first, cutName.size(), cutName) == 0
                    && next < line.size() && (line[next] == ':' || line[next] == '#'));
            };

            if(std::none_of(problemLines.begin(), problemLines.end(), isRow))
                fail("the MIP problem that the violation names does not have the cut " + cutName + ".");
        }

        if(reference->isStopped())
            fail("SHOT stops without Output.Debug.StopOnReferenceViolation.");
    }

    std::error_code error;
    fs::filesystem::remove_all(directory, error);

    return (passed);
}

// The GAMS solve trace has its header, a start and an end line, a line for each change of the primal bound and lines at
// the time frequency, with increasing line numbers, nodes and times
bool TestSolveTrace()
{
    bool passed = true;

    auto expect = [&passed](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  FAILED: " << message << std::endl;
            passed = false;
        }
    };

    for(double timeFrequency : { 0.0, 0.01 })
    {
        std::string fileName = "solve_trace_test.trc";
        std::remove(fileName.c_str());

        auto solver = createTestSolver();
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Output.SolveTrace.Path", fileName);
        solver->updateSetting("Output.SolveTrace.TimeFrequency", timeFrequency);
        auto env = solver->getEnvironment();

        if(!solver->setProblem("data/tls2.osil") || !solver->solveProblem())
        {
            std::cout << "  FAILED: could not solve tls2.osil." << std::endl;
            return (false);
        }

        std::ifstream file(fileName);
        VectorString lines;
        std::string line;

        while(std::getline(file, line))
            lines.push_back(line);

        file.close();
        std::remove(fileName.c_str());

        if(lines.size() < 5)
        {
            std::cout << "  FAILED: the solve trace has only " << lines.size() << " lines." << std::endl;
            return (false);
        }

        expect(lines[0].rfind("* solvetrace file " + fileName + ": ID = SHOT Instance = ", 0) == 0,
            "the first line of the solve trace is " + lines[0]);
        expect(lines[1] == "* fields are lineNum, seriesID, node, seconds, bestFound, bestBound",
            "the second line of the solve trace is " + lines[1]);
        expect(lines.back() == "* solvetrace file closed", "the last line of the solve trace is " + lines.back());

        auto& events = env->results->boundHistory.getEvents();
        int primalChanges = 0;

        // A primal bound that has not been set and the largest double are both missing
        auto isMissing = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };

        for(size_t i = 1; i < events.size(); i++)
        {
            if(events[i].primalBound != events[i - 1].primalBound
                && !(isMissing(events[i].primalBound) && isMissing(events[i - 1].primalBound)))
                primalChanges++;
        }

        int incumbentLines = 0;
        int timeLines = 0;
        long long previousNodes = 0;
        double previousTime = 0.0;
        VectorString lastFields;

        for(size_t i = 2; i + 1 < lines.size(); i++)
        {
            VectorString fields;
            std::stringstream stream(lines[i]);
            std::string field;

            while(std::getline(stream, field, ','))
                fields.push_back(field.substr(field.find_first_not_of(' ')));

            if(fields.size() != 6)
            {
                expect(false, "the line " + lines[i] + " does not have 6 fields");
                continue;
            }

            std::string seriesID = fields[1];
            long long nodes = std::stoll(fields[2]);
            double lineTime = std::stod(fields[3]);

            expect(std::stoi(fields[0]) == static_cast<int>(i) - 1, "the line number is wrong in " + lines[i]);
            expect((i == 2) == (seriesID == "S"), "the start line is not the first one at " + lines[i]);
            expect((i + 2 == lines.size()) == (seriesID == "E"), "the end line is not the last one at " + lines[i]);
            expect(nodes >= previousNodes && lineTime >= previousTime, "the nodes or times decrease at " + lines[i]);

            if(seriesID == "I")
                incumbentLines++;
            else if(seriesID == "T")
                timeLines++;

            previousNodes = nodes;
            previousTime = lineTime;
            lastFields = fields;
        }

        expect(incumbentLines == primalChanges,
            fmt::format("the solve trace has {} incumbent lines for {} changes of the primal bound", incumbentLines,
                primalChanges));

        double startTime = events.empty() ? 0.0 : events.front().time;
        double endTime = env->results->boundHistory.getEndTime();

        if(timeFrequency == 0.0)
            expect(timeLines == 0, fmt::format("the solve trace has {} time lines without a frequency", timeLines));
        else if(endTime - startTime > 2 * timeFrequency)
            expect(timeLines > 0, "the solve trace has no time lines");

        if(lastFields.size() == 6)
        {
            double primalBound = std::stod(lastFields[4]);
            double dualBound = std::stod(lastFields[5]);

            expect(std::abs(primalBound - env->results->getPrimalBound()) <= 1e-8 * std::max(1.0, std::abs(primalBound))
                    && std::abs(dualBound - env->results->getGlobalDualBound())
                        <= 1e-8 * std::max(1.0, std::abs(dualBound)),
                "the end line " + lines[lines.size() - 2] + " does not have the final bounds");
        }
    }

    // Primal bounds that differ only after the tenth significant digit, e.g., when a solution with the same objective
    // value up to rounding replaces another one, give incumbent lines with different values that read back exactly
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        auto& history = env->results->boundHistory;

        VectorDouble primalBounds = { 1234567.4865412531, 1234567.4865535652, 1234567.4865412531 };
        double dualBound = 1234569.9421678329;

        history.clear();
        history.record(1.0, SHOT_DBL_MAX, SHOT_DBL_MIN, SHOT_DBL_MIN, 0);

        for(size_t i = 0; i < primalBounds.size(); i++)
            history.record(2.0 + i, primalBounds[i], dualBound, dualBound, 1);

        history.finish(10.0);

        std::stringstream trace(env->results->getSolveTrace("solve_trace_test.trc", 0.0));
        std::string line;
        size_t incumbentLines = 0;

        while(std::getline(trace, line))
        {
            VectorString fields;
            std::stringstream stream(line);
            std::string field;

            while(std::getline(stream, field, ','))
                fields.push_back(field.substr(field.find_first_not_of(' ')));

            if(fields.size() != 6 || fields[1] != "I")
                continue;

            if(incumbentLines < primalBounds.size())
            {
                expect(std::stod(fields[4]) == primalBounds[incumbentLines] && std::stod(fields[5]) == dualBound,
                    fmt::format("the incumbent line {} does not have the bounds {} and {}", line,
                        primalBounds[incumbentLines], dualBound));
            }

            incumbentLines++;
        }

        expect(incumbentLines == primalBounds.size(),
            fmt::format("the solve trace has {} incumbent lines for {} close primal bounds", incumbentLines,
                primalBounds.size()));
    }

    return passed;
}

// A solve in debug mode writes every row of the iteration table to iterations.csv, also the rows that the console
// hides, and the run record has the result, the presolve and reformulation summaries, the iteration rows and the timers
bool TestResultsAndIterations()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_results_");
    auto solver = createTestSolver();

    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);
    solver->updateSetting("Termination.TimeLimit", 60.0);

    // The console shows only the rows where a bound changes, so that some rows are hidden
    solver->updateSetting(
        "Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::ObjectiveGapUpdates));

    if(!solver->setProblem("data/tls2.osil"))
        return (false);

    solver->solveProblem();

    auto env = solver->getEnvironment();
    auto lines = ReadCSVFile(debugDirectory + "/iterations.csv");
    int numberOfRows = static_cast<int>(lines.size()) - 1;
    int numberOfHiddenRows = 0;
    int numberOfDualRows = 0;

    if(lines.empty() || lines.front().size() != 21 || lines.front()[0] != "run"
        || lines.front()[20] != "nonconvex_cuts")
        fail("iterations.csv does not have its header.");

    for(int i = 1; i <= numberOfRows; i++)
    {
        auto& line = lines[i];
        auto number = std::to_string(i);

        if(line.size() != 21 || line[0] != "1" || line[1] != number)
        {
            fail("line " + number + " does not have its fields or its number.");
            continue;
        }

        if(line[6] == "false")
            numberOfHiddenRows++;

        if(line[5] == "dual solution" || line[5] == "dual callback")
        {
            numberOfDualRows++;

            if(std::stoi(line[2]) > env->results->getNumberOfIterations())
                fail("the row on line " + number + " has an iteration after the last one.");
        }
    }

    std::cout << "  " << numberOfRows << " rows, " << numberOfHiddenRows << " hidden and " << numberOfDualRows
              << " of the dual problems\n";

    if(numberOfDualRows <= 0 || numberOfHiddenRows <= 0)
        fail("iterations.csv does not have the rows of the dual problems, or no hidden rows.");

    std::ifstream file(debugDirectory + "/summary.json");
    auto record = nlohmann::json::parse(file, nullptr, false);

    if(record.is_discarded() || !record.contains("runs") || record["runs"].empty())
        fail("there is no run record.");
    else
    {
        auto run = record["runs"].back();
        auto result = run["result"];

        std::cout << "  Result: " << result.dump().substr(0, 300) << "...\n";

        if(result.value("termination_reason", "") != "AbsoluteGap"
            && result.value("termination_reason", "") != "RelativeGap")
        {
            fail("the result does not have the termination reason.");
        }

        if(result.value("model_status", "") != "OptimalGlobal"
            || result.value("iterations", -1) != env->results->getNumberOfIterations()
            || result["dual_problems"].value("total", -1) != env->solutionStatistics.getNumberOfTotalDualProblems())
        {
            fail("the result does not have the status, the iterations or the dual problems.");
        }

        auto rows = run["iteration_rows"];

        if(rows.value("rows", -1) != numberOfRows || rows.value("hidden", -1) != numberOfHiddenRows)
            fail("the run record does not count the rows of iterations.csv.");

        int numberOfTransformations = 0;

        for(auto& [type, count] : env->results->auxiliaryVariablesIntroduced)
            numberOfTransformations += count;

        if(run["reformulation"].value("transformations", -1) != numberOfTransformations)
            fail("the run record does not have the transformations of the reformulation.");

        if(!run["presolve"]["original"].value("performed", false) || run["presolve"]["original"]["steps"].empty())
            fail("the run record does not have the presolve steps.");

        if(run["timers"].value("Total", 0.0) <= 0.0 || run["timers"].size() != env->timing->timers.size())
            fail("the run record does not have the timers.");
    }

    solver.reset();

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// A known solution is checked through presolve: it is lifted past a substitution, an edit that only keeps some optimal
// solutions makes its violations and those that follow suspicious, unless it keeps all of them and the reference is
// given as optimal, and a constraint that cuts it off is found with the presolve step and edit that added it. A
// reference that is given as optimal but is not is found with the primal bound.
bool TestReferenceSolutionPresolve()
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED: " << message << '\n';
        passed = false;
    };

    auto directory = Utilities::createTemporaryDirectory("SHOT_reference_presolve_");

    // A feasible point that is not optimal, with w = 0.5, which presolve fixes at 0 since w only makes the objective
    // worse, while z = x is substituted
    auto referenceFile = directory + "/reference.txt";

    {
        std::ofstream file(referenceFile);
        file << "x 0\ny 0\nz 0\nw 0.5\n";
    }

    // The optimal solution, with y on the boundary of y^2 + exp(x) <= 5
    auto optimalFile = directory + "/optimal.txt";

    {
        std::ofstream file(optimalFile);
        file << std::setprecision(17) << "x -3\ny " << -std::sqrt(5.0 - std::exp(-3.0)) << "\nz -3\nw 0\n";
    }

    auto printStages = [](const std::shared_ptr<ReferenceSolution>& reference)
    {
        std::cout << "  Reference " << reference->getStatus() << ": " << reference->getStatusDescription() << '\n';

        for(auto& [name, stage] : reference->getStages())
        {
            std::cout << "    " << name << ": " << stage.numberOfChecks << " checks, " << stage.numberOfViolations
                      << " violations, " << stage.numberOfSuspiciousViolations << " suspicious, "
                      << stage.numberOfSkippedChecks << " skipped"
                      << (stage.firstViolationClass.empty() ? "" : " (" + stage.firstViolationClass + ")")
                      << (stage.firstViolation.empty() ? "" : ": ") << stage.firstViolation << '\n';
        }
    };

    auto getStage = [](const std::shared_ptr<ReferenceSolution>& reference, const std::string& name)
    {
        auto stage = reference->getStages().find(name);
        return (stage == reference->getStages().end() ? ReferenceSolution::Stage() : stage->second);
    };

    // The optimal solution has x = z = -3, y = -sqrt(5 - exp(-3)) and w = 0. The callback adds y <= -1, which every
    // optimal solution fulfills but the first reference does not, or y >= -1, with the guarantee given. Without
    // monotonicity, no reduction of SHOT excludes the reference before.
    auto solve = [&](const std::string& file, std::optional<E_PresolveReductionClass> guarantee, bool isOptimal,
                     bool isUpperBound = true)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting("Output.Debug.ReferenceSolution", file);
        solver->updateSetting("Output.Debug.ReferenceSolutionIsOptimal", isOptimal);

        if(guarantee)
        {
            auto reductionClass = *guarantee;
            solver->updateSetting("Presolve.Monotonicity.Use", false);

            solver->registerCallback<PresolveContext>(
                [reductionClass, isUpperBound](PresolveContext& context)
                {
                    if(context.getRound() == 1)
                    {
                        context.addLinearConstraint({ 1 }, { 1.0 }, isUpperBound ? SHOT_DBL_MIN : -1.0,
                            isUpperBound ? -1.0 : SHOT_DBL_MAX, reductionClass);
                    }
                });
        }

        if(!solver->setProblem(MakePresolveCallbackProblem(solver->getEnvironment())))
            solver.reset();
        else
            solver->solveProblem();

        return (solver);
    };

    // No stage cuts off the reference: it is lifted past the substitution, and the fixings of x and w only keep some
    // optimal solutions, so the bounds and the reformulated problem that exclude the reference are suspicious
    {
        auto solver = solve(referenceFile, std::nullopt, false);

        if(!solver)
            return (false);

        auto reference = getReferenceSolution(solver->getEnvironment());
        printStages(reference);

        if(!solver->getEnvironment()->presolvedProblem->hasEliminatedVariables())
            fail("presolve does not substitute z = x.");

        if(!reference->isActive() || !reference->isLifted())
            fail("the reference is not lifted to the reformulated problem past the substitution.");

        for(auto& [name, stage] : reference->getStages())
        {
            if(stage.numberOfViolations > 0)
                fail("the stage " + name + " cuts off the reference.");
        }

        for(auto& name : { "presolve", "dual bound", "termination" })
        {
            if(getStage(reference, name).numberOfChecks <= 0)
                fail(std::string("the stage ") + name + " is not checked.");
        }

        for(auto& name : { "bounds", "reformulation" })
        {
            if(getStage(reference, name).numberOfSuspiciousViolations <= 0)
                fail(std::string("the fixings are not suspicious violations at the stage ") + name + ".");
        }
    }

    // A constraint that is to keep every feasible point is a violation of the step that adds it, and an equal one that
    // only keeps some optimal solutions is suspicious, as are the bounds that follow from it
    {
        auto solver = solve(referenceFile, E_PresolveReductionClass::Equivalent, false);

        if(!solver)
            return (false);

        auto reference = getReferenceSolution(solver->getEnvironment());
        printStages(reference);

        auto stage = getStage(reference, "presolve");

        if(stage.numberOfViolations != 1 || stage.firstViolation.find("adds the constraint") == std::string::npos
            || stage.firstViolation.find("(equivalent)") == std::string::npos
            || stage.firstViolationClass != "equivalent")
        {
            fail("the constraint that cuts off the reference is not found with the edit that adds it.");
        }
    }

    {
        auto solver = solve(referenceFile, E_PresolveReductionClass::AllOptima, false);

        if(!solver)
            return (false);

        auto reference = getReferenceSolution(solver->getEnvironment());
        printStages(reference);

        for(auto& [name, stage] : reference->getStages())
        {
            if(stage.numberOfViolations > 0)
                fail("the stage " + name
                    + " has a violation after a constraint that only keeps some optimal solutions.");
        }

        if(getStage(reference, "presolve").numberOfSuspiciousViolations != 1)
            fail("the constraint that only keeps some optimal solutions is not a suspicious violation.");
    }

    // A constraint that keeps all optimal solutions is a violation if the reference is given as optimal, and the
    // primal bound shows that this reference is not
    {
        auto solver = solve(referenceFile, E_PresolveReductionClass::AllOptima, true);

        if(!solver)
            return (false);

        auto reference = getReferenceSolution(solver->getEnvironment());
        printStages(reference);

        auto stage = getStage(reference, "presolve");

        if(stage.numberOfViolations != 1 || stage.firstViolationClass != "all optima")
            fail("the constraint that keeps all optimal solutions is not a violation of an optimal reference.");

        if(reference->getOptimalityDisproof().empty())
            fail("the primal bound does not show that the reference is not optimal.");
    }

    // An optimal reference that a constraint cuts off, which is to keep all optimal solutions, is a violation, and
    // SHOT finds no better solution
    {
        auto solver = solve(optimalFile, E_PresolveReductionClass::AllOptima, true, false);

        if(!solver)
            return (false);

        auto reference = getReferenceSolution(solver->getEnvironment());
        printStages(reference);

        if(!reference->isActive())
            fail("the optimal reference is not feasible.");

        auto stage = getStage(reference, "presolve");

        if(stage.numberOfViolations != 1 || stage.firstViolationClass != "all optima"
            || stage.firstViolation.find("the reference is given as optimal") == std::string::npos)
        {
            fail("the constraint that cuts off the optimal reference is not a violation.");
        }

        if(!reference->getOptimalityDisproof().empty())
            fail("the optimal reference is found not to be optimal: " + reference->getOptimalityDisproof());
    }

    std::error_code error;
    fs::filesystem::remove_all(directory, error);

    return (passed);
}

// A linear problem with a variable that is only in the objective, so that presolve fixes it by monotonicity to a bound
// that is not global
static ProblemPtr MakeLinearProblemWithObjectiveVariable(EnvironmentPtr env)
{
    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "linearobjectivevariable";

    auto x = std::make_shared<Variable>("x", E_VariableType::Integer, 0.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 5.0);
    problem->add({ x, y, z });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(2.0, y));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(objective);

    auto constraint = std::make_shared<LinearConstraint>("c", 2.5, SHOT_DBL_MAX);
    constraint->add(std::make_shared<LinearTerm>(1.0, x));
    constraint->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(constraint);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

// Each timer exists once, also when a strategy is selected again, the timers of a strategy are filled in for every
// problem solved on one solver, also in the run record, and no timer runs when solveProblem() has returned. A problem
// does not get the times of an earlier one, and a problem that is presolved again in solveProblem() keeps its time.
bool TestTimersOfSeveralProblems()
{
    bool passed = true;

    auto expect = [&passed](bool condition, const std::string& message)
    {
        if(!condition)
        {
            std::cout << "  FAILED: " << message << std::endl;
            passed = false;
        }
    };

    auto waitFor = [](int waitMilliseconds)
    {
        auto waitStart = std::chrono::steady_clock::now();

        while(std::chrono::steady_clock::now() - waitStart < std::chrono::milliseconds(waitMilliseconds))
        {
        }
    };

    auto checkTimers = [&](SHOT::Solver& solvedWith, const std::string& problemName)
    {
        auto timing = solvedWith.getEnvironment()->timing;
        std::set<std::string> timerNames;
        std::vector<double> elapsedTimes;

        for(auto& T : timing->timers)
        {
            expect(
                timerNames.insert(T.name).second, fmt::format("the timer {} exists twice for {}", T.name, problemName));
            elapsedTimes.push_back(T.elapsed());
        }

        // A timer that still runs counts the time until the next problem, e.g., while the caller writes the results
        waitFor(2);

        for(size_t i = 0; i < elapsedTimes.size(); i++)
        {
            expect(timing->timers[i].elapsed() == elapsedTimes[i],
                fmt::format("the timer {} runs after {} is solved", timing->timers[i].name, problemName));
        }

        expect(timing->getElapsedTime("DualStrategy") > 0.0, "the dual strategy has no time for " + problemName);

        auto osrl = solvedWith.getResultsOSrL();
        int occurrences = 0;

        for(auto position = osrl.find("type=\"DualStrategy\""); position != std::string::npos;
            position = osrl.find("type=\"DualStrategy\"", position + 1))
        {
            occurrences++;
        }

        expect(occurrences == 1,
            fmt::format("the dual strategy is {} times in the results of {}", occurrences, problemName));
    };

    auto debugDirectory = Utilities::createTemporaryDirectory("SHOT_timers_");

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Output.Debug.Enable", true);
    solver->updateSetting("Output.Debug.Path", debugDirectory);

    // A problem from a file, solved twice, since setting a problem selects the strategy again
    for(int run = 1; run <= 2; run++)
    {
        auto runName = fmt::format("synthes1 in run {}", run);

        if(!solver->setProblem("data/synthes1.osil") || !solver->solveProblem())
        {
            std::cout << "  FAILED: could not solve " << runName << "." << std::endl;
            return (false);
        }

        checkTimers(*solver, runName);
    }

    // A problem given as an object has no problem initialization, also after problems read from files, and its
    // solution time then starts when it is set
    if(!solver->setProblem(MakeEx1223bProblem(env)))
    {
        std::cout << "  FAILED: could not set ex1223b." << std::endl;
        return (false);
    }

    expect(env->timing->getElapsedTime("ProblemInitialization") == 0.0,
        fmt::format("ex1223b has the problem initialization time {} of an earlier problem",
            env->timing->getElapsedTime("ProblemInitialization")));

    if(!solver->solveProblem())
    {
        std::cout << "  FAILED: could not solve ex1223b." << std::endl;
        return (false);
    }

    checkTimers(*solver, "ex1223b");

    // The strategy is selected again in solveProblem() when a cut callback is removed after the problem is set, since
    // the linear problem is then solved directly
    auto cutHandle = solver->registerCallback<HyperplaneSelectionContext>([](HyperplaneSelectionContext&) { });

    if(!solver->setProblem(MakeLinearProblemWithObjectiveVariable(env)) || !solver->removeCallback(cutHandle)
        || !solver->solveProblem())
    {
        std::cout << "  FAILED: could not solve the linear problem after removing the cut callback." << std::endl;
        return (false);
    }

    expect(env->results->usedSolutionStrategy == E_SolutionStrategy::MILP,
        "the linear problem is not solved directly after the cut callback is removed");
    checkTimers(*solver, "the linear problem without the cut callback");

    // The run record has the timers of every run, each with its own time
    std::ifstream recordFile(debugDirectory + "/summary.json");
    auto record = nlohmann::json::parse(recordFile, nullptr, false);

    if(record.is_discarded() || !record.contains("runs") || record["runs"].size() != 4)
    {
        std::cout << "  FAILED: the run record in " << debugDirectory << " does not have four runs." << std::endl;
        passed = false;
    }
    else
    {
        for(auto& run : record["runs"])
        {
            expect(run.contains("timers") && run["timers"].value("DualStrategy", 0.0) > 0.0,
                fmt::format("the run record has no time of the dual strategy in run {}", run.value("number", 0)));
        }
    }

    recordFile.close();

    // A cut callback registered after the problem is set makes solveProblem() presolve the problem again, which is
    // the same run, so the time of the first presolve, here mostly spent in the presolve callback, is kept. The
    // solution time of a problem given as an object starts when it is set if no earlier problem was read, so a solver
    // of its own is used.
    auto presolveSolver = createTestSolver();
    auto presolveEnv = presolveSolver->getEnvironment();
    presolveSolver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    presolveSolver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

    int numberOfPresolveCalls = 0;
    const int presolveWait = 200;

    presolveSolver->registerCallback<PresolveContext>(
        [&](PresolveContext&)
        {
            if(numberOfPresolveCalls++ == 0)
                waitFor(presolveWait);
        });

    if(!presolveSolver->setProblem(MakeLinearProblemWithObjectiveVariable(presolveEnv)))
    {
        std::cout << "  FAILED: could not set the linear problem with the cut callback." << std::endl;
        return (false);
    }

    int numberOfFirstPresolveCalls = numberOfPresolveCalls;
    presolveSolver->registerCallback<HyperplaneSelectionContext>([](HyperplaneSelectionContext&) { });

    if(!presolveSolver->solveProblem())
    {
        std::cout << "  FAILED: could not solve the linear problem with the cut callback." << std::endl;
        return (false);
    }

    expect(numberOfFirstPresolveCalls > 0 && numberOfPresolveCalls > numberOfFirstPresolveCalls,
        "the linear problem is not presolved again in solveProblem() after the cut callback is registered");
    expect(presolveEnv->timing->getElapsedTime("Total") >= presolveWait / 1000.0,
        fmt::format("the solution time {} of the problem that is presolved again does not include the first presolve",
            presolveEnv->timing->getElapsedTime("Total")));
    checkTimers(*presolveSolver, "the linear problem presolved again");

#ifdef HAS_IPOPT
    // The NLP strategy solves fixed NLP problems for a nonconvex continuous problem, and has their timer
    auto nlpSolver = createTestSolver();
    nlpSolver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    nlpSolver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

    if(!nlpSolver->setProblem("data/instances/ampl_mp/unify_quad_expr_01.osil") || !nlpSolver->solveProblem())
    {
        std::cout << "  FAILED: could not solve unify_quad_expr_01." << std::endl;
        return (false);
    }

    expect(nlpSolver->getEnvironment()->results->usedSolutionStrategy == E_SolutionStrategy::NLP,
        "unify_quad_expr_01 is not solved with the NLP strategy");
    expect(nlpSolver->getEnvironment()->timing->getElapsedTime("PrimalBoundStrategyNLP") > 0.0,
        "the NLP strategy has no time for solving NLP problems");
    checkTimers(*nlpSolver, "unify_quad_expr_01");
#endif

    std::error_code error;
    fs::filesystem::remove_all(debugDirectory, error);

    return (passed);
}

// A problem file that cannot be read stops the problem initialization, also when the reader returns early
bool TestTimersAfterFailedProblemRead()
{
    auto problemFile = Utilities::createTemporaryDirectory("SHOT_failed_read_") + "/unknown_variable_type.osil";

    {
        std::ofstream file(problemFile);
        file << "<?xml version=\"1.0\" encoding=\"UTF-8\"?><osil xmlns=\"os.optimizationservices.org\">"
             << "<instanceHeader><name>unknown_variable_type</name></instanceHeader>"
             << "<instanceData><variables numberOfVariables=\"2\"><var name=\"x1\" ub=\"2\"/>"
             << "<var name=\"x2\" type=\"X\" ub=\"2\"/></variables></instanceData></osil>";
    }

    auto solver = createTestSolver();
    auto timing = solver->getEnvironment()->timing;

    if(solver->setProblem(problemFile))
    {
        std::cout << "  FAILED: the problem with an unknown variable type was read." << std::endl;
        return (false);
    }

    double elapsedTime = timing->getElapsedTime("ProblemInitialization");
    auto waitStart = std::chrono::steady_clock::now();

    while(std::chrono::steady_clock::now() - waitStart < std::chrono::milliseconds(2))
    {
    }

    if(timing->getElapsedTime("ProblemInitialization") != elapsedTime)
    {
        std::cout << "  FAILED: the problem initialization runs after the problem could not be read." << std::endl;
        return (false);
    }

    return (true);
}

// The optimal solutions of test instances, convex and nonconvex, with presolve substitutions and reformulations, are
// given as optimal references, and no stage of the solution process cuts them off, so that a change that cuts off a
// known optimum fails. The references are in data/references, one variable name and value per line.
bool TestReferenceSolutionOfTestInstances()
{
    bool passed = true;

    for(auto& instance : { "alan", "tls2", "synthes1", "flay02h", "windfac", "minmax" })
    {
        auto solver = createTestSolver();
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting("Output.Debug.ReferenceSolution", fmt::format("data/references/{}.txt", instance));
        solver->updateSetting("Output.Debug.ReferenceSolutionIsOptimal", true);
        solver->updateSetting("Output.Debug.StopOnReferenceViolation", true);

        if(!solver->setProblem(fmt::format("data/{}.osil", instance)))
        {
            std::cout << "  FAILED: could not read " << instance << ".\n";
            passed = false;
            continue;
        }

        solver->solveProblem();

        auto env = solver->getEnvironment();
        auto reference = getReferenceSolution(env);

        std::cout << fmt::format(
            "  {}: reference {}, {}\n", instance, reference->getStatus(), env->results->terminationReasonDescription);

        if(!reference->isActive())
        {
            std::cout << fmt::format(
                "  FAILED: the reference of {} is not checked: {}.\n", instance, reference->getStatusDescription());
            passed = false;
            continue;
        }

        for(auto& [name, stage] : reference->getStages())
        {
            if(stage.numberOfViolations > 0)
            {
                std::cout << fmt::format("  FAILED: the stage {} cuts off the optimal solution of {}: {}\n", name,
                    instance, stage.firstViolation);
                passed = false;
            }
            else if(stage.numberOfSuspiciousViolations > 0)
            {
                std::cout << fmt::format("  The stage {} has {} suspicious violations of the optimal solution of {}.\n",
                    name, stage.numberOfSuspiciousViolations, instance);
            }
        }
    }

    return (passed);
}

// The dual problem of a nonconvex problem can become infeasible and be repaired also when no reduction cuts are used
bool TestRepairWithoutReductionCuts(const std::string& filename, double optimum)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Dual.ReductionCut.Use", false);
    solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
    solver->updateSetting("Termination.TimeLimit", 60.0);
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

    if(!solver->setProblem(filename) || !solver->solveProblem())
        return (false);

    auto& statistics = env->solutionStatistics;

    if(statistics.numberOfSuccessfulDualRepairsPerformed + statistics.numberOfUnsuccessfulDualRepairsPerformed == 0)
    {
        std::cout << "The dual problem has not been repaired\n";
        return (false);
    }

    if(!solver->hasPrimalSolution() || std::abs(solver->getPrimalBound() - optimum) > 1e-2)
    {
        std::cout << "The primal bound is " << solver->getPrimalBound() << " instead of " << optimum << '\n';
        return (false);
    }

    return (true);
}

// The auxiliary variables of partitioned odd powers of negative variables must have the bounds of the powers, also when
// the problem is convex and the global strategy is not used
bool TestPartitionedNegativePowers()
{
    for(bool isMaximized : { false, true })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Termination.TimeLimit", 60.0);

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -3.2, -1.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -3.0, -0.5);
        problem->add({ x, y });

        double sign = isMaximized ? -1.0 : 1.0;
        auto objective = std::make_shared<LinearObjectiveFunction>(
            isMaximized ? E_ObjectiveFunctionDirection::Maximize : E_ObjectiveFunctionDirection::Minimize);

        for(auto& V : { x, y })
            objective->add(std::make_shared<LinearTerm>(sign, V));

        problem->add(objective);

        // -x^3 - y^3 <= 16, given with its signs reversed the second time
        auto constraint = isMaximized ? std::make_shared<NonlinearConstraint>("cubes", -16.0, SHOT_DBL_MAX)
                                      : std::make_shared<NonlinearConstraint>("cubes", SHOT_DBL_MIN, 16.0);

        for(auto& V : { x, y })
        {
            SignomialElements elements { std::make_shared<SignomialElement>(V, 3.0) };
            constraint->add(std::make_shared<SignomialTerm>(-sign, elements));
        }

        problem->add(constraint);
        problem->updateProperties();
        problem->finalize();

        // The solution is in x = y = -2
        if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "No solution has been found\n";
            return (false);
        }

        if(std::abs(solver->getPrimalBound() + 4.0 * sign) > 1e-2
            || std::abs(solver->getGlobalDualBound() + 4.0 * sign) > 1e-2)
        {
            std::cout << "The bounds are " << solver->getPrimalBound() << " and " << solver->getGlobalDualBound()
                      << " instead of " << -4.0 * sign << '\n';
            return (false);
        }
    }

    return (true);
}

// Products of integer variables and a continuous variable with a smaller domain, where only the integer variables can
// be discretized. The order of the variables must not matter.
bool TestDiscretizedIntegerFactors()
{
    for(bool isContinuousFirst : { false, true })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);
        solver->updateSetting(
            "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
        solver->updateSetting(
            "Model.Reformulation.Bilinear.IntegerFormulation", static_cast<int>(ES_ReformulateBilinearInteger::Yes));

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.3, 1.1);
        auto i = std::make_shared<Variable>("i", E_VariableType::Integer, 1.0, 8.0);
        auto j = std::make_shared<Variable>("j", E_VariableType::Integer, 1.0, 8.0);

        if(isContinuousFirst)
            problem->add({ x, i, j });
        else
            problem->add({ i, j, x });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, i));
        objective->add(std::make_shared<LinearTerm>(1.5, j));
        objective->add(std::make_shared<LinearTerm>(0.5, x));
        problem->add(objective);

        // i * x >= 3.3 and i * x + j * x >= 5
        auto first = std::make_shared<QuadraticConstraint>("first", 3.3, SHOT_DBL_MAX);
        first->add(std::make_shared<QuadraticTerm>(1.0, i, x));
        problem->add(first);

        auto second = std::make_shared<QuadraticConstraint>("second", 5.0, SHOT_DBL_MAX);
        second->add(std::make_shared<QuadraticTerm>(1.0, i, x));
        second->add(std::make_shared<QuadraticTerm>(1.0, j, x));
        problem->add(second);

        problem->updateProperties();
        problem->finalize();

        if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "No solution has been found\n";
            return (false);
        }

        // The solution is in i = 4, j = 1 and x = 1
        double optimum = 6.0;

        if(std::abs(solver->getPrimalBound() - optimum) > 1e-3
            || std::abs(solver->getGlobalDualBound() - optimum) > 1e-3)
        {
            std::cout << "The bounds are " << solver->getPrimalBound() << " and " << solver->getGlobalDualBound()
                      << " instead of " << optimum << '\n';
            return (false);
        }
    }

    return (true);
}

// The decomposition of a convex quadratic function gives squares of the integer variables with fractional coefficients.
// The auxiliary variables of these are not integers, and the optimum is cut off if they are rounded up.
bool TestScaledSquaresOfIntegers()
{
    for(auto formulation : { ES_QuadraticDecompositionFormulation::CoefficientReformulated,
            ES_QuadraticDecompositionFormulation::CoefficientRemains })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Termination.TimeLimit", 60.0);
        solver->updateSetting(
            "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
        solver->updateSetting(
            "Model.Reformulation.Quadratics.Decomposition.Formulation", static_cast<int>(formulation));

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, 0.0, 6.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Integer, 0.0, 6.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Integer, 0.0, 6.0);
        problem->add({ x, y, z });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(-5.0, x));
        objective->add(std::make_shared<LinearTerm>(-6.0, y));
        objective->add(std::make_shared<LinearTerm>(-6.0, z));
        problem->add(objective);

        // 3x^2 + 4xz + 10y^2 + 5z^2 <= 16
        auto first = std::make_shared<QuadraticConstraint>("first", SHOT_DBL_MIN, 16.0);
        first->add(std::make_shared<QuadraticTerm>(3.0, x, x));
        first->add(std::make_shared<QuadraticTerm>(4.0, x, z));
        first->add(std::make_shared<QuadraticTerm>(10.0, y, y));
        first->add(std::make_shared<QuadraticTerm>(5.0, z, z));
        problem->add(first);

        // 7x^2 - 16xy + 4xz + 15y^2 - 8yz + 15z^2 <= 52
        auto second = std::make_shared<QuadraticConstraint>("second", SHOT_DBL_MIN, 52.0);
        second->add(std::make_shared<QuadraticTerm>(7.0, x, x));
        second->add(std::make_shared<QuadraticTerm>(-16.0, x, y));
        second->add(std::make_shared<QuadraticTerm>(4.0, x, z));
        second->add(std::make_shared<QuadraticTerm>(15.0, y, y));
        second->add(std::make_shared<QuadraticTerm>(-8.0, y, z));
        second->add(std::make_shared<QuadraticTerm>(15.0, z, z));
        problem->add(second);

        problem->updateProperties();
        problem->finalize();

        if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "No solution has been found\n";
            return (false);
        }

        // The solution is in x = 0, y = 1 and z = 1
        double optimum = -12.0;

        if(std::abs(solver->getPrimalBound() - optimum) > 1e-3
            || std::abs(solver->getGlobalDualBound() - optimum) > 0.02)
        {
            std::cout << "The bounds are " << solver->getPrimalBound() << " and " << solver->getGlobalDualBound()
                      << " instead of " << optimum << '\n';
            return (false);
        }
    }

    return (true);
}

// Powers of products with a negative constant are defined where the variable is negative, but the power of the constant
// itself is not
bool TestPowersOfNegativeProducts()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.2, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, -0.5);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -2.0, -0.5);
    problem->add({ x, y, z });

    auto createProduct = [](double factor, const VariablePtr& variable)
    {
        return (std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionConstant>(factor), std::make_shared<ExpressionVariable>(variable)));
    };

    auto createPower = [](const NonlinearExpressionPtr& base, double power)
    { return (std::make_shared<ExpressionPower>(base, std::make_shared<ExpressionConstant>(power))); };

    // x + (-1.7 * y)^2.5 + x * (-1.7 * y)^1.5
    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<ExpressionSum>(createPower(createProduct(-1.7, y), 2.5),
        std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionVariable>(x), createPower(createProduct(-1.7, y), 1.5))));
    problem->add(objective);

    // (-1.3 * y)^(-1.5) + sqrt(-2 * z) + (y * z)^1.5 <= 20, where both factors of the last product are negative
    auto constraint = std::make_shared<NonlinearConstraint>("powers", SHOT_DBL_MIN, 20.0);
    constraint->add(std::make_shared<ExpressionSum>(createPower(createProduct(-1.3, y), -1.5),
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionSquareRoot>(createProduct(-2.0, z)),
            createPower(std::make_shared<ExpressionProduct>(
                            std::make_shared<ExpressionVariable>(y), std::make_shared<ExpressionVariable>(z)),
                1.5))));
    problem->add(constraint);

    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    for(auto& point : { VectorDouble { 0.5, -0.6, -1.9 }, VectorDouble { 2.0, -2.0, -0.7 } })
    {
        double objectiveValue = point[0] + std::pow(-1.7 * point[1], 2.5) + point[0] * std::pow(-1.7 * point[1], 1.5);
        double constraintValue
            = std::pow(-1.3 * point[1], -1.5) + std::sqrt(-2.0 * point[2]) + std::pow(point[1] * point[2], 1.5);

        // A comparison with a value that is not a number is false
        if(!(std::abs(problem->objectiveFunction->calculateValue(point) - objectiveValue) < 1e-9)
            || !(std::abs(constraint->calculateFunctionValue(point) - constraintValue) < 1e-9))
        {
            std::cout << "The values are " << problem->objectiveFunction->calculateValue(point) << " and "
                      << constraint->calculateFunctionValue(point) << " instead of " << objectiveValue << " and "
                      << constraintValue << '\n';
            return (false);
        }
    }

    return (true);
}

// The absolute values of functions that only differ in the exponent of a signed power must not share an auxiliary
// variable
bool TestAbsoluteValuesOfSignedPowers()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -1.0, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1.0, 3.0);
    problem->add({ x, y });

    // |signpower(x, 3) - 2| + |signpower(x, 2) - 2| + y
    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, y));
    NonlinearExpressions terms;

    for(double exponent : { 3.0, 2.0 })
    {
        terms.push_back(std::make_shared<ExpressionAbs>(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionSignPower>(std::make_shared<ExpressionVariable>(x), exponent),
            std::make_shared<ExpressionConstant>(-2.0))));
    }

    objective->add(std::make_shared<ExpressionSum>(terms));
    problem->add(objective);

    auto constraint = std::make_shared<LinearConstraint>("sum", 1.0, SHOT_DBL_MAX);
    constraint->add(std::make_shared<LinearTerm>(1.0, x));
    constraint->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(constraint);

    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Could not set the problem\n";
        return (false);
    }

    auto numberOfAbsoluteValues
        = env->reformulatedProblem->getAuxiliaryVariablesOfType(E_AuxiliaryVariableType::AbsoluteValue).size();

    if(numberOfAbsoluteValues != 2)
    {
        std::cout << "There are " << numberOfAbsoluteValues << " auxiliary variables for two absolute values\n";
        return (false);
    }

    return (CheckAuxiliaryVariableValues(
        problem, env->reformulatedProblem, { { 1.3, 0.0 }, { -0.5, 2.0 }, { 3.0, -1.0 } }));
}

// The warnings of the solution report are merged by type, kept when the problem is solved again and removed when a new
// problem is set
bool TestReportedWarnings()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Model.Variables.Integer.MaximumUpperBound", 10.0);

    // Maximize i + j, where the solution is at the maximum bound of SHOT for both variables if the upper bound is 10
    auto createProblem = [&env](double upperBound)
    {
        auto problem = std::make_shared<Problem>(env);
        auto i = std::make_shared<Variable>("i", E_VariableType::Integer, 0.0, upperBound);
        auto j = std::make_shared<Variable>("j", E_VariableType::Integer, 0.0, upperBound);
        problem->add({ i, j });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<LinearTerm>(1.0, i));
        objective->add(std::make_shared<LinearTerm>(1.0, j));
        problem->add(objective);

        auto constraint = std::make_shared<NonlinearConstraint>("c", SHOT_DBL_MIN, 1000.0);
        constraint->add(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionConstant>(0.1), std::make_shared<ExpressionVariable>(i))),
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionConstant>(0.1), std::make_shared<ExpressionVariable>(j)))));
        problem->add(constraint);

        problem->updateProperties();
        problem->finalize();
        return (problem);
    };

    if(!solver->setProblem(createProblem(10.0)))
    {
        std::cout << "Could not set the first problem\n";
        return (false);
    }

    for(int solve = 1; solve <= 2; solve++)
    {
        solver->solveProblem();
        auto warnings = solver->getWarnings();

        if(warnings.size() != 1 || warnings[0].type != E_WarningType::VariablesAtMaximumBounds
            || warnings[0].details != VectorString { "i", "j" })
        {
            std::cout << "The warnings after solve " << solve << " are not one for the variables i and j\n";
            return (false);
        }
    }

    env->output->addReportedWarning(E_WarningType::VariablesAtMaximumBounds, { "j", "k" });
    env->output->addReportedWarning(E_WarningType::InvalidDualBound);
    env->output->addReportedWarning(E_WarningType::InvalidDualBound);
    auto warnings = solver->getWarnings();

    if(warnings.size() != 2 || warnings[0].details != VectorString { "i", "j", "k" } || !warnings[1].details.empty())
    {
        std::cout << "The warnings of the same type are not merged\n";
        return (false);
    }

    if(!solver->setProblem(createProblem(9.0)))
    {
        std::cout << "Could not set the second problem\n";
        return (false);
    }

    solver->solveProblem();

    if(!solver->getWarnings().empty())
    {
        std::cout << "There are warnings for a problem without any\n";
        return (false);
    }

    // The priority of a MIP solver that SHOT has selected instead of one that is not available
    solver->updateSetting(
        "Dual.MIP.Solver", solver->getSetting<int>("Dual.MIP.Solver"), E_SettingPriority::SolverCompatibility);

    if(!solver->setProblem(createProblem(9.0)))
    {
        std::cout << "Could not set the third problem\n";
        return (false);
    }

    warnings = solver->getWarnings();

    if(warnings.size() != 1 || warnings[0].type != E_WarningType::MIPSolverReplaced || warnings[0].details.size() != 1)
    {
        std::cout << "There is no warning with the name of the MIP solver used instead\n";
        return (false);
    }

    return (true);
}

// The dual problem of a problem with a nonlinear objective function and no variable bounds is unbounded until there are
// cuts for the objective function, which does not mean that the problem is
bool TestUnboundedRelaxation()
{
    for(auto direction : { E_ObjectiveFunctionDirection::Minimize, E_ObjectiveFunctionDirection::Maximize })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 2.0);
        solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
        problem->add({ x, y, z });

        // Minimize x^4 + y^4 + z^4 + 2 * x * y * z, or maximize the negative of it. The optimal value is -1/16, e.g.,
        // in
        // (-0.5, 0.5, 0.5), but the bounds of the terms do not show that the function is bounded.
        double sign = (direction == E_ObjectiveFunctionDirection::Minimize) ? 1.0 : -1.0;

        auto objective = std::make_shared<NonlinearObjectiveFunction>(direction);

        for(auto& V : { x, y, z })
            objective->add(std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(sign),
                std::make_shared<ExpressionPower>(
                    std::make_shared<ExpressionVariable>(V), std::make_shared<ExpressionConstant>(4.0))));

        objective->add(std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(2.0 * sign),
            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionVariable>(x),
                std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionVariable>(y), std::make_shared<ExpressionVariable>(z)))));

        problem->add(objective);
        problem->updateProperties();
        problem->finalize();

        if(!solver->setProblem(problem) || !solver->solveProblem())
            return (false);

        auto status = solver->getModelReturnStatus();

        if(env->results->terminationReason == E_TerminationReason::UnboundedProblem
            || status == E_ModelReturnStatus::Unbounded || status == E_ModelReturnStatus::UnboundedNoSolution
            || !solver->hasPrimalSolution() || sign * solver->getPrimalBound() < -0.0625 - 1e-6)
        {
            std::cout << "The primal bound is " << solver->getPrimalBound() << ": "
                      << env->results->terminationReasonDescription << '\n';
            return (false);
        }

        // A point to add cuts in must be found although the dual problem is unbounded
        auto& iterations = env->results->iterations;

        if(iterations.empty() || iterations.front()->solutionPoints.empty())
        {
            std::cout << "The first dual problem gives no point\n";
            return (false);
        }
    }

    return (true);
}

// The derivative of a cone for a variable with a large value is almost zero, but has a rounding error, which must not
// give a cut that is not fulfilled by feasible points
bool TestCutsInPointsWithLargeValues()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Termination.TimeLimit", 60.0);

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1e9);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Real, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Real, 0.0, 1.0);
    auto y1 = std::make_shared<Variable>("y1", E_VariableType::Real, 0.0, 1.0);
    auto y2 = std::make_shared<Variable>("y2", E_VariableType::Real, 0.0, 1.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 1.0);
    auto c = std::make_shared<Variable>("c", E_VariableType::Real, 0.0, 1.0);
    auto i = std::make_shared<Variable>("i", E_VariableType::Integer, 0.0, 10.0);
    problem->add({ x, b1, b2, y1, y2, w, c, i });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(0.1, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y1));
    objective->add(std::make_shared<LinearTerm>(-1.2, y2));
    objective->add(std::make_shared<LinearTerm>(-0.8, w));
    objective->add(std::make_shared<LinearTerm>(0.05, i));
    problem->add(objective);

    auto sum = std::make_shared<LinearConstraint>("sum", SHOT_DBL_MIN, -1.0);
    sum->add(std::make_shared<LinearTerm>(1.0, b1));
    sum->add(std::make_shared<LinearTerm>(1.0, b2));
    sum->add(std::make_shared<LinearTerm>(-1.0, c));
    sum->add(std::make_shared<LinearTerm>(-0.4, i));
    problem->add(sum);

    // y <= x*(b + d)/(x + b + d) as the cone ||(2*y, b + d - x)|| <= b + d + x - 2*y, where the constant d is zero or
    // one
    auto addFlow = [&](const std::string& name, const VariablePtr& y, const VariablePtr& b, double sign, double d)
    {
        auto difference = std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionConstant>(sign), std::make_shared<ExpressionVariable>(b)),
            std::make_shared<ExpressionNegate>(std::make_shared<ExpressionVariable>(x)));

        if(d != 0.0)
            difference->children.add(std::make_shared<ExpressionConstant>(d));

        auto squares = std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(4.0),
                std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(y))),
            std::make_shared<ExpressionSquare>(difference));

        auto constraint = std::make_shared<NonlinearConstraint>(name, SHOT_DBL_MIN, d);
        constraint->add(std::make_shared<LinearTerm>(2.0, y));
        constraint->add(std::make_shared<LinearTerm>(-sign, b));
        constraint->add(std::make_shared<LinearTerm>(-1.0, x));
        constraint->add(std::make_shared<ExpressionSquareRoot>(squares));
        problem->add(constraint);
    };

    addFlow("flow1", y1, b1, 1.0, 0.0);
    addFlow("flow2", y2, b2, 1.0, 0.0);
    addFlow("shifted", w, c, -1.0, 1.0);
    problem->finalize();

    if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution()
        || env->results->getGlobalDualBound() > solver->getPrimalSolution().objValue + 1e-6
        || env->results->getRelativeGlobalObjectiveGap() > 2e-3)
    {
        std::cout << "  FAILED: the problem is not solved.\n";
        return (false);
    }

    int numberOfVariables = env->reformulatedProblem->properties.numberOfVariables;

    auto createPoint = [&](double xValue, double b1Value, double b2Value, double flowFactor)
    {
        VectorDouble point(numberOfVariables, 0.0);
        point[x->getIndex()] = xValue;
        point[b1->getIndex()] = b1Value;
        point[b2->getIndex()] = b2Value;
        point[y1->getIndex()] = xValue > 0.0 ? flowFactor * xValue * b1Value / (xValue + b1Value) : 0.0;
        point[y2->getIndex()] = xValue > 0.0 ? flowFactor * xValue * b2Value / (xValue + b2Value) : 0.0;
        point[c->getIndex()] = 1.0 - b1Value;
        point[w->getIndex()] = point[y1->getIndex()];

        for(auto& V : env->reformulatedProblem->auxiliaryVariables)
            point[V->getIndex()] = V->calculate(point);

        return (point);
    };

    int numberOfCones = 0;

    for(auto& C : env->reformulatedProblem->nonlinearConstraints)
    {
        bool isFlow = C->name == "flow1" || C->name == "flow2";

        if(!isFlow && C->name != "shifted")
            continue;

        numberOfCones++;

        for(double xValue : { 3.0, 2.5e3, 1.7e6, 99177535.93873122, 7.3e8 })
        {
            for(double bValue : { 0.03793504775142418, 0.2718281828, 0.9 })
            {
                // On the boundary and outside the cone
                for(double flowFactor : { 1.0, 1.1 })
                {
                    auto hyperplane = std::make_shared<ConstraintHyperplane>();
                    hyperplane->source = E_HyperplaneSource::MIPOptimalRootsearch;
                    hyperplane->sourceConstraint = C;
                    hyperplane->generatedPoint = createPoint(xValue, bValue, 0.7 * bValue, flowFactor);

                    auto terms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane);

                    if(!terms)
                    {
                        std::cout << "  FAILED: no cut was created for " << C->name << ".\n";
                        passed = false;
                        continue;
                    }

                    auto calculateCut = [&](const VectorDouble& point)
                    {
                        double value = terms->second;

                        for(auto& E : terms->first)
                            value += E.second * point.at(E.first);

                        return (value);
                    };

                    std::string description = C->name + " in the point with x = " + std::to_string(xValue)
                        + ", b = " + std::to_string(bValue) + " and factor " + std::to_string(flowFactor);

                    if(isFlow && terms->second != 0.0)
                    {
                        std::cout << "  FAILED: the cut for " << description << " has the constant " << terms->second
                                  << ".\n";
                        passed = false;
                    }

                    // The cut is not weakened where the rounding errors are small
                    if(flowFactor > 1.0 && xValue < 1e4 && calculateCut(hyperplane->generatedPoint) <= 1e-6)
                    {
                        std::cout << "  FAILED: the cut for " << description << " does not cut off the point.\n";
                        passed = false;
                    }

                    // An error in the constant of up to 1e-9 relative to the largest coefficient is not corrected
                    double tolerance = isFlow ? 1e-14 : 4e-9;

                    for(double feasibleX : { 0.0, 0.5, 2.0, 40.0 })
                    {
                        for(double feasibleB : { 0.0, 0.03, 0.5, 1.0 })
                        {
                            auto point = createPoint(feasibleX, feasibleB, feasibleB, 1.0);

                            if(double value = calculateCut(point); value > tolerance * (1.0 + feasibleX))
                            {
                                std::cout << "  FAILED: the cut for " << description << " cuts off a feasible point by "
                                          << value << ".\n";
                                passed = false;
                            }
                        }
                    }
                }
            }
        }
    }

    if(numberOfCones != 3)
    {
        std::cout << "  FAILED: " << numberOfCones << " cones were found instead of 3.\n";
        passed = false;
    }

    return (passed);
}

int SolverTest(int argc, char* argv[])
{
    int defaultchoice = 1;

    int choice = defaultchoice;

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
        std::cout << "Starting test to read OSiL files:" << std::endl;
        passed = ReadProblem("data/tls2.osil");
        std::cout << "Finished test to read OSiL files." << std::endl;
        break;
    case 2:
        std::cout << "Starting test to read NL files:" << std::endl;
        passed = ReadProblem("data/tls2.nl");
        std::cout << "Finished test to read NL files." << std::endl;
        break;
    case 3:
        std::cout << "Starting test to solve a MINLP problem in OSiL syntax:" << std::endl;
        passed = SolveProblem("data/tls2.osil");
        std::cout << "Finished test to solve a MINLP problem in OSiL syntax." << std::endl;
        break;
    case 4:
        std::cout << "Starting test to evaluate gradients in OSiL file:" << std::endl;
        passed = TestGradient("data/flay02h.osil");
        std::cout << "Finished test to evaluate gradients in OSiL file." << std::endl;
        break;
    case 5:
        std::cout << "Starting test solving model using SHOT API:" << std::endl;
        passed = CreateAndSolveProblem();
        std::cout << "Finished test solving model using SHOT API." << std::endl;
        break;
    case 6:
        std::cout << "Starting test to read OSiL file with semicont. variables:" << std::endl;
        passed = ReadProblem("data/meanvarxsc.osil");
        std::cout << "Finished test to read OSiL file with semicont. variables." << std::endl;
        break;
    case 7:
        std::cout << "Starting test for callback system - user termination check:" << std::endl;
        passed = TestCallbackUserTermination();
        std::cout << "Finished test for callback system - user termination check." << std::endl;
        break;
    case 8:
        std::cout << "Starting test for callback system - external hyperplanes" << std::endl;
        passed = TestCallbackExternalHyperplane();
        std::cout << "Finished test for callback system - external hyperplanes." << std::endl;
        break;
    case 9:
        std::cout << "Starting test for callback system - primal candidate selection" << std::endl;
        passed = TestCallbackPrimalCandidateSelection();
        std::cout << "Finished test for callback system - primal candidate selection." << std::endl;
        break;
    case 10:
        std::cout << "Starting test for callback system - ESH interior point" << std::endl;
        passed = TestCallbackESHInteriorPoint();
        std::cout << "Finished test for callback system - ESH interior point." << std::endl;
        break;
    case 12:
        std::cout << "Starting test for AMPL initial values" << std::endl;
        passed = TestAMPLInitialValues();
        std::cout << "Finished test for AMPL initial values." << std::endl;
        break;
    case 13:
        std::cout << "Starting test for AMPL initial values out of bounds" << std::endl;
        passed = TestAMPLInitialValuesOutOfBounds();
        std::cout << "Finished test for AMPL initial values out of bounds." << std::endl;
        break;
    case 15:
        std::cout << "Starting test for constraint classes with fixed variables (nl format)" << std::endl;
        passed = TestConstraintClassesForFixedVariables("data/fixedvars.nl");
        std::cout << "Finished test for constraint classes with fixed variables (nl format)." << std::endl;
        break;
    case 16:
        std::cout << "Starting test for constraint classes with fixed variables (osil format)" << std::endl;
        passed = TestConstraintClassesForFixedVariables("data/fixedvars.osil");
        std::cout << "Finished test for constraint classes with fixed variables (osil format)." << std::endl;
        break;
    case 17:
        std::cout << "Starting test for the dual bound of a constraint that is infinite outside its domain"
                  << std::endl;
        passed = TestDualBoundOfPerspectiveConstraint();
        std::cout << "Finished test for the dual bound of a constraint that is infinite outside its domain."
                  << std::endl;
        break;
    case 18:
        std::cout << "Starting test for callback system - generic callback context" << std::endl;
        passed = TestCallbackGenericContext();
        std::cout << "Finished test for callback system - generic callback context." << std::endl;
        break;
    case 19:
        std::cout << "Starting test for callback system - failing callback" << std::endl;
        passed = TestCallbackFailure();
        std::cout << "Finished test for callback system - failing callback." << std::endl;
        break;
    case 20:
        std::cout << "Starting test for the primal solution pool" << std::endl;
        passed = TestPrimalSolutionPool();
        std::cout << "Finished test for the primal solution pool." << std::endl;
        break;
    case 21:
        std::cout << "Starting test for the auxiliary variables of reformulated monomials" << std::endl;
        passed = TestAuxiliaryVariablesOfMonomials();
        std::cout << "Finished test for the auxiliary variables of reformulated monomials." << std::endl;
        break;
    case 22:
        std::cout << "Starting test for the auxiliary variables of reformulated binary products" << std::endl;
        passed = TestAuxiliaryVariablesOfBinaryProducts();
        std::cout << "Finished test for the auxiliary variables of reformulated binary products." << std::endl;
        break;
    case 23:
        std::cout << "Starting test for the shared auxiliary variables of partitioned terms" << std::endl;
        passed = TestAuxiliaryVariablesOfSharedPartitioning();
        std::cout << "Finished test for the shared auxiliary variables of partitioned terms." << std::endl;
        break;
    case 24:
        std::cout << "Starting test for the auxiliary variables of quadratic decompositions" << std::endl;
        passed = TestAuxiliaryVariablesOfDecompositions();
        std::cout << "Finished test for the auxiliary variables of quadratic decompositions." << std::endl;
        break;
    case 25:
        std::cout << "Starting test for primal solutions slightly outside the variable bounds" << std::endl;
        passed = TestPrimalSolutionSlightlyOutsideBounds();
        std::cout << "Finished test for primal solutions slightly outside the variable bounds." << std::endl;
        break;
    case 27:
        passed = TestQuadraticPartitioningSettings();
        break;
    case 29:
        std::cout << "Starting test for supporting hyperplanes in fixed-integer NLP solutions" << std::endl;
        passed = TestSupportingHyperplanesInFixedIntegerNLPSolutions();
        std::cout << "Finished test for supporting hyperplanes in fixed-integer NLP solutions." << std::endl;
        break;
    case 30:
        std::cout << "Starting test for supporting hyperplanes for objective and nonconvex functions" << std::endl;
        passed = TestSupportingHyperplanesForObjectiveAndNonconvexFunctions();
        std::cout << "Finished test for supporting hyperplanes for objective and nonconvex functions." << std::endl;
        break;
    case 31:
        std::cout << "Starting test for the norm of the change between hyperplane points" << std::endl;
        passed = TestSolutionChangeNorm();
        std::cout << "Finished test for the norm of the change between hyperplane points." << std::endl;
        break;
    case 32:
        std::cout << "Starting test for a time limit reached before the dual problem is created" << std::endl;
        passed = TestTimeLimitReachedBeforeDualProblem();
        std::cout << "Finished test for a time limit reached before the dual problem is created." << std::endl;
        break;
    case 33:
        std::cout << "Starting test for deactivated tasks" << std::endl;
        passed = TestTaskDeactivation();
        std::cout << "Finished test for deactivated tasks." << std::endl;
        break;
    case 34:
        std::cout << "Starting test for a starting point given to the solver" << std::endl;
        passed = TestStartingPoint();
        std::cout << "Finished test for a starting point given to the solver." << std::endl;
        break;
    case 35:
        std::cout << "Starting test for callback system - bound tightening" << std::endl;
        passed = TestCallbackBoundTightening();
        std::cout << "Finished test for callback system - bound tightening." << std::endl;
        break;
    case 36:
        std::cout << "Starting test for constraints with user-specified convexity" << std::endl;
        passed = TestUserSpecifiedConvexity();
        std::cout << "Finished test for constraints with user-specified convexity." << std::endl;
        break;
    case 37:
        std::cout << "Starting test for an objective function with user-specified convexity" << std::endl;
        passed = TestUserSpecifiedObjectiveConvexity();
        std::cout << "Finished test for an objective function with user-specified convexity." << std::endl;
        break;
    case 38:
        std::cout << "Starting test for freeing the environment with the solver" << std::endl;
        passed = TestEnvironmentReleased();
        std::cout << "Finished test for freeing the environment with the solver." << std::endl;
        break;
    case 39:
        std::cout << "Starting test for reporting the primal solution that fulfils the constraints" << std::endl;
        passed = TestAccuratePrimalSolution();
        std::cout << "Finished test for reporting the primal solution that fulfils the constraints." << std::endl;
        break;
    case 40:
        std::cout << "Starting test for reusing the cutting planes of the interior point search" << std::endl;
        passed = TestReuseOfInteriorPointCuttingPlanes();
        std::cout << "Finished test for reusing the cutting planes of the interior point search." << std::endl;
        break;
    case 41:
        std::cout << "Starting test for the precision of the solution in the OSrL file" << std::endl;
        passed = TestPrecisionOfOSrLSolution();
        std::cout << "Finished test for the precision of the solution in the OSrL file." << std::endl;
        break;
    case 42:
        std::cout << "Starting test for partitioning the terms of an epigraph constraint" << std::endl;
        passed = TestEpigraphOfPartitionedObjectiveTerms();
        std::cout << "Finished test for partitioning the terms of an epigraph constraint." << std::endl;
        break;
    case 43:
        std::cout << "Starting test for integer variables with artificial bounds in bilinear terms" << std::endl;
        passed = TestIntegerBilinearTermArtificialBounds();
        std::cout << "Finished test for integer variables with artificial bounds in bilinear terms." << std::endl;
        break;
    case 44:
        std::cout << "Starting test for trigonometric intervals with large bounds" << std::endl;
        passed = TestTrigonometricIntervalsWithLargeBounds();
        std::cout << "Finished test for trigonometric intervals with large bounds." << std::endl;
        break;
    case 45:
        std::cout << "Starting test for linear feasibility of MIP primal candidates" << std::endl;
        passed = TestMIPPrimalLinearConstraintValidation();
        std::cout << "Finished test for linear feasibility of MIP primal candidates." << std::endl;
        break;
#ifdef HAS_IPOPT
    case 46:
        std::cout << "Starting test for integer cuts after fixed-NLP candidate checks" << std::endl;
        passed = TestIntegerCutsAfterFixedNLPCandidateCheck();
        std::cout << "Finished test for integer cuts after fixed-NLP candidate checks." << std::endl;
        break;
#endif
#if defined(HAS_CBC) || defined(HAS_CPLEX) || defined(HAS_GUROBI) || defined(HAS_HIGHS)
    case 47:
        std::cout << "Starting test for large auxiliary bounds in the MIP relaxation" << std::endl;
        passed = TestLargeAuxiliaryBounds();
        std::cout << "Finished test for large auxiliary bounds in the MIP relaxation." << std::endl;
        break;
#endif
#if defined(HAS_CPLEX) || defined(HAS_HIGHS)
    case 48:
        std::cout << "Starting test for wrong optima caused by large auxiliary bounds" << std::endl;
        passed = TestLargeAuxiliaryBoundInstances();
        std::cout << "Finished test for wrong optima caused by large auxiliary bounds." << std::endl;
        break;
#endif
#if defined(HAS_CBC) || defined(HAS_GUROBI)
    case 49:
        std::cout << "Starting test for infeasibility recovery of badly scaled dual problems" << std::endl;
        passed = TestScaledDualInfeasibilityRecovery();
        std::cout << "Finished test for infeasibility recovery of badly scaled dual problems." << std::endl;
        break;
#endif
    case 50:
        std::cout << "Testing bilinear products with unsafe big-M bounds" << std::endl;
        passed = TestBilinearLinearizationWithHugeBounds();
        break;
    case 51:
        passed = TestIntegerBilinearDiscretizationValues();
        break;
    case 52:
        passed = TestStrategySelectionForNonconvexQuadraticProblems();
        break;
    case 53:
        std::cout << "Testing a system of equations without an objective in OSiL." << std::endl;
        passed = SolveConstrainedNonlinearSystem("data/cns.osil");
        break;
    case 54:
        std::cout << "Starting test for the projection of integer variables to their bounds" << std::endl;
        passed = TestPrimalSolutionIntegerProjectionToBounds();
        std::cout << "Finished test for the projection of integer variables to their bounds." << std::endl;
        break;
    case 55:
        std::cout << "Starting test for the projection of binary variables to their bounds" << std::endl;
        passed = TestPrimalSolutionBinaryProjectionToBounds();
        std::cout << "Finished test for the projection of binary variables to their bounds." << std::endl;
        break;
    case 56:
        std::cout << "Starting test for the iterations written with the log level Debug" << std::endl;
        passed = TestIterationOutputWithDebugLogLevel();
        std::cout << "Finished test for the iterations written with the log level Debug." << std::endl;
        break;
    case 57:
        std::cout << "Starting test for nested scoped timers" << std::endl;
        passed = TestNestedScopedTimers();
        std::cout << "Finished test for nested scoped timers." << std::endl;
        break;
#if defined(HAS_CBC) || defined(HAS_HIGHS)
    case 58:
        std::cout << "Starting test for setProblem() with a problem that has not been finalized" << std::endl;
        passed = TestSetProblemFinalizesProblemWithUnnamedVariables();
        std::cout << "Finished test for setProblem() with a problem that has not been finalized." << std::endl;
        break;
#endif
    case 59:
        std::cout << "Starting test for discrete variables within the integer tolerance in primal solutions"
                  << std::endl;
        passed = TestPrimalSolutionDiscreteVariablesWithinTolerance();
        std::cout << "Finished test for discrete variables within the integer tolerance in primal solutions."
                  << std::endl;
        break;
    case 60:
        std::cout << "Starting test for perspective cuts" << std::endl;
        passed = TestPerspectiveCuts();
        passed = TestPerspectiveObjectiveCuts() && passed;
        std::cout << "Finished test for perspective cuts." << std::endl;
        break;
    case 61:
        std::cout << "Starting test for conditional and goto tasks" << std::endl;
        passed = TestTaskConditionalAndGoto();
        std::cout << "Finished test for conditional and goto tasks." << std::endl;
        break;
    case 62:
        std::cout << "Starting test for the Presolve callback" << std::endl;
        passed = TestPresolveCallback();
        std::cout << "Finished test for the Presolve callback." << std::endl;
        break;
    case 63:
        std::cout << "Starting test for the guarantee of the bounds of a Presolve callback" << std::endl;
        passed = TestPresolveCallbackBoundGuarantee();
        std::cout << "Finished test for the guarantee of the bounds of a Presolve callback." << std::endl;
        break;
    case 64:
        std::cout << "Starting test for the bound history and its primal-dual integral" << std::endl;
        passed = TestBoundHistory();
        std::cout << "Finished test for the bound history and its primal-dual integral." << std::endl;
        break;
    case 65:
        std::cout << "Starting test for the primal-dual integral of solved problems" << std::endl;
        passed = TestPrimalDualIntegral();
        std::cout << "Finished test for the primal-dual integral of solved problems." << std::endl;
        break;
    case 66:
        std::cout << "Starting test for the run record of several runs" << std::endl;
        passed = TestRunRecordOfSeveralRuns();
        std::cout << "Finished test for the run record of several runs." << std::endl;
        break;
    case 67:
        std::cout << "Starting test for the bound history file" << std::endl;
        passed = TestBoundHistoryFile();
        std::cout << "Finished test for the bound history file." << std::endl;
        break;
    case 68:
        std::cout << "Starting test for the NLP call log" << std::endl;
        passed = TestNLPCallLog();
        std::cout << "Finished test for the NLP call log." << std::endl;
        break;
    case 69:
        std::cout << "Starting test for the NLP call summary of a solve" << std::endl;
        passed = TestNLPCallSummaryOfSolve();
        std::cout << "Finished test for the NLP call summary of a solve." << std::endl;
        break;
    case 70:
        std::cout << "Starting test for the primal candidate log" << std::endl;
        passed = TestPrimalCandidateLog();
        std::cout << "Finished test for the primal candidate log." << std::endl;
        break;
    case 71:
        std::cout << "Starting test for the outcomes of primal candidates" << std::endl;
        passed = TestPrimalCandidateOutcomes();
        std::cout << "Finished test for the outcomes of primal candidates." << std::endl;
        break;
    case 72:
        std::cout << "Starting test for the primal candidate summary of a solve" << std::endl;
        passed = TestPrimalCandidateSummaryOfSolve();
        std::cout << "Finished test for the primal candidate summary of a solve." << std::endl;
        break;
    case 73:
        std::cout << "Starting test for the bound change log" << std::endl;
        passed = TestBoundChangeLog();
        std::cout << "Finished test for the bound change log." << std::endl;
        break;
    case 74:
        std::cout << "Starting test for the bound changes of a solve" << std::endl;
        passed = TestBoundChangesOfSolve();
        std::cout << "Finished test for the bound changes of a solve." << std::endl;
        break;
    case 75:
        std::cout << "Starting test for the cut log" << std::endl;
        passed = TestCutLog();
        std::cout << "Finished test for the cut log." << std::endl;
        break;
    case 76:
        std::cout << "Starting test for the cuts of a solve" << std::endl;
        passed = TestCutsOfSolve();
        std::cout << "Finished test for the cuts of a solve." << std::endl;
        break;
    case 77:
        std::cout << "Starting test for removing the cuts of nonconvex constraints after a failed repair" << std::endl;
        passed = TestCutResetAfterFailedRepair();
        std::cout << "Finished test for removing the cuts of nonconvex constraints after a failed repair." << std::endl;
        break;
    case 78:
        std::cout << "Starting test for solving several problems on one solver" << std::endl;
        passed = TestSolvingSeveralProblems();
        std::cout << "Finished test for solving several problems on one solver." << std::endl;
        break;
    case 79:
        std::cout << "Starting test for the reference solution" << std::endl;
        passed = TestReferenceSolution();
        std::cout << "Finished test for the reference solution." << std::endl;
        break;
    case 80:
        std::cout << "Starting test for the GAMS solve trace" << std::endl;
        passed = TestSolveTrace();
        std::cout << "Finished test for the GAMS solve trace." << std::endl;
        break;
    case 81:
        std::cout << "Starting test for the results and iterations in the debug directory" << std::endl;
        passed = TestResultsAndIterations();
        std::cout << "Finished test for the results and iterations in the debug directory." << std::endl;
        break;
    case 82:
        std::cout << "Starting test for the reference solution through presolve" << std::endl;
        passed = TestReferenceSolutionPresolve();
        std::cout << "Finished test for the reference solution through presolve." << std::endl;
        break;
    case 83:
        std::cout << "Starting test for the primal and dual integrals against references" << std::endl;
        passed = TestReferenceIntegrals();
        std::cout << "Finished test for the primal and dual integrals against references." << std::endl;
        break;
    case 84:
        std::cout << "Starting test for the number of repairs before the cuts of nonconvex constraints are removed"
                  << std::endl;
        passed = TestRepairsBeforeCutReset();
        std::cout << "Finished test for the number of repairs before the cuts of nonconvex constraints are removed."
                  << std::endl;
        break;
    case 85:
        std::cout << "Starting test for the removal of the cuts of nonconvex constraints without a primal solution"
                  << std::endl;
        passed = TestCutResetWithoutPrimalSolution();
        std::cout << "Finished test for the removal of the cuts of nonconvex constraints without a primal solution."
                  << std::endl;
        break;
    case 86:
        std::cout << "Starting test for the timers of several problems and strategies" << std::endl;
        passed = TestTimersOfSeveralProblems();
        std::cout << "Finished test for the timers of several problems and strategies." << std::endl;
        break;
    case 87:
        std::cout << "Starting test for the timers after a problem file cannot be read" << std::endl;
        passed = TestTimersAfterFailedProblemRead();
        std::cout << "Finished test for the timers after a problem file cannot be read." << std::endl;
        break;
    case 88:
        std::cout << "Starting test for the number of cuts of nonconvex constraints in iterations.csv" << std::endl;
        passed = TestNumberOfNonconvexCuts();
        std::cout << "Finished test for the number of cuts of nonconvex constraints in iterations.csv." << std::endl;
        break;
    case 89:
        std::cout << "Starting test for the optimal solutions of test instances as references" << std::endl;
        passed = TestReferenceSolutionOfTestInstances();
        std::cout << "Finished test for the optimal solutions of test instances as references." << std::endl;
        break;
    case 90:
        std::cout << "Starting test for factored sums of binary monomials" << std::endl;
        passed = TestFactoredBinaryMonomials();
        std::cout << "Finished test for factored sums of binary monomials." << std::endl;
        break;
    case 91:
        std::cout << "Starting test for SOS1 sets as binaries" << std::endl;
        passed = TestSpecialOrderedSet1Binaries();
        std::cout << "Finished test for SOS1 sets as binaries." << std::endl;
        break;
    case 92:
        std::cout << "Starting test for repairs without reduction cuts" << std::endl;
        passed = TestRepairWithoutReductionCuts("data/instances/MINLP-nonconvex/ex1226.osil", -17.0);
        std::cout << "Finished test for repairs without reduction cuts." << std::endl;
        break;
    case 93:
        std::cout << "Starting test for partitioned odd powers of negative variables" << std::endl;
        passed = TestPartitionedNegativePowers();
        std::cout << "Finished test for partitioned odd powers of negative variables." << std::endl;
        break;
    case 94:
        std::cout << "Starting test for discretized integer factors" << std::endl;
        passed = TestDiscretizedIntegerFactors();
        std::cout << "Finished test for discretized integer factors." << std::endl;
        break;
    case 95:
        std::cout << "Starting test for powers of products with a negative constant" << std::endl;
        passed = TestPowersOfNegativeProducts();
        std::cout << "Finished test for powers of products with a negative constant." << std::endl;
        break;
    case 96:
        std::cout << "Starting test for absolute values of signed powers" << std::endl;
        passed = TestAbsoluteValuesOfSignedPowers();
        std::cout << "Finished test for absolute values of signed powers." << std::endl;
        break;
    case 97:
        std::cout << "Starting test for the warnings of the solution report" << std::endl;
        passed = TestReportedWarnings();
        std::cout << "Finished test for the warnings of the solution report." << std::endl;
        break;
    case 98:
        std::cout << "Starting test for an unbounded relaxation" << std::endl;
        passed = TestUnboundedRelaxation();
        std::cout << "Finished test for an unbounded relaxation." << std::endl;
        break;
    case 99:
        std::cout << "Starting test for cuts in points with large values" << std::endl;
        passed = TestCutsInPointsWithLargeValues();
        std::cout << "Finished test for cuts in points with large values." << std::endl;
        break;
    case 100:
        std::cout << "Starting test for scaled squares of integer variables" << std::endl;
        passed = TestScaledSquaresOfIntegers();
        std::cout << "Finished test for scaled squares of integer variables." << std::endl;
        break;
    default:
        passed = false;
        std::cout << "Test #" << choice << " does not exist!\n";
    }

    if(passed)
        return 0;
    else
        return -1;
}
