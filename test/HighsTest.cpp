/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "../src/Callback.h"
#include "../src/DualSolver.h"
#include "../src/Environment.h"
#include "../src/Report.h"
#include "../src/Results.h"
#include "../src/Solver.h"
#include "../src/TaskHandler.h"
#include "../src/Utilities.h"

#include "../src/MIPSolver/IMIPSolver.h"
#include "../src/MIPSolver/MIPSolverHighs.h"
#include "../src/Tasks/TaskCreateMIPProblem.h"

#include "../src/Model/Problem.h"
#include "../src/Model/ObjectiveFunction.h"
#include "TestSolverCommon.h"

#include <array>
#include <algorithm>
#include <iostream>
#include <random>

using namespace SHOT;

namespace SHOT
{
extern DllExport HighsCallbackFunctionType highsCallback;
}

bool HighsCallbackTimeLimitTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto backend = std::make_shared<MIPSolverHighs>(env);
    env->dualSolver->MIPSolver = backend;
    HighsMipData data;
    data.env = env;
    data.solver = backend.get();
    data.solveStarted = std::chrono::steady_clock::now() - std::chrono::seconds(2);
    data.timeLimit = 1.0;

    for(int type : { kCallbackSimplexInterrupt, kCallbackIpmInterrupt, kCallbackMipInterrupt })
    {
        HighsCallbackOutput output;
        output.simplex_iteration_count = 1;
        output.ipm_iteration_count = 1;
        HighsCallbackInput input;
        backend->interruptedByTimeLimit = false;
        highsCallback(type, "", &output, &input, &data);
        if(!input.user_interrupt || backend->getSolutionStatus() != E_ProblemSolutionStatus::TimeLimit
            || backend->interruptedByTermination || backend->interruptedBySolutionLimit)
            return false;
    }

    // A fresh budget must not interrupt the next solve or be confused with a solution/user limit.
    data.solveStarted = std::chrono::steady_clock::now();
    data.timeLimit = 10.0;
    HighsCallbackOutput output;
    output.simplex_iteration_count = 1;
    HighsCallbackInput input;
    backend->interruptedByTimeLimit = false;
    highsCallback(kCallbackSimplexInterrupt, "", &output, &input, &data);
    return !input.user_interrupt && !backend->interruptedByTimeLimit;
}

bool HighsLargeIntegerDomainWithoutPresolveTest()
{
    for(bool presolve : { false, true })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Highs));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Subsolver.Highs.Presolve", presolve ? 1 : 0);
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        auto problem = std::make_shared<Problem>(env);
        double upper = static_cast<double>(std::numeric_limits<HighsInt>::max());
        auto x = std::make_shared<Variable>("x", E_VariableType::Integer, 0.0, upper);
        problem->add(x);
        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);
        problem->finalize();
        if(!solver->setProblem(problem))
            return false;
        auto backend = std::make_shared<MIPSolverHighs>(env);
        env->dualSolver->MIPSolver = backend;
        if(!backend->initializeProblem())
            return false;

        TaskCreateMIPProblem(env, backend, problem, MIPSolverHighs::capabilities).run();
        backend->setTimeLimit(1.0);
        backend->setSolutionLimit(2100000000);
        auto status = backend->solveProblem();
        if(presolve)
        {
            if(status != E_ProblemSolutionStatus::Optimal || std::abs(backend->getObjectiveValue()) > 1e-6)
                return false;
        }
        else if(status != E_ProblemSolutionStatus::Numeric || backend->getNumberOfSolutions() != 0
            || backend->getDualObjectiveValue() != SHOT_DBL_MIN)
            return false;
        if(backend->getCurrentVariableBounds(0).second != upper)
            return false;
    }
    return true;
}

// Cuts where a small coefficient is multiplied with a variable that has large bounds must not be changed by HiGHS,
// since the problem is then infeasible
bool HighsSmallCoefficientsTest()
{
    for(int presolve : { 0, 1 })
    {
        Solver solver;
        applyTestMIPSolver(solver);
        solver.updateSetting("Subsolver.Highs.Presolve", presolve);
        auto env = solver.getEnvironment();
        env->reformulatedProblem = std::make_shared<Problem>(env);
        env->results->createIteration();

        MIPSolverHighs mip(env);
        mip.initializeProblem();
        mip.addVariable("x", E_VariableType::Real, 5.85, 5.95, 0.0);
        mip.addVariable("y", E_VariableType::Real, 1.0e10, 2.2e10, 0.0);
        mip.addVariable("z", E_VariableType::Real, 1.0e10, 2.2e10, 0.0);
        mip.addVariable("b", E_VariableType::Binary, 0.0, 1.0, 0.0);
        mip.initializeObjective();
        mip.addLinearTermToObjective(1.0, 0);
        mip.addLinearTermToObjective(-1.0, 3);
        mip.finalizeObjective(true);
        mip.finalizeProblem();
        mip.initializeSolverSettings();
        mip.setSolutionLimit(2100000000);
        mip.setTimeLimit(10.0);
        // The coefficients are only removed when the problem is solved as a MIP problem
        mip.activateDiscreteVariables(true);

        // Without the terms of y and z, the upper bound of x is about 5.71
        std::map<int, double> firstTerms = { { 0, 1.75e8 }, { 1, -0.002 } };
        std::map<int, double> secondTerms = { { 0, 1.75e8 }, { 1, -0.001 }, { 2, -0.001 } };
        mip.addLinearConstraint(firstTerms, -1.0e9, "first", false, true);
        mip.addLinearConstraint(secondTerms, -1.0e9, "second", false, true);

        auto status = mip.solveProblem();

        if(status != E_ProblemSolutionStatus::Optimal || std::abs(mip.getObjectiveValue() - 4.85) > 1e-5)
        {
            std::cout << "The problem with small coefficients has the status " << static_cast<int>(status)
                      << " instead of being solved to optimality.\n";
            return (false);
        }
    }

    return (true);
}

// A small coefficient that HiGHS would remove is replaced so that the feasible points of the row are kept, also when
// its variable is unbounded and the row is a cut in either direction or a constraint of the problem
bool HighsReplacedSmallCoefficientsTest()
{
    // The rows are 2*x <= 1 + 8e-11*(u + v), with the signs changed for the greater-than rows. With u and v fixed to
    // these values, x can be at most 0.9, but only 0.5 without the small terms.
    const double valueOfUnbounded = 5.0e9;
    const double feasibleValue = 0.9;

    for(bool isCut : { false, true })
    {
        for(bool isGreaterThan : { false, true })
        {
            for(bool isUnboundedAbove : { false, true })
            {
                Solver solver;
                applyTestMIPSolver(solver);
                auto env = solver.getEnvironment();
                env->reformulatedProblem = std::make_shared<Problem>(env);
                env->results->createIteration();

                // The variables u and v are at least 1e6, or at most -1e6 with the opposite signs in the rows
                double sign = isUnboundedAbove ? 1.0 : -1.0;
                double lower = isUnboundedAbove ? 1.0e6 : -1.0e20;
                double upper = isUnboundedAbove ? 1.0e20 : -1.0e6;
                double rowSign = isGreaterThan ? -1.0 : 1.0;

                MIPSolverHighs mip(env);
                mip.initializeProblem();
                mip.addVariable("x", E_VariableType::Real, 0.0, 10.0, 0.0);
                mip.addVariable("u", E_VariableType::Real, lower, upper, 0.0);
                mip.addVariable("v", E_VariableType::Real, lower, upper, 0.0);
                mip.addVariable("y", E_VariableType::Real, -100.0, 50.0, 0.0);
                mip.addVariable("b", E_VariableType::Binary, 0.0, 1.0, 0.0);
                mip.initializeObjective();
                mip.addLinearTermToObjective(1.0, 0);
                mip.addLinearTermToObjective(-1.0, 4);
                mip.finalizeObjective(true);

                std::map<int, double> terms
                    = { { 0, rowSign * 2.0 }, { 1, -rowSign * sign * 8.0e-11 }, { 2, -rowSign * sign * 8.0e-11 } };

                if(!isCut)
                {
                    mip.initializeConstraint();

                    for(auto& [variableIndex, coefficient] : terms)
                        mip.addLinearTermToConstraint(coefficient, variableIndex);

                    mip.finalizeConstraint(
                        "row", isGreaterThan ? -1.0 : SHOT_DBL_MIN, isGreaterThan ? SHOT_DBL_MAX : 1.0, 0.0);
                }

                mip.finalizeProblem();
                mip.initializeSolverSettings();
                mip.setSolutionLimit(2100000000);
                mip.setTimeLimit(10.0);
                mip.activateDiscreteVariables(true);

                if(isCut)
                    mip.addLinearConstraint(terms, -rowSign, "row", isGreaterThan, true);

                // The coefficients of the unbounded variables are changed around their finite bound of 1e6
                if(!isGreaterThan
                    && std::abs(mip.getConstraintUpperBound(0) - (1.0 - 2.0e6 * (4.0e-9 - 8.0e-11))) > 1e-12)
                {
                    std::cout << "The small coefficients of the unbounded variables were not replaced.\n";
                    return (false);
                }

                // The term of the bounded variable is removed, and the side is relaxed with its smallest value
                int boundedRow = mip.addLinearConstraint({ { 0, 1.0 }, { 3, 1.0e-10 } }, -10.0, "bounded", false, true);

                if(std::abs(mip.getConstraintUpperBound(boundedRow) - (10.0 + 1.0e-8)) > 1e-12)
                {
                    std::cout << "The side of the row with a bounded variable was not relaxed.\n";
                    return (false);
                }

                // The term of the unbounded variable is removed, since it only makes the row harder to fulfill
                int unboundedRow = mip.addLinearConstraint(
                    { { 0, 1.0 }, { 1, sign * 1.0e-10 }, { 2, sign * 1.0e-10 } }, -10.0, "unbounded", false, true);

                if(std::abs(mip.getConstraintUpperBound(unboundedRow) - (10.0 - 2.0e-4)) > 1e-12)
                {
                    std::cout << "The terms of the unbounded variables were not removed.\n";
                    return (false);
                }

                mip.updateVariableBound(0, feasibleValue - 1e-3, 10.0);
                mip.updateVariableBound(1, sign * valueOfUnbounded, sign * valueOfUnbounded);
                mip.updateVariableBound(2, sign * valueOfUnbounded, sign * valueOfUnbounded);

                auto status = mip.solveProblem();

                if(status != E_ProblemSolutionStatus::Optimal
                    || std::abs(mip.getObjectiveValue() - (feasibleValue - 1e-3 - 1.0)) > 1e-5)
                {
                    std::cout << "A feasible point was cut off (cut: " << isCut << ", greater than: " << isGreaterThan
                              << ", unbounded above: " << isUnboundedAbove << ").\n";
                    return (false);
                }

                // The row must still be of use for moderate values of the unbounded variables
                mip.updateVariableBound(1, sign * 1.0e6, sign * 1.0e6);
                mip.updateVariableBound(2, sign * 1.0e6, sign * 1.0e6);

                if(mip.solveProblem() != E_ProblemSolutionStatus::Infeasible)
                {
                    std::cout << "An infeasible point was not cut off (cut: " << isCut
                              << ", greater than: " << isGreaterThan << ", unbounded above: " << isUnboundedAbove
                              << ").\n";
                    return (false);
                }
            }
        }
    }

    return (true);
}

// The envelopes of two products w = y*z, where z is almost fixed to zero. The coefficients of y are then so small that
// HiGHS would remove them, and the envelopes would contradict each other if they were not relaxed.
bool HighsSmallCoefficientsInEnvelopesTest()
{
    const double yLower = 2.0e4;
    const double yUpper = 1.3e5;
    const double zUpper = 2.0e-6;

    for(bool isEquality : { false, true })
    {
        Solver solver;
        applyTestMIPSolver(solver);
        auto env = solver.getEnvironment();
        env->reformulatedProblem = std::make_shared<Problem>(env);
        env->results->createIteration();

        MIPSolverHighs mip(env);
        mip.initializeProblem();
        mip.addVariable("y", E_VariableType::Real, yLower, yUpper, 0.0);
        mip.addVariable("z1", E_VariableType::Real, 0.0, 1.0e-5, 0.0);
        mip.addVariable("z2", E_VariableType::Real, 0.0, 1.0e-5, 0.0);
        mip.addVariable("w1", E_VariableType::Real, 0.0, 5.0e4, 0.0);
        mip.addVariable("w2", E_VariableType::Real, 0.0, 5.0e4, 0.0);
        mip.addVariable("b", E_VariableType::Binary, 0.0, 1.0, 0.0);
        mip.initializeObjective();
        mip.addLinearTermToObjective(-1.0, 1);
        mip.addLinearTermToObjective(-1.0, 2);
        mip.addLinearTermToObjective(-1.0, 5);
        mip.finalizeObjective(true);

        auto addRow = [&](const std::map<int, double>& terms, double lower, double upper)
        {
            mip.initializeConstraint();

            for(auto& [variableIndex, coefficient] : terms)
                mip.addLinearTermToConstraint(coefficient, variableIndex);

            mip.finalizeConstraint("row", lower, upper, 0.0);
        };

        for(int i : { 1, 2 })
        {
            addRow({ { i + 2, 1.0 }, { i, -yLower } }, 0.0, SHOT_DBL_MAX);
            addRow({ { 0, -zUpper }, { i, -yUpper }, { i + 2, 1.0 } }, -yUpper * zUpper, SHOT_DBL_MAX);
            addRow({ { 0, -zUpper }, { i, -yLower }, { i + 2, 1.0 } }, SHOT_DBL_MIN, -yLower * zUpper);
            addRow({ { i + 2, 1.0 }, { i, -yUpper } }, SHOT_DBL_MIN, 0.0);
        }

        // Both sides of a row must be relaxed: 1e5*z1 + 1e-6*y = 0.15 has the solution z1 = 1e-6, y = 5e4
        if(isEquality)
            addRow({ { 0, 1.0e-6 }, { 1, 1.0e5 } }, 0.15, 0.15);

        mip.finalizeProblem();
        mip.initializeSolverSettings();
        mip.setSolutionLimit(2100000000);
        mip.setTimeLimit(10.0);
        mip.activateDiscreteVariables(true);

        if(std::abs(mip.getConstraintUpperBound(2) - (yUpper - yLower) * zUpper) > 1e-12)
        {
            std::cout << "The envelope was not relaxed.\n";
            return (false);
        }

        if(isEquality && std::abs(mip.getConstraintUpperBound(8) - (0.15 - 1.0e-6 * yLower)) > 1e-12)
        {
            std::cout << "The equality was not relaxed.\n";
            return (false);
        }

        // The point y = 5e4, z1 = z2 = 1e-6, w1 = w2 = y*z1 fulfills all rows
        for(auto [variableIndex, value] :
            { std::pair { 0, 5.0e4 }, { 1, 1.0e-6 }, { 2, 1.0e-6 }, { 3, 0.05 }, { 4, 0.05 } })
            mip.updateVariableBound(variableIndex, value, value);

        if(auto status = mip.solveProblem(); status != E_ProblemSolutionStatus::Optimal)
        {
            std::cout << "A feasible point was cut off (with an equality: " << isEquality << ").\n";
            return (false);
        }
    }

    return (true);
}

// HiGHS reports a feasible MIP problem with continuous variables with very large bounds as infeasible. The solution and
// the dual bound must not be scaled when the problem is solved again with scaled bounds. The problem also has variables
// between zero and one, whose scaled intervals must not be smaller than the feasibility tolerance.
bool HighsVeryLargeBoundsTest()
{
    // The coefficients of the variables in the two rows and their bounds
    const std::vector<std::array<double, 4>> columns = { { 0.5953, 0.16833, -61978360599.494087, 23216.357587017985 },
        { 0.60608, 0.39392, -50709567763.222435, 357437111554.31061 },
        { 0.63876, 0.36124, -33806378508.81496, 353458853191.30774 },
        { 0.60608, 0.39392, -5634396418.1358271, 161115424221.68176 },
        { 0.78723, 0.21277, -22537585672.543308, 291690199600.84619 },
        { 0.63876, 0.36124, -78881549853.901581, 308383681846.22119 },
        { 0.63876, 0.36124, -11268792836.271654, 322230848443.36353 },
        { 0.60608, 0.39392, -5634396418.1358271, 161115424221.68176 },
        { 0.71728, 0.28272, -45075171345.086617, 299796481845.81561 },
        { 0.1761, 0.8239, -191569478216.6181, 174276279497.83276 },
        { 0.1761, 0.8239, -56343964181.358253, 309501793533.09265 } };

    // The bounds are then up to 9e11
    const double boundFactor = 2.5;

    for(bool isFeasible : { true, false })
    {
        Solver solver;
        applyTestMIPSolver(solver);
        auto env = solver.getEnvironment();
        env->reformulatedProblem = std::make_shared<Problem>(env);
        env->results->createIteration();

        MIPSolverHighs mip(env);
        mip.initializeProblem();
        mip.addVariable("w1", E_VariableType::Real, -148.71325555083737, 41633.000843997674, 0.0);
        mip.addVariable("w2", E_VariableType::Real, -453947498.44961482, 830.02538082285491, 0.0);

        for(size_t i = 0; i < columns.size(); i++)
            mip.addVariable("x" + std::to_string(i), E_VariableType::Real, boundFactor * columns[i][2],
                boundFactor * columns[i][3], 0.0);

        const int integerIndex = 2 + static_cast<int>(columns.size());
        mip.addVariable("i", E_VariableType::Integer, 0.0, 10.0, 0.0);

        // The product of y with a piecewise linear function, with the weights l0, l1 and l2 of its breakpoints
        const double largestY = 953.2135664285155;
        const int yIndex = integerIndex + 1;
        mip.addVariable("y", E_VariableType::Real, 44.89645752478159, largestY, 0.0);

        for(int i : { 0, 1, 2 })
            mip.addVariable("l" + std::to_string(i), E_VariableType::Real, 0.0, 1.0, 0.0);

        for(int i : { 0, 1, 2 })
            mip.addVariable("y" + std::to_string(i), E_VariableType::Real, 0.0, largestY, 0.0);

        mip.initializeObjective();
        mip.addLinearTermToObjective(1.0, integerIndex);
        mip.finalizeObjective(true);

        for(int row : { 0, 1 })
        {
            mip.initializeConstraint();
            mip.addLinearTermToConstraint(1.0, row);

            for(size_t i = 0; i < columns.size(); i++)
                mip.addLinearTermToConstraint(-columns[i][row], 2 + static_cast<int>(i));

            mip.finalizeConstraint("row", 0.0, 0.0, 0.0);
        }

        // l0 + l1 + l2 = 1, y = y0 + y1 + y2 and yi <= largestY*li
        mip.initializeConstraint();

        for(int i : { 0, 1, 2 })
            mip.addLinearTermToConstraint(1.0, yIndex + 1 + i);

        mip.finalizeConstraint("weights", 1.0, 1.0, 0.0);
        mip.initializeConstraint();
        mip.addLinearTermToConstraint(1.0, yIndex);

        for(int i : { 0, 1, 2 })
            mip.addLinearTermToConstraint(-1.0, yIndex + 4 + i);

        mip.finalizeConstraint("parts", 0.0, 0.0, 0.0);

        for(int i : { 0, 1, 2 })
        {
            mip.initializeConstraint();
            mip.addLinearTermToConstraint(1.0, yIndex + 4 + i);
            mip.addLinearTermToConstraint(-largestY, yIndex + 1 + i);
            mip.finalizeConstraint("part", SHOT_DBL_MIN, 0.0, 0.0);
        }

        // 2i >= 5 has the solution i = 3, and 2i >= 21 has none
        mip.initializeConstraint();
        mip.addLinearTermToConstraint(2.0, integerIndex);
        mip.finalizeConstraint("integer", isFeasible ? 5.0 : 21.0, SHOT_DBL_MAX, 0.0);

        mip.finalizeProblem();
        mip.initializeSolverSettings();
        mip.setSolutionLimit(2100000000);
        mip.setTimeLimit(10.0);
        mip.activateDiscreteVariables(true);

        auto status = mip.solveProblem();

        if(!isFeasible)
        {
            if(status != E_ProblemSolutionStatus::Infeasible)
            {
                std::cout << "An infeasible problem was not reported as infeasible.\n";
                return (false);
            }

            continue;
        }

        if(status != E_ProblemSolutionStatus::Optimal || mip.getNumberOfSolutions() == 0)
        {
            std::cout << "The feasible problem was not solved.\n";
            return (false);
        }

        if(std::abs(mip.getObjectiveValue(0) - 3.0) > 1e-3 || std::abs(mip.getDualObjectiveValue() - 3.0) > 1e-2
            || std::abs(mip.getVariableSolution(0).at(integerIndex) - 3.0) > 1e-3)
        {
            std::cout << "The objective value is " << mip.getObjectiveValue(0) << ", the dual bound "
                      << mip.getDualObjectiveValue() << " and the integer variable "
                      << mip.getVariableSolution(0).at(integerIndex) << " instead of 3.\n";
            return (false);
        }
    }

    return (true);
}

// The infeasibility repair must work for maximization problems, and when the objective is unbounded with the
// repairable cuts relaxed, with and without presolve
bool HighsRepairInfeasibilityTest()
{
    for(auto [isMinimization, presolve] : { std::pair { false, 1 }, { true, 1 }, { false, 0 }, { true, 0 } })
    {
        Solver solver;
        applyTestMIPSolver(solver);
        solver.updateSetting("Subsolver.Highs.Presolve", presolve);
        auto env = solver.getEnvironment();
        env->reformulatedProblem = std::make_shared<Problem>(env);
        env->results->createIteration();
        // The repair requires a generated cut to have been recorded
        env->dualSolver->generatedHyperplanes.push_back(std::make_shared<GeneratedHyperplane>());

        MIPSolverHighs mip(env);
        mip.initializeProblem();
        // Maximize an integer variable in [0, 10], or minimize a free variable
        if(isMinimization)
            mip.addVariable("x", E_VariableType::Real, -mip.getUnboundedVariableBoundValue(),
                mip.getUnboundedVariableBoundValue(), 0.0);
        else
            mip.addVariable("x", E_VariableType::Integer, 0.0, 10.0, 0.0);

        mip.addVariable("y", E_VariableType::Binary, 0.0, 1.0, 0.0);
        mip.initializeObjective();
        mip.addLinearTermToObjective(1.0, 0);
        mip.finalizeObjective(isMinimization);
        mip.finalizeProblem();
        mip.setSolutionLimit(2100000000);
        mip.setTimeLimit(10.0);

        // The repairable cuts x >= 2 and x <= 1 contradict each other
        std::map<int, double> terms = { { 0, 1.0 } };
        mip.addLinearConstraint(terms, -2.0, "lower", true, true);
        mip.addLinearConstraint(terms, 1.0, "upper", false, true);

        if(mip.solveProblem() != E_ProblemSolutionStatus::Infeasible)
        {
            std::cout << "The problem with the contradicting cuts is not infeasible.\n";
            return (false);
        }

        if(!mip.repairInfeasibility())
        {
            std::cout << "The infeasibility repair failed for a " << (isMinimization ? "minimization" : "maximization")
                      << " problem.\n";
            return (false);
        }

        if(env->results->getCurrentIteration()->numberOfInfeasibilityRepairedConstraints == 0)
        {
            std::cout << "No constraint was relaxed by the infeasibility repair.\n";
            return (false);
        }

        auto status = mip.solveProblem();

        if(status != E_ProblemSolutionStatus::Optimal)
        {
            std::cout << "The repaired problem is not solved to optimality, status " << static_cast<int>(status)
                      << ".\n";
            return (false);
        }
    }

    return (true);
}

// When the rows the repair may not relax contradict each other, the repair must fail without changing a row
bool HighsRepairInfeasibilityNotRepairableTest()
{
    Solver solver;
    applyTestMIPSolver(solver);
    auto env = solver.getEnvironment();
    env->reformulatedProblem = std::make_shared<Problem>(env);
    env->results->createIteration();
    // The repair requires a generated cut to have been recorded
    env->dualSolver->generatedHyperplanes.push_back(std::make_shared<GeneratedHyperplane>());

    MIPSolverHighs mip(env);
    mip.initializeProblem();
    mip.addVariable("x", E_VariableType::Integer, 0.0, 10.0, 0.0);
    mip.addVariable("y", E_VariableType::Binary, 0.0, 1.0, 0.0);
    mip.initializeObjective();
    mip.addLinearTermToObjective(1.0, 0);
    mip.finalizeObjective(true);
    mip.finalizeProblem();
    mip.setSolutionLimit(2100000000);
    mip.setTimeLimit(10.0);

    // The cuts x >= 2 and x <= 1 may not be relaxed, while the cut x + y <= 3 may be
    std::map<int, double> terms = { { 0, 1.0 } };
    mip.addLinearConstraint(terms, -2.0, "lower", true, false);
    mip.addLinearConstraint(terms, 1.0, "upper", false, false);
    std::map<int, double> repairableTerms = { { 0, 1.0 }, { 1, 1.0 } };
    mip.addLinearConstraint(repairableTerms, -3.0, "repairable", false, true);

    if(mip.solveProblem() != E_ProblemSolutionStatus::Infeasible)
    {
        std::cout << "The problem with the contradicting cuts is not infeasible.\n";
        return (false);
    }

    if(mip.repairInfeasibility())
    {
        std::cout << "The infeasibility repair succeeded although only the contradicting cuts could be relaxed.\n";
        return (false);
    }

    if(mip.getConstraintUpperBound(2) != 3.0)
    {
        std::cout << "The failed infeasibility repair changed the repairable cut to " << mip.getConstraintUpperBound(2)
                  << ".\n";
        return (false);
    }

    return (true);
}

// HiGHS compares the time limit of an LP with the run time accumulated over all solves of the instance. A time limit
// longer than one solve, but shorter than the solves before it together, must not stop the next LP solve at once.
bool HighsLPTimeLimitAfterEarlierSolvesTest()
{
    Solver solver;
    applyTestMIPSolver(solver);
    auto env = solver.getEnvironment();
    solver.updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    env->reformulatedProblem = std::make_shared<Problem>(env);

    MIPSolverHighs lp(env);
    lp.initializeProblem();

    // A dense random LP, so that solving it from scratch takes a measurable time
    const int numberOfVariables = 600;
    const int numberOfConstraints = 500;
    std::mt19937 generator(1);
    std::uniform_real_distribution<double> distribution(0.0, 1.0);

    for(int i = 0; i < numberOfVariables; i++)
        lp.addVariable(fmt::format("x{}", i), E_VariableType::Real, 0.0, 10.0, 0.0);

    lp.initializeObjective();

    for(int i = 0; i < numberOfVariables; i++)
        lp.addLinearTermToObjective(-distribution(generator), i);

    lp.finalizeObjective(true);
    lp.finalizeProblem();

    for(int j = 0; j < numberOfConstraints; j++)
    {
        std::map<int, double> terms;

        for(int i = 0; i < numberOfVariables; i++)
        {
            if(distribution(generator) < 0.3)
                terms.emplace(i, distribution(generator));
        }

        if(lp.addLinearConstraint(terms, -1.0, fmt::format("c{}", j)) < 0)
            return (false);
    }

    lp.setSolutionLimit(2100000000);
    lp.setTimeLimit(100.0);

    auto started = std::chrono::steady_clock::now();
    auto status = lp.solveProblem();
    double firstSolveTime = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();

    if(status != E_ProblemSolutionStatus::Optimal)
    {
        std::cout << "The first LP is not solved to optimality, status " << static_cast<int>(status) << ".\n";
        return (false);
    }

    std::cout << fmt::format("The first LP was solved in {:.4f} s.\n", firstSolveTime);

    // Each following solve is warm started and changes the bound of one variable that is nonzero in the solution, so
    // it takes a few simplex iterations, which are much faster than solving from scratch. The time limit is below the
    // accumulated run time, but leaves the warm-started solve slack on a loaded machine
    for(int k = 0; k < 5; k++)
    {
        auto solution = lp.getVariableSolution(0);
        int index
            = static_cast<int>(std::distance(solution.begin(), std::max_element(solution.begin(), solution.end())));
        lp.updateVariableBound(index, 0.0, solution[index] / 2.0);
        lp.setTimeLimit(0.9 * firstSolveTime);

        status = lp.solveProblem();

        if(status != E_ProblemSolutionStatus::Optimal)
        {
            std::cout << fmt::format("The LP after {} bound changes is not solved to optimality, status {}.\n", k + 1,
                static_cast<int>(status));
            return (false);
        }
    }

    return (true);
}

bool HighsSchedulerChangedDuringSolveTest(std::string filename, std::string otherFilename, double correctObjectiveValue)
{
    // HiGHS has one scheduler of threads for the process, and a solve that asks for another number of threads than it
    // was created with fails. A solver whose number of threads was set when its problem was set up therefore failed
    // when another solver in the process, e.g., a nested SHOT solver for the fixed-integer NLP problems, used another
    // number of threads while it was solving: its next MIP problem was reported as a numerical issue. Here another
    // solver with two threads is run from a callback of the solver with one thread.

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Termination.TimeLimit", 60.0);
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Highs));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Primal.FixedInteger.Use", false);

    if(!solver->setProblem(filename))
    {
        std::cout << "Error while reading problem " << filename << '\n';
        return (false);
    }

    bool isOtherSolved = false;

    solver->registerCallback<TerminationCheckContext>(
        [&](TerminationCheckContext& context)
        {
            if(isOtherSolved || context.getIterationNumber() < 2)
                return;

            auto otherSolver = createTestSolver();
            otherSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            otherSolver->updateSetting("Termination.TimeLimit", 10.0);
            otherSolver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Highs));
            otherSolver->updateSetting("Dual.MIP.NumberOfThreads", 2);

            isOtherSolved = otherSolver->setProblem(otherFilename) && otherSolver->solveProblem();
        });

    solver->solveProblem();

    if(!isOtherSolved)
    {
        std::cout << "The other problem " << otherFilename << " was not solved from the callback.\n";
        return (false);
    }

    if(!solver->hasPrimalSolution()
        || std::abs(solver->getPrimalSolution().objValue - correctObjectiveValue)
            > 1e-3 * std::abs(correctObjectiveValue))
    {
        std::cout << "The problem was not solved to the objective " << correctObjectiveValue
                  << ", terminated with: " << env->results->terminationReasonDescription << '\n';
        return (false);
    }

    std::cout << "Solved to the objective " << solver->getPrimalSolution().objValue << " with the problem "
              << otherFilename << " solved in between.\n";

    return (true);
}

int HighsTest(int argc, char* argv[])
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
    case 12:
        std::cout << "Starting test with another number of threads in HiGHS during a solve." << std::endl;
        passed = HighsSchedulerChangedDuringSolveTest("data/synthes1.osil", "data/tls2.osil", 6.00976);
        std::cout << "Finished test with another number of threads in HiGHS during a solve." << std::endl;
        break;
    case 13:
        std::cout << "Testing HiGHS callback time limits before iteration throttling." << std::endl;
        passed = HighsCallbackTimeLimitTest();
        break;
    case 14:
        std::cout << "Testing unsafe integer domains without HiGHS presolve." << std::endl;
        passed = HighsLargeIntegerDomainWithoutPresolveTest();
        break;
    case 15:
        std::cout << "Testing the HiGHS infeasibility repair for minimization and maximization problems." << std::endl;
        passed = HighsRepairInfeasibilityTest();
        break;
    case 16:
        std::cout << "Testing an LP time limit in HiGHS after earlier solves of the same instance." << std::endl;
        passed = HighsLPTimeLimitAfterEarlierSolvesTest();
        break;
    case 17:
        std::cout << "Testing a failed HiGHS infeasibility repair when the cuts it may not relax contradict each other."
                  << std::endl;
        passed = HighsRepairInfeasibilityNotRepairableTest();
        break;
    case 18:
        std::cout << "Testing that HiGHS keeps small coefficients of variables with large bounds." << std::endl;
        passed = HighsSmallCoefficientsTest();
        break;
    case 19:
        std::cout << "Testing that small coefficients are replaced without cutting off feasible points." << std::endl;
        passed = HighsReplacedSmallCoefficientsTest();
        break;
    case 20:
        std::cout << "Testing small coefficients in the envelopes of products with an almost fixed variable."
                  << std::endl;
        passed = HighsSmallCoefficientsInEnvelopesTest();
        break;
    case 21:
        std::cout << "Testing a feasible problem with very large bounds." << std::endl;
        passed = HighsVeryLargeBoundsTest();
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
