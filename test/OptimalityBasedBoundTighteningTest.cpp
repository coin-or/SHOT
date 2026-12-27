/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

/* Tests of optimality-based bound tightening, which minimizes and maximizes the variables over an LP relaxation with
   the linear constraints and envelopes of the nonlinear terms and subexpressions, solved by every available MIP
   solver. */

#include "../src/Solver.h"
#include "../src/DualSolver.h"
#include "../src/Environment.h"
#include "../src/Results.h"
#include "../src/Settings.h"
#include "../src/Structs.h"
#include "../src/MIPSolver/IMIPSolver.h"
#include "../src/Model/Constraints.h"
#include "../src/Model/NonlinearExpressions.h"
#include "../src/Model/OptimalityBasedBoundTighteningRelaxation.h"
#include "../src/Model/ObjectiveFunction.h"
#include "../src/Model/Problem.h"
#include "../src/Model/Terms.h"
#include "../src/Model/Variables.h"
#include "../src/Tasks/TaskPerformIncumbentOptimalityBasedBoundTightening.h"
#include "../src/Tasks/TaskPerformOptimalityBasedBoundTightening.h"
#include "../src/Tasks/TaskPushBoundsToDualProblem.h"
#include "TestSolverCommon.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <random>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

using namespace SHOT;

namespace
{
std::vector<std::pair<std::string, ES_MIPSolver>> getMIPSolvers()
{
    std::vector<std::pair<std::string, ES_MIPSolver>> solvers;

#ifdef HAS_CBC
    solvers.emplace_back("Cbc", ES_MIPSolver::Cbc);
#endif
#ifdef HAS_CPLEX
    solvers.emplace_back("Cplex", ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    solvers.emplace_back("Gurobi", ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_HIGHS
    solvers.emplace_back("Highs", ES_MIPSolver::Highs);
#endif
#ifdef HAS_SCIP
    solvers.emplace_back("SCIP", ES_MIPSolver::SCIP);
#endif

    return (solvers);
}

std::unique_ptr<Solver> createSolver(ES_MIPSolver mipSolver, bool useOBBT)
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Presolve.OptimalityBased.Use", useOBBT);
    return (solver);
}

NonlinearExpressionPtr exp(const VariablePtr& variable)
{
    return (std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(variable)));
}

LinearConstraintPtr linearConstraint(
    const std::string& name, std::vector<std::pair<double, VariablePtr>> terms, double lower, double upper)
{
    auto constraint = std::make_shared<LinearConstraint>(name, lower, upper);

    for(auto& [coefficient, variable] : terms)
        constraint->add(std::make_shared<LinearTerm>(coefficient, variable));

    return (constraint);
}

QuadraticConstraintPtr quadraticConstraint(const std::string& name,
    std::vector<std::tuple<double, VariablePtr, VariablePtr>> terms, double lower, double upper)
{
    auto constraint = std::make_shared<QuadraticConstraint>(name, lower, upper);

    for(auto& [coefficient, first, second] : terms)
        constraint->add(std::make_shared<QuadraticTerm>(coefficient, first, second));

    return (constraint);
}

// x + y = 1 and x - y = 0 with x, y in [-10, 10] give x = y = 0.5, which FBBT does not find from the rows one at a
// time. The constraint exp(x) + exp(y) <= 100 makes the problem nonlinear.
ProblemPtr createCoupledLinearProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
    problem->add(Variables { x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    problem->add(linearConstraint("sum", { { 1.0, x }, { 1.0, y } }, 1.0, 1.0));
    problem->add(linearConstraint("difference", { { 1.0, x }, { -1.0, y } }, 0.0, 0.0));
    problem->add(std::make_shared<NonlinearConstraint>(
        "exp", std::make_shared<ExpressionSum>(exp(x), exp(y)), SHOT_DBL_MIN, 100.0));

    problem->finalize();
    return (problem);
}

bool coupledLinearBoundsTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(bool useOBBT : { true, false })
        {
            auto solver = createSolver(mipSolver, useOBBT);
            auto env = solver->getEnvironment();
            auto problem = createCoupledLinearProblem(env);

            if(!solver->setProblem(problem))
            {
                std::cout << name << ": the problem could not be set.\n";
                passed = false;
                continue;
            }

            auto x = problem->getVariable(0);
            auto y = problem->getVariable(1);

            std::cout << name << ", OBBT " << useOBBT << ": x in [" << x->lowerBound << ", " << x->upperBound
                      << "], y in [" << y->lowerBound << ", " << y->upperBound << "]\n";

            bool isTight = std::abs(x->lowerBound - 0.5) < 1e-5 && std::abs(x->upperBound - 0.5) < 1e-5
                && std::abs(y->lowerBound - 0.5) < 1e-5 && std::abs(y->upperBound - 0.5) < 1e-5;

            // The bounds must contain the solution, and only OBBT finds it
            bool isValid = x->lowerBound <= 0.5 && x->upperBound >= 0.5 && y->lowerBound <= 0.5 && y->upperBound >= 0.5;

            bool isTightExpected = useOBBT;

            if(!isValid || isTight != isTightExpected)
            {
                std::cout << "  FAILED: expected x and y " << (isTightExpected ? "close to" : "not tightened to")
                          << " 0.5.\n";
                passed = false;
            }
        }
    }

    return (passed);
}

// x, y, z in [0, 4] with x*y + y*z <= 6, x + y + z = 4, x - z = 0, x^2 + z^2 >= 1 and exp(y) <= 20, so that the
// products share variables. The feasible points have z = x in [1/sqrt(2), 2] and y = 4 - 2x in [0, 4 - sqrt(2)].
ProblemPtr createQuadraticProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 4.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 4.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 4.0);
    problem->add(Variables { x, y, z });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(objective);

    problem->add(quadraticConstraint("products", { { 1.0, x, y }, { 1.0, y, z } }, SHOT_DBL_MIN, 6.0));
    problem->add(linearConstraint("sum", { { 1.0, x }, { 1.0, y }, { 1.0, z } }, 4.0, 4.0));
    problem->add(linearConstraint("difference", { { 1.0, x }, { -1.0, z } }, 0.0, 0.0));
    problem->add(quadraticConstraint("squares", { { 1.0, x, x }, { 1.0, z, z } }, 1.0, SHOT_DBL_MAX));
    problem->add(std::make_shared<NonlinearConstraint>("exp", exp(y), SHOT_DBL_MIN, 20.0));

    problem->finalize();
    return (problem);
}

bool quadraticRelaxationTest()
{
    bool passed = true;
    double sqrtHalf = std::sqrt(0.5);

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        auto env = solver->getEnvironment();
        auto problem = createQuadraticProblem(env);

        if(!solver->setProblem(problem))
        {
            std::cout << name << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        auto x = problem->getVariable(0);
        auto y = problem->getVariable(1);
        auto z = problem->getVariable(2);

        std::cout << name << ": x in [" << x->lowerBound << ", " << x->upperBound << "], y in [" << y->lowerBound
                  << ", " << y->upperBound << "], z in [" << z->lowerBound << ", " << z->upperBound << "]\n";

        // The bounds contain the feasible points
        bool isValid = x->lowerBound <= sqrtHalf && x->upperBound >= 2.0 && y->lowerBound <= 0.0
            && y->upperBound >= 4.0 - 2.0 * sqrtHalf && z->lowerBound <= sqrtHalf && z->upperBound >= 2.0;

        // x <= 2 and z <= 2 follow from combining the linear constraints, which FBBT does not do
        bool isTightened = x->upperBound < 2.0 + 1e-5 && z->upperBound < 2.0 + 1e-5;

        if(!isValid || !isTightened)
        {
            std::cout << "  FAILED: expected valid bounds, with x <= 2 and z <= 2.\n";
            passed = false;
        }
    }

    return (passed);
}

// x + y >= 5 with x, y in [0, 2] has an infeasible relaxation. An infeasible LP problem stops the tightening, but the
// problem is not declared infeasible, since the status of a badly scaled LP problem is not reliable. FBBT is turned
// off, since it shows that the problem is infeasible.
ProblemPtr createInfeasibleProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 2.0);
    problem->add(Variables { x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    problem->add(linearConstraint("sum", { { 1.0, x }, { 1.0, y } }, 5.0, SHOT_DBL_MAX));
    problem->add(std::make_shared<NonlinearConstraint>("exp", exp(x), SHOT_DBL_MIN, 100.0));
    problem->finalize();

    return (problem);
}

bool infeasibleRelaxationTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        {
            auto solver = createSolver(mipSolver, true);
            auto env = solver->getEnvironment();
            auto problem = createInfeasibleProblem(env);

            TaskPerformOptimalityBasedBoundTightening task(env, problem);
            task.run();

            std::cout << name << ": stopped by an infeasible LP problem " << task.isStoppedByInfeasibleLP << ", "
                      << task.numberOfTightenedBounds << " bounds tightened\n";

            if(!task.isStoppedByInfeasibleLP || task.numberOfTightenedBounds != 0)
            {
                std::cout << "  FAILED: expected the tightening to stop without tightening a bound.\n";
                passed = false;
            }
        }

        auto solver = createSolver(mipSolver, true);
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        auto env = solver->getEnvironment();
        auto problem = createInfeasibleProblem(env);

        if(!solver->setProblem(problem))
        {
            std::cout << name << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        std::cout << name << ": infeasibility proven by bound tightening " << env->results->isInfeasibilityProven
                  << "\n";

        if(env->results->isInfeasibilityProven)
        {
            std::cout << "  FAILED: expected the problem not to be declared infeasible by the tightening.\n";
            passed = false;
        }
    }

    return (passed);
}

// An artificial bound is not a bound of the problem: x + y >= 50 with y in [0, 1] and x in [0, 10], where the upper
// bound of x is artificial, has the relaxation x >= 49, which does not contradict the missing upper bound
bool artificialBoundTest()
{
    auto solver = createSolver(getMIPSolvers().front().second, true);
    solver->updateSetting(
        "Presolve.OptimalityBased.VariableSelection", static_cast<int>(ES_OptimalityBasedVariableSelection::All));
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
    x->properties.hasArtificialUpperBound = true;
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 1.0);
    problem->add(Variables { x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    problem->add(linearConstraint("sum", { { 1.0, x }, { 1.0, y } }, 50.0, SHOT_DBL_MAX));
    problem->add(std::make_shared<NonlinearConstraint>("exp", exp(y), SHOT_DBL_MIN, 2.0));
    problem->finalize();

    TaskPerformOptimalityBasedBoundTightening task(env, problem);
    task.run();

    std::cout << "Artificial bound: stopped by an infeasible LP problem " << task.isStoppedByInfeasibleLP << ", x in ["
              << x->lowerBound << ", " << x->upperBound << "]\n";

    // The lower bound 49 contradicts the artificial upper bound, so it is not applied either
    return (!task.isStoppedByInfeasibleLP && x->lowerBound == 0.0 && x->upperBound == 10.0);
}

// A badly scaled relaxation: a*b + c = 1 with a in [1e-8, 1], b >= 0.01 and c in [0, 1], where FBBT derives b <= 1e8
// by dividing by the lower bound of a, and b*d + a*d <= 2 with d in [0, 1], so that the products share variables.
// The envelopes of these products have coefficients from 1e-8 to 1e8. The bounds must contain the feasible points at
// the extremes of the variables.
bool badlyScaledRelaxationTest()
{
    bool passed = true;

    std::vector<std::vector<double>> feasiblePoints
        = { { 1e-8, 1e8, 0.0, 0.0 }, { 1.0, 0.01, 0.99, 1.0 }, { 0.5, 1.0, 0.5, 1.0 }, { 1.0, 1.0, 0.0, 1.0 } };

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        auto env = solver->getEnvironment();

        auto problem = std::make_shared<Problem>(env);
        auto a = std::make_shared<Variable>("a", E_VariableType::Real, 1e-8, 1.0);
        auto b = std::make_shared<Variable>("b", E_VariableType::Real, 0.01, SHOT_DBL_MAX);
        auto c = std::make_shared<Variable>("c", E_VariableType::Real, 0.0, 1.0);
        auto d = std::make_shared<Variable>("d", E_VariableType::Real, 0.0, 1.0);
        problem->add(Variables { a, b, c, d });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, c));
        problem->add(objective);

        auto product = quadraticConstraint("product", { { 1.0, a, b } }, 1.0, 1.0);
        product->add(std::make_shared<LinearTerm>(1.0, c));
        problem->add(product);
        problem->add(quadraticConstraint("shared", { { 1.0, b, d }, { 1.0, a, d } }, SHOT_DBL_MIN, 2.0));
        problem->add(std::make_shared<NonlinearConstraint>("exp", exp(c), SHOT_DBL_MIN, 10.0));
        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << name << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        std::cout << name << ":";

        for(auto& V : problem->allVariables)
            std::cout << " " << V->name << " in [" << V->lowerBound << ", " << V->upperBound << "]";

        std::cout << ", infeasibility proven " << env->results->isInfeasibilityProven << "\n";

        bool isValid = !env->results->isInfeasibilityProven;

        for(auto& P : feasiblePoints)
        {
            for(size_t i = 0; i < P.size(); i++)
            {
                auto V = problem->getVariable(static_cast<int>(i));
                double tolerance = 1e-6 * std::max(1.0, std::abs(P[i]));
                isValid = isValid && V->lowerBound <= P[i] + tolerance && V->upperBound >= P[i] - tolerance;
            }
        }

        if(!isValid)
        {
            std::cout << "  FAILED: expected bounds that contain the feasible points.\n";
            passed = false;
        }
    }

    return (passed);
}
NonlinearExpressionPtr variable(const VariablePtr& variable)
{
    return (std::make_shared<ExpressionVariable>(variable));
}

NonlinearExpressionPtr constant(double value) { return (std::make_shared<ExpressionConstant>(value)); }

NonlinearExpressionPtr difference(const NonlinearExpressionPtr& first, const NonlinearExpressionPtr& second)
{
    return (std::make_shared<ExpressionSum>(first, std::make_shared<ExpressionNegate>(second)));
}

NonlinearExpressionPtr sum(const NonlinearExpressionPtr& first, const NonlinearExpressionPtr& second)
{
    return (std::make_shared<ExpressionSum>(first, second));
}

NonlinearExpressionPtr product(const NonlinearExpressionPtr& first, const NonlinearExpressionPtr& second)
{
    return (std::make_shared<ExpressionProduct>(first, second));
}

NonlinearExpressionPtr power(const NonlinearExpressionPtr& base, double exponent)
{
    return (std::make_shared<ExpressionPower>(base, constant(exponent)));
}

// The relaxation of nonlinear expressions of all kinds with envelopes, which share variables and subexpressions, e.g.,
// x - y. Each row that relaxes the definition of an auxiliary column must hold at the points of the domain with the
// values of the auxiliary columns given by their definitions, and the valid bounds of the columns must contain these
// values. Equal subexpressions must share their column.
bool envelopeValidityTest()
{
    auto solver = createSolver(getMIPSolvers().front().second, false);
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.5, 4.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -1.0, 1.0);

    // Bounds too large for the envelopes, but not for the bounds of the auxiliary columns
    auto u = std::make_shared<Variable>("u", E_VariableType::Real, 2e6, 4e6);
    problem->add(Variables { x, y, z, u });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    auto X = [&]() { return (variable(x)); };
    auto Y = [&]() { return (variable(y)); };
    auto Z = [&]() { return (variable(z)); };
    auto U = [&]() { return (variable(u)); };

    // exp(x - y) + x*y + exp(x*y) <= 50 and |x - y| + x*y*z <= 100 share x - y and x*y, also with the quadratic
    // term and the monomial term that finalizing the problem extracts
    problem->add(std::make_shared<NonlinearConstraint>("shared1",
        std::make_shared<ExpressionSum>(NonlinearExpressions { std::make_shared<ExpressionExp>(difference(X(), Y())),
            product(X(), Y()), std::make_shared<ExpressionExp>(product(X(), Y())) }),
        SHOT_DBL_MIN, 50.0));
    problem->add(std::make_shared<NonlinearConstraint>("shared2",
        sum(std::make_shared<ExpressionAbs>(difference(X(), Y())), product(product(X(), Y()), Z())), SHOT_DBL_MIN,
        100.0));

    // The other functions, of shared subexpressions
    NonlinearExpressions terms {
        std::make_shared<ExpressionLog>(sum(X(), constant(3.0))),
        std::make_shared<ExpressionSquareRoot>(sum(Y(), constant(1.0))),
        std::make_shared<ExpressionInvert>(sum(X(), constant(3.0))),
        std::make_shared<ExpressionDivide>(X(), sum(Y(), constant(1.0))),
        std::make_shared<ExpressionAbs>(difference(X(), Y())),
        std::make_shared<ExpressionCosh>(Z()),
        std::make_shared<ExpressionSignPower>(X(), 1.5),
        std::make_shared<ExpressionSignPower>(Z(), 0.5),
        std::make_shared<ExpressionSignPower>(difference(X(), Y()), 1.852),
        power(difference(X(), Y()), 5.0),
        power(X(), 3.0),
        power(Y(), 3.0),
        power(sum(Y(), constant(1.0)), -2.0),
        power(sum(X(), constant(3.0)), -1.5),
        power(Y(), 2.5),
        product(std::make_shared<ExpressionSquareRoot>(U()), Y()),
        std::make_shared<ExpressionLog>(product(U(), U())),
        product(U(), std::make_shared<ExpressionExp>(Z())),
        std::make_shared<ExpressionExp>(power(difference(X(), Z()), 2.0)),
        std::make_shared<ExpressionSquare>(std::make_shared<ExpressionLog>(sum(Y(), constant(1.0)))),
        product(constant(2.0), std::make_shared<ExpressionExp>(product(X(), Z()))),
        std::make_shared<ExpressionSin>(difference(X(), Y())),
        std::make_shared<ExpressionCos>(difference(X(), Y())),
        std::make_shared<ExpressionTan>(Z()),
        std::make_shared<ExpressionArcSin>(Z()),
        std::make_shared<ExpressionArcCos>(product(Z(), constant(0.5))),
        std::make_shared<ExpressionArcTan>(product(X(), Y())),
        std::make_shared<ExpressionSinh>(X()),
        std::make_shared<ExpressionTanh>(difference(X(), Y())),
        std::make_shared<ExpressionErrorFunction>(product(X(), Y())),
        std::make_shared<ExpressionSin>(product(X(), Y())),
    };

    problem->add(
        std::make_shared<NonlinearConstraint>("functions", std::make_shared<ExpressionSum>(terms), SHOT_DBL_MIN, 1e4));
    problem->finalize();

    OptimalityBasedBoundTighteningRelaxation relaxation(problem);
    bool passed = true;

    for(auto& C : problem->numericConstraints)
    {
        if(!relaxation.addConstraint(C))
        {
            std::cout << "  FAILED: the constraint " << C->name << " was left out.\n";
            passed = false;
        }
    }

    std::cout << relaxation.columns.size() << " columns (" << relaxation.numberOfLinearColumns << " linear, "
              << relaxation.numberOfProductColumns << " products, " << relaxation.numberOfFunctionColumns
              << " functions), " << relaxation.rows.size() << " rows, " << relaxation.numberOfEnvelopeRows
              << " envelope rows (" << relaxation.numberOfSkippedEnvelopeRows << " left out)\n";

    // In the first two constraints: the columns x - y, x*y, x*y*z, exp(x - y), exp(x*y) and |x - y|
    OptimalityBasedBoundTighteningRelaxation sharedRelaxation(problem);
    sharedRelaxation.addConstraint(problem->numericConstraints[0]);
    sharedRelaxation.addConstraint(problem->numericConstraints[1]);

    if(sharedRelaxation.numberOfLinearColumns != 1 || sharedRelaxation.numberOfProductColumns != 2
        || sharedRelaxation.numberOfFunctionColumns != 3)
    {
        std::cout << "  FAILED: expected 1 linear, 2 product and 3 function columns with shared subexpressions, got "
                  << sharedRelaxation.numberOfLinearColumns << ", " << sharedRelaxation.numberOfProductColumns
                  << " and " << sharedRelaxation.numberOfFunctionColumns << ".\n";
        passed = false;
    }

    VectorDouble lowerBounds;
    VectorDouble upperBounds;
    relaxation.getValidColumnBounds(problem, lowerBounds, upperBounds);

    std::mt19937 generator(1);
    int numberOfViolations = 0;

    for(int k = 0; k < 2000; k++)
    {
        VectorDouble point;

        for(auto& V : problem->allVariables)
        {
            // The bounds themselves, then points in the interior
            if(k < 8)
                point.push_back(((k >> V->getIndex()) & 1) ? V->upperBound : V->lowerBound);
            else
                point.push_back(std::uniform_real_distribution<double>(V->lowerBound, V->upperBound)(generator));
        }

        auto values = relaxation.calculateColumnValues(point);

        for(size_t j = 0; j < values.size(); j++)
        {
            double tolerance = 1e-9 * std::max(1.0, std::abs(values[j]));

            if(!std::isfinite(values[j]) || values[j] < lowerBounds[j] - tolerance
                || values[j] > upperBounds[j] + tolerance || values[j] < relaxation.columns[j].lowerBound - tolerance
                || values[j] > relaxation.columns[j].upperBound + tolerance)
            {
                if(numberOfViolations++ < 5)
                {
                    std::cout << "  FAILED: column " << relaxation.columns[j].name << " = " << values[j]
                              << " outside its bounds\n";
                }
            }
        }

        for(auto& R : relaxation.rows)
        {
            if(!R.isDefinition)
                continue;

            double activity = 0.0;
            double magnitude = 1.0;

            for(auto& T : R.terms)
            {
                activity += T.value * values[T.index];
                magnitude = std::max(magnitude, std::abs(T.value * values[T.index]));
            }

            double tolerance = 1e-9 * magnitude;

            if(activity < R.lowerBound - tolerance || activity > R.upperBound + tolerance)
            {
                if(numberOfViolations++ < 5)
                {
                    std::cout << "  FAILED: row " << R.name << " violated: " << R.lowerBound << " <= " << activity
                              << " <= " << R.upperBound << "\n";
                }
            }
        }
    }

    if(numberOfViolations > 0)
    {
        std::cout << "  FAILED: " << numberOfViolations << " violations.\n";
        passed = false;
    }

    return (passed);
}

// exp(x - y) <= 1 and (x - y)^2 + x*y <= 20 with x + y = 4 and x, y in [0, 10], which share x - y. The feasible points
// have x in [0, 2] and y = 4 - x. The bounds x <= 2 and y >= 2 follow from the tangent of the exponential function
// at zero, exp(w) >= 1 + w, of the column w = x - y, together with x + y = 4.
bool nonlinearRelaxationTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        auto env = solver->getEnvironment();

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
        problem->add(Variables { x, y });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);

        auto w = [&]() { return (difference(variable(x), variable(y))); };

        problem->add(linearConstraint("sum", { { 1.0, x }, { 1.0, y } }, 4.0, 4.0));
        problem->add(
            std::make_shared<NonlinearConstraint>("exp", std::make_shared<ExpressionExp>(w()), SHOT_DBL_MIN, 1.0));
        problem->add(std::make_shared<NonlinearConstraint>(
            "square", sum(power(w(), 2.0), product(variable(x), variable(y))), SHOT_DBL_MIN, 20.0));
        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << name << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        std::cout << name << ": x in [" << x->lowerBound << ", " << x->upperBound << "], y in [" << y->lowerBound
                  << ", " << y->upperBound << "]\n";

        bool isValid = x->lowerBound <= 0.0 && x->upperBound >= 2.0 && y->lowerBound <= 2.0 && y->upperBound >= 4.0;
        bool isTightened = x->upperBound < 2.0 + 1e-5 && y->lowerBound > 2.0 - 1e-5;

        if(!isValid || !isTightened)
        {
            std::cout << "  FAILED: expected valid bounds, with x <= 2 and y >= 2.\n";
            passed = false;
        }
    }

    return (passed);
}

// The rows with fixed slopes of the functions without a known curvature, e.g., sin, over domains with several periods,
// partly outside the domain of the function, e.g., asin, and in different branches of tan, and the envelopes of odd
// powers and sign powers over domains that contain zero: where a line from a bound touches the function inside the
// domain and where it does not, so that the envelope is the secant, and with a bound too large for the envelopes, so
// that only one side has rows. Each definition row must hold at the points of a fine grid over the domain, and each
// function must get rows.
bool fixedSlopeEnvelopeTest()
{
    auto solver = createSolver(getMIPSolvers().front().second, false);
    auto env = solver->getEnvironment();

    using Maker = std::function<NonlinearExpressionPtr(NonlinearExpressionPtr)>;

    // MSVC does not accept the type of a parameter of the enclosing lambda in a lambda that does not capture it
    auto make = [](auto type) -> Maker
    { return [type](NonlinearExpressionPtr child) { return (std::make_shared<decltype(type)>(child)); }; };

    auto makePower = [](double exponent) -> Maker
    { return [exponent](NonlinearExpressionPtr child) { return (power(child, exponent)); }; };

    auto makeSignPower = [](double exponent) -> Maker
    {
        return [exponent](NonlinearExpressionPtr child)
        { return (std::make_shared<ExpressionSignPower>(child, exponent)); };
    };

    struct Case
    {
        std::string name;
        Maker function;
        double lower;
        double upper;

        // The domain of the function
        double domainLower = -1e300;
        double domainUpper = 1e300;
    };

    std::vector<Case> cases {
        { "sin", make(ExpressionSin()), -1.0, 2.5 },
        { "sin", make(ExpressionSin()), -10.0, 7.0 },
        { "sin", make(ExpressionSin()), 0.1, 0.2 },
        { "sin", make(ExpressionSin()), 2.0, 4.0 },
        { "sin", make(ExpressionSin()), -100.0, 100.0 },
        { "cos", make(ExpressionCos()), -1.0, 2.5 },
        { "cos", make(ExpressionCos()), -10.0, 7.0 },
        { "cos", make(ExpressionCos()), 2.0, 4.0 },
        { "cos", make(ExpressionCos()), -100.0, 100.0 },
        { "tan", make(ExpressionTan()), -1.2, 1.4 },
        { "tan", make(ExpressionTan()), 2.0, 4.0 },
        { "tan", make(ExpressionTan()), -1.5, -1.0 },
        { "asin", make(ExpressionArcSin()), -0.9, 0.6 },
        { "asin", make(ExpressionArcSin()), -1.0, 1.0 },
        { "asin", make(ExpressionArcSin()), -2.0, 0.5, -1.0, 1.0 },
        { "acos", make(ExpressionArcCos()), -0.9, 0.6 },
        { "acos", make(ExpressionArcCos()), -1.0, 1.0 },
        { "acos", make(ExpressionArcCos()), -0.5, 3.0, -1.0, 1.0 },
        { "atan", make(ExpressionArcTan()), -5.0, 3.0 },
        { "atan", make(ExpressionArcTan()), 0.0, 10.0 },
        { "sinh", make(ExpressionSinh()), -3.0, 2.0 },
        { "sinh", make(ExpressionSinh()), 1.0, 4.0 },
        { "tanh", make(ExpressionTanh()), -3.0, 2.0 },
        { "tanh", make(ExpressionTanh()), -0.5, 4.0 },
        { "erf", make(ExpressionErrorFunction()), -2.0, 1.5 },
        { "erf", make(ExpressionErrorFunction()), 0.5, 3.0 },
        { "x^3", makePower(3.0), -2.0, 3.0 },
        { "x^3", makePower(3.0), -1.0, 0.3 },
        { "x^3", makePower(3.0), -0.3, 1.0 },
        { "x^3", makePower(3.0), -2.0, 1e7 },
        { "x^3", makePower(3.0), -1e7, 2.0 },
        { "x^5", makePower(5.0), -2.0, 1.0 },
        { "signpower(x, 1.852)", makeSignPower(1.852), -3.0, 2.0 },
        { "signpower(x, 2)", makeSignPower(2.0), -0.5, 4.0 },
    };

    bool passed = true;

    for(auto& C : cases)
    {
        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, C.lower, C.upper);
        problem->add(Variables { x });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);

        problem->add(std::make_shared<NonlinearConstraint>("f", C.function(variable(x)), SHOT_DBL_MIN, 1e3));
        problem->finalize();

        OptimalityBasedBoundTighteningRelaxation relaxation(problem);
        std::string description = C.name + " over [" + std::to_string(C.lower) + ", " + std::to_string(C.upper) + "]";

        if(!relaxation.addConstraint(problem->numericConstraints[0]) || relaxation.numberOfEnvelopeRows == 0)
        {
            std::cout << "  FAILED: " << description << " was left out or has no rows.\n";
            passed = false;
            continue;
        }

        VectorDouble lowerBounds;
        VectorDouble upperBounds;
        relaxation.getValidColumnBounds(problem, lowerBounds, upperBounds);

        double lower = std::max(C.lower, C.domainLower);
        double upper = std::min(C.upper, C.domainUpper);
        int numberOfPoints = 20001;
        int numberOfViolations = 0;

        for(int k = 0; k < numberOfPoints; k++)
        {
            double point = lower + (upper - lower) * k / (numberOfPoints - 1);
            auto values = relaxation.calculateColumnValues({ point });

            for(size_t j = 0; j < values.size(); j++)
            {
                double tolerance = 1e-9 * std::max(1.0, std::abs(values[j]));

                if(!std::isfinite(values[j]) || values[j] < lowerBounds[j] - tolerance
                    || values[j] > upperBounds[j] + tolerance)
                {
                    if(numberOfViolations++ < 3)
                        std::cout << "  FAILED: " << description << ": column " << relaxation.columns[j].name << " = "
                                  << values[j] << " outside its bounds at " << point << "\n";
                }
            }

            for(auto& R : relaxation.rows)
            {
                double activity = 0.0;
                double magnitude = 1.0;

                for(auto& T : R.terms)
                {
                    activity += T.value * values[T.index];
                    magnitude = std::max(magnitude, std::abs(T.value * values[T.index]));
                }

                double tolerance = 1e-9 * magnitude;

                if(R.isDefinition && (activity < R.lowerBound - tolerance || activity > R.upperBound + tolerance))
                {
                    if(numberOfViolations++ < 3)
                        std::cout << "  FAILED: " << description << ": row " << R.name << " violated at " << point
                                  << ": " << R.lowerBound << " <= " << activity << " <= " << R.upperBound << "\n";
                }
            }
        }

        std::cout << description << ": " << relaxation.numberOfEnvelopeRows << " envelope rows ("
                  << relaxation.numberOfSkippedEnvelopeRows << " left out), column bounds [" << lowerBounds.back()
                  << ", " << upperBounds.back() << "]\n";

        if(numberOfViolations > 0)
            passed = false;
    }

    return (passed);
}

// sin(x) >= 0.9 and tanh(x - y) >= 0.5 with x in [0, 3] and y in [-3, 3]. The feasible points have x in
// [asin(0.9), pi - asin(0.9)] = [1.12, 2.02] and y <= x - atanh(0.5). The rows with the slopes of sin at the bounds
// give x >= 0.9 and x <= 2.23, and those of tanh y <= x + 0.34.
bool fixedSlopeRelaxationTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        auto env = solver->getEnvironment();

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 3.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -3.0, 3.0);
        problem->add(Variables { x, y });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);

        problem->add(std::make_shared<NonlinearConstraint>(
            "sin", std::make_shared<ExpressionSin>(variable(x)), 0.9, SHOT_DBL_MAX));
        problem->add(std::make_shared<NonlinearConstraint>(
            "tanh", std::make_shared<ExpressionTanh>(difference(variable(x), variable(y))), 0.5, SHOT_DBL_MAX));
        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << name << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        std::cout << name << ": x in [" << x->lowerBound << ", " << x->upperBound << "], y in [" << y->lowerBound
                  << ", " << y->upperBound << "]\n";

        double xLower = std::asin(0.9);
        double xUpper = 3.14159265358979323846 - xLower;
        double yUpper = xUpper - std::atanh(0.5);

        bool isValid = x->lowerBound <= xLower && x->upperBound >= xUpper && y->upperBound >= yUpper;
        bool isTightened = x->lowerBound > 0.8 && x->upperBound < 2.4 && y->upperBound < 2.9;

        if(!isValid || !isTightened)
        {
            std::cout << "  FAILED: expected valid bounds, with x >= 0.8, x <= 2.4 and y <= 2.9.\n";
            passed = false;
        }
    }

    return (passed);
}

// y = x + 1 with x in [0, 10] and y >= 1 without an upper bound, or with the upper bound 1e50, which is a valid bound
// but too large to be useful. The upper bound of y is 11, with the dual value -1 of the equality row, but a dual value
// with a rounding error, -1 + 1e-13, leaves the reduced cost 1e-13 on y, which multiplies its missing or huge upper
// bound. The repaired dual values must give a safe bound of 11.
bool dualRepairTest()
{
    auto solver = createSolver(getMIPSolvers().front().second, false);
    auto env = solver->getEnvironment();
    bool passed = true;

    for(double yUpper : { SHOT_DBL_MAX, 1e50 })
    {
        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 1.0, yUpper);
        problem->add(Variables { x, y });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);

        problem->add(linearConstraint("link", { { 1.0, x }, { -1.0, y } }, -1.0, -1.0));
        problem->add(linearConstraint("cap", { { 1.0, x }, { 1.0, y } }, SHOT_DBL_MIN, 1e6));
        problem->finalize();

        OptimalityBasedBoundTighteningRelaxation relaxation(problem);

        for(auto& C : problem->numericConstraints)
            relaxation.addConstraint(C);

        VectorDouble lowerBounds;
        VectorDouble upperBounds;
        relaxation.getValidColumnBounds(problem, lowerBounds, upperBounds);

        for(double error : { 0.0, 1e-13, -1e-13 })
        {
            auto bound = relaxation.getSafeBound(y->getIndex(), false, { -1.0 + error, 0.0 }, lowerBounds, upperBounds);

            std::cout << "upper bound of y " << yUpper << ", dual error " << error << ": safe bound "
                      << (bound ? std::to_string(*bound) : "none") << "\n";

            if(!bound || *bound < 11.0 - 1e-9 || *bound > 11.0 + 1e-6)
            {
                std::cout << "  FAILED: expected a safe bound of 11.\n";
                passed = false;
            }
        }
    }

    return (passed);
}

// z + w + x^y + y^x <= 4 and z - w = 0 with x, y in [1, 2] and z, w in [-10, 10]. The powers with variable exponents
// have no envelopes, so they get columns bounded by their interval enclosures, [1, 4], and the rest of the constraint
// gives z = w <= 1, which is attained at x = y = 1. The constraint alone, as FBBT uses it, only gives z <= 12. The
// variables z and w are linear, so all variables are tightened.
bool enclosureRelaxationTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        solver->updateSetting(
            "Presolve.OptimalityBased.VariableSelection", static_cast<int>(ES_OptimalityBasedVariableSelection::All));
        auto env = solver->getEnvironment();

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 1.0, 2.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 1.0, 2.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, -10.0, 10.0);
        auto w = std::make_shared<Variable>("w", E_VariableType::Real, -10.0, 10.0);
        problem->add(Variables { x, y, z, w });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, z));
        problem->add(objective);

        auto powers = std::make_shared<ExpressionSum>(NonlinearExpressions { variable(z), variable(w),
            std::make_shared<ExpressionPower>(variable(x), variable(y)),
            std::make_shared<ExpressionPower>(variable(y), variable(x)) });

        problem->add(std::make_shared<NonlinearConstraint>("powers", powers, SHOT_DBL_MIN, 4.0));
        problem->add(linearConstraint("link", { { 1.0, z }, { -1.0, w } }, 0.0, 0.0));
        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << name << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        std::cout << name << ": z in [" << z->lowerBound << ", " << z->upperBound << "], w in [" << w->lowerBound
                  << ", " << w->upperBound << "]\n";

        bool isValid = z->upperBound >= 1.0 && w->upperBound >= 1.0;
        bool isTightened = z->upperBound < 1.01 && w->upperBound < 1.01;

        if(!isValid || !isTightened)
        {
            std::cout << "  FAILED: expected the upper bounds 1 of z and w.\n";
            passed = false;
        }
    }

    // A positive constant to a variable power is an exponential function, c^y = exp(log(c)*y), with envelope rows,
    // while a variable to a variable power gets an enclosure column: 2^x + 3^(x+y) + x^y <= 20 gives two function
    // columns and one enclosure column
    auto solver = createSolver(getMIPSolvers().front().second, false);
    auto problem = std::make_shared<Problem>(solver->getEnvironment());
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 1.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 1.0, 2.0);
    problem->add(Variables { x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    auto powers = std::make_shared<ExpressionSum>(NonlinearExpressions {
        std::make_shared<ExpressionPower>(std::make_shared<ExpressionConstant>(2.0), variable(x)),
        std::make_shared<ExpressionPower>(std::make_shared<ExpressionConstant>(3.0), sum(variable(x), variable(y))),
        std::make_shared<ExpressionPower>(variable(x), variable(y)) });

    problem->add(std::make_shared<NonlinearConstraint>("powers", powers, SHOT_DBL_MIN, 20.0));
    problem->finalize();

    OptimalityBasedBoundTighteningRelaxation relaxation(problem);
    bool isAdded = relaxation.addConstraint(problem->numericConstraints.front());

    std::cout << "2^x + 3^(x+y) + x^y: " << relaxation.numberOfFunctionColumns << " function columns, "
              << relaxation.numberOfEnclosureColumns << " enclosure columns, " << relaxation.numberOfEnvelopeRows
              << " envelope rows\n";

    if(!isAdded || relaxation.numberOfFunctionColumns != 2 || relaxation.numberOfEnclosureColumns != 1
        || relaxation.numberOfEnvelopeRows == 0)
    {
        std::cout << "  FAILED: expected two function columns with envelope rows and one enclosure column.\n";
        passed = false;
    }

    return (passed);
}

// x*y >= 4, exp(x) + exp(y) <= 10000 and x, y in [0, 10], with min x + y or max -(x^2 + y^2), whose optimum is at
// x = y = 2
ProblemPtr createCutoffProblem(EnvironmentPtr env, bool isQuadraticObjective)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
    problem->add(Variables { x, y });

    if(isQuadraticObjective)
    {
        auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
        objective->add(std::make_shared<QuadraticTerm>(-1.0, y, y));
        problem->add(objective);
    }
    else
    {
        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        objective->add(std::make_shared<LinearTerm>(1.0, y));
        problem->add(objective);
    }

    problem->add(quadraticConstraint("product", { { 1.0, x, y } }, 4.0, SHOT_DBL_MAX));
    problem->add(std::make_shared<NonlinearConstraint>(
        "exp", std::make_shared<ExpressionSum>(exp(x), exp(y)), SHOT_DBL_MIN, 10000.0));
    problem->finalize();
    return (problem);
}

// The cutoff of the dual problems, e.g., the objective value of a known solution, removes the points with a worse
// objective value from the relaxation. With x*y >= 4, exp(x) + exp(y) <= 10000 and x, y in [0, 10], the optimum of
// both objectives below is at x = y = 2: min x + y with the cutoff 4 gives x, y <= 3.6, since x, y >= 0.4, and
// max -(x^2 + y^2) with the cutoff -8 relaxes the squares with their tangents, which also gives upper bounds below 10.
bool objectiveCutoffTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(bool isQuadraticObjective : { false, true })
        {
            for(bool useObjectiveCutoff : { true, false })
            {
                auto solver = createSolver(mipSolver, true);
                solver->updateSetting("Dual.MIP.CutOff.UseInitialValue", true);
                solver->updateSetting("Dual.MIP.CutOff.InitialValue", isQuadraticObjective ? -8.0 : 4.0);
                solver->updateSetting("Presolve.OptimalityBased.UseObjectiveCutoff", useObjectiveCutoff);
                auto env = solver->getEnvironment();

                auto problem = createCutoffProblem(env, isQuadraticObjective);
                auto x = problem->allVariables[0];
                auto y = problem->allVariables[1];

                if(!solver->setProblem(problem))
                {
                    std::cout << name << ": the problem could not be set.\n";
                    passed = false;
                    continue;
                }

                std::cout << name << (isQuadraticObjective ? ", max -(x^2 + y^2)" : ", min x + y")
                          << (useObjectiveCutoff ? ", with" : ", without") << " the cutoff: x in [" << x->lowerBound
                          << ", " << x->upperBound << "], y in [" << y->lowerBound << ", " << y->upperBound << "]\n";

                // The optimum x = y = 2 is kept, and only the cutoff gives upper bounds below log(10000) = 9.21
                bool isValid
                    = x->lowerBound <= 2.0 && x->upperBound >= 2.0 && y->lowerBound <= 2.0 && y->upperBound >= 2.0;
                bool isTightened = x->upperBound < 5.0 && y->upperBound < 5.0;

                if(!isValid || isTightened != useObjectiveCutoff)
                {
                    std::cout << "  FAILED: expected bounds containing 2"
                              << (useObjectiveCutoff ? ", with upper bounds below 5.\n" : ", above 5.\n");
                    passed = false;
                }
            }
        }
    }

    // A starting point set through the API before setProblem() gives the cutoff when it is feasible, and one with the
    // wrong size is rejected by setProblem()
    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(auto& point : { VectorDouble { 2.0, 2.0 }, VectorDouble { 0.5, 0.5 }, VectorDouble { 2.0 } })
        {
            bool isFeasible = point.size() == 2 && point[0] == 2.0;
            bool isWrongSize = point.size() != 2;

            auto solver = createSolver(mipSolver, true);
            auto problem = createCutoffProblem(solver->getEnvironment(), false);

            if(!solver->setStartingPoint(point))
            {
                std::cout << name << ": the starting point was not accepted before setProblem().\n";
                passed = false;
                continue;
            }

            bool isSet = solver->setProblem(problem);

            if(isWrongSize)
            {
                std::cout << name << ", a starting point with one value: setProblem() returned " << isSet << "\n";

                if(isSet)
                {
                    std::cout << "  FAILED: expected setProblem() to reject the starting point.\n";
                    passed = false;
                }

                continue;
            }

            if(!isSet || solver->getStartingPoint() != point)
            {
                std::cout << name << ": the problem or the starting point was not set.\n";
                passed = false;
                continue;
            }

            auto x = problem->allVariables[0];
            auto y = problem->allVariables[1];

            std::cout << name << ", min x + y with the " << (isFeasible ? "feasible" : "infeasible")
                      << " starting point from the API: x in [" << x->lowerBound << ", " << x->upperBound << "], y in ["
                      << y->lowerBound << ", " << y->upperBound << "]\n";

            bool isValid = x->lowerBound <= 2.0 && x->upperBound >= 2.0 && y->lowerBound <= 2.0 && y->upperBound >= 2.0;
            bool isTightened = x->upperBound < 5.0 && y->upperBound < 5.0;

            if(!isValid || isTightened != isFeasible)
            {
                std::cout << "  FAILED: expected bounds containing 2"
                          << (isFeasible ? ", with upper bounds below 5.\n" : ", above 5.\n");
                passed = false;
            }
        }
    }

#ifdef HAS_AMPL
    // A starting point set through the API takes precedence over the infeasible one of the model
    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        solver->setStartingPoint({ 2.0, 2.0 });

        if(!solver->setProblem("data/obbt_start_infeasible.nl"))
        {
            std::cout << name << ": the problem could not be read.\n";
            passed = false;
            continue;
        }

        auto x = solver->getEnvironment()->problem->allVariables[0];

        std::cout << name << ", the model with the infeasible starting point and x = y = 2 from the API: x in ["
                  << x->lowerBound << ", " << x->upperBound << "]\n";

        if(solver->getStartingPoint() != VectorDouble { 2.0, 2.0 } || x->upperBound >= 5.0)
        {
            std::cout << "  FAILED: expected the starting point from the API and an upper bound below 5.\n";
            passed = false;
        }
    }

    // The starting point of a model gives the cutoff when it is feasible: x = y = 2 with the objective value 4 in one
    // model of the problem above, and x = y = 0.5, which violates x*y >= 4, in the other
    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(bool isFeasible : { true, false })
        {
            auto solver = createSolver(mipSolver, true);

            if(!solver->setProblem(isFeasible ? "data/obbt_start_feasible.nl" : "data/obbt_start_infeasible.nl"))
            {
                std::cout << name << ": the problem could not be read.\n";
                passed = false;
                continue;
            }

            auto x = solver->getEnvironment()->problem->allVariables[0];
            auto y = solver->getEnvironment()->problem->allVariables[1];

            std::cout << name << ", min x + y with the " << (isFeasible ? "feasible" : "infeasible")
                      << " starting point: x in [" << x->lowerBound << ", " << x->upperBound << "], y in ["
                      << y->lowerBound << ", " << y->upperBound << "]\n";

            bool isValid = x->lowerBound <= 2.0 && x->upperBound >= 2.0 && y->lowerBound <= 2.0 && y->upperBound >= 2.0;
            bool isTightened = x->upperBound < 5.0 && y->upperBound < 5.0;

            if(!isValid || isTightened != isFeasible)
            {
                std::cout << "  FAILED: expected bounds containing 2"
                          << (isFeasible ? ", with upper bounds below 5.\n" : ", above 5.\n");
                passed = false;
            }
        }
    }
#endif

    return (passed);
}

// The bounds of the variables after setProblem() with optimality-based bound tightening and the given settings
std::vector<std::pair<double, double>> getBoundsAfterOBBT(ES_MIPSolver mipSolver,
    const std::function<ProblemPtr(EnvironmentPtr)>& createProblem, const std::function<void(Solver&)>& updateSettings)
{
    auto solver = createSolver(mipSolver, true);
    solver->updateSetting(
        "Presolve.OptimalityBased.VariableSelection", static_cast<int>(ES_OptimalityBasedVariableSelection::All));
    updateSettings(*solver);

    auto problem = createProblem(solver->getEnvironment());
    std::vector<std::pair<double, double>> bounds;

    if(!solver->setProblem(problem))
        return (bounds);

    for(auto& V : problem->allVariables)
        bounds.emplace_back(V->lowerBound, V->upperBound);

    return (bounds);
}

// Filtering skips LP problems that cannot tighten a bound, so the bounds are the same with and without it
bool filteringTest()
{
    bool passed = true;

    std::vector<std::pair<std::string, std::function<ProblemPtr(EnvironmentPtr)>>> problems = {
        { "coupled linear", [](EnvironmentPtr env) { return (createCoupledLinearProblem(env)); } },
        { "min x + y with x*y >= 4", [](EnvironmentPtr env) { return (createCutoffProblem(env, false)); } },
        { "max -(x^2 + y^2) with x*y >= 4", [](EnvironmentPtr env) { return (createCutoffProblem(env, true)); } }
    };

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(auto& [problemName, createProblem] : problems)
        {
            for(bool useCutoff : { false, true })
            {
                double cutoff = problemName.find("max") != std::string::npos ? -8.0 : 4.0;

                auto setCutoff = [cutoff, useCutoff](Solver& solver)
                {
                    solver.updateSetting("Dual.MIP.CutOff.UseInitialValue", useCutoff);
                    solver.updateSetting("Dual.MIP.CutOff.InitialValue", cutoff);
                };

                auto withFiltering = getBoundsAfterOBBT(mipSolver, createProblem,
                    [&setCutoff](Solver& solver)
                    {
                        setCutoff(solver);
                        solver.updateSetting("Presolve.OptimalityBased.Filtering", true);
                    });

                auto withoutFiltering = getBoundsAfterOBBT(mipSolver, createProblem,
                    [&setCutoff](Solver& solver)
                    {
                        setCutoff(solver);
                        solver.updateSetting("Presolve.OptimalityBased.Filtering", false);
                    });

                bool isEqual = !withFiltering.empty() && withFiltering.size() == withoutFiltering.size();

                for(size_t i = 0; isEqual && i < withFiltering.size(); i++)
                {
                    auto tolerance = [](double value) { return (1e-9 * std::max(1.0, std::abs(value))); };

                    isEqual = std::abs(withFiltering[i].first - withoutFiltering[i].first)
                            <= tolerance(withoutFiltering[i].first)
                        && std::abs(withFiltering[i].second - withoutFiltering[i].second)
                            <= tolerance(withoutFiltering[i].second);
                }

                std::cout << name << ", " << problemName << (useCutoff ? " with" : " without")
                          << " the cutoff: the bounds with and without filtering are "
                          << (isEqual ? "equal" : "different") << "\n";

                if(!isEqual)
                {
                    std::cout << "  FAILED\n";
                    passed = false;
                }
            }
        }
    }

    return (passed);
}

// Parallel optimality-based bound tightening: with one thread it gives the bounds without it, with several threads the
// same bounds in every run, and these contain a feasible point of the problem
bool parallelTest()
{
    bool passed = true;

    std::vector<std::tuple<std::string, std::function<ProblemPtr(EnvironmentPtr)>, VectorDouble>> problems = {
        { "coupled linear", [](EnvironmentPtr env) { return (createCoupledLinearProblem(env)); }, { 0.5, 0.5 } },
        { "products and squares", [](EnvironmentPtr env) { return (createQuadraticProblem(env)); }, { 1.0, 2.0, 1.0 } },
        { "min x + y with x*y >= 4", [](EnvironmentPtr env) { return (createCutoffProblem(env, false)); },
            { 2.0, 2.0 } }
    };

    auto areEqual
        = [](const std::vector<std::pair<double, double>>& first, const std::vector<std::pair<double, double>>& second)
    {
        if(first.empty() || first.size() != second.size())
            return (false);

        auto tolerance = [](double value) { return (1e-9 * std::max(1.0, std::abs(value))); };

        for(size_t i = 0; i < first.size(); i++)
        {
            if(std::abs(first[i].first - second[i].first) > tolerance(second[i].first)
                || std::abs(first[i].second - second[i].second) > tolerance(second[i].second))
                return (false);
        }

        return (true);
    };

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(auto& [problemName, createProblem, point] : problems)
        {
            auto getBounds = [mipSolver = mipSolver, &create = createProblem](bool isParallel, int threads)
            {
                return (getBoundsAfterOBBT(mipSolver, create,
                    [isParallel, threads](Solver& solver)
                    {
                        solver.updateSetting("Presolve.Parallel", isParallel);
                        solver.updateSetting("Presolve.Threads", threads);
                    }));
            };

            auto sequential = getBounds(false, 0);
            auto oneThread = getBounds(true, 1);
            auto threeThreads = getBounds(true, 3);
            auto threeThreadsAgain = getBounds(true, 3);

            // With the automatic number of threads of the MIP solver, each instance uses one thread
            auto automaticThreads = getBoundsAfterOBBT(mipSolver, createProblem,
                [](Solver& solver)
                {
                    solver.updateSetting("Dual.MIP.NumberOfThreads", 0);
                    solver.updateSetting("Presolve.Parallel", true);
                    solver.updateSetting("Presolve.Threads", 3);
                });

            bool containsPoint = threeThreads.size() == point.size();

            for(size_t i = 0; containsPoint && i < point.size(); i++)
            {
                containsPoint = threeThreads[i].first <= point[i] + 1e-6 && threeThreads[i].second >= point[i] - 1e-6;
            }

            // The LP problems of the coupled linear problem give x = y = 0.5 whatever the order
            bool isTightened = problemName != "coupled linear"
                || std::all_of(threeThreads.begin(), threeThreads.end(), [](const std::pair<double, double>& bounds)
                    { return (bounds.first >= 0.5 - 1e-4 && bounds.second <= 0.5 + 1e-4); });

            std::cout << name << ", " << problemName << ": one thread "
                      << (areEqual(oneThread, sequential) ? "as sequential" : "differs from sequential")
                      << ", three threads " << (areEqual(threeThreads, threeThreadsAgain) ? "repeatable" : "differ")
                      << (containsPoint ? " and contain" : " and cut off") << " the feasible point\n";

            if(!areEqual(oneThread, sequential) || !areEqual(threeThreads, threeThreadsAgain)
                || !areEqual(automaticThreads, threeThreads) || !containsPoint || !isTightened)
            {
                std::cout << "  FAILED\n";
                passed = false;
            }
        }
    }

    return (passed);
}

// min x s.t. 2 x <= 1, y - 2 x <= 1, z - y = 0 and exp(x) + exp(y) <= 1000, with x integer in [0, 4], y in [0, 4] and
// z in [0, 2]. Maximizing x gives x <= 0 after rounding, and then y, z <= 1. A point of an LP problem solved in the
// same batch, e.g., x = 0.5 and y = z = 2, is outside x <= 0, so it must not filter the LP problem of the upper bound
// of z.
ProblemPtr createRoundedBoundProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Integer, 0.0, 4.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 4.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 2.0);
    problem->add(Variables { x, y, z });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    problem->add(linearConstraint("half", { { 2.0, x } }, SHOT_DBL_MIN, 1.0));
    problem->add(linearConstraint("slope", { { 1.0, y }, { -2.0, x } }, SHOT_DBL_MIN, 1.0));
    problem->add(linearConstraint("copy", { { 1.0, z }, { -1.0, y } }, 0.0, 0.0));
    problem->add(std::make_shared<NonlinearConstraint>(
        "exp", std::make_shared<ExpressionSum>(exp(x), exp(y)), SHOT_DBL_MIN, 1000.0));

    problem->finalize();
    return (problem);
}

// In parallel, filtering skips no LP problem that would tighten a bound, also after a bound of the same batch is
// rounded, so the bounds are the same with and without it
bool parallelFilteringTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(int threads : { 3, 4 })
        {
            auto getBounds = [mipSolver = mipSolver, threads](bool useFiltering)
            {
                return (getBoundsAfterOBBT(mipSolver, createRoundedBoundProblem,
                    [threads, useFiltering](Solver& solver)
                    {
                        solver.updateSetting("Presolve.FeasibilityBased.Use", false);
                        solver.updateSetting("Presolve.OptimalityBased.MaxRounds", 1);
                        solver.updateSetting("Presolve.Parallel", true);
                        solver.updateSetting("Presolve.Threads", threads);
                        solver.updateSetting("Presolve.OptimalityBased.Filtering", useFiltering);
                    }));
            };

            auto withFiltering = getBounds(true);
            auto withoutFiltering = getBounds(false);

            bool isEqual = withFiltering.size() == 3 && withoutFiltering.size() == 3;

            for(size_t i = 0; isEqual && i < 3; i++)
            {
                isEqual = std::abs(withFiltering[i].first - withoutFiltering[i].first) <= 1e-6
                    && std::abs(withFiltering[i].second - withoutFiltering[i].second) <= 1e-6;
            }

            std::cout << name << ", " << threads << " threads: the upper bound of z is "
                      << (withFiltering.size() == 3 ? withFiltering[2].second : 0.0) << " with filtering and "
                      << (withoutFiltering.size() == 3 ? withoutFiltering[2].second : 0.0) << " without\n";

            if(!isEqual)
            {
                std::cout << "  FAILED\n";
                passed = false;
            }
        }
    }

    return (passed);
}

// Another round has a relaxation over the bounds of the previous one, so its bounds are at least as tight, and they
// still contain the optimum x = y = 2
bool roundsTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(bool isQuadraticObjective : { false, true })
        {
            auto createProblem = [isQuadraticObjective](EnvironmentPtr env)
            { return (createCutoffProblem(env, isQuadraticObjective)); };

            std::vector<std::vector<std::pair<double, double>>> boundsOfRounds;

            for(int rounds : { 1, 5 })
            {
                boundsOfRounds.push_back(getBoundsAfterOBBT(mipSolver, createProblem,
                    [&](Solver& solver)
                    {
                        solver.updateSetting("Dual.MIP.CutOff.UseInitialValue", true);
                        solver.updateSetting("Dual.MIP.CutOff.InitialValue", isQuadraticObjective ? -8.0 : 4.0);
                        solver.updateSetting("Presolve.OptimalityBased.MaxRounds", rounds);
                    }));
            }

            auto& one = boundsOfRounds[0];
            auto& five = boundsOfRounds[1];

            if(one.size() != 2 || five.size() != 2)
            {
                std::cout << name << ": the problem could not be set.\n";
                passed = false;
                continue;
            }

            std::cout << name << (isQuadraticObjective ? ", max -(x^2 + y^2)" : ", min x + y") << ": x in ["
                      << one[0].first << ", " << one[0].second << "] after one round, [" << five[0].first << ", "
                      << five[0].second << "] after at most five\n";

            for(size_t i = 0; i < 2; i++)
            {
                bool isTighter = five[i].first >= one[i].first - 1e-9 && five[i].second <= one[i].second + 1e-9;
                bool isValid = five[i].first <= 2.0 && five[i].second >= 2.0;

                if(!isTighter || !isValid)
                {
                    std::cout << "  FAILED: expected bounds at least as tight as after one round, containing 2.\n";
                    passed = false;
                }
            }
        }
    }

    return (passed);
}

// |x| + |y| <= 1 as four rows, and the objective max exp(2x + y) + exp(x - 2y), either directly or as max z with the
// nonconvex z <= exp(2x + y) + exp(x - 2y). The reformulation extracts the linear arguments of the exponential
// functions to auxiliary variables, and makes the direct objective an epigraph constraint of a minimization problem.
// The optimum is at the vertex x = 1, y = 0.
ProblemPtr createExtractedArgumentProblem(EnvironmentPtr env, bool isDirectObjective)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
    problem->add(Variables { x, y });

    problem->add(linearConstraint("diamond1", { { 1.0, x }, { 1.0, y } }, SHOT_DBL_MIN, 1.0));
    problem->add(linearConstraint("diamond2", { { 1.0, x }, { -1.0, y } }, SHOT_DBL_MIN, 1.0));
    problem->add(linearConstraint("diamond3", { { -1.0, x }, { 1.0, y } }, SHOT_DBL_MIN, 1.0));
    problem->add(linearConstraint("diamond4", { { -1.0, x }, { -1.0, y } }, SHOT_DBL_MIN, 1.0));

    auto term = [](double coefficient, const VariablePtr& variable)
    {
        return (std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionConstant>(coefficient), std::make_shared<ExpressionVariable>(variable)));
    };

    auto first = std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(term(2.0, x), term(1.0, y)));
    auto second = std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(term(1.0, x), term(-2.0, y)));
    auto sum = std::make_shared<ExpressionSum>(first, second);

    if(isDirectObjective)
    {
        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->add(sum);
        problem->add(objective);
    }
    else
    {
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 100.0);
        problem->add(z);

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<LinearTerm>(1.0, z));
        problem->add(objective);

        auto constraint
            = std::make_shared<NonlinearConstraint>("exp", std::make_shared<ExpressionNegate>(sum), SHOT_DBL_MIN, 0.0);
        constraint->add(std::make_shared<LinearTerm>(1.0, z));
        problem->add(constraint);
    }

    problem->finalize();
    return (problem);
}

// Optimality-based bound tightening of the reformulated problem tightens the auxiliary variables of the extracted
// arguments 2x + y and x - 2y from [-3, 3], their bounds from x, y in [-1, 1], to [-2, 2] over the diamond. With the
// cutoff 10 of the optimal value e^2 + e, a few rounds tighten them further, also when the reformulated problem is a
// minimization problem, where the cutoff has the opposite sign. The bounds contain their values at the optimum.
bool reformulatedProblemTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(bool isDirectObjective : { false, true })
        {
            for(bool useCutoff : { false, true })
            {
                std::vector<std::vector<std::pair<double, double>>> boundsOfStages;
                VectorDouble optimum;

                for(bool useReformulatedProblem : { false, true })
                {
                    auto solver = createSolver(mipSolver, true);
                    solver->updateSetting("Presolve.OptimalityBased.ReformulatedProblem", useReformulatedProblem);
                    solver->updateSetting("Dual.MIP.CutOff.UseInitialValue", useCutoff);
                    solver->updateSetting("Dual.MIP.CutOff.InitialValue", 10.0);
                    solver->updateSetting("Presolve.OptimalityBased.MaxRounds", 3);

                    auto env = solver->getEnvironment();

                    if(!solver->setProblem(createExtractedArgumentProblem(env, isDirectObjective))
                        || !env->reformulatedProblem)
                        break;

                    std::vector<std::pair<double, double>> bounds;

                    for(auto& V : env->reformulatedProblem->auxiliaryVariables)
                        bounds.emplace_back(V->lowerBound, V->upperBound);

                    boundsOfStages.push_back(bounds);

                    optimum = { 1.0, 0.0 };

                    if(!isDirectObjective)
                        optimum.push_back(std::exp(2.0) + std::exp(1.0));
                    env->reformulatedProblem->augmentAuxiliaryVariableValues(optimum);
                }

                std::string description = name + (isDirectObjective ? ", max f(x, y)" : ", max z with z <= f(x, y)")
                    + (useCutoff ? " with the cutoff" : "");

                if(boundsOfStages.size() != 2 || boundsOfStages[0].size() != 2 || boundsOfStages[1].size() != 2)
                {
                    std::cout << description << ": expected two auxiliary variables.\n";
                    passed = false;
                    continue;
                }

                for(size_t i = 0; i < 2; i++)
                {
                    auto [originalLower, originalUpper] = boundsOfStages[0][i];
                    auto [lower, upper] = boundsOfStages[1][i];
                    double value = optimum[(isDirectObjective ? 2 : 3) + i];

                    std::cout << description << ": auxiliary variable " << i << " in [" << originalLower << ", "
                              << originalUpper << "] without and [" << lower << ", " << upper
                              << "] with the reformulated problem, value " << value << " at the optimum\n";

                    bool isTightened = lower >= -2.0 - 1e-4 && upper <= 2.0 + 1e-4
                        && (originalUpper - originalLower) > (upper - lower) + 1.0;
                    bool isValid = lower <= value + 1e-6 && upper >= value - 1e-6;

                    if(!isTightened || !isValid)
                    {
                        std::cout << "  FAILED: expected bounds within [-2, 2], tighter than without the reformulated "
                                     "problem, containing the value at the optimum.\n";
                        passed = false;
                    }

                    // The cutoff requires exp(2x + y) to be large, which only the cutoff in the right sense gives
                    if(useCutoff && i == 0 && lower < 1.0)
                    {
                        std::cout << "  FAILED: expected a lower bound above 1 with the cutoff.\n";
                        passed = false;
                    }
                }
            }
        }
    }

    return (passed);
}

// When the primal bound has improved, optimality-based bound tightening is performed again with it as cutoff, and the
// tightened bounds are passed to the reformulated problem and the dual problem. Without a cutoff before the solution
// process, the bounds of min x + y with x*y >= 4 stay above 5, and the cutoff 4 of the optimum x = y = 2, followed by
// feasibility-based bound tightening, gives upper bounds of about 3.3 for both variables.
bool incumbentCutoffTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(bool useIncumbent : { false, true })
        {
            auto solver = createSolver(mipSolver, true);
            solver->updateSetting("Dual.MIP.CutOff.UseInitialValue", false);
            solver->updateSetting("Presolve.OptimalityBased.Incumbent.Use", useIncumbent);

            // A MIP solver that gets the product as a quadratic constraint can solve the problem in the first
            // iteration, before a primal bound is used
            solver->updateSetting("Model.Reformulation.Quadratics.Strategy", 0);
            auto env = solver->getEnvironment();

            auto problem = createCutoffProblem(env, false);

            if(!solver->setProblem(problem) || !solver->solveProblem())
            {
                std::cout << name << ": the problem could not be solved.\n";
                passed = false;
                continue;
            }

            double primalBound = env->results->getPrimalBound();
            auto originalBounds
                = std::make_pair(problem->allVariables[0]->upperBound, problem->allVariables[1]->upperBound);
            auto reformulatedBounds = std::make_pair(env->reformulatedProblem->allVariables[0]->upperBound,
                env->reformulatedProblem->allVariables[1]->upperBound);
            auto dualBounds = std::make_pair(env->dualSolver->MIPSolver->getCurrentVariableBounds(0).second,
                env->dualSolver->MIPSolver->getCurrentVariableBounds(1).second);

            std::cout << name << (useIncumbent ? ", with" : ", without") << " the primal bound as cutoff: primal bound "
                      << primalBound << ", upper bounds of x and y " << originalBounds.first << " and "
                      << originalBounds.second << ", in the reformulated problem " << reformulatedBounds.first
                      << " and " << reformulatedBounds.second << ", in the dual problem " << dualBounds.first << " and "
                      << dualBounds.second << "\n";

            bool isOptimal = std::abs(primalBound - 4.0) < 1e-4;

            // The optimum x = y = 2 is kept
            bool isValid = std::min({ originalBounds.first, originalBounds.second, reformulatedBounds.first,
                               reformulatedBounds.second, dualBounds.first, dualBounds.second })
                >= 2.0 - 1e-6;

            bool isTightened = std::max({ originalBounds.first, originalBounds.second, reformulatedBounds.first,
                                   reformulatedBounds.second, dualBounds.first, dualBounds.second })
                < 5.0;

            if(!isOptimal || !isValid || isTightened != useIncumbent)
            {
                std::cout << "  FAILED: expected the primal bound 4 and upper bounds of at least 2"
                          << (useIncumbent ? ", below 5.\n" : ", one of them above 5.\n");
                passed = false;
            }
        }
    }

    // A primal reduction cut moves the cutoff of the dual problems past the primal bound. This must not be the cutoff
    // of the bound tightening, since its bounds could then exclude the optimum, so the bounds are the same as when the
    // cutoff is not moved.
    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        std::vector<double> smallestUpperBounds;

        for(bool isCutoffMoved : { false, true })
        {
            auto solver = createSolver(mipSolver, true);
            solver->updateSetting("Dual.MIP.CutOff.UseInitialValue", false);
            solver->updateSetting("Presolve.OptimalityBased.Incumbent.Use", true);
            solver->updateSetting("Model.Reformulation.Quadratics.Strategy", 0);
            auto env = solver->getEnvironment();

            auto problem = createCutoffProblem(env, false);

            if(!solver->setProblem(problem) || !solver->solveProblem())
            {
                std::cout << name << ": the problem could not be solved.\n";
                passed = false;
                break;
            }

            solver->updateSetting("Presolve.OptimalityBased.Incumbent.MinImprovement", 0.0);
            solver->updateSetting("Presolve.OptimalityBased.Incumbent.MaxRuns", 10);

            if(isCutoffMoved)
                env->dualSolver->cutOffToUse = env->results->getPrimalBound() - 0.1;

            TaskPerformIncumbentOptimalityBasedBoundTightening task(env);
            task.run();

            smallestUpperBounds.push_back(std::min({ problem->allVariables[0]->upperBound,
                problem->allVariables[1]->upperBound, env->reformulatedProblem->allVariables[0]->upperBound,
                env->reformulatedProblem->allVariables[1]->upperBound,
                env->dualSolver->MIPSolver->getCurrentVariableBounds(0).second,
                env->dualSolver->MIPSolver->getCurrentVariableBounds(1).second }));
        }

        if(smallestUpperBounds.size() < 2)
            continue;

        std::cout << name << ": smallest upper bound after bound tightening again " << smallestUpperBounds[0]
                  << ", with the cutoff of the dual problems moved past the primal bound " << smallestUpperBounds[1]
                  << "\n";

        if(std::abs(smallestUpperBounds[0] - smallestUpperBounds[1]) > 1e-6)
        {
            std::cout << "  FAILED: expected the same bounds.\n";
            passed = false;
        }
    }

    return (passed);
}
} // namespace

// x^3 + y^3 >= 8 with x, y in [-2, 2], where the odd powers are neither convex nor concave, and the redundant
// x^5 - y^3 <= 40, which shares y^3. The line from (2, 8) that touches x^3 at -1 overestimates it, x^3 <= 3x + 2, so
// the first constraint gives 8 <= 3x + 2 + y^3 <= 3x + 10, i.e., x >= -2/3, and in the same way y >= -2/3. The feasible
// points have x, y >= 0. Without envelopes, the columns of the powers only have bounds, and no bound is tightened.
// FBBT is not used.
// Bounds tightened during the solution process are passed to the dual problem only if neither they nor their
// propagation in the reformulated problem give a contradiction there. A batch with a bound of x that contradicts its
// bound in the reformulated problem, and a valid tighter bound of y, therefore updates no bound in the MIP solver,
// while the valid bound alone updates y.
bool boundPushContradictionTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        for(bool isContradictory : { false, true })
        {
            auto solver = createSolver(mipSolver, false);
            solver->updateSetting("Model.Reformulation.Quadratics.Strategy", 0);
            auto env = solver->getEnvironment();

            if(!solver->setProblem(createCutoffProblem(env, false)) || !solver->solveProblem())
            {
                std::cout << name << ": the problem could not be solved.\n";
                passed = false;
                break;
            }

            auto& MIPSolver = env->dualSolver->MIPSolver;
            auto problem = env->presolvedProblem;
            auto& reformulatedVariables = env->reformulatedProblem->allVariables;

            auto record = std::make_shared<PresolveRecord>();
            record->problem = problem;
            record->numberOfContradictionsBefore = problem->numberOfBoundContradictions;
            record->isTightenedByOBBT = true;

            double upperBoundBefore = MIPSolver->getCurrentVariableBounds(1).second;
            double newUpperBound = 0.5 * (reformulatedVariables[1]->lowerBound + reformulatedVariables[1]->upperBound);
            problem->allVariables[1]->upperBound = newUpperBound;

            if(isContradictory)
                problem->allVariables[0]->lowerBound = reformulatedVariables[0]->upperBound + 1.0;

            TaskPushBoundsToDualProblem(env, record).run();

            double upperBoundAfter = MIPSolver->getCurrentVariableBounds(1).second;

            std::cout << name << (isContradictory ? ", with" : ", without")
                      << " a contradiction: " << record->numberOfUpdatedDualVariables
                      << " variables updated in the dual problem, upper bound "
                      << "of y " << upperBoundBefore << " before and " << upperBoundAfter << " after\n";

            // Gurobi shows a changed bound only after its model is updated, e.g., by the next solve
            bool isBoundShown = mipSolver != ES_MIPSolver::Gurobi;

            bool isExpected = isContradictory
                ? (record->numberOfUpdatedDualVariables == 0 && upperBoundAfter == upperBoundBefore)
                : (record->numberOfUpdatedDualVariables > 0
                      && (!isBoundShown || std::abs(upperBoundAfter - newUpperBound) < 1e-9));

            if(!isExpected)
            {
                std::cout << "  FAILED: expected " << (isContradictory ? "no update" : "the new upper bound of y")
                          << " in the dual problem.\n";
                passed = false;
            }
        }
    }

    return (passed);
}

bool oddPowerRelaxationTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        auto env = solver->getEnvironment();

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
        problem->add(Variables { x, y });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);

        problem->add(std::make_shared<NonlinearConstraint>(
            "sum", sum(power(variable(x), 3.0), power(variable(y), 3.0)), 8.0, SHOT_DBL_MAX));
        problem->add(std::make_shared<NonlinearConstraint>(
            "difference", difference(power(variable(x), 5.0), power(variable(y), 3.0)), SHOT_DBL_MIN, 40.0));
        problem->finalize();

        TaskPerformOptimalityBasedBoundTightening task(env, problem);
        task.run();

        std::cout << name << ": x in [" << x->lowerBound << ", " << x->upperBound << "], y in [" << y->lowerBound
                  << ", " << y->upperBound << "]\n";

        bool isValid = x->lowerBound <= 0.0 && y->lowerBound <= 0.0 && x->upperBound >= 2.0 && y->upperBound >= 2.0;
        bool isTightened = x->lowerBound > -0.7 && y->lowerBound > -0.7;

        if(!isValid || !isTightened)
        {
            std::cout << "  FAILED: expected valid bounds, with x, y >= -0.7.\n";
            passed = false;
        }
    }

    return (passed);
}

// The error function of SHOT is the normal distribution function. The bounds from errorf(x) + errorf(y) >= 1.3 with x
// and y in [-1, 1] must contain all feasible values, i.e., x >= -0.1038 where y = 1.
bool errorFunctionTest()
{
    bool passed = true;

    for(auto& [name, mipSolver] : getMIPSolvers())
    {
        auto solver = createSolver(mipSolver, true);
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);

        auto problem = std::make_shared<Problem>(solver->getEnvironment());
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -1.0, 1.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1.0, 1.0);
        problem->add(Variables { x, y });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        objective->add(std::make_shared<LinearTerm>(1.5, y));
        problem->add(objective);

        problem->add(std::make_shared<NonlinearConstraint>("sum",
            std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionErrorFunction>(std::make_shared<ExpressionVariable>(x)),
                std::make_shared<ExpressionErrorFunction>(std::make_shared<ExpressionVariable>(y))),
            1.3, SHOT_DBL_MAX));
        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << name << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        for(auto& V : { problem->getVariable(0), problem->getVariable(1) })
        {
            std::cout << name << ": " << V->name << " in [" << V->lowerBound << ", " << V->upperBound << "]\n";

            // The smallest value is -0.10382
            if(V->lowerBound > -0.1038 || V->lowerBound < -0.9 || V->upperBound != 1.0)
                passed = false;
        }
    }

    return (passed);
}

int OptimalityBasedBoundTighteningTest(int argc, char* argv[])
{
    int choice = 0;

    if(argc < 2 || std::sscanf(argv[1], "%d", &choice) != 1)
        return -1;

    if(getMIPSolvers().empty())
        return 0;

    bool passed = false;

    switch(choice)
    {
    case 1:
        passed = coupledLinearBoundsTest();
        break;
    case 2:
        passed = quadraticRelaxationTest();
        break;
    case 3:
        passed = infeasibleRelaxationTest();
        break;
    case 4:
        passed = artificialBoundTest();
        break;
    case 5:
        passed = badlyScaledRelaxationTest();
        break;
    case 6:
        passed = envelopeValidityTest();
        break;
    case 7:
        passed = nonlinearRelaxationTest();
        break;
    case 8:
        passed = fixedSlopeEnvelopeTest();
        break;
    case 9:
        passed = fixedSlopeRelaxationTest();
        break;
    case 10:
        passed = dualRepairTest();
        break;
    case 11:
        passed = enclosureRelaxationTest();
        break;
    case 12:
        passed = objectiveCutoffTest();
        break;
    case 13:
        passed = filteringTest();
        break;
    case 14:
        passed = roundsTest();
        break;
    case 15:
        passed = reformulatedProblemTest();
        break;
    case 16:
        passed = incumbentCutoffTest();
        break;
    case 17:
        passed = oddPowerRelaxationTest();
        break;
    case 18:
        passed = boundPushContradictionTest();
        break;
    case 19:
        passed = parallelTest();
        break;
    case 20:
        passed = parallelFilteringTest();
        break;
    case 21:
        passed = errorFunctionTest();
        break;
    }

    return passed ? 0 : -1;
}
