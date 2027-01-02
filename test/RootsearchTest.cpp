/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

/* Regression tests for the root search between two points. A root search must only use the constraints it was given,
   also when other root searches are run, or other root search objects are destroyed, before it is finished. This can
   happen when several solvers are used in the same process. The tests do not use threads: the other root search is
   started when a constraint of the first one is evaluated, so the order is the same in every run. */

#include "../src/Environment.h"
#include "../src/Solver.h"

#include "../src/Model/Constraints.h"
#include "../src/Model/NonlinearExpressions.h"
#include "../src/Model/ObjectiveFunction.h"
#include "../src/Model/Problem.h"
#include "../src/Model/Terms.h"
#include "../src/Model/Variables.h"

#include "../src/RootsearchMethod/RootsearchMethodBoost.h"

#include "TestSolverCommon.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using namespace SHOT;

namespace
{

// The point that fulfills the constraints, and the one that does not
using Root = std::pair<VectorDouble, VectorDouble>;

// A nonlinear constraint that calls a function before it is evaluated
class ObservedConstraint : public NonlinearConstraint
{
public:
    std::function<void()> beforeEvaluation;

    using NonlinearConstraint::calculateFunctionValue;
    using NonlinearConstraint::NonlinearConstraint;

    double calculateFunctionValue(const VectorDouble& point) override
    {
        if(beforeEvaluation)
            beforeEvaluation();

        return (NonlinearConstraint::calculateFunctionValue(point));
    }
};

// A solver with a problem in x1 and x2, and two points with the boundary of the feasible region between them
struct TestProblem
{
    std::unique_ptr<Solver> solver;
    EnvironmentPtr env;
    ProblemPtr problem;

    std::shared_ptr<ObservedConstraint> observedConstraint;
    std::vector<NumericConstraint*> constraints;

    VectorDouble interiorPoint;
    VectorDouble exteriorPoint;
    VectorDouble expectedRoot;
};

// The constraints are exp(x1) + exp(x2) <= exp(sumBound) + 1 and exp(x) <= exp(variableBound), where x is x1 or x2. The
// exterior point is on the axis of this variable and violates both constraints, which have their boundaries at
// x = sumBound and x = variableBound there.
TestProblem createTestProblem(ES_RootsearchMethod method, double sumBound, double variableBound, int boundedVariable)
{
    TestProblem P;

    P.solver = createTestSolver();
    P.solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    P.solver->updateSetting("Subsolver.Rootsearch.Method", static_cast<int>(method));
    P.env = P.solver->getEnvironment();
    P.problem = std::make_shared<Problem>(P.env);

    Variables variables { std::make_shared<Variable>("x1", E_VariableType::Real, -100.0, 100.0),
        std::make_shared<Variable>("x2", E_VariableType::Real, -100.0, 100.0) };

    for(auto& V : variables)
        P.problem->add(V);

    auto exponential = [&variables](int index)
    { return (std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(variables[index]))); };

    P.observedConstraint = std::make_shared<ObservedConstraint>(
        "sum", std::make_shared<ExpressionSum>(exponential(0), exponential(1)), SHOT_DBL_MIN, std::exp(sumBound) + 1.0);

    P.problem->add(NonlinearConstraintPtr(P.observedConstraint));
    P.problem->add(std::make_shared<NonlinearConstraint>(
        "variable", exponential(boundedVariable), SHOT_DBL_MIN, std::exp(variableBound)));

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, variables[0]));
    P.problem->add(objective);
    P.problem->finalize();

    P.env->problem = P.problem;
    P.env->reformulatedProblem = P.problem;

    for(auto& C : P.problem->nonlinearConstraints)
        P.constraints.push_back(C.get());

    P.interiorPoint = { 0.0, 0.0 };
    P.exteriorPoint = { 0.0, 0.0 };
    P.exteriorPoint[boundedVariable] = 10.0;
    P.expectedRoot = { 0.0, 0.0 };
    P.expectedRoot[boundedVariable] = std::min(sumBound, variableBound);

    return (P);
}

// The boundary is at x1 = 2 in the first problem and at x2 = 4 in the second. With the constraints of the other
// problem, the roots would be at x1 = 5 and x2 = 2.
TestProblem createFirstProblem(ES_RootsearchMethod method) { return (createTestProblem(method, 2.0, 3.0, 0)); }

TestProblem createSecondProblem(ES_RootsearchMethod method) { return (createTestProblem(method, 5.0, 4.0, 1)); }

Root findRoot(IRootsearchMethod& rootsearch, const TestProblem& P, const std::vector<NumericConstraint*>& constraints,
    bool isReversed)
{
    const auto& firstPoint = isReversed ? P.exteriorPoint : P.interiorPoint;
    const auto& secondPoint = isReversed ? P.interiorPoint : P.exteriorPoint;

    return (rootsearch.findZero(firstPoint, secondPoint, 100, 1e-12, constraints, false));
}

// Calls the function before the given evaluation of the observed constraint, where the first has number one. Gives
// the number of evaluations as well.
std::pair<Root, int> findRootWithInterruption(
    IRootsearchMethod& rootsearch, TestProblem& P, bool isReversed, int evaluation, std::function<void()> interruption)
{
    int numberOfEvaluations = 0;

    P.observedConstraint->beforeEvaluation = [&]()
    {
        numberOfEvaluations++;

        if(numberOfEvaluations == evaluation)
            interruption();
    };

    auto root = findRoot(rootsearch, P, P.constraints, isReversed);

    P.observedConstraint->beforeEvaluation = nullptr;

    return (std::make_pair(root, numberOfEvaluations));
}

std::string toString(const Root& root)
{
    std::string text;

    for(auto& point : { root.first, root.second })
        text += "(" + std::to_string(point[0]) + ", " + std::to_string(point[1]) + ") ";

    return (text);
}

// Checks a root search that was not interrupted, which the other ones are compared with
bool checkExpectedRoot(const TestProblem& P, const Root& root, int numberOfEvaluations)
{
    // More than in the two points, so that there are evaluations during the search to interrupt
    if(P.constraints.size() != 2 || numberOfEvaluations < 5)
    {
        std::cout << "  FAILED: the first of " << P.constraints.size() << " constraints was evaluated "
                  << numberOfEvaluations << " times\n";
        return (false);
    }

    const auto& constraints = P.problem->nonlinearConstraints;
    double insideValue = P.problem->getMaxNumericConstraintValue(root.first, constraints).normalizedValue;
    double outsideValue = P.problem->getMaxNumericConstraintValue(root.second, constraints).normalizedValue;

    bool isCorrect = insideValue <= 0.0 && insideValue >= -1e-8 && outsideValue >= insideValue && outsideValue <= 1e-8;

    for(auto& point : { root.first, root.second })
    {
        for(size_t i = 0; i < point.size(); i++)
            isCorrect = isCorrect && std::abs(point[i] - P.expectedRoot[i]) <= 1e-9;
    }

    if(!isCorrect)
        std::cout << "  FAILED: the root " << toString(root) << "is not on the boundary of the constraints\n";

    return (isCorrect);
}

// The interruption should not change anything, so the roots should be equal and not only almost equal
bool checkSameRoot(const Root& root, const Root& expected, const std::string& description)
{
    if(root == expected)
        return (true);

    std::cout << "  FAILED: the root is " << toString(root) << "instead of " << toString(expected) << description
              << '\n';

    return (false);
}

// Runs the test with both root search methods and with the points in both orders
bool runForAllVariants(const std::function<bool(ES_RootsearchMethod, bool)>& test)
{
    bool passed = true;

    for(auto method : { ES_RootsearchMethod::BoostTOMS748, ES_RootsearchMethod::BoostBisection })
    {
        for(bool isReversed : { false, true })
        {
            std::cout << "  " << (method == ES_RootsearchMethod::BoostTOMS748 ? "TOMS748" : "Bisection")
                      << (isReversed ? ", from the exterior point\n" : ", from the interior point\n");

            passed = test(method, isReversed) && passed;
        }
    }

    return (passed);
}

}

// Another solver runs a whole root search in the middle of a root search
bool testRootsearchInAnotherSolver(ES_RootsearchMethod method, bool isReversed)
{
    auto first = createFirstProblem(method);
    auto second = createSecondProblem(method);

    RootsearchMethodBoost firstRootsearch(first.env);
    RootsearchMethodBoost secondRootsearch(second.env);

    auto [expectedFirst, numberOfEvaluations]
        = findRootWithInterruption(firstRootsearch, first, isReversed, 0, []() { });
    auto [expectedSecond, numberOfEvaluationsInSecond]
        = findRootWithInterruption(secondRootsearch, second, isReversed, 0, []() { });

    if(!checkExpectedRoot(first, expectedFirst, numberOfEvaluations)
        || !checkExpectedRoot(second, expectedSecond, numberOfEvaluationsInSecond))
        return (false);

    for(int i = 1; i <= numberOfEvaluations; i++)
    {
        Root secondRoot;

        auto runSecondRootsearch
            = [&]() { secondRoot = findRoot(secondRootsearch, second, second.constraints, isReversed); };

        auto firstRoot = findRootWithInterruption(firstRootsearch, first, isReversed, i, runSecondRootsearch).first;

        auto description = "when another solver runs a root search at evaluation " + std::to_string(i);

        if(!checkSameRoot(firstRoot, expectedFirst, description)
            || !checkSameRoot(secondRoot, expectedSecond, "in the other solver"))
            return (false);
    }

    return (true);
}

// The root search object of another solver is destroyed in the middle of a root search
bool testDestroyedRootsearch(ES_RootsearchMethod method, bool isReversed)
{
    auto first = createFirstProblem(method);
    auto second = createSecondProblem(method);

    RootsearchMethodBoost rootsearch(first.env);

    auto [expected, numberOfEvaluations] = findRootWithInterruption(rootsearch, first, isReversed, 0, []() { });

    if(!checkExpectedRoot(first, expected, numberOfEvaluations))
        return (false);

    for(int i = 1; i <= numberOfEvaluations; i++)
    {
        auto otherRootsearch = std::make_unique<RootsearchMethodBoost>(second.env);
        findRoot(*otherRootsearch, second, second.constraints, isReversed);

        auto destroyOtherRootsearch = [&otherRootsearch]() { otherRootsearch.reset(); };

        auto root = findRootWithInterruption(rootsearch, first, isReversed, i, destroyOtherRootsearch).first;

        if(!checkSameRoot(root, expected, "when another object is destroyed at evaluation " + std::to_string(i)))
            return (false);
    }

    return (true);
}

// The same object is used for a root search with other constraints in the middle of a root search
bool testNestedRootsearch(ES_RootsearchMethod method, bool isReversed)
{
    auto P = createFirstProblem(method);
    std::vector<NumericConstraint*> otherConstraints { P.constraints[1] };

    RootsearchMethodBoost rootsearch(P.env);

    auto expectedOther = findRoot(rootsearch, P, otherConstraints, isReversed);
    auto [expected, numberOfEvaluations] = findRootWithInterruption(rootsearch, P, isReversed, 0, []() { });

    if(!checkExpectedRoot(P, expected, numberOfEvaluations))
        return (false);

    if(expected == expectedOther)
    {
        std::cout << "  FAILED: the constraints give the same root\n";
        return (false);
    }

    for(int i = 1; i <= numberOfEvaluations; i++)
    {
        Root otherRoot;

        auto runOtherRootsearch = [&]() { otherRoot = findRoot(rootsearch, P, otherConstraints, isReversed); };

        auto root = findRootWithInterruption(rootsearch, P, isReversed, i, runOtherRootsearch).first;

        auto description = "when the object is used for another root search at evaluation " + std::to_string(i);

        if(!checkSameRoot(root, expected, description)
            || !checkSameRoot(otherRoot, expectedOther, "in the other root search"))
            return (false);
    }

    return (true);
}

// A root search does not depend on the ones before it in the same object
bool testConsecutiveRootsearches(ES_RootsearchMethod method, bool isReversed)
{
    auto P = createFirstProblem(method);
    std::vector<NumericConstraint*> otherConstraints { P.constraints[1] };

    auto findRootWithNewObject = [&P](const std::vector<NumericConstraint*>& constraints, bool isOrderReversed)
    {
        RootsearchMethodBoost newRootsearch(P.env);
        return (findRoot(newRootsearch, P, constraints, isOrderReversed));
    };

    RootsearchMethodBoost rootsearch(P.env);

    auto [expected, numberOfEvaluations] = findRootWithInterruption(rootsearch, P, isReversed, 0, []() { });

    if(!checkExpectedRoot(P, expected, numberOfEvaluations))
        return (false);

    for(int i = 0; i < 3; i++)
    {
        for(auto& constraints : { P.constraints, otherConstraints })
        {
            for(bool isOrderReversed : { isReversed, !isReversed })
            {
                if(!checkSameRoot(findRoot(rootsearch, P, constraints, isOrderReversed),
                       findRootWithNewObject(constraints, isOrderReversed), "after other root searches"))
                    return (false);
            }
        }
    }

    return (true);
}

int RootsearchTest(int argc, char* argv[])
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
        std::cout << "Starting test of a root search in another solver during a root search:\n";
        passed = runForAllVariants(testRootsearchInAnotherSolver);
        std::cout << "Finished test of a root search in another solver during a root search.\n";
        break;
    case 2:
        std::cout << "Starting test that destroys another root search object during a root search:\n";
        passed = runForAllVariants(testDestroyedRootsearch);
        std::cout << "Finished test that destroys another root search object during a root search.\n";
        break;
    case 3:
        std::cout << "Starting test of a root search in the same object during a root search:\n";
        passed = runForAllVariants(testNestedRootsearch);
        std::cout << "Finished test of a root search in the same object during a root search.\n";
        break;
    case 4:
        std::cout << "Starting test of consecutive root searches in the same object:\n";
        passed = runForAllVariants(testConsecutiveRootsearches);
        std::cout << "Finished test of consecutive root searches in the same object.\n";
        break;
    default:
        passed = false;
        std::cout << "Test #" << choice << " does not exist!\n";
    }

    return passed ? 0 : -1;
}
