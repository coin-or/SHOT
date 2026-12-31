/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "../src/MIPSolver/MIPSolverBase.h"
#include "../src/Solver.h"
#include "../src/DualSolver.h"
#include "../src/Environment.h"
#include "../src/Settings.h"
#include "../src/Results.h"
#include "../src/Timing.h"
#include "../src/Utilities.h"

#include "../src/Model/Variables.h"
#include "../src/Model/Terms.h"
#include "../src/Model/QuadraticTermsMatrixData.h"
#include "../src/Model/Constraints.h"
#include "../src/Model/NonlinearExpressions.h"
#include "../src/Model/OSiLWriter.h"
#include "../src/Model/Problem.h"
#include "../src/Presolve/FeasibilityBasedBoundTightening.h"
#include "../src/Model/Simplifications.h"

#include "../src/MIPSolver/MIPSolverCapabilities.h"
#include "../src/Tasks/TaskReformulateProblem.h"
#include "../src/ModelingSystem/ModelingSystemOSiL.h"
#include "../src/Tasks/TaskSelectPrimalFixedNLPPointsFromSolutionPool.h"
#include "../src/PrimalSolver.h"
#include "../src/NLPSolver/NLPSolverSHOT.h"
#include "../src/Debug/PointEvaluation.h"
#include "TestSolverCommon.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif

using namespace SHOT;

// finalize() can replace a constraint with one of another type, or rewrite it, so a constraint is read back from the
// problem afterwards instead of using the object it was created as
static NumericConstraintPtr getConstraintAfterFinalize(ProblemPtr problem, const std::string& name)
{
    for(auto& C : problem->numericConstraints)
    {
        if(C->name == name)
            return (C);
    }

    throw std::runtime_error("The problem has no constraint " + name);
}

bool ModelTestVariables();
bool ModelTestTerms();
bool ModelTestNonlinearExpressions();
bool ModelTestObjective();
bool ModelTestConstraints();
bool ModelTestCreateProblem();
bool ModelTestCreateProblem2();
bool ModelTestCreateProblem3();
bool ModelTestSquareRootReformulation();
bool ModelTestConvexity();
bool ModelTestCopy();
bool ModelTestEx1223b();
bool ModelTestGradientsAndHessians();
bool ModelTestDenseNonlinearHessian();
bool ModelTestFinalizeCalledTwice();
bool ModelTestFinalizeNoObjective();
bool ModelTestFinalizeNoVariables();
bool ModelTestMeanvarxscWithSolver(ES_MIPSolver mipSolver);
bool ModelTestSemiContinuous();
bool ModelTestSOS1WithSolver(ES_MIPSolver mipSolver);
bool ModelTestSOS1();
bool ModelTestSOS2WithSolver(ES_MIPSolver mipSolver);
bool ModelTestSOS2();
bool ModelTestObjectiveEpigraphStrategy();
bool ModelTestAntiEpigraphReformulation();
bool ModelTestAntiEpigraphEligibility();
bool ModelTestAntiEpigraphReconstruction();
bool ModelTestArgumentExtraction();
bool ModelTestBoundTighteningOutcome();
bool ModelTestKnownSignSimplification();
bool ModelTestConstantPowerSimplification();
bool ModelTestComplementarityReformulation();
bool ModelTestProductOfSums();
bool ModelTestInverseOfUnboundedDenominator();
bool ModelTestUndefinedConstraintValue();
bool ModelTestIntervalProductWithInfiniteBounds();
bool ModelTestQuadraticObjectiveDecomposition();
bool ModelTestQuadraticDecompositionOfMaximizedObjective();
bool ModelTestWideningOfNarrowIntervals();
bool ModelTestHomogeneousFunctions();
bool ModelTestSecondOrderConeReformulation();
bool ModelTestBoundTighteningSkipsUnchangedConstraints();
bool ModelTestQuadraticGroupBoundTightening();
bool ModelTestPointEvaluationSOSWeights();
bool ModelTestBoundTighteningMinimumImprovement();
bool ModelTestOSiLWriter();
bool ModelTestConvexityReasons();
bool ModelTestConvexityOfCompositions();
bool ModelTestPowerEvaluationAndExponentialsOverPowers();
bool ModelTestConvexityOfLogSumExp();
bool ModelTestReadMalformedOSiL();
bool ModelTestObjectivePartitioningStrategy();
bool ModelTestSignomialElementBounds();
bool ModelTestTermAndExpressionBounds();
bool ModelTestMixedTermBoundTightening();
bool ModelTestSquareBoundTightening();
bool ModelTestPolishWithoutPrimal();
bool ModelTestUnboundedQCQPWithSolver(
    ES_MIPSolver mipSolver, bool linearizeQuadratics = false, bool withoutPrimalNLP = false);
bool ModelTestUnboundedQCQP();
bool ModelTestFixedVariableConstantFolding();
bool ModelTestFixedBinaryVariableBounds();
bool ModelTestConstantInFunctionValues();
bool ModelTestPolishSolution();
bool ModelTestSignomialTermConvexity();
bool ModelTestCopyKeepsNonlinearQuadraticConstraints();
bool ModelTestPerspectiveConvexity();
bool ModelTestInitialPOAConvexRelaxation();
bool ModelTestArtificialIntegerBounds();
bool ModelTestVariableBoundCache();
bool ModelTestMaximizePartitionedSquares();
bool ModelTestLDLFactorizationScaling();
bool ModelTestLDLFactorizationFillLimit();
bool ModelTestSHOTFixedNLPResolve();
bool ModelTestReformulatedLinearTermVariables();
bool ModelTestEpigraphObjectiveExpressionCopied();
bool ModelTestBilinearInverseReformulation();
bool ModelTestBilinearConvexEnvelope();
bool ModelTestBoundTighteningMatchesReference();
bool ModelTestBoundTighteningMatchesReferenceOnInstances();
bool ModelTestBoundTighteningPropagation();
bool ModelTestProductBoundTighteningResult();
bool ModelTestBoundTighteningTimeLimit();
bool ModelTestConvexityAfterAddedTerm();
bool ModelTestBulkTermAdding();
bool ModelTestPowerBounds();
bool ModelTestErrorFunctionAndSignPower();

bool TestReadProblem(const std::string& problemFile);
bool TestGradient(const std::string& problemFile);
bool TestReformulateProblem(const std::string& problemFile);

bool ModelTestDenseNonlinearHessian()
{
    // sin(sum(x)) has a nonzero Hessian entry for every pair of variables. Test both sides of the
    // dense-Hessian threshold and repeat the evaluation at a different point.
    for(int dimension : { 63, 70 })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        auto problem = std::make_shared<Problem>(env);
        Variables variables;
        NonlinearExpressions terms;

        for(int i = 0; i < dimension; ++i)
        {
            auto variable = std::make_shared<Variable>("x" + std::to_string(i), E_VariableType::Real, -1.0, 1.0);
            problem->add(variable);
            variables.push_back(variable);
            terms.push_back(std::make_shared<ExpressionVariable>(variable));
        }

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<ExpressionSin>(std::make_shared<ExpressionSum>(terms)));
        problem->add(objective);
        auto constraint = std::make_shared<NonlinearConstraint>(
            "dense_constraint", std::make_shared<ExpressionSin>(std::make_shared<ExpressionSum>(terms)), -1.0, 1.0);
        problem->add(constraint);
        problem->finalize();

        for(double coordinate : { 0.01, 0.02 })
        {
            VectorDouble point(dimension, coordinate);
            const double expected = -std::sin(dimension * coordinate);

            for(const auto& hessian :
                { objective->calculateHessian(point, true), constraint->calculateHessian(point, true) })
            {
                if(hessian.size() != static_cast<size_t>(dimension * (dimension + 1) / 2))
                {
                    std::cout << "Unexpected dense Hessian size for dimension " << dimension << '\n';
                    return false;
                }

                for(int i = 0; i < dimension; ++i)
                {
                    for(int j = i; j < dimension; ++j)
                    {
                        auto entry = hessian.find(std::make_pair(variables[i], variables[j]));
                        if(entry == hessian.end() || std::abs(entry->second - expected) > 1e-8)
                        {
                            std::cout << "Incorrect Hessian entry (" << i << ", " << j << ") for dimension "
                                      << dimension << '\n';
                            return false;
                        }
                    }
                }
            }
        }
    }

    // The small-support constraint path uses a conservative pattern containing an off-diagonal structural
    // zero. Its gradient and Hessian values must still match the expression.
    auto solver = createTestSolver();
    auto problem = std::make_shared<Problem>(solver->getEnvironment());
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -1.0, 1.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1.0, 1.0);
    problem->add({ x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    auto expression = std::make_shared<ExpressionSum>(
        NonlinearExpressions { std::make_shared<ExpressionSin>(std::make_shared<ExpressionVariable>(x)),
            std::make_shared<ExpressionCos>(std::make_shared<ExpressionVariable>(y)) });
    auto constraint = std::make_shared<NonlinearConstraint>("small_support", expression, -2.0, 2.0);
    problem->add(constraint);
    problem->finalize();

    VectorDouble point { 0.2, 0.3 };
    auto gradient = constraint->calculateGradient(point, true);
    auto hessian = constraint->calculateHessian(point, true);
    if(gradient.size() != 2 || std::abs(gradient[x] - std::cos(point[0])) > 1e-8
        || std::abs(gradient[y] + std::sin(point[1])) > 1e-8 || hessian.size() != 2
        || std::abs(hessian[std::make_pair(x, x)] + std::sin(point[0])) > 1e-8
        || std::abs(hessian[std::make_pair(y, y)] + std::cos(point[1])) > 1e-8)
    {
        std::cout << "Incorrect small-support constraint derivatives\n";
        return false;
    }

    return true;
}

bool ModelTestDivideBoundTighteningSigns();
bool ModelTestGradientOfConstantExpression();

bool ModelTestBoundTighteningSoundness();

bool ModelTestHyperbolicFunctions();
bool ModelTestAbsoluteValueUpperBound();
bool ModelTestMinimumAndMaximum();
bool ModelTestDivideConvexity();
bool ModelTestLogAndPowerProductConvexity();
bool ModelTestLargeQuadraticConvexity();
bool ModelTestStartingPointAndInfiniteObjective();
bool ModelTestPolishFromSeveralPoints();
bool ModelTestNestedAbsoluteValues();
bool ModelTestInteriorPointNotTrusted();
bool ModelTestMergedMonomialsAndSignomials();
bool ModelTestProductTermDerivatives();
bool ModelTestIntervalEvaluation();
bool ModelTestIntervalDerivatives();
bool ModelTestIntervalDerivativeStatus();

int ModelTest(int argc, char* argv[])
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
        passed = ModelTestVariables();
        break;
    case 2:
        passed = ModelTestTerms();
        break;
    case 3:
        passed = ModelTestNonlinearExpressions();
        break;
    case 4:
        passed = ModelTestObjective();
        break;
    case 5:
        passed = ModelTestConstraints();
        break;
    case 6:
        passed = ModelTestCreateProblem();
        break;
    case 7:
        passed = ModelTestCreateProblem2();
        break;
    case 8:
        passed = ModelTestCreateProblem3();
        break;
    case 9:
        passed = ModelTestConvexity();
        break;
    case 10:
        passed = ModelTestCopy();
        break;
    case 11:
        passed = ModelTestEx1223b();
        break;
    case 12:
        passed = ModelTestGradientsAndHessians();
        break;
    case 13:
        passed = ModelTestSquareRootReformulation();
        break;
    case 14:
        passed = ModelTestFinalizeCalledTwice();
        break;
    case 15:
        passed = ModelTestFinalizeNoObjective();
        break;
    case 16:
        passed = ModelTestFinalizeNoVariables();
        break;
    case 17:
        passed = ModelTestSemiContinuous();
        break;
    case 18:
        passed = ModelTestSOS1();
        break;
    case 19:
        passed = ModelTestSOS2();
        break;
    case 20:
        passed = ModelTestObjectiveEpigraphStrategy();
        break;
    case 21:
        passed = ModelTestAntiEpigraphReformulation();
        break;
    case 22:
        passed = ModelTestObjectivePartitioningStrategy();
        break;
    case 23:
        passed = ModelTestSignomialElementBounds();
        break;
    case 24:
        passed = ModelTestTermAndExpressionBounds();
        break;
    case 25:
        passed = ModelTestMixedTermBoundTightening();
        break;
    case 26:
        passed = ModelTestUnboundedQCQP();
        break;
    case 27:
        passed = ModelTestFixedVariableConstantFolding();
        break;
    case 28:
        passed = ModelTestFixedBinaryVariableBounds();
        break;
    case 29:
        passed = ModelTestConstantInFunctionValues();
        break;
    case 30:
        passed = ModelTestPolishSolution();
        break;
    case 31:
        passed = ModelTestSignomialTermConvexity();
        break;
    case 33:
        passed = ModelTestCopyKeepsNonlinearQuadraticConstraints();
        break;
    case 34:
        passed = ModelTestPerspectiveConvexity();
        break;
    case 35:
        passed = ModelTestInitialPOAConvexRelaxation();
        break;
    case 36:
        passed = ModelTestSquareBoundTightening();
        break;
    case 37:
        passed = ModelTestPolishWithoutPrimal();
        break;
    case 38:
        passed = ModelTestArtificialIntegerBounds();
        break;
    case 39:
        passed = ModelTestVariableBoundCache();
        break;
    case 40:
        passed = ModelTestMaximizePartitionedSquares();
        break;
    case 41:
        passed = ModelTestLDLFactorizationScaling();
        break;
    case 42:
        passed = ModelTestBoundTighteningMatchesReference();
        break;
    case 43:
        passed = ModelTestBoundTighteningMatchesReferenceOnInstances();
        break;
    case 44:
        passed = ModelTestBoundTighteningPropagation();
        break;
    case 45:
        passed = ModelTestProductBoundTighteningResult();
        break;
    case 46:
        passed = ModelTestBoundTighteningTimeLimit();
        break;
    case 47:
        passed = ModelTestConvexityAfterAddedTerm();
        break;
    case 49:
        passed = ModelTestBulkTermAdding();
        break;
    case 50:
        passed = ModelTestPowerBounds();
        break;
    case 51:
        passed = ModelTestErrorFunctionAndSignPower();
        break;
    case 52:
        passed = ModelTestDenseNonlinearHessian();
        break;
    case 53:
        passed = ModelTestDivideBoundTighteningSigns();
        break;
    case 54:
        passed = ModelTestGradientOfConstantExpression();
        break;
    case 55:
        passed = ModelTestBoundTighteningSoundness();
        break;
    case 56:
        passed = ModelTestHyperbolicFunctions();
        break;
    case 57:
        passed = ModelTestAbsoluteValueUpperBound();
        break;
    case 58:
        passed = ModelTestMinimumAndMaximum();
        break;
    case 59:
        passed = ModelTestDivideConvexity();
        break;
    case 60:
        passed = ModelTestLargeQuadraticConvexity();
        break;
    case 61:
        passed = ModelTestStartingPointAndInfiniteObjective();
        break;
    case 62:
        passed = ModelTestPolishFromSeveralPoints();
        break;
    case 63:
        passed = ModelTestNestedAbsoluteValues();
        break;
    case 64:
        passed = ModelTestInteriorPointNotTrusted();
        break;
    case 65:
        passed = ModelTestMergedMonomialsAndSignomials();
        break;
    case 66:
        passed = ModelTestProductTermDerivatives();
        break;
    case 67:
        passed = ModelTestIntervalEvaluation();
        break;
    case 68:
        passed = ModelTestIntervalDerivatives();
        break;
    case 69:
        passed = ModelTestIntervalDerivativeStatus();
        break;
    case 70:
        passed = ModelTestLDLFactorizationFillLimit();
        break;
    case 71:
        passed = ModelTestSHOTFixedNLPResolve();
        break;
    case 72:
        passed = ModelTestReformulatedLinearTermVariables();
        break;
    case 73:
        passed = ModelTestEpigraphObjectiveExpressionCopied();
        break;
    case 74:
        passed = ModelTestBilinearInverseReformulation();
        break;
    case 75:
        passed = ModelTestAntiEpigraphEligibility();
        break;
    case 76:
        passed = ModelTestAntiEpigraphReconstruction();
        break;
    case 77:
        passed = ModelTestBilinearConvexEnvelope();
        break;
    case 78:
        passed = ModelTestArgumentExtraction();
        break;
    case 79:
        passed = ModelTestBoundTighteningOutcome();
        break;
    case 80:
        passed = ModelTestKnownSignSimplification();
        break;
    case 81:
        passed = ModelTestConstantPowerSimplification();
        break;
    case 82:
        passed = ModelTestComplementarityReformulation();
        break;
    case 83:
        passed = ModelTestProductOfSums();
        break;
    case 84:
        passed = ModelTestInverseOfUnboundedDenominator();
        break;
    case 85:
        passed = ModelTestUndefinedConstraintValue();
        break;
    case 86:
        passed = ModelTestIntervalProductWithInfiniteBounds();
        break;
    case 87:
        passed = ModelTestQuadraticObjectiveDecomposition();
        break;
    case 88:
        passed = ModelTestSecondOrderConeReformulation();
        break;
    case 89:
        passed = ModelTestLogAndPowerProductConvexity();
        break;
    case 90:
        passed = ModelTestBoundTighteningSkipsUnchangedConstraints();
        break;
    case 91:
        passed = ModelTestQuadraticGroupBoundTightening();
        break;
    case 92:
        passed = ModelTestPointEvaluationSOSWeights();
        break;
    case 93:
        passed = ModelTestBoundTighteningMinimumImprovement();
        break;
    case 94:
        passed = ModelTestOSiLWriter();
        break;
    case 95:
        passed = ModelTestConvexityReasons();
        break;
    case 96:
        passed = ModelTestConvexityOfCompositions();
        break;
    case 97:
        passed = ModelTestPowerEvaluationAndExponentialsOverPowers();
        break;
    case 98:
        passed = ModelTestConvexityOfLogSumExp();
        break;
    case 99:
        passed = ModelTestReadMalformedOSiL();
        break;
    case 100:
        passed = ModelTestQuadraticDecompositionOfMaximizedObjective();
        break;
    case 101:
        passed = ModelTestWideningOfNarrowIntervals();
        break;
    case 102:
        passed = ModelTestHomogeneousFunctions();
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

bool ModelTestVariables()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    std::cout << "Creating variable:\n";
    SHOT::VariablePtr var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    problem->add(var_x);
    std::cout << "Variable " << var_x << " created.\n";

    SHOT::VectorDouble point;
    point.push_back(2.0);

    double value = var_x->calculate(point);
    double realValue = point.at(0);

    std::cout << "Calculating variable value: " << value << " (should be equal to " << realValue << ").\n";

    if(value != realValue)
        passed = false;

    return passed;
}

bool ModelTestTerms()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    SHOT::VariablePtr var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    SHOT::VariablePtr var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    problem->add(var_x);
    problem->add(var_y);

    SHOT::VectorDouble point;
    point.push_back(3.0);

    std::cout << "Creating linear term: \n";
    SHOT::LinearTermPtr linearTerm = std::make_shared<SHOT::LinearTerm>(-1, var_x);
    std::cout << "Linear term created: " << linearTerm << "\n";

    double value = linearTerm->calculate(point);
    double realValue = linearTerm->coefficient * point.at(0);

    std::cout << "Calculating term value: " << value << " (should be equal to " << realValue << ").\n";

    if(value != realValue)
        passed = false;

    std::cout << "Creating quadratic term: \n";
    SHOT::QuadraticTermPtr quadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    std::cout << "Quadratic term created: " << quadraticTerm1 << "\n";

    SHOT::VectorDouble point2;
    point2.push_back(2.0);
    point2.push_back(3.0);

    value = quadraticTerm1->calculate(point2);
    realValue = quadraticTerm1->coefficient * point2.at(0) * point2.at(1);

    std::cout << "Calculating term value: " << value << " (should be equal to " << realValue << ").\n";

    if(value != realValue)
        passed = false;

    std::cout << "Creating quadratic term: \n";
    SHOT::QuadraticTermPtr quadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_x);
    std::cout << "Quadratic term created: " << quadraticTerm2 << "\n";

    value = quadraticTerm2->calculate(point2);
    realValue = quadraticTerm2->coefficient * point2.at(0) * point2.at(0);

    std::cout << "Calculating term value: " << value << " (should be equal to " << realValue << ").\n";

    if(value != realValue)
        passed = false;

    return passed;
}

bool ModelTestNonlinearExpressions()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    problem->add(var_x);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    problem->add(var_y);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    SHOT::VectorDouble point;
    point.push_back(2.0);
    point.push_back(3.0);

    std::cout << "Creating negate expression\n";
    SHOT::NonlinearExpressionPtr exprNegate = std::make_shared<SHOT::ExpressionNegate>(expressionVariable_x);
    std::cout << "Negate expression " << exprNegate << " created\n";

    auto value = exprNegate->calculate(point);
    double realValue = -var_x->calculate(point);

    std::cout << "Calculating expression value: " << value << " (should be equal to " << realValue << ").\n";

    if(value != realValue)
        passed = false;

    std::cout << "Creating plus expression\n";

    SHOT::NonlinearExpressionPtr exprPlus
        = std::make_shared<SHOT::ExpressionSum>(expressionVariable_x, expressionVariable_y);
    std::cout << "Plus expression " << exprPlus << " created\n";

    value = exprPlus->calculate(point);
    realValue = var_x->calculate(point) + var_y->calculate(point);

    std::cout << "Calculating expression value: " << value << " (should be equal to " << realValue << ").\n";

    if(value != realValue)
        passed = false;

    std::cout << "Creating power expression\n";
    SHOT::NonlinearExpressionPtr exprPower = std::make_shared<SHOT::ExpressionPower>(exprPlus, exprNegate);
    std::cout << "Power expression " << exprPower << " created \n";

    value = exprPower->calculate(point);
    realValue = pow(var_x->calculate(point) + var_y->calculate(point), -var_x->calculate(point));

    std::cout << "Calculating expression value: " << value << " (should be equal to " << realValue << ").\n";

    if(value != realValue)
        passed = false;

    // Fractional powers sharing a variable must retain their values when terms are extracted during finalization.
    auto fractionalPowers = std::make_shared<ExpressionSum>(
        std::make_shared<ExpressionPower>(expressionVariable_x, std::make_shared<ExpressionConstant>(1.5)),
        std::make_shared<ExpressionPower>(expressionVariable_x, std::make_shared<ExpressionConstant>(2.5)));
    auto fractionalObjective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    fractionalObjective->add(fractionalPowers);
    problem->add(fractionalObjective);
    problem->finalize();

    for(double x : { 4.0, 9.0 })
    {
        double expected = std::pow(x, 1.5) + std::pow(x, 2.5);

        if(std::abs(problem->objectiveFunction->calculateValue(VectorDouble { x, 0.0 }) - expected) > 1e-10)
        {
            std::cout << "FAILED: finalization changed the value of fractional powers at x = " << x << '\n';
            passed = false;
        }
    }

    return passed;
}

bool ModelTestObjective()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    problem->add(var_x);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    problem->add(var_y);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    std::cout << "Creating linear terms\n";
    SHOT::LinearTermPtr linearTerm1 = std::make_shared<SHOT::LinearTerm>(-1, var_x);
    SHOT::LinearTermPtr linearTerm2 = std::make_shared<SHOT::LinearTerm>(1.2, var_y);
    SHOT::LinearTerms linearTerms;
    linearTerms.add(linearTerm1);
    linearTerms.add(linearTerm2);
    std::cout << "Linear terms " << linearTerms << " created\n";

    std::cout << "Creating quadratic terms\n";
    SHOT::QuadraticTermPtr quadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    SHOT::QuadraticTermPtr quadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_x);
    SHOT::QuadraticTerms quadraticTerms;
    quadraticTerms.add(quadraticTerm1);
    quadraticTerms.add(quadraticTerm2);
    std::cout << "Quadratic terms " << quadraticTerms << " created\n";

    std::cout << "Creating nonlinear expression:\n";
    SHOT::NonlinearExpressions expressions;
    expressions.add(expressionVariable_x);
    expressions.add(expressionVariable_x);
    expressions.add(expressionVariable_y);
    SHOT::NonlinearExpressionPtr exprProduct = std::make_shared<SHOT::ExpressionProduct>(expressions);
    std::cout << "Nonlinear expression " << exprProduct << " created\n";

    SHOT::VectorDouble point;
    point.push_back(2.0);
    point.push_back(3.0);

    std::cout << "Creating objective function:\n";
    SHOT::NonlinearObjectiveFunctionPtr nonlinearObjective = std::make_shared<SHOT::NonlinearObjectiveFunction>(
        SHOT::E_ObjectiveFunctionDirection::Minimize, linearTerms, quadraticTerms, exprProduct, 10.0);

    std::cout << "Objective function " << nonlinearObjective << " created\n";
    double objectiveValue = nonlinearObjective->calculateValue(point);
    double realValue = nonlinearObjective->constant + linearTerm1->coefficient * point.at(0)
        + linearTerm2->coefficient * point.at(1) + quadraticTerm1->coefficient * point.at(0) * point.at(1)
        + +quadraticTerm2->coefficient * point.at(0) * point.at(0) + point.at(0) * point.at(0) * point.at(1);

    std::cout << "Calculating objective value: " << objectiveValue << " (should be equal to " << realValue << ").\n";

    if(objectiveValue != realValue)
        passed = false;

    return passed;
}

bool ModelTestConstraints()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    problem->add(var_x);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    problem->add(var_y);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    std::cout << "Creating linear terms\n";
    SHOT::LinearTermPtr linearTerm1 = std::make_shared<SHOT::LinearTerm>(-1, var_x);
    SHOT::LinearTermPtr linearTerm2 = std::make_shared<SHOT::LinearTerm>(1.2, var_y);
    SHOT::LinearTerms linearTerms;
    linearTerms.add(linearTerm1);
    linearTerms.add(linearTerm2);
    std::cout << "Linear terms " << linearTerms << " created\n";

    std::cout << "Creating quadratic terms\n";
    SHOT::QuadraticTermPtr quadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    SHOT::QuadraticTermPtr quadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_x);
    SHOT::QuadraticTerms quadraticTerms;
    quadraticTerms.add(quadraticTerm1);
    quadraticTerms.add(quadraticTerm2);
    std::cout << "Quadratic terms " << quadraticTerms << " created\n";

    std::cout << "Creating quadratic constraint:\n";
    SHOT::QuadraticConstraintPtr quadraticConstraint
        = std::make_shared<SHOT::QuadraticConstraint>("quadconstr", linearTerms, quadraticTerms, -10.0, 20.0);
    std::cout << "Quadratic constraint created\n";

    SHOT::VectorDouble point;
    point.push_back(2.0);
    point.push_back(3.0);

    auto constraintValue = quadraticConstraint->calculateNumericValue(point);
    double realValue = linearTerm1->coefficient * point.at(0) + linearTerm2->coefficient * point.at(1)
        + quadraticTerm1->coefficient * point.at(0) * point.at(1)
        + +quadraticTerm2->coefficient * point.at(0) * point.at(0);

    std::cout << "Calculating constraint value: " << constraintValue.functionValue << " (should be equal to "
              << realValue << ").\n";

    if(constraintValue.functionValue != realValue)
        passed = false;

    std::cout << "Creating nonlinear expression:\n";
    SHOT::NonlinearExpressions expressions;
    expressions.add(expressionVariable_x);
    expressions.add(expressionVariable_x);
    expressions.add(expressionVariable_y);
    SHOT::NonlinearExpressionPtr exprProduct = std::make_shared<SHOT::ExpressionProduct>(expressions);
    std::cout << "Nonlinear expression " << exprProduct << " created\n";

    std::cout << "Creating nonlinear constraint:\n";
    SHOT::NonlinearConstraintPtr nonlinearConstraint = std::make_shared<SHOT::NonlinearConstraint>(
        "nlconstr", linearTerms, quadraticTerms, exprProduct, -10.0, 20.0);
    std::cout << "Nonlinear constraint " << nonlinearConstraint << " created\n";

    constraintValue = nonlinearConstraint->calculateNumericValue(point);
    realValue = linearTerm1->coefficient * point.at(0) + linearTerm2->coefficient * point.at(1)
        + quadraticTerm1->coefficient * point.at(0) * point.at(1)
        + quadraticTerm2->coefficient * point.at(0) * point.at(0) + point.at(0) * point.at(0) * point.at(1);

    std::cout << "Calculating nonlinear constraint value " << constraintValue.functionValue << " (should be equal to "
              << realValue << ").\n";

    if(constraintValue.functionValue != realValue)
        passed = false;

    bool isFulfilled = nonlinearConstraint->isFulfilled(point);

    std::cout << "Is nonlinear constraint valid in point (x,y)=(" << point.at(0) << "," << point.at(1) << ")? ";
    std::cout << (nonlinearConstraint->isFulfilled(point) ? "yes" : "no");
    std::cout << ". Function value: " << nonlinearConstraint->calculateFunctionValue(point);
    std::cout << "\n";

    if(isFulfilled)
        passed = false;

    point.at(0) = 1.0;
    point.at(1) = 1.0;

    isFulfilled = nonlinearConstraint->isFulfilled(point);

    std::cout << "Is nonlinear constraint valid in point (x,y)=(" << point.at(0) << "," << point.at(1) << ")? ";
    std::cout << (nonlinearConstraint->isFulfilled(point) ? "yes" : "no");
    std::cout << ". Function value: " << nonlinearConstraint->calculateFunctionValue(point);
    std::cout << "\n";

    if(!isFulfilled)
        passed = false;

    return passed;
}

bool ModelTestCreateProblem()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    env->problem = problem;

    // Creating variables

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    auto var_z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Integer, 0.0, 2.0);
    SHOT::ExpressionVariablePtr expressionVariable_z = std::make_shared<SHOT::ExpressionVariable>(var_z);

    SHOT::Variables variables = { var_x, var_y, var_z };
    problem->add(variables);

    SHOT::NonlinearObjectiveFunctionPtr objectiveFunction
        = std::make_shared<SHOT::NonlinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    SHOT::LinearTermPtr objLinearTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    SHOT::LinearTermPtr objLinearTerm2 = std::make_shared<SHOT::LinearTerm>(1.0, var_y);

    SHOT::LinearTerms objLinearTerms;
    objLinearTerms.add(objLinearTerm1);
    objLinearTerms.add(objLinearTerm2);

    objectiveFunction->add(objLinearTerms);

    SHOT::QuadraticTermPtr objQuadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    SHOT::QuadraticTermPtr objQuadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_x);
    SHOT::QuadraticTerms objQuadraticTerms;
    objQuadraticTerms.add(objQuadraticTerm1);
    objQuadraticTerms.add(objQuadraticTerm2);
    objectiveFunction->add(objQuadraticTerms);

    SHOT::NonlinearExpressions objExpressions;
    objExpressions.add(expressionVariable_x);
    objExpressions.add(expressionVariable_y);
    SHOT::NonlinearExpressionPtr objExprSum = std::make_shared<SHOT::ExpressionSum>(objExpressions);
    objectiveFunction->add(objExprSum);
    problem->add(objectiveFunction);

    std::cout << "Objective function " << objectiveFunction << "created\n";

    SHOT::LinearTermPtr linearTerm1 = std::make_shared<SHOT::LinearTerm>(-1, var_x);
    SHOT::LinearTermPtr linearTerm2 = std::make_shared<SHOT::LinearTerm>(1.2, var_y);
    SHOT::LinearTerms linearTerms;
    linearTerms.add(linearTerm1);
    linearTerms.add(linearTerm2);
    SHOT::LinearConstraintPtr linearConstraint
        = std::make_shared<SHOT::LinearConstraint>("linconstr", linearTerms, -2.0, 4.0);
    problem->add(linearConstraint);

    std::cout << '\n';
    std::cout << "Linear constraint " << linearConstraint << " created\n";

    SHOT::QuadraticTermPtr quadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    SHOT::QuadraticTermPtr quadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_x);
    SHOT::QuadraticTerms quadraticTerms;
    quadraticTerms.add(quadraticTerm1);
    quadraticTerms.add(quadraticTerm2);
    SHOT::QuadraticConstraintPtr quadraticConstraint
        = std::make_shared<SHOT::QuadraticConstraint>("quadconstr", quadraticTerms, -10.0, 20.0);
    problem->add(quadraticConstraint);

    std::cout << '\n';
    std::cout << "Quadratic constraint " << quadraticConstraint << " created\n";

    // Create separate linear terms for the nonlinear constraint (don't share with linearConstraint)
    SHOT::LinearTermPtr nlLinearTerm1 = std::make_shared<SHOT::LinearTerm>(-1, var_x);
    SHOT::LinearTermPtr nlLinearTerm2 = std::make_shared<SHOT::LinearTerm>(1.2, var_y);
    SHOT::LinearTerms nlLinearTerms;
    nlLinearTerms.add(nlLinearTerm1);
    nlLinearTerms.add(nlLinearTerm2);

    SHOT::NonlinearExpressionPtr exprPlus
        = std::make_shared<SHOT::ExpressionSum>(expressionVariable_z, expressionVariable_x);
    SHOT::NonlinearExpressionPtr exprConstant = std::make_shared<SHOT::ExpressionConstant>(3);
    SHOT::NonlinearExpressionPtr exprPower
        = std::make_shared<SHOT::ExpressionPower>(expressionVariable_z, exprConstant);

    SHOT::NonlinearExpressions expressions;
    expressions.add(exprPower);
    expressions.add(exprPlus);

    SHOT::NonlinearExpressionPtr exprSum = std::make_shared<SHOT::ExpressionSum>(expressions);

    SHOT::NonlinearConstraintPtr nonlinearConstraint
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr", nlLinearTerms, exprSum, -10.0, 20.0);
    problem->add(nonlinearConstraint);

    std::cout << '\n';
    std::cout << "Nonlinear constraint " << nonlinearConstraint << " created\n";

    SHOT::NonlinearExpressionPtr exprConstant2 = std::make_shared<SHOT::ExpressionConstant>(40.0);
    SHOT::NonlinearExpressionPtr exprTimes
        = std::make_shared<SHOT::ExpressionProduct>(exprConstant2, expressionVariable_x);
    SHOT::NonlinearExpressionPtr exprPlus2 = std::make_shared<SHOT::ExpressionProduct>(exprTimes, expressionVariable_y);

    SHOT::NonlinearConstraintPtr nonlinearConstraint2
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr2", exprPlus2, -1000.0, 0);
    problem->add(nonlinearConstraint2);

    std::cout << '\n';
    std::cout << "Nonlinear constraint " << nonlinearConstraint2 << " created\n";

    std::cout << '\n';
    std::cout << "Finalizing problem:\n";
    problem->finalize();

    // After finalize(), constraints may have been replaced with different types
    // (e.g., NonlinearConstraint -> QuadraticConstraint if the expression was bilinear).
    // We need to get fresh references from the problem.
    auto finalLinearConstraint = std::dynamic_pointer_cast<SHOT::NumericConstraint>(problem->getConstraint(0));
    auto finalQuadraticConstraint = std::dynamic_pointer_cast<SHOT::NumericConstraint>(problem->getConstraint(1));
    auto finalNonlinearConstraint = std::dynamic_pointer_cast<SHOT::NumericConstraint>(problem->getConstraint(2));
    auto finalNonlinearConstraint2 = std::dynamic_pointer_cast<SHOT::NumericConstraint>(problem->getConstraint(3));

    std::cout << '\n';
    std::cout << "Problem created:\n\n";
    std::cout << problem << '\n';

    SHOT::VectorDouble point;
    point.push_back(2.0);
    point.push_back(3.0);
    point.push_back(1.0);
    std::cout << '\n';
    std::cout << "Considering point (" << point[0] << ',' << point[1] << ',' << point[2] << ')' << '\n';

    std::cout << "\nJacobian sparsity pattern:\n";
    auto jacobianSparsityPattern = problem->getConstraintsJacobianSparsityPattern();

    for(auto& E : *jacobianSparsityPattern)
    {
        for(auto& V : E.second)
            std::cout << "(" << E.first->getIndex() << "," << V->getIndex() << ")\n";
    }

    std::cout << '\n';
    std::cout << "Hessian of the Lagrangian sparsity pattern:\n";
    auto lagrangianSparsityPattern = problem->getConstraintsHessianSparsityPattern();

    for(auto& E : *lagrangianSparsityPattern)
    {
        std::cout << "(" << E.first->getIndex() << "," << E.second->getIndex() << ")\n";
    }

    std::cout << "\nCalculating gradient for function in linear constraint:\n";
    auto gradientLinear = finalLinearConstraint->calculateGradient(point, true);

    for(auto const& G : gradientLinear)
    {
        std::cout << G.first->name << ": " << G.second << '\n';
    }

    std::cout << "\nCalculating Hessian for function in linear constraint (there should be none):\n";
    auto hessianLinear = finalLinearConstraint->calculateHessian(point, true);

    if(hessianLinear.size() > 0)
    {
        std::cout << "The number of Hessian elements is: " << hessianLinear.size() << ".\n";

        for(auto const& H : hessianLinear)
        {
            std::cout << "(" + H.first.first->name << "," << H.first.second->name << "): " << H.second << '\n';
        }

        passed = false;
    }

    std::cout << "\nCalculating gradient for function in quadratic constraint:\n";
    auto gradientQuadratic = finalQuadraticConstraint->calculateGradient(point, true);

    for(auto const& G : gradientQuadratic)
    {
        std::cout << G.first->name << ": " << G.second << '\n';
    }

    std::cout << "\nCalculating hessian for function in quadratic constraint:\n";
    auto hessianQuadratic = finalQuadraticConstraint->calculateHessian(point, true);

    for(auto const& H : hessianQuadratic)
    {
        std::cout << "(" + H.first.first->name << "," << H.first.second->name << "): " << H.second << '\n';
    }

    std::cout << "\nCalculating gradient for function in first nonlinear constraint:\n";
    auto gradientNonlinear = finalNonlinearConstraint->calculateGradient(point, true);

    for(auto const& G : gradientNonlinear)
    {
        std::cout << G.first->name << ":  " << G.second << '\n';
    }

    std::cout << "\nCalculating hessian for function in first nonlinear constraint (there should be one element):\n";
    auto hessianNonlinear = finalNonlinearConstraint->calculateHessian(point, true);

    for(auto const& H : hessianNonlinear)
    {
        std::cout << "(" + H.first.first->name << "," << H.first.second->name << "): " << H.second << '\n';
    }

    std::cout << "\nCalculating gradient for function in second nonlinear constraint:\n";
    auto gradientNonlinear2 = finalNonlinearConstraint2->calculateGradient(point, true);

    for(auto const& G : gradientNonlinear2)
    {
        std::cout << G.first->name << ":  " << G.second << '\n';
    }

    std::cout << "\nCalculating hessian for function in second nonlinear constraint:\n";
    auto hessianNonlinear2 = finalNonlinearConstraint2->calculateHessian(point, true);

    for(auto const& H : hessianNonlinear2)
    {
        std::cout << "(" + H.first.first->name << "," << H.first.second->name << "): " << H.second << '\n';
    }

    SHOT::Interval X(1., 2.);
    SHOT::Interval Y(2., 3.);
    SHOT::Interval Z(3., 4.);

    SHOT::IntervalVector vector;
    vector.push_back(X);
    vector.push_back(Y);
    vector.push_back(Z);

    std::cout << "\nCalculating function interval value for interval vector\n";
    std::cout << "x = " << X << '\n';
    std::cout << "y = " << Y << '\n';
    std::cout << "z = " << Z << '\n';

    auto linearIntervalValue = finalLinearConstraint->calculateFunctionValue(vector);
    std::cout << "\nValue for linear constraint is: ";
    std::cout << linearIntervalValue << '\n';

    if(std::abs(linearIntervalValue.l() - 0.4) > (1.0e-12) || std::abs(linearIntervalValue.u() - 2.6) > (1.0e-12))
    {
        std::cout << "Interval is not correct.\n";
        passed = false;
    }

    auto quadraticIntervalValue = finalQuadraticConstraint->calculateFunctionValue(vector);
    std::cout << "\nValue for quadratic constraint is: ";
    std::cout << quadraticIntervalValue << '\n';

    if(std::abs(quadraticIntervalValue.l() - 4) > (1.0e-12) || std::abs(quadraticIntervalValue.u() - 14) > (1.0e-12))
    {
        std::cout << "Interval is not correct.\n";
        passed = false;
    }

    auto nonlinearIntervalValue = finalNonlinearConstraint->calculateFunctionValue(vector);
    std::cout << "\nValue for nonlinear constraint is: ";
    std::cout << nonlinearIntervalValue << '\n';

    // The x in z + x is moved to the linear part when finalizing, where it cancels -x, so the interval is that of
    // 1.2*y + z^3 + z
    if(std::abs(nonlinearIntervalValue.l() - 32.4) > (1.0e-12)
        || std::abs(nonlinearIntervalValue.u() - 71.6) > (1.0e-12))
    {
        std::cout << "Interval is not correct.\n";
        passed = false;
    }

    point.at(0) = 20.0;
    point.at(1) = 1.0;
    point.at(2) = 1.0;

    std::cout << '\n';
    std::cout << "Considering point (" << point[0] << ',' << point[1] << ',' << point[2] << ')' << '\n';

    std::cout << "\nTesting for an invalid point for all constraints:\n";
    auto mostDevConstraint = problem->getMostDeviatingNumericConstraint(point);
    if(!mostDevConstraint)
    {
        passed = false;
    }
    else
    {
        double error = mostDevConstraint.value().error;
        auto name = mostDevConstraint.value().constraint->name;
        std::cout << "The most deviating constraint is " << name << " with error " << error << "\n";

        if(error != 800.0)
            passed = false;
    }

    std::cout << '\n';

    point.at(0) = 0.0;
    point.at(1) = 1.0;

    std::cout << '\n';
    std::cout << "Considering point (" << point[0] << ',' << point[1] << ',' << point[2] << ')' << '\n';

    std::cout << "Testing to get all deviating constraint values in a valid point (there should be none)\n";

    auto deviatingConstraints = problem->getAllDeviatingNumericConstraints(point, 0.0);
    std::cout << "Number of invalid constraints in the point is " << deviatingConstraints.size() << '\n';

    if(deviatingConstraints.size() != 0)
    {
        passed = false;
    }

    std::cout << '\n';

    std::cout << "Testing to get the most deviating constraint value in a valid point (x,y) = (" << point.at(0) << ','
              << point.at(1) << "):\n";

    auto mostDevConstraint2 = problem->getMostDeviatingNumericConstraint(point);

    if(!mostDevConstraint2)
    {
        std::cout << "Constraint not found, everything ok\n";
    }
    else
    {
        std::cout << "Constraint found, something went wrong\n";
        passed = false;
    }

    return passed;
}

bool ModelTestCreateProblem2()
{
    // Nonlinear constraint with only one variable (out of a total of two)
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    env->problem = problem;

    // Creating variables
    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    SHOT::Variables variables = { var_x, var_y };
    problem->add(variables);

    SHOT::LinearObjectiveFunctionPtr objectiveFunction
        = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    SHOT::LinearTermPtr objLinearTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    SHOT::LinearTermPtr objLinearTerm2 = std::make_shared<SHOT::LinearTerm>(1.0, var_y);

    SHOT::LinearTerms objLinearTerms;
    objLinearTerms.add(objLinearTerm1);
    objLinearTerms.add(objLinearTerm2);

    objectiveFunction->add(objLinearTerms);
    problem->add(objectiveFunction);

    SHOT::NonlinearExpressionPtr exprConstant = std::make_shared<SHOT::ExpressionConstant>(3);
    SHOT::NonlinearExpressionPtr exprPower
        = std::make_shared<SHOT::ExpressionPower>(expressionVariable_y, exprConstant);

    SHOT::NonlinearConstraintPtr nonlinearConstraint
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr", exprPower, -10.0, 20.0);
    problem->add(nonlinearConstraint);

    std::cout << '\n';
    std::cout << "Finalizing problem:\n";
    problem->finalize();

    std::cout << '\n';
    std::cout << "Problem created:\n\n";
    std::cout << problem << '\n';

    SHOT::VectorDouble point;
    point.push_back(2.0);
    point.push_back(3.0);

    std::cout << '\n';
    std::cout << "Considering point (" << point[0] << ',' << point[1] << ')' << '\n';

    std::cout << '\n';
    std::cout << "Jacobian sparsity pattern:\n";
    auto jacobianSparsityPattern = problem->getConstraintsJacobianSparsityPattern();

    for(auto& E : *jacobianSparsityPattern)
    {
        for(auto& V : E.second)
            std::cout << "(" << E.first->getIndex() << "," << V->getIndex() << ")\n";
    }

    if(!(jacobianSparsityPattern->at(0).first->getIndex() == 0
           && jacobianSparsityPattern->at(0).second.at(0)->getIndex() == 1))
    {
        std::cout << "The sparsity pattern is wrong!\n";
        passed = false;
    }

    std::cout << '\n';
    std::cout << "Hessian of the Lagrangian sparsity pattern:\n";
    auto lagrangianSparsityPattern = problem->getConstraintsHessianSparsityPattern();

    for(auto& E : *lagrangianSparsityPattern)
    {
        std::cout << "(" << E.first->getIndex() << "," << E.second->getIndex() << ")\n";
    }

    if(!(lagrangianSparsityPattern->at(0).first->getIndex() == 1
           && lagrangianSparsityPattern->at(0).second->getIndex() == 1))
    {
        std::cout << "The sparsity pattern is wrong!\n";
        passed = false;
    }

    auto finalNonlinearConstraint = getConstraintAfterFinalize(problem, "nlconstr");

    std::cout << "\nCalculating gradient for function in first nonlinear constraint:\n";
    auto gradientNonlinear = finalNonlinearConstraint->calculateGradient(point, true);

    for(auto const& G : gradientNonlinear)
    {
        std::cout << G.first->name << ":  " << G.second << '\n';
    }

    std::cout << "\nCalculating Hessian for function in first nonlinear constraint:\n";
    auto hessianNonlinear = finalNonlinearConstraint->calculateHessian(point, true);

    for(auto const& H : hessianNonlinear)
    {
        std::cout << "(" + H.first.first->name << "," << H.first.second->name << "): " << H.second << '\n';
    }

    return passed;
}

bool ModelTestCreateProblem3()
{
    // Two nonlinear constraint with only one variable each
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    env->problem = problem;

    // Creating variables

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    SHOT::Variables variables = { var_x, var_y };
    problem->add(variables);

    SHOT::NonlinearObjectiveFunctionPtr objectiveFunction
        = std::make_shared<SHOT::NonlinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    SHOT::LinearTermPtr objLinearTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    SHOT::LinearTermPtr objLinearTerm2 = std::make_shared<SHOT::LinearTerm>(1.0, var_y);

    SHOT::LinearTerms objLinearTerms;
    objLinearTerms.add(objLinearTerm1);
    objLinearTerms.add(objLinearTerm2);

    SHOT::NonlinearExpressionPtr exprProd
        = std::make_shared<SHOT::ExpressionProduct>(expressionVariable_x, expressionVariable_y);

    objectiveFunction->add(objLinearTerms);
    objectiveFunction->add(exprProd);
    problem->add(objectiveFunction);

    SHOT::NonlinearExpressionPtr exprConstant = std::make_shared<SHOT::ExpressionConstant>(3);
    SHOT::NonlinearExpressionPtr exprPower
        = std::make_shared<SHOT::ExpressionPower>(expressionVariable_y, exprConstant);

    SHOT::NonlinearConstraintPtr nonlinearConstraint
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr", exprPower, -10.0, 20.0);
    problem->add(nonlinearConstraint);

    SHOT::NonlinearExpressionPtr exprConstant2 = std::make_shared<SHOT::ExpressionConstant>(4);
    SHOT::NonlinearExpressionPtr exprPower2
        = std::make_shared<SHOT::ExpressionPower>(expressionVariable_x, exprConstant2);

    SHOT::NonlinearConstraintPtr nonlinearConstraint2
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr2", exprPower2, -10.0, 20.0);
    problem->add(nonlinearConstraint2);

    std::cout << '\n';
    std::cout << "Finalizing problem:\n";
    problem->finalize();

    std::cout << '\n';
    std::cout << "Problem created:\n\n";
    std::cout << problem << '\n';

    SHOT::VectorDouble point;
    point.push_back(2.0);
    point.push_back(3.0);

    std::cout << '\n';
    std::cout << "Considering point (" << point[0] << ',' << point[1] << ')' << '\n';

    std::cout << '\n';
    std::cout << "Jacobian sparsity pattern:\n";
    auto jacobianSparsityPattern = problem->getConstraintsJacobianSparsityPattern();

    for(auto& E : *jacobianSparsityPattern)
    {
        for(auto& V : E.second)
            std::cout << "(" << E.first->getIndex() << "," << V->getIndex() << ")\n";
    }

    if(!(jacobianSparsityPattern->at(0).first->getIndex() == 0
           && jacobianSparsityPattern->at(0).second.at(0)->getIndex() == 1
           && jacobianSparsityPattern->at(1).first->getIndex() == 1
           && jacobianSparsityPattern->at(1).second.at(0)->getIndex() == 0))
    {
        std::cout << "The sparsity pattern is wrong!\n";
        passed = false;
    }

    std::cout << '\n';
    std::cout << "Hessian of the Lagrangian sparsity pattern (constraints only):\n";
    auto lagrangianSparsityPattern = problem->getConstraintsHessianSparsityPattern();

    for(auto& E : *lagrangianSparsityPattern)
    {
        std::cout << "(" << E.first->getIndex() << "," << E.second->getIndex() << ")\n";
    }

    if(!(lagrangianSparsityPattern->at(0).first->getIndex() == 0
           && lagrangianSparsityPattern->at(0).second->getIndex() == 0
           && lagrangianSparsityPattern->at(1).first->getIndex() == 1
           && lagrangianSparsityPattern->at(1).second->getIndex() == 1))
    {
        std::cout << "The sparsity pattern is wrong!\n";
        passed = false;
    }

    std::cout << '\n';
    std::cout << "Hessian of the Lagrangian sparsity pattern (with objective function):\n";
    lagrangianSparsityPattern = problem->getLagrangianHessianSparsityPattern();

    for(auto& E : *lagrangianSparsityPattern)
    {
        std::cout << "(" << E.first->getIndex() << "," << E.second->getIndex() << ")\n";
    }

    if(!(lagrangianSparsityPattern->at(0).first->getIndex() == 0
           && lagrangianSparsityPattern->at(0).second->getIndex() == 0
           && lagrangianSparsityPattern->at(1).first->getIndex() == 0
           && lagrangianSparsityPattern->at(1).second->getIndex() == 1
           && lagrangianSparsityPattern->at(2).first->getIndex() == 1
           && lagrangianSparsityPattern->at(2).second->getIndex() == 1))
    {
        std::cout << "The sparsity pattern is wrong!\n";
        passed = false;
    }

    auto finalNonlinearConstraint = getConstraintAfterFinalize(problem, "nlconstr");

    std::cout << "\nCalculating gradient for function in first nonlinear constraint:\n";
    auto gradientNonlinear = finalNonlinearConstraint->calculateGradient(point, true);

    for(auto const& G : gradientNonlinear)
    {
        std::cout << G.first->name << ":  " << G.second << '\n';
    }

    std::cout << "\nCalculating Hessian for function in first nonlinear constraint:\n";
    auto hessianNonlinear = finalNonlinearConstraint->calculateHessian(point, true);

    for(auto const& H : hessianNonlinear)
    {
        std::cout << "(" + H.first.first->name << "," << H.first.second->name << "): " << H.second << '\n';
    }

    auto finalNonlinearConstraint2 = getConstraintAfterFinalize(problem, "nlconstr2");

    std::cout << "\nCalculating gradient for function in second nonlinear constraint:\n";
    gradientNonlinear = finalNonlinearConstraint2->calculateGradient(point, true);

    for(auto const& G : gradientNonlinear)
    {
        std::cout << G.first->name << ":  " << G.second << '\n';
    }

    std::cout << "\nCalculating hessian for function in second nonlinear constraint:\n";
    hessianNonlinear = finalNonlinearConstraint2->calculateHessian(point, true);

    for(auto const& H : hessianNonlinear)
    {
        std::cout << "(" + H.first.first->name << "," << H.first.second->name << "): " << H.second << '\n';
    }

    return passed;
}

bool ModelTestConvexity()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    env->problem = problem;

    // Creating variables

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    SHOT::Variables variables = { var_x, var_y };
    problem->add(variables);

    auto objectiveFunction
        = std::make_shared<SHOT::QuadraticObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    SHOT::LinearTermPtr objLinearTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    SHOT::LinearTermPtr objLinearTerm2 = std::make_shared<SHOT::LinearTerm>(1.0, var_y);

    SHOT::LinearTerms objLinearTerms;
    objLinearTerms.add(objLinearTerm1);
    objLinearTerms.add(objLinearTerm2);

    objectiveFunction->add(objLinearTerms);

    SHOT::QuadraticTermPtr objQuadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    SHOT::QuadraticTermPtr objQuadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_x);
    SHOT::QuadraticTerms objQuadraticTerms;
    objQuadraticTerms.add(objQuadraticTerm1);
    objQuadraticTerms.add(objQuadraticTerm2);
    objectiveFunction->add(objQuadraticTerms);

    SHOT::QuadraticTermPtr quadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_x);
    SHOT::QuadraticTermPtr quadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_y);
    SHOT::QuadraticTermPtr quadraticTerm3 = std::make_shared<SHOT::QuadraticTerm>(1, var_y, var_y);
    SHOT::QuadraticTerms quadraticTerms;
    quadraticTerms.add(quadraticTerm1);
    quadraticTerms.add(quadraticTerm2);
    quadraticTerms.add(quadraticTerm3);

    SHOT::QuadraticConstraintPtr quadraticConstraint
        = std::make_shared<SHOT::QuadraticConstraint>("quadconstr", quadraticTerms, -10.0, 20.0);

    problem->add(objectiveFunction);

    problem->finalize();

    std::cout << "Objective function " << problem->objectiveFunction << " created.\n";

    auto convexity = objQuadraticTerms.getConvexity();

    switch(convexity)
    {
    case(E_Convexity::Convex):
        std::cout << "Objective is convex\n";
        break;

    case(E_Convexity::Concave):
        std::cout << "Objective is concave\n";
        break;
    case(E_Convexity::Linear):
        std::cout << "Objective is linear\n";
        break;
    case(E_Convexity::Nonconvex):
        std::cout << "Objective is nonconvex\n";
        break;
    case(E_Convexity::Unknown):
        std::cout << "Convexity status of objective unknown\n";
        break;
    case(E_Convexity::NotSet):
        std::cout << "Convexity status of objective not set\n";
        break;
    default:
        break;
    }

    std::cout << "\nConstraint " << quadraticConstraint << " created.\n";

    convexity = quadraticTerms.getConvexity();

    switch(convexity)
    {
    case(E_Convexity::Convex):
        std::cout << "Constraint is convex\n";
        break;

    case(E_Convexity::Concave):
        std::cout << "Constraint is concave\n";
        break;
    case(E_Convexity::Linear):
        std::cout << "Constraint is linear\n";
        break;
    case(E_Convexity::Nonconvex):
        std::cout << "Constraint is nonconvex\n";
        break;
    case(E_Convexity::Unknown):
        std::cout << "Constraint status of objective unknown\n";
        break;
    case(E_Convexity::NotSet):
        std::cout << "Constraint status of objective not set\n";
        break;
    default:
        break;
    }

    // Tangent convexity is unknown when a narrow interval contains a pole or its period cannot be resolved.
    for(auto bounds : { Interval(1.5, 1.6), Interval(-1.6, -1.5), Interval(1e9, 1e9 + 0.1) })
    {
        auto variable = std::make_shared<Variable>("t", E_VariableType::Real, bounds.l(), bounds.u());
        auto tangent = std::make_shared<ExpressionTan>(std::make_shared<ExpressionVariable>(variable));

        try
        {
            if(tangent->getConvexity() != E_Convexity::Unknown)
            {
                std::cout << "FAILED: incorrect tangent convexity on [" << bounds.l() << ", " << bounds.u() << "]\n";
                passed = false;
            }
        }
        catch(const IntervalError&)
        {
            std::cout << "FAILED: tangent convexity threw on [" << bounds.l() << ", " << bounds.u() << "]\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestCopy()
{
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    env->problem = problem;

    // Creating variables

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    auto var_z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Integer, 0.0, 2.0);
    SHOT::ExpressionVariablePtr expressionVariable_z = std::make_shared<SHOT::ExpressionVariable>(var_z);

    SHOT::Variables variables = { var_x, var_y, var_z };
    problem->add(variables);

    SHOT::NonlinearObjectiveFunctionPtr objectiveFunction
        = std::make_shared<SHOT::NonlinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    SHOT::LinearTermPtr objLinearTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    SHOT::LinearTermPtr objLinearTerm2 = std::make_shared<SHOT::LinearTerm>(1.0, var_y);

    SHOT::LinearTerms objLinearTerms;
    objLinearTerms.add(objLinearTerm1);
    objLinearTerms.add(objLinearTerm2);

    objectiveFunction->add(objLinearTerms);

    SHOT::QuadraticTermPtr objQuadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    SHOT::QuadraticTermPtr objQuadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_x);
    SHOT::QuadraticTerms objQuadraticTerms;
    objQuadraticTerms.add(objQuadraticTerm1);
    objQuadraticTerms.add(objQuadraticTerm2);
    objectiveFunction->add(objQuadraticTerms);

    SHOT::NonlinearExpressions objExpressions;
    objExpressions.add(expressionVariable_x);
    objExpressions.add(expressionVariable_y);
    SHOT::NonlinearExpressionPtr objExprSum = std::make_shared<SHOT::ExpressionSum>(objExpressions);
    objectiveFunction->add(objExprSum);
    problem->add(objectiveFunction);

    SHOT::LinearTermPtr linearTerm1 = std::make_shared<SHOT::LinearTerm>(-1, var_x);
    SHOT::LinearTermPtr linearTerm2 = std::make_shared<SHOT::LinearTerm>(1.2, var_y);
    SHOT::LinearTerms linearTerms;
    linearTerms.add(linearTerm1);
    linearTerms.add(linearTerm2);
    SHOT::LinearConstraintPtr linearConstraint
        = std::make_shared<SHOT::LinearConstraint>("linconstr", linearTerms, -2.0, 4.0);
    problem->add(linearConstraint);

    SHOT::QuadraticTermPtr quadraticTerm1 = std::make_shared<SHOT::QuadraticTerm>(1, var_x, var_y);
    SHOT::QuadraticTermPtr quadraticTerm2 = std::make_shared<SHOT::QuadraticTerm>(2, var_x, var_x);
    SHOT::QuadraticTerms quadraticTerms;
    quadraticTerms.add(quadraticTerm1);
    quadraticTerms.add(quadraticTerm2);
    SHOT::QuadraticConstraintPtr quadraticConstraint
        = std::make_shared<SHOT::QuadraticConstraint>("quadconstr", quadraticTerms, -10.0, 20.0);
    problem->add(quadraticConstraint);

    SHOT::NonlinearExpressionPtr exprPlus
        = std::make_shared<SHOT::ExpressionSum>(expressionVariable_z, expressionVariable_x);
    SHOT::NonlinearExpressionPtr exprConstant = std::make_shared<SHOT::ExpressionConstant>(3);
    SHOT::NonlinearExpressionPtr exprPower
        = std::make_shared<SHOT::ExpressionPower>(expressionVariable_z, exprConstant);

    SHOT::NonlinearExpressions expressions;
    expressions.add(exprPower);
    expressions.add(exprPlus);

    SHOT::NonlinearExpressionPtr exprSum = std::make_shared<SHOT::ExpressionSum>(expressions);

    SHOT::NonlinearConstraintPtr nonlinearConstraint
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr", linearTerms, exprSum, -10.0, 20.0);
    problem->add(nonlinearConstraint);

    SHOT::NonlinearExpressionPtr exprConstant2 = std::make_shared<SHOT::ExpressionConstant>(40.0);
    SHOT::NonlinearExpressionPtr exprTimes
        = std::make_shared<SHOT::ExpressionProduct>(exprConstant2, expressionVariable_x);
    SHOT::NonlinearExpressionPtr exprPlus2 = std::make_shared<SHOT::ExpressionProduct>(exprTimes, expressionVariable_y);

    SHOT::NonlinearConstraintPtr nonlinearConstraint2
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr2", exprPlus2, -1000.0, 0);
    problem->add(nonlinearConstraint2);

    problem->finalize();

    std::stringstream problemText;
    problemText << problem;

    std::cout << "Problem created:\n\n";
    std::cout << problemText.str() << '\n';

    auto problemCopy = problem->createCopy(solver->getEnvironment());

    std::stringstream problemCopyText;
    problemCopyText << problemCopy;

    std::cout << "Problem copy created:\n\n";
    std::cout << problemCopyText.str() << '\n';

    // The asterisks are removed before the texts are compared
    auto withoutAsterisks = [](std::string text)
    {
        text.erase(std::remove(text.begin(), text.end(), '*'), text.end());
        return text;
    };

    if(withoutAsterisks(problemCopyText.str()) != withoutAsterisks(problemText.str()))
    {
        std::cout << "The copy of the problem differs from the problem.\n";
        passed = false;
    }

    auto problemRelaxedCopy = problem->createCopy(solver->getEnvironment(), true);
    std::cout << "Relaxed problem copy created:\n\n";
    std::cout << problemRelaxedCopy << '\n';

    return passed;
}

bool ModelTestEx1223b()
{
    // Test the ex1223b problem from MINLPLib using the C++ API
    // This is a convex MINLP with 3 continuous and 4 binary variables.
    // Optimal solution: x1=0.2, x2=0.8, x3=1.907878, b4=1, b5=1, b6=0, b7=1
    // Optimal objective: 4.579582402436710

    bool passed = true;

    std::cout << "\n=== Testing ex1223b problem creation and solving ===\n\n";

    // Initializing the SHOT solver class
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Output.Debug.Enable", true);

    // Initializing a SHOT problem class
    auto problem = std::make_shared<Problem>(env);
    problem->name = "ex1223b";

    // Creating the variables
    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 10.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 10.0);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.0, 10.0);
    auto b4 = std::make_shared<Variable>("b4", E_VariableType::Binary);
    auto b5 = std::make_shared<Variable>("b5", E_VariableType::Binary);
    auto b6 = std::make_shared<Variable>("b6", E_VariableType::Binary);
    auto b7 = std::make_shared<Variable>("b7", E_VariableType::Binary);

    // Expression variables for nonlinear terms
    auto nl_x1 = std::make_shared<ExpressionVariable>(x1);
    auto nl_x2 = std::make_shared<ExpressionVariable>(x2);
    auto nl_x3 = std::make_shared<ExpressionVariable>(x3);
    auto nl_b4 = std::make_shared<ExpressionVariable>(b4);
    auto nl_b5 = std::make_shared<ExpressionVariable>(b5);
    auto nl_b6 = std::make_shared<ExpressionVariable>(b6);
    auto nl_b7 = std::make_shared<ExpressionVariable>(b7);

    // Adding the variables to the problem
    problem->add({ x1, x2, x3, b4, b5, b6, b7 });

    // Creating the objective function
    // minimize (b4-1)^2 + (b5-2)^2 + (b6-1)^2 - log(1+b7) + (x1-1)^2 + (x2-2)^2 + (x3-3)^2
    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    problem->add(objective);

    // (b4 - 1)^2
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-1), nl_b4)));
    // (b5 - 2)^2
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-2), nl_b5)));
    // (b6 - 1)^2
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-1), nl_b6)));
    // -log(1 + b7)
    objective->add(std::make_shared<ExpressionNegate>(std::make_shared<ExpressionLog>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(1), nl_b7))));
    // (x1 - 1)^2
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-1), nl_x1)));
    // (x2 - 2)^2
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-2), nl_x2)));
    // (x3 - 3)^2
    objective->add(std::make_shared<ExpressionSquare>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(-3), nl_x3)));

    // e1: x1 + x2 + x3 + b4 + b5 + b6 <= 5
    auto e1 = std::make_shared<LinearConstraint>("e1", SHOT_DBL_MIN, 5.0);
    e1->add(std::make_shared<LinearTerm>(1.0, x1));
    e1->add(std::make_shared<LinearTerm>(1.0, x2));
    e1->add(std::make_shared<LinearTerm>(1.0, x3));
    e1->add(std::make_shared<LinearTerm>(1.0, b4));
    e1->add(std::make_shared<LinearTerm>(1.0, b5));
    e1->add(std::make_shared<LinearTerm>(1.0, b6));
    problem->add(e1);

    // e2: b6^2 + x1^2 + x2^2 + x3^2 <= 5.5
    auto e2 = std::make_shared<QuadraticConstraint>("e2", SHOT_DBL_MIN, 5.5);
    e2->add(std::make_shared<QuadraticTerm>(1.0, b6, b6));
    e2->add(std::make_shared<QuadraticTerm>(1.0, x1, x1));
    e2->add(std::make_shared<QuadraticTerm>(1.0, x2, x2));
    e2->add(std::make_shared<QuadraticTerm>(1.0, x3, x3));
    problem->add(e2);

    // e3: x1 + b4 <= 1.2
    auto e3 = std::make_shared<LinearConstraint>("e3", SHOT_DBL_MIN, 1.2);
    e3->add(std::make_shared<LinearTerm>(1.0, x1));
    e3->add(std::make_shared<LinearTerm>(1.0, b4));
    problem->add(e3);

    // e4: x2 + b5 <= 1.8
    auto e4 = std::make_shared<LinearConstraint>("e4", SHOT_DBL_MIN, 1.8);
    e4->add(std::make_shared<LinearTerm>(1.0, x2));
    e4->add(std::make_shared<LinearTerm>(1.0, b5));
    problem->add(e4);

    // e5: x3 + b6 <= 2.5
    auto e5 = std::make_shared<LinearConstraint>("e5", SHOT_DBL_MIN, 2.5);
    e5->add(std::make_shared<LinearTerm>(1.0, x3));
    e5->add(std::make_shared<LinearTerm>(1.0, b6));
    problem->add(e5);

    // e6: x1 + b7 <= 1.2
    auto e6 = std::make_shared<LinearConstraint>("e6", SHOT_DBL_MIN, 1.2);
    e6->add(std::make_shared<LinearTerm>(1.0, x1));
    e6->add(std::make_shared<LinearTerm>(1.0, b7));
    problem->add(e6);

    // e7: b5^2 + x2^2 <= 1.64
    auto e7 = std::make_shared<QuadraticConstraint>("e7", SHOT_DBL_MIN, 1.64);
    e7->add(std::make_shared<QuadraticTerm>(1.0, b5, b5));
    e7->add(std::make_shared<QuadraticTerm>(1.0, x2, x2));
    problem->add(e7);

    // e8: b6^2 + x3^2 <= 4.25
    auto e8 = std::make_shared<QuadraticConstraint>("e8", SHOT_DBL_MIN, 4.25);
    e8->add(std::make_shared<QuadraticTerm>(1.0, b6, b6));
    e8->add(std::make_shared<QuadraticTerm>(1.0, x3, x3));
    problem->add(e8);

    // e9: b5^2 + x3^2 <= 4.64
    auto e9 = std::make_shared<QuadraticConstraint>("e9", SHOT_DBL_MIN, 4.64);
    e9->add(std::make_shared<QuadraticTerm>(1.0, b5, b5));
    e9->add(std::make_shared<QuadraticTerm>(1.0, x3, x3));
    problem->add(e9);

    // Finalize the problem object (this now includes simplifyNonlinearExpressions and updateProperties)
    problem->finalize();

    std::cout << "Problem created:\n\n";
    std::cout << problem << '\n';

    // Set problem and solve
    solver->setProblem(problem);

    std::cout << "\nSolving...\n";

    if(!solver->solveProblem())
    {
        std::cout << "Failed to solve problem!\n";
        passed = false;
    }
    else
    {
        auto solutions = env->results->primalSolutions;

        if(solutions.size() == 0)
        {
            std::cout << "No solution found!\n";
            passed = false;
        }
        else
        {
            double objValue = solutions[0].objValue;
            double expectedObj = 4.579582;

            std::cout << "\nSolution found:\n";
            std::cout << "  Objective value: " << objValue << "\n";
            std::cout << "  Expected value:  " << expectedObj << "\n";

            if(solutions[0].point.size() >= 7)
            {
                std::cout << "  x1 = " << solutions[0].point[0] << "\n";
                std::cout << "  x2 = " << solutions[0].point[1] << "\n";
                std::cout << "  x3 = " << solutions[0].point[2] << "\n";
                std::cout << "  b4 = " << solutions[0].point[3] << "\n";
                std::cout << "  b5 = " << solutions[0].point[4] << "\n";
                std::cout << "  b6 = " << solutions[0].point[5] << "\n";
                std::cout << "  b7 = " << solutions[0].point[6] << "\n";
            }

            if(std::abs(objValue - expectedObj) < 0.01)
            {
                std::cout << "\n*** TEST PASSED: Objective matches expected value! ***\n";
            }
            else
            {
                std::cout << "\n*** TEST FAILED: Objective differs from expected! ***\n";
                std::cout << "  Difference: " << std::abs(objValue - expectedObj) << "\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestMeanvarxscWithSolver(ES_MIPSolver mipSolver)
{
    bool passed = true;

    std::string solverName;
    switch(mipSolver)
    {
    case ES_MIPSolver::Cbc:
        solverName = "CBC";
        break;
    case ES_MIPSolver::Highs:
        solverName = "HiGHS";
        break;
    case ES_MIPSolver::Cplex:
        solverName = "CPLEX";
        break;
    case ES_MIPSolver::Gurobi:
        solverName = "Gurobi";
        break;
    default:
        solverName = "unknown";
        break;
    }

    std::cout << "\n=== Testing meanvarxsc problem with " << solverName << " ===\n\n";

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));

    auto problem = std::make_shared<Problem>(env);
    problem->name = "meanvarxsc";

    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto x4 = std::make_shared<Variable>("x4", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto x5 = std::make_shared<Variable>("x5", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto x6 = std::make_shared<Variable>("x6", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto x7 = std::make_shared<Variable>("x7", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto x8 = std::make_shared<Variable>("x8", E_VariableType::Real, 0.0, SHOT_DBL_MAX);

    auto sc9 = std::make_shared<Variable>("sc9", E_VariableType::Semicontinuous, 0.0, 0.11, 0.03);
    auto sc10 = std::make_shared<Variable>("sc10", E_VariableType::Semicontinuous, 0.0, 0.10, 0.04);
    auto sc11 = std::make_shared<Variable>("sc11", E_VariableType::Semicontinuous, 0.0, 0.07, 0.04);
    auto sc12 = std::make_shared<Variable>("sc12", E_VariableType::Semicontinuous, 0.0, 0.11, 0.03);
    auto sc13 = std::make_shared<Variable>("sc13", E_VariableType::Semicontinuous, 0.0, 0.20, 0.03);
    auto sc14 = std::make_shared<Variable>("sc14", E_VariableType::Semicontinuous, 0.0, 0.10, 0.03);
    auto sc15 = std::make_shared<Variable>("sc15", E_VariableType::Semicontinuous, 0.0, 0.10, 0.03);
    auto sc16 = std::make_shared<Variable>("sc16", E_VariableType::Semicontinuous, 0.0, 0.20, 0.02);
    auto sc17 = std::make_shared<Variable>("sc17", E_VariableType::Semicontinuous, 0.0, 0.15, 0.02);
    auto sc18 = std::make_shared<Variable>("sc18", E_VariableType::Real, 0.0, 0.0);
    auto sc19 = std::make_shared<Variable>("sc19", E_VariableType::Real, 0.0, 0.0);
    auto sc20 = std::make_shared<Variable>("sc20", E_VariableType::Semicontinuous, 0.0, 0.10, 0.04);
    auto sc21 = std::make_shared<Variable>("sc21", E_VariableType::Semicontinuous, 0.0, 0.15, 0.04);
    auto sc22 = std::make_shared<Variable>("sc22", E_VariableType::Semicontinuous, 0.0, 0.20, 0.04);

    auto b23 = std::make_shared<Variable>("b23", E_VariableType::Binary);
    auto b24 = std::make_shared<Variable>("b24", E_VariableType::Binary);
    auto b25 = std::make_shared<Variable>("b25", E_VariableType::Binary);
    auto b26 = std::make_shared<Variable>("b26", E_VariableType::Binary);
    auto b27 = std::make_shared<Variable>("b27", E_VariableType::Binary);
    auto b28 = std::make_shared<Variable>("b28", E_VariableType::Binary);
    auto b29 = std::make_shared<Variable>("b29", E_VariableType::Binary);
    auto b30 = std::make_shared<Variable>("b30", E_VariableType::Binary);
    auto b31 = std::make_shared<Variable>("b31", E_VariableType::Binary);
    auto b32 = std::make_shared<Variable>("b32", E_VariableType::Binary);
    auto b33 = std::make_shared<Variable>("b33", E_VariableType::Binary);
    auto b34 = std::make_shared<Variable>("b34", E_VariableType::Binary);
    auto b35 = std::make_shared<Variable>("b35", E_VariableType::Binary);
    auto b36 = std::make_shared<Variable>("b36", E_VariableType::Binary);

    problem->add({ x2, x3, x4, x5, x6, x7, x8, sc9, sc10, sc11, sc12, sc13, sc14, sc15, sc16, sc17, sc18, sc19, sc20,
        sc21, sc22, b23, b24, b25, b26, b27, b28, b29, b30, b31, b32, b33, b34, b35, b36 });

    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<QuadraticTerm>(42.18, x2, x2));
    objective->add(std::make_shared<QuadraticTerm>(40.36, x2, x3));
    objective->add(std::make_shared<QuadraticTerm>(21.76, x2, x4));
    objective->add(std::make_shared<QuadraticTerm>(10.6, x2, x5));
    objective->add(std::make_shared<QuadraticTerm>(24.64, x2, x6));
    objective->add(std::make_shared<QuadraticTerm>(47.68, x2, x7));
    objective->add(std::make_shared<QuadraticTerm>(34.82, x2, x8));
    objective->add(std::make_shared<QuadraticTerm>(70.89, x3, x3));
    objective->add(std::make_shared<QuadraticTerm>(43.16, x3, x4));
    objective->add(std::make_shared<QuadraticTerm>(30.82, x3, x5));
    objective->add(std::make_shared<QuadraticTerm>(46.48, x3, x6));
    objective->add(std::make_shared<QuadraticTerm>(47.6, x3, x7));
    objective->add(std::make_shared<QuadraticTerm>(25.24, x3, x8));
    objective->add(std::make_shared<QuadraticTerm>(25.51, x4, x4));
    objective->add(std::make_shared<QuadraticTerm>(19.2, x4, x5));
    objective->add(std::make_shared<QuadraticTerm>(45.26, x4, x6));
    objective->add(std::make_shared<QuadraticTerm>(26.44, x4, x7));
    objective->add(std::make_shared<QuadraticTerm>(9.4, x4, x8));
    objective->add(std::make_shared<QuadraticTerm>(22.33, x5, x5));
    objective->add(std::make_shared<QuadraticTerm>(20.64, x5, x6));
    objective->add(std::make_shared<QuadraticTerm>(20.92, x5, x7));
    objective->add(std::make_shared<QuadraticTerm>(2.0, x5, x8));
    objective->add(std::make_shared<QuadraticTerm>(30.01, x6, x6));
    objective->add(std::make_shared<QuadraticTerm>(32.72, x6, x7));
    objective->add(std::make_shared<QuadraticTerm>(14.4, x6, x8));
    objective->add(std::make_shared<QuadraticTerm>(42.23, x7, x7));
    objective->add(std::make_shared<QuadraticTerm>(19.8, x7, x8));
    objective->add(std::make_shared<QuadraticTerm>(16.42, x8, x8));
    objective->add(std::make_shared<LinearTerm>(-0.06435, x2));
    objective->add(std::make_shared<LinearTerm>(-0.0548, x3));
    objective->add(std::make_shared<LinearTerm>(-0.02505, x4));
    objective->add(std::make_shared<LinearTerm>(-0.0762, x5));
    objective->add(std::make_shared<LinearTerm>(-0.03815, x6));
    objective->add(std::make_shared<LinearTerm>(-0.0927, x7));
    objective->add(std::make_shared<LinearTerm>(-0.031, x8));
    problem->add(objective);

    auto ce1 = std::make_shared<LinearConstraint>("e1", 1.0, 1.0);
    for(auto& v : { x2, x3, x4, x5, x6, x7, x8 })
        ce1->add(std::make_shared<LinearTerm>(1.0, v));
    problem->add(ce1);

    auto makeBalance
        = [&](int /*idx*/, const std::string& name, VariablePtr xi, VariablePtr scs, VariablePtr scb, double rhs)
    {
        auto c = std::make_shared<LinearConstraint>(name, rhs, rhs);
        c->add(std::make_shared<LinearTerm>(1.0, xi));
        c->add(std::make_shared<LinearTerm>(-1.0, scs));
        c->add(std::make_shared<LinearTerm>(1.0, scb));
        problem->add(c);
    };
    makeBalance(1, "e2", x2, sc9, sc16, 0.2);
    makeBalance(2, "e3", x3, sc10, sc17, 0.2);
    makeBalance(3, "e4", x4, sc11, sc18, 0.0);
    makeBalance(4, "e5", x5, sc12, sc19, 0.0);
    makeBalance(5, "e6", x6, sc13, sc20, 0.2);
    makeBalance(6, "e7", x7, sc14, sc21, 0.2);
    makeBalance(7, "e8", x8, sc15, sc22, 0.2);

    auto ce9 = std::make_shared<LinearConstraint>("e9", SHOT_DBL_MIN, 0.3);
    for(auto& v : { sc9, sc10, sc11, sc12, sc13, sc14, sc15 })
        ce9->add(std::make_shared<LinearTerm>(1.0, v));
    problem->add(ce9);

    struct BM
    {
        int idx;
        std::string name;
        VariablePtr scv;
        VariablePtr bv;
        double coeff;
    };
    std::vector<BM> bmData = {
        { 9, "e10", sc9, b23, 0.11 },
        { 10, "e11", sc10, b24, 0.10 },
        { 11, "e12", sc11, b25, 0.07 },
        { 12, "e13", sc12, b26, 0.11 },
        { 13, "e14", sc13, b27, 0.20 },
        { 14, "e15", sc14, b28, 0.10 },
        { 15, "e16", sc15, b29, 0.10 },
        { 16, "e17", sc16, b30, 0.20 },
        { 17, "e18", sc17, b31, 0.15 },
        { 18, "e19", sc18, nullptr, 0.0 },
        { 19, "e20", sc19, nullptr, 0.0 },
        { 20, "e21", sc20, b34, 0.10 },
        { 21, "e22", sc21, b35, 0.15 },
        { 22, "e23", sc22, b36, 0.20 },
    };
    for(auto& b : bmData)
    {
        auto c = std::make_shared<LinearConstraint>(b.name, SHOT_DBL_MIN, 0.0);
        c->add(std::make_shared<LinearTerm>(1.0, b.scv));
        if(b.bv)
            c->add(std::make_shared<LinearTerm>(-b.coeff, b.bv));
        problem->add(c);
    }

    struct BP
    {
        int idx;
        std::string name;
        VariablePtr b1;
        VariablePtr b2;
    };
    std::vector<BP> bpData = {
        { 23, "e24", b23, b30 },
        { 24, "e25", b24, b31 },
        { 25, "e26", b25, b32 },
        { 26, "e27", b26, b33 },
        { 27, "e28", b27, b34 },
        { 28, "e29", b28, b35 },
        { 29, "e30", b29, b36 },
    };
    for(auto& p : bpData)
    {
        auto c = std::make_shared<LinearConstraint>(p.name, SHOT_DBL_MIN, 1.0);
        c->add(std::make_shared<LinearTerm>(1.0, p.b1));
        c->add(std::make_shared<LinearTerm>(1.0, p.b2));
        problem->add(c);
    }

    problem->finalize();
    solver->setProblem(problem);

    std::cout << "\nSolving...\n";

    if(!solver->solveProblem())
    {
        std::cout << "Failed to solve problem!\n";
        passed = false;
    }
    else
    {
        auto solutions = env->results->primalSolutions;
        if(solutions.empty())
        {
            std::cout << "No solution found!\n";
            passed = false;
        }
        else
        {
            double objValue = solutions[0].objValue;
            double expectedObj = 14.36923211;
            std::cout << "\nSolution found:\n";
            std::cout << "  Objective value: " << objValue << "\n";
            std::cout << "  Expected value:  " << expectedObj << "\n";
            if(std::abs(objValue - expectedObj) < 0.01)
                std::cout << "\n*** TEST PASSED: Objective matches expected value! ***\n";
            else
            {
                std::cout << "\n*** TEST FAILED: Objective differs from expected! ***\n";
                std::cout << "  Difference: " << std::abs(objValue - expectedObj) << "\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestSemiContinuous()
{
    bool passed = true;
#ifdef HAS_CBC
    passed = ModelTestMeanvarxscWithSolver(ES_MIPSolver::Cbc) && passed;
#endif
    // TODO: HiGHS semi-continuous support needs further investigation
#ifdef HAS_HIGHS
    passed = ModelTestMeanvarxscWithSolver(ES_MIPSolver::Highs) && passed;
#endif
#ifdef HAS_CPLEX
    passed = ModelTestMeanvarxscWithSolver(ES_MIPSolver::Cplex) && passed;
#endif
#ifdef HAS_GUROBI
    passed = ModelTestMeanvarxscWithSolver(ES_MIPSolver::Gurobi) && passed;
#endif
    return passed;
}

bool ModelTestSOS1WithSolver(ES_MIPSolver mipSolver)
{
    bool passed = true;

    std::string solverName;
    switch(mipSolver)
    {
    case ES_MIPSolver::Cbc:
        solverName = "CBC";
        break;
    case ES_MIPSolver::Highs:
        solverName = "HiGHS";
        break;
    case ES_MIPSolver::Cplex:
        solverName = "CPLEX";
        break;
    case ES_MIPSolver::Gurobi:
        solverName = "Gurobi";
        break;
    default:
        solverName = "unknown";
        break;
    }

    std::cout << "\n=== Testing SOS1 (sos1a) with " << solverName << " ===\n\n";

    // Simple capacitated transportation problem:
    // maximize  0.9*x1 + 1.0*x2 + 1.1*x3
    // s.t.      x1 + x2 + x3 <= 1
    //           x1 in [0, 0.8], x2 in [0, 0.6], x3 in [0, 0.6]
    //           SOS1: {x1, x2, x3}
    // Optimal:  x1 = 0.8, obj = 0.72

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));

    auto problem = std::make_shared<Problem>(env);
    problem->name = "sos1a";

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 0.8);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 0.6);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.0, 0.6);
    problem->add({ x1, x2, x3 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
    objective->add(std::make_shared<LinearTerm>(0.9, x1));
    objective->add(std::make_shared<LinearTerm>(1.0, x2));
    objective->add(std::make_shared<LinearTerm>(1.1, x3));
    problem->add(objective);

    auto c1 = std::make_shared<LinearConstraint>("xsum", SHOT_DBL_MIN, 1.0);
    c1->add(std::make_shared<LinearTerm>(1.0, x1));
    c1->add(std::make_shared<LinearTerm>(1.0, x2));
    c1->add(std::make_shared<LinearTerm>(1.0, x3));
    problem->add(c1);

    auto sos1
        = std::make_shared<SpecialOrderedSet>(E_SOSType::One, Variables { x1, x2, x3 }, VectorDouble { 1.0, 2.0, 3.0 });
    problem->add(sos1);

    problem->finalize();

    // A MIP solver without special ordered sets, i.e., HiGHS, gets the SOS1 set as binaries
    if(!solver->setProblem(problem))
    {
        std::cout << "Failed to set problem!\n";
        return false;
    }

    std::cout << "\nSolving...\n";

    if(!solver->solveProblem())
    {
        std::cout << "Failed to solve problem!\n";
        passed = false;
    }
    else
    {
        auto solutions = env->results->primalSolutions;
        if(solutions.empty())
        {
            std::cout << "No solution found!\n";
            passed = false;
        }
        else
        {
            double objValue = solutions[0].objValue;
            double expectedObj = 0.72;
            std::cout << "\nSolution found:\n";
            std::cout << "  Objective value: " << objValue << "\n";
            std::cout << "  Expected value:  " << expectedObj << "\n";
            if(std::abs(objValue - expectedObj) < 0.01)
                std::cout << "\n*** TEST PASSED: Objective matches expected value! ***\n";
            else
            {
                std::cout << "\n*** TEST FAILED: Objective differs from expected! ***\n";
                std::cout << "  Difference: " << std::abs(objValue - expectedObj) << "\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestSOS1()
{
    bool passed = true;
#ifdef HAS_CBC
    passed = ModelTestSOS1WithSolver(ES_MIPSolver::Cbc) && passed;
#endif
#ifdef HAS_HIGHS
    passed = ModelTestSOS1WithSolver(ES_MIPSolver::Highs) && passed;
#endif
#ifdef HAS_CPLEX
    passed = ModelTestSOS1WithSolver(ES_MIPSolver::Cplex) && passed;
#endif
#ifdef HAS_GUROBI
    passed = ModelTestSOS1WithSolver(ES_MIPSolver::Gurobi) && passed;
#endif
    return passed;
}

bool ModelTestSOS2WithSolver(ES_MIPSolver mipSolver)
{
    bool passed = true;

    std::string solverName;
    switch(mipSolver)
    {
    case ES_MIPSolver::Cbc:
        solverName = "CBC";
        break;
    case ES_MIPSolver::Highs:
        solverName = "HiGHS";
        break;
    case ES_MIPSolver::Cplex:
        solverName = "CPLEX";
        break;
    case ES_MIPSolver::Gurobi:
        solverName = "Gurobi";
        break;
    default:
        solverName = "unknown";
        break;
    }

    std::cout << "\n=== Testing SOS2 (sos2a) with " << solverName << " ===\n\n";

    // Linear interpolation problem:
    // minimize  fplus + fminus
    // s.t.      w1 + w2 + w3 = 1
    //           fplus  >= (w1 + 2*w2 + 3*w3) - 1.3   (fplus  >= fx - Fbar)
    //           fminus >= 1.3 - (w1 + 2*w2 + 3*w3)   (fminus >= Fbar - fx)
    //           w1, w2, w3 >= 0
    //           fplus, fminus >= 0
    //           SOS2: {w1, w2, w3}
    // Optimal:  w1 = 0.7, w2 = 0.3, fx = 1.3, obj = 0.0

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));

    auto problem = std::make_shared<Problem>(env);
    problem->name = "sos2a";

    auto w1 = std::make_shared<Variable>("w1", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto w2 = std::make_shared<Variable>("w2", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto w3 = std::make_shared<Variable>("w3", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto fplus = std::make_shared<Variable>("fplus", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto fminus = std::make_shared<Variable>("fminus", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    problem->add({ w1, w2, w3, fplus, fminus });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, fplus));
    objective->add(std::make_shared<LinearTerm>(1.0, fminus));
    problem->add(objective);

    // w1 + w2 + w3 = 1
    auto cwsum = std::make_shared<LinearConstraint>("wsum", 1.0, 1.0);
    cwsum->add(std::make_shared<LinearTerm>(1.0, w1));
    cwsum->add(std::make_shared<LinearTerm>(1.0, w2));
    cwsum->add(std::make_shared<LinearTerm>(1.0, w3));
    problem->add(cwsum);

    // fplus - w1 - 2*w2 - 3*w3 >= -1.3  (fplus >= fx - 1.3)
    auto cgapplus = std::make_shared<LinearConstraint>("gapplus", -1.3, SHOT_DBL_MAX);
    cgapplus->add(std::make_shared<LinearTerm>(1.0, fplus));
    cgapplus->add(std::make_shared<LinearTerm>(-1.0, w1));
    cgapplus->add(std::make_shared<LinearTerm>(-2.0, w2));
    cgapplus->add(std::make_shared<LinearTerm>(-3.0, w3));
    problem->add(cgapplus);

    // fminus + w1 + 2*w2 + 3*w3 >= 1.3  (fminus >= 1.3 - fx)
    auto cgapminus = std::make_shared<LinearConstraint>("gapminus", 1.3, SHOT_DBL_MAX);
    cgapminus->add(std::make_shared<LinearTerm>(1.0, fminus));
    cgapminus->add(std::make_shared<LinearTerm>(1.0, w1));
    cgapminus->add(std::make_shared<LinearTerm>(2.0, w2));
    cgapminus->add(std::make_shared<LinearTerm>(3.0, w3));
    problem->add(cgapminus);

    auto sos2
        = std::make_shared<SpecialOrderedSet>(E_SOSType::Two, Variables { w1, w2, w3 }, VectorDouble { 1.0, 2.0, 3.0 });
    problem->add(sos2);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        // The HiGHS interface does not support special ordered sets, so the problem cannot be set
        if(mipSolver == ES_MIPSolver::Highs)
        {
            std::cout << "HiGHS does not support SOS, skipping.\n";

            // Solving a problem that could not be set must fail instead of crashing
            if(solver->solveProblem())
            {
                std::cout << "Solving a problem that was not set successfully did not fail!\n";
                passed = false;
            }

            return passed;
        }

        std::cout << "Failed to set problem!\n";
        return false;
    }

    std::cout << "\nSolving...\n";

    if(!solver->solveProblem())
    {
        std::cout << "Failed to solve problem!\n";
        passed = false;
    }
    else
    {
        auto solutions = env->results->primalSolutions;
        if(solutions.empty())
        {
            std::cout << "No solution found!\n";
            passed = false;
        }
        else
        {
            double objValue = solutions[0].objValue;
            double expectedObj = 0.0;
            std::cout << "\nSolution found:\n";
            std::cout << "  Objective value: " << objValue << "\n";
            std::cout << "  Expected value:  " << expectedObj << "\n";
            if(std::abs(objValue - expectedObj) < 0.01)
                std::cout << "\n*** TEST PASSED: Objective matches expected value! ***\n";
            else
            {
                std::cout << "\n*** TEST FAILED: Objective differs from expected! ***\n";
                std::cout << "  Difference: " << std::abs(objValue - expectedObj) << "\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestSOS2()
{
    bool passed = true;
#ifdef HAS_CBC
    passed = ModelTestSOS2WithSolver(ES_MIPSolver::Cbc) && passed;
#endif
#ifdef HAS_HIGHS
    passed = ModelTestSOS2WithSolver(ES_MIPSolver::Highs) && passed;
#endif
#ifdef HAS_CPLEX
    passed = ModelTestSOS2WithSolver(ES_MIPSolver::Cplex) && passed;
#endif
#ifdef HAS_GUROBI
    passed = ModelTestSOS2WithSolver(ES_MIPSolver::Gurobi) && passed;
#endif
    return passed;
}

bool ModelTestGradientsAndHessians()
{
    // Test gradient and Hessian calculations for various expression types
    // This verifies that CppAD is working correctly for nonlinear expressions

    bool passed = true;
    const double tolerance = 1e-8;

    std::cout << "\n=== Testing Gradient and Hessian Calculations ===\n\n";

    // Initializing the SHOT solver class
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

    // ========== Test 1: Exponential exp(x) ==========
    {
        std::cout << "Test 1: Gradient and Hessian of exp(x)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "exp_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto expr_exp = std::make_shared<ExpressionExp>(nl_x);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(expr_exp);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 1.0 };
        double expected_gradient = std::exp(1.0); // d/dx exp(x) = exp(x) = e
        double expected_hessian = std::exp(1.0); // d^2/dx^2 exp(x) = exp(x) = e

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At x=1: gradient = " << gradient[x] << " (expected: " << expected_gradient << ")\n";

        if(std::abs(gradient[x] - expected_gradient) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        auto key_xx = std::make_pair(x, x);
        if(hessian.find(key_xx) != hessian.end())
        {
            std::cout << "  At x=1: hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hessian << ")\n";
            if(std::abs(hessian[key_xx] - expected_hessian) > tolerance)
            {
                std::cout << "  FAILED: Hessian mismatch!\n";
                passed = false;
            }
        }
        else
        {
            std::cout << "  FAILED: Hessian entry not found!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 2: Logarithm log(x) ==========
    {
        std::cout << "\nTest 2: Gradient and Hessian of log(x)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "log_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        problem->add(x);

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto expr_log = std::make_shared<ExpressionLog>(nl_x);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(expr_log);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 2.0 };
        double expected_gradient = 1.0 / 2.0; // d/dx log(x) = 1/x = 0.5
        double expected_hessian = -1.0 / 4.0; // d^2/dx^2 log(x) = -1/x^2 = -0.25

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At x=2: gradient = " << gradient[x] << " (expected: " << expected_gradient << ")\n";

        if(std::abs(gradient[x] - expected_gradient) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        auto key_xx = std::make_pair(x, x);
        if(hessian.find(key_xx) != hessian.end())
        {
            std::cout << "  At x=2: hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hessian << ")\n";
            if(std::abs(hessian[key_xx] - expected_hessian) > tolerance)
            {
                std::cout << "  FAILED: Hessian mismatch!\n";
                passed = false;
            }
        }
        else
        {
            std::cout << "  FAILED: Hessian entry not found!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 3: Sine and Cosine sin(x) + cos(y) ==========
    {
        std::cout << "\nTest 3: Gradient and Hessian of sin(x) + cos(y)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "sincos_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);
        problem->add(y);

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto nl_y = std::make_shared<ExpressionVariable>(y);
        auto expr_sin = std::make_shared<ExpressionSin>(nl_x);
        auto expr_cos = std::make_shared<ExpressionCos>(nl_y);
        auto expr_sum = std::make_shared<ExpressionSum>(expr_sin, expr_cos);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(expr_sum);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 0.0, 0.0 };
        double expected_grad_x = std::cos(0.0); // d/dx sin(x) = cos(x) = 1
        double expected_grad_y = -std::sin(0.0); // d/dy cos(y) = -sin(y) = 0
        double expected_hess_yy = -std::cos(0.0); // d^2/dy^2 cos(y) = -cos(y) = -1

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At (0,0): gradient = [" << gradient[x] << ", " << gradient[y] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        // Check Hessian (only non-zero elements are expected)
        auto key_yy = std::make_pair(y, y);
        if(hessian.find(key_yy) != hessian.end())
        {
            std::cout << "  hessian[y,y] = " << hessian[key_yy] << " (expected: " << expected_hess_yy << ")\n";
            if(std::abs(hessian[key_yy] - expected_hess_yy) > tolerance)
            {
                std::cout << "  FAILED: Hessian[y,y] mismatch!\n";
                passed = false;
            }
        }
        else
        {
            std::cout << "  FAILED: Hessian[y,y] not found!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 4: Power x^3 ==========
    {
        std::cout << "\nTest 4: Gradient and Hessian of x^3\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "power_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        problem->add(x);

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto expr_const = std::make_shared<ExpressionConstant>(3.0);
        auto expr_power = std::make_shared<ExpressionPower>(nl_x, expr_const);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(expr_power);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 2.0 };
        double expected_gradient = 3.0 * std::pow(2.0, 2.0); // d/dx x^3 = 3*x^2 = 12
        double expected_hessian = 6.0 * 2.0; // d^2/dx^2 x^3 = 6*x = 12

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At x=2: gradient = " << gradient[x] << " (expected: " << expected_gradient << ")\n";

        if(std::abs(gradient[x] - expected_gradient) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        auto key_xx = std::make_pair(x, x);
        if(hessian.find(key_xx) != hessian.end())
        {
            std::cout << "  At x=2: hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hessian << ")\n";
            if(std::abs(hessian[key_xx] - expected_hessian) > tolerance)
            {
                std::cout << "  FAILED: Hessian mismatch!\n";
                passed = false;
            }
        }
        else
        {
            std::cout << "  FAILED: Hessian entry not found!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 5: Quadratic 3*x^2 + 2*x*y + 4*y^2 ==========
    // Non-unit coefficients on every term, including the square terms -- a coefficient of exactly 1.0 can't
    // distinguish "multiplied by the coefficient" from "coefficient silently ignored".
    {
        std::cout << "\nTest 5: Gradient and Hessian of 3*x^2 + 2*x*y + 4*y^2\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "quadratic_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);
        problem->add(y);

        QuadraticTerms quadTerms;
        quadTerms.add(std::make_shared<QuadraticTerm>(3.0, x, x)); // 3*x^2
        quadTerms.add(std::make_shared<QuadraticTerm>(2.0, x, y)); // 2*x*y
        quadTerms.add(std::make_shared<QuadraticTerm>(4.0, y, y)); // 4*y^2

        auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(quadTerms);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 1.0, 2.0 };
        // d/dx = 6*x + 2*y = 6 + 4 = 10
        // d/dy = 2*x + 8*y = 2 + 16 = 18
        double expected_grad_x = 10.0;
        double expected_grad_y = 18.0;
        // d^2/dx^2 = 6, d^2/dy^2 = 8, d^2/dxdy = 2
        double expected_hess_xx = 6.0;
        double expected_hess_yy = 8.0;
        double expected_hess_xy = 2.0;

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At (1,2): gradient = [" << gradient[x] << ", " << gradient[y] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        auto key_xx = std::make_pair(x, x);
        auto key_yy = std::make_pair(y, y);
        auto key_xy = std::make_pair(x, y);

        std::cout << "  Hessian: [[" << hessian[key_xx] << ", " << hessian[key_xy] << "], [";
        std::cout << hessian[key_xy] << ", " << hessian[key_yy] << "]]\n";
        std::cout << "  Expected: [[" << expected_hess_xx << ", " << expected_hess_xy << "], [" << expected_hess_xy
                  << ", " << expected_hess_yy << "]]\n";

        if(std::abs(hessian[key_xx] - expected_hess_xx) > tolerance
            || std::abs(hessian[key_yy] - expected_hess_yy) > tolerance
            || std::abs(hessian[key_xy] - expected_hess_xy) > tolerance)
        {
            std::cout << "  FAILED: Hessian mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 6: Square root sqrt(x) ==========
    {
        std::cout << "\nTest 6: Gradient and Hessian of sqrt(x)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "sqrt_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        problem->add(x);

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto expr_sqrt = std::make_shared<ExpressionSquareRoot>(nl_x);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(expr_sqrt);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 4.0 };
        double expected_gradient = 0.5 / std::sqrt(4.0); // d/dx sqrt(x) = 1/(2*sqrt(x)) = 0.25
        double expected_hessian = -0.25 / std::pow(4.0, 1.5); // d^2/dx^2 sqrt(x) = -1/(4*x^1.5) = -1/32

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At x=4: gradient = " << gradient[x] << " (expected: " << expected_gradient << ")\n";

        if(std::abs(gradient[x] - expected_gradient) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        auto key_xx = std::make_pair(x, x);
        if(hessian.find(key_xx) != hessian.end())
        {
            std::cout << "  At x=4: hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hessian << ")\n";
            if(std::abs(hessian[key_xx] - expected_hessian) > tolerance)
            {
                std::cout << "  FAILED: Hessian mismatch!\n";
                passed = false;
            }
        }
        else
        {
            std::cout << "  FAILED: Hessian entry not found!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 7: Composite exp(x) * sin(y) ==========
    {
        std::cout << "\nTest 7: Gradient and Hessian of exp(x) * sin(y)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "composite_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);
        problem->add(y);

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto nl_y = std::make_shared<ExpressionVariable>(y);
        auto expr_exp = std::make_shared<ExpressionExp>(nl_x);
        auto expr_sin = std::make_shared<ExpressionSin>(nl_y);
        auto expr_product = std::make_shared<ExpressionProduct>(expr_exp, expr_sin);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(expr_product);
        problem->add(objective);

        problem->finalize();

        double pi_2 = M_PI / 2.0;
        VectorDouble point = { 0.0, pi_2 };
        // f = exp(x) * sin(y)
        // df/dx = exp(x) * sin(y) = 1 * 1 = 1
        // df/dy = exp(x) * cos(y) = 1 * 0 = 0
        double expected_grad_x = std::exp(0.0) * std::sin(pi_2); // 1 * 1 = 1
        double expected_grad_y = std::exp(0.0) * std::cos(pi_2); // 1 * 0 = 0

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At (0, pi/2): gradient = [" << gradient[x] << ", " << gradient[y] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        // d^2f/dx^2 = exp(x) * sin(y) = 1
        // d^2f/dy^2 = -exp(x) * sin(y) = -1
        // d^2f/dxdy = exp(x) * cos(y) = 0
        double expected_hess_xx = 1.0;
        double expected_hess_yy = -1.0;

        auto key_xx = std::make_pair(x, x);
        auto key_yy = std::make_pair(y, y);

        if(hessian.find(key_xx) != hessian.end())
            std::cout << "  Hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hess_xx << ")\n";
        if(hessian.find(key_yy) != hessian.end())
            std::cout << "  Hessian[y,y] = " << hessian[key_yy] << " (expected: " << expected_hess_yy << ")\n";

        if(hessian.find(key_xx) == hessian.end() || std::abs(hessian[key_xx] - expected_hess_xx) > tolerance
            || hessian.find(key_yy) == hessian.end() || std::abs(hessian[key_yy] - expected_hess_yy) > tolerance)
        {
            std::cout << "  FAILED: Hessian mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 8: Nonlinear constraint log(x) + exp(y) <= 10 ==========
    {
        std::cout << "\nTest 8: Gradient and Hessian of constraint log(x) + exp(y)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "constraint_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);
        problem->add(y);

        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto nl_y = std::make_shared<ExpressionVariable>(y);
        auto expr_log = std::make_shared<ExpressionLog>(nl_x);
        auto expr_exp = std::make_shared<ExpressionExp>(nl_y);
        auto expr_sum = std::make_shared<ExpressionSum>(expr_log, expr_exp);

        auto constraint = std::make_shared<NonlinearConstraint>("nl_constr", expr_sum, SHOT_DBL_MIN, 10.0);
        problem->add(constraint);

        // Need an objective
        LinearTerms objTerms;
        objTerms.add(std::make_shared<LinearTerm>(1.0, x));
        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(objTerms);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 2.0, 0.0 };
        // d/dx = 1/x = 0.5
        // d/dy = exp(y) = 1
        double expected_grad_x = 0.5;
        double expected_grad_y = 1.0;

        auto gradient = constraint->calculateGradient(point, true);
        auto hessian = constraint->calculateHessian(point, true);

        std::cout << "  At (2, 0): gradient = [" << gradient[x] << ", " << gradient[y] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        // d^2/dx^2 = -1/x^2 = -0.25
        // d^2/dy^2 = exp(y) = 1
        double expected_hess_xx = -0.25;
        double expected_hess_yy = 1.0;

        auto key_xx = std::make_pair(x, x);
        auto key_yy = std::make_pair(y, y);

        if(hessian.find(key_xx) != hessian.end())
            std::cout << "  Hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hess_xx << ")\n";
        if(hessian.find(key_yy) != hessian.end())
            std::cout << "  Hessian[y,y] = " << hessian[key_yy] << " (expected: " << expected_hess_yy << ")\n";

        if(hessian.find(key_xx) == hessian.end() || std::abs(hessian[key_xx] - expected_hess_xx) > tolerance
            || hessian.find(key_yy) == hessian.end() || std::abs(hessian[key_yy] - expected_hess_yy) > tolerance)
        {
            std::cout << "  FAILED: Hessian mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 9: Signomial term 2 * x^0.5 * y^1.5 ==========
    // Non-unit coefficient so a silently-dropped coefficient can't hide behind coefficient=1.0.
    {
        std::cout << "\nTest 9: Gradient and Hessian of signomial 2 * x^0.5 * y^1.5\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "signomial_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.1, 10.0);
        problem->add(x);
        problem->add(y);

        // Create signomial: 2 * x^0.5 * y^1.5
        SignomialElements sigElements;
        sigElements.push_back(std::make_shared<SignomialElement>(x, 0.5));
        sigElements.push_back(std::make_shared<SignomialElement>(y, 1.5));
        SignomialTerms sigTerms;
        sigTerms.add(std::make_shared<SignomialTerm>(2.0, sigElements));

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(sigTerms);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 4.0, 1.0 };
        // f = 2 * x^0.5 * y^1.5 = 2 * 2 * 1 = 4
        // df/dx = 2 * 0.5 * x^(-0.5) * y^1.5 = 2 * 0.5 * 0.5 * 1 = 0.5
        // df/dy = 2 * 1.5 * x^0.5 * y^0.5 = 2 * 1.5 * 2 * 1 = 6.0
        double expected_grad_x = 0.5;
        double expected_grad_y = 6.0;

        auto gradient = objective->calculateGradient(point, true);

        std::cout << "  At (4,1): gradient = [" << gradient[x] << ", " << gradient[y] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 10: Monomial term -2*x*y*z ==========
    // Negative, non-unit coefficient
    {
        std::cout << "\nTest 10: Gradient and Hessian of monomial -2*x*y*z\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "monomial_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.1, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.1, 10.0);
        problem->add(x);
        problem->add(y);
        problem->add(z);

        // Create monomial: -2*x*y*z
        Variables monomialVars;
        monomialVars.push_back(x);
        monomialVars.push_back(y);
        monomialVars.push_back(z);
        MonomialTerms monomialTerms;
        monomialTerms.add(std::make_shared<MonomialTerm>(-2.0, monomialVars));

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(monomialTerms);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 2.0, 3.0, 4.0 };
        // f = -2*x*y*z
        // df/dx = -2*y*z = -24
        // df/dy = -2*x*z = -16
        // df/dz = -2*x*y = -12
        double expected_grad_x = -24.0;
        double expected_grad_y = -16.0;
        double expected_grad_z = -12.0;

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At (2,3,4): gradient = [" << gradient[x] << ", " << gradient[y] << ", " << gradient[z] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << ", " << expected_grad_z << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance
            || std::abs(gradient[z] - expected_grad_z) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        // Hessian: d^2/dxdy = -2*z = -8, d^2/dxdz = -2*y = -6, d^2/dydz = -2*x = -4
        auto key_xy = std::make_pair(x, y);
        auto key_xz = std::make_pair(x, z);
        auto key_yz = std::make_pair(y, z);

        if(hessian.find(key_xy) != hessian.end())
            std::cout << "  Hessian[x,y] = " << hessian[key_xy] << " (expected: -8)\n";
        if(hessian.find(key_xz) != hessian.end())
            std::cout << "  Hessian[x,z] = " << hessian[key_xz] << " (expected: -6)\n";
        if(hessian.find(key_yz) != hessian.end())
            std::cout << "  Hessian[y,z] = " << hessian[key_yz] << " (expected: -4)\n";

        if(hessian.find(key_xy) == hessian.end() || std::abs(hessian[key_xy] - (-8.0)) > tolerance
            || hessian.find(key_xz) == hessian.end() || std::abs(hessian[key_xz] - (-6.0)) > tolerance
            || hessian.find(key_yz) == hessian.end() || std::abs(hessian[key_yz] - (-4.0)) > tolerance)
        {
            std::cout << "  FAILED: Hessian mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 10b: Two monomial terms sharing a variable: 2*x*y + 3*x*z ==========
    // Exercises the accumulation branch of MonomialTerms::calculateGradient() -- a variable (x here) that
    // appears in more than one monomial term within the same sum must have its per-term contributions added
    // together, not have the second term's contribution silently dropped (std::map::emplace() is a no-op if
    // the key already exists).
    {
        std::cout << "\nTest 10b: Gradient of monomial sum 2*x*y + 3*x*z (shared variable x)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "monomial_shared_var_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.1, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.1, 10.0);
        problem->add(x);
        problem->add(y);
        problem->add(z);

        Variables termVarsXY;
        termVarsXY.push_back(x);
        termVarsXY.push_back(y);

        Variables termVarsXZ;
        termVarsXZ.push_back(x);
        termVarsXZ.push_back(z);

        MonomialTerms monomialTerms;
        monomialTerms.add(std::make_shared<MonomialTerm>(2.0, termVarsXY)); // 2*x*y
        monomialTerms.add(std::make_shared<MonomialTerm>(3.0, termVarsXZ)); // 3*x*z

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(monomialTerms);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 2.0, 3.0, 4.0 };
        // f = 2*x*y + 3*x*z
        // df/dx = 2*y + 3*z = 6 + 12 = 18   (accumulated across both terms)
        // df/dy = 2*x = 4
        // df/dz = 3*x = 6
        double expected_grad_x = 18.0;
        double expected_grad_y = 4.0;
        double expected_grad_z = 6.0;

        auto gradient = objective->calculateGradient(point, true);

        std::cout << "  At (2,3,4): gradient = [" << gradient[x] << ", " << gradient[y] << ", " << gradient[z] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << ", " << expected_grad_z << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance
            || std::abs(gradient[z] - expected_grad_z) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 11: Mixed objective with linear + quadratic + nonlinear ==========
    {
        std::cout << "\nTest 11: Gradient and Hessian of mixed objective 2*x + x^2 + exp(y)\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "mixed_objective_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);
        problem->add(y);

        // Create objective: 2*x + x^2 + exp(y)
        LinearTerms linTerms;
        linTerms.add(std::make_shared<LinearTerm>(2.0, x));

        QuadraticTerms quadTerms;
        quadTerms.add(std::make_shared<QuadraticTerm>(1.0, x, x));

        auto nl_y = std::make_shared<ExpressionVariable>(y);
        auto expr_exp = std::make_shared<ExpressionExp>(nl_y);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(linTerms);
        objective->add(quadTerms);
        objective->add(expr_exp);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 1.0, 0.0 };
        // f = 2*x + x^2 + exp(y)
        // df/dx = 2 + 2*x = 4
        // df/dy = exp(y) = 1
        double expected_grad_x = 4.0;
        double expected_grad_y = 1.0;
        // d^2f/dx^2 = 2
        // d^2f/dy^2 = exp(y) = 1
        double expected_hess_xx = 2.0;
        double expected_hess_yy = 1.0;

        auto gradient = objective->calculateGradient(point, true);
        auto hessian = objective->calculateHessian(point, true);

        std::cout << "  At (1,0): gradient = [" << gradient[x] << ", " << gradient[y] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        auto key_xx = std::make_pair(x, x);
        auto key_yy = std::make_pair(y, y);

        std::cout << "  Hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hess_xx << ")\n";
        std::cout << "  Hessian[y,y] = " << hessian[key_yy] << " (expected: " << expected_hess_yy << ")\n";

        if(std::abs(hessian[key_xx] - expected_hess_xx) > tolerance
            || std::abs(hessian[key_yy] - expected_hess_yy) > tolerance)
        {
            std::cout << "  FAILED: Hessian mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 12: Mixed constraint with signomial + quadratic ==========
    {
        std::cout << "\nTest 12: Gradient and Hessian of constraint x^0.5 + y^2 <= 10\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "mixed_constraint_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);
        problem->add(y);

        // Create constraint: x^0.5 + y^2 <= 10
        SignomialElements sigElements;
        sigElements.push_back(std::make_shared<SignomialElement>(x, 0.5));
        SignomialTerms sigTerms;
        sigTerms.add(std::make_shared<SignomialTerm>(1.0, sigElements));

        QuadraticTerms quadTerms;
        quadTerms.add(std::make_shared<QuadraticTerm>(1.0, y, y));

        auto constraint = std::make_shared<NonlinearConstraint>("mixed_constr", SHOT_DBL_MIN, 10.0);
        constraint->add(sigTerms);
        constraint->add(quadTerms);
        problem->add(constraint);

        // Dummy objective
        LinearTerms objTerms;
        objTerms.add(std::make_shared<LinearTerm>(1.0, x));
        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(objTerms);
        problem->add(objective);

        problem->finalize();

        VectorDouble point = { 4.0, 2.0 };
        // g = x^0.5 + y^2
        // dg/dx = 0.5 * x^(-0.5) = 0.25
        // dg/dy = 2*y = 4
        double expected_grad_x = 0.25;
        double expected_grad_y = 4.0;
        // d^2g/dx^2 = -0.25 * x^(-1.5) = -0.25 / 8 = -0.03125
        // d^2g/dy^2 = 2
        double expected_hess_xx = -0.03125;
        double expected_hess_yy = 2.0;

        auto gradient = constraint->calculateGradient(point, true);
        auto hessian = constraint->calculateHessian(point, true);

        std::cout << "  At (4,2): gradient = [" << gradient[x] << ", " << gradient[y] << "]";
        std::cout << " (expected: [" << expected_grad_x << ", " << expected_grad_y << "])\n";

        if(std::abs(gradient[x] - expected_grad_x) > tolerance || std::abs(gradient[y] - expected_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Gradient mismatch!\n";
            passed = false;
        }

        auto key_xx = std::make_pair(x, x);
        auto key_yy = std::make_pair(y, y);

        std::cout << "  Hessian[x,x] = " << hessian[key_xx] << " (expected: " << expected_hess_xx << ")\n";
        std::cout << "  Hessian[y,y] = " << hessian[key_yy] << " (expected: " << expected_hess_yy << ")\n";

        if(std::abs(hessian[key_xx] - expected_hess_xx) > tolerance
            || std::abs(hessian[key_yy] - expected_hess_yy) > tolerance)
        {
            std::cout << "  FAILED: Hessian mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    // ========== Test 13: Full problem with nonlinear objective and constraints ==========
    {
        std::cout << "\nTest 13: Full problem - objective log(x) + y, constraint exp(x) + y^2 <= 20\n";

        auto problem = std::make_shared<Problem>(env);
        problem->name = "full_problem_test";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        problem->add(x);
        problem->add(y);

        // Create nonlinear objective: log(x) + y
        auto nl_x = std::make_shared<ExpressionVariable>(x);
        auto expr_log = std::make_shared<ExpressionLog>(nl_x);

        LinearTerms objLinTerms;
        objLinTerms.add(std::make_shared<LinearTerm>(1.0, y));

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(objLinTerms);
        objective->add(expr_log);
        problem->add(objective);

        // Create constraint: exp(x) + y^2 <= 20
        auto nl_x2 = std::make_shared<ExpressionVariable>(x);
        auto expr_exp = std::make_shared<ExpressionExp>(nl_x2);

        QuadraticTerms constrQuadTerms;
        constrQuadTerms.add(std::make_shared<QuadraticTerm>(1.0, y, y));

        auto constraint = std::make_shared<NonlinearConstraint>("nl_constr", SHOT_DBL_MIN, 20.0);
        constraint->add(constrQuadTerms);
        constraint->add(expr_exp);
        problem->add(constraint);

        problem->finalize();

        VectorDouble point = { 1.0, 2.0 };

        // Objective: f = log(x) + y
        // df/dx = 1/x = 1
        // df/dy = 1
        double expected_obj_grad_x = 1.0;
        double expected_obj_grad_y = 1.0;

        auto obj_gradient = objective->calculateGradient(point, true);
        auto obj_hessian = objective->calculateHessian(point, true);

        std::cout << "  Objective at (1,2): gradient = [" << obj_gradient[x] << ", " << obj_gradient[y] << "]";
        std::cout << " (expected: [" << expected_obj_grad_x << ", " << expected_obj_grad_y << "])\n";

        if(std::abs(obj_gradient[x] - expected_obj_grad_x) > tolerance
            || std::abs(obj_gradient[y] - expected_obj_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Objective gradient mismatch!\n";
            passed = false;
        }

        // Constraint: g = exp(x) + y^2
        // dg/dx = exp(x) = e
        // dg/dy = 2*y = 4
        double expected_constr_grad_x = std::exp(1.0);
        double expected_constr_grad_y = 4.0;

        auto constr_gradient = constraint->calculateGradient(point, true);
        auto constr_hessian = constraint->calculateHessian(point, true);

        std::cout << "  Constraint at (1,2): gradient = [" << constr_gradient[x] << ", " << constr_gradient[y] << "]";
        std::cout << " (expected: [" << expected_constr_grad_x << ", " << expected_constr_grad_y << "])\n";

        if(std::abs(constr_gradient[x] - expected_constr_grad_x) > tolerance
            || std::abs(constr_gradient[y] - expected_constr_grad_y) > tolerance)
        {
            std::cout << "  FAILED: Constraint gradient mismatch!\n";
            passed = false;
        }

        // Check Hessians
        // Objective Hessian: d^2f/dx^2 = -1/x^2 = -1
        // Constraint Hessian: d^2g/dx^2 = exp(x) = e, d^2g/dy^2 = 2
        auto key_xx = std::make_pair(x, x);
        auto key_yy = std::make_pair(y, y);

        std::cout << "  Obj Hessian[x,x] = " << obj_hessian[key_xx] << " (expected: -1)\n";
        std::cout << "  Constr Hessian[x,x] = " << constr_hessian[key_xx] << " (expected: " << std::exp(1.0) << ")\n";
        std::cout << "  Constr Hessian[y,y] = " << constr_hessian[key_yy] << " (expected: 2)\n";

        if(std::abs(obj_hessian[key_xx] - (-1.0)) > tolerance
            || std::abs(constr_hessian[key_xx] - std::exp(1.0)) > tolerance
            || std::abs(constr_hessian[key_yy] - 2.0) > tolerance)
        {
            std::cout << "  FAILED: Hessian mismatch!\n";
            passed = false;
        }

        if(passed)
            std::cout << "  PASSED\n";
    }

    if(passed)
        std::cout << "\n*** ALL GRADIENT/HESSIAN TESTS PASSED! ***\n";
    else
        std::cout << "\n*** SOME GRADIENT/HESSIAN TESTS FAILED! ***\n";

    return passed;
}

bool ModelTestSquareRootReformulation()
{
    // Test that square root of sum of quadratic terms gets reformulated to quadratic constraint
    bool passed = true;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    env->problem = problem;

    // Creating variables
    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    SHOT::ExpressionVariablePtr expressionVariable_x = std::make_shared<SHOT::ExpressionVariable>(var_x);

    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 100.0);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    SHOT::Variables variables = { var_x, var_y };
    problem->add(variables);

    // Create a simple linear objective
    SHOT::LinearObjectiveFunctionPtr objectiveFunction
        = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    SHOT::LinearTermPtr objLinearTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    objectiveFunction->add(objLinearTerm1);
    problem->add(objectiveFunction);

    // Add a linear constraint before the nonlinear one
    SHOT::LinearConstraintPtr linearConstraint1
        = std::make_shared<SHOT::LinearConstraint>("linearconstr1", SHOT_DBL_MIN, 50.0);
    SHOT::LinearTermPtr linTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    linearConstraint1->add(linTerm1);
    problem->add(linearConstraint1);

    // Create constraint: sqrt(x^2 + y^2) <= 10
    // This is: x^2 + y^2 in a square root expression
    SHOT::NonlinearExpressionPtr exprSquare_x = std::make_shared<SHOT::ExpressionSquare>(expressionVariable_x);
    SHOT::NonlinearExpressionPtr exprSquare_y = std::make_shared<SHOT::ExpressionSquare>(expressionVariable_y);

    SHOT::NonlinearExpressions sumExpressions;
    sumExpressions.add(exprSquare_x);
    sumExpressions.add(exprSquare_y);
    SHOT::NonlinearExpressionPtr exprSum = std::make_shared<SHOT::ExpressionSum>(sumExpressions);

    SHOT::NonlinearExpressionPtr exprSqrt = std::make_shared<SHOT::ExpressionSquareRoot>(exprSum);

    // Create constraint: sqrt(x^2 + y^2) <= 10
    SHOT::NonlinearConstraintPtr nonlinearConstraint
        = std::make_shared<SHOT::NonlinearConstraint>("sqrtconstr", exprSqrt, -SHOT_DBL_MAX, 10.0);
    problem->add(nonlinearConstraint);

    // Create constraint: sqrt(x + y) <= 5
    // This should become x + y <= 25 (linear) after reformulation
    SHOT::NonlinearExpressions sumLinearExpressions;
    sumLinearExpressions.add(expressionVariable_x);
    sumLinearExpressions.add(expressionVariable_y);
    SHOT::NonlinearExpressionPtr exprLinearSum = std::make_shared<SHOT::ExpressionSum>(sumLinearExpressions);
    SHOT::NonlinearExpressionPtr exprSqrtLinear = std::make_shared<SHOT::ExpressionSquareRoot>(exprLinearSum);

    SHOT::NonlinearConstraintPtr nonlinearConstraint2
        = std::make_shared<SHOT::NonlinearConstraint>("sqrtlinearconstr", exprSqrtLinear, -SHOT_DBL_MAX, 5.0);
    problem->add(nonlinearConstraint2);

    // Add a linear constraint after the nonlinear one
    SHOT::LinearConstraintPtr linearConstraint2
        = std::make_shared<SHOT::LinearConstraint>("linearconstr2", 0.0, SHOT_DBL_MAX);
    SHOT::LinearTermPtr linTerm2 = std::make_shared<SHOT::LinearTerm>(1.0, var_y);
    linearConstraint2->add(linTerm2);
    problem->add(linearConstraint2);

    std::cout << "\nProblem before reformulation:\n";
    std::cout << problem << '\n';

    std::cout << "Number of nonlinear constraints before: " << problem->nonlinearConstraints.size() << '\n';
    std::cout << "Number of quadratic constraints before: " << problem->quadraticConstraints.size() << '\n';

    problem->finalize();

    // Apply simplification and reformulation
    simplifyNonlinearExpressions(problem, true, true, true);

    std::cout << "\nProblem after reformulation:\n";
    std::cout << problem << '\n';

    std::cout << "Number of nonlinear constraints after: " << problem->nonlinearConstraints.size() << '\n';
    std::cout << "Number of quadratic constraints after: " << problem->quadraticConstraints.size() << '\n';
    std::cout << "Number of linear constraints after: " << problem->linearConstraints.size() << '\n';

    // After square root squaring reformulation:
    // - sqrt(x^2 + y^2) <= 10 becomes x^2 + y^2 <= 100 (quadratic constraint)
    // - sqrt(x + y) <= 5 becomes x + y <= 25 (linear constraint)

    // Verify all constraints are in the correct order and type
    if(problem->numericConstraints.size() != 4)
    {
        std::cout << "FAILED: Expected 4 total constraints, got " << problem->numericConstraints.size() << '\n';
        passed = false;
    }

    // Verify first constraint is still linear
    if(problem->numericConstraints.size() > 0)
    {
        auto firstConstr = problem->numericConstraints[0];
        if(firstConstr->name != "linearconstr1" || dynamic_cast<LinearConstraint*>(firstConstr.get()) == nullptr)
        {
            std::cout << "FAILED: First constraint should be 'linearconstr1' and linear type\n";
            passed = false;
        }
    }

    // Verify second constraint is now quadratic (was nonlinear sqrt(x^2+y^2))
    if(problem->numericConstraints.size() > 1)
    {
        auto secondConstr = problem->numericConstraints[1];
        if(secondConstr->name != "sqrtconstr" || dynamic_cast<QuadraticConstraint*>(secondConstr.get()) == nullptr)
        {
            std::cout << "FAILED: Second constraint should be 'sqrtconstr' and quadratic type\n";
            passed = false;
        }
    }

    // Verify third constraint is now linear (was nonlinear sqrt(x+y))
    if(problem->numericConstraints.size() > 2)
    {
        auto thirdConstr = problem->numericConstraints[2];
        if(thirdConstr->name != "sqrtlinearconstr" || dynamic_cast<LinearConstraint*>(thirdConstr.get()) == nullptr)
        {
            std::cout << "FAILED: Third constraint should be 'sqrtlinearconstr' and linear type\n";
            passed = false;
        }

        // Verify the linear constraint has the correct structure: x + y <= 25
        auto linConstr = dynamic_cast<LinearConstraint*>(thirdConstr.get());
        if(linConstr)
        {
            if(linConstr->linearTerms.size() != 2)
            {
                std::cout << "FAILED: Expected 2 linear terms in 'sqrtlinearconstr', got "
                          << linConstr->linearTerms.size() << '\n';
                passed = false;
            }

            // Check bounds were squared correctly (5^2 = 25)
            if(std::abs(linConstr->valueRHS - 25.0) > 1e-6)
            {
                std::cout << "FAILED: Expected RHS=25 after squaring in 'sqrtlinearconstr', got " << linConstr->valueRHS
                          << '\n';
                passed = false;
            }
        }
    }

    // Verify fourth constraint is still linear
    if(problem->numericConstraints.size() > 3)
    {
        auto fourthConstr = problem->numericConstraints[3];
        if(fourthConstr->name != "linearconstr2" || dynamic_cast<LinearConstraint*>(fourthConstr.get()) == nullptr)
        {
            std::cout << "FAILED: Fourth constraint should be 'linearconstr2' and linear type\n";
            passed = false;
        }
    }

    if(problem->quadraticConstraints.size() < 1)
    {
        std::cout << "FAILED: Expected at least 1 quadratic constraint after reformulation, got "
                  << problem->quadraticConstraints.size() << '\n';
        passed = false;
    }

    // Find the quadratic constraint (x^2 + y^2 <= 100)
    QuadraticConstraintPtr mainQuadConstraint = nullptr;
    for(auto& c : problem->quadraticConstraints)
    {
        if(c->name == "sqrtconstr" && c->quadraticTerms.size() == 2)
        {
            mainQuadConstraint = c;
            break;
        }
    }

    if(!mainQuadConstraint)
    {
        std::cout << "FAILED: Could not find quadratic constraint 'sqrtconstr'\n";
        passed = false;
    }

    // Verify the quadratic constraint has the expected structure
    if(mainQuadConstraint)
    {
        if(mainQuadConstraint->quadraticTerms.size() != 2)
        {
            std::cout << "FAILED: Expected 2 quadratic terms, got " << mainQuadConstraint->quadraticTerms.size()
                      << '\n';
            passed = false;
        }

        if(mainQuadConstraint->linearTerms.size() != 0)
        {
            std::cout << "FAILED: Expected 0 linear terms, got " << mainQuadConstraint->linearTerms.size() << '\n';
            passed = false;
        }

        // Check bounds were squared correctly (10^2 = 100)
        if(std::abs(mainQuadConstraint->valueRHS - 100.0) > 1e-6)
        {
            std::cout << "FAILED: Expected RHS=100 after squaring, got " << mainQuadConstraint->valueRHS << '\n';
            passed = false;
        }
        else
        {
            std::cout << "SUCCESS: Quadratic constraint has correct structure (x^2 + y^2 <= 100)\n";
        }
    }

    if(passed)
        std::cout << "\nSUCCESS: Square root reformulation correctly converted to quadratic constraint\n";
    else
        std::cout << "\nFAILED: Square root reformulation test\n";

    return passed;
}

bool ModelTestFinalizeCalledTwice()
{
    bool passed = true;

    std::cout << "Testing that calling finalize() twice warns and the solver still works:\n";

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();

    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "FinalizeTwiceTest";
    env->problem = problem;

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Integer, 0.0, 1.0);
    SHOT::ExpressionVariablePtr expressionVariable_y = std::make_shared<SHOT::ExpressionVariable>(var_y);

    problem->add(SHOT::Variables({ var_x, var_y }));

    SHOT::LinearObjectiveFunctionPtr objectiveFunction
        = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    SHOT::LinearTermPtr objLinearTerm1 = std::make_shared<SHOT::LinearTerm>(1.0, var_x);
    SHOT::LinearTermPtr objLinearTerm2 = std::make_shared<SHOT::LinearTerm>(1.0, var_y);
    SHOT::LinearTerms objLinearTerms;
    objLinearTerms.add(objLinearTerm1);
    objLinearTerms.add(objLinearTerm2);
    objectiveFunction->add(objLinearTerms);
    problem->add(objectiveFunction);

    SHOT::NonlinearExpressionPtr exprConstant = std::make_shared<SHOT::ExpressionConstant>(3);
    SHOT::NonlinearExpressionPtr exprPower
        = std::make_shared<SHOT::ExpressionPower>(expressionVariable_y, exprConstant);
    SHOT::NonlinearConstraintPtr nonlinearConstraint
        = std::make_shared<SHOT::NonlinearConstraint>("nlconstr", exprPower, -10.0, 20.0);
    problem->add(nonlinearConstraint);

    std::cout << "\nCalling finalize() for the first time:\n";
    problem->finalize();

    int numVarsAfterFirst = problem->properties.numberOfVariables;
    int numConstrsAfterFirst = problem->properties.numberOfNumericConstraints;

    std::cout << "After first finalize(): " << numVarsAfterFirst << " variable(s), " << numConstrsAfterFirst
              << " constraint(s).\n";

    std::cout << "\nCalling finalize() for the second time (should warn and return early):\n";
    problem->finalize();

    std::cout << "Second finalize() returned (expected a warning above).\n";

    // Properties should be unchanged since the second call was a no-op
    if(problem->properties.numberOfVariables != numVarsAfterFirst)
    {
        std::cout << "FAILED: Variable count changed after second finalize().\n";
        passed = false;
    }

    if(problem->properties.numberOfNumericConstraints != numConstrsAfterFirst)
    {
        std::cout << "FAILED: Constraint count changed after second finalize().\n";
        passed = false;
    }

    // Verify the solver can accept the already-finalized problem
    if(!solver->setProblem(problem))
    {
        std::cout << "FAILED: solver->setProblem() failed after finalize() was called.\n";
        passed = false;
    }

    if(passed)
        std::cout << "\nSUCCESS: Second finalize() warned and returned early; solver accepted the problem.\n";
    else
        std::cout << "\nFAILED: Double finalize test.\n";

    return passed;
}

bool ModelTestFinalizeNoObjective()
{
    bool passed = true;

    std::cout << "Testing that finalize() throws error when no objective function is set:\n";

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();

    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "NoObjectiveTest";
    env->problem = problem;

    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 100.0);
    problem->add(SHOT::Variables({ var_x }));

    // Intentionally no objective function added

    try
    {
        problem->finalize();
        std::cout << "FAILED: finalize() did not throw error with no objective function.\n";
        passed = false;
    }
    catch(const std::runtime_error& e)
    {
        std::cout << "SUCCESS: finalize() threw std::runtime_error as expected: " << e.what() << "\n";
    }

    return passed;
}

bool ModelTestFinalizeNoVariables()
{
    bool passed = true;

    std::cout << "Testing that finalize() throws error when no variables are added:\n";

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();

    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);
    problem->name = "NoVariablesTest";
    env->problem = problem;

    SHOT::LinearObjectiveFunctionPtr objectiveFunction
        = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    problem->add(objectiveFunction);

    // Intentionally no variables added

    try
    {
        problem->finalize();
        std::cout << "FAILED: finalize() did not throw with no variables.\n";
        passed = false;
    }
    catch(const std::runtime_error& e)
    {
        std::cout << "SUCCESS: finalize() threw std::runtime_error as expected: " << e.what() << "\n";
    }

    return passed;
}

// The MIP solver for the epigraph, anti-epigraph and partitioning tests: the one in SHOT_TEST_MIP_SOLVER, or the
// default one. CTest runs these tests once for every compiled MIP solver (SHOT_TEST_MIP_SOLVER_TESTS in
// test/CMakeLists.txt).
static std::vector<std::pair<ES_MIPSolver, std::string>> AvailableMIPSolversForEpigraphTests()
{
    auto solver = createTestSolver();
    auto mipSolver = static_cast<ES_MIPSolver>(solver->getSetting<int>("Dual.MIP.Solver"));

    switch(mipSolver)
    {
    case ES_MIPSolver::Cbc:
        return { { mipSolver, "Cbc" } };
    case ES_MIPSolver::Highs:
        return { { mipSolver, "Highs" } };
    case ES_MIPSolver::Gurobi:
        return { { mipSolver, "Gurobi" } };
    case ES_MIPSolver::Cplex:
        return { { mipSolver, "Cplex" } };
    case ES_MIPSolver::SCIP:
        return { { mipSolver, "SCIP" } };
    default:
        return { { mipSolver, "unknown" } };
    }
}

// Builds a Solver + Problem via buildProblem(env), applies the given objective-epigraph strategy, reformulates
// (and optionally solves) it. Shared plumbing for
// ModelTestObjectiveEpigraphStrategy/ModelTestAntiEpigraphReformulation.
static std::pair<std::unique_ptr<SHOT::Solver>, std::shared_ptr<SHOT::Environment>> SolveWithEpigraphStrategy(
    ES_ObjectiveEpigraphStrategy epigraphStrategy,
    const std::function<SHOT::ProblemPtr(const std::shared_ptr<SHOT::Environment>&)>& buildProblem, bool solve,
    ES_MIPSolver mipSolver, const std::function<void(SHOT::Solver&)>& extraSettings = nullptr)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Warning));
    solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy", static_cast<int>(epigraphStrategy));
    solver->updateSetting("Termination.TimeLimit", 20.0);
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));

    // Partitioning of quadratic/nonlinear-sum terms is disabled by default so the resulting model structure
    // (constraint counts, objective term composition) is identical across every MIP solver, regardless of
    // whether that solver supports native quadratics — without this, HiGHS/Cbc's forced
    // Model.Reformulation.Quadratics.Strategy=Nonlinear (SolverCompatibility) would partition quadratic terms
    // that Gurobi/Cplex leave untouched, making the same test assert different structures per solver.
    // ModelTestObjectivePartitioningStrategy, which specifically exercises these settings, overrides them below
    // via extraSettings.
    solver->updateSetting(
        "Model.Reformulation.Constraint.PartitionQuadraticTerms", static_cast<int>(ES_PartitionNonlinearSums::Never));
    solver->updateSetting(
        "Model.Reformulation.Constraint.PartitionNonlinearTerms", static_cast<int>(ES_PartitionNonlinearSums::Never));
    solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms",
        static_cast<int>(ES_PartitionNonlinearSums::Never));
    solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms",
        static_cast<int>(ES_PartitionNonlinearSums::Never));

    // The objective of a problem without constraints is often monotone over the bounds, which would fix the variables
    // and leave no objective terms to reformulate
    solver->updateSetting("Presolve.Monotonicity.Use", false);

    if(extraSettings)
        extraSettings(*solver);

    auto problem = buildProblem(env);
    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: solver->setProblem() failed.\n";
        return { std::move(solver), env };
    }

    if(solve && !solver->solveProblem())
    {
        std::cout << "  FAILED: solver->solveProblem() failed.\n";
    }

    return { std::move(solver), env };
}

static bool CheckSolvedObjective(
    const std::shared_ptr<SHOT::Environment>& env, double expectedValue, const std::string& description)
{
    constexpr double tolerance = 0.01;

    if(env->results->primalSolutions.size() == 0)
    {
        std::cout << "  FAILED (" << description << "): no primal solution found.\n";
        return false;
    }

    double objValue = env->results->primalSolutions[0].objValue;
    std::cout << "  " << description << ": objective = " << objValue << " (expected " << expectedValue << ")\n";

    if(std::abs(objValue - expectedValue) > tolerance)
    {
        std::cout << "  FAILED (" << description << "): objective differs from expected by "
                  << std::abs(objValue - expectedValue) << ".\n";
        return false;
    }

    return true;
}

// Verifies that Model.Reformulation.ObjectiveFunction.EpigraphStrategy correctly controls whether a
// nonlinear/quadratic objective is reformulated into an epigraph auxiliary-variable constraint, and that a
// linear objective is left untouched either way. Also solves each variant and checks the objective against its
// known closed-form optimum, since a structurally-plausible reformulation can still be mathematically wrong
// (e.g. a sign error introduced only for maximize objectives).
bool ModelTestObjectiveEpigraphStrategy()
{
    bool passed = true;

    // Every sub-test below runs once per MIP solver available in this build. Quadratic/nonlinear-sum term
    // partitioning is disabled by default in SolveWithEpigraphStrategy, so the resulting model structure
    // (constraint counts, objective term composition) is identical across solvers regardless of native
    // quadratic-constraint support — only the numeric solve outcome should ever vary by solver.
    for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
    {
        std::cout << "\n===== MIP solver: " << solverName << " =====\n";

        // ── Sub-test 1: linear objective must never become an epigraph constraint ──────────────────
        std::cout << "\nSub-test 1: linear objective is unaffected by EpigraphStrategy=EpigraphConstraint\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::EpigraphConstraint,
                [](const std::shared_ptr<SHOT::Environment>& environment)
                {
                    auto problem = std::make_shared<SHOT::Problem>(environment);
                    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 7.0);
                    problem->add(SHOT::Variables({ var_x }));

                    auto objective
                        = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Maximize);
                    objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_x));
                    problem->add(objective);

                    return problem;
                },
                /*solve*/ false, mipSolver);

            auto reformulatedObjective
                = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction);

            if(!reformulatedObjective)
            {
                std::cout << "  FAILED: reformulated objective is not a direct LinearObjectiveFunction.\n";
                passed = false;
            }
            else if(reformulatedObjective->direction != SHOT::E_ObjectiveFunctionDirection::Maximize)
            {
                std::cout << "  FAILED: reformulated linear objective's direction changed unexpectedly.\n";
                passed = false;
            }
            else if(reformulatedObjective->linearTerms.size() != 1)
            {
                std::cout << "  FAILED: reformulated linear objective should still have exactly one term.\n";
                passed = false;
            }

            if(env->reformulatedProblem->numericConstraints.size() != 0)
            {
                std::cout << "  FAILED: an epigraph constraint was created for a linear objective ("
                          << env->reformulatedProblem->numericConstraints.size() << " constraints found).\n";
                passed = false;
            }
        }

        // ── Sub-tests 2-3: quadratic objective -> epigraph constraint, minimize and maximize ────────
        for(bool isMaximize : { false, true })
        {
            std::string dirName = isMaximize ? "maximize" : "minimize";
            std::cout << "\nSub-test: quadratic " << dirName << " objective -> epigraph constraint\n";

            // minimize:  x^2 - 4x = (x-2)^2 - 4, over x in [0, 10] -> optimum at x=2, value -4
            // maximize: -x^2 + 6x,               over x in [0, 2]  -> optimum at x=2, value  8
            double ub = isMaximize ? 2.0 : 10.0;
            double expected = isMaximize ? 8.0 : -4.0;

            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::EpigraphConstraint,
                [isMaximize, ub](const std::shared_ptr<SHOT::Environment>& environment)
                {
                    auto problem = std::make_shared<SHOT::Problem>(environment);
                    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, ub);
                    problem->add(SHOT::Variables({ var_x }));

                    auto objective = std::make_shared<SHOT::QuadraticObjectiveFunction>(isMaximize
                            ? SHOT::E_ObjectiveFunctionDirection::Maximize
                            : SHOT::E_ObjectiveFunctionDirection::Minimize);
                    objective->add(std::make_shared<SHOT::QuadraticTerm>(isMaximize ? -1.0 : 1.0, var_x, var_x));
                    objective->add(std::make_shared<SHOT::LinearTerm>(isMaximize ? 6.0 : -4.0, var_x));
                    problem->add(objective);

                    return problem;
                },
                /*solve*/ true, mipSolver);

            auto reformulatedObjective
                = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction);

            if(!reformulatedObjective || reformulatedObjective->linearTerms.size() != 1
                || reformulatedObjective->direction != SHOT::E_ObjectiveFunctionDirection::Minimize)
            {
                std::cout << "  FAILED: reformulated quadratic objective is not a single-term minimize epigraph "
                             "objective.\n";
                passed = false;
            }

            // With partitioning disabled, the quadratic term stays inline on the epigraph-defining constraint
            // itself, so exactly one constraint (no separate square-term partition) should have been created.
            if(env->reformulatedProblem->numericConstraints.size() != 1)
            {
                std::cout << "  FAILED: expected exactly 1 epigraph constraint, found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, expected, "[" + solverName + "] quadratic " + dirName + " via epigraph constraint")
                && passed;
        }

        // ── Sub-test 4: nonlinear minimize objective (exp, convex) -> epigraph constraint ───────────
        // ── Sub-test 5: nonlinear maximize objective (log, concave) -> epigraph constraint ───────────
        // exp(x) is convex, so "minimize exp(x)" is a convex problem; log(x) is concave, so "maximize log(x)"
        // is a convex problem too ("minimize log(x)"/"maximize exp(x)" would both be nonconvex and are
        // deliberately not tested here).
        for(bool isMaximize : { false, true })
        {
            std::string dirName = isMaximize ? "maximize" : "minimize";
            std::string fnName = isMaximize ? "log" : "exp";
            std::cout << "\nSub-test: nonlinear " << dirName << " objective (" << fnName
                      << ") -> epigraph constraint\n";

            // maximize log(x), x in [0.1, 5] -> x=5, value log(5)
            // minimize exp(x), x in [0, 2]   -> x=0, value exp(0) = 1
            double lb = isMaximize ? 0.1 : 0.0;
            double ub = isMaximize ? 5.0 : 2.0;
            double expected = isMaximize ? std::log(5.0) : 1.0;

            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::EpigraphConstraint,
                [isMaximize, lb, ub](const std::shared_ptr<SHOT::Environment>& environment)
                {
                    auto problem = std::make_shared<SHOT::Problem>(environment);
                    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, lb, ub);
                    problem->add(SHOT::Variables({ var_x }));

                    auto nl_x = std::make_shared<SHOT::ExpressionVariable>(var_x);
                    SHOT::NonlinearExpressionPtr expr = isMaximize
                        ? std::static_pointer_cast<SHOT::NonlinearExpression>(
                              std::make_shared<SHOT::ExpressionLog>(nl_x))
                        : std::static_pointer_cast<SHOT::NonlinearExpression>(
                              std::make_shared<SHOT::ExpressionExp>(nl_x));
                    auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>(isMaximize
                            ? SHOT::E_ObjectiveFunctionDirection::Maximize
                            : SHOT::E_ObjectiveFunctionDirection::Minimize,
                        expr, 0.0);
                    problem->add(objective);

                    return problem;
                },
                /*solve*/ true, mipSolver);

            auto reformulatedObjective
                = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction);

            if(!reformulatedObjective || reformulatedObjective->linearTerms.size() != 1
                || reformulatedObjective->direction != SHOT::E_ObjectiveFunctionDirection::Minimize)
            {
                std::cout << "  FAILED: reformulated nonlinear objective is not a single-term minimize epigraph "
                             "objective.\n";
                passed = false;
            }

            // A plain (non-sum) nonlinear expression term needs no square/sum partitioning, so exactly one
            // constraint (the epigraph-defining one) should have been created.
            if(env->reformulatedProblem->numericConstraints.size() != 1)
            {
                std::cout << "  FAILED: expected exactly 1 epigraph constraint, found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, expected, "[" + solverName + "] nonlinear " + dirName + " via epigraph constraint")
                && passed;
        }

        // ── Sub-test 6: quadratic maximize objective, forced to stay a direct objective function ────
        std::cout << "\nSub-test 6: quadratic maximize objective stays a direct objective function\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::ObjectiveFunction,
                [](const std::shared_ptr<SHOT::Environment>& environment)
                {
                    auto problem = std::make_shared<SHOT::Problem>(environment);
                    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 2.0);
                    problem->add(SHOT::Variables({ var_x }));

                    auto objective = std::make_shared<SHOT::QuadraticObjectiveFunction>(
                        SHOT::E_ObjectiveFunctionDirection::Maximize);
                    objective->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, var_x, var_x));
                    objective->add(std::make_shared<SHOT::LinearTerm>(6.0, var_x));
                    problem->add(objective);

                    return problem;
                },
                /*solve*/ true, mipSolver);

            bool hasEpigraphConstraint = std::any_of(env->reformulatedProblem->numericConstraints.begin(),
                env->reformulatedProblem->numericConstraints.end(),
                [](auto& C) { return C->name == "shot_objconstr"; });

            if(hasEpigraphConstraint)
            {
                std::cout
                    << "  FAILED: an epigraph constraint was created despite EpigraphStrategy=ObjectiveFunction.\n";
                passed = false;
            }

            // With partitioning disabled, the quadratic term stays inline: the direct objective keeps its
            // native quadratic term and no partition constraint is created. (QuadraticObjectiveFunction derives
            // from LinearObjectiveFunction in this model hierarchy, so a dynamic_pointer_cast<LinearObjectiveFunction>
            // alone can't distinguish them — hasQuadraticTerms is the correct check.)
            if(!env->reformulatedProblem->objectiveFunction->properties.hasQuadraticTerms)
            {
                std::cout << "  FAILED: expected a direct objective function retaining its native quadratic "
                             "term.\n";
                passed = false;
            }

            if(env->reformulatedProblem->numericConstraints.size() != 0)
            {
                std::cout << "  FAILED: expected 0 constraints (no square-term partitioning), found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, 8.0, "[" + solverName + "] quadratic maximize via direct objective function")
                && passed;
        }

        // ── Sub-test 7: nonlinear (log) maximize objective, forced to stay a direct objective function
        std::cout << "\nSub-test 7: nonlinear maximize objective (log) stays a direct objective function\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::ObjectiveFunction,
                [](const std::shared_ptr<SHOT::Environment>& environment)
                {
                    auto problem = std::make_shared<SHOT::Problem>(environment);
                    auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.1, 5.0);
                    problem->add(SHOT::Variables({ var_x }));

                    auto nl_x = std::make_shared<SHOT::ExpressionVariable>(var_x);
                    auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>(
                        SHOT::E_ObjectiveFunctionDirection::Maximize, std::make_shared<SHOT::ExpressionLog>(nl_x), 0.0);
                    problem->add(objective);

                    return problem;
                },
                /*solve*/ true, mipSolver);

            if(env->reformulatedProblem->numericConstraints.size() != 0)
            {
                std::cout << "  FAILED: an epigraph constraint was created despite EpigraphStrategy=ObjectiveFunction ("
                          << env->reformulatedProblem->numericConstraints.size() << " constraints found).\n";
                passed = false;
            }

            // A plain log(x) term needs no sum-partitioning, so the direct objective stays a
            // NonlinearObjectiveFunction wrapping the (negated, since the original is a maximize objective)
            // nonlinear expression.
            auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::NonlinearObjectiveFunction>(
                env->reformulatedProblem->objectiveFunction);

            if(!reformulatedObjective || !reformulatedObjective->properties.hasNonlinearExpression)
            {
                std::cout << "  FAILED: expected a direct NonlinearObjectiveFunction wrapping the log expression.\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, std::log(5.0), "[" + solverName + "] nonlinear maximize via direct objective function")
                && passed;
        }

        // ── Sub-tests 8-9: mixed linear + quadratic + nonlinear objective -> epigraph constraint ────
        // minimize: (x^2 - 4x) + 2w + exp(z), x in [0,10], w in [0,3], z in [0,2]
        //   -> convex (x^2-4x convex, 2w affine, exp(z) convex); optimum x=2,w=0,z=0 -> -4 + 0 + 1 = -3
        // maximize: (-x^2 + 6x) + 4w + log(z), x in [0,2], w in [0,3], z in [1,5]
        //   -> concave (-x^2+6x concave, 4w affine, log(z) concave); optimum x=2,w=3,z=5 -> 8 + 12 + log(5)
        for(bool isMaximize : { false, true })
        {
            std::string dirName = isMaximize ? "maximize" : "minimize";
            std::cout << "\nSub-test: mixed linear+quadratic+nonlinear " << dirName
                      << " objective -> epigraph constraint\n";

            double expected = isMaximize ? (8.0 + 12.0 + std::log(5.0)) : (-4.0 + 0.0 + 1.0);

            auto buildMixed = [isMaximize](const std::shared_ptr<SHOT::Environment>& env)
            {
                auto problem = std::make_shared<SHOT::Problem>(env);
                auto var_x
                    = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, isMaximize ? 2.0 : 10.0);
                auto var_w = std::make_shared<SHOT::Variable>("w", SHOT::E_VariableType::Real, 0.0, 3.0);
                auto var_z = std::make_shared<SHOT::Variable>(
                    "z", SHOT::E_VariableType::Real, isMaximize ? 1.0 : 0.0, isMaximize ? 5.0 : 2.0);
                problem->add(SHOT::Variables({ var_x, var_w, var_z }));

                auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>(isMaximize
                        ? SHOT::E_ObjectiveFunctionDirection::Maximize
                        : SHOT::E_ObjectiveFunctionDirection::Minimize);
                objective->add(std::make_shared<SHOT::QuadraticTerm>(isMaximize ? -1.0 : 1.0, var_x, var_x));
                objective->add(std::make_shared<SHOT::LinearTerm>(isMaximize ? 6.0 : -4.0, var_x));
                objective->add(std::make_shared<SHOT::LinearTerm>(isMaximize ? 4.0 : 2.0, var_w));
                auto nl_z = std::make_shared<SHOT::ExpressionVariable>(var_z);
                objective->add(isMaximize ? std::static_pointer_cast<SHOT::NonlinearExpression>(
                                                std::make_shared<SHOT::ExpressionLog>(nl_z))
                                          : std::static_pointer_cast<SHOT::NonlinearExpression>(
                                                std::make_shared<SHOT::ExpressionExp>(nl_z)));
                problem->add(objective);

                return problem;
            };

            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::EpigraphConstraint, buildMixed, /*solve*/ true, mipSolver);

            auto reformulatedObjective
                = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction);

            if(!reformulatedObjective || reformulatedObjective->linearTerms.size() != 1
                || reformulatedObjective->direction != SHOT::E_ObjectiveFunctionDirection::Minimize)
            {
                std::cout << "  FAILED: reformulated mixed objective is not a single-term minimize epigraph "
                             "objective.\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, expected, "[" + solverName + "] mixed " + dirName + " via epigraph constraint")
                && passed;
        }

        // ── Sub-tests 10-11: mixed linear + quadratic + nonlinear objective, direct objective function
        for(bool isMaximize : { false, true })
        {
            std::string dirName = isMaximize ? "maximize" : "minimize";
            std::cout << "\nSub-test: mixed linear+quadratic+nonlinear " << dirName
                      << " objective stays a direct objective function\n";

            double expected = isMaximize ? (8.0 + 12.0 + std::log(5.0)) : (-4.0 + 0.0 + 1.0);

            auto buildMixed = [isMaximize](const std::shared_ptr<SHOT::Environment>& env)
            {
                auto problem = std::make_shared<SHOT::Problem>(env);
                auto var_x
                    = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, isMaximize ? 2.0 : 10.0);
                auto var_w = std::make_shared<SHOT::Variable>("w", SHOT::E_VariableType::Real, 0.0, 3.0);
                auto var_z = std::make_shared<SHOT::Variable>(
                    "z", SHOT::E_VariableType::Real, isMaximize ? 1.0 : 0.0, isMaximize ? 5.0 : 2.0);
                problem->add(SHOT::Variables({ var_x, var_w, var_z }));

                auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>(isMaximize
                        ? SHOT::E_ObjectiveFunctionDirection::Maximize
                        : SHOT::E_ObjectiveFunctionDirection::Minimize);
                objective->add(std::make_shared<SHOT::QuadraticTerm>(isMaximize ? -1.0 : 1.0, var_x, var_x));
                objective->add(std::make_shared<SHOT::LinearTerm>(isMaximize ? 6.0 : -4.0, var_x));
                objective->add(std::make_shared<SHOT::LinearTerm>(isMaximize ? 4.0 : 2.0, var_w));
                auto nl_z = std::make_shared<SHOT::ExpressionVariable>(var_z);
                objective->add(isMaximize ? std::static_pointer_cast<SHOT::NonlinearExpression>(
                                                std::make_shared<SHOT::ExpressionLog>(nl_z))
                                          : std::static_pointer_cast<SHOT::NonlinearExpression>(
                                                std::make_shared<SHOT::ExpressionExp>(nl_z)));
                problem->add(objective);

                return problem;
            };

            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::ObjectiveFunction, buildMixed, /*solve*/ true, mipSolver);

            bool hasEpigraphConstraint = std::any_of(env->reformulatedProblem->numericConstraints.begin(),
                env->reformulatedProblem->numericConstraints.end(),
                [](auto& C) { return C->name == "shot_objconstr"; });

            if(hasEpigraphConstraint)
            {
                std::cout
                    << "  FAILED: an epigraph constraint was created despite EpigraphStrategy=ObjectiveFunction.\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, expected, "[" + solverName + "] mixed " + dirName + " via direct objective function")
                && passed;
        }

        // ── Sub-test 12: EpigraphStrategy=Unchanged leaves a direct quadratic/nonlinear objective exactly as
        // given — no epigraph constraint is introduced. Unchanged and ObjectiveFunction give the same reformulation
        // of a direct objective, which sub-tests 6 and 7 solve, so this only checks the structure.
        for(bool isQuadratic : { true, false })
        {
            std::string kindName = isQuadratic ? "quadratic" : "nonlinear (log)";
            std::cout << "\nSub-test 12: " << kindName
                      << " maximize objective is left as a direct objective function by "
                         "EpigraphStrategy=Unchanged\n";

            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::Unchanged,
                [isQuadratic](const std::shared_ptr<SHOT::Environment>& environment)
                {
                    auto problem = std::make_shared<SHOT::Problem>(environment);

                    if(isQuadratic)
                    {
                        auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 2.0);
                        problem->add(SHOT::Variables({ var_x }));

                        auto objective = std::make_shared<SHOT::QuadraticObjectiveFunction>(
                            SHOT::E_ObjectiveFunctionDirection::Maximize);
                        objective->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, var_x, var_x));
                        objective->add(std::make_shared<SHOT::LinearTerm>(6.0, var_x));
                        problem->add(objective);
                    }
                    else
                    {
                        auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.1, 5.0);
                        problem->add(SHOT::Variables({ var_x }));

                        auto nl_x = std::make_shared<SHOT::ExpressionVariable>(var_x);
                        auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>(
                            SHOT::E_ObjectiveFunctionDirection::Maximize, std::make_shared<SHOT::ExpressionLog>(nl_x),
                            0.0);
                        problem->add(objective);
                    }

                    return problem;
                },
                /*solve*/ false, mipSolver);

            bool hasEpigraphConstraint = std::any_of(env->reformulatedProblem->numericConstraints.begin(),
                env->reformulatedProblem->numericConstraints.end(),
                [](auto& C) { return C->name == "shot_objconstr"; });

            if(hasEpigraphConstraint)
            {
                std::cout << "  FAILED: an epigraph constraint was created despite EpigraphStrategy=Unchanged.\n";
                passed = false;
            }

            if(isQuadratic)
            {
                // With partitioning disabled, the quadratic term stays inline (native).
                if(!env->reformulatedProblem->objectiveFunction->properties.hasQuadraticTerms)
                {
                    std::cout << "  FAILED: expected a direct objective function retaining its native quadratic "
                                 "term.\n";
                    passed = false;
                }
            }
            else
            {
                auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::NonlinearObjectiveFunction>(
                    env->reformulatedProblem->objectiveFunction);

                if(!reformulatedObjective || !reformulatedObjective->properties.hasNonlinearExpression)
                {
                    std::cout
                        << "  FAILED: expected a direct NonlinearObjectiveFunction wrapping the log expression.\n";
                    passed = false;
                }
            }
        }
    }

    return passed;
}

// Whether presolve has substituted the variable of an epigraph-shaped objective by its defining constraint
static bool IsObjectiveVariableSubstituted(const std::shared_ptr<SHOT::Environment>& env, int variableIndex)
{
    return (env->presolvedProblem && env->presolvedProblem->isEliminated(variableIndex));
}

// Presolve is not used, and nothing substituted, e.g., when the MIP solver solves a quadratic problem directly
static bool IsPresolveUsed(const std::shared_ptr<SHOT::Environment>& env)
{
    return (env->presolvedProblem && env->presolvedProblem != env->problem);
}

// Verifies the "anti-epigraph" direction: a linear objective that is a thin wrapper around an epigraph-style
// defining constraint (single objective variable, appearing linearly in exactly one nonlinear/quadratic
// constraint) should be folded back into a direct nonlinear/quadratic objective function, with the defining
// constraint removed — unless EpigraphStrategy=EpigraphConstraint explicitly asks to keep it as a constraint.
bool ModelTestAntiEpigraphReformulation()
{
    bool passed = true;

    // Every sub-test below runs once per MIP solver available in this build. Term partitioning is disabled by
    // default in SolveWithEpigraphStrategy, so the epigraph-defining constraint's quadratic term stays inline
    // (never pre-split into an auxiliary variable) and the anti-epigraph fold's pattern-match sees the same
    // structure regardless of solver.
    for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
    {
        std::cout << "\n===== MIP solver: " << solverName << " =====\n";

        // ── Sub-test 1: minimize z s.t. z >= exp(x), x in [0, 2] -> should fold to minimize exp(x), x=0 ─
        // exp(x) is convex, so "z >= exp(x)" is a convex epigraph constraint and "minimize exp(x)" is a convex
        // problem (log(x) is concave, which would make this nonconvex, so it is deliberately not used here).
        std::cout << "\nSub-test 1: anti-epigraph folds 'minimize z s.t. z >= exp(x)' into 'minimize exp(x)'\n";
        {
            auto buildProblem = [](const std::shared_ptr<SHOT::Environment>& env)
            {
                auto problem = std::make_shared<SHOT::Problem>(env);
                auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 2.0);
                auto var_z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -100.0, 100.0);
                problem->add(SHOT::Variables({ var_x, var_z }));

                auto objective
                    = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
                objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_z));
                problem->add(objective);

                // z - exp(x) >= 0  <=>  z >= exp(x)
                auto nl_x = std::make_shared<SHOT::ExpressionVariable>(var_x);
                auto constraint = std::make_shared<SHOT::NonlinearConstraint>("epidef", 0.0, SHOT_DBL_MAX);
                constraint->add(std::make_shared<SHOT::LinearTerm>(1.0, var_z));
                constraint->add(std::make_shared<SHOT::ExpressionNegate>(std::make_shared<SHOT::ExpressionExp>(nl_x)));
                problem->add(constraint);

                return problem;
            };

            double expected = 1.0;

            // ObjectiveFunction: the fold should happen, leaving a direct NonlinearObjectiveFunction and no
            // constraints.
            {
                auto [solver, env] = SolveWithEpigraphStrategy(
                    ES_ObjectiveEpigraphStrategy::ObjectiveFunction, buildProblem, /*solve*/ true, mipSolver);

                if(!IsObjectiveVariableSubstituted(env, 1))
                {
                    std::cout
                        << "  FAILED: anti-epigraph fold did not happen (the objective variable is not substituted).\n";
                    passed = false;
                }

                auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::NonlinearObjectiveFunction>(
                    env->reformulatedProblem->objectiveFunction);

                if(!reformulatedObjective || !reformulatedObjective->properties.hasNonlinearExpression)
                {
                    std::cout << "  FAILED: expected a direct NonlinearObjectiveFunction wrapping exp(x).\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 0)
                {
                    std::cout << "  FAILED: expected the defining constraint to be removed by the fold, found "
                              << env->reformulatedProblem->numericConstraints.size() << " constraint(s).\n";
                    passed = false;
                }

                passed = CheckSolvedObjective(env, expected,
                             "[" + solverName + "] anti-epigraph fold, EpigraphStrategy=ObjectiveFunction")
                    && passed;
            }

            // Unchanged and EpigraphConstraint: the fold should be skipped either way, keeping the objective as
            // "minimize z" and the defining constraint as-is (1 constraint) — Unchanged because it performs no
            // epigraph/anti-epigraph reformulation at all, EpigraphConstraint because that form is exactly what
            // the fold would undo.
            for(auto strategy :
                { ES_ObjectiveEpigraphStrategy::Unchanged, ES_ObjectiveEpigraphStrategy::EpigraphConstraint })
            {
                std::string strategyName
                    = strategy == ES_ObjectiveEpigraphStrategy::Unchanged ? "Unchanged" : "EpigraphConstraint";

                // Both strategies give the same problem for a linear objective, so it is solved once
                auto [solver, env] = SolveWithEpigraphStrategy(
                    strategy, buildProblem, strategy == ES_ObjectiveEpigraphStrategy::Unchanged, mipSolver);

                if(IsObjectiveVariableSubstituted(env, 1))
                {
                    std::cout << "  FAILED: anti-epigraph fold happened despite EpigraphStrategy=" << strategyName
                              << ".\n";
                    passed = false;
                }

                auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(
                    env->reformulatedProblem->objectiveFunction);

                if(!reformulatedObjective || reformulatedObjective->linearTerms.size() != 1
                    || reformulatedObjective->direction != SHOT::E_ObjectiveFunctionDirection::Minimize)
                {
                    std::cout << "  FAILED: expected the objective to remain 'minimize z' unchanged.\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 1)
                {
                    std::cout << "  FAILED: expected the defining constraint to remain (1 constraint), found "
                              << env->reformulatedProblem->numericConstraints.size() << ".\n";
                    passed = false;
                }

                if(strategy == ES_ObjectiveEpigraphStrategy::Unchanged)
                    passed
                        = CheckSolvedObjective(env, expected,
                              "[" + solverName + "] anti-epigraph kept as constraint, EpigraphStrategy=" + strategyName)
                        && passed;
            }
        }

        // ── Sub-test 2: maximize z s.t. z <= -x^2, x in [1, 3] -> should fold to maximize -x^2, x=1 ─────
        // -x^2 is concave, so "z <= -x^2" is a convex (hypograph) constraint and "maximize -x^2" is a convex
        // problem (x^2 is convex, which would make "maximize x^2" nonconvex, so it is deliberately not used
        // here).
        std::cout << "\nSub-test 2: anti-epigraph folds 'maximize z s.t. z <= -x^2' into 'maximize -x^2'\n";
        {
            auto buildProblem = [](const std::shared_ptr<SHOT::Environment>& env)
            {
                auto problem = std::make_shared<SHOT::Problem>(env);
                auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 1.0, 3.0);
                auto var_z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -100.0, 100.0);
                problem->add(SHOT::Variables({ var_x, var_z }));

                auto objective
                    = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Maximize);
                objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_z));
                problem->add(objective);

                // z - (-x^2) <= 0  <=>  z + x^2 <= 0  <=>  z <= -x^2
                auto constraint = std::make_shared<SHOT::QuadraticConstraint>("epidef", SHOT_DBL_MIN, 0.0);
                constraint->add(std::make_shared<SHOT::LinearTerm>(1.0, var_z));
                constraint->add(std::make_shared<SHOT::QuadraticTerm>(1.0, var_x, var_x));
                problem->add(constraint);

                return problem;
            };

            double expected = -1.0;

            // ObjectiveFunction: the fold should happen, leaving a direct native-quadratic objective (matches
            // ModelTestObjectiveEpigraphStrategy's sub-test 6 structure, which solves correctly on every solver).
            {
                auto [solver, env] = SolveWithEpigraphStrategy(
                    ES_ObjectiveEpigraphStrategy::ObjectiveFunction, buildProblem, /*solve*/ true, mipSolver);

                if(!IsObjectiveVariableSubstituted(env, 1))
                {
                    std::cout << "  FAILED: anti-epigraph fold did not happen for the quadratic case.\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 0)
                {
                    std::cout << "  FAILED: expected the defining constraint to be removed by the fold, found "
                              << env->reformulatedProblem->numericConstraints.size() << " constraint(s).\n";
                    passed = false;
                }

                passed = CheckSolvedObjective(env, expected, "[" + solverName + "] anti-epigraph fold, quadratic")
                    && passed;
            }

            // Unchanged: no reformulation, so the fold must not happen and the defining constraint (a native
            // maximize quadratic epigraph constraint) must remain.
            {
                auto [solver, env] = SolveWithEpigraphStrategy(
                    ES_ObjectiveEpigraphStrategy::Unchanged, buildProblem, /*solve*/ true, mipSolver);

                if(IsObjectiveVariableSubstituted(env, 1))
                {
                    std::cout << "  FAILED: anti-epigraph fold happened despite EpigraphStrategy=Unchanged.\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 1)
                {
                    std::cout << "  FAILED: expected the defining constraint to remain (1 constraint), found "
                              << env->reformulatedProblem->numericConstraints.size() << ".\n";
                    passed = false;
                }

                passed = CheckSolvedObjective(env, expected,
                             "[" + solverName + "] anti-epigraph kept as constraint, quadratic, Unchanged")
                    && passed;
            }
        }

        // ── Sub-test 3: minimize z s.t. z >= (x^2-4x) + 2w + exp(y) -> should fold to a direct mixed
        // linear+quadratic+nonlinear objective ────────────────────────────────────────────────────────
        // (x^2-4x) + 2w + exp(y) is convex (x^2-4x convex, 2w affine, exp(y) convex), so "z >= ..." is a convex
        // epigraph constraint and the folded-back objective is a convex minimization. x in [0,10], w in [0,3],
        // y in [0,2] -> optimum at x=2, w=0, y=0 -> -4 + 0 + 1 = -3.
        std::cout << "\nSub-test 3: anti-epigraph folds 'minimize z s.t. z >= (x^2-4x)+2w+exp(y)' into a direct mixed "
                     "linear+quadratic+nonlinear objective\n";
        {
            auto buildProblem = [](const std::shared_ptr<SHOT::Environment>& env)
            {
                auto problem = std::make_shared<SHOT::Problem>(env);
                auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 10.0);
                auto var_w = std::make_shared<SHOT::Variable>("w", SHOT::E_VariableType::Real, 0.0, 3.0);
                auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 2.0);
                auto var_z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -100.0, 200.0);
                problem->add(SHOT::Variables({ var_x, var_w, var_y, var_z }));

                auto objective
                    = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
                objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_z));
                problem->add(objective);

                // z - x^2 + 4x - 2w - exp(y) >= 0  <=>  z >= (x^2-4x) + 2w + exp(y)
                auto nl_y = std::make_shared<SHOT::ExpressionVariable>(var_y);
                auto constraint = std::make_shared<SHOT::NonlinearConstraint>("epidef", 0.0, SHOT_DBL_MAX);
                constraint->add(std::make_shared<SHOT::LinearTerm>(1.0, var_z));
                constraint->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, var_x, var_x));
                constraint->add(std::make_shared<SHOT::LinearTerm>(4.0, var_x));
                constraint->add(std::make_shared<SHOT::LinearTerm>(-2.0, var_w));
                constraint->add(std::make_shared<SHOT::ExpressionNegate>(std::make_shared<SHOT::ExpressionExp>(nl_y)));
                problem->add(constraint);

                return problem;
            };

            double expected = -4.0 + 0.0 + 1.0;

            // ObjectiveFunction: the fold should happen, leaving a direct NonlinearObjectiveFunction (mixing
            // quadratic, linear and nonlinear terms) and no constraints.
            {
                auto [solver, env] = SolveWithEpigraphStrategy(
                    ES_ObjectiveEpigraphStrategy::ObjectiveFunction, buildProblem, /*solve*/ true, mipSolver);

                if(!IsObjectiveVariableSubstituted(env, 3))
                {
                    std::cout << "  FAILED: anti-epigraph fold did not happen for the mixed-term case "
                                 "(the objective variable is not substituted).\n";
                    passed = false;
                }

                auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::NonlinearObjectiveFunction>(
                    env->reformulatedProblem->objectiveFunction);

                if(!reformulatedObjective || !reformulatedObjective->properties.hasNonlinearExpression
                    || !reformulatedObjective->properties.hasQuadraticTerms)
                {
                    std::cout << "  FAILED: expected a direct NonlinearObjectiveFunction with both quadratic and "
                                 "nonlinear parts.\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 0)
                {
                    std::cout << "  FAILED: expected the defining constraint to be removed by the fold, found "
                              << env->reformulatedProblem->numericConstraints.size() << " constraint(s).\n";
                    passed = false;
                }

                passed = CheckSolvedObjective(env, expected,
                             "[" + solverName + "] mixed-term anti-epigraph fold, EpigraphStrategy=ObjectiveFunction")
                    && passed;
            }

            // Unchanged and EpigraphConstraint: the fold should be skipped either way, keeping the objective as
            // "minimize z" and the defining constraint as-is (1 constraint).
            for(auto strategy :
                { ES_ObjectiveEpigraphStrategy::Unchanged, ES_ObjectiveEpigraphStrategy::EpigraphConstraint })
            {
                std::string strategyName
                    = strategy == ES_ObjectiveEpigraphStrategy::Unchanged ? "Unchanged" : "EpigraphConstraint";

                // Both strategies give the same problem for a linear objective, so it is solved once
                auto [solver, env] = SolveWithEpigraphStrategy(
                    strategy, buildProblem, strategy == ES_ObjectiveEpigraphStrategy::Unchanged, mipSolver);

                if(IsObjectiveVariableSubstituted(env, 3))
                {
                    std::cout << "  FAILED: anti-epigraph fold happened despite EpigraphStrategy=" << strategyName
                              << " for the mixed-term case.\n";
                    passed = false;
                }

                auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(
                    env->reformulatedProblem->objectiveFunction);

                if(!reformulatedObjective || reformulatedObjective->linearTerms.size() != 1
                    || reformulatedObjective->direction != SHOT::E_ObjectiveFunctionDirection::Minimize)
                {
                    std::cout << "  FAILED: expected the mixed-term objective to remain 'minimize z' unchanged.\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 1)
                {
                    std::cout << "  FAILED: expected the mixed-term defining constraint to remain (1 "
                                 "constraint), found "
                              << env->reformulatedProblem->numericConstraints.size() << ".\n";
                    passed = false;
                }

                if(strategy == ES_ObjectiveEpigraphStrategy::Unchanged)
                    passed = CheckSolvedObjective(env, expected,
                                 "[" + solverName + "] mixed-term anti-epigraph kept as constraint, EpigraphStrategy="
                                     + strategyName)
                        && passed;
            }
        }
    }

    return passed;
}

// Verifies Model.Reformulation.{Constraint,ObjectiveFunction}.Partition{Quadratic,Nonlinear}Terms: forcing
// partitioning (Always) vs disabling it (Never), for both the epigraph-constraint and direct-objective-function
// representations. Partitioning is what creates extra square-term/sum-term auxiliary constraints beyond the
// single defining constraint (epigraph) or none at all (direct); disabling it should always leave exactly the
// minimum: 1 constraint for epigraph form, 0 for direct form. The quadratic cases without partitioning are those of
// ModelTestObjectiveEpigraphStrategy, since SolveWithEpigraphStrategy disables partitioning.
bool ModelTestObjectivePartitioningStrategy()
{
    bool passed = true;

    auto buildQuadratic = [](const std::shared_ptr<SHOT::Environment>& env)
    {
        // maximize -x^2 + 6x, x in [0, 2] -> concave, convex problem, optimum at x=2, value 8
        auto problem = std::make_shared<SHOT::Problem>(env);
        auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 2.0);
        problem->add(SHOT::Variables({ var_x }));

        auto objective
            = std::make_shared<SHOT::QuadraticObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, var_x, var_x));
        objective->add(std::make_shared<SHOT::LinearTerm>(6.0, var_x));
        problem->add(objective);

        return problem;
    };
    const double quadraticExpected = 8.0;

    auto buildNonlinearSum = [](const std::shared_ptr<SHOT::Environment>& env)
    {
        // maximize log(x) + log(y), x, y in [1, 5] -> concave sum, convex problem, optimum at x=y=5
        auto problem = std::make_shared<SHOT::Problem>(env);
        auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 1.0, 5.0);
        auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 1.0, 5.0);
        problem->add(SHOT::Variables({ var_x, var_y }));

        auto nl_x = std::make_shared<SHOT::ExpressionVariable>(var_x);
        auto nl_y = std::make_shared<SHOT::ExpressionVariable>(var_y);
        SHOT::NonlinearExpressions terms;
        terms.add(std::make_shared<SHOT::ExpressionLog>(nl_x));
        terms.add(std::make_shared<SHOT::ExpressionLog>(nl_y));
        auto sum = std::make_shared<SHOT::ExpressionSum>(terms);

        auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>(
            SHOT::E_ObjectiveFunctionDirection::Maximize, sum, 0.0);
        problem->add(objective);

        return problem;
    };
    const double nonlinearSumExpected = 2.0 * std::log(5.0);

    auto setPartitioning
        = [](const std::string& settingName, ES_PartitionNonlinearSums strategy) -> std::function<void(SHOT::Solver&)>
    {
        return [settingName, strategy](SHOT::Solver& solver)
        { solver.updateSetting(settingName, static_cast<int>(strategy)); };
    };

    // Every sub-test below runs once per MIP solver available in this build.
    for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
    {
        std::cout << "\n===== MIP solver: " << solverName << " =====\n";

        // ── Quadratic, epigraph constraint, partitioning forced ─────────────────────────────────────
        std::cout << "\nSub-test: quadratic epigraph constraint, Constraint.PartitionQuadraticTerms=Always\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::EpigraphConstraint,
                buildQuadratic, /*solve*/ true, mipSolver,
                setPartitioning(
                    "Model.Reformulation.Constraint.PartitionQuadraticTerms", ES_PartitionNonlinearSums::Always));

            if(env->reformulatedProblem->numericConstraints.size() != 2)
            {
                std::cout << "  FAILED: expected 2 constraints (epigraph + square-term partition), found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, quadraticExpected, "[" + solverName + "] quadratic epigraph, partitioning forced")
                && passed;
        }

        // ── Quadratic, direct objective function, partitioning forced ───────────────────────────────
        std::cout
            << "\nSub-test: quadratic direct objective function, ObjectiveFunction.PartitionQuadraticTerms=Always\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::ObjectiveFunction,
                buildQuadratic, /*solve*/ true, mipSolver,
                setPartitioning("Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms",
                    ES_PartitionNonlinearSums::Always));

            // Gurobi, Cplex and SCIP support native convex quadratic objectives, so for a convex problem
            // TaskReformulateProblem::reformulateObjectiveFunction takes a dedicated shortcut
            // (useConvexQuadraticObjective) that copies the quadratic objective straight through — it never
            // consults PartitionQuadraticTerms at all, so "Always" is a no-op there. Cbc/HiGHS lack that native
            // support and fall through to the generic path, which does respect the setting.
            auto capabilities = getMIPSolverCapabilities(mipSolver);
            bool solverBypassesObjectivePartitioning = capabilities && capabilities->convexQuadraticObjective;

            if(solverBypassesObjectivePartitioning)
            {
                if(!env->reformulatedProblem->objectiveFunction->properties.hasQuadraticTerms)
                {
                    std::cout << "  FAILED: expected the quadratic term to stay native (PartitionQuadraticTerms "
                                 "is bypassed for this solver's convex quadratic objective support).\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 0)
                {
                    std::cout << "  FAILED: expected exactly 0 constraints (no partitioning applied), found "
                              << env->reformulatedProblem->numericConstraints.size() << ".\n";
                    passed = false;
                }
            }
            else
            {
                auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(
                    env->reformulatedProblem->objectiveFunction);

                if(!reformulatedObjective || reformulatedObjective->linearTerms.size() != 2)
                {
                    std::cout << "  FAILED: expected a 2-term direct LinearObjectiveFunction (quadratic term "
                                 "partitioned away).\n";
                    passed = false;
                }

                if(env->reformulatedProblem->numericConstraints.size() != 1)
                {
                    std::cout << "  FAILED: expected exactly 1 constraint (square-term partition), found "
                              << env->reformulatedProblem->numericConstraints.size() << ".\n";
                    passed = false;
                }
            }

            passed = CheckSolvedObjective(
                         env, quadraticExpected, "[" + solverName + "] quadratic direct, partitioning forced")
                && passed;
        }

        // ── Nonlinear sum, epigraph constraint, partitioning forced ─────────────────────────────────
        std::cout << "\nSub-test: nonlinear sum epigraph constraint, Constraint.PartitionNonlinearTerms=Always\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::EpigraphConstraint,
                buildNonlinearSum, /*solve*/ true, mipSolver,
                setPartitioning(
                    "Model.Reformulation.Constraint.PartitionNonlinearTerms", ES_PartitionNonlinearSums::Always));

            // Each of the 2 summands gets its own auxiliary variable + constraint, plus the epigraph-defining
            // constraint itself: 3 constraints in total.
            if(env->reformulatedProblem->numericConstraints.size() != 3)
            {
                std::cout << "  FAILED: expected 3 constraints (epigraph + 2 sum-term partitions), found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, nonlinearSumExpected, "[" + solverName + "] nonlinear sum epigraph, partitioning forced")
                && passed;
        }

        // ── Nonlinear sum, epigraph constraint, partitioning disabled -> exactly 1 constraint ────────
        std::cout << "\nSub-test: nonlinear sum epigraph constraint, Constraint.PartitionNonlinearTerms=Never\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::EpigraphConstraint,
                buildNonlinearSum, /*solve*/ true, mipSolver,
                setPartitioning(
                    "Model.Reformulation.Constraint.PartitionNonlinearTerms", ES_PartitionNonlinearSums::Never));

            if(env->reformulatedProblem->numericConstraints.size() != 1)
            {
                std::cout << "  FAILED: expected exactly 1 constraint (epigraph only, no partitioning), found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(env, nonlinearSumExpected,
                         "[" + solverName + "] nonlinear sum epigraph, partitioning disabled")
                && passed;
        }

        // ── Nonlinear sum, direct objective function, partitioning forced ───────────────────────────
        std::cout << "\nSub-test: nonlinear sum direct objective function, "
                     "ObjectiveFunction.PartitionNonlinearTerms=Always\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::ObjectiveFunction,
                buildNonlinearSum, /*solve*/ true, mipSolver,
                setPartitioning("Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms",
                    ES_PartitionNonlinearSums::Always));

            // Each of the 2 summands gets its own auxiliary variable + constraint, and (no epigraph here) the
            // objective becomes a direct 2-term LinearObjectiveFunction referencing both auxiliary variables.
            auto reformulatedObjective
                = std::dynamic_pointer_cast<SHOT::LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction);

            if(!reformulatedObjective || reformulatedObjective->linearTerms.size() != 2)
            {
                std::cout << "  FAILED: expected a 2-term direct LinearObjectiveFunction (sum terms partitioned "
                             "away).\n";
                passed = false;
            }

            if(env->reformulatedProblem->numericConstraints.size() != 2)
            {
                std::cout << "  FAILED: expected 2 constraints (one per sum-term partition), found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, nonlinearSumExpected, "[" + solverName + "] nonlinear sum direct, partitioning forced")
                && passed;
        }

        // ── Nonlinear sum, direct objective function, partitioning disabled -> exactly 0 constraints ─
        std::cout << "\nSub-test: nonlinear sum direct objective function, "
                     "ObjectiveFunction.PartitionNonlinearTerms=Never\n";
        {
            auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::ObjectiveFunction,
                buildNonlinearSum, /*solve*/ true, mipSolver,
                setPartitioning(
                    "Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms", ES_PartitionNonlinearSums::Never));

            auto reformulatedObjective = std::dynamic_pointer_cast<SHOT::NonlinearObjectiveFunction>(
                env->reformulatedProblem->objectiveFunction);

            if(!reformulatedObjective || !reformulatedObjective->properties.hasNonlinearExpression)
            {
                std::cout << "  FAILED: expected the sum to stay in a direct NonlinearObjectiveFunction.\n";
                passed = false;
            }

            if(env->reformulatedProblem->numericConstraints.size() != 0)
            {
                std::cout << "  FAILED: expected exactly 0 constraints (no partitioning, no epigraph), found "
                          << env->reformulatedProblem->numericConstraints.size() << ".\n";
                passed = false;
            }

            passed = CheckSolvedObjective(
                         env, nonlinearSumExpected, "[" + solverName + "] nonlinear sum direct, partitioning disabled")
                && passed;
        }
    }

    return passed;
}

// Verifies SHOT::SignomialElement::getBounds() (forward: the bound of variable^power, given the variable's own
// bound) and ::tightenBounds() (reverse: given a target bound for variable^power, tighten the variable's own
// bound) directly, for a range of integer, negative, and fractional powers -- both on domains that cross zero
// and ones that don't.
bool ModelTestSignomialElementBounds()
{
    bool passed = true;
    constexpr double tolerance = 1e-6;

    auto makeVariable = [](double lb, double ub)
    { return std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, lb, ub); };

    auto checkInterval
        = [&passed](const std::string& description, SHOT::Interval actual, double expectedLower, double expectedUpper)
    {
        std::cout << "  " << description << ": [" << actual.l() << ", " << actual.u() << "] (expected ["
                  << expectedLower << ", " << expectedUpper << "])\n";

        if(std::abs(actual.l() - expectedLower) > tolerance || std::abs(actual.u() - expectedUpper) > tolerance)
        {
            std::cout << "  FAILED: " << description << " did not match the expected interval.\n";
            passed = false;
        }
    };

    // ── getBounds(): forward bound of variable^power ────────────────────────────────────────────────
    std::cout << "\nSub-test: SignomialElement::getBounds() (forward: variable^power)\n";
    {
        struct Case
        {
            std::string description;
            double lb, ub, power, expectedLower, expectedUpper;
        };

        std::vector<Case> cases = {
            { "power=2 (even), domain crosses zero: x in [-3,4]", -3.0, 4.0, 2.0, 0.0, 16.0 },
            { "power=2 (even), positive-only domain: x in [2,5]", 2.0, 5.0, 2.0, 4.0, 25.0 },
            { "power=2 (even), negative-only domain: x in [-5,-2]", -5.0, -2.0, 2.0, 4.0, 25.0 },
            { "power=3 (odd), domain crosses zero: x in [-3,4]", -3.0, 4.0, 3.0, -27.0, 64.0 },
            { "power=3 (odd), negative-only domain: x in [-4,-2]", -4.0, -2.0, 3.0, -64.0, -8.0 },
            { "power=4 (even), domain crosses zero: x in [-3,2]", -3.0, 2.0, 4.0, 0.0, 81.0 },
            { "power=5 (odd), domain crosses zero: x in [-2,3]", -2.0, 3.0, 5.0, -32.0, 243.0 },
            { "power=-1, positive-only domain: x in [2,4]", 2.0, 4.0, -1.0, 0.25, 0.5 },
            { "power=0.5 (sqrt), positive-only domain: x in [4,9]", 4.0, 9.0, 0.5, 2.0, 3.0 },
            { "power=1.5, positive-only domain: x in [1,4]", 1.0, 4.0, 1.5, 1.0, 8.0 },
        };

        for(auto& C : cases)
        {
            auto variable = makeVariable(C.lb, C.ub);
            SHOT::SignomialElement element(variable, C.power);
            checkInterval(C.description, element.getBounds(), C.expectedLower, C.expectedUpper);
        }
    }

    // ── getBounds() over domains that are not strictly positive ────────────────────────────────────
    // The usual signomial results assume a positive base, and the code used to force one by raising the lower
    // bound to a small positive number whenever it was not. On a wholly negative domain that produced a
    // reversed interval and, for x^-2, a lower bound of 1 where the true minimum is 0.04 -- an unsound bound
    // that removed the optimum from the feasible region. An integer power is perfectly well defined for a
    // negative base; a non-integer one is not, and a negative power is unbounded around zero.
    std::cout << "\nSub-test: SignomialElement::getBounds() over domains that are not strictly positive\n";
    {
        // A negative power is unbounded only at the end of the domain nearest zero, so a domain lying on one
        // side of zero keeps a bound at its other end. A domain with values on both sides gives a disconnected
        // range whose interval hull is everything.
        struct Case
        {
            std::string description;
            double lb, ub, power;
            bool lowerUnbounded, upperUnbounded;
            double expectedLower, expectedUpper;
        };

        std::vector<Case> cases = {
            { "power=-1 (odd), negative-only domain: x in [-5,-1]", -5.0, -1.0, -1.0, false, false, -1.0, -0.2 },
            { "power=-2 (even), negative-only domain: x in [-5,-1]", -5.0, -1.0, -2.0, false, false, 0.04, 1.0 },
            { "power=-3 (odd), negative-only domain: x in [-5,-1]", -5.0, -1.0, -3.0, false, false, -1.0, -0.008 },
            { "power=2 (even), negative-only domain: x in [-5,-1]", -5.0, -1.0, 2.0, false, false, 1.0, 25.0 },
            { "power=0.5, domain reaching zero: x in [0,4]", 0.0, 4.0, 0.5, false, false, 0.0, 2.0 },
            { "power=-1, domain reaching zero from above: x in [0,4]", 0.0, 4.0, -1.0, false, true, 0.25, 0.0 },
            { "power=-0.5, domain reaching zero from above: x in [0,4]", 0.0, 4.0, -0.5, false, true, 0.5, 0.0 },
            { "power=-1 (odd), domain reaching zero from below: x in [-4,0]", -4.0, 0.0, -1.0, true, false, 0.0,
                -0.25 },
            { "power=-2 (even), domain reaching zero from below: x in [-4,0]", -4.0, 0.0, -2.0, false, true, 0.0625,
                0.0 },
            { "power=-1, domain crossing zero: x in [-2,3]", -2.0, 3.0, -1.0, true, true, 0.0, 0.0 },
            { "power=-2, domain crossing zero: x in [-2,3]", -2.0, 3.0, -2.0, true, true, 0.0, 0.0 },
            { "power=0.5, negative-only domain (no real value): x in [-4,-1]", -4.0, -1.0, 0.5, true, true, 0.0, 0.0 },
        };

        for(auto& C : cases)
        {
            auto variable = makeVariable(C.lb, C.ub);
            SHOT::SignomialElement element(variable, C.power);
            auto bounds = element.getBounds();

            std::cout << "  " << C.description << ": [" << bounds.l() << ", " << bounds.u() << "] (expected ["
                      << (C.lowerUnbounded ? "unbounded" : std::to_string(C.expectedLower)) << ", "
                      << (C.upperUnbounded ? "unbounded" : std::to_string(C.expectedUpper)) << "])\n";

            bool lowerOk = C.lowerUnbounded ? (bounds.l() <= SHOT_DBL_MIN)
                                            : (std::abs(bounds.l() - C.expectedLower) <= tolerance);
            bool upperOk = C.upperUnbounded ? (bounds.u() >= SHOT_DBL_MAX)
                                            : (std::abs(bounds.u() - C.expectedUpper) <= tolerance);

            if(!lowerOk || !upperOk)
            {
                std::cout << "  FAILED: " << C.description << " did not match the expected interval.\n";
                passed = false;
            }
        }
    }

    // ── getBounds() must enclose every value the expression actually takes ──────────────────────────
    // Tightness is checked above; this checks the property that actually matters for correctness, since a
    // bound that excludes attainable values silently removes feasible points from the problem.
    std::cout << "\nSub-test: SignomialElement::getBounds() encloses the values sampled from its domain\n";
    {
        std::vector<std::pair<double, double>> domains = { { -5.0, -1.0 }, { 1.0, 5.0 }, { -2.0, 3.0 }, { 0.0, 4.0 } };
        std::vector<double> powers = { -3.0, -2.0, -1.0, -0.5, 0.5, 2.0, 3.0 };

        int checkedCases = 0;

        for(auto& [lb, ub] : domains)
        {
            for(double power : powers)
            {
                auto variable = makeVariable(lb, ub);
                SHOT::SignomialElement element(variable, power);
                auto bounds = element.getBounds();

                constexpr int numberOfSamples = 501;
                bool anySampleOutside = false;
                double worstSample = 0.0;
                double intpart = 0.0;
                bool isIntegerPower = (std::modf(power, &intpart) == 0.0);

                for(int i = 0; i < numberOfSamples; i++)
                {
                    double x = lb + (ub - lb) * i / (numberOfSamples - 1);

                    // Skip points where the expression has no real value
                    if(x == 0.0 && power < 0.0)
                        continue;

                    if(x < 0.0 && !isIntegerPower)
                        continue;

                    double value = std::pow(x, power);

                    if(!std::isfinite(value))
                        continue;

                    if(value < bounds.l() - 1e-9 || value > bounds.u() + 1e-9)
                    {
                        anySampleOutside = true;
                        worstSample = value;
                    }
                }

                checkedCases++;

                if(anySampleOutside)
                {
                    std::cout << "  FAILED: x^" << power << " over [" << lb << "," << ub << "] gives bounds ["
                              << bounds.l() << ", " << bounds.u() << "], which exclude the attainable value "
                              << worstSample << ".\n";
                    passed = false;
                }
            }
        }

        std::cout << "  " << checkedCases << " power/domain combinations checked for enclosure.\n";
    }

    // ── tightenBounds(): reverse -- given a target bound for variable^power, tighten variable itself ─
    std::cout << "\nSub-test: SignomialElement::tightenBounds() (reverse: variable from a variable^power bound)\n";
    {
        struct Case
        {
            std::string description;
            double initialLb, initialUb, power, targetLower, targetUpper, expectedLower, expectedUpper;
        };

        double root2 = std::sqrt(2.0);

        std::vector<Case> cases = {
            // An odd power preserves the sign, so the signed root is the right back-propagation, also when the
            // target bound crosses zero (not clamped to non-negative)
            { "power=3 (odd), target crosses zero: x^3 in [-27,8]", -100.0, 100.0, 3.0, -27.0, 8.0, -3.0, 2.0 },
            { "power=5 (odd), target crosses zero: x^5 in [-32,243]", -100.0, 100.0, 5.0, -32.0, 243.0, -2.0, 3.0 },
            { "power=3 (odd), one-sided target: x^3 in [1,8], x in [-5,5]", -5.0, 5.0, 3.0, 1.0, 8.0, 1.0, 2.0 },
            // An even power discards the sign, so a value bound only restricts the magnitude: x^2 in [0,2] means
            // x in [-sqrt(2), sqrt(2)], not [0, sqrt(2)]. Taking the signed root raised the lower bound to zero and
            // cut away every negative base, which made minimizing x subject to x^2/z <= y over x in [-5,5], y in
            // [0,1], z in [1,2] return 0 instead of -sqrt(2). A domain on one side of zero still resolves the sign,
            // so the lower value bound is kept there, and a domain on both sides keeps the hull of both branches.
            { "power=2 (even), x^2 in [0,2], x in [-5,5]", -5.0, 5.0, 2.0, 0.0, 2.0, -root2, root2 },
            { "power=2 (even), x^2 in [0,2], x in [-1,5]", -1.0, 5.0, 2.0, 0.0, 2.0, -1.0, root2 },
            { "power=2 (even), x^2 in [0,2], x in [0,5]", 0.0, 5.0, 2.0, 0.0, 2.0, 0.0, root2 },
            { "power=4 (even), x^4 in [0,16], x in [-5,5]", -5.0, 5.0, 4.0, 0.0, 16.0, -2.0, 2.0 },
            { "power=2 (even), non-negative domain: x^2 in [4,16]", 0.0, 100.0, 2.0, 4.0, 16.0, 2.0, 4.0 },
            { "power=2 (even), negative domain: x^2 in [4,16], x in [-10,0]", -10.0, 0.0, 2.0, 4.0, 16.0, -4.0, -2.0 },
            { "power=2 (even), both branches: x^2 in [4,16], x in [-10,10]", -10.0, 10.0, 2.0, 4.0, 16.0, -4.0, 4.0 },
            { "power=4 (even), non-negative domain: x^4 in [16,81]", 0.0, 100.0, 4.0, 16.0, 81.0, 2.0, 3.0 },
            { "power=-1, target x^-1 in [0.25,0.5]", 1.0, 10.0, -1.0, 0.25, 0.5, 2.0, 4.0 },
            { "power=0.5 (sqrt), target sqrt(x) in [2,3]", 0.0, 100.0, 0.5, 2.0, 3.0, 4.0, 9.0 },
        };

        for(auto& C : cases)
        {
            auto variable = makeVariable(C.initialLb, C.initialUb);
            SHOT::SignomialElement element(variable, C.power);
            element.tightenBounds(SHOT::Interval(C.targetLower, C.targetUpper));
            checkInterval(C.description, SHOT::Interval(variable->lowerBound, variable->upperBound), C.expectedLower,
                C.expectedUpper);
        }
    }

    return passed;
}

// Verifies bound computation for LinearTerm, QuadraticTerm, and a representative set of NonlinearExpression
// subclasses -- complementing ModelTestSignomialElementBounds's coverage of SignomialElement.
bool ModelTestTermAndExpressionBounds()
{
    bool passed = true;
    constexpr double tolerance = 1e-6;

    std::unique_ptr<Solver> solver = createTestSolver();
    auto env = solver->getEnvironment();

    // A variable's index is its position in the problem it belongs to, and the sub-tests below evaluate terms
    // against interval vectors they build by hand. Give each variable a problem of its own, padded so that the
    // variable lands on the position the surrounding interval vector expects it at.
    auto makeVariable = [&env](double lb, double ub, int index = 0)
    {
        auto problem = std::make_shared<SHOT::Problem>(env);

        for(int i = 0; i < index; i++)
            problem->add(
                std::make_shared<SHOT::Variable>("pad_" + std::to_string(i), SHOT::E_VariableType::Real, 0.0, 0.0));

        auto variable = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, lb, ub);
        problem->add(variable);

        return variable;
    };

    auto checkInterval
        = [&passed](const std::string& description, SHOT::Interval actual, double expectedLower, double expectedUpper)
    {
        std::cout << "  " << description << ": [" << actual.l() << ", " << actual.u() << "] (expected ["
                  << expectedLower << ", " << expectedUpper << "])\n";

        if(std::abs(actual.l() - expectedLower) > tolerance || std::abs(actual.u() - expectedUpper) > tolerance)
        {
            std::cout << "  FAILED: " << description << " did not match the expected interval.\n";
            passed = false;
        }
    };

    // ── LinearTerm: coefficient * variable ───────────────────────────────────────────────────────────
    std::cout << "\nSub-test: LinearTerm bounds (coefficient * variable)\n";
    {
        struct Case
        {
            std::string description;
            double coefficient, lb, ub, expectedLower, expectedUpper;
        };

        std::vector<Case> cases = {
            { "positive coefficient: 3*x, x in [-2,5]", 3.0, -2.0, 5.0, -6.0, 15.0 },
            { "negative coefficient, domain crosses zero: -2*x, x in [-2,5]", -2.0, -2.0, 5.0, -10.0, 4.0 },
            { "negative coefficient, positive-only domain: -2*x, x in [1,5]", -2.0, 1.0, 5.0, -10.0, -2.0 },
        };

        for(auto& C : cases)
        {
            auto variable = makeVariable(C.lb, C.ub);
            SHOT::LinearTerm term(C.coefficient, variable);
            SHOT::IntervalVector intervalVector = { variable->getBound() };
            checkInterval(C.description, term.calculate(intervalVector), C.expectedLower, C.expectedUpper);
        }
    }

    // ── QuadraticTerm: coefficient * variable1 * variable2 (square when variable1 == variable2) ──────
    std::cout << "\nSub-test: QuadraticTerm bounds (coefficient * variable1 * variable2)\n";
    {
        // Square term, domain crosses zero: coefficient * x^2, x in [-3,4].
        {
            auto var_x = makeVariable(-3.0, 4.0, 0);
            SHOT::QuadraticTerm term(1.0, var_x, var_x);
            SHOT::IntervalVector intervalVector = { var_x->getBound() };
            checkInterval(
                "square term, positive coefficient: x^2, x in [-3,4]", term.calculate(intervalVector), 0.0, 16.0);
        }
        {
            auto var_x = makeVariable(-3.0, 4.0, 0);
            SHOT::QuadraticTerm term(-2.0, var_x, var_x);
            SHOT::IntervalVector intervalVector = { var_x->getBound() };
            checkInterval(
                "square term, negative coefficient: -2*x^2, x in [-3,4]", term.calculate(intervalVector), -32.0, 0.0);
        }

        // Bilinear terms: coefficient * x * y, x and y distinct variables at indexes 0 and 1
        {
            auto var_x = makeVariable(1.0, 3.0, 0);
            auto var_y = makeVariable(2.0, 4.0, 1);
            SHOT::QuadraticTerm term(1.0, var_x, var_y);
            SHOT::IntervalVector intervalVector = { var_x->getBound(), var_y->getBound() };
            checkInterval("bilinear term, both positive domains: x*y, x in [1,3], y in [2,4]",
                term.calculate(intervalVector), 2.0, 12.0);
        }
        {
            auto var_x = makeVariable(-2.0, 3.0, 0);
            auto var_y = makeVariable(1.0, 4.0, 1);
            SHOT::QuadraticTerm term(1.0, var_x, var_y);
            SHOT::IntervalVector intervalVector = { var_x->getBound(), var_y->getBound() };
            checkInterval("bilinear term, one domain crosses zero: x*y, x in [-2,3], y in [1,4]",
                term.calculate(intervalVector), -8.0, 12.0);
        }
        {
            auto var_x = makeVariable(1.0, 3.0, 0);
            auto var_y = makeVariable(2.0, 4.0, 1);
            SHOT::QuadraticTerm term(-1.0, var_x, var_y);
            SHOT::IntervalVector intervalVector = { var_x->getBound(), var_y->getBound() };
            checkInterval("bilinear term, negative coefficient: -1*x*y, x in [1,3], y in [2,4]",
                term.calculate(intervalVector), -12.0, -2.0);
        }
    }

    // ── MonomialTerm: coefficient * variable1 * variable2 * ... (each variable implicitly to the power 1) ────
    std::cout << "\nSub-test: MonomialTerm bounds (coefficient * variable1 * variable2 * ...)\n";
    {
        {
            auto var_x = makeVariable(1.0, 3.0, 0);
            auto var_y = makeVariable(2.0, 4.0, 1);
            SHOT::MonomialTerm term(2.0, SHOT::Variables { var_x, var_y });
            SHOT::IntervalVector intervalVector = { var_x->getBound(), var_y->getBound() };
            checkInterval("two variables, both positive domains: 2*x*y, x in [1,3], y in [2,4]",
                term.calculate(intervalVector), 4.0, 24.0);
        }
        {
            auto var_x = makeVariable(-2.0, 3.0, 0);
            auto var_y = makeVariable(1.0, 2.0, 1);
            auto var_z = makeVariable(-1.0, 4.0, 2);
            SHOT::MonomialTerm term(1.0, SHOT::Variables { var_x, var_y, var_z });
            SHOT::IntervalVector intervalVector = { var_x->getBound(), var_y->getBound(), var_z->getBound() };
            checkInterval("three variables, mixed-sign domains: x*y*z, x in [-2,3], y in [1,2], z in [-1,4]",
                term.calculate(intervalVector), -16.0, 24.0);
        }
        {
            auto var_x = makeVariable(1.0, 3.0, 0);
            auto var_y = makeVariable(2.0, 4.0, 1);
            SHOT::MonomialTerm term(-1.0, SHOT::Variables { var_x, var_y });
            SHOT::IntervalVector intervalVector = { var_x->getBound(), var_y->getBound() };
            checkInterval(
                "negative coefficient: -1*x*y, x in [1,3], y in [2,4]", term.calculate(intervalVector), -12.0, -2.0);
        }
    }

    // ── SignomialTerm: coefficient * product of variable^power elements ─────────────────────────────
    // Complements ModelTestSignomialElementBounds's per-element coverage by combining several elements (with
    // different powers) into a single term, the way a real signomial expression like x^3*y^2 would appear.
    std::cout << "\nSub-test: SignomialTerm bounds (coefficient * product of variable^power elements)\n";
    {
        {
            auto var_e = makeVariable(-2.0, 1.0, 0);
            auto var_f = makeVariable(1.0, 2.0, 1);
            SHOT::SignomialElements elements = { std::make_shared<SHOT::SignomialElement>(var_e, 3.0),
                std::make_shared<SHOT::SignomialElement>(var_f, 2.0) };
            SHOT::SignomialTerm term(1.0, elements);
            SHOT::IntervalVector intervalVector = { var_e->getBound(), var_f->getBound() };
            checkInterval("e^3 * f^2, e in [-2,1] (odd power), f in [1,2] (even power)", term.calculate(intervalVector),
                -32.0, 4.0);
        }
        {
            auto var_e = makeVariable(-2.0, 1.0, 0);
            auto var_f = makeVariable(1.0, 2.0, 1);
            SHOT::SignomialElements elements = { std::make_shared<SHOT::SignomialElement>(var_e, 3.0),
                std::make_shared<SHOT::SignomialElement>(var_f, 2.0) };
            SHOT::SignomialTerm term(-1.0, elements);
            SHOT::IntervalVector intervalVector = { var_e->getBound(), var_f->getBound() };
            checkInterval(
                "negative coefficient: -1 * e^3 * f^2, same domains", term.calculate(intervalVector), -4.0, 32.0);
        }
    }

    // ── NonlinearExpressions: getBounds() (forward) and tightenBounds() (reverse), where supported ───
    std::cout << "\nSub-test: NonlinearExpression bounds (Exp, Log, SquareRoot, Square, Invert, Negate)\n";
    {
        struct Case
        {
            std::string description;
            std::function<SHOT::NonlinearExpressionPtr(SHOT::VariablePtr)> build;
            double lb, ub;
            double expectedLower, expectedUpper;
            // For the reverse (tightenBounds) check: the initial (wide) variable domain to tighten from.
            double tightenFromLb, tightenFromUb;
        };

        std::vector<Case> cases = {
            { "exp(x), x in [0,2]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionExp>(std::make_shared<SHOT::ExpressionVariable>(v)); }, 0.0,
                2.0, 1.0, std::exp(2.0), -10.0, 10.0 },
            { "log(x), x in [1,10]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionLog>(std::make_shared<SHOT::ExpressionVariable>(v)); }, 1.0,
                10.0, 0.0, std::log(10.0), 0.001, 1000.0 },
            { "sqrt(x), x in [4,9]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionSquareRoot>(std::make_shared<SHOT::ExpressionVariable>(v)); },
                4.0, 9.0, 2.0, 3.0, 0.0, 100.0 },
            { "1/x, x in [2,4]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionInvert>(std::make_shared<SHOT::ExpressionVariable>(v)); },
                2.0, 4.0, 0.25, 0.5, 1.0, 10.0 },
            { "-x, x in [-3,4]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionNegate>(std::make_shared<SHOT::ExpressionVariable>(v)); },
                -3.0, 4.0, -4.0, 3.0, -100.0, 100.0 },
        };

        for(auto& C : cases)
        {
            // Forward: getBounds() from the expression's own (tight) domain.
            auto forwardVariable = makeVariable(C.lb, C.ub);
            auto forwardExpression = C.build(forwardVariable);
            checkInterval("forward " + C.description, forwardExpression->getBounds(), C.expectedLower, C.expectedUpper);

            // Reverse: tightenBounds() from a wide domain down to the same expected variable range.
            auto reverseVariable = makeVariable(C.tightenFromLb, C.tightenFromUb);
            auto reverseExpression = C.build(reverseVariable);
            reverseExpression->tightenBounds(SHOT::Interval(C.expectedLower, C.expectedUpper));
            checkInterval("reverse " + C.description,
                SHOT::Interval(reverseVariable->lowerBound, reverseVariable->upperBound), C.lb, C.ub);
        }

        // One-sided (upper-bound-only) candidates: the shape produced by isolating a positive nonlinear term in
        // a "<=" constraint, e.g. coef*exp(x) <= RHS. Regression coverage for the fix that made
        // ExpressionExp/ExpressionSquareRoot::tightenBounds() clamp the vacuous (non-positive) side of the
        // candidate instead of bailing out entirely whenever its lower bound is <= 0 -- that one-sided shape is
        // the normal, common case for such constraints, not a degenerate edge case, so bailing on it silently
        // disabled tightening for a whole class of models.
        {
            auto expVariable = makeVariable(-100.0, 100.0);
            SHOT::ExpressionExp expExpression(std::make_shared<SHOT::ExpressionVariable>(expVariable));
            expExpression.tightenBounds(SHOT::Interval(-SHOT_DBL_INF, std::exp(3.0)));
            checkInterval("reverse exp(x), one-sided candidate exp(x) <= e^3",
                SHOT::Interval(expVariable->lowerBound, expVariable->upperBound), -100.0, 3.0);

            auto sqrtVariable = makeVariable(0.0, 1000.0);
            SHOT::ExpressionSquareRoot sqrtExpression(std::make_shared<SHOT::ExpressionVariable>(sqrtVariable));
            sqrtExpression.tightenBounds(SHOT::Interval(-SHOT_DBL_INF, 3.0));
            checkInterval("reverse sqrt(x), one-sided candidate sqrt(x) <= 3",
                SHOT::Interval(sqrtVariable->lowerBound, sqrtVariable->upperBound), 0.0, 9.0);
        }

        // Square is tested separately since tightenBounds() can only unambiguously recover a variable domain
        // that's already one-signed (an even power's inverse can't represent two disjoint sign branches with a
        // single interval) -- same documented limitation as SignomialElement's even-power cases.
        {
            auto forwardVariable = makeVariable(-3.0, 4.0);
            SHOT::ExpressionSquare forwardExpression(std::make_shared<SHOT::ExpressionVariable>(forwardVariable));
            checkInterval("forward x^2, domain crosses zero: x in [-3,4]", forwardExpression.getBounds(), 0.0, 16.0);

            auto reverseVariable = makeVariable(0.0, 100.0);
            SHOT::ExpressionSquare reverseExpression(std::make_shared<SHOT::ExpressionVariable>(reverseVariable));
            reverseExpression.tightenBounds(SHOT::Interval(4.0, 16.0));
            checkInterval("reverse x^2, non-negative domain: target [4,16]",
                SHOT::Interval(reverseVariable->lowerBound, reverseVariable->upperBound), 2.0, 4.0);
        }
    }

    std::cout << "\nSub-test: ExpressionPower bounds (base^exponent, constant exponent)\n";
    {
        struct Case
        {
            std::string description;
            double power, lb, ub, expectedLower, expectedUpper;
        };

        std::vector<Case> forwardCases = {
            { "power=2 (even), domain crosses zero: x in [-3,4]", 2.0, -3.0, 4.0, 0.0, 16.0 },
            { "power=3 (odd), domain crosses zero: x in [-3,4]", 3.0, -3.0, 4.0, -27.0, 64.0 },
            { "power=5 (odd), domain crosses zero: x in [-2,3]", 5.0, -2.0, 3.0, -32.0, 243.0 },
        };

        for(auto& C : forwardCases)
        {
            auto baseVariable = makeVariable(C.lb, C.ub);
            SHOT::ExpressionPower expression(std::make_shared<SHOT::ExpressionVariable>(baseVariable),
                std::make_shared<SHOT::ExpressionConstant>(C.power));
            checkInterval("forward " + C.description, expression.getBounds(), C.expectedLower, C.expectedUpper);
        }

        // Reverse (tightenBounds()): an odd power's target bound crosses zero, so
        // the tightened base variable's bound must too, not get clamped to non-negative.
        struct ReverseCase
        {
            std::string description;
            double power, initialLb, initialUb, targetLower, targetUpper, expectedLower, expectedUpper;
        };

        std::vector<ReverseCase> reverseCases = {
            { "power=3 (odd), target crosses zero: base^3 in [-27,8]", 3.0, -100.0, 100.0, -27.0, 8.0, -3.0, 2.0 },
            { "power=5 (odd), target crosses zero: base^5 in [-32,243]", 5.0, -100.0, 100.0, -32.0, 243.0, -2.0, 3.0 },
            { "power=2 (even), non-negative domain: base^2 in [4,16]", 2.0, 0.0, 100.0, 4.0, 16.0, 2.0, 4.0 },
        };

        for(auto& C : reverseCases)
        {
            auto baseVariable = makeVariable(C.initialLb, C.initialUb);
            SHOT::ExpressionPower expression(std::make_shared<SHOT::ExpressionVariable>(baseVariable),
                std::make_shared<SHOT::ExpressionConstant>(C.power));

            expression.tightenBounds(SHOT::Interval(C.targetLower, C.targetUpper));
            checkInterval(C.description, SHOT::Interval(baseVariable->lowerBound, baseVariable->upperBound),
                C.expectedLower, C.expectedUpper);
        }
    }

    // ── ExpressionConstant and ExpressionVariable: the two leaf expression types ─────────────────────
    std::cout << "\nSub-test: ExpressionConstant and ExpressionVariable bounds\n";
    {
        SHOT::ExpressionConstant constantExpression(7.0);
        checkInterval("ExpressionConstant(7.0)", constantExpression.getBounds(), 7.0, 7.0);

        if(constantExpression.tightenBounds(SHOT::Interval(1.0, 2.0)))
        {
            std::cout << "  FAILED: ExpressionConstant::tightenBounds() should never report a change.\n";
            passed = false;
        }

        auto variable = makeVariable(-3.0, 4.0);
        SHOT::ExpressionVariable variableExpression(variable);
        checkInterval("ExpressionVariable, x in [-3,4]", variableExpression.getBounds(), -3.0, 4.0);

        variableExpression.tightenBounds(SHOT::Interval(0.0, 2.0));
        checkInterval("ExpressionVariable after tightenBounds([0,2])",
            SHOT::Interval(variable->lowerBound, variable->upperBound), 0.0, 2.0);
    }

    // ── ExpressionDivide: firstChild / secondChild ───────────────────────────────────────────────────
    std::cout << "\nSub-test: ExpressionDivide bounds (firstChild / secondChild)\n";
    {
        auto var_a = makeVariable(4.0, 10.0, 0);
        auto var_b = makeVariable(2.0, 5.0, 1);
        SHOT::ExpressionDivide forwardExpression(
            std::make_shared<SHOT::ExpressionVariable>(var_a), std::make_shared<SHOT::ExpressionVariable>(var_b));
        checkInterval("forward a/b, a in [4,10], b in [2,5]", forwardExpression.getBounds(), 0.8, 5.0);

        // Reverse: b is fixed at a single point here so the resulting target for a is unambiguous -- when both
        // operands are themselves ranges, tightening one still depends on the other's current range, same as
        // for any two-variable relationship.
        auto reverse_a = makeVariable(0.0, 100.0, 0);
        auto reverse_b = makeVariable(2.0, 2.0, 1);
        SHOT::ExpressionDivide reverseExpression(std::make_shared<SHOT::ExpressionVariable>(reverse_a),
            std::make_shared<SHOT::ExpressionVariable>(reverse_b));
        reverseExpression.tightenBounds(SHOT::Interval(2.0, 5.0));
        checkInterval("reverse a/b in [2,5], b fixed at 2 -> tighten a",
            SHOT::Interval(reverse_a->lowerBound, reverse_a->upperBound), 4.0, 10.0);
    }

    // ── ExpressionSum: sum of several child expressions ──────────────────────────────────────────────
    std::cout << "\nSub-test: ExpressionSum bounds (sum of children)\n";
    {
        auto var_x = makeVariable(-2.0, 3.0, 0);
        auto var_y = makeVariable(1.0, 4.0, 1);
        auto var_z = makeVariable(0.0, 2.0, 2);

        SHOT::NonlinearExpressions forwardChildren;
        forwardChildren.add(std::make_shared<SHOT::ExpressionVariable>(var_x));
        forwardChildren.add(std::make_shared<SHOT::ExpressionVariable>(var_y));
        forwardChildren.add(std::make_shared<SHOT::ExpressionVariable>(var_z));
        SHOT::ExpressionSum forwardExpression(forwardChildren);
        checkInterval("forward x+y+z, x in [-2,3], y in [1,4], z in [0,2]", forwardExpression.getBounds(), -1.0, 9.0);

        // Reverse: y and z are fixed, so the target range for the sum translates directly into a target range
        // for x alone.
        auto reverse_x = makeVariable(0.0, 100.0, 0);
        auto reverse_y = makeVariable(3.0, 3.0, 1);
        auto reverse_z = makeVariable(5.0, 5.0, 2);

        SHOT::NonlinearExpressions reverseChildren;
        reverseChildren.add(std::make_shared<SHOT::ExpressionVariable>(reverse_x));
        reverseChildren.add(std::make_shared<SHOT::ExpressionVariable>(reverse_y));
        reverseChildren.add(std::make_shared<SHOT::ExpressionVariable>(reverse_z));
        SHOT::ExpressionSum reverseExpression(reverseChildren);
        reverseExpression.tightenBounds(SHOT::Interval(12.0, 20.0));
        checkInterval("reverse x+3+5 in [12,20] -> tighten x",
            SHOT::Interval(reverse_x->lowerBound, reverse_x->upperBound), 4.0, 12.0);
    }

    // ── ExpressionProduct: product of several child expressions ─────────────────────────────────────
    std::cout << "\nSub-test: ExpressionProduct bounds (product of children)\n";
    {
        auto var_x = makeVariable(1.0, 3.0, 0);
        auto var_y = makeVariable(2.0, 4.0, 1);
        auto var_z = makeVariable(-1.0, 2.0, 2);

        SHOT::NonlinearExpressions forwardChildren;
        forwardChildren.add(std::make_shared<SHOT::ExpressionVariable>(var_x));
        forwardChildren.add(std::make_shared<SHOT::ExpressionVariable>(var_y));
        forwardChildren.add(std::make_shared<SHOT::ExpressionVariable>(var_z));
        SHOT::ExpressionProduct forwardExpression(forwardChildren);
        checkInterval("forward x*y*z, x in [1,3], y in [2,4], z in [-1,2]", forwardExpression.getBounds(), -12.0, 24.0);

        // Reverse: y and z are fixed, so the target range for the product translates directly into a target
        // range for x alone.
        auto reverse_x = makeVariable(0.0, 100.0, 0);
        auto reverse_y = makeVariable(2.0, 2.0, 1);
        auto reverse_z = makeVariable(3.0, 3.0, 2);

        SHOT::NonlinearExpressions reverseChildren;
        reverseChildren.add(std::make_shared<SHOT::ExpressionVariable>(reverse_x));
        reverseChildren.add(std::make_shared<SHOT::ExpressionVariable>(reverse_y));
        reverseChildren.add(std::make_shared<SHOT::ExpressionVariable>(reverse_z));
        SHOT::ExpressionProduct reverseExpression(reverseChildren);
        reverseExpression.tightenBounds(SHOT::Interval(24.0, 60.0));
        checkInterval("reverse x*2*3 in [24,60] -> tighten x",
            SHOT::Interval(reverse_x->lowerBound, reverse_x->upperBound), 4.0, 10.0);
    }

    // ── Trigonometric and absolute-value expressions: forward getBounds() only ──────────────────────
    // These expressions don't support reverse bound tightening at all (tightenBounds() always returns false
    // for each of them), so only the forward direction is meaningful to test here. Domains are chosen within a
    // single monotonic branch of each function to keep the expected interval unambiguous.
    std::cout << "\nSub-test: trigonometric and absolute-value expression bounds (forward only)\n";
    {
        double pi = M_PI;

        struct Case
        {
            std::string description;
            std::function<SHOT::NonlinearExpressionPtr(SHOT::VariablePtr)> build;
            double lb, ub, expectedLower, expectedUpper;
        };

        std::vector<Case> cases = {
            { "sin(x), x in [0,pi/2]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionSin>(std::make_shared<SHOT::ExpressionVariable>(v)); }, 0.0,
                pi / 2.0, 0.0, 1.0 },
            { "cos(x), x in [0,pi/2]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionCos>(std::make_shared<SHOT::ExpressionVariable>(v)); }, 0.0,
                pi / 2.0, 0.0, 1.0 },
            { "tan(x), x in [0,pi/4]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionTan>(std::make_shared<SHOT::ExpressionVariable>(v)); }, 0.0,
                pi / 4.0, 0.0, 1.0 },
            { "asin(x), x in [0,1]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionArcSin>(std::make_shared<SHOT::ExpressionVariable>(v)); },
                0.0, 1.0, 0.0, pi / 2.0 },
            { "acos(x), x in [0,1]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionArcCos>(std::make_shared<SHOT::ExpressionVariable>(v)); },
                0.0, 1.0, 0.0, pi / 2.0 },
            { "atan(x), x in [0,1]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionArcTan>(std::make_shared<SHOT::ExpressionVariable>(v)); },
                0.0, 1.0, 0.0, pi / 4.0 },
            { "abs(x), x in [-3,4]", [](SHOT::VariablePtr v)
                { return std::make_shared<SHOT::ExpressionAbs>(std::make_shared<SHOT::ExpressionVariable>(v)); }, -3.0,
                4.0, 0.0, 4.0 },
        };

        for(auto& C : cases)
        {
            auto variable = makeVariable(C.lb, C.ub);
            auto expression = C.build(variable);
            checkInterval(C.description, expression->getBounds(), C.expectedLower, C.expectedUpper);

            if(expression->tightenBounds(SHOT::Interval(C.expectedLower, C.expectedUpper)))
            {
                std::cout << "  FAILED: " << C.description << ": tightenBounds() should always return false.\n";
                passed = false;
            }
        }
    }

    return passed;
}

// Verifies bound tightening on a single constraint that combines all five term categories at once -- linear,
// quadratic, monomial, signomial, and a general nonlinear expression -- exercising the actual production bound
// tightening pass (FeasibilityBasedBoundTightening::run()) rather than the individual term/expression classes in
// isolation, the way the tests above do.
//
// The constraint is total - 3*a - b^2 - c*d - e^3*f^2 - exp(g) = 0, i.e. total = 3*a + b^2 + c*d + e^3*f^2 +
// exp(g), with each variable's own domain chosen so every term's contribution is independently hand-computable:
//   3*a,        a in [1,2]             -> [3,6]
//   b^2,        b in [2,3]             -> [4,9]
//   c*d,        c in [1,2], d in [3,4] -> [3,8]
//   e^3*f^2,    e in [-2,1], f in [1,2] -> [-32,4]
//   exp(g),     g in [0,1]             -> [1, e]
// Summing these gives total's expected tightened bound: [-21, 27+e] ~= [-21, 29.71828].
bool ModelTestMixedTermBoundTightening()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<SHOT::Problem>(env);

    auto var_total = std::make_shared<SHOT::Variable>("total", SHOT::E_VariableType::Real, -1000.0, 1000.0);
    auto var_a = std::make_shared<SHOT::Variable>("a", SHOT::E_VariableType::Real, 1.0, 2.0);
    auto var_b = std::make_shared<SHOT::Variable>("b", SHOT::E_VariableType::Real, 2.0, 3.0);
    auto var_c = std::make_shared<SHOT::Variable>("c", SHOT::E_VariableType::Real, 1.0, 2.0);
    auto var_d = std::make_shared<SHOT::Variable>("d", SHOT::E_VariableType::Real, 3.0, 4.0);
    auto var_e = std::make_shared<SHOT::Variable>("e", SHOT::E_VariableType::Real, -2.0, 1.0);
    auto var_f = std::make_shared<SHOT::Variable>("f", SHOT::E_VariableType::Real, 1.0, 2.0);
    auto var_g = std::make_shared<SHOT::Variable>("g", SHOT::E_VariableType::Real, 0.0, 1.0);
    problem->add(SHOT::Variables { var_total, var_a, var_b, var_c, var_d, var_e, var_f, var_g });

    // A dummy objective is required for a valid problem; it plays no part in the bound tightening being tested.
    auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_total));
    problem->add(objective);

    auto constraint = std::make_shared<SHOT::NonlinearConstraint>("mixed", 0.0, 0.0);
    constraint->add(std::make_shared<SHOT::LinearTerm>(1.0, var_total));
    constraint->add(std::make_shared<SHOT::LinearTerm>(-3.0, var_a));
    constraint->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, var_b, var_b));
    constraint->add(std::make_shared<SHOT::MonomialTerm>(-1.0, SHOT::Variables { var_c, var_d }));
    constraint->add(std::make_shared<SHOT::SignomialTerm>(-1.0,
        SHOT::SignomialElements { std::make_shared<SHOT::SignomialElement>(var_e, 3.0),
            std::make_shared<SHOT::SignomialElement>(var_f, 2.0) }));
    constraint->add(std::make_shared<SHOT::ExpressionNegate>(
        std::make_shared<SHOT::ExpressionExp>(std::make_shared<SHOT::ExpressionVariable>(var_g))));
    problem->add(constraint);

    problem->finalize();
    FeasibilityBasedBoundTightening::run(problem);

    double expectedLower = -21.0;
    double expectedUpper = 6.0 + 9.0 + 8.0 + 4.0 + std::exp(1.0);
    constexpr double tolerance = 0.1;

    std::cout << "\nSub-test: bound tightening on a constraint mixing linear, quadratic, monomial, signomial, "
                 "and nonlinear-expression terms\n";
    std::cout << "  total: [" << var_total->lowerBound << ", " << var_total->upperBound << "] (expected ["
              << expectedLower << ", " << expectedUpper << "])\n";
    std::cout << "  a: [" << var_a->lowerBound << ", " << var_a->upperBound << "]\n";
    std::cout << "  b: [" << var_b->lowerBound << ", " << var_b->upperBound << "]\n";
    std::cout << "  c: [" << var_c->lowerBound << ", " << var_c->upperBound << "]\n";
    std::cout << "  d: [" << var_d->lowerBound << ", " << var_d->upperBound << "]\n";
    std::cout << "  e: [" << var_e->lowerBound << ", " << var_e->upperBound << "]\n";
    std::cout << "  f: [" << var_f->lowerBound << ", " << var_f->upperBound << "]\n";
    std::cout << "  g: [" << var_g->lowerBound << ", " << var_g->upperBound << "]\n";

    if(std::abs(var_total->lowerBound - expectedLower) > tolerance
        || std::abs(var_total->upperBound - expectedUpper) > tolerance)
    {
        std::cout << "  FAILED: expected total to be tightened to approximately [" << expectedLower << ", "
                  << expectedUpper << "].\n";
        passed = false;
    }

    // None of the individual contributing variables should have been affected -- only total's own bound
    // depends on all of the others combined.
    if(var_a->lowerBound != 1.0 || var_a->upperBound != 2.0)
    {
        std::cout << "  FAILED: variable a's bound should not have changed.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestUnboundedQCQPWithSolver(ES_MIPSolver mipSolver, bool linearizeQuadratics, bool withoutPrimalNLP)
{
    // Regression test for https://github.com/coin-or/SHOT/issues/133: SHOT incorrectly reported a globally
    // optimal solution for a genuinely unbounded problem:
    //
    //   minimize x
    //   s.t.     x^2 >= 1
    //
    // The problem is unbounded: any x <= -1 is feasible, and the objective decreases without bound as
    // x -> -infinity. If the MIP solver handles the quadratic constraint itself, the dual problem is exact and its
    // unboundedness shows that the problem is unbounded, so SHOT must terminate as unbounded. Otherwise the dual
    // problem is only a relaxation, which proves nothing when it is unbounded, so SHOT must then only not claim that
    // the problem is solved to optimality or infeasible. Feasible primal solutions may be reported in both cases.
    //
    // The point found for an unbounded relaxed dual problem must not lie on the cutoff row: as every such point is
    // feasible, each objective reduction cut then improved the primal bound by only the reduction of the cutoff, and
    // thousands of reduction cuts were added before the cutoff reached the infinity of the MIP solver. With
    // linearizeQuadratics, the MIP solver does not get the quadratic constraint even if it supports it.
    //
    // The point found for an unbounded relaxed dual problem must also not move only a fixed distance in each
    // iteration: then every point improved the primal bound, and a reduction cut followed each of them. An NLP
    // solver ends this when it finds a huge feasible point, but whether it does depends on its iteration limit and
    // platform, so withoutPrimalNLP disables the fixed-integer NLP problems and the polishing of the solution.

    bool passed = true;

    std::string solverName;
    switch(mipSolver)
    {
    case ES_MIPSolver::Cbc:
        solverName = "CBC";
        break;
    case ES_MIPSolver::Highs:
        solverName = "HiGHS";
        break;
    case ES_MIPSolver::Cplex:
        solverName = "CPLEX";
        break;
    case ES_MIPSolver::Gurobi:
        solverName = "Gurobi";
        break;
    default:
        solverName = "unknown";
        break;
    }

    std::cout << "\n=== Testing unbounded nonconvex QCQP (minimize x s.t. x^2 >= 1) with " << solverName
              << (linearizeQuadratics ? " and linearized quadratics" : "")
              << (withoutPrimalNLP ? " and without primal NLP problems" : "") << " ===\n\n";

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));

    if(linearizeQuadratics)
    {
        solver->updateSetting(
            "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
    }

    if(withoutPrimalNLP)
    {
        solver->updateSetting("Primal.FixedInteger.Use", false);
        solver->updateSetting("Primal.PolishSolution.NumberOfPoints", 0);
    }

    auto problem = std::make_shared<Problem>(env);
    problem->name = "unbounded_qcqp";

    // x is a genuinely free variable, matching the original AMPL reproducer where x has no explicit bound.
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
    problem->add({ x });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    // e1: x^2 >= 1
    auto e1 = std::make_shared<QuadraticConstraint>("e1", 1.0, SHOT_DBL_MAX);
    e1->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    problem->add(e1);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "Failed to set problem!\n";
        return false;
    }

    std::cout << "\nSolving...\n";

    if(!solver->solveProblem())
    {
        std::cout << "Failed to solve problem!\n";
        return false;
    }

    auto terminationReason = env->results->terminationReason;
    bool isDualProblemExact = env->dualSolver->isDualProblemExact();

    if(isDualProblemExact && terminationReason != E_TerminationReason::UnboundedProblem)
    {
        std::cout << "\n*** TEST FAILED: the dual problem is exact, so the problem should terminate as unbounded, "
                     "but the termination reason was "
                  << static_cast<int>(terminationReason) << " instead. ***\n";
        passed = false;
    }
    else if(terminationReason == E_TerminationReason::AbsoluteGap
        || terminationReason == E_TerminationReason::RelativeGap
        || terminationReason == E_TerminationReason::ConstraintTolerance
        || terminationReason == E_TerminationReason::InfeasibleProblem
        || env->results->getModelReturnStatus() == E_ModelReturnStatus::OptimalGlobal)
    {
        std::cout << "\n*** TEST FAILED: the problem was incorrectly claimed to be solved or infeasible, termination "
                     "reason "
                  << static_cast<int>(terminationReason) << ". ***\n";
        passed = false;
    }
    else
    {
        std::cout << "\n*** TEST PASSED: "
                  << (isDualProblemExact ? "problem correctly recognized as unbounded"
                                         : "no optimality claimed for the relaxed dual problem")
                  << ", termination reason " << static_cast<int>(terminationReason) << ". ***\n";
    }

    int numberOfReductionCuts = env->solutionStatistics.numberOfPrimalReductionsPerformed;

    if(numberOfReductionCuts > 10)
    {
        std::cout << "\n*** TEST FAILED: " << numberOfReductionCuts
                  << " objective reduction cuts were added, each giving a primal solution on the cutoff. ***\n";
        passed = false;
    }

    if(env->results->hasPrimalSolution())
        std::cout << "  Feasible primal solution reported: primal bound = " << env->results->getPrimalBound() << "\n";

    return passed;
}

bool ModelTestUnboundedQCQP()
{
    bool passed = true;
#ifdef HAS_CBC
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Cbc) && passed;
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Cbc, false, true) && passed;
#endif
#ifdef HAS_HIGHS
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Highs) && passed;
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Highs, false, true) && passed;
#endif
#ifdef HAS_CPLEX
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Cplex) && passed;
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Cplex, false, true) && passed;
#endif
#ifdef HAS_GUROBI
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Gurobi) && passed;
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Gurobi, true) && passed;
    passed = ModelTestUnboundedQCQPWithSolver(ES_MIPSolver::Gurobi, true, true) && passed;
#endif
    return passed;
}

bool ModelTestFixedVariableConstantFolding()
{
    // Regression test: when bound tightening fixes every variable in a nonlinear subexpression, the
    // reformulation constant folds that subexpression into a number -- and that number used to be silently
    // dropped, because reformulateConstraint discarded the constant returned by extractTermsAndConstant.
    //
    // The model below (from MINLPTests.jl's nlp_mi_002_010) is where this surfaced:
    //
    //   minimize x
    //   s.t.     y - log(x) + 0.1 <= 0
    //            x - cos(y)^2 - 1.5 <= 0
    //            x integer in [0.9, 10], y binary
    //
    // Bound tightening derives x in [2,2] and y in [0,0]. Reformulation then folds log(x) -> log(2) and
    // cos(y)^2 -> 1, so the constraints must become y - 0.5931 <= 0 and x - 2.5 <= 0. With the constants
    // dropped they instead became y + 0.1 <= 0 and x - 1.5 <= 0, both violated by the fixed variables, so
    // SHOT reported the (feasible) problem as infeasible.

    bool passed = true;

    auto buildProblem = [](const std::shared_ptr<SHOT::Environment>& env)
    {
        auto problem = std::make_shared<SHOT::Problem>(env);

        auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Integer, 0.9, 10.0);
        auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Binary, 0.0, 1.0);
        problem->add(SHOT::Variables({ var_x, var_y }));

        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_x));
        problem->add(objective);

        // y - log(x) + 0.1 <= 0
        auto constraint1 = std::make_shared<SHOT::NonlinearConstraint>("logconstr", SHOT_DBL_MIN, 0.0);
        constraint1->add(std::make_shared<SHOT::LinearTerm>(1.0, var_y));
        constraint1->add(std::make_shared<SHOT::ExpressionNegate>(
            std::make_shared<SHOT::ExpressionLog>(std::make_shared<SHOT::ExpressionVariable>(var_x))));
        constraint1->constant = 0.1;
        problem->add(constraint1);

        // x - cos(y)^2 - 1.5 <= 0
        auto constraint2 = std::make_shared<SHOT::NonlinearConstraint>("cosconstr", SHOT_DBL_MIN, 0.0);
        constraint2->add(std::make_shared<SHOT::LinearTerm>(1.0, var_x));
        constraint2->add(std::make_shared<SHOT::ExpressionNegate>(std::make_shared<SHOT::ExpressionSquare>(
            std::make_shared<SHOT::ExpressionCos>(std::make_shared<SHOT::ExpressionVariable>(var_y)))));
        constraint2->constant = -1.5;
        problem->add(constraint2);

        return problem;
    };

    for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
    {
        std::cout << "\n===== MIP solver: " << solverName << " =====\n";

        auto [solver, env] = SolveWithEpigraphStrategy(
            ES_ObjectiveEpigraphStrategy::Unchanged, buildProblem, /*solve*/ true, mipSolver);

        // Bound tightening must have fixed both variables -- this is the precondition for the constant
        // folding that the rest of the test checks. If it ever stops fixing them the test below would pass
        // vacuously, so it is asserted explicitly.
        auto original_x = env->problem->getVariable(0);
        auto original_y = env->problem->getVariable(1);

        std::cout << "  original x: [" << original_x->lowerBound << ", " << original_x->upperBound << "]"
                  << " (expected [2, 2])\n";
        std::cout << "  original y: [" << original_y->lowerBound << ", " << original_y->upperBound << "]"
                  << " (expected [0, 0])\n";

        if(original_x->lowerBound != 2.0 || original_x->upperBound != 2.0 || original_y->lowerBound != 0.0
            || original_y->upperBound != 0.0)
        {
            std::cout << "  FAILED: bound tightening did not fix both variables as expected.\n";
            passed = false;
        }

        // The reformulated constraints must still hold at the fixed point (x, y) = (2, 0). With the folded
        // constants dropped, "logconstr" evaluated to 0.1 > 0 and "cosconstr" to 0.5 > 0 here.
        SHOT::VectorDouble fixedPoint = { 2.0, 0.0 };

        // Both constraints fold down to linear ones over the original two variables, so no auxiliary variables
        // are expected. Checked explicitly since the point above is indexed by the reformulated variables.
        if(env->reformulatedProblem->allVariables.size() != fixedPoint.size())
        {
            std::cout << "  FAILED: expected the reformulated problem to have " << fixedPoint.size()
                      << " variables, found " << env->reformulatedProblem->allVariables.size() << ".\n";
            passed = false;
            continue;
        }

        for(auto& constraint : env->reformulatedProblem->numericConstraints)
        {
            auto value = constraint->calculateNumericValue(fixedPoint);

            std::cout << "  reformulated " << constraint->name << " at (x,y)=(2,0): error = " << value.error << '\n';

            if(!value.isFulfilled)
            {
                std::cout << "  FAILED: reformulated constraint " << constraint->name
                          << " is violated at the point bound tightening proved feasible (error = " << value.error
                          << "). A constant folded out of the nonlinear expression was likely dropped.\n";
                passed = false;
            }
        }

        if(env->results->terminationReason == E_TerminationReason::InfeasibleProblem)
        {
            std::cout << "  FAILED: the problem was reported infeasible, but x=2, y=0 is feasible.\n";
            passed = false;
        }

        passed = CheckSolvedObjective(env, 2.0, "[" + solverName + "] fixed-variable constant folding") && passed;
    }

    return passed;
}

bool ModelTestFixedBinaryVariableBounds()
{
    // Regression test: the Variable constructor taking bounds used to ignore them for binary variables and
    // always store [0,1]. A binary fixed to one of its bounds -- by the user, by a modeling system reading
    // "b.fx = 1", or by bound tightening -- was therefore silently unfixed again whenever the variable was
    // rebuilt through that constructor, most importantly when the reformulated problem is created.
    //
    // That is unsound rather than merely weak: the reformulation constant folds the fixed variable's value
    // into the nonlinear expressions, so an unfixed copy lets the dual (MIP) problem move a variable whose
    // value has already been baked into the constraints it is supposed to satisfy.

    bool passed = true;

    std::cout << "\nSub-test 1: the constructor keeps bounds tighter than [0,1] for binary variables\n";
    {
        struct BoundCase
        {
            double lowerBound;
            double upperBound;
            double expectedLowerBound;
            double expectedUpperBound;
            std::string description;
        };

        // Bounds outside [0,1] are still clamped to it -- the point is that a *tighter* bound survives.
        std::vector<BoundCase> cases = { { 1.0, 1.0, 1.0, 1.0, "binary fixed to one" },
            { 0.0, 0.0, 0.0, 0.0, "binary fixed to zero" }, { 0.0, 1.0, 0.0, 1.0, "ordinary binary" },
            { -5.0, 7.0, 0.0, 1.0, "binary with bounds outside [0,1]" } };

        for(auto& boundCase : cases)
        {
            auto variable = std::make_shared<SHOT::Variable>(
                "b", SHOT::E_VariableType::Binary, boundCase.lowerBound, boundCase.upperBound);

            std::cout << "  " << boundCase.description << ": [" << boundCase.lowerBound << ", " << boundCase.upperBound
                      << "] -> [" << variable->lowerBound << ", " << variable->upperBound << "] (expected ["
                      << boundCase.expectedLowerBound << ", " << boundCase.expectedUpperBound << "])\n";

            if(variable->lowerBound != boundCase.expectedLowerBound
                || variable->upperBound != boundCase.expectedUpperBound)
            {
                std::cout << "  FAILED: wrong bounds for " << boundCase.description << ".\n";
                passed = false;
            }
        }

        // The constructor without bounds still defaults a binary variable to [0,1].
        auto defaultVariable = std::make_shared<SHOT::Variable>("b", SHOT::E_VariableType::Binary);

        std::cout << "  binary without given bounds: [" << defaultVariable->lowerBound << ", "
                  << defaultVariable->upperBound << "] (expected [0, 1])\n";

        if(defaultVariable->lowerBound != 0.0 || defaultVariable->upperBound != 1.0)
        {
            std::cout << "  FAILED: a binary variable created without bounds should default to [0,1].\n";
            passed = false;
        }
    }

    // A binary fixed by bound tightening must stay fixed in the reformulated problem:
    //
    //   minimize -y
    //   s.t.     exp(y) <= 1.5
    //            x + y <= 5
    //            x real in [0, 1], y binary
    //
    // exp(y) <= 1.5 forces y = 0, so the optimum is 0. When the reformulated copy of y was unfixed back to
    // [0,1], the dual problem could pick y = 1 while exp(y) had already been folded at y = 0, leaving a dual
    // bound of -1 that no primal solution could ever meet: the solve ended on dual-bound stagnation with a
    // 100% gap instead of proving optimality.
    std::cout << "\nSub-test 2: a binary fixed by bound tightening stays fixed in the reformulated problem\n";
    {
        auto buildProblem = [](const std::shared_ptr<SHOT::Environment>& env)
        {
            auto problem = std::make_shared<SHOT::Problem>(env);

            auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 1.0);
            auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Binary, 0.0, 1.0);
            problem->add(SHOT::Variables({ var_x, var_y }));

            auto objective
                = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
            objective->add(std::make_shared<SHOT::LinearTerm>(-1.0, var_y));
            problem->add(objective);

            // exp(y) - 1.5 <= 0
            auto constraint1 = std::make_shared<SHOT::NonlinearConstraint>("expconstr", SHOT_DBL_MIN, 0.0);
            constraint1->add(std::make_shared<SHOT::ExpressionExp>(std::make_shared<SHOT::ExpressionVariable>(var_y)));
            constraint1->constant = -1.5;
            problem->add(constraint1);

            // x + y <= 5
            auto constraint2 = std::make_shared<SHOT::LinearConstraint>("linconstr", SHOT_DBL_MIN, 5.0);
            constraint2->add(std::make_shared<SHOT::LinearTerm>(1.0, var_x));
            constraint2->add(std::make_shared<SHOT::LinearTerm>(1.0, var_y));
            problem->add(constraint2);

            return problem;
        };

        for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
        {
            std::cout << "\n===== MIP solver: " << solverName << " =====\n";

            auto [solver, env] = SolveWithEpigraphStrategy(
                ES_ObjectiveEpigraphStrategy::Unchanged, buildProblem, /*solve*/ true, mipSolver);

            // Bound tightening (run by setProblem) fixes y before the reformulation, so exp(y) is folded to a
            // constant and the reformulated problem is purely linear. Bound tightening is skipped on MILP
            // problems, so nothing re-derives the fixed bound afterwards: the reformulated copy of y has to
            // carry it over itself.
            auto original_y = env->problem->getVariable(1);
            auto reformulated_y = env->reformulatedProblem->getVariable(1);

            std::cout << "  original y: [" << original_y->lowerBound << ", " << original_y->upperBound << "]"
                      << " (expected [0, 0])\n";
            std::cout << "  reformulated y: [" << reformulated_y->lowerBound << ", " << reformulated_y->upperBound
                      << "] (expected [0, 0])\n";

            if(original_y->lowerBound != 0.0 || original_y->upperBound != 0.0)
            {
                std::cout << "  FAILED: bound tightening did not fix y as expected.\n";
                passed = false;
            }
            else if(reformulated_y->lowerBound != original_y->lowerBound
                || reformulated_y->upperBound != original_y->upperBound)
            {
                std::cout << "  FAILED: the reformulated problem lost the fixed bounds of the binary variable.\n";
                passed = false;
            }

            passed = CheckSolvedObjective(env, 0.0, "[" + solverName + "] fixed binary variable bounds") && passed;
        }
    }

    return passed;
}

bool ModelTestConstantInFunctionValues()
{
    // Regression test: LinearObjectiveFunction::calculateValue(const IntervalVector&) omitted the objective
    // constant, while the VectorDouble overload included it. Since the quadratic and nonlinear objectives build
    // on the linear one, every interval evaluation of an objective -- and therefore ObjectiveFunction::getBounds()
    // -- was off by exactly the constant.
    //
    // That matters because the reformulation moves constants into the objective: expanding (x-a)^2 contributes
    // a^2, so an objective built from shifted squares carries a large constant. The dual problem bounds its
    // objective variable with getBounds(), so a too-low upper bound there makes the dual problem infeasible as
    // soon as a hyperplane cut is generated at a point whose objective value exceeds it.
    //
    // The constraint counterparts already added the constant; they are covered here as well so the two cannot
    // drift apart again.

    bool passed = true;
    constexpr double tolerance = 1e-6;

    auto checkValue = [&passed](const std::string& description, double actual, double expected)
    {
        std::cout << "  " << description << ": " << actual << " (expected " << expected << ")\n";

        if(std::abs(actual - expected) > tolerance)
        {
            std::cout << "  FAILED: " << description << " did not match the expected value.\n";
            passed = false;
        }
    };

    auto checkInterval
        = [&passed](const std::string& description, SHOT::Interval actual, double expectedLower, double expectedUpper)
    {
        std::cout << "  " << description << ": [" << actual.l() << ", " << actual.u() << "] (expected ["
                  << expectedLower << ", " << expectedUpper << "])\n";

        if(std::abs(actual.l() - expectedLower) > tolerance || std::abs(actual.u() - expectedUpper) > tolerance)
        {
            std::cout << "  FAILED: " << description << " did not match the expected interval.\n";
            passed = false;
        }
    };

    // x in [1,2] throughout, so every expected value below is a plain hand calculation.
    constexpr double constant = 7.0;
    SHOT::VectorDouble point = { 2.0 };

    // Builds a problem holding a single variable x in [1,2], so that the objective/constraint added to it can be
    // evaluated both at a point and over the variable's bounds.
    auto makeProblem = [](const std::shared_ptr<SHOT::Environment>& env)
    {
        auto problem = std::make_shared<SHOT::Problem>(env);
        auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 1.0, 2.0);
        problem->add(SHOT::Variables({ var_x }));
        return std::make_pair(problem, var_x);
    };

    // ── Objective functions ──────────────────────────────────────────────────────────────────────────
    // 3*x + 7                     at x=2 -> 13,  over x in [1,2] -> [10, 13]
    std::cout << "\nSub-test 1: linear objective constant\n";
    {
        auto solver = createTestSolver();
        auto [problem, var_x] = makeProblem(solver->getEnvironment());

        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(3.0, var_x));
        objective->constant = constant;
        problem->add(objective);
        problem->finalize();

        checkValue("3*x + 7 at x=2", objective->calculateValue(point), 13.0);
        checkInterval("3*x + 7 over x in [1,2]", objective->getBounds(), 10.0, 13.0);
    }

    // 3*x + x^2 + 7               at x=2 -> 17,  over x in [1,2] -> [11, 17]
    std::cout << "\nSub-test 2: quadratic objective constant\n";
    {
        auto solver = createTestSolver();
        auto [problem, var_x] = makeProblem(solver->getEnvironment());

        auto objective
            = std::make_shared<SHOT::QuadraticObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(3.0, var_x));
        objective->add(std::make_shared<SHOT::QuadraticTerm>(1.0, var_x, var_x));
        objective->constant = constant;
        problem->add(objective);
        problem->finalize();

        checkValue("3*x + x^2 + 7 at x=2", objective->calculateValue(point), 17.0);
        checkInterval("3*x + x^2 + 7 over x in [1,2]", objective->getBounds(), 11.0, 17.0);
    }

    // 3*x + exp(x) + 7            at x=2 -> 13 + e^2,  over x in [1,2] -> [10 + e, 13 + e^2]
    std::cout << "\nSub-test 3: nonlinear objective constant\n";
    {
        auto solver = createTestSolver();
        auto [problem, var_x] = makeProblem(solver->getEnvironment());

        auto objective
            = std::make_shared<SHOT::NonlinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(3.0, var_x));
        objective->add(std::make_shared<SHOT::ExpressionExp>(std::make_shared<SHOT::ExpressionVariable>(var_x)));
        objective->constant = constant;
        problem->add(objective);
        problem->finalize();

        checkValue("3*x + exp(x) + 7 at x=2", objective->calculateValue(point), 13.0 + std::exp(2.0));
        checkInterval(
            "3*x + exp(x) + 7 over x in [1,2]", objective->getBounds(), 10.0 + std::exp(1.0), 13.0 + std::exp(2.0));
    }

    // ── Constraints (the counterparts that were already correct) ─────────────────────────────────────
    // A dummy objective is required for a valid problem; it plays no part in the constraints being checked.
    auto addDummyObjective = [](const SHOT::ProblemPtr& problem, const SHOT::VariablePtr& var_x)
    {
        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_x));
        problem->add(objective);
    };

    std::cout << "\nSub-test 4: linear constraint constant\n";
    {
        auto solver = createTestSolver();
        auto [problem, var_x] = makeProblem(solver->getEnvironment());
        addDummyObjective(problem, var_x);

        auto constraint = std::make_shared<SHOT::LinearConstraint>("lc", SHOT_DBL_MIN, 100.0);
        constraint->add(std::make_shared<SHOT::LinearTerm>(3.0, var_x));
        constraint->constant = constant;
        problem->add(constraint);
        problem->finalize();

        checkValue("3*x + 7 at x=2", constraint->calculateFunctionValue(point), 13.0);
        checkInterval("3*x + 7 over x in [1,2]", constraint->getConstraintFunctionBounds(), 10.0, 13.0);
    }

    std::cout << "\nSub-test 5: quadratic constraint constant\n";
    {
        auto solver = createTestSolver();
        auto [problem, var_x] = makeProblem(solver->getEnvironment());
        addDummyObjective(problem, var_x);

        auto constraint = std::make_shared<SHOT::QuadraticConstraint>("qc", SHOT_DBL_MIN, 100.0);
        constraint->add(std::make_shared<SHOT::LinearTerm>(3.0, var_x));
        constraint->add(std::make_shared<SHOT::QuadraticTerm>(1.0, var_x, var_x));
        constraint->constant = constant;
        problem->add(constraint);
        problem->finalize();

        checkValue("3*x + x^2 + 7 at x=2", constraint->calculateFunctionValue(point), 17.0);
        checkInterval("3*x + x^2 + 7 over x in [1,2]", constraint->getConstraintFunctionBounds(), 11.0, 17.0);
    }

    std::cout << "\nSub-test 6: nonlinear constraint constant\n";
    {
        auto solver = createTestSolver();
        auto [problem, var_x] = makeProblem(solver->getEnvironment());
        addDummyObjective(problem, var_x);

        auto constraint = std::make_shared<SHOT::NonlinearConstraint>("nlc", SHOT_DBL_MIN, 100.0);
        constraint->add(std::make_shared<SHOT::LinearTerm>(3.0, var_x));
        constraint->add(std::make_shared<SHOT::ExpressionExp>(std::make_shared<SHOT::ExpressionVariable>(var_x)));
        constraint->constant = constant;
        problem->add(constraint);
        problem->finalize();

        checkValue("3*x + exp(x) + 7 at x=2", constraint->calculateFunctionValue(point), 13.0 + std::exp(2.0));
        checkInterval("3*x + exp(x) + 7 over x in [1,2]", constraint->getConstraintFunctionBounds(),
            10.0 + std::exp(1.0), 13.0 + std::exp(2.0));
    }

    return passed;
}

static std::pair<std::unique_ptr<SHOT::Solver>, std::shared_ptr<SHOT::Environment>> SolveWithPolishSetting(bool polish,
    const std::function<SHOT::ProblemPtr(const std::shared_ptr<SHOT::Environment>&)>& buildProblem,
    ES_MIPSolver mipSolver)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Warning));
    solver->updateSetting("Termination.TimeLimit", 20.0);
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
    solver->updateSetting("Primal.PolishSolution.NumberOfPoints", polish ? 1 : 0);

    auto problem = buildProblem(env);
    problem->finalize();

    if(!solver->setProblem(problem))
        std::cout << "  FAILED: solver->setProblem() failed.\n";
    else if(!solver->solveProblem())
        std::cout << "  FAILED: solver->solveProblem() failed.\n";

    return { std::move(solver), env };
}

bool ModelTestPolishSolution()
{
    // The dual solver only resolves its solution to its own internal tolerances -- for a MIQCQP solver those are
    // barrier tolerances that SHOT's termination settings do not reach. Near an optimum the objective is flat, so
    // a converged objective value can still sit on a point that is orders of magnitude less accurate. Solving an
    // NLP problem from that point, with any discrete variables fixed at the values found, refines it.
    //
    // Both sub-tests below check the polished point directly rather than the objective, since it is the point
    // that is imprecise: the objective is already correct to ~1e-10 without any polishing. Convex continuous
    // problems are only polished in the MIQCQP strategy, so with the continuous strategy the sub-test without the
    // binary variable instead checks that polishing changes nothing.

    bool passed = true;

    // minimize (x-0.65)^2 + (y-0.65)^2   s.t.   x^2 + y^2 <= 1,  x + y >= 1.2
    // The unconstrained minimum (0.65, 0.65) satisfies both constraints, so it is the optimum, and the objective
    // there is exactly 0. An optional binary variable is appended to the objective to exercise the path where
    // discrete variables have to be fixed before the NLP problem is solved; its optimal value is 0.
    auto makeProblem = [](bool withBinary)
    {
        return [withBinary](const std::shared_ptr<SHOT::Environment>& env)
        {
            auto problem = std::make_shared<SHOT::Problem>(env);

            auto var_x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -10.0, 10.0);
            auto var_y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -10.0, 10.0);
            problem->add(SHOT::Variables({ var_x, var_y }));

            auto objective
                = std::make_shared<SHOT::QuadraticObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
            objective->add(std::make_shared<SHOT::QuadraticTerm>(1.0, var_x, var_x));
            objective->add(std::make_shared<SHOT::QuadraticTerm>(1.0, var_y, var_y));
            objective->add(std::make_shared<SHOT::LinearTerm>(-1.3, var_x));
            objective->add(std::make_shared<SHOT::LinearTerm>(-1.3, var_y));
            objective->constant = 0.845;

            if(withBinary)
            {
                auto var_b = std::make_shared<SHOT::Variable>("b", SHOT::E_VariableType::Binary, 0.0, 1.0);
                problem->add(var_b);
                objective->add(std::make_shared<SHOT::LinearTerm>(1.0, var_b));
            }

            problem->add(objective);

            auto ballConstraint = std::make_shared<SHOT::QuadraticConstraint>("ball", SHOT_DBL_MIN, 1.0);
            ballConstraint->add(std::make_shared<SHOT::QuadraticTerm>(1.0, var_x, var_x));
            ballConstraint->add(std::make_shared<SHOT::QuadraticTerm>(1.0, var_y, var_y));
            problem->add(ballConstraint);

            auto cutConstraint = std::make_shared<SHOT::LinearConstraint>("cut", 1.2, SHOT_DBL_MAX);
            cutConstraint->add(std::make_shared<SHOT::LinearTerm>(1.0, var_x));
            cutConstraint->add(std::make_shared<SHOT::LinearTerm>(1.0, var_y));
            problem->add(cutConstraint);

            return problem;
        };
    };

    constexpr double optimalValue = 0.65;
    constexpr double polishedTolerance = 1e-7;

    for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
    {
        std::cout << "\n===== MIP solver: " << solverName << " =====\n";

        for(bool withBinary : { false, true })
        {
            std::cout << "\nSub-test: " << (withBinary ? "problem with a binary variable" : "continuous problem")
                      << "\n";

            auto buildProblem = makeProblem(withBinary);

            auto [polishedSolver, polishedEnv] = SolveWithPolishSetting(true, buildProblem, mipSolver);
            auto [unpolishedSolver, unpolishedEnv] = SolveWithPolishSetting(false, buildProblem, mipSolver);

            if(polishedEnv->results->primalSolutions.size() == 0 || unpolishedEnv->results->primalSolutions.size() == 0)
            {
                std::cout << "  FAILED: no primal solution found.\n";
                passed = false;
                continue;
            }

            double polishedError = std::abs(polishedEnv->results->primalSolution.at(0) - optimalValue);
            double unpolishedError = std::abs(unpolishedEnv->results->primalSolution.at(0) - optimalValue);

            std::cout << "  x with polishing:    " << polishedEnv->results->primalSolution.at(0) << " (error "
                      << polishedError << ", " << polishedEnv->solutionStatistics.numberOfProblemsFixedNLP
                      << " NLP problems solved)\n";
            std::cout << "  x without polishing: " << unpolishedEnv->results->primalSolution.at(0) << " (error "
                      << unpolishedError << ", " << unpolishedEnv->solutionStatistics.numberOfProblemsFixedNLP
                      << " NLP problems solved)\n";

            // Convex continuous problems solved with the continuous strategy, i.e. when the MIP solver does not get
            // the quadratic terms, are not polished, so the setting must not change anything
            if(polishedEnv->results->usedSolutionStrategy == E_SolutionStrategy::NLP)
            {
                if(polishedEnv->solutionStatistics.numberOfProblemsFixedNLP
                        != unpolishedEnv->solutionStatistics.numberOfProblemsFixedNLP
                    || polishedEnv->results->primalSolution.at(0) != unpolishedEnv->results->primalSolution.at(0))
                {
                    std::cout << "  FAILED: a convex continuous problem was polished in the continuous strategy.\n";
                    passed = false;
                }

                continue;
            }

            // Checked directly rather than only through the resulting accuracy, since for a small problem the
            // dual solver may happen to return an accurate point on its own, which would let a silently
            // disabled polishing step pass the tolerance check below. Only meaningful when the search did not
            // already solve this fixed NLP problem itself: the polishing step deliberately skips a point whose
            // discrete assignment has been solved for already, rather than repeating identical work.
            if(unpolishedEnv->solutionStatistics.numberOfProblemsFixedNLP == 0
                && polishedEnv->solutionStatistics.numberOfProblemsFixedNLP == 0)
            {
                std::cout << "  FAILED: enabling the polish did not result in an NLP problem being "
                             "solved.\n";
                passed = false;
            }

            if(polishedEnv->solutionStatistics.numberOfProblemsFixedNLP
                < unpolishedEnv->solutionStatistics.numberOfProblemsFixedNLP)
            {
                std::cout << "  FAILED: enabling the polish resulted in fewer NLP problems being "
                             "solved.\n";
                passed = false;
            }

            if(polishedError > polishedTolerance)
            {
                std::cout << "  FAILED: the polished solution is not accurate to " << polishedTolerance
                          << ", so the NLP polishing step did not take effect.\n";
                passed = false;
            }

            // Polishing must never make the solution worse. This holds trivially if the dual solver already
            // returned an exact point, so it is a non-strict comparison.
            if(polishedError > unpolishedError + polishedTolerance)
            {
                std::cout << "  FAILED: polishing made the solution less accurate.\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestSignomialTermConvexity()
{
    // The convexity results for a monomial -- convex when every power is non-positive, and so on -- hold on the
    // non-negative orthant and not outside it. 1/x is convex for x > 0 but concave for x < 0, so a sum of such
    // terms over a negative domain describes a nonconvex feasible set. Classifying one as convex lets the solver
    // linearise it and cut away feasible points, which is how minimising x+y subject to 1/x + 1/y <= -1 over
    // [-5,-1]^2 returned -2 instead of the true optimum -6.25.

    bool passed = true;

    struct Case
    {
        std::string description;
        double coefficient;
        // Each element is a variable domain paired with the power it is raised to
        std::vector<std::tuple<double, double, double>> elements;
        E_Convexity expectedConvexity;
    };

    auto convexityName = [](E_Convexity convexity)
    {
        switch(convexity)
        {
        case E_Convexity::Linear:
            return "linear";
        case E_Convexity::Convex:
            return "convex";
        case E_Convexity::Concave:
            return "concave";
        case E_Convexity::Nonconvex:
            return "nonconvex";
        default:
            return "unknown";
        }
    };

    std::vector<Case> cases = {
        // On the non-negative orthant the established results apply unchanged
        { "1/x, x in [1,5]", 1.0, { { 1.0, 5.0, -1.0 } }, E_Convexity::Convex },
        { "1/x, x in [0,5] (domain reaching zero)", 1.0, { { 0.0, 5.0, -1.0 } }, E_Convexity::Convex },
        { "x^2, x in [1,5]", 1.0, { { 1.0, 5.0, 2.0 } }, E_Convexity::Convex },
        { "x^0.5, x in [1,5]", 1.0, { { 1.0, 5.0, 0.5 } }, E_Convexity::Concave },
        { "-x^0.5, x in [1,5]", -1.0, { { 1.0, 5.0, 0.5 } }, E_Convexity::Convex },
        { "1/(x*y), x,y in [1,5]", 1.0, { { 1.0, 5.0, -1.0 }, { 1.0, 5.0, -1.0 } }, E_Convexity::Convex },

        // A single variable over a wholly negative domain stays tractable for an integer power
        { "1/x, x in [-5,-1] (concave there)", 1.0, { { -5.0, -1.0, -1.0 } }, E_Convexity::Concave },
        { "x^-2, x in [-5,-1]", 1.0, { { -5.0, -1.0, -2.0 } }, E_Convexity::Convex },
        { "x^-3, x in [-5,-1]", 1.0, { { -5.0, -1.0, -3.0 } }, E_Convexity::Concave },
        { "x^2, x in [-5,-1]", 1.0, { { -5.0, -1.0, 2.0 } }, E_Convexity::Convex },
        { "x^3, x in [-5,-1]", 1.0, { { -5.0, -1.0, 3.0 } }, E_Convexity::Concave },
        { "-1/x, x in [-5,-1]", -1.0, { { -5.0, -1.0, -1.0 } }, E_Convexity::Convex },

        // An even positive integer power is convex over any domain, one containing zero included
        { "x^2, x in [-2,3] (domain crossing zero)", 1.0, { { -2.0, 3.0, 2.0 } }, E_Convexity::Convex },
        { "x^3, x in [-2,3] (domain crossing zero)", 1.0, { { -2.0, 3.0, 3.0 } }, E_Convexity::Nonconvex },
        { "1/x, x in [-2,3] (domain crossing zero)", 1.0, { { -2.0, 3.0, -1.0 } }, E_Convexity::Nonconvex },

        // Several variables away from the non-negative orthant are not classified
        { "1/(x*y), x,y in [-5,-1]", 1.0, { { -5.0, -1.0, -1.0 }, { -5.0, -1.0, -1.0 } }, E_Convexity::Nonconvex },

        // With a single positive power the monomial is convex once the powers sum to at least one. The boundary
        // itself is the quadratic-over-linear family, whose Hessian is positive semidefinite with a zero
        // determinant, and x^2/z <= y is the standard rotated second order cone.
        { "x^2/z, x,z in [0,5] (power sum exactly one)", 1.0, { { 0.0, 5.0, 2.0 }, { 0.0, 5.0, -1.0 } },
            E_Convexity::Convex },
        { "x^3/y^2, x,y in [1,5] (power sum exactly one)", 1.0, { { 1.0, 5.0, 3.0 }, { 1.0, 5.0, -2.0 } },
            E_Convexity::Convex },

        // An even positive integer power discards the sign of its base, so the rules for the non-negative orthant
        // hold although the base can be negative: x^2/z is the perspective of x^2 and convex for every real x when
        // z is positive. The instance nlp-cvx_204_010 of MINLPTests is x^2/z <= y with x in [-1,1], and was
        // classified as nonconvex, which made SHOT solve a convex problem with the strategy for nonconvex ones.
        { "x^2/z, x in [-5,5], z in [0,5] (base can be negative)", 1.0, { { -5.0, 5.0, 2.0 }, { 0.0, 5.0, -1.0 } },
            E_Convexity::Convex },
        { "x^4/z, x in [-5,5], z in [1,5] (base can be negative)", 1.0, { { -5.0, 5.0, 4.0 }, { 1.0, 5.0, -1.0 } },
            E_Convexity::Convex },
        { "-x^2/z, x in [-5,5], z in [1,5] (base can be negative)", -1.0, { { -5.0, 5.0, 2.0 }, { 1.0, 5.0, -1.0 } },
            E_Convexity::Concave },

        // An even negative power does not discard the sign in the same way, since the term is not defined in zero
        // and the rules would be used over a domain it is not continuous on
        { "x^-2/z, x in [-5,5], z in [1,5] (even negative power)", 1.0, { { -5.0, 5.0, -2.0 }, { 1.0, 5.0, -1.0 } },
            E_Convexity::Nonconvex },
        { "-x^2/z, x,z in [1,5] (power sum exactly one)", -1.0, { { 1.0, 5.0, 2.0 }, { 1.0, 5.0, -1.0 } },
            E_Convexity::Concave },

        // Just below the boundary the Hessian becomes indefinite, so the sum must not be relaxed further
        { "x^2/y^1.5, x,y in [1,5] (power sum below one)", 1.0, { { 1.0, 5.0, 2.0 }, { 1.0, 5.0, -1.5 } },
            E_Convexity::Nonconvex },
        { "x^2/(y*z), x,y,z in [1,5] (power sum zero)", 1.0,
            { { 1.0, 5.0, 2.0 }, { 1.0, 5.0, -1.0 }, { 1.0, 5.0, -1.0 } }, E_Convexity::Nonconvex },
    };

    for(auto& C : cases)
    {
        SHOT::SignomialElements elements;
        int index = 0;

        for(auto& [lb, ub, power] : C.elements)
        {
            auto variable
                = std::make_shared<SHOT::Variable>("x" + std::to_string(index), SHOT::E_VariableType::Real, lb, ub);
            elements.push_back(std::make_shared<SHOT::SignomialElement>(variable, power));
            index++;
        }

        SHOT::SignomialTerm term(C.coefficient, elements);
        auto convexity = term.getConvexity();

        std::cout << "  " << C.description << ": " << convexityName(convexity) << " (expected "
                  << convexityName(C.expectedConvexity) << ")\n";

        if(convexity != C.expectedConvexity)
        {
            std::cout << "  FAILED: " << C.description << " was not classified as expected.\n";
            passed = false;
        }
    }

    return passed;
}

// A copy of a reformulated problem must keep the constraints that the reformulation treats as nonlinear, e.g.
// nonconvex quadratic constraints, as nonlinear. Otherwise they are passed on to the MIP solver as quadratic
// constraints, e.g. in the SHOT NLP solver, which makes CPLEX fail since the problem is not convex.
bool ModelTestCopyKeepsNonlinearQuadraticConstraints()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    // Use a MIP solver that does not support nonconvex quadratic constraints, so these are considered as nonlinear
    // by the reformulation while the convex ones are kept as quadratic
#if defined(HAS_CPLEX)
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Cplex));
#elif defined(HAS_HIGHS)
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Highs));
#elif defined(HAS_CBC)
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Cbc));
#endif

    solver->updateSetting("Model.Reformulation.Quadratics.Strategy",
        static_cast<int>(ES_QuadraticProblemStrategy::ConvexQuadraticallyConstrained));

    auto problem = std::make_shared<Problem>(env);
    problem->name = "copy_quadratic_classes";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5.0, 5.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -5.0, 5.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, y, b });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(objective);

    // Convex: x^2 + y^2 <= 20
    auto convex = std::make_shared<QuadraticConstraint>("convex", SHOT_DBL_MIN, 20.0);
    convex->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    convex->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(convex);

    // Nonconvex: x^2 >= 1
    auto reverseConvex = std::make_shared<QuadraticConstraint>("reverseconvex", 1.0, SHOT_DBL_MAX);
    reverseConvex->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    problem->add(reverseConvex);

    // Nonconvex: x*y + b <= 2
    auto bilinear = std::make_shared<QuadraticConstraint>("bilinear", SHOT_DBL_MIN, 2.0);
    bilinear->add(std::make_shared<LinearTerm>(1.0, b));
    bilinear->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    problem->add(bilinear);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: could not set problem.\n";
        return false;
    }

    auto source = env->reformulatedProblem;

    // Create the copy in the same way as the SHOT NLP solver
    auto copySolver = createTestSolver();
    copySolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    auto copy = source->createCopy(copySolver->getEnvironment(), true, false, false);

    auto names = [](const auto& constraints)
    {
        std::set<std::string> result;

        for(auto& C : constraints)
            result.insert(C->name);

        return result;
    };

    int quadraticOnlyNonlinearConstraints = 0;

    for(auto& C : source->nonlinearConstraints)
    {
        if(C->properties.hasQuadraticTerms && !C->properties.hasNonlinearExpression && !C->properties.hasMonomialTerms
            && !C->properties.hasSignomialTerms)
            quadraticOnlyNonlinearConstraints++;
    }

    std::cout << "  Reformulated problem: " << source->quadraticConstraints.size() << " quadratic, "
              << source->nonlinearConstraints.size() << " nonlinear (" << quadraticOnlyNonlinearConstraints
              << " with only quadratic terms)\n";
    std::cout << "  Copied problem:       " << copy->quadraticConstraints.size() << " quadratic, "
              << copy->nonlinearConstraints.size() << " nonlinear\n";

    if(quadraticOnlyNonlinearConstraints == 0)
    {
        std::cout << "  FAILED: the reformulated problem has no nonlinear constraints with only quadratic terms, so "
                     "the test does not test anything.\n";
        passed = false;
    }

    if(names(copy->nonlinearConstraints) != names(source->nonlinearConstraints))
    {
        std::cout << "  FAILED: the nonlinear constraints differ between the reformulated and the copied problem.\n";
        passed = false;
    }

    if(names(copy->quadraticConstraints) != names(source->quadraticConstraints))
    {
        std::cout << "  FAILED: the quadratic constraints differ between the reformulated and the copied problem.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestPerspectiveConvexity()
{
    // Convex hull reformulations write a convex function f as s * f(x/s), where s = 0.001 + 0.999 * b is positive.
    // The perspective is convex, but the expression must be recognised as such for the problem to be treated as convex.
    // The terms may appear in any order, e.g. log(x/s + 1), and the scaled function may contain constants and squared
    // affine expressions. The linear factor can also be a variable, e.g., an auxiliary variable w = s from the
    // extraction of arguments, and the product can have a constant factor, e.g., -1.2 * w * log(y/w + 1). The
    // perspective s * exp(x/s) of the exponential function, i.e., the exponential cone s * exp(x/s) <= t, is convex as
    // well. Concave scaled functions, a linear factor that can be zero and a linear factor with a nonlinear term must
    // not be classified as convex. A problem with two exponential perspectives that share the linear factor is convex
    // and solved to its optimum with every MIP solver.

    bool passed = true;

    auto b = std::make_shared<SHOT::Variable>("b", SHOT::E_VariableType::Binary, 0.0, 1.0);
    auto c = std::make_shared<SHOT::Variable>("c", SHOT::E_VariableType::Real, 1.0, 2.0);
    auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 10.0);
    auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 10.0);
    auto w = std::make_shared<SHOT::Variable>("w", SHOT::E_VariableType::Real, 0.001, 1.0);
    auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, 0.0, 1.0);

    auto number = [](double value) { return std::make_shared<ExpressionConstant>(value); };
    auto variable = [](VariablePtr v) { return std::make_shared<ExpressionVariable>(v); };

    // The linear factor constant + coefficient * b
    auto linearFactor = [&](double constant, double coefficient)
    {
        return std::make_shared<ExpressionSum>(
            number(constant), std::make_shared<ExpressionProduct>(number(coefficient), variable(b)));
    };

    auto s = [&]() { return linearFactor(0.001, 0.999); };
    auto scaled = [&](VariablePtr v) { return std::make_shared<ExpressionDivide>(variable(v), s()); };

    // log(v/denominator + 1)
    auto logOfScaled = [&](VariablePtr v, VariablePtr denominator)
    {
        return std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionDivide>(variable(v), variable(denominator)), number(1.0)));
    };

    struct Case
    {
        std::string description;
        NonlinearExpressionPtr expression;
        bool expectConvex;
    };

    std::vector<Case> cases = {
        { "(x/s - 1.2*log(y/s + 1)) * s",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionSum>(scaled(x),
                    std::make_shared<ExpressionProduct>(
                        std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(scaled(y), number(1.0))),
                        number(-1.2))),
                s()),
            true },
        { "s * (x/s - log(1 + y/s))",
            std::make_shared<ExpressionProduct>(s(),
                std::make_shared<ExpressionSum>(scaled(x),
                    std::make_shared<ExpressionNegate>(
                        std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(number(1.0), scaled(y)))))),
            true },
        { "((-x/s + 0.6)^2 + (-y/s + 5.3)^2 - 1) * s",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionSum>(
                    NonlinearExpressions({ std::make_shared<ExpressionSquare>(std::make_shared<ExpressionSum>(
                                               std::make_shared<ExpressionNegate>(scaled(x)), number(0.6))),
                        std::make_shared<ExpressionSquare>(std::make_shared<ExpressionSum>(
                            std::make_shared<ExpressionNegate>(scaled(y)), number(5.3))),
                        number(-1.0) })),
                s()),
            true },
        { "(x/s + 1.2*log(y/s + 1)) * s (concave logarithm)",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionSum>(scaled(x),
                    std::make_shared<ExpressionProduct>(number(1.2),
                        std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(scaled(y), number(1.0))))),
                s()),
            false },
        { "log(1 + y/s) * s (concave logarithm)",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(number(1.0), scaled(y))), s()),
            false },
        { "-(x/s)^2 * s (concave square)",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionNegate>(std::make_shared<ExpressionSquare>(scaled(x))), s()),
            false },
        { "(x/b)^2 * b (linear factor can be zero)",
            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionDivide>(
                                                    variable(x), linearFactor(0.0, 1.0))),
                linearFactor(0.0, 1.0)),
            false },
        { "(x/(0.002 + 0.999*b))^2 * s (different denominator)",
            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionDivide>(
                                                    variable(x), linearFactor(0.002, 0.999))),
                s()),
            false },
        { "-log(1 + y/(c + x^2)) * (c + x^2) (nonlinear term in the factor)",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionSum>(variable(c), std::make_shared<ExpressionSquare>(variable(x))),
                std::make_shared<ExpressionNegate>(
                    std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(number(1.0),
                        std::make_shared<ExpressionDivide>(variable(y),
                            std::make_shared<ExpressionSum>(
                                variable(c), std::make_shared<ExpressionSquare>(variable(x)))))))),
            false },
        { "w * (x/w - log(y/w + 1)) (variable factor)",
            std::make_shared<ExpressionProduct>(variable(w),
                std::make_shared<ExpressionSum>(std::make_shared<ExpressionDivide>(variable(x), variable(w)),
                    std::make_shared<ExpressionNegate>(logOfScaled(y, w)))),
            true },
        { "-1.2 * w * log(y/w + 1) (constant factor)",
            std::make_shared<ExpressionProduct>(NonlinearExpressions({ number(-1.2), variable(w), logOfScaled(y, w) })),
            true },
        { "1.2 * w * log(y/w + 1) (concave logarithm)",
            std::make_shared<ExpressionProduct>(NonlinearExpressions({ number(1.2), variable(w), logOfScaled(y, w) })),
            false },
        { "-z * log(y/z + 1) (variable factor can be zero)",
            std::make_shared<ExpressionProduct>(NonlinearExpressions({ number(-1.0), variable(z), logOfScaled(y, z) })),
            false },
        { "-w * log(y/c + 1) (different denominator)",
            std::make_shared<ExpressionProduct>(NonlinearExpressions({ number(-1.0), variable(w), logOfScaled(y, c) })),
            false },
        { "w * exp(x) (not a perspective)",
            std::make_shared<ExpressionProduct>(variable(w), std::make_shared<ExpressionExp>(variable(x))), false },
        { "s * (exp(x/s) + exp(-0.5*y/s + 1)) (exponential)",
            std::make_shared<ExpressionProduct>(s(),
                std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(scaled(x)),
                    std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(
                        std::make_shared<ExpressionProduct>(number(-0.5), scaled(y)), number(1.0))))),
            true },
        { "(exp(x/s) + (y/s)^2 - log(x/s + 1)) * s (mixed)",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionSum>(NonlinearExpressions({ std::make_shared<ExpressionExp>(scaled(x)),
                    std::make_shared<ExpressionSquare>(scaled(y)),
                    std::make_shared<ExpressionNegate>(
                        std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(scaled(x), number(1.0)))) })),
                s()),
            true },
        { "2 * w * exp(x/w) (variable factor)",
            std::make_shared<ExpressionProduct>(NonlinearExpressions({ number(2.0), variable(w),
                std::make_shared<ExpressionExp>(std::make_shared<ExpressionDivide>(variable(x), variable(w))) })),
            true },
        { "-s * exp(x/s) (concave exponential)",
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionNegate>(std::make_shared<ExpressionExp>(scaled(x))), s()),
            false },
        { "z * exp(x/z) (variable factor can be zero)",
            std::make_shared<ExpressionProduct>(variable(z),
                std::make_shared<ExpressionExp>(std::make_shared<ExpressionDivide>(variable(x), variable(z)))),
            false },
        { "w * exp(x/c) (different denominator)",
            std::make_shared<ExpressionProduct>(variable(w),
                std::make_shared<ExpressionExp>(std::make_shared<ExpressionDivide>(variable(x), variable(c)))),
            false },
        { "s * exp((x/s)^2) (nonlinear argument)",
            std::make_shared<ExpressionProduct>(
                s(), std::make_shared<ExpressionExp>(std::make_shared<ExpressionSquare>(scaled(x)))),
            false },
    };

    for(auto& C : cases)
    {
        bool isConvex = (C.expression->getConvexity() == E_Convexity::Convex);

        std::cout << "  " << C.description << ": " << (isConvex ? "convex" : "not convex") << " (expected "
                  << (C.expectConvex ? "convex" : "not convex") << ")\n";

        if(isConvex != C.expectConvex)
        {
            std::cout << "  FAILED: " << C.description << " was not classified as expected.\n";
            passed = false;
        }
    }

    // min t - 4b s.t. s * exp(x/s) + s * exp(y/s) <= t, x + y >= b and x + y <= 2b with s = 0.001 + 0.999b, a hull
    // reformulation of exp(x) + exp(y) <= t for b = 1. The perspectives are not multiplied out when the problem is
    // simplified. The optimum is 2 * exp(0.5) - 4 at b = 1 and x = y = 0.5, and b = 0 gives 0.002.
    auto createProblem = [&](EnvironmentPtr env)
    {
        auto problem = std::make_shared<Problem>(env);

        auto pb = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        auto px = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
        auto py = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 2.0);
        auto pt = std::make_shared<Variable>("t", E_VariableType::Real, 0.0, 100.0);
        problem->add({ pb, px, py, pt });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, pt));
        objective->add(std::make_shared<LinearTerm>(-4.0, pb));
        problem->add(objective);

        auto factor = [&]()
        {
            return std::make_shared<ExpressionSum>(
                number(0.001), std::make_shared<ExpressionProduct>(number(0.999), variable(pb)));
        };

        auto perspective = [&](VariablePtr v)
        {
            return std::make_shared<ExpressionProduct>(
                factor(), std::make_shared<ExpressionExp>(std::make_shared<ExpressionDivide>(variable(v), factor())));
        };

        LinearTerms epigraphTerms;
        epigraphTerms.add(std::make_shared<LinearTerm>(-1.0, pt));
        problem->add(std::make_shared<NonlinearConstraint>("exponential", epigraphTerms,
            std::make_shared<ExpressionSum>(perspective(px), perspective(py)), SHOT_DBL_MIN, 0.0));

        auto lower = std::make_shared<LinearConstraint>("lower", 0.0, SHOT_DBL_MAX);
        lower->add(std::make_shared<LinearTerm>(1.0, px));
        lower->add(std::make_shared<LinearTerm>(1.0, py));
        lower->add(std::make_shared<LinearTerm>(-1.0, pb));
        problem->add(lower);

        auto onOff = std::make_shared<LinearConstraint>("onOff", SHOT_DBL_MIN, 0.0);
        onOff->add(std::make_shared<LinearTerm>(1.0, px));
        onOff->add(std::make_shared<LinearTerm>(1.0, py));
        onOff->add(std::make_shared<LinearTerm>(-2.0, pb));
        problem->add(onOff);

        problem->finalize();
        return (problem);
    };

    std::vector<ES_MIPSolver> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.push_back(ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    mipSolvers.push_back(ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    mipSolvers.push_back(ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    mipSolvers.push_back(ES_MIPSolver::Highs);
#endif
#ifdef HAS_SCIP
    mipSolvers.push_back(ES_MIPSolver::SCIP);
#endif

    for(auto mipSolver : mipSolvers)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 30.0);

        std::string description = "exponential perspectives with MIP solver " + std::to_string((int)mipSolver);

        if(!solver->setProblem(createProblem(solver->getEnvironment())))
        {
            std::cout << "  FAILED: " << description << ": the problem could not be set.\n";
            passed = false;
            continue;
        }

        auto env = solver->getEnvironment();

        if(env->problem->properties.convexity != E_ProblemConvexity::Convex
            || env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex)
        {
            std::cout << "  FAILED: " << description << ": the problem is not classified as convex.\n";
            passed = false;
        }

        if(!solver->solveProblem())
        {
            std::cout << "  FAILED: " << description << ": the problem could not be solved.\n";
            passed = false;
            continue;
        }

        auto primalSolutions = solver->getPrimalSolutions();
        double dualBound = env->results->getCurrentDualBound();
        double optimum = 2.0 * std::exp(0.5) - 4.0;

        std::cout << "  " << description << ": "
                  << (primalSolutions.empty() ? SHOT_DBL_MAX : primalSolutions[0].objValue) << ", dual bound "
                  << dualBound << " (expected " << optimum << ")\n";

        if(primalSolutions.empty() || std::abs(primalSolutions[0].objValue - optimum) > 1e-3
            || std::abs(dualBound - optimum) > 5e-3)
        {
            std::cout << "  FAILED: " << description << ": the objective or dual bound is not the optimum.\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestInitialPOAConvexRelaxation()
{
    // The initial polyhedral outer approximation is generated from a convex relaxation of the problem, where the
    // nonconvex constraints are removed and only the linear and convex parts (concave when maximizing) of the
    // objective function are kept. Only the cuts for the convex constraints are valid for the problem, so no cuts may
    // be added for the nonconvex constraints or the relaxed objective function.

    bool passed = true;

    auto createProblem = [](EnvironmentPtr env, E_ObjectiveFunctionDirection direction)
    {
        auto problem = std::make_shared<Problem>(env);

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 5.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.1, 5.0);
        problem->add({ x, y });

        auto variableX = std::make_shared<ExpressionVariable>(x);
        auto variableY = std::make_shared<ExpressionVariable>(y);

        auto objective = std::make_shared<NonlinearObjectiveFunction>(direction);
        objective->add(std::make_shared<LinearTerm>(1.0, x));

        if(direction == E_ObjectiveFunctionDirection::Minimize)
        {
            // x + x^2 + exp(y) + sin(x), where sin(x) is not convex
            objective->add(std::make_shared<QuadraticTerm>(1.0, x, x));
            objective->add(std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionExp>(variableY), std::make_shared<ExpressionSin>(variableX)));
        }
        else
        {
            // x - x^2 + log(y) + exp(x), where exp(x) is not concave
            objective->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
            objective->add(std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionLog>(variableY), std::make_shared<ExpressionExp>(variableX)));
        }

        problem->add(objective);

        // exp(x) + y <= 5 is convex
        LinearTerms linearTerms;
        linearTerms.add(std::make_shared<LinearTerm>(1.0, y));
        problem->add(std::make_shared<NonlinearConstraint>(
            "c_convex", linearTerms, std::make_shared<ExpressionExp>(variableX), SHOT_DBL_MIN, 5.0));

        // x * y >= 1 is not convex
        problem->add(std::make_shared<NonlinearConstraint>(
            "c_nonconvex", std::make_shared<ExpressionProduct>(variableX, variableY), 1.0, SHOT_DBL_MAX));

        problem->finalize();

        return (problem);
    };

    VectorDouble point = { 1.0, 2.0 };

    struct Case
    {
        E_ObjectiveFunctionDirection direction;
        double expectedValue;
    };

    std::vector<Case> cases = { { E_ObjectiveFunctionDirection::Minimize, 1.0 + 1.0 + std::exp(2.0) },
        { E_ObjectiveFunctionDirection::Maximize, 1.0 - 1.0 + std::log(2.0) } };

    for(auto& C : cases)
    {
        auto solver = createTestSolver();
        auto problem = createProblem(solver->getEnvironment(), C.direction);
        auto relaxedProblem = problem->createCopy(solver->getEnvironment(), true, true);

        double value = relaxedProblem->objectiveFunction->calculateValue(point);
        std::string description
            = (C.direction == E_ObjectiveFunctionDirection::Minimize) ? "minimization" : "maximization";

        std::cout << "  Relaxed objective function value for " << description << ": " << value << " (expected "
                  << C.expectedValue << ")\n";

        if(std::abs(value - C.expectedValue) > 1e-8)
        {
            std::cout << "  FAILED: the relaxed objective function does not consist of the expected parts.\n";
            passed = false;
        }

        if(relaxedProblem->objectiveFunction->direction != C.direction)
        {
            std::cout << "  FAILED: the relaxed objective function has another direction.\n";
            passed = false;
        }
    }

    // The outer approximation generated when solving the minimization problem
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    solver->updateSetting("Presolve.InitialPOA.Use", true);

    // Feasibility-based bound tightening shrinks the bounds of x and y until exp(x) + y = 5 at the corners of the
    // variable bounds, so the outer approximation problems end in points already fulfilling the convex constraint and
    // need no cuts for it
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);

    if(!solver->setProblem(createProblem(env, E_ObjectiveFunctionDirection::Minimize)))
    {
        std::cout << "  FAILED: could not set the problem.\n";
        return (false);
    }

    int convexCuts = 0;
    int otherCuts = 0;
    int allCuts = 0;

    for(auto& C : env->reformulatedProblem->linearConstraints)
    {
        if(C->name.rfind("initPOA_", 0) != 0)
            continue;

        allCuts++;

        if(C->name.rfind("initPOA_c_convex_", 0) == 0)
        {
            convexCuts++;
            continue;
        }

        // A cut is named initPOA_<constraint>_<counter>. Without a MIP solver supporting quadratic terms, the square
        // in the objective function is partitioned into a convex auxiliary constraint, and cuts for it are valid.
        std::string source = C->name.substr(8, C->name.rfind('_') - 8);
        auto sourceConstraint = std::find_if(env->reformulatedProblem->numericConstraints.begin(),
            env->reformulatedProblem->numericConstraints.end(),
            [&](const NumericConstraintPtr& N) { return (N->name == source); });

        if(sourceConstraint == env->reformulatedProblem->numericConstraints.end()
            || (*sourceConstraint)->properties.convexity > E_Convexity::Convex)
        {
            std::cout << "  Cut " << C->name << " is not for a convex constraint.\n";
            otherCuts++;
        }
    }

    std::cout << "  Initial POA cuts for the convex constraint: " << convexCuts << ", for others: " << otherCuts
              << "\n";

    if(convexCuts == 0)
    {
        std::cout << "  FAILED: no cuts were generated for the convex constraint.\n";
        passed = false;
    }

    if(otherCuts > 0)
    {
        std::cout << "  FAILED: cuts were generated for other than the convex constraint.\n";
        passed = false;
    }

    // The outer approximation is a step of the presolve of the reformulated problem only, which counts the cuts
    auto summary = solver->getPresolveSummary();

    auto isInitialPOA = [](const PresolveStep& S) { return (S.type == E_PresolveStepType::InitialPOA); };

    if(std::any_of(summary.originalProblem.steps.begin(), summary.originalProblem.steps.end(), isInitialPOA))
    {
        std::cout << "  FAILED: the initial POA is a step of the presolve of the original problem.\n";
        passed = false;
    }

    auto step = std::find_if(
        summary.reformulatedProblem.steps.begin(), summary.reformulatedProblem.steps.end(), isInitialPOA);

    if(step == summary.reformulatedProblem.steps.end())
    {
        std::cout << "  FAILED: the initial POA is not a step of the presolve of the reformulated problem.\n";
        passed = false;
    }
    else if(step->numberOfAddedLinearizations != allCuts)
    {
        std::cout << "  FAILED: the initial POA step reports " << step->numberOfAddedLinearizations
                  << " linearizations, but " << allCuts << " were added.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestSquareBoundTightening()
{
    // Propagating a bound on x^2 back onto x must keep both signs of x when its domain contains zero: x^2 <= 4 means
    // x in [-2,2]. Squares were previously only tightened when x > 0, so, e.g., x^2/9 + y^2 <= 1 with x and y free
    // gave no bounds and the first dual problem was unbounded. Both representations of a square are checked: a
    // quadratic term and a nonlinear expression.

    bool passed = true;

    struct Case
    {
        std::string description;
        double variableLowerBound;
        double variableUpperBound;
        double expectedLowerBound;
        double expectedUpperBound;
    };

    std::vector<Case> cases = {
        { "x^2 <= 4, x free", -1e50, 1e50, -2.0, 2.0 },
        { "x^2 <= 4, x in [-1,10]", -1.0, 10.0, -1.0, 2.0 },
        { "x^2 <= 4, x in [0,10] (non-negative domain)", 0.0, 10.0, 0.0, 2.0 },
        { "x^2 <= 4, x in [-10,-1] (negative domain)", -10.0, -1.0, -2.0, -1.0 },
    };

    for(bool useExpression : { false, true })
    {
        for(auto& C : cases)
        {
            auto solver = createTestSolver();
            auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

            auto x = std::make_shared<SHOT::Variable>(
                "x", SHOT::E_VariableType::Real, C.variableLowerBound, C.variableUpperBound);
            problem->add(x);
            problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

            auto constraint = std::make_shared<SHOT::NonlinearConstraint>("square", SHOT_DBL_MIN, 4.0);

            if(useExpression)
            {
                constraint->add(
                    std::make_shared<SHOT::ExpressionSquare>(std::make_shared<SHOT::ExpressionVariable>(x)));
            }
            else
            {
                constraint->add(std::make_shared<SHOT::QuadraticTerm>(1.0, x, x));
            }

            problem->add(constraint);
            problem->finalize();
            FeasibilityBasedBoundTightening::run(problem);

            std::string description = C.description + (useExpression ? " (expression)" : " (quadratic term)");

            std::cout << "  " << description << ": [" << x->lowerBound << ", " << x->upperBound << "] (expected ["
                      << C.expectedLowerBound << ", " << C.expectedUpperBound << "])\n";

            if(std::abs(x->lowerBound - C.expectedLowerBound) > 1e-9
                || std::abs(x->upperBound - C.expectedUpperBound) > 1e-9)
            {
                std::cout << "  FAILED: " << description << " was not tightened as expected.\n";
                passed = false;
            }
        }
    }

    // An impossible or unbounded bound on the square must not change the variable
    auto freeVariable = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -1e50, 1e50);
    SHOT::ExpressionSquare square(std::make_shared<SHOT::ExpressionVariable>(freeVariable));

    if(square.tightenBounds(SHOT::Interval(-4.0, -1.0)) || square.tightenBounds(SHOT::Interval(-1e100, 1e100)))
    {
        std::cout << "  FAILED: an impossible or unbounded bound on x^2 tightened x to [" << freeVariable->lowerBound
                  << ", " << freeVariable->upperBound << "].\n";
        passed = false;
    }

    // x^2/9 + y^2 <= 1 bounds both variables, while in x^2 + z <= 1 the bound on x^2 comes from the unbounded z, so
    // taking its square root would only give a meaningless bound of magnitude 1e25
    auto solver = createTestSolver();
    auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

    auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -1e50, 1e50);
    auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -1e50, 1e50);
    auto u = std::make_shared<SHOT::Variable>("u", SHOT::E_VariableType::Real, -1e50, 1e50);
    auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -1e50, 1e50);
    problem->add(SHOT::Variables { x, y, u, z });
    problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

    auto ellipse = std::make_shared<SHOT::QuadraticConstraint>("ellipse", SHOT_DBL_MIN, 1.0);
    ellipse->add(std::make_shared<SHOT::QuadraticTerm>(1.0 / 9.0, x, x));
    ellipse->add(std::make_shared<SHOT::QuadraticTerm>(1.0, y, y));
    problem->add(ellipse);

    auto unboundedPartner = std::make_shared<SHOT::QuadraticConstraint>("unbounded_partner", SHOT_DBL_MIN, 1.0);
    unboundedPartner->add(std::make_shared<SHOT::LinearTerm>(1.0, z));
    unboundedPartner->add(std::make_shared<SHOT::QuadraticTerm>(1.0, u, u));
    problem->add(unboundedPartner);

    problem->finalize();
    FeasibilityBasedBoundTightening::run(problem);

    std::cout << "  x^2/9 + y^2 <= 1: x in [" << x->lowerBound << ", " << x->upperBound << "], y in [" << y->lowerBound
              << ", " << y->upperBound << "] (expected [-3, 3] and [-1, 1])\n";
    std::cout << "  u^2 + z <= 1: u in [" << u->lowerBound << ", " << u->upperBound << "] (expected unchanged)\n";

    if(std::abs(x->lowerBound + 3.0) > 1e-9 || std::abs(x->upperBound - 3.0) > 1e-9
        || std::abs(y->lowerBound + 1.0) > 1e-9 || std::abs(y->upperBound - 1.0) > 1e-9)
    {
        std::cout << "  FAILED: the ellipse did not bound x and y.\n";
        passed = false;
    }

    if(u->lowerBound != -1e50 || u->upperBound != 1e50)
    {
        std::cout << "  FAILED: an unbounded partner term gave u a bound.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestPolishWithoutPrimal()
{
    // A search can end without any primal solution, e.g. when a cut for a nonconvex constraint cuts away the whole
    // domain and the repaired dual problem keeps returning the same point. The final polish must then still solve an
    // NLP problem from the dual solution, also when the final dual problem gave no solution at all, since the NLP
    // solver may find a feasible point. Previously it was skipped whenever there was no primal solution.

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<SHOT::Problem>(env);
    problem->add(std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -1.0, 1.0));
    problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));
    problem->finalize();

    env->problem = problem;
    env->reformulatedProblem = problem;

    // A solution-limited iteration with a point, but no primal solution
    env->results->createIteration();
    auto iteration = env->results->getCurrentIteration();
    iteration->solutionPoints.push_back(SHOT::SolutionPoint { { -1.0 }, 0.0, 1, { 0, 1.0 }, false, 0.0 });
    iteration->MIPSolutionLimitUpdated = true;
    iteration->solutionStatus = SHOT::E_ProblemSolutionStatus::SolutionLimit;

    SHOT::TaskSelectPrimalFixedNLPPointsFromSolutionPool polish(env, true);
    polish.run();

    if(env->primalSolver->fixedPrimalNLPCandidates.size() != 1)
    {
        std::cout << "  FAILED: no NLP candidate was selected without a primal solution.\n";
        return false;
    }

    env->primalSolver->fixedPrimalNLPCandidates.clear();

    // A final iteration without solutions, e.g. an infeasible dual problem, uses the point of the previous one
    env->results->createIteration();
    env->results->getCurrentIteration()->solutionStatus = SHOT::E_ProblemSolutionStatus::Infeasible;
    polish.run();

    if(env->primalSolver->fixedPrimalNLPCandidates.size() != 1
        || env->primalSolver->fixedPrimalNLPCandidates.front().point.front() != -1.0)
    {
        std::cout << "  FAILED: the point of the previous iteration was not selected.\n";
        return false;
    }

    return true;
}

bool ModelTestArtificialIntegerBounds()
{
    // When a problem is read, a missing integer bound is replaced with Model.Variables.Integer.MinimumLowerBound or
    // MaximumUpperBound. A solution at such a bound must not be taken as the optimum: the problem may be unbounded or
    // have its optimum beyond the bound. If the dual problem is exact, the bound is removed and the problem is solved
    // again, and otherwise no optimality may be claimed.

    bool passed = true;

    auto temporaryDirectory = Utilities::createTemporaryDirectory("SHOT_artificial_bounds_");

    if(temporaryDirectory == "")
    {
        std::cout << "  FAILED: could not create a temporary directory.\n";
        return (false);
    }

    std::string header = "<?xml version=\"1.0\" encoding=\"UTF-8\"?><osil xmlns=\"os.optimizationservices.org\">"
                         "<instanceHeader><name>artificialbounds</name></instanceHeader><instanceData>";

    // The integer variable x has no bounds and b is a binary variable, so the problems are MILPs
    auto linearProblem = [&](std::string direction, std::string constraintBound, double coefficient)
    {
        return (header
            + "<variables numberOfVariables=\"2\"><var name=\"x\" type=\"I\" lb=\"-INF\"/><var name=\"b\" type=\"B\"/>"
              "</variables><objectives><obj maxOrMin=\""
            + direction
            + "\" numberOfObjCoef=\"1\"><coef idx=\"0\">1</coef></obj></objectives><constraints "
              "numberOfConstraints=\"1\"><con name=\"c\" "
            + constraintBound
            + "/></constraints><linearConstraintCoefficients numberOfValues=\"2\"><start><el>0</el><el>1</el>"
              "<el>2</el></start><rowIdx><el>0</el><el>0</el></rowIdx><value><el>1</el><el>"
            + std::to_string(coefficient) + "</el></value></linearConstraintCoefficients></instanceData></osil>");
    };

    // minimize x s.t. x^2 >= 1, where the quadratic constraint is nonconvex
    std::string nonconvexProblem = header
        + "<variables numberOfVariables=\"1\"><var name=\"x\" type=\"I\" lb=\"-INF\"/></variables><objectives><obj "
          "maxOrMin=\"min\" numberOfObjCoef=\"1\"><coef idx=\"0\">1</coef></obj></objectives><constraints "
          "numberOfConstraints=\"1\"><con name=\"e1\" lb=\"1\"/></constraints><quadraticCoefficients "
          "numberOfQuadraticTerms=\"1\"><qTerm idx=\"0\" idxOne=\"0\" idxTwo=\"0\" coef=\"1\"/>"
          "</quadraticCoefficients></instanceData></osil>";

    // minimize x s.t. exp(-x/1e9 - 4) <= 1, i.e. x >= -4e9, where the nonlinear constraint gives a single-tree solve
    // with the solvers that support it and the optimum is beyond the artificial bound
    std::string nonlinearProblem = header
        + "<variables numberOfVariables=\"2\"><var name=\"x\" type=\"I\" lb=\"-INF\"/><var name=\"b\" type=\"B\"/>"
          "</variables><objectives><obj maxOrMin=\"min\" numberOfObjCoef=\"2\"><coef idx=\"0\">1</coef><coef "
          "idx=\"1\">1</coef></obj></objectives><constraints numberOfConstraints=\"1\"><con name=\"c\" ub=\"1\"/>"
          "</constraints><nonlinearExpressions numberOfNonlinearExpressions=\"1\"><nl idx=\"0\"><exp><sum><times>"
          "<number value=\"-1e-9\"/><variable idx=\"0\"/></times><number value=\"-4\"/></sum></exp></nl>"
          "</nonlinearExpressions></instanceData></osil>";

    enum class Expected
    {
        Unbounded,
        Optimum,
        UnboundedIfExact,
        NoClaim
    };

    struct Case
    {
        std::string name;
        std::string contents;
        Expected expected;
        double optimum;
    };

    std::vector<Case> cases = {
        { "unbounded", linearProblem("min", "ub=\"0\"", -1.0), Expected::Unbounded, 0.0 },
        { "minimum_beyond_bound", linearProblem("min", "lb=\"-3e9\"", -1.0), Expected::Optimum, -3e9 },
        { "maximum_beyond_bound", linearProblem("max", "ub=\"5e9\"", 1.0), Expected::Optimum, 5e9 },
        { "nonconvex_unbounded", nonconvexProblem, Expected::UnboundedIfExact, 0.0 },
        { "nonlinear_beyond_bound", nonlinearProblem, Expected::NoClaim, -4e9 },
    };

    std::vector<std::pair<ES_MIPSolver, std::string>> mipSolvers;

#ifdef HAS_CBC
    mipSolvers.emplace_back(ES_MIPSolver::Cbc, "Cbc");
#endif
#ifdef HAS_HIGHS
    mipSolvers.emplace_back(ES_MIPSolver::Highs, "HiGHS");
#endif
#ifdef HAS_CPLEX
    mipSolvers.emplace_back(ES_MIPSolver::Cplex, "CPLEX");
#endif
#ifdef HAS_GUROBI
    mipSolvers.emplace_back(ES_MIPSolver::Gurobi, "Gurobi");
#endif

    for(auto& C : cases)
    {
        auto filename = temporaryDirectory + "/" + C.name + ".osil";

        if(!Utilities::writeStringToFile(filename, C.contents))
        {
            std::cout << "  FAILED: could not write " << filename << ".\n";
            passed = false;
            continue;
        }

        for(auto& [mipSolver, solverName] : mipSolvers)
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();

            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
            solver->updateSetting("Termination.TimeLimit", 30.0);

            if(!solver->setProblem(filename) || !solver->solveProblem())
            {
                std::cout << "  FAILED: " << C.name << " with " << solverName << " could not be solved.\n";
                passed = false;
                continue;
            }

            auto reason = env->results->terminationReason;
            bool claimsOptimality = reason == E_TerminationReason::AbsoluteGap
                || reason == E_TerminationReason::RelativeGap || reason == E_TerminationReason::ConstraintTolerance;
            bool isCasePassed = true;

            switch(C.expected)
            {
            case Expected::Unbounded:
                isCasePassed = (reason == E_TerminationReason::UnboundedProblem);
                break;

            case Expected::Optimum:
                isCasePassed = claimsOptimality && env->results->hasPrimalSolution()
                    && std::abs(env->results->getPrimalBound() - C.optimum) < 1.0;
                break;

            case Expected::UnboundedIfExact:
                isCasePassed = env->dualSolver->isDualProblemExact() ? reason == E_TerminationReason::UnboundedProblem
                                                                     : !claimsOptimality;
                break;

            // The optimum may not be found, but a solution at the artificial bound may not be claimed optimal
            case Expected::NoClaim:
            {
                // In exp(-x/1e9 - 4) <= 1, constraint feasibility permits x to differ from -4e9 by
                // 1e9 * log(1 + tolerance). This is still far smaller than the artificial-bound error.
                double objectiveTolerance = std::max(
                    1.0, 1e9 * std::log1p(env->settings->getSetting<double>("Termination.ConstraintTolerance")));

                if(claimsOptimality)
                    isCasePassed = env->results->hasPrimalSolution()
                        && std::abs(env->results->getPrimalBound() - C.optimum) <= objectiveTolerance;
                else
                    isCasePassed = reason != E_TerminationReason::InfeasibleProblem
                        && reason != E_TerminationReason::UnboundedProblem;

                break;
            }
            }

            std::cout << "  " << C.name << " with " << solverName << ": termination reason " << static_cast<int>(reason)
                      << ", primal bound " << fmt::format("{:.17g}", env->results->getPrimalBound()) << " "
                      << (isCasePassed ? "(as expected)" : "(FAILED)") << "\n";

            passed = passed && isCasePassed;
        }
    }

    std::error_code errorCode;
    fs::filesystem::remove_all(temporaryDirectory, errorCode);

    return passed;
}

bool ModelTestVariableBoundCache()
{
    // The bounds of the variables are also kept in vectors, e.g. used when calculating the bounds of the objective
    // function. Setting a bound must update them, otherwise, e.g., a variable whose bound has been removed is still
    // considered bounded.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 1.0);
    problem->add({ x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);
    problem->finalize();

    // Makes sure that the vectors have been calculated before the bounds are changed
    problem->getVariableBounds();

    problem->setVariableBounds(0, -5.0, 5.0);
    problem->setVariableLowerBound(1, -1.0);
    problem->setVariableUpperBound(1, 3.0);

    auto bounds = problem->getVariableBounds();

    if(bounds[0].l() != -5.0 || bounds[0].u() != 5.0 || bounds[1].l() != -1.0 || bounds[1].u() != 3.0)
    {
        std::cout << "  FAILED: the variable bounds were not updated: [" << bounds[0].l() << ", " << bounds[0].u()
                  << "] and [" << bounds[1].l() << ", " << bounds[1].u() << "].\n";
        passed = false;
    }

    auto objectiveBounds = problem->objectiveFunction->getBounds();

    if(objectiveBounds.l() != -5.0 || objectiveBounds.u() != 5.0)
    {
        std::cout << "  FAILED: the objective function bounds [" << objectiveBounds.l() << ", " << objectiveBounds.u()
                  << "] do not use the updated variable bounds.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestMaximizePartitionedSquares()
{
    // When the square terms of a maximized concave objective are partitioned, the objective is minimized with the
    // signs reversed, so -x^2 must become +s_sq_x with s_sq_x >= x^2. With the sign kept, the auxiliary variables go to
    // their upper bounds and the dual bound is invalid. The optimum is in the interior of the variable bounds, since
    // the primal solution is otherwise correct anyway.

    bool passed = true;

    // maximize 4x + 2y - x^2 - y^2 + b s.t. x + b <= 3, x, y in [0, 10], b binary -> optimum x=2, y=1, b=1, value 6
    auto buildProblem = [](const std::shared_ptr<Environment>& env)
    {
        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        problem->add({ x, y, b });

        auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<LinearTerm>(4.0, x));
        objective->add(std::make_shared<LinearTerm>(2.0, y));
        objective->add(std::make_shared<LinearTerm>(1.0, b));
        objective->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
        objective->add(std::make_shared<QuadraticTerm>(-1.0, y, y));
        problem->add(objective);

        auto constraint = std::make_shared<LinearConstraint>("c", SHOT_DBL_MIN, 3.0);
        constraint->add(std::make_shared<LinearTerm>(1.0, x));
        constraint->add(std::make_shared<LinearTerm>(1.0, b));
        problem->add(constraint);

        return problem;
    };

    const double expectedObjective = 6.0;
    const double tolerance = 0.01;

    for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
    {
        std::cout << "\n===== MIP solver: " << solverName << " =====\n";

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();

        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Warning));
        solver->updateSetting("Termination.TimeLimit", 20.0);
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);

        auto problem = buildProblem(env);
        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << "  FAILED: solver->setProblem() failed.\n";
            passed = false;
            continue;
        }

        // Gurobi and Cplex keep the convex quadratic objective as it is, so there are only partitioned terms with Cbc
        // and HiGHS
        int numberOfPartitionedTerms = 0;

        if(auto reformulatedObjective
            = std::dynamic_pointer_cast<LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction))
        {
            for(auto& T : reformulatedObjective->linearTerms)
            {
                if(T->variable->properties.auxiliaryType != E_AuxiliaryVariableType::SquareTermsPartitioning)
                    continue;

                numberOfPartitionedTerms++;

                if(T->coefficient <= 0.0)
                {
                    std::cout << "  FAILED: the partitioned term " << T->coefficient << "*" << T->variable->name
                              << " in the minimized objective should have a positive coefficient.\n";
                    passed = false;
                }
            }
        }

        if((mipSolver == ES_MIPSolver::Cbc || mipSolver == ES_MIPSolver::Highs) && numberOfPartitionedTerms != 2)
        {
            std::cout << "  FAILED: expected 2 partitioned square terms in the objective, found "
                      << numberOfPartitionedTerms << ".\n";
            passed = false;
        }

        if(!solver->solveProblem())
        {
            std::cout << "  FAILED: solver->solveProblem() failed.\n";
            passed = false;
            continue;
        }

        passed = CheckSolvedObjective(env, expectedObjective, "[" + solverName + "] maximized partitioned squares")
            && passed;

        double dualBound = env->results->getGlobalDualBound();
        std::cout << "  [" << solverName << "] dual bound = " << dualBound << "\n";

        if(dualBound < expectedObjective - 1e-6 || dualBound > expectedObjective + tolerance)
        {
            std::cout << "  FAILED: the dual bound " << dualBound << " is not a valid and tight bound for the optimum "
                      << expectedObjective << ".\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestLDLFactorizationFillLimit()
{
    // A chain x_0 - x_1 - ... with squares, where every x_i also has a bilinear term with a tiny coefficient with a
    // variable y_i without a square. Eigen's AMD ordering places the y_i last, since they have no diagonal element,
    // and their block of L becomes dense, since they are coupled through the chain. The factorization must then be
    // skipped. With squares of the y_i, L is sparse, and the factorization must be performed.

    bool passed = true;

    const int chainLength = 1500;

    for(bool withSquaresOfLeaves : { false, true })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        auto problem = std::make_shared<Problem>(env);

        Variables chain, leaves;

        for(int i = 0; i < chainLength; i++)
        {
            chain.push_back(std::make_shared<Variable>("x" + std::to_string(i), E_VariableType::Real, -1.0, 1.0));
            leaves.push_back(std::make_shared<Variable>("y" + std::to_string(i), E_VariableType::Real, -1.0, 1.0));
        }

        problem->add(chain);
        problem->add(leaves);

        // Collected first, since add(term) searches every term already added
        QuadraticTerms collectedTerms;

        for(int i = 0; i < chainLength; i++)
        {
            collectedTerms.push_back(std::make_shared<QuadraticTerm>(2.0, chain[i], chain[i]));
            collectedTerms.push_back(std::make_shared<QuadraticTerm>(1e-9, chain[i], leaves[i]));

            if(i + 1 < chainLength)
                collectedTerms.push_back(std::make_shared<QuadraticTerm>(-1.0, chain[i], chain[i + 1]));

            if(withSquaresOfLeaves)
                collectedTerms.push_back(std::make_shared<QuadraticTerm>(1.0, leaves[i], leaves[i]));
        }

        QuadraticTerms terms;
        terms.add(collectedTerms);
        terms.takeOwnership(problem);

        std::cout << "\nWith squares of the leaves: " << withSquaresOfLeaves << "\n";

        if(terms.getConvexity() != E_Convexity::Convex)
        {
            std::cout << "  FAILED: the quadratic terms should be convex.\n";
            passed = false;
            continue;
        }

        terms.performLDLFactorization(100.0);

        std::cout << "  nonzeros in L: " << terms.LDLFactorNonzeros
                  << ", factorization successful: " << terms.LDLFactorizationSuccessful
                  << ", too dense: " << terms.LDLFactorizationTooDense << "\n";

        if(withSquaresOfLeaves && (!terms.LDLFactorizationSuccessful || terms.LDLFactorizationTooDense))
        {
            std::cout << "  FAILED: the sparse factorization should be performed.\n";
            passed = false;
        }
        else if(!withSquaresOfLeaves && (terms.LDLFactorizationSuccessful || !terms.LDLFactorizationTooDense))
        {
            std::cout << "  FAILED: the dense factorization should be skipped.\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestLDLFactorizationScaling()
{
    // The LDL factorization is only used if the matrix reconstructed from it is close to the original one. The
    // tolerance must be relative to the size of the elements, otherwise the round-off error for a matrix with large
    // coefficients rejects a correct factorization, and the eigenvalue decomposition is used instead.

    bool passed = true;

    const int numberOfVariables = 30;

    for(double scale : { 1.0, 1e6 })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        auto problem = std::make_shared<Problem>(env);

        Variables variables;

        for(int i = 0; i < numberOfVariables; i++)
            variables.push_back(std::make_shared<Variable>("x" + std::to_string(i), E_VariableType::Real, -10.0, 10.0));

        problem->add(variables);

        // Q = A^T A + I is positive definite, with A a dense matrix with deterministic pseudo-random elements
        Eigen::MatrixXd A(numberOfVariables, numberOfVariables);

        for(int i = 0; i < numberOfVariables; i++)
        {
            for(int j = 0; j < numberOfVariables; j++)
                A(i, j) = std::sin(1.0 + 7.0 * i + 13.0 * j * j);
        }

        Eigen::MatrixXd Q
            = (A.transpose() * A + Eigen::MatrixXd::Identity(numberOfVariables, numberOfVariables)) * scale;

        // x^T Q x as terms, with the off-diagonal elements combined into one bilinear term
        QuadraticTerms terms;

        for(int i = 0; i < numberOfVariables; i++)
        {
            terms.add(std::make_shared<QuadraticTerm>(Q(i, i), variables[i], variables[i]));

            for(int j = i + 1; j < numberOfVariables; j++)
                terms.add(std::make_shared<QuadraticTerm>(2.0 * Q(i, j), variables[i], variables[j]));
        }

        terms.takeOwnership(problem);

        std::cout << "\nScale " << scale << ":\n";

        if(terms.getConvexity() != E_Convexity::Convex)
        {
            std::cout << "  FAILED: the quadratic terms should be convex.\n";
            passed = false;
            continue;
        }

        terms.performLDLFactorization();

        if(!terms.LDLFactorizationSuccessful)
        {
            std::cout << "  FAILED: the LDL factorization was rejected.\n";
            passed = false;
            continue;
        }

        // The decomposition used in the reformulation is 0.5 * sum_i d_i * (sum_j L_ji * x_j)^2
        VectorDouble point(numberOfVariables);

        for(int i = 0; i < numberOfVariables; i++)
            point[i] = std::cos(3.0 * i);

        double value = terms.calculate(point);
        double decomposedValue = 0.0;

        for(int i = 0; i < numberOfVariables; i++)
        {
            double sum = 0.0;

            for(auto [variable, j] : terms.variableMap)
                sum += terms.matrixData->LDLMatrixL.coeff(j, i) * point[variable->getIndex()];

            decomposedValue += 0.5 * terms.LDLDiag[i] * sum * sum;
        }

        std::cout << "  x^T Q x = " << value << ", from the LDL factorization = " << decomposedValue << "\n";

        if(std::abs(value - decomposedValue) > 1e-9 * std::max(1.0, std::abs(value)))
        {
            std::cout << "  FAILED: the LDL factorization does not give the same value.\n";
            passed = false;
        }
    }

    return passed;
}

// Feasibility-based bound tightening implemented directly, by summing the bounds of all the other terms in a constraint
// for each term, as it was before FeasibilityBasedBoundTightening::run() kept these sums in a segment tree. It is a
// reference for that faster implementation, which must tighten the same bounds. The time limit checks are left out, so
// it is compared with a run of FeasibilityBasedBoundTightening::run() that does not reach its time limit, and the
// bounds of the original problem are updated after each constraint instead of once at the end.
namespace BoundTighteningReference
{
bool tightenConstraint(ProblemPtr problem, NumericConstraintPtr constraint)
{
    auto env = problem->env;
    bool boundsUpdated = false;

    try
    {
        if(constraint->properties.hasLinearTerms)
        {
            Interval otherTermsBound(constraint->constant);

            if(constraint->properties.hasQuadraticTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->quadraticTerms.getBounds();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto terms = std::dynamic_pointer_cast<LinearConstraint>(constraint)->linearTerms;

            for(auto& T : terms)
            {
                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBound;

                for(auto& T2 : terms)
                {
                    if(T2 == T)
                        continue;

                    newBound += T2->getBounds();
                }

                Interval termBound = Interval(constraint->valueLHS, constraint->valueRHS) - newBound;

                termBound = termBound / T->coefficient;

                if(T->variable->tightenBounds(termBound))
                    boundsUpdated = true;
            }
        }

        if(constraint->properties.hasQuadraticTerms)
        {
            Interval otherTermsBound(constraint->constant);

            if(constraint->properties.hasLinearTerms)
                otherTermsBound += std::dynamic_pointer_cast<LinearConstraint>(constraint)->linearTerms.getBounds();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto terms = std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->quadraticTerms;
            double maxUpperBound = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");

            for(auto& T : terms)
            {
                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBound;

                for(auto& T2 : terms)
                {
                    if(T2 == T)
                        continue;

                    newBound += T2->getBounds();
                }

                Interval termBound = Interval(constraint->valueLHS, constraint->valueRHS) - newBound;

                termBound = termBound / T->coefficient;

                if(T->firstVariable == T->secondVariable)
                {
                    if(termBound.u() >= maxUpperBound)
                        continue;

                    ExpressionSquare square(std::make_shared<ExpressionVariable>(T->firstVariable));

                    if(square.tightenBounds(termBound))
                        boundsUpdated = true;
                }
                else
                {
                    Interval firstVariableBound = T->firstVariable->getBound();
                    Interval secondVariableBound = T->secondVariable->getBound();

                    if((firstVariableBound.l() > 0 || firstVariableBound.u() < 0)
                        && T->secondVariable->tightenBounds(termBound / firstVariableBound))
                        boundsUpdated = true;

                    if((secondVariableBound.l() > 0 || secondVariableBound.u() < 0)
                        && T->firstVariable->tightenBounds(termBound / secondVariableBound))
                        boundsUpdated = true;
                }
            }
        }

        if(constraint->properties.hasMonomialTerms)
        {
            Interval otherTermsBound(constraint->constant);

            if(constraint->properties.hasLinearTerms)
                otherTermsBound += std::dynamic_pointer_cast<LinearConstraint>(constraint)->linearTerms.getBounds();

            if(constraint->properties.hasQuadraticTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->quadraticTerms.getBounds();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto terms = std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms;

            for(auto& T : terms)
            {
                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBound;

                for(auto& T2 : terms)
                {
                    if(T2 == T)
                        continue;

                    newBound += T2->getBounds();
                }

                Interval termBound = Interval(constraint->valueLHS, constraint->valueRHS) - newBound;
                termBound = termBound / T->coefficient;

                for(auto& V1 : T->variables)
                {
                    Interval othersBound(1.0);

                    for(auto& V2 : T->variables)
                    {
                        if(V1 == V2)
                            continue;

                        othersBound *= V2->getBound();
                    }

                    if(othersBound.l() <= 0 && othersBound.u() >= 0)
                        continue;

                    if(V1->tightenBounds(termBound / othersBound))
                        boundsUpdated = true;
                }
            }
        }

        if(constraint->properties.hasSignomialTerms)
        {
            Interval otherTermsBound(constraint->constant);

            if(constraint->properties.hasLinearTerms)
                otherTermsBound += std::dynamic_pointer_cast<LinearConstraint>(constraint)->linearTerms.getBounds();

            if(constraint->properties.hasQuadraticTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->quadraticTerms.getBounds();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto terms = std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms;

            for(auto& T : terms)
            {
                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBound;

                for(auto& T2 : terms)
                {
                    if(T2 == T)
                        continue;

                    newBound += T2->getBounds();
                }

                Interval termBound = Interval(constraint->valueLHS, constraint->valueRHS) - newBound;

                termBound = termBound / T->coefficient;

                for(auto& E1 : T->elements)
                {
                    Interval othersBound(1.0);

                    for(auto& E2 : T->elements)
                    {
                        if(E1 == E2)
                            continue;

                        othersBound *= E2->getBounds();
                    }

                    if(othersBound.l() <= 0 && othersBound.u() >= 0)
                        continue;

                    if(E1->tightenBounds(termBound / othersBound))
                        boundsUpdated = true;
                }
            }
        }

        if(constraint->properties.hasNonlinearExpression)
        {
            Interval otherTermsBound(constraint->constant);

            if(constraint->properties.hasLinearTerms)
                otherTermsBound += std::dynamic_pointer_cast<LinearConstraint>(constraint)->linearTerms.getBounds();

            if(constraint->properties.hasQuadraticTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->quadraticTerms.getBounds();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            Interval candidate = Interval(constraint->valueLHS, constraint->valueRHS) - otherTermsBound;

            if(std::dynamic_pointer_cast<NonlinearConstraint>(constraint)
                    ->nonlinearExpression->tightenBounds(candidate))
                boundsUpdated = true;
        }
    }
    catch(IntervalError&)
    {
    }

    if(boundsUpdated && problem->properties.isReformulated)
    {
        for(size_t i = 0; i < env->problem->allVariables.size(); i++)
        {
            if(problem->allVariables[i]->lowerBound > env->problem->allVariables[i]->lowerBound)
                env->problem->allVariables[i]->lowerBound = problem->allVariables[i]->lowerBound;

            if(problem->allVariables[i]->upperBound < env->problem->allVariables[i]->upperBound)
                env->problem->allVariables[i]->upperBound = problem->allVariables[i]->upperBound;
        }
    }

    return (boundsUpdated);
}

void tighten(ProblemPtr problem)
{
    auto env = problem->env;

    int numberOfIterations = env->settings->getSetting<int>("Presolve.FeasibilityBased.MaxPasses");
    bool useNonlinearBoundTightening = env->settings->getSetting<bool>("Presolve.FeasibilityBased.UseNonlinear");

    for(int i = 0; i < numberOfIterations; i++)
    {
        bool boundsUpdated = false;

        for(auto& C : problem->linearConstraints)
            boundsUpdated = tightenConstraint(problem, C) || boundsUpdated;

        for(auto& C : problem->quadraticConstraints)
            boundsUpdated = tightenConstraint(problem, C) || boundsUpdated;

        if(useNonlinearBoundTightening)
        {
            for(auto& C : problem->nonlinearConstraints)
                boundsUpdated = tightenConstraint(problem, C) || boundsUpdated;
        }

        if(!boundsUpdated)
            break;
    }
}
} // namespace BoundTighteningReference

// Bound tightening must not stop on its time limit when compared with the reference, which has none
void DisableBoundTighteningTimeLimit(EnvironmentPtr env)
{
    env->settings->updateSetting("Presolve.FeasibilityBased.TimeLimit", 1e9);
}

bool AreBoundsEqual(double first, double second)
{
    if(first == second || (std::isnan(first) && std::isnan(second)))
        return (true);

    // The sums of the term bounds may be added in a different order, which can change the last digits
    return (std::abs(first - second) <= 1e-9 * std::max({ 1.0, std::abs(first), std::abs(second) }));
}

bool AreVariableBoundsEqual(const Variables& variables, const Variables& referenceVariables, const std::string& name)
{
    if(variables.size() != referenceVariables.size())
    {
        std::cout << "  FAILED: " << name << " has " << variables.size() << " variables, but the reference has "
                  << referenceVariables.size() << ".\n";
        return (false);
    }

    int numberOfDifferences = 0;

    for(size_t i = 0; i < variables.size(); i++)
    {
        auto& V = variables[i];
        auto& R = referenceVariables[i];

        if(AreBoundsEqual(V->lowerBound, R->lowerBound) && AreBoundsEqual(V->upperBound, R->upperBound)
            && V->properties.hasLowerBoundBeenTightened == R->properties.hasLowerBoundBeenTightened
            && V->properties.hasUpperBoundBeenTightened == R->properties.hasUpperBoundBeenTightened)
            continue;

        if(numberOfDifferences < 10)
        {
            std::cout << std::setprecision(17) << "  FAILED: " << name << ", variable " << V->name << ": ["
                      << V->lowerBound << ", " << V->upperBound << "] (tightened "
                      << V->properties.hasLowerBoundBeenTightened << V->properties.hasUpperBoundBeenTightened
                      << "), reference [" << R->lowerBound << ", " << R->upperBound << "] (tightened "
                      << R->properties.hasLowerBoundBeenTightened << R->properties.hasUpperBoundBeenTightened << ")\n";
        }

        numberOfDifferences++;
    }

    if(numberOfDifferences > 0)
        std::cout << "  " << numberOfDifferences << " variables differ in " << name << ".\n";

    return (numberOfDifferences == 0);
}

int CountTightenedVariables(const Variables& variables)
{
    return (static_cast<int>(std::count_if(variables.begin(), variables.end(), [](const VariablePtr& V)
        { return (V->properties.hasLowerBoundBeenTightened || V->properties.hasUpperBoundBeenTightened); })));
}

// A problem with all the kinds of terms bound tightening handles, generated from a seed so that the same problem can be
// created twice. Some variables are unbounded or fixed, and some coefficients are zero or almost zero, since these are
// the cases where the sums of the term bounds are infinite or terms are skipped.
ProblemPtr CreateRandomBoundTighteningProblem(
    EnvironmentPtr env, unsigned int seed, int numberOfVariables, int numberOfConstraints, int maxNumberOfTerms)
{
    std::mt19937 generator(seed);

    auto randomInteger
        = [&generator](int min, int max) { return (std::uniform_int_distribution<int>(min, max)(generator)); };
    auto randomReal = [&generator](double min, double max)
    { return (std::uniform_real_distribution<double>(min, max)(generator)); };

    auto problem = std::make_shared<Problem>(env);
    problem->name = "random_fbbt_" + std::to_string(seed);

    Variables variables;

    for(int i = 0; i < numberOfVariables; i++)
    {
        int typeChoice = randomInteger(0, 9);
        auto type = (typeChoice < 7) ? E_VariableType::Real
                                     : ((typeChoice < 9) ? E_VariableType::Integer : E_VariableType::Binary);

        double lowerBound = std::round(randomReal(-10.0, 5.0));
        double upperBound = lowerBound + std::round(randomReal(0.0, 15.0));

        if(type == E_VariableType::Real)
        {
            lowerBound = randomReal(-10.0, 5.0);
            upperBound = lowerBound + randomReal(0.0, 15.0);
        }

        int boundChoice = randomInteger(0, 19);

        if(boundChoice == 0)
            lowerBound = SHOT_DBL_MIN;
        else if(boundChoice == 1)
            upperBound = SHOT_DBL_MAX;
        else if(boundChoice == 2)
        {
            lowerBound = SHOT_DBL_MIN;
            upperBound = SHOT_DBL_MAX;
        }
        else if(boundChoice == 3)
            upperBound = lowerBound;

        auto variable = std::make_shared<Variable>("x" + std::to_string(i), type, lowerBound, upperBound);
        variables.push_back(variable);
    }

    problem->add(variables);

    auto randomVariable = [&]() { return (variables[randomInteger(0, numberOfVariables - 1)]); };

    auto randomCoefficient = [&]()
    {
        int choice = randomInteger(0, 19);

        if(choice == 0)
            return (0.0);

        if(choice == 1)
            return (1e-18);

        return (randomReal(-5.0, 5.0));
    };

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, variables[0]));
    problem->add(objective);

    for(int c = 0; c < numberOfConstraints; c++)
    {
        int kind = randomInteger(0, 2);
        std::string name = "c" + std::to_string(c);

        double valueLHS = SHOT_DBL_MIN;
        double valueRHS = SHOT_DBL_MAX;
        int senseChoice = randomInteger(0, 3);

        if(senseChoice == 0)
            valueRHS = randomReal(-20.0, 20.0);
        else if(senseChoice == 1)
            valueLHS = randomReal(-20.0, 20.0);
        else if(senseChoice == 2)
        {
            valueLHS = randomReal(-20.0, 20.0);
            valueRHS = valueLHS;
        }
        else
        {
            valueLHS = randomReal(-40.0, 0.0);
            valueRHS = valueLHS + randomReal(0.0, 40.0);
        }

        int numberOfLinearTerms = randomInteger(1, maxNumberOfTerms);
        int numberOfQuadraticTerms = (kind >= 1) ? randomInteger(1, maxNumberOfTerms) : 0;

        LinearTerms linearTerms;

        for(int t = 0; t < numberOfLinearTerms; t++)
            linearTerms.add(std::make_shared<LinearTerm>(randomCoefficient(), randomVariable()));

        QuadraticTerms quadraticTerms;

        for(int t = 0; t < numberOfQuadraticTerms; t++)
        {
            auto firstVariable = randomVariable();
            auto secondVariable = (randomInteger(0, 2) == 0) ? firstVariable : randomVariable();
            quadraticTerms.add(std::make_shared<QuadraticTerm>(randomCoefficient(), firstVariable, secondVariable));
        }

        if(kind == 0)
        {
            problem->add(std::make_shared<LinearConstraint>(name, linearTerms, valueLHS, valueRHS));
        }
        else if(kind == 1)
        {
            problem->add(std::make_shared<QuadraticConstraint>(name, linearTerms, quadraticTerms, valueLHS, valueRHS));
        }
        else
        {
            auto constraint = std::make_shared<NonlinearConstraint>(name, valueLHS, valueRHS);
            constraint->add(linearTerms);
            constraint->add(quadraticTerms);

            int numberOfMonomialTerms = randomInteger(0, 3);

            for(int t = 0; t < numberOfMonomialTerms; t++)
            {
                Variables monomialVariables { randomVariable(), randomVariable(), randomVariable() };
                constraint->add(std::make_shared<MonomialTerm>(randomCoefficient(), monomialVariables));
            }

            int numberOfSignomialTerms = randomInteger(0, 3);
            std::vector<double> powers { 2.0, 3.0, 0.5, -1.0, 1.5, -2.0 };

            for(int t = 0; t < numberOfSignomialTerms; t++)
            {
                SignomialElements elements;
                int numberOfElements = randomInteger(1, 2);

                for(int e = 0; e < numberOfElements; e++)
                {
                    elements.push_back(std::make_shared<SignomialElement>(
                        randomVariable(), powers[randomInteger(0, (int)powers.size() - 1)]));
                }

                constraint->add(std::make_shared<SignomialTerm>(randomCoefficient(), elements));
            }

            if(randomInteger(0, 1) == 0)
            {
                constraint->add(std::make_shared<ExpressionExp>(
                    std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(randomReal(-0.5, 0.5)),
                        std::make_shared<ExpressionVariable>(randomVariable()))));
            }

            problem->add(constraint);
        }
    }

    problem->finalize();

    return (problem);
}

bool ModelTestBoundTighteningMatchesReference()
{
    // Bound tightening sums the bounds of all the other terms in a constraint for each term. Doing this once per
    // constraint instead must not change which bounds are tightened, including when term bounds are infinite, terms
    // are skipped because of a zero coefficient, or a variable is in several terms.

    bool passed = true;

    struct Size
    {
        int numberOfVariables;
        int numberOfConstraints;
        int maxNumberOfTerms;
        int numberOfProblems;
    };

    std::vector<Size> sizes = { { 4, 3, 3, 150 }, { 10, 8, 8, 100 }, { 40, 20, 40, 20 }, { 300, 4, 400, 3 } };

    int numberOfProblems = 0;
    int numberOfTightenedVariables = 0;
    unsigned int seed = 1;

    for(auto& S : sizes)
    {
        for(int p = 0; p < S.numberOfProblems; p++, seed++)
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            DisableBoundTighteningTimeLimit(env);

            auto referenceSolver = createTestSolver();
            auto referenceEnv = referenceSolver->getEnvironment();
            DisableBoundTighteningTimeLimit(referenceEnv);

            // The reference bounds the terms separately and does not stop on small improvements
            env->settings->updateSetting("Presolve.FeasibilityBased.UseQuadraticGroups", false);
            env->settings->updateSetting("Presolve.FeasibilityBased.MinImprovement.Relative", 0.0);

            auto problem = CreateRandomBoundTighteningProblem(
                env, seed, S.numberOfVariables, S.numberOfConstraints, S.maxNumberOfTerms);
            auto referenceProblem = CreateRandomBoundTighteningProblem(
                referenceEnv, seed, S.numberOfVariables, S.numberOfConstraints, S.maxNumberOfTerms);

            FeasibilityBasedBoundTightening::run(problem);
            BoundTighteningReference::tighten(referenceProblem);

            numberOfProblems++;
            numberOfTightenedVariables += CountTightenedVariables(problem->allVariables);

            if(!AreVariableBoundsEqual(problem->allVariables, referenceProblem->allVariables, problem->name))
                passed = false;
        }
    }

    std::cout << "  Compared bound tightening with the reference on " << numberOfProblems << " problems, where "
              << numberOfTightenedVariables << " variables were tightened.\n";

    // The comparison is only meaningful if bounds are actually tightened
    if(numberOfTightenedVariables == 0)
    {
        std::cout << "  FAILED: no bounds were tightened in the generated problems.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestBoundTighteningMatchesReferenceOnInstances()
{
    // As ModelTestBoundTighteningMatchesReference, but on problems read from files, and also on their reformulated
    // problems, where bound tightening also updates the bounds of the original problem.

    bool passed = true;

    std::vector<std::string> problemFiles = { "data/tls2.osil", "data/synthes1.osil", "data/fo7.osil",
        "data/flay02h.osil", "data/ex1252a.osil", "data/clay0305h.osil", "data/gear.osil", "data/windfac.osil",
        "data/ex4.osil", "data/alan.osil", "data/meanvarxsc.osil", "data/instances/MINLP-convex-small/batch.osil",
        "data/instances/MINLP-convex-small/portfol_card.osil", "data/instances/MINLP-nonconvex/ex1244.osil",
        "data/instances/MINLP-nonconvex/ex1263.osil" };

    int numberOfTightenedVariables = 0;

    for(auto& file : problemFiles)
    {
        // Original problem, read without the bound tightening that Solver::setProblem performs
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            DisableBoundTighteningTimeLimit(env);

            auto referenceSolver = createTestSolver();
            auto referenceEnv = referenceSolver->getEnvironment();
            DisableBoundTighteningTimeLimit(referenceEnv);

            // The reference bounds the terms separately and does not stop on small improvements
            env->settings->updateSetting("Presolve.FeasibilityBased.UseQuadraticGroups", false);
            env->settings->updateSetting("Presolve.FeasibilityBased.MinImprovement.Relative", 0.0);

            auto problem = std::make_shared<Problem>(env);
            auto referenceProblem = std::make_shared<Problem>(referenceEnv);

            if(ModelingSystemOSiL(env).createProblem(problem, file) != E_ProblemCreationStatus::NormalCompletion
                || ModelingSystemOSiL(referenceEnv).createProblem(referenceProblem, file)
                    != E_ProblemCreationStatus::NormalCompletion)
            {
                std::cout << "  FAILED: could not read " << file << ".\n";
                passed = false;
                continue;
            }

            FeasibilityBasedBoundTightening::run(problem);
            BoundTighteningReference::tighten(referenceProblem);

            int tightened = CountTightenedVariables(problem->allVariables);
            numberOfTightenedVariables += tightened;
            std::cout << "  " << file << ": " << tightened << " variables tightened in the original problem.\n";

            if(!AreVariableBoundsEqual(problem->allVariables, referenceProblem->allVariables, file))
                passed = false;
        }

        // Reformulated problem
        {
            auto createReformulatedProblem = [&file](Solver* solver)
            {
                auto env = solver->getEnvironment();
                DisableBoundTighteningTimeLimit(env);
                solver->updateSetting("Presolve.FeasibilityBased.Use", false);
                solver->updateSetting("Presolve.FeasibilityBased.UseQuadraticGroups", false);
                solver->updateSetting("Presolve.FeasibilityBased.MinImprovement.Relative", 0.0);
                solver->updateSetting("Presolve.InitialPOA.Use", false);

                // The reference copies the bounds to the original problem, which SHOT only does when the bounds of the
                // presolved problem hold for all solutions
                solver->updateSetting("Presolve.DualReductions", static_cast<int>(ES_PresolveDualReductions::None));
                return (solver->setProblem(file));
            };

            auto solver = createTestSolver();
            auto referenceSolver = createTestSolver();

            if(!createReformulatedProblem(solver.get()) || !createReformulatedProblem(referenceSolver.get()))
            {
                std::cout << "  FAILED: could not reformulate " << file << ".\n";
                passed = false;
                continue;
            }

            auto env = solver->getEnvironment();
            auto referenceEnv = referenceSolver->getEnvironment();

            FeasibilityBasedBoundTightening::run(env->reformulatedProblem);
            BoundTighteningReference::tighten(referenceEnv->reformulatedProblem);

            int tightened = CountTightenedVariables(env->reformulatedProblem->allVariables);
            numberOfTightenedVariables += tightened;
            std::cout << "  " << file << ": " << tightened << " variables tightened in the reformulated problem.\n";

            if(!AreVariableBoundsEqual(env->reformulatedProblem->allVariables,
                   referenceEnv->reformulatedProblem->allVariables, file + " (reformulated)"))
                passed = false;

            if(!AreVariableBoundsEqual(
                   env->problem->allVariables, referenceEnv->problem->allVariables, file + " (original, updated)"))
                passed = false;
        }
    }

    if(numberOfTightenedVariables == 0)
    {
        std::cout << "  FAILED: no bounds were tightened in the instances.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestBoundTighteningSkipsUnchangedConstraints()
{
    // A chain of equalities x_i - x_(i-1) = 0, listed from its end, so that the bound x_0 in [0, 1] only moves one link
    // further in each pass, two quadratic constraints that share their variables, and many constraints that no pass
    // tightens. Later passes only use the constraints whose variables have changed since they were last used, which
    // must give the bounds and the number of passes of using all the constraints in each pass.

    bool passed = true;

    const int chainLength = 30;
    const int numberOfOtherConstraints = 2000;
    const int maxPasses = 100;

    auto createProblem = [&](EnvironmentPtr env)
    {
        DisableBoundTighteningTimeLimit(env);
        env->settings->updateSetting("Presolve.FeasibilityBased.MaxPasses", maxPasses);

        auto problem = std::make_shared<Problem>(env);
        problem->name = "chain";

        Variables chain;

        for(int i = 0; i < chainLength; i++)
        {
            chain.push_back(std::make_shared<Variable>(
                "x" + std::to_string(i), E_VariableType::Real, i == 0 ? 0.0 : -100.0, i == 0 ? 1.0 : 100.0));
        }

        problem->add(chain);

        auto w = std::make_shared<Variable>("w", E_VariableType::Real, -5.0, 5.0);
        auto v = std::make_shared<Variable>("v", E_VariableType::Real, -5.0, 5.0);
        problem->add(Variables { w, v });

        Variables others;

        for(int k = 0; k < numberOfOtherConstraints; k++)
        {
            others.push_back(std::make_shared<Variable>("y" + std::to_string(k), E_VariableType::Real, 0.0, 10.0));
            others.push_back(std::make_shared<Variable>("z" + std::to_string(k), E_VariableType::Real, 0.0, 10.0));
        }

        problem->add(others);

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, chain[chainLength - 1]));
        problem->add(objective);

        for(int i = chainLength - 1; i >= 1; i--)
        {
            auto constraint = std::make_shared<LinearConstraint>("c" + std::to_string(i), 0.0, 0.0);
            constraint->add(std::make_shared<LinearTerm>(1.0, chain[i]));
            constraint->add(std::make_shared<LinearTerm>(-1.0, chain[i - 1]));
            problem->add(constraint);
        }

        // x_3^2 + w^2 <= 2 and w^2 + v^2 <= 1 tighten w and v, and are used again when x_3 is tightened
        auto q1 = std::make_shared<QuadraticConstraint>("q1", SHOT_DBL_MIN, 2.0);
        q1->add(std::make_shared<QuadraticTerm>(1.0, chain[3], chain[3]));
        q1->add(std::make_shared<QuadraticTerm>(1.0, w, w));
        problem->add(q1);

        auto q2 = std::make_shared<QuadraticConstraint>("q2", SHOT_DBL_MIN, 1.0);
        q2->add(std::make_shared<QuadraticTerm>(1.0, w, w));
        q2->add(std::make_shared<QuadraticTerm>(1.0, v, v));
        problem->add(q2);

        // y_k + z_k <= 15 holds for all the bounds
        for(int k = 0; k < numberOfOtherConstraints; k++)
        {
            auto constraint = std::make_shared<LinearConstraint>("o" + std::to_string(k), SHOT_DBL_MIN, 15.0);
            constraint->add(std::make_shared<LinearTerm>(1.0, others[2 * k]));
            constraint->add(std::make_shared<LinearTerm>(1.0, others[2 * k + 1]));
            problem->add(constraint);
        }

        problem->finalize();
        return (problem);
    };

    auto solver = createTestSolver();
    auto problem = createProblem(solver->getEnvironment());
    auto result = FeasibilityBasedBoundTightening::run(problem);

    auto referenceSolver = createTestSolver();
    auto referenceProblem = createProblem(referenceSolver->getEnvironment());
    int referencePasses = 0;

    for(int i = 0; i < maxPasses; i++)
    {
        bool boundsUpdated = false;
        referencePasses++;

        for(auto& C : referenceProblem->linearConstraints)
            boundsUpdated = BoundTighteningReference::tightenConstraint(referenceProblem, C) || boundsUpdated;

        for(auto& C : referenceProblem->quadraticConstraints)
            boundsUpdated = BoundTighteningReference::tightenConstraint(referenceProblem, C) || boundsUpdated;

        if(!boundsUpdated)
            break;
    }

    if(!AreVariableBoundsEqual(problem->allVariables, referenceProblem->allVariables, problem->name))
        passed = false;

    if(result.numberOfPasses != referencePasses)
    {
        std::cout << "  FAILED: " << result.numberOfPasses << " passes, but the reference needs " << referencePasses
                  << ".\n";
        passed = false;
    }

    // The chain needs a pass for each link, and one that tightens nothing
    if(referencePasses != chainLength)
    {
        std::cout << "  FAILED: the reference needs " << referencePasses << " passes instead of " << chainLength
                  << ".\n";
        passed = false;
    }

    auto& last = problem->allVariables[chainLength - 1];

    if(last->lowerBound != 0.0 || last->upperBound != 1.0)
    {
        std::cout << "  FAILED: the end of the chain has the bounds [" << last->lowerBound << ", " << last->upperBound
                  << "] instead of [0, 1].\n";
        passed = false;
    }

    return passed;
}

// Bound tightening bounds a square term and a linear term of the same variable in a constraint together, as
// a * x^2 + b * x, both among the other terms of a constraint and when it tightens the variable with the bound of the
// other terms. The constraints have two such groups and a product of their variables. The bounds must also be at least
// as tight as when the terms are bounded separately.
bool ModelTestQuadraticGroupBoundTightening()
{
    bool passed = true;

    struct Bounds
    {
        double lower;
        double upper;
    };

    // The constraint is L <= a_x * x^2 + b_x * x + a_z * z^2 + b_z * z + x * z - y + e * exp(g) <= U
    struct Case
    {
        std::string description;
        double squareCoefficientX, linearCoefficientX, squareCoefficientZ, linearCoefficientZ, expCoefficient;
        double valueLHS, valueRHS;
        Bounds x, z, y, g;
        std::map<std::string, Bounds> expected;
        bool isInfeasible = false;
    };

    std::vector<Case> cases = {
        // x^2 - 2x is in [-1, 0] for x in [0, 2] and z^2 - 4z in [-4, 0] for z in [0, 4], and x * z in [0, 8], so
        // y >= -5, while the separate bounds of the terms give y >= -20
        { "two groups and a product bound another variable", 1.0, -2.0, 1.0, -4.0, 0.0, SHOT_DBL_MIN, 0.0, { 0.0, 2.0 },
            { 0.0, 4.0 }, { -30.0, 30.0 }, { 0.0, 0.0 }, { { "y", { -5.0, 30.0 } } } },
        // With z = y = 0, x^2 - 2x <= -0.75, i.e., (x - 1)^2 <= 0.25, so x in [0.5, 1.5]
        { "a group bounds its variable from both sides", 1.0, -2.0, 1.0, -4.0, 0.0, SHOT_DBL_MIN, -0.75,
            { -10.0, 10.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { { "x", { 0.5, 1.5 } } } },
        // x^2 - 2x >= 3 gives x <= -1 or x >= 3, and only the second interval intersects x in [0, 5]
        { "a group with values of its variable in two intervals", 1.0, -2.0, 1.0, -4.0, 0.0, 3.0, SHOT_DBL_MAX,
            { 0.0, 5.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { { "x", { 3.0, 5.0 } } } },
        // Both intervals intersect x in [-5, 5], so their hull is the bound of x
        { "a group with both intervals in the bound of its variable", 1.0, -2.0, 1.0, -4.0, 0.0, 3.0, SHOT_DBL_MAX,
            { -5.0, 5.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { { "x", { -5.0, 5.0 } } } },
        // -x^2 + 4x >= 3 gives (x - 2)^2 <= 1, so x in [1, 3]
        { "a group with a negative square coefficient", -1.0, 4.0, 1.0, -4.0, 0.0, 3.0, SHOT_DBL_MAX, { -10.0, 10.0 },
            { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { { "x", { 1.0, 3.0 } } } },
        // (x - 1)^2 <= 1e-10, so x in [1 - 1e-5, 1 + 1e-5]
        { "a group near a double root", 1.0, -2.0, 1.0, -4.0, 0.0, SHOT_DBL_MIN, -1.0 + 1e-10, { -10.0, 10.0 },
            { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { { "x", { 1.0 - 1e-5, 1.0 + 1e-5 } } } },
        // 1e-4 * x^2 + x <= 1e-3 gives x <= -c + sqrt(c^2 + 10) with c = 5000, i.e., x <= 9.9999990000002e-4, which
        // loses its precision when computed as a difference of two values close to c
        { "a group with a small square coefficient", 1e-4, 1.0, 1.0, -4.0, 0.0, SHOT_DBL_MIN, 1e-3, { -10.0, 10.0 },
            { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { { "x", { -10.0, 9.9999990000002e-4 } } } },
        // x^2 - 2x >= -1 for all x, so x^2 - 2x <= -2 cannot be fulfilled
        { "a group whose bound cannot be reached", 1.0, -2.0, 1.0, -4.0, 0.0, SHOT_DBL_MIN, -2.0, { -10.0, 10.0 },
            { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { }, true },
        // exp(g) <= y - (x^2 - 2x) with y <= 0, x in [0, 2] and z = 0, so exp(g) <= 1 and g <= 0, while the separate
        // bounds of the terms give exp(g) <= 4
        { "a group among the other terms of a nonlinear expression", 1.0, -2.0, 1.0, -4.0, 1.0, SHOT_DBL_MIN, 0.0,
            { 0.0, 2.0 }, { 0.0, 0.0 }, { -10.0, 0.0 }, { -5.0, 5.0 }, { { "g", { -5.0, 0.0 } } } },
    };

    for(auto& C : cases)
    {
        // The bounds of x, z, y and g, and the number of contradictions, with and without the groups
        std::map<bool, std::vector<Bounds>> bounds;
        std::map<bool, int> contradictions;

        for(bool useGroups : { false, true })
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            env->settings->updateSetting("Presolve.FeasibilityBased.UseQuadraticGroups", useGroups);

            auto problem = std::make_shared<Problem>(env);
            auto x = std::make_shared<Variable>("x", E_VariableType::Real, C.x.lower, C.x.upper);
            auto z = std::make_shared<Variable>("z", E_VariableType::Real, C.z.lower, C.z.upper);
            auto y = std::make_shared<Variable>("y", E_VariableType::Real, C.y.lower, C.y.upper);
            auto g = std::make_shared<Variable>("g", E_VariableType::Real, C.g.lower, C.g.upper);
            problem->add(Variables { x, z, y, g });

            auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
            objective->add(std::make_shared<LinearTerm>(1.0, y));
            problem->add(objective);

            auto constraint = std::make_shared<NonlinearConstraint>("c", C.valueLHS, C.valueRHS);
            constraint->add(std::make_shared<QuadraticTerm>(C.squareCoefficientX, x, x));
            constraint->add(std::make_shared<LinearTerm>(C.linearCoefficientX, x));
            constraint->add(std::make_shared<QuadraticTerm>(C.squareCoefficientZ, z, z));
            constraint->add(std::make_shared<LinearTerm>(C.linearCoefficientZ, z));
            constraint->add(std::make_shared<QuadraticTerm>(1.0, x, z));
            constraint->add(std::make_shared<LinearTerm>(-1.0, y));

            if(C.expCoefficient != 0.0)
            {
                constraint->add(
                    std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(C.expCoefficient),
                        std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(g))));
            }

            problem->add(constraint);
            problem->finalize();

            auto result = FeasibilityBasedBoundTightening::run(problem);

            std::cout << "\nSub-test: " << C.description << (useGroups ? "" : ", terms bounded separately") << "\n";
            std::cout << "  x: [" << x->lowerBound << ", " << x->upperBound << "], z: [" << z->lowerBound << ", "
                      << z->upperBound << "], y: [" << y->lowerBound << ", " << y->upperBound << "], g: ["
                      << g->lowerBound << ", " << g->upperBound
                      << "], contradictions: " << result.numberOfContradictions << "\n";

            for(auto& V : { x, z, y, g })
                bounds[useGroups].push_back({ V->lowerBound, V->upperBound });

            contradictions[useGroups] = result.numberOfContradictions;
        }

        if(C.isInfeasible)
        {
            if(contradictions[true] == 0)
            {
                std::cout << "  FAILED: expected a contradiction.\n";
                passed = false;
            }

            continue;
        }

        if(contradictions[true] != 0 || contradictions[false] != 0)
        {
            std::cout << "  FAILED: expected no contradiction.\n";
            passed = false;
        }

        std::vector<std::string> names { "x", "z", "y", "g" };
        constexpr double tolerance = 1e-6;

        for(size_t k = 0; k < names.size(); k++)
        {
            auto& withGroups = bounds[true][k];
            auto& separately = bounds[false][k];

            if(withGroups.lower < separately.lower - tolerance || withGroups.upper > separately.upper + tolerance)
            {
                std::cout << "  FAILED: the bound of " << names[k] << " is looser than when the terms are bounded "
                          << "separately.\n";
                passed = false;
            }

            if(auto expected = C.expected.find(names[k]); expected != C.expected.end()
                && (std::abs(withGroups.lower - expected->second.lower) > tolerance
                    || std::abs(withGroups.upper - expected->second.upper) > tolerance))
            {
                std::cout << "  FAILED: expected " << names[k] << " in [" << expected->second.lower << ", "
                          << expected->second.upper << "].\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestBoundTighteningPropagation()
{
    // The terms are bounded with the bound vectors stored in the problem, so tightening the bound of a variable must
    // also update these. Otherwise a bound tightened in one constraint is never used for the terms of the others: with
    // x - y = 0 and y - z = 0, the bound z in [0, 1] tightens y, but x kept its bound [-10, 10].

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    DisableBoundTighteningTimeLimit(env);

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 1.0);
    problem->add({ x, y, z });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    auto first = std::make_shared<LinearConstraint>("x_equals_y", 0.0, 0.0);
    first->add(std::make_shared<LinearTerm>(1.0, x));
    first->add(std::make_shared<LinearTerm>(-1.0, y));
    problem->add(first);

    auto second = std::make_shared<LinearConstraint>("y_equals_z", 0.0, 0.0);
    second->add(std::make_shared<LinearTerm>(1.0, y));
    second->add(std::make_shared<LinearTerm>(-1.0, z));
    problem->add(second);

    problem->finalize();
    FeasibilityBasedBoundTightening::run(problem);

    std::cout << "  x: [" << x->lowerBound << ", " << x->upperBound << "], y: [" << y->lowerBound << ", "
              << y->upperBound << "]\n";

    for(auto& V : { x, y })
    {
        if(V->lowerBound != 0.0 || V->upperBound != 1.0)
        {
            std::cout << "  FAILED: " << V->name << " was not tightened to [0, 1].\n";
            passed = false;
        }

        auto& bound = problem->getVariableBounds()[V->getIndex()];

        if(bound.l() != V->lowerBound || bound.u() != V->upperBound
            || problem->getVariableLowerBounds()[V->getIndex()] != V->lowerBound
            || problem->getVariableUpperBounds()[V->getIndex()] != V->upperBound)
        {
            std::cout << "  FAILED: the stored bounds of " << V->name << " were not updated.\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestProductBoundTighteningResult()
{
    // Bound tightening of a product must report a tightened child bound even if the children after it are not
    // tightened, since e.g. the bounds of the original problem are only updated when a tightening is reported.
    // x * y * z in [0, 4] with x in [1, 10] and y, z in [1, 2] tightens x to [1, 4] but neither y nor z.

    bool passed = true;

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 1.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 1.0, 2.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 1.0, 2.0);

    NonlinearExpressions children;
    children.add(std::make_shared<ExpressionVariable>(x));
    children.add(std::make_shared<ExpressionVariable>(y));
    children.add(std::make_shared<ExpressionVariable>(z));
    ExpressionProduct product(children);

    bool tightened = product.tightenBounds(Interval(0.0, 4.0));

    std::cout << "  x: [" << x->lowerBound << ", " << x->upperBound << "], reported tightened: " << tightened << "\n";

    if(x->upperBound != 4.0)
    {
        std::cout << "  FAILED: x was not tightened to [1, 4].\n";
        passed = false;
    }

    if(!tightened)
    {
        std::cout << "  FAILED: the tightening of x was not reported.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestBoundTighteningTimeLimit()
{
    // The timers of bound tightening accumulate over all its uses, e.g., over the rounds of optimality-based bound
    // tightening, so the time limit is measured from when the tightening starts. The time already spent was compared
    // with the remaining time, which stopped the tightening of the terms immediately once more time than the limit
    // had been spent before.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Presolve.FeasibilityBased.TimeLimit", 0.2);

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
    problem->add({ x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    auto constraint = std::make_shared<LinearConstraint>("sum", SHOT_DBL_MIN, 1.0);
    constraint->add(std::make_shared<LinearTerm>(1.0, x));
    constraint->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(constraint);

    problem->finalize();

    // Time spent in an earlier use of bound tightening, more than the limit but not more than twice it
    env->timing->startTimer("PresolveFBBTOriginal");
    std::this_thread::sleep_for(std::chrono::milliseconds(240));
    env->timing->stopTimer("PresolveFBBTOriginal");

    FeasibilityBasedBoundTightening::run(problem);

    std::cout << "  x: [" << x->lowerBound << ", " << x->upperBound << "], y: [" << y->lowerBound << ", "
              << y->upperBound << "]\n";

    if(x->upperBound != 1.0 || y->upperBound != 1.0)
    {
        std::cout << "  FAILED: the bounds were not tightened to x, y <= 1 after earlier bound tightening.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestConvexityAfterAddedTerm()
{
    // The convexity is calculated again when a term has been added, so the elements of the matrix of the previous
    // calculation must be cleared. Otherwise the matrix contains both the old and the new elements, and x^2 merged
    // with -1.5x^2 into the term -0.5x^2 gives the element 2 + (-1) = 1, which makes the sum look convex.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
    problem->add(Variables({ x, y }));

    // x^2 + y^2 - 0.1xy is convex, and the bilinear term makes the convexity be decided by the eigenvalues
    QuadraticTerms terms;
    terms.add(std::make_shared<QuadraticTerm>(1.0, x, x));
    terms.add(std::make_shared<QuadraticTerm>(1.0, y, y));
    terms.add(std::make_shared<QuadraticTerm>(-0.1, x, y));
    terms.takeOwnership(problem);

    if(terms.getConvexity() != E_Convexity::Convex)
    {
        std::cout << "  FAILED: x^2 + y^2 - 0.1xy should be convex.\n";
        passed = false;
    }

    // Merges into -0.5x^2 + y^2 - 0.1xy, which is nonconvex
    terms.add(std::make_shared<QuadraticTerm>(-1.5, x, x));

    std::cout << "  after adding -1.5x^2 the first term is " << terms[0]->coefficient << "x^2\n";

    if(terms[0]->coefficient != -0.5)
    {
        std::cout << "  FAILED: the terms should have been merged into -0.5x^2.\n";
        passed = false;
    }

    auto convexity = terms.getConvexity();

    std::cout << "  convexity = " << (int)convexity << " (expected " << (int)E_Convexity::Nonconvex << "), smallest "
              << "eigenvalue = " << terms.minEigenValue << "\n";

    if(convexity != E_Convexity::Nonconvex)
    {
        std::cout << "  FAILED: -0.5x^2 + y^2 - 0.1xy should be nonconvex.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestBulkTermAdding()
{
    // The bulk add of a term container merges the terms through a hash map, while add(term) searches all existing
    // terms and is quadratic in the number of terms. The C++ and Python interfaces build a container and add it at
    // once for that reason, so the terms that result must be exactly the ones the one-at-a-time adds give.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);

    std::vector<VariablePtr> variableVector;

    for(int i = 0; i < 4; i++)
        variableVector.push_back(
            std::make_shared<Variable>("x" + std::to_string(i), E_VariableType::Real, -10.0, 10.0));

    // The constructor from a vector is what the Python interface uses to turn a list into a container
    problem->add(Variables(variableVector));

    if(problem->allVariables.size() != variableVector.size())
    {
        std::cout << "  FAILED: the problem should have " << variableVector.size() << " variables, not "
                  << problem->allVariables.size() << ".\n";
        passed = false;
    }

    for(size_t i = 0; i < problem->allVariables.size(); i++)
    {
        if(problem->allVariables[i] != variableVector[i] || problem->allVariables[i]->getIndex() != (int)i)
        {
            std::cout << "  FAILED: variable " << i << " has index " << problem->allVariables[i]->getIndex() << ".\n";
            passed = false;
        }
    }

    auto x0 = variableVector[0];
    auto x1 = variableVector[1];
    auto x2 = variableVector[2];

    // The terms are created again for each path, since merging changes the coefficient of the term object itself
    auto makeLinearTerms = [&x0, &x1, &x2]()
    {
        // x0 and x1 appear twice, so both paths have something to merge
        return std::vector<LinearTermPtr> { std::make_shared<LinearTerm>(1.0, x0),
            std::make_shared<LinearTerm>(2.0, x1), std::make_shared<LinearTerm>(3.0, x2),
            std::make_shared<LinearTerm>(0.5, x0), std::make_shared<LinearTerm>(-2.0, x1) };
    };

    auto makeQuadraticTerms = [&x0, &x1, &x2]()
    {
        // x1x0 is the reversed pair of x0x1 and is merged with it, and x0^2 appears twice
        return std::vector<QuadraticTermPtr> { std::make_shared<QuadraticTerm>(1.0, x0, x0),
            std::make_shared<QuadraticTerm>(2.0, x0, x1), std::make_shared<QuadraticTerm>(3.0, x1, x0),
            std::make_shared<QuadraticTerm>(4.0, x2, x2), std::make_shared<QuadraticTerm>(1.5, x0, x0) };
    };

    auto compareLinearTerms = [&passed](const std::string& what, const LinearTerms& single, const LinearTerms& bulk)
    {
        if(single.size() != bulk.size())
        {
            std::cout << "  FAILED: " << what << " gave " << bulk.size() << " terms in bulk and " << single.size()
                      << " one at a time.\n";
            passed = false;
            return;
        }

        for(size_t i = 0; i < single.size(); i++)
        {
            if(single[i]->variable != bulk[i]->variable || single[i]->coefficient != bulk[i]->coefficient)
            {
                std::cout << "  FAILED: " << what << " term " << i << " is " << bulk[i]->coefficient << "*"
                          << bulk[i]->variable->name << " in bulk and " << single[i]->coefficient << "*"
                          << single[i]->variable->name << " one at a time.\n";
                passed = false;
            }
        }
    };

    // The linear terms of a constraint are merged by both paths
    auto singleConstraint = std::make_shared<LinearConstraint>("single", -10.0, 10.0);

    for(auto& T : makeLinearTerms())
        singleConstraint->add(T);

    auto bulkConstraint = std::make_shared<LinearConstraint>("bulk", -10.0, 10.0);
    bulkConstraint->add(LinearTerms(makeLinearTerms()));

    compareLinearTerms("the linear terms of a constraint", singleConstraint->linearTerms, bulkConstraint->linearTerms);

    std::cout << "  the linear terms of the constraint are " << bulkConstraint->linearTerms.size() << ": ";
    for(auto& T : bulkConstraint->linearTerms)
        std::cout << T->coefficient << "*" << T->variable->name << " ";
    std::cout << "\n";

    // The same in the container itself, which is what the interfaces fill before they add it
    LinearTerms singleLinear;

    for(auto& T : makeLinearTerms())
        singleLinear.add(T);

    LinearTerms bulkLinear;
    bulkLinear.add(LinearTerms(makeLinearTerms()));

    compareLinearTerms("the linear terms of a container", singleLinear, bulkLinear);

    // LinearObjectiveFunction::add(term) pushes the term back without merging it, unlike the constraint, so the bulk
    // add of an objective function gives fewer terms than its single adds. The values are the same either way, since
    // duplicates are summed wherever the terms are used, but a change to this should be a deliberate one
    auto singleObjective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

    for(auto& T : makeLinearTerms())
        singleObjective->add(T);

    auto bulkObjective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    bulkObjective->add(LinearTerms(makeLinearTerms()));

    VectorDouble point = { 1.0, 2.0, 3.0, 4.0 };

    if(singleObjective->linearTerms.size() != 5 || bulkObjective->linearTerms.size() != 3
        || singleObjective->linearTerms.calculate(point) != bulkObjective->linearTerms.calculate(point))
    {
        std::cout << "  FAILED: the objective function has " << singleObjective->linearTerms.size()
                  << " terms of value " << singleObjective->linearTerms.calculate(point) << " one at a time and "
                  << bulkObjective->linearTerms.size() << " of value " << bulkObjective->linearTerms.calculate(point)
                  << " in bulk.\n";
        passed = false;
    }

    // The bulk add of an objective function must still agree with the constraint, which merges as well
    compareLinearTerms(
        "the objective function against the constraint", singleConstraint->linearTerms, bulkObjective->linearTerms);

    // The quadratic terms are compared in the container, since QuadraticConstraint::add(term) does not merge
    QuadraticTerms singleQuadratic;

    for(auto& T : makeQuadraticTerms())
        singleQuadratic.add(T);

    QuadraticTerms bulkQuadratic;
    bulkQuadratic.add(QuadraticTerms(makeQuadraticTerms()));

    if(singleQuadratic.size() != bulkQuadratic.size())
    {
        std::cout << "  FAILED: the quadratic terms gave " << bulkQuadratic.size() << " terms in bulk and "
                  << singleQuadratic.size() << " one at a time.\n";
        passed = false;
    }
    else
    {
        for(size_t i = 0; i < singleQuadratic.size(); i++)
        {
            if(singleQuadratic[i]->firstVariable != bulkQuadratic[i]->firstVariable
                || singleQuadratic[i]->secondVariable != bulkQuadratic[i]->secondVariable
                || singleQuadratic[i]->coefficient != bulkQuadratic[i]->coefficient)
            {
                std::cout << "  FAILED: quadratic term " << i << " is " << bulkQuadratic[i]->coefficient << "*"
                          << bulkQuadratic[i]->firstVariable->name << "*" << bulkQuadratic[i]->secondVariable->name
                          << " in bulk and " << singleQuadratic[i]->coefficient << "*"
                          << singleQuadratic[i]->firstVariable->name << "*" << singleQuadratic[i]->secondVariable->name
                          << " one at a time.\n";
                passed = false;
            }
        }
    }

    std::cout << "  the quadratic terms are " << bulkQuadratic.size() << ": ";
    for(auto& T : bulkQuadratic)
        std::cout << T->coefficient << "*" << T->firstVariable->name << "*" << T->secondVariable->name << " ";
    std::cout << "\n";

    // The bulk adds take their argument by reference, so adding a container to itself must still work: it merges the
    // terms with themselves, which doubles the coefficients, as it did when the argument was taken by value
    LinearTerms selfAdded(
        std::vector<LinearTermPtr> { std::make_shared<LinearTerm>(1.0, x0), std::make_shared<LinearTerm>(2.0, x1) });
    selfAdded.add(selfAdded);

    if(selfAdded.size() != 2 || selfAdded[0]->coefficient != 2.0 || selfAdded[1]->coefficient != 4.0)
    {
        std::cout << "  FAILED: adding the linear terms to themselves gave " << selfAdded.size() << " terms, the "
                  << "first one " << selfAdded[0]->coefficient << "*" << selfAdded[0]->variable->name << ".\n";
        passed = false;
    }

    // The monomial and signomial terms are merged as well
    MonomialTerms selfAddedMonomials(
        std::vector<MonomialTermPtr> { std::make_shared<MonomialTerm>(1.0, Variables({ x0, x1 })),
            std::make_shared<MonomialTerm>(2.0, Variables({ x2 })) });
    selfAddedMonomials.add(selfAddedMonomials);

    if(selfAddedMonomials.size() != 2 || selfAddedMonomials[0]->coefficient != 2.0
        || selfAddedMonomials[1]->coefficient != 4.0)
    {
        std::cout << "  FAILED: adding the monomial terms to themselves gave " << selfAddedMonomials.size()
                  << " terms.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestPowerBounds()
{
    // The interval power function takes the logarithm of its argument and throws for an interval that starts at
    // zero. Propagating a bound on an even power, e.g. x^4 <= 16, back onto x therefore ended SHOT with an uncaught
    // exception (nvs06), as did the bounds of a power with a nonconstant exponent and a base that can be zero
    // (lukvle10). An even power also discards the sign of the base, as a square does.

    bool passed = true;

    struct Case
    {
        std::string description;
        double variableLowerBound;
        double variableUpperBound;
        double expectedLowerBound;
        double expectedUpperBound;
    };

    std::vector<Case> cases = {
        { "x^4 + y^4 <= 16, x and y free", -1e50, 1e50, -2.0, 2.0 },
        { "x^4 + y^4 <= 16, x and y in [-1,10]", -1.0, 10.0, -1.0, 2.0 },
        { "x^4 + y^4 <= 16, x and y in [0,10] (non-negative domain)", 0.0, 10.0, 0.0, 2.0 },
        { "x^4 + y^4 <= 16, x and y in [-10,-1] (negative domain)", -10.0, -1.0, -2.0, -1.0 },
    };

    for(auto& C : cases)
    {
        auto solver = createTestSolver();
        auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

        auto x = std::make_shared<SHOT::Variable>(
            "x", SHOT::E_VariableType::Real, C.variableLowerBound, C.variableUpperBound);
        auto y = std::make_shared<SHOT::Variable>(
            "y", SHOT::E_VariableType::Real, C.variableLowerBound, C.variableUpperBound);
        problem->add(SHOT::Variables { x, y });
        problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

        // The powers are kept as expressions and tightened directly, since they are otherwise extracted as monomial
        // terms when the problem is finalized
        SHOT::ExpressionPower powerX(
            std::make_shared<SHOT::ExpressionVariable>(x), std::make_shared<SHOT::ExpressionConstant>(4.0));
        SHOT::ExpressionPower powerY(
            std::make_shared<SHOT::ExpressionVariable>(y), std::make_shared<SHOT::ExpressionConstant>(4.0));

        try
        {
            powerX.tightenBounds(SHOT::Interval(SHOT_DBL_MIN, 16.0));
            powerY.tightenBounds(SHOT::Interval(0.0, 16.0));
        }
        catch(...)
        {
            std::cout << "  FAILED: " << C.description << " threw an exception.\n";
            passed = false;
            continue;
        }

        std::cout << "  " << C.description << ": x in [" << x->lowerBound << ", " << x->upperBound << "], y in ["
                  << y->lowerBound << ", " << y->upperBound << "] (expected [" << C.expectedLowerBound << ", "
                  << C.expectedUpperBound << "])\n";

        for(auto& V : { x, y })
        {
            if(std::abs(V->lowerBound - C.expectedLowerBound) > 1e-9
                || std::abs(V->upperBound - C.expectedUpperBound) > 1e-9)
            {
                std::cout << "  FAILED: " << V->name << " was not tightened as expected.\n";
                passed = false;
            }
        }
    }

    // An impossible bound must not change the variable or throw
    {
        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 10.0);
        SHOT::ExpressionPower even(
            std::make_shared<SHOT::ExpressionVariable>(x), std::make_shared<SHOT::ExpressionConstant>(4.0));
        SHOT::ExpressionPower root(
            std::make_shared<SHOT::ExpressionVariable>(x), std::make_shared<SHOT::ExpressionConstant>(0.5));

        try
        {
            if(even.tightenBounds(SHOT::Interval(-4.0, -1.0)) || root.tightenBounds(SHOT::Interval(-1.0, -0.5)))
            {
                std::cout << "  FAILED: an impossible bound tightened x to [" << x->lowerBound << ", " << x->upperBound
                          << "].\n";
                passed = false;
            }

            root.tightenBounds(SHOT::Interval(0.0, 2.0));
        }
        catch(...)
        {
            std::cout << "  FAILED: an impossible bound on a power threw an exception.\n";
            passed = false;
        }

        std::cout << "  x^0.5 <= 2, x in [0,10]: x in [" << x->lowerBound << ", " << x->upperBound
                  << "] (expected upper bound 4)\n";

        if(std::abs(x->upperBound - 4.0) > 1e-9 || x->lowerBound > 1e-9)
        {
            std::cout << "  FAILED: x^0.5 <= 2 did not give x <= 4.\n";
            passed = false;
        }
    }

    // A negative integer power is positive only for a positive base: an odd one preserves the sign of the base and an
    // even one discards it. The bound was previously made positive without regard to the domain of the base.
    {
        struct NegativePowerCase
        {
            std::string description;
            double power;
            double variableLowerBound;
            double variableUpperBound;
            double valueLowerBound;
            double valueUpperBound;
            double expectedLowerBound;
            double expectedUpperBound;
        };

        std::vector<NegativePowerCase> negativePowerCases = {
            { "x^-1 in [0.25,0.5], x in [1,10]", -1.0, 1.0, 10.0, 0.25, 0.5, 2.0, 4.0 },
            { "x^-1 in [-0.5,-0.25], x in [-10,-1]", -1.0, -10.0, -1.0, -0.5, -0.25, -4.0, -2.0 },
            { "x^-1 in [0.25,0.5], x in [-10,10] (a positive power needs a positive base)", -1.0, -10.0, 10.0, 0.25,
                0.5, 2.0, 4.0 },
            { "x^-3 in [-1/8,-1/64], x in [-10,-1]", -3.0, -10.0, -1.0, -0.125, -0.015625, -4.0, -2.0 },
            { "x^-3 in [1/64,1/8], x in [1,10]", -3.0, 1.0, 10.0, 0.015625, 0.125, 2.0, 4.0 },
            { "x^-2 in [1/16,1/4], x in [1,10]", -2.0, 1.0, 10.0, 0.0625, 0.25, 2.0, 4.0 },
            { "x^-2 in [1/16,1/4], x in [-10,-1]", -2.0, -10.0, -1.0, 0.0625, 0.25, -4.0, -2.0 },
            { "x^-2 in [1/16,1/4], x in [-10,10]", -2.0, -10.0, 10.0, 0.0625, 0.25, -4.0, 4.0 },
        };

        for(auto& C : negativePowerCases)
        {
            auto x = std::make_shared<SHOT::Variable>(
                "x", SHOT::E_VariableType::Real, C.variableLowerBound, C.variableUpperBound);
            SHOT::ExpressionPower power(
                std::make_shared<SHOT::ExpressionVariable>(x), std::make_shared<SHOT::ExpressionConstant>(C.power));

            try
            {
                power.tightenBounds(SHOT::Interval(C.valueLowerBound, C.valueUpperBound));
            }
            catch(...)
            {
                std::cout << "  FAILED: " << C.description << " threw an exception.\n";
                passed = false;
                continue;
            }

            std::cout << "  " << C.description << ": x in [" << x->lowerBound << ", " << x->upperBound
                      << "] (expected [" << C.expectedLowerBound << ", " << C.expectedUpperBound << "])\n";

            if(std::abs(x->lowerBound - C.expectedLowerBound) > 1e-9
                || std::abs(x->upperBound - C.expectedUpperBound) > 1e-9)
            {
                std::cout << "  FAILED: " << C.description << " was not tightened as expected.\n";
                passed = false;
            }
        }
    }

    // A positive constant to a variable power, c^y = exp(log(c)*y), gives bounds of the exponent: 2^x and 0.5^y in
    // [0.25, 8] with x and y in [-10, 10] give x in [-2, 3] and y in [-3, 2], since 0.5^y is decreasing, and then
    // 3^(x - y) <= 1 gives x - y <= 0, so x <= 2 and y >= -2
    {
        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -10.0, 10.0);

        auto power = [](double base, SHOT::NonlinearExpressionPtr exponent)
        {
            return (
                std::make_shared<SHOT::ExpressionPower>(std::make_shared<SHOT::ExpressionConstant>(base), exponent));
        };

        auto variableX = std::make_shared<SHOT::ExpressionVariable>(x);
        auto variableY = std::make_shared<SHOT::ExpressionVariable>(y);

        try
        {
            power(2.0, variableX)->tightenBounds(SHOT::Interval(0.25, 8.0));
            power(0.5, variableY)->tightenBounds(SHOT::Interval(0.25, 8.0));
            power(3.0,
                std::make_shared<SHOT::ExpressionSum>(variableX, std::make_shared<SHOT::ExpressionNegate>(variableY)))
                ->tightenBounds(SHOT::Interval(SHOT_DBL_MIN, 1.0));
        }
        catch(...)
        {
            std::cout << "  FAILED: a constant to a variable power threw an exception.\n";
            passed = false;
        }

        std::cout << "  2^x and 0.5^y in [0.25,8], 3^(x-y) <= 1: x in [" << x->lowerBound << ", " << x->upperBound
                  << "], y in [" << y->lowerBound << ", " << y->upperBound << "] (expected [-2, 2] and [-2, 2])\n";

        if(std::abs(x->lowerBound + 2.0) > 1e-9 || std::abs(x->upperBound - 2.0) > 1e-9
            || std::abs(y->lowerBound + 2.0) > 1e-9 || std::abs(y->upperBound - 2.0) > 1e-9)
        {
            std::cout << "  FAILED: the powers with constant bases were not tightened as expected.\n";
            passed = false;
        }

        // A missing upper bound of the power stays missing for the exponent, and a base of 1, a nonpositive base or a
        // nonpositive upper bound gives nothing
        auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -10.0, 10.0);
        auto variableZ = std::make_shared<SHOT::ExpressionVariable>(z);

        bool isChanged = false;

        try
        {
            isChanged = power(1.0, variableZ)->tightenBounds(SHOT::Interval(2.0, 3.0))
                || power(-2.0, variableZ)->tightenBounds(SHOT::Interval(2.0, 3.0))
                || power(2.0, variableZ)->tightenBounds(SHOT::Interval(-3.0, -1.0));

            power(2.0, variableZ)->tightenBounds(SHOT::Interval(1.0, SHOT_DBL_MAX));
            power(0.5, variableZ)->tightenBounds(SHOT::Interval(SHOT_DBL_MIN, 4.0));
        }
        catch(...)
        {
            std::cout << "  FAILED: a constant to a variable power threw an exception.\n";
            passed = false;
        }

        std::cout << "  2^z >= 1 and 0.5^z <= 4: z in [" << z->lowerBound << ", " << z->upperBound
                  << "] (expected [0, 10])\n";

        if(isChanged || std::abs(z->lowerBound) > 1e-9 || z->upperBound != 10.0)
        {
            std::cout << "  FAILED: expected only the lower bound 0 of z.\n";
            passed = false;
        }
    }

    // (x^2)^(1+y^2) + (y^2)^(1+x^2) with x and y in [0,2]: each base can be zero, and each power is in [0, 4^5]
    {
        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 2.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 2.0);

        auto power = [](SHOT::VariablePtr base, SHOT::VariablePtr exponent)
        {
            return (std::make_shared<SHOT::ExpressionPower>(
                std::make_shared<SHOT::ExpressionSquare>(std::make_shared<SHOT::ExpressionVariable>(base)),
                std::make_shared<SHOT::ExpressionSum>(std::make_shared<SHOT::ExpressionConstant>(1.0),
                    std::make_shared<SHOT::ExpressionSquare>(std::make_shared<SHOT::ExpressionVariable>(exponent)))));
        };

        auto sum = std::make_shared<SHOT::ExpressionSum>(power(x, y), power(y, x));

        try
        {
            auto bounds = sum->getBounds();

            std::cout << "  (x^2)^(1+y^2) + (y^2)^(1+x^2), x and y in [0,2]: [" << bounds.l() << ", " << bounds.u()
                      << "] (expected [0, 2048])\n";

            if(bounds.l() < 0.0 || bounds.l() > 1e-9 || std::abs(bounds.u() - 2048.0) > 1e-6)
            {
                std::cout << "  FAILED: the bounds of the powers with nonconstant exponents are wrong.\n";
                passed = false;
            }

            sum->tightenBounds(SHOT::Interval(SHOT_DBL_MIN, 100.0));
        }
        catch(...)
        {
            std::cout << "  FAILED: the bounds of a power with a nonconstant exponent threw an exception.\n";
            passed = false;
        }
    }

    // (x - y)^2 + (y - z)^2 <= 4 are squares of sums without a constant, which are not univariate quadratic
    // expressions. Converting them created a quadratic term without a variable (mhw4d, ex8_1_7, mathopt2).
    {
        auto solver = createTestSolver();
        auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -10.0, 10.0);
        auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -10.0, 10.0);
        problem->add(SHOT::Variables { x, y, z });
        problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

        auto difference = [](SHOT::VariablePtr first, SHOT::VariablePtr second)
        {
            return (std::make_shared<SHOT::ExpressionSquare>(
                std::make_shared<SHOT::ExpressionSum>(std::make_shared<SHOT::ExpressionVariable>(first),
                    std::make_shared<SHOT::ExpressionNegate>(std::make_shared<SHOT::ExpressionVariable>(second)))));
        };

        auto constraint = std::make_shared<SHOT::NonlinearConstraint>("differences", SHOT_DBL_MIN, 4.0);
        constraint->add(std::make_shared<SHOT::ExpressionSum>(difference(x, y), difference(y, z)));
        problem->add(constraint);
        problem->finalize();

        double value = constraint->calculateFunctionValue(SHOT::VectorDouble { 3.0, 1.0, -2.0 });

        std::cout << "  (x - y)^2 + (y - z)^2 in (3, 1, -2): " << value << " (expected 13)\n";

        if(std::abs(value - 13.0) > 1e-9)
        {
            std::cout << "  FAILED: the squares of differences have the wrong value after simplification.\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestErrorFunctionAndSignPower()
{
    // errorf(x) is the integral of the standard normal distribution, 0.5 * (1 + erf(x / sqrt(2))), and signpower(x, c)
    // is sign(x) * |x|^c, both as in GAMS. Their values, gradients and Hessians in a problem are compared to the
    // analytical ones, also where the argument of the signed power is negative or zero, and their bounds, bound
    // tightening and convexity are checked.

    bool passed = true;

    const double pi = 3.14159265358979323846;
    const double c = 1.852;

    auto density = [pi](double t) { return (std::exp(-0.5 * t * t) / std::sqrt(2.0 * pi)); };
    auto distribution = [](double t) { return (0.5 * std::erfc(-t / std::sqrt(2.0))); };
    auto signPower = [](double t, double power) { return (t >= 0 ? std::pow(t, power) : -std::pow(-t, power)); };
    auto sign = [](double t) { return (t > 0 ? 1.0 : (t < 0 ? -1.0 : 0.0)); };

    auto solver = createTestSolver();
    auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

    auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -5.0, 5.0);
    auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -5.0, 5.0);
    problem->add(SHOT::Variables { x, y });
    problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

    auto variable = [](SHOT::VariablePtr V) { return (std::make_shared<SHOT::ExpressionVariable>(V)); };
    auto constant = [](double value) { return (std::make_shared<SHOT::ExpressionConstant>(value)); };

    // errorf(x) + errorf(2y - 1)
    auto errorConstraint = std::make_shared<SHOT::NonlinearConstraint>("errorf", SHOT_DBL_MIN, 10.0);
    errorConstraint->add(
        std::make_shared<SHOT::ExpressionSum>(std::make_shared<SHOT::ExpressionErrorFunction>(variable(x)),
            std::make_shared<SHOT::ExpressionErrorFunction>(std::make_shared<SHOT::ExpressionSum>(
                std::make_shared<SHOT::ExpressionProduct>(constant(2.0), variable(y)), constant(-1.0)))));
    problem->add(errorConstraint);

    // signpower(x, c) + signpower(x - y, c)
    auto signPowerConstraint = std::make_shared<SHOT::NonlinearConstraint>("signpower", SHOT_DBL_MIN, 100.0);
    signPowerConstraint->add(std::make_shared<SHOT::ExpressionSum>(
        std::make_shared<SHOT::ExpressionSignPower>(variable(x), c),
        std::make_shared<SHOT::ExpressionSignPower>(
            std::make_shared<SHOT::ExpressionSum>(variable(x), std::make_shared<SHOT::ExpressionNegate>(variable(y))),
            c)));
    problem->add(signPowerConstraint);

    problem->finalize();

    auto element = [](SHOT::SparseVariableMatrix& matrix, SHOT::VariablePtr first, SHOT::VariablePtr second)
    {
        double value = 0.0;

        if(auto it = matrix.find(std::make_pair(first, second)); it != matrix.end())
            value += it->second;
        else if(auto it2 = matrix.find(std::make_pair(second, first)); it2 != matrix.end())
            value += it2->second;

        return (value);
    };

    auto check = [&passed](const std::string& description, double value, double expected)
    {
        if(!(std::abs(value - expected) <= 1e-9 * std::max(1.0, std::abs(expected))))
        {
            std::cout << "  FAILED: " << description << " is " << value << ", expected " << expected << ".\n";
            passed = false;
        }
    };

    std::vector<SHOT::VectorDouble> points = { { 1.5, -0.7 }, { -2.0, 0.3 }, { -0.4, 1.9 }, { 0.0, 0.0 } };

    for(auto& P : points)
    {
        double px = P[0];
        double py = P[1];
        double argument = 2.0 * py - 1.0;
        double difference = px - py;
        std::string point = fmt::format(" in ({}, {})", px, py);

        check("errorf value" + point, errorConstraint->calculateFunctionValue(P),
            distribution(px) + distribution(argument));

        auto gradient = errorConstraint->calculateGradient(P, false);
        check("errorf gradient x" + point, gradient[x], density(px));
        check("errorf gradient y" + point, gradient[y], 2.0 * density(argument));

        auto hessian = errorConstraint->calculateHessian(P, false);
        check("errorf Hessian xx" + point, element(hessian, x, x), -px * density(px));
        check("errorf Hessian yy" + point, element(hessian, y, y), -4.0 * argument * density(argument));
        check("errorf Hessian xy" + point, element(hessian, x, y), 0.0);

        check("signpower value" + point, signPowerConstraint->calculateFunctionValue(P),
            signPower(px, c) + signPower(difference, c));

        double derivativeX = (px == 0.0) ? 0.0 : c * std::pow(std::abs(px), c - 1.0);
        double derivativeDifference = (difference == 0.0) ? 0.0 : c * std::pow(std::abs(difference), c - 1.0);

        gradient = signPowerConstraint->calculateGradient(P, false);
        check("signpower gradient x" + point, gradient[x], derivativeX + derivativeDifference);
        check("signpower gradient y" + point, gradient[y], -derivativeDifference);

        // The second derivative is not finite in zero for an exponent below two
        if(px != 0.0 && difference != 0.0)
        {
            double secondX = c * (c - 1.0) * sign(px) * std::pow(std::abs(px), c - 2.0);
            double secondDifference = c * (c - 1.0) * sign(difference) * std::pow(std::abs(difference), c - 2.0);

            hessian = signPowerConstraint->calculateHessian(P, false);
            check("signpower Hessian xx" + point, element(hessian, x, x), secondX + secondDifference);
            check("signpower Hessian xy" + point, element(hessian, x, y), -secondDifference);
            check("signpower Hessian yy" + point, element(hessian, y, y), secondDifference);
        }
    }

    std::cout << "  Values, gradients and Hessians compared in " << points.size() << " points.\n";

    // Bounds, bound tightening and convexity
    auto makeVariable = [](double lowerBound, double upperBound)
    { return (std::make_shared<SHOT::Variable>("v", SHOT::E_VariableType::Real, lowerBound, upperBound)); };

    {
        auto v = makeVariable(-1.0, 1.0);
        SHOT::ExpressionErrorFunction expression(variable(v));
        auto bounds = expression.getBounds();

        std::cout << "  errorf(x), x in [-1,1]: [" << bounds.l() << ", " << bounds.u() << "]\n";
        check("errorf lower bound", bounds.l(), distribution(-1.0));
        check("errorf upper bound", bounds.u(), distribution(1.0));

        if(expression.getConvexity() != SHOT::E_Convexity::Unknown
            || SHOT::ExpressionErrorFunction(variable(makeVariable(-5.0, 0.0))).getConvexity()
                != SHOT::E_Convexity::Convex
            || SHOT::ExpressionErrorFunction(variable(makeVariable(0.0, 5.0))).getConvexity()
                != SHOT::E_Convexity::Concave)
        {
            std::cout << "  FAILED: the convexity of errorf is wrong.\n";
            passed = false;
        }

        if(expression.getMonotonicity() != SHOT::E_Monotonicity::Nondecreasing)
        {
            std::cout << "  FAILED: errorf(x) is not regarded as nondecreasing.\n";
            passed = false;
        }
    }

    {
        auto v = makeVariable(-5.0, 5.0);
        SHOT::ExpressionErrorFunction expression(variable(v));
        if(!expression.tightenBounds(SHOT::Interval(distribution(-1.0), distribution(2.0))))
        {
            std::cout << "  FAILED: errorf(x) did not tighten both argument bounds.\n";
            passed = false;
        }
        check("errorf tightened lower bound", v->lowerBound, -1.0);
        check("errorf tightened upper bound", v->upperBound, 2.0);

        auto lowerOnly = makeVariable(-5.0, 5.0);
        SHOT::ExpressionErrorFunction lowerExpression(variable(lowerOnly));
        lowerExpression.tightenBounds(SHOT::Interval(distribution(-2.0), 2.0));
        check("errorf lower-only bound", lowerOnly->lowerBound, -2.0);
        check("errorf unrestricted upper bound", lowerOnly->upperBound, 5.0);

        auto upperOnly = makeVariable(-5.0, 5.0);
        SHOT::ExpressionErrorFunction upperExpression(variable(upperOnly));
        upperExpression.tightenBounds(SHOT::Interval(-1.0, distribution(1.0)));
        check("errorf unrestricted lower bound", upperOnly->lowerBound, -5.0);
        check("errorf upper-only bound", upperOnly->upperBound, 1.0);

        auto unrestricted = makeVariable(-5.0, 5.0);
        SHOT::ExpressionErrorFunction unrestrictedExpression(variable(unrestricted));
        if(unrestrictedExpression.tightenBounds(SHOT::Interval(0.0, 1.0)))
        {
            std::cout << "  FAILED: the full errorf range tightened the argument.\n";
            passed = false;
        }
    }

    {
        for(auto [lower, upper, expected] :
            { std::tuple<double, double, SHOT::E_Convexity> { -3.0, -1.0, SHOT::E_Convexity::Convex },
                { 1.0, 3.0, SHOT::E_Convexity::Concave }, { -1.0, 1.0, SHOT::E_Convexity::Unknown } })
        {
            SHOT::ExpressionArcTan expression(variable(makeVariable(lower, upper)));
            if(expression.getConvexity() != expected)
            {
                std::cout << "  FAILED: arctan of a linear argument has wrong convexity on [" << lower << "," << upper
                          << "].\n";
                passed = false;
            }
        }
    }

    {
        auto v = makeVariable(-2.0, 3.0);
        SHOT::ExpressionSignPower expression(variable(v), 2.0);
        auto bounds = expression.getBounds();

        std::cout << "  signpower(x,2), x in [-2,3]: [" << bounds.l() << ", " << bounds.u() << "]\n";
        check("signpower lower bound", bounds.l(), -4.0);
        check("signpower upper bound", bounds.u(), 9.0);

        expression.tightenBounds(SHOT::Interval(-1.0, 4.0));

        std::cout << "  signpower(x,2) in [-1,4]: x in [" << v->lowerBound << ", " << v->upperBound << "]\n";
        check("signpower tightened lower bound", v->lowerBound, -1.0);
        check("signpower tightened upper bound", v->upperBound, 2.0);

        struct ConvexityCase
        {
            double lowerBound;
            double upperBound;
            double exponent;
            SHOT::E_Convexity expected;
        };

        std::vector<ConvexityCase> convexityCases = {
            { 0.0, 3.0, 1.852, SHOT::E_Convexity::Convex },
            { -3.0, 0.0, 1.852, SHOT::E_Convexity::Concave },
            { -3.0, 3.0, 1.852, SHOT::E_Convexity::Unknown },
            { 0.0, 3.0, 0.5, SHOT::E_Convexity::Concave },
            { -3.0, 0.0, 0.5, SHOT::E_Convexity::Convex },
        };

        for(auto& C : convexityCases)
        {
            if(SHOT::ExpressionSignPower(variable(makeVariable(C.lowerBound, C.upperBound)), C.exponent).getConvexity()
                != C.expected)
            {
                std::cout << "  FAILED: the convexity of signpower(x," << C.exponent << ") for x in [" << C.lowerBound
                          << ", " << C.upperBound << "] is wrong.\n";
                passed = false;
            }
        }
    }

    // The same functions read from an OSiL file, where the error function is erf and not the distribution function,
    // and a product with a single factor
    {
        auto fileSolver = createTestSolver();
        fileSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

        if(!fileSolver->setProblem("data/errorf_signpower.osil"))
        {
            std::cout << "  FAILED: could not read data/errorf_signpower.osil.\n";
            return (false);
        }

        auto fileProblem = fileSolver->getOriginalProblem();

        for(auto& P : points)
        {
            double px = P[0];
            double py = P[1];
            std::string point = fmt::format(" in ({}, {})", px, py);

            // erf(x / sqrt(2)) + erf(y)
            check("OSiL erf value" + point, fileProblem->numericConstraints[0]->calculateFunctionValue(P),
                std::erf(px / std::sqrt(2.0)) + std::erf(py));

            // signpower(x, c) + signpower(x - y, c) + y
            check("OSiL signpower value" + point, fileProblem->numericConstraints[1]->calculateFunctionValue(P),
                signPower(px, c) + signPower(px - py, c) + py);
        }

        std::cout << "  Values of the functions in data/errorf_signpower.osil compared in " << points.size()
                  << " points.\n";
    }

    return passed;
}

bool ModelTestDivideBoundTighteningSigns()
{
    // A quotient of a nonpositive numerator and a negative denominator is nonnegative. Bound tightening regarded it as
    // negative and replaced the bound [0, 3e9] of the log mean temperature difference (x - 60)/log(x/60) by an empty
    // interval, which fixed x in [10, 60] to 60 (heatexch_gen2). The bounds must contain every feasible point.

    bool passed = true;

    struct Case
    {
        std::string description;
        double numeratorLowerBound;
        double numeratorUpperBound;
        double denominatorLowerBound;
        double denominatorUpperBound;
        double quotientLowerBound;
        double quotientUpperBound;
        std::vector<std::pair<double, double>> feasiblePoints; // (numerator, denominator)
    };

    std::vector<Case> cases = {
        { "y/z, y in [-50,0], z in [-2,-0.5], y/z in [0,10]", -50.0, 0.0, -2.0, -0.5, 0.0, 10.0,
            { { 0.0, -1.0 }, { -20.0, -2.0 }, { -5.0, -0.5 } } },
        { "y/z, y in [0,50], z in [0.5,2], y/z in [0,10]", 0.0, 50.0, 0.5, 2.0, 0.0, 10.0,
            { { 0.0, 1.0 }, { 20.0, 2.0 }, { 5.0, 0.5 } } },
        { "y/z, y in [-50,0], z in [0.5,2], y/z in [-10,0]", -50.0, 0.0, 0.5, 2.0, -10.0, 0.0,
            { { 0.0, 1.0 }, { -20.0, 2.0 }, { -5.0, 0.5 } } },
        { "y/z, y in [0,50], z in [-2,-0.5], y/z in [-10,0]", 0.0, 50.0, -2.0, -0.5, -10.0, 0.0,
            { { 0.0, -1.0 }, { 20.0, -2.0 }, { 5.0, -0.5 } } },
    };

    for(auto& C : cases)
    {
        auto y = std::make_shared<SHOT::Variable>(
            "y", SHOT::E_VariableType::Real, C.numeratorLowerBound, C.numeratorUpperBound);
        auto z = std::make_shared<SHOT::Variable>(
            "z", SHOT::E_VariableType::Real, C.denominatorLowerBound, C.denominatorUpperBound);

        SHOT::ExpressionDivide quotient(
            std::make_shared<SHOT::ExpressionVariable>(y), std::make_shared<SHOT::ExpressionVariable>(z));

        try
        {
            quotient.tightenBounds(SHOT::Interval(C.quotientLowerBound, C.quotientUpperBound));
        }
        catch(...)
        {
            std::cout << "  FAILED: " << C.description << " threw an exception.\n";
            passed = false;
            continue;
        }

        std::cout << "  " << C.description << ": y in [" << y->lowerBound << ", " << y->upperBound << "], z in ["
                  << z->lowerBound << ", " << z->upperBound << "]\n";

        for(auto& [numerator, denominator] : C.feasiblePoints)
        {
            if(numerator < y->lowerBound - 1e-9 || numerator > y->upperBound + 1e-9
                || denominator < z->lowerBound - 1e-9 || denominator > z->upperBound + 1e-9)
            {
                std::cout << "  FAILED: the feasible point (" << numerator << ", " << denominator << ") was cut off.\n";
                passed = false;
            }
        }
    }

    // The log mean temperature difference of heatexch_gen2: x = 30 and x close to 60 are feasible
    {
        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 10.0, 60.0);

        auto numerator = std::make_shared<SHOT::ExpressionSum>(
            std::make_shared<SHOT::ExpressionConstant>(-60.0), std::make_shared<SHOT::ExpressionVariable>(x));
        auto denominator = std::make_shared<SHOT::ExpressionLog>(
            std::make_shared<SHOT::ExpressionProduct>(std::make_shared<SHOT::ExpressionConstant>(0.0166666663888889),
                std::make_shared<SHOT::ExpressionVariable>(x)));

        SHOT::ExpressionDivide quotient(numerator, denominator);

        try
        {
            quotient.tightenBounds(SHOT::Interval(0.0, 3000000106.475167));
        }
        catch(...)
        {
            std::cout << "  FAILED: the log mean temperature difference threw an exception.\n";
            passed = false;
        }

        std::cout << "  (x - 60)/log(x/60) in [0, 3e9], x in [10,60]: x in [" << x->lowerBound << ", " << x->upperBound
                  << "] (expected [10, 60])\n";

        if(x->lowerBound > 10.0 + 1e-9 || x->upperBound < 59.99)
        {
            std::cout << "  FAILED: the bound tightening cut off feasible values of x.\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestGradientOfConstantExpression()
{
    // A nonlinear expression whose taped function depends on no variable, e.g., z/(0.01 + x) with z fixed to zero,
    // which is taped as a constant. Its gradient pattern contains x, which is not in the subgraph of the row, and
    // CppAD's subgraph_jac_rev with a given pattern then read past the end of an empty vector (heatexch_gen2).

    bool passed = true;

    auto solver = createTestSolver();
    auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

    auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 10.0);
    auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 10.0);
    auto w = std::make_shared<SHOT::Variable>("w", SHOT::E_VariableType::Real, 0.0, 10.0);
    problem->add(SHOT::Variables { x, y, w });
    problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

    // 0/(0.01 + x) <= 1, given directly as a quotient with a constant numerator
    auto constantConstraint = std::make_shared<SHOT::NonlinearConstraint>("constant", SHOT_DBL_MIN, 1.0);
    constantConstraint->add(std::make_shared<SHOT::ExpressionDivide>(std::make_shared<SHOT::ExpressionConstant>(0.0),
        std::make_shared<SHOT::ExpressionSum>(
            std::make_shared<SHOT::ExpressionConstant>(0.01), std::make_shared<SHOT::ExpressionVariable>(x))));
    problem->add(constantConstraint);

    // y/(0.01 + w) <= 1, which depends on its variables
    auto usualConstraint = std::make_shared<SHOT::NonlinearConstraint>("usual", SHOT_DBL_MIN, 1.0);
    usualConstraint->add(std::make_shared<SHOT::ExpressionDivide>(std::make_shared<SHOT::ExpressionVariable>(y),
        std::make_shared<SHOT::ExpressionSum>(
            std::make_shared<SHOT::ExpressionConstant>(0.01), std::make_shared<SHOT::ExpressionVariable>(w))));
    problem->add(usualConstraint);

    problem->finalize();

    SHOT::VectorDouble point { 2.0, 3.0, 4.0 };

    for(auto& C : problem->numericConstraints)
    {
        auto gradient = C->calculateGradient(point, true);

        std::cout << "  Gradient of " << C->name << ":";
        for(auto& G : gradient)
            std::cout << " " << G.first->name << "=" << G.second;
        std::cout << "\n";

        if(C->name == "constant" && !gradient.empty())
        {
            std::cout << "  FAILED: the gradient of a constant expression is not zero.\n";
            passed = false;
        }

        if(C->name == "usual")
        {
            double expectedY = 1.0 / 4.01;
            double expectedW = -3.0 / (4.01 * 4.01);

            if(std::abs(gradient[y] - expectedY) > 1e-9 || std::abs(gradient[w] - expectedW) > 1e-9)
            {
                std::cout << "  FAILED: the gradient of y/(0.01 + w) is wrong.\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestBoundTighteningSoundness()
{
    // Bound tightening must not cut off a point that satisfies the bound it propagates. For random bounds of the
    // variables, a random point within them and a bound containing the value of the expression in the point, the point
    // must still be within the tightened bounds. This is checked for every expression type that tightens bounds, and
    // for whole problems through Problem::finalize() and FeasibilityBasedBoundTightening::run(), which also covers the
    // linear, quadratic, monomial and signomial terms. A failing case is printed with its seed so that it can be
    // reproduced.

    bool passed = true;
    int numberOfFailures = 0;
    int numberOfChecks = 0;
    const int maxPrintedFailures = 40;

    std::mt19937 generator(20261007);
    std::uniform_real_distribution<double> unit(0.0, 1.0);

    // Bounds with different signs, zero as an end point and degenerate cases
    auto randomBounds = [&]() -> std::pair<double, double>
    {
        static const std::vector<std::pair<double, double>> shapes = { { -10, 10 }, { 0, 10 }, { -10, 0 }, { 1, 10 },
            { -10, -1 }, { 0.1, 2 }, { -2, -0.1 }, { 0, 1 }, { -1, 0 }, { -0.5, 3 }, { 5, 100 }, { -100, -5 } };
        auto shape = shapes[(size_t)(unit(generator) * shapes.size()) % shapes.size()];
        double lower = shape.first + unit(generator) * (shape.second - shape.first) * 0.3;
        double upper = shape.second - unit(generator) * (shape.second - shape.first) * 0.3;

        // Keep zero end points exact in some cases
        if(shape.first == 0.0 && unit(generator) < 0.5)
            lower = 0.0;
        if(shape.second == 0.0 && unit(generator) < 0.5)
            upper = 0.0;

        return { lower, upper };
    };

    auto randomPoint = [&](double lower, double upper)
    {
        double r = unit(generator);
        if(r < 0.1)
            return lower;
        if(r < 0.2)
            return upper;
        if(lower < 0.0 && upper > 0.0 && r < 0.25)
            return 0.0;
        return lower + unit(generator) * (upper - lower);
    };

    // A bound that contains the value, sometimes with an infinite or exact end point
    auto randomTarget = [&](double value)
    {
        double scale = 1.0 + std::abs(value);
        double r1 = unit(generator);
        double r2 = unit(generator);
        double lower = (r1 < 0.15) ? -1e50 : ((r1 < 0.3) ? value : value - r1 * scale);
        double upper = (r2 < 0.15) ? 1e50 : ((r2 < 0.3) ? value : value + r2 * scale);
        return SHOT::Interval(lower, upper);
    };

    auto isInside = [](double value, SHOT::VariablePtr V)
    {
        double tolerance = 1e-6 * (1.0 + std::abs(value));
        return (value >= V->lowerBound - tolerance && value <= V->upperBound + tolerance);
    };

    using Builder = std::function<SHOT::NonlinearExpressionPtr(SHOT::VariablePtr, SHOT::VariablePtr)>;

    auto var = [](SHOT::VariablePtr V) { return (std::make_shared<SHOT::ExpressionVariable>(V)); };
    auto constant = [](double c) { return (std::make_shared<SHOT::ExpressionConstant>(c)); };

    std::vector<std::pair<std::string, Builder>> expressions = {
        { "-x", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionNegate>(var(x)); } },
        { "1/x", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionInvert>(var(x)); } },
        { "sqrt(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSquareRoot>(var(x)); } },
        { "log(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionLog>(var(x)); } },
        { "exp(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionExp>(var(x)); } },
        { "sqr(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSquare>(var(x)); } },
        { "errorf(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionErrorFunction>(var(x)); } },
        { "sin(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSin>(var(x)); } },
        { "cos(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionCos>(var(x)); } },
        { "tan(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionTan>(var(x)); } },
        { "arctan(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionArcTan>(var(x)); } },
        { "1/cos(x)", [&](auto x, auto)
            { return std::make_shared<SHOT::ExpressionInvert>(std::make_shared<SHOT::ExpressionCos>(var(x))); } },
        { "sinh(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSinh>(var(x)); } },
        { "cosh(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionCosh>(var(x)); } },
        { "tanh(x)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionTanh>(var(x)); } },
        { "tanh(2x-y)",
            [&](auto x, auto y)
            {
                return std::make_shared<SHOT::ExpressionTanh>(std::make_shared<SHOT::ExpressionSum>(
                    std::make_shared<SHOT::ExpressionProduct>(constant(2.0), var(x)),
                    std::make_shared<SHOT::ExpressionNegate>(var(y))));
            } },
        { "signpower(x,0.5)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSignPower>(var(x), 0.5); } },
        { "signpower(x,1.852)",
            [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSignPower>(var(x), 1.852); } },
        { "signpower(x,3)", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSignPower>(var(x), 3.0); } },
        { "x/y", [&](auto x, auto y) { return std::make_shared<SHOT::ExpressionDivide>(var(x), var(y)); } },
        { "3/y", [&](auto, auto y) { return std::make_shared<SHOT::ExpressionDivide>(constant(3.0), var(y)); } },
        { "-3/y", [&](auto, auto y) { return std::make_shared<SHOT::ExpressionDivide>(constant(-3.0), var(y)); } },
        { "x/2", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionDivide>(var(x), constant(2.0)); } },
        { "x/-2", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionDivide>(var(x), constant(-2.0)); } },
        { "(x-1)/log(y)",
            [&](auto x, auto y)
            {
                return std::make_shared<SHOT::ExpressionDivide>(
                    std::make_shared<SHOT::ExpressionSum>(var(x), constant(-1.0)),
                    std::make_shared<SHOT::ExpressionLog>(var(y)));
            } },
        { "x*y", [&](auto x, auto y) { return std::make_shared<SHOT::ExpressionProduct>(var(x), var(y)); } },
        { "-2*x", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionProduct>(constant(-2.0), var(x)); } },
        { "x*y*x",
            [&](auto x, auto y)
            {
                return std::make_shared<SHOT::ExpressionProduct>(SHOT::NonlinearExpressions { var(x), var(y), var(x) });
            } },
        { "x+y", [&](auto x, auto y) { return std::make_shared<SHOT::ExpressionSum>(var(x), var(y)); } },
        { "x-y",
            [&](auto x, auto y)
            {
                return std::make_shared<SHOT::ExpressionSum>(var(x), std::make_shared<SHOT::ExpressionNegate>(var(y)));
            } },
        { "x+x", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionSum>(var(x), var(x)); } },
        { "x^y", [&](auto x, auto y) { return std::make_shared<SHOT::ExpressionPower>(var(x), var(y)); } },
        { "2^x", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionPower>(constant(2.0), var(x)); } },
        { "0.5^x", [&](auto x, auto) { return std::make_shared<SHOT::ExpressionPower>(constant(0.5), var(x)); } },
    };

    for(double power : { 2.0, 3.0, 4.0, 5.0, -1.0, -2.0, -3.0, 0.5, 1.5, -0.5, 2.5, 0.0, 1.0 })
    {
        expressions.push_back({ fmt::format("x^{}", power),
            [&, power](auto x, auto) { return std::make_shared<SHOT::ExpressionPower>(var(x), constant(power)); } });
    }

    const int trialsPerExpression = 400;

    // The expressions only need an environment, and creating a solver for each trial took most of the time
    auto expressionSolver = createTestSolver();

    for(auto& [description, build] : expressions)
    {
        int failuresForExpression = 0;

        for(int trial = 0; trial < trialsPerExpression; trial++)
        {
            auto problem = std::make_shared<SHOT::Problem>(expressionSolver->getEnvironment());

            auto [xl, xu] = randomBounds();
            auto [yl, yu] = randomBounds();

            auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, xl, xu);
            auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, yl, yu);
            problem->add(SHOT::Variables { x, y });

            SHOT::VectorDouble point { randomPoint(xl, xu), randomPoint(yl, yu) };

            auto expression = build(x, y);
            double value = expression->calculate(point);

            if(!std::isfinite(value) || std::abs(value) > 1e12)
                continue;

            // A point where the function is not defined, e.g., log(0) or 0^-2, need not be kept
            static const std::vector<std::string> undefinedInZero
                = { "1/x", "log(x)", "x/y", "3/y", "-3/y", "(x-1)/log(y)", "x^y", "x^-1", "x^-2", "x^-3", "x^-0.5" };

            if((point[0] == 0.0 || point[1] == 0.0)
                && std::find(undefinedInZero.begin(), undefinedInZero.end(), description) != undefinedInZero.end())
                continue;

            auto target = randomTarget(value);
            numberOfChecks++;

            std::string failure;

            try
            {
                // The bounds of the expression must contain its value
                auto expressionBounds = expression->getBounds();
                double tolerance = 1e-6 * (1.0 + std::abs(value));

                if(value < expressionBounds.l() - tolerance || value > expressionBounds.u() + tolerance)
                    failure = fmt::format(
                        "has bounds [{}, {}] without its value", expressionBounds.l(), expressionBounds.u());

                expression->tightenBounds(target);

                if(failure.empty() && (!isInside(point[0], x) || !isInside(point[1], y)))
                    failure = "cut off the point";
            }
            catch(std::exception& e)
            {
                failure = std::string("threw ") + e.what();
            }
            catch(...)
            {
                failure = "threw an exception";
            }

            if(!failure.empty())
            {
                failuresForExpression++;
                numberOfFailures++;
                passed = false;

                if(failuresForExpression <= 3 && numberOfFailures <= maxPrintedFailures)
                {
                    std::cout << fmt::format("  FAILED: {} {} for x in [{}, {}], y in [{}, {}], point ({}, {}), value "
                                             "{}, bound [{}, {}]; tightened to x in [{}, {}], y in [{}, {}]\n",
                        description, failure, xl, xu, yl, yu, point[0], point[1], value, target.l(), target.u(),
                        x->lowerBound, x->upperBound, y->lowerBound, y->upperBound);
                }
            }
        }

        if(failuresForExpression > 0)
            std::cout << "  " << description << ": " << failuresForExpression << " failures\n";
    }

    // A problem found by the checks below: the bound of the other terms of x0^2 contained an infinite value from the
    // signomial term, which gave the bound [0, NaN] for x0^2 and fixed x0 in [-9.8, 0] to zero
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

        auto x0 = std::make_shared<SHOT::Variable>("x0", SHOT::E_VariableType::Real, -9.786325042448091, 0);
        auto x1 = std::make_shared<SHOT::Variable>("x1", SHOT::E_VariableType::Real, 0, 0.8954255695924439);
        auto x2 = std::make_shared<SHOT::Variable>("x2", SHOT::E_VariableType::Real, 0, 0.042783196234435356);
        auto x3 = std::make_shared<SHOT::Variable>("x3", SHOT::E_VariableType::Real, 0, 0.7165346916099268);
        SHOT::Variables variables { x0, x1, x2, x3 };
        problem->add(variables);
        problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

        auto constraint = std::make_shared<SHOT::NonlinearConstraint>("c", SHOT_DBL_MIN, -21.49881236277451);
        constraint->add(std::make_shared<SHOT::QuadraticTerm>(0.9316161314342212, x0, x1));
        constraint->add(std::make_shared<SHOT::QuadraticTerm>(1.4341434191308537, x0, x0));
        constraint->add(std::make_shared<SHOT::LinearTerm>(1.6815415062634513, x2));
        constraint->add(std::make_shared<SHOT::MonomialTerm>(-1.4033955654364898, SHOT::Variables { x0, x1, x3 }));
        constraint->add(std::make_shared<SHOT::LinearTerm>(-1.603985558727989, x1));
        constraint->add(std::make_shared<SHOT::SignomialTerm>(-2.4423343835382387,
            SHOT::SignomialElements { std::make_shared<SHOT::SignomialElement>(x2, -0.7294888346328927),
                std::make_shared<SHOT::SignomialElement>(x3, 1.770165447735109) }));
        constraint->add(std::make_shared<SHOT::LinearTerm>(-2.4750011782046673, x0));
        problem->add(constraint);

        SHOT::VectorDouble point { -4.023261309660358, 0.8133053136499558, 0.00043907802990085146, 0.3938096487783019 };

        problem->finalize();
        FeasibilityBasedBoundTightening::run(problem);
        numberOfChecks++;

        for(size_t i = 0; i < variables.size(); i++)
        {
            if(!isInside(point[i], variables[i]))
            {
                std::cout << fmt::format("  FAILED: the known problem cut off x{} = {}, bounds [{}, {}]\n", i, point[i],
                    variables[i]->lowerBound, variables[i]->upperBound);
                numberOfFailures++;
                passed = false;
            }
        }
    }

    // Whole problems: a constraint with random terms is given a range that contains its value in a random point, and
    // the point must be within the bounds after the problem has been finalized and bound tightening has been done
    const int numberOfProblems = 600;

    for(int trial = 0; trial < numberOfProblems; trial++)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

        SHOT::Variables variables;
        SHOT::VectorDouble point;
        std::string bounds;

        for(int i = 0; i < 4; i++)
        {
            auto [lower, upper] = randomBounds();

            // The signomial terms need nonnegative variables, which may reach zero or be small
            if(i >= 2)
            {
                double r = unit(generator);
                lower = (r < 0.3) ? 0.0 : ((r < 0.5) ? 1e-4 * unit(generator) : 0.1 + std::abs(lower) * 0.5);
                upper = (unit(generator) < 0.3) ? lower + 0.05 * unit(generator) + 1e-6 : lower + 0.5 + std::abs(upper);
            }

            auto V = std::make_shared<SHOT::Variable>(fmt::format("x{}", i), SHOT::E_VariableType::Real, lower, upper);
            variables.push_back(V);
            point.push_back(randomPoint(lower, upper));
            bounds += fmt::format(" x{} = {} in [{}, {}]", i, point.back(), lower, upper);
        }

        problem->add(variables);
        problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

        auto constraint = std::make_shared<SHOT::NonlinearConstraint>("c", SHOT_DBL_MIN, SHOT_DBL_MAX);
        std::string terms;

        auto coefficient = [&]() { return (unit(generator) < 0.5 ? -1.0 : 1.0) * (0.5 + 2.0 * unit(generator)); };

        int kind = trial % 6;

        if(kind == 0 || kind == 5)
        {
            double a = coefficient(), b = coefficient(), c = coefficient();
            constraint->add(std::make_shared<SHOT::QuadraticTerm>(a, variables[0], variables[1]));
            constraint->add(std::make_shared<SHOT::QuadraticTerm>(b, variables[0], variables[0]));
            constraint->add(std::make_shared<SHOT::LinearTerm>(c, variables[2]));
            terms += fmt::format("{}*x0*x1 + {}*x0^2 + {}*x2", a, b, c);
        }

        if(kind == 1 || kind == 5)
        {
            double a = coefficient(), b = coefficient();
            constraint->add(
                std::make_shared<SHOT::MonomialTerm>(a, SHOT::Variables { variables[0], variables[1], variables[3] }));
            constraint->add(std::make_shared<SHOT::LinearTerm>(b, variables[1]));
            terms += fmt::format(" + {}*x0*x1*x3 + {}*x1", a, b);
        }

        if(kind == 2 || kind == 5)
        {
            double a = coefficient(), b = coefficient();
            double p1 = (unit(generator) - 0.5) * 4.0, p2 = (unit(generator) - 0.5) * 4.0;
            constraint->add(std::make_shared<SHOT::SignomialTerm>(a,
                SHOT::SignomialElements { std::make_shared<SHOT::SignomialElement>(variables[2], p1),
                    std::make_shared<SHOT::SignomialElement>(variables[3], p2) }));
            constraint->add(std::make_shared<SHOT::LinearTerm>(b, variables[0]));
            terms += fmt::format(" + {}*x2^{}*x3^{} + {}*x0", a, p1, p2, b);
        }

        if(kind == 3)
        {
            // x0/x1 + log(x2) * x0
            constraint->add(std::make_shared<SHOT::ExpressionSum>(
                std::make_shared<SHOT::ExpressionDivide>(var(variables[0]), var(variables[1])),
                std::make_shared<SHOT::ExpressionProduct>(
                    std::make_shared<SHOT::ExpressionLog>(var(variables[2])), var(variables[0]))));
            terms += " x0/x1 + log(x2)*x0";
        }

        if(kind == 4)
        {
            // (x2 - x3)/log(x2/x3) + exp(x1) - sqr(x0)
            constraint->add(std::make_shared<SHOT::ExpressionSum>(SHOT::NonlinearExpressions {
                std::make_shared<SHOT::ExpressionDivide>(
                    std::make_shared<SHOT::ExpressionSum>(
                        var(variables[2]), std::make_shared<SHOT::ExpressionNegate>(var(variables[3]))),
                    std::make_shared<SHOT::ExpressionLog>(
                        std::make_shared<SHOT::ExpressionDivide>(var(variables[2]), var(variables[3])))),
                std::make_shared<SHOT::ExpressionExp>(var(variables[1])),
                std::make_shared<SHOT::ExpressionNegate>(
                    std::make_shared<SHOT::ExpressionSquare>(var(variables[0]))) }));
            terms += " (x2-x3)/log(x2/x3) + exp(x1) - x0^2";
        }

        double value = constraint->calculateFunctionValue(point);

        if(!std::isfinite(value) || std::abs(value) > 1e12)
            continue;

        // log(x2) and log(x2/x3) are not defined for x2 = 0, where the value is only the limit of the formula
        if((kind == 3 || kind == 4) && point[2] == 0.0)
            continue;

        auto target = randomTarget(value);
        constraint->valueLHS = (target.l() <= -1e49) ? SHOT_DBL_MIN : target.l();
        constraint->valueRHS = (target.u() >= 1e49) ? SHOT_DBL_MAX : target.u();

        problem->add(constraint);

        std::string failure;

        try
        {
            problem->finalize();
            FeasibilityBasedBoundTightening::run(problem);

            for(size_t i = 0; i < variables.size(); i++)
            {
                if(!isInside(point[i], variables[i]))
                    failure += fmt::format(
                        " x{}={} not in [{}, {}]", i, point[i], variables[i]->lowerBound, variables[i]->upperBound);
            }
        }
        catch(std::exception& e)
        {
            failure = std::string(" threw ") + e.what();
        }
        catch(...)
        {
            failure = " threw an exception";
        }

        numberOfChecks++;

        if(!failure.empty())
        {
            numberOfFailures++;
            passed = false;

            if(numberOfFailures <= maxPrintedFailures)
            {
                std::cout << fmt::format("  FAILED: problem {} with {} in [{}, {}], value {} and{}:{}\n", trial, terms,
                    constraint->valueLHS, constraint->valueRHS, value, bounds, failure);
            }
        }
    }

    std::cout << "  " << numberOfChecks << " checks, " << numberOfFailures << " failures.\n";

    return passed;
}

bool ModelTestHyperbolicFunctions()
{
    // sinh, cosh and tanh: their values, gradients and Hessians in a problem are compared to the analytical ones, and
    // their bounds and convexity are checked. The OSiL elements tan, arcsin, arccos, arctan, sinh, cosh, tanh,
    // squareRoot, arcsinh, arccosh, arctanh, cot, sec, csc, coth, sech, csch, log10, log, E and PI are read from
    // data/hyperbolic.osil, and the AMPL operators asinh, acosh, atanh and atan2 from data/inversehyperbolic.nl.

    bool passed = true;

    auto check = [&passed](const std::string& description, double value, double expected)
    {
        if(!(std::abs(value - expected) <= 1e-9 * std::max(1.0, std::abs(expected))))
        {
            std::cout << "  FAILED: " << description << " is " << value << ", expected " << expected << ".\n";
            passed = false;
        }
    };

    auto variable = [](SHOT::VariablePtr V) { return (std::make_shared<SHOT::ExpressionVariable>(V)); };

    {
        auto solver = createTestSolver();
        auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());

        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -3.0, 3.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -3.0, 3.0);
        problem->add(SHOT::Variables { x, y });
        problem->add(std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize));

        // sinh(x) + cosh(y) + tanh(x - y)
        auto constraint = std::make_shared<SHOT::NonlinearConstraint>("hyperbolic", SHOT_DBL_MIN, 100.0);
        constraint->add(std::make_shared<SHOT::ExpressionSum>(SHOT::NonlinearExpressions {
            std::make_shared<SHOT::ExpressionSinh>(variable(x)), std::make_shared<SHOT::ExpressionCosh>(variable(y)),
            std::make_shared<SHOT::ExpressionTanh>(std::make_shared<SHOT::ExpressionSum>(
                variable(x), std::make_shared<SHOT::ExpressionNegate>(variable(y)))) }));
        problem->add(constraint);
        problem->finalize();

        auto element = [](SHOT::SparseVariableMatrix& matrix, SHOT::VariablePtr first, SHOT::VariablePtr second)
        {
            if(auto it = matrix.find(std::make_pair(first, second)); it != matrix.end())
                return (it->second);
            if(auto it = matrix.find(std::make_pair(second, first)); it != matrix.end())
                return (it->second);
            return (0.0);
        };

        for(SHOT::VectorDouble P :
            { SHOT::VectorDouble { 0.7, -1.3 }, SHOT::VectorDouble { -2.0, 0.5 }, SHOT::VectorDouble { 0.0, 0.0 } })
        {
            double px = P[0], py = P[1], d = px - py;
            double sech2 = 1.0 - std::tanh(d) * std::tanh(d);
            std::string point = fmt::format(" in ({}, {})", px, py);

            check("value" + point, constraint->calculateFunctionValue(P), std::sinh(px) + std::cosh(py) + std::tanh(d));

            auto gradient = constraint->calculateGradient(P, false);
            check("gradient x" + point, gradient[x], std::cosh(px) + sech2);
            check("gradient y" + point, gradient[y], std::sinh(py) - sech2);

            // d2/dd2 tanh(d) = -2 tanh(d) sech^2(d)
            double tanhSecond = -2.0 * std::tanh(d) * sech2;
            auto hessian = constraint->calculateHessian(P, false);
            check("Hessian xx" + point, element(hessian, x, x), std::sinh(px) + tanhSecond);
            check("Hessian yy" + point, element(hessian, y, y), std::cosh(py) + tanhSecond);
            check("Hessian xy" + point, element(hessian, x, y), -tanhSecond);
        }

        std::cout << "  Values, gradients and Hessians of sinh, cosh and tanh compared in 3 points.\n";
    }

    // Bounds and convexity
    {
        auto makeVariable = [](double lowerBound, double upperBound)
        { return (std::make_shared<SHOT::Variable>("v", SHOT::E_VariableType::Real, lowerBound, upperBound)); };

        auto bounds = SHOT::ExpressionCosh(variable(makeVariable(-1.0, 2.0))).getBounds();
        std::cout << "  cosh(x), x in [-1,2]: [" << bounds.l() << ", " << bounds.u() << "]\n";
        check("cosh lower bound", bounds.l(), 1.0);
        check("cosh upper bound", bounds.u(), std::cosh(2.0));

        bounds = SHOT::ExpressionTanh(variable(makeVariable(-1e50, 1e50))).getBounds();
        check("tanh lower bound", bounds.l(), -1.0);
        check("tanh upper bound", bounds.u(), 1.0);

        bounds = SHOT::ExpressionSinh(variable(makeVariable(-1e50, 1e50))).getBounds();
        if(!(bounds.l() <= -1e300 && bounds.u() >= 1e300))
        {
            std::cout << "  FAILED: the bounds of sinh of a free variable are not unbounded.\n";
            passed = false;
        }

        struct ConvexityCase
        {
            std::string description;
            SHOT::E_Convexity value;
            SHOT::E_Convexity expected;
        };

        std::vector<ConvexityCase> cases = {
            { "sinh(x), x in [0,3]", SHOT::ExpressionSinh(variable(makeVariable(0, 3))).getConvexity(),
                SHOT::E_Convexity::Convex },
            { "sinh(x), x in [-3,0]", SHOT::ExpressionSinh(variable(makeVariable(-3, 0))).getConvexity(),
                SHOT::E_Convexity::Concave },
            { "sinh(x), x in [-3,3]", SHOT::ExpressionSinh(variable(makeVariable(-3, 3))).getConvexity(),
                SHOT::E_Convexity::Unknown },
            { "cosh(x), x in [-3,3]", SHOT::ExpressionCosh(variable(makeVariable(-3, 3))).getConvexity(),
                SHOT::E_Convexity::Convex },
            { "tanh(x), x in [-3,0]", SHOT::ExpressionTanh(variable(makeVariable(-3, 0))).getConvexity(),
                SHOT::E_Convexity::Convex },
            { "tanh(x), x in [0,3]", SHOT::ExpressionTanh(variable(makeVariable(0, 3))).getConvexity(),
                SHOT::E_Convexity::Concave },
            { "tanh(x), x in [-3,3]", SHOT::ExpressionTanh(variable(makeVariable(-3, 3))).getConvexity(),
                SHOT::E_Convexity::Unknown },
        };

        for(auto& C : cases)
        {
            if(C.value != C.expected)
            {
                std::cout << "  FAILED: the convexity of " << C.description << " is wrong.\n";
                passed = false;
            }
        }

        // Tightening through the inverse functions
        auto v = makeVariable(-10.0, 10.0);
        SHOT::ExpressionTanh(variable(v)).tightenBounds(SHOT::Interval(-0.5, 0.5));
        check("tanh tightened lower bound", v->lowerBound, std::atanh(-0.5));
        check("tanh tightened upper bound", v->upperBound, std::atanh(0.5));

        auto w = makeVariable(-10.0, 10.0);
        SHOT::ExpressionCosh(variable(w)).tightenBounds(SHOT::Interval(1.0, 2.0));
        check("cosh tightened lower bound", w->lowerBound, -std::acosh(2.0));
        check("cosh tightened upper bound", w->upperBound, std::acosh(2.0));
    }

    // The OSiL elements
    {
        auto fileSolver = createTestSolver();
        fileSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

        if(!fileSolver->setProblem("data/hyperbolic.osil"))
        {
            std::cout << "  FAILED: could not read data/hyperbolic.osil.\n";
            return (false);
        }

        auto fileProblem = fileSolver->getOriginalProblem();
        double x = 0.3, y = 1.7;
        SHOT::VectorDouble P { x, y };

        std::vector<double> expected = { std::tan(x), std::asin(x), std::acos(x), std::atan(y), std::sinh(y),
            std::cosh(y), std::tanh(y), std::sqrt(y), std::asinh(y), std::acosh(y), std::atanh(x), 1.0 / std::tan(y),
            1.0 / std::cos(y), 1.0 / std::sin(y), 1.0 / std::tanh(y), 1.0 / std::cosh(y), 1.0 / std::sinh(y),
            std::log10(y), std::log2(y), M_E * y, M_PI * y };

        for(size_t k = 0; k < expected.size(); k++)
            check("OSiL constraint " + fileProblem->numericConstraints[k]->name,
                fileProblem->numericConstraints[k]->calculateFunctionValue(P), expected[k]);

        std::cout << "  Values of the " << expected.size() << " functions in data/hyperbolic.osil compared.\n";
    }

    // The AMPL operators
    {
        auto fileSolver = createTestSolver();
        fileSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

        if(!fileSolver->setProblem("data/inversehyperbolic.nl"))
        {
            std::cout << "  FAILED: could not read data/inversehyperbolic.nl.\n";
            return (false);
        }

        auto fileProblem = fileSolver->getOriginalProblem();
        double x = 0.4, y = 1.7;
        SHOT::VectorDouble P { x, y };

        std::vector<double> expected = { std::asinh(x), std::acosh(y), std::atanh(x), std::atan2(x, y) };

        for(size_t k = 0; k < expected.size(); k++)
            check("AMPL constraint " + fileProblem->numericConstraints[k]->name,
                fileProblem->numericConstraints[k]->calculateFunctionValue(P), expected[k]);

        std::cout << "  Values of the " << expected.size() << " functions in data/inversehyperbolic.nl compared.\n";
    }

    return passed;
}

bool ModelTestAbsoluteValueUpperBound()
{
    // An absolute value w = |f| is reformulated as w >= f and w >= -f. Where the optimum does not push w down, e.g., if
    // |f| is maximized or occurs in an equality, w <= |f| is added with a binary, and these problems are solved to
    // their global optimum with every MIP solver. Where |f| is minimized, no binary is added. Quadratic arguments are
    // not given as quadratic constraints to HiGHS and Cbc, which do not support them. Absolute values in the argument
    // of another are replaced by their auxiliary variables, and the bounds of an argument include all of its terms.

    bool passed = true;

    auto variable = [](SHOT::VariablePtr V) { return (std::make_shared<SHOT::ExpressionVariable>(V)); };
    auto constant = [](double value) { return (std::make_shared<SHOT::ExpressionConstant>(value)); };
    auto abs = [](SHOT::NonlinearExpressionPtr E) { return (std::make_shared<SHOT::ExpressionAbs>(E)); };
    auto sum = [](SHOT::NonlinearExpressions E) { return (std::make_shared<SHOT::ExpressionSum>(E)); };
    auto negate = [](SHOT::NonlinearExpressionPtr E) { return (std::make_shared<SHOT::ExpressionNegate>(E)); };

    struct TestProblem
    {
        std::string description;
        double expectedObjective;
        int expectedBinaries;
    };

    // Builds the problem with the given number in the given solver's environment
    auto createProblem = [&](int number, SHOT::EnvironmentPtr env)
    {
        auto problem = std::make_shared<SHOT::Problem>(env);
        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -1.0, 2.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 1.0);

        if(number == 2)
        {
            x->lowerBound = 0.0;
            x->upperBound = 2.0;
            y->upperBound = 2.0;
        }
        else if(number == 3)
        {
            x->lowerBound = 0.0;
            x->upperBound = 1.0;
        }
        else if(number == 4)
        {
            x->lowerBound = 0.5;
            y->lowerBound = 0.5;
            y->upperBound = 2.0;
        }

        problem->add(SHOT::Variables { x, y });

        auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>();

        if(number == 0 || number == 1)
        {
            // max/min |x - 0.5| + |x + y - 1|
            objective->direction = (number == 0) ? SHOT::E_ObjectiveFunctionDirection::Maximize
                                                 : SHOT::E_ObjectiveFunctionDirection::Minimize;
            objective->add(sum(
                { abs(sum({ variable(x), constant(-0.5) })), abs(sum({ variable(x), variable(y), constant(-1.0) })) }));

            // x + y <= 1.5 when maximizing, x - y >= 0.3 when minimizing
            auto constraint = std::make_shared<SHOT::LinearConstraint>(
                "e1", (number == 0) ? SHOT_DBL_MIN : 0.3, (number == 0) ? 1.5 : SHOT_DBL_MAX);
            constraint->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
            constraint->add(std::make_shared<SHOT::LinearTerm>((number == 0) ? 1.0 : -1.0, y));
            problem->add(constraint);
        }
        else if(number == 2)
        {
            // min x + y s.t. |x - y| = 1 and |x + y - 3| <= 2.5
            objective->direction = SHOT::E_ObjectiveFunctionDirection::Minimize;
            objective->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
            objective->add(std::make_shared<SHOT::LinearTerm>(1.0, y));

            auto equality = std::make_shared<SHOT::NonlinearConstraint>("e1", 1.0, 1.0);
            equality->add(abs(sum({ variable(x), negate(variable(y)) })));
            problem->add(equality);

            auto inequality = std::make_shared<SHOT::NonlinearConstraint>("e2", SHOT_DBL_MIN, 2.5);
            inequality->add(abs(sum({ variable(x), variable(y), constant(-3.0) })));
            problem->add(inequality);
        }
        else if(number == 4)
        {
            // min z + x + y s.t. z = max(x - y, y - x, 0.2), whose absolute values are nested; the argument of the
            // outer one, max(x - y, y - x) - 0.2, may be negative
            auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, 0.0, 10.0);
            problem->add(z);

            objective->direction = SHOT::E_ObjectiveFunctionDirection::Minimize;
            objective->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
            objective->add(std::make_shared<SHOT::LinearTerm>(1.0, y));
            objective->add(std::make_shared<SHOT::LinearTerm>(1.0, z));

            auto equality = std::make_shared<SHOT::NonlinearConstraint>("e1", 0.0, 0.0);
            equality->add(std::make_shared<SHOT::LinearTerm>(-1.0, z));
            equality->add(SHOT::createMaximum({ sum({ variable(x), negate(variable(y)) }),
                sum({ variable(y), negate(variable(x)) }), constant(0.2) }));
            problem->add(equality);
        }
        else
        {
            // max |x - x^2| + |x - y^2|
            objective->direction = SHOT::E_ObjectiveFunctionDirection::Maximize;
            objective->add(
                sum({ abs(sum({ variable(x), negate(std::make_shared<SHOT::ExpressionSquare>(variable(x))) })),
                    abs(sum({ variable(x), negate(std::make_shared<SHOT::ExpressionSquare>(variable(y))) })) }));
        }

        problem->add(objective);
        problem->finalize();

        return (problem);
    };

    std::vector<TestProblem> problems = { { "max |x - 0.5| + |x + y - 1|", 3.5, 2 },
        { "min |x - 0.5| + |x + y - 1|", 0.15, 0 }, { "min x + y with |x - y| = 1", 1.0, 1 },
        { "max |x - x^2| + |x - y^2|", 1.0, 2 }, { "min z + x + y with z = max(x - y, y - x, 0.2)", 1.2, 2 } };

    std::vector<SHOT::ES_MIPSolver> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    mipSolvers.push_back(SHOT::ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    mipSolvers.push_back(SHOT::ES_MIPSolver::Highs);
#endif

    for(auto mipSolver : mipSolvers)
    {
        for(int number = 0; number < (int)problems.size(); number++)
        {
            auto& P = problems[number];

            auto solver = createTestSolver();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
            solver->updateSetting("Termination.TimeLimit", 30.0);

            if(!solver->setProblem(createProblem(number, solver->getEnvironment())) || !solver->solveProblem())
            {
                std::cout << "  FAILED: " << P.description << " could not be solved with MIP solver " << (int)mipSolver
                          << ".\n";
                passed = false;
                continue;
            }

            auto reformulatedProblem = solver->getReformulatedProblem();
            int numberOfBinaries = 0;

            for(auto& V : reformulatedProblem->auxiliaryVariables)
                if(V->properties.auxiliaryType == SHOT::E_AuxiliaryVariableType::AbsoluteValueSign)
                    numberOfBinaries++;

            if(numberOfBinaries != P.expectedBinaries)
            {
                std::cout << "  FAILED: " << P.description << " has " << numberOfBinaries << " sign binaries, expected "
                          << P.expectedBinaries << ".\n";
                passed = false;
            }

            if((mipSolver == SHOT::ES_MIPSolver::Cbc || mipSolver == SHOT::ES_MIPSolver::Highs)
                && reformulatedProblem->properties.numberOfQuadraticConstraints > 0)
            {
                std::cout << "  FAILED: " << P.description << " has quadratic constraints with MIP solver "
                          << (int)mipSolver << ".\n";
                passed = false;
            }

            auto primalSolutions = solver->getPrimalSolutions();

            if(primalSolutions.empty() || std::abs(primalSolutions[0].objValue - P.expectedObjective) > 1e-3)
            {
                std::cout << "  FAILED: " << P.description << " has the objective "
                          << (primalSolutions.empty() ? SHOT_DBL_MAX : primalSolutions[0].objValue)
                          << " with MIP solver " << (int)mipSolver << ", expected " << P.expectedObjective << ".\n";
                passed = false;
            }

            // The dual bound proves the optimum, except for the nonconvex quadratic argument, which is only solved to
            // optimality by a MIP solver that takes nonconvex quadratic constraints
            if(number != 3)
            {
                double dualBound = solver->getEnvironment()->results->getCurrentDualBound();

                if(std::abs(dualBound - P.expectedObjective) > 1e-2)
                {
                    std::cout << "  FAILED: " << P.description << " has the dual bound " << dualBound
                              << " with MIP solver " << (int)mipSolver << ", expected " << P.expectedObjective << ".\n";
                    passed = false;
                }
            }

            std::cout << "  " << P.description << " solved with MIP solver " << (int)mipSolver << ".\n";
        }
    }

    return passed;
}

bool SolveMinimumAndMaximumProblem(const std::string& filename)
{
    // The problem in data/minmax.* has max(x, y, 1 - x) <= 1.5 and min(x, y) >= -1, and maximizes
    // max(x, y) - min(x, y) for x and y in [-2, 2]; the optimum is 2.5 in (1.5, -1). It is solved to optimality with
    // every MIP solver, and the absolute value |x - y| that all the pairs share is the only one with a binary.

    bool passed = true;

    std::vector<SHOT::ES_MIPSolver> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    mipSolvers.push_back(SHOT::ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    mipSolvers.push_back(SHOT::ES_MIPSolver::Highs);
#endif

    for(auto mipSolver : mipSolvers)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 30.0);

        if(!solver->setProblem(filename) || !solver->solveProblem())
        {
            std::cout << "  FAILED: " << filename << " could not be solved with MIP solver " << (int)mipSolver << ".\n";
            passed = false;
            continue;
        }

        int numberOfBinaries = 0;

        for(auto& V : solver->getReformulatedProblem()->auxiliaryVariables)
            if(V->properties.auxiliaryType == SHOT::E_AuxiliaryVariableType::AbsoluteValueSign)
                numberOfBinaries++;

        auto primalSolutions = solver->getPrimalSolutions();
        double primalBound = primalSolutions.empty() ? -SHOT_DBL_MAX : primalSolutions[0].objValue;
        double dualBound = solver->getEnvironment()->results->getCurrentDualBound();

        if(numberOfBinaries != 1 || std::abs(primalBound - 2.5) > 1e-3 || std::abs(dualBound - 2.5) > 1e-2)
        {
            std::cout << "  FAILED: " << filename << " with MIP solver " << (int)mipSolver << " has the bounds ["
                      << primalBound << ", " << dualBound << "] and " << numberOfBinaries
                      << " sign binaries, expected [2.5, 2.5] and 1.\n";
            passed = false;
            continue;
        }

        std::cout << "  " << filename << " solved with MIP solver " << (int)mipSolver << ".\n";
    }

    return passed;
}

bool ModelTestMinimumAndMaximum()
{
    // min and max read from OSiL and AMPL files, see SolveMinimumAndMaximumProblem()
    bool passed = SolveMinimumAndMaximumProblem("data/minmax.osil");
    passed = SolveMinimumAndMaximumProblem("data/minmax.nl") && passed;

    return passed;
}

bool ModelTestDivideConvexity()
{
    // x/(dx + c) is convex if cd(dx + c) < 0 and concave if it is positive, since its second derivative is
    // -2cd/(dx + c)^3. With another variable in the denominator, as x/(c + y) in fuzzy, it is neither: this was
    // classified as concave, cuts on such constraints were regarded as valid, and SHOT claimed global optimality.

    bool passed = true;

    auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 2.0, 10.0);
    auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 10.0);

    auto number = [](double value) { return std::make_shared<SHOT::ExpressionConstant>(value); };
    auto variable = [](SHOT::VariablePtr V) { return std::make_shared<SHOT::ExpressionVariable>(V); };
    auto times = [&](double coefficient, SHOT::VariablePtr V)
    { return std::make_shared<SHOT::ExpressionProduct>(number(coefficient), variable(V)); };
    auto divide = [](SHOT::NonlinearExpressionPtr nominator, SHOT::NonlinearExpressionPtr denominator)
    { return std::make_shared<SHOT::ExpressionDivide>(nominator, denominator); };
    auto sum = [](SHOT::NonlinearExpressionPtr first, SHOT::NonlinearExpressionPtr second)
    { return std::make_shared<SHOT::ExpressionSum>(first, second); };

    struct Case
    {
        std::string description;
        SHOT::NonlinearExpressionPtr expression;
        SHOT::E_Convexity expected;
    };

    std::vector<Case> cases = {
        { "x/(80 + y)", divide(variable(x), sum(number(80.0), variable(y))), SHOT::E_Convexity::Unknown },
        { "x/(y + 80)", divide(variable(x), sum(variable(y), number(80.0))), SHOT::E_Convexity::Unknown },
        { "x/(80 + 2*y)", divide(variable(x), sum(number(80.0), times(2.0, y))), SHOT::E_Convexity::Unknown },
        { "-x/(80 + y)", std::make_shared<SHOT::ExpressionNegate>(divide(variable(x), sum(number(80.0), variable(y)))),
            SHOT::E_Convexity::Unknown },
        { "x/(80 + y) + y/(80 + x)",
            sum(divide(variable(x), sum(number(80.0), variable(y))),
                divide(variable(y), sum(number(80.0), variable(x)))),
            SHOT::E_Convexity::Unknown },
        { "x/(x + 1)", divide(variable(x), sum(variable(x), number(1.0))), SHOT::E_Convexity::Concave },
        { "x/(1 + x)", divide(variable(x), sum(number(1.0), variable(x))), SHOT::E_Convexity::Concave },
        { "x/(x - 1)", divide(variable(x), sum(variable(x), number(-1.0))), SHOT::E_Convexity::Convex },
        { "x/(2*x + 1)", divide(variable(x), sum(times(2.0, x), number(1.0))), SHOT::E_Convexity::Concave },
        { "x/(20 - x)", divide(variable(x), sum(number(20.0), times(-1.0, x))), SHOT::E_Convexity::Convex },
        { "x/(-20 + x)", divide(variable(x), sum(number(-20.0), variable(x))), SHOT::E_Convexity::Concave },
        // A linear or concave denominator whose bounds reach zero, as 10 - x with x <= 10, gives a function that tends
        // to infinity at the boundary of its domain, which is still convex or concave
        { "1/(10 - x)", divide(number(1.0), sum(number(10.0), times(-1.0, x))), SHOT::E_Convexity::Convex },
        { "1/(10 - x) + 2/(20 - x - y)",
            sum(divide(number(1.0), sum(number(10.0), times(-1.0, x))),
                divide(number(2.0), sum(number(20.0), sum(times(-1.0, x), times(-1.0, y))))),
            SHOT::E_Convexity::Convex },
        { "1/(y - 10)", divide(number(1.0), sum(variable(y), number(-10.0))), SHOT::E_Convexity::Concave },
        { "-1/(10 - x)", divide(number(-1.0), sum(number(10.0), times(-1.0, x))), SHOT::E_Convexity::Concave },
        { "1/y as an inverse", std::make_shared<SHOT::ExpressionInvert>(variable(y)), SHOT::E_Convexity::Convex },
        { "1/(y - 10) as an inverse", std::make_shared<SHOT::ExpressionInvert>(sum(variable(y), number(-10.0))),
            SHOT::E_Convexity::Concave },
        { "1/(y - 5)", divide(number(1.0), sum(variable(y), number(-5.0))), SHOT::E_Convexity::Unknown },
        { "1/(y - 5) as an inverse", std::make_shared<SHOT::ExpressionInvert>(sum(variable(y), number(-5.0))),
            SHOT::E_Convexity::Unknown },
        { "y/(10 - x)", divide(variable(y), sum(number(10.0), times(-1.0, x))), SHOT::E_Convexity::Unknown },
        // The square of an affine expression over a positive affine expression is convex, also when the denominator
        // reaches zero
        { "(x - y)^2/(20 - x - y) + y^2/(1 + x)",
            sum(divide(std::make_shared<SHOT::ExpressionSquare>(sum(variable(x), times(-1.0, y))),
                    sum(number(20.0), sum(times(-1.0, x), times(-1.0, y)))),
                divide(std::make_shared<SHOT::ExpressionSquare>(variable(y)), sum(number(1.0), variable(x)))),
            SHOT::E_Convexity::Convex },
        { "x^2/y as a power", divide(std::make_shared<SHOT::ExpressionPower>(variable(x), number(2.0)), variable(y)),
            SHOT::E_Convexity::Convex },
        { "x^2/(y - 10)",
            divide(std::make_shared<SHOT::ExpressionSquare>(variable(x)), sum(variable(y), number(-10.0))),
            SHOT::E_Convexity::Concave },
        { "x^2/(y - 5)", divide(std::make_shared<SHOT::ExpressionSquare>(variable(x)), sum(variable(y), number(-5.0))),
            SHOT::E_Convexity::Unknown },
        // A constant over a product of powers of nonnegative concave functions is log-convex
        { "504/(y*x^2) + 3/(x*sqrt(y))",
            sum(divide(number(504.0),
                    std::make_shared<SHOT::ExpressionProduct>(
                        variable(y), std::make_shared<SHOT::ExpressionSquare>(variable(x)))),
                divide(number(3.0),
                    std::make_shared<SHOT::ExpressionProduct>(
                        variable(x), std::make_shared<SHOT::ExpressionSquareRoot>(variable(y))))),
            SHOT::E_Convexity::Convex },
        { "1/y^2", divide(number(1.0), std::make_shared<SHOT::ExpressionSquare>(variable(y))),
            SHOT::E_Convexity::Convex },
        { "-2/(x*y)", divide(number(-2.0), std::make_shared<SHOT::ExpressionProduct>(variable(x), variable(y))),
            SHOT::E_Convexity::Concave },
        { "1/(x*y) as an inverse",
            std::make_shared<SHOT::ExpressionInvert>(
                std::make_shared<SHOT::ExpressionProduct>(variable(x), variable(y))),
            SHOT::E_Convexity::Convex },
        { "1/((10 - x)*y)^0.6",
            divide(number(1.0),
                std::make_shared<SHOT::ExpressionPower>(
                    std::make_shared<SHOT::ExpressionProduct>(sum(number(10.0), times(-1.0, x)), variable(y)),
                    number(0.6))),
            SHOT::E_Convexity::Convex },
        { "1/(x*(y - 5))",
            divide(number(1.0), std::make_shared<SHOT::ExpressionProduct>(variable(x), sum(variable(y), number(-5.0)))),
            SHOT::E_Convexity::Unknown },
        { "1/(x*(y - 5)) as an inverse",
            std::make_shared<SHOT::ExpressionInvert>(
                std::make_shared<SHOT::ExpressionProduct>(variable(x), sum(variable(y), number(-5.0)))),
            SHOT::E_Convexity::Unknown },
        // sqrt(x)^2/y = x/y is neither convex nor concave
        { "sqrt(x)^2/y",
            divide(std::make_shared<SHOT::ExpressionSquare>(std::make_shared<SHOT::ExpressionSquareRoot>(variable(x))),
                variable(y)),
            SHOT::E_Convexity::Unknown },
    };

    for(auto& C : cases)
    {
        auto convexity = C.expression->getConvexity();

        // Unknown and nonconvex both mean that the expression is neither convex nor concave
        bool isAsExpected = (C.expected == SHOT::E_Convexity::Unknown)
            ? (convexity != SHOT::E_Convexity::Convex && convexity != SHOT::E_Convexity::Concave
                  && convexity != SHOT::E_Convexity::Linear)
            : (convexity == C.expected);

        if(!isAsExpected)
        {
            std::cout << "  FAILED: " << C.description << " has the convexity " << (int)convexity << ", expected "
                      << (int)C.expected << ".\n";
            passed = false;
        }
        else
        {
            std::cout << "  " << C.description << " classified as expected.\n";
        }
    }

    // The monotonicity of f/c follows from that of f and the sign of c, except for c = 0, which was the only constant
    // denominator with a known monotonicity
    struct MonotonicityCase
    {
        std::string description;
        SHOT::NonlinearExpressionPtr expression;
        SHOT::E_Monotonicity expected;
    };

    std::vector<MonotonicityCase> monotonicityCases = {
        { "x/2", divide(variable(x), number(2.0)), SHOT::E_Monotonicity::Nondecreasing },
        { "x/(-2)", divide(variable(x), number(-2.0)), SHOT::E_Monotonicity::Nonincreasing },
        { "(-x)/2", divide(std::make_shared<SHOT::ExpressionNegate>(variable(x)), number(2.0)),
            SHOT::E_Monotonicity::Nonincreasing },
        { "x/0", divide(variable(x), number(0.0)), SHOT::E_Monotonicity::Unknown },
    };

    for(auto& C : monotonicityCases)
    {
        auto monotonicity = C.expression->getMonotonicity();

        if(monotonicity != C.expected)
        {
            std::cout << "  FAILED: the monotonicity of " << C.description << " is " << (int)monotonicity
                      << ", expected " << (int)C.expected << ".\n";
            passed = false;
        }
        else
        {
            std::cout << "  The monotonicity of " << C.description << " is as expected.\n";
        }
    }

    return passed;
}

bool ModelTestLogAndPowerProductConvexity()
{
    // Products of an affine function and a logarithm, logarithms of products and powers of products, which are convex
    // or concave, but whose factors are not both convex or concave

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<SHOT::Problem>(env);

    // The variables are numbered by the problem, which affine functions need
    auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 10.0);
    auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 1.0, 5.0);
    auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -2.0, 2.0);
    problem->add(SHOT::Variables({ x, y, z }));

    auto number = [](double value) { return std::make_shared<SHOT::ExpressionConstant>(value); };
    auto variable = [](SHOT::VariablePtr V) { return std::make_shared<SHOT::ExpressionVariable>(V); };
    auto times = [&](double coefficient, SHOT::VariablePtr V)
    { return std::make_shared<SHOT::ExpressionProduct>(number(coefficient), variable(V)); };
    auto sum = [](SHOT::NonlinearExpressionPtr first, SHOT::NonlinearExpressionPtr second)
    { return std::make_shared<SHOT::ExpressionSum>(first, second); };
    auto log = [](SHOT::NonlinearExpressionPtr argument) { return std::make_shared<SHOT::ExpressionLog>(argument); };
    auto divide = [](SHOT::NonlinearExpressionPtr nominator, SHOT::NonlinearExpressionPtr denominator)
    { return std::make_shared<SHOT::ExpressionDivide>(nominator, denominator); };
    auto power = [&](SHOT::NonlinearExpressionPtr base, double exponent)
    { return std::make_shared<SHOT::ExpressionPower>(base, number(exponent)); };
    auto product
        = [](SHOT::NonlinearExpressions factors) { return std::make_shared<SHOT::ExpressionProduct>(factors); };

    struct Case
    {
        std::string description;
        SHOT::NonlinearExpressionPtr expression;
        SHOT::E_Convexity expected;
    };

    std::vector<Case> cases = {
        // x * log(a + b*x) with a >= 0 is convex for b > 0 and concave for b < 0
        { "x*log(0.13 + 13217.5*x) + 2*x*log(1 + x)",
            sum(product({ variable(x), log(sum(number(0.13), times(13217.5, x))) }),
                product({ number(2.0), variable(x), log(sum(number(1.0), variable(x))) })),
            SHOT::E_Convexity::Convex },
        { "x*log(x)", product({ variable(x), log(variable(x)) }), SHOT::E_Convexity::Convex },
        { "x*log((1e-20 + x)/0.05)",
            product({ variable(x), log(divide(sum(number(1e-20), variable(x)), number(0.05))) }),
            SHOT::E_Convexity::Convex },
        { "-3*x*log(1 + 2*x)", product({ number(-3.0), variable(x), log(sum(number(1.0), times(2.0, x))) }),
            SHOT::E_Convexity::Concave },
        { "x*log(20 - x)", product({ variable(x), log(sum(number(20.0), times(-1.0, x))) }),
            SHOT::E_Convexity::Concave },
        // The second derivative (x - 2)/(x - 1)^2 changes sign
        { "x*log(-1 + x)", product({ variable(x), log(sum(number(-1.0), variable(x))) }), SHOT::E_Convexity::Unknown },
        { "y*log(1 + x)", product({ variable(y), log(sum(number(1.0), variable(x))) }), SHOT::E_Convexity::Unknown },
        // The relative entropy x * log(x/h) is convex and x * log(h/x) concave for affine h > 0
        { "x*log(x/y) + 2*x*log(x/(3*x + y + 1))",
            sum(product({ variable(x), log(divide(variable(x), variable(y))) }),
                product({ number(2.0), variable(x),
                    log(divide(variable(x), sum(times(3.0, x), sum(variable(y), number(1.0))))) })),
            SHOT::E_Convexity::Convex },
        { "x*log((40 - x)/x) + x*log(y/x)",
            sum(product({ variable(x), log(divide(sum(number(40.0), times(-1.0, x)), variable(x))) }),
                product({ variable(x), log(divide(variable(y), variable(x))) })),
            SHOT::E_Convexity::Concave },
        { "-0.5*x*log(y/x)", product({ number(-0.5), variable(x), log(divide(variable(y), variable(x))) }),
            SHOT::E_Convexity::Convex },
        // u * log(a + b*u) and the relative entropy u * log(u/h) for an affine function u
        { "(x + 2*y)*log(3*x + 6*y) + 2*(x + y)*log((x + y)/y)",
            sum(product({ sum(variable(x), times(2.0, y)), log(sum(times(3.0, x), times(6.0, y))) }),
                product({ number(2.0), sum(variable(x), variable(y)),
                    log(divide(sum(variable(x), variable(y)), variable(y))) })),
            SHOT::E_Convexity::Convex },
        { "(x + 2*y)*log((40 - x - 2*y)/(x + 2*y))",
            product({ sum(variable(x), times(2.0, y)),
                log(divide(sum(number(40.0), sum(times(-1.0, x), times(-2.0, y))), sum(variable(x), times(2.0, y)))) }),
            SHOT::E_Convexity::Concave },
        // The Hessian of (x + 2*y) * log(1 + x) has the determinant -4/(1 + x)^2
        { "(x + 2*y)*log(1 + x)", product({ sum(variable(x), times(2.0, y)), log(sum(number(1.0), variable(x))) }),
            SHOT::E_Convexity::Unknown },
        // The logarithm of a product of powers of nonnegative concave functions is concave
        { "log(x*y) + 2*log(x^2*sqrt(20 - x - y))",
            sum(log(product({ variable(x), variable(y) })),
                product({ number(2.0),
                    log(product({ std::make_shared<SHOT::ExpressionSquare>(variable(x)),
                        std::make_shared<SHOT::ExpressionSquareRoot>(
                            sum(number(20.0), sum(times(-1.0, x), times(-1.0, y)))) })) })),
            SHOT::E_Convexity::Concave },
        { "-log(x*y)", product({ number(-1.0), log(product({ variable(x), variable(y) })) }),
            SHOT::E_Convexity::Convex },
        { "log(x*(y - 3))", log(product({ variable(x), sum(variable(y), number(-3.0)) })), SHOT::E_Convexity::Unknown },
        // Products of powers of nonnegative concave functions with degree at most one, e.g., geometric means, are
        // concave, and their powers with negative exponents are convex
        { "sqrt((20 - x)*y) + (x*y)^0.5",
            sum(std::make_shared<SHOT::ExpressionSquareRoot>(
                    product({ sum(number(20.0), times(-1.0, x)), variable(y) })),
                power(product({ variable(x), variable(y) }), 0.5)),
            SHOT::E_Convexity::Concave },
        { "x^0.3*y^0.7", product({ power(variable(x), 0.3), power(variable(y), 0.7) }), SHOT::E_Convexity::Concave },
        { "1200/(1.67*sqrt((20 - x)*(10 - y)) - 0.4*x + 258)^0.6 + (x*y)^-0.5",
            sum(divide(number(1200.0),
                    power(sum(product({ number(1.67),
                                  std::make_shared<SHOT::ExpressionSquareRoot>(product(
                                      { sum(number(20.0), times(-1.0, x)), sum(number(10.0), times(-1.0, y)) })) }),
                              sum(times(-0.4, x), number(258.0))),
                        0.6)),
                power(product({ variable(x), variable(y) }), -0.5)),
            SHOT::E_Convexity::Convex },
        { "(800/(1.67*sqrt((20 - x)*(10 - y)) - 0.4*x + 258))^0.6",
            power(divide(number(800.0),
                      sum(product({ number(1.67),
                              std::make_shared<SHOT::ExpressionSquareRoot>(
                                  product({ sum(number(20.0), times(-1.0, x)), sum(number(10.0), times(-1.0, y)) })) }),
                          sum(times(-0.4, x), number(258.0)))),
                0.6),
            SHOT::E_Convexity::Convex },
        { "(800/(x*y))^0.6 + (1/(x*y))^2",
            sum(power(divide(number(800.0), product({ variable(x), variable(y) })), 0.6),
                power(std::make_shared<SHOT::ExpressionInvert>(product({ variable(x), variable(y) })), 2.0)),
            SHOT::E_Convexity::Convex },
        { "(2/(x*y))^-0.5 + (1/(x*y))^-0.25",
            sum(power(divide(number(2.0), product({ variable(x), variable(y) })), -0.5),
                power(std::make_shared<SHOT::ExpressionInvert>(product({ variable(x), variable(y) })), -0.25)),
            SHOT::E_Convexity::Concave },
        // A negative power p of a sum of terms c / h with concave products of powers h is concave if -p times the
        // degree of each h is at most one, as the constant elasticity of substitution function
        { "(0.8*x^-0.5 + 0.3*x^-0.25*y^-0.25)^-2 + (0.6 + 2/(x*y))^-0.5",
            sum(power(sum(product({ number(0.8), power(variable(x), -0.5) }),
                          product({ number(0.3), power(variable(x), -0.25), power(variable(y), -0.25) })),
                    -2.0),
                power(sum(number(0.6), divide(number(2.0), product({ variable(x), variable(y) }))), -0.5)),
            SHOT::E_Convexity::Concave },
        // A negative power of a positive concave or a negative convex function is convex, but a negative power of a
        // positive convex function, e.g., 1/(1 + z^2), which has inflection points, is neither convex nor concave
        { "(20 - x)^-1 + (20 - x - y)^-2 + (z - 3)^-2",
            sum(power(sum(number(20.0), times(-1.0, x)), -1.0),
                sum(power(sum(number(20.0), sum(times(-1.0, x), times(-1.0, y))), -2.0),
                    power(sum(variable(z), number(-3.0)), -2.0))),
            SHOT::E_Convexity::Convex },
        { "(1 + z^2)^-1", power(sum(number(1.0), std::make_shared<SHOT::ExpressionSquare>(variable(z))), -1.0),
            SHOT::E_Convexity::Unknown },
        { "(1 + z^2)^-2", power(sum(number(1.0), std::make_shared<SHOT::ExpressionSquare>(variable(z))), -2.0),
            SHOT::E_Convexity::Unknown },
        { "(-1 - z^2)^-2",
            power(sum(number(-1.0), product({ number(-1.0), std::make_shared<SHOT::ExpressionSquare>(variable(z)) })),
                -2.0),
            SHOT::E_Convexity::Unknown },
        { "(1 + z^2)^-0.5", power(sum(number(1.0), std::make_shared<SHOT::ExpressionSquare>(variable(z))), -0.5),
            SHOT::E_Convexity::Unknown },
        { "(1/(x*y))^-1", power(std::make_shared<SHOT::ExpressionInvert>(product({ variable(x), variable(y) })), -1.0),
            SHOT::E_Convexity::Unknown },
        // (1/x + 1/y)^-2 is the square of half the harmonic mean, and z may be negative in (1/x + 1/z)^-0.5
        { "(x^-1 + y^-1)^-2", power(sum(power(variable(x), -1.0), power(variable(y), -1.0)), -2.0),
            SHOT::E_Convexity::Unknown },
        { "(x^-1 + z^-1)^-0.5", power(sum(power(variable(x), -1.0), power(variable(z), -1.0)), -0.5),
            SHOT::E_Convexity::Unknown },
        { "x^0.6*y^0.6", product({ power(variable(x), 0.6), power(variable(y), 0.6) }), SHOT::E_Convexity::Unknown },
        { "(x*y)^2", power(product({ variable(x), variable(y) }), 2.0), SHOT::E_Convexity::Unknown },
        { "sqrt(x*y*(20 - x))",
            std::make_shared<SHOT::ExpressionSquareRoot>(
                product({ variable(x), variable(y), sum(number(20.0), times(-1.0, x)) })),
            SHOT::E_Convexity::Unknown },
        // x * log(x/y^2) has an indefinite Hessian, and x * log(x/(y - 3)) a denominator whose bounds contain zero
        { "x*log(x/y^2)",
            product({ variable(x), log(divide(variable(x), std::make_shared<SHOT::ExpressionSquare>(variable(y)))) }),
            SHOT::E_Convexity::Unknown },
        { "x*log(x/(y - 3))", product({ variable(x), log(divide(variable(x), sum(variable(y), number(-3.0)))) }),
            SHOT::E_Convexity::Unknown },
    };

    for(auto& C : cases)
    {
        auto convexity = C.expression->getConvexity();

        // Unknown and nonconvex both mean that the expression is neither convex nor concave
        bool isAsExpected = (C.expected == SHOT::E_Convexity::Unknown)
            ? (convexity != SHOT::E_Convexity::Convex && convexity != SHOT::E_Convexity::Concave
                  && convexity != SHOT::E_Convexity::Linear)
            : (convexity == C.expected);

        if(!isAsExpected)
        {
            std::cout << "  FAILED: " << C.description << " has the convexity " << (int)convexity << ", expected "
                      << (int)C.expected << ".\n";
            passed = false;
        }
        else
        {
            std::cout << "  " << C.description << " classified as expected.\n";
        }
    }

    // A product of an affine sum and a logarithm, u * log(u) with two copies of u as from a modeling system, is not
    // multiplied out by the simplification in finalize(), since the terms 3*x*log(u) and 6*y*log(u) are not convex
    auto objective = std::make_shared<SHOT::NonlinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
    objective->add(sum(product({ log(sum(times(3.0, x), times(6.0, y))), sum(times(3.0, x), times(6.0, y)) }),
        product({ number(2.0), variable(x), log(sum(number(1.0), variable(x))) })));
    problem->add(objective);

    auto constraint = std::make_shared<SHOT::NonlinearConstraint>("relative_entropy",
        product({ sum(variable(x), variable(y)), log(divide(sum(variable(x), variable(y)), variable(y))) }),
        SHOT_DBL_MIN, 5.0);
    problem->add(constraint);
    problem->finalize();

    if(problem->objectiveFunction->properties.convexity != SHOT::E_Convexity::Convex)
    {
        std::cout << "  FAILED: the objective " << problem->objectiveFunction << " has the convexity "
                  << (int)problem->objectiveFunction->properties.convexity << " after finalize().\n";
        passed = false;
    }

    if(constraint->properties.convexity != SHOT::E_Convexity::Convex)
    {
        std::cout << "  FAILED: the constraint " << constraint << " has the convexity "
                  << (int)constraint->properties.convexity << " after finalize().\n";
        passed = false;
    }

    return passed;
}

bool ModelTestLargeQuadraticConvexity()
{
    // Quadratic terms with more than QuadraticTerms::maximumSizeForDenseConvexityCheck variables are checked for
    // convexity with sparse LDL factorizations of A + tI and -A + tI instead of the dense eigenvalue computation,
    // which takes O(n^3) time. The terms are sums of (x_i - x_j)^2 over the edges of a graph, whose matrix (a graph
    // Laplacian) is positive semidefinite and singular, with changes that make it definite, indefinite or negative
    // semidefinite. The graph is a 12 x 12 grid, whose matrix is sparse, and a complete graph on 120 vertices, whose
    // matrix is dense and is factorized with dense matrices.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<SHOT::Problem>(env);

    const int m = 12;
    SHOT::Variables variables;

    for(int k = 0; k < m * m; k++)
        variables.push_back(
            std::make_shared<SHOT::Variable>("x" + std::to_string(k), SHOT::E_VariableType::Real, -1.0, 1.0));

    problem->add(variables);

    std::vector<std::pair<int, int>> gridEdges;

    for(int i = 0; i < m; i++)
    {
        for(int j = 0; j < m; j++)
        {
            int k = i * m + j;

            if(i + 1 < m)
                gridEdges.emplace_back(k, k + m);

            if(j + 1 < m)
                gridEdges.emplace_back(k, k + 1);
        }
    }

    const int completeGraphSize = 120;
    std::vector<std::pair<int, int>> completeEdges;

    for(int k = 0; k < completeGraphSize; k++)
    {
        for(int other = k + 1; other < completeGraphSize; other++)
            completeEdges.emplace_back(k, other);
    }

    // The sign times the sum of the squared differences over the edges, plus the extra square diagonal * x0^2
    auto createTerms = [&](const std::vector<std::pair<int, int>>& edges, double sign, double diagonal)
    {
        std::vector<SHOT::QuadraticTermPtr> terms;

        for(auto& [k, other] : edges)
        {
            terms.push_back(std::make_shared<SHOT::QuadraticTerm>(sign, variables[k], variables[k]));
            terms.push_back(std::make_shared<SHOT::QuadraticTerm>(-2.0 * sign, variables[k], variables[other]));
            terms.push_back(std::make_shared<SHOT::QuadraticTerm>(sign, variables[other], variables[other]));
        }

        if(diagonal != 0.0)
            terms.push_back(std::make_shared<SHOT::QuadraticTerm>(diagonal, variables[0], variables[0]));

        auto quadraticTerms = std::make_shared<SHOT::QuadraticTerms>(terms);
        quadraticTerms->takeOwnership(problem);
        return (quadraticTerms);
    };

    struct Case
    {
        std::string description;
        double sign;
        double diagonal;
        SHOT::E_Convexity expected;
        bool isSingular;
        bool expectNonnegativeMinimum;
    };

    std::vector<Case> cases = { { "the Laplacian", 1.0, 0.0, SHOT::E_Convexity::Convex, true, false },
        { "the Laplacian + 0.1 x0^2", 1.0, 0.1, SHOT::E_Convexity::Convex, false, true },
        { "-(the Laplacian)", -1.0, 0.0, SHOT::E_Convexity::Concave, true, false },
        { "the Laplacian - 0.5 x0^2", 1.0, -0.5, SHOT::E_Convexity::Nonconvex, false, false } };

    for(auto& [graph, edges] : std::vector<std::pair<std::string, std::vector<std::pair<int, int>>>> {
            { "grid", gridEdges }, { "complete graph", completeEdges } })
    {
        for(auto& C : cases)
        {
            auto terms = createTerms(edges, C.sign, C.diagonal);
            auto convexity = terms->getConvexity();

            // A singular matrix has a smallest eigenvalue that is zero up to rounding, which is not reported as
            // nonnegative by the sparse factorization, as by the dense eigenvalue computation. The dense
            // factorization can succeed or fail on the rounding, so the bound is only checked for the sparse one.
            bool checkMinimum = !C.isSingular || graph == "grid";

            bool isAsExpected = (convexity == C.expected)
                && (terms->minEigenValueWithinTolerance == (C.expected == SHOT::E_Convexity::Convex))
                && (terms->maxEigenValueWithinTolerance == (C.expected == SHOT::E_Convexity::Concave))
                && (!checkMinimum || (terms->minEigenValue >= 0.0) == C.expectNonnegativeMinimum);

            if(!isAsExpected)
            {
                std::cout << "  FAILED: " << C.description << " of the " << graph << " has the convexity "
                          << (int)convexity << " and the smallest eigenvalue bound " << terms->minEigenValue << ".\n";
                passed = false;
            }
            else
            {
                std::cout << "  The convexity of " << C.description << " of the " << graph << " is as expected.\n";
            }
        }
    }

    // The eigenvalues are computed on demand, e.g., for the eigenvalue decomposition
    auto terms = createTerms(gridEdges, 1.0, -0.5);
    terms->getConvexity();
    terms->computeEigenvectors();

    if(terms->matrixData->eigenvalues.size() != m * m || !(terms->matrixData->eigenvalues.minCoeff() < -1e-5)
        || !(terms->matrixData->eigenvalues.maxCoeff() > 1e-5))
    {
        std::cout << "  FAILED: the eigenvalues computed on demand are wrong.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestStartingPointAndInfiniteObjective()
{
    // Four points on the unit sphere with the smallest sum of 1/|p_i - p_j|, whose optimum is the tetrahedron with
    // 6/sqrt(8/3) = 3.674234. The objective is infinite where two points coincide, e.g. in the first solution of the
    // dual problem, which was accepted as a primal solution with an infinite objective, and in which no cut could be
    // generated. A given starting point that is not feasible is solved from with the NLP solver before the first
    // dual problem.
    // Whether the exact Hessian of the objective is calculated densely, which decides whether Ipopt uses a
    // limited-memory approximation by default, is checked on larger objectives.

    bool passed = true;

    auto createProblem = [](SHOT::EnvironmentPtr env, int numberOfPoints, bool allPairs)
    {
        auto problem = std::make_shared<SHOT::Problem>(env);
        std::vector<std::array<SHOT::VariablePtr, 3>> points;

        for(int i = 0; i < numberOfPoints; i++)
        {
            std::array<SHOT::VariablePtr, 3> point;

            for(int k = 0; k < 3; k++)
            {
                point[k] = std::make_shared<SHOT::Variable>(
                    "p" + std::to_string(i) + "_" + std::to_string(k), SHOT::E_VariableType::Real, -1.0, 1.0);
                problem->add(point[k]);
            }

            points.push_back(point);
        }

        SHOT::NonlinearExpressions terms;

        for(int i = 0; i < numberOfPoints; i++)
        {
            for(int j = i + 1; j < numberOfPoints; j++)
            {
                if(!allPairs && j != i + 1)
                    continue;

                SHOT::NonlinearExpressions squares;

                for(int k = 0; k < 3; k++)
                    squares.push_back(std::make_shared<SHOT::ExpressionSquare>(
                        std::make_shared<SHOT::ExpressionSum>(std::make_shared<SHOT::ExpressionVariable>(points[i][k]),
                            std::make_shared<SHOT::ExpressionNegate>(
                                std::make_shared<SHOT::ExpressionVariable>(points[j][k])))));

                terms.push_back(std::make_shared<SHOT::ExpressionInvert>(
                    std::make_shared<SHOT::ExpressionSquareRoot>(std::make_shared<SHOT::ExpressionSum>(squares))));
            }
        }

        auto objective
            = std::make_shared<SHOT::NonlinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::ExpressionSum>(terms));
        problem->add(objective);

        for(int i = 0; i < numberOfPoints; i++)
        {
            auto sphere = std::make_shared<SHOT::QuadraticConstraint>("sphere" + std::to_string(i), 1.0, 1.0);

            for(int k = 0; k < 3; k++)
                sphere->add(std::make_shared<SHOT::QuadraticTerm>(1.0, points[i][k], points[i][k]));

            problem->add(sphere);
        }

        problem->finalize();
        return (problem);
    };

#ifdef HAS_IPOPT
    for(bool useStartingPoint : { true, false })
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 20.0);
        solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(SHOT::ES_PrimalNLPSolver::Ipopt));
        solver->updateSetting("Primal.FixedInteger.UseStartingPoint", true);

        if(!solver->setProblem(createProblem(solver->getEnvironment(), 4, true)))
        {
            std::cout << "  FAILED: the problem could not be set.\n";
            return (false);
        }

        // The unit vectors e1, e2, e3 and -e1 scaled by 1.2, outside the sphere, so that the point is not a primal
        // solution and the NLP problem is solved from it
        if(useStartingPoint)
        {
            SHOT::VectorDouble startingPoint = { 1.2, 0.0, 0.0, 0.0, 1.2, 0.0, 0.0, 0.0, 1.2, -1.2, 0.0, 0.0 };
            solver->getEnvironment()->primalSolver->addPrimalSolutionCandidate(
                startingPoint, SHOT::E_PrimalSolutionSource::ExternalPrimalSolution, 0);
        }

        if(!solver->solveProblem())
        {
            std::cout << "  FAILED: the problem could not be solved.\n";
            passed = false;
            continue;
        }

        for(auto& S : solver->getPrimalSolutions())
        {
            if(!std::isfinite(S.objValue))
            {
                std::cout << "  FAILED: a primal solution has the objective " << S.objValue << ".\n";
                passed = false;
            }
        }

        if(useStartingPoint && !(std::abs(solver->getPrimalBound() - 3.674234) < 1e-3))
        {
            std::cout << "  FAILED: the primal bound from the starting point is " << solver->getPrimalBound()
                      << ", expected 3.674234.\n";
            passed = false;
        }

        std::cout << "  Solved " << (useStartingPoint ? "with" : "without") << " a starting point, primal bound "
                  << solver->getPrimalBound() << ".\n";
    }
#endif

    // 70 points coupled pairwise give a dense Hessian in 210 variables, a chain of them a sparse one, and 3 points
    // too few variables to be considered expensive
    struct DenseCase
    {
        int numberOfPoints;
        bool allPairs;
        bool expectDense;
    };

    for(auto& C : std::vector<DenseCase> { { 70, true, true }, { 70, false, false }, { 3, true, false } })
    {
        auto solver = createTestSolver();
        auto problem = createProblem(solver->getEnvironment(), C.numberOfPoints, C.allPairs);
        auto objective = std::dynamic_pointer_cast<SHOT::NonlinearObjectiveFunction>(problem->objectiveFunction);

        if(!objective || objective->isHessianCalculatedDensely() != C.expectDense)
        {
            std::cout << "  FAILED: the Hessian for " << C.numberOfPoints << " points"
                      << (C.allPairs ? " coupled pairwise" : " in a chain") << " is not classified as "
                      << (C.expectDense ? "dense" : "sparse") << ".\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestPolishFromSeveralPoints()
{
    // The final NLP problem is solved from the first solutions of the last Primal.PolishSolution.NumberOfPoints
    // iterations of the dual problem that have solutions, and from the best primal solution unless it is the same point
    // as one of these, and not at all if it is zero. Without a starting point, and without the NLP problems during the
    // search (Primal.FixedInteger.Use), the polish is the only NLP problem solved for a continuous problem, so the NLP
    // solutions checked as primal candidates are counted. The problem, min -x1 - ... - x5 s.t. exp(x1) + ... + exp(x5)
    // <= 10 and x1^2 + x2^2 >= 0.01, needs several iterations of cutting planes. The second constraint makes it
    // nonconvex, since convex continuous problems are not polished, but is not active near the optimum x_i = ln 2, with
    // the objective -5 ln 2, so the NLP problem is solved from every point.

    bool passed = true;

#ifdef HAS_IPOPT
    const int numberOfVariables = 5;

    for(int numberOfPoints : { 0, 1, 3, 5 })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 20.0);
        solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(SHOT::ES_PrimalNLPSolver::Ipopt));
        solver->updateSetting("Primal.PolishSolution.NumberOfPoints", numberOfPoints);
        // The primal bound is checked to 1e-4, so a solution from the search that fulfils the constraints exactly must
        // not be reported instead of the polished one, which the NLP solver gives with an error of about 6e-8, since
        // the objective values are within the default gap tolerances
        solver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-5);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-5);
        // The polish does not solve the NLP problem twice from the same point, so the best primal solution is only one
        // more point if it is not one of the dual solutions. The dual solutions violate the nonlinear constraint by
        // about 1e-6 to 1e-5, so with the default tolerance it depends on the MIP solver whether the best primal
        // solution is one of them. With this tolerance, it is always a solution of the line search or the NLP solver.
        solver->updateSetting("Primal.Tolerance.NonlinearConstraint", 1e-7);
        // The final reduction cut continues the search while the objective gap is open, e.g., with a MIP solver
        // without quadratic constraints, and the solution is then polished again
        solver->updateSetting("Dual.ReductionCut.Use", false);
        solver->updateSetting("Primal.FixedInteger.Use", false);
        solver->updateSetting("Primal.FixedInteger.SourceProblem",
            static_cast<int>(SHOT::ES_PrimalNLPProblemSource::ReformulatedProblem));

        auto problem = std::make_shared<SHOT::Problem>(env);
        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        auto constraint = std::make_shared<SHOT::NonlinearConstraint>("c", SHOT_DBL_MIN, 10.0);
        SHOT::NonlinearExpressions exponentials;

        for(int i = 0; i < numberOfVariables; i++)
        {
            auto x = std::make_shared<SHOT::Variable>("x" + std::to_string(i), SHOT::E_VariableType::Real, -5.0, 5.0);
            problem->add(x);
            objective->add(std::make_shared<SHOT::LinearTerm>(-1.0, x));
            exponentials.push_back(
                std::make_shared<SHOT::ExpressionExp>(std::make_shared<SHOT::ExpressionVariable>(x)));
        }

        constraint->add(std::make_shared<SHOT::ExpressionSum>(exponentials));
        problem->add(objective);
        problem->add(constraint);

        // Excludes a small ball around the origin, far from the optimum, so that the problem is nonconvex: convex
        // continuous problems are not polished
        auto nonconvexConstraint = std::make_shared<SHOT::QuadraticConstraint>("nc", SHOT_DBL_MIN, -0.01);

        for(int i = 0; i < 2; i++)
        {
            auto x = problem->getVariable(i);
            nonconvexConstraint->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, x, x));
        }

        problem->add(nonconvexConstraint);
        problem->finalize();

        int numberOfNLPSolutions = 0;

        solver->registerCallback<SHOT::PrimalCandidateCheckContext>(
            [&numberOfNLPSolutions](SHOT::PrimalCandidateCheckContext& context)
            {
                if(context.getSource() == SHOT::E_PrimalSolutionSource::NLPFixedIntegers)
                    numberOfNLPSolutions++;
            });

        // The polish is the only source of NLP solutions, so the last incumbent from another source is the best primal
        // solution when the polish starts
        bool hasPrimalSolutionBeforePolish = false;
        SHOT::VectorDouble primalPointBeforePolish;

        solver->registerCallback<SHOT::NewPrimalSolutionContext>(
            [&hasPrimalSolutionBeforePolish, &primalPointBeforePolish](SHOT::NewPrimalSolutionContext& context)
            {
                if(context.isIncumbent() && context.getSource() != SHOT::E_PrimalSolutionSource::NLPFixedIntegers)
                {
                    hasPrimalSolutionBeforePolish = true;
                    primalPointBeforePolish = context.getPoint();
                }
            });

        if(!solver->setProblem(problem) || !solver->solveProblem())
        {
            std::cout << "  FAILED: the problem could not be solved with " << numberOfPoints << " points.\n";
            passed = false;
            continue;
        }

        // The run must have enough iterations with solutions for every point to be used
        int numberOfIterationsWithSolutions = 0;

        for(auto& I : env->results->iterations)
            if(!I->solutionPoints.empty())
                numberOfIterationsWithSolutions++;

        int expected = std::min(numberOfPoints, numberOfIterationsWithSolutions);

        // The best primal solution is one more point to start from, unless it is the same point as the first solution
        // of one of these iterations, e.g., a solution of the dual problem that fulfils the nonlinear constraints. The
        // points of the dual problem can have more variables than the primal solution, so only these are compared.
        bool isPrimalPointADualPoint = false;
        int numberOfDualPoints = 0;

        for(auto it = env->results->iterations.rbegin();
            it != env->results->iterations.rend() && numberOfDualPoints < numberOfPoints; ++it)
        {
            if((*it)->solutionPoints.empty())
                continue;

            numberOfDualPoints++;
            auto& dualPoint = (*it)->solutionPoints.at(0).point;

            if(dualPoint.size() < primalPointBeforePolish.size())
                continue;

            bool isSamePoint = true;

            for(size_t i = 0; i < primalPointBeforePolish.size(); i++)
            {
                if(std::abs(dualPoint[i] - primalPointBeforePolish[i])
                    > 1e-10 * (1.0 + std::abs(primalPointBeforePolish[i])))
                {
                    isSamePoint = false;
                    break;
                }
            }

            if(isSamePoint)
            {
                isPrimalPointADualPoint = true;
                break;
            }
        }

        if(numberOfPoints > 0 && hasPrimalSolutionBeforePolish && !isPrimalPointADualPoint)
            expected++;

        if(numberOfIterationsWithSolutions < numberOfPoints)
        {
            std::cout << "  FAILED: only " << numberOfIterationsWithSolutions
                      << " iterations have solutions, the test needs " << numberOfPoints << ".\n";
            passed = false;
        }

        if(numberOfNLPSolutions != expected)
        {
            std::cout << "  FAILED: " << numberOfNLPSolutions << " NLP solutions with " << numberOfPoints
                      << " points, expected " << expected << ".\n";
            passed = false;
        }

        // Without the polish, the primal solution only comes from the search, which need not reach the optimum
        if(numberOfPoints > 0 && !(std::abs(solver->getPrimalBound() + numberOfVariables * std::log(2.0)) < 1e-4))
        {
            std::cout << "  FAILED: the primal bound is " << solver->getPrimalBound() << " with " << numberOfPoints
                      << " points, expected " << -numberOfVariables * std::log(2.0) << ".\n";
            passed = false;
        }

        std::cout << "  " << numberOfPoints << " points: " << numberOfNLPSolutions << " NLP solutions in "
                  << numberOfIterationsWithSolutions << " iterations with solutions"
                  << (isPrimalPointADualPoint ? ", the primal solution is a dual solution" : "") << ", primal bound "
                  << solver->getPrimalBound() << ".\n";
    }

    // The polish also starts from the best primal solution. In nlp_009_010, max min(0.75 + (x - 0.5)^3,
    // 0.75 - (x - 0.5)^2) with a free x, the dual problem is unbounded and its points have e.g. x = 1e14, where the NLP
    // solver fails, while the starting point x = 0 of the model, with the objective 0.5, leads to the optimum 0.75.
    std::vector<SHOT::ES_MIPSolver> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    mipSolvers.push_back(SHOT::ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    mipSolvers.push_back(SHOT::ES_MIPSolver::Highs);
#endif

    for(auto mipSolver : mipSolvers)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 20.0);
        solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(SHOT::ES_PrimalNLPSolver::Ipopt));

        if(!solver->setProblem("data/instances/minlp_tests_jl/nlp_009_010.jl.nl") || !solver->solveProblem())
        {
            std::cout << "  FAILED: nlp_009_010 could not be solved with MIP solver " << (int)mipSolver << ".\n";
            passed = false;
            continue;
        }

        if(!(std::abs(solver->getPrimalBound() - 0.75) < 1e-5))
        {
            std::cout << "  FAILED: nlp_009_010 has the primal bound " << solver->getPrimalBound()
                      << " with MIP solver " << (int)mipSolver << ", expected 0.75.\n";
            passed = false;
            continue;
        }

        std::cout << "  nlp_009_010 polished to 0.75 with MIP solver " << (int)mipSolver << ".\n";
    }
#endif

    return passed;
}

bool ModelTestNestedAbsoluteValues()
{
    // max and min of more than two arguments are nested absolute values, e.g. max(a, b, c) = max(max(a, b), c), whose
    // inner absolute value occurs with both signs in the constraints defining the outer one. In a convex position,
    // e.g. max(...) <= c, the inner one is still pushed down by the optimum and needs no binary. An absolute value
    // that only occurs in the argument of another, as |y| in |x - |y|| <= 1, is not: without w <= |y|, any y with
    // |y| <= x + 1 would be feasible.

    bool passed = true;

    auto variable = [](SHOT::VariablePtr V) { return (std::make_shared<SHOT::ExpressionVariable>(V)); };
    auto constant = [](double value) { return (std::make_shared<SHOT::ExpressionConstant>(value)); };

    struct Case
    {
        std::string description;
        double expectedObjective;
        int expectedBinaries;
    };

    std::vector<Case> cases = { { "max x + 2y + 3w s.t. max(x, y, w, 0.5x + 1) <= 1.5, min(x, y, w) >= -1", 8.5, 0 },
        { "min z s.t. |x - |y|| <= 1, z >= y, z >= -y, x in [2, 3]", 1.0, 1 } };

    for(int number = 0; number < (int)cases.size(); number++)
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 30.0);

        auto problem = std::make_shared<SHOT::Problem>(env);
        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>();

        if(number == 0)
        {
            auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, -2.0, 2.0);
            auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -2.0, 2.0);
            auto w = std::make_shared<SHOT::Variable>("w", SHOT::E_VariableType::Real, -2.0, 2.0);
            problem->add(SHOT::Variables { x, y, w });

            objective->direction = SHOT::E_ObjectiveFunctionDirection::Maximize;
            objective->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
            objective->add(std::make_shared<SHOT::LinearTerm>(2.0, y));
            objective->add(std::make_shared<SHOT::LinearTerm>(3.0, w));

            auto maximum = std::make_shared<SHOT::NonlinearConstraint>("e1", SHOT_DBL_MIN, 1.5);
            maximum->add(SHOT::createMaximum({ variable(x), variable(y), variable(w),
                std::make_shared<SHOT::ExpressionSum>(
                    std::make_shared<SHOT::ExpressionProduct>(constant(0.5), variable(x)), constant(1.0)) }));
            problem->add(maximum);

            auto minimum = std::make_shared<SHOT::NonlinearConstraint>("e2", -1.0, SHOT_DBL_MAX);
            minimum->add(SHOT::createMinimum({ variable(x), variable(y), variable(w) }));
            problem->add(minimum);
        }
        else
        {
            auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 2.0, 3.0);
            auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, -3.0, 3.0);
            auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, -5.0, 5.0);
            problem->add(SHOT::Variables { x, y, z });

            objective->direction = SHOT::E_ObjectiveFunctionDirection::Minimize;
            objective->add(std::make_shared<SHOT::LinearTerm>(1.0, z));

            auto nested = std::make_shared<SHOT::NonlinearConstraint>("e1", SHOT_DBL_MIN, 1.0);
            nested->add(std::make_shared<SHOT::ExpressionAbs>(std::make_shared<SHOT::ExpressionSum>(variable(x),
                std::make_shared<SHOT::ExpressionNegate>(std::make_shared<SHOT::ExpressionAbs>(variable(y))))));
            problem->add(nested);

            for(double sign : { 1.0, -1.0 })
            {
                auto bound = std::make_shared<SHOT::LinearConstraint>(sign > 0 ? "e2" : "e3", SHOT_DBL_MIN, 0.0);
                bound->add(std::make_shared<SHOT::LinearTerm>(sign, y));
                bound->add(std::make_shared<SHOT::LinearTerm>(-1.0, z));
                problem->add(bound);
            }
        }

        problem->add(objective);
        problem->finalize();

        if(!solver->setProblem(problem) || !solver->solveProblem())
        {
            std::cout << "  FAILED: " << cases[number].description << " could not be solved.\n";
            passed = false;
            continue;
        }

        int numberOfBinaries = 0;

        for(auto& V : solver->getReformulatedProblem()->auxiliaryVariables)
            if(V->properties.auxiliaryType == SHOT::E_AuxiliaryVariableType::AbsoluteValueSign)
                numberOfBinaries++;

        double primalBound = solver->getPrimalBound();
        double dualBound = env->results->getCurrentDualBound();

        if(numberOfBinaries != cases[number].expectedBinaries
            || std::abs(primalBound - cases[number].expectedObjective) > 1e-4
            || std::abs(dualBound - cases[number].expectedObjective) > 1e-3)
        {
            std::cout << "  FAILED: " << cases[number].description << " has the bounds [" << primalBound << ", "
                      << dualBound << "] and " << numberOfBinaries << " sign binaries, expected "
                      << cases[number].expectedObjective << " and " << cases[number].expectedBinaries << ".\n";
            passed = false;
            continue;
        }

        std::cout << "  " << cases[number].description << ": as expected.\n";
    }

    return passed;
}

bool ModelTestInteriorPointNotTrusted()
{
    // When the minimax problem of the interior point search gives no usable point, a point moved toward the center of
    // the variable bounds is used, which need not fulfill the linear constraints. It was posted as a primal candidate
    // whose linear constraints were trusted, like those of a subsolver. In stockcycle (optimum 119948.7) with SHOT as
    // the NLP solver, the center of the box (x = 79.5) violates sum x <= 300 in the nested solver, was returned as its
    // solution with the objective 16468.6, and the dual bound was then set to that value. The bounds must enclose the
    // optimum.

    bool passed = true;

#ifdef HAS_HIGHS
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(SHOT::ES_MIPSolver::Highs));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    // The point is from the interior point search, so the dual bound is wrong from the start of the solution process
    solver->updateSetting("Termination.TimeLimit", 3.0);
    solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(SHOT::ES_PrimalNLPSolver::SHOT));

    if(!solver->setProblem("data/instances/MINLP-convex/stockcycle.osil") || !solver->solveProblem())
    {
        std::cout << "  FAILED: stockcycle could not be solved.\n";
        return (false);
    }

    const double optimum = 119948.6888;
    double primalBound = solver->getPrimalBound();
    double dualBound = solver->getEnvironment()->results->getGlobalDualBound();

    if(dualBound > optimum + 1e-3 * optimum || primalBound < optimum - 1e-3 * optimum)
    {
        std::cout << "  FAILED: stockcycle has the bounds [" << dualBound << ", " << primalBound
                  << "], which do not enclose the optimum " << optimum << ".\n";
        passed = false;
    }
    else
    {
        std::cout << "  stockcycle has the bounds [" << dualBound << ", " << primalBound << "].\n";
    }
#endif

    return passed;
}

bool ModelTestMergedMonomialsAndSignomials()
{
    // The monomial and signomial terms extracted from a nonlinear expression are merged when they have the same
    // factors, in any order, and a term whose coefficient becomes zero is removed. A monomial term is nonconvex
    // whatever its coefficient, so x1*x2*x3 - x3*x2*x1 kept the constraint nonlinear and nonconvex, and the
    // reformulation gave each of the two terms an auxiliary variable of its own.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);

    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.5, 2.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.5, 2.0);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.5, 2.0);
    auto x4 = std::make_shared<Variable>("x4", E_VariableType::Real, 0.5, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1.0, 1.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add(Variables({ x1, x2, x3, x4, y, b }));

    auto variable = [](VariablePtr V) { return (std::make_shared<ExpressionVariable>(V)); };
    auto constant = [](double value) { return (std::make_shared<ExpressionConstant>(value)); };

    auto product = [&](double coefficient, Variables variables)
    {
        NonlinearExpressions children { constant(coefficient) };

        for(auto& V : variables)
            children.push_back(variable(V));

        return (std::make_shared<ExpressionProduct>(children));
    };

    auto power = [&](VariablePtr V, double exponent)
    { return (std::make_shared<ExpressionPower>(variable(V), constant(exponent))); };

    // In x1*x2*x3 - x3*x2*x1 + 2*x1*x2*x4 - 2*x4*x1*x2 + x1 all the monomial terms cancel, and in
    // x1*x2*x3 + 2*x3*x1*x2 + x1*x2*x4 the first two are merged
    auto cancelled = std::make_shared<NonlinearConstraint>("cancelled", SHOT_DBL_MIN, 4.0);
    cancelled->add(std::make_shared<ExpressionSum>(NonlinearExpressions { product(1.0, { x1, x2, x3 }),
        product(-1.0, { x3, x2, x1 }), product(2.0, { x1, x2, x4 }), product(-2.0, { x4, x1, x2 }), variable(x1) }));
    problem->add(cancelled);

    auto merged = std::make_shared<NonlinearConstraint>("merged", SHOT_DBL_MIN, 4.0);
    merged->add(std::make_shared<ExpressionSum>(NonlinearExpressions {
        product(1.0, { x1, x2, x3 }), product(2.0, { x3, x1, x2 }), product(1.0, { x1, x2, x4 }) }));
    problem->add(merged);

    // x1^0.5*x2^1.5 - x2^1.5*x1^0.5 cancels, while x1^1.5*x2^0.5 and x1^0.5*x3^1.5 share variables with it but are
    // other terms
    auto signomials = std::make_shared<NonlinearConstraint>("signomials", SHOT_DBL_MIN, 4.0);
    signomials->add(std::make_shared<ExpressionSum>(
        NonlinearExpressions { std::make_shared<ExpressionProduct>(power(x1, 0.5), power(x2, 1.5)),
            std::make_shared<ExpressionProduct>(
                constant(-1.0), std::make_shared<ExpressionProduct>(power(x2, 1.5), power(x1, 0.5))),
            std::make_shared<ExpressionProduct>(power(x1, 1.5), power(x2, 0.5)),
            std::make_shared<ExpressionProduct>(power(x1, 0.5), power(x3, 1.5)) }));
    problem->add(signomials);

    // A repeated variable is a power: x1*x1*y + y*x1*x1 is the signomial term 2*x1^2*y, also with y negative, and
    // x1*x1*x1 is x1^3. A binary variable is its own power, so b*b*x3*x4 is the monomial term b*x3*x4.
    auto repeated = std::make_shared<NonlinearConstraint>("repeated", SHOT_DBL_MIN, 4.0);
    repeated->add(std::make_shared<ExpressionSum>(NonlinearExpressions { product(1.0, { x1, x1, y }),
        product(1.0, { y, x1, x1 }), product(1.0, { b, b, x3, x4 }), product(1.0, { x1, x1, x1 }) }));
    problem->add(repeated);

    // The powers of the same variable are added: x1^0.5*x1^-0.5*x2^1.5 is x2^1.5, and x3^0.5*x3^1.5 is the
    // quadratic term x3^2
    auto powers = std::make_shared<NonlinearConstraint>("powers", SHOT_DBL_MIN, 4.0);
    powers->add(std::make_shared<ExpressionSum>(NonlinearExpressions {
        std::make_shared<ExpressionProduct>(NonlinearExpressions { power(x1, 0.5), power(x1, -0.5), power(x2, 1.5) }),
        std::make_shared<ExpressionProduct>(power(x3, 0.5), power(x3, 1.5)), variable(x4) }));
    problem->add(powers);

    // Terms the constraint already has are merged with the terms extracted from its nonlinear expression, so that a
    // constraint is linear also when the terms only cancel each other then: x1*x2*x3 is a monomial term of the
    // constraint, and -x1*x2*x3 is in its nonlinear expression
    auto acrossExtractions = std::make_shared<NonlinearConstraint>("acrossextractions", SHOT_DBL_MIN, 4.0);
    acrossExtractions->add(std::make_shared<MonomialTerm>(1.0, Variables({ x1, x2, x3 })));
    acrossExtractions->add(std::make_shared<LinearTerm>(1.0, x4));
    acrossExtractions->add(product(-1.0, { x3, x2, x1 }));
    problem->add(acrossExtractions);

    // An objective function where all the nonlinear terms cancel is linear
    auto objective = std::make_shared<NonlinearObjectiveFunction>();
    objective->direction = E_ObjectiveFunctionDirection::Minimize;
    objective->add(std::make_shared<ExpressionSum>(
        NonlinearExpressions { product(3.0, { x2, x3, x4 }), product(-3.0, { x4, x3, x2 }), variable(x4) }));
    problem->add(objective);

    problem->finalize();

    auto getConstraint = [&problem](const std::string& name)
    {
        for(auto& C : problem->numericConstraints)
            if(C->name == name)
                return (C);

        return (NumericConstraintPtr());
    };

    auto cancelledAfter = getConstraint("cancelled");

    if(std::dynamic_pointer_cast<NonlinearConstraint>(cancelledAfter)
        || !std::dynamic_pointer_cast<LinearConstraint>(cancelledAfter))
    {
        std::cout << "  FAILED: the constraint whose monomial terms cancel should be linear.\n";
        passed = false;
    }

    auto mergedAfter = std::dynamic_pointer_cast<NonlinearConstraint>(getConstraint("merged"));

    if(!mergedAfter || mergedAfter->monomialTerms.size() != 2)
    {
        std::cout << "  FAILED: x1*x2*x3 + 2*x3*x1*x2 + x1*x2*x4 should have two monomial terms, it has "
                  << (mergedAfter ? (int)mergedAfter->monomialTerms.size() : -1) << ".\n";
        passed = false;
    }
    else
    {
        for(auto& T : mergedAfter->monomialTerms)
            std::cout << " " << T;

        std::cout << "\n";

        if(mergedAfter->monomialTerms[0]->coefficient != 3.0 || mergedAfter->monomialTerms[1]->coefficient != 1.0)
        {
            std::cout << "  FAILED: the merged monomial term should have the coefficient 3.\n";
            passed = false;
        }
    }

    auto signomialsAfter = std::dynamic_pointer_cast<NonlinearConstraint>(getConstraint("signomials"));

    if(!signomialsAfter || signomialsAfter->signomialTerms.size() != 2)
    {
        std::cout << "  FAILED: the signomial constraint should have two signomial terms, it has "
                  << (signomialsAfter ? (int)signomialsAfter->signomialTerms.size() : -1) << ".\n";
        passed = false;
    }
    else
    {
        for(auto& T : signomialsAfter->signomialTerms)
            std::cout << " " << T;

        std::cout << "\n";
    }

    auto repeatedAfter = std::dynamic_pointer_cast<NonlinearConstraint>(getConstraint("repeated"));

    if(!repeatedAfter || repeatedAfter->monomialTerms.size() != 1 || repeatedAfter->signomialTerms.size() != 2)
    {
        std::cout << "  FAILED: x1*x1*y + y*x1*x1 + b*b*x3*x4 + x1*x1*x1 should have one monomial and two signomial "
                  << "terms.\n";
        passed = false;
    }
    else
    {
        std::cout << " " << repeatedAfter->monomialTerms[0];

        for(auto& T : repeatedAfter->signomialTerms)
            std::cout << " " << T;

        std::cout << "\n";

        auto& firstSignomial = repeatedAfter->signomialTerms[0];

        if(repeatedAfter->monomialTerms[0]->variables.size() != 3 || firstSignomial->coefficient != 2.0
            || firstSignomial->elements.size() != 2 || repeatedAfter->signomialTerms[1]->elements.size() != 1
            || repeatedAfter->signomialTerms[1]->elements[0]->power != 3.0)
        {
            std::cout << "  FAILED: the terms should be b*x3*x4, 2*x1^2*y and x1^3.\n";
            passed = false;
        }
    }

    auto acrossExtractionsAfter = getConstraint("acrossextractions");

    if(std::dynamic_pointer_cast<NonlinearConstraint>(acrossExtractionsAfter)
        || !std::dynamic_pointer_cast<LinearConstraint>(acrossExtractionsAfter))
    {
        std::cout
            << "  FAILED: the constraint whose monomial term cancels the one of its nonlinear expression should be "
            << "linear.\n";
        passed = false;
    }

    auto powersAfter = std::dynamic_pointer_cast<NonlinearConstraint>(getConstraint("powers"));

    if(!powersAfter || powersAfter->signomialTerms.size() != 1 || powersAfter->quadraticTerms.size() != 1
        || powersAfter->signomialTerms[0]->elements.size() != 1
        || powersAfter->signomialTerms[0]->elements[0]->variable != x2)
    {
        std::cout << "  FAILED: x1^0.5*x1^-0.5*x2^1.5 + x3^0.5*x3^1.5 + x4 should have the signomial term x2^1.5 and "
                  << "the quadratic term x3^2.\n";
        passed = false;
    }

    if(problem->objectiveFunction->properties.classification > E_ObjectiveFunctionClassification::Linear)
    {
        std::cout << "  FAILED: the objective function whose monomial terms cancel should be linear.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestProductTermDerivatives()
{
    // The gradient and Hessian of the monomial and signomial terms are compared with finite differences. A repeated
    // variable, as x in x*x*y, was skipped for every factor it is in instead of once, so the gradient of x*x*y was y
    // instead of 2xy and its Hessian had no element for x^2. The Hessian of a signomial term divided the value of the
    // term by the variables, which gives NaN when a variable is zero, e.g. for x^2*y at x = 0.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5.0, 5.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -5.0, 5.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -5.0, 5.0);
    problem->add(Variables({ x, y, z }));

    auto element = [](VariablePtr V, double power) { return (std::make_shared<SignomialElement>(V, power)); };

    // The terms with integer powers are defined for all points, the others only where the variables are positive
    MonomialTerms monomials;
    monomials.push_back(std::make_shared<MonomialTerm>(2.0, Variables({ x, x, y })));
    monomials.push_back(std::make_shared<MonomialTerm>(-1.5, Variables({ x, y, z })));
    monomials.push_back(std::make_shared<MonomialTerm>(0.5, Variables({ z, x, z, z })));
    monomials.takeOwnership(problem);

    SignomialTerms integerSignomials;
    integerSignomials.push_back(
        std::make_shared<SignomialTerm>(2.0, SignomialElements({ element(x, 2.0), element(y, 1.0) })));
    integerSignomials.push_back(
        std::make_shared<SignomialTerm>(1.5, SignomialElements({ element(x, 3.0), element(z, 2.0) })));
    integerSignomials.push_back(std::make_shared<SignomialTerm>(
        -0.5, SignomialElements({ element(y, 1.0), element(x, 2.0), element(y, 1.0) })));
    integerSignomials.takeOwnership(problem);

    SignomialTerms fractionalSignomials;
    fractionalSignomials.push_back(
        std::make_shared<SignomialTerm>(3.0, SignomialElements({ element(x, 0.5), element(x, 1.5), element(y, 1.0) })));
    fractionalSignomials.push_back(std::make_shared<SignomialTerm>(
        0.7, SignomialElements({ element(x, 2.5), element(y, -1.0), element(z, 1.5) })));
    fractionalSignomials.takeOwnership(problem);

    auto compare
        = [&passed](const std::string& name, const std::function<double(const VectorDouble&)>& function,
              const SparseVariableVector& gradient, const SparseVariableMatrix& hessian, const VectorDouble& point)
    {
        const double h = 1e-4;
        int numberOfVariables = (int)point.size();

        auto shifted = [&point](int i, double hi, int j, double hj)
        {
            VectorDouble result = point;
            result[i] += hi;
            result[j] += hj;
            return (result);
        };

        for(int i = 0; i < numberOfVariables; i++)
        {
            double expected = (function(shifted(i, h, i, 0.0)) - function(shifted(i, -h, i, 0.0))) / (2.0 * h);
            double value = 0.0;

            for(auto& [V, G] : gradient)
                if(V->getIndex() == i)
                    value = G;

            if(!std::isfinite(value) || std::abs(value - expected) > 1e-5 * (1.0 + std::abs(expected)))
            {
                std::cout << "  FAILED: " << name << ": the derivative for variable " << i << " is " << value
                          << ", expected " << expected << ".\n";
                passed = false;
            }

            for(int j = i; j < numberOfVariables; j++)
            {
                double expectedSecond = (function(shifted(i, h, j, h)) - function(shifted(i, h, j, -h))
                                            - function(shifted(i, -h, j, h)) + function(shifted(i, -h, j, -h)))
                    / (4.0 * h * h);
                double valueSecond = 0.0;

                for(auto& [VP, H] : hessian)
                    if(VP.first->getIndex() == i && VP.second->getIndex() == j)
                        valueSecond += H;

                if(!std::isfinite(valueSecond)
                    || std::abs(valueSecond - expectedSecond) > 1e-4 * (1.0 + std::abs(expectedSecond)))
                {
                    std::cout << "  FAILED: " << name << ": the Hessian element (" << i << ", " << j << ") is "
                              << valueSecond << ", expected " << expectedSecond << ".\n";
                    passed = false;
                }
            }
        }
    };

    for(auto& point :
        { VectorDouble { 1.3, -0.7, 0.4 }, VectorDouble { 0.0, 0.5, -0.8 }, VectorDouble { 0.0, 0.0, 0.0 } })
    {
        compare(
            "monomials", [&monomials](const VectorDouble& P) { return (monomials.calculate(P)); },
            monomials.calculateGradient(point), monomials.calculateHessian(point), point);

        compare(
            "signomials with integer powers",
            [&integerSignomials](const VectorDouble& P) { return (integerSignomials.calculate(P)); },
            integerSignomials.calculateGradient(point), integerSignomials.calculateHessian(point), point);
    }

    VectorDouble positivePoint = { 1.3, 0.6, 0.4 };

    compare(
        "signomials with fractional powers", [&fractionalSignomials](const VectorDouble& P)
        { return (fractionalSignomials.calculate(P)); }, fractionalSignomials.calculateGradient(positivePoint),
        fractionalSignomials.calculateHessian(positivePoint), positivePoint);

    if(passed)
        std::cout << "  the gradients and Hessians equal the finite differences.\n";

    return passed;
}

bool ModelTestIntervalEvaluation()
{
    // The bounds of a constraint and of the objective function over a box must contain their values at the points of
    // the box, and equal the value when the box is a point. When the bounds cannot be calculated, e.g., when the
    // function is not defined anywhere in the box or a denominator can be zero, they are [SHOT_DBL_MIN, SHOT_DBL_MAX].

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5.0, 5.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.1, 5.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.1, 5.0);
    problem->add(Variables({ x, y, z }));

    auto element = [](VariablePtr V, double power) { return (std::make_shared<SignomialElement>(V, power)); };
    auto variable = [](VariablePtr V) { return (std::make_shared<ExpressionVariable>(V)); };

    // 2x - y + xy + 3yz + 2xyz - xz^2 + 1.5z^0.5 y + 0.5z^1.5 y^2 + exp(x)y + log(z) + sin(xz)
    auto addTerms = [&](auto& function)
    {
        function->add(std::make_shared<LinearTerm>(2.0, x));
        function->add(std::make_shared<LinearTerm>(-1.0, y));
        function->add(std::make_shared<QuadraticTerm>(1.0, x, y));
        function->add(std::make_shared<QuadraticTerm>(3.0, y, z));
        function->add(std::make_shared<MonomialTerm>(2.0, Variables({ x, y, z })));
        function->add(std::make_shared<MonomialTerm>(-1.0, Variables({ x, z, z })));
        function->add(std::make_shared<SignomialTerm>(1.5, SignomialElements({ element(z, 0.5), element(y, 1.0) })));
        function->add(std::make_shared<SignomialTerm>(0.5, SignomialElements({ element(z, 1.5), element(y, 2.0) })));
        function->add(std::make_shared<ExpressionSum>(NonlinearExpressions(
            { std::make_shared<ExpressionProduct>(std::make_shared<ExpressionExp>(variable(x)), variable(y)),
                std::make_shared<ExpressionLog>(variable(z)),
                std::make_shared<ExpressionSin>(std::make_shared<ExpressionProduct>(variable(x), variable(z))) })));
    };

    auto constraint = std::make_shared<NonlinearConstraint>("c", SHOT_DBL_MIN, 10.0);
    addTerms(constraint);
    problem->add(constraint);

    auto divideConstraint = std::make_shared<NonlinearConstraint>("divide",
        std::make_shared<ExpressionDivide>(std::make_shared<ExpressionExp>(variable(y)), variable(x)), SHOT_DBL_MIN,
        10.0);
    problem->add(divideConstraint);

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    addTerms(objective);
    problem->add(objective);

    problem->finalize();

    auto finalConstraint = getConstraintAfterFinalize(problem, "c");
    auto finalDivideConstraint = getConstraintAfterFinalize(problem, "divide");
    auto finalObjective = problem->objectiveFunction;

    auto checkContains = [&passed](const std::string& name, Interval bounds, double value)
    {
        const double tolerance = 1e-9 * (1.0 + std::abs(value));

        if(!(bounds.l() - tolerance <= value && value <= bounds.u() + tolerance))
        {
            std::cout << "  FAILED: " << name << ": the value " << value << " is not in [" << bounds.l() << ", "
                      << bounds.u() << "].\n";
            passed = false;
        }
    };

    auto checkEqual = [&passed](const std::string& name, Interval bounds, Interval expected)
    {
        if(bounds.l() != expected.l() || bounds.u() != expected.u())
        {
            std::cout << "  FAILED: " << name << ": the bounds are [" << bounds.l() << ", " << bounds.u()
                      << "], expected [" << expected.l() << ", " << expected.u() << "].\n";
            passed = false;
        }
    };

    // The bounds over the box contain the values at a grid of points in it
    IntervalVector box = { Interval(-1.0, 2.0), Interval(1.0, 3.0), Interval(0.5, 2.0) };
    auto constraintBounds = finalConstraint->calculateFunctionValue(box);
    auto objectiveBounds = finalObjective->calculateValue(box);

    std::cout << "  constraint bounds over the box: [" << constraintBounds.l() << ", " << constraintBounds.u() << "]\n";

    for(int i = 0; i <= 4; i++)
    {
        for(int j = 0; j <= 4; j++)
        {
            for(int k = 0; k <= 4; k++)
            {
                VectorDouble point = { box[0].l() + i * (box[0].u() - box[0].l()) / 4.0,
                    box[1].l() + j * (box[1].u() - box[1].l()) / 4.0,
                    box[2].l() + k * (box[2].u() - box[2].l()) / 4.0 };

                checkContains("constraint", constraintBounds, finalConstraint->calculateFunctionValue(point));
                checkContains("objective", objectiveBounds, finalObjective->calculateValue(point));
            }
        }
    }

    // A box that is a point gives the value at the point
    VectorDouble point = { 0.7, 2.2, 1.3 };
    IntervalVector pointBox = { Interval(0.7), Interval(2.2), Interval(1.3) };

    for(auto& [name, bounds, value] :
        { std::make_tuple(std::string("constraint"), finalConstraint->calculateFunctionValue(pointBox),
              finalConstraint->calculateFunctionValue(point)),
            std::make_tuple(std::string("objective"), finalObjective->calculateValue(pointBox),
                finalObjective->calculateValue(point)) })
    {
        if(std::abs(bounds.l() - value) > 1e-9 * (1.0 + std::abs(value))
            || std::abs(bounds.u() - value) > 1e-9 * (1.0 + std::abs(value)))
        {
            std::cout << "  FAILED: " << name << ": the bounds over a point are [" << bounds.l() << ", " << bounds.u()
                      << "], expected " << value << ".\n";
            passed = false;
        }
    }

    // The bounds over the variable bounds are the bounds over the box of the variable bounds
    checkEqual("constraint over the variable bounds", finalConstraint->getConstraintFunctionBounds(),
        finalConstraint->calculateFunctionValue(problem->getVariableBounds()));
    checkEqual("objective over the variable bounds", finalObjective->getBounds(),
        finalObjective->calculateValue(problem->getVariableBounds()));

    // log(z) is not defined anywhere in a box with only negative values of z
    IntervalVector outsideDomain = { Interval(-1.0, 2.0), Interval(1.0, 3.0), Interval(-2.0, -1.0) };
    Interval unbounded(SHOT_DBL_MIN, SHOT_DBL_MAX);
    checkEqual("constraint outside the domain", finalConstraint->calculateFunctionValue(outsideDomain), unbounded);
    checkEqual("objective outside the domain", finalObjective->calculateValue(outsideDomain), unbounded);

    // exp(y) / x where x can be zero
    checkEqual("division by an interval with zero", finalDivideConstraint->calculateFunctionValue(box), unbounded);

    IntervalVector positiveBox = { Interval(1.0, 2.0), Interval(1.0, 3.0), Interval(0.5, 2.0) };
    auto divideBounds = finalDivideConstraint->calculateFunctionValue(positiveBox);
    checkContains("division", divideBounds, std::exp(1.0) / 2.0);
    checkContains("division", divideBounds, std::exp(3.0));

    if(passed)
        std::cout << "  the interval bounds contain the function values.\n";

    return passed;
}

// Whether the interval contains the value, up to a tolerance for the rounding of the interval arithmetic
static bool intervalContains(const Interval& interval, double value)
{
    double tolerance = 1e-8 * (1.0 + std::abs(value));
    return (interval.l() - tolerance <= value && value <= interval.u() + tolerance);
}

static bool intervalIsInside(const Interval& inner, const Interval& outer)
{
    return (intervalContains(outer, inner.l()) && intervalContains(outer, inner.u()));
}

bool ModelTestIntervalDerivatives()
{
    // The interval derivatives of a constraint over a box must contain the derivatives that CppAD and the terms
    // calculate at the points in the box, equal them over a box that is a point, and be inside those of a larger box.
    // Each case is a function of the products of variables, so that the product and chain rules are used together.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    using Builder = std::function<void(std::shared_ptr<NonlinearConstraint>, VariablePtr, VariablePtr, VariablePtr)>;

    auto expression =
        [](std::function<NonlinearExpressionPtr(NonlinearExpressionPtr, NonlinearExpressionPtr, NonlinearExpressionPtr)>
                create) -> Builder
    {
        return [create](std::shared_ptr<NonlinearConstraint> C, VariablePtr x, VariablePtr y, VariablePtr z)
        {
            C->add(create(std::make_shared<ExpressionVariable>(x), std::make_shared<ExpressionVariable>(y),
                std::make_shared<ExpressionVariable>(z)));
        };
    };

    auto times = [](NonlinearExpressionPtr a, NonlinearExpressionPtr b)
    { return (std::make_shared<ExpressionProduct>(a, b)); };
    auto plus
        = [](NonlinearExpressionPtr a, NonlinearExpressionPtr b) { return (std::make_shared<ExpressionSum>(a, b)); };
    auto number = [](double value) { return (std::make_shared<ExpressionConstant>(value)); };

    // xy + z and 0.3(xy + z)
    auto argument = [&](auto x, auto y, auto z) { return (plus(times(x, y), z)); };
    auto small = [&](auto x, auto y, auto z) { return (times(number(0.3), argument(x, y, z))); };

    Interval negative(-1.0, 1.0);
    Interval positive(1.0, 2.0);

    struct Case
    {
        std::string name;
        Builder build;
        Interval box;
    };

    std::vector<Case> cases = {
        { "negate",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionNegate>(argument(x, y, z))); }),
            negative },
        { "invert",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionInvert>(argument(x, y, z))); }),
            positive },
        { "square root",
            expression(
                [&](auto x, auto y, auto z) { return (std::make_shared<ExpressionSquareRoot>(argument(x, y, z))); }),
            positive },
        { "log",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionLog>(argument(x, y, z))); }),
            positive },
        { "exp",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionExp>(argument(x, y, z))); }),
            negative },
        { "square",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionSquare>(argument(x, y, z))); }),
            negative },
        { "sin",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionSin>(argument(x, y, z))); }),
            negative },
        { "cos",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionCos>(argument(x, y, z))); }),
            negative },
        { "tan", expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionTan>(small(x, y, z))); }),
            negative },
        { "arcsin",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionArcSin>(small(x, y, z))); }),
            negative },
        { "arccos",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionArcCos>(small(x, y, z))); }),
            negative },
        { "arctan",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionArcTan>(argument(x, y, z))); }),
            negative },
        { "abs",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionAbs>(argument(x, y, z))); }),
            positive },
        { "error function",
            expression(
                [&](auto x, auto y, auto z) { return (std::make_shared<ExpressionErrorFunction>(argument(x, y, z))); }),
            negative },
        { "signpower 2.5",
            expression([&](auto x, auto y, auto z)
                { return (std::make_shared<ExpressionSignPower>(argument(x, y, z), 2.5)); }),
            negative },
        { "signpower 1.5",
            expression([&](auto x, auto y, auto z)
                { return (std::make_shared<ExpressionSignPower>(argument(x, y, z), 1.5)); }),
            positive },
        { "sinh",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionSinh>(argument(x, y, z))); }),
            negative },
        { "cosh",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionCosh>(argument(x, y, z))); }),
            negative },
        { "tanh",
            expression([&](auto x, auto y, auto z) { return (std::make_shared<ExpressionTanh>(argument(x, y, z))); }),
            negative },
        { "divide",
            expression([&](auto x, auto y, auto z)
                { return (std::make_shared<ExpressionDivide>(times(x, y), plus(z, number(2.0)))); }),
            negative },
        { "power 3",
            expression([&](auto x, auto y, auto z)
                { return (std::make_shared<ExpressionPower>(argument(x, y, z), number(3.0))); }),
            negative },
        { "power 2.5",
            expression([&](auto x, auto y, auto z)
                { return (std::make_shared<ExpressionPower>(argument(x, y, z), number(2.5))); }),
            positive },
        { "power -1.5",
            expression([&](auto x, auto y, auto z)
                { return (std::make_shared<ExpressionPower>(argument(x, y, z), number(-1.5))); }),
            positive },
        { "variable power",
            expression(
                [&](auto x, auto y, auto z) { return (std::make_shared<ExpressionPower>(plus(x, y), times(z, y))); }),
            positive },
        { "product and sum",
            expression([&](auto x, auto y, auto z)
                { return (plus(times(times(x, y), z), times(std::make_shared<ExpressionExp>(x), y))); }),
            negative },
        { "terms",
            [](std::shared_ptr<NonlinearConstraint> C, VariablePtr x, VariablePtr y, VariablePtr z)
            {
                auto element
                    = [](VariablePtr V, double power) { return (std::make_shared<SignomialElement>(V, power)); };

                C->add(std::make_shared<LinearTerm>(2.0, x));
                C->add(std::make_shared<LinearTerm>(-1.0, y));
                C->add(std::make_shared<QuadraticTerm>(1.5, x, y));
                C->add(std::make_shared<QuadraticTerm>(-0.5, y, y));
                C->add(std::make_shared<MonomialTerm>(2.0, Variables({ x, x, y })));
                C->add(std::make_shared<MonomialTerm>(-1.0, Variables({ x, y, z })));
                C->add(std::make_shared<SignomialTerm>(1.0, SignomialElements({ element(x, 0.5), element(y, 1.0) })));
                C->add(std::make_shared<SignomialTerm>(0.7, SignomialElements({ element(y, -1.5), element(z, 2.5) })));
            },
            Interval(0.5, 2.0) },
    };

    std::mt19937 generator(20261014);

    for(auto& C : cases)
    {
        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, -10.0, 10.0);
        problem->add(Variables({ x, y, z }));

        auto constraint = std::make_shared<NonlinearConstraint>("c", SHOT_DBL_MIN, 1e10);
        C.build(constraint, x, y, z);
        problem->add(constraint);
        problem->add(std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize));
        problem->finalize();

        auto finalConstraint = getConstraintAfterFinalize(problem, "c");
        IntervalVector box(3, C.box);
        auto derivatives = finalConstraint->calculateIntervalDerivatives(box);

        auto fail = [&](const std::string& message)
        {
            std::cout << "  FAILED: " << C.name << ": " << message << "\n";
            passed = false;
        };

        if(!derivatives.isDefinedOnBox || derivatives.differentiableOrder != 2 || !derivatives.isBounded)
        {
            fail("the function is smooth and bounded on the box, but the status is "
                + std::to_string(derivatives.isDefinedOnBox) + ", " + std::to_string(derivatives.differentiableOrder)
                + ", " + std::to_string(derivatives.isBounded));
            continue;
        }

        // The Hessian only has the upper triangle, inside the sparsity pattern of CppAD and the terms
        auto pattern = finalConstraint->getHessianSparsityPattern();

        for(auto& [K, H] : derivatives.hessian)
        {
            if(K.first->getIndex() > K.second->getIndex())
                fail("the Hessian has an element below the diagonal");

            if(std::find(pattern->begin(), pattern->end(), K) == pattern->end())
                fail("the Hessian has an element outside the sparsity pattern");
        }

        // The derivatives at grid and random points in the box are in the interval derivatives
        std::vector<VectorDouble> points;
        std::uniform_real_distribution<double> distribution(C.box.l(), C.box.u());

        for(int i = 0; i < 27; i++)
        {
            points.push_back({ C.box.l() + (i % 3) * (C.box.u() - C.box.l()) / 2.0,
                C.box.l() + (i / 3 % 3) * (C.box.u() - C.box.l()) / 2.0,
                C.box.l() + (i / 9) * (C.box.u() - C.box.l()) / 2.0 });
        }

        for(int i = 0; i < 20; i++)
            points.push_back({ distribution(generator), distribution(generator), distribution(generator) });

        auto checkPoint = [&](const IntervalDerivatives& bounds, const VectorDouble& point, const std::string& where)
        {
            if(!intervalContains(bounds.value, finalConstraint->calculateFunctionValue(point)))
                fail("the value is not in the bounds " + where);

            for(auto& [V, G] : finalConstraint->calculateGradient(point, false))
            {
                auto element = bounds.gradient.find(V);
                Interval interval = (element == bounds.gradient.end()) ? Interval(0.0) : element->second;

                if(!intervalContains(interval, G))
                    fail("the derivative for " + V->name + " is not in the bounds " + where);
            }

            for(auto& [K, H] : finalConstraint->calculateHessian(point, false))
            {
                auto element = bounds.hessian.find(K);
                Interval interval = (element == bounds.hessian.end()) ? Interval(0.0) : element->second;

                if(!intervalContains(interval, H))
                    fail("the Hessian element (" + K.first->name + ", " + K.second->name + ") is not in the bounds "
                        + where);
            }
        };

        for(auto& P : points)
            checkPoint(derivatives, P, "over the box");

        // A box that is a point gives the derivatives at the point
        for(size_t i = 27; i < 30; i++)
        {
            IntervalVector pointBox = { Interval(points[i][0]), Interval(points[i][1]), Interval(points[i][2]) };
            auto pointDerivatives = finalConstraint->calculateIntervalDerivatives(pointBox);

            auto isNarrow = [](const Interval& interval)
            { return (interval.u() - interval.l() <= 1e-8 * (1.0 + std::abs(interval.l()))); };

            bool isPoint = isNarrow(pointDerivatives.value);

            for(auto& [V, G] : pointDerivatives.gradient)
                isPoint = isPoint && isNarrow(G);

            for(auto& [K, H] : pointDerivatives.hessian)
                isPoint = isPoint && isNarrow(H);

            if(!isPoint)
                fail("the bounds over a point are not narrow");

            checkPoint(pointDerivatives, points[i], "over a point");
        }

        // The bounds over a smaller box are inside those over the box
        double quarter = (C.box.u() - C.box.l()) / 4.0;
        IntervalVector smallerBox(3, Interval(C.box.l() + quarter, C.box.u() - quarter));
        auto smaller = finalConstraint->calculateIntervalDerivatives(smallerBox);

        if(!intervalIsInside(smaller.value, derivatives.value))
            fail("the value over a smaller box is not inside the value over the box");

        for(auto& [V, G] : smaller.gradient)
        {
            if(!derivatives.gradient.count(V) || !intervalIsInside(G, derivatives.gradient.at(V)))
                fail("the gradient over a smaller box is not inside the gradient over the box");
        }

        for(auto& [K, H] : smaller.hessian)
        {
            if(!derivatives.hessian.count(K) || !intervalIsInside(H, derivatives.hessian.at(K)))
                fail("the Hessian over a smaller box is not inside the Hessian over the box");
        }
    }

    if(passed)
        std::cout << "  the interval derivatives contain the derivatives at the points of the boxes.\n";

    return passed;
}

bool ModelTestIntervalDerivativeStatus()
{
    // The status of the interval derivatives tells whether the function is defined and differentiable on the box, and
    // the derivatives are never NaN, also when they are not finite or the arithmetic overflows.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto problem = std::make_shared<Problem>(env);

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
    problem->add(Variables({ x, y }));

    auto X = std::make_shared<ExpressionVariable>(x);
    auto Y = std::make_shared<ExpressionVariable>(y);
    auto number = [](double value) { return (std::make_shared<ExpressionConstant>(value)); };

    auto hasNaN = [](const IntervalDerivatives& derivatives)
    {
        auto isNaN = [](const Interval& interval) { return (std::isnan(interval.l()) || std::isnan(interval.u())); };
        bool result = isNaN(derivatives.value);

        for(auto& [V, G] : derivatives.gradient)
            result = result || isNaN(G);

        for(auto& [K, H] : derivatives.hessian)
            result = result || isNaN(H);

        return (result);
    };

    auto calculate = [&](NonlinearExpressionPtr expression, Interval xBounds, Interval yBounds)
    { return (calculateIntervalDerivatives(expression, IntervalVector({ xBounds, yBounds }), 2)); };

    struct Case
    {
        std::string name;
        NonlinearExpressionPtr expression;
        Interval xBounds;
        bool isDefinedOnBox;
        int differentiableOrder;
        bool isBounded;
    };

    std::vector<Case> cases = {
        { "abs(x) with zero inside", std::make_shared<ExpressionAbs>(X), Interval(-1.0, 2.0), true, 0, false },
        // |x| is not differentiable in zero, also when zero is an end of the box
        { "abs(x) on [0, 2]", std::make_shared<ExpressionAbs>(X), Interval(0.0, 2.0), true, 0, false },
        { "abs(x) on [-1, 0]", std::make_shared<ExpressionAbs>(X), Interval(-1.0, 0.0), true, 0, false },
        { "abs(x) on [0, 0]", std::make_shared<ExpressionAbs>(X), Interval(0.0), true, 0, false },
        { "abs(x) on positive values", std::make_shared<ExpressionAbs>(X), Interval(0.5, 2.0), true, 2, true },
        { "sqrt(x) at zero", std::make_shared<ExpressionSquareRoot>(X), Interval(0.0, 2.0), true, 0, false },
        { "sqrt(x) crossing zero", std::make_shared<ExpressionSquareRoot>(X), Interval(-1.0, 2.0), false, 0, false },
        { "x^1.5 at zero", std::make_shared<ExpressionPower>(X, number(1.5)), Interval(0.0, 2.0), true, 1, false },
        { "x^2.5 at zero", std::make_shared<ExpressionPower>(X, number(2.5)), Interval(0.0, 2.0), true, 2, true },
        { "x^0.5 crossing zero", std::make_shared<ExpressionPower>(X, number(0.5)), Interval(-1.0, 2.0), false, 0,
            false },
        { "x^-2 with zero inside", std::make_shared<ExpressionPower>(X, number(-2.0)), Interval(-1.0, 2.0), false, 0,
            false },
        { "x^3 with zero inside", std::make_shared<ExpressionPower>(X, number(3.0)), Interval(-1.0, 2.0), true, 2,
            true },
        { "signpower(x, 1.5) at zero", std::make_shared<ExpressionSignPower>(X, 1.5), Interval(-1.0, 2.0), true, 1,
            false },
        { "signpower(x, 2) at zero", std::make_shared<ExpressionSignPower>(X, 2.0), Interval(-1.0, 2.0), true, 1,
            true },
        { "signpower(x, 3) at zero", std::make_shared<ExpressionSignPower>(X, 3.0), Interval(-1.0, 2.0), true, 2,
            true },
        { "signpower(x, 0.5) at zero", std::make_shared<ExpressionSignPower>(X, 0.5), Interval(-1.0, 2.0), true, 0,
            false },
        { "log(x) crossing zero", std::make_shared<ExpressionLog>(X), Interval(-1.0, 2.0), false, 0, false },
        { "log(x) on negative values", std::make_shared<ExpressionLog>(X), Interval(-2.0, -1.0), false, 0, false },
        { "arcsin(x) touching one", std::make_shared<ExpressionArcSin>(X), Interval(0.0, 1.0), true, 0, false },
        { "arcsin(x) beyond one", std::make_shared<ExpressionArcSin>(X), Interval(0.0, 2.0), false, 0, false },
        { "tan(x) across a pole", std::make_shared<ExpressionTan>(X), Interval(1.0, 2.0), false, 0, false },
        { "1/x with zero inside", std::make_shared<ExpressionInvert>(X), Interval(-1.0, 2.0), false, 0, false },
        { "y/x with zero inside", std::make_shared<ExpressionDivide>(Y, X), Interval(-1.0, 2.0), false, 0, false },
        { "x^y with zero in the base", std::make_shared<ExpressionPower>(X, Y), Interval(0.0, 2.0), false, 0, false },
        { "exp(exp(x)) overflowing", std::make_shared<ExpressionExp>(std::make_shared<ExpressionExp>(X)),
            Interval(0.0, 10.0), true, 2, false },
        { "exp(x) of an unbounded x", std::make_shared<ExpressionExp>(X), Interval(SHOT_DBL_MIN, SHOT_DBL_MAX), true, 2,
            false },
        { "log(x) of an unbounded x", std::make_shared<ExpressionLog>(X), Interval(1.0, SHOT_DBL_MAX), true, 2, false },
    };

    for(auto& C : cases)
    {
        auto derivatives = calculate(C.expression, C.xBounds, Interval(1.0, 2.0));

        std::cout << "  " << C.name << ": defined " << derivatives.isDefinedOnBox << ", differentiable order "
                  << derivatives.differentiableOrder << ", bounded " << derivatives.isBounded << "\n";

        if(derivatives.isDefinedOnBox != C.isDefinedOnBox || derivatives.differentiableOrder != C.differentiableOrder
            || derivatives.isBounded != C.isBounded)
        {
            std::cout << "  FAILED: " << C.name << ": expected defined " << C.isDefinedOnBox
                      << ", differentiable order " << C.differentiableOrder << ", bounded " << C.isBounded << "\n";
            passed = false;
        }

        if(hasNaN(derivatives))
        {
            std::cout << "  FAILED: " << C.name << ": a bound is NaN.\n";
            passed = false;
        }
    }

    // An exact zero times an unbounded interval is zero: x * (1/y) with x = 0 and zero in y
    auto zeroTimesUnbounded = calculate(std::make_shared<ExpressionProduct>(X, std::make_shared<ExpressionInvert>(Y)),
        Interval(0.0), Interval(-1.0, 1.0));

    if(zeroTimesUnbounded.value.l() != 0.0 || zeroTimesUnbounded.value.u() != 0.0 || hasNaN(zeroTimesUnbounded))
    {
        std::cout << "  FAILED: zero times an unbounded interval is [" << zeroTimesUnbounded.value.l() << ", "
                  << zeroTimesUnbounded.value.u() << "], expected zero.\n";
        passed = false;
    }

    // The derivatives of x - x cancel to an exact zero, which is removed
    auto cancellation = calculate(std::make_shared<ExpressionSum>(X, std::make_shared<ExpressionNegate>(X)),
        Interval(-1.0, 2.0), Interval(1.0, 2.0));

    if(!cancellation.gradient.empty() || !cancellation.hessian.empty())
    {
        std::cout << "  FAILED: the derivatives of x - x are not zero.\n";
        passed = false;
    }

    // A subexpression used twice, e + e, gives the same bounds as 2e
    NonlinearExpressionPtr shared = std::make_shared<ExpressionExp>(std::make_shared<ExpressionProduct>(X, Y));
    auto twice = calculate(std::make_shared<ExpressionSum>(shared, shared), Interval(0.0, 1.0), Interval(1.0, 2.0));
    auto doubled
        = calculate(std::make_shared<ExpressionProduct>(number(2.0), shared), Interval(0.0, 1.0), Interval(1.0, 2.0));

    auto isSame = [](const Interval& first, const Interval& second)
    { return (std::abs(first.l() - second.l()) < 1e-10 && std::abs(first.u() - second.u()) < 1e-10); };

    bool isSameAsDoubled = isSame(twice.value, doubled.value) && twice.gradient.size() == doubled.gradient.size()
        && twice.hessian.size() == doubled.hessian.size();

    for(auto& [V, G] : twice.gradient)
        isSameAsDoubled = isSameAsDoubled && doubled.gradient.count(V) && isSame(G, doubled.gradient.at(V));

    for(auto& [K, H] : twice.hessian)
        isSameAsDoubled = isSameAsDoubled && doubled.hessian.count(K) && isSame(H, doubled.hessian.at(K));

    if(!isSameAsDoubled)
    {
        std::cout << "  FAILED: e + e for a shared e does not give the same bounds as 2e.\n";
        passed = false;
    }

    // Analytic bounds: exp(x) + exp(y) + xy on [1, 2]^2
    auto analytic = calculate(std::make_shared<ExpressionSum>(NonlinearExpressions({ std::make_shared<ExpressionExp>(X),
                                  std::make_shared<ExpressionExp>(Y), std::make_shared<ExpressionProduct>(X, Y) })),
        Interval(1.0, 2.0), Interval(1.0, 2.0));
    double e = std::exp(1.0);
    double e2 = std::exp(2.0);

    auto checkAnalytic = [&passed](const std::string& name, const Interval& interval, double lower, double upper)
    {
        if(std::abs(interval.l() - lower) > 1e-12 || std::abs(interval.u() - upper) > 1e-12)
        {
            std::cout << "  FAILED: " << name << " is [" << interval.l() << ", " << interval.u() << "], expected ["
                      << lower << ", " << upper << "].\n";
            passed = false;
        }
    };

    checkAnalytic("the value", analytic.value, 2.0 * e + 1.0, 2.0 * e2 + 4.0);
    checkAnalytic("the derivative for x", analytic.gradient.at(x), e + 1.0, e2 + 2.0);
    checkAnalytic("the Hessian element (x, x)", analytic.hessian.at({ x, x }), e, e2);
    checkAnalytic("the Hessian element (x, y)", analytic.hessian.at({ x, y }), 1.0, 1.0);

    // Derivatives that are small but representable are not lost by cancellation, overflow or underflow. Each case is
    // compared relatively with the derivative at a point, since an absolute tolerance would accept zero.
    auto checkRelative = [&passed](const std::string& name, const Interval& interval, double expected)
    {
        double tolerance = 1e-10 * std::abs(expected);

        if(!(std::abs(interval.l() - expected) <= tolerance && std::abs(interval.u() - expected) <= tolerance))
        {
            std::cout << "  FAILED: " << name << " is [" << interval.l() << ", " << interval.u() << "], expected "
                      << expected << ".\n";
            passed = false;
        }
    };

    auto elementOrZero = [](const auto& map, const auto& key)
    {
        auto element = map.find(key);
        return (element == map.end() ? Interval(0.0) : element->second);
    };

    {
        // tanh(x) at x = 20, where tanh(x) is rounded to one, so that 1 - tanh^2(x) is zero
        auto tanhPoint = calculate(std::make_shared<ExpressionTanh>(X), Interval(20.0), Interval(1.0));
        double sech2 = 4.0 * std::exp(-40.0) / ((1.0 + std::exp(-40.0)) * (1.0 + std::exp(-40.0)));
        checkRelative("the derivative of tanh(x) at 20", elementOrZero(tanhPoint.gradient, x), sech2);
        checkRelative("the second derivative of tanh(x) at 20", elementOrZero(tanhPoint.hessian, std::make_pair(x, x)),
            -2.0 * std::tanh(20.0) * sech2);

        // Over [20, 21], tanh(x) is concave, so the second derivative is negative
        auto tanhBox = calculate(std::make_shared<ExpressionTanh>(X), Interval(20.0, 21.0), Interval(1.0));
        auto secondDerivative = elementOrZero(tanhBox.hessian, std::make_pair(x, x));

        if(!(secondDerivative.u() < 0.0) || !(elementOrZero(tanhBox.gradient, x).l() > 0.0))
        {
            std::cout << "  FAILED: the derivatives of tanh(x) over [20, 21] do not have their signs.\n";
            passed = false;
        }

        // arctan(x) for a large x, where 1 + x^2 overflows or (1/x)^2 is squared before being multiplied by x
        auto atanLarge = calculate(std::make_shared<ExpressionArcTan>(X), Interval(1e155), Interval(1.0));
        checkRelative("the derivative of arctan(x) at 1e155", elementOrZero(atanLarge.gradient, x), 1e-310);

        auto atanHundred = calculate(std::make_shared<ExpressionArcTan>(X), Interval(1e100), Interval(1.0));
        checkRelative("the second derivative of arctan(x) at 1e100",
            elementOrZero(atanHundred.hessian, std::make_pair(x, x)), -2e-300);

        // arctan(x) over [-1, 1], where the second derivative has its extrema in -1/sqrt(3) and 1/sqrt(3)
        auto atanBox = calculate(std::make_shared<ExpressionArcTan>(X), Interval(-1.0, 1.0), Interval(1.0));
        double extremum = 3.0 * std::sqrt(3.0) / 8.0;
        auto atanSecond = elementOrZero(atanBox.hessian, std::make_pair(x, x));
        checkRelative(
            "the lower bound of the second derivative of arctan(x) over [-1, 1]", Interval(atanSecond.l()), -extremum);
        checkRelative(
            "the upper bound of the second derivative of arctan(x) over [-1, 1]", Interval(atanSecond.u()), extremum);

        // x^2.5 near zero, where the base is not moved away from zero
        auto smallPower
            = calculate(std::make_shared<ExpressionPower>(X, number(2.5)), Interval(0.0, 1e-20), Interval(1.0));
        checkRelative("the upper bound of x^2.5 over [0, 1e-20]", Interval(smallPower.value.u()), 1e-50);
        checkRelative("the upper bound of the second derivative of x^2.5 over [0, 1e-20]",
            Interval(elementOrZero(smallPower.hessian, std::make_pair(x, x)).u()), 3.75e-10);
    }

    // The public functions check the order
    try
    {
        calculateIntervalDerivatives(X, IntervalVector({ Interval(1.0), Interval(1.0) }), 3);
        std::cout << "  FAILED: the order 3 was accepted.\n";
        passed = false;
    }
    catch(const std::invalid_argument&)
    {
    }

    if(passed)
        std::cout << "  the status of the interval derivatives is correct and no bound is NaN.\n";

    return passed;
}

bool ModelTestSHOTFixedNLPResolve()
{
    // SHOT as the fixed-integer NLP solver is solved once for each fixing of the discrete variables. The nested solver
    // could only solve one problem: in later solves its task loop had already terminated, and the solution of the
    // first fixing was returned again. Its time limit was also measured from when it was created, so a solver created
    // long before its first solve, as for the final polish, terminated on the time limit directly.
    //
    // minimize (x-3)^2 + (y-3)^2 + 2b  s.t.  x^2 + y^2 - 16b <= 2,  x, y in [0, 4]
    //
    // gives the objective 8 for b = 0 (x = y = 1) and 2 for b = 1 (x = y = 3).

    bool passed = true;

#ifdef HAS_HIGHS
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Highs));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Primal.FixedInteger.TimeLimit", 0.5);

    auto problem = std::make_shared<Problem>(env);

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 4.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 4.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, y, b });

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionSum>(
        std::make_shared<ExpressionConstant>(-3.0), std::make_shared<ExpressionVariable>(x))));
    objective->add(std::make_shared<ExpressionSquare>(std::make_shared<ExpressionSum>(
        std::make_shared<ExpressionConstant>(-3.0), std::make_shared<ExpressionVariable>(y))));
    objective->add(std::make_shared<LinearTerm>(2.0, b));
    problem->add(objective);

    auto constraint = std::make_shared<QuadraticConstraint>("c", SHOT_DBL_MIN, 2.0);
    constraint->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    constraint->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    constraint->add(std::make_shared<LinearTerm>(-16.0, b));
    problem->add(constraint);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: the problem could not be set.\n";
        return (false);
    }

    auto sourceProblem = env->reformulatedProblem;

    int binaryIndex = -1;

    for(auto& V : sourceProblem->allVariables)
    {
        if(V->name == "b")
            binaryIndex = V->getIndex();
    }

    if(binaryIndex < 0)
    {
        std::cout << "  FAILED: the binary variable is not in the reformulated problem.\n";
        return (false);
    }

    auto nlpSolver = std::make_shared<NLPSolverSHOT>(env, sourceProblem);
    nlpSolver->reuseHyperplanes = false;
    nlpSolver->useCutOff = false;

    // The first solve is after the time limit of a solve, counted from when the solver was created
    std::this_thread::sleep_for(std::chrono::milliseconds(750));

    std::vector<std::pair<double, double>> fixings { { 0.0, 8.0 }, { 1.0, 2.0 }, { 0.0, 8.0 } };

    for(auto& [value, expectedObjective] : fixings)
    {
        nlpSolver->fixVariables({ binaryIndex }, { value });
        auto status = nlpSolver->solveProblem();
        double nlpObjective = nlpSolver->getObjectiveValue();
        nlpSolver->unfixVariables();

        if(status != E_NLPSolutionStatus::Optimal || std::abs(nlpObjective - expectedObjective) > 1e-4)
        {
            std::cout << "  FAILED: with b = " << value << " the status is " << static_cast<int>(status)
                      << " and the objective " << nlpObjective << ", expected optimal and " << expectedObjective
                      << ".\n";
            passed = false;
        }
        else
        {
            std::cout << "  with b = " << value << " the objective is " << nlpObjective << " as expected.\n";
        }
    }
#endif

    return passed;
}

bool ModelTestReformulatedLinearTermVariables()
{
    // The linear terms of a reformulated nonlinear constraint referred to the variables of the original problem. A
    // variable in both a linear term and the nonlinear expression was then two different objects in the gradient
    // sparsity pattern, which was also not made unique when a gradient was calculated before the pattern was
    // requested. A Jacobian built from the pattern had the same column twice, which CONOPT rejects. The linear
    // constraints of the simple binary monomial reformulation also referred to the original variables.
    //
    // minimize -x - y + b  s.t.  exp(x) + 2x + b <= 10,  exp(y) + x + 3y - b <= 12,  bcd + cde + x <= 3

    bool passed = true;

    auto buildProblem = [](EnvironmentPtr env)
    {
        auto problem = std::make_shared<Problem>(env);

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 4.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.1, 4.0);
        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        auto c = std::make_shared<Variable>("c", E_VariableType::Binary, 0.0, 1.0);
        auto d = std::make_shared<Variable>("d", E_VariableType::Binary, 0.0, 1.0);
        auto e = std::make_shared<Variable>("e", E_VariableType::Binary, 0.0, 1.0);
        problem->add({ x, y, b, c, d, e });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(-1.0, x));
        objective->add(std::make_shared<LinearTerm>(-1.0, y));
        objective->add(std::make_shared<LinearTerm>(1.0, b));
        problem->add(objective);

        auto first = std::make_shared<NonlinearConstraint>("first", SHOT_DBL_MIN, 10.0);
        first->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));
        first->add(std::make_shared<LinearTerm>(2.0, x));
        first->add(std::make_shared<LinearTerm>(1.0, b));
        problem->add(first);

        auto second = std::make_shared<NonlinearConstraint>("second", SHOT_DBL_MIN, 12.0);
        second->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(y)));
        second->add(std::make_shared<LinearTerm>(1.0, x));
        second->add(std::make_shared<LinearTerm>(3.0, y));
        second->add(std::make_shared<LinearTerm>(-1.0, b));
        problem->add(second);

        auto monomials = std::make_shared<NonlinearConstraint>("monomials", SHOT_DBL_MIN, 3.0);
        monomials->add(std::make_shared<MonomialTerm>(1.0, Variables { b, c, d }));
        monomials->add(std::make_shared<MonomialTerm>(1.0, Variables { c, d, e }));
        monomials->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(monomials);

        problem->finalize();
        return (problem);
    };

    auto hasUniquePattern = [](const NumericConstraintPtr& constraint)
    {
        std::set<int> indexes;

        for(auto& V : *constraint->getGradientSparsityPattern())
        {
            if(!indexes.insert(V->getIndex()).second)
            {
                std::cout << "  FAILED: " << constraint->name << " has variable " << V->name
                          << " twice in its gradient sparsity pattern.\n";
                return (false);
            }
        }

        return (true);
    };

    {
        // A gradient calculated before the pattern is requested must still give a unique pattern
        auto env = createTestSolver()->getEnvironment();
        auto problem = buildProblem(env);
        VectorDouble point(problem->allVariables.size(), 1.0);

        for(auto& C : problem->nonlinearConstraints)
        {
            C->calculateGradient(point, false);
            passed = hasUniquePattern(C) && passed;
        }
    }

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

    if(!solver->setProblem(buildProblem(env)))
    {
        std::cout << "  FAILED: the problem could not be set.\n";
        return (false);
    }

    auto reformulatedProblem = env->reformulatedProblem;

    if(reformulatedProblem->nonlinearConstraints.size() < 2)
    {
        std::cout << "  FAILED: expected two nonlinear constraints in the reformulated problem, got "
                  << reformulatedProblem->nonlinearConstraints.size() << ".\n";
        return (false);
    }

    for(auto& C : reformulatedProblem->nonlinearConstraints)
    {
        if(C->linearTerms.size() == 0)
        {
            std::cout << "  FAILED: " << C->name << " has no linear terms after reformulation.\n";
            passed = false;
        }
    }

    for(auto& NC : reformulatedProblem->numericConstraints)
    {
        auto C = std::dynamic_pointer_cast<LinearConstraint>(NC);

        if(!C)
            continue;

        for(auto& T : C->linearTerms)
        {
            if(T->variable != reformulatedProblem->getVariable(T->variable->getIndex()))
            {
                std::cout << "  FAILED: a linear term of " << C->name << " refers to variable " << T->variable->name
                          << " of another problem.\n";
                passed = false;
            }
        }

        passed = hasUniquePattern(C) && passed;
    }

    // The terms defining an auxiliary variable belong to the problem of the variable
    for(auto& A : reformulatedProblem->auxiliaryVariables)
    {
        for(auto& T : A->monomialTerms)
        {
            if(T->ownerProblem.lock() != reformulatedProblem)
            {
                std::cout << "  FAILED: a monomial term defining " << A->name << " has another owner.\n";
                passed = false;
            }
        }
    }

    return passed;
}

bool ModelTestEpigraphObjectiveExpressionCopied()
{
    // With an epigraph constraint, the definition of the auxiliary objective variable in the reformulated problem was
    // the nonlinear expression of the original objective, i.e., both problems shared the expression and its variables
    // were those of the original problem. The terms defining an auxiliary variable also had no owner.
    //
    // minimize exp(x) + exp(y) + x  s.t.  x + y >= 1

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy",
        static_cast<int>(ES_ObjectiveEpigraphStrategy::EpigraphConstraint));

    auto problem = std::make_shared<Problem>(env);

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
    problem->add({ x, y });

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)),
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(y))));
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    auto constraint = std::make_shared<LinearConstraint>("c", 1.0, SHOT_DBL_MAX);
    constraint->add(std::make_shared<LinearTerm>(1.0, x));
    constraint->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(constraint);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: the problem could not be set.\n";
        return (false);
    }

    auto reformulatedProblem = env->reformulatedProblem;
    auto objectiveVariable = reformulatedProblem->auxiliaryObjectiveVariable;

    if(!objectiveVariable || !objectiveVariable->nonlinearExpression)
    {
        std::cout << "  FAILED: the reformulated problem has no objective variable defined by an expression.\n";
        return (false);
    }

    bool passed = true;

    if(objectiveVariable->nonlinearExpression
        == std::dynamic_pointer_cast<NonlinearObjectiveFunction>(env->problem->objectiveFunction)->nonlinearExpression)
    {
        std::cout << "  FAILED: the objective variable is defined by the expression of the original problem.\n";
        passed = false;
    }

    // The terms and the expression defining the objective variable belong to the reformulated problem
    if(objectiveVariable->nonlinearExpression->ownerProblem.lock() != reformulatedProblem)
    {
        std::cout << "  FAILED: the expression defining the objective variable has another owner.\n";
        passed = false;
    }

    if(objectiveVariable->linearTerms.size() == 0)
    {
        std::cout << "  FAILED: the objective variable is not defined by a linear term.\n";
        passed = false;
    }

    for(auto& T : objectiveVariable->linearTerms)
    {
        if(T->ownerProblem.lock() != reformulatedProblem)
        {
            std::cout << "  FAILED: a linear term defining the objective variable has another owner.\n";
            passed = false;
        }
    }

    Variables variables;
    objectiveVariable->nonlinearExpression->appendNonlinearVariables(variables);

    for(auto& V : variables)
    {
        if(V != reformulatedProblem->getVariable(V->getIndex()))
        {
            std::cout << "  FAILED: the definition of the objective variable refers to variable " << V->name
                      << " of another problem.\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestBilinearInverseReformulation()
{
    // A constraint a*x1*x2 >= c with c/a > 0 and x1 > 0 is equivalent to the convex c/(a*x1) - x2 <= 0, and to
    // c/(a*x2) - x1 <= 0 if also x2 > 0. Only constraints with a single bilinear term and a constant qualify.
    //
    // minimize x1 + x2 + x3 + z + w + y
    // s.t.  x1*x2 >= 2,  3 - 1.5*x2*x3 <= 0                (reformulated)
    //       z*w >= 1 with z,w in [-5,10]                   (not positive)
    //       x1*x3 + x1 >= 1,  x1*x2 + x2*x3 >= 4,  x1*x3 >= -1,  y*y >= 1  (other terms or nonpositive constant)

    bool passed = true;

    auto buildProblem = [](EnvironmentPtr env, bool onlyReformulated)
    {
        auto problem = std::make_shared<Problem>(env);

        auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.5, 10.0);
        auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 1.0, 10.0);
        auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.5, 10.0);
        problem->add({ x1, x2, x3 });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x1));
        objective->add(std::make_shared<LinearTerm>(1.0, x2));
        objective->add(std::make_shared<LinearTerm>(1.0, x3));

        auto first = std::make_shared<QuadraticConstraint>("first", 2.0, SHOT_DBL_MAX);
        first->add(std::make_shared<QuadraticTerm>(1.0, x1, x2));
        problem->add(first);

        auto second = std::make_shared<QuadraticConstraint>("second", SHOT_DBL_MIN, 0.0);
        second->add(std::make_shared<QuadraticTerm>(-1.5, x2, x3));
        second->constant = 3.0;
        problem->add(second);

        if(!onlyReformulated)
        {
            auto z = std::make_shared<Variable>("z", E_VariableType::Real, -5.0, 10.0);
            auto w = std::make_shared<Variable>("w", E_VariableType::Real, -5.0, 10.0);
            auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.5, 10.0);
            problem->add({ z, w, y });

            objective->add(std::make_shared<LinearTerm>(1.0, z));
            objective->add(std::make_shared<LinearTerm>(1.0, w));
            objective->add(std::make_shared<LinearTerm>(1.0, y));

            auto notPositive = std::make_shared<QuadraticConstraint>("notpositive", 1.0, SHOT_DBL_MAX);
            notPositive->add(std::make_shared<QuadraticTerm>(1.0, z, w));
            problem->add(notPositive);

            auto withLinearTerm = std::make_shared<QuadraticConstraint>("withlinearterm", 1.0, SHOT_DBL_MAX);
            withLinearTerm->add(std::make_shared<QuadraticTerm>(1.0, x1, x3));
            withLinearTerm->add(std::make_shared<LinearTerm>(1.0, x1));
            problem->add(withLinearTerm);

            auto twoTerms = std::make_shared<QuadraticConstraint>("twoterms", 4.0, SHOT_DBL_MAX);
            twoTerms->add(std::make_shared<QuadraticTerm>(1.0, x1, x2));
            twoTerms->add(std::make_shared<QuadraticTerm>(1.0, x2, x3));
            problem->add(twoTerms);

            auto negativeConstant = std::make_shared<QuadraticConstraint>("negativeconstant", -1.0, SHOT_DBL_MAX);
            negativeConstant->add(std::make_shared<QuadraticTerm>(1.0, x1, x3));
            problem->add(negativeConstant);

            auto square = std::make_shared<QuadraticConstraint>("square", 1.0, SHOT_DBL_MAX);
            square->add(std::make_shared<QuadraticTerm>(1.0, y, y));
            problem->add(square);
        }

        problem->add(objective);
        problem->finalize();
        return (problem);
    };

    auto isInverse = [](const NumericConstraintPtr& constraint)
    {
        auto C = std::dynamic_pointer_cast<NonlinearConstraint>(constraint);

        return (C && C->nonlinearExpression && C->nonlinearExpression->getType() == E_NonlinearExpressionTypes::Divide
            && C->quadraticTerms.size() == 0 && C->linearTerms.size() == 1 && C->constant == 0.0);
    };

    for(auto strategy : { ES_ReformulateBilinearInverse::None, ES_ReformulateBilinearInverse::OneConstraint,
            ES_ReformulateBilinearInverse::BothConstraints })
    {
        std::cout << "Strategy " << static_cast<int>(strategy) << ":\n";

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
        solver->updateSetting("Model.Reformulation.Bilinear.InverseFormulation", static_cast<int>(strategy));
        solver->updateSetting(
            "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));

        if(!solver->setProblem(buildProblem(env, false)))
        {
            std::cout << "  FAILED: the problem could not be set.\n";
            return (false);
        }

        std::set<std::string> inverseConstraints;

        for(auto& C : env->reformulatedProblem->numericConstraints)
        {
            if(!isInverse(C))
                continue;

            inverseConstraints.insert(C->name);

            if(C->properties.convexity != E_Convexity::Convex)
            {
                std::cout << "  FAILED: " << C->name << " is not convex.\n";
                passed = false;
            }

            // The constraint k / x1 - x2 <= 0 is to be satisfied at x1 * x2 = k
            auto divide = std::dynamic_pointer_cast<ExpressionDivide>(
                std::dynamic_pointer_cast<NonlinearConstraint>(C)->nonlinearExpression);
            double k = std::dynamic_pointer_cast<ExpressionConstant>(divide->firstChild)->constant;

            if(k != 2.0)
            {
                std::cout << "  FAILED: " << C->name << " has the constant " << k << " instead of 2.\n";
                passed = false;
            }
        }

        std::set<std::string> expected;

        if(strategy != ES_ReformulateBilinearInverse::None)
            expected = { "first", "second" };

        size_t expectedSize = (strategy == ES_ReformulateBilinearInverse::BothConstraints) ? 4 : expected.size();

        for(auto& name : expected)
        {
            if(inverseConstraints.count(name) == 0)
            {
                std::cout << "  FAILED: " << name << " was not reformulated.\n";
                passed = false;
            }
        }

        if(inverseConstraints.size() != expectedSize)
        {
            std::cout << "  FAILED: expected " << expectedSize << " reformulated constraints, got "
                      << inverseConstraints.size() << ":";

            for(auto& name : inverseConstraints)
                std::cout << " " << name;

            std::cout << "\n";
            passed = false;
        }

        // Solving the problem with only the reformulated constraints gives the optimum 4 at (1, 2, 1)
        auto solveSolver = createTestSolver();
        auto solveEnv = solveSolver->getEnvironment();
        solveSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
        solveSolver->updateSetting("Model.Reformulation.Bilinear.InverseFormulation", static_cast<int>(strategy));
        solveSolver->updateSetting(
            "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));

        if(!solveSolver->setProblem(buildProblem(solveEnv, true)) || !solveSolver->solveProblem())
        {
            std::cout << "  FAILED: the problem could not be solved.\n";
            passed = false;
            continue;
        }

        // The problem is convex and continuous, so it is not polished, and the primal bound is only as close to 4 as
        // the relative gap termination tolerance 1e-3 requires
        if(solveSolver->getPrimalBound() < 4.0 - 1e-3 || solveSolver->getPrimalBound() > 4.0 + 5e-3
            || solveSolver->getCurrentDualBound() > 4.0 + 1e-3)
        {
            std::cout << "  FAILED: the bounds are " << solveSolver->getCurrentDualBound() << " and "
                      << solveSolver->getPrimalBound() << " instead of 4.\n";
            passed = false;
        }
    }

    return passed;
}

bool ModelTestBilinearConvexEnvelope()
{
    // The McCormick envelope of a continuous bilinear term w = x*y is valid over the bounds of x and y. The fourth row
    // had the wrong sign of its constant, so it gave w <= -1 at x = y = 1 when xL*yU < 0. Bound tightening on the
    // reformulated problem then fixed x to 1 and y and z to 0, which cut off the maximum.
    //
    // maximize x*y + x*z
    // s.t.  x*y - x*z <= 0.5,  y + x*y + x*z <= 3,  x in [-1,1],  y, z in [0,1]
    //
    // x*y and x*z share x, which has a negative lower bound. The maximum 2 is at x = y = z = 1, where the
    // overestimator w <= xL*y + yU*x - xL*yU is tight.

    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);

    // The quadratic terms are nonlinear, so that the equality w = x*y is not given to the MIP solver, and the
    // continuous bilinear terms are partitioned and extracted to such equalities
    solver->updateSetting(
        "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
    solver->updateSetting(
        "Model.Reformulation.Constraint.PartitionQuadraticTerms", static_cast<int>(ES_PartitionNonlinearSums::Always));
    solver->updateSetting("Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms",
        static_cast<int>(ES_PartitionNonlinearSums::Always));
    solver->updateSetting("Model.Reformulation.Quadratics.ExtractStrategy",
        static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractToEqualityConstraintIfNonconvex));
    solver->updateSetting("Model.Reformulation.Bilinear.AddConvexEnvelope", true);

    auto problem = std::make_shared<Problem>(env);

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -1.0, 1.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 1.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 1.0);
    problem->add({ x, y, z });

    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
    objective->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    objective->add(std::make_shared<QuadraticTerm>(1.0, x, z));
    problem->add(objective);

    auto c1 = std::make_shared<QuadraticConstraint>("c1", SHOT_DBL_MIN, 0.5);
    c1->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    c1->add(std::make_shared<QuadraticTerm>(-1.0, x, z));
    problem->add(c1);

    auto c2 = std::make_shared<QuadraticConstraint>("c2", SHOT_DBL_MIN, 3.0);
    c2->add(std::make_shared<LinearTerm>(1.0, y));
    c2->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    c2->add(std::make_shared<QuadraticTerm>(1.0, x, z));
    problem->add(c2);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: the problem could not be set.\n";
        return (false);
    }

    std::vector<NumericConstraintPtr> envelopes;

    for(auto& C : env->reformulatedProblem->linearConstraints)
    {
        if(C->name.rfind("s_blmc_", 0) == 0)
            envelopes.push_back(C);
    }

    // Four rows for each of x*y and x*z, which are shared between the objective and the constraints
    if(envelopes.size() != 8)
    {
        std::cout << "  FAILED: expected 8 McCormick envelope rows, got " << envelopes.size() << ".\n";
        return (false);
    }

    // Each row holds at the feasible corners of the original box, and at a feasible interior point, with the
    // auxiliary variables at the values of their bilinear terms. The bounds in the reformulated problem are not used,
    // since bound tightening with an invalid row reduces them.
    std::vector<VectorDouble> points;

    for(double xValue : { -1.0, 1.0 })
    {
        for(double yValue : { 0.0, 1.0 })
        {
            for(double zValue : { 0.0, 1.0 })
                points.push_back({ xValue, yValue, zValue });
        }
    }

    points.push_back({ 0.3, 0.6, 0.2 });

    bool optimumChecked = false;

    for(auto& originalPoint : points)
    {
        bool feasible = true;

        for(auto& C : problem->numericConstraints)
        {
            if(C->calculateNumericValue(originalPoint).error > 0.0)
                feasible = false;
        }

        if(!feasible)
            continue;

        if(originalPoint == VectorDouble { 1.0, 1.0, 1.0 })
            optimumChecked = true;

        // The original variables come first in the reformulated problem, and the auxiliary variables are calculated
        // from them
        VectorDouble point(env->reformulatedProblem->allVariables.size(), 0.0);
        std::copy(originalPoint.begin(), originalPoint.end(), point.begin());

        for(auto& V : env->reformulatedProblem->auxiliaryVariables)
            point.at(V->getIndex()) = V->calculate(point);

        for(auto& C : envelopes)
        {
            double error = C->calculateNumericValue(point).error;

            if(error > 1e-9)
            {
                std::cout << "  FAILED: " << C->name << " is violated by " << error << " at (" << originalPoint[0]
                          << ", " << originalPoint[1] << ", " << originalPoint[2] << ").\n";
                passed = false;
            }
        }
    }

    if(!optimumChecked)
    {
        std::cout << "  FAILED: the maximum at (1, 1, 1) is not feasible.\n";
        passed = false;
    }

    if(!solver->solveProblem())
    {
        std::cout << "  FAILED: the problem could not be solved.\n";
        return (false);
    }

    if(std::abs(solver->getPrimalBound() - 2.0) > 1e-6 || solver->getCurrentDualBound() < 2.0 - 1e-6)
    {
        std::cout << "  FAILED: the bounds are " << solver->getCurrentDualBound() << " and " << solver->getPrimalBound()
                  << " instead of 2.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestAntiEpigraphEligibility()
{
    bool passed = true;

    // The quadratic terms share both variables; the nonlinear variant has three exponential terms sharing them.
    // All minima are known: the quadratic form and the exponential sum attain their minima at x = y = 0.

    for(auto& [mipSolver, solverName] : AvailableMIPSolversForEpigraphTests())
    {

        for(const std::string kind :
            { "safe", "wrong_direction", "ranged", "ranged_nonlinear", "bounded", "integer", "binary" })
        {

            for(bool maximize : { false, true })
            {
                if(maximize && (kind == "integer" || kind == "binary"))
                    continue;

                for(bool lowerSide : { false, true })
                {

                    for(auto partitioning : { ES_PartitionNonlinearSums::Never, ES_PartitionNonlinearSums::Always })
                    {
                        const bool ranged = kind == "ranged" || kind == "ranged_nonlinear";
                        const bool nonlinear = kind == "ranged_nonlinear";
                        const double minimum = kind == "binary" ? 0.25 : kind == "integer" ? 1.5 : 3.0;
                        const double sign = maximize ? -1.0 : 1.0;
                        const std::string description = solverName + "/" + kind + (maximize ? "/max" : "/min")
                            + (lowerSide ? "/lhs" : "/rhs")
                            + "/partition=" + std::to_string(static_cast<int>(partitioning));

                        auto buildProblem = [=](const EnvironmentPtr& env)
                        {
                            auto problem = std::make_shared<Problem>(env);
                            const double bound = nonlinear ? 0.25 : 1.0;
                            auto x = std::make_shared<Variable>("x", E_VariableType::Real, -bound, bound);
                            auto y = std::make_shared<Variable>("y", E_VariableType::Real, -bound, bound);
                            auto type = kind == "integer" ? E_VariableType::Integer
                                : kind == "binary"        ? E_VariableType::Binary
                                                          : E_VariableType::Real;
                            double lower = kind == "binary" ? 0.0 : kind == "bounded" && !maximize ? 4.0 : -10.0;
                            double upper = kind == "binary" ? 1.0 : kind == "bounded" && maximize ? -4.0 : 10.0;
                            auto t = std::make_shared<Variable>("t", type, lower, upper);
                            problem->add({ x, y, t });

                            auto objective = std::make_shared<LinearObjectiveFunction>(maximize
                                    ? E_ObjectiveFunctionDirection::Maximize
                                    : E_ObjectiveFunctionDirection::Minimize);
                            objective->add(std::make_shared<LinearTerm>(1.0, t));
                            problem->add(objective);

                            // Normally F - t <= 0 for minimization and F + t <= 0 for maximization. Reversing the
                            // inequality gives a valid model whose optimum is at the opposite bound of t.
                            double factor = kind == "wrong_direction" ? -1.0 : 1.0;

                            if(lowerSide)
                                factor = -factor;

                            double lhs = ranged ? -100.0 : SHOT_DBL_MIN;
                            double rhs = 0.0;

                            if(lowerSide)
                            {
                                lhs = 0.0;
                                rhs = ranged ? 100.0 : SHOT_DBL_MAX;
                            }

                            QuadraticConstraintPtr constraint;

                            if(nonlinear)
                            {
                                auto nl = std::make_shared<NonlinearConstraint>("definition", lhs, rhs);
                                auto exprX = std::make_shared<ExpressionVariable>(x);
                                auto exprY = std::make_shared<ExpressionVariable>(y);
                                auto expression = std::make_shared<ExpressionSum>(
                                    std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(exprX, exprY)),
                                    std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(
                                        exprX, std::make_shared<ExpressionNegate>(exprY))),
                                    std::make_shared<ExpressionExp>(std::make_shared<ExpressionProduct>(
                                        std::make_shared<ExpressionConstant>(-2.0), exprX)));
                                nl->add(std::make_shared<ExpressionProduct>(
                                    std::make_shared<ExpressionConstant>(factor), expression));
                                constraint = nl;
                            }

                            else
                            {
                                constraint = std::make_shared<QuadraticConstraint>("definition", lhs, rhs);
                                constraint->add(std::make_shared<QuadraticTerm>(factor, x, x));
                                constraint->add(std::make_shared<QuadraticTerm>(2.0 * factor, x, y));
                                constraint->add(std::make_shared<QuadraticTerm>(2.0 * factor, y, y));
                                constraint->constant = factor * minimum;
                            }

                            constraint->add(std::make_shared<LinearTerm>(-sign * factor, t));
                            problem->add(std::static_pointer_cast<NumericConstraint>(constraint));

                            return problem;
                        };

                        auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::ObjectiveFunction,
                            buildProblem, false, mipSolver,
                            [=](Solver& setupSolver)
                            {
                                setupSolver.updateSetting("Dual.MIP.NumberOfThreads", 1);
                                setupSolver.updateSetting("Termination.TimeLimit", 5.0);
                                setupSolver.updateSetting("Termination.ObjectiveGap.Absolute", 1e-5);
                                setupSolver.updateSetting("Termination.ObjectiveGap.Relative", 1e-5);
                                setupSolver.updateSetting("Presolve.FeasibilityBased.Use", false);
                                setupSolver.updateSetting("Presolve.RedundantConstraints.Use", false);
                                setupSolver.updateSetting("Model.Reformulation.Constraint.PartitionQuadraticTerms",
                                    static_cast<int>(partitioning));
                                setupSolver.updateSetting("Model.Reformulation.Constraint.PartitionNonlinearTerms",
                                    static_cast<int>(partitioning));
                            });

                        if(!env->reformulatedProblem)
                        {
                            passed = false;
                            continue;
                        }

                        bool antiepigraphApplied = IsObjectiveVariableSubstituted(env, 2);

                        if((kind != "safe" && antiepigraphApplied)
                            || (kind == "safe" && IsPresolveUsed(env) && !antiepigraphApplied))
                        {
                            std::cout << "  FAILED (" << description
                                      << "): unexpected antiepigraph reformulation: " << antiepigraphApplied << ".\n";
                            passed = false;
                            continue;
                        }

                        double expected = sign * minimum;

                        if(kind == "wrong_direction")
                            expected = maximize ? 10.0 : -10.0;

                        else if(kind == "bounded")
                            expected = sign * 4.0;

                        else if(kind == "integer")
                            expected = 2.0;

                        else if(kind == "binary")
                            expected = 1.0;

                        if(!solver->solveProblem() || !solver->hasPrimalSolution())
                        {
                            std::cout << "  FAILED (" << description << "): no solution.\n";
                            passed = false;
                            continue;
                        }

                        const double tolerance = 1e-4;
                        const auto point = solver->getPrimalSolution().point;
                        const double primal = solver->getPrimalBound();
                        const double dual = solver->getGlobalDualBound();
                        auto problem = env->problem;

                        if(std::abs(primal - expected) > tolerance || sign * (dual - expected) > tolerance
                            || !problem->areNumericConstraintsFulfilled(point, 1e-5)
                            || !problem->areVariableBoundsFulfilled(point, 1e-5)
                            || !problem->areIntegralityConstraintsFulfilled(point, 1e-5)
                            || std::abs(problem->objectiveFunction->calculateValue(point) - primal) > tolerance)
                        {
                            std::cout << "  FAILED (" << description << "): primal " << primal << ", dual " << dual
                                      << ", expected " << expected << ".\n";
                            passed = false;
                        }
                    }
                }
            }
        }
    }

    return passed;
}

bool ModelTestAntiEpigraphReconstruction()
{
    bool passed = true;

    for(const auto& mip : AvailableMIPSolversForEpigraphTests())
    {
        const auto mipSolver = mip.first;
        const auto& solverName = mip.second;

        for(bool nonlinear : { false, true })
        {

            for(bool maximize : { false, true })
            {

                for(const auto& parameters : std::vector<std::pair<double, double>> {
                        { 1.0, 0.0 }, { 2.5, 0.0 }, { 1.0, -3.25 }, { 2.5, -3.25 }, { -2.5, 3.25 } })
                {
                    const double coefficient = parameters.first;
                    const double constant = parameters.second;

                    for(bool useNLP : { false, true })
                    {
                        const double objectiveSign = maximize ? -1.0 : 1.0;
                        const double variableSign = objectiveSign * (coefficient > 0.0 ? 1.0 : -1.0);
                        const double minimum = nonlinear ? 9.0 : 4.0;
                        const double expected = objectiveSign * std::abs(coefficient) * minimum + constant;
                        const std::string description = solverName + (nonlinear ? "/exp" : "/quadratic")
                            + (maximize ? "/max" : "/min") + "/a=" + std::to_string(coefficient)
                            + "/b=" + std::to_string(constant) + (useNLP ? "/NLP" : "/MIP");

                        auto buildProblem = [=](const EnvironmentPtr& env)
                        {
                            auto problem = std::make_shared<Problem>(env);
                            auto x = std::make_shared<Variable>("x", E_VariableType::Real, -1.0, 1.0);
                            auto y = std::make_shared<Variable>("y", E_VariableType::Integer, -1.0, 1.0);
                            auto t = std::make_shared<Variable>("t", E_VariableType::Real, -100.0, 100.0);
                            problem->add({ x, y, t });

                            auto objective = std::make_shared<LinearObjectiveFunction>(maximize
                                    ? E_ObjectiveFunctionDirection::Maximize
                                    : E_ObjectiveFunctionDirection::Minimize);
                            objective->add(std::make_shared<LinearTerm>(coefficient, t));
                            objective->constant = constant;
                            problem->add(objective);

                            QuadraticConstraintPtr definition;

                            if(nonlinear)
                            {
                                auto constraint
                                    = std::make_shared<NonlinearConstraint>("definition", SHOT_DBL_MIN, 0.0);
                                auto exprX = std::make_shared<ExpressionVariable>(x);
                                auto exprY = std::make_shared<ExpressionVariable>(y);
                                auto sum = std::make_shared<ExpressionSum>(exprX, exprY);
                                auto terms = std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(exprX),
                                    std::make_shared<ExpressionExp>(std::make_shared<ExpressionNegate>(exprX)),
                                    std::make_shared<ExpressionExp>(sum));
                                terms->children.push_back(
                                    std::make_shared<ExpressionExp>(std::make_shared<ExpressionNegate>(sum)));
                                constraint->add(terms);
                                constraint->constant = 5.0;
                                definition = constraint;
                            }
                            else
                            {
                                definition = std::make_shared<QuadraticConstraint>("definition", SHOT_DBL_MIN, 0.0);
                                definition->add(std::make_shared<QuadraticTerm>(1.0, x, x));
                                definition->add(std::make_shared<QuadraticTerm>(1.0, x, y));
                                definition->add(std::make_shared<QuadraticTerm>(1.0, y, y));
                                definition->constant = 4.0;
                            }

                            definition->add(std::make_shared<LinearTerm>(-variableSign, t));
                            problem->add(std::static_pointer_cast<NumericConstraint>(definition));

                            return problem;
                        };

                        auto [solver, env] = SolveWithEpigraphStrategy(ES_ObjectiveEpigraphStrategy::ObjectiveFunction,
                            buildProblem, false, mipSolver,
                            [=](Solver& setupSolver)
                            {
                                setupSolver.updateSetting("Dual.MIP.NumberOfThreads", 1);
                                setupSolver.updateSetting("Termination.TimeLimit", 5.0);
                                setupSolver.updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
                                setupSolver.updateSetting("Termination.ObjectiveGap.Relative", 1e-6);
                                setupSolver.updateSetting("Presolve.FeasibilityBased.Use", false);
                                setupSolver.updateSetting("Presolve.RedundantConstraints.Use", false);
                                setupSolver.updateSetting("Primal.FixedInteger.Use", useNLP);
                                setupSolver.updateSetting("Primal.PolishSolution.NumberOfPoints", 0);
                                setupSolver.updateSetting("Primal.FixedInteger.SourceProblem", 1);
                                setupSolver.updateSetting("Primal.FixedInteger.CallStrategy", 0);
                                setupSolver.updateSetting("Primal.FixedInteger.Enumeration.UseInitially", useNLP);
                                setupSolver.updateSetting("Dual.TreeStrategy",
                                    useNLP && (mipSolver == ES_MIPSolver::Cplex || mipSolver == ES_MIPSolver::Gurobi)
                                        ? 0
                                        : 1);
                            });

                        if(!env->reformulatedProblem
                            || (IsPresolveUsed(env) && !IsObjectiveVariableSubstituted(env, 2)))
                        {
                            std::cout << "  FAILED (" << description << "): no antiepigraph reformulation.\n";
                            passed = false;
                            continue;
                        }

                        bool graphPassed = true;

                        // The substituted variable is recovered from its definition
                        std::vector<std::pair<double, double>> graphPoints;

                        if(IsPresolveUsed(env))
                            graphPoints = { { 0.0, 0.0 }, { 0.25, 1.0 }, { -0.5, -1.0 } };

                        for(const auto& [x, y] : graphPoints)
                        {
                            const double value = nonlinear
                                ? std::exp(x) + std::exp(-x) + std::exp(x + y) + std::exp(-x - y) + 5.0
                                : x * x + x * y + y * y + 4.0;
                            VectorDouble point { x, y, -17.0 };
                            env->presolvedProblem->recoverEliminatedVariables(point);

                            if(std::abs(point[2] - variableSign * value) > 1e-9
                                || !env->problem->areNumericConstraintsFulfilled(point, 1e-8)
                                || std::abs(env->problem->objectiveFunction->calculateValue(point)
                                       - (objectiveSign * std::abs(coefficient) * value + constant))
                                    > 1e-8)
                            {
                                std::cout << "  FAILED (" << description << "): reconstructed t=" << point[2]
                                          << ", expected " << variableSign * value << ".\n";
                                graphPassed = false;
                            }
                        }

                        if(!graphPassed)
                        {
                            passed = false;
                            continue;
                        }

                        if(!solver->solveProblem() || !solver->hasPrimalSolution())
                        {
                            std::cout << "  FAILED (" << description << "): no solution.\n";
                            passed = false;
                            continue;
                        }

                        const auto point = solver->getPrimalSolution().point;
                        const double primal = solver->getPrimalBound();
                        const double dual = solver->getGlobalDualBound();
                        const double tolerance = 1e-4;

                        if(std::abs(primal - expected) > tolerance || std::abs(dual - expected) > tolerance
                            || !env->problem->areNumericConstraintsFulfilled(point, 1e-5)
                            || !env->problem->areVariableBoundsFulfilled(point, 1e-5)
                            || !env->problem->areIntegralityConstraintsFulfilled(point, 1e-5)
                            || std::abs(env->problem->objectiveFunction->calculateValue(point) - primal) > tolerance
                            || (useNLP && env->solutionStatistics.numberOfProblemsFixedNLP == 0))
                        {
                            std::cout << "  FAILED (" << description << "): primal " << primal << ", dual " << dual
                                      << ", expected " << expected << ".\n";
                            passed = false;
                        }
                    }
                }
            }
        }
    }

    return passed;
}

bool ModelTestArgumentExtraction()
{
    // Linear arguments of nonlinear expressions are replaced by auxiliary variables w = a^T x + b. Equal arguments, in
    // different functions and constraints, share the variable. The convex problem
    //
    // minimize x1 + x2 + x3 + exp(0.5*x1 + x2)
    // s.t. exp(x1 + 2*x2) + exp(x1 + x3) <= 30
    //      -log(x1 + 2*x2) - log(2*x3 + 1) <= -1.5
    //      (x1 + x2)^2 + (x1 + x2 + x3)^2 <= 10
    //
    // has the arguments 0.5*x1 + x2, x1 + 2*x2 (twice), x1 + x3, x1 + x2 and x1 + x2 + x3 with at least two variables,
    // and 2*x3 + 1 with one. Its optimum must not depend on the extraction.

    auto makeVariable = [](const VariablePtr& variable) { return (std::make_shared<ExpressionVariable>(variable)); };

    auto makeLinear = [&](std::vector<std::pair<double, VariablePtr>> terms, double constant)
    {
        auto sum = std::make_shared<ExpressionSum>();

        for(auto& [coefficient, variable] : terms)
        {
            if(coefficient == 1.0)
                sum->children.push_back(makeVariable(variable));
            else
                sum->children.push_back(std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionConstant>(coefficient), makeVariable(variable)));
        }

        if(constant != 0.0)
            sum->children.push_back(std::make_shared<ExpressionConstant>(constant));

        return (sum);
    };

    auto solve = [&](int level, double& objectiveValue, int& numberOfArguments) -> bool
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Model.Reformulation.NonlinearExpressions.ExtractLinearArguments", level);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);
        solver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);

        auto problem = std::make_shared<Problem>(env);

        auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.1, 3.0);
        auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.1, 3.0);
        auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.1, 3.0);
        problem->add({ x1, x2, x3 });

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x1));
        objective->add(std::make_shared<LinearTerm>(1.0, x2));
        objective->add(std::make_shared<LinearTerm>(1.0, x3));
        objective->add(std::make_shared<ExpressionExp>(makeLinear({ { 0.5, x1 }, { 1.0, x2 } }, 0.0)));
        problem->add(objective);

        auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 30.0);
        c1->add(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionExp>(makeLinear({ { 1.0, x1 }, { 2.0, x2 } }, 0.0)),
            std::make_shared<ExpressionExp>(makeLinear({ { 1.0, x1 }, { 1.0, x3 } }, 0.0))));
        problem->add(c1);

        auto c2 = std::make_shared<NonlinearConstraint>("c2", SHOT_DBL_MIN, -1.5);
        c2->add(std::make_shared<ExpressionSum>(std::make_shared<ExpressionNegate>(std::make_shared<ExpressionLog>(
                                                    makeLinear({ { 1.0, x1 }, { 2.0, x2 } }, 0.0))),
            std::make_shared<ExpressionNegate>(std::make_shared<ExpressionLog>(makeLinear({ { 2.0, x3 } }, 1.0)))));
        problem->add(c2);

        auto c3 = std::make_shared<NonlinearConstraint>("c3", SHOT_DBL_MIN, 10.0);
        c3->add(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionSquare>(makeLinear({ { 1.0, x1 }, { 1.0, x2 } }, 0.0)),
            std::make_shared<ExpressionSquare>(makeLinear({ { 1.0, x1 }, { 1.0, x2 }, { 1.0, x3 } }, 0.0))));
        problem->add(c3);

        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << "  FAILED (level " << level << "): the problem could not be set.\n";
            return (false);
        }

        numberOfArguments = 0;
        bool passed = true;

        // The value of an auxiliary variable is that of its argument
        VectorDouble point { 0.7, 1.3, 2.1 };
        env->reformulatedProblem->augmentAuxiliaryVariableValues(point);

        for(auto& V : env->reformulatedProblem->auxiliaryVariables)
        {
            if(V->properties.auxiliaryType != E_AuxiliaryVariableType::LinearArgument)
                continue;

            numberOfArguments++;

            double value = V->constant;

            for(auto& T : V->linearTerms)
                value += T->coefficient * point[T->variable->getIndex()];

            if(std::abs(point[V->getIndex()] - value) > 1e-10)
            {
                std::cout << "  FAILED (level " << level << "): " << V->name << " = " << point[V->getIndex()]
                          << ", but its argument is " << value << ".\n";
                passed = false;
            }
        }

        // The equality constraints of the arguments are fulfilled by the auxiliary variable values
        for(auto& C : env->reformulatedProblem->linearConstraints)
        {
            if(C->name.rfind("s_arg_", 0) == 0 && C->calculateNumericValue(point).error > 1e-10)
            {
                std::cout << "  FAILED (level " << level << "): the constraint " << C->name
                          << " is not fulfilled by the values of the auxiliary variables.\n";
                passed = false;
            }
        }

        if(!solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "  FAILED (level " << level << "): no solution.\n";
            return (false);
        }

        objectiveValue = solver->getPrimalBound();

        // The solution is accepted within the tolerance for nonlinear constraints
        double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");
        auto maxError
            = env->problem
                  ->getMaxNumericConstraintValue(solver->getPrimalSolution().point, env->problem->numericConstraints)
                  .error;

        if(maxError > tolerance)
        {
            std::cout << "  FAILED (level " << level << "): the solution is not feasible, max error " << maxError
                      << ".\n";
            passed = false;
        }

        return (passed);
    };

    bool passed = true;
    double reference = 0.0;

    // The number of extracted arguments of each level
    const std::array<int, 4> expectedArguments { 0, 5, 5, 6 };

    for(int level = 0; level <= 3; level++)
    {
        double objectiveValue = 0.0;
        int numberOfArguments = 0;

        if(!solve(level, objectiveValue, numberOfArguments))
        {
            passed = false;
            continue;
        }

        if(numberOfArguments != expectedArguments[level])
        {
            std::cout << "  FAILED (level " << level << "): " << numberOfArguments << " arguments extracted, expected "
                      << expectedArguments[level] << ".\n";
            passed = false;
        }

        if(level == 0)
            reference = objectiveValue;
        else if(std::abs(objectiveValue - reference) > 1e-4 * std::max(1.0, std::abs(reference)))
        {
            std::cout << "  FAILED (level " << level << "): objective " << objectiveValue << ", but " << reference
                      << " without extraction.\n";
            passed = false;
        }
    }

    return passed;
}

// Verifies the outcome of FBBT: unchanged, reduced, and infeasible when a bound would empty the domain of a continuous
// or an integer variable. Such a bound is not applied and the problem keeps its bounds. The solver then terminates
// without iterations, unless Presolve.TerminateIfInfeasible is off.
bool ModelTestBoundTighteningOutcome()
{
    bool passed = true;

    struct Case
    {
        std::string name;
        SHOT::E_VariableType type;
        double lowerBound;
        double upperBound;
        double coefficient;
        double rowLowerBound;
        double rowUpperBound;
        SHOT::E_BoundTighteningOutcome expectedOutcome;
        double expectedUpperBound;
    };

    // The row is coefficient * x + coefficient * y in [rowLowerBound, rowUpperBound], with x and y in the same domain
    std::vector<Case> cases = {
        { "unchanged", SHOT::E_VariableType::Real, 0.0, 2.0, 1.0, SHOT_DBL_MIN, 10.0,
            SHOT::E_BoundTighteningOutcome::Unchanged, 2.0 },
        { "reduced", SHOT::E_VariableType::Real, 0.0, 10.0, 1.0, SHOT_DBL_MIN, 1.0,
            SHOT::E_BoundTighteningOutcome::Reduced, 1.0 },
        { "continuous contradiction", SHOT::E_VariableType::Real, 0.0, 2.0, 1.0, 5.0, SHOT_DBL_MAX,
            SHOT::E_BoundTighteningOutcome::Infeasible, 2.0 },
        // 2x + 2y >= 13 with y <= 3 gives x >= 3.5, which is rounded up to 4 for an integer x in [0, 3]
        { "integer contradiction", SHOT::E_VariableType::Integer, 0.0, 3.0, 2.0, 13.0, SHOT_DBL_MAX,
            SHOT::E_BoundTighteningOutcome::Infeasible, 3.0 },
    };

    for(auto& C : cases)
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        auto problem = std::make_shared<SHOT::Problem>(env);

        auto x = std::make_shared<SHOT::Variable>("x", C.type, C.lowerBound, C.upperBound);
        auto y = std::make_shared<SHOT::Variable>("y", C.type, C.lowerBound, C.upperBound);
        problem->add(SHOT::Variables { x, y });

        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
        problem->add(objective);

        auto row = std::make_shared<SHOT::LinearConstraint>("row", C.rowLowerBound, C.rowUpperBound);
        row->add(std::make_shared<SHOT::LinearTerm>(C.coefficient, x));
        row->add(std::make_shared<SHOT::LinearTerm>(C.coefficient, y));
        problem->add(row);

        problem->finalize();
        auto result = FeasibilityBasedBoundTightening::run(problem);

        std::cout << "\nSub-test: " << C.name << ": outcome " << static_cast<int>(result.getOutcome()) << ", "
                  << result.numberOfTightenedVariables << " tightened, " << result.numberOfContradictions
                  << " contradictions, x in [" << x->lowerBound << ", " << x->upperBound << "]\n";

        if(result.getOutcome() != C.expectedOutcome)
        {
            std::cout << "  FAILED: expected outcome " << static_cast<int>(C.expectedOutcome) << ".\n";
            passed = false;
        }

        if(x->lowerBound != C.lowerBound || x->upperBound != C.expectedUpperBound
            || y->upperBound != C.expectedUpperBound)
        {
            std::cout << "  FAILED: expected x and y in [" << C.lowerBound << ", " << C.expectedUpperBound << "].\n";
            passed = false;
        }

        if(C.expectedOutcome == SHOT::E_BoundTighteningOutcome::Reduced)
        {
            row->valueRHS = 0.5;
            auto next = FeasibilityBasedBoundTightening::run(problem);

            if(next.numberOfTightenedVariables != 2 || next.hasNewlyTightenedVariable)
            {
                std::cout << "  FAILED: further tightening of x and y should count both variables in this step.\n";
                passed = false;
            }
        }

        bool isContradiction = C.expectedOutcome == SHOT::E_BoundTighteningOutcome::Infeasible;

        if(isContradiction != (problem->numberOfBoundContradictions > 0))
        {
            std::cout << "  FAILED: the problem has " << problem->numberOfBoundContradictions << " contradictions.\n";
            passed = false;
        }
    }

    // Combining the results of several passes keeps the most significant outcome
    SHOT::BoundTighteningResult combined;
    SHOT::BoundTighteningResult reduced;
    reduced.numberOfTightenedVariables = 2;
    SHOT::BoundTighteningResult interrupted;
    interrupted.isInterrupted = true;

    combined += reduced;

    if(combined.getOutcome() != SHOT::E_BoundTighteningOutcome::Reduced)
    {
        std::cout << "  FAILED: a reduced pass gives a reduced result.\n";
        passed = false;
    }

    combined += interrupted;

    if(combined.getOutcome() != SHOT::E_BoundTighteningOutcome::Interrupted || combined.numberOfTightenedVariables != 2)
    {
        std::cout << "  FAILED: an interrupted pass gives an interrupted result that keeps the tightened count.\n";
        passed = false;
    }

    // x + y >= 5 with x, y in [0, 2], and a nonlinear constraint, since bound tightening is skipped for MILP problems
    for(bool terminateIfInfeasible : { true, false })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Presolve.TerminateIfInfeasible", terminateIfInfeasible);
        solver->updateSetting("Termination.IterationLimit", 5);
        auto problem = std::make_shared<SHOT::Problem>(env);

        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.0, 2.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 2.0);
        problem->add(SHOT::Variables { x, y });

        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
        problem->add(objective);

        auto row = std::make_shared<SHOT::LinearConstraint>("row", 5.0, SHOT_DBL_MAX);
        row->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
        row->add(std::make_shared<SHOT::LinearTerm>(1.0, y));
        problem->add(row);

        auto expression = std::make_shared<SHOT::ExpressionExp>(std::make_shared<SHOT::ExpressionVariable>(x));
        problem->add(std::make_shared<SHOT::NonlinearConstraint>("nonlinear", expression, SHOT_DBL_MIN, 100.0));
        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << "  FAILED: the problem could not be set.\n";
            passed = false;
            continue;
        }

        solver->solveProblem();

        // The report and the result files are also written without iterations
        solver->outputSolutionReport();

        if(solver->getResultsOSrL().empty() || solver->getResultsTrace().empty())
        {
            std::cout << "  FAILED: the results could not be written.\n";
            passed = false;
        }

        bool isTerminatedByBoundTightening = env->results->isInfeasibilityProven && env->results->iterations.empty();

        std::cout << "\nSub-test: solver with TerminateIfInfeasible " << terminateIfInfeasible
                  << ": termination reason " << static_cast<int>(solver->getTerminationReason()) << ", "
                  << env->results->iterations.size() << " iterations\n";

        if(isTerminatedByBoundTightening != terminateIfInfeasible
            || (terminateIfInfeasible
                && solver->getTerminationReason() != SHOT::E_TerminationReason::InfeasibleProblem))
        {
            std::cout << "  FAILED: expected the solver "
                      << (terminateIfInfeasible ? "to terminate as infeasible" : "to iterate") << ".\n";
            passed = false;
        }
    }

    return passed;
}

// Verifies that functions of arguments with known signs are rewritten in the reformulated problem: |e| becomes e or -e
// and the signed power becomes a power, while the functions of arguments that can have both signs are kept. Also
// checks that the square root of a square is the absolute value and that |-e| is |e|. Through the solver, the original
// problem keeps its functions, and the reformulated constraints have the same values within the bounds.
bool ModelTestKnownSignSimplification()
{
    bool passed = true;

    // Counts the nodes of a type in an expression
    std::function<int(const NonlinearExpressionPtr&, E_NonlinearExpressionTypes)> countNodes
        = [&countNodes](const NonlinearExpressionPtr& expression, E_NonlinearExpressionTypes type)
    {
        int count = (expression->getType() == type) ? 1 : 0;

        if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
        {
            count += countNodes(unary->child, type);
        }
        else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        {
            count += countNodes(binary->firstChild, type) + countNodes(binary->secondChild, type);
        }
        else if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            for(auto& C : general->children)
                count += countNodes(C, type);
        }

        return (count);
    };

    auto signedPower = [](double value, double exponent)
    { return (value >= 0.0 ? std::pow(value, exponent) : -std::pow(-value, exponent)); };

    // x in [1, 3] and w in [0.5, 2] are positive, y in [-4, -1] is negative and z in [-2, 2] has both signs
    auto makeVariables = []()
    {
        return (std::vector<VariablePtr> { std::make_shared<Variable>("x", E_VariableType::Real, 1.0, 3.0),
            std::make_shared<Variable>("y", E_VariableType::Real, -4.0, -1.0),
            std::make_shared<Variable>("z", E_VariableType::Real, -2.0, 2.0),
            std::make_shared<Variable>("w", E_VariableType::Real, 0.5, 2.0) });
    };

    auto variable = [](const VariablePtr& V) { return (std::make_shared<ExpressionVariable>(V)); };

    struct Case
    {
        std::string name;
        std::function<NonlinearExpressionPtr(const std::vector<VariablePtr>&)> expression;
        std::function<double(const VectorDouble&)> value;
        int expectedAbs;
        int expectedSignPower;
    };

    std::vector<Case> cases = {
        { "|x*w| with x*w >= 0",
            [&](auto& V)
            {
                return (std::make_shared<ExpressionAbs>(
                    std::make_shared<ExpressionProduct>(variable(V[0]), variable(V[3]))));
            },
            [](auto& p) { return (std::abs(p[0] * p[3])); }, 0, 0 },
        { "|y*w| with y*w <= 0",
            [&](auto& V)
            {
                return (std::make_shared<ExpressionAbs>(
                    std::make_shared<ExpressionProduct>(variable(V[1]), variable(V[3]))));
            },
            [](auto& p) { return (std::abs(p[1] * p[3])); }, 0, 0 },
        { "|z| with both signs", [&](auto& V) { return (std::make_shared<ExpressionAbs>(variable(V[2]))); },
            [](auto& p) { return (std::abs(p[2])); }, 1, 0 },
        { "|-z| is |z|", [&](auto& V)
            { return (std::make_shared<ExpressionAbs>(std::make_shared<ExpressionNegate>(variable(V[2])))); },
            [](auto& p) { return (std::abs(p[2])); }, 1, 0 },
        { "|-3*z| is 3*|z|",
            [&](auto& V)
            {
                return (std::make_shared<ExpressionAbs>(
                    std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(-3.0), variable(V[2]))));
            },
            [](auto& p) { return (3.0 * std::abs(p[2])); }, 1, 0 },
        { "signpower(x + w, 2) with x + w >= 0",
            [&](auto& V)
            {
                return (std::make_shared<ExpressionSignPower>(
                    std::make_shared<ExpressionSum>(variable(V[0]), variable(V[3])), 2.0));
            },
            [&](auto& p) { return (signedPower(p[0] + p[3], 2.0)); }, 0, 0 },
        { "signpower(y - w, 1.5) with y - w <= 0",
            [&](auto& V)
            {
                return (std::make_shared<ExpressionSignPower>(
                    std::make_shared<ExpressionSum>(variable(V[1]), std::make_shared<ExpressionNegate>(variable(V[3]))),
                    1.5));
            },
            [&](auto& p) { return (signedPower(p[1] - p[3], 1.5)); }, 0, 0 },
        { "signpower(z, 2) with both signs",
            [&](auto& V) { return (std::make_shared<ExpressionSignPower>(variable(V[2]), 2.0)); },
            [&](auto& p) { return (signedPower(p[2], 2.0)); }, 0, 1 },
        { "sqrt(y^2) is -y", [&](auto& V)
            { return (std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSquare>(variable(V[1])))); },
            [](auto& p) { return (std::abs(p[1])); }, 0, 0 },
        { "sqrt(z^2) is |z|", [&](auto& V)
            { return (std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSquare>(variable(V[2])))); },
            [](auto& p) { return (std::abs(p[2])); }, 1, 0 },
    };

    // Points within the bounds, with z of both signs
    std::vector<VectorDouble> points
        = { { 1.0, -4.0, -2.0, 0.5 }, { 2.3, -1.7, -0.6, 1.1 }, { 3.0, -1.0, 1.5, 2.0 }, { 1.4, -2.5, 0.0, 0.9 } };

    for(auto& C : cases)
    {
        auto caseSolver = createTestSolver();
        auto problem = std::make_shared<Problem>(caseSolver->getEnvironment());
        auto V = makeVariables();
        problem->add(Variables { V[0], V[1], V[2], V[3] });

        auto expression = simplify(simplifyKnownSigns(simplify(C.expression(V))));

        int numberOfAbs = countNodes(expression, E_NonlinearExpressionTypes::Abs);
        int numberOfSignPower = countNodes(expression, E_NonlinearExpressionTypes::SignPower);

        std::cout << "\nSub-test: " << C.name << ": " << *expression << "\n";

        if(numberOfAbs != C.expectedAbs || numberOfSignPower != C.expectedSignPower)
        {
            std::cout << "  FAILED: " << numberOfAbs << " absolute values and " << numberOfSignPower
                      << " signed powers, expected " << C.expectedAbs << " and " << C.expectedSignPower << ".\n";
            passed = false;
        }

        for(auto& P : points)
        {
            double value = expression->calculate(P);

            if(std::abs(value - C.value(P)) > 1e-12 * std::max(1.0, std::abs(C.value(P))))
            {
                std::cout << "  FAILED: the value is " << value << " instead of " << C.value(P) << ".\n";
                passed = false;
            }
        }
    }

    // Through the solver: two constraints with several terms of each kind that share variables
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);

    auto problem = std::make_shared<Problem>(env);
    auto V = makeVariables();
    problem->add(Variables { V[0], V[1], V[2], V[3] });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, V[0]));
    objective->add(std::make_shared<LinearTerm>(1.0, V[1]));
    objective->add(std::make_shared<LinearTerm>(-1.0, V[2]));
    objective->add(std::make_shared<LinearTerm>(1.0, V[3]));
    problem->add(objective);

    // |x*w| + |y*w| + |z| <= 6
    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 6.0);
    c1->add(std::make_shared<ExpressionSum>(NonlinearExpressions {
        std::make_shared<ExpressionAbs>(std::make_shared<ExpressionProduct>(variable(V[0]), variable(V[3]))),
        std::make_shared<ExpressionAbs>(std::make_shared<ExpressionProduct>(variable(V[1]), variable(V[3]))),
        std::make_shared<ExpressionAbs>(variable(V[2])) }));
    problem->add(c1);

    // signpower(x + w, 2) + signpower(y - w, 1.5) + signpower(z, 2) <= 5
    auto c2 = std::make_shared<NonlinearConstraint>("c2", SHOT_DBL_MIN, 5.0);
    c2->add(std::make_shared<ExpressionSum>(NonlinearExpressions {
        std::make_shared<ExpressionSignPower>(std::make_shared<ExpressionSum>(variable(V[0]), variable(V[3])), 2.0),
        std::make_shared<ExpressionSignPower>(
            std::make_shared<ExpressionSum>(variable(V[1]), std::make_shared<ExpressionNegate>(variable(V[3]))), 1.5),
        std::make_shared<ExpressionSignPower>(variable(V[2]), 2.0) }));
    problem->add(c2);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: the problem could not be set.\n";
        return (false);
    }

    auto countInProblem = [&countNodes](const ProblemPtr& P, E_NonlinearExpressionTypes type)
    {
        int count = 0;

        for(auto& C : P->nonlinearConstraints)
        {
            if(C->nonlinearExpression)
                count += countNodes(C->nonlinearExpression, type);
        }

        return (count);
    };

    // The original problem keeps its functions, and only the signed power of z remains in the reformulated problem,
    // since the reformulation turns the absolute value of z into linear constraints
    int originalAbs = countInProblem(env->problem, E_NonlinearExpressionTypes::Abs);
    int originalSignPower = countInProblem(env->problem, E_NonlinearExpressionTypes::SignPower);
    int reformulatedAbs = countInProblem(env->reformulatedProblem, E_NonlinearExpressionTypes::Abs);
    int reformulatedSignPower = countInProblem(env->reformulatedProblem, E_NonlinearExpressionTypes::SignPower);

    std::cout << "\nSub-test: solver: original " << originalAbs << " abs and " << originalSignPower
              << " signpower, reformulated " << reformulatedAbs << " abs and " << reformulatedSignPower
              << " signpower\n";

    if(originalAbs != 3 || originalSignPower != 3 || reformulatedAbs != 0 || reformulatedSignPower != 1)
    {
        std::cout << "  FAILED: expected 3 and 3 in the original problem, and 0 and 1 in the reformulated problem.\n";
        passed = false;
    }

    // The reformulated constraints have the values of the original ones
    for(auto& P : points)
    {
        auto point = P;
        env->reformulatedProblem->augmentAuxiliaryVariableValues(point);

        for(auto& name : { "c1", "c2" })
        {
            double originalValue = getConstraintAfterFinalize(env->problem, name)->calculateFunctionValue(P);
            double reformulatedValue
                = getConstraintAfterFinalize(env->reformulatedProblem, name)->calculateFunctionValue(point);

            if(std::abs(originalValue - reformulatedValue) > 1e-10 * std::max(1.0, std::abs(originalValue)))
            {
                std::cout << "  FAILED: " << name << " is " << reformulatedValue << " in the reformulated problem and "
                          << originalValue << " in the original problem.\n";
                passed = false;
            }
        }
    }

    if(!solver->solveProblem() || !solver->hasPrimalSolution())
    {
        std::cout << "  FAILED: no solution.\n";
        return (false);
    }

    double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");
    auto maxError
        = env->problem->getMaxNumericConstraintValue(
                          solver->getPrimalSolution().point, env->problem->numericConstraints)
              .error;

    std::cout << "\nSub-test: solver: objective " << solver->getPrimalBound() << ", max error " << maxError << "\n";

    if(maxError > tolerance)
    {
        std::cout << "  FAILED: the solution is not feasible in the original problem.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestConstantPowerSimplification()
{
    bool passed = true;

    std::function<int(const NonlinearExpressionPtr&, E_NonlinearExpressionTypes)> countNodes
        = [&countNodes](const NonlinearExpressionPtr& expression, E_NonlinearExpressionTypes type)
    {
        int count = (expression->getType() == type) ? 1 : 0;

        if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
        {
            count += countNodes(unary->child, type);
        }
        else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        {
            count += countNodes(binary->firstChild, type) + countNodes(binary->secondChild, type);
        }
        else if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            for(auto& C : general->children)
                count += countNodes(C, type);
        }

        return (count);
    };

    auto variable = [](const VariablePtr& V) { return (std::make_shared<ExpressionVariable>(V)); };
    auto constant = [](double value) { return (std::make_shared<ExpressionConstant>(value)); };

    // x in [-2, 3] and y in [-1, 2]
    auto makeVariables = []()
    {
        return (std::vector<VariablePtr> { std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 3.0),
            std::make_shared<Variable>("y", E_VariableType::Real, -1.0, 2.0) });
    };

    struct Case
    {
        std::string name;
        std::function<NonlinearExpressionPtr(const std::vector<VariablePtr>&)> expression;
        std::function<double(const VectorDouble&)> value;
        int expectedPower;
        int expectedExp;
    };

    std::vector<Case> cases = {
        { "2^x is exp(log(2)*x)",
            [&](auto& V) { return (std::make_shared<ExpressionPower>(constant(2.0), variable(V[0]))); },
            [](auto& p) { return (std::pow(2.0, p[0])); }, 0, 1 },
        { "0.5^y is exp(log(0.5)*y)",
            [&](auto& V) { return (std::make_shared<ExpressionPower>(constant(0.5), variable(V[1]))); },
            [](auto& p) { return (std::pow(0.5, p[1])); }, 0, 1 },
        { "3^(x - y) is exp(log(3)*x - log(3)*y)",
            [&](auto& V)
            {
                return (std::make_shared<ExpressionPower>(constant(3.0),
                    std::make_shared<ExpressionSum>(
                        variable(V[0]), std::make_shared<ExpressionNegate>(variable(V[1])))));
            },
            [](auto& p) { return (std::pow(3.0, p[0] - p[1])); }, 0, 1 },
        { "e^x is exp(x)",
            [&](auto& V) { return (std::make_shared<ExpressionPower>(constant(std::exp(1.0)), variable(V[0]))); },
            [](auto& p) { return (std::exp(p[0])); }, 0, 1 },
        { "1^x is 1", [&](auto& V) { return (std::make_shared<ExpressionPower>(constant(1.0), variable(V[0]))); },
            [](auto&) { return (1.0); }, 0, 0 },
        { "x^y is kept", [&](auto& V) { return (std::make_shared<ExpressionPower>(variable(V[0]), variable(V[1]))); },
            [](auto& p) { return (std::pow(p[0], p[1])); }, 1, 0 },
        { "2^x*0.5^y is exp(log(2)*x)*exp(log(0.5)*y)",
            [&](auto& V)
            {
                return (std::make_shared<ExpressionProduct>(
                    std::make_shared<ExpressionPower>(constant(2.0), variable(V[0])),
                    std::make_shared<ExpressionPower>(constant(0.5), variable(V[1]))));
            },
            [](auto& p) { return (std::pow(2.0, p[0]) * std::pow(0.5, p[1])); }, 0, 2 },
    };

    // Points within the bounds; x^y is only evaluated at positive x
    std::vector<VectorDouble> points = { { 0.5, -1.0 }, { 1.3, 0.7 }, { 3.0, 2.0 }, { 2.2, -0.4 } };

    for(auto& C : cases)
    {
        auto caseSolver = createTestSolver();
        auto problem = std::make_shared<Problem>(caseSolver->getEnvironment());
        auto V = makeVariables();
        problem->add(Variables { V[0], V[1] });

        auto expression = simplify(C.expression(V));

        int numberOfPower = countNodes(expression, E_NonlinearExpressionTypes::Power);
        int numberOfExp = countNodes(expression, E_NonlinearExpressionTypes::Exp);

        std::cout << "\nSub-test: " << C.name << ": " << *expression << "\n";

        if(numberOfPower != C.expectedPower || numberOfExp != C.expectedExp)
        {
            std::cout << "  FAILED: " << numberOfPower << " powers and " << numberOfExp << " exponentials, expected "
                      << C.expectedPower << " and " << C.expectedExp << ".\n";
            passed = false;
        }

        for(auto& P : points)
        {
            double value = expression->calculate(P);

            if(std::abs(value - C.value(P)) > 1e-12 * std::max(1.0, std::abs(C.value(P))))
            {
                std::cout << "  FAILED: the value is " << value << " instead of " << C.value(P) << ".\n";
                passed = false;
            }
        }
    }

    // Through the solver: min -x - y s.t. 2^x + 2^y <= 8 and 3^(x - y) + 3^(y - x) + 0.5^x <= 10, with the optimum
    // x = y = 2, and feasibility-based bound tightening gives x, y <= 3 from the first constraint
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
    problem->add(Variables { x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y));
    problem->add(objective);

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 8.0);
    c1->add(std::make_shared<ExpressionSum>(std::make_shared<ExpressionPower>(constant(2.0), variable(x)),
        std::make_shared<ExpressionPower>(constant(2.0), variable(y))));
    problem->add(c1);

    auto c2 = std::make_shared<NonlinearConstraint>("c2", SHOT_DBL_MIN, 10.0);
    c2->add(std::make_shared<ExpressionSum>(NonlinearExpressions {
        std::make_shared<ExpressionPower>(constant(3.0),
            std::make_shared<ExpressionSum>(variable(x), std::make_shared<ExpressionNegate>(variable(y)))),
        std::make_shared<ExpressionPower>(constant(3.0),
            std::make_shared<ExpressionSum>(variable(y), std::make_shared<ExpressionNegate>(variable(x)))),
        std::make_shared<ExpressionPower>(constant(0.5), variable(x)) }));
    problem->add(c2);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: the problem could not be set.\n";
        return (false);
    }

    int numberOfPower = 0;
    int numberOfExp = 0;

    for(auto& C : env->problem->nonlinearConstraints)
    {
        numberOfPower += countNodes(C->nonlinearExpression, E_NonlinearExpressionTypes::Power);
        numberOfExp += countNodes(C->nonlinearExpression, E_NonlinearExpressionTypes::Exp);

        if(C->properties.convexity != E_Convexity::Convex)
        {
            std::cout << "  FAILED: " << C->name << " is not convex.\n";
            passed = false;
        }
    }

    std::cout << "\nSub-test: solver: " << numberOfPower << " powers and " << numberOfExp << " exponentials, x in ["
              << env->problem->allVariables[0]->lowerBound << ", " << env->problem->allVariables[0]->upperBound
              << "], y in [" << env->problem->allVariables[1]->lowerBound << ", "
              << env->problem->allVariables[1]->upperBound << "]\n";

    if(numberOfPower != 0 || numberOfExp != 5)
    {
        std::cout << "  FAILED: expected 0 powers and 5 exponentials.\n";
        passed = false;
    }

    for(auto& V : env->problem->allVariables)
    {
        if(V->upperBound > 3.0 + 1e-6)
        {
            std::cout << "  FAILED: the upper bound of " << V->name << " is not tightened to 3.\n";
            passed = false;
        }
    }

    if(!solver->solveProblem() || !solver->hasPrimalSolution())
    {
        std::cout << "  FAILED: no solution.\n";
        return (false);
    }

    std::cout << "\nSub-test: solver: objective " << solver->getPrimalBound() << "\n";

    // Within the termination gap
    if(std::abs(solver->getPrimalBound() - (-4.0)) > 1e-2)
    {
        std::cout << "  FAILED: the objective is not -4.\n";
        passed = false;
    }

    return passed;
}

bool ModelTestComplementarityReformulation()
{
    // Two complementarity constraints that share y: x * y = 0 and y * z = 0, or x * y + y * z <= 0 with nonnegative
    // variables, in max x + 3y + z s.t. x + y + z <= 4. The optimum is 9 at (0, 3, 0), while the relaxation without
    // the complementarity constraints gives 10. Each pair gets a binary with linear constraints, or a SOS1 constraint,
    // so the reformulated problem is linear and solved to its global optimum with every MIP solver. The binary
    // constraints must hold at the solution with the values of the binaries calculated from it. With bounds over the
    // big-M limit, the automatic formulation uses SOS1 constraints, and the binary formulation reformulates nothing.
    // HiGHS does not support SOS1 constraints.

    bool passed = true;

    struct TestProblem
    {
        std::string description;
        bool isSum;
        int formulation;
        double maximumBigM;
        int expectedBinaries;
        int expectedSOS1;
    };

    using SHOT::ES_ComplementarityFormulation;
    auto binary = static_cast<int>(ES_ComplementarityFormulation::Binary);
    auto sos1 = static_cast<int>(ES_ComplementarityFormulation::SOS1);
    auto automatic = static_cast<int>(ES_ComplementarityFormulation::Automatic);
    auto none = static_cast<int>(ES_ComplementarityFormulation::None);

    std::vector<TestProblem> problems = { { "x * y = 0 and y * z = 0", false, binary, 1e6, 2, 0 },
        { "x * y + y * z <= 0", true, binary, 1e6, 2, 0 }, { "automatic, bounded", false, automatic, 1e6, 2, 0 },
        { "SOS1", false, sos1, 1e6, 0, 2 }, { "automatic, bounds over the big-M limit", false, automatic, 2.5, 0, 2 },
        { "binary, bounds over the big-M limit", false, binary, 2.5, 0, 0 },
        { "no reformulation", false, none, 1e6, 0, 0 } };

    auto createProblem = [&](const TestProblem& P, SHOT::EnvironmentPtr env)
    {
        auto problem = std::make_shared<SHOT::Problem>(env);
        auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, P.isSum ? 0.0 : -1.0, 2.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.0, 3.0);
        auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, 0.0, 2.0);
        problem->add(SHOT::Variables { x, y, z });

        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Maximize);
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
        objective->add(std::make_shared<SHOT::LinearTerm>(3.0, y));
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, z));
        problem->add(objective);

        auto capacity = std::make_shared<SHOT::LinearConstraint>("capacity", SHOT_DBL_MIN, 4.0);
        capacity->add(std::make_shared<SHOT::LinearTerm>(1.0, x));
        capacity->add(std::make_shared<SHOT::LinearTerm>(1.0, y));
        capacity->add(std::make_shared<SHOT::LinearTerm>(1.0, z));
        problem->add(capacity);

        if(P.isSum)
        {
            auto constraint = std::make_shared<SHOT::QuadraticConstraint>("complementarity", SHOT_DBL_MIN, 0.0);
            constraint->add(std::make_shared<SHOT::QuadraticTerm>(1.0, x, y));
            constraint->add(std::make_shared<SHOT::QuadraticTerm>(2.0, y, z));
            problem->add(constraint);
        }
        else
        {
            auto first = std::make_shared<SHOT::QuadraticConstraint>("complementarity1", 0.0, 0.0);
            first->add(std::make_shared<SHOT::QuadraticTerm>(1.0, x, y));
            problem->add(first);

            auto second = std::make_shared<SHOT::QuadraticConstraint>("complementarity2", 0.0, 0.0);
            second->add(std::make_shared<SHOT::QuadraticTerm>(-2.0, z, y));
            problem->add(second);
        }

        problem->finalize();
        return (problem);
    };

    std::vector<SHOT::ES_MIPSolver> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    mipSolvers.push_back(SHOT::ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    mipSolvers.push_back(SHOT::ES_MIPSolver::Highs);
#endif
#ifdef HAS_SCIP
    mipSolvers.push_back(SHOT::ES_MIPSolver::SCIP);
#endif

    for(auto mipSolver : mipSolvers)
    {
        for(auto& P : problems)
        {
            auto solver = createTestSolver();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
            solver->updateSetting("Termination.TimeLimit", 30.0);
            solver->updateSetting("Model.Reformulation.Complementarity.Formulation", P.formulation);
            solver->updateSetting("Model.Reformulation.Complementarity.MaximumBigM", P.maximumBigM);

            std::string description = P.description + " with MIP solver " + std::to_string((int)mipSolver);

            if(!solver->setProblem(createProblem(P, solver->getEnvironment())))
            {
                std::cout << "  FAILED: " << description << ": the problem could not be set.\n";
                passed = false;
                continue;
            }

            auto reformulatedProblem = solver->getReformulatedProblem();
            int numberOfBinaries = 0;

            for(auto& V : reformulatedProblem->auxiliaryVariables)
            {
                if(V->properties.auxiliaryType == SHOT::E_AuxiliaryVariableType::Complementarity)
                    numberOfBinaries++;
            }

            int numberOfSOS1 = static_cast<int>(reformulatedProblem->specialOrderedSets.size());
            int expectedSOS1 = (mipSolver == SHOT::ES_MIPSolver::Highs) ? 0 : P.expectedSOS1;

            std::cout << description << ": " << numberOfBinaries << " binaries, " << numberOfSOS1 << " SOS1\n";

            if(numberOfBinaries != P.expectedBinaries || numberOfSOS1 != expectedSOS1)
            {
                std::cout << "  FAILED: expected " << P.expectedBinaries << " binaries and " << expectedSOS1
                          << " SOS1 constraints.\n";
                passed = false;
            }

            // The other problems are not solved to optimality by every MIP solver, since x * y = 0 is nonconvex
            if(P.expectedBinaries == 0 && expectedSOS1 == 0)
                continue;

            if(reformulatedProblem->properties.numberOfQuadraticConstraints > 0
                || reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
            {
                std::cout << "  FAILED: the reformulated problem has quadratic or nonlinear constraints.\n";
                passed = false;
            }

            if(!solver->solveProblem())
            {
                std::cout << "  FAILED: the problem could not be solved.\n";
                passed = false;
                continue;
            }

            auto primalSolutions = solver->getPrimalSolutions();
            double dualBound = solver->getEnvironment()->results->getCurrentDualBound();

            if(primalSolutions.empty() || std::abs(primalSolutions[0].objValue - 9.0) > 1e-4
                || std::abs(dualBound - 9.0) > 1e-3)
            {
                std::cout << "  FAILED: expected the objective and dual bound 9, got "
                          << (primalSolutions.empty() ? SHOT_DBL_MAX : primalSolutions[0].objValue) << " and "
                          << dualBound << ".\n";
                passed = false;
                continue;
            }

            // The values of the auxiliary variables at the solution, in the order of their indexes
            auto point = primalSolutions[0].point;

            for(auto& V : reformulatedProblem->auxiliaryVariables)
            {
                point.resize(std::max(point.size(), (size_t)V->getIndex() + 1), 0.0);
                point[V->getIndex()] = V->calculate(point);
            }

            for(auto& C : reformulatedProblem->linearConstraints)
            {
                if(C->name.rfind("s_compl_", 0) != 0)
                    continue;

                double value = C->calculateFunctionValue(point);

                if(value < C->valueLHS - 1e-6 || value > C->valueRHS + 1e-6)
                {
                    std::cout << "  FAILED: the constraint " << C->name << " is violated at the solution: " << value
                              << " not in [" << C->valueLHS << ", " << C->valueRHS << "].\n";
                    passed = false;
                }
            }
        }
    }

    return (passed);
}

bool ModelTestProductOfSums()
{
    // Products of sums as written by a modeling system that does not expand them, e.g., AMPL, in
    // min (x - 10) * (x - 10) + (y - 1) * (y - 1)
    // s.t. (x + y) * (x + y) <= 20, (x + y) * (z + w) + (x + y) * (z - w) >= 1, sqrt((x - y) * (x - y) + 1) <= 5.
    // The objective becomes a convex quadratic function and the second constraint the quadratic 2xz + 2yz >= 1. The
    // equal factors in the first and the third constraint become squares, so that these stay convex. The optimum is
    // (x - 10)^2 + 1 at x = sqrt(20), y = 0, where the third constraint is not active.
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 20.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 5.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 5.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 5.0);
    problem->add(Variables { x, y, z, w });

    auto variable = [](const VariablePtr& V) { return (std::make_shared<ExpressionVariable>(V)); };
    auto constant = [](double value) { return (std::make_shared<ExpressionConstant>(value)); };
    auto sum = [](NonlinearExpressionPtr first, NonlinearExpressionPtr second)
    { return (std::make_shared<ExpressionSum>(first, second)); };
    auto product = [](NonlinearExpressionPtr first, NonlinearExpressionPtr second)
    { return (std::make_shared<ExpressionProduct>(first, second)); };
    auto negate = [](NonlinearExpressionPtr child) { return (std::make_shared<ExpressionNegate>(child)); };

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(sum(product(sum(variable(x), constant(-10.0)), sum(variable(x), constant(-10.0))),
        product(sum(variable(y), constant(-1.0)), sum(variable(y), constant(-1.0)))));
    problem->add(objective);

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 20.0);
    c1->add(product(sum(variable(x), variable(y)), sum(variable(x), variable(y))));
    problem->add(c1);

    auto c2 = std::make_shared<NonlinearConstraint>("c2", 1.0, SHOT_DBL_MAX);
    c2->add(sum(product(sum(variable(x), variable(y)), sum(variable(z), variable(w))),
        product(sum(variable(x), variable(y)), sum(variable(z), negate(variable(w))))));
    problem->add(c2);

    auto c3 = std::make_shared<NonlinearConstraint>("c3", SHOT_DBL_MIN, 5.0);
    c3->add(std::make_shared<ExpressionSquareRoot>(
        sum(product(sum(variable(x), negate(variable(y))), sum(variable(x), negate(variable(y)))), constant(1.0))));
    problem->add(c3);

    problem->finalize();

    if(!solver->setProblem(problem))
    {
        std::cout << "  FAILED: the problem could not be set.\n";
        return (false);
    }

    auto& objectiveFunction = env->problem->objectiveFunction;

    std::cout << "\nObjective: " << objectiveFunction << "\n";

    if(objectiveFunction->properties.classification != E_ObjectiveFunctionClassification::Quadratic
        || objectiveFunction->properties.convexity != E_Convexity::Convex)
    {
        std::cout << "  FAILED: the objective is not a convex quadratic function.\n";
        passed = false;
    }

    // The values must not change: at (x, y, z, w)
    std::vector<VectorDouble> points = { { 1.0, 2.0, 3.0, 4.0 }, { 4.5, 0.2, 0.0, 5.0 }, { 12.0, 3.5, 1.5, 0.5 } };

    for(auto& P : points)
    {
        double value = objectiveFunction->calculateValue(P);
        double expected = (P[0] - 10.0) * (P[0] - 10.0) + (P[1] - 1.0) * (P[1] - 1.0);

        if(std::abs(value - expected) > 1e-10)
        {
            std::cout << "  FAILED: the objective is " << value << " instead of " << expected << ".\n";
            passed = false;
        }
    }

    for(auto& C : env->problem->numericConstraints)
    {
        std::cout << "Constraint: " << *C << "\n";

        auto classification = C->properties.classification;
        bool isQuadratic = (classification == E_ConstraintClassification::Quadratic);

        if(C->name == "c2")
        {
            auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(C);

            if(!isQuadratic || !quadraticConstraint || quadraticConstraint->quadraticTerms.size() != 2)
            {
                std::cout << "  FAILED: c2 is not the quadratic constraint 2xz + 2yz >= 1.\n";
                passed = false;
            }

            // The constraint can be stored as -2xz - 2yz <= -1
            double sign = (C->valueRHS < SHOT_DBL_MAX) ? -1.0 : 1.0;

            for(auto& P : points)
            {
                double value = C->calculateFunctionValue(P);
                double expected = sign * 2.0 * (P[0] + P[1]) * P[2];

                if(std::abs(value - expected) > 1e-10)
                {
                    std::cout << "  FAILED: c2 is " << value << " instead of " << expected << ".\n";
                    passed = false;
                }
            }
        }
        else if(C->name == "c1" || C->name == "c3")
        {
            if(C->properties.convexity != E_Convexity::Convex)
            {
                std::cout << "  FAILED: " << C->name << " is not convex.\n";
                passed = false;
            }
        }
    }

    if(!solver->solveProblem() || !solver->hasPrimalSolution())
    {
        std::cout << "  FAILED: no solution.\n";
        return (false);
    }

    double optimum = (std::sqrt(20.0) - 10.0) * (std::sqrt(20.0) - 10.0) + 1.0;
    double dualBound = env->results->getGlobalDualBound();

    std::cout << "\nObjective " << solver->getPrimalBound() << ", dual bound " << dualBound << ", optimum " << optimum
              << "\n";

    // Within the termination gap
    if(std::abs(solver->getPrimalBound() - optimum) > 1e-2 || std::abs(dualBound - optimum) > 1e-2)
    {
        std::cout << "  FAILED: the problem is not solved to the optimum.\n";
        passed = false;
    }

    return passed;
}

// The bounds of a denominator that is a sum of variables with huge upper bounds can be [0, inf], where the product of
// the bounds is not a number. The bounds of the inverse and the quotient are then unbounded, instead of an interval
// error from the division by an interval that contains zero.
bool ModelTestInverseOfUnboundedDenominator()
{
    bool passed = true;

    auto makeVariable = [](const std::string& name, double lb, double ub)
    { return std::make_shared<SHOT::Variable>(name, SHOT::E_VariableType::Real, lb, ub); };

    auto x = makeVariable("x", 0.0, 1e308);
    auto y = makeVariable("y", 0.0, 1e308);

    auto sum = [&]()
    {
        SHOT::NonlinearExpressions terms;
        terms.add(std::make_shared<SHOT::ExpressionVariable>(x));
        terms.add(std::make_shared<SHOT::ExpressionVariable>(y));
        return (std::make_shared<SHOT::ExpressionSum>(terms));
    };

    auto check = [&passed](const std::string& description, const SHOT::NonlinearExpressionPtr& expression)
    {
        try
        {
            auto bounds = expression->getBounds();
            std::cout << "  " << description << ": [" << bounds.l() << ", " << bounds.u() << "]\n";

            if(bounds.l() != SHOT_DBL_MIN || bounds.u() != SHOT_DBL_MAX)
            {
                std::cout << "  FAILED: the bounds of " << description << " are not unbounded.\n";
                passed = false;
            }
        }
        catch(const SHOT::IntervalError&)
        {
            std::cout << "  FAILED: the bounds of " << description << " gave an interval error.\n";
            passed = false;
        }
    };

    std::cout << "Denominator bounds: [" << sum()->getBounds().l() << ", " << sum()->getBounds().u() << "]\n";

    check("1/(x + y)", std::make_shared<SHOT::ExpressionInvert>(sum()));
    check("1/-(x + y)", std::make_shared<SHOT::ExpressionInvert>(std::make_shared<SHOT::ExpressionNegate>(sum())));
    check("x/(x + y)", std::make_shared<SHOT::ExpressionDivide>(std::make_shared<SHOT::ExpressionVariable>(x), sum()));

    return passed;
}

// A constraint that is not defined at a point, here a quotient 0/0, has a value there that is not a number. The largest
// constraint value, e.g., in the check of primal solutions, regards it as the largest violation instead of ignoring it,
// both when it is the first constraint and when it is not.
bool ModelTestUndefinedConstraintValue()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto problem = std::make_shared<Problem>(solver->getEnvironment());
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 1.0);
    problem->add({ x, y });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);

    auto sum = [&]()
    {
        NonlinearExpressions terms;
        terms.add(std::make_shared<ExpressionVariable>(x));
        terms.add(std::make_shared<ExpressionVariable>(y));
        return (std::make_shared<ExpressionSum>(terms));
    };

    // x*y/(x + 1) <= 0.5 is defined everywhere, and x/(x + y) <= 1 and y/(x + y) <= 1 are not defined at (0, 0)
    auto defined = std::make_shared<NonlinearConstraint>("defined",
        std::make_shared<ExpressionDivide>(
            std::make_shared<ExpressionProduct>(NonlinearExpressions(
                { std::make_shared<ExpressionVariable>(x), std::make_shared<ExpressionVariable>(y) })),
            std::make_shared<ExpressionSum>(NonlinearExpressions(
                { std::make_shared<ExpressionVariable>(x), std::make_shared<ExpressionConstant>(1.0) }))),
        SHOT_DBL_MIN, 0.5);

    auto undefinedX = std::make_shared<NonlinearConstraint>("undefined_x",
        std::make_shared<ExpressionDivide>(std::make_shared<ExpressionVariable>(x), sum()), SHOT_DBL_MIN, 1.0);

    auto undefinedY = std::make_shared<NonlinearConstraint>("undefined_y",
        std::make_shared<ExpressionDivide>(std::make_shared<ExpressionVariable>(y), sum()), SHOT_DBL_MIN, 1.0);

    problem->add(defined);
    problem->add(undefinedX);
    problem->add(undefinedY);
    problem->finalize();

    VectorDouble point { 0.0, 0.0 };

    for(auto& C : problem->numericConstraints)
        std::cout << "  " << C->name << ": " << C->calculateFunctionValue(point) << '\n';

    auto check = [&](const std::string& description, const NumericConstraintValue& value)
    {
        std::cout << "  Largest value " << description << ": " << value.constraint->name << ", "
                  << value.normalizedValue << " (error " << value.error << ")\n";

        if(value.constraint->name == "defined" || !(value.error > 1.0))
        {
            std::cout << "  FAILED: the undefined constraint is not regarded as the largest violation " << description
                      << ".\n";
            passed = false;
        }
    };

    check("of the nonlinear constraints", problem->getMaxNumericConstraintValue(point, problem->nonlinearConstraints));
    check("of the numeric constraints", problem->getMaxNumericConstraintValue(point, problem->numericConstraints));

    // The undefined constraints first
    NonlinearConstraints reversed(problem->nonlinearConstraints.rbegin(), problem->nonlinearConstraints.rend());
    check("with the undefined constraints first", problem->getMaxNumericConstraintValue(point, reversed));

    return passed;
}

// A zero bound times an infinite one is zero in the interval products, so that, e.g., the bounds of x^2*y with x free
// and y nonnegative are [0, inf] and not [0, 0], which bound tightening used to fix a variable that equals -x^2*y to
bool ModelTestIntervalProductWithInfiniteBounds()
{
    bool passed = true;
    double infinity = std::numeric_limits<double>::infinity();

    auto check = [&passed](const std::string& description, Interval actual, double lower, double upper)
    {
        std::cout << "  " << description << ": [" << actual.l() << ", " << actual.u() << "]\n";

        if(actual.l() != lower || actual.u() != upper)
        {
            std::cout << "  FAILED: expected [" << lower << ", " << upper << "].\n";
            passed = false;
        }
    };

    Interval square(0.0, infinity);
    Interval nonnegative(0.0, SHOT_DBL_MAX);

    check("[0, inf] * [0, max]", square * nonnegative, 0.0, infinity);
    check("[0, max] * [0, inf]", nonnegative * square, 0.0, infinity);
    check("[-inf, 0] * [0, max]", Interval(-infinity, 0.0) * nonnegative, -infinity, 0.0);
    check("[-inf, inf] * [0, 0]", Interval(-infinity, infinity) * Interval(0.0), 0.0, 0.0);
    check("0 * [-inf, inf]", 0.0 * Interval(-infinity, infinity), 0.0, 0.0);
    check("[-inf, inf] * 0", Interval(-infinity, infinity) * 0.0, 0.0, 0.0);

    Interval product(1.0);
    product *= square;
    product *= nonnegative;
    check("1 * [0, inf] * [0, max] with *=", product, 0.0, infinity);

    Interval scaled(-infinity, infinity);
    scaled *= 0.0;
    check("[-inf, inf] *= 0", scaled, 0.0, 0.0);

    // The bounds of a term x^2*y as an expression
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5e303, 5e303);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto term = std::make_shared<ExpressionProduct>(
        std::make_shared<ExpressionSquare>(std::make_shared<ExpressionVariable>(x)),
        std::make_shared<ExpressionVariable>(y));
    check("x^2*y", term->getBounds(), 0.0, infinity);

    return passed;
}

// A convex quadratic objective function that is an expanded sum of squares of linear functions sharing variables,
// min (x + y - 1)^2 + (x - z + 2)^2 + (y + z)^2 = 2x^2 + 2y^2 + 2z^2 + 2xy - 2xz + 2yz + 2x - 2y - 4z + 5,
// whose matrix is singular, so that round-off makes its smallest eigenvalue slightly negative. With the decomposition,
// the MIP solver is given a weighted sum of squares of auxiliary variables; without it, the expanded terms. The
// optimum is 3, e.g., at (-1/3, 1/3, 2/3). Adding x^2 + y^2 + z^2 makes the matrix well-conditioned with eigenvalues
// 2, 8 and 8, so that the expanded terms are kept also with the decomposition; the optimum is then 3.5 at
// (-1/4, 1/4, 1/2). The same functions with all signs reversed are also maximized.
bool ModelTestQuadraticObjectiveDecomposition()
{
    bool passed = true;

    for(auto [decompose, wellConditioned, isMaximize] : { std::tuple { true, false, false }, { false, false, false },
            { true, true, false }, { true, false, true }, { false, false, true }, { true, true, true } })
    {
        double sign = isMaximize ? -1.0 : 1.0;
        double squareCoefficient = sign * (wellConditioned ? 3.0 : 2.0);
        double optimum = sign * (wellConditioned ? 3.5 : 3.0);

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Model.Reformulation.Quadratics.Decomposition.Objective", decompose);
        // A MIP solver without quadratic objective functions converges with cutting planes to the default gaps of 1e-3
        solver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -10.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -10.0, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, -10.0, 10.0);
        problem->add(Variables { x, y, z });

        auto objective = std::make_shared<QuadraticObjectiveFunction>(
            isMaximize ? E_ObjectiveFunctionDirection::Maximize : E_ObjectiveFunctionDirection::Minimize);
        objective->add(LinearTerms({ std::make_shared<LinearTerm>(sign * 2.0, x),
            std::make_shared<LinearTerm>(sign * -2.0, y), std::make_shared<LinearTerm>(sign * -4.0, z) }));
        objective->add(QuadraticTerms({ std::make_shared<QuadraticTerm>(squareCoefficient, x, x),
            std::make_shared<QuadraticTerm>(squareCoefficient, y, y),
            std::make_shared<QuadraticTerm>(squareCoefficient, z, z), std::make_shared<QuadraticTerm>(sign * 2.0, x, y),
            std::make_shared<QuadraticTerm>(sign * -2.0, x, z), std::make_shared<QuadraticTerm>(sign * 2.0, y, z) }));
        objective->constant = sign * 5.0;
        problem->add(objective);

        auto constraint = std::make_shared<LinearConstraint>("sum", SHOT_DBL_MIN, 5.0);
        constraint->add(LinearTerms({ std::make_shared<LinearTerm>(1.0, x), std::make_shared<LinearTerm>(1.0, y),
            std::make_shared<LinearTerm>(1.0, z) }));
        problem->add(constraint);

        problem->finalize();

        if(!solver->setProblem(problem))
        {
            std::cout << "  FAILED: the problem could not be set.\n";
            return (false);
        }

        // Only a MIP solver that supports a quadratic objective function is given one
        if(auto reformulatedObjective
            = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(env->reformulatedProblem->objectiveFunction))
        {
            size_t squares = 0;
            size_t bilinear = 0;

            for(auto& T : reformulatedObjective->quadraticTerms)
            {
                (T->firstVariable == T->secondVariable ? squares : bilinear)++;

                if(T->firstVariable == T->secondVariable && sign * T->coefficient < 0.0)
                {
                    std::cout << "  FAILED: a square in the objective function has the wrong sign.\n";
                    passed = false;
                }
            }

            std::cout << "  Decomposition " << (decompose ? "on" : "off")
                      << (wellConditioned ? ", well-conditioned" : ", singular")
                      << (isMaximize ? ", maximized" : ", minimized") << ": " << squares << " squares and " << bilinear
                      << " bilinear terms in the objective function\n";

            if(decompose && !wellConditioned && (bilinear > 0 || squares == 0))
            {
                std::cout << "  FAILED: the objective function is not a sum of squares.\n";
                passed = false;
            }
            else if((!decompose || wellConditioned) && bilinear != 3)
            {
                std::cout << "  FAILED: the objective function does not have the expanded terms.\n";
                passed = false;
            }
        }

        if(!solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "  FAILED: no solution.\n";
            return (false);
        }

        double dualBound = env->results->getGlobalDualBound();
        std::cout << "  Objective " << solver->getPrimalBound() << ", dual bound " << dualBound << "\n";

        if(std::abs(solver->getPrimalBound() - optimum) > 1e-4 || std::abs(dualBound - optimum) > 1e-4)
        {
            std::cout << "  FAILED: the problem is not solved to the optimum " << optimum << ".\n";
            passed = false;
        }
    }

    return passed;
}

// The convex quadratic part of a nonconvex objective function is decomposed into squares in the same way when the
// function is minimized and when its negation is maximized. The quadratic terms of
// x^6 - 3x^4 + y^6 - 3y^4 + 2z^2 + xz + yz + 0.5x^2 + 0.5y^2 share the variable z, and their matrix is positive
// definite, so that the LDL factorization does not fail.
bool ModelTestQuadraticDecompositionOfMaximizedObjective()
{
    bool passed = true;

    for(auto method :
        { ES_QuadraticDecomposition::EigenValueDecomposition, ES_QuadraticDecomposition::LDLDecomposition })
    {
        std::vector<std::string> reformulations;

        for(bool isMaximize : { false, true })
        {
            double sign = isMaximize ? -1.0 : 1.0;

            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));
            solver->updateSetting(
                "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
            solver->updateSetting("Model.Reformulation.Quadratics.Decomposition.Method", static_cast<int>(method));

            auto problem = std::make_shared<Problem>(env);
            auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5.0, 5.0);
            auto y = std::make_shared<Variable>("y", E_VariableType::Real, -5.0, 5.0);
            auto z = std::make_shared<Variable>("z", E_VariableType::Real, -5.0, 5.0);
            problem->add(Variables { x, y, z });

            auto objective = std::make_shared<NonlinearObjectiveFunction>(
                isMaximize ? E_ObjectiveFunctionDirection::Maximize : E_ObjectiveFunctionDirection::Minimize);
            objective->add(QuadraticTerms({ std::make_shared<QuadraticTerm>(sign * 2.0, z, z),
                std::make_shared<QuadraticTerm>(sign * 1.0, x, z), std::make_shared<QuadraticTerm>(sign * 1.0, y, z),
                std::make_shared<QuadraticTerm>(sign * 0.5, x, x),
                std::make_shared<QuadraticTerm>(sign * 0.5, y, y) }));

            for(auto& V : { x, y })
            {
                objective->add(std::make_shared<SignomialTerm>(
                    sign * 1.0, SignomialElements { std::make_shared<SignomialElement>(V, 6.0) }));
                objective->add(std::make_shared<SignomialTerm>(
                    sign * -3.0, SignomialElements { std::make_shared<SignomialElement>(V, 4.0) }));
            }

            problem->add(objective);
            problem->finalize();

            if(!solver->setProblem(problem))
            {
                std::cout << "  FAILED: the problem could not be set.\n";
                return (false);
            }

            int numberOfComponents = 0;
            std::stringstream reformulation;

            for(auto& V : env->reformulatedProblem->allVariables)
            {
                reformulation << V << '\n';

                if(V->name.rfind("q_evd_", 0) == 0 || V->name.rfind("q_ldl_", 0) == 0)
                    numberOfComponents++;
            }

            for(auto& C : env->reformulatedProblem->numericConstraints)
                reformulation << C << '\n';

            std::cout << "  Decomposition " << static_cast<int>(method)
                      << (isMaximize ? ", maximized: " : ", minimized: ") << numberOfComponents << " components\n";

            // A component with only one variable does not get a variable of its own
            if(numberOfComponents < 2)
            {
                std::cout << "  FAILED: the quadratic terms are not decomposed.\n";
                passed = false;
            }

            reformulations.push_back(reformulation.str());
        }

        if(reformulations[0] != reformulations[1])
        {
            std::cout << "  FAILED: the reformulated problems differ.\nMinimized:\n"
                      << reformulations[0] << "\nMaximized:\n"
                      << reformulations[1] << '\n';
            passed = false;
        }
    }

    return passed;
}

bool ModelTestSecondOrderConeReformulation()
{
    // Two cones that share x1 and x2: the rotated cone 2*x1^2 + 2*x2^2 <= 4*t*y with a binary y, and the cone
    // x1^2 + x2^2 <= 4*s^2, in min t + s s.t. x1 + x2 >= 2. Their quadratic functions are nonconvex, but they are
    // rewritten as convex Euclidean norm constraints, so the problem is solved as a convex one. The optimum is
    // 1 + sqrt(2)/2 at x1 = x2 = y = 1, t = 1 and s = sqrt(2)/2.

    bool passed = true;

    auto createProblem = [](SHOT::EnvironmentPtr env)
    {
        auto problem = std::make_shared<SHOT::Problem>(env);
        auto x1 = std::make_shared<SHOT::Variable>("x1", SHOT::E_VariableType::Real, -5.0, 5.0);
        auto x2 = std::make_shared<SHOT::Variable>("x2", SHOT::E_VariableType::Real, -5.0, 5.0);
        auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Binary, 0.0, 1.0);
        auto t = std::make_shared<SHOT::Variable>("t", SHOT::E_VariableType::Real, 0.0, 100.0);
        auto s = std::make_shared<SHOT::Variable>("s", SHOT::E_VariableType::Real, 0.0, 10.0);
        problem->add(SHOT::Variables { x1, x2, y, t, s });

        auto objective = std::make_shared<SHOT::LinearObjectiveFunction>(SHOT::E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, t));
        objective->add(std::make_shared<SHOT::LinearTerm>(1.0, s));
        problem->add(objective);

        auto sum = std::make_shared<SHOT::LinearConstraint>("sum", 2.0, SHOT_DBL_MAX);
        sum->add(std::make_shared<SHOT::LinearTerm>(1.0, x1));
        sum->add(std::make_shared<SHOT::LinearTerm>(1.0, x2));
        problem->add(sum);

        auto rotated = std::make_shared<SHOT::QuadraticConstraint>("rotated", SHOT_DBL_MIN, 0.0);
        rotated->add(std::make_shared<SHOT::QuadraticTerm>(2.0, x1, x1));
        rotated->add(std::make_shared<SHOT::QuadraticTerm>(2.0, x2, x2));
        rotated->add(std::make_shared<SHOT::QuadraticTerm>(-4.0, t, y));
        problem->add(rotated);

        // Given as 4*s^2 - x1^2 - x2^2 >= 0, which is rewritten with an upper bound when the problem is finalized
        auto standard = std::make_shared<SHOT::QuadraticConstraint>("standard", 0.0, SHOT_DBL_MAX);
        standard->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, x1, x1));
        standard->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, x2, x2));
        standard->add(std::make_shared<SHOT::QuadraticTerm>(4.0, s, s));
        problem->add(standard);

        problem->finalize();
        return (problem);
    };

    // The detection of the cones, and of some constraints that are not cones
    {
        auto solver = createTestSolver();
        auto problem = createProblem(solver->getEnvironment());

        for(auto& C : problem->quadraticConstraints)
        {
            auto cone = C->getSecondOrderCone();

            // The rotated cone is ||(2*sqrt(2)*x1, 2*sqrt(2)*x2, 2*t - 2*y)|| <= 2*t + 2*y and the other one
            // ||(x1, x2)|| <= 2*s
            bool isRotated = C->name == "rotated";
            bool isExpected = cone && cone->normArguments.size() == (isRotated ? 3 : 2)
                && cone->upperBound.terms.size() == (isRotated ? 2 : 1) && cone->upperBound.constant == 0.0;

            for(size_t i = 0; isExpected && i < cone->normArguments.size(); i++)
            {
                auto& argument = cone->normArguments[i];
                double expected = (i < 2) ? (isRotated ? 2.0 * std::sqrt(2.0) : 1.0) : 2.0;

                isExpected = argument.terms.size() == (i < 2 ? 1 : 2) && argument.constant == 0.0
                    && std::abs(argument.terms[0].first - expected) < 1e-12;
            }

            for(size_t i = 0; isExpected && i < cone->upperBound.terms.size(); i++)
                isExpected = cone->upperBound.terms[i].first == 2.0;

            if(!isExpected)
            {
                std::cout << "  FAILED: the constraint " << C->name << " is not detected as the expected cone.\n";
                passed = false;
            }
        }

        auto x1 = problem->getVariable(0);
        auto x2 = problem->getVariable(1);
        auto y = problem->getVariable(2);
        auto t = problem->getVariable(3);

        // x2 may be negative, a term has a linear term, and the right-hand side is not zero
        auto negativeFactor = std::make_shared<SHOT::QuadraticConstraint>("negativeFactor", SHOT_DBL_MIN, 0.0);
        negativeFactor->add(std::make_shared<SHOT::QuadraticTerm>(1.0, x1, x1));
        negativeFactor->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, x2, t));

        auto withLinearTerm = std::make_shared<SHOT::QuadraticConstraint>("withLinearTerm", SHOT_DBL_MIN, 0.0);
        withLinearTerm->add(std::make_shared<SHOT::QuadraticTerm>(1.0, x1, x1));
        withLinearTerm->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, y, t));
        withLinearTerm->add(std::make_shared<SHOT::LinearTerm>(1.0, x2));

        auto nonzeroBound = std::make_shared<SHOT::QuadraticConstraint>("nonzeroBound", SHOT_DBL_MIN, 1.0);
        nonzeroBound->add(std::make_shared<SHOT::QuadraticTerm>(1.0, x1, x1));
        nonzeroBound->add(std::make_shared<SHOT::QuadraticTerm>(-1.0, y, t));

        for(auto& C : { negativeFactor, withLinearTerm, nonzeroBound })
        {
            if(C->getSecondOrderCone())
            {
                std::cout << "  FAILED: the constraint " << C->name << " is detected as a cone.\n";
                passed = false;
            }
        }
    }

    std::vector<SHOT::ES_MIPSolver> mipSolvers;
#ifdef HAS_CPLEX
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    mipSolvers.push_back(SHOT::ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    mipSolvers.push_back(SHOT::ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    mipSolvers.push_back(SHOT::ES_MIPSolver::Highs);
#endif
#ifdef HAS_SCIP
    mipSolvers.push_back(SHOT::ES_MIPSolver::SCIP);
#endif

    for(auto mipSolver : mipSolvers)
    {
        for(bool useConeReformulation : { true, false })
        {
            auto solver = createTestSolver();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(SHOT::E_LogLevel::Error));
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
            solver->updateSetting("Termination.TimeLimit", 30.0);
            solver->updateSetting("Model.Reformulation.Quadratics.SecondOrderCones", useConeReformulation);

            // Presolve fixes y to 1 and would otherwise fold it, so that the rotated cone becomes a convex quadratic
            // constraint that is not reformulated
            solver->updateSetting("Presolve.FoldFixedVariables.Use", false);

            // The quadratic constraints would otherwise be given to MIP solvers that support nonconvex ones
            solver->updateSetting("Model.Reformulation.Quadratics.Strategy",
                static_cast<int>(SHOT::ES_QuadraticProblemStrategy::ConvexQuadraticallyConstrained));

            std::string description = std::string(useConeReformulation ? "with" : "without")
                + " the cone reformulation and MIP solver " + std::to_string((int)mipSolver);

            if(!solver->setProblem(createProblem(solver->getEnvironment())))
            {
                std::cout << "  FAILED: " << description << ": the problem could not be set.\n";
                passed = false;
                continue;
            }

            auto reformulatedProblem = solver->getReformulatedProblem();
            bool isConvex = reformulatedProblem->properties.convexity == SHOT::E_ProblemConvexity::Convex;

            std::cout << description << ": the reformulated problem is " << (isConvex ? "" : "not ") << "convex\n";

            if(isConvex != useConeReformulation)
            {
                std::cout << "  FAILED: the reformulated problem should " << (useConeReformulation ? "" : "not ")
                          << "be convex.\n";
                passed = false;
                continue;
            }

            if(!useConeReformulation)
                continue;

            // The reformulated constraints have the same feasible set as the cones. The bound tightening can fix y to
            // 1, since the problem is infeasible for y = 0, so the points are within these bounds.
            auto originalProblem = solver->getEnvironment()->problem;
            std::vector<SHOT::VectorDouble> points
                = { { 1.0, 1.0, 1.0, 1.0, 0.75 }, { 1.0, 1.0, 1.0, 0.9, 0.75 }, { 1.0, 1.0, 1.0, 0.95, 0.7 },
                      { 0.0, 0.0, 1.0, 0.0, 0.0 }, { -2.0, 1.0, 1.0, 2.5, 1.2 }, { -2.0, 1.0, 1.0, 2.6, 1.1 } };

            for(auto& C : originalProblem->quadraticConstraints)
            {
                SHOT::NumericConstraintPtr reformulated;

                for(auto& RC : reformulatedProblem->numericConstraints)
                {
                    if(RC->name == C->name)
                        reformulated = RC;
                }

                if(!reformulated || reformulated->properties.convexity != SHOT::E_Convexity::Convex)
                {
                    std::cout << "  FAILED: the constraint " << C->name << " is not reformulated as convex.\n";
                    passed = false;
                    continue;
                }

                for(auto& P : points)
                {
                    auto reformulatedPoint = P;
                    reformulatedPoint.resize(reformulatedProblem->properties.numberOfVariables, 0.0);

                    bool isFeasible = C->calculateFunctionValue(P) <= C->valueRHS + 1e-10;
                    bool isReformulatedFeasible
                        = reformulated->calculateFunctionValue(reformulatedPoint) <= reformulated->valueRHS + 1e-10;

                    if(isFeasible != isReformulatedFeasible)
                    {
                        std::cout << "  FAILED: the constraint " << C->name
                                  << " and its reformulation differ in feasibility at a point.\n";
                        passed = false;
                    }
                }
            }

            if(!solver->solveProblem())
            {
                std::cout << "  FAILED: the problem could not be solved.\n";
                passed = false;
                continue;
            }

            auto primalSolutions = solver->getPrimalSolutions();
            double dualBound = solver->getEnvironment()->results->getCurrentDualBound();
            double optimum = 1.0 + std::sqrt(2.0) / 2.0;

            if(primalSolutions.empty() || std::abs(primalSolutions[0].objValue - optimum) > 1e-3
                || std::abs(dualBound - optimum) > 2e-3)
            {
                std::cout << "  FAILED: expected the objective and dual bound " << optimum << ", got "
                          << (primalSolutions.empty() ? SHOT_DBL_MAX : primalSolutions[0].objValue) << " and "
                          << dualBound << ".\n";
                passed = false;
            }
        }
    }

    return (passed);
}

// The weights of an SOS2 give the order of its variables, also when the variables are stored in another order, as the
// AMPL reader does. Two variables are adjacent only in the order of the weights.
bool ModelTestPointEvaluationSOSWeights()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto problem = std::make_shared<Problem>(solver->getEnvironment());
    auto x1 = std::make_shared<Variable>("x1", E_VariableType::Real, 0.0, 1.0);
    auto x2 = std::make_shared<Variable>("x2", E_VariableType::Real, 0.0, 1.0);
    auto x3 = std::make_shared<Variable>("x3", E_VariableType::Real, 0.0, 1.0);
    problem->add({ x1, x2, x3 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x1));
    problem->add(objective);

    // The order of the weights is x1, x3, x2
    problem->add(
        std::make_shared<SpecialOrderedSet>(E_SOSType::Two, Variables { x1, x2, x3 }, VectorDouble { 1.0, 3.0, 2.0 }));
    problem->finalize();

    auto sosViolation = [&](const VectorDouble& point)
    {
        auto evaluation = evaluatePoint(problem, point, 1e-6, 1e-6, 1e-6);

        for(auto& V : evaluation.violations)
        {
            if(V.type == "SOS2")
                return (V.amount);
        }

        return (0.0);
    };

    double adjacentInWeights = sosViolation({ 1.0, 0.0, 1.0 });
    double adjacentInList = sosViolation({ 1.0, 1.0, 0.0 });

    std::cout << "  SOS2 violation with x1 and x3 nonzero: " << adjacentInWeights << '\n';
    std::cout << "  SOS2 violation with x1 and x2 nonzero: " << adjacentInList << '\n';

    if(adjacentInWeights != 0.0)
    {
        std::cout << "  FAILED: x1 and x3 are adjacent in the order of the weights.\n";
        passed = false;
    }

    if(adjacentInList != 1.0)
    {
        std::cout << "  FAILED: x1 and x2 are not adjacent in the order of the weights.\n";
        passed = false;
    }

    return (passed);
}

bool ModelTestBoundTighteningMinimumImprovement()
{
    // x <= 0.99 y and y <= 0.99 x tighten the upper bounds of the continuous variables x and y in [0, 10] by 1% in
    // every pass, without end, and z + x <= 10 tightens z in [0, 100] to [0, 10] in the first pass. With a minimal
    // improvement of 5%, the second pass is the last one, and its improvements are applied. An integer variable i in
    // [0, 1000] with i <= 100 x, which is tightened by about 2% in every pass, and a variable u without a finite lower
    // bound with u <= x - 5 keep the passes going.

    bool passed = true;
    const int maxPasses = 50;

    auto createProblem = [&](EnvironmentPtr env, double minimumImprovement, bool hasInteger, bool hasUnbounded)
    {
        DisableBoundTighteningTimeLimit(env);
        env->settings->updateSetting("Presolve.FeasibilityBased.MaxPasses", maxPasses);
        env->settings->updateSetting("Presolve.FeasibilityBased.MinImprovement.Relative", minimumImprovement);

        auto problem = std::make_shared<Problem>(env);
        problem->name = "minimum improvement";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 100.0);
        problem->add(Variables { x, y, z });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(objective);

        auto c1 = std::make_shared<LinearConstraint>("c1", SHOT_DBL_MIN, 0.0);
        c1->add(std::make_shared<LinearTerm>(1.0, x));
        c1->add(std::make_shared<LinearTerm>(-0.99, y));
        problem->add(c1);

        auto c2 = std::make_shared<LinearConstraint>("c2", SHOT_DBL_MIN, 0.0);
        c2->add(std::make_shared<LinearTerm>(1.0, y));
        c2->add(std::make_shared<LinearTerm>(-0.99, x));
        problem->add(c2);

        auto c3 = std::make_shared<LinearConstraint>("c3", SHOT_DBL_MIN, 10.0);
        c3->add(std::make_shared<LinearTerm>(1.0, z));
        c3->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(c3);

        if(hasInteger)
        {
            auto i = std::make_shared<Variable>("i", E_VariableType::Integer, 0.0, 1000.0);
            problem->add(i);

            auto c4 = std::make_shared<LinearConstraint>("c4", SHOT_DBL_MIN, 0.0);
            c4->add(std::make_shared<LinearTerm>(1.0, i));
            c4->add(std::make_shared<LinearTerm>(-100.0, x));
            problem->add(c4);
        }

        if(hasUnbounded)
        {
            auto u = std::make_shared<Variable>("u", E_VariableType::Real, SHOT_DBL_MIN, 5.0);
            problem->add(u);

            auto c5 = std::make_shared<LinearConstraint>("c5", SHOT_DBL_MIN, -5.0);
            c5->add(std::make_shared<LinearTerm>(1.0, u));
            c5->add(std::make_shared<LinearTerm>(-1.0, x));
            problem->add(c5);
        }

        problem->finalize();
        return (problem);
    };

    auto check = [&](const std::string& testCase, double minimumImprovement, bool hasInteger, bool hasUnbounded,
                     int expectedPasses)
    {
        auto solver = createTestSolver();
        auto problem = createProblem(solver->getEnvironment(), minimumImprovement, hasInteger, hasUnbounded);
        auto result = FeasibilityBasedBoundTightening::run(problem);

        if(result.numberOfPasses != expectedPasses)
        {
            std::cout << "  FAILED (" << testCase << "): " << result.numberOfPasses << " passes instead of "
                      << expectedPasses << ".\n";
            passed = false;
        }

        // Each pass tightens x with the bound of y from the pass before, and then y with the new bound of x
        double expectedX = 10.0 * std::pow(0.99, 2 * expectedPasses - 1);
        auto& x = problem->allVariables[0];
        auto& z = problem->allVariables[2];

        if(std::abs(x->upperBound - expectedX) > 1e-9)
        {
            std::cout << "  FAILED (" << testCase << "): the upper bound of x is " << x->upperBound << " instead of "
                      << expectedX << ".\n";
            passed = false;
        }

        if(z->upperBound != 10.0)
        {
            std::cout << "  FAILED (" << testCase << "): the upper bound of z is " << z->upperBound
                      << " instead of 10.\n";
            passed = false;
        }
    };

    check("no minimum", 0.0, false, false, maxPasses);
    check("minimum 5%", 0.05, false, false, 2);
    check("minimum 5% with an integer variable", 0.05, true, false, maxPasses);
    check("minimum 5% with an unbounded variable", 0.05, false, true, maxPasses);

    return passed;
}

// The problem read back from the OSiL document has the same variables, constraints and special ordered sets, and the
// same values of the objective function and the constraints at points within the bounds
static bool CompareOSiLRoundTrip(const ProblemPtr& problem, const std::string& directory, const std::string& name)
{
    std::string contents;

    try
    {
        contents = getProblemAsOSiL(problem);
    }
    catch(const std::exception& e)
    {
        std::cout << "  FAILED (" << name << "): the problem is not written, since " << e.what() << ".\n";
        return (false);
    }

    auto filename = directory + "/" + name + ".osil";

    if(!Utilities::writeStringToFile(filename, contents))
    {
        std::cout << "  FAILED (" << name << "): could not write " << filename << ".\n";
        return (false);
    }

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    auto readProblem = std::make_shared<Problem>(env);

    if(ModelingSystemOSiL(env).createProblem(readProblem, filename) != E_ProblemCreationStatus::NormalCompletion)
    {
        std::cout << "  FAILED (" << name << "): could not read " << filename << ".\n";
        return (false);
    }

    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  FAILED (" << name << "): " << message << ".\n";
        passed = false;
    };

    if(readProblem->allVariables.size() != problem->allVariables.size())
    {
        fail(fmt::format("{} variables instead of {}", readProblem->allVariables.size(), problem->allVariables.size()));
        return (false);
    }

    for(size_t i = 0; i < problem->allVariables.size(); i++)
    {
        auto& V = problem->allVariables[i];
        auto& R = readProblem->allVariables[i];

        bool isSemi
            = V->properties.type == E_VariableType::Semicontinuous || V->properties.type == E_VariableType::Semiinteger;

        // A semicontinuous variable without a semibound is a continuous variable, and the semibound only matters for
        // these variables
        bool isSemiBoundMissing = isSemi && (std::isnan(V->semiBound) || V->semiBound == 0.0);
        bool isSameSemiBound = !isSemi || isSemiBoundMissing || V->semiBound == R->semiBound;

        // The reader limits a missing bound of a continuous variable to 1e50
        auto isSameBound = [](double bound, double readBound)
        {
            return (bound == readBound
                || (std::abs(bound) >= 1e50 && std::abs(readBound) >= 1e50 && bound * readBound > 0));
        };

        if(R->name != V->name || (R->properties.type != V->properties.type && !isSemiBoundMissing)
            || !isSameBound(V->lowerBound, R->lowerBound) || !isSameBound(V->upperBound, R->upperBound)
            || !isSameSemiBound)
        {
            fail(fmt::format("the variable {} is read back as {} of type {} in [{}, {}] with the semibound {}, instead "
                             "of type {} in [{}, {}] with the semibound {}",
                V->name, R->name, static_cast<int>(R->properties.type), R->lowerBound, R->upperBound, R->semiBound,
                static_cast<int>(V->properties.type), V->lowerBound, V->upperBound, V->semiBound));
        }
    }

    std::map<std::string, NumericConstraintPtr> readConstraints;

    for(auto& C : readProblem->numericConstraints)
        readConstraints[C->name] = C;

    if(readProblem->numericConstraints.size() != problem->numericConstraints.size())
    {
        fail(fmt::format("{} constraints instead of {}", readProblem->numericConstraints.size(),
            problem->numericConstraints.size()));
    }

    if(readProblem->objectiveFunction->direction != problem->objectiveFunction->direction)
        fail("the objective function has another direction");

    if(readProblem->specialOrderedSets.size() != problem->specialOrderedSets.size())
    {
        fail(fmt::format("{} special ordered sets instead of {}", readProblem->specialOrderedSets.size(),
            problem->specialOrderedSets.size()));
    }
    else
    {
        for(size_t i = 0; i < problem->specialOrderedSets.size(); i++)
        {
            auto& S = problem->specialOrderedSets[i];
            auto& R = readProblem->specialOrderedSets[i];

            // Written in the order of the weights
            auto variables = S->variables;

            if(S->weights.size() == S->variables.size())
            {
                std::vector<size_t> order(S->variables.size());
                std::iota(order.begin(), order.end(), 0);
                std::stable_sort(order.begin(), order.end(),
                    [&S](size_t first, size_t second) { return (S->weights[first] < S->weights[second]); });

                for(size_t j = 0; j < order.size(); j++)
                    variables[j] = S->variables[order[j]];
            }

            bool isSame = R->type == S->type && R->variables.size() == variables.size();

            for(size_t j = 0; isSame && j < variables.size(); j++)
                isSame = R->variables[j]->getIndex() == variables[j]->getIndex();

            if(!isSame)
                fail(fmt::format("the special ordered set {} is read back differently", i));
        }
    }

    auto isSameValue = [](double first, double second)
    {
        if(std::isnan(first) || std::isnan(second))
            return (std::isnan(first) && std::isnan(second));

        if(std::isinf(first) || std::isinf(second))
            return (first == second);

        return (std::abs(first - second) <= 1e-9 * std::max(1.0, std::abs(first)));
    };

    std::mt19937 generator(1);

    for(int k = 0; k < 5; k++)
    {
        VectorDouble point;

        for(auto& V : problem->allVariables)
        {
            double lowerBound = std::max(V->lowerBound, -10.0);
            double upperBound = std::min(V->upperBound, 10.0);

            if(lowerBound > upperBound)
                lowerBound = upperBound = (V->lowerBound > 10.0 ? V->lowerBound : V->upperBound);

            double value = std::uniform_real_distribution<double>(lowerBound, upperBound)(generator);

            if(V->properties.type != E_VariableType::Real && V->properties.type != E_VariableType::Semicontinuous)
                value = std::clamp(std::round(value), V->lowerBound, V->upperBound);

            point.push_back(value);
        }

        double objectiveValue = problem->objectiveFunction->calculateValue(point);
        double readObjectiveValue = readProblem->objectiveFunction->calculateValue(point);

        if(!isSameValue(objectiveValue, readObjectiveValue))
            fail(fmt::format(
                "the objective value at point {} is {} instead of {}", k, readObjectiveValue, objectiveValue));

        for(auto& C : problem->numericConstraints)
        {
            auto readConstraint = readConstraints.find(C->name);

            if(readConstraint == readConstraints.end())
            {
                if(k == 0)
                    fail(fmt::format("the constraint {} is missing", C->name));

                continue;
            }

            // The constant is moved to the bounds
            auto value = C->calculateNumericValue(point);
            auto readValue = readConstraint->second->calculateNumericValue(point);

            if(!isSameValue(value.normalizedLHSValue, readValue.normalizedLHSValue)
                || !isSameValue(value.normalizedRHSValue, readValue.normalizedRHSValue))
            {
                fail(fmt::format("the constraint {} at point {} is {} - {} instead of {} - {}", C->name, k,
                    readValue.functionValue, readConstraint->second->valueRHS, value.functionValue, C->valueRHS));
            }
        }
    }

    return (passed);
}

bool ModelTestOSiLWriter()
{
    bool passed = true;

    auto temporaryDirectory = Utilities::createTemporaryDirectory("SHOT_osil_writer_");

    if(temporaryDirectory == "")
    {
        std::cout << "  FAILED: could not create a temporary directory.\n";
        return (false);
    }

    // A problem with every kind of term and expression, with two terms of each kind that share variables
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        auto problem = std::make_shared<Problem>(env);
        problem->name = "all_terms";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.5, 4.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, SHOT_DBL_MIN, 3.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, -2.0, SHOT_DBL_MAX);
        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        auto i = std::make_shared<Variable>("i", E_VariableType::Integer, -5.0, 5.0);
        auto s1 = std::make_shared<Variable>("s1", E_VariableType::Semicontinuous, 0.0, 8.0, 2.0);
        auto s2 = std::make_shared<Variable>("s2", E_VariableType::Semicontinuous, -6.0, 0.0, -1.5);
        auto s3 = std::make_shared<Variable>("s3", E_VariableType::Semiinteger, 0.0, 9.0, 3.0);
        auto w1 = std::make_shared<Variable>("w1", E_VariableType::Real, 0.0, 1.0);
        auto w2 = std::make_shared<Variable>("w2", E_VariableType::Real, 0.0, 1.0);
        auto w3 = std::make_shared<Variable>("w3", E_VariableType::Real, 0.0, 1.0);

        for(auto& V : { x, y, z, b, i, s1, s2, s3, w1, w2, w3 })
            problem->add(V);

        auto ex = [](const VariablePtr& variable) { return (std::make_shared<ExpressionVariable>(variable)); };
        auto number = [](double value) { return (std::make_shared<ExpressionConstant>(value)); };

        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);
        objective->constant = 1.25;
        objective->add(std::make_shared<LinearTerm>(2.0, x));
        objective->add(std::make_shared<LinearTerm>(-1.0 / 3.0, b));
        objective->add(std::make_shared<QuadraticTerm>(0.5, x, y));
        objective->add(std::make_shared<QuadraticTerm>(-1.5, y, y));
        objective->add(std::make_shared<MonomialTerm>(0.7, Variables { x, y, z }));
        objective->add(std::make_shared<MonomialTerm>(-0.3, Variables { x, z, i }));
        objective->add(std::make_shared<SignomialTerm>(1.1,
            SignomialElements {
                std::make_shared<SignomialElement>(x, 0.5), std::make_shared<SignomialElement>(s1, 1.5) }));
        objective->add(std::make_shared<SignomialTerm>(-0.9,
            SignomialElements {
                std::make_shared<SignomialElement>(x, -1.5), std::make_shared<SignomialElement>(s1, 2.5) }));
        objective->add(std::make_shared<ExpressionSum>(
            NonlinearExpressions { std::make_shared<ExpressionSin>(ex(y)), std::make_shared<ExpressionCos>(ex(y)),
                std::make_shared<ExpressionErrorFunction>(ex(z)), std::make_shared<ExpressionSignPower>(ex(z), 3.0) }));
        problem->add(objective);

        auto linear = std::make_shared<LinearConstraint>("linear", -4.0, 7.5);
        linear->add(std::make_shared<LinearTerm>(1.0, x));
        linear->add(std::make_shared<LinearTerm>(-2.5, s2));
        linear->add(std::make_shared<LinearTerm>(3.0, s3));
        linear->constant = 0.75;
        problem->add(linear);

        auto quadratic = std::make_shared<QuadraticConstraint>("quadratic", SHOT_DBL_MIN, 10.0);
        quadratic->add(std::make_shared<LinearTerm>(1.0, i));
        quadratic->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        quadratic->add(std::make_shared<QuadraticTerm>(2.0, x, i));
        quadratic->constant = -1.0;
        problem->add(quadratic);

        auto nonlinear = std::make_shared<NonlinearConstraint>("nonlinear", -100.0, SHOT_DBL_MAX);
        nonlinear->add(std::make_shared<LinearTerm>(1.0, z));
        nonlinear->add(std::make_shared<QuadraticTerm>(-1.0, z, x));
        nonlinear->add(std::make_shared<MonomialTerm>(2.0, Variables { x, y }));
        nonlinear->add(std::make_shared<MonomialTerm>(-1.0, Variables { x, y, b }));
        nonlinear->add(std::make_shared<ExpressionSum>(NonlinearExpressions { std::make_shared<ExpressionInvert>(ex(x)),
            std::make_shared<ExpressionSquareRoot>(ex(x)), std::make_shared<ExpressionLog>(ex(x)),
            std::make_shared<ExpressionExp>(ex(y)), std::make_shared<ExpressionSquare>(ex(z)),
            std::make_shared<ExpressionTan>(ex(w1)), std::make_shared<ExpressionArcSin>(ex(w1)),
            std::make_shared<ExpressionArcCos>(ex(w2)), std::make_shared<ExpressionArcTan>(ex(y)),
            std::make_shared<ExpressionAbs>(ex(y)), std::make_shared<ExpressionSinh>(ex(w2)),
            std::make_shared<ExpressionCosh>(ex(w3)), std::make_shared<ExpressionTanh>(ex(z)),
            std::make_shared<ExpressionNegate>(ex(i)), std::make_shared<ExpressionDivide>(ex(y), ex(x)),
            std::make_shared<ExpressionPower>(ex(x), number(2.5)), std::make_shared<ExpressionPower>(ex(x), ex(w1)),
            std::make_shared<ExpressionProduct>(NonlinearExpressions { number(-0.1), ex(x), ex(y), ex(z) }) }));
        nonlinear->constant = 3.0;
        problem->add(nonlinear);

        problem->add(std::make_shared<SpecialOrderedSet>(
            E_SOSType::One, Variables { w1, w2, w3 }, VectorDouble { 3.0, 1.0, 2.0 }));
        problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::Two, Variables { w3, w2, w1 }));

        problem->finalize();

        if(!CompareOSiLRoundTrip(problem, temporaryDirectory, problem->name))
            passed = false;

        // A coefficient that is not finite gives an error that names it, rather than a different problem
        linear->linearTerms[0]->coefficient = std::numeric_limits<double>::infinity();

        try
        {
            getProblemAsOSiL(problem);
            std::cout << "  FAILED: a coefficient that is not finite is written.\n";
            passed = false;
        }
        catch(const std::exception& e)
        {
            if(std::string(e.what()).find("the constraint linear") == std::string::npos)
            {
                std::cout << "  FAILED: the error \"" << e.what() << "\" does not name the constraint.\n";
                passed = false;
            }
        }
    }

    // The problems read from files, before and after the reformulation
    std::vector<std::string> problemFiles = { "data/tls2.osil", "data/synthes1.osil", "data/errorf_signpower.osil",
        "data/hyperbolic.osil", "data/meanvarxsc.osil", "data/minmax.osil", "data/ex1252a.osil",
        "data/constant_nvs03_max.osil", "data/windfac.osil" };

    for(auto& file : problemFiles)
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto name = fs::filesystem::path(file).stem().string();
        auto debugDirectory = temporaryDirectory + "/" + name;
        fs::filesystem::create_directory(debugDirectory);
        solver->updateSetting("Output.Debug.Enable", true);
        solver->updateSetting("Output.Debug.Path", debugDirectory);

        if(!solver->setProblem(file))
        {
            std::cout << "  FAILED: could not read " << file << ".\n";
            passed = false;
            continue;
        }

        if(!CompareOSiLRoundTrip(env->problem, temporaryDirectory, name + "_original"))
            passed = false;

        if(!CompareOSiLRoundTrip(env->reformulatedProblem, temporaryDirectory, name + "_reformulated"))
            passed = false;

        // Written in debug mode after the presolve of each problem
        for(auto& debugFile : { "presolvedproblem.osil", "presolvedproblem.txt", "reformulatedproblem.osil" })
        {
            if(!fs::filesystem::exists(debugDirectory + "/" + debugFile))
            {
                std::cout << "  FAILED (" << name << "): " << debugFile << " is not written.\n";
                passed = false;
            }
        }

        // The presolved problem in the format of originalproblem.txt
        auto presolvedText = Utilities::getFileAsString(debugDirectory + "/presolvedproblem.txt");

        if(presolvedText.find("variables:") == std::string::npos)
        {
            std::cout << "  FAILED (" << name << "): presolvedproblem.txt does not list the variables.\n";
            passed = false;
        }
    }

    std::error_code errorCode;
    fs::filesystem::remove_all(temporaryDirectory, errorCode);

    return (passed);
}

// In debug mode, each constraint and the objective function have the reason for their convexity, which is written
// after them when the problem is printed
bool ModelTestConvexityReasons()
{
    bool passed = true;

    auto createProblem = [](bool isDebugMode)
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Debug.Enable", isDebugMode);

        auto problem = std::make_shared<Problem>(env);
        problem->name = "convexity_reasons";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.5, 4.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.5, 4.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, -3.0, 3.0);
        problem->add(x);
        problem->add(y);
        problem->add(z);

        auto ex = [](const VariablePtr& variable) { return (std::make_shared<ExpressionVariable>(variable)); };

        // exp(x) + exp(y)
        auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<ExpressionSum>(
            NonlinearExpressions { std::make_shared<ExpressionExp>(ex(x)), std::make_shared<ExpressionExp>(ex(y)) }));
        problem->add(objective);

        auto squares = std::make_shared<QuadraticConstraint>("squares", SHOT_DBL_MIN, 10.0);
        squares->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        squares->add(std::make_shared<QuadraticTerm>(2.0, y, y));
        problem->add(squares);

        auto indefinite = std::make_shared<QuadraticConstraint>("indefinite", SHOT_DBL_MIN, 10.0);
        indefinite->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        indefinite->add(std::make_shared<QuadraticTerm>(3.0, x, y));
        indefinite->add(std::make_shared<QuadraticTerm>(1.0, y, y));
        problem->add(indefinite);

        auto bilinear = std::make_shared<QuadraticConstraint>("bilinear", SHOT_DBL_MIN, 10.0);
        bilinear->add(std::make_shared<QuadraticTerm>(1.0, x, y));
        bilinear->add(std::make_shared<QuadraticTerm>(1.0, y, z));
        problem->add(bilinear);

        auto lowerBound = std::make_shared<QuadraticConstraint>("lower_bound", 1.0, 10.0);
        lowerBound->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        lowerBound->add(std::make_shared<QuadraticTerm>(1.0, y, y));
        problem->add(lowerBound);

        // sqrt(x^2 + y^2) + x*log(x) + y*log(y)
        auto rules = std::make_shared<NonlinearConstraint>("rules", SHOT_DBL_MIN, 10.0);
        rules->add(std::make_shared<ExpressionSum>(NonlinearExpressions {
            std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSum>(NonlinearExpressions {
                std::make_shared<ExpressionSquare>(ex(x)), std::make_shared<ExpressionSquare>(ex(y)) })),
            std::make_shared<ExpressionProduct>(NonlinearExpressions { ex(x), std::make_shared<ExpressionLog>(ex(x)) }),
            std::make_shared<ExpressionProduct>(
                NonlinearExpressions { ex(y), std::make_shared<ExpressionLog>(ex(y)) }) }));
        problem->add(rules);

        // exp(sin(z)) + exp(x)
        auto stop = std::make_shared<NonlinearConstraint>("stop", SHOT_DBL_MIN, 10.0);
        stop->add(std::make_shared<ExpressionSum>(
            NonlinearExpressions { std::make_shared<ExpressionExp>(std::make_shared<ExpressionSin>(ex(z))),
                std::make_shared<ExpressionExp>(ex(x)) }));
        problem->add(stop);

        // exp(x) + log(y)
        auto mixed = std::make_shared<NonlinearConstraint>("mixed", SHOT_DBL_MIN, 10.0);
        mixed->add(std::make_shared<ExpressionSum>(
            NonlinearExpressions { std::make_shared<ExpressionExp>(ex(x)), std::make_shared<ExpressionLog>(ex(y)) }));
        problem->add(mixed);

        auto monomial = std::make_shared<NonlinearConstraint>("monomial", SHOT_DBL_MIN, 10.0);
        monomial->add(std::make_shared<MonomialTerm>(1.0, Variables { x, y, z }));
        monomial->add(std::make_shared<MonomialTerm>(2.0, Variables { x, z }));
        problem->add(monomial);

        auto user = std::make_shared<NonlinearConstraint>("user", SHOT_DBL_MIN, 10.0);
        user->add(std::make_shared<ExpressionProduct>(NonlinearExpressions { ex(x), ex(y) }));
        user->setFunctionConvexity(E_Convexity::Convex);
        problem->add(user);

        problem->finalize();

        return (std::make_pair(std::move(solver), problem));
    };

    auto [solver, problem] = createProblem(true);

    std::vector<std::pair<std::string, std::string>> expectedReasons
        = { { "squares", "convex quadratic terms (squares with nonnegative coefficients)" },
              { "indefinite", "nonconvex quadratic terms (the eigenvalues are in [" },
              { "bilinear", "nonconvex quadratic terms (only bilinear terms)" },
              { "lower_bound", "the function is convex, but the constraint has both a lower and an upper bound" },
              { "rules", "Euclidean norm" }, { "rules", "affine function times logarithm" },
              { "stop", "stopped at sin(z) is unknown: a sine of z (linear in [-3, 3])" },
              { "mixed",
                  "a sum of the convex exponential of a linear argument and the concave logarithm of a linear "
                  "argument" },
              { "monomial", "the monomial term" }, { "user", "specified by the user" } };

    for(auto& E : expectedReasons)
    {
        auto& name = E.first;
        auto& expected = E.second;
        auto constraint = std::find_if(problem->numericConstraints.begin(), problem->numericConstraints.end(),
            [&name](const NumericConstraintPtr& C) { return (C->name == name); });

        if(constraint == problem->numericConstraints.end())
        {
            std::cout << "  FAILED: the constraint " << name << " is missing.\n";
            passed = false;
            continue;
        }

        auto& reason = (*constraint)->properties.convexityReason;

        if(reason.find(expected) == std::string::npos)
        {
            std::cout << "  FAILED: the reason for " << name << " is \"" << reason << "\", which does not contain \""
                      << expected << "\".\n";
            passed = false;
        }
    }

    auto& objectiveReason = problem->objectiveFunction->properties.convexityReason;

    if(objectiveReason
        != "convex nonlinear expression (sum of convex exponential of a linear argument, convex "
           "exponential of a linear argument)")
    {
        std::cout << "  FAILED: the reason for the objective function is \"" << objectiveReason << "\".\n";
        passed = false;
    }

    std::stringstream text;
    text << problem;

    if(text.str().find("convexity: nonconvex quadratic terms (only bilinear terms)") == std::string::npos)
    {
        std::cout << "  FAILED: the printed problem has no reasons:\n" << text.str() << '\n';
        passed = false;
    }

    // Not found outside debug mode
    auto [otherSolver, otherProblem] = createProblem(false);

    for(auto& C : otherProblem->numericConstraints)
    {
        if(!C->properties.convexityReason.empty())
        {
            std::cout << "  FAILED: the constraint " << C->name << " has a reason outside debug mode.\n";
            passed = false;
        }
    }

    return (passed);
}

// The convexity that each unary function gives of a linear, convex or concave argument over many intervals holds on a
// grid of the interval, by the signs of the second differences, and the forms that the composition rules missed are
// recognized
bool ModelTestConvexityOfCompositions()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto problem = std::make_shared<Problem>(solver->getEnvironment());
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.0);
    problem->add(x);

    auto variable = [&x]() { return (std::make_shared<ExpressionVariable>(x)); };
    auto constant = [](double value) { return (std::make_shared<ExpressionConstant>(value)); };
    auto square = [&variable]() { return (std::make_shared<ExpressionSquare>(variable())); };

    // The arguments x + c, x^2 + c and c - x^2
    std::vector<std::pair<std::string, std::function<NonlinearExpressionPtr(double)>>> arguments = {
        { "x + c", [&](double c) { return (std::make_shared<ExpressionSum>(variable(), constant(c))); } },
        { "x^2 + c", [&](double c) { return (std::make_shared<ExpressionSum>(square(), constant(c))); } },
        { "c - x^2", [&](double c)
            { return (std::make_shared<ExpressionSum>(constant(c), std::make_shared<ExpressionNegate>(square()))); } }
    };

    std::vector<std::pair<std::string, std::function<NonlinearExpressionPtr(NonlinearExpressionPtr)>>> functions
        = { { "sin", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionSin>(E)); } },
              { "cos", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionCos>(E)); } },
              { "tan", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionTan>(E)); } },
              { "arcsin", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionArcSin>(E)); } },
              { "arccos", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionArcCos>(E)); } },
              { "arctan", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionArcTan>(E)); } },
              { "sqrt", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionSquareRoot>(E)); } },
              { "abs", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionAbs>(E)); } },
              { "sinh", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionSinh>(E)); } },
              { "cosh", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionCosh>(E)); } },
              { "tanh", [](NonlinearExpressionPtr E) { return (std::make_shared<ExpressionTanh>(E)); } } };

    std::vector<std::pair<double, double>> intervals
        = { { -3.0, -2.0 }, { -2.0, -1.0 }, { -1.5, -0.5 }, { -1.0, 0.0 }, { -0.5, 0.5 }, { 0.0, 1.0 }, { 0.5, 1.5 },
              { 1.0, 2.0 }, { 2.0, 3.0 }, { -1.0, 1.0 }, { 0.0, 0.5 }, { -0.5, 0.0 }, { -1.25, 1.25 } };

    VectorDouble offsets = { -3.0, -2.0, -M_PI / 2.0, -1.0, -0.5, 0.0, 0.5, 1.0, M_PI / 2.0, 2.0, 2.5, 3.0 };

    int numberOfClaims = 0;
    int numberOfCases = 0;

    for(auto& [functionName, makeFunction] : functions)
    {
        for(auto& [argumentName, makeArgument] : arguments)
        {
            for(auto& [lowerBound, upperBound] : intervals)
            {
                for(double offset : offsets)
                {
                    x->lowerBound = lowerBound;
                    x->upperBound = upperBound;

                    auto expression = makeFunction(makeArgument(offset));
                    E_Convexity convexity;

                    try
                    {
                        convexity = expression->getConvexity();
                    }
                    catch(const IntervalError&)
                    {
                        continue;
                    }

                    numberOfCases++;

                    if(convexity != E_Convexity::Convex && convexity != E_Convexity::Concave)
                        continue;

                    numberOfClaims++;

                    // The second differences on a grid of the interval, which have the sign of the curvature
                    int numberOfPoints = 200;
                    double step = (upperBound - lowerBound) / numberOfPoints;
                    auto value = [&](double point) { return (expression->calculate(VectorDouble { point })); };

                    for(int i = 1; i < numberOfPoints; i++)
                    {
                        double point = lowerBound + i * step;
                        double center = value(point);
                        double difference = value(point - step) - 2.0 * center + value(point + step);

                        if(!std::isfinite(difference))
                            continue;

                        double tolerance = 1e-9 * std::max(1.0, std::abs(center));

                        if((convexity == E_Convexity::Convex && difference < -tolerance)
                            || (convexity == E_Convexity::Concave && difference > tolerance))
                        {
                            std::cout << fmt::format("  FAILED: {}({}) with c = {} and x in [{}, {}] is {}, but its "
                                                     "second difference at x = {} is {}.\n",
                                functionName, argumentName, offset, lowerBound, upperBound,
                                convexity == E_Convexity::Convex ? "convex" : "concave", point, difference);
                            passed = false;
                            break;
                        }
                    }
                }
            }
        }
    }

    std::cout << fmt::format(
        "  {} convex or concave classifications of {} cases hold on the grid.\n", numberOfClaims, numberOfCases);

    // The forms that the rules missed: a linear argument of tan, arcsin and arccos, a norm with a constant, and the
    // square root of a unary function of a square, which is not a norm
    auto expect = [&](const std::string& description, double lowerBound, double upperBound,
                      const NonlinearExpressionPtr& expression, E_Convexity expected)
    {
        x->lowerBound = lowerBound;
        x->upperBound = upperBound;

        if(expression->getConvexity() != expected)
        {
            std::cout << "  FAILED: the convexity of " << description << " is not the expected one.\n";
            passed = false;
        }
    };

    expect("tan(x) on [0, 1]", 0.0, 1.0, std::make_shared<ExpressionTan>(variable()), E_Convexity::Convex);
    expect("tan(x) on [-1, 0]", -1.0, 0.0, std::make_shared<ExpressionTan>(variable()), E_Convexity::Concave);
    expect("arcsin(x) on [0, 1]", 0.0, 1.0, std::make_shared<ExpressionArcSin>(variable()), E_Convexity::Convex);
    expect("arcsin(x) on [-1, 0]", -1.0, 0.0, std::make_shared<ExpressionArcSin>(variable()), E_Convexity::Concave);
    expect("arccos(x) on [-1, 0]", -1.0, 0.0, std::make_shared<ExpressionArcCos>(variable()), E_Convexity::Convex);
    expect("arccos(x) on [0, 1]", 0.0, 1.0, std::make_shared<ExpressionArcCos>(variable()), E_Convexity::Concave);
    expect("arccos(x^2 - 1) on [-1, 1]", -1.0, 1.0,
        std::make_shared<ExpressionArcCos>(std::make_shared<ExpressionSum>(square(), constant(-1.0))),
        E_Convexity::Unknown);
    expect("sqrt(x^2 + 1) on [-3, 3]", -3.0, 3.0,
        std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSum>(square(), constant(1.0))),
        E_Convexity::Convex);
    expect("sqrt(x^2) on [-3, 3]", -3.0, 3.0, std::make_shared<ExpressionSquareRoot>(square()), E_Convexity::Convex);
    expect("sqrt(log(x^2)) on [1, 10]", 1.0, 10.0,
        std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionLog>(square())), E_Convexity::Concave);

    return (passed);
}

// A power is evaluated as pow() also for a large or infinite base, and a product of an exponential and a power is only
// log-convex if the exponent is a nonpositive constant
bool ModelTestPowerEvaluationAndExponentialsOverPowers()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto problem = std::make_shared<Problem>(solver->getEnvironment());
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.5, 2.0);
    problem->add(x);
    problem->add(y);

    auto X = [&x]() -> NonlinearExpressionPtr { return (std::make_shared<ExpressionVariable>(x)); };
    auto Y = [&y]() -> NonlinearExpressionPtr { return (std::make_shared<ExpressionVariable>(y)); };
    auto c = [](double value) -> NonlinearExpressionPtr { return (std::make_shared<ExpressionConstant>(value)); };

    // Before, the exponent was compared with 0 and 1 with a tolerance relative to the base, so a base from about 1e10
    // gave 1 or the base, e.g., 1 for x^0.5 at 1e12
    for(double exponent : { -1.0, 0.5, 1.5, 2.0 })
    {
        auto expression = std::make_shared<ExpressionPower>(X(), c(exponent));

        for(double base : { 4.0, 1e10, 1e12, std::numeric_limits<double>::infinity() })
        {
            double value = expression->calculate(VectorDouble { base, 1.0 });
            double expected = std::pow(base, exponent);

            if(!(value == expected
                   || (std::isfinite(expected) && std::abs(value - expected) <= 1e-12 * std::abs(expected))))
            {
                std::cout << fmt::format(
                    "  FAILED: {}^{} is evaluated as {}, not {}.\n", base, exponent, value, expected);
                passed = false;
            }
        }
    }

    // A power with a variable exponent, e.g., exp(x)*y^x, is not a power of the rule, over boxes with a nonpositive,
    // a positive and a mixed exponent, while exp(x)*y^-2 is convex
    for(auto [lowerBound, upperBound] :
        std::vector<std::pair<double, double>> { { -2.0, -1.0 }, { 1.0, 2.0 }, { -1.0, 1.0 } })
    {
        x->lowerBound = lowerBound;
        x->upperBound = upperBound;

        auto variableExponent = std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionExp>(X()), std::make_shared<ExpressionPower>(Y(), X()));

        if(variableExponent->getConvexity() == E_Convexity::Convex)
        {
            std::cout << fmt::format(
                "  FAILED: exp(x)*y^x with x in [{}, {}] and y in [0.5, 2] is convex.\n", lowerBound, upperBound);
            passed = false;
        }

        auto constantExponent = std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionExp>(X()), std::make_shared<ExpressionPower>(Y(), c(-2.0)));

        if(constantExponent->getConvexity() != E_Convexity::Convex)
        {
            std::cout << fmt::format(
                "  FAILED: exp(x)*y^-2 with x in [{}, {}] and y in [0.5, 2] is not convex.\n", lowerBound, upperBound);
            passed = false;
        }
    }

    return (passed);
}

// The logarithm of a sum of exponentials of convex functions with positive factors and of positive constants is convex,
// e.g., log(exp(x) + exp(y)) and log(1 + exp(x)), and the convex claims hold by the second differences on a grid
bool ModelTestConvexityOfLogSumExp()
{
    bool passed = true;

    auto solver = createTestSolver();
    solver->updateSetting("Output.Debug.Enable", true);

    auto problem = std::make_shared<Problem>(solver->getEnvironment());
    problem->name = "log_sum_exp";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 1.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1.0, 2.0);
    problem->add(x);
    problem->add(y);

    using Expression = NonlinearExpressionPtr;

    auto X = [&x]() -> Expression { return (std::make_shared<ExpressionVariable>(x)); };
    auto Y = [&y]() -> Expression { return (std::make_shared<ExpressionVariable>(y)); };
    auto c = [](double value) -> Expression { return (std::make_shared<ExpressionConstant>(value)); };
    auto sum = [](NonlinearExpressions terms) -> Expression { return (std::make_shared<ExpressionSum>(terms)); };
    auto add = [](Expression A, Expression B) -> Expression { return (std::make_shared<ExpressionSum>(A, B)); };
    auto product = [](Expression A, Expression B) -> Expression { return (std::make_shared<ExpressionProduct>(A, B)); };
    auto negate = [](Expression A) -> Expression { return (std::make_shared<ExpressionNegate>(A)); };
    auto square = [](Expression A) -> Expression { return (std::make_shared<ExpressionSquare>(A)); };
    auto exponential = [](Expression A) -> Expression { return (std::make_shared<ExpressionExp>(A)); };
    auto logarithm = [](Expression A) -> Expression { return (std::make_shared<ExpressionLog>(A)); };

    std::vector<std::tuple<std::string, Expression, E_Convexity>> cases = {
        { "log(exp(x) + exp(y))", logarithm(sum({ exponential(X()), exponential(Y()) })), E_Convexity::Convex },
        { "log(exp(x + y) + exp(x - y))",
            logarithm(sum({ exponential(add(X(), Y())), exponential(add(X(), negate(Y()))) })), E_Convexity::Convex },
        { "log(1 + exp(x))", logarithm(sum({ c(1.0), exponential(X()) })), E_Convexity::Convex },
        { "log(exp(x) + 2*exp(y^2) + 0.5)",
            logarithm(sum({ exponential(X()), product(c(2.0), exponential(square(Y()))), c(0.5) })),
            E_Convexity::Convex },
        { "log(exp(x^2 + y) + exp(y^2))",
            logarithm(sum({ exponential(add(square(X()), Y())), exponential(square(Y())) })), E_Convexity::Convex },
        // A negative factor or constant, a concave argument, a term that is not an exponential and a product of
        // exponentials are not of the rule
        { "log(exp(x) - exp(y))", logarithm(sum({ exponential(X()), product(c(-1.0), exponential(Y())) })),
            E_Convexity::Unknown },
        { "log(exp(x) - 0.1)", logarithm(sum({ exponential(X()), c(-0.1) })), E_Convexity::Unknown },
        { "log(exp(x) + exp(-y^2))", logarithm(sum({ exponential(X()), exponential(negate(square(Y()))) })),
            E_Convexity::Unknown },
        { "log(exp(x) + y^2 + 1)", logarithm(sum({ exponential(X()), square(Y()), c(1.0) })), E_Convexity::Unknown },
        { "log(exp(x)*exp(y))", logarithm(product(exponential(X()), exponential(Y()))), E_Convexity::Unknown }
    };

    std::vector<std::pair<double, double>> directions = { { 1, 0 }, { 0, 1 }, { 1, 1 }, { 1, -1 } };

    for(auto& [name, expression, expected] : cases)
    {
        auto convexity = expression->getConvexity();

        if(convexity != expected)
        {
            std::cout << "  FAILED: the convexity of " << name << " is not the expected one.\n";
            passed = false;
            continue;
        }

        if(convexity != E_Convexity::Convex)
            continue;

        int numberOfPoints = 12;
        double xStep = (x->upperBound - x->lowerBound) / numberOfPoints;
        double yStep = (y->upperBound - y->lowerBound) / numberOfPoints;

        // A copy, since a structured binding cannot be captured in C++17
        auto function = expression;

        auto value = [&](double xIndex, double yIndex)
        {
            return (
                function->calculate(VectorDouble { x->lowerBound + xIndex * xStep, y->lowerBound + yIndex * yStep }));
        };

        for(int i = 1; i < numberOfPoints; i++)
        {
            for(int j = 1; j < numberOfPoints; j++)
            {
                double center = value(i, j);

                for(auto& [dx, dy] : directions)
                {
                    double difference = value(i - dx, j - dy) - 2.0 * center + value(i + dx, j + dy);

                    if(difference < -1e-9 * std::max(1.0, std::abs(center)))
                    {
                        std::cout << fmt::format("  FAILED: {} is convex, but its second difference at the grid point "
                                                 "({}, {}) in the direction ({}, {}) is {}.\n",
                            name, i, j, dx, dy, difference);
                        passed = false;
                    }
                }
            }
        }
    }

    // A constraint of the form is convex, with the rule as its reason
    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(objective);
    problem->add(std::make_shared<NonlinearConstraint>(
        "log_sum_exp", logarithm(sum({ exponential(X()), exponential(Y()) })), SHOT_DBL_MIN, 1.0));
    problem->finalize();

    auto constraint = std::find_if(problem->numericConstraints.begin(), problem->numericConstraints.end(),
        [](const NumericConstraintPtr& C) { return (C->name == "log_sum_exp"); });

    if(constraint == problem->numericConstraints.end())
    {
        std::cout << "  FAILED: the constraint log_sum_exp is missing.\n";
        return (false);
    }

    if((*constraint)->properties.convexity != E_Convexity::Convex
        || (*constraint)->properties.convexityReason.find("log-sum-exp") == std::string::npos)
    {
        std::cout << "  FAILED: the constraint log(exp(x) + exp(y)) <= 1 is not convex by the rule: \""
                  << (*constraint)->properties.convexityReason << "\".\n";
        passed = false;
    }

    return (passed);
}

// An OSiL file without an element, attribute or value that is needed, or with an index out of range, is reported as an
// error instead of crashing the reader, and the parts that OSiL makes optional can be left out
bool ModelTestReadMalformedOSiL()
{
    // Two variables, a nonlinear and a quadratic constraint with linear terms in row format, a quadratic objective
    // function and an SOS
    const std::string validFile = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>"
                                  "<osil xmlns=\"os.optimizationservices.org\">"
                                  "<instanceHeader><name>base</name></instanceHeader><instanceData>"
                                  "<variables numberOfVariables=\"2\"><var name=\"x\" ub=\"4\"/>"
                                  "<var name=\"y\" type=\"I\" ub=\"3\"/></variables>"
                                  "<objectives numberOfObjectives=\"1\"><obj maxOrMin=\"min\" numberOfObjCoef=\"1\">"
                                  "<coef idx=\"1\">2</coef></obj></objectives>"
                                  "<constraints numberOfConstraints=\"2\"><con name=\"c1\" ub=\"5\"/>"
                                  "<con name=\"c2\" lb=\"1\"/></constraints>"
                                  "<linearConstraintCoefficients numberOfValues=\"3\">"
                                  "<start><el>0</el><el>2</el><el>3</el></start>"
                                  "<colIdx><el>0</el><el>1</el><el>0</el></colIdx>"
                                  "<value><el>1</el><el>1</el><el>1</el></value></linearConstraintCoefficients>"
                                  "<quadraticCoefficients numberOfQuadraticTerms=\"2\">"
                                  "<qTerm idx=\"1\" idxOne=\"0\" idxTwo=\"1\" coef=\"1\"/>"
                                  "<qTerm idx=\"-1\" idxOne=\"0\" idxTwo=\"0\" coef=\"1\"/></quadraticCoefficients>"
                                  "<nonlinearExpressions numberOfNonlinearExpressions=\"1\">"
                                  "<nl idx=\"0\"><exp><variable idx=\"0\" coef=\"0.5\"/></exp></nl>"
                                  "</nonlinearExpressions>"
                                  "<specialOrderedSets numberOfSOS=\"1\"><sos type=\"1\" numberOfVar=\"2\">"
                                  "<var idx=\"0\"/><var idx=\"1\"/></sos></specialOrderedSets>"
                                  "</instanceData></osil>";

    struct MalformedCase
    {
        std::string name;
        std::vector<std::pair<std::string, std::string>> replacements;
        E_ProblemCreationStatus expectedStatus;
    };

    const std::string expression = "<exp><variable idx=\"0\" coef=\"0.5\"/></exp>";
    const std::string rowIndices = "<colIdx><el>0</el><el>1</el><el>0</el></colIdx>";
    const auto normal = E_ProblemCreationStatus::NormalCompletion;

    std::vector<MalformedCase> cases = {
        { "the valid file", { }, normal },
        { "no header", { { "<instanceHeader><name>base</name></instanceHeader>", "" } }, normal },
        { "an empty name", { { "<name>base</name>", "<name/>" } }, normal },
        { "a comment before an argument",
            { { expression, "<exp><!-- the argument --><variable idx=\"0\" coef=\"0.5\"/></exp>" } }, normal },
        { "a number without a value", { { expression, "<plus><variable idx=\"0\"/><number/></plus>" } }, normal },
        { "linear terms in column format", { { rowIndices, "<rowIdx><el>0</el><el>1</el><el>0</el></rowIdx>" } },
            normal },
        { "no element osil", { { "<osil ", "<problem " }, { "</osil>", "</problem>" } },
            E_ProblemCreationStatus::ErrorInFile },
        { "no instance data", { { "<instanceData>", "<data>" }, { "</instanceData>", "</data>" } },
            E_ProblemCreationStatus::ErrorInFile },
        { "no variables",
            { { "<variables numberOfVariables=\"2\"><var name=\"x\" ub=\"4\"/><var name=\"y\" type=\"I\" "
                "ub=\"3\"/></variables>",
                "" } },
            E_ProblemCreationStatus::ErrorInVariables },
        { "an unknown variable type", { { "type=\"I\"", "type=\"X\"" } }, E_ProblemCreationStatus::ErrorInVariables },
        { "a quadratic term without a second variable", { { "idxOne=\"0\" idxTwo=\"1\"", "idxOne=\"0\"" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "a quadratic term of a missing constraint", { { "<qTerm idx=\"1\"", "<qTerm idx=\"5\"" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "an empty nonlinear expression", { { "<nl idx=\"0\">" + expression + "</nl>", "<nl idx=\"0\"/>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "a nonlinear expression without an index", { { "<nl idx=\"0\">", "<nl>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "a function without an argument", { { expression, "<exp/>" } }, E_ProblemCreationStatus::ErrorInConstraints },
        { "a function with one of two arguments", { { expression, "<plus><variable idx=\"0\"/></plus>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "a variable without an index", { { "<variable idx=\"0\" coef=\"0.5\"/>", "<variable coef=\"0.5\"/>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "an objective coefficient without a value", { { "<coef idx=\"1\">2</coef>", "<coef idx=\"1\"/>" } },
            E_ProblemCreationStatus::ErrorInObjective },
        { "an objective coefficient without an index", { { "<coef idx=\"1\">", "<coef>" } },
            E_ProblemCreationStatus::ErrorInObjective },
        { "an objective coefficient of a missing variable", { { "<coef idx=\"1\">", "<coef idx=\"7\">" } },
            E_ProblemCreationStatus::ErrorInObjective },
        { "an objective without a direction", { { "maxOrMin=\"min\" ", "" } },
            E_ProblemCreationStatus::ErrorInObjective },
        { "terms of the objective function without an objective function",
            { { "<objectives numberOfObjectives=\"1\"><obj maxOrMin=\"min\" numberOfObjCoef=\"1\"><coef "
                "idx=\"1\">2</coef></obj></objectives>",
                "" } },
            E_ProblemCreationStatus::ErrorInObjective },
        { "linear terms without starts", { { "<start><el>0</el><el>2</el><el>3</el></start>", "" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "linear terms without indices", { { rowIndices, "" } }, E_ProblemCreationStatus::ErrorInConstraints },
        { "linear terms without values", { { "<value><el>1</el><el>1</el><el>1</el></value>", "" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "linear terms without their number",
            { { "<linearConstraintCoefficients numberOfValues=\"3\">", "<linearConstraintCoefficients>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "more linear terms than their number", { { "numberOfValues=\"3\"", "numberOfValues=\"2\"" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "more values of linear terms than their number",
            { { "<value><el>1</el><el>1</el><el>1</el></value>", "<value><el mult=\"4\">1</el></value>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "fewer starts than constraints",
            { { "<start><el>0</el><el>2</el><el>3</el></start>", "<start><el>0</el><el>2</el></start>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "a start without a value", { { "<start><el>0</el><el>2</el>", "<start><el>0</el><el/>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "a linear term of a missing variable", { { rowIndices, "<colIdx><el>0</el><el>9</el><el>0</el></colIdx>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "a linear term of a missing constraint",
            { { rowIndices, "<rowIdx><el>0</el><el>4</el><el>0</el></rowIdx>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
        { "an SOS variable without an index", { { "<var idx=\"1\"/></sos>", "<var/></sos>" } },
            E_ProblemCreationStatus::ErrorInConstraints },
    };

    bool passed = true;
    auto directory = Utilities::createTemporaryDirectory("SHOT_malformed_osil_");
    int caseNumber = 0;

    for(auto& C : cases)
    {
        auto contents = validFile;
        bool isChanged = true;

        for(auto& [from, to] : C.replacements)
        {
            auto position = contents.find(from);

            if(position == std::string::npos || contents.find(from, position + 1) != std::string::npos)
            {
                isChanged = false;
                break;
            }

            contents.replace(position, from.size(), to);
        }

        if(!isChanged)
        {
            std::cout << "  FAILED (" << C.name << "): a replaced text is not found once in the file.\n";
            passed = false;
            continue;
        }

        auto filename = fmt::format("{}/case{}.osil", directory, caseNumber++);

        if(!Utilities::writeStringToFile(filename, contents))
        {
            std::cout << "  FAILED (" << C.name << "): could not write " << filename << ".\n";
            passed = false;
            continue;
        }

        std::cout << "Reading the file with " << C.name << ":\n";

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        auto problem = std::make_shared<Problem>(env);
        auto status = ModelingSystemOSiL(env).createProblem(problem, filename);

        if(status != C.expectedStatus)
        {
            std::cout << "  FAILED (" << C.name << "): the status is " << static_cast<int>(status) << " instead of "
                      << static_cast<int>(C.expectedStatus) << ".\n";
            passed = false;
            continue;
        }

        if(status == normal
            && (problem->allVariables.size() != 2 || problem->numericConstraints.size() != 2
                || problem->specialOrderedSets.size() != 1))
        {
            std::cout << "  FAILED (" << C.name << "): the problem does not have two variables, two constraints and "
                      << "an SOS.\n";
            passed = false;
        }
    }

    return (passed);
}

// The interval of a continuous variable is not narrower in the MIP solver than a multiple of its feasibility tolerance
bool ModelTestWideningOfNarrowIntervals()
{
    struct Case
    {
        std::string description;
        SHOT::PairDouble bounds;
        SHOT::PairDouble outerBounds;
        SHOT::PairDouble expected;
    };

    std::vector<Case> cases = {
        { "close to a lower bound of zero", { 0.0, 4e-11 }, { 0.0, 10.0 }, { 0.0, 1e-5 } },
        { "close to an upper bound of zero", { -4e-11, 0.0 }, { -10.0, 0.0 }, { -1e-5, 0.0 } },
        { "positive values close to zero", { 1e-10, 2e-10 }, { -10.0, 10.0 }, { 0.0, 1e-5 } },
        { "negative values close to zero", { -2e-10, -1e-10 }, { -10.0, 10.0 }, { -1e-5, 0.0 } },
        { "both signs", { -1e-10, 1e-10 }, { -10.0, 10.0 }, { -5e-6, 5e-6 } },
        { "inside the outer bounds", { 5.0 - 1e-9, 5.0 + 1e-9 }, { 0.0, 10.0 }, { 5.0 - 5e-6, 5.0 + 5e-6 } },
        { "at the outer upper bound", { 10.0 - 1e-9, 10.0 }, { 0.0, 10.0 }, { 10.0 - 1e-5, 10.0 } },
        { "at the outer lower bound", { 1.0, 1.0 + 1e-9 }, { 1.0, 10.0 }, { 1.0, 1.0 + 1e-5 } },
        { "narrow outer bounds", { 1.0, 1.0 + 1e-9 }, { 1.0, 1.0 + 1e-7 }, { 1.0, 1.0 + 1e-7 } },
        { "no outer bounds", { 5.0 - 1e-9, 5.0 + 1e-9 }, { SHOT_DBL_MIN, SHOT_DBL_MAX }, { 5.0 - 5e-6, 5.0 + 5e-6 } },
        { "not narrow", { 0.0, 1e-4 }, { 0.0, 10.0 }, { 0.0, 1e-4 } },
        { "fixed to zero", { 0.0, 0.0 }, { 0.0, 10.0 }, { 0.0, 0.0 } },
        { "fixed to another value", { 3.0, 3.0 }, { 0.0, 10.0 }, { 3.0, 3.0 } },
    };

    bool passed = true;

    for(auto& C : cases)
    {
        auto bounds = SHOT::MIPSolverBase::widenNarrowInterval(C.bounds, C.outerBounds);

        if(std::abs(bounds.first - C.expected.first) > 1e-12 || std::abs(bounds.second - C.expected.second) > 1e-12)
        {
            std::cout << "Wrong bounds [" << bounds.first << ", " << bounds.second << "]: " << C.description << '\n';
            passed = false;
        }
    }

    return (passed);
}

bool ModelTestHomogeneousFunctions()
{
    bool passed = true;

    auto solver = createTestSolver();
    auto problem = std::make_shared<SHOT::Problem>(solver->getEnvironment());
    auto x = std::make_shared<SHOT::Variable>("x", SHOT::E_VariableType::Real, 0.5, 10.0);
    auto y = std::make_shared<SHOT::Variable>("y", SHOT::E_VariableType::Real, 0.5, 10.0);
    auto z = std::make_shared<SHOT::Variable>("z", SHOT::E_VariableType::Real, 0.5, 10.0);
    problem->add({ x, y, z });

    auto var = [](const SHOT::VariablePtr& variable) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionVariable>(variable)); };

    auto number = [](double value) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionConstant>(value)); };

    auto sum = [](const SHOT::NonlinearExpressionPtr& first,
                   const SHOT::NonlinearExpressionPtr& second) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionSum>(first, second)); };

    auto product = [](const SHOT::NonlinearExpressionPtr& first,
                       const SHOT::NonlinearExpressionPtr& second) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionProduct>(first, second)); };

    auto divide = [](const SHOT::NonlinearExpressionPtr& first,
                      const SHOT::NonlinearExpressionPtr& second) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionDivide>(first, second)); };

    auto square = [](const SHOT::NonlinearExpressionPtr& child) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionSquare>(child)); };

    auto root = [](const SHOT::NonlinearExpressionPtr& child) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionSquareRoot>(child)); };

    auto exponential = [](const SHOT::NonlinearExpressionPtr& child) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionExp>(child)); };

    auto logarithm = [](const SHOT::NonlinearExpressionPtr& child) -> SHOT::NonlinearExpressionPtr
    { return (std::make_shared<SHOT::ExpressionLog>(child)); };

    struct Case
    {
        std::string name;
        SHOT::NonlinearExpressionPtr expression;
        std::optional<double> degree;
    };

    const std::vector<Case> cases = {
        { "sqrt(x^2 + (y - z)^2)",
            root(sum(square(var(x)), square(sum(var(y), std::make_shared<SHOT::ExpressionNegate>(var(z)))))), 1.0 },
        { "x^2/y + z^2/y", sum(divide(square(var(x)), var(y)), divide(square(var(z)), var(y))), 1.0 },
        { "x*log(x/y) + y*log(y/z)",
            sum(product(var(x), logarithm(divide(var(x), var(y)))), product(var(y), logarithm(divide(var(y), var(z))))),
            1.0 },
        { "x*exp(y/x)", product(var(x), exponential(divide(var(y), var(x)))), 1.0 },
        { "x^0.3*y^0.7",
            product(std::make_shared<SHOT::ExpressionPower>(var(x), number(0.3)),
                std::make_shared<SHOT::ExpressionPower>(var(y), number(0.7))),
            1.0 },
        { "1/(1/x + 1/y)",
            std::make_shared<SHOT::ExpressionInvert>(sum(
                std::make_shared<SHOT::ExpressionInvert>(var(x)), std::make_shared<SHOT::ExpressionInvert>(var(y)))),
            1.0 },
        { "|x*y|", std::make_shared<SHOT::ExpressionAbs>(product(var(x), var(y))), 2.0 },
        { "exp(x/y)", exponential(divide(var(x), var(y))), 0.0 },
        { "sqrt(x^2 + y^2 + 1)", root(sum(sum(square(var(x)), square(var(y))), number(1.0))), std::nullopt },
        { "x^2 + y", sum(square(var(x)), var(y)), std::nullopt },
        { "x*log(x) + y*log(y)", sum(product(var(x), logarithm(var(x))), product(var(y), logarithm(var(y)))),
            std::nullopt },
    };

    for(auto& C : cases)
    {
        auto degree = SHOT::getHomogeneityDegree(C.expression);

        if(degree.has_value() != C.degree.has_value() || (degree && std::abs(*degree - *C.degree) > 1e-12))
        {
            std::cout << "  FAILED: " << C.name << " has the degree " << (degree ? std::to_string(*degree) : "unknown")
                      << ".\n";
            passed = false;
        }

        // The definition f(t*x) = t^d * f(x)
        const SHOT::VectorDouble point = { 1.3, 2.1, 0.7 };

        for(double factor : { 0.5, 3.0 })
        {
            SHOT::VectorDouble scaledPoint = point;

            for(auto& P : scaledPoint)
                P *= factor;

            double expected = degree ? std::pow(factor, *degree) * C.expression->calculate(point) : 0.0;

            if(degree && std::abs(C.expression->calculate(scaledPoint) - expected) > 1e-12 * std::abs(expected))
            {
                std::cout << "  FAILED: the degree of " << C.name << " does not agree with its values.\n";
                passed = false;
            }
        }
    }

    // The other parts of a constraint
    auto checkConstraint = [&](const std::string& name, const SHOT::NonlinearConstraintPtr& constraint, bool expected)
    {
        if(constraint->isPositivelyHomogeneous() != expected)
        {
            std::cout << "  FAILED: the constraint " << name << " is " << (expected ? "not " : "")
                      << "identified as homogeneous.\n";
            passed = false;
        }
    };

    auto createConstraint = [&]()
    {
        auto constraint = std::make_shared<SHOT::NonlinearConstraint>("c", cases[0].expression, SHOT_DBL_MIN, 0.0);
        constraint->add(std::make_shared<SHOT::LinearTerm>(-2.0, x));
        constraint->add(std::make_shared<SHOT::SignomialTerm>(1.0,
            SHOT::SignomialElements {
                std::make_shared<SHOT::SignomialElement>(x, 2.0), std::make_shared<SHOT::SignomialElement>(z, -1.0) }));
        return (constraint);
    };

    checkConstraint("with a norm, a linear and a signomial term", createConstraint(), true);

    auto withConstant = createConstraint();
    withConstant->constant = 1.0;
    checkConstraint("with a constant", withConstant, false);

    auto withQuadraticTerm = createConstraint();
    withQuadraticTerm->add(std::make_shared<SHOT::QuadraticTerm>(1.0, x, y));
    checkConstraint("with a quadratic term", withQuadraticTerm, false);

    auto withSignomialTerm = createConstraint();
    withSignomialTerm->add(std::make_shared<SHOT::SignomialTerm>(1.0,
        SHOT::SignomialElements {
            std::make_shared<SHOT::SignomialElement>(x, 0.5), std::make_shared<SHOT::SignomialElement>(y, 0.3) }));
    checkConstraint("with a signomial term of another degree", withSignomialTerm, false);

    return (passed);
}
