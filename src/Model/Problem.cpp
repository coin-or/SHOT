/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Problem.h"
#include "../Enums.h"
#include "../Output.h"
#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"
#include "../Model/ScopedArtificialBoundRelaxation.h"
#include "../Model/Simplifications.h"
#include "../Debug/RunRecord.h"

#include "../Tasks/TaskReformulateProblem.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <functional>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

// Explicit template instantiation for CppAD::AD<double>
// This ensures the template is instantiated here and not duplicated in SHOTpy.so
#ifdef _MSC_VER
template class __declspec(dllexport) CppAD::AD<double>;
template class __declspec(dllexport) CppAD::ADFun<double>;
#else
template class CppAD::AD<double>;
template class CppAD::ADFun<double>;
#endif

// Custom CppAD error handler to avoid abort on cleanup errors
// This is needed because CppAD's thread_alloc has ODR issues with shared libraries
namespace
{
void shot_cppad_error_handler(bool /*known*/, int line, const char* file, const char* exp, const char* msg)
{
    // Check if this is the known cleanup error in thread_alloc
    std::string fileStr(file ? file : "");
    std::string expStr(exp ? exp : "");
    if(fileStr.find("thread_alloc.hpp") != std::string::npos && expStr.find("count_inuse_") != std::string::npos)
    {
        // Suppress this error - it's a harmless ODR issue during cleanup
        return;
    }

    // For other errors, throw an exception
    std::string error_msg = std::string("CppAD error at ") + file + ":" + std::to_string(line);
    if(msg)
        error_msg += std::string(" - ") + msg;
    throw std::runtime_error(error_msg);
}

// Register the custom error handler at library load time
struct SHOTCppADErrorHandlerRegistrar
{
    CppAD::ErrorHandler handler;
    SHOTCppADErrorHandlerRegistrar() : handler(shot_cppad_error_handler) { }
};
static SHOTCppADErrorHandlerRegistrar shot_cppad_error_handler_registrar;
}

namespace SHOT
{

std::string ProblemProperties::getClassification() const
{
    std::string classification;

    if(isLPProblem)
        classification = "LP";
    else if(isMILPProblem)
        classification = "MILP";
    else if(isQPProblem)
        classification = "QP";
    else if(isQCQPProblem)
        classification = "QCQP";
    else if(isMIQPProblem)
        classification = "MIQP";
    else if(isMIQCQPProblem)
        classification = "MIQCQP";
    else if(isNLPProblem)
        classification = "NLP";
    else if(isMINLPProblem)
        classification = "MINLP";

    if(convexity == E_ProblemConvexity::Convex)
        classification += ", convex";
    else if(convexity == E_ProblemConvexity::Nonconvex)
        classification += ", nonconvex";

    return (classification);
}

void Problem::calculateNonlinearJacobian(
    const std::vector<double>& point, CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>>& subset)
{
    // The variant of subgraph_jac_rev that takes the elements to calculate reads past the end of the derivatives of a
    // row when an element is not in the subgraph of the row, after the last element that is (CppAD 20210000.6). This
    // crashes for a row that depends on no variable, e.g., for 0/(0.01 + x) when the numerator is a variable fixed to
    // zero (heatexch_gen2), and can otherwise give a wrong value. The variant that selects rows and columns only
    // returns the elements in the subgraphs, which are then matched to the requested ones; both are in row-major order.
    size_t numberOfRows = ADFunctions.Range();
    size_t numberOfColumns = ADFunctions.Domain();

    const auto& rows = subset.row();
    const auto& columns = subset.col();

    std::vector<bool> selectRange(numberOfRows, false);
    std::vector<bool> selectDomain(numberOfColumns, false);

    for(size_t k = 0; k < subset.nnz(); k++)
    {
        selectRange[rows[k]] = true;
        selectDomain[columns[k]] = true;
    }

    CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>> calculated;
    ADFunctions.subgraph_jac_rev(selectDomain, selectRange, point, calculated);

    auto requestedOrder = subset.row_major();
    auto calculatedOrder = calculated.row_major();

    const auto& calculatedRows = calculated.row();
    const auto& calculatedColumns = calculated.col();
    const auto& calculatedValues = calculated.val();

    size_t c = 0;

    for(auto k : requestedOrder)
    {
        while(c < calculatedOrder.size()
            && (calculatedRows[calculatedOrder[c]] < rows[k]
                || (calculatedRows[calculatedOrder[c]] == rows[k]
                    && calculatedColumns[calculatedOrder[c]] < columns[k])))
            c++;

        if(c < calculatedOrder.size() && calculatedRows[calculatedOrder[c]] == rows[k]
            && calculatedColumns[calculatedOrder[c]] == columns[k])
            subset.set(k, calculatedValues[calculatedOrder[c]]);
        else
            subset.set(k, 0.0);
    }
}

void Problem::updateConstraints()
{
    // A constraint with both a lower and an upper bound, e.g. an equality constraint, is kept as it is. The dual
    // strategy needs nonlinear constraints of the form f(x) <= U, and these are created for the reformulated problem
    // in TaskReformulateProblem.

    // Each constraint is visited once, since a large problem has too many of them to stay in the cache from one pass
    // to the next: the bounds are swapped if needed, the constraint is standardized and its properties updated
    assert(numericConstraints.size()
        == linearConstraints.size() + quadraticConstraints.size() + nonlinearConstraints.size());

    auto owner = shared_from_this();

    this->objectiveFunction->takeOwnership(owner);

    env->output->outputTrace(" Standardizing and updating linear constraints");
    for(auto& C : linearConstraints)
    {
        if(C->valueLHS > C->valueRHS)
            std::swap(C->valueRHS, C->valueLHS);

        if(C->valueRHS == SHOT_DBL_MAX && C->valueLHS != SHOT_DBL_MIN)
        {
            if(C->valueRHS != 0.0)
                C->valueRHS = -C->valueLHS;

            C->valueLHS = SHOT_DBL_MIN;

            for(auto& T : C->linearTerms)
                T->coefficient *= -1.0;

            // The coefficients are changed directly, so the properties calculated from the terms, e.g. their
            // convexity and the cached Hessian of quadratic terms, are no longer valid
            C->linearTerms.invalidateProperties();

            C->constant *= -1.0;
        }

        C->updateProperties();
        C->takeOwnership(owner);
    }

    env->output->outputTrace(" Standardizing and updating quadratic constraints");
    for(auto& C : quadraticConstraints)
    {
        if(C->valueLHS > C->valueRHS)
            std::swap(C->valueRHS, C->valueLHS);

        if(C->valueRHS == SHOT_DBL_MAX && C->valueLHS != SHOT_DBL_MIN)
        {
            if(C->valueRHS != 0.0)
                C->valueRHS = -C->valueLHS;

            C->valueLHS = SHOT_DBL_MIN;

            for(auto& T : C->linearTerms)
                T->coefficient *= -1.0;

            C->linearTerms.invalidateProperties();

            for(auto& T : C->quadraticTerms)
                T->coefficient *= -1.0;

            C->quadraticTerms.invalidateProperties();

            C->properties.userFunctionConvexity = Utilities::negateConvexity(C->properties.userFunctionConvexity);

            C->constant *= -1.0;
        }

        C->updateProperties();
        C->takeOwnership(owner);
    }

    env->output->outputTrace(" Standardizing and updating nonlinear constraints");
    for(auto& C : nonlinearConstraints)
    {
        if(C->valueLHS > C->valueRHS)
            std::swap(C->valueRHS, C->valueLHS);

        C->variablesInNonlinearExpression.clear();

        if(C->valueRHS == SHOT_DBL_MAX && C->valueLHS != SHOT_DBL_MIN)
        {
            if(C->valueRHS != 0.0)
                C->valueRHS = -C->valueLHS;

            C->valueLHS = SHOT_DBL_MIN;

            for(auto& T : C->linearTerms)
                T->coefficient *= -1.0;

            C->linearTerms.invalidateProperties();

            for(auto& T : C->quadraticTerms)
                T->coefficient *= -1.0;

            C->quadraticTerms.invalidateProperties();

            for(auto& T : C->monomialTerms)
                T->coefficient *= -1.0;

            C->monomialTerms.invalidateProperties();

            for(auto& T : C->signomialTerms)
                T->coefficient *= -1.0;

            C->signomialTerms.invalidateProperties();

            C->properties.userFunctionConvexity = Utilities::negateConvexity(C->properties.userFunctionConvexity);

            if(C->nonlinearExpression)
                // finalize() simplifies the expression when it extracts its terms. Avoid walking a large
                // expression tree here as well just to standardize the constraint's bounds.
                C->nonlinearExpression = std::make_shared<ExpressionNegate>(C->nonlinearExpression);

            C->constant *= -1.0;
        }

        C->updateProperties();
        C->takeOwnership(owner);
    }
}

void Problem::updateConvexity()
{
    bool assumeConvex = env->settings->getSetting<bool>("Model.Convexity.AssumeConvex");

    // The reasons for the convexity in debug mode, also of the functions whose properties were updated before they
    // belonged to the problem
    objectiveFunction->updateConvexityReason();

    if(assumeConvex && objectiveFunction->properties.convexity != E_Convexity::Linear)
    {
        objectiveFunction->properties.convexity
            = (objectiveFunction->properties.isMinimize) ? E_Convexity::Convex : E_Convexity::Concave;

        if(!objectiveFunction->properties.convexityReason.empty())
            objectiveFunction->properties.convexityReason = "assumed by Model.Convexity.AssumeConvex";
    }

    properties.isObjectiveConvexityUserSpecified
        = objectiveFunction->properties.userFunctionConvexity != E_Convexity::NotSet
        && objectiveFunction->properties.convexity
            == (objectiveFunction->properties.isMinimize ? E_Convexity::Convex : E_Convexity::Concave);

    properties.numberOfUserSpecifiedConvexConstraints = 0;

    // The convexity of a linear constraint is Linear, so only the quadratic and nonlinear constraints are visited
    auto updateConstraintConvexity = [&](const auto& C)
    {
        C->updateConvexityReason();

        if(assumeConvex && C->properties.convexity != E_Convexity::Linear)
        {
            C->properties.convexity = E_Convexity::Convex;

            if(!C->properties.convexityReason.empty())
                C->properties.convexityReason = "assumed by Model.Convexity.AssumeConvex";
        }

        if(C->properties.userFunctionConvexity != E_Convexity::NotSet && C->properties.convexity == E_Convexity::Convex)
            properties.numberOfUserSpecifiedConvexConstraints++;
    };

    for(auto& C : quadraticConstraints)
        updateConstraintConvexity(C);

    for(auto& C : nonlinearConstraints)
        updateConstraintConvexity(C);

    if(assumeConvex)
    {
        properties.convexity = E_ProblemConvexity::Convex;
    }
    else
    {
        if(objectiveFunction->properties.isMinimize
            && (objectiveFunction->properties.convexity == E_Convexity::Linear
                || objectiveFunction->properties.convexity == E_Convexity::Convex))
        {
            properties.convexity = E_ProblemConvexity::Convex;
        }
        else if(objectiveFunction->properties.isMaximize
            && (objectiveFunction->properties.convexity == E_Convexity::Linear
                || objectiveFunction->properties.convexity == E_Convexity::Concave))
        {
            properties.convexity = E_ProblemConvexity::Convex;
        }
        else if(objectiveFunction->properties.convexity == E_Convexity::Nonconvex)
        {
            properties.convexity = E_ProblemConvexity::Nonconvex;
        }
        else
        {
            properties.convexity = E_ProblemConvexity::Nonconvex;
        }

        if(properties.convexity == E_ProblemConvexity::Convex)
        {
            for(auto& C : quadraticConstraints)
            {
                if(C->properties.convexity != E_Convexity::Linear && C->properties.convexity != E_Convexity::Convex)
                {
                    properties.convexity = E_ProblemConvexity::Nonconvex;
                    break;
                }
            }

            if(properties.convexity != E_ProblemConvexity::Nonconvex)
            {
                for(auto& C : nonlinearConstraints)
                {
                    if(C->properties.convexity != E_Convexity::Linear && C->properties.convexity != E_Convexity::Convex)
                    {
                        properties.convexity = E_ProblemConvexity::Nonconvex;
                        break;
                    }
                }
            }
        }
    }
}

void Problem::updateVariableBounds()
{
    auto numVariables = allVariables.size();

    // Update bound vectors
    if(variableLowerBounds.size() != numVariables)
        variableLowerBounds.resize(numVariables);

    if(variableUpperBounds.size() != numVariables)
        variableUpperBounds.resize(numVariables);

    if(variableBounds.size() != numVariables)
        variableBounds.resize(numVariables);

    for(size_t i = 0; i < numVariables; i++)
        updateVariableBounds(i);
}

void Problem::updateVariableBounds(size_t position)
{
    auto& V = allVariables[position];

    if(V->properties.type == E_VariableType::Integer && V->lowerBound > -1 && V->upperBound < 2
        && V->lowerBound != V->upperBound)
    {
        V->properties.type = E_VariableType::Binary;
        V->lowerBound = 0.0;
        V->upperBound = 1.0;
    }

    variableLowerBounds[position] = V->lowerBound;
    variableUpperBounds[position] = V->upperBound;
    variableBounds[position] = Interval(V->lowerBound, V->upperBound);
}

void Problem::updateVariables()
{
    nonlinearVariables.clear();
    nonlinearExpressionVariables.clear();

    auto numVariables = allVariables.size();

    if(variableLowerBounds.size() != numVariables)
        variableLowerBounds.resize(numVariables);

    if(variableUpperBounds.size() != numVariables)
        variableUpperBounds.resize(numVariables);

    if(variableBounds.size() != numVariables)
        variableBounds.resize(numVariables);

    // The variables are visited once for everything that does not need the constraints, since a large problem has
    // too many of them to stay in the cache from one pass to the next. The pass also checks whether the variables are
    // in the order of their indexes, and whether the variables of each type are in the order they have in all
    // variables, without reading the variables again: a list of one type is then in the order of the indexes as well.
    std::array<std::reference_wrapper<Variables>, 5> typedVariables { realVariables, binaryVariables, integerVariables,
        semicontinuousVariables, semiintegerVariables };
    std::array<size_t, 5> typedPositions { };

    auto owner = shared_from_this();
    bool areVariablesSorted = true;
    int previousIndex = -1;

    for(size_t i = 0; i < numVariables; i++)
    {
        auto& V = allVariables[i];

        if(V->getIndex() < previousIndex)
            areVariablesSorted = false;

        previousIndex = V->getIndex();

        for(size_t k = 0; k < typedVariables.size(); k++)
        {
            auto& typed = typedVariables[k].get();

            if(typedPositions[k] < typed.size() && typed[typedPositions[k]] == V)
                typedPositions[k]++;
        }

        V->properties.isNonlinear = false;
        V->properties.inObjectiveFunction = false;
        V->properties.inLinearConstraints = false;
        V->properties.inQuadraticConstraints = false;
        V->properties.inNonlinearConstraints = false;
        V->properties.inMonomialTerms = false;
        V->properties.inSignomialTerms = false;
        V->properties.inNonlinearExpression = false;
        V->properties.inLinearTerms = false;
        V->properties.inQuadraticTerms = false;
        V->properties.inNumberOfLinearTerms = 0;

        V->takeOwnership(owner);

        updateVariableBounds(i);
    }

    if(!areVariablesSorted)
    {
        // The bound vectors follow the positions of the variables
        allVariables.sortByIndex();
        updateVariableBounds();
    }

    for(size_t k = 0; k < typedVariables.size(); k++)
    {
        if(!areVariablesSorted || typedPositions[k] != typedVariables[k].get().size())
            typedVariables[k].get().sortByIndex();
    }

    auxiliaryVariables.sortByIndex();

    auto linearObjective = std::dynamic_pointer_cast<LinearObjectiveFunction>(objectiveFunction);
    auto quadraticObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objectiveFunction);
    auto nonlinearObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objectiveFunction);

    if(objectiveFunction->properties.hasLinearTerms)
    {
        for(auto& T : linearObjective->linearTerms)
        {
            T->variable->properties.inObjectiveFunction = true;
            T->variable->properties.inLinearTerms = true;
            T->variable->properties.inNumberOfLinearTerms++;
        }
    }

    if(objectiveFunction->properties.hasQuadraticTerms)
    {
        for(auto& T : quadraticObjective->quadraticTerms)
        {
            T->firstVariable->properties.inObjectiveFunction = true;
            T->secondVariable->properties.inObjectiveFunction = true;
            T->firstVariable->properties.inQuadraticTerms = true;
            T->secondVariable->properties.inQuadraticTerms = true;
            T->firstVariable->properties.isNonlinear = true;
            T->secondVariable->properties.isNonlinear = true;
        }
    }

    if(objectiveFunction->properties.hasMonomialTerms)
    {
        for(auto& T : nonlinearObjective->monomialTerms)
        {
            for(auto& V : T->variables)
            {
                V->properties.inObjectiveFunction = true;
                V->properties.inMonomialTerms = true;
                V->properties.isNonlinear = true;
            }
        }
    }

    if(objectiveFunction->properties.hasSignomialTerms)
    {
        for(auto& T : nonlinearObjective->signomialTerms)
        {
            for(auto& E : T->elements)
            {
                E->variable->properties.inObjectiveFunction = true;
                E->variable->properties.inSignomialTerms = true;
                E->variable->properties.isNonlinear = true;
            }
        }
    }

    if(objectiveFunction->properties.hasNonlinearExpression)
    {
        for(auto& V : nonlinearObjective->variablesInNonlinearExpression)
        {
            V->properties.inObjectiveFunction = true;
            V->properties.inNonlinearExpression = true;

            V->properties.isNonlinear = true;
        }
    }

    for(auto& C : linearConstraints)
    {
        for(auto& T : C->linearTerms)
        {
            T->variable->properties.inLinearConstraints = true;
            T->variable->properties.inLinearTerms = true;
            T->variable->properties.inNumberOfLinearTerms++;
        }
    }

    for(auto& C : quadraticConstraints)
    {
        for(auto& T : C->linearTerms)
        {
            T->variable->properties.inLinearTerms = true;
            T->variable->properties.inQuadraticConstraints = true;
            T->variable->properties.inNumberOfLinearTerms++;
        }

        for(auto& T : C->quadraticTerms)
        {
            T->firstVariable->properties.inQuadraticConstraints = true;
            T->secondVariable->properties.inQuadraticConstraints = true;
            T->firstVariable->properties.inQuadraticTerms = true;
            T->secondVariable->properties.inQuadraticTerms = true;
            T->firstVariable->properties.isNonlinear = true;
            T->secondVariable->properties.isNonlinear = true;
        }
    }

    for(auto& C : nonlinearConstraints)
    {
        for(auto& T : C->linearTerms)
        {
            T->variable->properties.inLinearTerms = true;
            T->variable->properties.inNonlinearConstraints = true;
            T->variable->properties.inNumberOfLinearTerms++;
        }

        for(auto& T : C->quadraticTerms)
        {
            T->firstVariable->properties.inQuadraticTerms = true;
            T->secondVariable->properties.inQuadraticTerms = true;
            T->firstVariable->properties.inNonlinearConstraints = true;
            T->secondVariable->properties.inNonlinearConstraints = true;
            T->firstVariable->properties.isNonlinear = true;
            T->secondVariable->properties.isNonlinear = true;
        }

        for(auto& V : C->variablesInMonomialTerms)
        {
            V->properties.inMonomialTerms = true;
            V->properties.inNonlinearConstraints = true;
            V->properties.isNonlinear = true;
        }

        for(auto& V : C->variablesInSignomialTerms)
        {
            V->properties.inSignomialTerms = true;
            V->properties.inNonlinearConstraints = true;
            V->properties.isNonlinear = true;
        }

        for(auto& V : C->variablesInNonlinearExpression)
        {
            V->properties.inNonlinearExpression = true;
            V->properties.inNonlinearConstraints = true;
            V->properties.isNonlinear = true;
        }
    }

    for(auto& V : allVariables)
    {
        if(V->properties.isNonlinear)
            nonlinearVariables.push_back(V);

        if(V->properties.inNonlinearExpression)
            nonlinearExpressionVariables.push_back(V);

        assert(!V->properties.isNonlinear
            || (V->properties.isNonlinear
                && (V->properties.inQuadraticTerms || V->properties.inMonomialTerms || V->properties.inSignomialTerms
                    || V->properties.inNonlinearExpression)));
    }

    auxiliaryVariables.takeOwnership(owner);

    variablesUpdated = true;
}

void Problem::invalidateConvexityFromBounds()
{
    // The convexity of the quadratic terms does not depend on the bounds, and that of the nonlinear expressions is not
    // stored
    if(auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objectiveFunction))
    {
        objective->monomialTerms.invalidateProperties();
        objective->signomialTerms.invalidateProperties();
    }

    for(auto& C : nonlinearConstraints)
    {
        C->monomialTerms.invalidateProperties();
        C->signomialTerms.invalidateProperties();
    }
}

void Problem::updateProperties()
{
    env->output->outputTrace("Started updating properties of problem");

    // The convexity of a function may depend on the bounds of its variables, and must also hold when the artificial
    // bounds have been removed
    ScopedArtificialBoundRelaxation artificialBoundRelaxation(shared_from_this());

    if(artificialBoundRelaxation.isActive())
        invalidateConvexityFromBounds();

    objectiveFunction->updateProperties();

    env->output->outputTrace("Updating constraints");
    updateConstraints();
    env->output->outputTrace("Updating variables");
    updateVariables();
    env->output->outputTrace("Updating convexity");
    env->output->outputPhase("Detect model convexity");
    updateConvexity();

    properties.numberOfVariables = static_cast<int>(allVariables.size());
    properties.numberOfRealVariables = static_cast<int>(realVariables.size());
    properties.numberOfBinaryVariables = static_cast<int>(binaryVariables.size());
    properties.numberOfIntegerVariables = static_cast<int>(integerVariables.size());
    properties.numberOfSemicontinuousVariables = static_cast<int>(semicontinuousVariables.size());
    properties.numberOfSemiintegerVariables = static_cast<int>(semiintegerVariables.size());
    properties.numberOfDiscreteVariables = properties.numberOfBinaryVariables + properties.numberOfIntegerVariables
        + properties.numberOfSemiintegerVariables;
    properties.numberOfNonlinearVariables = static_cast<int>(nonlinearVariables.size());
    properties.numberOfVariablesInNonlinearExpressions = static_cast<int>(nonlinearExpressionVariables.size());
    properties.numberOfAuxiliaryVariables = static_cast<int>(auxiliaryVariables.size());

    if(auxiliaryObjectiveVariable)
        properties.numberOfAuxiliaryVariables++;

    assert(properties.numberOfVariables
        == properties.numberOfRealVariables + properties.numberOfDiscreteVariables
            + properties.numberOfSemicontinuousVariables);

    properties.numberOfNumericConstraints = static_cast<int>(numericConstraints.size());
    properties.numberOfLinearConstraints = static_cast<int>(linearConstraints.size());

    bool isObjNonlinear = (objectiveFunction->properties.classification > E_ObjectiveFunctionClassification::Quadratic
        && (objectiveFunction->properties.hasQuadraticTerms || objectiveFunction->properties.hasMonomialTerms
            || objectiveFunction->properties.hasSignomialTerms
            || objectiveFunction->properties.hasNonlinearExpression));
    bool isObjQuadratic = (objectiveFunction->properties.classification == E_ObjectiveFunctionClassification::Quadratic
        && objectiveFunction->properties.hasQuadraticTerms);

    properties.numberOfQuadraticConstraints = 0;
    properties.numberOfConvexQuadraticConstraints = 0;
    properties.numberOfNonconvexQuadraticConstraints = 0;

    for(auto& C : quadraticConstraints)
    {
        if(C->properties.hasQuadraticTerms)
        {
            properties.numberOfQuadraticConstraints++;

            if(C->properties.convexity == E_Convexity::Convex)
                properties.numberOfConvexQuadraticConstraints++;
            else
                properties.numberOfNonconvexQuadraticConstraints++;
        }
    }

    properties.numberOfNonlinearConstraints = 0;
    properties.numberOfConvexNonlinearConstraints = 0;
    properties.numberOfNonconvexNonlinearConstraints = 0;
    properties.numberOfNonlinearExpressions = 0;

    for(auto& C : nonlinearConstraints)
    {
        if(C->properties.hasQuadraticTerms || C->properties.hasMonomialTerms || C->properties.hasSignomialTerms
            || C->properties.hasNonlinearExpression)
        {
            properties.numberOfNonlinearConstraints++;

            if(C->properties.convexity == E_Convexity::Convex)
                properties.numberOfConvexNonlinearConstraints++;
            else
                properties.numberOfNonconvexNonlinearConstraints++;
        }

        if(C->properties.hasNonlinearExpression)
            properties.numberOfNonlinearExpressions++;
    }

    if(objectiveFunction->properties.hasNonlinearExpression)
    {
        auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objectiveFunction);
        if(objective)
            properties.numberOfNonlinearExpressions++;
    }

    assert(properties.numberOfNumericConstraints
        == properties.numberOfLinearConstraints + properties.numberOfQuadraticConstraints
            + properties.numberOfNonlinearConstraints);

    bool areConstrsNonlinear = (properties.numberOfNonlinearConstraints > 0);
    bool areConstrsQuadratic = (properties.numberOfQuadraticConstraints > 0);

    properties.numberOfSpecialOrderedSets = static_cast<int>(specialOrderedSets.size());

    properties.isDiscrete = (properties.numberOfDiscreteVariables > 0 || properties.numberOfSemicontinuousVariables > 0
        || properties.numberOfSpecialOrderedSets > 0 || properties.numberOfSemiintegerVariables > 0);

    if(areConstrsNonlinear || isObjNonlinear)
        properties.isNonlinear = true;

    if(properties.isDiscrete)
    {
        if(areConstrsNonlinear || isObjNonlinear)
        {
            properties.isMINLPProblem = true;
            properties.isNLPProblem = false;
            properties.isMIQPProblem = false;
            properties.isQPProblem = false;
            properties.isMIQCQPProblem = false;
            properties.isQCQPProblem = false;
            properties.isMILPProblem = false;
            properties.isLPProblem = false;
        }
        else if(areConstrsQuadratic)
        {
            properties.isMINLPProblem = false;
            properties.isNLPProblem = false;
            properties.isMIQPProblem = false;
            properties.isQPProblem = false;
            properties.isMIQCQPProblem = true;
            properties.isQCQPProblem = false;
            properties.isMILPProblem = false;
            properties.isLPProblem = false;
        }
        else if(isObjQuadratic)
        {
            properties.isMINLPProblem = false;
            properties.isNLPProblem = false;
            properties.isMIQPProblem = true;
            properties.isQPProblem = false;
            properties.isMIQCQPProblem = false;
            properties.isQCQPProblem = false;
            properties.isMILPProblem = false;
            properties.isLPProblem = false;
        }
        else
        {
            properties.isMINLPProblem = false;
            properties.isNLPProblem = false;
            properties.isMIQPProblem = false;
            properties.isQPProblem = false;
            properties.isMIQCQPProblem = false;
            properties.isQCQPProblem = false;
            properties.isMILPProblem = true;
            properties.isLPProblem = false;
        }
    }
    else
    {
        properties.isDiscrete = false;

        if(areConstrsNonlinear || isObjNonlinear)
        {
            properties.isMINLPProblem = false;
            properties.isNLPProblem = true;
            properties.isMIQPProblem = false;
            properties.isQPProblem = false;
            properties.isMIQCQPProblem = false;
            properties.isQCQPProblem = false;
            properties.isMILPProblem = false;
            properties.isLPProblem = false;
        }
        else if(areConstrsQuadratic)
        {
            properties.isMINLPProblem = false;
            properties.isNLPProblem = false;
            properties.isMIQPProblem = false;
            properties.isQPProblem = false;
            properties.isMIQCQPProblem = false;
            properties.isQCQPProblem = true;
            properties.isMILPProblem = false;
            properties.isLPProblem = false;
        }
        else if(isObjQuadratic)
        {
            properties.isMINLPProblem = false;
            properties.isNLPProblem = false;
            properties.isMIQPProblem = false;
            properties.isQPProblem = true;
            properties.isMIQCQPProblem = false;
            properties.isQCQPProblem = false;
            properties.isMILPProblem = false;
            properties.isLPProblem = false;
        }
        else
        {
            properties.isMINLPProblem = false;
            properties.isNLPProblem = false;
            properties.isMIQPProblem = false;
            properties.isQPProblem = false;
            properties.isMIQCQPProblem = false;
            properties.isQCQPProblem = false;
            properties.isMILPProblem = false;
            properties.isLPProblem = true;
        }
    }

    properties.isValid = true;
    env->output->outputTrace("Finished updating properties of problem");
}

void Problem::updateFactorableFunctions()
{
    // The functions are built again when presolve has changed the problem
    factorableFunctions.clear();
    constraintsWithNonlinearExpressions.clear();

    if(properties.numberOfVariablesInNonlinearExpressions == 0)
    {
        return;
    }

    int nonlinearVariableCounter = 0;

    factorableFunctionVariables = std::vector<CppAD::AD<double>>(properties.numberOfVariablesInNonlinearExpressions);

    for(auto& V : nonlinearExpressionVariables)
    {
        assert(V->properties.inNonlinearExpression);

        factorableFunctionVariables[nonlinearVariableCounter] = 3.0;
        V->factorableFunctionVariable = &factorableFunctionVariables[nonlinearVariableCounter];
        V->properties.nonlinearVariableIndex = nonlinearVariableCounter;

        nonlinearVariableCounter++;
    }

    CppAD::Independent(factorableFunctionVariables);

    int nonlinearExpressionCounter = 0;

    // Every nonlinear expression gets an index, also one without variables, i.e., a constant, which CppAD handles: the
    // gradient and Hessian are evaluated by index, and the expressions must be as many as
    // properties.numberOfNonlinearExpressions counts
    for(auto& C : nonlinearConstraints)
    {
        if(C->properties.hasNonlinearExpression)
        {
            factorableFunctions.push_back(C->nonlinearExpression->getFactorableFunction());
            constraintsWithNonlinearExpressions.push_back(C);
            C->nonlinearExpressionIndex = nonlinearExpressionCounter;
            nonlinearExpressionCounter++;
        }
    }

    auto nonlinearObjectiveFunc = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objectiveFunction);

    if(objectiveFunction->properties.hasNonlinearExpression && nonlinearObjectiveFunc)
    {
        nonlinearObjectiveFunc->updateFactorableFunction();
        factorableFunctions.push_back(nonlinearObjectiveFunc->nonlinearExpression->getFactorableFunction());

        nonlinearObjectiveFunc->nonlinearExpressionIndex = nonlinearExpressionCounter;
    }

    if(factorableFunctions.size() > 0)
    {
        ADFunctions.Dependent(factorableFunctionVariables, factorableFunctions);

        // Evaluating a nonlinear expression at a point outside its domain (e.g. division by a variable that is
        // zero, or the gradient of a Euclidean-norm term at the origin) is expected to happen during the search
        // and produces NaN values, not a programming error. CppAD's debug-build NaN check (compiled out entirely
        // in release builds, see check_for_nan_ in forward.hpp/subgraph_reverse.hpp) would otherwise throw and
        // crash. Disabling it lets NaN flow through to the callers, which already check for it and discard the
        // resulting candidate point/cut instead of using it.
        ADFunctions.check_for_nan(false);
    }

    CppAD::AD<double>::abort_recording();
}

Problem::Problem(EnvironmentPtr env) : env(env) { }

Problem::~Problem()
{
    allVariables.clear();
    realVariables.clear();
    binaryVariables.clear();
    integerVariables.clear();
    semicontinuousVariables.clear();
    semiintegerVariables.clear();
    nonlinearVariables.clear();
    nonlinearExpressionVariables.clear();

    auxiliaryVariables.clear();

    variableLowerBounds.clear();
    variableUpperBounds.clear();

    numericConstraints.clear();
    linearConstraints.clear();
    quadraticConstraints.clear();
    nonlinearConstraints.clear();

    factorableFunctionVariables.clear();
    factorableFunctions.clear();
}

void Problem::finalize()
{
    if(isFinalized)
    {
        env->output->outputWarning(" Problem has already been finalized. Calling it again has no effect.");
        return;
    }

    if(!objectiveFunction)
    {
        env->output->outputError(" Problem has no objective function defined. Cannot finalize the problem.");
        throw std::runtime_error("Problem has no objective function defined. Cannot finalize the problem.");
    }

    if(allVariables.size() == 0)
    {
        env->output->outputError(" Problem has no variables defined.");
        throw std::runtime_error("Problem has no variables defined.");
    }

    // Simplifying an expression changes it in place, so an expression that is also used elsewhere, e.g., by another
    // constraint or in an expression the user keeps, is copied first. Otherwise simplifying it for one constraint
    // would change the others, and a negation could be applied twice
    for(auto& C : nonlinearConstraints)
    {
        if(C->nonlinearExpression && isSharedExpression(C->nonlinearExpression))
            C->nonlinearExpression = copyNonlinearExpression(C->nonlinearExpression.get());
    }

    if(auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objectiveFunction);
        objective && objective->nonlinearExpression && isSharedExpression(objective->nonlinearExpression))
    {
        objective->nonlinearExpression = copyNonlinearExpression(objective->nonlinearExpression.get());
    }

    // Need to update properties first so that hasNonlinearExpression etc. flags are set
    // before simplifyNonlinearExpressions() checks them
    updateProperties();

    // Extract quadratic, monomial and signomial terms from nonlinear expressions based on settings
    bool extractMonomialTerms = env->settings->getSetting<bool>("Model.Reformulation.Monomials.Extract");
    bool extractSignomialTerms = env->settings->getSetting<bool>("Model.Reformulation.Signomials.Extract");
    bool extractQuadraticTerms = (env->settings->getSetting<int>("Model.Reformulation.Quadratics.ExtractStrategy")
        >= static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractTermsToSame));

    env->output->outputPhase("Simplify model expressions");
    simplifyNonlinearExpressions(
        shared_from_this(), extractMonomialTerms, extractSignomialTerms, extractQuadraticTerms);

    // Restore the invariant that a constraint's index is its position, before anything is built from those
    // indexes. A reformulation may have removed a constraint from the middle of the list, and a constraint that
    // simplified into another type was just replaced in place by a newly constructed one that is not numbered yet.
    renumberConstraints();

    // Update properties again after simplification since constraint types may have changed
    updateProperties();
    updateFactorableFunctions();
    assert(verifyOwnership());

    // check that the same variable was not added twice
    assert(!auxiliaryObjectiveVariable
        || std::count(
               allVariables.begin(), allVariables.end(), std::static_pointer_cast<Variable>(auxiliaryObjectiveVariable))
            == 1);

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        getConstraintsJacobianSparsityPattern();

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        getLagrangianHessianSparsityPattern();

    isFinalized = true;
}

void Problem::renumberConstraints()
{
    int index = 0;

    for(auto& C : numericConstraints)
    {
        C->index = index;
        index++;
    }
}

void Problem::add(const Variables& variables)
{
    // The number of variables is taken before the first one is added, since the container given may be one of the
    // variable containers of the problem itself, which add(variable) pushes into
    size_t numberOfVariables = variables.size();

    for(size_t i = 0; i < numberOfVariables; i++)
        add(variables[i]);
}

void Problem::add(VariablePtr variable)
{
    variable->index = static_cast<int>(allVariables.size());
    allVariables.push_back(variable);

    switch(variable->properties.type)
    {
    case(E_VariableType::Real):
        realVariables.push_back(variable);
        break;
    case(E_VariableType::Binary):
        binaryVariables.push_back(variable);
        break;
    case(E_VariableType::Integer):
        integerVariables.push_back(variable);
        break;
    case(E_VariableType::Semicontinuous):
        semicontinuousVariables.push_back(variable);
        break;
    case(E_VariableType::Semiinteger):
        semiintegerVariables.push_back(variable);
        break;
    default:
        break;
    }

    variable->takeOwnership(shared_from_this());
    variablesUpdated = false;

    if(env->output->isTraceActive())
        env->output->outputTrace("Added variable to problem: " + variable->name);
}

void Problem::add(const AuxiliaryVariables& variables)
{
    // The number of variables is taken before the first one is added, since the container given may be one of the
    // variable containers of the problem itself, which add(variable) pushes into
    size_t numberOfVariables = variables.size();

    for(size_t i = 0; i < numberOfVariables; i++)
        add(variables[i]);
}

void Problem::add(AuxiliaryVariablePtr variable)
{
    variable->index = static_cast<int>(allVariables.size());
    allVariables.push_back(std::dynamic_pointer_cast<Variable>(variable));

    if(variable->properties.auxiliaryType == E_AuxiliaryVariableType::NonlinearObjectiveFunction)
        auxiliaryObjectiveVariable = variable;
    else
        auxiliaryVariables.push_back(variable);

    switch(variable->properties.type)
    {
    case(E_VariableType::Real):
        realVariables.push_back(variable);
        break;
    case(E_VariableType::Binary):
        binaryVariables.push_back(variable);
        break;
    case(E_VariableType::Integer):
        integerVariables.push_back(variable);
        break;
    case(E_VariableType::Semicontinuous):
        semicontinuousVariables.push_back(variable);
        break;
    case(E_VariableType::Semiinteger):
        semiintegerVariables.push_back(variable);
        break;
    default:
        break;
    }

    variable->takeOwnership(shared_from_this());
    variablesUpdated = false;

    if(env->output->isTraceActive())
        env->output->outputTrace("Added variable to problem: " + variable->name);
}

void Problem::add(NumericConstraintPtr constraint)
{
    constraint->index = static_cast<int>(numericConstraints.size());
    numericConstraints.push_back(constraint);

    if(constraint->properties.hasNonlinearExpression || constraint->properties.hasMonomialTerms
        || constraint->properties.hasSignomialTerms)
    {
        nonlinearConstraints.push_back(std::dynamic_pointer_cast<NonlinearConstraint>(constraint));
    }
    else if(constraint->properties.hasQuadraticTerms
        && constraint->properties.classification >= E_ConstraintClassification::QuadraticConsideredAsNonlinear)
    {
        nonlinearConstraints.push_back(std::dynamic_pointer_cast<NonlinearConstraint>(constraint));
    }
    else if(constraint->properties.hasQuadraticTerms)
    {
        quadraticConstraints.push_back(std::dynamic_pointer_cast<QuadraticConstraint>(constraint));
    }
    else
    {
        linearConstraints.push_back(std::dynamic_pointer_cast<LinearConstraint>(constraint));
    }

    constraint->takeOwnership(shared_from_this());

    if(env->output->isTraceActive())
        env->output->outputTrace("Added numeric constraint to problem: " + constraint->name);
}

void Problem::add(LinearConstraintPtr constraint)
{
    constraint->index = static_cast<int>(numericConstraints.size());
    numericConstraints.push_back(std::dynamic_pointer_cast<NumericConstraint>(constraint));
    linearConstraints.push_back(constraint);

    constraint->takeOwnership(shared_from_this());

    if(env->output->isTraceActive())
        env->output->outputTrace("Added linear constraint to problem: " + constraint->name);
}

void Problem::add(QuadraticConstraintPtr constraint)
{
    constraint->index = static_cast<int>(numericConstraints.size());
    numericConstraints.push_back(std::dynamic_pointer_cast<NumericConstraint>(constraint));
    quadraticConstraints.push_back(constraint);

    constraint->takeOwnership(shared_from_this());

    if(env->output->isTraceActive())
        env->output->outputTrace("Added quadratic constraint to problem: " + constraint->name);
}

void Problem::add(NonlinearConstraintPtr constraint)
{
    constraint->index = static_cast<int>(numericConstraints.size());
    numericConstraints.push_back(std::dynamic_pointer_cast<NumericConstraint>(constraint));
    nonlinearConstraints.push_back(constraint);

    constraint->takeOwnership(shared_from_this());

    if(env->output->isTraceActive())
        env->output->outputTrace("Added nonlinear constraint to problem: " + constraint->name);
}

void Problem::add(ObjectiveFunctionPtr objective)
{
    objectiveFunction = objective;
    objective->takeOwnership(shared_from_this());

    objectiveFunction->updateProperties();

    env->output->outputTrace("Added objective function to problem.");
}

void Problem::add(LinearObjectiveFunctionPtr objective)
{
    objectiveFunction = objective;
    objective->takeOwnership(shared_from_this());

    objectiveFunction->updateProperties();

    env->output->outputTrace("Added linear objective function to problem.");
}

void Problem::add(QuadraticObjectiveFunctionPtr objective)
{
    objectiveFunction = objective;
    objective->takeOwnership(shared_from_this());

    objectiveFunction->updateProperties();

    env->output->outputTrace("Added quadratic objective function to problem.");
}

void Problem::add(NonlinearObjectiveFunctionPtr objective)
{
    objectiveFunction = objective;
    objective->takeOwnership(shared_from_this());

    objectiveFunction->updateProperties();

    env->output->outputTrace("Added nonlinear objective function to problem.");
}

void Problem::add(SpecialOrderedSetPtr orderedSet)
{
    specialOrderedSets.push_back(orderedSet);

    if(orderedSet->type == E_SOSType::One)
        env->output->outputTrace("Added special ordered set of type 1 to problem.");
    else
        env->output->outputTrace("Added special ordered set of type 2 to problem.");
}

template <class T> void Problem::add(std::vector<T> elements)
{
    for(auto& E : elements)
    {
        add(E);

        E->takeOwnership(shared_from_this());
    }
}

std::vector<VariablePtr> Problem::getVariablesAtArtificialBounds(const VectorDouble& point)
{
    std::vector<VariablePtr> variables;

    for(auto& V : allVariables)
    {
        if(!V->properties.hasArtificialLowerBound && !V->properties.hasArtificialUpperBound)
            continue;

        if(V->getIndex() >= (int)point.size())
            continue;

        double value = point[V->getIndex()];

        // The variables are integer, so a smaller difference means that the variable is at the bound
        if((V->properties.hasArtificialLowerBound && value < V->lowerBound + 0.5)
            || (V->properties.hasArtificialUpperBound && value > V->upperBound - 0.5))
            variables.push_back(V);
    }

    return (variables);
}

void Problem::projectOntoVariableBounds(VectorDouble& point)
{
    for(auto& V : allVariables)
    {
        if(V->getIndex() >= (int)point.size())
            continue;

        double& value = point[V->getIndex()];
        value = std::max(V->lowerBound, std::min(V->upperBound, value));
    }
}

bool Problem::hasArtificialBounds()
{
    return (std::any_of(allVariables.begin(), allVariables.end(), [](const VariablePtr& V)
        { return (V->properties.hasArtificialLowerBound || V->properties.hasArtificialUpperBound); }));
}

VariablePtr Problem::getVariable(int variableIndex)
{
    if(variableIndex < 0 || variableIndex >= (int)allVariables.size())
    {
        throw VariableNotFoundException(
            fmt::format("Cannot find variable with index {} ", std::to_string(variableIndex)));
    }

    return allVariables.at(variableIndex);
}

ConstraintPtr Problem::getConstraint(int constraintIndex)
{
    if(constraintIndex < 0 || constraintIndex >= (int)numericConstraints.size())
    {
        throw ConstraintNotFoundException(
            fmt::format("Cannot find constraint with index {}", std::to_string(constraintIndex)));
    }

    return numericConstraints.at(constraintIndex);
}

double Problem::getVariableLowerBound(int variableIndex) { return allVariables.at(variableIndex)->lowerBound; }

double Problem::getVariableUpperBound(int variableIndex) { return allVariables.at(variableIndex)->upperBound; }

VectorDouble Problem::getVariableLowerBounds()
{
    if(!variablesUpdated)
    {
        updateVariableBounds();
    }

    return variableLowerBounds;
}

VectorDouble Problem::getVariableUpperBounds()
{
    if(!variablesUpdated)
    {
        updateVariableBounds();
    }

    return variableUpperBounds;
}

const IntervalVector& Problem::getVariableBounds()
{
    if(!variablesUpdated)
    {
        updateVariableBounds();
    }

    return variableBounds;
}

AuxiliaryVariables Problem::getAuxiliaryVariablesOfType(E_AuxiliaryVariableType type)
{
    AuxiliaryVariables variables;

    for(auto& V : auxiliaryVariables)
    {
        if(V->properties.auxiliaryType == type)
            variables.push_back(V);
    }

    return (variables);
}

void Problem::setVariableLowerBound(int variableIndex, double bound)
{
    setVariableBounds(variableIndex, bound, allVariables.at(variableIndex)->upperBound);
}

void Problem::setVariableUpperBound(int variableIndex, double bound)
{
    setVariableBounds(variableIndex, allVariables.at(variableIndex)->lowerBound, bound);
}

void Problem::setVariableBounds(int variableIndex, double lowerBound, double upperBound)
{
    auto& variable = allVariables.at(variableIndex);
    double oldLowerBound = variable->lowerBound;
    double oldUpperBound = variable->upperBound;

    variable->lowerBound = lowerBound;
    variable->upperBound = upperBound;

    if(oldLowerBound != lowerBound || oldUpperBound != upperBound)
        recordBoundChange(*variable, oldLowerBound, oldUpperBound, lowerBound, upperBound, E_BoundChangeKind::Set);

    // The bound vectors are kept up to date, since they are otherwise only recalculated when the variables change
    if(variablesUpdated && variableIndex < (int)variableBounds.size())
    {
        variableLowerBounds[variableIndex] = lowerBound;
        variableUpperBounds[variableIndex] = upperBound;
        variableBounds[variableIndex] = Interval(lowerBound, upperBound);
    }
}

void Problem::addBoundContradiction(BoundContradiction contradiction)
{
    numberOfBoundContradictions++;

    if(firstBoundContradiction)
        return;

    contradiction.number = numberOfBoundContradictions;
    firstBoundContradiction = std::move(contradiction);
}

void Problem::restoreNumberOfBoundContradictions(int number)
{
    numberOfBoundContradictions = number;

    if(firstBoundContradiction && firstBoundContradiction->number > number)
        firstBoundContradiction.reset();
}

void Problem::setBoundContradictionContext(int numberBefore, const std::string& constraint, const std::string& reason)
{
    if(!firstBoundContradiction || firstBoundContradiction->number <= numberBefore)
        return;

    if(firstBoundContradiction->constraint.empty())
        firstBoundContradiction->constraint = constraint;

    if(firstBoundContradiction->reason.empty())
        firstBoundContradiction->reason = reason;
}

void Problem::setBoundContradictionTechnique(int numberBefore, const std::string& technique)
{
    if(firstBoundContradiction && firstBoundContradiction->number > numberBefore
        && firstBoundContradiction->technique.empty())
        firstBoundContradiction->technique = technique;
}

void Problem::recordBoundChange(const Variable& variable, double oldLowerBound, double oldUpperBound,
    double newLowerBound, double newUpperBound, E_BoundChangeKind kind)
{
    auto boundChangeLog = getBoundChangeLog(env);

    if(!boundChangeLog || !boundChangeLog->isContextNeeded())
        return;

    BoundChange change;
    change.problem = getNameInBoundChangeLog();

    if(change.problem.empty())
        return;

    change.variable = variable.name;
    change.oldLowerBound = oldLowerBound;
    change.oldUpperBound = oldUpperBound;
    change.newLowerBound = newLowerBound;
    change.newUpperBound = newUpperBound;
    change.kind = kind;

    if(boundChangeLog->isActive())
        boundChangeLog->add(change);

    // The trial boxes of probing are restored, and do not exclude the reference
    auto reference = getReferenceSolution(env);

    if(!reference || !reference->isActive() || boundChangeLog->isTemporary())
        return;

    reference->checkBoundChange(env, change, variable.getIndex(), boundChangeLog->getStage(),
        boundChangeLog->getTechnique(), boundChangeLog->getCause());
}

std::string Problem::getNameInBoundChangeLog() const
{
    if(!env)
        return ("");

    // Also while the problem is created, before a shared pointer owns it
    auto self = weak_from_this().lock();

    if(!self)
        return ("");

    if(env->reformulatedProblem == self)
        return ("reformulated");

    if(env->problem == self)
        return ("original");

    if(env->presolvedProblem == self)
        return ("presolved");

    return ("");
}

void Problem::updateVariableBoundVectors(const Variable& variable)
{
    int index = variable.getIndex();

    // The vectors are recalculated from the variables anyway when the variables have changed since then
    if(!variablesUpdated || index < 0 || index >= (int)variableBounds.size() || allVariables[index].get() != &variable)
        return;

    variableLowerBounds[index] = variable.lowerBound;
    variableUpperBounds[index] = variable.upperBound;
    variableBounds[index] = Interval(variable.lowerBound, variable.upperBound);
}

std::shared_ptr<std::vector<std::pair<NumericConstraintPtr, Variables>>>
    Problem::getConstraintsJacobianSparsityPattern()
{
    if(constraintGradientSparsityPattern)
    {
        // Already defined
        return (constraintGradientSparsityPattern);
    }

    constraintGradientSparsityPattern = std::make_shared<std::vector<std::pair<NumericConstraintPtr, Variables>>>();

    for(auto& C : numericConstraints)
    {
        constraintGradientSparsityPattern->push_back(std::make_pair(C, *C->getGradientSparsityPattern()));
    }

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        std::stringstream filename;
        filename << env->settings->getSetting<std::string>("Output.Debug.Path");

        filename << "/sparsitypattern_jacobian";

        if(properties.isReformulated)
            filename << "_ref";

        filename << ".txt";

        std::stringstream stream;

        for(auto& P : *constraintGradientSparsityPattern)
        {
            stream << P.first->name << ":\n";

            for(auto& V : P.second)
                stream << "\t " << V->name << '\n';
        }

        Utilities::writeStringToFile(filename.str(), stream.str());
    }

    return (constraintGradientSparsityPattern);
}

std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> Problem::getConstraintsHessianSparsityPattern()
{
    if(constraintsHessianSparsityPattern)
    {
        // Already defined
        return (constraintsHessianSparsityPattern);
    }

    constraintsHessianSparsityPattern = std::make_shared<std::vector<std::pair<VariablePtr, VariablePtr>>>();

    for(auto& C : this->numericConstraints)
    {
        for(auto& E : *C->getHessianSparsityPattern())
        {
            constraintsHessianSparsityPattern->push_back(E);
        }
    }

    // Sorts the elements
    std::sort(constraintsHessianSparsityPattern->begin(), constraintsHessianSparsityPattern->end(),
        [](const std::pair<VariablePtr, VariablePtr>& elementOne, const std::pair<VariablePtr, VariablePtr>& elementTwo)
        {
            if(elementOne.first->getIndex() != elementTwo.first->getIndex())
                return (elementOne.first->getIndex() < elementTwo.first->getIndex());

            return (elementOne.second->getIndex() < elementTwo.second->getIndex());
        });

    // Remove duplicates
    auto last = std::unique(constraintsHessianSparsityPattern->begin(), constraintsHessianSparsityPattern->end());
    constraintsHessianSparsityPattern->erase(last, constraintsHessianSparsityPattern->end());

    return (constraintsHessianSparsityPattern);
}

std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> Problem::getLagrangianHessianSparsityPattern()
{
    if(lagrangianHessianSparsityPattern)
    {
        // Already defined
        return (lagrangianHessianSparsityPattern);
    }

    lagrangianHessianSparsityPattern = std::make_shared<std::vector<std::pair<VariablePtr, VariablePtr>>>();

    for(auto& E : *objectiveFunction->getHessianSparsityPattern())
    {
        lagrangianHessianSparsityPattern->push_back(E);
    }

    for(auto& C : quadraticConstraints)
    {
        for(auto& E : *C->getHessianSparsityPattern())
        {
            lagrangianHessianSparsityPattern->push_back(E);
        }
    }

    for(auto& C : nonlinearConstraints)
    {
        for(auto& E : *C->getHessianSparsityPattern())
        {
            lagrangianHessianSparsityPattern->push_back(E);
        }
    }

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        std::stringstream filename;
        filename << env->settings->getSetting<std::string>("Output.Debug.Path");
        filename << "/sparsitypattern_hessianoflagrangian";

        if(properties.isReformulated)
            filename << "_ref";

        filename << ".txt";

        std::stringstream stream;

        for(auto& P : *lagrangianHessianSparsityPattern)
        {
            stream << P.first->name << "\t" << P.second->name << '\n';
        }

        Utilities::writeStringToFile(filename.str(), stream.str());
    }

    // Sorts the elements
    std::sort(lagrangianHessianSparsityPattern->begin(), lagrangianHessianSparsityPattern->end(),
        [](const std::pair<VariablePtr, VariablePtr>& elementOne, const std::pair<VariablePtr, VariablePtr>& elementTwo)
        {
            if(elementOne.first->getIndex() < elementTwo.first->getIndex())
                return (true);
            if(elementOne.first->getIndex() == elementTwo.first->getIndex())
                return (elementOne.second->getIndex() < elementTwo.second->getIndex());
            return (false);
        });

    // Remove duplicates
    auto last = std::unique(lagrangianHessianSparsityPattern->begin(), lagrangianHessianSparsityPattern->end());
    lagrangianHessianSparsityPattern->erase(last, lagrangianHessianSparsityPattern->end());

    return (lagrangianHessianSparsityPattern);
}

// The values of the constraints below are calculated without the pointer to the constraint, which is only set for the
// value that is returned, since getPointer() locks the weak pointer to the constraint in every evaluation

// The value of a constraint for the largest value. A constraint that is not defined at the point, e.g., at a quotient
// 0/0, has a value that is not a number, which no comparison with the other values or a tolerance would see, so that
// the point would be regarded as feasible. It is regarded as the largest violation instead.
template <typename T>
static NumericConstraintValue calculateValueForMaximum(const VectorDouble& point, const T& constraint)
{
    auto value = constraint->calculateNumericValueWithoutConstraint(point);

    if(std::isnan(value.normalizedValue))
    {
        value.normalizedValue = SHOT_DBL_MAX;
        value.error = SHOT_DBL_MAX;
    }

    return (value);
}

// The largest value of the constraints, the first one if several are equal. If activeConstraints is given, the
// constraints with positive values are added to it.
template <typename T>
static NumericConstraintValue getMaxValueOfConstraints(const VectorDouble& point,
    const std::vector<T>& constraintSelection, std::vector<NumericConstraint*>* activeConstraints = nullptr)
{
    assert(constraintSelection.size() > 0);

    auto value = calculateValueForMaximum(point, constraintSelection[0]);
    size_t index = 0;

    if(activeConstraints && value.normalizedValue > 0)
        activeConstraints->push_back(&*constraintSelection[0]);

    for(size_t i = 1; i < constraintSelection.size(); i++)
    {
        auto tmpValue = calculateValueForMaximum(point, constraintSelection[i]);

        if(tmpValue.normalizedValue > value.normalizedValue)
        {
            value = tmpValue;
            index = i;
        }

        if(activeConstraints && tmpValue.normalizedValue > 0)
            activeConstraints->push_back(&*constraintSelection[i]);
    }

    value.constraint = constraintSelection[index]->getPointer();
    return value;
}

// The value of the constraint with the largest error among those that are not fulfilled, the first one if several are
// equal, or none if all are fulfilled. The constraints that are not fulfilled are passed to addActiveConstraint.
template <typename T, typename AddActiveConstraint>
static std::optional<NumericConstraintValue> getMostDeviatingValueOfConstraints(
    const VectorDouble& point, const std::vector<T>& constraintSelection, AddActiveConstraint addActiveConstraint)
{
    std::optional<NumericConstraintValue> optional;
    size_t index = 0;

    for(size_t i = 0; i < constraintSelection.size(); i++)
    {
        auto constraintValue = constraintSelection[i]->calculateNumericValueWithoutConstraint(point);

        if(constraintValue.isFulfilled)
            continue;

        addActiveConstraint(constraintSelection[i]);

        if(!optional || constraintValue.error > optional->error)
        {
            optional = constraintValue;
            index = i;
        }
    }

    if(optional)
        optional->constraint = constraintSelection[index]->getPointer();

    return optional;
}

std::optional<NumericConstraintValue> Problem::getMostDeviatingNumericConstraint(const VectorDouble& point)
{
    return (this->getMostDeviatingNumericConstraint(point, numericConstraints));
}

std::optional<NumericConstraintValue> Problem::getMostDeviatingNonlinearOrQuadraticConstraint(const VectorDouble& point)
{
    std::optional<NumericConstraintValue> constraintValue;

    if(properties.numberOfNonlinearConstraints > 0)
    {
        constraintValue = getMaxNumericConstraintValue(point, nonlinearConstraints);

        if(properties.numberOfQuadraticConstraints > 0)
        {
            auto quadConstraintValue = getMaxNumericConstraintValue(point, quadraticConstraints);

            if(quadConstraintValue.error > constraintValue->error)
                constraintValue = quadConstraintValue;
        }
    }
    else if(properties.numberOfQuadraticConstraints > 0)
    {
        constraintValue = getMaxNumericConstraintValue(point, quadraticConstraints);
    }

    return (constraintValue);
}

std::optional<NumericConstraintValue> Problem::getMostDeviatingNonlinearConstraint(const VectorDouble& point)
{
    return (this->getMostDeviatingNumericConstraint(point, nonlinearConstraints));
}

template <typename T>
std::optional<NumericConstraintValue> Problem::getMostDeviatingNumericConstraint(
    const VectorDouble& point, const std::vector<T>& constraintSelection)
{
    return getMostDeviatingValueOfConstraints(point, constraintSelection, [](const T&) { });
}

template <typename T>
std::optional<NumericConstraintValue> Problem::getMostDeviatingNumericConstraint(const VectorDouble& point,
    const std::vector<std::shared_ptr<T>>& constraintSelection, std::vector<T*>& activeConstraints)
{
    assert(activeConstraints.size() == 0);

    return getMostDeviatingValueOfConstraints(point, constraintSelection,
        [&activeConstraints](const std::shared_ptr<T>& constraint) { activeConstraints.push_back(constraint.get()); });
}

template <typename T>
std::optional<NumericConstraintValue> Problem::getMostDeviatingNumericConstraint(const VectorDouble& point,
    const std::vector<std::shared_ptr<T>>& constraintSelection, std::vector<std::shared_ptr<T>>& activeConstraints)
{
    assert(activeConstraints.size() == 0);

    return getMostDeviatingValueOfConstraints(point, constraintSelection,
        [&activeConstraints](const std::shared_ptr<T>& constraint) { activeConstraints.push_back(constraint); });
}

template <typename T>
NumericConstraintValue getMaxNumericConstraintValue(const VectorDouble& point,
    const std::vector<std::shared_ptr<T>>& constraintSelection, std::vector<T*>& activeConstraints)
{
    assert(activeConstraints.size() == 0);
    assert(constraintSelection.size() > 0);

    auto value = constraintSelection[0]->calculateNumericValue(point);

    if(value.error > 0)
        activeConstraints.push_back(constraintSelection[0].get());

    for(int i = 1; i < constraintSelection.size(); i++)
    {
        auto tmpValue = constraintSelection[i]->calculateNumericValue(point);

        if(tmpValue.normalizedValue > value.normalizedValue)
        {
            value = tmpValue;
        }

        if(tmpValue.normalizedValue > 0)
            activeConstraints.push_back(constraintSelection[i].get());
    }

    return value;
}

NumericConstraintValue Problem::getMaxNumericConstraintValue(
    const VectorDouble& point, const LinearConstraints& constraintSelection)
{
    return getMaxValueOfConstraints(point, constraintSelection);
}

NumericConstraintValue Problem::getMaxNumericConstraintValue(
    const VectorDouble& point, const QuadraticConstraints& constraintSelection)
{
    return getMaxValueOfConstraints(point, constraintSelection);
}

NumericConstraintValue Problem::getMaxNumericConstraintValue(
    const VectorDouble& point, const NonlinearConstraints& constraintSelection)
{
    return getMaxValueOfConstraints(point, constraintSelection);
}

NumericConstraintValue Problem::getMaxNumericConstraintValue(
    const VectorDouble& point, const NumericConstraints& constraintSelection)
{
    return getMaxValueOfConstraints(point, constraintSelection);
}

NumericConstraintValue Problem::getMaxNumericConstraintValue(const VectorDouble& point,
    const std::vector<NumericConstraint*>& constraintSelection, std::vector<NumericConstraint*>& activeConstraints)
{
    assert(activeConstraints.size() == 0);

    return getMaxValueOfConstraints(point, constraintSelection, &activeConstraints);
}

template <typename T>
NumericConstraintValues Problem::getAllDeviatingConstraints(
    const VectorDouble& point, double tolerance, const std::vector<T>& constraintSelection)
{
    NumericConstraintValues constraintValues;
    for(auto& C : constraintSelection)
    {
        NumericConstraintValue constraintValue = C->calculateNumericValueWithoutConstraint(point);
        if(constraintValue.normalizedValue > tolerance)
        {
            constraintValue.constraint = C;
            constraintValues.push_back(constraintValue);
        }
    }

    return constraintValues;
}

NumericConstraintValues Problem::getFractionOfDeviatingNonlinearConstraints(
    const VectorDouble& point, double tolerance, double fraction)
{
    if(fraction > 1)
        fraction = 1;
    else if(fraction < 0)
        fraction = 0;

    int fractionNumbers = std::max(1, (int)ceil(fraction * this->nonlinearConstraints.size()));

    auto values = getAllDeviatingConstraints(point, tolerance, this->nonlinearConstraints);

    std::sort(values.begin(), values.end(), std::greater<NumericConstraintValue>());

    if((int)values.size() <= fractionNumbers) // Not enough elements to need truncating
    {
        return values;
    }

    values.resize(fractionNumbers);
    return values;
}

NumericConstraintValues Problem::getAllDeviatingNumericConstraints(const VectorDouble& point, double tolerance)
{
    return getAllDeviatingConstraints(point, tolerance, numericConstraints);
}

NumericConstraintValues Problem::getAllDeviatingLinearConstraints(const VectorDouble& point, double tolerance)
{
    return getAllDeviatingConstraints(point, tolerance, linearConstraints);
}

NumericConstraintValues Problem::getAllDeviatingQuadraticConstraints(const VectorDouble& point, double tolerance)
{
    return getAllDeviatingConstraints(point, tolerance, quadraticConstraints);
}

NumericConstraintValues Problem::getAllDeviatingNonlinearConstraints(const VectorDouble& point, double tolerance)
{
    return getAllDeviatingConstraints(point, tolerance, nonlinearConstraints);
}

// Whether no constraint deviates by more than the tolerance, as getAllDeviatingConstraints() returning no constraints
template <typename T>
static bool areConstraintsFulfilled(
    const VectorDouble& point, double tolerance, const std::vector<T>& constraintSelection)
{
    for(auto& C : constraintSelection)
    {
        if(C->calculateNumericValueWithoutConstraint(point).normalizedValue > tolerance)
            return (false);
    }

    return (true);
}

bool Problem::areLinearConstraintsFulfilled(const VectorDouble& point, double tolerance)
{
    return (areConstraintsFulfilled(point, tolerance, linearConstraints));
}

bool Problem::areQuadraticConstraintsFulfilled(const VectorDouble& point, double tolerance)
{
    return (areConstraintsFulfilled(point, tolerance, quadraticConstraints));
}

bool Problem::areNonlinearConstraintsFulfilled(const VectorDouble& point, double tolerance)
{
    return (areConstraintsFulfilled(point, tolerance, nonlinearConstraints));
}

bool Problem::areNumericConstraintsFulfilled(const VectorDouble& point, double tolerance)
{
    return (areConstraintsFulfilled(point, tolerance, numericConstraints));
}

bool Problem::areIntegralityConstraintsFulfilled(const VectorDouble& point, double tolerance)
{
    for(auto& V : integerVariables)
    {
        if(std::abs(point.at(V->getIndex()) - round(point.at(V->getIndex()))) > tolerance)
            return false;
    }

    for(auto& V : semiintegerVariables)
    {
        if(std::abs(point.at(V->getIndex()) - round(point.at(V->getIndex()))) > tolerance)
            return false;
    }

    return true;
}

bool Problem::areVariableBoundsFulfilled(const VectorDouble& point, double tolerance)
{
    for(int i = 0; i < properties.numberOfVariables; ++i)
    {
        if(point.at(i) - tolerance > allVariables.at(i)->upperBound)
        {
            return false;
        }
        if(point.at(i) + tolerance < allVariables.at(i)->lowerBound)
        {
            return false;
        }
    }

    return true;
}

bool Problem::areSpecialOrderedSetsFulfilled(const VectorDouble& point, double tolerance)
{
    for(auto& S : specialOrderedSets)
    {
        if(S->type == E_SOSType::One)
        {
            bool found = false;

            for(auto& V : S->variables)
            {
                if(std::abs(point.at(V->getIndex())) > tolerance)
                {
                    if(found)
                        return false;

                    found = true;
                }
            }
        }
        else if(S->type == E_SOSType::Two)
        {
            int numFound = 0;
            size_t firstIndex = 0;

            for(size_t i = 0; i < S->variables.size(); i++)
            {
                if(std::abs(point.at(S->variables[i]->getIndex())) > tolerance)
                {
                    if(numFound == 0)
                    {
                        firstIndex = i;
                        numFound = 1;
                    }
                    else if(numFound == 1 && firstIndex == i - 1)
                    {
                        numFound = 2;
                    }
                    else
                        return false;
                }
            }
        }
    }

    return true;
}

VectorInteger Problem::getSpecialOrderedSetChoices(const VectorDouble& point)
{
    VectorInteger choices;
    choices.reserve(specialOrderedSets.size());

    for(auto& S : specialOrderedSets)
    {
        // A set of type 2 with one variable has the same choice as one of type 1
        size_t numberOfChoices
            = (S->type == E_SOSType::Two && S->variables.size() > 1) ? S->variables.size() - 1 : S->variables.size();

        size_t choice = 0;
        double largestValue = -1.0;

        for(size_t i = 0; i < numberOfChoices; i++)
        {
            double value = std::abs(point.at(S->variables[i]->getIndex()));

            if(S->type == E_SOSType::Two && S->variables.size() > 1)
                value += std::abs(point.at(S->variables[i + 1]->getIndex()));

            if(value > largestValue)
            {
                largestValue = value;
                choice = i;
            }
        }

        choices.push_back(static_cast<int>(choice));
    }

    return (choices);
}

VectorInteger Problem::getSpecialOrderedSetZeroVariables(const VectorDouble& point)
{
    VectorInteger zeroVariables;
    auto choices = getSpecialOrderedSetChoices(point);

    for(size_t k = 0; k < specialOrderedSets.size(); k++)
    {
        auto& S = specialOrderedSets[k];
        size_t choice = static_cast<size_t>(choices[k]);

        for(size_t i = 0; i < S->variables.size(); i++)
        {
            if(i == choice || (S->type == E_SOSType::Two && i == choice + 1))
                continue;

            auto type = S->variables[i]->properties.type;

            if(type == E_VariableType::Binary || type == E_VariableType::Integer || type == E_VariableType::Semiinteger)
                continue;

            zeroVariables.push_back(S->variables[i]->getIndex());
        }
    }

    // A variable can be in more than one set
    std::sort(zeroVariables.begin(), zeroVariables.end());
    zeroVariables.erase(std::unique(zeroVariables.begin(), zeroVariables.end()), zeroVariables.end());

    return (zeroVariables);
}

bool Problem::hasNondiscreteSpecialOrderedSetVariables()
{
    for(auto& S : specialOrderedSets)
    {
        for(auto& V : S->variables)
        {
            auto type = V->properties.type;

            if(type != E_VariableType::Binary && type != E_VariableType::Integer && type != E_VariableType::Semiinteger)
                return (true);
        }
    }

    return (false);
}

void Problem::saveProblemToFile(std::string filename)
{
    std::stringstream stream;
    stream << this;

    if(!Utilities::writeStringToFile(filename, stream.str()))
    {
        env->output->outputError("Error when writing to file " + filename);
    }
}

int Problem::copyTightenedBoundsToOriginalProblem()
{
    if(!properties.isReformulated || !env->problem || env->problem.get() == this)
        return (0);

    if(env->presolvedProblem && env->presolvedProblem != env->problem && env->presolvedProblem.get() != this)
        copyTightenedBoundsTo(env->presolvedProblem, false);

    // The reformulated problem has the bounds of the presolved problem, so its bounds can follow from bounds that only
    // hold for some optimal solutions
    if(env->presolvedProblem && env->presolvedProblem->hasNonGlobalBounds())
        return (0);

    return (copyTightenedBoundsTo(env->problem, false));
}

int Problem::copyGlobalBoundsTo(ProblemPtr destination) const
{
    if(!globalBounds)
        return (copyTightenedBoundsTo(destination, true));

    ScopedBoundChangeCopy boundCopy(getBoundChangeLog(env), getNameInBoundChangeLog());

    int numberOfChangedVariables = 0;
    size_t numberOfVariables = std::min(destination->allVariables.size(), globalBounds->size());

    for(size_t k = 0; k < numberOfVariables; k++)
    {
        auto& variable = destination->allVariables[k];
        auto& saved = (*globalBounds)[k];

        variable->properties.hasLowerBoundBeenTightened
            = variable->properties.hasLowerBoundBeenTightened || saved.hasLowerBoundBeenTightened;
        variable->properties.hasUpperBoundBeenTightened
            = variable->properties.hasUpperBoundBeenTightened || saved.hasUpperBoundBeenTightened;

        double lowerBound = std::max(variable->lowerBound, saved.lowerBound);
        double upperBound = std::min(variable->upperBound, saved.upperBound);

        if(lowerBound == variable->lowerBound && upperBound == variable->upperBound)
            continue;

        // A bound taken from here is artificial only if it is so here
        if(lowerBound != variable->lowerBound)
            variable->properties.hasArtificialLowerBound = saved.hasArtificialLowerBound;

        if(upperBound != variable->upperBound)
            variable->properties.hasArtificialUpperBound = saved.hasArtificialUpperBound;

        destination->setVariableBounds(static_cast<int>(k), lowerBound, upperBound);
        numberOfChangedVariables++;
    }

    return (numberOfChangedVariables);
}

int Problem::copyTightenedBoundsTo(ProblemPtr destination, bool copyFlags) const
{
    ScopedBoundChangeCopy boundCopy(getBoundChangeLog(env), getNameInBoundChangeLog());

    int numberOfChangedVariables = 0;
    size_t numberOfVariables = std::min(destination->allVariables.size(), allVariables.size());

    for(size_t k = 0; k < numberOfVariables; k++)
    {
        auto& variable = destination->allVariables[k];

        if(copyFlags)
        {
            variable->properties.hasLowerBoundBeenTightened = variable->properties.hasLowerBoundBeenTightened
                || allVariables[k]->properties.hasLowerBoundBeenTightened;
            variable->properties.hasUpperBoundBeenTightened = variable->properties.hasUpperBoundBeenTightened
                || allVariables[k]->properties.hasUpperBoundBeenTightened;
        }

        double lowerBound = std::max(variable->lowerBound, allVariables[k]->lowerBound);
        double upperBound = std::min(variable->upperBound, allVariables[k]->upperBound);

        if(lowerBound == variable->lowerBound && upperBound == variable->upperBound)
            continue;

        // A bound taken from here is artificial only if it is so here, e.g., an artificial bound that presolve has
        // tightened from the constraints is a valid bound, at which the dual problem may have its solutions. The
        // variables of a reformulated problem have no such flags, so they are only copied with the other flags.
        if(copyFlags && lowerBound != variable->lowerBound)
            variable->properties.hasArtificialLowerBound = allVariables[k]->properties.hasArtificialLowerBound;

        if(copyFlags && upperBound != variable->upperBound)
            variable->properties.hasArtificialUpperBound = allVariables[k]->properties.hasArtificialUpperBound;

        destination->setVariableBounds(static_cast<int>(k), lowerBound, upperBound);
        numberOfChangedVariables++;
    }

    return (numberOfChangedVariables);
}

// These are only used by the bound tightening below, and are in an anonymous namespace so that they are not exported
// from the library, where e.g. the overloaded appendVariables could easily clash with another name
namespace
{
    // The variables whose bounds the bound of a term depends on
    void appendVariables(const LinearTermPtr& term, std::vector<Variable*>& variables)
    {
        variables.push_back(term->variable.get());
    }

    void appendVariables(const QuadraticTermPtr& term, std::vector<Variable*>& variables)
    {
        variables.push_back(term->firstVariable.get());

        if(term->secondVariable != term->firstVariable)
            variables.push_back(term->secondVariable.get());
    }

    void appendVariables(const MonomialTermPtr& term, std::vector<Variable*>& variables)
    {
        for(auto& V : term->variables)
            variables.push_back(V.get());
    }

    void appendVariables(const SignomialTermPtr& term, std::vector<Variable*>& variables)
    {
        for(auto& E : term->elements)
            variables.push_back(E->variable.get());
    }

    // For each term in a constraint, the sum of the bounds of the other terms of the same type plus the bound of the
    // terms of other types. Summing all the other terms for each term takes quadratic time in the number of terms, so
    // the bounds of the terms are kept in a segment tree, where the sum of the terms before and after a term is found
    // in logarithmic time. When a variable bound has been tightened, the bounds of the terms with the variable are
    // updated in the tree, so that the following terms use the tightened bound.
    //
    // The intervals are summed with +=, as when summing term by term, since the constructor used by + swaps the bounds
    // when one of them is NaN.
    template <typename TermsType> class OtherTermsBounds
    {
    public:
        // The bound of a term can be given by a function, e.g., for a term that is bounded together with a term of
        // another type
        OtherTermsBounds(const TermsType& terms, const Interval& otherTypesBound,
            std::function<Interval(size_t)> termBound = nullptr)
            : terms(terms), otherTypesBound(otherTypesBound), termBound(std::move(termBound))
        {
            while(numberOfLeaves < terms.size())
                numberOfLeaves *= 2;

            nodes.assign(2 * numberOfLeaves, Interval(0.0));

            for(size_t i = 0; i < terms.size(); i++)
                setLeaf(i);

            for(size_t node = numberOfLeaves - 1; node > 0; node--)
                updateNode(node);
        }

        Interval getWithoutTerm(size_t termIndex) const
        {
            // Summing the other terms fails if the bound of one of them could not be calculated
            for(const auto& [index, exception] : failedTerms)
            {
                if(index != termIndex)
                    std::rethrow_exception(exception);
            }

            Interval sum = otherTypesBound;
            sum += getSum(0, termIndex);
            sum += getSum(termIndex + 1, terms.size());

            return (sum);
        }

        // Saves the bounds of the variables in a term before they are tightened with the term
        void saveVariableBounds(size_t termIndex)
        {
            savedVariables.clear();
            appendVariables(terms[termIndex], savedVariables);

            savedBounds.clear();

            for(auto& V : savedVariables)
                savedBounds.emplace_back(V->lowerBound, V->upperBound);
        }

        // Updates the bounds of the terms with a variable whose bounds have changed since saveVariableBounds was called
        void updateTightenedVariables()
        {
            for(size_t i = 0; i < savedVariables.size(); i++)
            {
                auto variable = savedVariables[i];

                if(variable->lowerBound == savedBounds[i].first && variable->upperBound == savedBounds[i].second)
                    continue;

                if(termsWithVariable.empty())
                    createTermsWithVariable();

                for(auto termIndex : termsWithVariable[variable])
                {
                    setLeaf(termIndex);

                    for(size_t node = (numberOfLeaves + termIndex) / 2; node > 0; node /= 2)
                        updateNode(node);
                }
            }
        }

    private:
        const TermsType& terms;
        Interval otherTypesBound;
        std::function<Interval(size_t)> termBound;

        size_t numberOfLeaves = 1;
        std::vector<Interval> nodes; // Node k is the sum of nodes 2k and 2k+1, and the leaves are the term bounds
        std::map<size_t, std::exception_ptr> failedTerms;

        std::unordered_map<Variable*, std::vector<size_t>> termsWithVariable;
        std::vector<Variable*> savedVariables;
        std::vector<std::pair<double, double>> savedBounds;

        void setLeaf(size_t termIndex)
        {
            auto& leaf = nodes[numberOfLeaves + termIndex];

            try
            {
                leaf = termBound ? termBound(termIndex) : terms[termIndex]->getBounds();
                failedTerms.erase(termIndex);
            }
            catch(IntervalError&)
            {
                leaf = Interval(0.0);
                failedTerms[termIndex] = std::current_exception();
            }
        }

        void updateNode(size_t node)
        {
            nodes[node] = nodes[2 * node];
            nodes[node] += nodes[2 * node + 1];
        }

        // The sum of the bounds of the terms from the first index up to, but not including, the last one
        Interval getSum(size_t first, size_t last) const
        {
            Interval sumFromLeft(0.0);
            Interval sumFromRight(0.0);

            for(first += numberOfLeaves, last += numberOfLeaves; first < last; first /= 2, last /= 2)
            {
                if(first % 2 == 1)
                    sumFromLeft += nodes[first++];

                if(last % 2 == 1)
                    sumFromRight += nodes[--last];
            }

            sumFromLeft += sumFromRight;
            return (sumFromLeft);
        }

        void createTermsWithVariable()
        {
            std::vector<Variable*> variables;

            for(size_t i = 0; i < terms.size(); i++)
            {
                variables.clear();
                appendVariables(terms[i], variables);

                for(auto& V : variables)
                {
                    auto& termIndexes = termsWithVariable[V];

                    // A variable is in a monomial or signomial term at most once, but may be listed several times
                    if(termIndexes.empty() || termIndexes.back() != i)
                        termIndexes.push_back(i);
                }
            }
        }
    };

    // A univariate quadratic a * x^2 + b * x in a constraint, from a square term and a linear term of the same
    // variable. Bounding the two terms separately overestimates their sum, e.g., x^2 - 2x for x in [0, 2] is in
    // [-1, 0], while the sum of the bounds of the terms is [-4, 4].
    struct QuadraticGroup
    {
        VariablePtr variable;
        double squareCoefficient;
        double linearCoefficient;
        size_t linearIndex;
        size_t quadraticIndex;
    };

    // The groups of the variables with exactly one square term and one linear term in the constraint
    std::vector<QuadraticGroup> findQuadraticGroups(
        const LinearTerms& linearTerms, const QuadraticTerms& quadraticTerms)
    {
        std::vector<QuadraticGroup> groups;

        // The index of the term of a variable, or the number of terms when the variable has several
        std::map<VariablePtr, size_t> squareIndexes;

        for(size_t j = 0; j < quadraticTerms.size(); j++)
        {
            auto& T = quadraticTerms[j];

            if(T->firstVariable != T->secondVariable || Utilities::isAlmostZero(T->coefficient))
                continue;

            if(auto [position, isInserted] = squareIndexes.emplace(T->firstVariable, j); !isInserted)
                position->second = quadraticTerms.size();
        }

        if(squareIndexes.empty())
            return (groups);

        std::map<VariablePtr, size_t> linearIndexes;

        for(size_t i = 0; i < linearTerms.size(); i++)
        {
            auto& T = linearTerms[i];

            if(Utilities::isAlmostZero(T->coefficient) || squareIndexes.count(T->variable) == 0)
                continue;

            if(auto [position, isInserted] = linearIndexes.emplace(T->variable, i); !isInserted)
                position->second = linearTerms.size();
        }

        for(auto& [variable, i] : linearIndexes)
        {
            size_t j = squareIndexes[variable];

            if(i < linearTerms.size() && j < quadraticTerms.size())
                groups.push_back({ variable, quadraticTerms[j]->coefficient, linearTerms[i]->coefficient, i, j });
        }

        return (groups);
    }

    // The bound of a * x^2 + b * x over the bound of x, from its values at the ends and at the stationary point
    // -b / (2a), intersected with the sum of the bounds of the two terms, which is also valid. The bounds are not
    // rounded outwards, so the values are widened by a margin for their rounding errors. A value that is not finite,
    // e.g., at a very large end, gives the sum of the bounds of the terms.
    Interval getQuadraticGroupBound(double a, double b, const Interval& variableBound, const Interval& termsBound)
    {
        double lowerEnd = variableBound.l();
        double upperEnd = variableBound.u();

        if(std::isnan(lowerEnd) || std::isnan(upperEnd))
            return (termsBound);

        double minimum = std::numeric_limits<double>::infinity();
        double maximum = -std::numeric_limits<double>::infinity();
        bool isFinite = true;

        auto addValue = [&](double x)
        {
            double square = a * x * x;
            double value = square + b * x;

            if(!std::isfinite(value))
            {
                isFinite = false;
                return;
            }

            double margin = 1e-12 * (std::abs(square) + std::abs(b * x));
            minimum = std::min(minimum, value - margin);
            maximum = std::max(maximum, value + margin);
        };

        bool isUnbounded = false;

        if(lowerEnd > SHOT_DBL_MIN)
            addValue(lowerEnd);
        else
            isUnbounded = true;

        if(upperEnd < SHOT_DBL_MAX)
            addValue(upperEnd);
        else
            isUnbounded = true;

        double stationaryPoint = -b / (2.0 * a);

        if(stationaryPoint > lowerEnd && stationaryPoint < upperEnd)
            addValue(stationaryPoint);

        if(!isFinite || minimum > maximum)
            return (termsBound);

        // The square term dominates at an infinite end
        if(isUnbounded && a > 0.0)
            maximum = std::numeric_limits<double>::infinity();
        else if(isUnbounded)
            minimum = -std::numeric_limits<double>::infinity();

        // A bound of the terms that is not a number is not used
        double lower = std::isnan(termsBound.l()) ? minimum : std::max(minimum, termsBound.l());
        double upper = std::isnan(termsBound.u()) ? maximum : std::min(maximum, termsBound.u());

        if(lower > upper)
            return (termsBound);

        return (Interval(lower, upper));
    }

    // The bound of x from a * x^2 + b * x in the bound, which is a * (x + c)^2 - a * c^2 with c = b / (2a). So
    // (x + c)^2 is in an interval [s, t], and x in [-c - sqrt(t), -c - sqrt(s)] or [-c + sqrt(s), -c + sqrt(t)]. The
    // hull of the intervals that intersect the bound of x is returned, with a margin for rounding errors. When neither
    // does, or t is negative beyond a tolerance, isInfeasible is set and the bound of x is returned. A side of the
    // bound at or beyond maximumBound is regarded as infinite, since, e.g., its square root would give a finite-looking
    // but meaningless bound.
    Interval getQuadraticGroupVariableBound(double a, double b, const Interval& bound, const Interval& variableBound,
        double maximumBound, bool& isInfeasible)
    {
        isInfeasible = false;

        double infinity = std::numeric_limits<double>::infinity();
        double lowerBound = (bound.l() <= -maximumBound) ? -infinity : bound.l();
        double upperBound = (bound.u() >= maximumBound) ? infinity : bound.u();

        double c = b / (2.0 * a);
        double shift = a * c * c;

        if(std::isnan(lowerBound) || std::isnan(upperBound) || !std::isfinite(c) || !std::isfinite(shift))
            return (variableBound);

        // (x + c)^2 = c^2 + d for a value d of the bound divided by a
        double valueLower = lowerBound / a;
        double valueUpper = upperBound / a;

        if(a < 0.0)
            std::swap(valueLower, valueUpper);

        double squareLower = c * c + valueLower;
        double squareUpper = c * c + valueUpper;

        if(std::isnan(squareLower) || std::isnan(squareUpper))
            return (variableBound);

        if(squareUpper < 0.0)
        {
            // The side of the bound beyond the extreme value -a * c^2 of the group, by a tolerance relative to the
            // values as in Variable::tightenBounds(), and converted to the square by dividing with a
            double side = (a > 0.0) ? upperBound : lowerBound;
            double tolerance = 1e-6 * std::max({ 1.0, std::abs(side), std::abs(shift) }) / std::abs(a);

            if(squareUpper < -tolerance)
            {
                isInfeasible = true;
                return (variableBound);
            }

            squareUpper = 0.0;
            valueUpper = -c * c;
        }

        // The roots of x^2 + 2c * x - d = 0, i.e., -c - sqrt(c^2 + d) and -c + sqrt(c^2 + d), in increasing order. One
        // of them is the difference of two values close to c when d is small compared to c^2, e.g., when the square
        // coefficient is small compared to the linear one, so it is computed from the product -d of the roots instead.
        auto getRoots = [&](double value, double square)
        {
            if(square <= 0.0)
                return (std::make_pair(-c, -c));

            if(!std::isfinite(square))
                return (std::make_pair(-infinity, infinity));

            double largerRoot = -(c + std::copysign(std::sqrt(square), c));
            double smallerRoot = -value / largerRoot;

            return (std::make_pair(std::min(largerRoot, smallerRoot), std::max(largerRoot, smallerRoot)));
        };

        auto [innerLeft, innerRight] = getRoots(valueLower, squareLower);
        auto [outerLeft, outerRight] = getRoots(valueUpper, squareUpper);
        auto margin = [](double value) { return (1e-9 * (1.0 + std::abs(value))); };

        auto leftPiece = std::make_pair(outerLeft - margin(outerLeft), innerLeft + margin(innerLeft));
        auto rightPiece = std::make_pair(innerRight - margin(innerRight), outerRight + margin(outerRight));

        // As in Variable::tightenBounds(), an interval is only regarded as outside the bound of x beyond a tolerance
        auto tolerance = [](double value) { return (1e-6 * std::max(1.0, std::abs(value))); };

        double lower = infinity;
        double upper = -infinity;

        for(auto& [pieceLower, pieceUpper] : { leftPiece, rightPiece })
        {
            if(pieceLower > variableBound.u() + tolerance(variableBound.u())
                || pieceUpper < variableBound.l() - tolerance(variableBound.l()))
                continue;

            lower = std::min(lower, pieceLower);
            upper = std::max(upper, pieceUpper);
        }

        if(lower > upper)
        {
            isInfeasible = true;
            return (variableBound);
        }

        return (Interval(lower, upper));
    }
} // namespace

namespace
{
    // E.g., "x^2+2*x <= -1 has no solution in the domain [0, 1] of x"
    std::string describeQuadraticGroupContradiction(double squareCoefficient, double linearCoefficient,
        const std::string& name, const Interval& groupBound, const Interval& domain)
    {
        auto formatValue = [](double value) { return (Utilities::toStringFormat(value, "{:g}", true, "inf")); };

        auto formatTerm = [&name](double coefficient, const std::string& power, bool isFirst)
        {
            std::string sign = (coefficient < 0.0) ? "-" : (isFirst ? "" : "+");
            double magnitude = std::abs(coefficient);
            std::string factor = (magnitude == 1.0) ? "" : fmt::format("{:g}*", magnitude);
            return (sign + factor + name + power);
        };

        std::string expression = formatTerm(squareCoefficient, "^2", true) + formatTerm(linearCoefficient, "", false);

        std::string bound = (groupBound.u() > 1e20) ? ">= " + formatValue(groupBound.l())
            : (groupBound.l() < -1e20)
            ? "<= " + formatValue(groupBound.u())
            : fmt::format("in [{}, {}]", formatValue(groupBound.l()), formatValue(groupBound.u()));

        return (fmt::format("{} {} has no solution in the domain [{}, {}] of {}", expression, bound,
            formatValue(domain.l()), formatValue(domain.u()), name));
    }
} // namespace

bool Problem::doFBBTOnConstraint(NumericConstraintPtr constraint, Timer& stopwatch, double timeEnd)
{
    bool boundsUpdated = false;
    ScopedBoundChangeCause boundCause(getBoundChangeLog(env), constraint->name);
    int contradictionsBefore = numberOfBoundContradictions;

    try
    {
        double maxUpperBound = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");

        // A square term and a linear term of the same variable are bounded together, both when they are among the
        // other terms and when they tighten the variable. The group is the leaf of its linear term among the linear
        // terms, and of its square term among the quadratic terms, and is left out of the sum of the other type.
        std::vector<QuadraticGroup> quadraticGroups;
        std::vector<int> linearTermGroups;
        std::vector<int> quadraticTermGroups;

        if(constraint->properties.hasLinearTerms && constraint->properties.hasQuadraticTerms
            && env->settings->getSetting<bool>("Presolve.FeasibilityBased.UseQuadraticGroups"))
        {
            auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(constraint);
            quadraticGroups
                = findQuadraticGroups(quadraticConstraint->linearTerms, quadraticConstraint->quadraticTerms);

            if(!quadraticGroups.empty())
            {
                linearTermGroups.assign(quadraticConstraint->linearTerms.size(), -1);
                quadraticTermGroups.assign(quadraticConstraint->quadraticTerms.size(), -1);

                for(size_t g = 0; g < quadraticGroups.size(); g++)
                {
                    linearTermGroups[quadraticGroups[g].linearIndex] = static_cast<int>(g);
                    quadraticTermGroups[quadraticGroups[g].quadraticIndex] = static_cast<int>(g);
                }
            }
        }

        auto getGroupBound = [&](const QuadraticGroup& G)
        {
            auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(constraint);
            Interval termsBound = quadraticConstraint->linearTerms[G.linearIndex]->getBounds();
            termsBound += quadraticConstraint->quadraticTerms[G.quadraticIndex]->getBounds();

            return (
                getQuadraticGroupBound(G.squareCoefficient, G.linearCoefficient, G.variable->getBound(), termsBound));
        };

        // The bound of the linear terms that are not in a group
        auto getLinearTermsBound = [&]()
        {
            auto& terms = std::dynamic_pointer_cast<LinearConstraint>(constraint)->linearTerms;

            if(quadraticGroups.empty())
                return (terms.getBounds());

            Interval bound(0.0);

            for(size_t i = 0; i < terms.size(); i++)
            {
                if(linearTermGroups[i] < 0)
                    bound += terms[i]->getBounds();
            }

            return (bound);
        };

        // The bound of the quadratic terms that are not in a group
        auto getQuadraticTermsBound = [&]()
        {
            auto& terms = std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->quadraticTerms;

            if(quadraticGroups.empty())
                return (terms.getBounds());

            Interval bound(0.0);

            for(size_t j = 0; j < terms.size(); j++)
            {
                if(quadraticTermGroups[j] < 0)
                    bound += terms[j]->getBounds();
            }

            return (bound);
        };

        // The bound of the linear and quadratic terms, with the groups bounded together
        auto getLinearAndQuadraticTermsBound = [&]()
        {
            Interval bound(0.0);

            if(constraint->properties.hasLinearTerms)
                bound += getLinearTermsBound();

            if(constraint->properties.hasQuadraticTerms)
                bound += getQuadraticTermsBound();

            for(auto& G : quadraticGroups)
                bound += getGroupBound(G);

            return (bound);
        };

        // Tightens the variable of a group with the bound of the group
        auto tightenWithGroup = [&](const QuadraticGroup& G, const Interval& groupBound)
        {
            bool isInfeasible = false;
            Interval variableBound = getQuadraticGroupVariableBound(G.squareCoefficient, G.linearCoefficient,
                groupBound, G.variable->getBound(), maxUpperBound, isInfeasible);

            if(isInfeasible)
            {
                BoundContradiction contradiction;
                contradiction.constraint = constraint->name;
                contradiction.variable = G.variable->name;
                contradiction.domainLowerBound = G.variable->lowerBound;
                contradiction.domainUpperBound = G.variable->upperBound;
                contradiction.reason = describeQuadraticGroupContradiction(
                    G.squareCoefficient, G.linearCoefficient, G.variable->name, groupBound, G.variable->getBound());
                addBoundContradiction(contradiction);

                env->output->outputDebug(fmt::format("  Bound [{},{}] of {}*{}^2{:+}*{} in constraint {} cannot be "
                                                     "reached in the domain of {} and is not applied.",
                    groupBound.l(), groupBound.u(), G.squareCoefficient, G.variable->name, G.linearCoefficient,
                    G.variable->name, constraint->name, G.variable->name));

                return;
            }

            if(G.variable->tightenBounds(variableBound))
            {
                boundsUpdated = true;
                env->output->outputDebug(fmt::format(
                    "  bound tightened using a quadratic and a linear term in constraint {}.", constraint->name));
            }
        };

        if(constraint->properties.hasLinearTerms)
        {
            Interval otherTermsBound(constraint->constant);

            if(constraint->properties.hasQuadraticTerms)
                otherTermsBound += getQuadraticTermsBound();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto& terms = std::dynamic_pointer_cast<LinearConstraint>(constraint)->linearTerms;

            std::function<Interval(size_t)> getTermBound = nullptr;

            if(!quadraticGroups.empty())
            {
                getTermBound = [&](size_t i)
                {
                    return (linearTermGroups[i] < 0 ? terms[i]->getBounds()
                                                    : getGroupBound(quadraticGroups[linearTermGroups[i]]));
                };
            }

            OtherTermsBounds otherTermsBounds(terms, otherTermsBound, getTermBound);

            for(size_t i = 0; i < terms.size(); i++)
            {
                auto& T = terms[i];

                if(stopwatch.elapsed() > timeEnd)
                    break;

                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBounds.getWithoutTerm(i);
                otherTermsBounds.saveVariableBounds(i);

                Interval termBound = Interval(constraint->valueLHS, constraint->valueRHS) - newBound;

                if(!quadraticGroups.empty() && linearTermGroups[i] >= 0)
                {
                    tightenWithGroup(quadraticGroups[linearTermGroups[i]], termBound);
                    otherTermsBounds.updateTightenedVariables();
                    continue;
                }

                termBound = termBound / T->coefficient;

                if(T->variable->tightenBounds(termBound))
                {
                    boundsUpdated = true;
                    env->output->outputDebug(
                        fmt::format("  bound tightened using linear term in constraint {}.", constraint->name));
                }

                otherTermsBounds.updateTightenedVariables();
            }
        }

        if(constraint->properties.hasQuadraticTerms && stopwatch.elapsed() < timeEnd)
        {
            Interval otherTermsBound(constraint->constant);

            if(constraint->properties.hasLinearTerms)
                otherTermsBound += getLinearTermsBound();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto& terms = std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->quadraticTerms;

            std::function<Interval(size_t)> getTermBound = nullptr;

            if(!quadraticGroups.empty())
            {
                getTermBound = [&](size_t j)
                {
                    return (quadraticTermGroups[j] < 0 ? terms[j]->getBounds()
                                                       : getGroupBound(quadraticGroups[quadraticTermGroups[j]]));
                };
            }

            OtherTermsBounds otherTermsBounds(terms, otherTermsBound, getTermBound);

            for(size_t i = 0; i < terms.size(); i++)
            {
                auto& T = terms[i];

                if(stopwatch.elapsed() > timeEnd)
                    break;

                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBounds.getWithoutTerm(i);
                otherTermsBounds.saveVariableBounds(i);

                Interval termBound = Interval(constraint->valueLHS, constraint->valueRHS) - newBound;

                if(!quadraticGroups.empty() && quadraticTermGroups[i] >= 0)
                {
                    tightenWithGroup(quadraticGroups[quadraticTermGroups[i]], termBound);
                    otherTermsBounds.updateTightenedVariables();
                    continue;
                }

                termBound = termBound / T->coefficient;

                if(T->firstVariable == T->secondVariable)
                {
                    // A term bound of unbounded magnitude comes from other unbounded terms, and its square root would
                    // give a finite-looking but meaningless bound
                    if(termBound.u() >= maxUpperBound)
                        continue;

                    ExpressionSquare square(std::make_shared<ExpressionVariable>(T->firstVariable));
                    if(square.tightenBounds(termBound))
                    {
                        boundsUpdated = true;
                        env->output->outputDebug(
                            fmt::format("  bound tightened using quadratic term in constraint {}.", constraint->name));
                    }
                }
                else
                {
                    Interval firstVariableBound = T->firstVariable->getBound();
                    Interval secondVariableBound = T->secondVariable->getBound();

                    if((firstVariableBound.l() > 0 || firstVariableBound.u() < 0)
                        && T->secondVariable->tightenBounds(termBound / firstVariableBound))
                    {
                        boundsUpdated = true;
                        env->output->outputDebug(
                            fmt::format("  bound tightened using quadratic term in constraint {}.", constraint->name));
                    }

                    if((secondVariableBound.l() > 0 || secondVariableBound.u() < 0)
                        && T->firstVariable->tightenBounds(termBound / secondVariableBound))
                    {
                        boundsUpdated = true;
                        env->output->outputDebug(
                            fmt::format("  bound tightened using quadratic term in constraint {}.", constraint->name));
                    }
                }

                otherTermsBounds.updateTightenedVariables();
            }
        }

        if(constraint->properties.hasMonomialTerms && stopwatch.elapsed() < timeEnd)
        {
            Interval otherTermsBound(constraint->constant);

            otherTermsBound += getLinearAndQuadraticTermsBound();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto& terms = std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms;
            OtherTermsBounds otherTermsBounds(terms, otherTermsBound);

            for(size_t i = 0; i < terms.size(); i++)
            {
                auto& T = terms[i];

                if(stopwatch.elapsed() > timeEnd)
                    break;

                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBounds.getWithoutTerm(i);
                otherTermsBounds.saveVariableBounds(i);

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

                    // To avoid division by zero
                    if(othersBound.l() <= 0 && othersBound.u() >= 0)
                        continue;

                    auto childBound = termBound / othersBound;

                    if(V1->tightenBounds(childBound))
                    {
                        boundsUpdated = true;
                        env->output->outputDebug(
                            fmt::format("  bound tightened using monomial term in constraint {}.", constraint->name));
                    }
                }

                otherTermsBounds.updateTightenedVariables();
            }
        }

        if(constraint->properties.hasSignomialTerms && stopwatch.elapsed() < timeEnd)
        {
            Interval otherTermsBound(constraint->constant);

            otherTermsBound += getLinearAndQuadraticTermsBound();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasNonlinearExpression)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->nonlinearExpression->getBounds();

            auto& terms = std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms;
            OtherTermsBounds otherTermsBounds(terms, otherTermsBound);

            for(size_t i = 0; i < terms.size(); i++)
            {
                auto& T = terms[i];

                if(stopwatch.elapsed() > timeEnd)
                    break;

                if(Utilities::isAlmostZero(T->coefficient))
                    continue;

                Interval newBound = otherTermsBounds.getWithoutTerm(i);
                otherTermsBounds.saveVariableBounds(i);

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

                    // To avoid division by zero
                    if(othersBound.l() <= 0 && othersBound.u() >= 0)
                        continue;

                    auto childBound = termBound / othersBound;

                    if(E1->tightenBounds(childBound))
                    {
                        boundsUpdated = true;
                        env->output->outputDebug(
                            fmt::format("  bound tightened using signomial term in constraint {}.", constraint->name));
                    }
                }

                otherTermsBounds.updateTightenedVariables();
            }
        }

        if(constraint->properties.hasNonlinearExpression && stopwatch.elapsed() < timeEnd)
        {
            Interval otherTermsBound(constraint->constant);

            otherTermsBound += getLinearAndQuadraticTermsBound();

            if(constraint->properties.hasMonomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->monomialTerms.getBounds();

            if(constraint->properties.hasSignomialTerms)
                otherTermsBound
                    += std::dynamic_pointer_cast<NonlinearConstraint>(constraint)->signomialTerms.getBounds();

            Interval candidate = Interval(constraint->valueLHS, constraint->valueRHS) - otherTermsBound;

            if(std::dynamic_pointer_cast<NonlinearConstraint>(constraint)
                    ->nonlinearExpression->tightenBounds(candidate))
            {
                env->output->outputDebug(
                    fmt::format("  bound tightened using nonlinear expression in constraint {}.", constraint->name));
                boundsUpdated = true;
            }
        }
    }
    catch(IntervalError& e)
    {
        env->output->outputDebug(
            fmt::format("  error when tightening bound in constraint {}: {}", constraint->name, e.what()));
    }

    // A variable does not know the constraint its bound is from
    setBoundContradictionContext(contradictionsBefore, constraint->name);

    return (boundsUpdated);
}

// Prints a function line and, in debug mode, its convexity reason below it, starting in the column of the function,
// which starts after the first nonblank character at or after functionStart
static void printWithConvexityReason(
    std::ostream& stream, const std::string& line, size_t functionStart, const std::string& convexityReason)
{
    stream << line << '\n';

    if(convexityReason.empty())
        return;

    auto indentation = line.substr(0, std::min(line.find_first_not_of(" \t", functionStart), line.size()));

    // Tabs are kept so that the indentation is the same for every tab width
    std::replace_if(indentation.begin(), indentation.end(), [](char c) { return (c != '\t'); }, ' ');

    stream << indentation << "convexity: " << convexityReason << '\n';
}

std::ostream& operator<<(std::ostream& stream, const Problem& problem)
{
    // A problem can be printed before an objective function has been set, e.g. while it is being built through the
    // Python interface, where dereferencing it here is a crash in the interpreter
    if(!problem.objectiveFunction)
    {
        stream << "no objective function\n\n";
    }
    else
    {
        if(problem.objectiveFunction->properties.isMinimize)
            stream << "minimize:\n";
        else
            stream << "maximize:\n";

        std::stringstream objectiveLine;
        objectiveLine << problem.objectiveFunction;

        // The function starts after the tab that ends the classification
        auto objective = objectiveLine.str();
        printWithConvexityReason(
            stream, objective, objective.find('\t'), problem.objectiveFunction->properties.convexityReason);

        stream << '\n';
    }

    if(problem.numericConstraints.size() > 0)
        stream << "subject to:\n";

    for(auto& C : problem.numericConstraints)
    {
        std::stringstream constraintLine;
        constraintLine << C;

        // The function starts after the name of the constraint and its colon
        auto constraint = constraintLine.str();
        auto nameStart = constraint.find(C->name + ':');

        printWithConvexityReason(stream, constraint,
            nameStart == std::string::npos ? constraint.size() : nameStart + C->name.size() + 1,
            C->properties.convexityReason);
    }

    if(problem.properties.numberOfSpecialOrderedSets > 0)
    {
        stream << "\nspecial ordered sets:\n";

        for(auto& S : problem.specialOrderedSets)
        {
            bool hasWeights = (S->weights.size() > 0);

            stream << (S->type == E_SOSType::One ? "SOS1: " : "SOS2: ");

            for(size_t i = 0; i < S->variables.size(); i++)
            {
                stream << S->variables[i]->name;

                if(hasWeights)
                    stream << ":" << S->weights[i] << " ";
                else
                    stream << " ";
            }

            stream << '\n';
        }
    }

    stream << "\nvariables:\n";

    for(auto& V : problem.allVariables)
    {
        if(!V->properties.isAuxiliary)
            stream << V << '\n';
        else
            stream << std::static_pointer_cast<AuxiliaryVariable>(V) << '\n';
    }

    switch(problem.properties.convexity)
    {
    case E_ProblemConvexity::Nonconvex:
        stream << "\nProblem does not seem to be convex.\n";
        break;

    case E_ProblemConvexity::Convex:
        stream << "\nProblem is convex.\n";
        break;
    default:
        break;
    }

    return stream;
}

bool Problem::verifyOwnership()
{
    if(std::any_of(allVariables.begin(), allVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(realVariables.begin(), realVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(binaryVariables.begin(), binaryVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(integerVariables.begin(), integerVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(semicontinuousVariables.begin(), semicontinuousVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(semiintegerVariables.begin(), semiintegerVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(nonlinearVariables.begin(), nonlinearVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(nonlinearExpressionVariables.begin(), nonlinearExpressionVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(auxiliaryVariables.begin(), auxiliaryVariables.end(),
           [this](VariablePtr const& V) { return (V->ownerProblem.lock().get() != this); }))
        return (false);

    if(auxiliaryObjectiveVariable && auxiliaryObjectiveVariable->ownerProblem.lock().get() != this)
        return (false);

    if(objectiveFunction->ownerProblem.lock().get() != this)
        return (false);

    if(auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objectiveFunction))
    {
        if(std::any_of(objective->monomialTerms.begin(), objective->monomialTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(objective->signomialTerms.begin(), objective->signomialTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(objective->variablesInMonomialTerms.begin(), objective->variablesInMonomialTerms.end(),
               [this](auto const& V) { return (V->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(objective->variablesInSignomialTerms.begin(), objective->variablesInSignomialTerms.end(),
               [this](auto const& V) { return (V->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(objective->variablesInNonlinearExpression.begin(),
               objective->variablesInNonlinearExpression.end(),
               [this](auto const& V) { return (V->ownerProblem.lock().get() != this); }))
            return (false);
    }

    if(auto objective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objectiveFunction))
    {
        if(std::any_of(objective->linearTerms.begin(), objective->linearTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(objective->quadraticTerms.begin(), objective->quadraticTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);
    }

    auto objective = std::dynamic_pointer_cast<LinearObjectiveFunction>(objectiveFunction);

    if(std::any_of(objective->linearTerms.begin(), objective->linearTerms.end(),
           [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(numericConstraints.begin(), numericConstraints.end(),
           [this](ConstraintPtr const& C) { return (C->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(linearConstraints.begin(), linearConstraints.end(),
           [this](ConstraintPtr const& C) { return (C->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(quadraticConstraints.begin(), quadraticConstraints.end(),
           [this](ConstraintPtr const& C) { return (C->ownerProblem.lock().get() != this); }))
        return (false);

    if(std::any_of(nonlinearConstraints.begin(), nonlinearConstraints.end(),
           [this](ConstraintPtr const& C) { return (C->ownerProblem.lock().get() != this); }))
        return (false);

    for(auto& C : linearConstraints)
    {
        if(std::any_of(C->linearTerms.begin(), C->linearTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);
    }

    for(auto& C : quadraticConstraints)
    {
        if(std::any_of(C->linearTerms.begin(), C->linearTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(C->quadraticTerms.begin(), C->quadraticTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);
    }

    for(auto& C : nonlinearConstraints)
    {
        if(std::any_of(C->linearTerms.begin(), C->linearTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(C->quadraticTerms.begin(), C->quadraticTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(C->monomialTerms.begin(), C->monomialTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(C->signomialTerms.begin(), C->signomialTerms.end(),
               [this](auto const& T) { return (T->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(C->variablesInMonomialTerms.begin(), C->variablesInMonomialTerms.end(),
               [this](auto const& V) { return (V->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(C->variablesInSignomialTerms.begin(), C->variablesInSignomialTerms.end(),
               [this](auto const& V) { return (V->ownerProblem.lock().get() != this); }))
            return (false);

        if(std::any_of(C->variablesInNonlinearExpression.begin(), C->variablesInNonlinearExpression.end(),
               [this](auto const& V) { return (V->ownerProblem.lock().get() != this); }))
            return (false);
    }

    return (true);
}

ProblemPtr Problem::createCopy(
    EnvironmentPtr destinationEnv, bool integerRelaxed, bool convexityRelaxed, bool copyAuxiliary)
{
    return (createCopy(destinationEnv, integerRelaxed, convexityRelaxed, copyAuxiliary, false));
}

ProblemPtr Problem::createPresolveCopy() { return (createCopy(env, false, false, true, true)); }

ProblemPtr Problem::createCopy(
    EnvironmentPtr destinationEnv, bool integerRelaxed, bool convexityRelaxed, bool copyAuxiliary, bool isExact)
{
    auto destinationProblem = std::make_shared<Problem>(destinationEnv);

    if(isExact)
    {
        destinationProblem->name = this->name;
        destinationProblem->properties.name = this->properties.name;
        destinationProblem->properties.description = this->properties.description;
        destinationProblem->properties.isReformulated = this->properties.isReformulated;
    }

    double minLBCont = destinationEnv->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double maxUBCont = destinationEnv->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");
    double minLBInt = destinationEnv->settings->getSetting<double>("Model.Variables.Integer.MinimumLowerBound");
    double maxUBInt = destinationEnv->settings->getSetting<double>("Model.Variables.Integer.MaximumUpperBound");

    // Copying variables
    for(auto& V : this->allVariables)
    {
        auto variableType = integerRelaxed ? E_VariableType::Real : V->properties.type;

        VariablePtr variable;

        // The auxiliary objective variable is copied as an auxiliary variable even when the auxiliary ones are
        // not kept, since the destination problem needs it to evaluate its objective
        if(V->properties.isAuxiliary && (copyAuxiliary || V == this->auxiliaryObjectiveVariable))
        {
            auto auxiliaryVariable = std::make_shared<AuxiliaryVariable>(
                V->name, variableType, V->lowerBound, V->upperBound, V->semiBound);

            // Set before adding, since the type is what decides which list the variable is added to
            auxiliaryVariable->properties.auxiliaryType = V->properties.auxiliaryType;

            destinationProblem->add(auxiliaryVariable);
            variable = auxiliaryVariable;
        }
        else
        {
            variable = std::make_shared<Variable>(V->name, variableType, V->lowerBound, V->upperBound, V->semiBound);

            destinationProblem->add(variable);
        }

        variable->properties.type = integerRelaxed ? E_VariableType::Real : V->properties.type;

        if(isExact)
        {
            variable->properties.hasArtificialLowerBound = V->properties.hasArtificialLowerBound;
            variable->properties.hasArtificialUpperBound = V->properties.hasArtificialUpperBound;
            variable->properties.hasLowerBoundBeenTightened = V->properties.hasLowerBoundBeenTightened;
            variable->properties.hasUpperBoundBeenTightened = V->properties.hasUpperBoundBeenTightened;
            variable->properties.isPresolveProtected = V->properties.isPresolveProtected;
            continue;
        }

        if(V->properties.type == E_VariableType::Real)
        {
            variable->lowerBound = std::max(V->lowerBound, minLBCont);
            variable->upperBound = std::min(V->upperBound, maxUBCont);
        }
        else if(V->properties.type == E_VariableType::Binary)
        {
            variable->lowerBound = std::max(V->lowerBound, 0.0);
            variable->upperBound = std::min(V->upperBound, 1.0);
        }
        else if(V->properties.type == E_VariableType::Integer)
        {
            variable->lowerBound = std::max(V->lowerBound, minLBInt);
            variable->upperBound = std::min(V->upperBound, maxUBInt);
        }
        else if(V->properties.type == E_VariableType::Semicontinuous)
        {
            variable->lowerBound = std::max(V->lowerBound, minLBCont);
            variable->upperBound = std::min(V->upperBound, maxUBCont);
        }
        else if(V->properties.type == E_VariableType::Semiinteger)
        {
            variable->lowerBound = std::max(V->lowerBound, minLBInt);
            variable->upperBound = std::min(V->upperBound, maxUBInt);
        }
    }

    ObjectiveFunctionPtr destinationObjective;

    // Copying the objective function. In a convexity relaxation, a part of the objective function is only kept if it
    // is convex when minimizing, or concave when maximizing, so the relaxed objective function is convex. It is then
    // no bound of the original one, but solving with it still steers the solution towards where the original one
    // leads.
    bool isMinimize = this->objectiveFunction->properties.isMinimize;

    auto isPartKept = [&](E_Convexity convexity)
    {
        if(!convexityRelaxed || convexity == E_Convexity::Linear)
            return (true);

        return (isMinimize ? convexity == E_Convexity::Convex : convexity == E_Convexity::Concave);
    };

    bool isObjectiveRelaxed = convexityRelaxed
        && !(this->objectiveFunction->properties.convexity == E_Convexity::Linear
            || this->objectiveFunction->properties.convexity
                == (isMinimize ? E_Convexity::Convex : E_Convexity::Concave));

    bool keepQuadraticTerms = this->objectiveFunction->properties.hasQuadraticTerms
        && (!isObjectiveRelaxed
            || isPartKept(std::dynamic_pointer_cast<QuadraticObjectiveFunction>(this->objectiveFunction)
                    ->quadraticTerms.getConvexity()));

    bool keepMonomialTerms = this->objectiveFunction->properties.hasMonomialTerms
        && (!isObjectiveRelaxed
            || isPartKept(std::dynamic_pointer_cast<NonlinearObjectiveFunction>(this->objectiveFunction)
                    ->monomialTerms.getConvexity()));

    std::vector<SignomialTermPtr> keptSignomialTerms;

    if(this->objectiveFunction->properties.hasSignomialTerms)
    {
        for(auto& ST : std::dynamic_pointer_cast<NonlinearObjectiveFunction>(this->objectiveFunction)->signomialTerms)
        {
            if(!isObjectiveRelaxed || isPartKept(ST->getConvexity()))
                keptSignomialTerms.push_back(ST);
        }
    }

    // A nonlinear expression that is a sum is relaxed term by term
    std::vector<NonlinearExpressionPtr> keptNonlinearExpressions;

    if(this->objectiveFunction->properties.hasNonlinearExpression)
    {
        auto expression
            = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(this->objectiveFunction)->nonlinearExpression;

        if(!isObjectiveRelaxed)
        {
            keptNonlinearExpressions.push_back(expression);
        }
        else if(expression->getType() == E_NonlinearExpressionTypes::Sum)
        {
            for(auto& T : std::dynamic_pointer_cast<ExpressionSum>(expression)->children)
            {
                if(isPartKept(T->getConvexity()))
                    keptNonlinearExpressions.push_back(T);
            }
        }
        else if(isPartKept(expression->getConvexity()))
        {
            keptNonlinearExpressions.push_back(expression);
        }
    }

    // An objective function with only quadratic terms is kept nonlinear if the source problem treats it as such, e.g.
    // in a reformulated problem for a MIP solver without quadratic objective functions, so that it is not passed to
    // the MIP solver
    bool isQuadraticConsideredAsNonlinear = keepQuadraticTerms
        && this->objectiveFunction->properties.classification
            >= E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear
        && !this->objectiveFunction->properties.hasMonomialTerms
        && !this->objectiveFunction->properties.hasSignomialTerms
        && !this->objectiveFunction->properties.hasNonlinearExpression;

    // An exact copy has the same kind of objective function, also when, e.g., the nonlinear part of a nonlinear
    // objective function has been simplified away
    if(isExact)
    {
        if(std::dynamic_pointer_cast<NonlinearObjectiveFunction>(this->objectiveFunction))
            destinationObjective = std::make_shared<NonlinearObjectiveFunction>();
        else if(std::dynamic_pointer_cast<QuadraticObjectiveFunction>(this->objectiveFunction))
            destinationObjective = std::make_shared<QuadraticObjectiveFunction>();
        else
            destinationObjective = std::make_shared<LinearObjectiveFunction>();
    }
    else if(keepMonomialTerms || keptSignomialTerms.size() > 0 || keptNonlinearExpressions.size() > 0
        || isQuadraticConsideredAsNonlinear)
        destinationObjective = std::make_shared<NonlinearObjectiveFunction>();
    else if(keepQuadraticTerms)
        destinationObjective = std::make_shared<QuadraticObjectiveFunction>();
    else
        destinationObjective = std::make_shared<LinearObjectiveFunction>();

    destinationObjective->direction = this->objectiveFunction->direction;
    destinationObjective->constant = this->objectiveFunction->constant;

    // Copy linear terms to objective
    if(this->objectiveFunction->properties.hasLinearTerms)
    {
        // The terms are added all at once, since adding them one by one searches the terms added so far
        LinearTerms copiedLinearTerms;

        for(auto& LT : std::dynamic_pointer_cast<LinearObjectiveFunction>(this->objectiveFunction)->linearTerms)
        {
            auto variable = destinationProblem->getVariable(LT->variable->getIndex());

            copiedLinearTerms.push_back(std::make_shared<LinearTerm>(LT->coefficient, variable));
        }

        std::dynamic_pointer_cast<LinearObjectiveFunction>(destinationObjective)->add(copiedLinearTerms);
    }

    // Copy quadratic terms to objective
    if(keepQuadraticTerms)
    {
        QuadraticTerms copiedQuadraticTerms;

        for(auto& QT : std::dynamic_pointer_cast<QuadraticObjectiveFunction>(this->objectiveFunction)->quadraticTerms)
        {
            auto firstVariable = destinationProblem->getVariable(QT->firstVariable->getIndex());
            auto secondVariable = destinationProblem->getVariable(QT->secondVariable->getIndex());

            copiedQuadraticTerms.push_back(
                std::make_shared<QuadraticTerm>(QT->coefficient, firstVariable, secondVariable));
        }

        std::dynamic_pointer_cast<QuadraticObjectiveFunction>(destinationObjective)->add(copiedQuadraticTerms);
    }

    // Copy monomial terms to objective
    if(keepMonomialTerms)
    {
        for(auto& MT : std::dynamic_pointer_cast<NonlinearObjectiveFunction>(this->objectiveFunction)->monomialTerms)
        {
            Variables variables;

            for(auto& V : MT->variables)
                variables.push_back(destinationProblem->getVariable(V->getIndex()));

            std::dynamic_pointer_cast<NonlinearObjectiveFunction>(destinationObjective)
                ->add(std::make_shared<MonomialTerm>(MT->coefficient, variables));
        }
    }

    // Copy signomial terms to objective
    for(auto& ST : keptSignomialTerms)
    {
        SignomialElements elements;

        for(auto& E : ST->elements)
            elements.push_back(
                std::make_shared<SignomialElement>(destinationProblem->getVariable(E->variable->getIndex()), E->power));

        std::dynamic_pointer_cast<NonlinearObjectiveFunction>(destinationObjective)
            ->add(std::make_shared<SignomialTerm>(ST->coefficient, elements));
    }

    // Copy nonlinear expression to objective
    for(auto& NE : keptNonlinearExpressions)
        std::dynamic_pointer_cast<NonlinearObjectiveFunction>(destinationObjective)
            ->add(copyNonlinearExpression(NE.get(), destinationProblem, isExact));

    // A relaxed objective function has other terms, whose convexity is detected
    if(auto destinationQuadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(destinationObjective);
        destinationQuadratic && !isObjectiveRelaxed)
        destinationQuadratic->setFunctionConvexity(this->objectiveFunction->properties.userFunctionConvexity);

    destinationProblem->add(std::move(destinationObjective));

    // Copying constraints
    for(auto& C : this->numericConstraints)
    {
        NumericConstraintPtr destinationConstraint;

        double valueLHS = C->valueLHS;
        double valueRHS = C->valueRHS;

        bool isKept = true;

        if(convexityRelaxed && C->properties.convexity > E_Convexity::Convex)
        {
            // A nonconvex constraint L <= f(x) <= U still has a convex side if its function is convex or concave:
            // f(x) <= U for a convex function, and L <= f(x) for a concave one. Only this side is then kept. The
            // latter is rewritten as -f(x) <= -L when the properties of the destination problem are updated.
            if(C->properties.functionConvexity == E_Convexity::Convex && valueRHS != SHOT_DBL_MAX)
                valueLHS = SHOT_DBL_MIN;
            else if(C->properties.functionConvexity == E_Convexity::Concave && valueLHS != SHOT_DBL_MIN)
                valueRHS = SHOT_DBL_MAX;
            else
                isKept = false;
        }

        if(!isKept)
        {
            // Empty linear constraint instead of nonconvex constraint to get indexing correct
            destinationConstraint = std::make_shared<LinearConstraint>(C->name, SHOT_DBL_MIN, 0.0);
            destinationConstraint->properties.classification = E_ConstraintClassification::Linear;
        }
        else
        {
            // An exact copy has the same kind of constraint
            if(isExact)
            {
                if(std::dynamic_pointer_cast<NonlinearConstraint>(C))
                    destinationConstraint = std::make_shared<NonlinearConstraint>(C->name, valueLHS, valueRHS);
                else if(std::dynamic_pointer_cast<QuadraticConstraint>(C))
                    destinationConstraint = std::make_shared<QuadraticConstraint>(C->name, valueLHS, valueRHS);
                else
                    destinationConstraint = std::make_shared<LinearConstraint>(C->name, valueLHS, valueRHS);

                destinationConstraint->properties.classification = C->properties.classification;
                destinationConstraint->properties.isPresolveProtected = C->properties.isPresolveProtected;
            }
            else if(C->properties.classification == E_ConstraintClassification::Linear
                || (!C->properties.hasNonlinearExpression && !C->properties.hasQuadraticTerms
                    && !C->properties.hasMonomialTerms && !C->properties.hasSignomialTerms))
            {
                // Linear constraint
                destinationConstraint = std::make_shared<LinearConstraint>(C->name, valueLHS, valueRHS);
                destinationConstraint->properties.classification = E_ConstraintClassification::Linear;
            }
            // A constraint with only quadratic terms is kept nonlinear if the source problem treats it as such, e.g.
            // a nonconvex quadratic constraint in a reformulated problem that must not be passed to the MIP solver
            else if(C->properties.classification < E_ConstraintClassification::QuadraticConsideredAsNonlinear
                && (C->properties.classification == E_ConstraintClassification::Quadratic
                    || (!C->properties.hasNonlinearExpression && !C->properties.hasMonomialTerms
                        && !C->properties.hasSignomialTerms)))
            {
                // Quadratic constraint
                destinationConstraint = std::make_shared<QuadraticConstraint>(C->name, valueLHS, valueRHS);
                destinationConstraint->properties.classification = E_ConstraintClassification::Quadratic;
            }
            else
            {
                // Nonlinear constraint
                destinationConstraint = std::make_shared<NonlinearConstraint>(C->name, valueLHS, valueRHS);
                destinationConstraint->properties.classification = E_ConstraintClassification::Nonlinear;
            }

            destinationConstraint->constant = std::dynamic_pointer_cast<NumericConstraint>(C)->constant;

            // Copy linear terms
            if(C->properties.hasLinearTerms)
            {
                // The terms are added all at once, since adding them one by one searches the terms added so far
                LinearTerms copiedLinearTerms;

                for(auto& LT : std::dynamic_pointer_cast<LinearConstraint>(C)->linearTerms)
                {
                    auto variable = destinationProblem->getVariable(LT->variable->getIndex());

                    copiedLinearTerms.push_back(std::make_shared<LinearTerm>(LT->coefficient, variable));
                }

                std::dynamic_pointer_cast<LinearConstraint>(destinationConstraint)->add(copiedLinearTerms);
            }

            // Copy quadratic terms
            if(C->properties.hasQuadraticTerms)
            {
                QuadraticTerms copiedQuadraticTerms;

                for(auto& QT : std::dynamic_pointer_cast<QuadraticConstraint>(C)->quadraticTerms)
                {
                    auto firstVariable = destinationProblem->getVariable(QT->firstVariable->getIndex());
                    auto secondVariable = destinationProblem->getVariable(QT->secondVariable->getIndex());

                    copiedQuadraticTerms.push_back(
                        std::make_shared<QuadraticTerm>(QT->coefficient, firstVariable, secondVariable));
                }

                std::dynamic_pointer_cast<QuadraticConstraint>(destinationConstraint)->add(copiedQuadraticTerms);
            }

            // Copy monomial terms
            if(C->properties.hasMonomialTerms)
            {
                for(auto& MT : std::dynamic_pointer_cast<NonlinearConstraint>(C)->monomialTerms)
                {
                    Variables variables;

                    for(auto& V : MT->variables)
                        variables.push_back(destinationProblem->getVariable(V->getIndex()));

                    std::dynamic_pointer_cast<NonlinearConstraint>(destinationConstraint)
                        ->add(std::make_shared<MonomialTerm>(MT->coefficient, variables));
                }
            }

            // Copy signomial terms
            if(C->properties.hasSignomialTerms)
            {
                for(auto& ST : std::dynamic_pointer_cast<NonlinearConstraint>(C)->signomialTerms)
                {
                    SignomialElements elements;

                    for(auto& E : ST->elements)
                        elements.push_back(std::make_shared<SignomialElement>(
                            destinationProblem->getVariable(E->variable->getIndex()), E->power));

                    std::dynamic_pointer_cast<NonlinearConstraint>(destinationConstraint)
                        ->add(std::make_shared<SignomialTerm>(ST->coefficient, elements));
                }
            }

            // Copy nonlinear expression
            if(C->properties.hasNonlinearExpression)
                std::dynamic_pointer_cast<NonlinearConstraint>(destinationConstraint)
                    ->add(copyNonlinearExpression(
                        std::dynamic_pointer_cast<NonlinearConstraint>(C)->nonlinearExpression.get(),
                        destinationProblem, isExact));

            if(auto destinationQuadratic = std::dynamic_pointer_cast<QuadraticConstraint>(destinationConstraint))
                destinationQuadratic->setFunctionConvexity(C->properties.userFunctionConvexity);
        }

        destinationProblem->add(std::move(destinationConstraint));
    }

    // Copy SOS
    for(auto& S : this->specialOrderedSets)
    {
        auto SOS = std::make_shared<SpecialOrderedSet>();
        SOS->type = S->type;
        SOS->weights = S->weights;

        for(auto& VAR : S->variables)
            SOS->variables.push_back(destinationProblem->getVariable(VAR->getIndex()));

        destinationProblem->add(std::move(SOS));
    }

    if(isExact)
    {
        for(auto& S : eliminatedVariables)
            destinationProblem->addEliminatedVariable(S);
    }

    // Note: We don't call finalize() here since the source problem was already simplified.
    // We only need to update properties and factorable functions for the copy.
    destinationProblem->updateProperties();
    destinationProblem->updateFactorableFunctions();

    // The copy of a finalized problem is ready to be solved, and finalizing it again would rebuild what has been set up
    destinationProblem->isFinalized = this->isFinalized;

    return (destinationProblem);
}

NumericConstraintPtr Problem::createConstraintSide(const NumericConstraintPtr& source, E_ConstraintSide side)
{
    bool isUpper = (side == E_ConstraintSide::Upper);

    if((isUpper && source->valueRHS == SHOT_DBL_MAX) || (!isUpper && source->valueLHS == SHOT_DBL_MIN))
        throw std::invalid_argument(
            fmt::format("Constraint {} does not have the bound a constraint is to be created for.", source->name));

    // The upper side is f(x) <= U and the lower one is -f(x) <= -L
    double sign = isUpper ? 1.0 : -1.0;
    double valueRHS = isUpper ? source->valueRHS : -source->valueLHS;

    if(valueRHS == 0.0)
        valueRHS = 0.0; // Not -0.0

    auto sourceLinear = std::dynamic_pointer_cast<LinearConstraint>(source);
    auto sourceQuadratic = std::dynamic_pointer_cast<QuadraticConstraint>(source);
    auto sourceNonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(source);

    NumericConstraintPtr constraint;

    if(sourceNonlinear)
        constraint = std::make_shared<NonlinearConstraint>(source->name, SHOT_DBL_MIN, valueRHS);
    else if(sourceQuadratic)
        constraint = std::make_shared<QuadraticConstraint>(source->name, SHOT_DBL_MIN, valueRHS);
    else
        constraint = std::make_shared<LinearConstraint>(source->name, SHOT_DBL_MIN, valueRHS);

    constraint->constant = (source->constant == 0.0) ? 0.0 : sign * source->constant;

    if(sourceLinear)
    {
        // The terms are added all at once, since adding them one by one searches the terms added so far
        LinearTerms terms;

        for(auto& T : sourceLinear->linearTerms)
            terms.push_back(std::make_shared<LinearTerm>(sign * T->coefficient, getVariable(T->variable->getIndex())));

        std::dynamic_pointer_cast<LinearConstraint>(constraint)->add(terms);
    }

    if(sourceQuadratic)
    {
        QuadraticTerms terms;

        for(auto& T : sourceQuadratic->quadraticTerms)
            terms.push_back(std::make_shared<QuadraticTerm>(sign * T->coefficient,
                getVariable(T->firstVariable->getIndex()), getVariable(T->secondVariable->getIndex())));

        std::dynamic_pointer_cast<QuadraticConstraint>(constraint)->add(terms);
    }

    if(sourceNonlinear)
    {
        auto nonlinearConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(constraint);

        for(auto& T : sourceNonlinear->monomialTerms)
        {
            Variables variables;

            for(auto& V : T->variables)
                variables.push_back(getVariable(V->getIndex()));

            nonlinearConstraint->add(std::make_shared<MonomialTerm>(sign * T->coefficient, variables));
        }

        for(auto& T : sourceNonlinear->signomialTerms)
        {
            SignomialElements elements;

            for(auto& E : T->elements)
                elements.push_back(std::make_shared<SignomialElement>(getVariable(E->variable->getIndex()), E->power));

            nonlinearConstraint->add(std::make_shared<SignomialTerm>(sign * T->coefficient, elements));
        }

        if(sourceNonlinear->nonlinearExpression)
        {
            auto expression = copyNonlinearExpression(sourceNonlinear->nonlinearExpression.get(), this);

            if(isUpper)
                nonlinearConstraint->add(expression);
            else
                nonlinearConstraint->add(simplify(std::make_shared<ExpressionNegate>(expression)));
        }
    }

    if(sourceQuadratic)
    {
        auto userConvexity = source->properties.userFunctionConvexity;

        std::dynamic_pointer_cast<QuadraticConstraint>(constraint)
            ->setFunctionConvexity(isUpper ? userConvexity : Utilities::negateConvexity(userConvexity));
    }

    constraint->takeOwnership(shared_from_this());
    constraint->updateProperties();

    return (constraint);
}

void Problem::augmentAuxiliaryVariableValues(VectorDouble& point)
{
    if(!this->properties.isReformulated)
        return;

    assert(point.size()
        == static_cast<size_t>(this->properties.numberOfVariables - this->properties.numberOfAuxiliaryVariables));

    for(auto& V : this->auxiliaryVariables)
    {
        double value = V->calculate(point);
        point.push_back(value); // Need to add the values of the auxiliary variables in case these are needed by
                                // subsequent aux. variables
    }

    if(this->auxiliaryObjectiveVariable)
    {
        double value = (this->objectiveFunction->properties.isMinimize)
            ? this->auxiliaryObjectiveVariable->calculate(point)
            : -1.0 * this->auxiliaryObjectiveVariable->calculate(point);

        point.push_back(value);
    }

    assert(point.size() == static_cast<size_t>(this->properties.numberOfVariables));

#ifndef NDEBUG
    for(auto& PT : point)
    {
        assert(PT != NAN);
    }
#endif

    return;
}
} // namespace SHOT
