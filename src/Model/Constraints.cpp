/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Constraints.h"
#include "../Utilities.h"
#include "ConvexityReason.h"
#include "Problem.h"

#include "spdlog/fmt/fmt.h"

#include <cmath>
#include <set>

namespace SHOT
{

std::ostream& operator<<(std::ostream& stream, const Constraint& constraint)
{
    std::stringstream type;

    switch(constraint.properties.classification)
    {
    case(E_ConstraintClassification::Linear):
        type << "L";
        break;

    case(E_ConstraintClassification::Quadratic):
        type << "Q";
        break;

    case(E_ConstraintClassification::QuadraticConsideredAsNonlinear):
    case(E_ConstraintClassification::Nonlinear):
        type << "NL";
        break;

    default:
        type << "?";
        break;
    }

    switch(constraint.properties.convexity)
    {
    case(E_Convexity::Linear):
        type << "-convex";
        break;

    case(E_Convexity::Convex):
        type << "-convex";
        break;

    case(E_Convexity::Concave):
        type << "-concave";
        break;

    case(E_Convexity::Nonconvex):
        type << "-nonconvex";
        break;

    case(E_Convexity::Unknown):
        type << "-unknown";
        break;

    default:
        type << "-not set";
        break;
    }

    std::stringstream contains;

    if(constraint.properties.hasLinearTerms)
        contains << "L";
    else
        contains << " ";

    if(constraint.properties.hasQuadraticTerms)
        contains << "Q";
    else
        contains << " ";

    if(constraint.properties.hasMonomialTerms)
        contains << "M";
    else
        contains << " ";

    if(constraint.properties.hasSignomialTerms)
        contains << "S";
    else
        contains << " ";

    if(constraint.properties.hasNonlinearExpression)
        contains << "E";
    else
        contains << " ";

    stream << fmt::format(
        "[{:>5d},{:<12s}] [{:<5s}] {:>12s}:", constraint.getIndex(), type.str(), contains.str(), constraint.name);

    return constraint.print(stream); // polymorphic print via reference
}

std::ostream& operator<<(std::ostream& stream, ConstraintPtr constraint)
{
    stream << *constraint;
    return stream;
}

void NumericConstraint::initializeGradientSparsityPattern() { gradientSparsityPattern = std::make_shared<Variables>(); }

std::shared_ptr<Variables> NumericConstraint::getGradientSparsityPattern()
{
    if(gradientSparsityPattern)
        return (gradientSparsityPattern);

    initializeGradientSparsityPattern();

    // Sorts the variables
    std::sort(gradientSparsityPattern->begin(), gradientSparsityPattern->end(),
        [](const VariablePtr& variableOne, const VariablePtr& variableTwo)
        { return (variableOne->getIndex() < variableTwo->getIndex()); });

    // Remove duplicates
    auto last = std::unique(gradientSparsityPattern->begin(), gradientSparsityPattern->end());
    gradientSparsityPattern->erase(last, gradientSparsityPattern->end());

    return (gradientSparsityPattern);
}

void NumericConstraint::initializeHessianSparsityPattern()
{
    hessianSparsityPattern = std::make_shared<std::vector<std::pair<VariablePtr, VariablePtr>>>();
}

std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> NumericConstraint::getHessianSparsityPattern()
{
    if(hessianSparsityPattern)
        return (hessianSparsityPattern);

    initializeHessianSparsityPattern();

    // Sorts the elements
    std::sort(hessianSparsityPattern->begin(), hessianSparsityPattern->end(),
        [](const std::pair<VariablePtr, VariablePtr>& elementOne, const std::pair<VariablePtr, VariablePtr>& elementTwo)
        {
            if(elementOne.first->getIndex() != elementTwo.first->getIndex())
                return (elementOne.first->getIndex() < elementTwo.first->getIndex());

            return (elementOne.second->getIndex() < elementTwo.second->getIndex());
        });

    // Remove duplicates
    auto last = std::unique(hessianSparsityPattern->begin(), hessianSparsityPattern->end());
    hessianSparsityPattern->erase(last, hessianSparsityPattern->end());

    return (hessianSparsityPattern);
}

IntervalDerivatives NumericConstraint::calculateIntervalDerivatives(const IntervalVector& box, int order)
{
    checkIntervalDerivativeOrder(order);

    // Each class adds its terms with addIntervalDerivatives, which leaves the derivatives finished
    IntervalDerivatives derivatives;
    addTermIntervalDerivatives(derivatives, box, order);
    return (derivatives);
}

NumericConstraintValue NumericConstraint::calculateNumericValue(const VectorDouble& point)
{
    auto constrValue = calculateNumericValueWithoutConstraint(point);
    constrValue.constraint = getPointer();
    return constrValue;
}

NumericConstraintValue NumericConstraint::calculateNumericValueWithoutConstraint(const VectorDouble& point)
{
    double value = calculateFunctionValue(point);

    NumericConstraintValue constrValue;
    constrValue.functionValue = value;
    constrValue.isFulfilledRHS = (value <= valueRHS);
    constrValue.normalizedRHSValue = value - valueRHS;

    constrValue.isFulfilledLHS = (value >= valueLHS);
    constrValue.normalizedLHSValue = valueLHS - value;

    constrValue.isFulfilled = (constrValue.isFulfilledRHS && constrValue.isFulfilledLHS);

    constrValue.normalizedValue = std::max(constrValue.normalizedRHSValue, constrValue.normalizedLHSValue);
    constrValue.error = std::max(0.0, constrValue.normalizedValue);

    return constrValue;
}

bool NumericConstraint::isFulfilled(const VectorDouble& point)
{
    auto constraintValue = calculateNumericValueWithoutConstraint(point);

    return (constraintValue.isFulfilledLHS && constraintValue.isFulfilledRHS);
}

void LinearConstraint::add(const LinearTerms& terms)
{
    if(terms.size() == 0)
        return;

    // Merges the terms through a hash map, instead of searching all terms for every added term. The terms given
    // are merged as well, since they may contain several terms of the same variable.
    linearTerms.add(terms);

    properties.hasLinearTerms = true;
}

void LinearConstraint::add(LinearTermPtr term)
{
    linearTerms.add(term);
    properties.hasLinearTerms = true;
}

double LinearConstraint::calculateFunctionValue(const VectorDouble& point)
{
    double value = linearTerms.calculate(point);
    value += constant;
    return value;
}

Interval LinearConstraint::calculateFunctionValue(const IntervalVector& intervalVector)
{
    Interval value = linearTerms.calculate(intervalVector);
    value += Interval(constant);
    return value;
}

Interval LinearConstraint::getConstraintFunctionBounds()
{
    Interval value = linearTerms.getBounds();
    value += Interval(constant);
    return value;
}

void LinearConstraint::addTermIntervalDerivatives(
    IntervalDerivatives& derivatives, const IntervalVector& box, int order)
{
    derivatives.value = derivatives.value + Interval(constant);
    addIntervalDerivatives(derivatives, SHOT::calculateIntervalDerivatives(linearTerms, box, order), order);
}

bool LinearConstraint::isFulfilled(const VectorDouble& point) { return NumericConstraint::isFulfilled(point); }

void LinearConstraint::takeOwnership(const ProblemPtr& owner)
{
    ownerProblem = owner;
    linearTerms.takeOwnership(owner);
}

SparseVariableVector LinearConstraint::calculateGradient(const VectorDouble& point, bool eraseZeroes = true)
{
    SparseVariableVector gradient = linearTerms.calculateGradient(point);

    if(eraseZeroes)
        Utilities::erase_if<VariablePtr, double>(gradient, 0.0);

    return gradient;
}

void LinearConstraint::initializeGradientSparsityPattern()
{
    NumericConstraint::initializeGradientSparsityPattern();

    for(auto& T : linearTerms)
    {
        if(T->coefficient == 0.0)
            continue;

        gradientSparsityPattern->push_back(T->variable);
    }
}

void LinearConstraint::initializeHessianSparsityPattern() { NumericConstraint::initializeHessianSparsityPattern(); }

SparseVariableMatrix LinearConstraint::calculateHessian(
    [[maybe_unused]] const VectorDouble& point, [[maybe_unused]] bool eraseZeroes = true)
{
    SparseVariableMatrix hessian;
    return hessian;
}

std::shared_ptr<NumericConstraint> LinearConstraint::getPointer()
{
    return std::dynamic_pointer_cast<NumericConstraint>(shared_from_this());
}

void LinearConstraint::updateProperties()
{
    if(linearTerms.size() > 0)
    {
        properties.hasLinearTerms = true;
    }
    else
    {
        properties.hasLinearTerms = false;
    }

    properties.convexity = E_Convexity::Linear;
    properties.functionConvexity = E_Convexity::Linear;
    properties.classification = E_ConstraintClassification::Linear;
    properties.monotonicity = linearTerms.getMonotonicity();
}

void QuadraticConstraint::add(const LinearTerms& terms) { LinearConstraint::add(terms); }

void QuadraticConstraint::add(LinearTermPtr term) { LinearConstraint::add(term); }

void QuadraticConstraint::add(const QuadraticTerms& terms)
{
    if(terms.size() == 0)
        return;

    // Merges the terms through a hash map, instead of searching all terms for every added term. The terms given
    // are merged as well, since they may contain several terms of the same variables.
    quadraticTerms.add(terms);

    properties.hasQuadraticTerms = true;
}

void QuadraticConstraint::add(QuadraticTermPtr term)
{
    // The term is not merged with a term of the same variables, since searching all terms for every added term is
    // quadratic in the number of terms, and the duplicates are summed wherever the terms are used
    quadraticTerms.push_back(term);
    quadraticTerms.invalidateProperties();
    properties.hasQuadraticTerms = true;
}

double QuadraticConstraint::calculateFunctionValue(const VectorDouble& point)
{
    double value = LinearConstraint::calculateFunctionValue(point);
    value += quadraticTerms.calculate(point);

    return value;
}

Interval QuadraticConstraint::calculateFunctionValue(const IntervalVector& intervalVector)
{
    Interval value = LinearConstraint::calculateFunctionValue(intervalVector);
    value += quadraticTerms.calculate(intervalVector);
    return value;
}

Interval QuadraticConstraint::getConstraintFunctionBounds()
{
    Interval value = LinearConstraint::getConstraintFunctionBounds();
    value += quadraticTerms.getBounds();
    return value;
}

void QuadraticConstraint::addTermIntervalDerivatives(
    IntervalDerivatives& derivatives, const IntervalVector& box, int order)
{
    LinearConstraint::addTermIntervalDerivatives(derivatives, box, order);
    addIntervalDerivatives(derivatives, SHOT::calculateIntervalDerivatives(quadraticTerms, box, order), order);
}

bool QuadraticConstraint::isFulfilled(const VectorDouble& point) { return NumericConstraint::isFulfilled(point); }

void QuadraticConstraint::takeOwnership(const ProblemPtr& owner)
{
    LinearConstraint::takeOwnership(owner);
    quadraticTerms.takeOwnership(owner);
}

SparseVariableVector QuadraticConstraint::calculateGradient(const VectorDouble& point, bool eraseZeroes = true)
{
    SparseVariableVector gradient = LinearConstraint::calculateGradient(point, eraseZeroes);
    Utilities::addSparseVariableVector(gradient, quadraticTerms.getGradient(point));

    return (gradient);
}

void QuadraticConstraint::initializeGradientSparsityPattern()
{
    LinearConstraint::initializeGradientSparsityPattern();

    for(auto& T : quadraticTerms)
    {
        if(T->coefficient == 0.0)
            continue;

        gradientSparsityPattern->push_back(T->firstVariable);

        if(T->firstVariable == T->secondVariable)
            continue;

        gradientSparsityPattern->push_back(T->secondVariable);
    }
}

SparseVariableMatrix QuadraticConstraint::calculateHessian(
    [[maybe_unused]] const VectorDouble& point, [[maybe_unused]] bool eraseZeroes = true)
{
    return (quadraticTerms.getHessian());
}

// The Hessian of a quadratic constraint is constant, and is cached by the terms
const SparseVariableMatrix* QuadraticConstraint::getConstantHessian() { return (&quadraticTerms.getHessian()); }

void QuadraticConstraint::initializeHessianSparsityPattern()
{
    LinearConstraint::initializeHessianSparsityPattern();

    for(auto& T : quadraticTerms)
    {
        if(T->coefficient == 0.0)
            continue;

        auto firstVariable
            = (T->firstVariable->getIndex() < T->secondVariable->getIndex()) ? T->firstVariable : T->secondVariable;
        auto secondVariable
            = (T->firstVariable->getIndex() < T->secondVariable->getIndex()) ? T->secondVariable : T->firstVariable;

        auto key = std::make_pair(firstVariable, secondVariable);

        hessianSparsityPattern->push_back(key);
    }
}

std::shared_ptr<NumericConstraint> QuadraticConstraint::getPointer()
{
    return std::dynamic_pointer_cast<NumericConstraint>(shared_from_this());
}

void QuadraticConstraint::updateConvexityFromBounds()
{
    properties.convexity = properties.functionConvexity;

    // The feasible set of L <= f(x) is not convex for a convex function f, and the one of L <= f(x) <= U is neither
    // convex for a convex nor for a concave one. The constraint is not negated here, so a concave function with only
    // a lower bound is regarded as nonconvex as well, until the constraint has been rewritten as -f(x) <= -L.
    if(valueLHS != SHOT_DBL_MIN && properties.functionConvexity != E_Convexity::Linear
        && properties.functionConvexity != E_Convexity::Unknown)
        properties.convexity = E_Convexity::Nonconvex;
}

void QuadraticConstraint::updateConvexityReason()
{
    properties.convexityReason.clear();

    if(!isConvexityReasonNeeded(ownerProblem))
        return;

    FunctionConvexityReason reason(ownerProblem);
    reason.addQuadraticTerms(quadraticTerms);
    setConvexityReason(reason);
}

void QuadraticConstraint::setConvexityReason(const FunctionConvexityReason& functionReason)
{
    std::string reason = properties.userFunctionConvexity != E_Convexity::NotSet
        ? "specified by the user"
        : functionReason.get(properties.functionConvexity);

    properties.convexityReason = getConstraintConvexityReason(
        properties.convexity, properties.functionConvexity, reason, valueLHS != SHOT_DBL_MIN, valueRHS != SHOT_DBL_MAX);
}

std::optional<SecondOrderCone> QuadraticConstraint::getSecondOrderCone() const
{
    if(valueLHS != SHOT_DBL_MIN || valueRHS - constant != 0.0)
        return (std::nullopt);

    for(auto& T : linearTerms)
    {
        if(T->coefficient != 0.0)
            return (std::nullopt);
    }

    std::vector<std::pair<double, VariablePtr>> squares;
    std::set<VariablePtr> squaredVariables;
    QuadraticTermPtr negativeTerm;

    for(auto& T : quadraticTerms)
    {
        if(T->coefficient == 0.0)
            continue;

        if(T->coefficient > 0.0)
        {
            if(T->firstVariable != T->secondVariable || !squaredVariables.insert(T->firstVariable).second)
                return (std::nullopt);

            squares.emplace_back(T->coefficient, T->firstVariable);
            continue;
        }

        // Only one term may have a negative coefficient, and its variables must be nonnegative
        if(negativeTerm || T->firstVariable->lowerBound < 0.0 || T->secondVariable->lowerBound < 0.0)
            return (std::nullopt);

        negativeTerm = T;
    }

    if(squares.empty() || !negativeTerm || squaredVariables.count(negativeTerm->firstVariable) > 0
        || squaredVariables.count(negativeTerm->secondVariable) > 0)
        return (std::nullopt);

    // sum a_i*x_i^2 <= c*y*z with y, z >= 0 is ||(2*sqrt(a_i)*x_i, sqrt(c)*(y - z))|| <= sqrt(c)*(y + z), and
    // sum a_i*x_i^2 <= c*y^2 with y >= 0 is ||(sqrt(a_i)*x_i)|| <= sqrt(c)*y
    bool isRotated = negativeTerm->firstVariable != negativeTerm->secondVariable;
    double squareFactor = isRotated ? 2.0 : 1.0;
    double rootCoefficient = std::sqrt(-negativeTerm->coefficient);

    SecondOrderCone cone;

    for(auto& [coefficient, variable] : squares)
    {
        SecondOrderCone::AffineFunction argument;
        argument.terms.emplace_back(squareFactor * std::sqrt(coefficient), variable);
        cone.normArguments.push_back(argument);
    }

    cone.upperBound.terms.emplace_back(rootCoefficient, negativeTerm->firstVariable);

    if(isRotated)
    {
        SecondOrderCone::AffineFunction difference;
        difference.terms.emplace_back(rootCoefficient, negativeTerm->firstVariable);
        difference.terms.emplace_back(-rootCoefficient, negativeTerm->secondVariable);
        cone.normArguments.push_back(difference);

        cone.upperBound.terms.emplace_back(rootCoefficient, negativeTerm->secondVariable);
    }

    return (cone);
}

void QuadraticConstraint::setFunctionConvexity(E_Convexity convexity)
{
    if(convexity != E_Convexity::Convex && convexity != E_Convexity::Concave && convexity != E_Convexity::Nonconvex
        && convexity != E_Convexity::NotSet)
    {
        throw std::invalid_argument(fmt::format(
            "The convexity of the function in constraint {} can only be specified as Convex, Concave or Nonconvex, "
            "or as NotSet to detect it.",
            name));
    }

    properties.userFunctionConvexity = convexity;
}

void QuadraticConstraint::updateProperties()
{
    LinearConstraint::updateProperties();

    if(quadraticTerms.size() > 0)
    {
        properties.hasQuadraticTerms = true;
        properties.classification = E_ConstraintClassification::Quadratic;
    }
    else
    {
        properties.hasQuadraticTerms = false;
    }

    if(properties.userFunctionConvexity == E_Convexity::NotSet)
    {
        auto convexity = quadraticTerms.getConvexity();
        properties.functionConvexity = Utilities::combineConvexity(convexity, properties.functionConvexity);
    }
    else
    {
        // Not detected, also not for the other terms of a nonlinear constraint
        properties.functionConvexity = properties.userFunctionConvexity;
    }

    updateConvexityFromBounds();

    // Not the one of a nonlinear constraint, which updates its reason when its other terms have been added
    QuadraticConstraint::updateConvexityReason();

    properties.monotonicity = Utilities::combineMonotonicity(properties.monotonicity, quadraticTerms.getMonotonicity());
}

bool NonlinearConstraint::isPositivelyHomogeneous() const
{
    auto isLinearDegree = [](double degree) { return (std::abs(degree - 1.0) <= homogeneityDegreeTolerance); };

    // Quadratic and monomial terms are of a higher degree
    if(constant != 0.0 || quadraticTerms.size() > 0 || monomialTerms.size() > 0)
        return (false);

    for(auto& T : signomialTerms)
    {
        double degree = 0.0;

        for(auto& E : T->elements)
            degree += E->power;

        if(!isLinearDegree(degree))
            return (false);
    }

    if(!nonlinearExpression)
        return (true);

    auto degree = getHomogeneityDegree(nonlinearExpression);

    return (degree && isLinearDegree(*degree));
}

void NonlinearConstraint::add(const LinearTerms& terms) { LinearConstraint::add(terms); }

void NonlinearConstraint::add(LinearTermPtr term) { LinearConstraint::add(term); }

void NonlinearConstraint::add(const QuadraticTerms& terms) { QuadraticConstraint::add(terms); }

void NonlinearConstraint::add(QuadraticTermPtr term) { QuadraticConstraint::add(term); }

void NonlinearConstraint::add(const MonomialTerms& terms)
{
    // Merges the terms with the terms of the same factors, also the terms given with each other
    monomialTerms.add(terms);

    properties.hasMonomialTerms = true;
    properties.classification = E_ConstraintClassification::Nonlinear;
}

void NonlinearConstraint::add(MonomialTermPtr term)
{
    monomialTerms.push_back(term);
    properties.hasMonomialTerms = true;
    properties.classification = E_ConstraintClassification::Nonlinear;
}

void NonlinearConstraint::add(const SignomialTerms& terms)
{
    // Merges the terms with the terms of the same factors, also the terms given with each other
    signomialTerms.add(terms);

    properties.hasSignomialTerms = true;
    properties.classification = E_ConstraintClassification::Nonlinear;
}

void NonlinearConstraint::add(SignomialTermPtr term)
{
    signomialTerms.push_back(term);
    properties.hasSignomialTerms = true;
    properties.classification = E_ConstraintClassification::Nonlinear;
}

void NonlinearConstraint::add(NonlinearExpressionPtr expression)
{
    // A deep sum, e.g., built by adding one term at a time, would overflow the stack in the recursive passes over it
    expression = flattenNestedSumsAndProducts(expression);

    if(nonlinearExpression)
    {
        NonlinearExpressions terms;

        if(nonlinearExpression->getType() == E_NonlinearExpressionTypes::Sum)
        {
            for(auto& TERM : std::dynamic_pointer_cast<ExpressionSum>(nonlinearExpression)->children)
                terms.add(TERM);
        }
        else
        {
            terms.push_back(nonlinearExpression);
        }

        auto expressionSum = std::dynamic_pointer_cast<ExpressionSum>(expression);
        if(expression->getType() == E_NonlinearExpressionTypes::Sum)
        {
            for(auto& TERM : std::dynamic_pointer_cast<ExpressionSum>(expression)->children)
                terms.add(TERM);
        }
        else
        {
            terms.push_back(expression);
        }

        nonlinearExpression = std::make_shared<ExpressionSum>(std::move(terms));
    }
    else
    {
        nonlinearExpression = expression;
    }

    properties.hasNonlinearExpression = true;
    properties.classification = E_ConstraintClassification::Nonlinear;
}

void NonlinearConstraint::updateFactorableFunction()
{
    factorableFunction = std::make_shared<FactorableFunction>(nonlinearExpression->getFactorableFunction());
}

double NonlinearConstraint::calculateFunctionValue(const VectorDouble& point)
{
    double value = QuadraticConstraint::calculateFunctionValue(point);

    if(this->properties.hasMonomialTerms)
        value += monomialTerms.calculate(point);

    if(this->properties.hasSignomialTerms)
        value += signomialTerms.calculate(point);

    if(this->properties.hasNonlinearExpression)
        value += nonlinearExpression->calculate(point);

    return value;
}

Interval NonlinearConstraint::calculateFunctionValue(const IntervalVector& intervalVector)
{
    Interval value = QuadraticConstraint::calculateFunctionValue(intervalVector);

    if(this->properties.hasMonomialTerms)
        value += monomialTerms.calculate(intervalVector);

    if(this->properties.hasSignomialTerms)
        value += signomialTerms.calculate(intervalVector);

    try
    {
        if(this->properties.hasNonlinearExpression)
            value += nonlinearExpression->calculate(intervalVector);
    }
    catch(const IntervalError&)
    {
        return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));
    }

    if(!isValidInterval(value))
        return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));

    return value;
}

Interval NonlinearConstraint::getConstraintFunctionBounds()
{
    Interval value = QuadraticConstraint::getConstraintFunctionBounds();

    if(this->properties.hasMonomialTerms)
        value += monomialTerms.getBounds();

    if(this->properties.hasSignomialTerms)
        value += signomialTerms.getBounds();

    try
    {
        if(this->properties.hasNonlinearExpression)
            value += nonlinearExpression->getBounds();
    }
    catch(const IntervalError&)
    {
        return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));
    }

    if(!isValidInterval(value))
        return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));

    return value;
}

void NonlinearConstraint::addTermIntervalDerivatives(
    IntervalDerivatives& derivatives, const IntervalVector& box, int order)
{
    QuadraticConstraint::addTermIntervalDerivatives(derivatives, box, order);
    addIntervalDerivatives(derivatives, SHOT::calculateIntervalDerivatives(monomialTerms, box, order), order);
    addIntervalDerivatives(derivatives, SHOT::calculateIntervalDerivatives(signomialTerms, box, order), order);

    if(this->properties.hasNonlinearExpression && nonlinearExpression)
        addIntervalDerivatives(derivatives, SHOT::calculateIntervalDerivatives(nonlinearExpression, box, order), order);
}

SparseVariableVector NonlinearConstraint::calculateGradient(const VectorDouble& point, bool eraseZeroes = true)
{
    SparseVariableVector gradient = calculateGradientWithoutNonlinearExpression(point, false);

    if(this->properties.hasNonlinearExpression)
    {
        // The getter also sorts the pattern and removes duplicates, e.g., of a variable in both a linear term and the
        // nonlinear expression
        if(!nonlinearGradientSparsityMapGenerated)
            getGradientSparsityPattern();

        if(auto sharedOwnerProblem = ownerProblem.lock())
        {
            int numberOfNonlinearVariables = sharedOwnerProblem->properties.numberOfVariablesInNonlinearExpressions;

            std::vector<double> pointNonlinearSubset(numberOfNonlinearVariables, 0.0);

            for(auto& VAR : sharedOwnerProblem->nonlinearExpressionVariables)
                pointNonlinearSubset[VAR->properties.nonlinearVariableIndex] = point[VAR->getIndex()];

            CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>> subset(nonlinearGradientSparsityPattern);
            sharedOwnerProblem->calculateNonlinearJacobian(pointNonlinearSubset, subset);

            const std::vector<size_t>& col(subset.col());
            const std::vector<double>& value(subset.val());

            std::vector<size_t> rowMajor = subset.row_major();

            for(auto k : rowMajor)
            {
                double coefficient = value[k];

                if(coefficient == 0.0)
                    continue;

                auto VAR = sharedOwnerProblem->nonlinearExpressionVariables[col[k]];

                auto element = gradient.emplace(VAR, coefficient);

                if(!element.second)
                    element.first->second += coefficient;
            }
        }
    }

    if(eraseZeroes)
        Utilities::erase_if<VariablePtr, double>(gradient, 0.0);

    return gradient;
}

SparseVariableVector NonlinearConstraint::calculateGradientWithoutNonlinearExpression(
    const VectorDouble& point, bool eraseZeroes)
{
    SparseVariableVector gradient = QuadraticConstraint::calculateGradient(point, false);

    if(this->properties.hasMonomialTerms)
        monomialTerms.addGradient(gradient, point);

    if(this->properties.hasSignomialTerms)
        signomialTerms.addGradient(gradient, point);

    if(eraseZeroes)
        Utilities::erase_if<VariablePtr, double>(gradient, 0.0);

    return gradient;
}

void NonlinearConstraint::initializeGradientSparsityPattern()
{
    QuadraticConstraint::initializeGradientSparsityPattern();

    if(this->properties.hasMonomialTerms)
    {
        for(auto& T : monomialTerms)
        {
            if(T->coefficient == 0.0)
                continue;

            for(auto& V : T->variables)
            {
                gradientSparsityPattern->push_back(V);
            }
        }
    }

    if(this->properties.hasSignomialTerms)
    {
        for(auto& T : signomialTerms)
        {
            if(T->coefficient == 0.0)
                continue;

            for(auto& E : T->elements)
            {
                gradientSparsityPattern->push_back(E->variable);
            }
        }
    }

    if(this->properties.hasNonlinearExpression)
    {
        if(auto sharedOwnerProblem = ownerProblem.lock())
        {
            assert(sharedOwnerProblem->properties.numberOfVariablesInNonlinearExpressions > 0);
            assert(sharedOwnerProblem->properties.numberOfNonlinearExpressions > 0);
            assert(this->nonlinearExpressionIndex >= 0);
            assert((size_t)sharedOwnerProblem->properties.numberOfVariablesInNonlinearExpressions
                == sharedOwnerProblem->nonlinearExpressionVariables.size());
            assert((size_t)sharedOwnerProblem->properties.numberOfNonlinearExpressions
                == sharedOwnerProblem->ADFunctions.Range());

            CppAD::sparse_rc<std::vector<size_t>> pattern;
            // Every derivative of this expression can only involve a variable in the expression tree. Building
            // this conservative pattern avoids traversing the shared AD tape once per constraint.
            pattern.resize(sharedOwnerProblem->properties.numberOfNonlinearExpressions,
                sharedOwnerProblem->properties.numberOfVariablesInNonlinearExpressions,
                variablesInNonlinearExpression.size());

            for(size_t i = 0; i < variablesInNonlinearExpression.size(); ++i)
                pattern.set(i, this->nonlinearExpressionIndex,
                    variablesInNonlinearExpression[i]->properties.nonlinearVariableIndex);

            // Save for later use when calculating gradients
            nonlinearGradientSparsityPattern = pattern;

            const std::vector<size_t>& variableIndices(nonlinearGradientSparsityPattern.col());

            // The nonlinear variable index of a variable is its position in the problem's list of variables in
            // nonlinear expressions
            for(size_t i = 0; i < nonlinearGradientSparsityPattern.nnz(); i++)
            {
                assert(variableIndices[i] < sharedOwnerProblem->nonlinearExpressionVariables.size());

                gradientSparsityPattern->push_back(
                    sharedOwnerProblem->nonlinearExpressionVariables[variableIndices[i]]);
            }
        }
    }

    nonlinearGradientSparsityMapGenerated = true;
}

bool NonlinearConstraint::isHessianCalculatedDensely()
{
    if(!properties.hasNonlinearExpression)
        return (false);

    auto sharedOwnerProblem = ownerProblem.lock();

    if(!sharedOwnerProblem)
        return (false);

    if(!nonlinearHessianSparsityMapGenerated)
        initializeHessianSparsityPattern();

    // The density is relative to the variables of this nonlinear expression, not of all of them in the problem, since a
    // dense Hessian of a part of the variables would otherwise be colored, which can take minutes
    size_t numberOfVariables = variablesInNonlinearExpression.size();

    return (
        numberOfVariables >= 64 && nonlinearHessianSparsityPattern.nnz() > numberOfVariables * numberOfVariables / 2);
}

SparseVariableMatrix NonlinearConstraint::calculateHessian(const VectorDouble& point, bool eraseZeroes = true)
{
    SparseVariableMatrix hessian = calculateHessianWithoutNonlinearExpression(point, false);

    if(this->properties.hasNonlinearExpression)
    {
        if(!nonlinearHessianSparsityMapGenerated)
            initializeHessianSparsityPattern();

        if(auto sharedOwnerProblem = ownerProblem.lock())
        {
            int numberOfNonlinearVariables = sharedOwnerProblem->properties.numberOfVariablesInNonlinearExpressions;

            std::vector<double> pointNonlinearSubset(numberOfNonlinearVariables, 0.0);

            std::vector<double> weights(sharedOwnerProblem->properties.numberOfNonlinearExpressions, 0.0);
            weights[this->nonlinearExpressionIndex] = 1.0;

            for(auto& VAR : sharedOwnerProblem->nonlinearExpressionVariables)
                pointNonlinearSubset[VAR->properties.nonlinearVariableIndex] = point[VAR->getIndex()];

            auto addHessianElement = [&](size_t row, size_t column, double value)
            {
                if(value == 0.0)
                    return;

                auto& V1 = sharedOwnerProblem->nonlinearExpressionVariables[row];
                auto& V2 = sharedOwnerProblem->nonlinearExpressionVariables[column];

                // Only save elements above the diagonal since the Hessian is symmetric
                if(V1->getIndex() > V2->getIndex())
                    return;

                auto element = hessian.emplace(std::make_pair(V1, V2), value);

                if(!element.second)
                    element.first->second += value;
            };

            const size_t dimension = pointNonlinearSubset.size();
            const auto& pattern = nonlinearHessianSparsityPattern;

            if(isHessianCalculatedDensely())
            {
                // Coloring a dense pattern is more expensive than the Hessian itself. Keep only pattern entries.
                auto values = sharedOwnerProblem->ADFunctions.Hessian(pointNonlinearSubset, weights);

                for(size_t k = 0; k < pattern.nnz(); ++k)
                    addHessianElement(
                        pattern.row()[k], pattern.col()[k], values[pattern.row()[k] * dimension + pattern.col()[k]]);
            }
            else
            {
                // The work object keeps the sparse coloring between calls.
                CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>> subset(pattern);

                sharedOwnerProblem->ADFunctions.sparse_hes(
                    pointNonlinearSubset, weights, subset, pattern, "cppad.symmetric", nonlinearHessianWork);

                for(size_t k = 0; k < subset.nnz(); ++k)
                    addHessianElement(subset.row()[k], subset.col()[k], subset.val()[k]);
            }
        }
    }

    if(eraseZeroes)
        Utilities::erase_if<std::pair<VariablePtr, VariablePtr>, double>(hessian, 0.0);

    return (hessian);
}

SparseVariableMatrix NonlinearConstraint::calculateHessianWithoutNonlinearExpression(
    const VectorDouble& point, bool eraseZeroes)
{
    SparseVariableMatrix hessian = QuadraticConstraint::calculateHessian(point, false);

    if(properties.hasMonomialTerms)
        monomialTerms.addHessian(hessian, point);

    if(properties.hasSignomialTerms)
        signomialTerms.addHessian(hessian, point);

    if(eraseZeroes)
        Utilities::erase_if<std::pair<VariablePtr, VariablePtr>, double>(hessian, 0.0);

    return (hessian);
}

void NonlinearConstraint::initializeHessianSparsityPattern()
{
    QuadraticConstraint::initializeHessianSparsityPattern();

    for(auto& T : this->monomialTerms)
    {
        if(T->coefficient == 0)
            continue;

        for(auto& V1 : T->variables)
        {
            for(auto& V2 : T->variables)
            {
                std::pair<VariablePtr, VariablePtr> variablePair;

                if(V1->getIndex() < V2->getIndex())
                    variablePair = std::make_pair(V1, V2);
                else
                {
                    variablePair = std::make_pair(V2, V1);
                }

                hessianSparsityPattern->push_back(variablePair);
            }
        }
    }

    for(auto& T : this->signomialTerms)
    {
        if(T->coefficient == 0)
            continue;

        for(auto& E1 : T->elements)
        {
            for(auto& E2 : T->elements)
            {
                std::pair<VariablePtr, VariablePtr> variablePair;

                if(E1->variable->getIndex() < E2->variable->getIndex())
                    variablePair = std::make_pair(E1->variable, E2->variable);
                else
                {
                    variablePair = std::make_pair(E2->variable, E1->variable);
                }

                hessianSparsityPattern->push_back(variablePair);
            }
        }
    }

    if(this->properties.hasNonlinearExpression)
    {
        if(auto sharedOwnerProblem = ownerProblem.lock())
        {
            CppAD::sparse_rc<std::vector<size_t>> pattern;
            if(variablesInNonlinearExpression.size() <= 10)
            {
                // Any Hessian entry must involve two variables from this expression. For small supports, a
                // conservative pattern is cheaper than another sweep over the shared AD tape.
                const size_t count = variablesInNonlinearExpression.size();
                const size_t dimension = sharedOwnerProblem->properties.numberOfVariablesInNonlinearExpressions;
                pattern.resize(dimension, dimension, count * count);

                size_t entry = 0;
                for(auto& rowVariable : variablesInNonlinearExpression)
                    for(auto& columnVariable : variablesInNonlinearExpression)
                        pattern.set(entry++, rowVariable->properties.nonlinearVariableIndex,
                            columnVariable->properties.nonlinearVariableIndex);
            }
            else
            {
                // For larger expressions, avoid storing the square of the number of variables as possible entries.
                auto nonlinearVariablesInExpressionMap
                    = std::vector<bool>(sharedOwnerProblem->properties.numberOfVariablesInNonlinearExpressions, true);
                auto nonlinearFunctionMap
                    = std::vector<bool>(sharedOwnerProblem->properties.numberOfNonlinearExpressions, false);
                nonlinearFunctionMap[this->nonlinearExpressionIndex] = true;

                sharedOwnerProblem->ADFunctions.for_hes_sparsity(
                    nonlinearVariablesInExpressionMap, nonlinearFunctionMap, false, pattern);
            }

            nonlinearHessianSparsityPattern = pattern;

            const std::vector<size_t>& rowIndices(nonlinearHessianSparsityPattern.row());
            const std::vector<size_t>& colIndices(nonlinearHessianSparsityPattern.col());

            // The nonlinear variable index of a variable is its position in the problem's list of variables in
            // nonlinear expressions
            for(size_t i = 0; i < nonlinearHessianSparsityPattern.nnz(); i++)
            {
                assert(rowIndices[i] < sharedOwnerProblem->nonlinearExpressionVariables.size());
                assert(colIndices[i] < sharedOwnerProblem->nonlinearExpressionVariables.size());

                auto& V1 = sharedOwnerProblem->nonlinearExpressionVariables[rowIndices[i]];
                auto& V2 = sharedOwnerProblem->nonlinearExpressionVariables[colIndices[i]];

                hessianSparsityPattern->push_back(
                    (V1->getIndex() < V2->getIndex()) ? std::make_pair(V1, V2) : std::make_pair(V2, V1));
            }
        }
    }

    nonlinearHessianSparsityMapGenerated = true;
}

bool NonlinearConstraint::isFulfilled(const VectorDouble& point) { return NumericConstraint::isFulfilled(point); }

void NonlinearConstraint::takeOwnership(const ProblemPtr& owner)
{
    QuadraticConstraint::takeOwnership(owner);
    monomialTerms.takeOwnership(owner);
    signomialTerms.takeOwnership(owner);
    if(nonlinearExpression != nullptr)
        nonlinearExpression->takeOwnership(owner);
}

std::shared_ptr<NumericConstraint> NonlinearConstraint::getPointer()
{
    return std::dynamic_pointer_cast<NumericConstraint>(shared_from_this());
}

void NonlinearConstraint::updateConvexityReason()
{
    properties.convexityReason.clear();

    if(!isConvexityReasonNeeded(ownerProblem))
        return;

    FunctionConvexityReason reason(ownerProblem);
    reason.addQuadraticTerms(quadraticTerms);
    reason.addNonlinearParts(monomialTerms, signomialTerms, nonlinearExpression);
    setConvexityReason(reason);
}

void NonlinearConstraint::updateProperties()
{
    QuadraticConstraint::updateProperties();

    properties.classification = E_ConstraintClassification::Nonlinear;

    // The function convexity has then already been set by QuadraticConstraint::updateProperties()
    bool isFunctionConvexityUserSpecified = properties.userFunctionConvexity != E_Convexity::NotSet;

    variablesInNonlinearExpression.clear();

    if(nonlinearExpression != nullptr)
    {
        properties.hasNonlinearExpression = true;

        nonlinearExpression->appendNonlinearVariables(variablesInNonlinearExpression);

        assert(variablesInNonlinearExpression.size() > 0
            || nonlinearExpression->getType() == E_NonlinearExpressionTypes::Constant
            || nonlinearExpression->getBounds().l() == nonlinearExpression->getBounds().u());

        if(!isFunctionConvexityUserSpecified)
        {
            try
            {
                auto convexity = nonlinearExpression->getConvexity();
                properties.functionConvexity = Utilities::combineConvexity(convexity, properties.functionConvexity);
            }
            catch(const IntervalError&)
            {
                properties.functionConvexity = E_Convexity::Unknown;
            }
        }
    }
    else
    {
        assert(variablesInNonlinearExpression.size() == 0);
        properties.hasNonlinearExpression = false;
    }

    // The variables are collected again, and found through a set instead of by searching the ones collected so far
    variablesInMonomialTerms.clear();
    variablesInSignomialTerms.clear();

    std::set<Variable*> collectedMonomialVariables;
    std::set<Variable*> collectedSignomialVariables;

    if(monomialTerms.size() > 0)
    {
        properties.hasMonomialTerms = true;
        properties.classification = E_ConstraintClassification::Nonlinear;

        for(auto& T : monomialTerms)
        {
            for(auto& V : T->variables)
            {
                if(collectedMonomialVariables.insert(V.get()).second)
                    variablesInMonomialTerms.push_back(V);
            }
        }

        if(!isFunctionConvexityUserSpecified)
        {
            auto convexity = monomialTerms.getConvexity();
            properties.functionConvexity = Utilities::combineConvexity(convexity, properties.functionConvexity);
        }
    }
    else
    {
        properties.hasMonomialTerms = false;
    }

    if(signomialTerms.size() > 0)
    {
        properties.hasSignomialTerms = true;
        properties.classification = E_ConstraintClassification::Nonlinear;

        for(auto& T : signomialTerms)
        {
            for(auto& E : T->elements)
            {
                if(collectedSignomialVariables.insert(E->variable.get()).second)
                    variablesInSignomialTerms.push_back(E->variable);
            }
        }

        if(!isFunctionConvexityUserSpecified)
        {
            auto convexity = signomialTerms.getConvexity();
            properties.functionConvexity = Utilities::combineConvexity(convexity, properties.functionConvexity);
        }
    }
    else
    {
        properties.hasSignomialTerms = false;
    }

    updateConvexityFromBounds();

    updateConvexityReason();

    if(properties.hasMonomialTerms)
        properties.monotonicity
            = Utilities::combineMonotonicity(properties.monotonicity, monomialTerms.getMonotonicity());

    if(properties.hasSignomialTerms)
        properties.monotonicity
            = Utilities::combineMonotonicity(properties.monotonicity, signomialTerms.getMonotonicity());

    if(properties.hasNonlinearExpression)
        properties.monotonicity
            = Utilities::combineMonotonicity(properties.monotonicity, nonlinearExpression->getMonotonicity());

    std::sort(variablesInNonlinearExpression.begin(), variablesInNonlinearExpression.end(),
        [](const VariablePtr& variableOne, const VariablePtr& variableTwo)
        { return (variableOne->getIndex() < variableTwo->getIndex()); });
}

std::ostream& operator<<(std::ostream& stream, NumericConstraintPtr constraint)
{
    stream << *constraint;
    return stream;
}

std::ostream& operator<<(std::ostream& stream, LinearConstraintPtr constraint)
{
    stream << *constraint;
    return stream;
}

std::ostream& LinearConstraint::print(std::ostream& stream) const
{
    if(valueLHS > SHOT_DBL_MIN && valueLHS != valueRHS)
        stream << valueLHS << " <= ";

    if(linearTerms.size() > 0)
        stream << linearTerms;

    if(constant > 0)
        stream << " +" << constant;

    if(constant < 0)
        stream << ' ' << constant;

    if(valueLHS == valueRHS)
        stream << " = " << valueRHS;
    else if(valueRHS < SHOT_DBL_MAX)
        stream << " <= " << valueRHS;

    return stream;
}

std::ostream& operator<<(std::ostream& stream, QuadraticConstraintPtr constraint)
{
    stream << *constraint;
    return stream;
}

std::ostream& QuadraticConstraint::print(std::ostream& stream) const
{
    if(valueLHS > SHOT_DBL_MIN && valueLHS != valueRHS)
        stream << valueLHS << " <= ";

    if(linearTerms.size() > 0)
        stream << linearTerms;

    if(quadraticTerms.size() > 0)
        stream << quadraticTerms;

    if(constant > 0)
        stream << " +" << constant;

    if(constant < 0)
        stream << ' ' << constant;

    if(valueLHS == valueRHS)
        stream << " = " << valueRHS;
    else if(valueRHS < SHOT_DBL_MAX)
        stream << " <= " << valueRHS;

    return stream;
}

std::ostream& operator<<(std::ostream& stream, NonlinearConstraintPtr constraint)
{
    stream << *constraint;
    return stream;
}

std::ostream& NonlinearConstraint::print(std::ostream& stream) const
{
    if(valueLHS > SHOT_DBL_MIN && valueLHS != valueRHS)
        stream << valueLHS << " <= ";

    if(linearTerms.size() > 0)
        stream << linearTerms;

    if(quadraticTerms.size() > 0)
        stream << quadraticTerms;

    if(monomialTerms.size() > 0)
        stream << monomialTerms;

    if(signomialTerms.size() > 0)
        stream << signomialTerms;

    if(nonlinearExpression != nullptr)
        stream << " +(" << nonlinearExpression << ')';

    if(constant > 0)
        stream << " +" << constant;

    if(constant < 0)
        stream << ' ' << constant;

    if(valueLHS == valueRHS)
        stream << " = " << valueRHS;
    else if(valueRHS < SHOT_DBL_MAX)
        stream << " <= " << valueRHS;

    return stream;
}
} // namespace SHOT
