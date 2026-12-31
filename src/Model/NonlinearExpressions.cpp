/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "NonlinearExpressions.h"

#include <cmath>
#include <numeric>
#include <unordered_set>

namespace SHOT
{
std::optional<std::tuple<double, VariablePtr, double>> ExpressionSum::getAsLinearTermPlusConstant()
{
    std::optional<std::tuple<double, VariablePtr, double>> result;

    if(getNumberOfChildren() > 2)
        return (result);

    double constant = 0.0;
    double coefficient = 1.0;
    VariablePtr variable;

    for(auto& C : children)
    {
        if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            constant += std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Variable)
        {
            if(variable)
                return (result);

            variable = std::dynamic_pointer_cast<ExpressionVariable>(C)->variable;
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Product && C->getNumberOfChildren() == 2)
        {
            if(variable)
                return (result);

            auto product = std::dynamic_pointer_cast<ExpressionProduct>(C);

            if(product->children[0]->getType() == E_NonlinearExpressionTypes::Constant
                && product->children[1]->getType() == E_NonlinearExpressionTypes::Variable)
            {
                coefficient = std::dynamic_pointer_cast<ExpressionConstant>(product->children[0])->constant;
                variable = std::dynamic_pointer_cast<ExpressionVariable>(product->children[1])->variable;
            }
            else if(product->children[1]->getType() == E_NonlinearExpressionTypes::Constant
                && product->children[0]->getType() == E_NonlinearExpressionTypes::Variable)
            {
                coefficient = std::dynamic_pointer_cast<ExpressionConstant>(product->children[1])->constant;
                variable = std::dynamic_pointer_cast<ExpressionVariable>(product->children[0])->variable;
            }
            else
            {
                return (result);
            }
        }
        else
        {
            return (result);
        }
    }

    if(variable)
        result = std::make_tuple(coefficient, variable, constant);

    return (result);
}

namespace
{
    // Checks whether the expression is an affine function of the scaled variables x/s, where s = linearCoefficient *
    // linearVariable + constant is the linear factor of the perspective, i.e. whether s times the expression is linear
    bool isAffineInPerspectiveVariables(const NonlinearExpressionPtr& expression, double linearCoefficient,
        const VariablePtr& linearVariable, double constant)
    {
        switch(expression->getType())
        {
        case E_NonlinearExpressionTypes::Constant:
            return (true);

        case E_NonlinearExpressionTypes::Divide:
        {
            auto divide = std::dynamic_pointer_cast<ExpressionDivide>(expression);
            auto nominator = divide->firstChild;
            auto denominator = divide->secondChild;

            if(nominator->getType() != E_NonlinearExpressionTypes::Variable
                && !(nominator->getType() == E_NonlinearExpressionTypes::Product
                    && std::dynamic_pointer_cast<ExpressionProduct>(nominator)->isLinearTerm()))
                return (false);

            auto linearTermAndConstant = getAsLinearTermPlusConstant(denominator);

            return (linearTermAndConstant && std::get<0>(*linearTermAndConstant) == linearCoefficient
                && std::get<1>(*linearTermAndConstant) == linearVariable
                && std::get<2>(*linearTermAndConstant) == constant);
        }

        case E_NonlinearExpressionTypes::Negate:
            return (isAffineInPerspectiveVariables(std::dynamic_pointer_cast<ExpressionNegate>(expression)->child,
                linearCoefficient, linearVariable, constant));

        case E_NonlinearExpressionTypes::Product:
        {
            if(expression->getNumberOfChildren() != 2)
                return (false);

            auto product = std::dynamic_pointer_cast<ExpressionProduct>(expression);

            if(product->children[0]->getType() == E_NonlinearExpressionTypes::Constant)
                return (
                    isAffineInPerspectiveVariables(product->children[1], linearCoefficient, linearVariable, constant));

            if(product->children[1]->getType() == E_NonlinearExpressionTypes::Constant)
                return (
                    isAffineInPerspectiveVariables(product->children[0], linearCoefficient, linearVariable, constant));

            return (false);
        }

        case E_NonlinearExpressionTypes::Sum:
        {
            for(auto& C : std::dynamic_pointer_cast<ExpressionSum>(expression)->children)
            {
                if(!isAffineInPerspectiveVariables(C, linearCoefficient, linearVariable, constant))
                    return (false);
            }

            return (true);
        }

        default:
            return (false);
        }
    }

    // Checks whether s times the expression is convex (sign > 0) or concave (sign < 0), where s is the linear factor of
    // the perspective. This holds if the expression is a convex (concave) function of the scaled variables x/s.
    bool isPerspectiveConvex(const NonlinearExpressionPtr& expression, double sign, double linearCoefficient,
        const VariablePtr& linearVariable, double constant)
    {
        if(isAffineInPerspectiveVariables(expression, linearCoefficient, linearVariable, constant))
            return (true);

        switch(expression->getType())
        {
        case E_NonlinearExpressionTypes::Variable:
        {
            // s * y = constant * y + linearCoefficient * y^2 if y is the variable in the linear factor
            if(std::dynamic_pointer_cast<ExpressionVariable>(expression)->variable != linearVariable)
                return (false);

            return (sign * linearCoefficient >= 0);
        }

        case E_NonlinearExpressionTypes::Negate:
            return (isPerspectiveConvex(std::dynamic_pointer_cast<ExpressionNegate>(expression)->child, -sign,
                linearCoefficient, linearVariable, constant));

        case E_NonlinearExpressionTypes::Product:
        {
            if(expression->getNumberOfChildren() != 2)
                return (false);

            auto product = std::dynamic_pointer_cast<ExpressionProduct>(expression);

            for(int i = 0; i < 2; i++)
            {
                if(product->children[i]->getType() != E_NonlinearExpressionTypes::Constant)
                    continue;

                double factor = std::dynamic_pointer_cast<ExpressionConstant>(product->children[i])->constant;

                if(factor == 0.0)
                    return (true);

                return (isPerspectiveConvex(
                    product->children[1 - i], factor > 0 ? sign : -sign, linearCoefficient, linearVariable, constant));
            }

            return (false);
        }

        case E_NonlinearExpressionTypes::Sum:
        {
            for(auto& C : std::dynamic_pointer_cast<ExpressionSum>(expression)->children)
            {
                if(!isPerspectiveConvex(C, sign, linearCoefficient, linearVariable, constant))
                    return (false);
            }

            return (true);
        }

        case E_NonlinearExpressionTypes::Square:
            return (sign > 0
                && isAffineInPerspectiveVariables(std::dynamic_pointer_cast<ExpressionSquare>(expression)->child,
                    linearCoefficient, linearVariable, constant));

        case E_NonlinearExpressionTypes::Log:
            return (sign < 0
                && isAffineInPerspectiveVariables(std::dynamic_pointer_cast<ExpressionLog>(expression)->child,
                    linearCoefficient, linearVariable, constant));

        // s * exp(x/s) <= w is the exponential cone
        case E_NonlinearExpressionTypes::Exp:
            return (sign > 0
                && isAffineInPerspectiveVariables(std::dynamic_pointer_cast<ExpressionExp>(expression)->child,
                    linearCoefficient, linearVariable, constant));

        default:
            return (false);
        }
    }
} // namespace

bool checkPerspectiveConvexity(NonlinearExpressionPtr expression, double linearCoefficient, VariablePtr linearVariable,
    double constant, double sign)
{
    return (isPerspectiveConvex(expression, sign, linearCoefficient, linearVariable, constant));
}

E_Convexity getAffineTimesLogConvexity(const NonlinearExpressionPtr& factor, const NonlinearExpressionPtr& logArgument)
{
    auto factorParts = getAffineParts(factor);

    if(!factorParts || factorParts->linear.empty())
        return (E_Convexity::Unknown);

    // (a, b) if the expression is a + b*u for the affine factor u
    auto getOffsetAndRatio = [&](const NonlinearExpressionPtr& expression) -> std::optional<std::pair<double, double>>
    {
        auto parts = getAffineParts(expression);

        if(!parts || parts->linear.size() != factorParts->linear.size())
            return (std::nullopt);

        double ratio = parts->linear.begin()->second.second / factorParts->linear.begin()->second.second;

        for(auto it = parts->linear.begin(), factorIt = factorParts->linear.begin(); it != parts->linear.end();
            ++it, ++factorIt)
        {
            if(it->first != factorIt->first
                || std::abs(it->second.second - ratio * factorIt->second.second) > 1e-12 * std::abs(it->second.second))
                return (std::nullopt);
        }

        double offset = parts->constant - ratio * factorParts->constant;

        if(std::abs(offset) <= 1e-12 * std::max(1.0, std::abs(parts->constant)))
            offset = 0.0;

        return (std::make_pair(offset, ratio));
    };

    if(logArgument->getType() == E_NonlinearExpressionTypes::Divide)
    {
        auto quotient = std::dynamic_pointer_cast<ExpressionDivide>(logArgument);

        // u * log(g/c) = u * log(g) - log(c) * u for a positive constant c
        if(quotient->secondChild->getType() == E_NonlinearExpressionTypes::Constant
            && std::dynamic_pointer_cast<ExpressionConstant>(quotient->secondChild)->constant > 0)
            return (getAffineTimesLogConvexity(factor, quotient->firstChild));

        // The relative entropy u * log(u/h) is convex and u * log(h/u) = -u * log(u/h) concave for u >= 0 and a
        // nonnegative affine function h, since (u, w) -> u * log(u/w) is jointly convex
        auto isPositiveMultiple = [&](const NonlinearExpressionPtr& expression)
        {
            auto offsetAndRatio = getOffsetAndRatio(expression);
            return (offsetAndRatio && offsetAndRatio->first == 0.0 && offsetAndRatio->second > 0);
        };

        auto isNonnegativeAffine = [](const NonlinearExpressionPtr& expression)
        {
            auto bounds = expression->getBounds();
            return (expression->getConvexity() == E_Convexity::Linear && bounds.l() >= 0 && bounds.u() > 0);
        };

        if(factor->getBounds().l() >= 0)
        {
            if(isPositiveMultiple(quotient->firstChild) && isNonnegativeAffine(quotient->secondChild))
                return (E_Convexity::Convex);

            if(isPositiveMultiple(quotient->secondChild) && isNonnegativeAffine(quotient->firstChild))
                return (E_Convexity::Concave);
        }
    }

    // u * log(a + b*u) with a >= 0; then a + bu > 0 gives 2a + bu > 0
    if(auto offsetAndRatio = getOffsetAndRatio(logArgument);
        offsetAndRatio && offsetAndRatio->first >= 0 && offsetAndRatio->second != 0.0)
        return (offsetAndRatio->second > 0 ? E_Convexity::Convex : E_Convexity::Concave);

    return (E_Convexity::Unknown);
}

std::optional<double> getConcavePowerProductDegree(const NonlinearExpressions& factors)
{
    double totalDegree = 0.0;

    for(auto& C : factors)
    {
        if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            if(std::dynamic_pointer_cast<ExpressionConstant>(C)->constant > 0)
                continue;

            return (std::nullopt);
        }

        auto childDegree = getConcavePowerProductDegree(C);

        if(!childDegree)
            return (std::nullopt);

        totalDegree += *childDegree;
    }

    if(totalDegree > 0)
        return (totalDegree);

    return (std::nullopt);
}

std::optional<double> getConcavePowerProductDegree(const NonlinearExpressionPtr& expression)
{
    std::optional<double> degree;

    // Whether the factors of a product or the base of a power were checked, which then decides the result, so that the
    // convexity of the expression itself, which checks them again, is not needed
    bool areFactorsChecked = true;

    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Product:
        degree = getConcavePowerProductDegree(std::dynamic_pointer_cast<ExpressionProduct>(expression)->children);
        break;

    case E_NonlinearExpressionTypes::Square:
    {
        if(auto childDegree
            = getConcavePowerProductDegree(std::dynamic_pointer_cast<ExpressionSquare>(expression)->child))
            degree = 2.0 * *childDegree;

        break;
    }

    case E_NonlinearExpressionTypes::SquareRoot:
    {
        if(auto childDegree
            = getConcavePowerProductDegree(std::dynamic_pointer_cast<ExpressionSquareRoot>(expression)->child))
            degree = 0.5 * *childDegree;

        break;
    }

    case E_NonlinearExpressionTypes::Power:
    {
        auto power = std::dynamic_pointer_cast<ExpressionPower>(expression);

        if(power->secondChild->getType() != E_NonlinearExpressionTypes::Constant)
        {
            areFactorsChecked = false;
            break;
        }

        double exponent = std::dynamic_pointer_cast<ExpressionConstant>(power->secondChild)->constant;

        if(exponent <= 0)
            break;

        if(auto childDegree = getConcavePowerProductDegree(power->firstChild))
            degree = exponent * *childDegree;

        break;
    }

    default:
        areFactorsChecked = false;
        break;
    }

    if(degree || areFactorsChecked)
        return (degree);

    // A nonnegative concave function, which may reach zero, but which is not identically zero
    auto convexity = expression->getConvexity();
    auto bounds = expression->getBounds();

    if((convexity == E_Convexity::Linear || convexity == E_Convexity::Concave) && bounds.l() >= 0 && bounds.u() > 0)
        return (1.0);

    return (std::nullopt);
}

NonlinearExpressions getChildren(const NonlinearExpressionPtr& expression)
{
    if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
        return (NonlinearExpressions { unary->child });

    if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        return (NonlinearExpressions { binary->firstChild, binary->secondChild });

    if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        return (general->children);

    return (NonlinearExpressions());
}

namespace
{
    std::optional<std::pair<NonlinearExpressionPtr, double>> getAsPowerWithConstantExponent(
        const NonlinearExpressionPtr& expression)
    {
        switch(expression->getType())
        {
        case E_NonlinearExpressionTypes::Square:
            return (std::make_pair(std::static_pointer_cast<ExpressionUnary>(expression)->child, 2.0));

        case E_NonlinearExpressionTypes::SquareRoot:
            return (std::make_pair(std::static_pointer_cast<ExpressionUnary>(expression)->child, 0.5));

        case E_NonlinearExpressionTypes::Power:
        {
            auto power = std::static_pointer_cast<ExpressionBinary>(expression);

            if(power->secondChild->getType() == E_NonlinearExpressionTypes::Constant)
            {
                return (std::make_pair(
                    power->firstChild, std::static_pointer_cast<ExpressionConstant>(power->secondChild)->constant));
            }

            return (std::nullopt);
        }

        default:
            return (std::nullopt);
        }
    }
} // namespace

std::optional<double> getHomogeneityDegree(const NonlinearExpressionPtr& expression)
{
    if(expression->getType() == E_NonlinearExpressionTypes::Constant)
        return (0.0);

    if(expression->getType() == E_NonlinearExpressionTypes::Variable)
        return (1.0);

    if(auto power = getAsPowerWithConstantExponent(expression))
    {
        auto degree = getHomogeneityDegree(power->first);
        return (degree ? std::make_optional(power->second * *degree) : std::nullopt);
    }

    VectorDouble degrees;

    for(auto& C : getChildren(expression))
    {
        auto degree = getHomogeneityDegree(C);

        if(!degree)
            return (std::nullopt);

        degrees.push_back(*degree);
    }

    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Negate:
    case E_NonlinearExpressionTypes::Abs:
        return (degrees[0]);

    case E_NonlinearExpressionTypes::Invert:
        return (-degrees[0]);

    case E_NonlinearExpressionTypes::SignPower:
        return (std::static_pointer_cast<ExpressionSignPower>(expression)->exponent * degrees[0]);

    case E_NonlinearExpressionTypes::Divide:
        return (degrees[0] - degrees[1]);

    case E_NonlinearExpressionTypes::Product:
        return (std::accumulate(degrees.begin(), degrees.end(), 0.0));

    case E_NonlinearExpressionTypes::Sum:
        for(double degree : degrees)
        {
            if(std::abs(degree - degrees[0]) > homogeneityDegreeTolerance)
                return (std::nullopt);
        }

        return (degrees.empty() ? std::nullopt : std::make_optional(degrees[0]));

    default:
        // Any function of operands that do not change with t, e.g., log(x/y)
        for(double degree : degrees)
        {
            if(std::abs(degree) > homogeneityDegreeTolerance)
                return (std::nullopt);
        }

        return (0.0);
    }
}

std::optional<double> getInversePowerProductDegree(const NonlinearExpressionPtr& expression)
{
    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Constant:
    {
        if(std::dynamic_pointer_cast<ExpressionConstant>(expression)->constant > 0)
            return (0.0);

        return (std::nullopt);
    }

    case E_NonlinearExpressionTypes::Product:
    {
        double totalDegree = 0.0;

        for(auto& C : std::dynamic_pointer_cast<ExpressionProduct>(expression)->children)
        {
            auto childDegree = getInversePowerProductDegree(C);

            if(!childDegree)
                return (std::nullopt);

            totalDegree += *childDegree;
        }

        return (totalDegree);
    }

    case E_NonlinearExpressionTypes::Invert:
        return (getConcavePowerProductDegree(std::dynamic_pointer_cast<ExpressionInvert>(expression)->child));

    case E_NonlinearExpressionTypes::Divide:
    {
        auto quotient = std::dynamic_pointer_cast<ExpressionDivide>(expression);
        auto numeratorDegree = getInversePowerProductDegree(quotient->firstChild);

        if(!numeratorDegree)
            return (std::nullopt);

        if(auto denominatorDegree = getConcavePowerProductDegree(quotient->secondChild))
            return (*numeratorDegree + *denominatorDegree);

        return (std::nullopt);
    }

    case E_NonlinearExpressionTypes::Power:
    {
        auto power = std::dynamic_pointer_cast<ExpressionPower>(expression);

        if(power->secondChild->getType() != E_NonlinearExpressionTypes::Constant)
            return (std::nullopt);

        double exponent = std::dynamic_pointer_cast<ExpressionConstant>(power->secondChild)->constant;

        if(exponent >= 0)
            return (std::nullopt);

        if(auto childDegree = getConcavePowerProductDegree(power->firstChild))
            return (-exponent * *childDegree);

        return (std::nullopt);
    }

    default:
        return (std::nullopt);
    }
}

std::optional<std::tuple<double, VariablePtr, double>> getAsLinearTermPlusConstant(
    const NonlinearExpressionPtr& expression)
{
    if(expression->getType() == E_NonlinearExpressionTypes::Variable)
        return (std::make_tuple(1.0, std::dynamic_pointer_cast<ExpressionVariable>(expression)->variable, 0.0));

    if(expression->getType() == E_NonlinearExpressionTypes::Sum)
        return (std::dynamic_pointer_cast<ExpressionSum>(expression)->getAsLinearTermPlusConstant());

    return (std::nullopt);
}
namespace
{
    // Moves a child that is destroyed with its parent, i.e., one that is not shared, and has children of its own to
    // the stack, so that it is destroyed there after its own children have been moved
    void moveToRelease(NonlinearExpressionPtr& child, std::vector<NonlinearExpressionPtr>& stack)
    {
        if(child && child.use_count() == 1 && child->getNumberOfChildren() > 0)
            stack.push_back(std::move(child));
    }

    void releaseStack(std::vector<NonlinearExpressionPtr>& stack)
    {
        while(!stack.empty())
        {
            auto expression = std::move(stack.back());
            stack.pop_back();

            if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
            {
                moveToRelease(unary->child, stack);
            }
            else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
            {
                moveToRelease(binary->firstChild, stack);
                moveToRelease(binary->secondChild, stack);
            }
            else if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
            {
                for(auto& C : general->children)
                    moveToRelease(C, stack);
            }
        }
    }

    // A node of the expression being flattened, with the operands it is rebuilt from: the terms or factors of a sum or
    // product, with those of nested sums or products, respectively, or the children of other nodes
    struct FlatteningNode
    {
        NonlinearExpressionPtr expression;
        NonlinearExpressions operands;
        NonlinearExpressions flattenedOperands;
        bool isChanged = false;
    };

    FlatteningNode createFlatteningNode(const NonlinearExpressionPtr& expression)
    {
        FlatteningNode node;
        node.expression = expression;

        auto type = expression->getType();

        if(type == E_NonlinearExpressionTypes::Sum || type == E_NonlinearExpressionTypes::Product)
        {
            // The operands are collected in order, with a stack of the expressions left to visit in reverse order
            std::vector<NonlinearExpressionPtr> remaining;

            auto pushChildren = [&remaining](const NonlinearExpressionPtr& general)
            {
                auto& children = std::static_pointer_cast<ExpressionGeneral>(general)->children;

                for(size_t i = children.size(); i > 0; i--)
                    remaining.push_back(children[i - 1]);
            };

            pushChildren(expression);

            while(!remaining.empty())
            {
                auto operand = std::move(remaining.back());
                remaining.pop_back();

                if(operand->getType() == type)
                {
                    pushChildren(operand);
                    node.isChanged = true;
                }
                else
                {
                    node.operands.push_back(operand);
                }
            }
        }
        else if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
        {
            node.operands.push_back(unary->child);
        }
        else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        {
            node.operands.push_back(binary->firstChild);
            node.operands.push_back(binary->secondChild);
        }

        node.flattenedOperands.reserve(node.operands.size());
        return (node);
    }

    template <typename Unary> NonlinearExpressionPtr createUnary(const NonlinearExpressions& operands)
    {
        return (std::make_shared<Unary>(operands[0]));
    }

    NonlinearExpressionPtr createFlattenedExpression(FlatteningNode& node)
    {
        for(size_t i = 0; i < node.operands.size() && !node.isChanged; i++)
            node.isChanged = (node.flattenedOperands[i] != node.operands[i]);

        if(!node.isChanged)
            return (node.expression);

        auto& operands = node.flattenedOperands;

        switch(node.expression->getType())
        {
        case E_NonlinearExpressionTypes::Sum:
            return (std::make_shared<ExpressionSum>(operands));
        case E_NonlinearExpressionTypes::Product:
            return (std::make_shared<ExpressionProduct>(operands));
        case E_NonlinearExpressionTypes::Divide:
            return (std::make_shared<ExpressionDivide>(operands[0], operands[1]));
        case E_NonlinearExpressionTypes::Power:
            return (std::make_shared<ExpressionPower>(operands[0], operands[1]));
        case E_NonlinearExpressionTypes::SignPower:
            return (std::make_shared<ExpressionSignPower>(
                operands[0], std::static_pointer_cast<ExpressionSignPower>(node.expression)->exponent));
        case E_NonlinearExpressionTypes::Negate:
            return (createUnary<ExpressionNegate>(operands));
        case E_NonlinearExpressionTypes::Invert:
            return (createUnary<ExpressionInvert>(operands));
        case E_NonlinearExpressionTypes::SquareRoot:
            return (createUnary<ExpressionSquareRoot>(operands));
        case E_NonlinearExpressionTypes::Log:
            return (createUnary<ExpressionLog>(operands));
        case E_NonlinearExpressionTypes::Exp:
            return (createUnary<ExpressionExp>(operands));
        case E_NonlinearExpressionTypes::Square:
            return (createUnary<ExpressionSquare>(operands));
        case E_NonlinearExpressionTypes::Cos:
            return (createUnary<ExpressionCos>(operands));
        case E_NonlinearExpressionTypes::Sin:
            return (createUnary<ExpressionSin>(operands));
        case E_NonlinearExpressionTypes::Tan:
            return (createUnary<ExpressionTan>(operands));
        case E_NonlinearExpressionTypes::ArcCos:
            return (createUnary<ExpressionArcCos>(operands));
        case E_NonlinearExpressionTypes::ArcSin:
            return (createUnary<ExpressionArcSin>(operands));
        case E_NonlinearExpressionTypes::ArcTan:
            return (createUnary<ExpressionArcTan>(operands));
        case E_NonlinearExpressionTypes::Abs:
            return (createUnary<ExpressionAbs>(operands));
        case E_NonlinearExpressionTypes::ErrorFunction:
            return (createUnary<ExpressionErrorFunction>(operands));
        case E_NonlinearExpressionTypes::Sinh:
            return (createUnary<ExpressionSinh>(operands));
        case E_NonlinearExpressionTypes::Cosh:
            return (createUnary<ExpressionCosh>(operands));
        case E_NonlinearExpressionTypes::Tanh:
            return (createUnary<ExpressionTanh>(operands));
        case E_NonlinearExpressionTypes::Constant:
        case E_NonlinearExpressionTypes::Variable:
            break;
        }

        return (node.expression);
    }
} // namespace

void NonlinearExpression::appendNonlinearVariables(Variables& nonlinearVariables)
{
    Variables collectedVariables;
    collectNonlinearVariables(collectedVariables);

    if(collectedVariables.size() == 0)
        return;

    std::unordered_set<VariablePtr> appendedVariables(nonlinearVariables.begin(), nonlinearVariables.end());

    for(auto& V : collectedVariables)
    {
        if(appendedVariables.insert(V).second)
            nonlinearVariables.push_back(V);
    }
}

void releaseChildren(NonlinearExpressionPtr& child)
{
    std::vector<NonlinearExpressionPtr> stack;
    moveToRelease(child, stack);
    releaseStack(stack);
}

void releaseChildren(NonlinearExpressions& children)
{
    std::vector<NonlinearExpressionPtr> stack;

    for(auto& C : children)
        moveToRelease(C, stack);

    releaseStack(stack);
}

NonlinearExpressionPtr flattenNestedSumsAndProducts(const NonlinearExpressionPtr& expression)
{
    if(!expression || expression->getNumberOfChildren() == 0)
        return (expression);

    std::vector<FlatteningNode> stack;
    stack.push_back(createFlatteningNode(expression));

    while(true)
    {
        auto& node = stack.back();

        if(node.flattenedOperands.size() < node.operands.size())
        {
            auto operand = node.operands[node.flattenedOperands.size()];

            if(operand->getNumberOfChildren() == 0)
                node.flattenedOperands.push_back(operand);
            else
                stack.push_back(createFlatteningNode(operand));

            continue;
        }

        auto flattened = createFlattenedExpression(node);
        stack.pop_back();

        if(stack.empty())
            return (flattened);

        stack.back().flattenedOperands.push_back(flattened);
    }
}

bool isStructurallyEqual(const NonlinearExpressionPtr& first, const NonlinearExpressionPtr& second)
{
    if(first == second)
        return (true);

    if(!first || !second || first->getType() != second->getType())
        return (false);

    if(auto constant = std::dynamic_pointer_cast<ExpressionConstant>(first))
        return (constant->constant == std::static_pointer_cast<ExpressionConstant>(second)->constant);

    if(auto variable = std::dynamic_pointer_cast<ExpressionVariable>(first))
        return (variable->variable == std::static_pointer_cast<ExpressionVariable>(second)->variable);

    if(auto signPower = std::dynamic_pointer_cast<ExpressionSignPower>(first))
    {
        if(signPower->exponent != std::static_pointer_cast<ExpressionSignPower>(second)->exponent)
            return (false);
    }

    if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(first))
        return (isStructurallyEqual(unary->child, std::static_pointer_cast<ExpressionUnary>(second)->child));

    if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(first))
    {
        auto otherBinary = std::static_pointer_cast<ExpressionBinary>(second);
        return (isStructurallyEqual(binary->firstChild, otherBinary->firstChild)
            && isStructurallyEqual(binary->secondChild, otherBinary->secondChild));
    }

    if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(first))
    {
        auto otherGeneral = std::dynamic_pointer_cast<ExpressionGeneral>(second);

        if(!otherGeneral || general->children.size() != otherGeneral->children.size())
            return (false);

        for(size_t i = 0; i < general->children.size(); i++)
        {
            if(!isStructurallyEqual(general->children[i], otherGeneral->children[i]))
                return (false);
        }

        return (true);
    }

    return (false);
}

std::pair<NonlinearExpressionPtr, double> splitConstantFactor(const NonlinearExpressionPtr& expression)
{
    NonlinearExpressionPtr remaining = expression;
    double factor = 1.0;

    while(remaining)
    {
        if(auto negation = std::dynamic_pointer_cast<ExpressionNegate>(remaining))
        {
            factor = -factor;
            remaining = negation->child;
            continue;
        }

        auto product = std::dynamic_pointer_cast<ExpressionProduct>(remaining);

        if(!product || product->children.size() != 2)
            break;

        auto first = std::dynamic_pointer_cast<ExpressionConstant>(product->children[0]);
        auto second = std::dynamic_pointer_cast<ExpressionConstant>(product->children[1]);

        if(first && !second)
        {
            factor *= first->constant;
            remaining = product->children[1];
        }
        else if(second && !first)
        {
            factor *= second->constant;
            remaining = product->children[0];
        }
        else
        {
            break;
        }
    }

    return { remaining, factor };
}

// The CppAD operations of the expressions are recorded in the library, also for expressions created in another
// module, e.g., a program or the Python module. On Windows, every module has its own copy of the CppAD tape
// tables, so a variable recorded by the library would be a constant to an operation recorded in another module.

FactorableFunction ExpressionConstant::getFactorableFunction() { return constant; }

FactorableFunction ExpressionVariable::getFactorableFunction() { return *(variable->factorableFunctionVariable); }

FactorableFunction ExpressionNegate::getFactorableFunction() { return (-child->getFactorableFunction()); }

FactorableFunction ExpressionInvert::getFactorableFunction() { return (1 / child->getFactorableFunction()); }

FactorableFunction ExpressionSquareRoot::getFactorableFunction() { return (sqrt(child->getFactorableFunction())); }

FactorableFunction ExpressionLog::getFactorableFunction() { return (log(child->getFactorableFunction())); }

FactorableFunction ExpressionExp::getFactorableFunction() { return (exp(child->getFactorableFunction())); }

FactorableFunction ExpressionSquare::getFactorableFunction()
{
    return (child->getFactorableFunction() * child->getFactorableFunction());
}

FactorableFunction ExpressionSin::getFactorableFunction() { return (sin(child->getFactorableFunction())); }

FactorableFunction ExpressionCos::getFactorableFunction() { return (cos(child->getFactorableFunction())); }

FactorableFunction ExpressionTan::getFactorableFunction() { return (tan(child->getFactorableFunction())); }

FactorableFunction ExpressionArcSin::getFactorableFunction() { return (asin(child->getFactorableFunction())); }

FactorableFunction ExpressionArcCos::getFactorableFunction() { return (acos(child->getFactorableFunction())); }

FactorableFunction ExpressionArcTan::getFactorableFunction() { return (atan(child->getFactorableFunction())); }

FactorableFunction ExpressionAbs::getFactorableFunction() { return (fabs(child->getFactorableFunction())); }

FactorableFunction ExpressionSinh::getFactorableFunction() { return (CppAD::sinh(child->getFactorableFunction())); }

FactorableFunction ExpressionCosh::getFactorableFunction() { return (CppAD::cosh(child->getFactorableFunction())); }

FactorableFunction ExpressionTanh::getFactorableFunction() { return (CppAD::tanh(child->getFactorableFunction())); }

FactorableFunction ExpressionErrorFunction::getFactorableFunction()
{
    return (0.5 * (1.0 + CppAD::erf(child->getFactorableFunction() / std::sqrt(2.0))));
}

FactorableFunction ExpressionSignPower::getFactorableFunction()
{
    // The function is sign(x) * |x|^c. The derivative of the power is not finite in zero, so one is added to the
    // base there, which gives the value and the derivative zero since sign(0) is zero. The conditional expression
    // only selects between constants: the sparse derivatives of CppAD (subgraph_jac_rev and the sparsity pattern
    // of the Hessian) do not follow a variable through the branches of a conditional expression, which gave
    // gradients of zero for a negative x when the branches were sign(x) * |x|^c for each sign.
    FactorableFunction x = child->getFactorableFunction();
    FactorableFunction zero = 0.0;
    FactorableFunction one = 1.0;

    FactorableFunction absoluteValue = CppAD::abs(x);
    FactorableFunction base = absoluteValue + CppAD::CondExpEq(absoluteValue, zero, one, zero);

    return (CppAD::sign(x) * CppAD::pow(base, exponent));
}

FactorableFunction ExpressionDivide::getFactorableFunction()
{
    return (firstChild->getFactorableFunction() / secondChild->getFactorableFunction());
}

FactorableFunction ExpressionPower::getFactorableFunction()
{
    // Special logic for integer powers
    if(secondChild->getType() == E_NonlinearExpressionTypes::Constant)
    {
        auto constantValue = std::dynamic_pointer_cast<ExpressionConstant>(secondChild)->constant;

        double intpart;

        if(std::modf(constantValue, &intpart) == 0.0)
        {
            int power = (int)constantValue;
            return (CppAD::pow(firstChild->getFactorableFunction(), power));
        }
    }

    return (pow(firstChild->getFactorableFunction(), secondChild->getFactorableFunction()));
}

FactorableFunction ExpressionSum::getFactorableFunction()
{
    FactorableFunction funct;

    for(auto& C : children)
    {
        funct += C->getFactorableFunction();
    }

    return (funct);
}

FactorableFunction ExpressionProduct::getFactorableFunction()
{
    FactorableFunction funct;

    std::vector<FactorableFunction> factors(children.size());

    for(size_t i = 0; i < children.size(); i++)
    {
        factors[i] = children[i]->getFactorableFunction();
    }

    funct = factors[0];

    for(size_t i = 1; i < children.size(); i++)
    {
        funct = funct * factors[i];
    }

    return (funct);
}

} // namespace SHOT
