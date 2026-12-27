/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Stefan Vigerske, GAMS Development Corp.
   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Environment.h"
#include "../Enums.h"
#include "../Structs.h"

#include "../Model/Variables.h"
#include "../Model/AuxiliaryVariables.h"
#include "../Model/Terms.h"
#include "../Model/NonlinearExpressions.h"
#include "../Model/ObjectiveFunction.h"
#include "../Model/Constraints.h"
#include "../Model/Problem.h"

#include <algorithm>
#include <map>
#include <optional>
#include <unordered_map>
#include <unordered_set>

namespace SHOT
{

// A fixed variable is replaced by its value in a copy into a destination problem, unless keepFixedVariables is set
NonlinearExpressionPtr copyNonlinearExpression(
    NonlinearExpression* expression, const ProblemPtr destination, bool keepFixedVariables = false);

// Whether the expression, or a node in it, is also referenced from elsewhere than its parent, e.g., by another
// constraint, by another node of the same expression, or by an expression object kept by the user. The expression is
// counted as shared if the pointer passed has another owner than the one holding it, so it should be the pointer
// stored in the constraint or objective, not a copy of it
bool isSharedExpression(const NonlinearExpressionPtr& expression);
NonlinearExpressionPtr copyNonlinearExpression(
    NonlinearExpression* expression, Problem* destination = nullptr, bool keepFixedVariables = false);

inline NonlinearExpressionPtr simplify(NonlinearExpressionPtr expression);

// The positions of the elements of a signomial term by their variables, for merging the elements of the same variable.
// A short list is searched linearly, and a long one, e.g., of a product of many factors, through a hash map, so that
// merging the factors of a product is linear in their number instead of quadratic.
class SignomialElementPositions
{
public:
    // The position of the element of the variable in the elements, which must only have been extended with add()
    std::optional<size_t> find(const SignomialElements& elements, const VariablePtr& variable)
    {
        if(positions.empty() && elements.size() <= maximumLinearSearch)
        {
            for(size_t i = 0; i < elements.size(); i++)
            {
                if(elements[i]->variable == variable)
                    return (i);
            }

            return (std::nullopt);
        }

        if(positions.empty())
        {
            positions.reserve(2 * elements.size());

            for(size_t i = 0; i < elements.size(); i++)
                positions.emplace(elements[i]->variable, i);
        }

        if(auto position = positions.find(variable); position != positions.end())
            return (position->second);

        return (std::nullopt);
    }

    void add(SignomialElements& elements, SignomialElementPtr element)
    {
        if(!positions.empty())
            positions.emplace(element->variable, elements.size());

        elements.push_back(std::move(element));
    }

private:
    static constexpr size_t maximumLinearSearch = 32;
    std::unordered_map<VariablePtr, size_t> positions;
};

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionConstant> expression)
{
    return (expression);
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionVariable> expression)
{
    if(expression->variable->lowerBound == expression->variable->upperBound)
        return (std::make_shared<ExpressionConstant>(expression->variable->lowerBound));

    return (expression);
}

// The product has already been simplified by its parent. Changing its coefficient directly avoids
// simplifying every factor again when a negation is distributed over a large sum of products.
inline NonlinearExpressionPtr negateSimplifiedProduct(const std::shared_ptr<ExpressionProduct>& product)
{
    if(product->children[0]->getType() == E_NonlinearExpressionTypes::Constant)
    {
        auto coefficient = std::dynamic_pointer_cast<ExpressionConstant>(product->children[0]);
        coefficient->constant *= -1.0;
        if(coefficient->constant == 1.0)
            product->children.erase(product->children.begin());
    }
    else
    {
        NonlinearExpressions children;
        children.reserve(product->children.size() + 1);
        children.add(std::make_shared<ExpressionConstant>(-1.0));
        for(auto& child : product->children)
            children.add(child);
        product->children = std::move(children);
    }

    if(product->children.size() == 1)
        return product->children[0];

    return product;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionNegate> expression)
{
    bool isCancelled = false;
    auto child = expression->child;

    while(child->getType() == E_NonlinearExpressionTypes::Negate)
    {
        child = std::dynamic_pointer_cast<ExpressionNegate>(child)->child;
        isCancelled = !isCancelled;
    }

    if(isCancelled) // Negations cancel themselves out
    {
        return (std::dynamic_pointer_cast<NonlinearExpression>(simplify(child)));
    }
    else // One negation remains
    {
        expression->child = simplify(child);

        if(expression->child->getType() == E_NonlinearExpressionTypes::Sum)
        {
            auto sum = std::dynamic_pointer_cast<ExpressionSum>(expression->child);

            for(auto& T : sum->children)
            {
                if(T->getType() == E_NonlinearExpressionTypes::Negate)
                {
                    // Negations cancel out
                    T = std::dynamic_pointer_cast<ExpressionNegate>(T)->child;
                }
                else if(T->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    std::dynamic_pointer_cast<ExpressionConstant>(T)->constant *= -1;
                }
                else if(T->getType() == E_NonlinearExpressionTypes::Product)
                {
                    T = negateSimplifiedProduct(std::dynamic_pointer_cast<ExpressionProduct>(T));
                }
                else
                {
                    T = std::make_shared<ExpressionNegate>(T);
                }
            }

            return (std::dynamic_pointer_cast<NonlinearExpression>(sum));
        }
        else if(expression->child->getType() == E_NonlinearExpressionTypes::Constant)
        {
            std::dynamic_pointer_cast<ExpressionConstant>(expression->child)->constant *= -1;

            return (expression->child);
        }
        else if(expression->child->getType() == E_NonlinearExpressionTypes::Variable)
        {
            auto variable = std::dynamic_pointer_cast<ExpressionVariable>(expression->child)->variable;

            auto product = std::make_shared<ExpressionProduct>();

            product->children.add(std::make_shared<ExpressionConstant>(-1.0));
            product->children.add(std::make_shared<ExpressionVariable>(variable));

            return (product);
        }
        else if(expression->child->getType() == E_NonlinearExpressionTypes::Product)
        {
            auto product = std::dynamic_pointer_cast<ExpressionProduct>(expression->child);
            return negateSimplifiedProduct(product);
        }

        return expression;
    }
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionInvert> expression)
{
    bool isCancelled = true;
    auto child = expression->child;

    while(child->getType() == E_NonlinearExpressionTypes::Invert)
    {
        child = std::dynamic_pointer_cast<ExpressionNegate>(child)->child;
        isCancelled = !isCancelled;
    }

    if(!isCancelled) // Invertions cancel themselves out
    {
        return (simplify(child));
    }
    else // One invertion remains
    {
        expression->child = simplify(child);

        if(expression->child->getType() == E_NonlinearExpressionTypes::Power)
        {
            auto powerChild = std::dynamic_pointer_cast<ExpressionPower>(expression->child);

            if(powerChild->secondChild->getType() == E_NonlinearExpressionTypes::Constant)
            {
                auto power = std::dynamic_pointer_cast<ExpressionConstant>(powerChild->secondChild);
                power->constant *= -1.0;

                return powerChild;
            }
        }
        else if(child->getType() == E_NonlinearExpressionTypes::Constant)
        {
            std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
                = 1.0 / std::dynamic_pointer_cast<ExpressionConstant>(child)->constant;

            return (child);
        }
    }

    return (expression);
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionSquareRoot> expression)
{
    auto child = simplify(expression->child);

    // The square root of a square is the absolute value, since the argument of the square can be negative
    if(child->getType() == E_NonlinearExpressionTypes::Square)
        return (std::make_shared<ExpressionAbs>(std::dynamic_pointer_cast<ExpressionSquare>(child)->child));

    if(child->getType() == E_NonlinearExpressionTypes::Product && child->getNumberOfChildren() == 2)
    {
        auto childrenProduct = std::dynamic_pointer_cast<ExpressionProduct>(child)->children;

        if(childrenProduct[0]->getType() == E_NonlinearExpressionTypes::Constant)
        {
            double coefficient = childrenProduct[0]->getBounds().l();

            if(coefficient != 1.0)
            {
                auto product = std::make_shared<ExpressionProduct>();
                product->children.add(std::make_shared<ExpressionConstant>(std::sqrt(coefficient)));
                product->children.add(std::make_shared<ExpressionSquareRoot>(childrenProduct[1]));
            }
            else
            {
                return (simplify(std::make_shared<ExpressionSquareRoot>(childrenProduct[1])));
            }
        }
        else if(childrenProduct[1]->getType() == E_NonlinearExpressionTypes::Constant)
        {
            double coefficient = childrenProduct[1]->getBounds().l();

            if(coefficient != 1.0)
            {
                auto product = std::make_shared<ExpressionProduct>();
                product->children.add(std::make_shared<ExpressionConstant>(std::sqrt(coefficient)));
                product->children.add(std::make_shared<ExpressionSquareRoot>(childrenProduct[0]));
            }
            else
            {
                return (simplify(std::make_shared<ExpressionSquareRoot>(childrenProduct[0])));
            }
        }
    }
    else if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::sqrt(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionSquare> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::SquareRoot)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionSquareRoot>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            *= std::dynamic_pointer_cast<ExpressionConstant>(child)->constant;
        return (child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Product)
    {
        auto childrenProduct = std::dynamic_pointer_cast<ExpressionProduct>(child)->children;

        auto product = std::make_shared<ExpressionProduct>();

        for(auto C : childrenProduct)
            product->children.add(simplify(std::make_shared<ExpressionSquare>(C)));

        return (product);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionExp> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Log)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionLog>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::exp(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionLog> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Exp)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionExp>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant
        && std::dynamic_pointer_cast<ExpressionConstant>(child)->constant == 1.0)
    {
        return (std::make_shared<ExpressionConstant>(0));
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::log(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionCos> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::ArcCos)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionArcCos>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::cos(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionArcCos> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Cos)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionCos>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::acos(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionSin> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::ArcSin)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionArcSin>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::sin(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionArcSin> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Sin)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionSin>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::asin(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionTan> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::ArcTan)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionArcTan>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::tan(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionArcTan> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Tan)
    {
        // Cancellation
        return (std::dynamic_pointer_cast<ExpressionTan>(child)->child);
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::atan(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionAbs> expression)
{
    auto child = simplify(expression->child);

    // |-e| = |e|
    if(child->getType() == E_NonlinearExpressionTypes::Negate)
        child = std::dynamic_pointer_cast<ExpressionNegate>(child)->child;

    // |c*e| = |c|*|e|, e.g., for a negation simplified to a product with -1
    if(child->getType() == E_NonlinearExpressionTypes::Product && child->getNumberOfChildren() == 2)
    {
        auto product = std::dynamic_pointer_cast<ExpressionProduct>(child);

        for(int i = 0; i < 2; i++)
        {
            if(product->children[i]->getType() != E_NonlinearExpressionTypes::Constant)
                continue;

            double coefficient
                = std::abs(std::dynamic_pointer_cast<ExpressionConstant>(product->children[i])->constant);
            auto other = std::make_shared<ExpressionAbs>(product->children[1 - i]);

            if(coefficient == 1.0)
                return (other);

            return (std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(coefficient), other));
        }
    }

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant
            = std::abs(std::dynamic_pointer_cast<ExpressionConstant>(child)->constant);

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionSinh> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        expression->child = child;
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant = expression->calculate(VectorDouble { });

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionCosh> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        expression->child = child;
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant = expression->calculate(VectorDouble { });

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionTanh> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        expression->child = child;
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant = expression->calculate(VectorDouble { });

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionErrorFunction> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        expression->child = child;
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant = expression->calculate(VectorDouble { });

        return (child);
    }

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionSignPower> expression)
{
    auto child = simplify(expression->child);

    if(child->getType() == E_NonlinearExpressionTypes::Constant)
    {
        expression->child = child;
        std::dynamic_pointer_cast<ExpressionConstant>(child)->constant = expression->calculate(VectorDouble { });

        return (child);
    }

    // The signed power with the exponent one is the base itself
    if(expression->exponent == 1.0)
        return (child);

    expression->child = child;
    return expression;
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionDivide> expression)
{
    auto firstChild = simplify(expression->firstChild);
    auto secondChild = simplify(expression->secondChild);

    bool firstChildIsConstant = false;
    bool secondChildIsConstant = false;
    double firstChildConstant = 1.0;
    double secondChildConstant = 1.0;

    if(firstChild->getType() == E_NonlinearExpressionTypes::Constant)
    {
        firstChildConstant = std::dynamic_pointer_cast<ExpressionConstant>(firstChild)->constant;
        firstChildIsConstant = true;
    }

    if(secondChild->getType() == E_NonlinearExpressionTypes::Constant)
    {
        secondChildConstant = std::dynamic_pointer_cast<ExpressionConstant>(secondChild)->constant;
        secondChildIsConstant = true;
    }

    if(firstChildIsConstant && secondChildIsConstant)
        return (std::make_shared<ExpressionConstant>(firstChildConstant / secondChildConstant));

    if(firstChildIsConstant && firstChildConstant == 1.0)
        return (std::make_shared<ExpressionInvert>(secondChild));

    if(secondChildIsConstant && secondChildConstant == 1.0)
        return (firstChild);

    if(secondChild->getType() == E_NonlinearExpressionTypes::Power)
    {
        auto child = std::dynamic_pointer_cast<ExpressionPower>(secondChild);

        if(child->firstChild->getType() == E_NonlinearExpressionTypes::Variable
            && child->secondChild->getType() == E_NonlinearExpressionTypes::Constant)
        {
            auto power = std::dynamic_pointer_cast<ExpressionConstant>(child->secondChild);
            power->constant *= -1.0;

            return (std::make_shared<ExpressionProduct>(firstChild, secondChild));
        }
    }
    else if(secondChild->getType() == E_NonlinearExpressionTypes::Square)
    {
        auto square = std::dynamic_pointer_cast<ExpressionSquare>(secondChild);

        if(square->child->getType() == E_NonlinearExpressionTypes::Variable)
        {
            return (std::make_shared<ExpressionProduct>(firstChild,
                std::make_shared<ExpressionPower>(square->child, std::make_shared<ExpressionConstant>(-2.0))));
        }
    }

    return (std::make_shared<ExpressionDivide>(firstChild, secondChild));
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionPower> expression)
{
    auto firstChild = simplify(expression->firstChild);
    auto secondChild = simplify(expression->secondChild);

    bool firstChildIsConstant = false;
    bool secondChildIsConstant = false;
    double firstChildConstant = 1.0;
    double secondChildConstant = 1.0;

    if(firstChild->getType() == E_NonlinearExpressionTypes::Constant)
    {
        firstChildConstant = std::dynamic_pointer_cast<ExpressionConstant>(firstChild)->constant;
        firstChildIsConstant = true;
    }

    if(secondChild->getType() == E_NonlinearExpressionTypes::Constant)
    {
        secondChildConstant = std::dynamic_pointer_cast<ExpressionConstant>(secondChild)->constant;
        secondChildIsConstant = true;
    }

    if(firstChildIsConstant && secondChildIsConstant)
        return (std::make_shared<ExpressionConstant>(std::pow(firstChildConstant, secondChildConstant)));

    if(firstChildIsConstant && firstChildConstant == 1.0)
        return (std::make_shared<ExpressionConstant>(1.0));

    if(firstChildIsConstant && firstChildConstant == 0.0)
        return (std::make_shared<ExpressionConstant>(0.0));

    if(firstChildIsConstant && firstChildConstant > 0.0)
    {
        // A positive constant to a variable power is the exponential function c^y = exp(log(c)*y), which bound
        // tightening and the relaxations handle
        return (simplify(std::make_shared<ExpressionExp>(std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionConstant>(std::log(firstChildConstant)), secondChild))));
    }

    if(secondChildIsConstant)
    {
        if(secondChildConstant == 0.0)
            return (std::make_shared<ExpressionConstant>(1.0));
        else if(secondChildConstant == 1.0)
            return (firstChild);
        else if(secondChildConstant == 2.0)
        {
            // Expand expression if of type (c+ d x)^2 or (c x+ d y)^2 to identify quadratics
            if(firstChild->getType() == E_NonlinearExpressionTypes::Sum && firstChild->getNumberOfChildren() == 2)
            {
                auto firstTerm = std::dynamic_pointer_cast<ExpressionSum>(firstChild)->children[0];
                auto secondTerm = std::dynamic_pointer_cast<ExpressionSum>(firstChild)->children[1];

                bool firstTermIsValid = false;
                bool secondTermIsValid = false;

                if(firstTerm->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    firstTermIsValid = true;
                }
                else if(firstTerm->getType() == E_NonlinearExpressionTypes::Variable)
                {
                    firstTermIsValid = true;
                }
                else if(firstTerm->getType() == E_NonlinearExpressionTypes::Product
                    && firstTerm->getNumberOfChildren() == 2)
                {
                    auto firstFactor = std::dynamic_pointer_cast<ExpressionProduct>(firstTerm)->children[0];
                    auto secondFactor = std::dynamic_pointer_cast<ExpressionProduct>(firstTerm)->children[1];

                    if(firstFactor->getType() == E_NonlinearExpressionTypes::Constant
                        && secondFactor->getType() == E_NonlinearExpressionTypes::Variable)
                    {
                        firstTermIsValid = true;
                    }
                    else if(secondFactor->getType() == E_NonlinearExpressionTypes::Constant
                        && firstFactor->getType() == E_NonlinearExpressionTypes::Variable)
                    {
                        firstTermIsValid = true;
                    }
                }

                if(secondTerm->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    secondTermIsValid = true;
                }
                else if(secondTerm->getType() == E_NonlinearExpressionTypes::Variable)
                {
                    secondTermIsValid = true;
                }
                else if(secondTerm->getType() == E_NonlinearExpressionTypes::Product
                    && secondTerm->getNumberOfChildren() == 2)
                {
                    auto firstFactor = std::dynamic_pointer_cast<ExpressionProduct>(secondTerm)->children[0];
                    auto secondFactor = std::dynamic_pointer_cast<ExpressionProduct>(secondTerm)->children[1];

                    if(firstFactor->getType() == E_NonlinearExpressionTypes::Constant
                        && secondFactor->getType() == E_NonlinearExpressionTypes::Variable)
                    {
                        secondTermIsValid = true;
                    }
                    else if(secondFactor->getType() == E_NonlinearExpressionTypes::Constant
                        && firstFactor->getType() == E_NonlinearExpressionTypes::Variable)
                    {
                        secondTermIsValid = true;
                    }
                }

                if(firstTermIsValid && secondTermIsValid)
                {
                    auto newTerm
                        = simplify(std::make_shared<ExpressionSum>(std::make_shared<ExpressionSquare>(firstTerm),
                            std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(2.0),
                                copyNonlinearExpression(firstTerm.get()), copyNonlinearExpression(secondTerm.get())),
                            std::make_shared<ExpressionSquare>(secondTerm)));

                    return (newTerm);
                }
            }

            return (std::make_shared<ExpressionSquare>(firstChild));
        }
        else if(secondChildConstant == 0.5)
            return (std::make_shared<ExpressionSquareRoot>(firstChild));
        else if(secondChildConstant == -1.0)
            return (std::make_shared<ExpressionInvert>(firstChild));
        else if(firstChild->getType() == E_NonlinearExpressionTypes::Product && firstChild->getNumberOfChildren() > 1
            && std::dynamic_pointer_cast<ExpressionProduct>(firstChild)->children.at(0)->getType()
                == E_NonlinearExpressionTypes::Constant)
        {
            // Extract constants if first child is product and has a constant as its first child.
            // Since the children have been simplified, we can assume that the constant (if it exists) is first.

            auto product = std::dynamic_pointer_cast<ExpressionProduct>(firstChild);
            double constant = std::dynamic_pointer_cast<ExpressionConstant>(product->children.at(0))->constant;

            // The power of a negative constant is not defined
            if(constant < 0.0 && secondChildConstant != std::round(secondChildConstant))
                return (std::make_shared<ExpressionPower>(firstChild, secondChild));

            NonlinearExpressions children;

            for(auto it = product->children.begin() + 1; it != product->children.end(); it++)
            {
                children.add(*it);
            }

            auto newProduct = std::make_shared<ExpressionProduct>();

            if(constant != 1.0)
                newProduct->children.add(std::make_shared<ExpressionConstant>(std::pow(constant, secondChildConstant)));

            newProduct->children.add(
                std::make_shared<ExpressionPower>(std::make_shared<ExpressionProduct>(children), secondChild));

            return (newProduct);
        }
    }

    return (std::make_shared<ExpressionPower>(firstChild, secondChild));
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionSum> expression)
{
    if(expression->getNumberOfChildren() == 1)
        return (expression->children[0]);

    double constant = 0.0;

    NonlinearExpressions children;
    children.reserve(expression->children.size());

    SparseVariableVector linearVariableCoefficients;

    for(auto& C : expression->children)
    {
        if(C->getType() == E_NonlinearExpressionTypes::Sum)
        {
            for(auto& CC : std::dynamic_pointer_cast<ExpressionSum>(C)->children)
            {
                if(CC->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    constant += std::dynamic_pointer_cast<ExpressionConstant>(CC)->constant;
                }
                else
                {
                    children.add(simplify(CC));
                }
            }

            continue;
        }

        C = simplify(C);

        if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            constant += std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Variable)
        {
            auto variable = std::dynamic_pointer_cast<ExpressionVariable>(C)->variable;

            if(auto it { linearVariableCoefficients.find(variable) }; it != std::end(linearVariableCoefficients))
            {
                (*it).second += 1.0;
            }
            else
            {
                linearVariableCoefficients.insert({ variable, 1.0 });
            }
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Product
            && std::dynamic_pointer_cast<ExpressionProduct>(C)->isLinearTerm())
        {
            if(auto linearTerm = std::dynamic_pointer_cast<ExpressionProduct>(C)->getLinearTerm(); linearTerm)
            {
                double coefficient = std::get<0>(*linearTerm);
                VariablePtr variable = std::get<1>(*linearTerm);

                if(auto it { linearVariableCoefficients.find(variable) }; it != std::end(linearVariableCoefficients))
                {
                    (*it).second += coefficient;
                }
                else
                {
                    linearVariableCoefficients.insert({ variable, coefficient });
                }
            }
            else
            {
                children.add(C);
            }
        }
        else
        {
            children.add(C);
        }
    }

    if(children.size() == 0 && linearVariableCoefficients.size() == 0) // Everything has been simplified away
        return (std::make_shared<ExpressionConstant>(constant));

    auto sum = std::make_shared<ExpressionSum>(children);

    if(constant != 0.0)
        sum->children.add(std::make_shared<ExpressionConstant>(constant));

    for(auto& P : linearVariableCoefficients)
    {
        if(P.second == 1.0)
            sum->children.add(std::make_shared<ExpressionVariable>(P.first));
        else if(P.second != 0.0)
            sum->children.add(std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionConstant>(P.second), std::make_shared<ExpressionVariable>(P.first)));
    }

    if(sum->getNumberOfChildren() == 0)
        return (std::make_shared<ExpressionConstant>(0.0));

    return (sum);
}

inline NonlinearExpressionPtr simplifyExpression(std::shared_ptr<ExpressionProduct> expression)
{
    if(expression->getNumberOfChildren() == 1)
        return (expression->children[0]);

    double constant = 1.0;

    NonlinearExpressions children;
    NonlinearExpressions unaddedChildren;
    children.reserve(expression->children.size());

    for(auto& C : expression->children)
    {
        C = simplify(C);
        // Can now assume there are no Times types in the child

        if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            constant *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;

            if(constant == 0.0)
                return (std::make_shared<ExpressionConstant>(0.0));
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Sum)
        {
            unaddedChildren.add(C);
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Product)
        {
            auto productC = std::dynamic_pointer_cast<ExpressionProduct>(C);

            for(auto& CC : productC->children)
            {
                if(CC->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    constant *= std::dynamic_pointer_cast<ExpressionConstant>(CC)->constant;

                    if(constant == 0.0)
                        return (std::make_shared<ExpressionConstant>(0.0));
                }
                else
                {
                    children.add(CC);
                }
            }
        }
        else
        {
            children.add(C);
        }
    }

    // Two equal affine factors, e.g., (x - 10) * (x - 10) from a modeling system that does not write it as a square,
    // become the square of the factor, so that its convexity is known
    if(unaddedChildren.size() > 1)
    {
        std::vector<std::optional<AffineParts>> affineParts;
        affineParts.reserve(unaddedChildren.size());

        for(auto& C : unaddedChildren)
            affineParts.push_back(getAffineParts(C));

        std::vector<bool> isSquared(unaddedChildren.size(), false);
        NonlinearExpressions remainingChildren;

        for(size_t i = 0; i < unaddedChildren.size(); i++)
        {
            if(isSquared[i])
                continue;

            for(size_t j = i + 1; j < unaddedChildren.size() && affineParts[i]; j++)
            {
                if(!isSquared[j] && affineParts[j] && affineParts[i].value() == affineParts[j].value())
                {
                    isSquared[i] = true;
                    isSquared[j] = true;
                    children.add(simplify(std::make_shared<ExpressionSquare>(unaddedChildren[i])));
                    break;
                }
            }

            if(!isSquared[i])
                remainingChildren.add(unaddedChildren[i]);
        }

        unaddedChildren = remainingChildren;
    }

    // The product of an affine sum and a logarithm, e.g., u * log(u), is not multiplied out if it is convex or concave,
    // since the terms are not
    if(unaddedChildren.size() == 1 && children.size() == 1 && children[0]->getType() == E_NonlinearExpressionTypes::Log)
    {
        auto convexity = getAffineTimesLogConvexity(
            unaddedChildren[0], std::dynamic_pointer_cast<ExpressionLog>(children[0])->child);

        if(convexity == E_Convexity::Convex || convexity == E_Convexity::Concave)
        {
            auto product = std::make_shared<ExpressionProduct>();

            if(constant != 1.0)
                product->children.add(std::make_shared<ExpressionConstant>(constant));

            product->children.add(children[0]);
            product->children.add(unaddedChildren[0]);
            return (product);
        }
    }

    // A convex perspective s * f(x/s) with a positive linear factor s = a*y + c, e.g., from a hull reformulation, is
    // not multiplied out, since the terms of a*y*f(x/s) + c*f(x/s) are not recognized as convex
    if(unaddedChildren.size() == 1 && children.size() > 0 && getAsLinearTermPlusConstant(unaddedChildren[0]))
    {
        auto perspective = std::make_shared<ExpressionProduct>();

        if(constant != 1.0)
            perspective->children.add(std::make_shared<ExpressionConstant>(constant));

        perspective->children.add(unaddedChildren[0]);

        for(auto& C : children)
            perspective->children.add(C);

        if(perspective->getConvexity() == E_Convexity::Convex)
            return (perspective);
    }

    if(unaddedChildren.size() == 1)
    {
        auto sum = std::make_shared<ExpressionSum>();
        auto sumChild = std::dynamic_pointer_cast<ExpressionSum>(unaddedChildren[0]);

        for(auto& T : sumChild->children)
        {
            auto newProduct = std::make_shared<ExpressionProduct>();

            if(constant != 1.0)
                newProduct->children.add(std::make_shared<ExpressionConstant>(constant));

            for(auto& C : children)
            {
                newProduct->children.add(copyNonlinearExpression(C.get()));
            }

            newProduct->children.add(copyNonlinearExpression(T.get()));

            sum->children.add(newProduct);
        }

        return (simplifyExpression(sum));
    }

    if(children.size() == 0 && unaddedChildren.size() == 0) // Everything has been simplified away
        return (std::make_shared<ExpressionConstant>(constant));

    auto product = std::make_shared<ExpressionProduct>();

    if(constant != 1.0)
        product->children.add(std::make_shared<ExpressionConstant>(constant));

    for(auto& C : children)
    {
        product->children.add(C);
    }

    for(auto& C : unaddedChildren)
    {
        product->children.add(C);
    }

    return (product);
}

inline NonlinearExpressionPtr simplify(NonlinearExpressionPtr expression)
{
    std::stringstream ss;
    auto type = expression->getType();

    /*switch(type)
    {
    case E_NonlinearExpressionTypes::Constant:
        ss << "\nBefore simplification of constant: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Variable:
        ss << "\nBefore simplification of variable: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Negate:
        ss << "\nBefore simplification of negate: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Invert:
        ss << "\nBefore simplification of invert: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::SquareRoot:
        ss << "\nBefore simplification of square root: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Square:
        ss << "\nBefore simplification of square: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Log:
        ss << "\nBefore simplification of log: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Exp:
        ss << "\nBefore simplification of exp: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Cos:
        ss << "\nBefore simplification of cos: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ArcCos:
        ss << "\nBefore simplification of arccos: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Sin:
        ss << "\nBefore simplification of sin: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ArcSin:
        ss << "\nBefore simplification of arcsin: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Tan:
        ss << "\nBefore simplification of tan: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ArcTan:
        ss << "\nBefore simplification of arctan: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Abs:
        ss << "\nBefore simplification of abs: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ErrorFunction:
        ss << "\nBefore simplification of errorf: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Sinh:
        ss << "\nBefore simplification of sinh: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Cosh:
        ss << "\nBefore simplification of cosh: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Tanh:
        ss << "\nBefore simplification of tanh: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::SignPower:
        ss << "\nBefore simplification of signpower: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Divide:
        ss << "\nBefore simplification of divide: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Power:
        ss << "\nBefore simplification of power: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Sum:
        ss << "\nBefore simplification of sum: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Product:
        ss << "\nBefore simplification of product: " << *expression << std::endl;
        break;
    default:
        assert(false);
    }*/

    switch(type)
    {
    case E_NonlinearExpressionTypes::Constant:
        break;
    case E_NonlinearExpressionTypes::Variable:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionVariable>(expression));
        break;
    case E_NonlinearExpressionTypes::Negate:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionNegate>(expression));
        break;
    case E_NonlinearExpressionTypes::Invert:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionInvert>(expression));
        break;
    case E_NonlinearExpressionTypes::SquareRoot:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionSquareRoot>(expression));
        break;
    case E_NonlinearExpressionTypes::Square:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionSquare>(expression));
        break;
    case E_NonlinearExpressionTypes::Log:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionLog>(expression));
        break;
    case E_NonlinearExpressionTypes::Exp:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionExp>(expression));
        break;
    case E_NonlinearExpressionTypes::Cos:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionCos>(expression));
        break;
    case E_NonlinearExpressionTypes::ArcCos:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionArcCos>(expression));
        break;
    case E_NonlinearExpressionTypes::Sin:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionSin>(expression));
        break;
    case E_NonlinearExpressionTypes::ArcSin:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionArcSin>(expression));
        break;
    case E_NonlinearExpressionTypes::Tan:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionTan>(expression));
        break;
    case E_NonlinearExpressionTypes::ArcTan:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionArcTan>(expression));
        break;
    case E_NonlinearExpressionTypes::Abs:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionAbs>(expression));
        break;
    case E_NonlinearExpressionTypes::ErrorFunction:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionErrorFunction>(expression));
        break;
    case E_NonlinearExpressionTypes::Sinh:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionSinh>(expression));
        break;
    case E_NonlinearExpressionTypes::Cosh:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionCosh>(expression));
        break;
    case E_NonlinearExpressionTypes::Tanh:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionTanh>(expression));
        break;
    case E_NonlinearExpressionTypes::SignPower:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionSignPower>(expression));
        break;
    case E_NonlinearExpressionTypes::Divide:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionDivide>(expression));
        break;
    case E_NonlinearExpressionTypes::Power:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionPower>(expression));
        break;
    case E_NonlinearExpressionTypes::Sum:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionSum>(expression));
        break;
    case E_NonlinearExpressionTypes::Product:
        expression = simplifyExpression(std::dynamic_pointer_cast<ExpressionProduct>(expression));
        break;
    default:
        assert(false);
    }

    /*switch(type)
    {
    case E_NonlinearExpressionTypes::Constant:
        ss << " After simplification of constant: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Variable:
        ss << " After simplification of variable: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Negate:
        ss << " After simplification of negate: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Invert:
        ss << " After simplification of invert: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::SquareRoot:
        ss << " After simplification of square root: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Square:
        ss << " After simplification of square: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Log:
        ss << " After simplification of log: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Exp:
        ss << " After simplification of exp: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Cos:
        ss << " After simplification of cos: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ArcCos:
        ss << " After simplification of arccos: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Sin:
        ss << " After simplification of sin: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ArcSin:
        ss << " After simplification of arcsin: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Tan:
        ss << " After simplification of tan: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ArcTan:
        ss << " After simplification of arctan: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Abs:
        ss << " After simplification of abs: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::ErrorFunction:
        ss << " After simplification of errorf: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Sinh:
        ss << " After simplification of sinh: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Cosh:
        ss << " After simplification of cosh: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Tanh:
        ss << " After simplification of tanh: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::SignPower:
        ss << " After simplification of signpower: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Divide:
        ss << " After simplification of divide: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Power:
        ss << " After simplification of power: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Sum:
        ss << " After simplification of sum: " << *expression << std::endl;
        break;
    case E_NonlinearExpressionTypes::Product:
        ss << " After simplification of product: " << *expression << std::endl;
        break;
    default:
        assert(false);
    }

    std::cout << ss.str() << std::endl;*/

    return (expression);
}

// Rewrites the functions whose argument has a known sign over the variable bounds: |e| becomes e or -e, and the signed
// power sign(e)|e|^p becomes e^p or -(-e)^p, e.g., a square that the reformulation can extract as a quadratic term.
// The rewritten function equals the original one within the bounds, so it is only used in a problem whose bounds do
// not change afterwards, such as the reformulated problem, while the original problem keeps its functions. The
// expression is changed in place, and the result should be simplified.
inline NonlinearExpressionPtr simplifyKnownSigns(NonlinearExpressionPtr expression)
{
    if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
    {
        unary->child = simplifyKnownSigns(unary->child);
    }
    else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
    {
        binary->firstChild = simplifyKnownSigns(binary->firstChild);
        binary->secondChild = simplifyKnownSigns(binary->secondChild);
    }
    else if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
    {
        for(auto& C : general->children)
            C = simplifyKnownSigns(C);
    }

    auto type = expression->getType();

    if(type != E_NonlinearExpressionTypes::Abs && type != E_NonlinearExpressionTypes::SignPower)
        return (expression);

    auto child = std::dynamic_pointer_cast<ExpressionUnary>(expression)->child;
    auto childBounds = child->getBounds();

    // A bound that is not a number gives no sign
    bool isNonnegative = childBounds.l() >= 0.0;
    bool isNonpositive = childBounds.u() <= 0.0;

    if(!isNonnegative && !isNonpositive)
        return (expression);

    if(type == E_NonlinearExpressionTypes::Abs)
        return (isNonnegative ? child : std::make_shared<ExpressionNegate>(child));

    double exponent = std::dynamic_pointer_cast<ExpressionSignPower>(expression)->exponent;

    auto power = [exponent](NonlinearExpressionPtr base) -> NonlinearExpressionPtr
    {
        if(exponent == 2.0)
            return (std::make_shared<ExpressionSquare>(base));

        return (std::make_shared<ExpressionPower>(base, std::make_shared<ExpressionConstant>(exponent)));
    };

    if(isNonnegative)
        return (power(child));

    return (std::make_shared<ExpressionNegate>(power(std::make_shared<ExpressionNegate>(child))));
}

inline std::optional<double> convertProductToConstant(std::shared_ptr<ExpressionProduct> product)
{
    std::optional<double> resultingConstant;

    if(product->getNumberOfChildren() == 0)
        return resultingConstant;

    double tmpConstant = 1.0;

    for(auto& C : product->children)
    {
        if(C->getType() != E_NonlinearExpressionTypes::Constant)
            return resultingConstant;

        tmpConstant *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
    }

    resultingConstant = tmpConstant;

    return resultingConstant;
}

inline std::optional<LinearTermPtr> convertProductToLinearTerm(std::shared_ptr<ExpressionProduct> product)
{
    std::optional<LinearTermPtr> resultingLinearTerm;

    if(product->getNumberOfChildren() == 0)
        return resultingLinearTerm;

    if(!product->isLinearTerm())
        return resultingLinearTerm;

    // Now know we have a linear term

    if(product->getNumberOfChildren() == 1)
    {
        resultingLinearTerm = std::make_shared<LinearTerm>(
            1.0, std::dynamic_pointer_cast<ExpressionVariable>(product->children.at(0))->variable);
    }
    else if(product->children.at(0)->getType() == E_NonlinearExpressionTypes::Constant
        && product->children.at(1)->getType() == E_NonlinearExpressionTypes::Variable)
    {
        auto variable = std::dynamic_pointer_cast<ExpressionVariable>(product->children.at(1))->variable;
        double constant = std::dynamic_pointer_cast<ExpressionConstant>(product->children.at(0))->constant;

        resultingLinearTerm = std::make_shared<LinearTerm>(constant, variable);
    }
    else if(product->children.at(0)->getType() == E_NonlinearExpressionTypes::Variable
        && product->children.at(1)->getType() == E_NonlinearExpressionTypes::Constant)
    {
        auto variable = std::dynamic_pointer_cast<ExpressionVariable>(product->children.at(0))->variable;
        double constant = std::dynamic_pointer_cast<ExpressionConstant>(product->children.at(1))->constant;

        resultingLinearTerm = std::make_shared<LinearTerm>(constant, variable);
    }

    return resultingLinearTerm;
}

inline std::optional<LinearTermPtr> convertPowerToLinearTerm(std::shared_ptr<ExpressionPower> power)
{
    std::optional<LinearTermPtr> resultingLinearTerm;

    if(power->getNumberOfChildren() == 0)
        return resultingLinearTerm;

    if(power->firstChild->getType() != E_NonlinearExpressionTypes::Variable
        || power->secondChild->getType() != E_NonlinearExpressionTypes::Constant)
        return resultingLinearTerm;

    double powerValue = std::dynamic_pointer_cast<ExpressionConstant>(power->secondChild)->constant;

    if(std::abs(powerValue - 1.0) > 1e-6)
        return resultingLinearTerm;

    // Now know we have a linear term

    resultingLinearTerm
        = std::make_shared<LinearTerm>(1.0, std::dynamic_pointer_cast<ExpressionVariable>(power->firstChild)->variable);

    return resultingLinearTerm;
}

inline std::optional<QuadraticTermPtr> convertProductToQuadraticTerm(std::shared_ptr<ExpressionProduct> product)
{
    std::optional<QuadraticTermPtr> resultingQuadraticTerm;

    if(product->getNumberOfChildren() == 0)
        return resultingQuadraticTerm;

    if(!product->isQuadraticTerm())
        return resultingQuadraticTerm;

    // Now know we have a quadratic term

    double coefficient = 1.0;
    VariablePtr firstVariable;
    VariablePtr secondVariable;

    for(auto& C : product->children)
    {
        if(C->getType() == E_NonlinearExpressionTypes::Square)
        {
            auto square = std::dynamic_pointer_cast<ExpressionSquare>(C);

            firstVariable = std::dynamic_pointer_cast<ExpressionVariable>(square->child)->variable;
            secondVariable = firstVariable;
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Variable)
        {
            if(!firstVariable)
                firstVariable = std::dynamic_pointer_cast<ExpressionVariable>(C)->variable;
            else
                secondVariable = std::dynamic_pointer_cast<ExpressionVariable>(C)->variable;
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            coefficient = coefficient * std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
        }
        else
        {
            return (resultingQuadraticTerm);
        }
    }

    resultingQuadraticTerm = std::make_shared<QuadraticTerm>(coefficient, firstVariable, secondVariable);

    return resultingQuadraticTerm;
}

inline std::optional<QuadraticTermPtr> convertSquareToQuadraticTerm(std::shared_ptr<ExpressionSquare> product)
{
    std::optional<QuadraticTermPtr> resultingQuadraticTerm;

    if(product->getNumberOfChildren() == 0)
        return resultingQuadraticTerm;

    if(product->child->getType() != E_NonlinearExpressionTypes::Variable)
        return resultingQuadraticTerm;

    // Now know we have a quadratic term

    double coefficient = 1.0;
    auto variable = std::dynamic_pointer_cast<ExpressionVariable>(product->child)->variable;

    resultingQuadraticTerm = std::make_shared<QuadraticTerm>(coefficient, variable, variable);

    return resultingQuadraticTerm;
}

inline std::optional<std::tuple<QuadraticTermPtr, LinearTermPtr, double>> convertSquareToUnivariateQuadraticExpression(
    std::shared_ptr<ExpressionSquare> product)
{
    std::optional<std::tuple<QuadraticTermPtr, LinearTermPtr, double>> resultingExpression;

    if(product->getNumberOfChildren() == 0)
        return resultingExpression;

    if(product->child->getType() != E_NonlinearExpressionTypes::Sum)
        return resultingExpression;

    // Now know we have a square of a sum

    auto sum = std::dynamic_pointer_cast<ExpressionSum>(product->child);

    if(sum->getNumberOfChildren() != 2)
        return resultingExpression;

    double constant = 0.0;
    VariablePtr variable;
    double variableCoefficient = 1.0;

    if(sum->children[0]->getType() == E_NonlinearExpressionTypes::Constant)
    {
        constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[0])->constant;

        if(sum->children[1]->getType() == E_NonlinearExpressionTypes::Variable)
            variable = std::dynamic_pointer_cast<ExpressionVariable>(sum->children[1])->variable;
        else if(sum->children[1]->getType() == E_NonlinearExpressionTypes::Product
            && std::dynamic_pointer_cast<ExpressionProduct>(sum->children[1])->isLinearTerm())
        {
            auto linearTerm
                = convertProductToLinearTerm(std::dynamic_pointer_cast<ExpressionProduct>(sum->children[1]));

            variable = linearTerm.value()->variable;
            variableCoefficient = linearTerm.value()->coefficient;
        }
        else
            return resultingExpression;
    }
    else if(sum->children[1]->getType() == E_NonlinearExpressionTypes::Constant)
    {
        constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[1])->constant;

        if(sum->children[0]->getType() == E_NonlinearExpressionTypes::Variable)
            variable = std::dynamic_pointer_cast<ExpressionVariable>(sum->children[0])->variable;
        else if(sum->children[0]->getType() == E_NonlinearExpressionTypes::Product
            && std::dynamic_pointer_cast<ExpressionProduct>(sum->children[0])->isLinearTerm())
        {
            auto linearTerm
                = convertProductToLinearTerm(std::dynamic_pointer_cast<ExpressionProduct>(sum->children[0]));

            variable = linearTerm.value()->variable;
            variableCoefficient = linearTerm.value()->coefficient;
        }
        else
            return resultingExpression;
    }
    else
    {
        // A sum without a constant, e.g., (x - y)^2
        return resultingExpression;
    }

    resultingExpression = std::make_tuple(
        std::make_shared<QuadraticTerm>(variableCoefficient * variableCoefficient, variable, variable),
        std::make_shared<LinearTerm>(2.0 * constant * variableCoefficient, variable), constant * constant);

    return resultingExpression;
}

// The terms of a product of two affine factors of which at least one is a sum, e.g., (x + y) * (z - 1), as given by a
// modeling system that does not expand it. A product of more factors is not quadratic, and a square is not expanded
// here, so that a square of a sum is treated in the same way, whether it is written as a product or as a square.
inline std::optional<std::tuple<LinearTerms, QuadraticTerms, double>> convertProductToQuadraticExpression(
    std::shared_ptr<ExpressionProduct> product)
{
    double coefficient = 1.0;
    std::vector<AffineParts> factors;
    bool hasSum = false;

    for(auto& C : product->children)
    {
        if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            coefficient *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
            continue;
        }

        auto parts = getAffineParts(C);

        if(!parts)
            return (std::nullopt);

        if(parts->linear.empty())
        {
            coefficient *= parts->constant;
            continue;
        }

        hasSum = hasSum || C->getType() == E_NonlinearExpressionTypes::Sum;
        factors.push_back(std::move(parts.value()));
    }

    if(!hasSum || factors.size() != 2)
        return (std::nullopt);

    auto& first = factors[0];
    auto& second = factors[1];

    LinearTerms linearTerms;
    QuadraticTerms quadraticTerms;

    auto addLinearTerms = [&](const AffineParts& parts, double factor)
    {
        for(auto& [index, term] : parts.linear)
        {
            if(double value = coefficient * factor * term.second; value != 0.0)
                linearTerms.add(std::make_shared<LinearTerm>(value, term.first));
        }
    };

    addLinearTerms(first, second.constant);
    addLinearTerms(second, first.constant);

    for(auto& [firstIndex, firstTerm] : first.linear)
    {
        for(auto& [secondIndex, secondTerm] : second.linear)
        {
            quadraticTerms.add(std::make_shared<QuadraticTerm>(
                coefficient * firstTerm.second * secondTerm.second, firstTerm.first, secondTerm.first));
        }
    }

    return (std::make_tuple(linearTerms, quadraticTerms, coefficient * first.constant * second.constant));
}

inline std::optional<QuadraticTermPtr> convertPowerToQuadraticTerm(std::shared_ptr<ExpressionPower> power)
{
    std::optional<QuadraticTermPtr> resultingQuadraticTerm;

    if(power->getNumberOfChildren() == 0)
        return resultingQuadraticTerm;

    if(power->firstChild->getType() != E_NonlinearExpressionTypes::Variable
        || power->secondChild->getType() != E_NonlinearExpressionTypes::Constant)
        return resultingQuadraticTerm;

    double powerValue = std::dynamic_pointer_cast<ExpressionConstant>(power->secondChild)->constant;

    if(std::abs(powerValue - 2.0) > 1e-6)
        return resultingQuadraticTerm;

    // Now know we have a quadratic term

    double coefficient = 1.0;
    auto variable = std::dynamic_pointer_cast<ExpressionVariable>(power->firstChild)->variable;

    resultingQuadraticTerm = std::make_shared<QuadraticTerm>(coefficient, variable, variable);

    return resultingQuadraticTerm;
}

inline std::optional<MonomialTermPtr> convertProductToMonomialTerm(std::shared_ptr<ExpressionProduct> product)
{
    std::optional<MonomialTermPtr> resultingMonomialTerm;

    if(product->getNumberOfChildren() == 0 || !product->isMonomialTerm())
    {
        return resultingMonomialTerm;
    }

    double coefficient = 1.0;
    Variables variables;
    variables.reserve(product->children.size());

    for(auto& C : product->children)
    {
        if(C->getType() == E_NonlinearExpressionTypes::Variable)
        {
            variables.push_back(std::dynamic_pointer_cast<ExpressionVariable>(C)->variable);
        }
        else if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            coefficient = coefficient * std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
        }
        else
        {
            // Returns the unassigned optional argument since the term is not monomial
            return resultingMonomialTerm;
        }
    }

    resultingMonomialTerm = std::make_shared<MonomialTerm>(coefficient, variables);

    return resultingMonomialTerm;
}

inline std::optional<SignomialTermPtr> convertToSignomialTerm(NonlinearExpressionPtr expression);

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionConstant> expression)
{
    auto signomialTerm = std::make_shared<SignomialTerm>();
    signomialTerm->coefficient = expression->constant;

    std::optional<SignomialTermPtr> resultingSignomialTerm = signomialTerm;

    return resultingSignomialTerm;
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionVariable> expression)
{
    auto signomialTerm = std::make_shared<SignomialTerm>();
    signomialTerm->coefficient = 1.0;
    signomialTerm->elements.push_back(std::make_shared<SignomialElement>(expression->variable, 1.0));

    std::optional<SignomialTermPtr> resultingSignomialTerm = signomialTerm;

    return resultingSignomialTerm;
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionNegate> expression)
{
    std::optional<SignomialTermPtr> resultingSignomialTerm;

    if(expression->getNumberOfChildren() == 0)
        return resultingSignomialTerm;

    auto childSignomial = convertToSignomialTerm(expression->child);

    if(!childSignomial)
        return resultingSignomialTerm;

    childSignomial->get()->coefficient *= -1.0;

    return childSignomial;
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionInvert> expression)
{
    std::optional<SignomialTermPtr> resultingSignomialTerm;

    if(expression->getNumberOfChildren() == 0)
        return resultingSignomialTerm;

    auto childSignomial = convertToSignomialTerm(expression->child);

    if(!childSignomial)
        return resultingSignomialTerm;

    for(auto& E : childSignomial->get()->elements)
    {
        E->power *= (-1.0);
    }

    childSignomial->get()->coefficient = 1.0 / childSignomial->get()->coefficient;

    return childSignomial;
}

// Whether (c * x^p * y^q)^r = c^r * x^(p * r) * y^(q * r) in the domain of the left-hand side. If r is not an integer,
// the factors must not be negative, e.g., (-2 * x)^1.5 is defined for x <= 0, but (-2)^1.5 is not.
inline bool canDistributePower(const SignomialTermPtr& term, double power)
{
    if(power == std::round(power))
        return (true);

    if(term->coefficient < 0.0)
        return (false);

    // The product is negative exactly when the factor is
    if(term->elements.size() == 1 && std::fmod(term->elements[0]->power, 2.0) != 0.0)
        return (true);

    return (std::all_of(
        term->elements.begin(), term->elements.end(), [](const auto& E) { return (E->variable->lowerBound >= 0.0); }));
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(
    std::shared_ptr<ExpressionSquareRoot> expression)
{
    std::optional<SignomialTermPtr> resultingSignomialTerm;

    if(expression->getNumberOfChildren() == 0)
        return resultingSignomialTerm;

    auto childSignomial = convertToSignomialTerm(expression->child);

    if(!childSignomial || !canDistributePower(*childSignomial, 0.5))
        return resultingSignomialTerm;

    for(auto& E : childSignomial->get()->elements)
    {
        E->power *= 0.5;
    }

    childSignomial->get()->coefficient = sqrt(childSignomial->get()->coefficient);

    return childSignomial;
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionSquare> expression)
{
    std::optional<SignomialTermPtr> resultingSignomialTerm;

    if(expression->getNumberOfChildren() == 0)
        return resultingSignomialTerm;

    auto childSignomial = convertToSignomialTerm(expression->child);

    if(!childSignomial)
        return resultingSignomialTerm;

    for(auto& E : childSignomial->get()->elements)
    {
        E->power *= 2.0;
    }

    childSignomial->get()->coefficient = pow(childSignomial->get()->coefficient, 2.0);

    return childSignomial;
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionDivide> expression)
{
    std::optional<SignomialTermPtr> resultingSignomialTerm;

    if(expression->getNumberOfChildren() == 0)
        return resultingSignomialTerm;

    auto firstChildSignomial = convertToSignomialTerm(expression->firstChild);
    auto secondChildSignomial = convertToSignomialTerm(expression->secondChild);

    if(!firstChildSignomial || !secondChildSignomial)
        return resultingSignomialTerm;

    SignomialElements addedElements;

    for(auto& E2 : secondChildSignomial->get()->elements)
    {
        bool added = false;

        for(auto& E1 : firstChildSignomial->get()->elements)
        {
            if(E1->variable == E2->variable)
            {
                E1->power -= E2->power;
                added = true;
                continue;
            }
        }

        if(!added)
            addedElements.push_back(E2);
    }

    for(auto& E : addedElements)
    {
        E->power *= -1.0;
        firstChildSignomial->get()->elements.push_back(E);
    }

    firstChildSignomial->get()->coefficient /= secondChildSignomial->get()->coefficient;

    return firstChildSignomial;
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionPower> expression)
{
    std::optional<SignomialTermPtr> resultingSignomialTerm;

    if(expression->getNumberOfChildren() == 0)
        return resultingSignomialTerm;

    if(expression->secondChild->getType() != E_NonlinearExpressionTypes::Constant) // Not a signomial term
        return resultingSignomialTerm;

    auto childSignomial = convertToSignomialTerm(expression->firstChild);

    if(!childSignomial) // Not a signomial term
        return resultingSignomialTerm;

    double power = std::dynamic_pointer_cast<ExpressionConstant>(expression->secondChild)->constant;

    if(!canDistributePower(*childSignomial, power))
        return resultingSignomialTerm;

    for(auto& E : childSignomial->get()->elements)
    {
        E->power *= power;
    }

    childSignomial->get()->coefficient = pow(childSignomial->get()->coefficient, power);

    return childSignomial;
}

inline std::optional<SignomialTermPtr> convertExpressionToSignomialTerm(std::shared_ptr<ExpressionProduct> product)
{
    std::optional<SignomialTermPtr> resultingSignomialTerm;

    if(product->getNumberOfChildren() == 0)
    {
        return resultingSignomialTerm;
    }

    auto signomialTerm = std::make_shared<SignomialTerm>();
    signomialTerm->coefficient = 1.0;
    SignomialElementPositions positions;

    for(auto& C : product->children)
    {
        if(C->getType() == E_NonlinearExpressionTypes::Constant)
        {
            signomialTerm->coefficient *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
            continue;
        }

        auto childSignomial = convertToSignomialTerm(C);

        if(!childSignomial) // Not a signomial term
            return resultingSignomialTerm;

        signomialTerm->coefficient *= childSignomial->get()->coefficient;

        for(auto& E : childSignomial->get()->elements)
        {
            if(auto position = positions.find(signomialTerm->elements, E->variable); position)
                signomialTerm->elements[*position]->power += E->power;
            else
                positions.add(signomialTerm->elements, E);
        }
    }

    resultingSignomialTerm = signomialTerm;

    return resultingSignomialTerm;
}

inline std::optional<SignomialTermPtr> convertToSignomialTerm(NonlinearExpressionPtr expression)
{
    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Variable:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionVariable>(expression));
    case E_NonlinearExpressionTypes::Negate:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionNegate>(expression));
    case E_NonlinearExpressionTypes::Invert:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionInvert>(expression));
    case E_NonlinearExpressionTypes::SquareRoot:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionSquareRoot>(expression));
    case E_NonlinearExpressionTypes::Square:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionSquare>(expression));
    case E_NonlinearExpressionTypes::Divide:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionDivide>(expression));
    case E_NonlinearExpressionTypes::Power:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionPower>(expression));
    case E_NonlinearExpressionTypes::Product:
        return convertExpressionToSignomialTerm(std::dynamic_pointer_cast<ExpressionProduct>(expression));
    default:
        break;
    }

    std::optional<SignomialTermPtr> resultingSignomialTerm;
    return (resultingSignomialTerm);
}

// The caller may pass alreadySimplified when it has simplified the whole expression tree immediately before
// extraction. Extraction can remove sum children, but it does not otherwise change the retained subexpressions.
inline std::tuple<LinearTerms, QuadraticTerms, MonomialTerms, SignomialTerms, NonlinearExpressionPtr, double>
    extractTermsAndConstant(NonlinearExpressionPtr expression, bool extractMonomials, bool extractSignomials,
        bool extractQuadratics, bool extractLinears, bool alreadySimplified = false)
{
    double constant = 0.0;
    LinearTerms linearTerms;
    QuadraticTerms quadraticTerms;
    MonomialTerms monomialTerms;
    SignomialTerms signomialTerms;
    NonlinearExpressionPtr nonlinearExpression;

    if(expression->getType() == E_NonlinearExpressionTypes::Constant)
    {
        auto expressionConstant = std::dynamic_pointer_cast<ExpressionConstant>(expression);

        if(expressionConstant->constant != 0.0)
        {
            constant += expressionConstant->constant;
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Variable && extractLinears)
    {
        auto variable = std::dynamic_pointer_cast<ExpressionVariable>(expression);
        linearTerms.add(std::make_shared<LinearTerm>(1.0, variable->variable));

        nonlinearExpression = std::make_shared<ExpressionConstant>(0.0);
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Square)
    {
        auto square = std::dynamic_pointer_cast<ExpressionSquare>(expression);

        if(auto quadraticTerm = convertSquareToQuadraticTerm(square); quadraticTerm && extractQuadratics)
        {
            quadraticTerms.add(quadraticTerm.value());
        }
        else if(auto univariateQuadratic = convertSquareToUnivariateQuadraticExpression(square);
            univariateQuadratic && extractQuadratics && extractLinears)
        {
            quadraticTerms.add(std::get<0>(univariateQuadratic.value()));
            linearTerms.add(std::get<1>(univariateQuadratic.value()));
            constant += std::get<2>(univariateQuadratic.value());
        }
        else if(auto signomialTerm = convertExpressionToSignomialTerm(square); signomialTerm && extractSignomials)
        {
            signomialTerms.add(signomialTerm.value());
        }
        else
        {
            nonlinearExpression = expression;
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::SquareRoot)
    {
        auto squareRoot = std::dynamic_pointer_cast<ExpressionSquareRoot>(expression);

        if(auto optional = convertExpressionToSignomialTerm(squareRoot); optional && extractSignomials)
        {
            signomialTerms.add(optional.value());
        }
        else
        {
            nonlinearExpression = expression;
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Invert)
    {
        auto inversion = std::dynamic_pointer_cast<ExpressionInvert>(expression);

        if(auto optional = convertExpressionToSignomialTerm(inversion); optional && extractSignomials)
        {
            signomialTerms.add(optional.value());
        }
        else
        {
            nonlinearExpression = expression;
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Negate)
    {
        auto negation = std::dynamic_pointer_cast<ExpressionNegate>(expression);

        bool converted = false;

        if(negation->child->getType() == E_NonlinearExpressionTypes::Product)
        {
            if(auto optional
                = convertProductToQuadraticTerm(std::dynamic_pointer_cast<ExpressionProduct>(negation->child));
                optional && extractQuadratics)
            {
                optional.value()->coefficient *= -1.0;
                quadraticTerms.add(optional.value());
                converted = true;
            }
        }
        else if(negation->child->getType() == E_NonlinearExpressionTypes::Power)
        {
            if(auto optional = convertPowerToQuadraticTerm(std::dynamic_pointer_cast<ExpressionPower>(negation->child));
                optional && extractQuadratics)
            {
                optional.value()->coefficient *= -1.0;
                quadraticTerms.add(optional.value());
                converted = true;
            }
        }
        else if(negation->child->getType() == E_NonlinearExpressionTypes::Square)
        {
            if(auto optional
                = convertSquareToQuadraticTerm(std::dynamic_pointer_cast<ExpressionSquare>(negation->child));
                optional && extractQuadratics)
            {
                optional.value()->coefficient *= -1.0;
                quadraticTerms.add(optional.value());
                converted = true;
            }
        }

        if(!converted)
        {
            if(auto optional = convertExpressionToSignomialTerm(negation); optional && extractSignomials)
            {
                signomialTerms.add(optional.value());
            }
            else
            {
                nonlinearExpression = expression;
            }
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Divide)
    {
        auto division = std::dynamic_pointer_cast<ExpressionDivide>(expression);

        if(auto optional = convertExpressionToSignomialTerm(division); optional && extractSignomials)
        {
            signomialTerms.add(optional.value());
        }
        else
        {
            nonlinearExpression = expression;
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Power)
    {
        auto power = std::dynamic_pointer_cast<ExpressionPower>(expression);

        if(auto linearTerm = convertPowerToLinearTerm(power); linearTerm && extractLinears)
        {
            linearTerms.add(linearTerm.value());
        }
        else if(auto quadraticTerm = convertPowerToQuadraticTerm(power); quadraticTerm && extractQuadratics)
        {
            quadraticTerms.add(quadraticTerm.value());
        }
        else if(auto signomialTerm = convertExpressionToSignomialTerm(power); signomialTerm && extractSignomials)
        {
            signomialTerms.add(signomialTerm.value());
        }
        else
        {
            nonlinearExpression = expression;
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Product)
    {
        auto product = std::dynamic_pointer_cast<ExpressionProduct>(expression);

        if(auto linearTerm = convertProductToLinearTerm(product); linearTerm && extractLinears)
        {
            linearTerms.add(linearTerm.value());
        }
        else if(auto productConstant = convertProductToConstant(product); productConstant)
        {
            constant += productConstant.value();
        }
        else if(auto quadraticTerm = convertProductToQuadraticTerm(product); quadraticTerm && extractQuadratics)
        {
            quadraticTerms.add(quadraticTerm.value());
        }
        else if(auto quadraticExpression = convertProductToQuadraticExpression(product);
            quadraticExpression && extractQuadratics && extractLinears)
        {
            auto& [expandedLinearTerms, expandedQuadraticTerms, expandedConstant] = quadraticExpression.value();

            for(auto& T : expandedLinearTerms)
                linearTerms.push_back(T);

            for(auto& T : expandedQuadraticTerms)
                quadraticTerms.push_back(T);

            constant += expandedConstant;
        }
        else if(auto monomialTerm = extractMonomials ? convertProductToMonomialTerm(product) : std::nullopt;
            monomialTerm)
        {
            monomialTerms.add(monomialTerm.value());
        }
        else if(auto signomialTerm = extractSignomials ? convertExpressionToSignomialTerm(product) : std::nullopt;
            signomialTerm)
        {
            signomialTerms.add(signomialTerm.value());
        }
        else
        {
            nonlinearExpression = expression;
        }
    }
    else if(expression->getType() == E_NonlinearExpressionTypes::Sum)
    {
        NonlinearExpressions children;

        // Extracts the child expressions of the sum
        for(auto& C : std::dynamic_pointer_cast<ExpressionSum>(expression)->children)
        {
            auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression,
                tmpConstant] = extractTermsAndConstant(C, extractMonomials, extractSignomials, extractQuadratics,
                extractLinears, alreadySimplified);

            // The terms are not merged here, since building the index of the terms added so far for every child
            // is quadratic in the number of terms. They are merged in the pass over all terms below.
            for(auto& T : tmpLinearTerms)
                linearTerms.push_back(T);

            for(auto& T : tmpQuadraticTerms)
                quadraticTerms.push_back(T);

            for(auto& T : tmpMonomialTerms)
                monomialTerms.push_back(T);

            for(auto& T : tmpSignomialTerms)
                signomialTerms.push_back(T);

            constant += tmpConstant;

            if(tmpNonlinearExpression != nullptr)
                children.push_back(tmpNonlinearExpression);
        }

        if(children.size() == 0)
            // The nonlinear expression has been fully extracted
            nonlinearExpression = std::make_shared<ExpressionConstant>(0.0);
        else if(children.size() == 1 && alreadySimplified)
            nonlinearExpression = children[0];
        else
        {
            std::dynamic_pointer_cast<ExpressionSum>(expression)->children = children;
            nonlinearExpression = expression;
        }
    }
    else
    {
        nonlinearExpression = expression;
    }

    if(nonlinearExpression != nullptr && nonlinearExpression->getType() == E_NonlinearExpressionTypes::Constant
        && std::dynamic_pointer_cast<ExpressionConstant>(nonlinearExpression)->constant == 0.0)
    {
        nonlinearExpression = nullptr;
    }

    // Need to go through them again and check if there are fixed variables that can be simplified
    LinearTerms newLinearTerms;
    QuadraticTerms newQuadraticTerms;
    MonomialTerms newMonomialTerms;
    SignomialTerms newSignomialTerms;
    double newConstant = constant;

    // The terms of the same variables are merged here through a hash map, so that the terms are only gone through
    // once, instead of searching the terms added so far for every term
    std::unordered_map<Variable*, size_t> linearTermIndexes;
    std::unordered_map<VariablePair, size_t, VariablePairHash> quadraticTermIndexes;

    linearTermIndexes.reserve(linearTerms.size() + quadraticTerms.size());
    quadraticTermIndexes.reserve(quadraticTerms.size());

    auto addLinearTerm = [&newLinearTerms, &linearTermIndexes](LinearTermPtr term)
    {
        auto [it, isNew] = linearTermIndexes.emplace(term->variable.get(), newLinearTerms.size());

        if(isNew)
            newLinearTerms.push_back(term);
        else
            newLinearTerms[it->second]->coefficient += term->coefficient;
    };

    auto addQuadraticTerm = [&newQuadraticTerms, &quadraticTermIndexes](QuadraticTermPtr term)
    {
        auto [it, isNew] = quadraticTermIndexes.emplace(
            getVariablePair(term->firstVariable, term->secondVariable), newQuadraticTerms.size());

        if(isNew)
            newQuadraticTerms.push_back(term);
        else
            newQuadraticTerms[it->second]->coefficient += term->coefficient;
    };

    for(auto& LT : linearTerms)
    {
        if(LT->variable->lowerBound == LT->variable->upperBound)
            newConstant += LT->coefficient * LT->variable->lowerBound;
        else
            addLinearTerm(LT);
    }

    for(auto& QT : quadraticTerms)
    {
        VariablePtr firstVariable = QT->firstVariable;
        VariablePtr secondVariable = QT->secondVariable;

        bool firstVariableFixed = firstVariable->lowerBound == firstVariable->upperBound;
        bool secondVariableFixed = secondVariable->lowerBound == secondVariable->upperBound;

        if(firstVariableFixed && secondVariableFixed)
            newConstant += QT->coefficient * firstVariable->lowerBound * secondVariable->lowerBound;
        else if(firstVariableFixed)
            addLinearTerm(std::make_shared<LinearTerm>(QT->coefficient * firstVariable->lowerBound, secondVariable));
        else if(secondVariableFixed)
            addLinearTerm(std::make_shared<LinearTerm>(QT->coefficient * secondVariable->lowerBound, firstVariable));
        else
            addQuadraticTerm(QT);
    }

    // The monomial and signomial terms of the same factors are merged as well, so that e.g. x1*x2*x3 - x1*x2*x3
    // cancels. A term whose coefficient becomes zero is removed below, since a monomial term is nonconvex whatever its
    // coefficient, and would otherwise keep the function nonlinear and nonconvex.
    std::unordered_map<MonomialKey, size_t, MonomialKeyHash> monomialTermIndexes;
    std::unordered_map<SignomialKey, size_t, SignomialKeyHash> signomialTermIndexes;

    monomialTermIndexes.reserve(monomialTerms.size());
    signomialTermIndexes.reserve(signomialTerms.size());

    auto addMonomialTerm = [&newMonomialTerms, &monomialTermIndexes](MonomialTermPtr term)
    {
        auto [it, isNew] = monomialTermIndexes.emplace(getMonomialKey(*term), newMonomialTerms.size());

        if(isNew)
            newMonomialTerms.push_back(term);
        else
            newMonomialTerms[it->second]->coefficient += term->coefficient;
    };

    auto addSignomialTerm = [&newSignomialTerms, &signomialTermIndexes](SignomialTermPtr term)
    {
        auto [it, isNew] = signomialTermIndexes.emplace(getSignomialKey(*term), newSignomialTerms.size());

        if(isNew)
            newSignomialTerms.push_back(term);
        else
            newSignomialTerms[it->second]->coefficient += term->coefficient;
    };

    // A variable repeated in a monomial term, e.g. x in x*x*y, is a power, so the term is turned into the signomial
    // term x^2*y, which is processed with the other signomial terms below. A binary variable is its own power, so a
    // repeated one is only kept once.
    // The few variables of a usual term are compared pairwise, and those of a long product, e.g., of many factors,
    // through a hash set, so that the check is linear in their number instead of quadratic
    auto hasRepeatedVariable = [](const Variables& variables)
    {
        if(variables.size() <= 32)
        {
            for(size_t i = 1; i < variables.size(); i++)
            {
                for(size_t j = 0; j < i; j++)
                {
                    if(variables[i] == variables[j])
                        return (true);
                }
            }

            return (false);
        }

        std::unordered_set<VariablePtr> seenVariables;
        seenVariables.reserve(2 * variables.size());

        for(auto& V : variables)
        {
            if(!seenVariables.insert(V).second)
                return (true);
        }

        return (false);
    };

    for(auto& MT : monomialTerms)
    {
        // A term with no fixed or repeated variables is already in its final form. Reusing it avoids
        // allocating another variable vector and monomial for every term in a large sum.
        bool hasFixedVariable = std::any_of(MT->variables.begin(), MT->variables.end(),
            [](const VariablePtr& variable) { return variable->lowerBound == variable->upperBound; });

        if(!hasFixedVariable && !hasRepeatedVariable(MT->variables))
        {
            addMonomialTerm(MT);
            continue;
        }

        double coefficient = MT->coefficient;
        Variables variables;
        std::unordered_set<VariablePtr> binaryVariables;

        for(auto& V : MT->variables)
        {
            if(V->lowerBound == V->upperBound)
                coefficient *= V->lowerBound;
            else if(V->properties.type != E_VariableType::Binary || binaryVariables.insert(V).second)
                variables.push_back(V);
        }

        if(extractSignomials && hasRepeatedVariable(variables))
        {
            SignomialElements elements;
            SignomialElementPositions positions;

            for(auto& V : variables)
            {
                if(auto position = positions.find(elements, V); position)
                    elements[*position]->power += 1.0;
                else
                    positions.add(elements, std::make_shared<SignomialElement>(V, 1.0));
            }

            signomialTerms.push_back(std::make_shared<SignomialTerm>(coefficient, elements));
        }
        else if(variables.size() == 0)
            newConstant += coefficient;
        else if(variables.size() == 1)
            addLinearTerm(std::make_shared<LinearTerm>(coefficient, variables[0]));
        else
            addMonomialTerm(std::make_shared<MonomialTerm>(coefficient, variables));
    }

    for(auto& ST : signomialTerms)
    {
        double coefficient = ST->coefficient;
        SignomialElements elements;
        SignomialElementPositions positions;

        // The powers of the same variable are added, e.g. x^0.5*x^-0.5 is x^0, and a variable with the power zero is
        // removed. The elements are not changed, since they may be shared with another term.
        for(auto& E : ST->elements)
        {
            if(E->variable->lowerBound == E->variable->upperBound)
            {
                coefficient *= std::pow(E->variable->lowerBound, E->power);
                continue;
            }

            if(auto position = positions.find(elements, E->variable); position)
                elements[*position]
                    = std::make_shared<SignomialElement>(E->variable, elements[*position]->power + E->power);
            else
                positions.add(elements, E);
        }

        elements.erase(std::remove_if(elements.begin(), elements.end(),
                           [](const SignomialElementPtr& E) { return (E->power == 0.0); }),
            elements.end());

        if(elements.size() == 0)
            newConstant += coefficient;
        else if(elements.size() == 1)
        {
            if(elements[0]->power == 1.0)
                addLinearTerm(std::make_shared<LinearTerm>(coefficient, elements[0]->variable));
            else if(elements[0]->power == 2.0)
                addQuadraticTerm(
                    std::make_shared<QuadraticTerm>(coefficient, elements[0]->variable, elements[0]->variable));
            else
                addSignomialTerm(std::make_shared<SignomialTerm>(coefficient, elements));
        }
        else
            addSignomialTerm(std::make_shared<SignomialTerm>(coefficient, elements));
    }

    // Terms that cancel, e.g., x*w - x*w from expanded products of sums, are removed as well
    newLinearTerms.erase(std::remove_if(newLinearTerms.begin(), newLinearTerms.end(),
                             [](const LinearTermPtr& term) { return term->coefficient == 0.0; }),
        newLinearTerms.end());

    newQuadraticTerms.erase(std::remove_if(newQuadraticTerms.begin(), newQuadraticTerms.end(),
                                [](const QuadraticTermPtr& term) { return term->coefficient == 0.0; }),
        newQuadraticTerms.end());

    newMonomialTerms.erase(std::remove_if(newMonomialTerms.begin(), newMonomialTerms.end(),
                               [](const MonomialTermPtr& term) { return term->coefficient == 0.0; }),
        newMonomialTerms.end());

    newSignomialTerms.erase(std::remove_if(newSignomialTerms.begin(), newSignomialTerms.end(),
                                [](const SignomialTermPtr& term) { return term->coefficient == 0.0; }),
        newSignomialTerms.end());

    if(nonlinearExpression != nullptr && !alreadySimplified)
        nonlinearExpression = simplify(nonlinearExpression);

    if(auto sharedOwnerProblem = expression->ownerProblem.lock())
    {
        for(auto& T : newLinearTerms)
            T->takeOwnership(sharedOwnerProblem);

        for(auto& T : newQuadraticTerms)
            T->takeOwnership(sharedOwnerProblem);

        for(auto& T : newMonomialTerms)
            T->takeOwnership(sharedOwnerProblem);

        for(auto& T : newSignomialTerms)
            T->takeOwnership(sharedOwnerProblem);

        if(nonlinearExpression)
            nonlinearExpression->takeOwnership(sharedOwnerProblem);
    }

    return std::make_tuple(
        newLinearTerms, newQuadraticTerms, newMonomialTerms, newSignomialTerms, nonlinearExpression, newConstant);
}

void checkAndConvertObjectivesAndConstraints(
    ProblemPtr problem, bool extractMonomials, bool extractSignomials, bool extractQuadratics);

void simplifyNonlinearExpressions(
    ProblemPtr problem, bool extractMonomials, bool extractSignomials, bool extractQuadratics);

} // namespace SHOT
