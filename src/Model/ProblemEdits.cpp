/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.

   Applying the edits of presolve to a problem.
*/

#include "Problem.h"

#include "../Debug/ReferenceSolution.h"
#include "../Debug/RunRecord.h"
#include "../Output.h"
#include "../Settings.h"

#include "NonlinearExpressions.h"
#include "Simplifications.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <optional>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <stdexcept>
#include <typeinfo>

namespace SHOT
{

namespace
{

    // The parts of a constraint or an objective function, which have different classes but the same kinds of terms
    struct FunctionParts
    {
        LinearTerms* linearTerms = nullptr;
        QuadraticTerms* quadraticTerms = nullptr;
        MonomialTerms* monomialTerms = nullptr;
        SignomialTerms* signomialTerms = nullptr;
        NonlinearExpressionPtr* nonlinearExpression = nullptr;
        double* constant = nullptr;

        E_Convexity userFunctionConvexity = E_Convexity::NotSet;
        bool hasNonalgebraicPart = false;
        bool isPresolveProtected = false;
    };

    FunctionParts getParts(const NumericConstraintPtr& constraint)
    {
        FunctionParts parts;
        parts.constant = &constraint->constant;
        parts.userFunctionConvexity = constraint->properties.userFunctionConvexity;
        parts.hasNonalgebraicPart = constraint->properties.hasNonalgebraicPart;
        parts.isPresolveProtected = constraint->properties.isPresolveProtected;

        // A nonlinear constraint is also quadratic and linear, and a quadratic one also linear. The exact type is
        // checked first, since a dynamic cast is slow for the many constraints of a large problem.
        const NumericConstraint& object = *constraint;
        const auto& type = typeid(object);
        LinearConstraintPtr linear;
        QuadraticConstraintPtr quadratic;
        NonlinearConstraintPtr nonlinear;

        if(type == typeid(LinearConstraint))
            linear = std::static_pointer_cast<LinearConstraint>(constraint);
        else if(type == typeid(QuadraticConstraint))
        {
            quadratic = std::static_pointer_cast<QuadraticConstraint>(constraint);
            linear = quadratic;
        }
        else if(type == typeid(NonlinearConstraint))
        {
            nonlinear = std::static_pointer_cast<NonlinearConstraint>(constraint);
            quadratic = nonlinear;
            linear = nonlinear;
        }
        else
        {
            linear = std::dynamic_pointer_cast<LinearConstraint>(constraint);
            quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(constraint);
            nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(constraint);
        }

        if(linear)
            parts.linearTerms = &linear->linearTerms;

        if(quadratic)
            parts.quadraticTerms = &quadratic->quadraticTerms;

        if(nonlinear)
        {
            parts.monomialTerms = &nonlinear->monomialTerms;
            parts.signomialTerms = &nonlinear->signomialTerms;
            parts.nonlinearExpression = &nonlinear->nonlinearExpression;
        }

        return (parts);
    }

    FunctionParts getParts(const ObjectiveFunctionPtr& objective)
    {
        FunctionParts parts;
        parts.constant = &objective->constant;
        parts.userFunctionConvexity = objective->properties.userFunctionConvexity;
        parts.hasNonalgebraicPart = objective->properties.hasNonalgebraicPart;

        if(auto linear = std::dynamic_pointer_cast<LinearObjectiveFunction>(objective))
            parts.linearTerms = &linear->linearTerms;

        if(auto quadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective))
            parts.quadraticTerms = &quadratic->quadraticTerms;

        if(auto nonlinear = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective))
        {
            parts.monomialTerms = &nonlinear->monomialTerms;
            parts.signomialTerms = &nonlinear->signomialTerms;
            parts.nonlinearExpression = &nonlinear->nonlinearExpression;
        }

        return (parts);
    }

    bool containsVariable(const NonlinearExpressionPtr& expression, const VariablePtr& variable)
    {
        if(!expression)
            return (false);

        if(auto node = std::dynamic_pointer_cast<ExpressionVariable>(expression))
            return (node->variable == variable);

        if(auto node = std::dynamic_pointer_cast<ExpressionUnary>(expression))
            return (containsVariable(node->child, variable));

        if(auto node = std::dynamic_pointer_cast<ExpressionBinary>(expression))
            return (containsVariable(node->firstChild, variable) || containsVariable(node->secondChild, variable));

        if(auto node = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            return (std::any_of(node->children.begin(), node->children.end(),
                [variable](const NonlinearExpressionPtr& child) { return (containsVariable(child, variable)); }));
        }

        return (false);
    }

    // Replaces the variable in an expression, in place, with a new copy of the replacement for each occurrence
    NonlinearExpressionPtr replaceVariable(const NonlinearExpressionPtr& expression, const VariablePtr& variable,
        const std::function<NonlinearExpressionPtr()>& createReplacement)
    {
        if(auto variableNode = std::dynamic_pointer_cast<ExpressionVariable>(expression))
            return (variableNode->variable == variable ? createReplacement() : expression);

        if(auto unaryNode = std::dynamic_pointer_cast<ExpressionUnary>(expression))
        {
            unaryNode->child = replaceVariable(unaryNode->child, variable, createReplacement);
        }
        else if(auto binaryNode = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        {
            binaryNode->firstChild = replaceVariable(binaryNode->firstChild, variable, createReplacement);
            binaryNode->secondChild = replaceVariable(binaryNode->secondChild, variable, createReplacement);
        }
        else if(auto generalNode = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            for(auto& child : generalNode->children)
                child = replaceVariable(child, variable, createReplacement);
        }

        return (expression);
    }

    void addExpression(NonlinearExpressionPtr& expression, NonlinearExpressionPtr term)
    {
        expression = expression ? std::make_shared<ExpressionSum>(expression, std::move(term)) : std::move(term);
    }

    bool isInteger(double value) { return (std::isfinite(value) && value == std::round(value)); }

    // Replaces x_k with factor * x_j + offset in the function. Returns whether the function used x_k.
    bool substituteInFunction(FunctionParts& parts, const VariablePtr& eliminated, const VariablePtr& representative,
        double factor, double offset)
    {
        bool isChanged = false;

        auto createReplacement = [&]() -> NonlinearExpressionPtr
        {
            NonlinearExpressionPtr replacement = std::make_shared<ExpressionVariable>(representative);

            if(factor != 1.0)
                replacement
                    = std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(factor), replacement);

            if(offset != 0.0)
                replacement
                    = std::make_shared<ExpressionSum>(replacement, std::make_shared<ExpressionConstant>(offset));

            return (replacement);
        };

        // Terms whose coefficient becomes zero when merged with the substituted terms are removed
        LinearTerms addedLinearTerms;
        QuadraticTerms addedQuadraticTerms;

        if(parts.linearTerms)
        {
            for(auto it = parts.linearTerms->begin(); it != parts.linearTerms->end();)
            {
                if((*it)->variable != eliminated)
                {
                    ++it;
                    continue;
                }

                double coefficient = (*it)->coefficient;
                it = parts.linearTerms->erase(it);

                addedLinearTerms.add(std::make_shared<LinearTerm>(coefficient * factor, representative));
                *parts.constant += coefficient * offset;
                isChanged = true;
            }
        }

        if(parts.quadraticTerms)
        {
            for(auto it = parts.quadraticTerms->begin(); it != parts.quadraticTerms->end();)
            {
                auto& T = *it;
                bool isFirst = (T->firstVariable == eliminated);
                bool isSecond = (T->secondVariable == eliminated);

                if(!isFirst && !isSecond)
                {
                    ++it;
                    continue;
                }

                double coefficient = T->coefficient;

                if(isFirst && isSecond)
                {
                    // c * (a * x_j + b)^2 = c * a^2 * x_j^2 + 2 * c * a * b * x_j + c * b^2
                    addedQuadraticTerms.add(
                        std::make_shared<QuadraticTerm>(coefficient * factor * factor, representative, representative));
                    addedLinearTerms.add(
                        std::make_shared<LinearTerm>(2.0 * coefficient * factor * offset, representative));
                    *parts.constant += coefficient * offset * offset;
                }
                else
                {
                    // c * (a * x_j + b) * x_m = c * a * x_j * x_m + c * b * x_m
                    auto other = isFirst ? T->secondVariable : T->firstVariable;
                    addedQuadraticTerms.add(
                        std::make_shared<QuadraticTerm>(coefficient * factor, representative, other));
                    addedLinearTerms.add(std::make_shared<LinearTerm>(coefficient * offset, other));
                }

                it = parts.quadraticTerms->erase(it);
                isChanged = true;
            }
        }

        // Monomial and signomial terms with x_k become expressions, since a monomial or signomial term of an affine
        // expression is not one of a variable
        if(parts.monomialTerms)
        {
            for(auto it = parts.monomialTerms->begin(); it != parts.monomialTerms->end();)
            {
                auto& T = *it;

                if(std::none_of(T->variables.begin(), T->variables.end(),
                       [&eliminated](const VariablePtr& V) { return (V == eliminated); }))
                {
                    ++it;
                    continue;
                }

                NonlinearExpressions factors;

                if(T->coefficient != 1.0)
                    factors.add(std::make_shared<ExpressionConstant>(T->coefficient));

                for(auto& V : T->variables)
                    factors.add(V == eliminated ? createReplacement() : std::make_shared<ExpressionVariable>(V));

                addExpression(*parts.nonlinearExpression, std::make_shared<ExpressionProduct>(factors));
                it = parts.monomialTerms->erase(it);
                isChanged = true;
            }
        }

        if(parts.signomialTerms)
        {
            for(auto it = parts.signomialTerms->begin(); it != parts.signomialTerms->end();)
            {
                auto& T = *it;

                if(std::none_of(T->elements.begin(), T->elements.end(),
                       [&eliminated](const SignomialElementPtr& E) { return (E->variable == eliminated); }))
                {
                    ++it;
                    continue;
                }

                NonlinearExpressions factors;

                if(T->coefficient != 1.0)
                    factors.add(std::make_shared<ExpressionConstant>(T->coefficient));

                for(auto& E : T->elements)
                {
                    NonlinearExpressionPtr base = (E->variable == eliminated)
                        ? createReplacement()
                        : NonlinearExpressionPtr(std::make_shared<ExpressionVariable>(E->variable));

                    if(E->power == 1.0)
                        factors.add(base);
                    else
                        factors.add(
                            std::make_shared<ExpressionPower>(base, std::make_shared<ExpressionConstant>(E->power)));
                }

                addExpression(*parts.nonlinearExpression, std::make_shared<ExpressionProduct>(factors));
                it = parts.signomialTerms->erase(it);
                isChanged = true;
            }
        }

        if(parts.nonlinearExpression && containsVariable(*parts.nonlinearExpression, eliminated))
        {
            *parts.nonlinearExpression = replaceVariable(*parts.nonlinearExpression, eliminated, createReplacement);
            isChanged = true;
        }

        // The new terms are merged with the existing ones of the same variables, all at once, since merging them one
        // by one searches all terms for each new one
        addedLinearTerms.erase(std::remove_if(addedLinearTerms.begin(), addedLinearTerms.end(),
                                   [](const LinearTermPtr& T) { return (T->coefficient == 0.0); }),
            addedLinearTerms.end());

        addedQuadraticTerms.erase(std::remove_if(addedQuadraticTerms.begin(), addedQuadraticTerms.end(),
                                      [](const QuadraticTermPtr& T) { return (T->coefficient == 0.0); }),
            addedQuadraticTerms.end());

        if(!addedLinearTerms.empty())
            parts.linearTerms->add(addedLinearTerms);

        if(!addedQuadraticTerms.empty())
            parts.quadraticTerms->add(addedQuadraticTerms);

        if(parts.linearTerms)
        {
            parts.linearTerms->erase(std::remove_if(parts.linearTerms->begin(), parts.linearTerms->end(),
                                         [&representative](const LinearTermPtr& T)
                                         { return (T->coefficient == 0.0 && T->variable == representative); }),
                parts.linearTerms->end());
        }

        if(parts.quadraticTerms)
        {
            parts.quadraticTerms->erase(
                std::remove_if(parts.quadraticTerms->begin(), parts.quadraticTerms->end(),
                    [&representative](const QuadraticTermPtr& T)
                    {
                        return (T->coefficient == 0.0
                            && (T->firstVariable == representative || T->secondVariable == representative));
                    }),
                parts.quadraticTerms->end());
        }

        if(isChanged)
        {
            if(parts.linearTerms)
                parts.linearTerms->invalidateProperties();

            if(parts.quadraticTerms)
                parts.quadraticTerms->invalidateProperties();

            if(parts.monomialTerms)
                parts.monomialTerms->invalidateProperties();

            if(parts.signomialTerms)
                parts.signomialTerms->invalidateProperties();
        }

        return (isChanged);
    }

    // Whether the fixed x_k can be replaced by its value in the signomial terms of the function, i.e., whether each
    // power of the value is finite, which it is not for a negative power of zero
    // Whether the variable is in the quadratic, monomial or signomial terms or the nonlinear expression of the function
    bool isInNonlinearPart(const FunctionParts& parts, const VariablePtr& variable)
    {
        if(parts.quadraticTerms
            && std::any_of(parts.quadraticTerms->begin(), parts.quadraticTerms->end(),
                [&variable](const auto& T) { return (T->firstVariable == variable || T->secondVariable == variable); }))
            return (true);

        if(parts.monomialTerms
            && std::any_of(parts.monomialTerms->begin(), parts.monomialTerms->end(), [&variable](const auto& T)
                { return (std::find(T->variables.begin(), T->variables.end(), variable) != T->variables.end()); }))
            return (true);

        if(parts.signomialTerms
            && std::any_of(parts.signomialTerms->begin(), parts.signomialTerms->end(),
                [&variable](const auto& T)
                {
                    return (std::any_of(T->elements.begin(), T->elements.end(),
                        [&variable](const auto& E) { return (E->variable == variable); }));
                }))
            return (true);

        return (parts.nonlinearExpression && containsVariable(*parts.nonlinearExpression, variable));
    }

    // Adds scale * h(y) to the target, where the definition is coefficient * x_k + h(y) + constant, with new terms and
    // a copy of the expression. The target must have the parts that h has. Returns whether an expression was added.
    bool addScaledDefinition(
        FunctionParts& target, const FunctionParts& definition, const VariablePtr& eliminated, double scale)
    {
        // The terms are merged all at once, since merging them one by one searches all terms of the target for each
        LinearTerms scaledLinearTerms;

        for(auto& T : *definition.linearTerms)
        {
            if(T->variable != eliminated && T->coefficient != 0.0)
                scaledLinearTerms.push_back(std::make_shared<LinearTerm>(scale * T->coefficient, T->variable));
        }

        if(!scaledLinearTerms.empty())
            target.linearTerms->add(scaledLinearTerms);

        if(definition.quadraticTerms)
        {
            QuadraticTerms scaledQuadraticTerms;

            for(auto& T : *definition.quadraticTerms)
            {
                if(T->coefficient != 0.0)
                    scaledQuadraticTerms.push_back(
                        std::make_shared<QuadraticTerm>(scale * T->coefficient, T->firstVariable, T->secondVariable));
            }

            if(!scaledQuadraticTerms.empty())
                target.quadraticTerms->add(scaledQuadraticTerms);
        }

        if(definition.monomialTerms)
        {
            for(auto& T : *definition.monomialTerms)
                target.monomialTerms->add(std::make_shared<MonomialTerm>(scale * T->coefficient, T->variables));
        }

        if(definition.signomialTerms)
        {
            for(auto& T : *definition.signomialTerms)
            {
                SignomialElements elements;

                for(auto& E : T->elements)
                    elements.push_back(std::make_shared<SignomialElement>(E->variable, E->power));

                target.signomialTerms->add(std::make_shared<SignomialTerm>(scale * T->coefficient, elements));
            }
        }

        // Terms that cancel when merged are removed
        target.linearTerms->erase(std::remove_if(target.linearTerms->begin(), target.linearTerms->end(),
                                      [](const LinearTermPtr& T) { return (T->coefficient == 0.0); }),
            target.linearTerms->end());
        target.linearTerms->invalidateProperties();

        if(target.quadraticTerms)
        {
            target.quadraticTerms->erase(std::remove_if(target.quadraticTerms->begin(), target.quadraticTerms->end(),
                                             [](const QuadraticTermPtr& T) { return (T->coefficient == 0.0); }),
                target.quadraticTerms->end());
            target.quadraticTerms->invalidateProperties();
        }

        if(target.monomialTerms)
            target.monomialTerms->invalidateProperties();

        if(target.signomialTerms)
            target.signomialTerms->invalidateProperties();

        if(!definition.nonlinearExpression || !*definition.nonlinearExpression)
            return (false);

        NonlinearExpressionPtr copy = copyNonlinearExpression(definition.nonlinearExpression->get(), nullptr, true);

        if(scale == -1.0)
            copy = std::make_shared<ExpressionNegate>(copy);
        else if(scale != 1.0)
            copy = std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(scale), copy);

        addExpression(*target.nonlinearExpression, copy);
        return (true);
    }

    bool canFoldInFunction(const FunctionParts& parts, const VariablePtr& fixed, double value)
    {
        if(!parts.signomialTerms)
            return (true);

        for(auto& T : *parts.signomialTerms)
        {
            for(auto& E : T->elements)
            {
                if(E->variable == fixed && !std::isfinite(std::pow(value, E->power)))
                    return (false);
            }
        }

        return (true);
    }

    // Replaces the fixed x_k with its value in the quadratic, monomial and signomial terms and the nonlinear expression
    // of the function, so that, e.g., x_k * x_m becomes the linear term value * x_m. Its linear terms are kept. Returns
    // whether the function used x_k in these parts, and sets isExpressionChanged if the nonlinear expression did.
    bool foldInFunction(FunctionParts& parts, const VariablePtr& fixed, double value, bool& isExpressionChanged)
    {
        bool isChanged = false;

        // The terms are replaced by new ones, and the existing terms are not changed
        LinearTerms addedLinearTerms;
        QuadraticTerms addedQuadraticTerms;
        SignomialTerms addedSignomialTerms;

        // A product of the remaining variables with a coefficient, as a constant, linear, quadratic or monomial term
        auto addProduct = [&](double coefficient, const Variables& variables)
        {
            if(coefficient == 0.0)
                return;

            if(variables.size() == 0)
                *parts.constant += coefficient;
            else if(variables.size() == 1)
                addedLinearTerms.add(std::make_shared<LinearTerm>(coefficient, variables[0]));
            else if(variables.size() == 2)
                addedQuadraticTerms.add(std::make_shared<QuadraticTerm>(coefficient, variables[0], variables[1]));
            else
                parts.monomialTerms->add(std::make_shared<MonomialTerm>(coefficient, variables));
        };

        if(parts.quadraticTerms)
        {
            for(auto it = parts.quadraticTerms->begin(); it != parts.quadraticTerms->end();)
            {
                auto& T = *it;
                bool isFirst = (T->firstVariable == fixed);
                bool isSecond = (T->secondVariable == fixed);

                if(!isFirst && !isSecond)
                {
                    ++it;
                    continue;
                }

                if(isFirst && isSecond)
                    addProduct(T->coefficient * value * value, { });
                else
                    addProduct(T->coefficient * value, { isFirst ? T->secondVariable : T->firstVariable });

                it = parts.quadraticTerms->erase(it);
                isChanged = true;
            }
        }

        // New monomial terms are added to the end, and are without x_k
        if(parts.monomialTerms)
        {
            size_t numberOfTerms = parts.monomialTerms->size();

            for(size_t i = 0; i < numberOfTerms;)
            {
                auto T = (*parts.monomialTerms)[i];

                if(std::none_of(T->variables.begin(), T->variables.end(),
                       [&fixed](const VariablePtr& V) { return (V == fixed); }))
                {
                    i++;
                    continue;
                }

                double coefficient = T->coefficient;
                Variables remaining;

                for(auto& V : T->variables)
                {
                    if(V == fixed)
                        coefficient *= value;
                    else
                        remaining.push_back(V);
                }

                parts.monomialTerms->erase(parts.monomialTerms->begin() + static_cast<long>(i));
                numberOfTerms--;
                addProduct(coefficient, remaining);
                isChanged = true;
            }
        }

        if(parts.signomialTerms)
        {
            for(auto it = parts.signomialTerms->begin(); it != parts.signomialTerms->end();)
            {
                auto& T = *it;

                if(std::none_of(T->elements.begin(), T->elements.end(),
                       [&fixed](const SignomialElementPtr& E) { return (E->variable == fixed); }))
                {
                    ++it;
                    continue;
                }

                double coefficient = T->coefficient;
                SignomialElements remaining;

                for(auto& E : T->elements)
                {
                    if(E->variable == fixed)
                        coefficient *= std::pow(value, E->power);
                    else
                        remaining.push_back(std::make_shared<SignomialElement>(E->variable, E->power));
                }

                it = parts.signomialTerms->erase(it);
                isChanged = true;

                if(coefficient == 0.0)
                    continue;

                if(remaining.empty())
                    *parts.constant += coefficient;
                else if(remaining.size() == 1 && remaining[0]->power == 1.0)
                    addedLinearTerms.add(std::make_shared<LinearTerm>(coefficient, remaining[0]->variable));
                else
                    addedSignomialTerms.push_back(std::make_shared<SignomialTerm>(coefficient, remaining));
            }

            // Added after the loop, so that the loop does not reach them
            for(auto& T : addedSignomialTerms)
                parts.signomialTerms->add(T);
        }

        if(parts.nonlinearExpression && containsVariable(*parts.nonlinearExpression, fixed))
        {
            *parts.nonlinearExpression = replaceVariable(*parts.nonlinearExpression, fixed,
                [value]() -> NonlinearExpressionPtr { return (std::make_shared<ExpressionConstant>(value)); });
            isChanged = true;
            isExpressionChanged = true;
        }

        if(!isChanged)
            return (false);

        // The terms are merged all at once, since merging them one by one searches all terms for each new one
        LinearTerms newLinearTerms;

        for(auto& T : addedLinearTerms)
            newLinearTerms.push_back(std::make_shared<LinearTerm>(T->coefficient, T->variable));

        QuadraticTerms newQuadraticTerms;

        for(auto& T : addedQuadraticTerms)
            newQuadraticTerms.push_back(
                std::make_shared<QuadraticTerm>(T->coefficient, T->firstVariable, T->secondVariable));

        if(!newLinearTerms.empty())
            parts.linearTerms->add(newLinearTerms);

        if(!newQuadraticTerms.empty())
            parts.quadraticTerms->add(newQuadraticTerms);

        // Terms whose coefficients have cancelled are removed
        parts.linearTerms->erase(std::remove_if(parts.linearTerms->begin(), parts.linearTerms->end(),
                                     [](const LinearTermPtr& T) { return (T->coefficient == 0.0); }),
            parts.linearTerms->end());

        if(parts.quadraticTerms)
        {
            parts.quadraticTerms->erase(std::remove_if(parts.quadraticTerms->begin(), parts.quadraticTerms->end(),
                                            [](const QuadraticTermPtr& T) { return (T->coefficient == 0.0); }),
                parts.quadraticTerms->end());
        }

        parts.linearTerms->invalidateProperties();

        if(parts.quadraticTerms)
            parts.quadraticTerms->invalidateProperties();

        if(parts.monomialTerms)
            parts.monomialTerms->invalidateProperties();

        if(parts.signomialTerms)
            parts.signomialTerms->invalidateProperties();

        return (true);
    }

    // The expression h(y) of an equality coefficient * x_k + q * h(y) = c that defines it, as a single quadratic,
    // monomial or signomial term with the coefficient q, or as a nonlinear expression q * h(y), where q is a constant
    // factor or a negation of it
    struct DefinedExpression
    {
        QuadraticTermPtr quadraticTerm;
        MonomialTermPtr monomialTerm;
        SignomialTermPtr signomialTerm;
        NonlinearExpressionPtr expression;

        double q = 1.0;
        double coefficient = 0.0;

        // The side of the equality minus its constant
        double value = 0.0;

        // A variable of h(y), which each occurrence of h(y) has
        VariablePtr variable;
    };

    std::optional<DefinedExpression> getDefinedExpression(
        const NumericConstraintPtr& definition, const FunctionParts& parts, const VariablePtr& defined)
    {
        if(!parts.linearTerms || definition->valueLHS != definition->valueRHS || !std::isfinite(definition->valueRHS)
            || std::abs(definition->valueRHS) >= SHOT_DBL_MAX)
            return (std::nullopt);

        DefinedExpression result;

        // x_k is the only variable of the linear terms
        for(auto& T : *parts.linearTerms)
        {
            if(T->variable == defined)
                result.coefficient += T->coefficient;
            else if(T->coefficient != 0.0)
                return (std::nullopt);
        }

        if(result.coefficient == 0.0 || !std::isfinite(result.coefficient))
            return (std::nullopt);

        size_t numberOfParts = (parts.quadraticTerms ? parts.quadraticTerms->size() : 0)
            + (parts.monomialTerms ? parts.monomialTerms->size() : 0)
            + (parts.signomialTerms ? parts.signomialTerms->size() : 0)
            + ((parts.nonlinearExpression && *parts.nonlinearExpression) ? 1 : 0);

        if(numberOfParts != 1 || isInNonlinearPart(parts, defined))
            return (std::nullopt);

        if(parts.quadraticTerms && parts.quadraticTerms->size() == 1)
        {
            result.quadraticTerm = (*parts.quadraticTerms)[0];
            result.q = result.quadraticTerm->coefficient;
            result.variable = result.quadraticTerm->firstVariable;
        }
        else if(parts.monomialTerms && parts.monomialTerms->size() == 1)
        {
            result.monomialTerm = (*parts.monomialTerms)[0];
            result.q = result.monomialTerm->coefficient;
            result.variable = result.monomialTerm->variables.size() == 0 ? nullptr : result.monomialTerm->variables[0];
        }
        else if(parts.signomialTerms && parts.signomialTerms->size() == 1)
        {
            result.signomialTerm = (*parts.signomialTerms)[0];
            result.q = result.signomialTerm->coefficient;
            result.variable
                = result.signomialTerm->elements.empty() ? nullptr : result.signomialTerm->elements[0]->variable;
        }
        else
        {
            std::tie(result.expression, result.q) = splitConstantFactor(*parts.nonlinearExpression);
            Variables variables;
            result.expression->appendNonlinearVariables(variables);
            result.variable = variables.size() == 0 ? nullptr : variables[0];
        }

        if(!result.variable || result.q == 0.0 || !std::isfinite(result.q))
            return (std::nullopt);

        result.value = definition->valueRHS - *parts.constant;
        return (result);
    }

    // Whether two lists of variables have the same variables, with the same number of occurrences of each
    bool isSameVariables(const Variables& first, const Variables& second)
    {
        if(first.size() != second.size())
            return (false);

        std::vector<int> firstIndexes, secondIndexes;

        for(auto& V : first)
            firstIndexes.push_back(V->getIndex());

        for(auto& V : second)
            secondIndexes.push_back(V->getIndex());

        std::sort(firstIndexes.begin(), firstIndexes.end());
        std::sort(secondIndexes.begin(), secondIndexes.end());
        return (firstIndexes == secondIndexes);
    }

    bool isSameQuadraticTerm(const QuadraticTermPtr& term, const DefinedExpression& defined)
    {
        if(!defined.quadraticTerm)
            return (false);

        auto& D = defined.quadraticTerm;
        return ((term->firstVariable == D->firstVariable && term->secondVariable == D->secondVariable)
            || (term->firstVariable == D->secondVariable && term->secondVariable == D->firstVariable));
    }

    bool isSameMonomialTerm(const MonomialTermPtr& term, const DefinedExpression& defined)
    {
        return (defined.monomialTerm && isSameVariables(term->variables, defined.monomialTerm->variables));
    }

    bool isSameSignomialTerm(const SignomialTermPtr& term, const DefinedExpression& defined)
    {
        if(!defined.signomialTerm || term->elements.size() != defined.signomialTerm->elements.size())
            return (false);

        std::vector<std::pair<int, double>> first, second;

        for(auto& E : term->elements)
            first.emplace_back(E->variable->getIndex(), E->power);

        for(auto& E : defined.signomialTerm->elements)
            second.emplace_back(E->variable->getIndex(), E->power);

        std::sort(first.begin(), first.end());
        std::sort(second.begin(), second.end());
        return (first == second);
    }

    // Whether the node of an expression is h(y), also as a product of the variables of a quadratic or monomial term
    bool isDefinedExpression(const NonlinearExpressionPtr& node, const DefinedExpression& defined)
    {
        if(!node)
            return (false);

        if(defined.expression)
            return (isStructurallyEqual(node, defined.expression));

        if(defined.signomialTerm)
            return (false);

        if(auto square = std::dynamic_pointer_cast<ExpressionSquare>(node))
        {
            auto base = std::dynamic_pointer_cast<ExpressionVariable>(square->child);

            return (base && defined.quadraticTerm && defined.quadraticTerm->firstVariable == base->variable
                && defined.quadraticTerm->secondVariable == base->variable);
        }

        auto product = std::dynamic_pointer_cast<ExpressionProduct>(node);

        if(!product)
            return (false);

        Variables factors;

        for(auto& child : product->children)
        {
            auto factor = std::dynamic_pointer_cast<ExpressionVariable>(child);

            if(!factor)
                return (false);

            factors.push_back(factor->variable);
        }

        if(defined.quadraticTerm)
            return (isSameVariables(
                factors, Variables({ defined.quadraticTerm->firstVariable, defined.quadraticTerm->secondVariable })));

        return (isSameVariables(factors, defined.monomialTerm->variables));
    }

    // The multiple m of a term of a sum that is m * h(y), as h(y), -h(y) or a constant times h(y)
    std::optional<double> getMultipleOfDefinedExpression(
        const NonlinearExpressionPtr& term, const DefinedExpression& defined)
    {
        if(isDefinedExpression(term, defined))
            return (1.0);

        if(auto negation = std::dynamic_pointer_cast<ExpressionNegate>(term))
        {
            if(isDefinedExpression(negation->child, defined))
                return (-1.0);
        }

        if(auto product = std::dynamic_pointer_cast<ExpressionProduct>(term); product && product->children.size() == 2)
        {
            for(size_t i = 0; i < 2; i++)
            {
                auto factor = std::dynamic_pointer_cast<ExpressionConstant>(product->children[i]);

                if(factor && isDefinedExpression(product->children[1 - i], defined))
                    return (factor->constant);
            }
        }

        return (std::nullopt);
    }

    bool containsDefinedExpression(const NonlinearExpressionPtr& expression, const DefinedExpression& defined)
    {
        if(!expression)
            return (false);

        if(isDefinedExpression(expression, defined))
            return (true);

        if(auto node = std::dynamic_pointer_cast<ExpressionUnary>(expression))
            return (containsDefinedExpression(node->child, defined));

        if(auto node = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        {
            return (containsDefinedExpression(node->firstChild, defined)
                || containsDefinedExpression(node->secondChild, defined));
        }

        if(auto node = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            return (std::any_of(node->children.begin(), node->children.end(),
                [&defined](const NonlinearExpressionPtr& child)
                { return (containsDefinedExpression(child, defined)); }));
        }

        return (false);
    }

    // Replaces each node that is h(y), in place, with a new copy of the replacement, and counts them
    NonlinearExpressionPtr replaceDefinedExpressionNodes(const NonlinearExpressionPtr& expression,
        const DefinedExpression& defined, const std::function<NonlinearExpressionPtr()>& createReplacement,
        int& numberOfReplacements)
    {
        if(isDefinedExpression(expression, defined))
        {
            numberOfReplacements++;
            return (createReplacement());
        }

        if(auto unaryNode = std::dynamic_pointer_cast<ExpressionUnary>(expression))
        {
            unaryNode->child
                = replaceDefinedExpressionNodes(unaryNode->child, defined, createReplacement, numberOfReplacements);
        }
        else if(auto binaryNode = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        {
            binaryNode->firstChild = replaceDefinedExpressionNodes(
                binaryNode->firstChild, defined, createReplacement, numberOfReplacements);
            binaryNode->secondChild = replaceDefinedExpressionNodes(
                binaryNode->secondChild, defined, createReplacement, numberOfReplacements);
        }
        else if(auto generalNode = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            for(auto& child : generalNode->children)
                child = replaceDefinedExpressionNodes(child, defined, createReplacement, numberOfReplacements);
        }

        return (expression);
    }

    // Replaces h(y) with (c - coefficient * x_k) / q in the function: as linear terms where m * h(y) is a term of the
    // function, and inside its nonlinear expression. Returns the number of occurrences replaced, and sets
    // isExpressionChanged if the nonlinear expression has changed.
    int replaceDefinedExpressionInFunction(FunctionParts& parts, const DefinedExpression& defined,
        const VariablePtr& definedVariable, bool& isExpressionChanged)
    {
        int numberOfReplacements = 0;

        // The sum of the multiples m of the term q * h(y) of the definition that are replaced
        double multiple = 0.0;

        // A quadratic term is kept in a convex or concave quadratic form, e.g., x*y in x^2 + 2*x*y + y^2, since the
        // remaining terms would be nonconvex, and the form can be convex in one direction of an equality
        bool isQuadraticFormKept = false;

        if(parts.quadraticTerms && defined.quadraticTerm
            && std::any_of(parts.quadraticTerms->begin(), parts.quadraticTerms->end(),
                [&defined](const QuadraticTermPtr& term) { return (isSameQuadraticTerm(term, defined)); }))
        {
            parts.quadraticTerms->invalidateProperties();
            auto convexity = parts.quadraticTerms->getConvexity();
            isQuadraticFormKept = convexity == E_Convexity::Convex || convexity == E_Convexity::Concave;
        }

        if(parts.quadraticTerms && defined.quadraticTerm && !isQuadraticFormKept)
        {
            for(auto it = parts.quadraticTerms->begin(); it != parts.quadraticTerms->end();)
            {
                if(!isSameQuadraticTerm(*it, defined))
                {
                    ++it;
                    continue;
                }

                multiple += (*it)->coefficient / defined.q;
                it = parts.quadraticTerms->erase(it);
                numberOfReplacements++;
            }

            parts.quadraticTerms->invalidateProperties();
        }

        if(parts.monomialTerms && defined.monomialTerm)
        {
            for(auto it = parts.monomialTerms->begin(); it != parts.monomialTerms->end();)
            {
                if(!isSameMonomialTerm(*it, defined))
                {
                    ++it;
                    continue;
                }

                multiple += (*it)->coefficient / defined.q;
                it = parts.monomialTerms->erase(it);
                numberOfReplacements++;
            }
        }

        if(parts.signomialTerms && defined.signomialTerm)
        {
            for(auto it = parts.signomialTerms->begin(); it != parts.signomialTerms->end();)
            {
                if(!isSameSignomialTerm(*it, defined))
                {
                    ++it;
                    continue;
                }

                multiple += (*it)->coefficient / defined.q;
                it = parts.signomialTerms->erase(it);
                numberOfReplacements++;
            }
        }

        // A node of an expression is h(y) itself, also for a quadratic or monomial term, so a node m * h(y) is m / q
        // times the term q * h(y) of the definition
        if(parts.nonlinearExpression && *parts.nonlinearExpression)
        {
            auto& expression = *parts.nonlinearExpression;
            auto sum = std::dynamic_pointer_cast<ExpressionSum>(expression);
            bool isTerm = getMultipleOfDefinedExpression(expression, defined).has_value();

            if(!isTerm && sum)
            {
                isTerm = std::any_of(sum->children.begin(), sum->children.end(),
                    [&defined](const NonlinearExpressionPtr& child)
                    { return (getMultipleOfDefinedExpression(child, defined).has_value()); });
            }

            bool isInside = containsDefinedExpression(expression, defined);

            if(isTerm || isInside)
            {
                // The nodes of the expression can be shared with other functions, so a copy is changed
                expression = copyNonlinearExpression(expression.get(), nullptr, true);
                isExpressionChanged = true;

                if(auto termMultiple = getMultipleOfDefinedExpression(expression, defined))
                {
                    multiple += *termMultiple / defined.q;
                    expression = nullptr;
                    numberOfReplacements++;
                }
                else if(auto copiedSum = std::dynamic_pointer_cast<ExpressionSum>(expression))
                {
                    NonlinearExpressions remaining;

                    for(auto& child : copiedSum->children)
                    {
                        if(auto childMultiple = getMultipleOfDefinedExpression(child, defined))
                        {
                            multiple += *childMultiple / defined.q;
                            numberOfReplacements++;
                        }
                        else
                        {
                            remaining.add(child);
                        }
                    }

                    if(remaining.size() == 0)
                        expression = nullptr;
                    else if(remaining.size() == 1)
                        expression = remaining[0];
                    else
                        copiedSum->children = remaining;
                }

                if(expression)
                {
                    // h(y) = c / q - coefficient / q * x_k
                    double factor = -defined.coefficient / defined.q;
                    double offset = defined.value / defined.q;

                    auto createReplacement = [&]() -> NonlinearExpressionPtr
                    {
                        NonlinearExpressionPtr replacement = std::make_shared<ExpressionVariable>(definedVariable);

                        if(factor != 1.0)
                            replacement = std::make_shared<ExpressionProduct>(
                                std::make_shared<ExpressionConstant>(factor), replacement);

                        if(offset != 0.0)
                            replacement = std::make_shared<ExpressionSum>(
                                replacement, std::make_shared<ExpressionConstant>(offset));

                        return (replacement);
                    };

                    expression
                        = replaceDefinedExpressionNodes(expression, defined, createReplacement, numberOfReplacements);
                }
            }
        }

        if(numberOfReplacements == 0)
            return (0);

        // m * q * h(y) = m * c - m * coefficient * x_k
        if(multiple != 0.0)
        {
            *parts.constant += multiple * defined.value;

            LinearTerms addedLinearTerms;
            addedLinearTerms.add(std::make_shared<LinearTerm>(-multiple * defined.coefficient, definedVariable));
            parts.linearTerms->add(addedLinearTerms);

            parts.linearTerms->erase(std::remove_if(parts.linearTerms->begin(), parts.linearTerms->end(),
                                         [](const LinearTermPtr& T) { return (T->coefficient == 0.0); }),
                parts.linearTerms->end());
        }

        parts.linearTerms->invalidateProperties();

        if(parts.quadraticTerms)
            parts.quadraticTerms->invalidateProperties();

        if(parts.monomialTerms)
            parts.monomialTerms->invalidateProperties();

        if(parts.signomialTerms)
            parts.signomialTerms->invalidateProperties();

        return (numberOfReplacements);
    }

} // namespace

std::string getPresolveReductionClassName(E_PresolveReductionClass reductionClass)
{
    switch(reductionClass)
    {
    case E_PresolveReductionClass::Equivalent:
        return ("equivalent");
    case E_PresolveReductionClass::AllOptima:
        return ("all optima");
    case E_PresolveReductionClass::OneOptimum:
        return ("one optimum");
    case E_PresolveReductionClass::Cutoff:
        return ("cutoff");
    }

    return ("");
}

std::string describePresolveEditCause(const PresolveEdit& edit)
{
    auto reductionClass = getPresolveReductionClassName(edit.reductionClass);

    return (edit.reason.empty() ? reductionClass : edit.reason + " (" + reductionClass + ")");
}

void Problem::convertConstraintsWithoutNonlinearTerms()
{
    // A constraint is in one of the lists of linear, quadratic and nonlinear constraints, so only those in the last two
    // can have lost their nonlinear terms. The linear constraints, which can be most of the problem, are not checked.
    std::unordered_map<NumericConstraintPtr, LinearConstraintPtr> converted;
    std::vector<NumericConstraintPtr> candidates(quadraticConstraints.begin(), quadraticConstraints.end());
    candidates.insert(candidates.end(), nonlinearConstraints.begin(), nonlinearConstraints.end());

    for(auto& C : candidates)
    {
        auto parts = getParts(C);

        bool isLinear = (!parts.quadraticTerms || parts.quadraticTerms->size() == 0)
            && (!parts.monomialTerms || parts.monomialTerms->size() == 0)
            && (!parts.signomialTerms || parts.signomialTerms->size() == 0)
            && (!parts.nonlinearExpression || !*parts.nonlinearExpression);

        if(!isLinear)
            continue;

        auto linearConstraint = std::make_shared<LinearConstraint>(C->name, C->valueLHS, C->valueRHS);
        linearConstraint->index = C->index;
        linearConstraint->constant = C->constant;
        linearConstraint->linearTerms = *parts.linearTerms;
        linearConstraint->properties.isPresolveProtected = C->properties.isPresolveProtected;
        linearConstraint->takeOwnership(shared_from_this());
        converted.emplace(C, linearConstraint);
    }

    if(converted.empty())
        return;

    QuadraticConstraints remainingQuadraticConstraints;

    for(auto& C : quadraticConstraints)
    {
        if(converted.count(C) == 0)
            remainingQuadraticConstraints.push_back(C);
    }

    quadraticConstraints = std::move(remainingQuadraticConstraints);

    NonlinearConstraints remainingNonlinearConstraints;

    for(auto& C : nonlinearConstraints)
    {
        if(converted.count(C) == 0)
            remainingNonlinearConstraints.push_back(C);
    }

    nonlinearConstraints = std::move(remainingNonlinearConstraints);

    // The linear constraints are listed in the order of the constraints. The existing ones may not be, since
    // simplifying the expressions adds the constraints it makes linear at the end.
    std::unordered_set<NumericConstraintPtr> linear;
    linear.reserve(linearConstraints.size());

    for(auto& C : linearConstraints)
        linear.insert(C);

    linearConstraints.clear();

    for(auto& C : numericConstraints)
    {
        if(auto it = converted.find(C); it != converted.end())
        {
            C = it->second;
            linearConstraints.push_back(it->second);
        }
        else if(linear.count(C) > 0)
        {
            linearConstraints.push_back(std::dynamic_pointer_cast<LinearConstraint>(C));
        }
    }
}

void Problem::addEliminatedVariable(const PresolveSubstitution& substitution)
{
    eliminatedVariables.push_back(substitution);

    if(substitution.variableIndex < 0)
        return;

    auto index = static_cast<size_t>(substitution.variableIndex);

    if(index >= eliminatedVariableFlags.size())
        eliminatedVariableFlags.resize(std::max(index + 1, allVariables.size()), 0);

    eliminatedVariableFlags[index] = 1;
}

bool Problem::isEliminated(int variableIndex) const
{
    return (variableIndex >= 0 && static_cast<size_t>(variableIndex) < eliminatedVariableFlags.size()
        && eliminatedVariableFlags[static_cast<size_t>(variableIndex)]);
}

void Problem::setVariablePresolveProtected(int variableIndex, bool isProtected)
{
    if(variableIndex < 0 || variableIndex >= static_cast<int>(allVariables.size()))
        throw std::out_of_range(fmt::format("There is no variable with the index {}.", variableIndex));

    allVariables[variableIndex]->setPresolveProtected(isProtected);
}

void Problem::recoverEliminatedVariables(VectorDouble& point) const
{
    // A variable can be replaced by one that is eliminated later, which is then recovered first
    for(auto S = eliminatedVariables.rbegin(); S != eliminatedVariables.rend(); ++S)
    {
        if(static_cast<size_t>(std::max(S->variableIndex, S->representativeIndex)) >= point.size())
            continue;

        if(S->isAffine())
        {
            point[S->variableIndex] = S->factor * point[S->representativeIndex] + S->offset;
            continue;
        }

        // factor * x_k + h(x) = value, where the function of the removed equality is evaluated with the current value
        // of x_k, whose term is then subtracted
        double current = point[S->variableIndex];
        double remainder = S->definition->calculateFunctionValue(point) - S->factor * current;
        point[S->variableIndex] = (S->value - remainder) / S->factor;
    }

#ifndef NDEBUG
    // The recovery is exact up to rounding, so a violated definition means that it has missed or overwritten a value
    [[maybe_unused]] auto violation = getMaxEliminationViolation(point);
    assert(violation.index == -1 && "A recovered eliminated variable violates its definition");
#endif
}

PairIndexValue Problem::getMaxEliminationViolation(const VectorDouble& point) const
{
    // Rounding gives an error of a few units in the last place of the largest term, which can be much larger than the
    // terms below when they cancel, e.g., in (x + y)^2 with x close to -y. A value that recovery has missed or
    // overwritten is usually off by much more.
    const double tolerance = 1e-6;
    PairIndexValue maxViolation;

    for(auto& S : eliminatedVariables)
    {
        if(static_cast<size_t>(std::max(S.variableIndex, S.representativeIndex)) >= point.size())
            continue;

        double residual = 0.0;
        double scale = 1.0;

        if(S.isAffine())
        {
            double value = S.factor * point[S.representativeIndex];
            residual = point[S.variableIndex] - value - S.offset;
            scale = std::max({ scale, std::abs(point[S.variableIndex]), std::abs(value), std::abs(S.offset) });
        }
        else
        {
            double functionValue = S.definition->calculateFunctionValue(point);
            residual = functionValue - S.value;
            scale = std::max({ scale, std::abs(S.value), std::abs(S.factor * point[S.variableIndex]),
                std::abs(functionValue - S.factor * point[S.variableIndex]) });
        }

        // A definition that cannot be evaluated at the point, e.g., outside the domain of a function, is not checked
        if(!std::isfinite(residual))
            continue;

        double violation = std::abs(residual) / scale;

        if(violation > tolerance && violation > maxViolation.value)
            maxViolation = PairIndexValue(S.variableIndex, violation);
    }

    return (maxViolation);
}

std::tuple<int, double, double> Problem::translateVariableBounds(
    int variableIndex, double lowerBound, double upperBound) const
{
    auto isFinite = [](double bound) { return (std::isfinite(bound) && std::abs(bound) < SHOT_DBL_MAX); };

    // x_k = a * x_j + b in [l, u] is x_j in [(l - b) / a, (u - b) / a], with the ends swapped if a < 0. The
    // representative can itself have been eliminated later.
    for(auto& S : eliminatedVariables)
    {
        if(S.variableIndex != variableIndex)
            continue;

        // A bound on a variable defined by a nonlinear function is not a bound on one variable
        if(!S.isAffine())
            break;

        auto transform = [&](double bound, double infinity)
        { return (isFinite(bound) ? (bound - S.offset) / S.factor : infinity); };

        double lower = (S.factor > 0.0) ? transform(lowerBound, SHOT_DBL_MIN) : transform(upperBound, SHOT_DBL_MIN);
        double upper = (S.factor > 0.0) ? transform(upperBound, SHOT_DBL_MAX) : transform(lowerBound, SHOT_DBL_MAX);

        return (translateVariableBounds(S.representativeIndex, lower, upper));
    }

    return (std::make_tuple(variableIndex, lowerBound, upperBound));
}

void Problem::translateLinearFunction(std::vector<int>& indexes, VectorDouble& coefficients, double& constant) const
{
    std::vector<int> translatedIndexes;
    VectorDouble translatedCoefficients;

    for(size_t i = 0; i < indexes.size(); i++)
    {
        int index = indexes[i];
        double coefficient = coefficients[i];

        // c * x_k = c * a * x_j + c * b, repeated while the representative has also been eliminated
        for(bool isEliminatedIndex = true; isEliminatedIndex;)
        {
            // A variable defined by a nonlinear function is kept, since the function would not be linear
            auto S = std::find_if(eliminatedVariables.begin(), eliminatedVariables.end(),
                [index](const PresolveSubstitution& E) { return (E.variableIndex == index && E.isAffine()); });

            isEliminatedIndex = (S != eliminatedVariables.end());

            if(!isEliminatedIndex)
                break;

            constant += coefficient * S->offset;
            coefficient *= S->factor;
            index = S->representativeIndex;
        }

        auto position = std::find(translatedIndexes.begin(), translatedIndexes.end(), index);

        if(position != translatedIndexes.end())
        {
            translatedCoefficients[static_cast<size_t>(position - translatedIndexes.begin())] += coefficient;
            continue;
        }

        translatedIndexes.push_back(index);
        translatedCoefficients.push_back(coefficient);
    }

    indexes = std::move(translatedIndexes);
    coefficients = std::move(translatedCoefficients);
}

size_t Problem::getStateHash() const
{
    size_t hash = 0;

    auto combine
        = [&hash](auto value) { hash ^= std::hash<decltype(value)>()(value) + 0x9e3779b9 + (hash << 6) + (hash >> 2); };

    auto combineParts = [&](const FunctionParts& parts)
    {
        combine(*parts.constant);
        combine(parts.linearTerms ? parts.linearTerms->size() : 0);
        combine(parts.quadraticTerms ? parts.quadraticTerms->size() : 0);
        combine(parts.monomialTerms ? parts.monomialTerms->size() : 0);
        combine(parts.signomialTerms ? parts.signomialTerms->size() : 0);
        combine(parts.nonlinearExpression ? static_cast<const void*>(parts.nonlinearExpression->get()) : nullptr);

        if(parts.linearTerms)
        {
            for(auto& T : *parts.linearTerms)
                combine(T->coefficient);
        }
    };

    for(auto& V : allVariables)
    {
        combine(V->lowerBound);
        combine(V->upperBound);
    }

    combine(eliminatedVariables.size());

    for(auto& C : numericConstraints)
    {
        combine(static_cast<const void*>(C.get()));
        combine(C->valueLHS);
        combine(C->valueRHS);
        combineParts(getParts(C));
    }

    combineParts(getParts(objectiveFunction));

    return (hash);
}

PresolveEditResult Problem::applyPresolveEdits(const PresolveEdits& edits)
{
    PresolveEditResult result;
    result.statuses.resize(edits.size(), E_PresolveEditStatus::NotApplied);

    std::set<int> tightenedVariables;
    bool isStructureChanged = false;
    bool isExpressionChanged = false;

    auto isValidVariable = [this](int index) { return (index >= 0 && index < static_cast<int>(allVariables.size())); };

    // The constraints are removed from the lists once, after all edits, since a presolve step can remove many of them.
    // Until then, a constraint keeps its position in numericConstraints, which is its index, so a constraint is in the
    // problem if it is at its index and not removed. A set of all constraints would be built for each step.
    std::unordered_set<NumericConstraintPtr> removedConstraints;

    auto isInProblem = [this, &removedConstraints](const NumericConstraintPtr& constraint)
    {
        return (constraint && constraint->index >= 0 && constraint->index < static_cast<int>(numericConstraints.size())
            && numericConstraints[constraint->index] == constraint && removedConstraints.count(constraint) == 0);
    };

    auto removeFromProblem = [&](const NumericConstraintPtr& constraint) { removedConstraints.insert(constraint); };

#ifndef NDEBUG
    for(size_t i = 0; i < numericConstraints.size(); i++)
        assert(numericConstraints[i]->index == static_cast<int>(i));
#endif

    // The functions of the constraints and the objective, with the variables in them, found for the first edit that
    // needs them. A substitution adds the functions of the eliminated variable to its representative, and folding a
    // variable adds no variable, so they stay valid for the later edits.
    std::vector<std::pair<NumericConstraintPtr, FunctionParts>> indexedFunctions;
    bool areFunctionsIndexed = false;

    // The functions of a variable are found by its index, and through a map for a variable that is not in the problem
    std::vector<std::vector<size_t>> functionsOfVariableIndex;
    std::unordered_map<VariablePtr, std::vector<size_t>> functionsOfOtherVariable;

    auto functionsOf = [&](const VariablePtr& variable) -> std::vector<size_t>&
    {
        int index = variable->index;

        if(index >= 0 && index < static_cast<int>(functionsOfVariableIndex.size()) && allVariables[index] == variable)
            return (functionsOfVariableIndex[index]);

        return (functionsOfOtherVariable[variable]);
    };

    auto clearFunctionsOf = [&](const VariablePtr& variable) { functionsOf(variable).clear(); };

    auto indexFunctions = [&]()
    {
        areFunctionsIndexed = true;

        Variables nonlinearVariables;

        // Calls visit for each variable of the function, in place, without copying the variables to a list
        auto forEachVariable = [&nonlinearVariables](const FunctionParts& parts, auto&& visit)
        {
            if(parts.linearTerms)
            {
                for(auto& T : *parts.linearTerms)
                    visit(T->variable);
            }

            if(parts.quadraticTerms)
            {
                for(auto& T : *parts.quadraticTerms)
                {
                    visit(T->firstVariable);
                    visit(T->secondVariable);
                }
            }

            if(parts.monomialTerms)
            {
                for(auto& T : *parts.monomialTerms)
                {
                    for(auto& V : T->variables)
                        visit(V);
                }
            }

            if(parts.signomialTerms)
            {
                for(auto& T : *parts.signomialTerms)
                {
                    for(auto& E : T->elements)
                        visit(E->variable);
                }
            }

            if(parts.nonlinearExpression && *parts.nonlinearExpression)
            {
                nonlinearVariables.clear();
                (*parts.nonlinearExpression)->appendNonlinearVariables(nonlinearVariables);

                for(auto& V : nonlinearVariables)
                    visit(V);
            }
        };

        indexedFunctions.clear();
        indexedFunctions.reserve(numericConstraints.size() + 1);

        for(auto& C : numericConstraints)
        {
            if(isInProblem(C))
                indexedFunctions.emplace_back(C, getParts(C));
        }

        indexedFunctions.emplace_back(nullptr, getParts(objectiveFunction));

        // The functions of each variable in the problem are counted first, so that its list is allocated once
        auto isIndexed = [this](const VariablePtr& variable)
        {
            int index = variable->index;
            return (index >= 0 && index < static_cast<int>(allVariables.size()) && allVariables[index] == variable);
        };

        std::vector<size_t> numberOfFunctions(allVariables.size(), 0);
        std::vector<size_t> lastFunction(allVariables.size(), indexedFunctions.size());

        for(size_t index = 0; index < indexedFunctions.size(); index++)
        {
            forEachVariable(indexedFunctions[index].second,
                [&](const VariablePtr& V)
                {
                    if(isIndexed(V) && lastFunction[V->index] != index)
                    {
                        lastFunction[V->index] = index;
                        numberOfFunctions[V->index]++;
                    }
                });
        }

        functionsOfVariableIndex.assign(allVariables.size(), { });
        functionsOfOtherVariable.clear();

        for(size_t i = 0; i < allVariables.size(); i++)
            functionsOfVariableIndex[i].reserve(numberOfFunctions[i]);

        // The function is the last one of a variable already added for it
        for(size_t index = 0; index < indexedFunctions.size(); index++)
        {
            forEachVariable(indexedFunctions[index].second,
                [&](const VariablePtr& V)
                {
                    auto& functions = functionsOf(V);

                    if(functions.empty() || functions.back() != index)
                        functions.push_back(index);
                });
        }
    };

    // The functions of the variable that are still in the problem, i.e., the objective and the constraints not removed
    auto getFunctionsOfVariable = [&](const VariablePtr& variable)
    {
        if(!areFunctionsIndexed)
            indexFunctions();

        std::vector<size_t> indexes;

        for(size_t index : functionsOf(variable))
        {
            auto& constraint = indexedFunctions[index].first;

            if(!constraint || isInProblem(constraint))
                indexes.push_back(index);
        }

        return (indexes);
    };

    // Applies a bound and tells whether it tightened the variable or emptied its domain
    auto tightenBounds = [&](const VariablePtr& variable, double lowerBound, double upperBound)
    {
        int contradictionsBefore = numberOfBoundContradictions;

        if(variable->tightenBounds(Interval(lowerBound, upperBound)))
        {
            tightenedVariables.insert(variable->getIndex());
            return (E_PresolveEditStatus::Applied);
        }

        return (numberOfBoundContradictions > contradictionsBefore ? E_PresolveEditStatus::Infeasible
                                                                   : E_PresolveEditStatus::Unchanged);
    };

    auto isWithoutVariables = [](const FunctionParts& F)
    {
        return ((!F.linearTerms || F.linearTerms->size() == 0) && (!F.quadraticTerms || F.quadraticTerms->size() == 0)
            && (!F.monomialTerms || F.monomialTerms->size() == 0)
            && (!F.signomialTerms || F.signomialTerms->size() == 0)
            && (!F.nonlinearExpression || !*F.nonlinearExpression));
    };

    // Whether the constant of a constraint without variables fulfils its sides, with the presolve tolerances since the
    // constant is rounded
    auto isConstantFulfilled = [&](const NumericConstraintPtr& constraint)
    {
        double value = constraint->constant;
        double absoluteTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Absolute");
        double relativeTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Relative");
        auto margin = [&](double bound)
        { return (absoluteTolerance + relativeTolerance * std::max(std::abs(bound), std::abs(value))); };

        return (value >= constraint->valueLHS - margin(constraint->valueLHS)
            && value <= constraint->valueRHS + margin(constraint->valueRHS));
    };

    // A substitution or a folded variable can leave a constraint without variables. It is removed if its constant
    // fulfils its sides, and shows that the problem is infeasible otherwise, which is returned.
    // The first constraint of the current edit that is left without variables and cannot be fulfilled
    NumericConstraintPtr unfulfilledConstraint;

    auto removeConstantConstraints = [&](const std::vector<size_t>& functions, const NumericConstraintPtr& skipped)
    {
        bool isContradiction = false;

        for(size_t index : functions)
        {
            auto& [constraint, F] = indexedFunctions[index];

            if(!constraint || constraint == skipped || !isInProblem(constraint) || !isWithoutVariables(F))
                continue;

            if(isConstantFulfilled(constraint))
            {
                removeFromProblem(constraint);
                result.numberOfRemovedConstraints++;
            }
            else
            {
                isContradiction = true;

                if(!unfulfilledConstraint)
                    unfulfilledConstraint = constraint;
            }
        }

        return (isContradiction);
    };

    // A function that gets terms of a kind its class cannot hold, e.g., quadratic terms in a linear constraint, is
    // replaced by one of a class that can, with the same terms, also in the lists of constraints of each kind
    auto replaceInList = [](auto& list, const NumericConstraintPtr& old, const auto& replacement)
    {
        list.erase(std::remove_if(list.begin(), list.end(), [&old](const auto& C) { return (C == old); }), list.end());

        if(!replacement)
            return;

        auto position = std::find_if(
            list.begin(), list.end(), [&replacement](const auto& C) { return (C->index > replacement->index); });
        list.insert(position, replacement);
    };

    auto upgradeFunction = [&](size_t index, bool needsQuadratic, bool needsNonlinear)
    {
        auto& [constraint, parts] = indexedFunctions[index];

        if((!needsQuadratic || parts.quadraticTerms) && (!needsNonlinear || parts.monomialTerms))
            return;

        if(!constraint)
        {
            auto linear = std::dynamic_pointer_cast<LinearObjectiveFunction>(objectiveFunction);
            auto quadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objectiveFunction);

            std::shared_ptr<QuadraticObjectiveFunction> upgraded;

            if(needsNonlinear)
                upgraded = std::make_shared<NonlinearObjectiveFunction>(objectiveFunction->direction);
            else
                upgraded = std::make_shared<QuadraticObjectiveFunction>(objectiveFunction->direction);

            upgraded->constant = objectiveFunction->constant;

            if(linear)
                upgraded->linearTerms = linear->linearTerms;

            if(quadratic)
                upgraded->quadraticTerms = quadratic->quadraticTerms;

            objectiveFunction = upgraded;
            objectiveFunction->takeOwnership(shared_from_this());
            parts = getParts(objectiveFunction);
            return;
        }

        auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(constraint);
        std::shared_ptr<QuadraticConstraint> upgraded;

        if(needsNonlinear)
            upgraded
                = std::make_shared<NonlinearConstraint>(constraint->name, constraint->valueLHS, constraint->valueRHS);
        else
            upgraded
                = std::make_shared<QuadraticConstraint>(constraint->name, constraint->valueLHS, constraint->valueRHS);

        upgraded->index = constraint->index;
        upgraded->constant = constraint->constant;
        upgraded->linearTerms = *parts.linearTerms;
        upgraded->properties.isPresolveProtected = constraint->properties.isPresolveProtected;

        if(quadratic)
            upgraded->quadraticTerms = quadratic->quadraticTerms;

        upgraded->takeOwnership(shared_from_this());

        NumericConstraintPtr replacement = upgraded;
        std::replace(numericConstraints.begin(), numericConstraints.end(), constraint, replacement);

        auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(replacement);
        replaceInList(linearConstraints, constraint, LinearConstraintPtr());
        replaceInList(quadraticConstraints, constraint, nonlinear ? QuadraticConstraintPtr() : upgraded);
        replaceInList(nonlinearConstraints, constraint, nonlinear);

        constraint = replacement;
        parts = getParts(replacement);
    };

    // The bounds before the first edit that only holds for some optimal solutions are those that hold for every
    // feasible point, which the original problem gets
    auto saveGlobalBounds = [this](E_PresolveReductionClass reductionClass)
    {
        if(globalBounds
            || (reductionClass != E_PresolveReductionClass::AllOptima
                && reductionClass != E_PresolveReductionClass::OneOptimum))
            return;

        globalBounds.emplace();
        globalBounds->reserve(allVariables.size());

        for(auto& V : allVariables)
        {
            globalBounds->push_back({ V->lowerBound, V->upperBound, V->properties.hasLowerBoundBeenTightened,
                V->properties.hasUpperBoundBeenTightened, V->properties.hasArtificialLowerBound,
                V->properties.hasArtificialUpperBound });
        }
    };

    // The constraints whose side has been replaced by TightenCoefficientAndSide, so that another such edit, made from
    // the side before, is rejected
    std::unordered_set<NumericConstraintPtr> constraintsWithTightenedSide;

    auto boundChangeLog = getBoundChangeLog(env);
    auto reference = getReferenceSolution(env);

    for(size_t i = 0; i < edits.size(); i++)
    {
        auto& edit = edits[i];
        auto status = E_PresolveEditStatus::Rejected;

        std::optional<ScopedBoundChangeCause> boundCause;

        if(boundChangeLog && boundChangeLog->isContextNeeded())
            boundCause.emplace(boundChangeLog, describePresolveEditCause(edit));

        // The bounds of an edit that only keeps some optimal solutions can exclude a feasible reference
        std::optional<ScopedReferenceReductionClass> referenceClass;

        if(reference && reference->isActive())
            referenceClass.emplace(reference, edit.reductionClass);

        int contradictionsBeforeEdit = numberOfBoundContradictions;
        unfulfilledConstraint.reset();

        switch(edit.type)
        {
        case E_PresolveEditType::TightenVariableBounds:
        {
            if(!isValidVariable(edit.variableIndex) || isEliminated(edit.variableIndex) || std::isnan(edit.lowerBound)
                || std::isnan(edit.upperBound))
                break;

            auto& variable = allVariables[edit.variableIndex];

            if(edit.lowerBound > variable->lowerBound || edit.upperBound < variable->upperBound)
                saveGlobalBounds(edit.reductionClass);

            status = tightenBounds(variable, edit.lowerBound, edit.upperBound);
            break;
        }
        case E_PresolveEditType::RemoveConstraint:
        {
            if(!isInProblem(edit.constraint))
                break;

            if(edit.constraint->properties.isPresolveProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            removeFromProblem(edit.constraint);
            result.numberOfRemovedConstraints++;
            isStructureChanged = true;
            status = E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::RemoveConstraintSide:
        {
            if(!isInProblem(edit.constraint))
                break;

            if(edit.constraint->properties.isPresolveProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            auto& C = edit.constraint;
            bool isLower = (edit.side == E_ConstraintSide::Lower);

            if((isLower && C->valueLHS == SHOT_DBL_MIN) || (!isLower && C->valueRHS == SHOT_DBL_MAX))
            {
                status = E_PresolveEditStatus::Unchanged;
                break;
            }

            if(isLower)
                C->valueLHS = SHOT_DBL_MIN;
            else
                C->valueRHS = SHOT_DBL_MAX;

            result.numberOfRemovedConstraintSides++;

            // A constraint without sides restricts nothing
            if(C->valueLHS == SHOT_DBL_MIN && C->valueRHS == SHOT_DBL_MAX)
            {
                removeFromProblem(C);
                result.numberOfRemovedConstraints++;
            }

            isStructureChanged = true;
            status = E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::SetLinearCoefficient:
        {
            if(!isValidVariable(edit.variableIndex) || isEliminated(edit.variableIndex)
                || !std::isfinite(edit.coefficient))
                break;

            if(edit.constraint && !isInProblem(edit.constraint))
                break;

            if(edit.constraint && edit.constraint->properties.isPresolveProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            auto parts = edit.constraint ? getParts(edit.constraint) : getParts(objectiveFunction);

            if(!parts.linearTerms || parts.hasNonalgebraicPart)
                break;

            auto& variable = allVariables[edit.variableIndex];
            auto& terms = *parts.linearTerms;
            auto term = std::find_if(
                terms.begin(), terms.end(), [&variable](const LinearTermPtr& T) { return (T->variable == variable); });

            double current = (term != terms.end()) ? (*term)->coefficient : 0.0;

            if(current == edit.coefficient)
            {
                status = E_PresolveEditStatus::Unchanged;
                break;
            }

            if(edit.coefficient == 0.0)
                terms.erase(term);
            else if(term != terms.end())
                (*term)->coefficient = edit.coefficient;
            else
                terms.add(std::make_shared<LinearTerm>(edit.coefficient, variable));

            terms.invalidateProperties();
            result.numberOfChangedCoefficients++;
            isStructureChanged = true;
            status = E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::TightenCoefficientAndSide:
        {
            if(!isValidVariable(edit.variableIndex) || isEliminated(edit.variableIndex)
                || !std::isfinite(edit.coefficient) || !std::isfinite(edit.sideValue) || !isInProblem(edit.constraint)
                || constraintsWithTightenedSide.count(edit.constraint) > 0)
                break;

            if(edit.constraint->properties.isPresolveProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            auto& C = edit.constraint;
            bool isLower = (edit.side == E_ConstraintSide::Lower);

            // Changing a coefficient would also change the other side of a two-sided constraint
            if(isLower ? (C->valueLHS == SHOT_DBL_MIN || C->valueRHS != SHOT_DBL_MAX)
                       : (C->valueRHS == SHOT_DBL_MAX || C->valueLHS != SHOT_DBL_MIN))
                break;

            if(isLower ? edit.sideValue < C->valueLHS : edit.sideValue > C->valueRHS)
                break;

            auto parts = getParts(C);

            if(!parts.linearTerms || parts.hasNonalgebraicPart)
                break;

            auto& variable = allVariables[edit.variableIndex];
            auto& terms = *parts.linearTerms;
            auto term = std::find_if(
                terms.begin(), terms.end(), [&variable](const LinearTermPtr& T) { return (T->variable == variable); });

            if(term == terms.end())
                break;

            if((*term)->coefficient == edit.coefficient && (isLower ? C->valueLHS : C->valueRHS) == edit.sideValue)
            {
                status = E_PresolveEditStatus::Unchanged;
                break;
            }

            if(edit.coefficient == 0.0)
                terms.erase(term);
            else
                (*term)->coefficient = edit.coefficient;

            if(isLower)
                C->valueLHS = edit.sideValue;
            else
                C->valueRHS = edit.sideValue;

            terms.invalidateProperties();
            constraintsWithTightenedSide.insert(C);
            result.numberOfChangedCoefficients++;
            isStructureChanged = true;
            status = E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::SubstituteVariable:
        {
            int k = edit.variableIndex;
            int j = edit.representativeIndex;

            if(!isValidVariable(k) || !isValidVariable(j) || k == j || isEliminated(k) || isEliminated(j)
                || !std::isfinite(edit.factor) || edit.factor == 0.0 || !std::isfinite(edit.offset))
                break;

            auto& eliminated = allVariables[k];
            auto& representative = allVariables[j];

            if(eliminated->properties.isPresolveProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            auto isSemi = [](const VariablePtr& V)
            {
                return (V->properties.type == E_VariableType::Semicontinuous
                    || V->properties.type == E_VariableType::Semiinteger);
            };

            if(isSemi(eliminated) || isSemi(representative))
                break;

            if(eliminated == auxiliaryObjectiveVariable)
                break;

            // An integer x_k is only integer for every integer x_j if the factor and offset are integers
            bool isEliminatedDiscrete = (eliminated->properties.type == E_VariableType::Binary
                || eliminated->properties.type == E_VariableType::Integer);
            bool isRepresentativeDiscrete = (representative->properties.type == E_VariableType::Binary
                || representative->properties.type == E_VariableType::Integer);

            if(isEliminatedDiscrete && !(isRepresentativeDiscrete && isInteger(edit.factor) && isInteger(edit.offset)))
                break;

            if(std::any_of(specialOrderedSets.begin(), specialOrderedSets.end(),
                   [&eliminated](const SpecialOrderedSetPtr& S)
                   { return (std::find(S->variables.begin(), S->variables.end(), eliminated) != S->variables.end()); }))
                break;

            // The constraint that defines the substitution, if given, is an equality, which is removed instead of
            // having the substitution applied to it
            auto& defining = edit.constraint;

            if(defining && (!isInProblem(defining) || defining->valueLHS != defining->valueRHS))
                break;

            if(defining && defining->properties.isPresolveProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            // A function given by the user as convex or concave, with a part SHOT cannot read, or of a protected
            // constraint is not changed
            auto functions = getFunctionsOfVariable(eliminated);
            bool isAllowed = true;
            bool isProtected = false;

            for(size_t index : functions)
            {
                auto& [constraint, F] = indexedFunctions[index];

                if(defining && constraint == defining)
                    continue;

                if(F.hasNonalgebraicPart || F.userFunctionConvexity != E_Convexity::NotSet)
                    isAllowed = false;

                if(F.isPresolveProtected)
                    isProtected = true;
            }

            if(!isAllowed)
                break;

            if(isProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            // The bounds of x_k become bounds of x_j: (bounds of x_k - offset) / factor. An artificial bound of x_k is
            // not a bound of the problem.
            double lowerBound = eliminated->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : eliminated->lowerBound;
            double upperBound = eliminated->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : eliminated->upperBound;

            auto transform = [&edit](double bound) { return ((bound - edit.offset) / edit.factor); };
            bool isLowerFinite = (lowerBound > SHOT_DBL_MIN);
            bool isUpperFinite = (upperBound < SHOT_DBL_MAX);

            double lower = (edit.factor > 0.0) ? (isLowerFinite ? transform(lowerBound) : SHOT_DBL_MIN)
                                               : (isUpperFinite ? transform(upperBound) : SHOT_DBL_MIN);
            double upper = (edit.factor > 0.0) ? (isUpperFinite ? transform(upperBound) : SHOT_DBL_MAX)
                                               : (isLowerFinite ? transform(lowerBound) : SHOT_DBL_MAX);

            lower = std::max(lower, SHOT_DBL_MIN);
            upper = std::min(upper, SHOT_DBL_MAX);

            if(tightenBounds(representative, lower, upper) == E_PresolveEditStatus::Infeasible)
            {
                status = E_PresolveEditStatus::Infeasible;
                break;
            }

            if(defining)
            {
                removeFromProblem(defining);
                result.numberOfRemovedConstraints++;
            }

            // The functions of x_k now contain x_j instead
            auto& functionsOfRepresentative = functionsOf(representative);
            std::unordered_set<size_t> representativeFunctions(
                functionsOfRepresentative.begin(), functionsOfRepresentative.end());

            for(size_t index : functions)
            {
                auto& [constraint, F] = indexedFunctions[index];

                if(defining && constraint == defining)
                    continue;

                if(substituteInFunction(F, eliminated, representative, edit.factor, edit.offset)
                    && F.nonlinearExpression && *F.nonlinearExpression)
                    isExpressionChanged = true;

                if(representativeFunctions.insert(index).second)
                    functionsOfRepresentative.push_back(index);
            }

            clearFunctionsOf(eliminated);

            // A cycle of substitutions, e.g., x = y, y = z and z = x, leaves a constraint without variables
            bool isContradiction = removeConstantConstraints(functions, defining);

            addEliminatedVariable({ k, j, edit.factor, edit.offset, nullptr, 0.0 });
            result.numberOfSubstitutedVariables++;
            isStructureChanged = true;
            status = isContradiction ? E_PresolveEditStatus::Infeasible : E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::SubstituteDefinition:
        {
            int k = edit.variableIndex;
            auto& defining = edit.constraint;
            double d = edit.coefficient;
            bool isOneSided = edit.reductionClass == E_PresolveReductionClass::AllOptima;

            if(!isValidVariable(k) || isEliminated(k) || !isInProblem(defining) || !std::isfinite(d) || d == 0.0)
                break;

            // The value of the equality, or of the side of a one-sided constraint, whose other side is infinite
            double definedValue = defining->valueRHS;

            if(isOneSided)
            {
                bool isUpper = edit.side == E_ConstraintSide::Upper;
                definedValue = isUpper ? defining->valueRHS : defining->valueLHS;
                double otherSide = isUpper ? defining->valueLHS : defining->valueRHS;

                if(otherSide > SHOT_DBL_MIN && otherSide < SHOT_DBL_MAX)
                    break;
            }
            else if(defining->valueLHS != defining->valueRHS)
            {
                break;
            }

            if(!std::isfinite(definedValue) || std::abs(definedValue) >= SHOT_DBL_MAX)
                break;

            auto& eliminated = allVariables[k];

            if(eliminated->properties.isPresolveProtected || defining->properties.isPresolveProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            if(eliminated->properties.type != E_VariableType::Real || eliminated == auxiliaryObjectiveVariable)
                break;

            if(std::any_of(specialOrderedSets.begin(), specialOrderedSets.end(),
                   [&eliminated](const SpecialOrderedSetPtr& S)
                   { return (std::find(S->variables.begin(), S->variables.end(), eliminated) != S->variables.end()); }))
                break;

            // x_k is only in linear terms, and no function with it is one SHOT cannot read, given as convex or concave
            // by the user, or protected
            auto functions = getFunctionsOfVariable(eliminated);
            std::optional<size_t> definingIndex;
            bool isAllowed = true;
            bool isProtected = false;

            for(size_t index : functions)
            {
                auto& [constraint, F] = indexedFunctions[index];

                if(constraint == defining)
                    definingIndex = index;

                if(F.hasNonalgebraicPart || F.userFunctionConvexity != E_Convexity::NotSet
                    || isInNonlinearPart(F, eliminated))
                    isAllowed = false;

                if(F.isPresolveProtected)
                    isProtected = true;
            }

            if(!isAllowed || !definingIndex)
                break;

            if(isProtected)
            {
                status = E_PresolveEditStatus::Protected;
                break;
            }

            // A one-sided constraint defines x_k only if it is the only other function of x_k, and if moving x_k away
            // from the side makes the objective worse
            if(isOneSided)
            {
                if(functions.size() != 2)
                    break;

                double objectiveCoefficient = 0.0;
                bool isInObjective = false;

                for(size_t index : functions)
                {
                    auto& [constraint, F] = indexedFunctions[index];

                    if(constraint)
                        continue;

                    isInObjective = true;

                    for(auto& T : *F.linearTerms)
                    {
                        if(T->variable == eliminated)
                            objectiveCoefficient += T->coefficient;
                    }
                }

                if(objectiveCoefficient == 0.0 || !isInObjective)
                    break;

                // The properties of an objective upgraded by an earlier edit are not updated yet
                if(objectiveFunction->direction == E_ObjectiveFunctionDirection::Maximize)
                    objectiveCoefficient = -objectiveCoefficient;

                // E.g., d * x_k + h(y) <= c with d < 0 gives a lower bound of x_k, which a minimization moves it onto
                bool definesLowerBound = (edit.side == E_ConstraintSide::Upper) ? d < 0.0 : d > 0.0;

                if(definesLowerBound != (objectiveCoefficient > 0.0))
                    break;
            }

            // The coefficient of x_k in the definition has to be the one the task used
            auto definition = indexedFunctions[*definingIndex].second;
            double coefficientInDefinition = 0.0;

            for(auto& T : *definition.linearTerms)
            {
                if(T->variable == eliminated)
                    coefficientInDefinition += T->coefficient;
            }

            if(coefficientInDefinition != d)
                break;

            bool hasQuadraticTerms = definition.quadraticTerms && definition.quadraticTerms->size() > 0;
            bool hasNonlinearTerms = (definition.monomialTerms && definition.monomialTerms->size() > 0)
                || (definition.signomialTerms && definition.signomialTerms->size() > 0)
                || (definition.nonlinearExpression && *definition.nonlinearExpression);

            // The variables of h(y) are now also in the functions of x_k
            Variables variablesOfDefinition;

            for(auto& T : *definition.linearTerms)
            {
                if(T->variable != eliminated)
                    variablesOfDefinition.push_back(T->variable);
            }

            if(definition.quadraticTerms)
            {
                for(auto& T : *definition.quadraticTerms)
                {
                    variablesOfDefinition.push_back(T->firstVariable);
                    variablesOfDefinition.push_back(T->secondVariable);
                }
            }

            if(definition.monomialTerms)
            {
                for(auto& T : *definition.monomialTerms)
                {
                    for(auto& V : T->variables)
                        variablesOfDefinition.push_back(V);
                }
            }

            if(definition.signomialTerms)
            {
                for(auto& T : *definition.signomialTerms)
                {
                    for(auto& E : T->elements)
                        variablesOfDefinition.push_back(E->variable);
                }
            }

            if(definition.nonlinearExpression && *definition.nonlinearExpression)
                (*definition.nonlinearExpression)->appendNonlinearVariables(variablesOfDefinition);

            // d * x_k + h(y) + constant = c gives a * x_k = a / d * (c - constant) - a / d * h(y)
            double value = definedValue - *definition.constant;

            for(size_t index : functions)
            {
                if(index == *definingIndex)
                    continue;

                upgradeFunction(index, hasQuadraticTerms, hasNonlinearTerms);
                auto& [constraint, F] = indexedFunctions[index];

                double a = 0.0;

                for(auto it = F.linearTerms->begin(); it != F.linearTerms->end();)
                {
                    if((*it)->variable != eliminated)
                    {
                        ++it;
                        continue;
                    }

                    a += (*it)->coefficient;
                    it = F.linearTerms->erase(it);
                }

                double ratio = a / d;
                *F.constant += ratio * value;

                if(addScaledDefinition(F, definition, eliminated, -ratio))
                    isExpressionChanged = true;

                if(constraint)
                    constraint->takeOwnership(shared_from_this());
                else
                    objectiveFunction->takeOwnership(shared_from_this());

                for(auto& V : variablesOfDefinition)
                {
                    auto& functionsOfV = functionsOf(V);

                    if(std::find(functionsOfV.begin(), functionsOfV.end(), index) == functionsOfV.end())
                        functionsOfV.push_back(index);
                }
            }

            removeFromProblem(defining);
            result.numberOfRemovedConstraints++;
            clearFunctionsOf(eliminated);

            PresolveSubstitution substitution;
            substitution.variableIndex = k;
            substitution.factor = d;
            substitution.offset = 0.0;
            substitution.definition = defining;
            substitution.value = definedValue;
            addEliminatedVariable(substitution);

            result.numberOfSubstitutedVariables++;
            isStructureChanged = true;
            status = E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::AddLinearConstraint:
        {
            bool hasLowerSide = edit.lowerBound > SHOT_DBL_MIN;
            bool hasUpperSide = edit.upperBound < SHOT_DBL_MAX;

            if(edit.terms.empty() || std::isnan(edit.lowerBound) || std::isnan(edit.upperBound)
                || (!hasLowerSide && !hasUpperSide) || edit.lowerBound > edit.upperBound
                || edit.reductionClass == E_PresolveReductionClass::Cutoff)
                break;

            bool isValid = true;

            for(auto& [index, coefficient] : edit.terms)
            {
                if(!isValidVariable(index) || isEliminated(index) || !std::isfinite(coefficient))
                    isValid = false;
            }

            if(!isValid)
                break;

            // The bounds tightened from the constraint later only hold for the optimal solutions it keeps
            saveGlobalBounds(edit.reductionClass);

            auto constraint = std::make_shared<LinearConstraint>(
                edit.name.empty() ? fmt::format("presolve_{}", numericConstraints.size()) : edit.name,
                hasLowerSide ? edit.lowerBound : SHOT_DBL_MIN, hasUpperSide ? edit.upperBound : SHOT_DBL_MAX);

            for(auto& [index, coefficient] : edit.terms)
            {
                if(coefficient != 0.0)
                    constraint->add(std::make_shared<LinearTerm>(coefficient, allVariables[index]));
            }

            add(constraint);

            // The new constraint is in the functions of its variables the next time they are needed
            if(areFunctionsIndexed)
            {
                indexedFunctions.clear();
                functionsOfVariableIndex.clear();
                functionsOfOtherVariable.clear();
                areFunctionsIndexed = false;
            }

            result.numberOfAddedConstraints++;
            isStructureChanged = true;
            status = E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::FoldFixedVariable:
        {
            if(!isValidVariable(edit.variableIndex) || isEliminated(edit.variableIndex))
                break;

            auto& fixed = allVariables[edit.variableIndex];
            double value = fixed->lowerBound;

            // An artificial bound is not a bound of the problem, and a semicontinuous variable with equal bounds can
            // still be zero
            if(fixed->lowerBound != fixed->upperBound || !std::isfinite(value) || std::abs(value) >= SHOT_DBL_MAX
                || fixed->properties.hasArtificialLowerBound || fixed->properties.hasArtificialUpperBound
                || fixed->properties.type == E_VariableType::Semicontinuous
                || fixed->properties.type == E_VariableType::Semiinteger || fixed == auxiliaryObjectiveVariable)
                break;

            // A function given by the user as convex or concave, with a part SHOT cannot read, or of a protected
            // constraint is not changed, and keeps the variable
            std::vector<size_t> functions;

            for(size_t index : getFunctionsOfVariable(fixed))
            {
                auto& parts = indexedFunctions[index].second;

                if(!parts.hasNonalgebraicPart && parts.userFunctionConvexity == E_Convexity::NotSet
                    && !parts.isPresolveProtected)
                    functions.push_back(index);
            }

            if(!std::all_of(functions.begin(), functions.end(),
                   [&](size_t index) { return (canFoldInFunction(indexedFunctions[index].second, fixed, value)); }))
                break;

            int numberOfFoldedFunctions = 0;

            for(size_t index : functions)
            {
                if(foldInFunction(indexedFunctions[index].second, fixed, value, isExpressionChanged))
                    numberOfFoldedFunctions++;
            }

            if(numberOfFoldedFunctions == 0)
            {
                status = E_PresolveEditStatus::Unchanged;
                break;
            }

            // A constraint whose nonlinear terms were all of fixed variables, e.g., x^2 >= 1 with x fixed, is left
            // without variables
            bool isContradiction = removeConstantConstraints(functions, nullptr);

            result.numberOfFoldedVariables++;
            result.numberOfFoldedFunctions += numberOfFoldedFunctions;
            isStructureChanged = true;
            status = isContradiction ? E_PresolveEditStatus::Infeasible : E_PresolveEditStatus::Applied;
            break;
        }
        case E_PresolveEditType::ReplaceDefinedExpression:
        {
            auto& defining = edit.constraint;

            if(!isValidVariable(edit.variableIndex) || isEliminated(edit.variableIndex) || !isInProblem(defining)
                || defining->properties.hasNonalgebraicPart
                || defining->properties.userFunctionConvexity != E_Convexity::NotSet)
                break;

            // The definition as it is now, since an earlier edit can have replaced an expression in it
            auto& definedVariable = allVariables[edit.variableIndex];
            auto defined = getDefinedExpression(defining, getParts(defining), definedVariable);

            if(!defined)
                break;

            int numberOfReplacements = 0;
            bool isProtected = false;
            std::vector<size_t> changedFunctions;

            // Each occurrence of h(y) has its variable
            for(size_t index : getFunctionsOfVariable(defined->variable))
            {
                auto& [constraint, F] = indexedFunctions[index];

                if(constraint == defining || F.hasNonalgebraicPart || F.userFunctionConvexity != E_Convexity::NotSet
                    || !F.linearTerms)
                    continue;

                if(F.isPresolveProtected)
                {
                    isProtected = true;
                    continue;
                }

                // Replacing h(y) by an affine expression can make a function that SHOT classifies as convex nonconvex,
                // e.g., sqrt(y^2) or x^2 + y^2 - 2*x*y without x*y, so functions classified as convex are kept
                bool isConvex = false;

                if(constraint)
                {
                    isConvex = constraint->properties.convexity == E_Convexity::Linear
                        || constraint->properties.convexity == E_Convexity::Convex;
                }
                else
                {
                    auto convexity = objectiveFunction->properties.convexity;
                    bool isMaximize = objectiveFunction->direction == E_ObjectiveFunctionDirection::Maximize;

                    isConvex = convexity == E_Convexity::Linear
                        || convexity == (isMaximize ? E_Convexity::Concave : E_Convexity::Convex);
                }

                if(isConvex)
                    continue;

                int replaced = replaceDefinedExpressionInFunction(F, *defined, definedVariable, isExpressionChanged);

                if(replaced == 0)
                    continue;

                numberOfReplacements += replaced;
                changedFunctions.push_back(index);

                if(constraint)
                    constraint->takeOwnership(shared_from_this());
                else
                    objectiveFunction->takeOwnership(shared_from_this());

                auto& functionsOfVariable = functionsOf(definedVariable);

                if(std::find(functionsOfVariable.begin(), functionsOfVariable.end(), index)
                    == functionsOfVariable.end())
                    functionsOfVariable.push_back(index);
            }

            if(numberOfReplacements == 0)
            {
                status = isProtected ? E_PresolveEditStatus::Protected : E_PresolveEditStatus::Unchanged;
                break;
            }

            // E.g., a second equality with the same expression for the same variable is left without variables
            bool isContradiction = removeConstantConstraints(changedFunctions, nullptr);

            result.numberOfReplacedExpressions += numberOfReplacements;
            isStructureChanged = true;
            status = isContradiction ? E_PresolveEditStatus::Infeasible : E_PresolveEditStatus::Applied;
            break;
        }
        }

        result.statuses[i] = status;

        if(status == E_PresolveEditStatus::Applied)
            result.numberOfAppliedEdits++;
        else if(status == E_PresolveEditStatus::Rejected)
            result.numberOfRejectedEdits++;
        else if(status == E_PresolveEditStatus::Protected)
            result.numberOfProtectedEdits++;

        if(env->output && status != E_PresolveEditStatus::Applied && status != E_PresolveEditStatus::Unchanged)
        {
            env->output->outputDebug(
                fmt::format("  - Presolve edit {}{} was {}.", i, edit.reason.empty() ? "" : " (" + edit.reason + ")",
                    status == E_PresolveEditStatus::Rejected        ? "rejected"
                        : status == E_PresolveEditStatus::Protected ? "skipped, since it changes a protected variable "
                                                                      "or constraint"
                                                                    : "infeasible"));
        }

        // An edit that leaves a constraint that cannot be fulfilled, e.g., 0 = 1, empties no domain, but is counted
        // with the bounds that would have, which presolve uses to stop and show that the problem is infeasible
        if(status == E_PresolveEditStatus::Infeasible)
        {
            // The constraint left that cannot be fulfilled, or the constraint of the edit, e.g., the definition of a
            // substitution whose bounds empty the domain of its variable
            std::string constraintName = unfulfilledConstraint ? unfulfilledConstraint->name
                : edit.constraint                              ? edit.constraint->name
                                                               : std::string();

            if(numberOfBoundContradictions == contradictionsBeforeEdit)
            {
                BoundContradiction contradiction;
                contradiction.constraint = constraintName;
                contradiction.reason = edit.reason;
                addBoundContradiction(contradiction);
            }
            else
            {
                setBoundContradictionContext(contradictionsBeforeEdit, constraintName, edit.reason);
            }

            result.isInfeasible = true;
            break;
        }
    }

    result.numberOfTightenedVariables = static_cast<int>(tightenedVariables.size());

    // Bounds only change the variables, which keep the bound vectors of the problem up to date
    if(!isStructureChanged)
        return (result);

    if(!removedConstraints.empty())
    {
        auto isRemoved = [&removedConstraints](const auto& C) { return (removedConstraints.count(C) > 0); };

        numericConstraints.erase(
            std::remove_if(numericConstraints.begin(), numericConstraints.end(), isRemoved), numericConstraints.end());
        linearConstraints.erase(
            std::remove_if(linearConstraints.begin(), linearConstraints.end(), isRemoved), linearConstraints.end());
        quadraticConstraints.erase(std::remove_if(quadraticConstraints.begin(), quadraticConstraints.end(), isRemoved),
            quadraticConstraints.end());
        nonlinearConstraints.erase(std::remove_if(nonlinearConstraints.begin(), nonlinearConstraints.end(), isRemoved),
            nonlinearConstraints.end());
    }

    // A constraint without quadratic, monomial and signomial terms is linear, and is replaced by a linear constraint,
    // as the lists of constraints of each kind assume. The terms can be removed by folding, by replacing expressions,
    // and by a substitution whose terms cancel those of the representative, e.g., x * z - y * z with x = y. One with a
    // nonlinear expression is converted when the expressions are simplified below.
    if(result.numberOfFoldedVariables > 0 || result.numberOfSubstitutedVariables > 0
        || result.numberOfReplacedExpressions > 0)
        convertConstraintsWithoutNonlinearTerms();

    // The same update as when the problem was finalized. The expressions are only simplified if they have changed,
    // e.g., to extract the quadratic terms of a substituted expression, which needs the properties to be updated
    // first. Otherwise, the update after renumbering the constraints is enough, since renumbering does not change them.
    if(isExpressionChanged)
    {
        updateProperties();

        bool extractMonomialTerms = env->settings->getSetting<bool>("Model.Reformulation.Monomials.Extract");
        bool extractSignomialTerms = env->settings->getSetting<bool>("Model.Reformulation.Signomials.Extract");
        bool extractQuadraticTerms = (env->settings->getSetting<int>("Model.Reformulation.Quadratics.ExtractStrategy")
            >= static_cast<int>(ES_QuadraticTermsExtractStrategy::ExtractTermsToSame));

        simplifyNonlinearExpressions(
            shared_from_this(), extractMonomialTerms, extractSignomialTerms, extractQuadraticTerms);

        // An expression of folded variables becomes a constant when it is simplified, which can leave a constraint
        // without variables, e.g., exp(x) >= 2 with x fixed, that is checked as when the edit is applied
        std::unordered_set<NumericConstraintPtr> fulfilledConstraints;

        for(auto& C : numericConstraints)
        {
            if(C->properties.isPresolveProtected || !isWithoutVariables(getParts(C)))
                continue;

            if(isConstantFulfilled(C))
            {
                fulfilledConstraints.insert(C);
                result.numberOfRemovedConstraints++;
            }
            else if(!result.isInfeasible)
            {
                BoundContradiction contradiction;
                contradiction.constraint = C->name;
                contradiction.reason = "its expression of fixed variables is a constant";
                addBoundContradiction(contradiction);
                result.isInfeasible = true;
            }
        }

        if(!fulfilledConstraints.empty())
        {
            auto isFulfilled = [&fulfilledConstraints](const auto& C) { return (fulfilledConstraints.count(C) > 0); };

            numericConstraints.erase(std::remove_if(numericConstraints.begin(), numericConstraints.end(), isFulfilled),
                numericConstraints.end());
            linearConstraints.erase(std::remove_if(linearConstraints.begin(), linearConstraints.end(), isFulfilled),
                linearConstraints.end());
            quadraticConstraints.erase(
                std::remove_if(quadraticConstraints.begin(), quadraticConstraints.end(), isFulfilled),
                quadraticConstraints.end());
            nonlinearConstraints.erase(
                std::remove_if(nonlinearConstraints.begin(), nonlinearConstraints.end(), isFulfilled),
                nonlinearConstraints.end());
        }
    }

    renumberConstraints();
    updateProperties();
    updateFactorableFunctions();

    // The sparsity patterns are built when first used, and the variables of the functions and the indexes of the
    // nonlinear expressions in the factorable functions may have changed since
    for(auto& C : numericConstraints)
    {
        C->gradientSparsityPattern.reset();
        C->hessianSparsityPattern.reset();
    }

    for(auto& C : nonlinearConstraints)
    {
        C->nonlinearGradientSparsityMapGenerated = false;
        C->nonlinearHessianSparsityMapGenerated = false;
        C->nonlinearHessianWork.clear();
    }

    objectiveFunction->gradientSparsityPattern.reset();
    objectiveFunction->hessianSparsityPattern.reset();

    if(auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objectiveFunction))
    {
        objective->nonlinearGradientSparsityMapGenerated = false;
        objective->nonlinearHessianSparsityMapGenerated = false;
        objective->nonlinearHessianWork.clear();
    }

    constraintGradientSparsityPattern.reset();
    constraintsHessianSparsityPattern.reset();
    lagrangianHessianSparsityPattern.reset();

    return (result);
}

} // namespace SHOT
