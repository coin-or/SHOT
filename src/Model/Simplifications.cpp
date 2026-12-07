/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Stefan Vigerske, GAMS Development Corp.
   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Simplifications.h"
#include "../Settings.h"

#include <unordered_set>
#include "spdlog/fmt/fmt.h"

namespace SHOT
{

void checkAndConvertObjectivesAndConstraints(
    ProblemPtr problem, bool extractMonomials, bool extractSignomials, bool extractQuadratics)
{
    if(problem->objectiveFunction->properties.hasNonlinearExpression)
    {
        auto nonlinearObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(problem->objectiveFunction);

        if(nonlinearObjective->nonlinearExpression)
        {
            auto nonlinearExpression = simplify(nonlinearObjective->nonlinearExpression);

            auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression,
                tmpConstant] = extractTermsAndConstant(nonlinearExpression, extractMonomials, extractSignomials,
                extractQuadratics, true, true);

            // The extracted terms are merged with the terms the objective function already has before its type is
            // decided, since they may cancel each other
            MonomialTerms monomialTerms = nonlinearObjective->monomialTerms;
            monomialTerms.add(tmpMonomialTerms);

            SignomialTerms signomialTerms = nonlinearObjective->signomialTerms;
            signomialTerms.add(tmpSignomialTerms);

            if(monomialTerms.size() == 0 && signomialTerms.size() == 0 && !tmpNonlinearExpression)
            {
                // The objective is no longer nonlinear

                if(tmpQuadraticTerms.size() > 0 || nonlinearObjective->quadraticTerms.size() > 0)
                {
                    // The objective is quadratic
                    auto newObjective = std::make_shared<QuadraticObjectiveFunction>();
                    newObjective->constant = nonlinearObjective->constant;
                    newObjective->direction = nonlinearObjective->direction;
                    newObjective->linearTerms = nonlinearObjective->linearTerms;
                    newObjective->quadraticTerms = nonlinearObjective->quadraticTerms;

                    if(tmpLinearTerms.size() > 0)
                        newObjective->add(tmpLinearTerms);

                    if(tmpQuadraticTerms.size() > 0)
                        newObjective->add(tmpQuadraticTerms);

                    if(tmpConstant != 0.0)
                        newObjective->constant += tmpConstant;

                    newObjective->setFunctionConvexity(nonlinearObjective->properties.userFunctionConvexity);
                    newObjective->updateProperties();
                    problem->objectiveFunction = newObjective;
                }
                else
                {
                    // The objective is linear
                    auto newObjective = std::make_shared<LinearObjectiveFunction>();
                    newObjective->constant = nonlinearObjective->constant;
                    newObjective->direction = nonlinearObjective->direction;
                    newObjective->linearTerms = nonlinearObjective->linearTerms;

                    if(tmpLinearTerms.size() > 0)
                        newObjective->add(tmpLinearTerms);

                    if(tmpConstant != 0.0)
                        newObjective->constant += tmpConstant;

                    newObjective->updateProperties();
                    problem->objectiveFunction = newObjective;
                }
            }
            else
            {
                if(tmpLinearTerms.size() > 0)
                    nonlinearObjective->add(tmpLinearTerms);

                if(tmpQuadraticTerms.size() > 0)
                    nonlinearObjective->add(tmpQuadraticTerms);

                nonlinearObjective->monomialTerms = std::move(monomialTerms);
                nonlinearObjective->signomialTerms = std::move(signomialTerms);
                nonlinearObjective->properties.isValid = false;

                nonlinearObjective->nonlinearExpression = tmpNonlinearExpression;

                if(tmpConstant != 0.0)
                    nonlinearObjective->constant += tmpConstant;
            }
        }
    }

    std::vector<std::pair<NumericConstraintPtr, NumericConstraintPtr>> changedConstraints; // old, new

    // The reformulated problem is given to the MIP solver, which is only given quadratic constraints if the quadratic
    // strategy allows them, e.g., not with Cbc. A constraint whose nonlinear expression turns out to be quadratic is
    // then kept nonlinear with its quadratic terms extracted, as the reformulation creates such constraints; replacing
    // it with a quadratic constraint made the solve fail, e.g., for a maximization problem with a sum of squares
    bool keepQuadraticConstraintsNonlinear = problem->properties.isReformulated
        && static_cast<ES_QuadraticProblemStrategy>(
               problem->env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"))
            < ES_QuadraticProblemStrategy::ConvexQuadraticallyConstrained;

    for(auto& C : problem->numericConstraints)
    {
        if(!C->properties.hasNonlinearExpression)
            continue;

        auto nonlinearConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        if(!nonlinearConstraint->nonlinearExpression)
            continue;

        auto nonlinearExpression = simplify(nonlinearConstraint->nonlinearExpression);

        auto [tmpLinearTerms, tmpQuadraticTerms, tmpMonomialTerms, tmpSignomialTerms, tmpNonlinearExpression,
            tmpConstant] = extractTermsAndConstant(nonlinearExpression, extractMonomials, extractSignomials,
            extractQuadratics, true, true);

        bool isQuadratic = (tmpQuadraticTerms.size() > 0 || nonlinearConstraint->quadraticTerms.size() > 0);

        // The extracted terms are merged with the terms the constraint already has before its type is decided, since
        // they may cancel each other
        MonomialTerms monomialTerms = nonlinearConstraint->monomialTerms;
        monomialTerms.add(tmpMonomialTerms);

        SignomialTerms signomialTerms = nonlinearConstraint->signomialTerms;
        signomialTerms.add(tmpSignomialTerms);

        if(monomialTerms.size() == 0 && signomialTerms.size() == 0 && !tmpNonlinearExpression
            && !(isQuadratic && keepQuadraticConstraintsNonlinear))
        {
            // The constraint is no longer nonlinear

            if(tmpQuadraticTerms.size() > 0 || nonlinearConstraint->quadraticTerms.size() > 0)
            {
                // The constraint is quadratic

                auto newConstraint = std::make_shared<QuadraticConstraint>();
                newConstraint->name = nonlinearConstraint->name;
                newConstraint->valueLHS = nonlinearConstraint->valueLHS;
                newConstraint->valueRHS = nonlinearConstraint->valueRHS;
                newConstraint->constant = nonlinearConstraint->constant;
                newConstraint->linearTerms = nonlinearConstraint->linearTerms;
                newConstraint->quadraticTerms = nonlinearConstraint->quadraticTerms;

                if(tmpLinearTerms.size() > 0)
                    newConstraint->add(tmpLinearTerms);

                if(tmpQuadraticTerms.size() > 0)
                    newConstraint->add(tmpQuadraticTerms);

                if(tmpConstant != 0.0)
                    newConstraint->constant += tmpConstant;

                newConstraint->setFunctionConvexity(nonlinearConstraint->properties.userFunctionConvexity);

                changedConstraints.push_back({ C, newConstraint });
                C = newConstraint;
            }
            else
            {
                // The constraint is linear

                auto newConstraint = std::make_shared<LinearConstraint>();
                newConstraint->name = nonlinearConstraint->name;
                newConstraint->valueLHS = nonlinearConstraint->valueLHS;
                newConstraint->valueRHS = nonlinearConstraint->valueRHS;
                newConstraint->constant = nonlinearConstraint->constant;
                newConstraint->linearTerms = nonlinearConstraint->linearTerms;

                if(tmpLinearTerms.size() > 0)
                    newConstraint->add(tmpLinearTerms);

                if(tmpConstant != 0.0)
                    newConstraint->constant += tmpConstant;

                changedConstraints.push_back({ C, newConstraint });
                C = newConstraint;
            }
        }
        else
        {
            if(tmpLinearTerms.size() > 0)
                nonlinearConstraint->add(tmpLinearTerms);

            if(tmpQuadraticTerms.size() > 0)
                nonlinearConstraint->add(tmpQuadraticTerms);

            nonlinearConstraint->monomialTerms = std::move(monomialTerms);
            nonlinearConstraint->signomialTerms = std::move(signomialTerms);

            if(nonlinearConstraint->monomialTerms.size() > 0)
                nonlinearConstraint->properties.hasMonomialTerms = true;

            if(nonlinearConstraint->signomialTerms.size() > 0)
                nonlinearConstraint->properties.hasSignomialTerms = true;

            if(tmpNonlinearExpression)
                nonlinearConstraint->nonlinearExpression = tmpNonlinearExpression;
            else
            {
                nonlinearConstraint->nonlinearExpression = nullptr;
                nonlinearConstraint->properties.hasNonlinearExpression = false;
            }

            if(tmpConstant != 0.0)
                nonlinearConstraint->constant += tmpConstant;
        }
    }

    // Only update constraint lists if something changed
    if(!changedConstraints.empty())
    {
        // Remove old constraints from their type-specific lists
        for(auto& [oldConstraint, newConstraint] : changedConstraints)
        {
            if(auto constraint = std::dynamic_pointer_cast<NonlinearConstraint>(oldConstraint))
            {
                problem->nonlinearConstraints.erase(
                    std::remove(problem->nonlinearConstraints.begin(), problem->nonlinearConstraints.end(), constraint),
                    problem->nonlinearConstraints.end());
            }
        }

        // Add new constraints to their type-specific lists in the correct order
        std::unordered_set<NumericConstraintPtr> newConstraintSet;
        for(auto& [oldConstraint, newConstraint] : changedConstraints)
            newConstraintSet.insert(newConstraint);

        for(auto& C : problem->numericConstraints)
        {
            if(newConstraintSet.find(C) != newConstraintSet.end())
            {
                if(auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(C))
                    problem->quadraticConstraints.push_back(quadraticConstraint);
                else if(auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(C))
                    problem->linearConstraints.push_back(linearConstraint);
            }
        }
    }
}

void simplifyNonlinearExpressions(
    ProblemPtr problem, bool extractMonomials, bool extractSignomials, bool extractQuadratics)
{
    // Check and convert objective and constraint types before reformulations
    checkAndConvertObjectivesAndConstraints(problem, extractMonomials, extractSignomials, extractQuadratics);

    // Apply reformulations
    for(auto& C : problem->nonlinearConstraints)
    {
        // The following rewrites are for constraints L <= f(x) <= U, where f only consists of the nonlinear expression
        if(!C->properties.hasNonlinearExpression || C->linearTerms.size() > 0 || C->quadraticTerms.size() > 0
            || C->monomialTerms.size() > 0 || C->signomialTerms.size() > 0 || C->constant != 0.0)
            continue;

        bool hasLowerBound = (C->valueLHS != SHOT_DBL_MIN);
        bool hasUpperBound = (C->valueRHS != SHOT_DBL_MAX);

        // The constraint is infeasible if the upper bound is negative, and it must not become feasible when the
        // bound is squared
        if(hasUpperBound && C->valueRHS < 0.0)
            continue;

        if(C->nonlinearExpression->getType() == E_NonlinearExpressionTypes::SquareRoot)
        {
            // Can take the square of both sides: L <= sqrt(g(x)) <= U is max(L,0)^2 <= g(x) <= U^2. A lower bound
            // that is not positive is redundant, but then g(x) >= 0 is kept since it is required by the square root.

            C->nonlinearExpression = std::dynamic_pointer_cast<ExpressionSquareRoot>(C->nonlinearExpression)->child;

            if(hasLowerBound)
                C->valueLHS = (C->valueLHS > 0.0) ? C->valueLHS * C->valueLHS : 0.0;

            if(hasUpperBound)
                C->valueRHS = C->valueRHS * C->valueRHS;

            continue;
        }

        if(C->nonlinearExpression->getType() == E_NonlinearExpressionTypes::Square)
        {
            // Can take the square root of both sides if the sign of g(x) is known: L <= g(x)^2 <= U is
            // sqrt(L) <= g(x) <= sqrt(U) if g(x) > 0, and -sqrt(U) <= g(x) <= -sqrt(L) if g(x) < 0. A lower bound that
            // is not positive is redundant.

            auto child = std::dynamic_pointer_cast<ExpressionSquare>(C->nonlinearExpression)->child;

            Interval childBounds;

            try
            {
                childBounds = child->getBounds();
            }
            catch(const IntervalError&)
            {
                continue;
            }

            bool hasPositiveLowerBound = (hasLowerBound && C->valueLHS > 0.0);

            if(!hasPositiveLowerBound && !hasUpperBound)
                continue;

            if(childBounds.l() > 0.0)
            {
                C->nonlinearExpression = child;
                C->valueLHS = hasPositiveLowerBound ? std::sqrt(C->valueLHS) : SHOT_DBL_MIN;
                C->valueRHS = hasUpperBound ? std::sqrt(C->valueRHS) : SHOT_DBL_MAX;
            }
            else if(childBounds.u() < 0.0)
            {
                double valueLHS = C->valueLHS;

                C->nonlinearExpression = child;
                C->valueLHS = hasUpperBound ? -std::sqrt(C->valueRHS) : SHOT_DBL_MIN;
                C->valueRHS = hasPositiveLowerBound ? -std::sqrt(valueLHS) : SHOT_DBL_MAX;
            }

            continue;
        }
    }

    for(auto& C : problem->nonlinearConstraints)
    {
        if(C->properties.hasNonlinearExpression && C->nonlinearExpression->getType() == E_NonlinearExpressionTypes::Sum)
        {
            // Removes linear terms, quadratics and constants
            auto sumExpression = std::dynamic_pointer_cast<ExpressionSum>(C->nonlinearExpression);

            // The extracted terms are added to the constraint all at once, since adding them one by one searches
            // the terms of the constraint for every added term
            LinearTerms extractedLinearTerms;
            QuadraticTerms extractedQuadraticTerms;

            for(auto& T : sumExpression->children)
            {
                if(T->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    auto constExpr = std::dynamic_pointer_cast<ExpressionConstant>(T);
                    C->constant += constExpr->constant;
                    constExpr->constant = 0.0; // Will be removed during simplification later on
                }
                else if(T->getType() == E_NonlinearExpressionTypes::Variable)
                {
                    auto variable = std::dynamic_pointer_cast<ExpressionVariable>(T);

                    extractedLinearTerms.push_back(std::make_shared<LinearTerm>(1.0, variable->variable));
                    T = std::make_shared<ExpressionConstant>(0.0); // Will be removed during simplification later on
                }
                else if(T->getType() == E_NonlinearExpressionTypes::Product && T->getNumberOfChildren() == 2)
                {
                    auto product = std::dynamic_pointer_cast<ExpressionProduct>(T);
                    auto child0 = product->children.at(0);
                    auto child1 = product->children.at(1);
                    auto child0Type = child0->getType();
                    auto child1Type = child1->getType();

                    if(child0Type == E_NonlinearExpressionTypes::Constant
                        && child1Type == E_NonlinearExpressionTypes::Variable)
                    {
                        double constant = std::dynamic_pointer_cast<ExpressionConstant>(child0)->constant;
                        auto variable = std::dynamic_pointer_cast<ExpressionVariable>(child1)->variable;

                        extractedLinearTerms.push_back(std::make_shared<LinearTerm>(constant, variable));
                        T = std::make_shared<ExpressionConstant>(0.0); // Will be removed during simplification later on
                    }
                    else if(child1Type == E_NonlinearExpressionTypes::Constant
                        && child0Type == E_NonlinearExpressionTypes::Variable)
                    {
                        double constant = std::dynamic_pointer_cast<ExpressionConstant>(child1)->constant;
                        auto variable = std::dynamic_pointer_cast<ExpressionVariable>(child0)->variable;

                        extractedLinearTerms.push_back(std::make_shared<LinearTerm>(constant, variable));
                        T = std::make_shared<ExpressionConstant>(0.0); // Will be removed during simplification later on
                    }
                    else if(child1Type == E_NonlinearExpressionTypes::Variable
                        && child0Type == E_NonlinearExpressionTypes::Variable)
                    {
                        auto firstVariable = std::dynamic_pointer_cast<ExpressionVariable>(child0)->variable;
                        auto secondVariable = std::dynamic_pointer_cast<ExpressionVariable>(child1)->variable;

                        extractedQuadraticTerms.push_back(
                            std::make_shared<QuadraticTerm>(1.0, firstVariable, secondVariable));
                        T = std::make_shared<ExpressionConstant>(0.0); // Will be removed during simplification later on
                    }
                }
                else if(T->getType() == E_NonlinearExpressionTypes::Product && T->getNumberOfChildren() == 3)
                {
                    auto product = std::dynamic_pointer_cast<ExpressionProduct>(T);
                    Variables variables;
                    double constant = 1.0;
                    int numVariables = 0;
                    int numConstants = 0;

                    for(auto& E : product->children)
                    {
                        auto eType = E->getType();
                        if(eType == E_NonlinearExpressionTypes::Constant)
                        {
                            numConstants++;
                            constant *= std::dynamic_pointer_cast<ExpressionConstant>(E)->constant;
                        }
                        else if(eType == E_NonlinearExpressionTypes::Variable)
                        {
                            numVariables++;
                            variables.push_back(std::dynamic_pointer_cast<ExpressionVariable>(E)->variable);
                        }
                    }

                    // A product of three variables is neither linear nor quadratic, so it stays in the nonlinear
                    // expression
                    if(numVariables + numConstants != 3 || numVariables == 3)
                    {
                        continue;
                    }

                    if(numVariables == 0)
                    {
                        C->constant += constant;
                    }

                    if(numVariables == 1)
                    {
                        extractedLinearTerms.push_back(std::make_shared<LinearTerm>(constant, variables.at(0)));
                    }

                    if(numVariables == 2)
                    {
                        extractedQuadraticTerms.push_back(
                            std::make_shared<QuadraticTerm>(constant, variables.at(0), variables.at(1)));
                    }

                    T = std::make_shared<ExpressionConstant>(0.0); // Will be removed during simplification later on
                }
            }

            if(extractedLinearTerms.size() > 0)
                C->add(extractedLinearTerms);

            if(extractedQuadraticTerms.size() > 0)
                C->add(extractedQuadraticTerms);
        }
    }

    for(auto& C : problem->nonlinearConstraints)
    {
        if(C->properties.hasNonlinearExpression)
        {
            // Runs again to remove zeroes
            C->nonlinearExpression = simplify(C->nonlinearExpression);
        }
    }

    // After reformulations, re-check if objective and constraints are now linear or quadratic
    checkAndConvertObjectivesAndConstraints(problem, extractMonomials, extractSignomials, extractQuadratics);
}

bool isSharedExpression(const NonlinearExpressionPtr& expression)
{
    if(expression.use_count() > 1)
        return (true);

    // The type gives the class of the expression, so it is cast without a dynamic cast or a copy of the pointer,
    // which is much faster for large expressions. All types are listed so that a new one is not missed.
    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Constant:
    case E_NonlinearExpressionTypes::Variable:
        return (false);

    case E_NonlinearExpressionTypes::Negate:
    case E_NonlinearExpressionTypes::Invert:
    case E_NonlinearExpressionTypes::SquareRoot:
    case E_NonlinearExpressionTypes::Log:
    case E_NonlinearExpressionTypes::Exp:
    case E_NonlinearExpressionTypes::Square:
    case E_NonlinearExpressionTypes::Cos:
    case E_NonlinearExpressionTypes::Sin:
    case E_NonlinearExpressionTypes::Tan:
    case E_NonlinearExpressionTypes::ArcCos:
    case E_NonlinearExpressionTypes::ArcSin:
    case E_NonlinearExpressionTypes::ArcTan:
    case E_NonlinearExpressionTypes::Abs:
    case E_NonlinearExpressionTypes::ErrorFunction:
    case E_NonlinearExpressionTypes::SignPower:
    case E_NonlinearExpressionTypes::Sinh:
    case E_NonlinearExpressionTypes::Cosh:
    case E_NonlinearExpressionTypes::Tanh:
        return (isSharedExpression(static_cast<ExpressionUnary*>(expression.get())->child));

    case E_NonlinearExpressionTypes::Divide:
    case E_NonlinearExpressionTypes::Power:
    {
        auto binary = static_cast<ExpressionBinary*>(expression.get());
        return (isSharedExpression(binary->firstChild) || isSharedExpression(binary->secondChild));
    }

    case E_NonlinearExpressionTypes::Sum:
    case E_NonlinearExpressionTypes::Product:
    {
        for(auto& C : static_cast<ExpressionGeneral*>(expression.get())->children)
        {
            if(isSharedExpression(C))
                return (true);
        }

        return (false);
    }
    }

    return (false);
}

NonlinearExpressionPtr copyNonlinearExpression(
    NonlinearExpression* expression, const ProblemPtr destination, bool keepFixedVariables)
{
    return copyNonlinearExpression(expression, destination.get(), keepFixedVariables);
}

NonlinearExpressionPtr copyNonlinearExpression(
    NonlinearExpression* expression, Problem* destination, bool keepFixedVariables)
{
    std::ostringstream outStr;
    int numChildren;

    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Sum:
    {
        numChildren = ((ExpressionSum*)expression)->getNumberOfChildren();

        switch(numChildren)
        {
        case 0:
        {
            return std::make_shared<ExpressionConstant>(0.);
        }
        case 1:
        {
            return copyNonlinearExpression(
                ((ExpressionSum*)expression)->children[0].get(), destination, keepFixedVariables);
        }
        default:
        {
            NonlinearExpressions terms;
            for(int i = 0; i < numChildren; i++)
                terms.push_back(copyNonlinearExpression(
                    ((ExpressionSum*)expression)->children[i].get(), destination, keepFixedVariables));

            return std::make_shared<ExpressionSum>(terms);
        }
        }
    }
    case E_NonlinearExpressionTypes::Negate:
    {
        return std::make_shared<ExpressionNegate>(
            copyNonlinearExpression(((ExpressionNegate*)expression)->child.get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Divide:
    {
        return std::make_shared<ExpressionDivide>(
            copyNonlinearExpression(((ExpressionDivide*)expression)->firstChild.get(), destination, keepFixedVariables),
            copyNonlinearExpression(
                ((ExpressionDivide*)expression)->secondChild.get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Power:
    {
        return std::make_shared<ExpressionPower>(
            copyNonlinearExpression(((ExpressionPower*)expression)->firstChild.get(), destination, keepFixedVariables),
            copyNonlinearExpression(
                ((ExpressionPower*)expression)->secondChild.get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Product:
    {
        numChildren = ((ExpressionProduct*)expression)->getNumberOfChildren();
        switch(numChildren)
        {
        case 0:
        {
            return std::make_shared<ExpressionConstant>(0.);
        }
        case 1:
        {
            return copyNonlinearExpression(
                ((ExpressionProduct*)expression)->children[0].get(), destination, keepFixedVariables);
        }
        default:
        {
            NonlinearExpressions factors;
            for(int i = 0; i < numChildren; i++)
                factors.push_back(copyNonlinearExpression(
                    ((ExpressionProduct*)expression)->children[i].get(), destination, keepFixedVariables));

            return std::make_shared<ExpressionProduct>(factors);
        }
        }
    }
    case E_NonlinearExpressionTypes::Abs:
    {
        return std::make_shared<ExpressionAbs>(
            copyNonlinearExpression((((ExpressionAbs*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Square:
    {
        return std::make_shared<ExpressionSquare>(
            copyNonlinearExpression((((ExpressionSquare*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::SquareRoot:
    {
        return std::make_shared<ExpressionSquareRoot>(copyNonlinearExpression(
            (((ExpressionSquareRoot*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Invert:
    {
        return std::make_shared<ExpressionInvert>(
            copyNonlinearExpression((((ExpressionInvert*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Log:
    {
        return std::make_shared<ExpressionLog>(
            copyNonlinearExpression((((ExpressionLog*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Exp:
    {
        return std::make_shared<ExpressionExp>(
            copyNonlinearExpression((((ExpressionExp*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Sin:
    {
        return std::make_shared<ExpressionSin>(
            copyNonlinearExpression((((ExpressionSin*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Cos:
    {
        return std::make_shared<ExpressionCos>(
            copyNonlinearExpression((((ExpressionCos*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Tan:
    {
        return std::make_shared<ExpressionTan>(
            copyNonlinearExpression((((ExpressionTan*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::ArcSin:
    {
        return std::make_shared<ExpressionArcSin>(
            copyNonlinearExpression((((ExpressionArcSin*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::ArcCos:
    {
        return std::make_shared<ExpressionArcCos>(
            copyNonlinearExpression((((ExpressionArcCos*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::ArcTan:
    {
        return std::make_shared<ExpressionArcTan>(
            copyNonlinearExpression((((ExpressionArcTan*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Sinh:
    {
        return std::make_shared<ExpressionSinh>(
            copyNonlinearExpression((((ExpressionSinh*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Cosh:
    {
        return std::make_shared<ExpressionCosh>(
            copyNonlinearExpression((((ExpressionCosh*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::Tanh:
    {
        return std::make_shared<ExpressionTanh>(
            copyNonlinearExpression((((ExpressionTanh*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::ErrorFunction:
    {
        return std::make_shared<ExpressionErrorFunction>(copyNonlinearExpression(
            (((ExpressionErrorFunction*)expression)->child).get(), destination, keepFixedVariables));
    }
    case E_NonlinearExpressionTypes::SignPower:
    {
        return std::make_shared<ExpressionSignPower>(
            copyNonlinearExpression((((ExpressionSignPower*)expression)->child).get(), destination, keepFixedVariables),
            ((ExpressionSignPower*)expression)->exponent);
    }
    case E_NonlinearExpressionTypes::Constant:
    {
        return std::make_shared<ExpressionConstant>((((ExpressionConstant*)expression)->constant));
    }
    case E_NonlinearExpressionTypes::Variable:
    {
        if(destination == nullptr)
        {
            return std::make_shared<ExpressionVariable>(((ExpressionVariable*)expression)->variable);
        }
        else
        {
            auto exprVariable = (ExpressionVariable*)(expression);

            if(!keepFixedVariables && exprVariable->variable->lowerBound == exprVariable->variable->upperBound)
                return std::make_shared<ExpressionConstant>(exprVariable->variable->lowerBound);
            else
                return std::make_shared<ExpressionVariable>(
                    destination->getVariable(exprVariable->variable->getIndex()));
        }
    }
    default:
    {
        throw OperationNotImplementedException(
            fmt::format("The following operation is not implemented {}", (int)(expression->getType())));
        break;
    }
    }

    return nullptr;
}

} // namespace SHOT
