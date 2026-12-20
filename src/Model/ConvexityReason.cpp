/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "ConvexityReason.h"

#include "Interval.h"
#include "Problem.h"
#include "QuadraticTermsMatrixData.h"

#include "../Environment.h"
#include "../Settings.h"

#include "spdlog/fmt/fmt.h"

#include <sstream>

namespace SHOT
{

namespace
{
    // At most this many characters of an expression are written
    constexpr size_t maximumExpressionLength = 80;

    // At most this many children of a sum are described
    constexpr size_t maximumNumberOfDescribedChildren = 3;

    bool isDecided(E_Convexity convexity)
    {
        return (
            convexity == E_Convexity::Linear || convexity == E_Convexity::Convex || convexity == E_Convexity::Concave);
    }

    std::string join(const std::vector<std::string>& texts, const std::string& separator)
    {
        std::string joined;

        for(size_t i = 0; i < texts.size(); i++)
            joined += (i > 0 ? separator : "") + texts[i];

        return (joined);
    }

    // E.g., "an arcsine" or "a sine"
    std::string withArticle(const std::string& noun)
    {
        bool isVowel = !noun.empty() && std::string("aeiou").find(noun.front()) != std::string::npos;
        return ((isVowel ? "an " : "a ") + noun);
    }

    template <typename T> std::string getText(const T& object)
    {
        std::stringstream stream;
        stream << object;

        auto text = stream.str();

        // The terms of a sum are written with a leading space
        if(auto start = text.find_first_not_of(' '); start != std::string::npos)
            text = text.substr(start);

        if(text.size() > maximumExpressionLength)
            text = text.substr(0, maximumExpressionLength - 3) + "...";

        return (text);
    }

    std::string getTypeName(E_NonlinearExpressionTypes type)
    {
        switch(type)
        {
        case E_NonlinearExpressionTypes::Constant:
            return ("constant");
        case E_NonlinearExpressionTypes::Variable:
            return ("variable");
        case E_NonlinearExpressionTypes::Negate:
            return ("negation");
        case E_NonlinearExpressionTypes::Invert:
            return ("inverse");
        case E_NonlinearExpressionTypes::SquareRoot:
            return ("square root");
        case E_NonlinearExpressionTypes::Log:
            return ("logarithm");
        case E_NonlinearExpressionTypes::Exp:
            return ("exponential");
        case E_NonlinearExpressionTypes::Square:
            return ("square");
        case E_NonlinearExpressionTypes::Cos:
            return ("cosine");
        case E_NonlinearExpressionTypes::Sin:
            return ("sine");
        case E_NonlinearExpressionTypes::Tan:
            return ("tangent");
        case E_NonlinearExpressionTypes::ArcCos:
            return ("arccosine");
        case E_NonlinearExpressionTypes::ArcSin:
            return ("arcsine");
        case E_NonlinearExpressionTypes::ArcTan:
            return ("arctangent");
        case E_NonlinearExpressionTypes::Abs:
            return ("absolute value");
        case E_NonlinearExpressionTypes::ErrorFunction:
            return ("normal distribution function");
        case E_NonlinearExpressionTypes::SignPower:
            return ("signed power");
        case E_NonlinearExpressionTypes::Sinh:
            return ("hyperbolic sine");
        case E_NonlinearExpressionTypes::Cosh:
            return ("hyperbolic cosine");
        case E_NonlinearExpressionTypes::Tanh:
            return ("hyperbolic tangent");
        case E_NonlinearExpressionTypes::Divide:
            return ("quotient");
        case E_NonlinearExpressionTypes::Power:
            return ("power");
        case E_NonlinearExpressionTypes::Sum:
            return ("sum");
        case E_NonlinearExpressionTypes::Product:
            return ("product");
        }

        return ("expression");
    }

    NonlinearExpressions getChildren(const NonlinearExpressionPtr& expression)
    {
        NonlinearExpressions children;

        if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
        {
            children.add(unary->child);
        }
        else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
        {
            children.add(binary->firstChild);
            children.add(binary->secondChild);
        }
        else if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            children = general->children;
        }

        return (children);
    }

    // E.g., "x (linear in [0, 5])"
    std::string describeChild(const NonlinearExpressionPtr& child)
    {
        auto bounds = child->getBounds();

        return (fmt::format(
            "{} ({} in [{}, {}])", getText(child), getConvexityName(child->getConvexity()), bounds.l(), bounds.u()));
    }

    // E.g., "exponential of a linear argument", or the rule, e.g., "perspective"
    std::string describeRoot(const NonlinearExpressionPtr& expression)
    {
        if(auto rule = expression->getConvexityRule(); !rule.empty())
            return (std::string(rule));

        auto type = expression->getType();
        auto children = getChildren(expression);

        if(children.size() == 0)
            return (getTypeName(type));

        if(type == E_NonlinearExpressionTypes::Sum)
        {
            std::vector<std::string> descriptions;
            size_t numberOfNonlinearChildren = 0;

            for(auto& C : children)
            {
                if(C->getConvexity() == E_Convexity::Linear)
                    continue;

                numberOfNonlinearChildren++;

                if(descriptions.size() < maximumNumberOfDescribedChildren)
                    descriptions.push_back(fmt::format("{} {}", getConvexityName(C->getConvexity()), describeRoot(C)));
            }

            if(numberOfNonlinearChildren > descriptions.size())
                descriptions.push_back(fmt::format("{} more", numberOfNonlinearChildren - descriptions.size()));

            return (fmt::format("sum of {}", join(descriptions, ", ")));
        }

        std::vector<std::string> convexities;

        for(auto& C : children)
            convexities.push_back(C->getType() == E_NonlinearExpressionTypes::Constant
                    ? "constant"
                    : getConvexityName(C->getConvexity()));

        if(children.size() == 1)
            return (fmt::format("{} of {} argument", getTypeName(type), withArticle(convexities.front())));

        return (fmt::format("{} of {}", getTypeName(type), join(convexities, " and ")));
    }

    // The subexpression where the detection stopped, with its children
    std::string describeStop(const NonlinearExpressionPtr& expression)
    {
        auto children = getChildren(expression);
        auto convexity = expression->getConvexity();
        std::string description;

        if(expression->getType() == E_NonlinearExpressionTypes::Sum)
        {
            // Only the convex and concave terms that cannot be added
            NonlinearExpressionPtr convexChild;
            NonlinearExpressionPtr concaveChild;

            for(auto& C : children)
            {
                if(!convexChild && C->getConvexity() == E_Convexity::Convex)
                    convexChild = C;
                else if(!concaveChild && C->getConvexity() == E_Convexity::Concave)
                    concaveChild = C;
            }

            if(convexChild && concaveChild)
            {
                description = fmt::format(
                    "a sum of the convex {} and the concave {}", describeRoot(convexChild), describeRoot(concaveChild));
                description += fmt::format(", e.g., {} and {}", getText(convexChild), getText(concaveChild));
            }
        }

        if(description.empty())
        {
            std::vector<std::string> descriptions;

            for(auto& C : children)
                descriptions.push_back(describeChild(C));

            description
                = fmt::format("{} of {}", withArticle(getTypeName(expression->getType())), join(descriptions, " and "));
        }

        if(auto rule = expression->getConvexityRule(); !rule.empty())
            description += fmt::format(" ({})", rule);
        else if(convexity == E_Convexity::Unknown)
            description += ", which no rule covers";

        return (fmt::format("{} is {}: {}", getText(expression), getConvexityName(convexity), description));
    }
} // namespace

std::string getConvexityName(E_Convexity convexity)
{
    switch(convexity)
    {
    case E_Convexity::Linear:
        return ("linear");
    case E_Convexity::Convex:
        return ("convex");
    case E_Convexity::Concave:
        return ("concave");
    case E_Convexity::Nonconvex:
        return ("nonconvex");
    case E_Convexity::Unknown:
        return ("unknown");
    case E_Convexity::NotSet:
        return ("not set");
    }

    return ("not set");
}

bool isConvexityReasonNeeded(const std::weak_ptr<Problem>& ownerProblem)
{
    auto problem = ownerProblem.lock();

    return (problem && problem->env && problem->env->settings
        && problem->env->settings->getSetting<bool>("Output.Debug.Enable"));
}

std::string getExpressionConvexityReason(const NonlinearExpressionPtr& expression)
{
    try
    {
        if(isDecided(expression->getConvexity()))
            return (describeRoot(expression));

        // Follows the first child that is neither convex, concave nor linear, down to where the detection stopped
        auto current = expression;

        while(true)
        {
            NonlinearExpressionPtr undecidedChild;

            for(auto& C : getChildren(current))
            {
                if(!isDecided(C->getConvexity()))
                {
                    undecidedChild = C;
                    break;
                }
            }

            if(!undecidedChild)
                break;

            current = undecidedChild;
        }

        auto description = describeStop(current);

        if(current != expression)
            description = "stopped at " + description;

        return (description);
    }
    catch(const IntervalError&)
    {
        return ("the bounds of a subexpression could not be computed");
    }
}

std::string getQuadraticConvexityReason(QuadraticTerms& terms, double eigenvalueTolerance)
{
    auto convexity = terms.getConvexity();

    if(terms.size() == 0)
        return ("");

    if(terms.allSquares && terms.allPositive)
        return ("squares with nonnegative coefficients");

    if(terms.allSquares && terms.allNegative)
        return ("squares with nonpositive coefficients");

    if(terms.allBilinear)
        return ("only bilinear terms");

    if(convexity == E_Convexity::Unknown)
        return ("the eigenvalue computation failed");

    // A large matrix is checked with factorizations, which only bound the eigenvalues
    if(terms.matrixData->eigenvalues.size() == 0)
    {
        if(convexity == E_Convexity::Convex)
            return (fmt::format("the smallest eigenvalue is at least -{:g} by a factorization", eigenvalueTolerance));

        if(convexity == E_Convexity::Concave)
            return (fmt::format("the largest eigenvalue is at most {:g} by a factorization", eigenvalueTolerance));

        return (fmt::format("the smallest eigenvalue is below -{:g} and the largest above {:g} by factorizations",
            eigenvalueTolerance, eigenvalueTolerance));
    }

    return (fmt::format("the eigenvalues are in [{:.6g}, {:.6g}] with the tolerance {:g}", terms.minEigenValue,
        terms.maxEigenValue, eigenvalueTolerance));
}

namespace
{
    template <typename T> std::string getTermsConvexityReason(T& terms, const std::string& kind)
    {
        auto convexity = terms.getConvexity();

        if(terms.size() == 0)
            return ("");

        if(isDecided(convexity))
            return (fmt::format("{} {} term{}", terms.size(), kind, terms.size() == 1 ? "" : "s"));

        std::string convexTerm;
        std::string concaveTerm;

        for(auto& C : terms)
        {
            auto termConvexity = C->getConvexity();

            if(!isDecided(termConvexity))
                return (fmt::format("the {} term {} is {}", kind, getText(C), getConvexityName(termConvexity)));

            if(convexTerm.empty() && termConvexity == E_Convexity::Convex)
                convexTerm = getText(C);
            else if(concaveTerm.empty() && termConvexity == E_Convexity::Concave)
                concaveTerm = getText(C);
        }

        return (fmt::format("the convex {} term {} and the concave {}", kind, convexTerm, concaveTerm));
    }
} // namespace

std::string getMonomialConvexityReason(MonomialTerms& terms) { return (getTermsConvexityReason(terms, "monomial")); }

std::string getSignomialConvexityReason(SignomialTerms& terms) { return (getTermsConvexityReason(terms, "signomial")); }

void FunctionConvexityReason::add(const std::string& part, E_Convexity convexity, const std::string& reason)
{
    parts.push_back({ part, convexity, reason });
}

FunctionConvexityReason::FunctionConvexityReason(const std::weak_ptr<Problem>& ownerProblem)
{
    if(auto problem = ownerProblem.lock(); problem && problem->env && problem->env->settings)
    {
        eigenvalueTolerance
            = problem->env->settings->getSetting<double>("Model.Convexity.Quadratics.EigenValueTolerance");
    }
}

void FunctionConvexityReason::addQuadraticTerms(QuadraticTerms& terms)
{
    if(terms.size() > 0)
        add("quadratic terms", terms.getConvexity(), getQuadraticConvexityReason(terms, eigenvalueTolerance));
}

void FunctionConvexityReason::addNonlinearParts(
    MonomialTerms& monomialTerms, SignomialTerms& signomialTerms, const NonlinearExpressionPtr& expression)
{
    if(monomialTerms.size() > 0)
        add("monomial terms", monomialTerms.getConvexity(), getMonomialConvexityReason(monomialTerms));

    if(signomialTerms.size() > 0)
        add("signomial terms", signomialTerms.getConvexity(), getSignomialConvexityReason(signomialTerms));

    if(!expression)
        return;

    E_Convexity convexity;

    try
    {
        convexity = expression->getConvexity();
    }
    catch(const IntervalError&)
    {
        convexity = E_Convexity::Unknown;
    }

    add("nonlinear expression", convexity, getExpressionConvexityReason(expression));
}

std::string FunctionConvexityReason::get(E_Convexity functionConvexity) const
{
    std::vector<std::string> descriptions;

    auto describe = [](const Part& part)
    {
        if(part.reason.empty())
            return (fmt::format("{} {}", getConvexityName(part.convexity), part.name));

        return (fmt::format("{} {} ({})", getConvexityName(part.convexity), part.name, part.reason));
    };

    if(!isDecided(functionConvexity))
    {
        for(auto& P : parts)
        {
            if(!isDecided(P.convexity))
                descriptions.push_back(describe(P));
        }

        if(!descriptions.empty())
            return (join(descriptions, "; "));

        // Convex and concave parts, which cannot be added
        for(auto& P : parts)
        {
            if(P.convexity == E_Convexity::Convex || P.convexity == E_Convexity::Concave)
                descriptions.push_back(describe(P));
        }

        return (join(descriptions, " plus "));
    }

    for(auto& P : parts)
    {
        if(P.convexity != E_Convexity::Linear)
            descriptions.push_back(describe(P));
    }

    return (join(descriptions, " plus "));
}

std::string getConstraintConvexityReason(E_Convexity constraintConvexity, E_Convexity functionConvexity,
    const std::string& functionReason, bool hasLowerBound, bool hasUpperBound)
{
    if(constraintConvexity == functionConvexity || !isDecided(functionConvexity))
        return (functionReason);

    std::string bounds = hasLowerBound && hasUpperBound ? "both a lower and an upper bound"
        : hasLowerBound                                 ? "a lower bound"
                                                        : "an upper bound";
    std::string reason
        = fmt::format("the function is {}, but the constraint has {}", getConvexityName(functionConvexity), bounds);

    if(!functionReason.empty())
        reason += ": " + functionReason;

    return (reason);
}

} // namespace SHOT
