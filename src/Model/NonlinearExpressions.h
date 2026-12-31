/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @note The monotonicity and convexity identification is strongly influenced by that of Suspect
   (https://github.com/cog-imperial/suspect) by Francesco Ceccon, Imperial College London

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Enums.h"
#include "Variables.h"

#include "../Utilities.h"

#include "CppAD.h"

#include <map>
#include <memory>
#include <optional>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace SHOT
{

using FactorableFunction = CppAD::AD<double>;
using FactorableFunctionPtr = std::shared_ptr<FactorableFunction>;

enum class E_NonlinearExpressionTypes
{
    Constant,
    Variable,
    Negate,
    Invert,
    SquareRoot,
    Log,
    Exp,
    Square,
    Cos,
    Sin,
    Tan,
    ArcCos,
    ArcSin,
    ArcTan,
    Abs,
    ErrorFunction,
    SignPower,
    Sinh,
    Cosh,
    Tanh,
    Divide,
    Power,
    Sum,
    Product
};

inline E_Monotonicity negateMonotonicity(E_Monotonicity monotonicity)
{
    E_Monotonicity resultMonotonicity;

    switch(monotonicity)
    {
    case(E_Monotonicity::Constant):
        resultMonotonicity = E_Monotonicity::Constant;
        break;

    case(E_Monotonicity::Nondecreasing):
        resultMonotonicity = E_Monotonicity::Nonincreasing;
        break;

    case(E_Monotonicity::Nonincreasing):
        resultMonotonicity = E_Monotonicity::Nondecreasing;
        break;

    case(E_Monotonicity::Unknown):
        resultMonotonicity = E_Monotonicity::Unknown;
        break;

    default:
        resultMonotonicity = E_Monotonicity::NotSet;
        break;
    }

    return resultMonotonicity;
}

inline E_Convexity getConvexityTimesWithConstantFunction(E_Convexity nonconstantConvexity, Interval constantBound)
{
    if(nonconstantConvexity == E_Convexity::Linear)
        return E_Convexity::Linear;

    if(nonconstantConvexity == E_Convexity::Convex && constantBound.l() >= 0.0)
        return E_Convexity::Convex;

    if(nonconstantConvexity == E_Convexity::Concave && constantBound.u() <= 0.0)
        return E_Convexity::Convex;

    if(nonconstantConvexity == E_Convexity::Concave && constantBound.l() >= 0.0)
        return E_Convexity::Concave;

    if(nonconstantConvexity == E_Convexity::Convex && constantBound.u() <= 0.0)
        return E_Convexity::Concave;

    return E_Convexity::Unknown;
}

inline E_Monotonicity getMonotonicityTimesWithConstantFunction(
    E_Monotonicity nonconstantMonotonicity, Interval constantBound)
{
    if(nonconstantMonotonicity == E_Monotonicity::Nondecreasing && constantBound.l() >= 0.0)
        return E_Monotonicity::Nondecreasing;

    if(nonconstantMonotonicity == E_Monotonicity::Nonincreasing && constantBound.u() <= 0.0)
        return E_Monotonicity::Nondecreasing;

    if(nonconstantMonotonicity == E_Monotonicity::Nondecreasing && constantBound.u() <= 0.0)
        return E_Monotonicity::Nonincreasing;

    if(nonconstantMonotonicity == E_Monotonicity::Nonincreasing && constantBound.l() >= 0.0)
        return E_Monotonicity::Nonincreasing;

    return E_Monotonicity::Unknown;
}

class NonlinearExpression
{
public:
    virtual ~NonlinearExpression() = default;

    std::weak_ptr<Problem> ownerProblem;

    virtual inline void takeOwnership(const ProblemPtr& owner) { ownerProblem = owner; }

    virtual double calculate([[maybe_unused]] const VectorDouble& point) const = 0;
    virtual Interval calculate([[maybe_unused]] const IntervalVector& intervalVector) const = 0;
    virtual Interval getBounds() const = 0;

    virtual bool tightenBounds(Interval bound) = 0;

    virtual FactorableFunction getFactorableFunction() = 0;

    virtual std::ostream& print(std::ostream&) const = 0;

    virtual E_NonlinearExpressionTypes getType() const = 0;

    virtual E_Convexity getConvexity() const = 0;

    // The rule beyond the composition of the convexities of the children that gave the convexity, e.g., "perspective",
    // or empty
    virtual std::string_view getConvexityRule() const { return { }; }
    virtual E_Monotonicity getMonotonicity() const = 0;

    virtual int getNumberOfChildren() const = 0;

    // Appends the variables in the expression that are not in nonlinearVariables already, in the order they appear
    void appendNonlinearVariables(Variables& nonlinearVariables);

    // Appends the variables in the expression, a variable once for every time it appears. Checking for every variable
    // whether it has been appended already would be quadratic in the number of variables
    virtual void collectNonlinearVariables([[maybe_unused]] Variables& nonlinearVariables) = 0;

    inline friend std::ostream& operator<<(std::ostream& stream, const NonlinearExpression& expr)
    {
        return expr.print(stream); // polymorphic print via reference
    };

    virtual bool operator==(const NonlinearExpression& rhs) const = 0;
};

using NonlinearExpressionPtr = std::shared_ptr<NonlinearExpression>;

inline std::ostream& operator<<(std::ostream& stream, NonlinearExpressionPtr expr)
{
    if(expr != nullptr)
    {
        stream << *expr;
    }

    return stream;
}

// Whether sign * s * expression is convex, where s = linearCoefficient * linearVariable + constant is positive
bool checkPerspectiveConvexity(NonlinearExpressionPtr expression, double linearCoefficient, VariablePtr linearVariable,
    double constant, double sign = 1.0);

// The degree a_1 + ... + a_n if the expression is c * g_1^a_1 * ... * g_n^a_n with c > 0, a_i > 0 and nonnegative
// concave (or affine) functions g_i, e.g., x^2*y or sqrt((c - x)*y). The logarithm of such a product is concave, its
// inverse is convex, and with degree at most one it is concave itself.
std::optional<double> getConcavePowerProductDegree(const NonlinearExpressionPtr& expression);

// The degree a_1 + ... + a_n if the expression is c / (g_1^a_1 * ... * g_n^a_n) with c > 0, a_i > 0 and nonnegative
// concave (or affine) functions g_i, e.g., 2 * x^-0.5 * y^-1, or zero for a positive constant. A sum of such terms
// t_i to a power p < 0 is concave if -p times the degree of each term is at most one, since it is the power mean
// (u_1^-r + ... + u_n^-r)^(-1/r) with r = -1/p > 0, which is concave and nondecreasing, of the concave u_i = t_i^p.
std::optional<double> getInversePowerProductDegree(const NonlinearExpressionPtr& expression);

// The convexity of u * log(g) for an affine function u, which is known if g = a + b*u with a >= 0: u * log(a + b*u)
// has the second derivative b(2a + bu)/(a + bu)^2 in u, which has the sign of b where a + bu > 0. It is also known for
// the relative entropy, g = u/h or g = h/u with h affine.
E_Convexity getAffineTimesLogConvexity(const NonlinearExpressionPtr& factor, const NonlinearExpressionPtr& logArgument);

// The degree d for which f(t*x) = t^d * f(x) for all t > 0, if the form of the expression shows that there is one. It
// is, e.g., 1 for sqrt(x^2 + y^2), x^2/y and x*log(x/y), and 0 for a constant.
std::optional<double> getHomogeneityDegree(const NonlinearExpressionPtr& expression);

// The tolerance for the rounding of exponents and their products and sums when such degrees are compared
constexpr double homogeneityDegreeTolerance = 1e-12;

// The expression as (coefficient, variable, constant) if it is a variable or a sum of a linear term and a constant,
// e.g., the linear factor s of a perspective s * f(x / s), which can be an auxiliary variable for the sum
std::optional<std::tuple<double, VariablePtr, double>> getAsLinearTermPlusConstant(
    const NonlinearExpressionPtr& expression);

class NonlinearExpressions : private std::vector<NonlinearExpressionPtr>
{
public:
    using std::vector<NonlinearExpressionPtr>::operator[];

    using std::vector<NonlinearExpressionPtr>::at;
    using std::vector<NonlinearExpressionPtr>::begin;
    using std::vector<NonlinearExpressionPtr>::clear;
    using std::vector<NonlinearExpressionPtr>::end;
    using std::vector<NonlinearExpressionPtr>::erase;
    using std::vector<NonlinearExpressionPtr>::push_back;
    using std::vector<NonlinearExpressionPtr>::reserve;
    using std::vector<NonlinearExpressionPtr>::resize;
    using std::vector<NonlinearExpressionPtr>::size;

    NonlinearExpressions() = default;
    NonlinearExpressions(std::initializer_list<NonlinearExpressionPtr> expressions)
    {
        for(auto& E : expressions)
            (*this).push_back(E);
    };

    explicit NonlinearExpressions(std::vector<NonlinearExpressionPtr> expressions)
        : std::vector<NonlinearExpressionPtr>(std::move(expressions)) { };

    inline void add(NonlinearExpressionPtr expression) { (*this).push_back(expression); };
    inline void add(const NonlinearExpressions& expressions)
    {
        // The number of expressions and the capacity are taken before the first one is added, so that adding the
        // expressions to themselves neither reallocates the container being read nor reads what has just been added
        size_t numberOfExpressions = expressions.size();
        (*this).reserve(size() + numberOfExpressions);

        for(size_t i = 0; i < numberOfExpressions; i++)
            (*this).push_back(expressions[i]);
    };
};

// The operands of the expression, which are none for a variable or a constant
NonlinearExpressions getChildren(const NonlinearExpressionPtr& expression);

// The degree of the product of the factors, as for getConcavePowerProductDegree() of a product expression
std::optional<double> getConcavePowerProductDegree(const NonlinearExpressions& factors);

// Destroys the descendants that are destroyed with an expression one at a time instead of recursively. A sum built by
// adding one term at a time is as deep as its number of terms, and destroying it recursively would overflow the stack
void releaseChildren(NonlinearExpressionPtr& child);
void releaseChildren(NonlinearExpressions& children);

// The expression with every sum or product that is a term of a sum or a factor of a product, respectively, replaced by
// its terms or factors, e.g., (a + b) + c by a + b + c, without recursion. This keeps a sum built by adding one term
// at a time from overflowing the stack in the recursive passes over the expression. The expression is not changed,
// since parts of it can be used elsewhere: the nodes above a flattened one are new, and the parts without nested sums
// or products are kept
NonlinearExpressionPtr flattenNestedSumsAndProducts(const NonlinearExpressionPtr& expression);

// Whether two expressions have the same structure: the same operations with the same constants, the same variables
// and the children in the same order. Unlike operator==, which compares the children as pointers, this compares
// separate copies of an expression as equal.
bool isStructurallyEqual(const NonlinearExpressionPtr& first, const NonlinearExpressionPtr& second);

// The expression e and the factor k of an expression that is k * e, -e or e, e.g., e = exp(x) and k = -2 for
// -(2 * exp(x)), so that equal expressions with different constant factors are found
std::pair<NonlinearExpressionPtr, double> splitConstantFactor(const NonlinearExpressionPtr& expression);

class ExpressionConstant : public NonlinearExpression
{
public:
    double constant = 0;
    ExpressionConstant(double constant) : constant(constant) { };

    inline double calculate([[maybe_unused]] const VectorDouble& point) const override { return constant; };

    inline Interval calculate([[maybe_unused]] const IntervalVector& intervalVector) const override
    {
        return (Interval(constant));
    };

    inline Interval getBounds() const override { return Interval(constant); };

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return false; };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override { return stream << constant; };

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Constant; };

    inline E_Convexity getConvexity() const override { return E_Convexity::Linear; };
    inline E_Monotonicity getMonotonicity() const override { return E_Monotonicity::Constant; };

    inline int getNumberOfChildren() const override { return 0; }

    inline void collectNonlinearVariables([[maybe_unused]] Variables& nonlinearVariables) override { };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (static_cast<const ExpressionConstant&>(rhs).constant == constant);
    };
};

class ExpressionVariable : public NonlinearExpression
{
public:
    VariablePtr variable;

    ExpressionVariable(VariablePtr variable) : variable(variable) { };

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        ownerProblem = owner;
        assert(variable->ownerProblem.lock().get() == owner.get());
    }

    inline double calculate(const VectorDouble& point) const override { return (variable->calculate(point)); };

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (variable->calculate(intervalVector));
    };

    FactorableFunction getFactorableFunction() override;

    inline Interval getBounds() const override { return (variable->getBound()); };

    inline bool tightenBounds(Interval bound) override { return (variable->tightenBounds(bound)); };

    inline std::ostream& print(std::ostream& stream) const override { return stream << variable->name; };

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Variable; };

    inline E_Convexity getConvexity() const override { return E_Convexity::Linear; };
    inline E_Monotonicity getMonotonicity() const override { return E_Monotonicity::Nondecreasing; };

    inline int getNumberOfChildren() const override { return 0; }

    inline void collectNonlinearVariables(Variables& nonlinearVariables) override
    {
        nonlinearVariables.push_back(variable);
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (static_cast<const ExpressionVariable&>(rhs).variable == variable);
    };
};

using ExpressionVariablePtr = std::shared_ptr<ExpressionVariable>;

class ExpressionUnary : public NonlinearExpression
{
public:
    NonlinearExpressionPtr child;

    ~ExpressionUnary() override { releaseChildren(child); }

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        ownerProblem = owner;
        child->takeOwnership(owner);
    }

    double calculate(const VectorDouble& point) const override = 0;
    Interval calculate(const IntervalVector& intervalVector) const override = 0;
    FactorableFunction getFactorableFunction() override = 0;
    E_NonlinearExpressionTypes getType() const override = 0;

    inline int getNumberOfChildren() const override { return 1; }

    inline void collectNonlinearVariables(Variables& nonlinearVariables) override
    {
        child->collectNonlinearVariables(nonlinearVariables);
    };
};

class ExpressionBinary : public NonlinearExpression
{
private:
public:
    NonlinearExpressionPtr firstChild;
    NonlinearExpressionPtr secondChild;

    ~ExpressionBinary() override
    {
        releaseChildren(firstChild);
        releaseChildren(secondChild);
    }

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        ownerProblem = owner;
        firstChild->takeOwnership(owner);
        secondChild->takeOwnership(owner);
    }

    double calculate(const VectorDouble& point) const override = 0;
    Interval calculate(const IntervalVector& intervalVector) const override = 0;
    FactorableFunction getFactorableFunction() override = 0;
    E_NonlinearExpressionTypes getType() const override = 0;

    inline int getNumberOfChildren() const override { return 2; }

    inline void collectNonlinearVariables(Variables& nonlinearVariables) override
    {
        firstChild->collectNonlinearVariables(nonlinearVariables);
        secondChild->collectNonlinearVariables(nonlinearVariables);
    };
};

class ExpressionGeneral : public NonlinearExpression
{
public:
    NonlinearExpressions children;

    ~ExpressionGeneral() override { releaseChildren(children); }

    inline void takeOwnership(const ProblemPtr& owner) override
    {
        ownerProblem = owner;

        for(auto& C : children)
            C->takeOwnership(owner);
    }

    double calculate(const VectorDouble& point) const override = 0;
    Interval calculate(const IntervalVector& intervalVector) const override = 0;
    FactorableFunction getFactorableFunction() override = 0;
    E_NonlinearExpressionTypes getType() const override = 0;

    inline int getNumberOfChildren() const override { return static_cast<int>(children.size()); }

    inline void collectNonlinearVariables(Variables& nonlinearVariables) override
    {
        for(auto& C : children)
            C->collectNonlinearVariables(nonlinearVariables);
    };
};

// Begin unary operations

class ExpressionNegate : public ExpressionUnary
{
public:
    ExpressionNegate() = default;

    ExpressionNegate(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (-child->calculate(point)); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (-child->calculate(intervalVector));
    }

    inline Interval getBounds() const override { return (-child->getBounds()); };

    inline bool tightenBounds(Interval bound) override { return (child->tightenBounds(-bound)); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "-" << child;
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Negate; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        E_Convexity resultConvexity;

        switch(childConvexity)
        {
        case(E_Convexity::Linear):
            resultConvexity = E_Convexity::Linear;
            break;

        case(E_Convexity::Convex):
            resultConvexity = E_Convexity::Concave;
            break;

        case(E_Convexity::Concave):
            resultConvexity = E_Convexity::Convex;
            break;

        case(E_Convexity::Nonconvex):
            resultConvexity = E_Convexity::Nonconvex;
            break;

        case(E_Convexity::Unknown):
            resultConvexity = E_Convexity::Unknown;
            break;

        default:
            resultConvexity = E_Convexity::NotSet;
            break;
        }

        return resultConvexity;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        E_Monotonicity resultMonotonicity = negateMonotonicity(childMonotonicity);

        return resultMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionNegate&>(rhs).child.get() == child.get());
    };
};

class ExpressionInvert : public ExpressionUnary
{
public:
    ExpressionInvert() = default;

    ExpressionInvert(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (1.0 / child->calculate(point)); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        auto denominatorBounds = child->calculate(intervalVector);

        // The interval division throws for a denominator that contains zero
        if(containsZero(denominatorBounds))
            return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));

        return (1.0 / denominatorBounds);
    }

    inline Interval getBounds() const override
    {
        auto denominatorBounds = child->getBounds();

        if(containsZero(denominatorBounds))
            return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));

        return (1.0 / denominatorBounds);
    }

    inline bool tightenBounds(Interval bound) override
    {
        if(bound.l() == 0.0 && bound.u() > SHOT_DBL_EPS)
            bound.l() = SHOT_DBL_EPS;

        if(bound.u() == 0.0 && bound.l() < -SHOT_DBL_EPS)
            bound.u() = -SHOT_DBL_EPS;

        if(bound.l() <= 0.0 && bound.u() >= 0.0)
            return (false);

        return (child->tightenBounds(1.0 / bound));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "1/" << child;
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Invert; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto bounds = child->getBounds();

        // The bounds of the child may reach zero, e.g., 1/(c-x) with x <= c, since the function then tends to
        // infinity at the boundary of its domain, but they may not contain zero in their interior
        if(!(bounds.l() >= 0.0 && bounds.u() > 0.0) && !(bounds.u() <= 0.0 && bounds.l() < 0.0))
            return E_Convexity::Unknown;

        if(bounds.l() >= 0 && childConvexity == E_Convexity::Concave)
            return E_Convexity::Convex;

        if(bounds.l() >= 0 && childConvexity == E_Convexity::Linear)
            return E_Convexity::Convex;

        if(bounds.u() <= 0 && childConvexity == E_Convexity::Convex)
            return E_Convexity::Concave;

        if(bounds.u() <= 0 && childConvexity == E_Convexity::Linear)
            return E_Convexity::Concave;

        // The inverse of a product of powers of nonnegative concave functions, e.g., 1/(x^2*y), is log-convex
        if(getConcavePowerProductDegree(child))
            return E_Convexity::Convex;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        auto bounds = child->getBounds();

        if(childMonotonicity == E_Monotonicity::Constant && (bounds.l() == 0.0 || bounds.u() == 0.0))
            return E_Monotonicity::Unknown;

        if(childMonotonicity == E_Monotonicity::Constant)
            return E_Monotonicity::Constant;

        if(childMonotonicity == E_Monotonicity::Nonincreasing)
            return E_Monotonicity::Nondecreasing;

        if(childMonotonicity == E_Monotonicity::Nondecreasing)
            return E_Monotonicity::Nonincreasing;

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionInvert&>(rhs).child.get() == child.get());
    };
};

class ExpressionSquareRoot : public ExpressionUnary
{
public:
    ExpressionSquareRoot() = default;

    ExpressionSquareRoot(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (sqrt(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (sqrt(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override
    {
        auto childBounds = child->getBounds();

        if(childBounds.l() < 0.0)
            childBounds.l() = 0.0;

        return (sqrt(childBounds));
    }

    inline bool tightenBounds(Interval bound) override
    {
        if(bound.l() < 0.0 && bound.u() < 0.0)
            return (false);

        // sqrt(child) is never negative, so a negative lower part of the candidate is vacuous -- clamp it away
        // instead of letting it inflate pow(bound, 2)'s upper bound to infinity.
        if(bound.l() < 0.0)
            bound.l() = 0.0;

        auto interval = pow(bound, 2);

        return (child->tightenBounds(interval));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "sqrt(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::SquareRoot; }

    inline E_Convexity getConvexity() const override { return (getConvexityAndRule().first); }

    inline std::string_view getConvexityRule() const override { return (getConvexityAndRule().second); }

    // The convexity and the rule beyond the composition rules that gave it, or an empty rule
    inline std::pair<E_Convexity, std::string_view> getConvexityAndRule() const
    {
        // The terms of the argument: those of a sum, or the argument itself, e.g., a single square
        NonlinearExpressions children;

        if(child->getType() == E_NonlinearExpressionTypes::Sum)
            children = std::dynamic_pointer_cast<ExpressionGeneral>(child)->children;
        else
            children.add(child);

        // A term counts as a (Euclidean-norm-compatible) square if it is either a bare Square(affine), or a
        // Product of a non-negative Constant and a Square(affine) -- e.g. GAMS's "0.5*sqr(...)" parses as
        // Product(Constant(0.5), Square(...)), not as a bare Square node. Scaling a convex Square by a
        // non-negative constant preserves convexity, so this remains within the SOCP-representable special case
        auto isNonnegativelyScaledSquare = [](const NonlinearExpressionPtr& expr)
        {
            if(expr->getType() == E_NonlinearExpressionTypes::Square)
                return true;

            if(expr->getType() != E_NonlinearExpressionTypes::Product)
                return false;

            auto product = std::static_pointer_cast<ExpressionGeneral>(expr);

            if(product->children.size() != 2)
                return false;

            for(int i = 0; i < 2; i++)
            {
                auto& factor = product->children.at(i);
                auto& other = product->children.at(1 - i);

                if(factor->getType() == E_NonlinearExpressionTypes::Constant && factor->getBounds().l() >= 0
                    && other->getType() == E_NonlinearExpressionTypes::Square)
                    return true;
            }

            return false;
        };

        // A nonnegative constant is the square of its square root, e.g., sqrt(x^2 + 1), and at least one term is a
        // square
        auto isValid = false;

        for(auto& C : children)
        {
            if(C->getType() == E_NonlinearExpressionTypes::Constant && C->getBounds().l() >= 0)
                continue;

            if(!(isNonnegativelyScaledSquare(C) && C->getBounds().l() >= 0
                   && (C->getConvexity() == E_Convexity::Convex)))
            {
                isValid = false;
                break;
            }

            isValid = true;
        }

        if(isValid)
            return { E_Convexity::Convex, "Euclidean norm" };

        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if(childBounds.l() >= 0 && childConvexity == E_Convexity::Concave)
            return { E_Convexity::Concave, "" };

        // The square root of a product of powers of nonnegative concave functions with degree at most two, e.g.,
        // sqrt((c - x)*y), is a geometric mean, which is concave
        if(auto degree = getConcavePowerProductDegree(child); degree && 0.5 * *degree <= 1.0 + 1e-12)
            return { E_Convexity::Concave, "geometric mean" };

        return { E_Convexity::Unknown, "" };
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        return childMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionSquareRoot&>(rhs).child.get() == child.get());
    };
};

class ExpressionLog : public ExpressionUnary
{
public:
    ExpressionLog() = default;

    ExpressionLog(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (log(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        auto childValue = child->calculate(intervalVector);

        if(childValue.l() <= 0)
            childValue.l() = SHOT_DBL_EPS;

        return (log(childValue));
    }

    inline Interval getBounds() const override
    {
        auto childValue = child->getBounds();

        if(childValue.l() <= 0)
            childValue.l() = SHOT_DBL_EPS;

        return (log(childValue));
    }

    inline bool tightenBounds(Interval bound) override { return (child->tightenBounds(exp(bound))); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "log(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Log; }

    inline E_Convexity getConvexity() const override { return (getConvexityAndRule().first); }

    inline std::string_view getConvexityRule() const override { return (getConvexityAndRule().second); }

    // The convexity and the rule beyond the composition rules that gave it, or an empty rule
    inline std::pair<E_Convexity, std::string_view> getConvexityAndRule() const
    {
        auto childConvexity = child->getConvexity();

        if(childConvexity == E_Convexity::Concave || childConvexity == E_Convexity::Linear)
            return { E_Convexity::Concave, "" };

        // The logarithm of a product of powers of nonnegative concave functions, e.g., log(x*y), is a sum of their
        // logarithms with positive factors
        if(getConcavePowerProductDegree(child))
            return { E_Convexity::Concave, "" };

        if(isSumOfExponentials(child))
            return { E_Convexity::Convex, "log-sum-exp" };

        return { E_Convexity::Unknown, "" };
    };

    // Whether the expression is a sum of exponentials of convex functions with positive factors and of positive
    // constants, e.g., exp(x) + 2*exp(y^2) or 1 + exp(x), whose logarithm is convex: log-sum-exp is convex and
    // increasing in each argument, and a positive constant c is exp(log(c))
    static inline bool isSumOfExponentials(const NonlinearExpressionPtr& expression)
    {
        auto isPositiveConstant = [](const NonlinearExpressionPtr& term)
        {
            return (term->getType() == E_NonlinearExpressionTypes::Constant
                && std::static_pointer_cast<ExpressionConstant>(term)->constant > 0.0);
        };

        auto isExponentialOfConvex = [](const NonlinearExpressionPtr& term)
        {
            if(term->getType() != E_NonlinearExpressionTypes::Exp)
                return false;

            auto argumentConvexity = std::static_pointer_cast<ExpressionUnary>(term)->child->getConvexity();
            return (argumentConvexity == E_Convexity::Convex || argumentConvexity == E_Convexity::Linear);
        };

        NonlinearExpressions terms;

        if(expression->getType() == E_NonlinearExpressionTypes::Sum)
            terms = std::static_pointer_cast<ExpressionGeneral>(expression)->children;
        else
            terms.add(expression);

        bool hasExponential = false;

        for(auto& T : terms)
        {
            if(isPositiveConstant(T))
                continue;

            if(isExponentialOfConvex(T))
            {
                hasExponential = true;
                continue;
            }

            // A positive factor times an exponential, e.g., 2*exp(y)
            if(T->getType() != E_NonlinearExpressionTypes::Product)
                return false;

            auto& factors = std::static_pointer_cast<ExpressionGeneral>(T)->children;
            int numberOfExponentials = 0;

            for(auto& F : factors)
            {
                if(isExponentialOfConvex(F))
                    numberOfExponentials++;
                else if(!isPositiveConstant(F))
                    return false;
            }

            if(numberOfExponentials != 1)
                return false;

            hasExponential = true;
        }

        return (hasExponential);
    }

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        return childMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionLog&>(rhs).child.get() == child.get());
    };
};

class ExpressionExp : public ExpressionUnary
{
public:
    ExpressionExp() = default;

    ExpressionExp(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (exp(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (exp(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (exp(child->getBounds())); }

    inline bool tightenBounds(Interval bound) override
    {
        if(bound.u() <= 0)
            return false; // exp() > 0 always; a nonpositive upper bound means infeasible, nothing to propagate

        // A nonpositive lower bound carries no information (exp(x) can get arbitrarily close to 0 for x -> -inf,
        // satisfying any positive upper cap), so it must map to -inf, not to log() of some small positive floor --
        // the latter would fabricate a lower bound on the child that the constraint never actually implied.
        double newLower = (bound.l() <= 0) ? -SHOT_DBL_INF : std::log(bound.l());

        return (child->tightenBounds(Interval(newLower, std::log(bound.u()))));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "exp(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Exp; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();

        if(childConvexity == E_Convexity::Convex || childConvexity == E_Convexity::Linear)
            return E_Convexity::Convex;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        return childMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionExp&>(rhs).child.get() == child.get());
    };
};

class ExpressionSquare : public ExpressionUnary
{
public:
    ExpressionSquare() = default;

    ExpressionSquare(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override
    {
        auto value = child->calculate(point);
        return (value * value);
    }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        auto value = child->calculate(intervalVector);

        auto interval = pow(value, 2);

        return (interval);
    }

    inline Interval getBounds() const override
    {
        auto value = child->getBounds();

        auto interval = pow(value, 2);

        return (interval);
    }

    inline bool tightenBounds(Interval bound) override
    {
        if(bound.u() < 0)
            return (false);

        // The square discards the sign of the child, so a bound on the square only resolves it if the child's domain
        // is on one side of zero. Otherwise only the upper bound can be used, since a positive lower bound would
        // exclude an interval around zero, which cannot be represented.
        auto roots = sqrt(Interval(std::max(0.0, bound.l()), bound.u()));
        auto childBound = child->getBounds();

        if(childBound.l() >= 0)
            return (child->tightenBounds(roots));

        if(childBound.u() <= 0)
            return (child->tightenBounds(-roots));

        return (child->tightenBounds(Interval(-roots.u(), roots.u())));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "(" << child << ")^2";
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Square; }

    inline E_Convexity getConvexity() const override
    {
        auto baseBounds = child->getBounds();
        auto baseConvexity = child->getConvexity();

        if(baseConvexity == E_Convexity::Linear)
            return E_Convexity::Convex;

        if(baseConvexity == E_Convexity::Convex && baseBounds.l() >= 0)
            return E_Convexity::Convex;

        if(baseConvexity == E_Convexity::Concave && baseBounds.u() <= 0)
            return E_Convexity::Convex;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();

        auto bounds = child->getBounds();

        if(childMonotonicity == E_Monotonicity::Constant)
            return E_Monotonicity::Constant;

        if((childMonotonicity == E_Monotonicity::Nondecreasing && bounds.l() >= 0.0)
            || (childMonotonicity == E_Monotonicity::Nonincreasing && bounds.u() <= 0.0))
            return E_Monotonicity::Nondecreasing;

        if((childMonotonicity == E_Monotonicity::Nonincreasing && bounds.l() >= 0.0)
            || (childMonotonicity == E_Monotonicity::Nondecreasing && bounds.u() <= 0.0))
            return E_Monotonicity::Nonincreasing;

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionSquare&>(rhs).child.get() == child.get());
    };
};

class ExpressionSin : public ExpressionUnary
{
public:
    ExpressionSin() = default;

    ExpressionSin(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (sin(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (sin(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (sin(child->getBounds())); }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return (false); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "sin(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Sin; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if(childBounds.u() > M_PI)
            return E_Convexity::Unknown;

        auto sinBounds = sin(childBounds);

        if(sinBounds.l() * sinBounds.u() < 0)
            return E_Convexity::Unknown;

        auto cosBounds = cos(childBounds);

        // sin is concave where it is nonnegative and convex where it is nonpositive, and increasing where cos is
        // nonnegative and decreasing where it is nonpositive on the whole interval. A concave function that is
        // increasing (decreasing) of a concave (convex) function is concave, and a convex function that is increasing
        // (decreasing) of a convex (concave) function is convex.
        if(sinBounds.l() >= 0)
        {
            if(childConvexity == E_Convexity::Linear)
                return E_Convexity::Concave;

            if(childConvexity == E_Convexity::Convex && cosBounds.u() <= 0)
                return E_Convexity::Concave;

            if(childConvexity == E_Convexity::Concave && cosBounds.l() >= 0)
                return E_Convexity::Concave;
        }
        else if(sinBounds.u() <= 0)
        {
            if(childConvexity == E_Convexity::Linear)
                return E_Convexity::Convex;

            if(childConvexity == E_Convexity::Concave && cosBounds.u() <= 0)
                return E_Convexity::Convex;

            if(childConvexity == E_Convexity::Convex && cosBounds.l() >= 0)
                return E_Convexity::Convex;
        }

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        auto childBounds = child->getBounds();

        auto cosBounds = cos(childBounds);

        if(childMonotonicity == E_Monotonicity::Nondecreasing && cosBounds.l() >= 0)
            return E_Monotonicity::Nondecreasing;

        if(childMonotonicity == E_Monotonicity::Nonincreasing && cosBounds.u() <= 0)
            return E_Monotonicity::Nondecreasing;

        if(childMonotonicity == E_Monotonicity::Nonincreasing && cosBounds.l() >= 0)
            return E_Monotonicity::Nonincreasing;

        if(childMonotonicity == E_Monotonicity::Nondecreasing && cosBounds.u() <= 0)
            return E_Monotonicity::Nonincreasing;

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionSin&>(rhs).child.get() == child.get());
    };
};

class ExpressionCos : public ExpressionUnary
{
public:
    ExpressionCos() = default;

    ExpressionCos(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (cos(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (cos(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (cos(child->getBounds())); }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return (false); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "cos(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Cos; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if(childBounds.u() > M_PI)
            return E_Convexity::Unknown;

        auto cosBounds = cos(childBounds);

        if(cosBounds.l() * cosBounds.u() < 0)
            return E_Convexity::Unknown;

        auto sinBounds = sin(childBounds);

        // cos is concave where it is nonnegative and convex where it is nonpositive, and increasing where sin is
        // nonpositive and decreasing where it is nonnegative on the whole interval, with the composition rules of sin
        if(cosBounds.l() >= 0)
        {
            if(childConvexity == E_Convexity::Linear)
                return E_Convexity::Concave;

            if(childConvexity == E_Convexity::Concave && sinBounds.u() <= 0)
                return E_Convexity::Concave;

            if(childConvexity == E_Convexity::Convex && sinBounds.l() >= 0)
                return E_Convexity::Concave;
        }
        else if(cosBounds.u() <= 0)
        {
            if(childConvexity == E_Convexity::Linear)
                return E_Convexity::Convex;

            if(childConvexity == E_Convexity::Convex && sinBounds.u() <= 0)
                return E_Convexity::Convex;

            if(childConvexity == E_Convexity::Concave && sinBounds.l() >= 0)
                return E_Convexity::Convex;
        }

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        auto childBounds = child->getBounds();

        auto sinBounds = sin(childBounds);

        if(childMonotonicity == E_Monotonicity::Nonincreasing && sinBounds.l() >= 0)
            return E_Monotonicity::Nondecreasing;

        if(childMonotonicity == E_Monotonicity::Nondecreasing && sinBounds.u() <= 0)
            return E_Monotonicity::Nondecreasing;

        if(childMonotonicity == E_Monotonicity::Nondecreasing && sinBounds.l() >= 0)
            return E_Monotonicity::Nonincreasing;

        if(childMonotonicity == E_Monotonicity::Nonincreasing && sinBounds.u() <= 0)
            return E_Monotonicity::Nonincreasing;

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionCos&>(rhs).child.get() == child.get());
    };
};

class ExpressionTan : public ExpressionUnary
{
public:
    ExpressionTan() = default;

    ExpressionTan(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (tan(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (intervalTan(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (intervalTan(child->getBounds())); }

    // The interval tangent throws for an interval that contains a pole, where the tangent is unbounded
    static inline Interval intervalTan(Interval childBounds)
    {
        try
        {
            return (tan(childBounds));
        }
        catch(const IntervalError&)
        {
            return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));
        }
    }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return (false); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "tan(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Tan; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if(2.0 * (childBounds.u() - childBounds.l()) > M_PI)
            return E_Convexity::Unknown;

        // The interval is inside one branch (k * pi - pi / 2, k * pi + pi / 2) of tan, without a pole at an end
        double branch = std::floor((childBounds.l() + M_PI / 2.0) / M_PI);

        if(childBounds.l() <= branch * M_PI - M_PI / 2.0 || childBounds.u() >= branch * M_PI + M_PI / 2.0)
            return E_Convexity::Unknown;

        auto tanBounds = intervalTan(childBounds);

        if(tanBounds.l() * tanBounds.u() < 0)
            return E_Convexity::Unknown;

        // tan is increasing, convex where it is nonnegative and concave where it is nonpositive
        if(tanBounds.l() >= 0 && (childConvexity == E_Convexity::Convex || childConvexity == E_Convexity::Linear))
            return E_Convexity::Convex;

        if(tanBounds.u() <= 0 && (childConvexity == E_Convexity::Concave || childConvexity == E_Convexity::Linear))
            return E_Convexity::Concave;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        return childMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionTan&>(rhs).child.get() == child.get());
    };
};

class ExpressionArcSin : public ExpressionUnary
{
public:
    ExpressionArcSin() = default;

    ExpressionArcSin(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (asin(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (asin(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (asin(child->getBounds())); }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return (false); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "arcsin(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::ArcSin; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        // arcsin is increasing, concave on [-1, 0] and convex on [0, 1]
        if((childConvexity == E_Convexity::Concave || childConvexity == E_Convexity::Linear) && childBounds.l() >= -1.0
            && childBounds.u() <= 0.0)
            return E_Convexity::Concave;

        if((childConvexity == E_Convexity::Convex || childConvexity == E_Convexity::Linear) && childBounds.l() >= 0.0
            && childBounds.u() <= 1.0)
            return E_Convexity::Convex;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        return childMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionArcSin&>(rhs).child.get() == child.get());
    };
};

class ExpressionArcCos : public ExpressionUnary
{
public:
    ExpressionArcCos() = default;

    ExpressionArcCos(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (acos(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (acos(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (acos(child->getBounds())); }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return (false); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "arccos(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::ArcCos; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        // arccos is decreasing, convex on [-1, 0] and concave on [0, 1], so it is convex of a concave function and
        // concave of a convex function
        if((childConvexity == E_Convexity::Concave || childConvexity == E_Convexity::Linear) && childBounds.l() >= -1.0
            && childBounds.u() <= 0.0)
            return E_Convexity::Convex;

        if((childConvexity == E_Convexity::Convex || childConvexity == E_Convexity::Linear) && childBounds.l() >= 0.0
            && childBounds.u() <= 1.0)
            return E_Convexity::Concave;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        auto resultMonotonicity = negateMonotonicity(childMonotonicity);
        return resultMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionArcCos&>(rhs).child.get() == child.get());
    };
};

class ExpressionArcTan : public ExpressionUnary
{
public:
    ExpressionArcTan() = default;

    ExpressionArcTan(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (atan(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (atan(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (atan(child->getBounds())); }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return (false); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "arctan(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::ArcTan; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Convex) && childBounds.u() <= 0.0)
            return E_Convexity::Convex;

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Concave) && childBounds.l() >= 0.0)
            return E_Convexity::Concave;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        return childMonotonicity;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionArcTan&>(rhs).child.get() == child.get());
    };
};

class ExpressionAbs : public ExpressionUnary
{
public:
    ExpressionAbs() = default;

    ExpressionAbs(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (fabs(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (fabs(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (fabs(child->getBounds())); }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override { return (false); };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "abs(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Abs; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if(childConvexity == E_Convexity::Linear)
            return E_Convexity::Convex;

        if(childConvexity == E_Convexity::Convex)
        {
            if(childBounds.l() >= 0)
                return E_Convexity::Convex;

            if(childBounds.u() <= 0)
                return E_Convexity::Concave;
        }
        else if(childConvexity == E_Convexity::Concave)
        {
            if(childBounds.u() <= 0)
                return E_Convexity::Convex;

            if(childBounds.l() >= 0)
                return E_Convexity::Concave;
        }

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        auto childBounds = child->getBounds();

        if(childMonotonicity == E_Monotonicity::Constant)
            return E_Monotonicity::Constant;

        if(childBounds.l() >= 0.0)
            return childMonotonicity;

        if(childBounds.u() < 0.0)
            return negateMonotonicity(childMonotonicity);

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionAbs&>(rhs).child.get() == child.get());
    };
};

// The integral of the standard normal distribution from minus infinity to x, 0.5 * (1 + erf(x / sqrt(2))), as errorf(x)

// The values of sinh, cosh and tanh, with infinite values replaced by the largest finite ones, so that intervals stay
// valid for large arguments
inline double clampToFinite(double value)
{
    if(value >= SHOT_DBL_MAX)
        return (SHOT_DBL_MAX);

    if(value <= SHOT_DBL_MIN)
        return (SHOT_DBL_MIN);

    return (value);
}

// The hyperbolic sine. It is increasing, convex for x >= 0 and concave for x <= 0.
class ExpressionSinh : public ExpressionUnary
{
private:
    static inline Interval valueBounds(Interval childBounds)
    {
        return (Interval(clampToFinite(std::sinh(childBounds.l())), clampToFinite(std::sinh(childBounds.u()))));
    }

public:
    ExpressionSinh() = default;

    ExpressionSinh(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (std::sinh(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (valueBounds(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (valueBounds(child->getBounds())); }

    inline bool tightenBounds(Interval bound) override
    {
        return (child->tightenBounds(Interval(std::asinh(bound.l()), std::asinh(bound.u()))));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "sinh(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Sinh; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Convex) && childBounds.l() >= 0.0)
            return E_Convexity::Convex;

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Concave) && childBounds.u() <= 0.0)
            return E_Convexity::Concave;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override { return (child->getMonotonicity()); };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionSinh&>(rhs).child.get() == child.get());
    };
};

// The hyperbolic cosine. It is convex, decreasing for x <= 0 and increasing for x >= 0, with the minimum one in zero.
class ExpressionCosh : public ExpressionUnary
{
private:
    static inline Interval valueBounds(Interval childBounds)
    {
        double atLower = clampToFinite(std::cosh(childBounds.l()));
        double atUpper = clampToFinite(std::cosh(childBounds.u()));

        if(childBounds.l() >= 0.0)
            return (Interval(atLower, atUpper));

        if(childBounds.u() <= 0.0)
            return (Interval(atUpper, atLower));

        return (Interval(1.0, std::max(atLower, atUpper)));
    }

public:
    ExpressionCosh() = default;

    ExpressionCosh(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (std::cosh(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (valueBounds(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (valueBounds(child->getBounds())); }

    inline bool tightenBounds(Interval bound) override
    {
        // cosh discards the sign of its argument, so the magnitude is bounded, and the sign is decided by the bounds
        // the argument already has, as for a square
        if(bound.u() < 1.0)
            return (false);

        double magnitudeUpper = std::acosh(bound.u());
        double magnitudeLower = (bound.l() > 1.0) ? std::acosh(bound.l()) : 0.0;

        auto childBounds = child->getBounds();

        if(childBounds.l() >= 0.0)
            return (child->tightenBounds(Interval(magnitudeLower, magnitudeUpper)));

        if(childBounds.u() <= 0.0)
            return (child->tightenBounds(Interval(-magnitudeUpper, -magnitudeLower)));

        return (child->tightenBounds(Interval(-magnitudeUpper, magnitudeUpper)));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "cosh(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Cosh; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if(childConvexity == E_Convexity::Linear)
            return E_Convexity::Convex;

        // A convex function that is increasing (decreasing) of a convex (concave) function is convex
        if(childConvexity == E_Convexity::Convex && childBounds.l() >= 0.0)
            return E_Convexity::Convex;

        if(childConvexity == E_Convexity::Concave && childBounds.u() <= 0.0)
            return E_Convexity::Convex;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto childMonotonicity = child->getMonotonicity();
        auto childBounds = child->getBounds();

        if(childMonotonicity == E_Monotonicity::Constant)
            return E_Monotonicity::Constant;

        if(childBounds.l() >= 0.0)
            return childMonotonicity;

        if(childBounds.u() <= 0.0)
            return negateMonotonicity(childMonotonicity);

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionCosh&>(rhs).child.get() == child.get());
    };
};

// The hyperbolic tangent. It is increasing from -1 to 1, convex for x <= 0 and concave for x >= 0.
class ExpressionTanh : public ExpressionUnary
{
private:
    static inline Interval valueBounds(Interval childBounds)
    {
        return (Interval(std::tanh(childBounds.l()), std::tanh(childBounds.u())));
    }

public:
    ExpressionTanh() = default;

    ExpressionTanh(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (std::tanh(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (valueBounds(child->calculate(intervalVector)));
    }

    inline Interval getBounds() const override { return (valueBounds(child->getBounds())); }

    inline bool tightenBounds(Interval bound) override
    {
        // tanh maps the real line onto (-1, 1), so a bound outside this range carries no information
        if(bound.u() <= -1.0 || bound.l() >= 1.0)
            return (false);

        double lower = (bound.l() > -1.0) ? std::atanh(bound.l()) : SHOT_DBL_MIN;
        double upper = (bound.u() < 1.0) ? std::atanh(bound.u()) : SHOT_DBL_MAX;

        return (child->tightenBounds(Interval(lower, upper)));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "tanh(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Tanh; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Convex) && childBounds.u() <= 0.0)
            return E_Convexity::Convex;

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Concave) && childBounds.l() >= 0.0)
            return E_Convexity::Concave;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override { return (child->getMonotonicity()); };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionTanh&>(rhs).child.get() == child.get());
    };
};

// in GAMS. It is increasing, convex for x <= 0 and concave for x >= 0.
class ExpressionErrorFunction : public ExpressionUnary
{
private:
    static inline double value(double x) { return (0.5 * std::erfc(-x / std::sqrt(2.0))); }

public:
    ExpressionErrorFunction() = default;

    ExpressionErrorFunction(NonlinearExpressionPtr childExpression) { child = childExpression; }

    inline double calculate(const VectorDouble& point) const override { return (value(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        auto childBounds = child->calculate(intervalVector);
        return (Interval(value(childBounds.l()), value(childBounds.u())));
    }

    inline Interval getBounds() const override
    {
        auto childBounds = child->getBounds();
        return (Interval(value(childBounds.l()), value(childBounds.u())));
    }

    inline bool tightenBounds(Interval bound) override
    {
        // The normal CDF maps the real line monotonically onto (0, 1). Bounds outside that range carry no
        // information; an upper bound of zero or a lower bound of one is infeasible for every finite argument.
        if(bound.u() <= 0.0 || bound.l() >= 1.0)
            return false;

        auto inverseBracket = [](double probability, bool upper)
        {
            // Every representable probability strictly between zero and one has a quantile in [-40, 40].
            // Keep the lower or upper side of the bracket to avoid excluding a feasible argument.
            double lower = -40.0;
            double upperBound = 40.0;
            for(int iteration = 0; iteration < 128; ++iteration)
            {
                double middle = lower + (upperBound - lower) / 2.0;
                if(middle == lower || middle == upperBound)
                    break;

                double cdf = value(middle);
                if(cdf < probability || (upper && cdf == probability))
                    lower = middle;
                else
                    upperBound = middle;
            }

            double result = upper ? upperBound : lower;
            double margin = 1e-12 * std::max(1.0, std::abs(result));
            return upper ? result + margin : result - margin;
        };

        double newLower = bound.l() <= 0.0 ? -SHOT_DBL_INF : inverseBracket(bound.l(), false);
        double newUpper = bound.u() >= 1.0 ? SHOT_DBL_INF : inverseBracket(bound.u(), true);
        return child->tightenBounds(Interval(newLower, newUpper));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "errorf(" << child << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::ErrorFunction; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();
        auto childBounds = child->getBounds();

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Convex) && childBounds.u() <= 0.0)
            return E_Convexity::Convex;

        if((childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Concave) && childBounds.l() >= 0.0)
            return E_Convexity::Concave;

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override { return (child->getMonotonicity()); };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        return (dynamic_cast<const ExpressionErrorFunction&>(rhs).child.get() == child.get());
    };
};

// The signed power sign(x) * |x|^c with a constant exponent c > 0, as signpower(x, c) in GAMS. It is increasing, and
// for c > 1 it is convex for x >= 0 and concave for x <= 0, while it is the opposite for c < 1.
class ExpressionSignPower : public ExpressionUnary
{
private:
    inline double value(double x) const { return (x >= 0.0 ? std::pow(x, exponent) : -std::pow(-x, exponent)); }

public:
    double exponent = 1.0;

    ExpressionSignPower() = default;

    ExpressionSignPower(NonlinearExpressionPtr childExpression, double exponent) : exponent(exponent)
    {
        child = childExpression;
    }

    inline double calculate(const VectorDouble& point) const override { return (value(child->calculate(point))); }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        auto childBounds = child->calculate(intervalVector);
        return (Interval(value(childBounds.l()), value(childBounds.u())));
    }

    inline Interval getBounds() const override
    {
        auto childBounds = child->getBounds();
        return (Interval(value(childBounds.l()), value(childBounds.u())));
    }

    inline bool tightenBounds(Interval bound) override
    {
        // The inverse is the signed power with the exponent 1/c
        auto inverse
            = [this](double x) { return (x >= 0.0 ? std::pow(x, 1.0 / exponent) : -std::pow(-x, 1.0 / exponent)); };

        return (child->tightenBounds(Interval(inverse(bound.l()), inverse(bound.u()))));
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << "signpower(" << child << ',' << exponent << ')';
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::SignPower; }

    inline E_Convexity getConvexity() const override
    {
        auto childConvexity = child->getConvexity();

        if(exponent == 1.0)
            return (childConvexity);

        auto childBounds = child->getBounds();

        bool isChildConvex = (childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Convex);
        bool isChildConcave = (childConvexity == E_Convexity::Linear || childConvexity == E_Convexity::Concave);

        if(exponent > 1.0)
        {
            if(isChildConvex && childBounds.l() >= 0.0)
                return E_Convexity::Convex;

            if(isChildConcave && childBounds.u() <= 0.0)
                return E_Convexity::Concave;
        }
        else
        {
            if(isChildConcave && childBounds.l() >= 0.0)
                return E_Convexity::Concave;

            if(isChildConvex && childBounds.u() <= 0.0)
                return E_Convexity::Convex;
        }

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicity() const override { return (child->getMonotonicity()); };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        auto& other = dynamic_cast<const ExpressionSignPower&>(rhs);

        return (other.child.get() == child.get() && other.exponent == exponent);
    };
};

// End unary operations

// Begin binary operations

class ExpressionDivide : public ExpressionBinary
{
private:
public:
    ExpressionDivide() = default;

    ExpressionDivide(NonlinearExpressionPtr childExpression1, NonlinearExpressionPtr childExpression2)
    {
        firstChild = childExpression1;
        secondChild = childExpression2;
    }

    inline double calculate(const VectorDouble& point) const override
    {
        return (firstChild->calculate(point) / secondChild->calculate(point));
    }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        return (firstChild->calculate(intervalVector) / secondChild->calculate(intervalVector));
    }

    inline Interval getBounds() const override
    {
        auto denominatorBounds = secondChild->getBounds();

        if(containsZero(denominatorBounds))
            return (Interval(SHOT_DBL_MIN, SHOT_DBL_MAX));

        return (firstChild->getBounds() / denominatorBounds);
    }

    inline bool tightenBounds([[maybe_unused]] Interval bound) override
    {
        auto bounds1 = firstChild->getBounds();
        auto bounds2 = secondChild->getBounds();

        // The sign of the quotient is known if the denominator does not contain zero and the numerator is on one side
        // of zero. The quotient is nonnegative when they have the same sign, e.g., for a numerator in [-50, 0] and a
        // denominator in [-1.8, -1e-8]. This case was regarded as a negative quotient, and its bound [0, 3e9] was
        // replaced by [0, -1e-16], which fixed x69 to 60 in (x69 - 60)/log(x69/60) (heatexch_gen2).
        bool isQuotientNonnegative = (bounds1.l() >= 0 && bounds2.l() > 0) || (bounds1.u() <= 0 && bounds2.u() < 0);
        bool isQuotientNonpositive = (bounds1.l() >= 0 && bounds2.u() < 0) || (bounds1.u() <= 0 && bounds2.l() > 0);

        if(isQuotientNonnegative && bound.l() < 0)
            bound.l() = 0.0;

        if(isQuotientNonpositive && bound.u() > 0)
            bound.u() = 0.0;

        if(bound.l() > bound.u())
            return (false);

        // Without a known sign, a bound that contains zero gives no bound for either child
        if(bound.l() <= 0 && bound.u() >= 0 && !isQuotientNonnegative && !isQuotientNonpositive)
            return (false);

        // The numerator is the denominator times the quotient, which is valid also when the bound of the quotient
        // contains zero, e.g., when the numerator can be zero
        bool firstTightened = firstChild->tightenBounds(secondChild->getBounds() * bound);

        // The denominator is the numerator divided by the quotient, which requires that the quotient is not zero
        bool secondTightened
            = (bound.l() > 0 || bound.u() < 0) && secondChild->tightenBounds(firstChild->getBounds() / bound);

        // The numerator is tightened again with the tightened bounds of the denominator. The call is made first, so
        // that it is not skipped when the numerator has already been tightened.
        if(secondTightened)
            firstTightened = firstChild->tightenBounds(secondChild->getBounds() * bound) || firstTightened;

        return (firstTightened || secondTightened);
    }

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << firstChild << '/' << secondChild;
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Divide; }

    inline E_Convexity getConvexity() const override { return (getConvexityAndRule().first); }

    inline std::string_view getConvexityRule() const override { return (getConvexityAndRule().second); }

    // The convexity and the rule beyond the composition rules that gave it, or an empty rule
    inline std::pair<E_Convexity, std::string_view> getConvexityAndRule() const
    {
        auto child1Monotonicity = firstChild->getMonotonicity();
        auto child2Monotonicity = secondChild->getMonotonicity();

        auto bounds1 = firstChild->getBounds();
        auto bounds2 = secondChild->getBounds();

        bool isDenominatorPositive = (bounds2.l() > 0);
        bool isDenominatorNegative = (bounds2.u() < 0);

        // A nonconstant denominator may reach zero, e.g., in 1/(c-x) with x <= c, since the function then tends to
        // infinity at the boundary of its domain, but its bounds may not contain zero in their interior
        bool isDenominatorNonnegative = (bounds2.l() >= 0 && bounds2.u() > 0);
        bool isDenominatorNonpositive = (bounds2.u() <= 0 && bounds2.l() < 0);

        if(!isDenominatorNonnegative && !isDenominatorNonpositive)
            return { E_Convexity::Unknown, "denominator that changes sign" };

        if(child2Monotonicity == E_Monotonicity::Constant)
        {
            auto child1Convexity = firstChild->getConvexity();

            if(child1Convexity == E_Convexity::Convex && isDenominatorPositive)
                return { E_Convexity::Convex, "" };

            if(child1Convexity == E_Convexity::Concave && isDenominatorNegative)
                return { E_Convexity::Convex, "" };

            if(child1Convexity == E_Convexity::Concave && isDenominatorPositive)
                return { E_Convexity::Concave, "" };

            if(child1Convexity == E_Convexity::Convex && isDenominatorNegative)
                return { E_Convexity::Concave, "" };
        }

        if(child1Monotonicity == E_Monotonicity::Constant)
        {
            auto child2Convexity = secondChild->getConvexity();

            // The inverse of a product of powers of nonnegative concave functions, e.g., c/(x^2*y), is log-convex
            if(child2Convexity != E_Convexity::Linear && child2Convexity != E_Convexity::Concave
                && getConcavePowerProductDegree(secondChild))
                return { (bounds1.l() >= 0 ? E_Convexity::Convex : E_Convexity::Concave),
                    "inverse of a product of powers of nonnegative concave functions" };

            if(bounds1.l() >= 0)
            {
                if(isDenominatorNonnegative && child2Convexity == E_Convexity::Concave)
                    return { E_Convexity::Convex, "" };

                if(isDenominatorNonnegative && child2Convexity == E_Convexity::Linear)
                    return { E_Convexity::Convex, "" };

                if(isDenominatorNonpositive && child2Convexity == E_Convexity::Convex)
                    return { E_Convexity::Concave, "" };

                if(isDenominatorNonpositive && child2Convexity == E_Convexity::Linear)
                    return { E_Convexity::Concave, "" };
            }
            else
            {
                if(isDenominatorNonpositive && child2Convexity == E_Convexity::Convex)
                    return { E_Convexity::Convex, "" };

                if(isDenominatorNonpositive && child2Convexity == E_Convexity::Linear)
                    return { E_Convexity::Convex, "" };

                if(isDenominatorNonnegative && child2Convexity == E_Convexity::Concave)
                    return { E_Convexity::Concave, "" };

                if(isDenominatorNonnegative && child2Convexity == E_Convexity::Linear)
                    return { E_Convexity::Concave, "" };
            }
        }

        // The quadratic over linear function f(x)^2/g(x), with f and g affine, is convex where g > 0 and concave
        // where g < 0
        if(secondChild->getConvexity() == E_Convexity::Linear)
        {
            NonlinearExpressionPtr base;

            if(firstChild->getType() == E_NonlinearExpressionTypes::Square)
            {
                base = std::dynamic_pointer_cast<ExpressionSquare>(firstChild)->child;
            }
            else if(firstChild->getType() == E_NonlinearExpressionTypes::Power)
            {
                auto power = std::dynamic_pointer_cast<ExpressionBinary>(firstChild);

                if(power->secondChild->getType() == E_NonlinearExpressionTypes::Constant
                    && std::dynamic_pointer_cast<ExpressionConstant>(power->secondChild)->constant == 2.0)
                    base = power->firstChild;
            }

            if(base && base->getConvexity() == E_Convexity::Linear)
                return { (isDenominatorNonnegative ? E_Convexity::Convex : E_Convexity::Concave),
                    "quadratic over linear" };
        }

        // Handle x/(c+dx), assuming c+dx > 0
        if((isDenominatorPositive || isDenominatorNegative)
            && firstChild->getType() == E_NonlinearExpressionTypes::Variable
            && secondChild->getType() == E_NonlinearExpressionTypes::Sum && secondChild->getNumberOfChildren() == 2)
        {
            auto sum = std::dynamic_pointer_cast<ExpressionGeneral>(secondChild);
            double constant = 0.0;
            double coefficient = 0.0;
            bool isValid = false;

            ExpressionVariablePtr nominatorVariable = std::dynamic_pointer_cast<ExpressionVariable>(firstChild);
            ExpressionVariablePtr denominatorVariable;

            // x/(x+c); the variable in the denominator must be the one in the nominator, since, e.g., x/(y+c) is
            // neither convex nor concave
            if(sum->children[0]->getType() == E_NonlinearExpressionTypes::Variable
                && sum->children[1]->getType() == E_NonlinearExpressionTypes::Constant)
            {
                denominatorVariable = std::dynamic_pointer_cast<ExpressionVariable>(sum->children[0]);

                if(denominatorVariable->variable == nominatorVariable->variable)
                {
                    constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[1])->constant;
                    coefficient = 1.0;
                    isValid = true;
                }
            }
            // x/(c+x)
            else if(sum->children[1]->getType() == E_NonlinearExpressionTypes::Variable
                && sum->children[0]->getType() == E_NonlinearExpressionTypes::Constant)
            {
                denominatorVariable = std::dynamic_pointer_cast<ExpressionVariable>(sum->children[1]);

                if(denominatorVariable->variable == nominatorVariable->variable)
                {
                    constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[0])->constant;
                    coefficient = 1.0;
                    isValid = true;
                }
            }
            // x/(d*x+c) or x/(x*d+c)
            else if(sum->children[0]->getType() == E_NonlinearExpressionTypes::Product
                && sum->children[1]->getType() == E_NonlinearExpressionTypes::Constant
                && sum->children[0]->getNumberOfChildren() == 2)
            {
                auto prod = std::dynamic_pointer_cast<ExpressionGeneral>(sum->children[0]);

                // x/(x*d+c)
                if(prod->children[0]->getType() == E_NonlinearExpressionTypes::Variable
                    && prod->children[1]->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    denominatorVariable = std::dynamic_pointer_cast<ExpressionVariable>(prod->children[0]);

                    if(denominatorVariable->variable == nominatorVariable->variable)
                    {
                        coefficient = std::dynamic_pointer_cast<ExpressionConstant>(prod->children[1])->constant;
                        constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[1])->constant;
                        isValid = true;
                    }
                }
                // x/(d*x+c)
                else if(prod->children[1]->getType() == E_NonlinearExpressionTypes::Variable
                    && prod->children[0]->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    denominatorVariable = std::dynamic_pointer_cast<ExpressionVariable>(prod->children[1]);

                    if(denominatorVariable->variable == nominatorVariable->variable)
                    {
                        coefficient = std::dynamic_pointer_cast<ExpressionConstant>(prod->children[0])->constant;
                        constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[1])->constant;
                        isValid = true;
                    }
                }
            }
            // x/(c+d*x) or x/(c+x*d)
            else if(sum->children[1]->getType() == E_NonlinearExpressionTypes::Product
                && sum->children[0]->getType() == E_NonlinearExpressionTypes::Constant
                && sum->children[1]->getNumberOfChildren() == 2)
            {
                auto prod = std::dynamic_pointer_cast<ExpressionGeneral>(sum->children[1]);

                // x/(c+x*d)
                if(prod->children[0]->getType() == E_NonlinearExpressionTypes::Variable
                    && prod->children[1]->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    denominatorVariable = std::dynamic_pointer_cast<ExpressionVariable>(prod->children[0]);

                    if(denominatorVariable->variable == nominatorVariable->variable)
                    {
                        coefficient = std::dynamic_pointer_cast<ExpressionConstant>(prod->children[1])->constant;
                        constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[0])->constant;
                        isValid = true;
                    }
                }
                // x/(c+d*x)
                else if(prod->children[1]->getType() == E_NonlinearExpressionTypes::Variable
                    && prod->children[0]->getType() == E_NonlinearExpressionTypes::Constant)
                {
                    denominatorVariable = std::dynamic_pointer_cast<ExpressionVariable>(prod->children[1]);

                    if(denominatorVariable->variable == nominatorVariable->variable)
                    {
                        coefficient = std::dynamic_pointer_cast<ExpressionConstant>(prod->children[0])->constant;
                        constant = std::dynamic_pointer_cast<ExpressionConstant>(sum->children[0])->constant;
                        isValid = true;
                    }
                }
            }

            // The second derivative of x/(dx+c) is -2cd/(dx+c)^3, and the sign of the denominator is known, since
            // its bounds do not contain zero
            if(isValid)
            {
                double denominatorSign = isDenominatorPositive ? 1.0 : -1.0;
                double sign = constant * coefficient * denominatorSign;

                if(sign < 0)
                    return { E_Convexity::Convex, "linear fractional x/(c+dx)" };

                if(sign > 0)
                    return { E_Convexity::Concave, "linear fractional x/(c+dx)" };
            }
        }

        return { E_Convexity::Unknown, "" };
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto child1Monotonicity = firstChild->getMonotonicity();
        auto child2Monotonicity = secondChild->getMonotonicity();

        auto bounds1 = firstChild->getBounds();
        auto bounds2 = secondChild->getBounds();

        // Division by the constant zero
        if(child2Monotonicity == E_Monotonicity::Constant && (bounds2.l() == 0.0 || bounds2.u() == 0.0))
            return E_Monotonicity::Unknown;

        if(child1Monotonicity == E_Monotonicity::Constant && child2Monotonicity == E_Monotonicity::Constant)
            return E_Monotonicity::Constant;

        if(child2Monotonicity == E_Monotonicity::Constant)
        {
            if(child1Monotonicity == E_Monotonicity::Nondecreasing && bounds2.l() >= 0)
                return E_Monotonicity::Nondecreasing;

            if(child1Monotonicity == E_Monotonicity::Nonincreasing && bounds2.u() <= 0)
                return E_Monotonicity::Nondecreasing;

            if(child1Monotonicity == E_Monotonicity::Nondecreasing && bounds2.u() <= 0)
                return E_Monotonicity::Nonincreasing;

            if(child1Monotonicity == E_Monotonicity::Nonincreasing && bounds2.l() >= 0)
                return E_Monotonicity::Nonincreasing;
        }

        bool nonDecreasingCond1 = (child1Monotonicity == E_Monotonicity::Nondecreasing && bounds2.l() >= 0)
            || (child1Monotonicity == E_Monotonicity::Nonincreasing && bounds2.u() <= 0);

        bool nonDecreasingCond2 = (child2Monotonicity == E_Monotonicity::Nonincreasing && bounds1.l() >= 0)
            || (child2Monotonicity == E_Monotonicity::Nondecreasing && bounds1.u() <= 0);

        bool nonIncreasingCond1 = (child1Monotonicity == E_Monotonicity::Nonincreasing && bounds2.l() >= 0)
            || (child1Monotonicity == E_Monotonicity::Nondecreasing && bounds2.u() <= 0);

        bool nonIncreasingCond2 = (child2Monotonicity == E_Monotonicity::Nondecreasing && bounds1.l() >= 0)
            || (child2Monotonicity == E_Monotonicity::Nonincreasing && bounds1.u() <= 0);

        if(nonDecreasingCond1 && nonDecreasingCond2)
            return E_Monotonicity::Nondecreasing;

        if(nonIncreasingCond1 && nonIncreasingCond2)
            return E_Monotonicity::Nonincreasing;

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        auto expression = dynamic_cast<const ExpressionDivide&>(rhs);

        return (expression.firstChild.get() == firstChild.get() && expression.secondChild.get() == secondChild.get());
    };
};

class ExpressionPower : public ExpressionBinary
{
private:
public:
    ExpressionPower() = default;

    ExpressionPower(NonlinearExpressionPtr childExpression1, NonlinearExpressionPtr childExpression2)
    {
        firstChild = childExpression1;
        secondChild = childExpression2;
    }

    inline double calculate(const VectorDouble& point) const override
    {
        auto firstChildValue = firstChild->calculate(point);
        auto secondChildValue = secondChild->calculate(point);

        // The exponent is checked first: 0^0 is one, as in pow() and the CppAD function, and a zero base only gives
        // zero for a positive exponent. A zero base gave zero also for, e.g., 0^-2. The tolerances do not depend on the
        // base: one relative to the base gave one, or the base itself, for a large base, e.g., 1 for x^0.5 at x = 1e12,
        // and zero or one for an infinite one.
        if(secondChildValue == 0.0)
        {
            return 1.0;
        }

        if(firstChildValue == 0.0 && secondChildValue > 0.0)
        {
            return 0.0;
        }

        if(std::abs(firstChildValue - 1.0) <= 1e-10)
        {
            return 1.0;
        }

        if(secondChildValue == 1.0)
        {
            return firstChildValue;
        }

        return (pow(firstChildValue, secondChildValue));
    }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        auto baseBounds = firstChild->calculate(intervalVector);
        auto powerBounds = secondChild->calculate(intervalVector);

        Interval bounds(0.0);

        // A constant power is handled as for a signomial term. Moving a base that reaches zero to a small positive
        // value gave, e.g., [0.008, 1e15] for x^-3 with x in [-10, 5], although x^-3 then takes every value outside
        // (-0.001, 0.008).
        if(secondChild->getType() == E_NonlinearExpressionTypes::Constant)
            return (calculateIntervalPower(baseBounds, powerBounds.l()));

        // The interval power function takes the logarithm of the base, so its bound must be positive also for a
        // positive power, e.g., in x^2^(1+y^2). The power of a base at zero is then zero.
        bool isBaseAtZero = (baseBounds.l() <= 0);

        if(isBaseAtZero)
        {
            baseBounds.l() = SHOT_DBL_EPS;

            if(baseBounds.u() < SHOT_DBL_EPS)
                baseBounds.u() = SHOT_DBL_EPS;
        }

        bounds = pow(baseBounds, powerBounds);

        if(isBaseAtZero && powerBounds.l() > 0)
            bounds.l() = 0.0;

        return (bounds);
    }

    inline Interval getBounds() const override
    {
        auto baseBounds = firstChild->getBounds();
        auto powerBounds = secondChild->getBounds();

        Interval bounds(0.0);

        // A constant power is handled as for a signomial term. Moving a base that reaches zero to a small positive
        // value gave, e.g., [0.008, 1e15] for x^-3 with x in [-10, 5], although x^-3 then takes every value outside
        // (-0.001, 0.008).
        if(secondChild->getType() == E_NonlinearExpressionTypes::Constant)
            return (calculateIntervalPower(baseBounds, powerBounds.l()));

        // The interval power function takes the logarithm of the base, so its bound must be positive also for a
        // positive power, e.g., in x^2^(1+y^2). The power of a base at zero is then zero.
        bool isBaseAtZero = (baseBounds.l() <= 0);

        if(isBaseAtZero)
        {
            baseBounds.l() = SHOT_DBL_SIG_MIN;

            if(baseBounds.u() < SHOT_DBL_SIG_MIN)
                baseBounds.u() = SHOT_DBL_SIG_MIN;
        }

        bounds = pow(baseBounds, powerBounds);

        if(isBaseAtZero && powerBounds.l() > 0)
            bounds.l() = 0.0;

        return (bounds);
    }

    inline bool tightenBounds(Interval bound) override
    {
        if(secondChild->getMonotonicity() != E_Monotonicity::Constant)
        {
            if(firstChild->getMonotonicity() != E_Monotonicity::Constant)
                return (false);

            // A positive constant to a variable power, c^y = exp(log(c)*y), as for the exponential function: a
            // nonpositive lower bound carries no information, and a missing upper bound stays missing
            double base = firstChild->getBounds().l();

            if(!(base > 0.0) || base == 1.0 || bound.u() <= 0.0)
                return (false);

            double logBase = std::log(base);
            double logLower = (bound.l() <= 0.0) ? -SHOT_DBL_INF : std::log(bound.l());
            double logUpper = (bound.u() >= SHOT_DBL_MAX) ? SHOT_DBL_INF : std::log(bound.u());

            // A base below one gives a decreasing power, and dividing by its negative logarithm also turns a missing
            // bound into one in the other direction
            double lower = logLower / logBase;
            double upper = logUpper / logBase;

            if(logBase < 0.0)
                std::swap(lower, upper);

            return (secondChild->tightenBounds(Interval(lower, upper)));
        }

        double power = secondChild->getBounds().l();

        double intpart;
        bool isInteger = (std::modf(power, &intpart) == 0.0);
        int integerValue = (int)round(intpart);
        bool isEven = (integerValue % 2 == 0);

        // An odd positive integer power (e.g. a cube) preserves the sign of a negative base, so -- unlike an
        // even power, e.g. a square -- its target bound must not be forced non-negative, and the base must be
        // recovered via a signed n-th root rather than pow()/sqrt()
        bool isOddPositiveIntegerPower = isInteger && !isEven && power > 0;

        if(isInteger && isEven && power > 0)
        {
            if(bound.u() < 0)
                return (false);

            // An even power discards the sign of the base, as a square does, so the roots only give the base if its
            // domain is on one side of zero. Otherwise only the upper bound can be used. The roots are calculated
            // directly, since the interval power function takes the logarithm of the bound, which may start at zero.
            Interval roots(std::pow(std::max(0.0, bound.l()), 1.0 / power), std::pow(bound.u(), 1.0 / power));
            auto baseBound = firstChild->getBounds();

            if(baseBound.l() >= 0)
                return (firstChild->tightenBounds(roots));

            if(baseBound.u() <= 0)
                return (firstChild->tightenBounds(-roots));

            return (firstChild->tightenBounds(Interval(-roots.u(), roots.u())));
        }

        if(power == 0.0)
            return (false);

        if(power == 1.0)
            return (firstChild->tightenBounds(bound));

        if(isOddPositiveIntegerPower)
        {
            auto nthRoot
                = [power](double x) { return (x < 0.0 ? -std::pow(-x, 1.0 / power) : std::pow(x, 1.0 / power)); };

            double lower = nthRoot(bound.l());
            double upper = nthRoot(bound.u());

            return (firstChild->tightenBounds(Interval(std::min(lower, upper), std::max(lower, upper))));
        }

        // The values y >= 0 with y^power in the bound, or nothing if there is none. The roots are calculated directly,
        // since the interval power function takes the logarithm of the bound, which may start at zero, and the bound
        // must not be moved away from zero first: that cut off y = 0 for a positive power, e.g., y >= 4.6e-4 for
        // y^1.5, and large values of y for a negative power, e.g., y <= 46.4 for y^-3.
        auto rootsOfNonnegativeBase = [power](Interval powerBound) -> std::optional<Interval>
        {
            double lower = std::max(0.0, powerBound.l());
            double upper = powerBound.u();

            if(upper < 0.0 || (power < 0 && upper <= 0.0))
                return (std::nullopt);

            if(power > 0)
                return (Interval(std::pow(lower, 1.0 / power),
                    (upper >= SHOT_DBL_MAX) ? SHOT_DBL_MAX : std::pow(upper, 1.0 / power)));

            // A negative power is decreasing, and a power close to zero is given by a large base
            return (Interval((upper >= SHOT_DBL_MAX) ? 0.0 : std::pow(upper, 1.0 / power),
                (lower <= 0.0) ? SHOT_DBL_MAX : std::pow(lower, 1.0 / power)));
        };

        auto baseBound = firstChild->getBounds();

        if(!isInteger)
        {
            // A noninteger power is only defined for a nonnegative base
            if(auto roots = rootsOfNonnegativeBase(bound))
                return (firstChild->tightenBounds(*roots));

            return (false);
        }

        // A negative integer power: an even one discards the sign of the base and an odd one preserves it
        if(isEven)
        {
            auto roots = rootsOfNonnegativeBase(bound);

            if(!roots)
                return (false);

            if(baseBound.l() >= 0)
                return (firstChild->tightenBounds(*roots));

            if(baseBound.u() <= 0)
                return (firstChild->tightenBounds(-*roots));

            return (firstChild->tightenBounds(Interval(-roots->u(), roots->u())));
        }

        if(baseBound.l() >= 0)
        {
            if(auto roots = rootsOfNonnegativeBase(bound))
                return (firstChild->tightenBounds(*roots));

            return (false);
        }

        if(baseBound.u() <= 0)
        {
            // (-y)^power = -(y^power) for an odd power
            if(auto roots = rootsOfNonnegativeBase(-bound))
                return (firstChild->tightenBounds(-*roots));

            return (false);
        }

        // A base with both signs gives a power with the sign of the base
        if(bound.l() > 0)
        {
            if(auto roots = rootsOfNonnegativeBase(bound))
                return (firstChild->tightenBounds(*roots));
        }
        else if(bound.u() < 0)
        {
            if(auto roots = rootsOfNonnegativeBase(-bound))
                return (firstChild->tightenBounds(-*roots));
        }

        return (false);
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        stream << firstChild << "^" << secondChild;
        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Power; }

    inline E_Convexity getConvexity() const override { return (getConvexityAndRule().first); }

    inline std::string_view getConvexityRule() const override { return (getConvexityAndRule().second); }

    // The convexity and the rule beyond the composition rules that gave it, or an empty rule
    inline std::pair<E_Convexity, std::string_view> getConvexityAndRule() const
    {
        auto baseMonotonicity = firstChild->getMonotonicity();
        auto exponentMonotonicity = secondChild->getMonotonicity();

        if(exponentMonotonicity == E_Monotonicity::Constant)
        {
            auto baseBounds = firstChild->getBounds();
            auto baseConvexity = firstChild->getConvexity();

            double exponentValue = secondChild->getBounds().l();

            auto convexity = getConvexityConstantExponent(exponentValue, baseConvexity, baseBounds);

            // A power of a product of powers of nonnegative concave functions, e.g., (x*y)^p, is concave if the
            // degree of the result is at most one, and log-convex for a negative exponent
            if(convexity != E_Convexity::Convex && convexity != E_Convexity::Concave && convexity != E_Convexity::Linear
                && exponentValue != 0.0)
            {
                if(auto degree = getConcavePowerProductDegree(firstChild))
                {
                    if(exponentValue < 0)
                        return { E_Convexity::Convex,
                            "negative power of a product of powers of nonnegative concave functions" };

                    if(exponentValue * *degree <= 1.0 + 1e-12)
                        return { E_Convexity::Concave,
                            "power of a product of powers of nonnegative concave functions" };
                }

                // A power of the inverse of such a product, (c/h)^p = c^p * h^-p for c > 0
                NonlinearExpressionPtr denominator;

                if(firstChild->getType() == E_NonlinearExpressionTypes::Invert)
                {
                    denominator = std::dynamic_pointer_cast<ExpressionUnary>(firstChild)->child;
                }
                else if(firstChild->getType() == E_NonlinearExpressionTypes::Divide)
                {
                    auto quotient = std::dynamic_pointer_cast<ExpressionBinary>(firstChild);

                    if(quotient->firstChild->getType() == E_NonlinearExpressionTypes::Constant
                        && std::dynamic_pointer_cast<ExpressionConstant>(quotient->firstChild)->constant > 0)
                        denominator = quotient->secondChild;
                }

                if(denominator)
                {
                    if(auto degree = getConcavePowerProductDegree(denominator))
                    {
                        if(exponentValue > 0)
                            return { E_Convexity::Convex,
                                "power of the inverse of a product of powers of nonnegative concave functions" };

                        if(-exponentValue * *degree <= 1.0 + 1e-12)
                            return { E_Convexity::Concave,
                                "power of the inverse of a product of powers of nonnegative concave functions" };
                    }
                }

                // A negative power of a sum of terms c_i / h_i, e.g., the constant elasticity of substitution function
                // (a*x^-r + b*y^-r)^(-1/r) for r > 0
                if(exponentValue < 0)
                {
                    NonlinearExpressions terms;

                    if(firstChild->getType() == E_NonlinearExpressionTypes::Sum)
                        terms = std::dynamic_pointer_cast<ExpressionGeneral>(firstChild)->children;
                    else
                        terms.add(firstChild);

                    bool isConcave = terms.size() > 0;

                    for(auto& T : terms)
                    {
                        auto degree = getInversePowerProductDegree(T);

                        if(!degree || -exponentValue * *degree > 1.0 + 1e-12)
                        {
                            isConcave = false;
                            break;
                        }
                    }

                    if(isConcave)
                        return { E_Convexity::Concave, "constant elasticity of substitution" };
                }
            }

            return { convexity, "" };
        }
        else if(baseMonotonicity == E_Monotonicity::Constant)
        {
            auto exponentBounds = secondChild->getBounds();
            auto exponentConvexity = secondChild->getConvexity();

            double baseValue = firstChild->getBounds().l();

            return { getConvexityConstantBase(baseValue, exponentConvexity), "" };
        }

        return { E_Convexity::Unknown, "" };
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        auto baseMonotonicity = firstChild->getMonotonicity();
        auto exponentMonotonicity = secondChild->getMonotonicity();

        if(exponentMonotonicity == E_Monotonicity::Constant)
        {
            double exponentValue = secondChild->getBounds().l();
            auto baseBounds = firstChild->getBounds();

            return getMonotonicityConstantExponent(exponentValue, baseMonotonicity, baseBounds);
        }

        if(baseMonotonicity == E_Monotonicity::Constant)
        {
            double baseValue = firstChild->getBounds().l();
            auto exponentBounds = secondChild->getBounds();

            return getMonotonicityConstantBase(baseValue, exponentMonotonicity, exponentBounds);
        }

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return (false);

        auto expression = dynamic_cast<const ExpressionPower&>(rhs);

        return (expression.firstChild.get() == firstChild.get() && expression.secondChild.get() == secondChild.get());
    };

private:
    inline E_Convexity getConvexityConstantBase(double baseValue, E_Convexity exponentConvexity) const
    {
        if(baseValue > 0.0 && baseValue < 1.0)
        {
            if(exponentConvexity == E_Convexity::Concave || exponentConvexity == E_Convexity::Linear)
                return E_Convexity::Convex;
        }
        else if(baseValue >= 1.0)
            if(exponentConvexity == E_Convexity::Convex || exponentConvexity == E_Convexity::Linear)
                return E_Convexity::Convex;

        return E_Convexity::Unknown;
    };

    inline E_Convexity getConvexityConstantExponent(
        double exponentValue, E_Convexity baseConvexity, Interval baseBounds) const
    {
        if(std::abs(exponentValue - 0.0) <= 1e-10 * std::abs(exponentValue))
            return E_Convexity::Linear;

        if(std::abs(exponentValue - 1.0) <= 1e-10 * std::abs(exponentValue))
            return baseConvexity;

        double intpart;
        bool isInteger = (std::modf(exponentValue, &intpart) == 0.0);
        int integerValue = (int)round(intpart);
        bool isEven = (integerValue % 2 == 0);

        if(isInteger && isEven)
        {
            if(exponentValue > 0)
            {
                if(baseConvexity == E_Convexity::Linear)
                    return E_Convexity::Convex;

                if(baseConvexity == E_Convexity::Convex && baseBounds.l() >= 0)
                    return E_Convexity::Convex;

                if(baseConvexity == E_Convexity::Concave && baseBounds.u() <= 0)
                    return E_Convexity::Convex;
            }
            else
            {
                // f^-n = (1/f)^n, where 1/f is convex and positive for a positive concave f and 1/|f| for a negative
                // convex f. A negative power of a convex function, e.g., (1 + x^2)^-2, is neither convex nor concave.
                if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Concave)
                    && baseBounds.l() > 0)
                    return E_Convexity::Convex;

                if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Convex) && baseBounds.u() < 0)
                    return E_Convexity::Convex;
            }
        }
        else if(isInteger) // Odd exponent
        {
            if(exponentValue > 0)
            {
                if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Convex)
                    && baseBounds.l() >= 0)
                    return E_Convexity::Convex;

                if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Concave)
                    && baseBounds.u() <= 0)
                    return E_Convexity::Concave;
            }
            else
            {
                // 1/f^n is convex for a positive concave f, but not for a convex f, e.g., (1 + x^2)^-1
                if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Concave)
                    && baseBounds.l() > 0)
                    return E_Convexity::Convex;

                if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Convex) && baseBounds.u() < 0)
                    return E_Convexity::Concave;
            }
        }
        else // Real exponent
        {
            if(!(baseBounds.l() >= 0))
                return E_Convexity::Unknown;

            if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Convex) && exponentValue > 1.0)
                return E_Convexity::Convex;

            if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Concave) && exponentValue < 0.0)
                return E_Convexity::Convex;

            if((baseConvexity == E_Convexity::Linear || baseConvexity == E_Convexity::Concave) && exponentValue > 0.0
                && exponentValue < 1.0)
                return E_Convexity::Concave;
        }

        return E_Convexity::Unknown;
    };

    inline E_Monotonicity getMonotonicityConstantExponent(
        double exponentValue, E_Monotonicity baseMonotonicity, Interval baseBounds) const
    {
        if(std::abs(exponentValue - 0.0) <= 1e-10 * std::abs(exponentValue))
            return E_Monotonicity::Constant;

        if(std::abs(exponentValue - 1.0) <= 1e-10 * std::abs(exponentValue))
            return baseMonotonicity;

        double intpart;
        bool isInteger = (std::modf(exponentValue, &intpart) == 0.0);
        int integerValue = (int)round(intpart);
        bool isEven = (integerValue % 2 == 0);

        if(isInteger && isEven)
        {
            if(exponentValue > 0)
            {
                if(baseMonotonicity == E_Monotonicity::Nondecreasing && baseBounds.l() >= 0)
                    return E_Monotonicity::Nondecreasing;

                if(baseMonotonicity == E_Monotonicity::Nonincreasing && baseBounds.u() <= 0)
                    return E_Monotonicity::Nondecreasing;

                if(baseMonotonicity == E_Monotonicity::Nondecreasing && baseBounds.u() <= 0)
                    return E_Monotonicity::Nonincreasing;

                if(baseMonotonicity == E_Monotonicity::Nonincreasing && baseBounds.l() >= 0)
                    return E_Monotonicity::Nonincreasing;
            }
            else
            {
                if(baseMonotonicity == E_Monotonicity::Nonincreasing && baseBounds.l() >= 0)
                    return E_Monotonicity::Nondecreasing;

                if(baseMonotonicity == E_Monotonicity::Nonincreasing && baseBounds.u() <= 0)
                    return E_Monotonicity::Nondecreasing;

                if(baseMonotonicity == E_Monotonicity::Nonincreasing && baseBounds.u() <= 0)
                    return E_Monotonicity::Nonincreasing;

                if(baseMonotonicity == E_Monotonicity::Nondecreasing && baseBounds.l() >= 0)
                    return E_Monotonicity::Nonincreasing;
            }
        }
        else if(isInteger)
        {
            if(exponentValue > 0 && baseMonotonicity == E_Monotonicity::Nondecreasing)
                return E_Monotonicity::Nondecreasing;

            if(exponentValue < 0 && baseMonotonicity == E_Monotonicity::Nonincreasing)
                return E_Monotonicity::Nondecreasing;

            if(exponentValue > 0 && baseMonotonicity == E_Monotonicity::Nonincreasing)
                return E_Monotonicity::Nonincreasing;

            if(exponentValue < 0 && baseMonotonicity == E_Monotonicity::Nondecreasing)
                return E_Monotonicity::Nonincreasing;
        }
        else // Real exponent
        {
            if(!(baseBounds.l() >= 0))
                return E_Monotonicity::Unknown;

            if(exponentValue > 0.0)
                return baseMonotonicity;

            if(exponentValue < 0.0)
            {
                if(baseMonotonicity == E_Monotonicity::Nondecreasing)
                    return E_Monotonicity::Nonincreasing;

                if(baseMonotonicity == E_Monotonicity::Nonincreasing)
                    return E_Monotonicity::Nondecreasing;
            }
        }

        return E_Monotonicity::Unknown;
    };

    inline E_Monotonicity getMonotonicityConstantBase(
        double baseValue, E_Monotonicity exponentMonotonicity, Interval exponentBounds) const
    {
        if(baseValue < 0.0)
            return E_Monotonicity::Unknown;

        if(std::abs(baseValue - 0.0) <= 1e-10 * std::abs(baseValue))
            return E_Monotonicity::Constant;

        if(baseValue > 0.0 && baseValue < 1.0)
        {
            if(exponentMonotonicity == E_Monotonicity::Nondecreasing && exponentBounds.u() <= 0.0)
                return E_Monotonicity::Nondecreasing;

            if(exponentMonotonicity == E_Monotonicity::Nonincreasing && exponentBounds.l() >= 0.0)
                return E_Monotonicity::Nondecreasing;
        }
        else if(baseValue >= 1.0)
            if(exponentMonotonicity == E_Monotonicity::Nondecreasing && exponentBounds.l() >= 0.0)
                return E_Monotonicity::Nondecreasing;

        if(exponentMonotonicity == E_Monotonicity::Nonincreasing && exponentBounds.u() <= 0.0)
            return E_Monotonicity::Nondecreasing;

        return E_Monotonicity::Unknown;
    };
};

// End binary operations

// Begin general operations

class ExpressionSum : public ExpressionGeneral
{
public:
    ExpressionSum() = default;

    ExpressionSum(NonlinearExpressions childExpressions) { children = childExpressions; }

    ExpressionSum(NonlinearExpressionPtr firstChild, NonlinearExpressionPtr secondChild)
    {
        NonlinearExpressions terms;
        terms.push_back(firstChild);
        terms.push_back(secondChild);
        children = terms;
    }

    ExpressionSum(
        NonlinearExpressionPtr firstChild, NonlinearExpressionPtr secondChild, NonlinearExpressionPtr thirdChild)
    {
        NonlinearExpressions terms;
        terms.push_back(firstChild);
        terms.push_back(secondChild);
        terms.push_back(thirdChild);
        children = terms;
    }

    inline double calculate(const VectorDouble& point) const override
    {
        double value = 0.0;

        for(auto& C : children)
        {
            value += C->calculate(point);
        }

        return (value);
    }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        Interval tmpInterval(0.);

        for(auto& C : children)
        {
            tmpInterval += C->calculate(intervalVector);
        }

        return (tmpInterval);
    }

    inline Interval getBounds() const override
    {
        Interval tmpInterval(0.);

        for(auto& C : children)
        {
            tmpInterval += C->getBounds();
        }

        return (tmpInterval);
    }

    inline bool tightenBounds(Interval bound) override
    {
        // The bounds of the other children are the sum of the bounds of the children before and after the current
        // one. Summing them for each child took O(n^2) bound calculations, e.g., more than 10^8 subtree walks for a
        // sum of 20000 terms. Since a tightened child may change the bounds of the others, they are recalculated after
        // each tightening.
        size_t numberOfChildren = children.size();
        std::vector<Interval> childBounds(numberOfChildren, Interval(0.0));
        std::vector<Interval> suffixSums(numberOfChildren + 1, Interval(0.0));

        auto updateBounds = [&]()
        {
            for(size_t k = 0; k < numberOfChildren; k++)
                childBounds[k] = children[k]->getBounds();

            for(size_t k = numberOfChildren; k-- > 0;)
                suffixSums[k] = suffixSums[k + 1] + childBounds[k];
        };

        updateBounds();

        bool tightened = false;
        Interval prefixSum = Interval(0.0);

        for(size_t k = 0; k < numberOfChildren; k++)
        {
            Interval candidate = bound - (prefixSum + suffixSums[k + 1]);

            if(children[k]->tightenBounds(candidate))
            {
                tightened = true;
                updateBounds();

                prefixSum = Interval(0.0);

                for(size_t j = 0; j < k; j++)
                    prefixSum += childBounds[j];
            }

            prefixSum += childBounds[k];
        }

        return (tightened);
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        if(children.size() == 1)
        {
            stream << children.at(0);
            return stream;
        }

        stream << '(' << children.at(0);

        for(size_t i = 1; i < children.size(); i++)
        {
            stream << '+' << children.at(i);
        }

        stream << ')';

        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Sum; }

    inline E_Convexity getConvexity() const override
    {
        E_Convexity resultConvexity = E_Convexity::Linear;

        for(auto& C : children)
        {
            auto childConvexity = C->getConvexity();

            resultConvexity = Utilities::combineConvexity(resultConvexity, childConvexity);
        }

        return resultConvexity;
    };

    inline bool checkAllForConvexityType(E_Convexity convexityType)
    {
        try
        {
            for(auto& C : children)
            {
                if(C->getConvexity() != convexityType)
                    return (false);
            }
        }
        catch(const IntervalError&)
        {
            return (false);
        }

        return (true);
    }

    inline E_Monotonicity getMonotonicity() const override
    {
        bool areAllConstant = true;
        bool areAllZeroOrNondecreasing = true;
        bool areAllZeroOrNonincreasing = true;

        for(auto& C : children)
        {
            auto childMonotonicity = C->getMonotonicity();
            areAllConstant = areAllConstant && (childMonotonicity == E_Monotonicity::Constant);
            areAllZeroOrNondecreasing
                = areAllZeroOrNondecreasing && (childMonotonicity == E_Monotonicity::Nondecreasing);
            areAllZeroOrNonincreasing
                = areAllZeroOrNonincreasing && (childMonotonicity == E_Monotonicity::Nonincreasing);
        }

        if(areAllConstant)
            return E_Monotonicity::Constant;

        if(areAllZeroOrNondecreasing)
            return E_Monotonicity::Nondecreasing;

        if(areAllZeroOrNonincreasing)
            return E_Monotonicity::Nonincreasing;

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return false;

        if(rhs.getNumberOfChildren() != getNumberOfChildren())
            return false;

        auto expression = dynamic_cast<const ExpressionSum&>(rhs);

        for(int i = 0; i < getNumberOfChildren(); i++)
        {
            if(children[i].get() != expression.children[i].get())
                return false;
        }

        return true;
    };

    // Returns (coefficient, variable, constant) if the sum is exactly one linear term plus an optional constant,
    // otherwise nothing
    std::optional<std::tuple<double, VariablePtr, double>> getAsLinearTermPlusConstant();
};

class ExpressionProduct : public ExpressionGeneral, public std::enable_shared_from_this<ExpressionProduct>
{
public:
    ExpressionProduct() = default;

    ExpressionProduct(NonlinearExpressions childExpressions) { children = childExpressions; }

    ExpressionProduct(NonlinearExpressionPtr firstChild, NonlinearExpressionPtr secondChild)
    {
        NonlinearExpressions terms;
        terms.push_back(firstChild);
        terms.push_back(secondChild);
        children = terms;
    }

    ExpressionProduct(
        NonlinearExpressionPtr firstChild, NonlinearExpressionPtr secondChild, NonlinearExpressionPtr thirdChild)
    {
        NonlinearExpressions terms;
        terms.push_back(firstChild);
        terms.push_back(secondChild);
        terms.push_back(thirdChild);
        children = terms;
    }

    inline double calculate(const VectorDouble& point) const override
    {
        double value = 1.0;

        for(auto& C : children)
        {
            double tmpValue = C->calculate(point);

            if(tmpValue == 0.0)
                return 0.0;

            value = value * tmpValue;
        }

        return (value);
    }

    inline Interval calculate(const IntervalVector& intervalVector) const override
    {
        Interval tmpInterval(1., 1.);

        for(auto& C : children)
        {
            tmpInterval = tmpInterval * C->calculate(intervalVector);
        }

        return (tmpInterval);
    }

    inline Interval getBounds() const override
    {
        Interval tmpInterval(1.);

        for(auto& C : children)
        {
            auto interval = C->getBounds();
            tmpInterval = tmpInterval * interval;
        }

        return (tmpInterval);
    }

    inline bool tightenBounds(Interval bound) override
    {
        int numberOfChildren = getNumberOfChildren();

        if(numberOfChildren == 0)
            return (false);

        if(numberOfChildren == 1)
            return (children.at(0)->tightenBounds(bound));

        bool tightened = false;

        for(auto& C1 : children)
        {
            Interval othersBound(1.0);

            for(auto& C2 : children)
            {
                if(C1 == C2)
                    continue;

                othersBound *= C2->getBounds();
            }

            // To avoid division by zero
            if(othersBound.l() <= 0 && othersBound.u() >= 0)
                continue;

            auto childBound = bound / othersBound;

            tightened = C1->tightenBounds(childBound) || tightened;
        }

        return (tightened);
    };

    FactorableFunction getFactorableFunction() override;

    inline std::ostream& print(std::ostream& stream) const override
    {
        if(children.size() == 1)
        {
            stream << children.at(0);
            return stream;
        }

        stream << '(' << children.at(0);

        for(size_t i = 1; i < children.size(); i++)
        {
            stream << '*' << children.at(i);
        }

        stream << ')';

        return stream;
    }

    inline E_NonlinearExpressionTypes getType() const override { return E_NonlinearExpressionTypes::Product; }

    inline E_Convexity getConvexity() const override { return (getConvexityAndRule().first); }

    inline std::string_view getConvexityRule() const override { return (getConvexityAndRule().second); }

    // The convexity and the rule beyond the composition rules that gave it, or an empty rule
    inline std::pair<E_Convexity, std::string_view> getConvexityAndRule() const
    {
        int numberOfChildren = getNumberOfChildren();

        if(numberOfChildren == 0)
            return { E_Convexity::Unknown, "" };

        if(numberOfChildren == 1)
            return { children.at(0)->getConvexity(), children.at(0)->getConvexityRule() };

        if(numberOfChildren == 2)
        {
            if(children.at(0)->getType() == E_NonlinearExpressionTypes::Constant)
            {
                auto constant = std::dynamic_pointer_cast<ExpressionConstant>(children.at(0));
                auto secondConvexity = children.at(1)->getConvexity();

                if(secondConvexity == E_Convexity::Linear)
                    return { E_Convexity::Linear, "" };

                if(secondConvexity == E_Convexity::Convex && constant->constant > 0)
                    return { E_Convexity::Convex, "" };

                if(secondConvexity == E_Convexity::Convex && constant->constant < 0)
                    return { E_Convexity::Concave, "" };

                if(secondConvexity == E_Convexity::Concave && constant->constant > 0)
                    return { E_Convexity::Concave, "" };

                if(secondConvexity == E_Convexity::Concave && constant->constant < 0)
                    return { E_Convexity::Convex, "" };

                if(secondConvexity == E_Convexity::Nonconvex || secondConvexity == E_Convexity::Unknown)
                    return { E_Convexity::Nonconvex, "" };
            }

            if(children.at(0).get() == children.at(1).get())
            {
                auto firstConvexity = children.at(0)->getConvexity();
                auto firstBounds = children.at(0)->getBounds();

                if(firstConvexity == E_Convexity::Linear)
                    return { E_Convexity::Convex, "product of a factor with itself" };

                if(firstConvexity == E_Convexity::Convex && firstBounds.l() >= 0.0)
                    return { E_Convexity::Convex, "product of a factor with itself" };

                if(firstConvexity == E_Convexity::Concave && firstBounds.u() <= 0.0)
                    return { E_Convexity::Convex, "product of a factor with itself" };
            }
        }

        // Identify convexity for exp(q*y)/x^p for q real, p>0

        bool isValid = true;
        double constant = 1.0;

        for(auto& C : children)
        {
            if(C->getType() == E_NonlinearExpressionTypes::Constant)
            {
                constant *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
            }
            else if(C->getType() == E_NonlinearExpressionTypes::Exp)
            {
                auto exponential = std::dynamic_pointer_cast<ExpressionExp>(C);

                if(exponential->child->getConvexity() != E_Convexity::Linear)
                {
                    isValid = false;
                    break;
                }
            }
            else if(C->getType() == E_NonlinearExpressionTypes::Power)
            {
                auto power = std::dynamic_pointer_cast<ExpressionPower>(C);

                // Only a constant nonpositive exponent gives a log-convex power; x^y with a variable exponent, whose
                // logarithm y*log(x) is neither convex nor concave, was taken as such a power
                if(power->secondChild->getType() != E_NonlinearExpressionTypes::Constant
                    || std::dynamic_pointer_cast<ExpressionConstant>(power->secondChild)->constant > 0)
                {
                    isValid = false;
                    break;
                }

                if(power->firstChild->getBounds().l() <= 0)
                {
                    isValid = false;
                    break;
                }

                if(power->firstChild->getConvexity() != E_Convexity::Linear)
                {
                    isValid = false;
                    break;
                }
            }
            else
            {
                isValid = false;
                break;
            }
        }

        if(isValid)
        {
            if(constant >= 0)
            {
                return { E_Convexity::Convex, "exponentials over powers" };
            }
            else
            {
                return { E_Convexity::Concave, "exponentials over powers" };
            }
        }

        // Identify convex hull reformulation

        // Constant factors, e.g., in c * s * f(x / s), multiply the perspective
        double constantFactor = 1.0;
        int numberOfConstantFactors = 0;

        for(auto& C : children)
        {
            if(C->getType() == E_NonlinearExpressionTypes::Constant)
            {
                constantFactor *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
                numberOfConstantFactors++;
            }
        }

        if(static_cast<int>(children.size()) - numberOfConstantFactors == 2 && constantFactor != 0.0)
        {
            // Products of an affine function and a logarithm, e.g., x * log(a + b*x)
            NonlinearExpressionPtr affineFactor;
            std::shared_ptr<ExpressionLog> logFactor;

            for(auto& C : children)
            {
                if(C->getType() == E_NonlinearExpressionTypes::Constant)
                    continue;

                if(C->getType() == E_NonlinearExpressionTypes::Log && !logFactor)
                    logFactor = std::dynamic_pointer_cast<ExpressionLog>(C);
                else
                    affineFactor = C;
            }

            if(affineFactor && logFactor)
            {
                auto convexity = getAffineTimesLogConvexity(affineFactor, logFactor->child);

                if(convexity == E_Convexity::Convex)
                    return { (constantFactor > 0 ? E_Convexity::Convex : E_Convexity::Concave),
                        "affine function times logarithm" };

                if(convexity == E_Convexity::Concave)
                    return { (constantFactor > 0 ? E_Convexity::Concave : E_Convexity::Convex),
                        "affine function times logarithm" };
            }
        }

        if(static_cast<int>(children.size()) - numberOfConstantFactors == 2 && constantFactor != 0.0)
        {
            bool isConvex = false;
            bool isLinearProduct = true;

            NonlinearExpressionPtr otherFactor;
            NonlinearExpressionPtr linearFactor;

            double linearCoefficient = 0.0;
            VariablePtr linearVariable;
            double linearConstant = 0.0;

            // Check for and get linear factor and other factor
            for(auto& C : children)
            {
                if(C->getType() == E_NonlinearExpressionTypes::Constant)
                    continue;

                if((C->getType() == E_NonlinearExpressionTypes::Sum && C->getNumberOfChildren() == 2)
                    || C->getType() == E_NonlinearExpressionTypes::Variable)
                {
                    if(auto linearTermAndConstant = getAsLinearTermPlusConstant(C); linearTermAndConstant)
                    {
                        if(linearFactor) // Double linear factor found
                        {
                            isLinearProduct = false;
                            isConvex = false;
                            break;
                        }

                        linearCoefficient = std::get<0>(*linearTermAndConstant);
                        linearVariable = std::get<1>(*linearTermAndConstant);
                        linearConstant = std::get<2>(*linearTermAndConstant);

                        linearFactor = C;
                        continue;
                    }
                }

                if(otherFactor) // Double other factor found
                {
                    isLinearProduct = false;
                    isConvex = false;
                    break;
                }

                otherFactor = C;
            }

            // The perspective is only convex if the linear factor is positive
            if(isLinearProduct && linearFactor && otherFactor && linearFactor->getBounds().l() > 0)
            {
                isConvex = true;
                NonlinearExpressions terms;

                if(otherFactor->getType() == E_NonlinearExpressionTypes::Sum)
                    terms = std::dynamic_pointer_cast<ExpressionSum>(otherFactor)->children;
                else
                    terms.add(otherFactor);

                for(auto& T : terms)
                {
                    isConvex = isConvex
                        && checkPerspectiveConvexity(
                            T, linearCoefficient, linearVariable, linearConstant, constantFactor > 0 ? 1.0 : -1.0);

                    if(!isConvex)
                        break;
                }
            }

            if(isConvex)
                return { (E_Convexity::Convex), "perspective" };
        }

        // A product of powers of nonnegative concave functions with degree at most one, e.g., x^0.3*y^0.7, is concave
        if(numberOfChildren - numberOfConstantFactors >= 2)
        {
            if(auto degree = getConcavePowerProductDegree(children); degree && *degree <= 1.0 + 1e-12)
                return { E_Convexity::Concave, "product of powers of nonnegative concave functions" };
        }

        return { E_Convexity::Unknown, "" };
    };

    inline E_Monotonicity getMonotonicity() const override
    {
        int numberOfChildren = getNumberOfChildren();

        if(numberOfChildren == 0)
            return E_Monotonicity::Unknown;

        E_Monotonicity joinedMonotonicity = children.at(0)->getMonotonicity();

        if(numberOfChildren == 1)
            return joinedMonotonicity;

        Interval joinedBounds = children.at(0)->getBounds();

        for(int i = 1; i < numberOfChildren; i++)
        {
            auto nextMonotonicity = children.at(i)->getMonotonicity();
            auto nextBounds = children.at(i)->getBounds();

            if(joinedMonotonicity == E_Monotonicity::Constant && nextMonotonicity == E_Monotonicity::Constant)
                return E_Monotonicity::Constant;

            if(nextMonotonicity == E_Monotonicity::Constant)
                return getMonotonicityTimesWithConstantFunction(joinedMonotonicity, nextBounds);

            if(joinedMonotonicity == E_Monotonicity::Constant)
                return getMonotonicityTimesWithConstantFunction(nextMonotonicity, joinedBounds);

            bool nondecreasingCondition1
                = (joinedMonotonicity == E_Monotonicity::Nondecreasing && nextBounds.l() >= 0.0)
                || (joinedMonotonicity == E_Monotonicity::Nonincreasing && nextBounds.u() <= 0.0);

            bool nondecreasingCondition2
                = (nextMonotonicity == E_Monotonicity::Nondecreasing && joinedBounds.l() >= 0.0)
                || (nextMonotonicity == E_Monotonicity::Nonincreasing && joinedBounds.u() <= 0.0);

            bool nonincreasingCondition1
                = (joinedMonotonicity == E_Monotonicity::Nonincreasing && nextBounds.l() >= 0.0)
                || (joinedMonotonicity == E_Monotonicity::Nondecreasing && nextBounds.u() <= 0.0);

            bool nonincreasingCondition2
                = (nextMonotonicity == E_Monotonicity::Nonincreasing && joinedBounds.l() >= 0.0)
                || (nextMonotonicity == E_Monotonicity::Nondecreasing && joinedBounds.u() <= 0.0);

            if(nondecreasingCondition1 && nondecreasingCondition2)
                joinedMonotonicity = E_Monotonicity::Nondecreasing;
            else if(nonincreasingCondition1 && nonincreasingCondition2)
                joinedMonotonicity = E_Monotonicity::Nonincreasing;
            else
                return E_Monotonicity::Unknown;

            joinedBounds = joinedBounds * nextBounds;
        }

        return E_Monotonicity::Unknown;
    };

    inline bool operator==(const NonlinearExpression& rhs) const override
    {
        if(rhs.getType() != getType())
            return false;

        if(rhs.getNumberOfChildren() != getNumberOfChildren())
            return false;

        auto expression = dynamic_cast<const ExpressionProduct&>(rhs);

        for(int i = 0; i < getNumberOfChildren(); i++)
        {
            if(children[i].get() != expression.children[i].get())
                return false;
        }

        return true;
    };

    inline bool isLinearTerm()
    {
        assert(children.size() > 0);

        if(children.size() > 2)
            return (false);

        if(children.size() == 1)
        {
            if(children.at(0)->getType() == E_NonlinearExpressionTypes::Variable)
            {
                return true;
            }
            else
            {
                return false;
            }
        }

        // Have two children

        if(children.at(0)->getType() == E_NonlinearExpressionTypes::Constant
            && children.at(1)->getType() == E_NonlinearExpressionTypes::Variable)
        {
            return (true);
        }

        if(children.at(0)->getType() == E_NonlinearExpressionTypes::Variable
            && children.at(1)->getType() == E_NonlinearExpressionTypes::Constant)
        {
            return (true);
        }

        return (false);
    }

    inline bool isQuadraticTerm()
    {
        int powerSum = 0;

        for(auto& C : children)
        {
            if(C->getType() == E_NonlinearExpressionTypes::Square)
            {
                auto square = std::dynamic_pointer_cast<ExpressionSquare>(C);

                if(square->child->getType() != E_NonlinearExpressionTypes::Variable)
                    return (false);

                powerSum += 2;
            }
            else if(C->getType() == E_NonlinearExpressionTypes::Variable)
            {
                powerSum++;
            }
            else if(C->getType() == E_NonlinearExpressionTypes::Constant)
            {
            }
            else
            {
                return (false);
            }

            if(powerSum > 2)
                return (false);
        }

        return (powerSum == 2 ? true : false);
    }

    inline bool isMonomialTerm()
    {
        for(auto& C : children)
        {
            if(C->getType() == E_NonlinearExpressionTypes::Variable)
            {
            }
            else if(C->getType() == E_NonlinearExpressionTypes::Constant)
            {
            }
            else
            {
                return (false);
            }
        }

        return (true);
    }

    inline std::optional<std::tuple<double, VariablePtr>> getLinearTerm()
    {
        std::optional<std::tuple<double, VariablePtr>> result;

        if(getNumberOfChildren() != 2)
            return (result);

        if(children[0]->getType() == E_NonlinearExpressionTypes::Constant
            && children[1]->getType() == E_NonlinearExpressionTypes::Variable)
        {
            auto coefficient = std::dynamic_pointer_cast<ExpressionConstant>(children[0])->constant;
            auto variable = std::dynamic_pointer_cast<ExpressionVariable>(children[1])->variable;
            result = std::make_tuple(coefficient, variable);
        }
        else if(children[1]->getType() == E_NonlinearExpressionTypes::Constant
            && children[0]->getType() == E_NonlinearExpressionTypes::Variable)
        {
            auto coefficient = std::dynamic_pointer_cast<ExpressionConstant>(children[1])->constant;
            auto variable = std::dynamic_pointer_cast<ExpressionVariable>(children[0])->variable;
            result = std::make_tuple(coefficient, variable);
        }

        return (result);
    }
};
// End general operations

// Functions without expressions of their own, given by other expressions. An argument used several times is the same
// node, which Problem::finalize() copies.

// asinh(x) = ln(x + sqrt(x^2 + 1))
inline NonlinearExpressionPtr createArcSinh(NonlinearExpressionPtr x)
{
    return (std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(x,
        std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionSquare>(x), std::make_shared<ExpressionConstant>(1.0))))));
}

// acosh(x) = ln(x + sqrt(x^2 - 1)), defined for x >= 1
inline NonlinearExpressionPtr createArcCosh(NonlinearExpressionPtr x)
{
    return (std::make_shared<ExpressionLog>(std::make_shared<ExpressionSum>(x,
        std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionSquare>(x), std::make_shared<ExpressionConstant>(-1.0))))));
}

// atanh(x) = ln((1 + x)/(1 - x))/2, defined for -1 < x < 1
inline NonlinearExpressionPtr createArcTanh(NonlinearExpressionPtr x)
{
    return (std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(0.5),
        std::make_shared<ExpressionLog>(std::make_shared<ExpressionDivide>(
            std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(1.0), x),
            std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionConstant>(1.0), std::make_shared<ExpressionNegate>(x))))));
}

// atan2(y, x) = 2*arctan(y/(sqrt(x^2 + y^2) + x)), the angle of (x, y), except on the negative x-axis, where the
// denominator is zero. CppAD's atan2 is not used, since it consists of conditional expressions, through which CppAD's
// sparse derivatives do not follow the variables.
inline NonlinearExpressionPtr createArcTan2(NonlinearExpressionPtr y, NonlinearExpressionPtr x)
{
    auto radius = std::make_shared<ExpressionSquareRoot>(
        std::make_shared<ExpressionSum>(std::make_shared<ExpressionSquare>(x), std::make_shared<ExpressionSquare>(y)));

    return (std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(2.0),
        std::make_shared<ExpressionArcTan>(
            std::make_shared<ExpressionDivide>(y, std::make_shared<ExpressionSum>(radius, x)))));
}

// max(a, b) = (a + b + |a - b|)/2 and min(a, b) = (a + b - |a - b|)/2, with more arguments taken pairwise. The
// reformulation of abs is exact, and needs no binary where the optimum pushes max down or min up.
inline NonlinearExpressionPtr createMinimumOrMaximum(const NonlinearExpressions& arguments, bool isMaximum)
{
    auto result = arguments.at(0);

    for(size_t k = 1; k < arguments.size(); k++)
    {
        auto& other = arguments.at(k);
        NonlinearExpressionPtr absoluteDifference = std::make_shared<ExpressionAbs>(
            std::make_shared<ExpressionSum>(result, std::make_shared<ExpressionNegate>(other)));

        if(!isMaximum)
            absoluteDifference = std::make_shared<ExpressionNegate>(absoluteDifference);

        result = std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(0.5),
            std::make_shared<ExpressionSum>(NonlinearExpressions { result, other, absoluteDifference }));
    }

    return (result);
}

inline NonlinearExpressionPtr createMaximum(const NonlinearExpressions& arguments)
{
    return (createMinimumOrMaximum(arguments, true));
}

inline NonlinearExpressionPtr createMinimum(const NonlinearExpressions& arguments)
{
    return (createMinimumOrMaximum(arguments, false));
}

// An affine expression, with the coefficients of its variables by their indexes, so that their order does not depend
// on memory addresses
struct AffineParts
{
    double constant = 0.0;
    std::map<int, std::pair<VariablePtr, double>> linear;

    inline bool operator==(const AffineParts& other) const
    {
        if(constant != other.constant || linear.size() != other.linear.size())
            return (false);

        for(auto it = linear.begin(), otherIt = other.linear.begin(); it != linear.end(); ++it, ++otherIt)
        {
            if(it->first != otherIt->first || it->second.second != otherIt->second.second)
                return (false);
        }

        return (true);
    }
};

// Adds the expression times the factor to the affine parts, if the expression is affine
inline bool addAffineParts(const NonlinearExpressionPtr& expression, double factor, AffineParts& parts)
{
    switch(expression->getType())
    {
    case E_NonlinearExpressionTypes::Constant:
        parts.constant += factor * std::dynamic_pointer_cast<ExpressionConstant>(expression)->constant;
        return (true);
    case E_NonlinearExpressionTypes::Variable:
    {
        auto variable = std::dynamic_pointer_cast<ExpressionVariable>(expression)->variable;

        if(variable->getIndex() < 0)
            return (false);

        auto it = parts.linear.try_emplace(variable->getIndex(), variable, 0.0).first;
        it->second.second += factor;
        return (true);
    }
    case E_NonlinearExpressionTypes::Negate:
        return (addAffineParts(std::dynamic_pointer_cast<ExpressionNegate>(expression)->child, -factor, parts));
    case E_NonlinearExpressionTypes::Sum:
    {
        for(auto& C : std::dynamic_pointer_cast<ExpressionSum>(expression)->children)
        {
            if(!addAffineParts(C, factor, parts))
                return (false);
        }

        return (true);
    }
    case E_NonlinearExpressionTypes::Product:
    {
        double coefficient = factor;
        NonlinearExpressionPtr affineFactor;

        for(auto& C : std::dynamic_pointer_cast<ExpressionProduct>(expression)->children)
        {
            if(C->getType() == E_NonlinearExpressionTypes::Constant)
                coefficient *= std::dynamic_pointer_cast<ExpressionConstant>(C)->constant;
            else if(affineFactor)
                return (false);
            else
                affineFactor = C;
        }

        if(!affineFactor)
        {
            parts.constant += coefficient;
            return (true);
        }

        return (addAffineParts(affineFactor, coefficient, parts));
    }
    default:
        return (false);
    }
}

inline std::optional<AffineParts> getAffineParts(const NonlinearExpressionPtr& expression)
{
    AffineParts parts;

    if(!addAffineParts(expression, 1.0, parts))
        return (std::nullopt);

    for(auto it = parts.linear.begin(); it != parts.linear.end();)
        it = (it->second.second == 0.0) ? parts.linear.erase(it) : std::next(it);

    return (parts);
}

} // namespace SHOT
