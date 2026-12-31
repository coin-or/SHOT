/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <string>
#include <memory>
#include <optional>

#include "../Enums.h"
#include "../Structs.h"

#include "Variables.h"
#include "Terms.h"
#include "NonlinearExpressions.h"
#include "IntervalDerivatives.h"

#include "CppAD.h"
#include "cppad/utility.hpp"

namespace SHOT
{
enum class E_ConstraintClassification
{
    None,
    Linear,
    Quadratic,
    QuadraticConsideredAsNonlinear,
    Signomial,
    Nonlinear,
    GeneralizedSignomial,
    Nonalgebraic
};

enum class E_ConstraintSignType
{
    None,
    Equality,
    LessThan,
    GreaterThan,
    LessThanAndGreaterThan
};

// The sides of a constraint L <= f(x) <= U
enum class E_ConstraintSide
{
    Lower, // L <= f(x)
    Upper // f(x) <= U
};

class FunctionConvexityReason;

struct ConstraintProperties
{
    E_ConstraintClassification classification = E_ConstraintClassification::None;
    E_Convexity convexity = E_Convexity::NotSet;

    // The convexity of the function f(x) in L <= f(x) <= U, regardless of the bounds. The convexity above is that
    // of the constraint, so a constraint with a convex function is nonconvex if it has a lower bound
    E_Convexity functionConvexity = E_Convexity::NotSet;

    // The convexity of f(x) specified by the user with setFunctionConvexity(), which is used as functionConvexity
    // instead of detecting it. NotSet if it has not been specified.
    E_Convexity userFunctionConvexity = E_Convexity::NotSet;

    // Why the constraint has its convexity, e.g., the subexpression where the detection stopped; only in debug mode
    std::string convexityReason;

    E_ConstraintSignType type = E_ConstraintSignType::None;
    E_Monotonicity monotonicity = E_Monotonicity::NotSet;

    bool isReformulated = false;

    bool hasLinearTerms = false;
    bool hasQuadraticTerms = false;
    bool hasMonomialTerms = false;
    bool hasSignomialTerms = false;
    bool hasNonlinearExpression = false;
    bool hasNonalgebraicPart = false; // E.g. for external functions

    // Whether presolve keeps the constraint as it is, i.e., never removes it or one of its sides, or changes its terms
    bool isPresolveProtected = false;
};

class Constraint
{
    // Only the problem a constraint belongs to may number it -- see the note on Variable::index
    friend class Problem;

private:
    int index = -1;

public:
    virtual ~Constraint() = default;

    inline int getIndex() const { return index; }

    std::string name;

    ConstraintProperties properties;

    std::weak_ptr<Problem> ownerProblem;

    virtual bool isFulfilled(const VectorDouble& point) = 0;

    virtual void takeOwnership(const ProblemPtr& owner) = 0;

    virtual std::ostream& print(std::ostream&) const = 0;

    virtual void updateProperties() = 0;
};

using ConstraintPtr = std::shared_ptr<Constraint>;

std::ostream& operator<<(std::ostream& stream, ConstraintPtr constraint);
std::ostream& operator<<(std::ostream& stream, const Constraint& constraint);

class NumericConstraint;
using NumericConstraintPtr = std::shared_ptr<NumericConstraint>;
using NumericConstraints = std::vector<NumericConstraintPtr>;

struct NumericConstraintValue
{
    NumericConstraintPtr constraint;

    // Considering a constraint L <= f(x) <= U:
    double functionValue; // This is the function value of f(x)
    bool isFulfilledLHS; // Is L <= f(x)?
    double normalizedLHSValue; // This is the value of L - f(x)
    bool isFulfilledRHS; // Is f(x) <= U
    double normalizedRHSValue; // This is the value of f(x) - U
    bool isFulfilled; // Is L <= f(x) <= U?
    double error; // max(0, max(L - f(x), f(x) - U)
    double normalizedValue; // max(L - f(x), f(x)-U)

    // Sorts in reverse order, i.e. so that larger errors are before smaller ones
    bool operator>(const NumericConstraintValue& otherValue) const
    {
        return normalizedValue > otherValue.normalizedValue;
    }
};

using NumericConstraintValues = std::vector<NumericConstraintValue>;

class NumericConstraint : public Constraint, public std::enable_shared_from_this<NumericConstraint>
{
public:
    double valueLHS = SHOT_DBL_MIN;
    double valueRHS = SHOT_DBL_MAX;
    double constant = 0.0;

    // Presolve never removes a protected constraint or one of its sides, or changes its terms, e.g., for a constraint
    // whose value a callback uses
    inline void setPresolveProtected(bool isProtected = true) { properties.isPresolveProtected = isProtected; }

    std::shared_ptr<Variables> gradientSparsityPattern;
    std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> hessianSparsityPattern;

    virtual double calculateFunctionValue(const VectorDouble& point) = 0;
    virtual Interval calculateFunctionValue(const IntervalVector& intervalVector) = 0;

    virtual Interval getConstraintFunctionBounds() = 0;

    // The bounds over the box of the value of f(x) of the constraint L <= f(x) <= U and of its gradient and Hessian, up
    // to the order (0, 1 or 2), calculated with interval arithmetic. IntervalDerivatives describes when they enclose
    // the derivatives.
    IntervalDerivatives calculateIntervalDerivatives(const IntervalVector& box, int order = 2);

    // Adds the bounds of the terms of f(x) to the derivatives
    virtual void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) = 0;

    // The gradient at the point, without the elements that are zero if eraseZeroes is true. The point is indexed by
    // the indexes of the variables, so a point of the reformulated problem, which has the variables of the original
    // problem first, can also be used for a constraint of the original problem
    virtual SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) = 0;
    virtual std::shared_ptr<Variables> getGradientSparsityPattern();

    // The upper triangle of the symmetric Hessian at the point, i.e., the elements (V1, V2) with
    // V1->getIndex() <= V2->getIndex(), without the elements that are zero if eraseZeroes is true
    virtual SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) = 0;

    // The Hessian when it does not depend on the point, and can be used without being recalculated or copied,
    // otherwise nullptr
    virtual const SparseVariableMatrix* getConstantHessian() { return (nullptr); }
    virtual std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> getHessianSparsityPattern();

    virtual NumericConstraintValue calculateNumericValue(const VectorDouble& point);

    // As calculateNumericValue(), but without setting NumericConstraintValue::constraint. For when only the value is
    // needed, since getPointer() locks the weak pointer to the constraint, which costs about as much as evaluating a
    // short linear constraint.
    NumericConstraintValue calculateNumericValueWithoutConstraint(const VectorDouble& point);

    bool isFulfilled(const VectorDouble& point) override;

    void takeOwnership(const ProblemPtr& owner) override = 0;

    virtual std::shared_ptr<NumericConstraint> getPointer() = 0;

    void updateProperties() override = 0;

protected:
    virtual void initializeGradientSparsityPattern() = 0;
    virtual void initializeHessianSparsityPattern() = 0;
};

class LinearConstraint : public NumericConstraint
{
public:
    LinearTerms linearTerms;

    LinearConstraint() = default;

    LinearConstraint(std::string constraintName, double LHS, double RHS)
    {
        name = constraintName;
        valueLHS = LHS;
        valueRHS = RHS;
    };

    LinearConstraint(std::string constraintName, LinearTerms linTerms, double LHS, double RHS)
    {
        name = constraintName;
        linearTerms = linTerms;
        valueLHS = LHS;
        valueRHS = RHS;

        properties.hasLinearTerms = linearTerms.size() > 0 ? true : false;
    };

    void add(const LinearTerms& terms);
    void add(LinearTermPtr term);

    double calculateFunctionValue(const VectorDouble& point) override;
    Interval calculateFunctionValue(const IntervalVector& intervalVector) override;

    Interval getConstraintFunctionBounds() override;
    void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) override;

    bool isFulfilled(const VectorDouble& point) override;

    void takeOwnership(const ProblemPtr& owner) override;

    SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) override;

    // Returns the upper triagonal part of the Hessian matrix is sparse representation
    SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) override;

    std::shared_ptr<NumericConstraint> getPointer() override;

    void updateProperties() override;

    std::ostream& print(std::ostream& stream) const override;

protected:
    void initializeGradientSparsityPattern() override;
    void initializeHessianSparsityPattern() override;
};

using LinearConstraintPtr = std::shared_ptr<LinearConstraint>;
using LinearConstraints = std::vector<LinearConstraintPtr>;

std::ostream& operator<<(std::ostream& stream, LinearConstraintPtr constraint);

// A second-order cone ||(f_1(x), ..., f_k(x))|| <= g(x) with affine functions f_i and g, i.e., the convex constraint
// sqrt(f_1(x)^2 + ... + f_k(x)^2) - g(x) <= 0. It describes the same set as the constraint it is identified from,
// within the bounds of the variables, also when the function of that constraint is not convex.
struct SecondOrderCone
{
    // The affine function sum_j a_j * x_j + b
    struct AffineFunction
    {
        std::vector<std::pair<double, VariablePtr>> terms;
        double constant = 0.0;
    };

    std::vector<AffineFunction> normArguments;
    AffineFunction upperBound;
};

class QuadraticConstraint : public LinearConstraint
{
public:
    QuadraticTerms quadraticTerms;

    QuadraticConstraint() : LinearConstraint() { };

    QuadraticConstraint(std::string constraintName, double LHS, double RHS)
    {
        name = constraintName;
        valueLHS = LHS;
        valueRHS = RHS;
    };

    QuadraticConstraint(std::string constraintName, QuadraticTerms quadTerms, double LHS, double RHS)
    {
        name = constraintName;
        quadraticTerms = quadTerms;
        valueLHS = LHS;
        valueRHS = RHS;

        properties.hasQuadraticTerms = quadraticTerms.size() > 0 ? true : false;
    };

    QuadraticConstraint(
        std::string constraintName, LinearTerms linTerms, QuadraticTerms quadTerms, double LHS, double RHS)
    {
        name = constraintName;
        linearTerms = linTerms;
        quadraticTerms = quadTerms;
        valueLHS = LHS;
        valueRHS = RHS;

        properties.hasLinearTerms = linearTerms.size() > 0 ? true : false;
        properties.hasQuadraticTerms = quadraticTerms.size() > 0 ? true : false;
    };

    void add(const LinearTerms& terms);
    void add(LinearTermPtr term);
    void add(const QuadraticTerms& terms);
    void add(QuadraticTermPtr term);

    double calculateFunctionValue(const VectorDouble& point) override;
    Interval calculateFunctionValue(const IntervalVector& intervalVector) override;

    Interval getConstraintFunctionBounds() override;
    void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) override;

    bool isFulfilled(const VectorDouble& point) override;

    void takeOwnership(const ProblemPtr& owner) override;

    SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) override;

    // Returns the upper triagonal part of the Hessian matrix is sparse representation
    SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) override;

    // The quadratic terms have a constant Hessian, which they cache
    const SparseVariableMatrix* getConstantHessian() override;

    std::shared_ptr<NumericConstraint> getPointer() override;

    void updateProperties() override;

    // Specifies the convexity of the function f(x) in L <= f(x) <= U (Convex, Concave or Nonconvex), which is then used
    // instead of the detected one; NotSet detects it again. The convexity of the constraint follows from it and the
    // bounds, e.g., L <= f(x) is convex for a concave function.
    void setFunctionConvexity(E_Convexity convexity);

    // Sets the convexity of the constraint from the convexity of its function and its bounds
    void updateConvexityFromBounds();

    // Sets the reason for the convexity of the constraint from the reasons for the parts of its function, in debug
    // mode
    virtual void updateConvexityReason();

protected:
    void setConvexityReason(const FunctionConvexityReason& functionReason);

public:
    // Returns the second-order cone if the constraint is one of sum_i a_i*x_i^2 - c*y*z <= 0 (a rotated cone) or
    // sum_i a_i*x_i^2 - c*y^2 <= 0 (a cone) with a_i > 0, c > 0 and y, z >= 0. Other terms of a derived constraint are
    // not considered.
    std::optional<SecondOrderCone> getSecondOrderCone() const;

    std::ostream& print(std::ostream& stream) const override;

protected:
    void initializeGradientSparsityPattern() override;
    void initializeHessianSparsityPattern() override;
};

using QuadraticConstraintPtr = std::shared_ptr<QuadraticConstraint>;
using QuadraticConstraints = std::vector<QuadraticConstraintPtr>;

std::ostream& operator<<(std::ostream& stream, QuadraticConstraintPtr constraint);

class NonlinearConstraint : public QuadraticConstraint
{
public:
    MonomialTerms monomialTerms;
    SignomialTerms signomialTerms;

    NonlinearExpressionPtr nonlinearExpression;
    FactorableFunctionPtr factorableFunction;

    CppAD::sparse_rc<std::vector<size_t>> nonlinearGradientSparsityPattern;
    CppAD::sparse_rc<std::vector<size_t>> nonlinearHessianSparsityPattern;

    // Reused between the Hessian evaluations, since it holds the coloring of the sparsity pattern
    CppAD::sparse_hes_work nonlinearHessianWork;

    bool nonlinearGradientSparsityMapGenerated = false;
    bool nonlinearHessianSparsityMapGenerated = false;

    // Whether the Hessian of the nonlinear expression is calculated with CppAD's dense method, which takes one
    // forward and one reverse sweep of the whole expression per variable, since its pattern is nearly dense
    bool isHessianCalculatedDensely();

    Variables variablesInMonomialTerms;
    Variables variablesInSignomialTerms;
    Variables variablesInNonlinearExpression;

    int nonlinearExpressionIndex = -1;

    NonlinearConstraint() = default;

    NonlinearConstraint(std::string constraintName, double LHS, double RHS)
    {
        name = constraintName;
        valueLHS = LHS;
        valueRHS = RHS;
    };

    NonlinearConstraint(std::string constraintName, NonlinearExpressionPtr expression, double LHS, double RHS)
    {
        name = constraintName;
        nonlinearExpression = flattenNestedSumsAndProducts(expression);
        valueLHS = LHS;
        valueRHS = RHS;

        properties.hasNonlinearExpression = true;
    };

    NonlinearConstraint(
        std::string constraintName, QuadraticTerms quadTerms, NonlinearExpressionPtr expression, double LHS, double RHS)
    {
        name = constraintName;
        quadraticTerms = quadTerms;
        nonlinearExpression = flattenNestedSumsAndProducts(expression);
        valueLHS = LHS;
        valueRHS = RHS;

        properties.hasQuadraticTerms = quadraticTerms.size() > 0 ? true : false;
        properties.hasNonlinearExpression = true;
    };

    NonlinearConstraint(
        std::string constraintName, LinearTerms linTerms, NonlinearExpressionPtr expression, double LHS, double RHS)
    {
        name = constraintName;
        linearTerms = linTerms;
        nonlinearExpression = flattenNestedSumsAndProducts(expression);
        valueLHS = LHS;
        valueRHS = RHS;

        properties.hasLinearTerms = linearTerms.size() > 0 ? true : false;
        properties.hasNonlinearExpression = true;
    };

    NonlinearConstraint(std::string constraintName, LinearTerms linTerms, QuadraticTerms quadTerms,
        NonlinearExpressionPtr expression, double LHS, double RHS)
    {
        name = constraintName;
        linearTerms = linTerms;
        quadraticTerms = quadTerms;
        nonlinearExpression = flattenNestedSumsAndProducts(expression);
        valueLHS = LHS;
        valueRHS = RHS;

        properties.hasLinearTerms = linearTerms.size() > 0 ? true : false;
        properties.hasQuadraticTerms = quadraticTerms.size() > 0 ? true : false;
        properties.hasNonlinearExpression = true;
    };

    void add(const LinearTerms& terms);
    void add(LinearTermPtr term);
    void add(const QuadraticTerms& terms);
    void add(QuadraticTermPtr term);
    void add(const MonomialTerms& terms);
    void add(MonomialTermPtr term);
    void add(const SignomialTerms& terms);
    void add(SignomialTermPtr term);
    void add(NonlinearExpressionPtr expression);

    void updateFactorableFunction();

    double calculateFunctionValue(const VectorDouble& point) override;

    Interval getConstraintFunctionBounds() override;
    void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) override;

    SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) override;

    // The remaining terms can be evaluated separately when a solver batches the expression Jacobian.
    SparseVariableVector calculateGradientWithoutNonlinearExpression(const VectorDouble& point, bool eraseZeroes);

    // Returns the upper triagonal part of the Hessian matrix is sparse representation
    SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) override;

    SparseVariableMatrix calculateHessianWithoutNonlinearExpression(const VectorDouble& point, bool eraseZeroes);

    // Whether the function g of the constraint has no constant and fulfills g(t*x) = t*g(x) for all t > 0, e.g.,
    // sqrt(x^2 + y^2) - z or x^2/y - z. Then g(x) is equal to the product of its gradient and x.
    bool isPositivelyHomogeneous() const;

    // The nonlinear expression makes the Hessian depend on the point
    const SparseVariableMatrix* getConstantHessian() override { return (nullptr); }

    Interval calculateFunctionValue(const IntervalVector& intervalVector) override;

    bool isFulfilled(const VectorDouble& point) override;

    void takeOwnership(const ProblemPtr& owner) override;

    std::shared_ptr<NumericConstraint> getPointer() override;

    void updateProperties() override;

    void updateConvexityReason() override;

    std::ostream& print(std::ostream& stream) const override;

protected:
    void initializeGradientSparsityPattern() override;
    void initializeHessianSparsityPattern() override;
};

using NonlinearConstraintPtr = std::shared_ptr<NonlinearConstraint>;
using NonlinearConstraints = std::vector<NonlinearConstraintPtr>;

std::ostream& operator<<(std::ostream& stream, NonlinearConstraintPtr constraint);
std::ostream& operator<<(std::ostream& stream, NumericConstraintPtr constraint);
std::ostream& operator<<(std::ostream& stream, LinearConstraintPtr constraint);
std::ostream& operator<<(std::ostream& stream, QuadraticConstraintPtr constraint);
std::ostream& operator<<(std::ostream& stream, NonlinearConstraintPtr constraint);

} // namespace SHOT
