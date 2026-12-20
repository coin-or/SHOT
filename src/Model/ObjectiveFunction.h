/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Structs.h"
#include "../Enums.h"
#include "Variables.h"
#include "Terms.h"
#include "NonlinearExpressions.h"
#include "IntervalDerivatives.h"

#include <vector>

#include "CppAD.h"
#include "cppad/utility.hpp"

namespace SHOT
{

enum class E_ObjectiveFunctionDirection
{
    Maximize,
    Minimize,
    None
};

enum class E_ObjectiveFunctionClassification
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

class FunctionConvexityReason;

struct ObjectiveFunctionProperties
{
    bool isValid = false; // Whether the values here are valid anymore

    bool isMinimize = false;
    bool isMaximize = false;

    E_Convexity convexity = E_Convexity::Convex;

    // The convexity of the objective function specified by the user with setFunctionConvexity(), which is used as
    // convexity instead of detecting it. NotSet if it has not been specified.
    E_Convexity userFunctionConvexity = E_Convexity::NotSet;

    // Why the objective function has its convexity, e.g., the subexpression where the detection stopped; only in debug
    // mode
    std::string convexityReason;

    bool isReformulated = false;

    E_ObjectiveFunctionClassification classification = E_ObjectiveFunctionClassification::None;

    bool hasLinearTerms = false;
    bool hasQuadraticTerms = false;
    bool hasBinaryBilinearTerms = false;
    bool hasNonBinaryBilinearTerms = false;
    bool hasBinarySquareTerms = false;
    bool hasNonBinarySquareTerms = false;
    bool hasMonomialTerms = false;
    bool hasSignomialTerms = false;
    bool hasNonlinearExpression = false;
    bool hasNonalgebraicPart = false; // E.g for external functions
};

class ObjectiveFunction
{

public:
    virtual ~ObjectiveFunction() = default;

    ObjectiveFunctionProperties properties;

    E_ObjectiveFunctionDirection direction;
    double constant = 0.0;

    std::weak_ptr<Problem> ownerProblem;

    std::shared_ptr<Variables> gradientSparsityPattern;
    std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> hessianSparsityPattern;

    virtual void takeOwnership(const ProblemPtr& owner) = 0;

    virtual void updateProperties();

    // Sets the reason for the convexity, in debug mode; a linear function has none
    virtual void updateConvexityReason() { }

    virtual double calculateValue(const VectorDouble& point) = 0;
    virtual Interval calculateValue(const IntervalVector& intervalVector) = 0;

    virtual Interval getBounds();

    // The bounds over the box of the value of the objective function, including its constant, and of its gradient and
    // Hessian, up to the order (0, 1 or 2), calculated with interval arithmetic. IntervalDerivatives describes when
    // they enclose the derivatives.
    IntervalDerivatives calculateIntervalDerivatives(const IntervalVector& box, int order = 2);

    // Adds the bounds of the terms of the objective function to the derivatives
    virtual void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) = 0;

    // Whether the objective function's value range (per getBounds(), i.e. accounting for term coefficients/signs
    // and, for a nonlinear objective, the full expression tree -- not just linear/quadratic terms) extends beyond
    // what the active solver treats as practically infinite.
    bool isUnbounded();

    // The gradient at the point, without the elements that are zero if eraseZeroes is true. The point is indexed by
    // the indexes of the variables, so a point of the reformulated problem, which has the variables of the original
    // problem first, can also be used for the objective function of the original problem
    virtual SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) = 0;
    virtual std::shared_ptr<Variables> getGradientSparsityPattern();

    // The upper triangle of the symmetric Hessian at the point, i.e., the elements (V1, V2) with
    // V1->getIndex() <= V2->getIndex(), without the elements that are zero if eraseZeroes is true
    virtual SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) = 0;

    // The Hessian when it does not depend on the point, and can be used without being recalculated or copied,
    // otherwise nullptr
    virtual const SparseVariableMatrix* getConstantHessian() { return (nullptr); }
    virtual std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> getHessianSparsityPattern();

    virtual std::ostream& print(std::ostream&) const = 0;

protected:
    virtual void initializeGradientSparsityPattern() = 0;
    virtual void initializeHessianSparsityPattern() = 0;
};

using ObjectiveFunctionPtr = std::shared_ptr<ObjectiveFunction>;

std::ostream& operator<<(std::ostream& stream, ObjectiveFunctionPtr objective);

class LinearObjectiveFunction : public ObjectiveFunction
{
public:
    LinearObjectiveFunction()
    {
        linearTerms = LinearTerms();
        direction = E_ObjectiveFunctionDirection::Minimize;
    }

    LinearObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection)
    {
        linearTerms = LinearTerms();

        direction = objectiveDirection;
        updateProperties();
    }

    LinearObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection, double constValue)
    {
        linearTerms = LinearTerms();
        constant = constValue;

        direction = objectiveDirection;
        updateProperties();
    }

    LinearObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection, LinearTerms linTerms, double constValue)
    {
        linearTerms = LinearTerms();

        direction = objectiveDirection;
        linearTerms = linTerms;
        constant = constValue;

        updateProperties();
    }

    virtual ~LinearObjectiveFunction() = default;

    LinearTerms linearTerms;

    void add(const LinearTerms& terms);

    void add(LinearTermPtr term);
    void updateProperties() override;

    void takeOwnership(const ProblemPtr& owner) override;

    double calculateValue(const VectorDouble& point) override;
    Interval calculateValue(const IntervalVector& intervalVector) override;
    void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) override;

    SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) override;

    SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) override;

    std::ostream& print(std::ostream& stream) const override;

protected:
    void initializeGradientSparsityPattern() override;
    void initializeHessianSparsityPattern() override;
};

using LinearObjectiveFunctionPtr = std::shared_ptr<LinearObjectiveFunction>;

class QuadraticObjectiveFunction : public LinearObjectiveFunction
{
public:
    QuadraticObjectiveFunction()
    {
        linearTerms = LinearTerms();
        quadraticTerms = QuadraticTerms();
        direction = E_ObjectiveFunctionDirection::Minimize;
    }

    QuadraticObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection)
    {
        linearTerms = LinearTerms();
        quadraticTerms = QuadraticTerms();

        direction = objectiveDirection;
        updateProperties();
    }

    QuadraticObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection, double constValue)
    {
        linearTerms = LinearTerms();
        quadraticTerms = QuadraticTerms();

        direction = objectiveDirection;
        constant = constValue;
        updateProperties();
    }

    QuadraticObjectiveFunction(
        E_ObjectiveFunctionDirection objectiveDirection, QuadraticTerms quadTerms, double constValue)
    {
        linearTerms = LinearTerms();

        direction = objectiveDirection;
        quadraticTerms = quadTerms;
        constant = constValue;
        updateProperties();
    }

    QuadraticObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection, LinearTerms linTerms,
        QuadraticTerms quadTerms, double constValue)
    {
        direction = objectiveDirection;
        linearTerms = linTerms;
        quadraticTerms = quadTerms;
        constant = constValue;
        updateProperties();
    }

    ~QuadraticObjectiveFunction() override = default;

    QuadraticTerms quadraticTerms;

    void add(const LinearTerms& terms) { LinearObjectiveFunction::add(terms); }

    void add(LinearTermPtr term) { LinearObjectiveFunction::add(term); }

    void add(const QuadraticTerms& terms);
    void add(QuadraticTermPtr term);

    // Specifies the convexity of the objective function (Convex, Concave or Nonconvex), which is then used instead of
    // the detected one; NotSet detects it again. A minimized convex or maximized concave function gives a convex
    // problem.
    void setFunctionConvexity(E_Convexity convexity);

    // Sets the reason for the convexity from the reasons for the parts of the function, in debug mode
    void updateConvexityReason() override;

protected:
    void setConvexityReason(const FunctionConvexityReason& functionReason);

public:
    void updateProperties() override;

    double calculateValue(const VectorDouble& point) override;
    Interval calculateValue(const IntervalVector& intervalVector) override;
    void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) override;

    void takeOwnership(const ProblemPtr& owner) override;

    SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) override;
    SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) override;

    // The quadratic terms have a constant Hessian, which they cache
    const SparseVariableMatrix* getConstantHessian() override;

    std::ostream& print(std::ostream& stream) const override;

protected:
    void initializeGradientSparsityPattern() override;
    void initializeHessianSparsityPattern() override;
};

using QuadraticObjectiveFunctionPtr = std::shared_ptr<QuadraticObjectiveFunction>;

class NonlinearObjectiveFunction : public QuadraticObjectiveFunction
{
public:
    NonlinearObjectiveFunction()
    {
        this->linearTerms = LinearTerms();
        this->quadraticTerms = QuadraticTerms();
        this->monomialTerms = MonomialTerms();
        this->signomialTerms = SignomialTerms();
    }

    NonlinearObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection)
    {
        linearTerms = LinearTerms();
        quadraticTerms = QuadraticTerms();
        this->monomialTerms = MonomialTerms();
        this->signomialTerms = SignomialTerms();

        direction = objectiveDirection;
        updateProperties();
    }

    NonlinearObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection, double constValue)
    {
        linearTerms = LinearTerms();
        quadraticTerms = QuadraticTerms();
        this->monomialTerms = MonomialTerms();
        this->signomialTerms = SignomialTerms();

        direction = objectiveDirection;
        constant = constValue;
        updateProperties();
    }

    NonlinearObjectiveFunction(
        E_ObjectiveFunctionDirection objectiveDirection, NonlinearExpressionPtr nonlinExpr, double constValue)
    {
        linearTerms = LinearTerms();
        quadraticTerms = QuadraticTerms();
        this->monomialTerms = MonomialTerms();
        this->signomialTerms = SignomialTerms();

        direction = objectiveDirection;
        nonlinearExpression = flattenNestedSumsAndProducts(nonlinExpr);
        constant = constValue;
        updateProperties();
    }

    NonlinearObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection, LinearTerms linTerms,
        NonlinearExpressionPtr nonlinExpr, double constValue)
    {
        quadraticTerms = QuadraticTerms();
        this->monomialTerms = MonomialTerms();
        this->signomialTerms = SignomialTerms();

        direction = objectiveDirection;
        linearTerms = linTerms;
        nonlinearExpression = flattenNestedSumsAndProducts(nonlinExpr);
        constant = constValue;
        updateProperties();
    }

    NonlinearObjectiveFunction(E_ObjectiveFunctionDirection objectiveDirection, LinearTerms linTerms,
        QuadraticTerms quadTerms, NonlinearExpressionPtr nonlinExpr, double constValue)
    {
        this->monomialTerms = MonomialTerms();
        this->signomialTerms = SignomialTerms();

        direction = objectiveDirection;
        linearTerms = linTerms;
        quadraticTerms = quadTerms;
        nonlinearExpression = flattenNestedSumsAndProducts(nonlinExpr);
        constant = constValue;
        updateProperties();
    }

    ~NonlinearObjectiveFunction() override = default;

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

    void add(const LinearTerms& terms) { LinearObjectiveFunction::add(terms); }

    void add(LinearTermPtr term) { LinearObjectiveFunction::add(term); }

    void add(const QuadraticTerms& terms) { QuadraticObjectiveFunction::add(terms); }

    void add(QuadraticTermPtr term) { QuadraticObjectiveFunction::add(term); }

    void add(const MonomialTerms& terms);
    void add(MonomialTermPtr term);

    void add(const SignomialTerms& terms);
    void add(SignomialTermPtr term);

    void add(NonlinearExpressionPtr expression);

    void updateFactorableFunction();

    void updateProperties() override;

    void updateConvexityReason() override;

    void takeOwnership(const ProblemPtr& owner) override;

    double calculateValue(const VectorDouble& point) override;
    Interval calculateValue(const IntervalVector& intervalVector) override;
    void addTermIntervalDerivatives(IntervalDerivatives& derivatives, const IntervalVector& box, int order) override;

    SparseVariableVector calculateGradient(const VectorDouble& point, bool eraseZeroes) override;
    SparseVariableMatrix calculateHessian(const VectorDouble& point, bool eraseZeroes) override;

    // The nonlinear expression makes the Hessian depend on the point
    const SparseVariableMatrix* getConstantHessian() override { return (nullptr); }

    std::ostream& print(std::ostream& stream) const override;

protected:
    void initializeGradientSparsityPattern() override;
    void initializeHessianSparsityPattern() override;
};

using NonlinearObjectiveFunctionPtr = std::shared_ptr<NonlinearObjectiveFunction>;

std::ostream& operator<<(std::ostream& stream, NonlinearObjectiveFunctionPtr objective);

} // namespace SHOT
