/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Structs.h"

#include "NonlinearExpressions.h"
#include "Variables.h"

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace SHOT
{

class IMIPSolver;
class LinearTerms;
class MonomialTerms;
class ObjectiveFunction;
class QuadraticTerms;
class SignomialTerms;

// The LP relaxation of optimality-based bound tightening. Its first columns are the variables of the problem, with the
// same indexes. Each other column is an auxiliary variable for a subexpression: a linear form, the product of two
// columns, or a univariate function of a column, e.g., exp, sin or a power, with envelope rows that relax its
// definition.
// A nonlinear expression is relaxed recursively, e.g., x^2*y as u*y with u = x^2, and (x-y)*(x-y) as w^2 with
// w = x - y. A subexpression without an envelope, e.g., a power with a variable exponent, gets a column with only the
// bounds of its interval enclosure over the bounds of the variables, so the rest of its constraint is kept. A
// constraint whose enclosure cannot be calculated, e.g., with an external function, is left out, which keeps the
// relaxation valid.
//
// Equal subexpressions share their column. A column is looked up by its operation and the columns of its arguments
// in a hash table, so each node of an expression takes one lookup, and the relaxation is built in time linear in
// the size of the expressions.
class OptimalityBasedBoundTighteningRelaxation
{
public:
    // Bounds at least this large are treated as missing, both in the relaxation and when counting newly finite bounds
    static constexpr double infiniteBound = 1e10;

    struct Column
    {
        std::string name;
        double lowerBound;
        double upperBound;
    };

    struct Row
    {
        std::string name;
        std::vector<PairIndexValue> terms;
        double lowerBound;
        double upperBound;

        // Whether the row only relaxes the definition of an auxiliary column, and thus holds for any values of the
        // variables and the values of the auxiliary columns given by their definitions
        bool isDefinition;
    };

    explicit OptimalityBasedBoundTighteningRelaxation(const ProblemPtr& problem);

    // Adds the linear, quadratic and nonlinear constraints of the problem. Returns false for a constraint that is left
    // out, since a part of it has no envelope.
    bool addConstraint(const NumericConstraintPtr& constraint);

    // Adds the row f(x) <= cutoff for a minimization problem and f(x) >= cutoff for a maximization problem, so that
    // only points at least as good as the cutoff, e.g., the objective value of a known solution, are kept. Returns
    // false if the objective function is left out, since a part of it has no envelope.
    bool addObjectiveCutoff(const std::shared_ptr<ObjectiveFunction>& objective, double cutoff);

    // Gives the relaxation to the MIP solver, with a zero objective function
    bool build(IMIPSolver& solver) const;

    // A bound on the target column that holds for any dual values of the rows (Neumaier and Shcherbina), so that it is
    // valid also when the LP problem has not been solved accurately. The column bounds are valid bounds of the problem,
    // also those that the relaxation leaves out. The bound is computed with the dual values and their negations, since
    // the sign convention depends on the MIP solver.
    //
    // The bound adds each reduced cost times a bound of its column. A reduced cost that is only a rounding error, e.g.,
    // 1e-15, of a column without that bound gives no bound at all, and with a huge bound, e.g., 1e50, a useless one.
    // The dual values that are tiny compared with the largest one are therefore set to zero, and the others are
    // repaired: the dual value of a row with such a column is shifted so that the reduced cost becomes zero or gets the
    // sign that uses the other bound of the column. Any dual values give a valid bound, so this only makes it stronger.
    std::optional<double> getSafeBound(int target, bool isMinimize, const VectorDouble& duals,
        const VectorDouble& lowerBounds, const VectorDouble& upperBounds) const;

    // Valid bounds of the columns for the safe bounds: the current bounds of the variables, also those the relaxation
    // leaves out, and the bounds of the auxiliary columns over these, computed in the order the columns were created
    void getValidColumnBounds(const ProblemPtr& problem, VectorDouble& lowerBounds, VectorDouble& upperBounds) const;

    // The values of all columns at a point of the variables, from the definitions of the auxiliary columns, e.g., for
    // checking that the definition rows hold
    VectorDouble calculateColumnValues(const VectorDouble& point) const;

    // The bounds of a variable in the relaxation: an artificial bound is not a bound of the problem, and a
    // semi-variable can also be zero, so its relaxation is the interval hull including zero
    static double getRelaxationLowerBound(const VariablePtr& variable);
    static double getRelaxationUpperBound(const VariablePtr& variable);

    std::vector<Column> columns;
    std::vector<Row> rows;

    int numberOfEnvelopeRows = 0;
    int numberOfSkippedEnvelopeRows = 0;

    int numberOfLinearConstraints = 0;
    int numberOfQuadraticConstraints = 0;
    int numberOfNonlinearConstraints = 0;

    int numberOfProductColumns = 0;
    int numberOfFunctionColumns = 0;
    int numberOfLinearColumns = 0;
    int numberOfEnclosureColumns = 0;

private:
    // The univariate functions with envelopes. A square root is a power of 1/2, an inverse a power of -1, and a square
    // the product of a column with itself. The functions from Sin on have rows with fixed slopes, which are valid
    // without a known curvature.
    enum class Function
    {
        Exp,
        Log,
        Power,
        SignPower,
        Abs,
        Cosh,
        Sin,
        Cos,
        Tan,
        ArcSin,
        ArcCos,
        ArcTan,
        Sinh,
        Tanh,
        ErrorFunction // The normal distribution function, as ExpressionErrorFunction
    };

    // The value and the derivative of a function. A function that is not defined at a point gives a value that is not
    // finite, e.g., the logarithm of zero, and no envelope row is created there.
    static double getFunctionValue(Function function, double parameter, double x);
    static double getFunctionDerivative(Function function, double parameter, double x);

    // The points in [lower, upper] where the derivative of a function with rows with fixed slopes equals the slope,
    // or nothing if there are too many, e.g., for a periodic function over a large domain
    static std::optional<std::vector<double>> getCriticalPoints(
        Function function, double slope, double lower, double upper);

    // sum(terms) + constant, with the terms sorted by column and without zero coefficients once normalized
    struct LinearForm
    {
        std::vector<PairIndexValue> terms;
        double constant = 0.0;

        void normalize();
        bool operator==(const LinearForm& other) const;
    };

    struct LinearFormHash
    {
        size_t operator()(const LinearForm& form) const;
    };

    struct FunctionKey
    {
        Function function;
        int argument;
        double parameter;

        bool operator==(const FunctionKey& other) const;
    };

    struct FunctionKeyHash
    {
        size_t operator()(const FunctionKey& key) const;
    };

    // How an auxiliary column is defined from other columns, which were all created before it
    struct Definition
    {
        enum class Kind
        {
            Variable,
            Linear,
            Product,
            Function,
            Enclosure
        };

        Kind kind = Kind::Variable;
        int first = -1;
        int second = -1;
        Function function = Function::Exp;
        double parameter = 0.0;
        int linearForm = -1;

        // The subexpression of an enclosure, whose interval over the bounds of the variables bounds the column
        NonlinearExpressionPtr expression;
    };

    // The safe bound for the given dual values of the rows, see getSafeBound. The dual value of a row whose side for
    // its sign is missing is set to zero, and the reduced costs of the columns are returned.
    std::optional<double> calculateSafeBound(int target, bool isMinimize, VectorDouble& rowDuals,
        const VectorDouble& lowerBounds, const VectorDouble& upperBounds, VectorDouble& reducedCosts) const;

    // Shifts the dual values of rows with columns whose reduced cost multiplies a missing or huge bound, see
    // getSafeBound. Returns false if no dual value was changed.
    bool repairDuals(bool isMinimize, VectorDouble& rowDuals, VectorDouble& reducedCosts,
        const VectorDouble& lowerBounds, const VectorDouble& upperBounds,
        const std::vector<std::vector<PairIndexValue>>& columnRows) const;

    // The linear form of a function with linear, quadratic, monomial and signomial terms and a nonlinear expression,
    // or nothing if a part of it has no envelope
    std::optional<LinearForm> getFunctionForm(const LinearTerms& linearTerms, const QuadraticTerms* quadraticTerms,
        const MonomialTerms* monomialTerms, const SignomialTerms* signomialTerms,
        const NonlinearExpressionPtr& nonlinearExpression);

    // Adds lowerBound <= terms + constant <= upperBound
    void addRow(const std::string& name, std::vector<PairIndexValue> terms, double constant, double lower, double upper,
        bool isDefinition);

    // Adds an envelope row, unless its coefficients differ too much, after moving terms with small contributions to
    // the sides
    void addEnvelopeRow(const std::string& name, std::vector<PairIndexValue> terms, double lower, double upper);

    // The linear form of an expression, with auxiliary columns for its nonlinear parts, or nothing if the expression
    // itself has no envelope. A subexpression without an envelope gets an enclosure column.
    std::optional<LinearForm> getLinearForm(const NonlinearExpressionPtr& expression);

    // The linear form of an expression, or its enclosure column if it has no envelope, or nothing if its enclosure
    // cannot be calculated either
    std::optional<LinearForm> getRelaxedLinearForm(const NonlinearExpressionPtr& expression);

    // The column of an expression that is only bounded by its interval enclosure, or nothing if the enclosure cannot
    // be calculated, e.g., for the logarithm of a variable without positive values
    std::optional<int> getEnclosureColumn(const NonlinearExpressionPtr& expression);

    // The interval enclosure of an expression over the given bounds of the variables, or nothing if it cannot be
    // calculated
    std::optional<std::pair<double, double>> getEnclosureBounds(const NonlinearExpressionPtr& expression,
        const VectorDouble& lowerBounds, const VectorDouble& upperBounds) const;

    // The linear form of the product of two linear forms
    std::optional<LinearForm> multiply(const LinearForm& first, const LinearForm& second);

    // The linear form of a constant power of a linear form
    std::optional<LinearForm> getPower(const LinearForm& base, double power);

    // The column that equals a linear form, which is a new column with a defining row unless the form is one column
    int getColumn(const LinearForm& form);

    // The column of the product of two columns, or of the square of a column
    int getProductColumn(int first, int second);

    // The column of a univariate function of a column, or nothing if the function has no envelope over the bounds of
    // the column, e.g., the logarithm of a column without positive values
    std::optional<int> getFunctionColumn(Function function, int argument, double parameter);

    // Adds the rows z >= s*x + min(f(x) - s*x) and z <= s*x + max(f(x) - s*x) over [lower, upper] for the slopes of
    // the tangents at the bounds and the midpoint and of the secant. These are valid for any curvature, and for a
    // convex or concave part of a function they are its tangents and secant.
    void addFixedSlopeRows(
        const std::string& name, Function function, int column, int argument, double lower, double upper);

    // Adds the rows of the convex and concave envelopes of an odd power, e.g., x^3, or a sign power with an exponent
    // above one over a domain that contains zero, where the function is neither convex nor concave. The underestimator
    // needs a finite lower bound and the overestimator a finite upper bound.
    void addOddPowerRows(const std::string& name, Function function, double parameter, int column, int argument,
        double lower, double upper);

    // The bounds of a product, function or linear form over the given column bounds
    static std::pair<double, double> getProductBounds(double xL, double xU, double yL, double yU, bool isSquare);
    static std::optional<std::pair<double, double>> getFunctionBounds(
        Function function, double parameter, double lower, double upper);
    std::pair<double, double> getLinearFormBounds(
        const LinearForm& form, const VectorDouble& lowerBounds, const VectorDouble& upperBounds) const;

    std::vector<Definition> definitions;
    std::vector<LinearForm> linearForms;

    std::unordered_map<std::uint64_t, int> productColumns;
    std::unordered_map<FunctionKey, int, FunctionKeyHash> functionColumns;
    std::unordered_map<LinearForm, int, LinearFormHash> linearColumns;
    std::unordered_map<const NonlinearExpression*, int> enclosureColumns;

    // The number of variables of the problem, which are the first columns
    size_t numberOfVariables = 0;
};

} // namespace SHOT
