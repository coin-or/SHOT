/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>

#include "../Model/AuxiliaryVariables.h"
#include "../Model/Constraints.h"
#include "../Model/NonlinearExpressions.h"
#include "../Model/Problem.h"
#include "../Model/Terms.h"
#include "../Model/Variables.h"

namespace SHOT
{
struct Reformulation
{
    LinearConstraints linearConstraints;
    QuadraticConstraints quadraticConstraints;
    NonlinearConstraint nonlinearConstraint;

    AuxiliaryVariables reformulationVariables;
};

class TaskReformulateProblem : public TaskBase
{
public:
    TaskReformulateProblem(EnvironmentPtr envPtr, VectorDouble startingPoint = { });
    ~TaskReformulateProblem() override;

    void run() override;
    std::string getType() override;

private:
    bool useConvexQuadraticConstraints = false;
    bool useNonconvexQuadraticConstraints = false;

    // If the constraint is convex in SHOT with respect to the
    // Model.Convexity.Quadratics.EigenValueTolerance, but the MIP solver does not support such a tolerance
    // (Cplex)
    bool useConvexQuadraticConstraintsWithinTolerance = false;

    bool useConvexQuadraticObjective = false;
    bool useNonconvexQuadraticObjective = false;

    // Whether a second-order cone constraint is rewritten as a convex Euclidean norm constraint
    bool useSecondOrderConeReformulation = true;

    // Whether the binary products of a sum of monomials are factored before they are linearized
    bool factorBinaryProducts = false;

    bool extractQuadraticTermsFromNonconvexExpressions = false;
    bool extractQuadraticTermsFromConvexExpressions = false;

    int maxBilinearIntegerReformulationDomain = 2;

    // Model.Reformulation.NonlinearExpressions.ExtractLinearArguments
    ES_NonlinearArgumentExtraction argumentExtraction = ES_NonlinearArgumentExtraction::None;

    // Model.Reformulation.NonlinearExpressions.ExtractQuadraticArguments, if the MIP solver supports nonconvex
    // quadratic constraints
    bool extractQuadraticArguments = false;

    // Whether a variable of the source or reformulated problem has an artificial bound in the source problem
    bool hasArtificialBound(int variableIndex);

    // Whether an integer variable in a bilinear term can be discretized: it must have bounds, not the artificial ones
    // from Model.Variables.Integer, and their difference must be less than
    // Model.Reformulation.Bilinear.IntegerFormulation.MaxDomain
    bool isDiscretizableInBilinearTerm(const VariablePtr& variable);

    // An explicit Yes for integer-bilinear reformulation takes precedence over default native quadratic retention.
    bool requiresIntegerBilinearReformulation(const QuadraticTerms& terms);

    // Keep a product in its original expression if its binary/integer linearization would require an unsafe big-M.
    bool hasSafeBilinearLinearizationBounds(const VariablePtr& firstVariable, const VariablePtr& secondVariable);
    std::set<std::pair<int, int>> unsafeBilinearLinearizations;

    // The bilinear terms, as pairs of variable indexes, whose integer variables are not discretized because of their
    // bounds or Model.Reformulation.Bilinear.IntegerFormulation.MaxDomain
    std::set<std::pair<int, int>> nonDiscretizedIntegerBilinearTerms;
    void noteNonDiscretizedIntegerBilinearTerm(const VariablePtr& firstVariable, const VariablePtr& secondVariable);

    // Tells about the bilinear terms that are not discretized, and warns about the nonconvex auxiliary constraints of
    // bilinear terms when the problem is assumed to be convex
    void reportBilinearReformulations();

    bool useIntegerBilinearTermReformulation = false; // integer term i1*i2 or i1*x2

    // Model.Reformulation.Complementarity.Formulation and MaximumBigM, and whether the MIP solver supports SOS1
    ES_ComplementarityFormulation complementarityFormulation = ES_ComplementarityFormulation::None;
    double maximumComplementarityBigM = 0.0;
    bool useComplementaritySOS1 = false;

    // The pairs of continuous variables whose products a constraint forces to zero: x * y = 0, or a sum of products
    // c * x * y without other terms whose signs, given by the bounds, are the same, with the side of the constraint
    // that bounds them at zero. Nothing if the constraint is not of this kind.
    std::optional<std::vector<std::pair<VariablePtr, VariablePtr>>> getComplementarityPairs(
        const NumericConstraintPtr& constraint);

    // Replaces the constraint with a binary formulation or a SOS1 constraint for each pair. Returns false, and counts
    // the constraint, if a pair can be given neither, e.g., without bounds for the binary formulation.
    bool reformulateComplementarityConstraint(const std::vector<std::pair<VariablePtr, VariablePtr>>& pairs);

    // Whether the bounds of a variable can be big-M values of a binary formulation: each nonzero bound must be finite,
    // not an artificial bound, and at most the maximum in absolute value
    bool hasBigMBounds(const VariablePtr& variable, double maximum);

    // Adds xL * b <= x <= xU * b and yL * (1 - b) <= y <= yU * (1 - b) with a binary b
    void addComplementarityBinary(const VariablePtr& first, const VariablePtr& second);

    // Adds the SOS1 constraint {x, y}
    void addComplementaritySOS1(const VariablePtr& first, const VariablePtr& second);

    // Replaces a special ordered set of type 1 with a binary b for each variable that is not fixed at zero, with
    // xL * b <= x <= xU * b and a sum of the binaries of at most one; a binary variable is its own binary. Returns
    // false, and tells why, if a variable has no bounds for this.
    bool reformulateSpecialOrderedSet1(const SpecialOrderedSetPtr& set, int setIndex);

    // The reformulated complementarity pairs, by the indexes of their variables, so that a pair in several
    // constraints is reformulated once
    std::set<std::pair<int, int>> complementarityPairs;

    // The complementarity constraints that are not reformulated since a pair can be given neither formulation
    int numberOfNonReformulatedComplementarityConstraints = 0;

    void reformulateObjectiveFunction();
    void createEpigraphConstraint();

    NumericConstraints reformulateConstraint(NumericConstraintPtr constraint);

    // Constraints that are added to the reformulated problem after all the other ones
    NonlinearConstraints deferredConstraints;

    // Whether the constraint is L <= f(x) <= U with both bounds, where f is not linear
    bool isNonlinearWithBothBounds(const NumericConstraintPtr& constraint);

    // Reformulates all constraints of the original problem
    void reformulateConstraints();

    // Reformulates the lower side -f(x) <= -L of a constraint of the original problem, and adds it to the problem
    void reformulateLowerSide(const NumericConstraintPtr& constraint, std::set<std::string>& usedNames);

    // Rewrites a constraint identified as a second-order cone, which has a convex feasible set but possibly a nonconvex
    // function, as a constraint with a convex Euclidean norm, so that its cuts are valid
    NumericConstraintPtr reformulateSecondOrderCone(
        const NumericConstraintPtr& constraint, const SecondOrderCone& cone);

    // Copies a nonlinear constraint whose function convexity is specified by the user without reformulating it, since
    // the convexity of the parts of the function, e.g., of the auxiliary constraints from partitioning it, is not known
    NumericConstraintPtr copyConstraintWithUserSpecifiedConvexity(const NumericConstraintPtr& constraint);

    // Copies an objective function whose convexity is specified by the user without reformulating it, for the same
    // reason. It is regarded as nonlinear, and minimized.
    void copyObjectiveFunctionWithUserSpecifiedConvexity();

    template <class T> void copyLinearTermsToConstraint(
        const LinearTerms& terms, T destination, bool reversedSigns = false);

    template <class T>
    void copyQuadraticTermsToConstraint(const QuadraticTerms& terms, T destination, bool reversedSigns = false);

    template <class T>
    void copyMonomialTermsToConstraint(const MonomialTerms& terms, T destination, bool reversedSigns = false);

    template <class T>
    void copySignomialTermsToConstraint(const SignomialTerms& terms, T destination, bool reversedSigns = false);

    template <class T>
    void copyLinearTermsToObjectiveFunction(const LinearTerms& terms, T destination, bool reversedSigns = false);

    template <class T>
    void copyQuadraticTermsToObjectiveFunction(const QuadraticTerms& terms, T destination, bool reversedSigns = false);

    // Quadratic terms in the sum are partitioned with partitionQuadraticTermsStrategy, i.e., the
    // PartitionQuadraticTerms setting of the constraint or objective function. isObjective selects the corresponding
    // native quadratic support, which determines whether the default partitioning can be skipped.
    LinearTerms partitionNonlinearSum(const std::shared_ptr<ExpressionSum>& source, bool reversedSigns,
        ES_PartitionNonlinearSums partitionQuadraticTermsStrategy, bool isObjective);
    LinearTerms partitionMonomialTerms(const MonomialTerms& sourceTerms, bool reversedSigns);
    LinearTerms partitionSignomialTerms(const SignomialTerms& sourceTerms, bool reversedSigns);

    LinearTerms partitionNonlinearBinaryProduct(const std::shared_ptr<ExpressionSum> source, bool reversedSigns);

    // Returns the linear terms and the quadratic terms replacing the terms, and a constant from fixed variables
    std::tuple<LinearTerms, QuadraticTerms, double> reformulateAndPartitionQuadraticSum(QuadraticTerms& quadraticTerms,
        bool reversedSigns, ES_PartitionNonlinearSums partitionStrategy, bool isObjective);
    std::tuple<LinearTerms, MonomialTerms> reformulateMonomialSum(
        const MonomialTerms& monomialTerms, bool reversedSigns);

    // The largest number of variables in quadratic terms that are given an eigenvalue decomposition
    static constexpr size_t maximumSizeForEigenvalueDecomposition = 2000;

    // The elements of a decomposition component, relative to its largest one, below which they are round-off errors
    // and left out. The dense eigenvectors have many such elements, and they make Clp's presolve declare a feasible
    // dual problem infeasible.
    static constexpr double decompositionCoefficientTolerance = 1e-12;

    // A copy of the terms with their signs reversed, with the matrix used by the decompositions
    QuadraticTerms createNegatedQuadraticTerms(const QuadraticTerms& quadraticTerms);

    // The terms replacing the quadratic terms, or none if the decomposition could not be calculated. With
    // squareTerms, the components y^2 are added to it as square terms, and only the components of binary variables
    // are returned as linear terms; otherwise, the components are replaced by auxiliary variables w >= y^2.
    std::optional<LinearTerms> doEigenvalueDecomposition(
        QuadraticTerms& quadraticTerms, std::shared_ptr<QuadraticTerms> squareTerms = nullptr);
    std::optional<LinearTerms> doLDLDecomposition(
        QuadraticTerms& quadraticTerms, std::shared_ptr<QuadraticTerms> squareTerms = nullptr);

    // Adds the term value * y^2 of a decomposition with y given by the linear terms, as a square term to squareTerms if
    // it is given and otherwise as a linear term of an auxiliary variable w >= y^2
    void addDecompositionComponent(const LinearTerms& componentTerms, double value,
        E_AuxiliaryVariableType auxVariableType, const std::string& name, std::vector<LinearTermPtr>& resultTerms,
        std::shared_ptr<QuadraticTerms> squareTerms = nullptr);

    NonlinearExpressionPtr reformulateNonlinearExpression(NonlinearExpressionPtr source);
    NonlinearExpressionPtr reformulateNonlinearExpression(std::shared_ptr<ExpressionAbs> source);
    NonlinearExpressionPtr reformulateNonlinearExpression(std::shared_ptr<ExpressionSquare> source);
    NonlinearExpressionPtr reformulateNonlinearExpression(std::shared_ptr<ExpressionProduct> source);

    // Replaces a linear argument a^T x + b of a nonlinear operator by an auxiliary variable w and adds the equality
    // constraint w = a^T x + b, or a quadratic argument q(x) by w and w = q(x) if extractQuadraticArguments is set.
    // An argument that is not extracted is returned as it is. isProductFactor is set for the factors of a product
    // and the numerator of a division. The argument is not extracted if allowExtraction is not set.
    NonlinearExpressionPtr extractArgument(
        NonlinearExpressionPtr argument, bool isProductFactor, bool allowExtraction = true);

    // Whether an argument of the expression may be extracted without losing the convexity or concavity of the
    // expression. A quadratic argument may not, since the quadratic equality constraint of its auxiliary variable is
    // nonconvex, and neither may a linear argument whose variables are also in another operand, e.g., x in x/(1 + x).
    // Called before the argument is reformulated.
    bool allowsArgumentExtraction(const NonlinearExpressionPtr& expression, const NonlinearExpressionPtr& argument);

    // Applies extractArgument to the factors of a product, unless the product is linear
    NonlinearExpressionPtr extractProductFactors(NonlinearExpressionPtr source);

    // The auxiliary variables w of the extracted arguments, found by a key of the polynomial
    std::map<std::string, AuxiliaryVariablePtr> argumentAuxVariables;

    std::pair<AuxiliaryVariablePtr, bool> getSquareAuxiliaryVariable(
        VariablePtr firstVariable, double coefficient, E_AuxiliaryVariableType auxVariableType);

    std::pair<AuxiliaryVariablePtr, bool> getBilinearAuxiliaryVariable(
        VariablePtr firstVariable, VariablePtr secondVariable);

    std::pair<AuxiliaryVariablePtr, bool> getAbsoluteValueAuxiliaryVariable(std::shared_ptr<ExpressionAbs> source);

    // The argument f of an absolute value, its auxiliary variable w and the constraints f - w <= 0 and -f - w <= 0
    struct AbsoluteValueDefinition
    {
        AuxiliaryVariablePtr variable;
        LinearTerms linearTerms;
        QuadraticTerms quadraticTerms;
        MonomialTerms monomialTerms;
        SignomialTerms signomialTerms;
        NonlinearExpressionPtr nonlinearExpression;
        double constant = 0.0;
        Interval argumentBounds;
        std::vector<NumericConstraintPtr> definingConstraints;
    };

    std::vector<AbsoluteValueDefinition> absoluteValueDefinitions;

    // The constraint argumentSign * f + variableCoefficient * w + binaryCoefficient * z <= valueRHS
    NumericConstraintPtr createAbsoluteValueConstraint(const std::string& name,
        const AbsoluteValueDefinition& definition, double argumentSign, double variableCoefficient,
        VariablePtr binaryVariable, double binaryCoefficient, double valueRHS);

    // Whether every occurrence of w outside its defining constraints has it bounded from above by the optimum
    bool isAbsoluteValueBoundedFromAbove(const AbsoluteValueDefinition& definition);

    // The results of isAbsoluteValueBoundedFromAbove by the index of w, since an absolute value in the argument of
    // another depends on the result for that one. Cleared when the upper bounds are added.
    std::map<int, bool> absoluteValueBoundedFromAbove;

    // The coefficient of the variable in the constraint or objective, if it occurs, which is NaN if it occurs in a
    // nonlinear term
    std::optional<double> getLinearCoefficientOfVariable(const NumericConstraintPtr& constraint, int index);
    std::optional<double> getLinearCoefficientOfVariableInObjective(int index);

    // Adds w <= |f| for the absolute values that are not bounded from above
    void addUpperBoundsOfAbsoluteValues();

    void createSquareReformulations();
    void createBilinearReformulations();

    void reformulateSquareTerm(VariablePtr variable, AuxiliaryVariablePtr auxVariable, double coefficient = 1.0);

    void reformulateBinaryBilinearTerm(
        VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable);
    void reformulateBinaryContinuousBilinearTerm(
        VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable);
    void reformulateIntegerBilinearTerm(
        VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable);
    void reformulateRealBilinearTerm(
        VariablePtr firstVariable, VariablePtr secondVariable, AuxiliaryVariablePtr auxVariable);

    void addBilinearMcCormickEnvelope(VariablePtr auxVariable, VariablePtr firstVariable, VariablePtr secondVariable);

    std::optional<QuadraticTermPtr> reformulateProductToQuadraticTerm(std::shared_ptr<ExpressionProduct> product);
    std::optional<MonomialTermPtr> reformulateProductToMonomialTerm(std::shared_ptr<ExpressionProduct> product);

    int auxVariableCounter = 0;
    int auxConstraintCounter = 0;

    std::map<VariablePtr, Variables, VariableIndexComparator> integerAuxiliaryBinaryVariables;

    std::map<std::pair<VariablePtr, double>, AuxiliaryVariablePtr, VariableIndexComparator> squareAuxVariables;
    std::map<int, int> squareAuxVariableCounts; // The number of square auxiliary variables of each variable

    struct BilinearKeyHash
    {
        size_t operator()(const std::pair<int, int>& key) const noexcept
        {
            size_t hash = std::hash<int> { }(key.first);
            return hash * 1315423911U + std::hash<int> { }(key.second);
        }
    };

    std::unordered_map<std::pair<int, int>, AuxiliaryVariablePtr, BilinearKeyHash> bilinearAuxVariables;

    std::map<std::string, AuxiliaryVariablePtr> absoluteExpressionsAuxVariables;

    // The auxiliary variables w >= f(x) or w >= -f(x) of the partitioned terms, found by whether the sign is positive
    // and a key of the term built from the indexes of its variables
    std::map<std::pair<bool, std::string>, AuxiliaryVariablePtr> nonlinearExpressionAuxVariables;
    std::map<std::pair<bool, std::vector<int>>, AuxiliaryVariablePtr> monomialAuxVariables;
    std::map<std::pair<bool, std::vector<std::pair<int, double>>>, AuxiliaryVariablePtr> signomialAuxVariables;

    struct BinaryMonomialKeyHash
    {
        size_t operator()(const std::vector<int>& indexes) const noexcept
        {
            size_t hash = indexes.size();
            for(int index : indexes)
                hash = hash * 1315423911U + std::hash<int> { }(index);
            return hash;
        }
    };

    // The auxiliary variables w = b1 * ... * bn of the products of binary variables, found by the variable indexes
    std::unordered_map<std::vector<int>, AuxiliaryVariablePtr, BinaryMonomialKeyHash> binaryMonomialAuxVariables;

    // A product of distinct binary variables, given by their sorted indexes, and its coefficient
    using BinaryProduct = std::pair<std::vector<int>, double>;

    // A sum of binary products with the common binaries factored out. The plan has the binaries, the products that
    // share no binary, and the products of a binary and a multiple of a factored sum; the linear form is only created
    // if it is used.
    struct FactoredBinarySum
    {
        int id = 0;
        double constant = 0.0;
        std::vector<std::pair<int, double>> binaries;
        std::vector<BinaryProduct> monomials;
        std::vector<std::tuple<int, std::shared_ptr<FactoredBinarySum>, double>> products;

        // The linear form: a combination of binaries and of auxiliary variables of products, and its bounds
        bool isCreated = false;
        std::vector<std::pair<double, VariablePtr>> terms;
        double lowerBound = 0.0;
        double upperBound = 0.0;
    };

    struct BinaryProductSumKeyHash
    {
        size_t operator()(const std::vector<BinaryProduct>& products) const noexcept
        {
            size_t hash = products.size();

            for(const auto& [indexes, coefficient] : products)
            {
                hash = hash * 1315423911U + BinaryMonomialKeyHash { }(indexes);
                hash = hash * 1315423911U + std::hash<double> { }(coefficient);
            }

            return hash;
        }
    };

    // The factored sums, found by their products, so that equal sums in different products or constraints are shared
    std::unordered_map<std::vector<BinaryProduct>, std::shared_ptr<FactoredBinarySum>, BinaryProductSumKeyHash>
        factoredBinarySums;

    int factoredBinarySumCounter = 0;

    // The auxiliary variables w = b * s of a binary b and a factored sum s, found by the index of b and the id of s
    std::map<std::pair<int, int>, AuxiliaryVariablePtr> factoredBinaryProductAuxVariables;

    // Plans to factor the binary that is in most products out of them, recursively, until no binary is in two
    // products. The sum is a multiple of the returned plan, whose first coefficient is positive, so that equal sums
    // and sums of opposite sign share one plan.
    std::pair<double, std::shared_ptr<FactoredBinarySum>> planBinaryProductFactoring(
        std::vector<BinaryProduct> products);

    // The number of nonzeros in the rows that the plan adds, without the sums, products and monomials already counted
    // or created
    size_t getFactoredBinarySumSize(const std::shared_ptr<FactoredBinarySum>& sum, std::set<int>& countedSums,
        std::set<std::pair<int, int>>& countedProducts, std::set<std::vector<int>>& countedMonomials);

    // Creates the linear form of a planned sum, with the auxiliary variables of its products
    void createFactoredBinarySum(const std::shared_ptr<FactoredBinarySum>& sum);

    // The auxiliary variable w = b * s of a binary and a created factored sum
    AuxiliaryVariablePtr getFactoredBinaryProduct(int binaryIndex, const std::shared_ptr<FactoredBinarySum>& sum);

    // The auxiliary variable w = b1 * ... * bn of distinct binaries, with the linearization of the formulation Simple
    AuxiliaryVariablePtr getBinaryMonomialAuxiliaryVariable(const std::vector<int>& indexes);

    // The problem that is reformulated, i.e., the presolved problem
    ProblemPtr sourceProblem;

    ProblemPtr reformulatedProblem;
};
} // namespace SHOT
