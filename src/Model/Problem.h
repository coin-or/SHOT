
/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Structs.h"
#include "../Environment.h"
#include "../Timer.h"

#include "Variables.h"
#include "AuxiliaryVariables.h"
#include "ObjectiveFunction.h"
#include "Constraints.h"
#include "PresolveEdit.h"

#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "CppAD.h"

namespace SHOT
{

struct ProblemProperties
{
    bool isValid = false; // Whether the values here are valid anymore

    E_ProblemConvexity convexity = E_ProblemConvexity::NotSet;

    bool isNonlinear = false;
    bool isDiscrete = false;

    bool isMINLPProblem = false;
    bool isNLPProblem = false;
    bool isMIQPProblem = false;
    bool isQPProblem = false;
    bool isMIQCQPProblem = false;
    bool isQCQPProblem = false;
    bool isMILPProblem = false;
    bool isLPProblem = false;

    int numberOfVariables = 0;
    int numberOfRealVariables = 0;
    int numberOfDiscreteVariables = 0; // Binary and integer variables
    int numberOfBinaryVariables = 0;
    int numberOfIntegerVariables = 0; // Not including binary or semiinteger variables
    int numberOfSemicontinuousVariables = 0;
    int numberOfSemiintegerVariables = 0;
    int numberOfNonlinearVariables = 0;
    int numberOfVariablesInNonlinearExpressions = 0;
    int numberOfAuxiliaryVariables = 0;

    int numberOfNumericConstraints = 0; // This include the linearizations in the POA step
    int numberOfLinearConstraints = 0; // This include the linearizations in the POA step
    int numberOfQuadraticConstraints = 0;
    int numberOfConvexQuadraticConstraints = 0;
    int numberOfNonconvexQuadraticConstraints = 0;
    int numberOfNonlinearConstraints = 0;
    int numberOfConvexNonlinearConstraints = 0;
    int numberOfNonconvexNonlinearConstraints = 0;
    int numberOfNonlinearExpressions = 0; // This includes a possible nonlinear objective

    // The constraints that are convex since the convexity of their functions has been specified by the user
    int numberOfUserSpecifiedConvexConstraints = 0;

    // Whether the objective function is convex when minimized, or concave when maximized, since its convexity has been
    // specified by the user
    bool isObjectiveConvexityUserSpecified = false;

    int numberOfSpecialOrderedSets = 0;

    int numberOfAddedLinearizations = 0; // In the initial POA step

    std::string name = "";
    std::string description = "";
    bool isReformulated = false; // True if this is the reformulated problem

    // The problem type and convexity, e.g., "MINLP, nonconvex"
    std::string getClassification() const;
};

struct SpecialOrderedSet
{
    E_SOSType type = E_SOSType::One;
    Variables variables;

    VectorDouble weights;

    SpecialOrderedSet() = default;

    SpecialOrderedSet(E_SOSType SOSType, Variables vars, VectorDouble w = { })
    {
        type = SOSType;
        variables = vars;
        weights = w;
    };

    void takeOwnership([[maybe_unused]] const ProblemPtr& owner) { };
};

using SpecialOrderedSetPtr = std::shared_ptr<SpecialOrderedSet>;
using SpecialOrderedSets = std::vector<SpecialOrderedSetPtr>;

class DllExport Problem : public std::enable_shared_from_this<Problem>
{
private:
    // Whether each variable, by its index, is in eliminatedVariables
    std::vector<char> eliminatedVariableFlags;

    bool variablesUpdated = false;
    bool constraintsUpdated = false;
    bool objectiveUpdated = false;
    bool isFinalized = false;

    std::shared_ptr<std::vector<std::pair<NumericConstraintPtr, Variables>>> constraintGradientSparsityPattern;
    std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> constraintsHessianSparsityPattern;
    std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> lagrangianHessianSparsityPattern;

    NonlinearConstraints constraintsWithNonlinearExpressions;

    void updateVariableBounds(); // This is called by updateVariables()
    void updateVariableBounds(size_t position);
    void updateVariables();
    void updateConstraints();
    void updateConvexity();

    // Marks the convexity of the terms for which it depends on the bounds of the variables as not calculated
    void invalidateConvexityFromBounds();

    void updateFactorableFunctions();

    // Restores the invariant that a constraint's index is its position in numericConstraints. Adding a
    // constraint already assigns it, but a reformulation may have removed one from the middle of the list.
    void renumberConstraints();

    // Replaces the quadratic and nonlinear constraints that presolve has left without quadratic, monomial and
    // signomial terms and nonlinear expression by linear constraints
    void convertConstraintsWithoutNonlinearTerms();

    bool verifyOwnership();

    ProblemPtr createCopy(
        EnvironmentPtr destinationEnv, bool integerRelaxed, bool convexityRelaxed, bool copyAuxiliary, bool isExact);

public:
    EnvironmentPtr env;

    Problem(EnvironmentPtr env);

    virtual ~Problem();

    inline bool hasBeenFinalized() const { return isFinalized; }

    ProblemProperties properties;
    std::string name = "";

    Variables allVariables;
    Variables realVariables;
    Variables binaryVariables;
    Variables integerVariables;
    Variables semicontinuousVariables;
    Variables semiintegerVariables;
    Variables nonlinearVariables; // All nonlinear variables, including in quadratic, signomial or monomial terms
    Variables nonlinearExpressionVariables; // Variables in general nonlinear expressions

    AuxiliaryVariables auxiliaryVariables;
    AuxiliaryVariablePtr auxiliaryObjectiveVariable; // This is not the same as one created in the dual problem

    VectorDouble variableLowerBounds;
    VectorDouble variableUpperBounds;
    IntervalVector variableBounds;

    ObjectiveFunctionPtr objectiveFunction;

    NumericConstraints numericConstraints;
    LinearConstraints linearConstraints;
    QuadraticConstraints quadraticConstraints;
    NonlinearConstraints nonlinearConstraints;

    SpecialOrderedSets specialOrderedSets;

    std::vector<CppAD::AD<double>> factorableFunctionVariables;
    std::vector<CppAD::AD<double>> factorableFunctions;
    CppAD::ADFun<double> ADFunctions;

    // Calculates the elements of the Jacobian of the nonlinear expressions given in subset, in the point of the
    // variables in nonlinear expressions. An element may be outside the sparsity pattern of the taped functions, e.g.,
    // for a variable that the expression no longer depends on, and is then zero.
    void calculateNonlinearJacobian(
        const std::vector<double>& point, CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>>& subset);

    void updateProperties();

    // This also updates the problem properties
    void finalize();

    void add(VariablePtr variable);
    void add(const Variables& variables);

    void add(AuxiliaryVariablePtr variable);
    void add(const AuxiliaryVariables& variables);

    void add(LinearConstraintPtr constraint);
    void add(QuadraticConstraintPtr constraint);
    void add(NonlinearConstraintPtr constraint);
    void add(NumericConstraintPtr constraint);

    void add(ObjectiveFunctionPtr objective);
    void add(LinearObjectiveFunctionPtr objective);
    void add(QuadraticObjectiveFunctionPtr objective);
    void add(NonlinearObjectiveFunctionPtr objective);

    void add(SpecialOrderedSetPtr orderedSet);

    template <class T> void add(std::vector<T> elements);

    VariablePtr getVariable(int variableIndex);

    // The variables at a bound that has replaced a missing bound when the problem was read, see
    // VariableProperties::hasArtificialLowerBound, in a point whose first values are the values of the variables
    std::vector<VariablePtr> getVariablesAtArtificialBounds(const VectorDouble& point);

    // Projects the values of the variables in a point, whose first values are the values of the variables, onto the
    // variable bounds. A MIP solver may return values slightly outside the bounds, within its feasibility tolerance,
    // and the bounds can be the domain of a nonlinear function, e.g., x >= 0 in x^(-1), outside of which the
    // constraints are evaluated wrongly
    void projectOntoVariableBounds(VectorDouble& point);

    // Whether a variable still has a bound that has replaced a missing bound when the problem was read
    bool hasArtificialBounds();
    ConstraintPtr getConstraint(int constraintIndex);

    double getVariableLowerBound(int variableIndex);
    double getVariableUpperBound(int variableIndex);

    VectorDouble getVariableLowerBounds();
    VectorDouble getVariableUpperBounds();

    const IntervalVector& getVariableBounds();

    AuxiliaryVariables getAuxiliaryVariablesOfType(E_AuxiliaryVariableType type);

    void setVariableLowerBound(int variableIndex, double bound);
    void setVariableUpperBound(int variableIndex, double bound);
    void setVariableBounds(int variableIndex, double lowerBound, double upperBound);

    // Updates the stored bound vectors after the bounds of a variable in the problem have been changed on the variable
    // itself, e.g. when they have been tightened
    void updateVariableBoundVectors(const Variable& variable);

    // In debug mode, writes a change of the bounds of the variable to bounds_changes.csv, if this is the original,
    // presolved or reformulated problem of the environment
    void recordBoundChange(const Variable& variable, double oldLowerBound, double oldUpperBound, double newLowerBound,
        double newUpperBound, E_BoundChangeKind kind);

    // original, presolved or reformulated for these problems of the environment, and empty for others, e.g., a copy
    // of a problem made for a subsolver. The original problem is also the presolved one when there is no presolved
    // copy.
    std::string getNameInBoundChangeLog() const;

    // Intersects the bounds of the original problem's variables with those of the same variables in this reformulated
    // problem, which come first in it, in the presolved problem and in the problem given by the user. Returns the
    // number of variables whose bounds changed in the problem given by the user.
    int copyTightenedBoundsToOriginalProblem();

    // Intersects the bounds of the variables of the destination with those of the same variables in this problem,
    // which has the variables of the destination first, e.g., when the destination is the original problem of this
    // presolved or reformulated problem. With copyFlags, a variable of the destination is also marked as tightened if
    // it is marked so here, and a bound it gets from here is artificial only if it is so here. Returns the number of
    // variables whose bounds changed in the destination.
    int copyTightenedBoundsTo(ProblemPtr destination, bool copyFlags) const;

    // As copyTightenedBoundsTo() with the flags, but with the bounds this problem had before presolve first gave it
    // bounds that only hold for some optimal solutions, e.g., a variable fixed at a bound where an optimal solution
    // has it. The bounds tightened after that can also follow from such bounds, so only the earlier ones hold for
    // every feasible point of the destination.
    int copyGlobalBoundsTo(ProblemPtr destination) const;

    // Whether presolve has given this problem bounds that only hold for some optimal solutions
    inline bool hasNonGlobalBounds() const { return (globalBounds.has_value()); }

    // The number of bounds that would have emptied the domain of a variable in this problem, which were not applied,
    // and of presolve edits that left a constraint that cannot be fulfilled
    int numberOfBoundContradictions = 0;

    // The first contradiction counted since presolve started, which it reports as the reason that the problem is
    // infeasible
    std::optional<BoundContradiction> firstBoundContradiction;

    // Counts a contradiction, and keeps it if it is the first one
    void addBoundContradiction(BoundContradiction contradiction);

    // Sets the number of contradictions back, e.g., after the trial bounds of probing, and forgets the first one if it
    // was counted after that
    void restoreNumberOfBoundContradictions(int number);

    // Gives the first contradiction, if it was counted after the number of contradictions was numberBefore, the
    // constraint and the reason, unless it already has them
    void setBoundContradictionContext(
        int numberBefore, const std::string& constraint, const std::string& reason = std::string());

    // Gives the first contradiction, if it was counted after the number of contradictions was numberBefore, the
    // presolve step that found it, unless it already has one
    void setBoundContradictionTechnique(int numberBefore, const std::string& technique);

    std::shared_ptr<std::vector<std::pair<NumericConstraintPtr, Variables>>> getConstraintsJacobianSparsityPattern();
    std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> getConstraintsHessianSparsityPattern();
    std::shared_ptr<std::vector<std::pair<VariablePtr, VariablePtr>>> getLagrangianHessianSparsityPattern();

    std::optional<NumericConstraintValue> getMostDeviatingNumericConstraint(const VectorDouble& point);
    std::optional<NumericConstraintValue> getMostDeviatingNonlinearOrQuadraticConstraint(const VectorDouble& point);
    std::optional<NumericConstraintValue> getMostDeviatingNonlinearConstraint(const VectorDouble& point);

    template <typename T>
    std::optional<NumericConstraintValue> getMostDeviatingNumericConstraint(
        const VectorDouble& point, const std::vector<T>& constraintSelection);

    template <typename T>
    std::optional<NumericConstraintValue> getMostDeviatingNumericConstraint(const VectorDouble& point,
        const std::vector<std::shared_ptr<T>>& constraintSelection, std::vector<T*>& activeConstraints);

    template <typename T>
    std::optional<NumericConstraintValue> getMostDeviatingNumericConstraint(const VectorDouble& point,
        const std::vector<std::shared_ptr<T>>& constraintSelection, std::vector<std::shared_ptr<T>>& activeConstraints);

    NumericConstraintValue getMaxNumericConstraintValue(
        const VectorDouble& point, const LinearConstraints& constraintSelection);
    NumericConstraintValue getMaxNumericConstraintValue(
        const VectorDouble& point, const QuadraticConstraints& constraintSelection);
    NumericConstraintValue getMaxNumericConstraintValue(
        const VectorDouble& point, const NonlinearConstraints& constraintSelection);
    NumericConstraintValue getMaxNumericConstraintValue(
        const VectorDouble& point, const NumericConstraints& constraintSelection);

    template <typename T>
    NumericConstraintValue getMaxNumericConstraintValue(
        const VectorDouble& point, const std::vector<T*>& constraintSelection, std::vector<T*>& activeConstraints);

    NumericConstraintValue getMaxNumericConstraintValue(const VectorDouble& point,
        const std::vector<NumericConstraint*>& constraintSelection, std::vector<NumericConstraint*>& activeConstraints);

    template <typename T>
    NumericConstraintValues getAllDeviatingConstraints(
        const VectorDouble& point, double tolerance, const std::vector<T>& constraintSelection);

    NumericConstraintValues getFractionOfDeviatingNonlinearConstraints(
        const VectorDouble& point, double tolerance, double fraction);

    virtual NumericConstraintValues getAllDeviatingNumericConstraints(const VectorDouble& point, double tolerance);

    virtual NumericConstraintValues getAllDeviatingLinearConstraints(const VectorDouble& point, double tolerance);
    virtual NumericConstraintValues getAllDeviatingQuadraticConstraints(const VectorDouble& point, double tolerance);

    virtual NumericConstraintValues getAllDeviatingNonlinearConstraints(const VectorDouble& point, double tolerance);

    virtual bool areLinearConstraintsFulfilled(const VectorDouble& point, double tolerance);

    virtual bool areQuadraticConstraintsFulfilled(const VectorDouble& point, double tolerance);

    virtual bool areNonlinearConstraintsFulfilled(const VectorDouble& point, double tolerance);

    virtual bool areNumericConstraintsFulfilled(const VectorDouble& point, double tolerance);

    virtual bool areIntegralityConstraintsFulfilled(const VectorDouble& point, double tolerance);

    virtual bool areSpecialOrderedSetsFulfilled(const VectorDouble& point, double tolerance);

    // The choice in each special ordered set of a point: the position of the variable with the largest absolute value
    // in a set of type 1, and of the first variable of the adjacent pair with the largest sum of absolute values in a
    // set of type 2. The other variables of a set are zero in a solution with the same choices.
    VectorInteger getSpecialOrderedSetChoices(const VectorDouble& point);

    // The indexes of the variables that are zero in a solution with the same choices in the special ordered sets as
    // the point. Discrete variables are left out, since they get their values from the point anyway.
    VectorInteger getSpecialOrderedSetZeroVariables(const VectorDouble& point);

    // Whether a special ordered set contains a variable that is not discrete, so that the discrete variables do not
    // determine the choices in the sets
    bool hasNondiscreteSpecialOrderedSetVariables();

    bool areVariableBoundsFulfilled(const VectorDouble& point, double tolerance);

    void saveProblemToFile(std::string filename);

    // Propagates the bounds of the variables through the constraint, which is one step of feasibility-based bound
    // tightening (FeasibilityBasedBoundTightening::run() in Presolve/FeasibilityBasedBoundTightening.h). The bounds are
    // tightened until the stopwatch of FeasibilityBasedBoundTightening::run() reaches timeEnd. It is a timer of its
    // own, since a timer shared with the caller would be stopped when the tightening ends.
    bool doFBBTOnConstraint(NumericConstraintPtr constraint, Timer& stopwatch, double timeEnd);

    void augmentAuxiliaryVariableValues(VectorDouble& point);

    friend std::ostream& operator<<(std::ostream& stream, const Problem& problem);

    ProblemPtr createCopy(EnvironmentPtr destinationEnv, bool integerRelaxed = false, bool convexityRelaxed = false,
        bool copyAuxiliary = false);

    // An exact copy in the same environment, which presolve changes instead of the problem given by the user. Unlike
    // createCopy(), it keeps the bounds as they are instead of limiting them with Model.Variables.*, and keeps the
    // flags of the variables, e.g., whether a bound is artificial or has been tightened.
    ProblemPtr createPresolveCopy();

    // The variables eliminated by presolve, in the order of elimination. An eliminated variable keeps its index, but no
    // constraint or the objective uses it. Added with addEliminatedVariable(), which also keeps isEliminated() fast.
    std::vector<PresolveSubstitution> eliminatedVariables;

    void addEliminatedVariable(const PresolveSubstitution& substitution);

    bool isEliminated(int variableIndex) const;

    inline bool hasEliminatedVariables() const { return (!eliminatedVariables.empty()); }

    // Presolve never eliminates a protected variable, but still tightens its bounds. Throws std::out_of_range for an
    // index that is not one of a variable.
    void setVariablePresolveProtected(int variableIndex, bool isProtected = true);

    // Gives the eliminated variables of a point, whose first values are those of the variables of this problem, their
    // values from the variables that replaced them, in the reverse order of elimination
    void recoverEliminatedVariables(VectorDouble& point) const;

    // The eliminated variable, by its index, whose definition the point violates the most, and the violation relative
    // to the size of the terms of the definition; an index of -1 if the point fulfils all definitions, e.g., after
    // recoverEliminatedVariables(). As there, a substitution beyond the end of the point is skipped.
    PairIndexValue getMaxEliminationViolation(const VectorDouble& point) const;

    // The bounds on the variable that replaced an eliminated variable, given bounds on the eliminated one, i.e., the
    // index of the representative and its bounds; for a variable that is not eliminated, or one eliminated by a
    // nonlinear definition, the variable and the bounds
    std::tuple<int, double, double> translateVariableBounds(
        int variableIndex, double lowerBound, double upperBound) const;

    // Replaces the variables eliminated by an affine substitution in a linear function sum(coefficients[i] *
    // x[indexes[i]]) + constant with the variables that replaced them, which keeps it linear. A variable eliminated by
    // a nonlinear definition is kept. Merges the coefficients of the same variable.
    void translateLinearFunction(std::vector<int>& indexes, VectorDouble& coefficients, double& constant) const;

    // Checks the edits in the order given and applies those whose preconditions hold, e.g., that a constraint has not
    // been removed or a variable not eliminated by an earlier edit. After an edit that shows that the problem is
    // infeasible, the rest are not applied. The problem is then updated once, as when it was finalized.
    PresolveEditResult applyPresolveEdits(const PresolveEdits& edits);

    // The bounds of the variables, whether they have been tightened and whether they are artificial, before presolve
    // first gave the problem bounds that only hold for some optimal solutions
    struct SavedVariableBounds
    {
        double lowerBound;
        double upperBound;
        bool hasLowerBoundBeenTightened;
        bool hasUpperBoundBeenTightened;
        bool hasArtificialLowerBound;
        bool hasArtificialUpperBound;
    };

    std::optional<std::vector<SavedVariableBounds>> globalBounds;

    // A hash of the bounds and the structure of the problem, i.e., the constraints, their sides and the number of
    // terms, to check that a presolve task that computes edits has not changed the problem itself
    size_t getStateHash() const;

    // Creates the constraint f(x) <= U (upper side) or -f(x) <= -L (lower side) from the constraint L <= f(x) <= U.
    // The source constraint, which can belong to another problem with the same variables, is not changed. The created
    // constraint uses the variables of this problem, but is not added to it.
    NumericConstraintPtr createConstraintSide(const NumericConstraintPtr& source, E_ConstraintSide side);
};

inline std::ostream& operator<<(std::ostream& stream, ProblemPtr problem)
{
    stream << *problem;
    return stream;
}

inline std::ostream& operator<<(std::ostream& stream, FactorableFunctionPtr function)
{
    stream << *function;
    return stream;
}

} // namespace SHOT
