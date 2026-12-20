/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Structs.h"
#include "Constraints.h"

#include <limits>
#include <optional>
#include <utility>
#include <string>
#include <vector>

namespace SHOT
{

// The changes presolve makes to a problem. A presolve task does not change the problem itself, but describes its
// changes as edits, which Problem::applyPresolveEdits() checks and applies. Rejecting a change then only means
// discarding its edit.
enum class E_PresolveEditType
{
    TightenVariableBounds, // lowerBound <= x_variableIndex <= upperBound
    RemoveConstraint, // the constraint is removed
    RemoveConstraintSide, // the side of the constraint is removed, and the constraint as well if it has no other side
    SetLinearCoefficient, // the coefficient of x_variableIndex in the linear terms of the constraint or the objective
    SubstituteVariable, // x_variableIndex = factor * x_representativeIndex + offset in all constraints and the
                        // objective, and the equality that defines it, if given, is removed
    FoldFixedVariable, // the fixed x_variableIndex is replaced by its value in the nonlinear terms of the functions
    TightenCoefficientAndSide, // the coefficient of x_variableIndex in the linear terms of the one-sided constraint
                               // and the value of the side change together, to a side that is not looser
    SubstituteDefinition, // the equality coefficient * x_variableIndex + h(y) = c defines x_variableIndex =
                          // (c - h(y)) / coefficient, which replaces it in the linear terms of all constraints and the
                          // objective, and the equality is removed. With the reduction class AllOptima, the side of a
                          // one-sided constraint is c, and x_variableIndex is only in it and in the objective, which
                          // it makes worse when moved away from the side.
    AddLinearConstraint, // the linear constraint lowerBound <= sum of the terms <= upperBound is added
    ReplaceDefinedExpression // the equality coefficient * x_variableIndex + q * h(y) = c, with h a single quadratic,
                             // monomial or signomial term or a nonlinear expression, defines h(y) = (c - coefficient
                             // * x_variableIndex) / q, which replaces h(y) where it occurs in the other constraints and
                             // the objective, and the equality is kept
};

// What an edit guarantees, and so where its results may be used:
// - Equivalent: the feasible set within the global bounds is unchanged, up to recovering the eliminated variables
// - AllOptima: feasible points are removed, but every optimal solution is kept
// - OneOptimum: at least one optimal solution is kept, and the optimal value is the same
// - Cutoff: it only holds for the points better than an objective cutoff
enum class E_PresolveReductionClass
{
    Equivalent,
    AllOptima,
    OneOptimum,
    Cutoff
};

enum class E_PresolveEditStatus
{
    NotApplied, // an edit after one that showed that the problem is infeasible
    Applied,
    Unchanged, // valid, but the problem already had it, e.g., a bound that is not tighter
    Rejected, // a precondition does not hold, e.g., the constraint has been removed or the variable eliminated
    Protected, // it would eliminate or change a variable or constraint that the user has protected
    Infeasible // it shows that the problem is infeasible, e.g., an empty bound
};

struct PresolveEdit
{
    E_PresolveEditType type = E_PresolveEditType::TightenVariableBounds;
    E_PresolveReductionClass reductionClass = E_PresolveReductionClass::Equivalent;

    // The variable, by its index, which does not change since variables are never removed
    int variableIndex = -1;

    // The constraint, by pointer, since the index of a constraint changes when one before it is removed. Without a
    // constraint, SetLinearCoefficient changes the objective.
    NumericConstraintPtr constraint;

    double lowerBound = std::numeric_limits<double>::lowest();
    double upperBound = std::numeric_limits<double>::max();

    E_ConstraintSide side = E_ConstraintSide::Upper;

    double coefficient = 0.0;

    // The new value of the side of TightenCoefficientAndSide
    double sideValue = 0.0;

    int representativeIndex = -1;
    double factor = 1.0;
    double offset = 0.0;

    // The terms of AddLinearConstraint, as the indexes of the variables and their coefficients, and its name
    std::vector<std::pair<int, double>> terms;
    std::string name;

    // Why the edit was made, for the debug output
    std::string reason;

    static PresolveEdit tightenVariableBounds(int variableIndex, double lowerBound, double upperBound,
        E_PresolveReductionClass reductionClass = E_PresolveReductionClass::Equivalent)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::TightenVariableBounds;
        edit.reductionClass = reductionClass;
        edit.variableIndex = variableIndex;
        edit.lowerBound = lowerBound;
        edit.upperBound = upperBound;
        return (edit);
    }

    static PresolveEdit removeConstraint(NumericConstraintPtr constraint)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::RemoveConstraint;
        edit.constraint = std::move(constraint);
        return (edit);
    }

    static PresolveEdit removeConstraintSide(NumericConstraintPtr constraint, E_ConstraintSide side)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::RemoveConstraintSide;
        edit.constraint = std::move(constraint);
        edit.side = side;
        return (edit);
    }

    // A constraint of nullptr is the objective function
    static PresolveEdit setLinearCoefficient(NumericConstraintPtr constraint, int variableIndex, double coefficient)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::SetLinearCoefficient;
        edit.constraint = std::move(constraint);
        edit.variableIndex = variableIndex;
        edit.coefficient = coefficient;
        return (edit);
    }

    // The variable keeps its linear terms, and its terms in a function that presolve does not change, e.g., one with
    // a part SHOT cannot read
    static PresolveEdit foldFixedVariable(int variableIndex)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::FoldFixedVariable;
        edit.variableIndex = variableIndex;
        return (edit);
    }

    // The task proves that the constraint is unchanged within the bounds of the variables; the edit only checks that
    // the side is not looser. A constraint gets at most one such edit in a call to applyPresolveEdits(), since the
    // edit replaces the side the task started from.
    static PresolveEdit tightenCoefficientAndSide(
        NumericConstraintPtr constraint, int variableIndex, double coefficient, E_ConstraintSide side, double sideValue)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::TightenCoefficientAndSide;
        edit.constraint = std::move(constraint);
        edit.variableIndex = variableIndex;
        edit.coefficient = coefficient;
        edit.side = side;
        edit.sideValue = sideValue;
        return (edit);
    }

    // The task proves that the values of (c - h(y)) / coefficient over the bounds of y are within the bounds of the
    // variable, and that the substitution is acceptable; the edit checks that the variable is only in linear terms.
    // Without a side, the constraint is an equality; with one, it is a one-sided constraint whose side the variable is
    // moved onto, which only keeps the optimal solutions.
    static PresolveEdit substituteDefinition(int variableIndex, NumericConstraintPtr definingConstraint,
        double coefficient, std::optional<E_ConstraintSide> side = std::nullopt)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::SubstituteDefinition;
        edit.constraint = std::move(definingConstraint);
        edit.variableIndex = variableIndex;
        edit.coefficient = coefficient;

        if(side)
        {
            edit.side = *side;
            edit.reductionClass = E_PresolveReductionClass::AllOptima;
        }

        return (edit);
    }

    // A constraint that holds for every feasible point, or, with another reduction class, for the optimal solutions it
    // keeps. Infinite values of the sides are the largest double.
    static PresolveEdit addLinearConstraint(std::vector<std::pair<int, double>> terms, double lowerBound,
        double upperBound, std::string name,
        E_PresolveReductionClass reductionClass = E_PresolveReductionClass::Equivalent)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::AddLinearConstraint;
        edit.reductionClass = reductionClass;
        edit.terms = std::move(terms);
        edit.lowerBound = lowerBound;
        edit.upperBound = upperBound;
        edit.name = std::move(name);
        return (edit);
    }

    // The edit finds the occurrences of the expression of the definition itself, and replaces them in the functions
    // that are not convex, except quadratic terms in a convex or concave quadratic form, so that no convex structure
    // is lost
    static PresolveEdit replaceDefinedExpression(int variableIndex, NumericConstraintPtr definingConstraint)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::ReplaceDefinedExpression;
        edit.constraint = std::move(definingConstraint);
        edit.variableIndex = variableIndex;
        return (edit);
    }

    // The defining constraint is removed only if the substitution is applied
    static PresolveEdit substituteVariable(int variableIndex, int representativeIndex, double factor, double offset,
        NumericConstraintPtr definingConstraint = nullptr)
    {
        PresolveEdit edit;
        edit.type = E_PresolveEditType::SubstituteVariable;
        edit.constraint = std::move(definingConstraint);
        edit.variableIndex = variableIndex;
        edit.representativeIndex = representativeIndex;
        edit.factor = factor;
        edit.offset = offset;
        return (edit);
    }
};

using PresolveEdits = std::vector<PresolveEdit>;

// A variable eliminated by presolve: x_variableIndex = factor * x_representativeIndex + offset, or, with a definition,
// x_variableIndex = (value - h(x)) / factor, where the removed equality is factor * x_variableIndex + h(x) = value, or
// value is the side of the removed one-sided constraint
struct PresolveSubstitution
{
    int variableIndex = -1;
    int representativeIndex = -1;
    double factor = 1.0;
    double offset = 0.0;

    NumericConstraintPtr definition;
    double value = 0.0;

    inline bool isAffine() const { return (!definition); }
};

// What Problem::applyPresolveEdits() has done, with the status of each edit in the order given
struct PresolveEditResult
{
    std::vector<E_PresolveEditStatus> statuses;

    int numberOfAppliedEdits = 0;
    int numberOfRejectedEdits = 0;

    // The edits not applied since they would change a protected variable or constraint
    int numberOfProtectedEdits = 0;

    // The variables whose bounds were tightened by bound edits or by a substitution, counted once each
    int numberOfTightenedVariables = 0;

    int numberOfRemovedConstraints = 0;
    int numberOfRemovedConstraintSides = 0;
    int numberOfChangedCoefficients = 0;
    int numberOfSubstitutedVariables = 0;
    int numberOfAddedConstraints = 0;

    // The occurrences of defined expressions replaced by their variables
    int numberOfReplacedExpressions = 0;

    // The fixed variables whose nonlinear terms were folded, and the functions changed by it
    int numberOfFoldedVariables = 0;
    int numberOfFoldedFunctions = 0;

    bool isInfeasible = false;
};

// The name of the reduction class, e.g., "all optima"
std::string getPresolveReductionClassName(E_PresolveReductionClass reductionClass);

// The reason of an edit with its reduction class, e.g., the cause of the bound changes it makes in the bound change log
std::string describePresolveEditCause(const PresolveEdit& edit);

} // namespace SHOT
