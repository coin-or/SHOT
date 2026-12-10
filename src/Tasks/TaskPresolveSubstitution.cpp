/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveSubstitution.h"

#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/IntervalDerivatives.h"
#include "../Model/Problem.h"

#include <algorithm>
#include <cmath>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace SHOT
{

namespace
{
    // The number of nodes of an expression
    int getNumberOfNodes(const NonlinearExpressionPtr& expression)
    {
        if(!expression)
            return (0);

        if(auto node = std::dynamic_pointer_cast<ExpressionUnary>(expression))
            return (1 + getNumberOfNodes(node->child));

        if(auto node = std::dynamic_pointer_cast<ExpressionBinary>(expression))
            return (1 + getNumberOfNodes(node->firstChild) + getNumberOfNodes(node->secondChild));

        if(auto node = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
        {
            int number = 1;

            for(auto& child : node->children)
                number += getNumberOfNodes(child);

            return (number);
        }

        return (1);
    }

    // Whether a constraint or an objective function with this convexity of its function is convex
    bool isConvexConstraint(E_Convexity convexity)
    {
        return (convexity == E_Convexity::Linear || convexity == E_Convexity::Convex);
    }
} // namespace

TaskPresolveSubstitution::TaskPresolveSubstitution(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveSubstitution::~TaskPresolveSubstitution() = default;

void TaskPresolveSubstitution::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    buffer->step.type = E_PresolveStepType::Substitution;
    buffer->step.description = "Substitution";
    buffer->step.round = record->round;
    buffer->hasStep = true;

    double absoluteTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Absolute");
    double relativeTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Relative");
    double maxGrowth = env->settings->getSetting<double>("Presolve.Substitution.MaxGrowth");

    auto& objective = problem->objectiveFunction;

    // The variables in quadratic, monomial or signomial terms or nonlinear expressions, which are not substituted, and
    // the linear coefficients of each variable in the constraints and the objective, which is given as nullptr
    std::unordered_set<VariablePtr> nonlinearVariables;
    std::unordered_map<VariablePtr, std::vector<std::pair<NumericConstraintPtr, double>>> linearCoefficients;

    auto addVariables = [&](const NumericConstraintPtr& constraint, const LinearTerms* linearTerms,
                            const QuadraticTerms* quadraticTerms, const Variables* monomialVariables,
                            const Variables* signomialVariables, const Variables* expressionVariables)
    {
        if(linearTerms)
        {
            std::unordered_map<VariablePtr, double> coefficients;

            for(auto& T : *linearTerms)
                coefficients[T->variable] += T->coefficient;

            for(auto& [V, coefficient] : coefficients)
            {
                if(coefficient != 0.0)
                    linearCoefficients[V].emplace_back(constraint, coefficient);
            }
        }

        if(quadraticTerms)
        {
            for(auto& T : *quadraticTerms)
            {
                nonlinearVariables.insert(T->firstVariable);
                nonlinearVariables.insert(T->secondVariable);
            }
        }

        for(auto variables : { monomialVariables, signomialVariables, expressionVariables })
        {
            if(variables)
                nonlinearVariables.insert(variables->begin(), variables->end());
        }
    };

    for(auto& C : problem->numericConstraints)
    {
        auto linear = std::dynamic_pointer_cast<LinearConstraint>(C);
        auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(C);
        auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        addVariables(C, linear ? &linear->linearTerms : nullptr, quadratic ? &quadratic->quadraticTerms : nullptr,
            nonlinear ? &nonlinear->variablesInMonomialTerms : nullptr,
            nonlinear ? &nonlinear->variablesInSignomialTerms : nullptr,
            nonlinear ? &nonlinear->variablesInNonlinearExpression : nullptr);
    }

    {
        auto linear = std::dynamic_pointer_cast<LinearObjectiveFunction>(objective);
        auto quadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective);
        auto nonlinear = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective);

        addVariables(nullptr, linear ? &linear->linearTerms : nullptr, quadratic ? &quadratic->quadraticTerms : nullptr,
            nonlinear ? &nonlinear->variablesInMonomialTerms : nullptr,
            nonlinear ? &nonlinear->variablesInSignomialTerms : nullptr,
            nonlinear ? &nonlinear->variablesInNonlinearExpression : nullptr);
    }

    std::unordered_set<VariablePtr> variablesInSpecialOrderedSets;

    for(auto& S : problem->specialOrderedSets)
        variablesInSpecialOrderedSets.insert(S->variables.begin(), S->variables.end());

    // An artificial bound is not a bound of the problem, and SHOT can remove it during the solution process
    IntervalVector box;
    box.reserve(problem->allVariables.size());

    for(auto& V : problem->allVariables)
    {
        box.emplace_back(V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound,
            V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
    }

    auto margin = [&](double bound) { return (absoluteTolerance + relativeTolerance * std::abs(bound)); };

    // A function changed by a substitution, or a variable added to functions by it, is not used by another
    // substitution in the same round, since that was found from the functions before
    std::unordered_set<NumericConstraintPtr> changedConstraints;
    bool isObjectiveChanged = false;
    std::unordered_set<VariablePtr> addedVariables;

    auto isChanged = [&](const NumericConstraintPtr& constraint)
    { return (constraint ? changedConstraints.count(constraint) > 0 : isObjectiveChanged); };

    auto isFiniteSide = [](double side) { return (std::isfinite(side) && std::abs(side) < SHOT_DBL_MAX); };

    for(auto& C : problem->numericConstraints)
    {
        if(C->properties.isPresolveProtected || C->properties.hasNonalgebraicPart
            || C->properties.userFunctionConvexity != E_Convexity::NotSet || isChanged(C))
            continue;

        // An equality, or a one-sided constraint, whose side is the value of the definition
        std::optional<E_ConstraintSide> side;
        double definedValue = C->valueRHS;

        if(C->valueLHS == C->valueRHS)
        {
            if(!isFiniteSide(C->valueRHS))
                continue;
        }
        else if(record->useOneSidedSubstitution && isFiniteSide(C->valueRHS) && C->valueLHS <= SHOT_DBL_MIN)
        {
            side = E_ConstraintSide::Upper;
        }
        else if(record->useOneSidedSubstitution && isFiniteSide(C->valueLHS) && C->valueRHS >= SHOT_DBL_MAX)
        {
            side = E_ConstraintSide::Lower;
            definedValue = C->valueLHS;
        }
        else
        {
            continue;
        }

        // A linear constraint is left to the proportional variables and to the MIP solver
        if(!C->properties.hasQuadraticTerms && !C->properties.hasMonomialTerms && !C->properties.hasSignomialTerms
            && !C->properties.hasNonlinearExpression)
            continue;

        auto linear = std::dynamic_pointer_cast<LinearConstraint>(C);

        if(!linear)
            continue;

        std::unordered_map<VariablePtr, double> coefficients;
        double largestCoefficient = 0.0;

        for(auto& T : linear->linearTerms)
        {
            coefficients[T->variable] += T->coefficient;
            largestCoefficient = std::max(largestCoefficient, std::abs(T->coefficient));
        }

        // The size of h(y), which is copied into each function of x_k
        int sizeOfDefinition = static_cast<int>(linear->linearTerms.size()) - 1;

        if(auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(C))
            sizeOfDefinition += static_cast<int>(quadratic->quadraticTerms.size());

        if(auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(C))
        {
            sizeOfDefinition += static_cast<int>(nonlinear->monomialTerms.size() + nonlinear->signomialTerms.size())
                + getNumberOfNodes(nonlinear->nonlinearExpression);
        }

        E_Convexity definitionConvexity = C->properties.functionConvexity;

        if(definitionConvexity == E_Convexity::NotSet)
            definitionConvexity = E_Convexity::Unknown;

        struct Candidate
        {
            VariablePtr variable;
            double coefficient = 0.0;
            std::vector<std::pair<NumericConstraintPtr, double>> targets;
        };

        std::vector<Candidate> candidates;

        for(auto& [V, d] : coefficients)
        {
            if(d == 0.0 || std::abs(d) <= relativeTolerance * largestCoefficient
                || V->properties.type != E_VariableType::Real || V->properties.isPresolveProtected
                || problem->isEliminated(V->getIndex()) || nonlinearVariables.count(V) > 0
                || variablesInSpecialOrderedSets.count(V) > 0 || addedVariables.count(V) > 0
                || V == problem->auxiliaryObjectiveVariable)
                continue;

            Candidate candidate { V, d, { } };
            bool isAllowed = true;

            // A one-sided constraint is a definition of x_k only if x_k is in no other constraint, and the objective
            // gets worse when x_k moves away from the side, e.g., min t s.t. t >= f(x), so that every optimal solution
            // has x_k on the side
            if(side)
            {
                auto& functionsOfVariable = linearCoefficients[V];

                if(functionsOfVariable.size() != 2)
                    continue;

                double objectiveCoefficient = 0.0;

                for(auto& [constraint, a] : functionsOfVariable)
                {
                    if(!constraint)
                        objectiveCoefficient = a;
                }

                if(objectiveCoefficient == 0.0)
                    continue;

                if(objective->properties.isMaximize)
                    objectiveCoefficient = -objectiveCoefficient;

                bool definesLowerBound = (*side == E_ConstraintSide::Upper) ? d < 0.0 : d > 0.0;

                if(definesLowerBound != (objectiveCoefficient > 0.0))
                    continue;
            }

            for(auto& [constraint, a] : linearCoefficients[V])
            {
                if(constraint == C)
                    continue;

                if(isChanged(constraint))
                {
                    isAllowed = false;
                    break;
                }

                if(constraint
                    && (constraint->properties.isPresolveProtected || constraint->properties.hasNonalgebraicPart
                        || constraint->properties.userFunctionConvexity != E_Convexity::NotSet))
                {
                    isAllowed = false;
                    break;
                }

                if(!constraint
                    && (objective->properties.hasNonalgebraicPart
                        || objective->properties.userFunctionConvexity != E_Convexity::NotSet))
                {
                    isAllowed = false;
                    break;
                }

                // a * x_k is replaced by a / d * (c - h(y)), so -a / d * h(y) is added to the function
                double scale = -a / d;
                auto addedConvexity
                    = (scale > 0.0) ? definitionConvexity : Utilities::negateConvexity(definitionConvexity);

                if(constraint)
                {
                    auto functionConvexity
                        = Utilities::combineConvexity(constraint->properties.functionConvexity, addedConvexity);

                    // As SHOT classifies a constraint: a nonlinear function with a lower bound is nonconvex
                    auto convexity = functionConvexity;

                    if(constraint->valueLHS > SHOT_DBL_MIN && functionConvexity != E_Convexity::Linear
                        && functionConvexity != E_Convexity::Unknown)
                        convexity = E_Convexity::Nonconvex;

                    if(isConvexConstraint(constraint->properties.convexity) && !isConvexConstraint(convexity))
                    {
                        isAllowed = false;
                        break;
                    }
                }
                else
                {
                    bool isMaximize = objective->properties.isMaximize;
                    auto before = objective->properties.convexity;
                    auto after = Utilities::combineConvexity(before, addedConvexity);

                    if(isMaximize)
                    {
                        before = Utilities::negateConvexity(before);
                        after = Utilities::negateConvexity(after);
                    }

                    // The nonconvex constraint of a one-sided definition is replaced by the objective, which may then
                    // be nonconvex
                    if(isConvexConstraint(before) && !isConvexConstraint(after)
                        && (!side || isConvexConstraint(C->properties.convexity)))
                    {
                        isAllowed = false;
                        break;
                    }
                }

                candidate.targets.emplace_back(constraint, a);
            }

            if(!isAllowed)
                continue;

            double growth = static_cast<double>(static_cast<int>(candidate.targets.size()) - 1) * sizeOfDefinition;

            if(growth > maxGrowth)
                continue;

            candidates.push_back(std::move(candidate));
        }

        if(candidates.empty())
            continue;

        // The variable in the fewest functions, and then the one with the higher index, for determinism
        std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& first, const Candidate& second)
            {
                return (std::make_pair(first.targets.size(), -first.variable->getIndex())
                    < std::make_pair(second.targets.size(), -second.variable->getIndex()));
            });

        for(auto& candidate : candidates)
        {
            auto& V = candidate.variable;
            double d = candidate.coefficient;

            // The values of x_k = (c - h(y)) / d over the bounds of y, with x_k = 0 in the function of the equality,
            // have to be within the bounds of x_k, also where h(y) is defined
            auto boundsOfVariable = box[V->getIndex()];
            box[V->getIndex()] = Interval(0.0);

            IntervalDerivatives values;
            bool isEvaluated = true;

            try
            {
                values = C->calculateIntervalDerivatives(box, 0);
            }
            catch(const IntervalError&)
            {
                isEvaluated = false;
            }

            box[V->getIndex()] = boundsOfVariable;

            if(!isEvaluated)
                continue;

            if(!values.isDefinedOnBox || !values.isBounded || values.value.l() <= SHOT_DBL_MIN
                || values.value.u() >= SHOT_DBL_MAX)
                continue;

            Interval definedValues = (Interval(definedValue) - values.value) / Interval(d);

            // A bound tightened since presolve started is implied by the constraints, which still imply it for the
            // definition after the substitution
            auto index = static_cast<size_t>(V->getIndex());
            double lowerBound
                = (index < record->initialBounds.size()) ? record->initialBounds[index].first : box[index].l();
            double upperBound
                = (index < record->initialBounds.size()) ? record->initialBounds[index].second : box[index].u();

            bool isAboveLowerBound = (lowerBound <= SHOT_DBL_MIN) || definedValues.l() == lowerBound
                || definedValues.l() >= lowerBound + margin(lowerBound);
            bool isBelowUpperBound = (upperBound >= SHOT_DBL_MAX) || definedValues.u() == upperBound
                || definedValues.u() <= upperBound - margin(upperBound);

            if(!std::isfinite(definedValues.l()) || !std::isfinite(definedValues.u()) || !isAboveLowerBound
                || !isBelowUpperBound)
                continue;

            auto edit = PresolveEdit::substituteDefinition(V->getIndex(), C, d, side);
            edit.reason = fmt::format("substitute {} defined by {} in {} {}", V->name, C->name,
                candidate.targets.size(), candidate.targets.size() == 1 ? "function" : "functions");
            buffer->edits.push_back(edit);

            changedConstraints.insert(C);

            for(auto& [constraint, a] : candidate.targets)
            {
                if(constraint)
                    changedConstraints.insert(constraint);
                else
                    isObjectiveChanged = true;
            }

            for(auto& [W, coefficient] : coefficients)
            {
                if(W != V)
                    addedVariables.insert(W);
            }

            if(auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(C))
            {
                for(auto& T : quadratic->quadraticTerms)
                {
                    addedVariables.insert(T->firstVariable);
                    addedVariables.insert(T->secondVariable);
                }
            }

            if(auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(C))
            {
                addedVariables.insert(
                    nonlinear->variablesInMonomialTerms.begin(), nonlinear->variablesInMonomialTerms.end());
                addedVariables.insert(
                    nonlinear->variablesInSignomialTerms.begin(), nonlinear->variablesInSignomialTerms.end());
                addedVariables.insert(
                    nonlinear->variablesInNonlinearExpression.begin(), nonlinear->variablesInNonlinearExpression.end());
            }

            break;
        }
    }

    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
}

std::string TaskPresolveSubstitution::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
