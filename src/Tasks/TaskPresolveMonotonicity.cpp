/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveMonotonicity.h"

#include "../Settings.h"
#include "../Timing.h"

#include "../Model/IntervalDerivatives.h"
#include "../Model/Problem.h"

#include <algorithm>
#include <cmath>
#include <type_traits>
#include <utility>
#include <vector>

namespace SHOT
{

namespace
{
    // The variables of the linear, quadratic, monomial and signomial terms and the nonlinear expression of a constraint
    // or an objective function
    template <typename Function> void appendVariables(const Function& function, Variables& variables)
    {
        using Base = typename Function::element_type;

        if constexpr(std::is_same_v<Base, NumericConstraint>)
        {
            if(auto linear = std::dynamic_pointer_cast<LinearConstraint>(function))
            {
                for(auto& T : linear->linearTerms)
                    variables.push_back(T->variable);
            }

            if(auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(function))
            {
                for(auto& T : quadratic->quadraticTerms)
                {
                    variables.push_back(T->firstVariable);
                    variables.push_back(T->secondVariable);
                }
            }

            if(auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(function))
            {
                variables.insert(variables.end(), nonlinear->variablesInMonomialTerms.begin(),
                    nonlinear->variablesInMonomialTerms.end());
                variables.insert(variables.end(), nonlinear->variablesInSignomialTerms.begin(),
                    nonlinear->variablesInSignomialTerms.end());
                variables.insert(variables.end(), nonlinear->variablesInNonlinearExpression.begin(),
                    nonlinear->variablesInNonlinearExpression.end());
            }
        }
        else
        {
            if(auto linear = std::dynamic_pointer_cast<LinearObjectiveFunction>(function))
            {
                for(auto& T : linear->linearTerms)
                    variables.push_back(T->variable);
            }

            if(auto quadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(function))
            {
                for(auto& T : quadratic->quadraticTerms)
                {
                    variables.push_back(T->firstVariable);
                    variables.push_back(T->secondVariable);
                }
            }

            if(auto nonlinear = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(function))
            {
                variables.insert(variables.end(), nonlinear->variablesInMonomialTerms.begin(),
                    nonlinear->variablesInMonomialTerms.end());
                variables.insert(variables.end(), nonlinear->variablesInSignomialTerms.begin(),
                    nonlinear->variablesInSignomialTerms.end());
                variables.insert(variables.end(), nonlinear->variablesInNonlinearExpression.begin(),
                    nonlinear->variablesInNonlinearExpression.end());
            }
        }
    }
} // namespace

TaskPresolveMonotonicity::TaskPresolveMonotonicity(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveMonotonicity::~TaskPresolveMonotonicity() = default;

void TaskPresolveMonotonicity::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    buffer->step.type = E_PresolveStepType::Monotonicity;
    buffer->step.description = "Monotonicity";
    buffer->step.round = record->round;
    buffer->hasStep = true;

    auto dualReductions
        = static_cast<ES_PresolveDualReductions>(env->settings->getSetting<int>("Presolve.DualReductions"));
    double absoluteTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Absolute");
    double relativeTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Relative");

    // A function with a part that SHOT cannot read can depend on any variable
    if(dualReductions == ES_PresolveDualReductions::None || problem->objectiveFunction->properties.hasNonalgebraicPart
        || std::any_of(problem->numericConstraints.begin(), problem->numericConstraints.end(),
            [](const NumericConstraintPtr& C) { return (C->properties.hasNonalgebraicPart); }))
    {
        buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
        return;
    }

    // An artificial bound is not a bound of the problem, and SHOT can remove it during the solution process. A
    // continuous variable without a bound has the limit of Model.Variables.Continuous instead, which is not marked as
    // artificial.
    double minimumLowerBound = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double maximumUpperBound = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");

    auto hasLowerBound = [&](const VariablePtr& V)
    { return (!V->properties.hasArtificialLowerBound && V->lowerBound > minimumLowerBound); };

    auto hasUpperBound = [&](const VariablePtr& V)
    { return (!V->properties.hasArtificialUpperBound && V->upperBound < maximumUpperBound); };

    IntervalVector box;
    box.reserve(problem->allVariables.size());

    for(auto& V : problem->allVariables)
        box.emplace_back(
            hasLowerBound(V) ? V->lowerBound : SHOT_DBL_MIN, hasUpperBound(V) ? V->upperBound : SHOT_DBL_MAX);

    // The values are not rounded outwards, so a bound of a derivative within the margin of zero, other than an exact
    // zero, e.g., from a variable bound of zero, does not show its sign
    auto margin = [&](const Interval& I)
    {
        double magnitude = 0.0;

        if(std::isfinite(I.l()) && I.l() > SHOT_DBL_MIN)
            magnitude = std::abs(I.l());

        if(std::isfinite(I.u()) && I.u() < SHOT_DBL_MAX)
            magnitude = std::max(magnitude, std::abs(I.u()));

        return (absoluteTolerance + relativeTolerance * magnitude);
    };

    auto isNonnegative = [&](const Interval& I) { return (I.l() == 0.0 || I.l() > margin(I)); };
    auto isNonpositive = [&](const Interval& I) { return (I.u() == 0.0 || I.u() < -margin(I)); };

    // Whether moving a variable towards its lower or its upper bound keeps every constraint fulfilled
    size_t numberOfVariables = problem->allVariables.size();
    std::vector<char> canDecrease(numberOfVariables, 1);
    std::vector<char> canIncrease(numberOfVariables, 1);

    auto lock = [&](const VariablePtr& V)
    {
        canDecrease[V->getIndex()] = 0;
        canIncrease[V->getIndex()] = 0;
    };

    for(auto& C : problem->numericConstraints)
    {
        bool hasLowerSide = C->valueLHS > SHOT_DBL_MIN;
        bool hasUpperSide = C->valueRHS < SHOT_DBL_MAX;

        if(!hasLowerSide && !hasUpperSide)
            continue;

        auto derivatives = C->calculateIntervalDerivatives(box, 1);

        // The derivatives are only bounds of the gradient where the function is differentiable. A variable whose
        // derivative is exactly zero over the bounds is not in the gradient, and the function does not depend on it.
        if(!derivatives.isDefinedOnBox || derivatives.differentiableOrder < 1)
        {
            Variables variables;
            appendVariables(C, variables);

            for(auto& V : variables)
                lock(V);

            continue;
        }

        for(auto& [V, I] : derivatives.gradient)
        {
            if(hasLowerSide && hasUpperSide)
            {
                lock(V);
                continue;
            }

            // f(x) <= U stays fulfilled when x_j decreases if f is nondecreasing in x_j, and L <= f(x) the other way
            bool isIncreasing = isNonnegative(I);
            bool isDecreasing = isNonpositive(I);

            if(!isIncreasing && !isDecreasing)
            {
                lock(V);
                continue;
            }

            if(hasUpperSide == isIncreasing)
                canIncrease[V->getIndex()] = 0;
            else
                canDecrease[V->getIndex()] = 0;
        }
    }

    // A variable in a special ordered set can only be nonzero together with some of the others
    for(auto& S : problem->specialOrderedSets)
    {
        for(auto& V : S->variables)
            lock(V);
    }

    // The derivatives of the objective in the sense of minimization. A variable not in the gradient does not change
    // the objective.
    auto objectiveDerivatives = problem->objectiveFunction->calculateIntervalDerivatives(box, 1);
    bool isMaximize = problem->objectiveFunction->properties.isMaximize;

    if(!objectiveDerivatives.isDefinedOnBox || objectiveDerivatives.differentiableOrder < 1)
    {
        Variables variables;
        appendVariables(problem->objectiveFunction, variables);

        for(auto& V : variables)
            lock(V);

        objectiveDerivatives.gradient.clear();
    }

    auto getObjectiveDerivative = [&](const VariablePtr& V)
    {
        auto element = objectiveDerivatives.gradient.find(V);

        if(element == objectiveDerivatives.gradient.end())
            return (Interval(0.0));

        return (isMaximize ? Interval(-element->second.u(), -element->second.l()) : element->second);
    };

    bool allowsOneOptimum = (dualReductions == ES_PresolveDualReductions::OneOptimum);

    for(auto& V : problem->allVariables)
    {
        int index = V->getIndex();

        if(!canDecrease[index] && !canIncrease[index])
            continue;

        if(problem->isEliminated(index) || V->properties.isPresolveProtected || V->lowerBound == V->upperBound
            || V->properties.type == E_VariableType::Semicontinuous
            || V->properties.type == E_VariableType::Semiinteger)
            continue;

        bool isDiscrete
            = (V->properties.type == E_VariableType::Binary || V->properties.type == E_VariableType::Integer);

        // A bound to fix the variable at has to be finite, and integral for an integer variable
        auto isUsable
            = [&](double bound, bool isFinite) { return (isFinite && (!isDiscrete || std::floor(bound) == bound)); };

        auto objective = getObjectiveDerivative(V);
        double objectiveMargin = margin(objective);

        // Moving towards the lower bound does not make the objective worse if it is nondecreasing in the variable, and
        // strictly improves it if the derivative is positive
        bool lowerIsWeak = canDecrease[index] && isNonnegative(objective) && isUsable(V->lowerBound, hasLowerBound(V));
        bool upperIsWeak = canIncrease[index] && isNonpositive(objective) && isUsable(V->upperBound, hasUpperBound(V));
        bool lowerIsStrict = lowerIsWeak && objective.l() > objectiveMargin;
        bool upperIsStrict = upperIsWeak && objective.u() < -objectiveMargin;

        double value;
        E_PresolveReductionClass reductionClass;
        bool isEmptyColumn = false;

        if(lowerIsStrict || upperIsStrict)
        {
            value = lowerIsStrict ? V->lowerBound : V->upperBound;
            reductionClass = E_PresolveReductionClass::AllOptima;
        }
        else if(allowsOneOptimum && (lowerIsWeak || upperIsWeak))
        {
            value = lowerIsWeak ? V->lowerBound : V->upperBound;
            reductionClass = E_PresolveReductionClass::OneOptimum;
        }
        else if(allowsOneOptimum && canDecrease[index] && canIncrease[index] && objective.l() == 0.0
            && objective.u() == 0.0)
        {
            // An empty column, i.e., a variable that neither the constraints nor the objective depend on, can have any
            // value within its bounds, also when they are infinite or artificial. Zero is used if it is within them.
            double lowerBound = isDiscrete ? std::ceil(V->lowerBound) : V->lowerBound;
            double upperBound = isDiscrete ? std::floor(V->upperBound) : V->upperBound;

            if(lowerBound > upperBound)
                continue;

            value = std::clamp(0.0, lowerBound, upperBound);
            reductionClass = E_PresolveReductionClass::OneOptimum;
            isEmptyColumn = true;
        }
        else
        {
            continue;
        }

        auto edit = PresolveEdit::tightenVariableBounds(index, value, value, reductionClass);

        if(isEmptyColumn)
        {
            edit.reason = fmt::format(
                "fix {} to {:g}, since neither the constraints nor the objective depend on it", V->name, value);
        }
        else
        {
            edit.reason = fmt::format("fix {} to {:g}, since moving it there keeps the constraints fulfilled and {} "
                                      "the objective",
                V->name, value, reductionClass == E_PresolveReductionClass::AllOptima ? "improves" : "does not worsen");
        }

        buffer->edits.push_back(edit);
    }

    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
}

std::string TaskPresolveMonotonicity::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
