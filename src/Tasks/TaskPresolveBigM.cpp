/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveBigM.h"

#include "../Settings.h"
#include "../Timing.h"

#include "../Model/IntervalDerivatives.h"
#include "../Model/Problem.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace SHOT
{

TaskPresolveBigM::TaskPresolveBigM(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveBigM::~TaskPresolveBigM() = default;

void TaskPresolveBigM::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    double absoluteTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Absolute");
    double relativeTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Relative");

    // The values are not rounded outwards, so a bound of g is only used with a margin
    auto margin = [&](double bound) { return (absoluteTolerance + relativeTolerance * std::abs(bound)); };

    // An artificial bound is not a bound of the problem, and SHOT can remove it during the solution process, but not
    // restore a coefficient
    IntervalVector box;
    box.reserve(problem->allVariables.size());

    for(auto& V : problem->allVariables)
    {
        box.emplace_back(V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound,
            V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
    }

    auto isBinary = [](const VariablePtr& V)
    {
        return ((V->properties.type == E_VariableType::Binary || V->properties.type == E_VariableType::Integer)
            && V->lowerBound == 0.0 && V->upperBound == 1.0 && !V->properties.hasArtificialLowerBound
            && !V->properties.hasArtificialUpperBound);
    };

    for(auto& C : problem->numericConstraints)
    {
        if(C->properties.isPresolveProtected || C->properties.hasNonalgebraicPart)
            continue;

        // For a linear constraint, the MIP solver tightens the coefficients itself
        if(!C->properties.hasQuadraticTerms && !C->properties.hasMonomialTerms && !C->properties.hasSignomialTerms
            && !C->properties.hasNonlinearExpression)
            continue;

        // The problem holds a constraint with one side as f(x) <= U, and changing a coefficient would also change the
        // other side of a two-sided constraint
        if(C->valueLHS > SHOT_DBL_MIN || C->valueRHS == SHOT_DBL_MAX)
            continue;

        auto linear = std::dynamic_pointer_cast<LinearConstraint>(C);

        if(!linear
            || std::none_of(linear->linearTerms.begin(), linear->linearTerms.end(),
                [&isBinary](const LinearTermPtr& T) { return (T->coefficient != 0.0 && isBinary(T->variable)); }))
            continue;

        Variables nonlinearVariables;

        if(auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(C))
        {
            for(auto& T : quadratic->quadraticTerms)
            {
                nonlinearVariables.push_back(T->firstVariable);
                nonlinearVariables.push_back(T->secondVariable);
            }
        }

        if(auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(C))
        {
            for(auto& V : nonlinear->variablesInMonomialTerms)
                nonlinearVariables.push_back(V);

            for(auto& V : nonlinear->variablesInSignomialTerms)
                nonlinearVariables.push_back(V);

            for(auto& V : nonlinear->variablesInNonlinearExpression)
                nonlinearVariables.push_back(V);
        }

        double U = C->valueRHS;

        // The coefficient edit with the largest reduction of |a|, since the next one has to start from its side
        double bestReduction = 0.0;
        PresolveEdit bestEdit;

        for(auto& T : linear->linearTerms)
        {
            auto& z = T->variable;

            if(T->coefficient == 0.0 || !isBinary(z)
                || std::find(nonlinearVariables.begin(), nonlinearVariables.end(), z) != nonlinearVariables.end())
                continue;

            double a = T->coefficient;

            // The bounds of g, i.e., the function without a * z, from the function with z = 0. Subtracting the
            // interval of a * z from that of the function instead would lose the bounds of g when |a| is large. A
            // function that is not defined everywhere in the box also restricts the variables to where it is defined.
            auto& zBounds = box[z->getIndex()];
            auto previousBounds = zBounds;
            zBounds = Interval(0.0);
            auto derivatives = C->calculateIntervalDerivatives(box, 0);
            zBounds = previousBounds;

            if(!derivatives.isDefinedOnBox || !std::isfinite(derivatives.value.l())
                || !std::isfinite(derivatives.value.u()))
                continue;

            double lower = derivatives.value.l();
            double upper = derivatives.value.u();

            // The right-hand side of z = 1, U - a, is rounded, so it is increased by its rounding error, which keeps
            // it valid both as a bound of g and when it shows that z = 1 is infeasible
            double roundingError = std::numeric_limits<double>::epsilon() * (std::abs(U) + std::abs(a));
            double rightHandSides[2] = { U, U - a + roundingError };

            // A value of z whose right-hand side is below the lower bound of g is infeasible
            bool isInfeasible[2];

            for(int value = 0; value < 2; value++)
                isInfeasible[value] = rightHandSides[value] < lower - margin(rightHandSides[value]);

            if(isInfeasible[0] || isInfeasible[1])
            {
                for(int value = 0; value < 2; value++)
                {
                    if(!isInfeasible[value])
                        continue;

                    double other = (value == 0) ? 1.0 : 0.0;
                    auto edit = PresolveEdit::tightenVariableBounds(z->getIndex(), other, other);
                    edit.reason = fmt::format("fix {} to {:g}, since {} is infeasible for {:g}", z->name, other,
                        C->name, static_cast<double>(value));
                    buffer->edits.push_back(edit);
                }

                continue;
            }

            double G = upper + margin(upper);
            double tightened[2];

            for(int value = 0; value < 2; value++)
                tightened[value] = std::min(rightHandSides[value], G);

            if(rightHandSides[0] - tightened[0] <= margin(rightHandSides[0])
                && rightHandSides[1] - tightened[1] <= margin(rightHandSides[1]))
                continue;

            // The constraint g + c * z <= R gives g <= R - c for z = 1, which is computed with rounding, so c is
            // decreased until R - c is not below the intended right-hand side. Otherwise, e.g., -1e16 - 0.5 rounded to
            // -1e16 would give g <= 0 instead of g <= 0.5.
            double coefficient = tightened[0] - tightened[1];

            for(int step = 0; step < 4 && tightened[0] - coefficient < tightened[1]; step++)
                coefficient = std::nextafter(coefficient, SHOT_DBL_MIN);

            if(tightened[0] - coefficient < tightened[1])
                continue;

            double reduction = std::abs(a) - std::abs(coefficient);

            if(reduction <= bestReduction)
                continue;

            bestReduction = reduction;
            bestEdit = PresolveEdit::tightenCoefficientAndSide(
                C, z->getIndex(), coefficient, E_ConstraintSide::Upper, tightened[0]);
            bestEdit.reason = fmt::format(
                "tighten the coefficient of {} in {} from {:g} to {:g}", z->name, C->name, a, coefficient);
        }

        if(bestReduction > 0.0)
            buffer->edits.push_back(bestEdit);
    }

    buffer->step.type = E_PresolveStepType::BigM;
    buffer->step.description = "Big-M coefficients";
    buffer->step.round = record->round;
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    buffer->hasStep = true;
}

std::string TaskPresolveBigM::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
