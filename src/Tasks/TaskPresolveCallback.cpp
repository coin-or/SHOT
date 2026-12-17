/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveCallback.h"

#include "../Callback.h"
#include "../Enums.h"
#include "../Output.h"
#include "../Settings.h"
#include "../Timing.h"

#include "../Model/Problem.h"
#include "../Model/Variables.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace SHOT
{

TaskPresolveCallback::TaskPresolveCallback(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveCallback::~TaskPresolveCallback() = default;

namespace
{
    // Whether the point fulfills the bounds, the integer requirements and the constraints of the problem to the primal
    // tolerances
    bool isFeasibleInProblem(EnvironmentPtr env, const ProblemPtr& problem, const VectorDouble& point)
    {
        if(point.size() != problem->allVariables.size())
            return (false);

        double integerTolerance = env->settings->getSetting<double>("Primal.Tolerance.Integer");

        for(auto& V : problem->allVariables)
        {
            double value = point[V->getIndex()];

            if(!std::isfinite(value))
                return (false);

            bool isSemi = (V->properties.type == E_VariableType::Semicontinuous
                || V->properties.type == E_VariableType::Semiinteger);

            if(isSemi && value == 0.0)
                continue;

            if(value < V->lowerBound - 1e-8 * std::max(1.0, std::abs(V->lowerBound))
                || value > V->upperBound + 1e-8 * std::max(1.0, std::abs(V->upperBound)))
                return (false);

            if((V->properties.type == E_VariableType::Binary || V->properties.type == E_VariableType::Integer
                   || V->properties.type == E_VariableType::Semiinteger)
                && std::abs(value - std::round(value)) > integerTolerance)
                return (false);
        }

        if(problem->properties.numberOfLinearConstraints > 0
            && problem->getMaxNumericConstraintValue(point, problem->linearConstraints).error
                > env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint"))
            return (false);

        double nonlinearTolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

        if(problem->properties.numberOfQuadraticConstraints > 0
            && problem->getMaxNumericConstraintValue(point, problem->quadraticConstraints).normalizedValue
                > nonlinearTolerance)
            return (false);

        if(problem->properties.numberOfNonlinearConstraints > 0
            && problem->getMaxNumericConstraintValue(point, problem->nonlinearConstraints).normalizedValue
                > nonlinearTolerance)
            return (false);

        return (true);
    }

    // Whether an edit that claims to keep every feasible point cuts off the point, for the edits that can be checked
    // without applying them: bounds, fixings and added linear constraints
    bool doesEditCutOffPoint(const PresolveEdit& edit, const VectorDouble& point)
    {
        auto tolerance = [](double value) { return (1e-6 * std::max(1.0, std::abs(value))); };

        if(edit.type == E_PresolveEditType::TightenVariableBounds)
        {
            double value = point[edit.variableIndex];

            return ((edit.lowerBound > SHOT_DBL_MIN && value < edit.lowerBound - tolerance(edit.lowerBound))
                || (edit.upperBound < SHOT_DBL_MAX && value > edit.upperBound + tolerance(edit.upperBound)));
        }

        if(edit.type == E_PresolveEditType::AddLinearConstraint)
        {
            double value = 0.0;

            for(auto& [index, coefficient] : edit.terms)
                value += coefficient * point[index];

            return ((edit.lowerBound > SHOT_DBL_MIN && value < edit.lowerBound - tolerance(edit.lowerBound))
                || (edit.upperBound < SHOT_DBL_MAX && value > edit.upperBound + tolerance(edit.upperBound)));
        }

        return (false);
    }
} // namespace

void TaskPresolveCallback::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

    auto dualReductions
        = static_cast<ES_PresolveDualReductions>(env->settings->getSetting<int>("Presolve.DualReductions"));

    auto context = std::make_shared<PresolveContext>(env, problem, record->round);
    env->callbacks->invoke(*context);

    // The actions have been discarded if a callback failed
    auto edits = context->getEdits();
    context->invalidate();

    // A starting point that is feasible in the original problem shows that an action claiming to keep every feasible
    // point is wrong if it cuts the point off. The other actions of the callbacks can then not be trusted either.
    if(!record->startingPoint.empty()
        && std::any_of(edits.begin(), edits.end(),
            [](const PresolveEdit& edit) { return (edit.reductionClass == E_PresolveReductionClass::Equivalent); })
        && isFeasibleInProblem(env, env->problem, record->startingPoint))
    {
        for(auto& edit : edits)
        {
            if(edit.reductionClass != E_PresolveReductionClass::Equivalent
                || !doesEditCutOffPoint(edit, record->startingPoint))
                continue;

            env->output->outputWarning(fmt::format("  The action of a Presolve callback to {} cuts off the starting "
                                                   "point, which is feasible, although it is to keep every feasible "
                                                   "point. No action of the Presolve callbacks in round {} is applied.",
                edit.reason.empty() ? std::string("tighten bounds") : edit.reason, record->round));

            edits.clear();
            break;
        }
    }

    // The actions after one that Presolve.DualReductions does not allow can depend on it, e.g., bounds derived from a
    // fixing, so they are not applied either
    int numberOfNotApplied = 0;

    for(auto& edit : edits)
    {
        bool isAllowed = edit.reductionClass == E_PresolveReductionClass::Equivalent
            || (edit.reductionClass == E_PresolveReductionClass::AllOptima
                && dualReductions != ES_PresolveDualReductions::None)
            || (edit.reductionClass == E_PresolveReductionClass::OneOptimum
                && dualReductions == ES_PresolveDualReductions::OneOptimum);

        if(!isAllowed || numberOfNotApplied > 0)
        {
            numberOfNotApplied++;
            continue;
        }

        buffer->edits.push_back(edit);
    }

    if(numberOfNotApplied > 0)
    {
        env->output->outputInfo(fmt::format("  {} {} of a Presolve callback not applied, since Presolve.DualReductions "
                                            "does not allow removing the optimal solutions that an action removes, "
                                            "and the actions after it can depend on it.",
            numberOfNotApplied, numberOfNotApplied == 1 ? "action" : "actions"));
    }

    buffer->step.type = E_PresolveStepType::Callback;
    buffer->step.description = "Presolve callback";
    buffer->step.round = record->round;
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    buffer->hasStep = true;
}

std::string TaskPresolveCallback::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
