/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveProbing.h"

#include "../Debug/RunRecord.h"
#include "../Output.h"
#include "../Settings.h"
#include "../Timer.h"
#include "../Timing.h"

#include "../MIPSolver/MIPSolverBase.h"
#include "../Model/Problem.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace SHOT
{

TaskPresolveProbing::TaskPresolveProbing(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveProbing::~TaskPresolveProbing() = default;

void TaskPresolveProbing::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    int maxVariables = env->settings->getSetting<int>("Presolve.Probing.MaxVariables");
    int conditionalRowBudget = env->settings->getSetting<int>("Presolve.Probing.MaxConditionalRows")
        - record->numberOfAddedProbingConstraints;
    int maxRowVisits = env->settings->getSetting<int>("Presolve.Probing.MaxRowVisits");
    double timeLimit = env->settings->getSetting<double>("Presolve.Probing.TimeLimit");
    bool useNonlinear = env->settings->getSetting<bool>("Presolve.FeasibilityBased.UseNonlinear");
    double absoluteTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Absolute");
    double relativeTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Relative");

    // The interval values are not rounded outwards, so a bound is only used with a margin
    auto margin = [&](double bound) { return (absoluteTolerance + relativeTolerance * std::abs(bound)); };

    buffer->step.type = E_PresolveStepType::Probing;
    buffer->step.description = "Probing";
    buffer->step.round = record->round;
    buffer->hasStep = true;

    size_t numberOfVariables = problem->allVariables.size();

    // The constraints that are propagated, as in feasibility-based bound tightening, with the indexes of their
    // variables, and the constraints of each variable
    std::vector<NumericConstraintPtr> rows;
    std::vector<std::vector<int>> rowVariables;
    std::vector<std::vector<size_t>> variableRows(numberOfVariables);

    // The number of constraints in which a variable is in a nonlinear term
    std::vector<int> numberOfNonlinearRows(numberOfVariables, 0);

    auto addRow = [&](const NumericConstraintPtr& C)
    {
        std::vector<int> indexes;

        for(auto& V : *C->getGradientSparsityPattern())
        {
            int index = V->getIndex();

            if(index >= 0 && static_cast<size_t>(index) < numberOfVariables && problem->allVariables[index] == V)
                indexes.push_back(index);
        }

        std::sort(indexes.begin(), indexes.end());
        indexes.erase(std::unique(indexes.begin(), indexes.end()), indexes.end());

        for(int index : indexes)
            variableRows[index].push_back(rows.size());

        rows.push_back(C);
        rowVariables.push_back(std::move(indexes));
    };

    auto countNonlinearVariables = [&](const Variables& variables)
    {
        std::vector<int> indexes;

        for(auto& V : variables)
        {
            int index = V->getIndex();

            if(index >= 0 && static_cast<size_t>(index) < numberOfVariables)
                indexes.push_back(index);
        }

        std::sort(indexes.begin(), indexes.end());
        indexes.erase(std::unique(indexes.begin(), indexes.end()), indexes.end());

        for(int index : indexes)
            numberOfNonlinearRows[index]++;
    };

    for(auto& C : problem->linearConstraints)
        addRow(C);

    for(auto& C : problem->quadraticConstraints)
    {
        addRow(C);

        Variables variables;

        for(auto& T : C->quadraticTerms)
        {
            variables.push_back(T->firstVariable);
            variables.push_back(T->secondVariable);
        }

        countNonlinearVariables(variables);
    }

    for(auto& C : problem->nonlinearConstraints)
    {
        if(useNonlinear)
            addRow(C);

        Variables variables;

        for(auto& T : C->quadraticTerms)
        {
            variables.push_back(T->firstVariable);
            variables.push_back(T->secondVariable);
        }

        variables.insert(variables.end(), C->variablesInMonomialTerms.begin(), C->variablesInMonomialTerms.end());
        variables.insert(variables.end(), C->variablesInSignomialTerms.begin(), C->variablesInSignomialTerms.end());
        variables.insert(
            variables.end(), C->variablesInNonlinearExpression.begin(), C->variablesInNonlinearExpression.end());

        countNonlinearVariables(variables);
    }

    // A binary variable is a candidate if it shares a constraint with a variable in a nonlinear term, and those whose
    // constraints have variables in the most nonlinear terms are probed first. An artificial bound is not a bound of
    // the problem, so such a variable is not probed.
    auto isBinary = [](const VariablePtr& V)
    {
        return ((V->properties.type == E_VariableType::Binary || V->properties.type == E_VariableType::Integer)
            && V->lowerBound == 0.0 && V->upperBound == 1.0 && !V->properties.hasArtificialLowerBound
            && !V->properties.hasArtificialUpperBound);
    };

    // The score of a constraint is the sum over its variables, so that the score of a binary variable, its own
    // number plus that of the other variables of its constraints, takes a time linear in the number of nonzeros
    std::vector<long> rowScores(rows.size(), 0);

    for(size_t r = 0; r < rows.size(); r++)
    {
        for(int index : rowVariables[r])
            rowScores[r] += numberOfNonlinearRows[index];
    }

    std::vector<std::pair<long, int>> candidates;

    for(size_t i = 0; i < numberOfVariables; i++)
    {
        if(!isBinary(problem->allVariables[i]))
            continue;

        long score = numberOfNonlinearRows[i];

        for(size_t r : variableRows[i])
            score += rowScores[r] - numberOfNonlinearRows[i];

        if(score > 0)
            candidates.emplace_back(score, static_cast<int>(i));
    }

    std::stable_sort(candidates.begin(), candidates.end(),
        [](const std::pair<long, int>& first, const std::pair<long, int>& second)
        { return (first.first > second.first); });

    if(maxVariables > 0 && static_cast<int>(candidates.size()) > maxVariables)
        candidates.resize(maxVariables);

    // Store upper bounds on x or -x at each binary value. Two existing rows may already imply the proposed bound
    // together, even if neither row alone is as strong at both values.
    using ConditionalSide = std::tuple<int, int, double>; // binary index, continuous index, sign of x
    std::map<ConditionalSide, std::pair<double, double>> existingBounds;

    if(conditionalRowBudget > 0 && !candidates.empty())
    {
        for(auto& C : problem->linearConstraints)
        {
            if(C->linearTerms.size() != 2)
                continue;

            auto x = C->linearTerms[0];
            auto b = C->linearTerms[1];

            if(x->variable->properties.type != E_VariableType::Real)
                std::swap(x, b);

            if(x->coefficient == 0.0 || x->variable->properties.type != E_VariableType::Real || !isBinary(b->variable))
                continue;

            auto recordSide = [&](double side, double sign)
            {
                double coefficient = std::abs(x->coefficient);
                double zero = sign * (side - C->constant) / coefficient;
                double one = zero - sign * b->coefficient / coefficient;

                if(!std::isfinite(zero) || !std::isfinite(one))
                    return;

                double xSign = sign * std::copysign(1.0, x->coefficient);
                auto& [atZero, atOne] = existingBounds
                                            .try_emplace({ b->variable->getIndex(), x->variable->getIndex(), xSign },
                                                SHOT_DBL_MAX, SHOT_DBL_MAX)
                                            .first->second;
                atZero = std::min(atZero, zero);
                atOne = std::min(atOne, one);
            };

            if(C->valueRHS < SHOT_DBL_MAX)
                recordSide(C->valueRHS, 1.0);

            if(C->valueLHS > SHOT_DBL_MIN)
                recordSide(C->valueLHS, -1.0);
        }
    }

    struct ConditionalBound
    {
        double strength;
        ConditionalSide side;
        double atZero;
        double atOne;

        bool operator<(const ConditionalBound& other) const
        {
            if(strength != other.strength)
                return (strength > other.strength);

            return (side < other.side);
        }
    };

    std::set<ConditionalBound> conditionalBounds;

    auto collectConditionalBound = [&](const ConditionalSide& side, double atZero, double atOne)
    {
        if(conditionalRowBudget <= 0 || !std::isfinite(atZero) || !std::isfinite(atOne))
            return;

        // Huge bounds, e.g., the default bounds of unbounded variables, would give big-M rows that MIP solvers reject
        // or solve incorrectly
        double scale = std::max({ 1.0, std::abs(atZero), std::abs(atOne) });
        double gap = std::abs(atZero - atOne);

        if(scale >= MIPSolverBase::largeAuxiliaryBound || gap >= MIPSolverBase::largeAuxiliaryBound)
            return;

        double safety = std::max(margin(scale), 4.0 * std::numeric_limits<double>::epsilon() * scale);

        if(gap <= safety)
            return;

        if(auto existing = existingBounds.find(side); existing != existingBounds.end()
            && existing->second.first <= atZero + 2.0 * safety && existing->second.second <= atOne + 2.0 * safety)
            return;

        // Widen the two endpoints before interpolating, as with unconditional bounds from probing.
        conditionalBounds.insert({ gap / scale, side, atZero + safety, atOne + safety });

        if(conditionalBounds.size() > static_cast<size_t>(conditionalRowBudget))
            conditionalBounds.erase(std::prev(conditionalBounds.end()));
    };

    // The bounds of the variables are changed in the trial boxes and restored afterwards, together with the properties
    // that tightening a bound sets, and the counter of contradictions. A trial bound is applied to the variables
    // themselves, since the propagation through the constraints reads them there, and to the bound vectors of the
    // problem, from which the terms get the bounds of their variables.
    auto setBounds = [&](int index, double lower, double upper)
    {
        auto& V = problem->allVariables[index];
        V->lowerBound = lower;
        V->upperBound = upper;
        problem->updateVariableBoundVectors(*V);
    };

    struct SavedVariable
    {
        int index;
        double lowerBound;
        double upperBound;
        VariableProperties properties;
    };

    std::vector<SavedVariable> saved;
    std::vector<bool> isSaved(numberOfVariables, false);

    auto save = [&](int index)
    {
        if(isSaved[index])
            return;

        auto& V = problem->allVariables[index];
        saved.push_back({ index, V->lowerBound, V->upperBound, V->properties });
        isSaved[index] = true;
    };

    auto restore = [&]()
    {
        for(auto& S : saved)
        {
            problem->allVariables[S.index]->properties = S.properties;
            setBounds(S.index, S.lowerBound, S.upperBound);
            isSaved[S.index] = false;
        }

        saved.clear();
    };

    // The artificial bounds are not bounds of the problem, so they are infinite in the trial boxes, and a propagated
    // bound cannot depend on them. They are restored when the probing is finished.
    std::vector<SavedVariable> artificial;

    for(size_t i = 0; i < numberOfVariables; i++)
    {
        auto& V = problem->allVariables[i];

        if(!V->properties.hasArtificialLowerBound && !V->properties.hasArtificialUpperBound)
            continue;

        artificial.push_back({ static_cast<int>(i), V->lowerBound, V->upperBound, V->properties });
        setBounds(static_cast<int>(i), V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound,
            V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
    }

    int numberOfContradictionsBefore = problem->numberOfBoundContradictions;

    Timer stopwatch("Probing");
    stopwatch.restart();

    // The time limit is for all rounds, so that a round stopped by it does not probe the same first variables again
    double timeLeft = env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total");
    double timeEnd = std::max(std::min(timeLimit - record->probingTime, timeLeft), 0.0);

    std::vector<bool> isQueued(rows.size(), false);

    // The bounds of the variables changed in a trial box, or nothing if the box shows a contradiction
    using Box = std::vector<std::pair<int, Interval>>;

    auto probe = [&](int binaryIndex, double value) -> std::optional<Box>
    {
        // The bounds of a trial box are restored after it
        ScopedTemporaryBoundChanges temporaryBounds(getBoundChangeLog(env));

        std::deque<size_t> queue;
        bool isInfeasible = false;

        auto enqueueRowsOf = [&](int index)
        {
            for(size_t r : variableRows[index])
            {
                if(!isQueued[r])
                {
                    isQueued[r] = true;
                    queue.push_back(r);
                }
            }
        };

        save(binaryIndex);
        setBounds(binaryIndex, value, value);
        enqueueRowsOf(binaryIndex);

        std::vector<std::pair<double, double>> before;

        for(int visits = 0; !queue.empty() && visits < maxRowVisits; visits++)
        {
            if(stopwatch.elapsed() > timeEnd)
                break;

            size_t r = queue.front();
            queue.pop_front();
            isQueued[r] = false;

            auto& C = rows[r];
            auto& indexes = rowVariables[r];

            before.clear();

            for(int index : indexes)
            {
                save(index);
                before.emplace_back(problem->allVariables[index]->lowerBound, problem->allVariables[index]->upperBound);
            }

            int contradictions = problem->numberOfBoundContradictions;
            problem->doFBBTOnConstraint(C, stopwatch, timeEnd);

            // A bound that would empty the domain of a variable is counted, and not applied
            if(problem->numberOfBoundContradictions > contradictions)
            {
                isInfeasible = true;
                break;
            }

            // The constraint cannot be fulfilled over the box, e.g., when all its variables are fixed and no bound was
            // tightened
            try
            {
                auto bounds = C->getConstraintFunctionBounds();

                if(bounds.l() > C->valueRHS + margin(C->valueRHS) || bounds.u() < C->valueLHS - margin(C->valueLHS))
                {
                    isInfeasible = true;
                    break;
                }
            }
            catch(...)
            {
                // The bounds of the function are not known, which shows nothing
            }

            // The constraints of the variables whose bounds have changed are propagated again
            for(size_t k = 0; k < indexes.size(); k++)
            {
                auto& V = problem->allVariables[indexes[k]];

                if(V->lowerBound > before[k].first + margin(before[k].first)
                    || V->upperBound < before[k].second - margin(before[k].second))
                    enqueueRowsOf(indexes[k]);
            }
        }

        for(size_t r : queue)
            isQueued[r] = false;

        std::optional<Box> box;

        if(!isInfeasible)
        {
            box = Box();

            for(auto& S : saved)
            {
                auto& V = problem->allVariables[S.index];
                box->emplace_back(S.index, Interval(V->lowerBound, V->upperBound));
            }
        }

        restore();
        problem->restoreNumberOfBoundContradictions(numberOfContradictionsBefore);

        return (box);
    };

    // The bounds of a variable from the probing as an edit, if they are tighter than its bounds by more than the
    // margin. The bounds of a continuous variable are widened by the margin, since they are not rounded outwards.
    auto addBoundEdit = [&](int index, Interval bounds, const std::string& reason)
    {
        auto& V = problem->allVariables[index];

        // The bounds in the problem, with an artificial one as infinite
        double lower = V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound;
        double upper = V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound;

        bool isDiscrete = V->properties.type == E_VariableType::Binary || V->properties.type == E_VariableType::Integer
            || V->properties.type == E_VariableType::Semiinteger;

        double newLower = isDiscrete ? bounds.l() : bounds.l() - margin(bounds.l());
        double newUpper = isDiscrete ? bounds.u() : bounds.u() + margin(bounds.u());

        bool isLowerTightened = std::isfinite(newLower) && newLower > SHOT_DBL_MIN && newLower > lower + margin(lower);
        bool isUpperTightened = std::isfinite(newUpper) && newUpper < SHOT_DBL_MAX && newUpper < upper - margin(upper);

        if(!isLowerTightened && !isUpperTightened)
            return;

        // Next to an artificial bound, a bound tighter than infinity can still be looser than the artificial one
        auto edit = PresolveEdit::tightenVariableBounds(index,
            isLowerTightened ? std::max(newLower, V->lowerBound) : V->lowerBound,
            isUpperTightened ? std::min(newUpper, V->upperBound) : V->upperBound);
        edit.reason = reason;
        buffer->edits.push_back(edit);
    };

    int numberOfProbedVariables = 0;

    // The bounds of the box of the value 1, by variable, which are reset after each candidate
    std::vector<std::optional<Interval>> boundsOne(numberOfVariables);

    auto collectBounds = [&](int binaryIndex, int index, const Interval& zero, const Interval& one)
    {
        if(conditionalRowBudget > 0 && problem->allVariables[index]->properties.type == E_VariableType::Real)
        {
            collectConditionalBound({ binaryIndex, index, 1.0 }, zero.u(), one.u());
            collectConditionalBound({ binaryIndex, index, -1.0 }, -zero.l(), -one.l());
        }
    };

    auto probeCandidates = [&]()
    {
        for(auto& [score, binaryIndex] : candidates)
        {
            if(stopwatch.elapsed() > timeEnd)
            {
                buffer->step.stopReason = "time limit";
                break;
            }

            auto& binary = problem->allVariables[binaryIndex];
            auto boxZero = probe(binaryIndex, 0.0);
            auto boxOne = probe(binaryIndex, 1.0);
            numberOfProbedVariables++;

            if(!boxZero && !boxOne)
            {
                // Neither value is feasible, so the problem is infeasible, which applying both fixings shows
                for(double other : { 1.0, 0.0 })
                {
                    auto edit = PresolveEdit::tightenVariableBounds(binaryIndex, other, other);
                    edit.reason = fmt::format("fix {} to {:g}, since probing shows that {:g} is infeasible",
                        binary->name, other, 1.0 - other);
                    buffer->edits.push_back(edit);
                }

                env->output->outputDebug(fmt::format("  - Probing: both values of {} are infeasible.", binary->name));
                break;
            }

            if(!boxZero || !boxOne)
            {
                // The variable is fixed to the feasible value, so the bounds of its box hold
                double feasibleValue = boxZero ? 0.0 : 1.0;
                auto edit = PresolveEdit::tightenVariableBounds(binaryIndex, feasibleValue, feasibleValue);
                edit.reason = fmt::format("fix {} to {:g}, since probing shows that {:g} is infeasible", binary->name,
                    feasibleValue, 1.0 - feasibleValue);
                buffer->edits.push_back(edit);

                env->output->outputDebug(fmt::format("  - Probing: {} = {:g} is infeasible, so it is fixed to {:g}.",
                    binary->name, 1.0 - feasibleValue, feasibleValue));

                for(auto& [index, bounds] : (boxZero ? *boxZero : *boxOne))
                {
                    if(index != binaryIndex)
                        addBoundEdit(index, bounds,
                            fmt::format("bounds of the box of {} = {:g} in probing", binary->name, feasibleValue));
                }

                continue;
            }

            // The interval hull gives unconditional bounds. For a surviving branch that did not touch a variable,
            // its bound is the one before the probe, including infinity for an artificial bound.
            for(auto& [index, bounds] : *boxOne)
                boundsOne[index] = bounds;

            for(auto& [index, zero] : *boxZero)
            {
                if(index == binaryIndex)
                    continue;

                if(boundsOne[index])
                {
                    auto one = *boundsOne[index];
                    Interval hull(std::min(zero.l(), one.l()), std::max(zero.u(), one.u()));
                    addBoundEdit(
                        index, hull, fmt::format("union of the boxes of both values of {} in probing", binary->name));
                    collectBounds(binaryIndex, index, zero, one);
                    boundsOne[index].reset();
                }
                else if(conditionalRowBudget > 0)
                    collectBounds(binaryIndex, index, zero, problem->allVariables[index]->getBound());
            }

            for(auto& [index, one] : *boxOne)
            {
                if(index != binaryIndex && boundsOne[index] && conditionalRowBudget > 0)
                    collectBounds(binaryIndex, index, problem->allVariables[index]->getBound(), one);

                boundsOne[index].reset();
            }
        }
    };

    auto restoreArtificialBounds = [&]()
    {
        for(auto& S : artificial)
        {
            problem->allVariables[S.index]->properties = S.properties;
            setBounds(S.index, S.lowerBound, S.upperBound);
        }

        problem->restoreNumberOfBoundContradictions(numberOfContradictionsBefore);
    };

    // The problem is only read by a presolve task, so the trial bounds are also restored if the propagation throws
    try
    {
        probeCandidates();
    }
    catch(...)
    {
        restore();
        restoreArtificialBounds();
        throw;
    }

    restoreArtificialBounds();

    std::set<std::string> constraintNames;

    if(!conditionalBounds.empty())
    {
        for(auto& C : problem->numericConstraints)
        {
            if(C->name.rfind("presolve_probe_", 0) == 0)
                constraintNames.insert(C->name);
        }
    }

    auto rowNumber = static_cast<size_t>(record->numberOfAddedProbingConstraints);

    for(auto& bound : conditionalBounds)
    {
        auto [binaryIndex, index, sign] = bound.side;
        // sign*x + (u0 - u1)*b <= u0. Round the coefficient down so the bound at b=1 is not strengthened.
        double coefficient = std::nextafter(bound.atZero - bound.atOne, -SHOT_DBL_MAX);
        double rhs = std::nextafter(bound.atZero, SHOT_DBL_MAX);

        if(!std::isfinite(coefficient) || rhs >= SHOT_DBL_MAX)
            continue;

        std::string name;

        do
            name = fmt::format("presolve_probe_{}", rowNumber++);
        while(!constraintNames.insert(name).second);

        auto edit = PresolveEdit::addLinearConstraint(
            { { index, sign }, { binaryIndex, coefficient } }, SHOT_DBL_MIN, rhs, name);
        edit.reason = "bound implied by the two values of " + problem->allVariables[binaryIndex]->name;
        buffer->edits.push_back(std::move(edit));
    }

    buffer->step.numberOfPasses = numberOfProbedVariables;
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    record->probingTime += buffer->step.time;

    env->output->outputDebug(fmt::format("  - Probing: {} of {} candidate binary variables probed, {} edits.",
        numberOfProbedVariables, candidates.size(), buffer->edits.size()));
}

std::string TaskPresolveProbing::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
