/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "FeasibilityBasedBoundTightening.h"

#include "../Output.h"
#include "../Settings.h"
#include "../Timer.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <vector>

namespace SHOT
{

BoundTighteningResult FeasibilityBasedBoundTightening::run(ProblemPtr problem, const std::string& timer)
{
    auto& env = problem->env;

    std::string usedTimer = timer;

    if(usedTimer.empty())
        usedTimer = problem->properties.isReformulated ? "PresolveFBBTReformulated" : "PresolveFBBTOriginal";

    env->timing->startTimer(usedTimer);
    // A new timer is not running until it is restarted
    Timer stopwatch("FBBT");
    stopwatch.restart();

    int numberOfIterations = env->settings->getSetting<int>("Presolve.FeasibilityBased.MaxPasses");
    double timeLimit = env->settings->getSetting<double>("Presolve.FeasibilityBased.TimeLimit");
    bool useNonlinearBoundTightening = env->settings->getSetting<bool>("Presolve.FeasibilityBased.UseNonlinear");

    bool stopTightening = false;

    // The bound tightening is also stopped by the time limit of the solver, since it is performed when the problem is
    // set, and the solution time would otherwise run over the limit before the solution has even started
    double timeLeft = env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total");
    double timeEnd = std::min(timeLimit, std::max(timeLeft, 0.0));

    // The flags count variables tightened for the first time. Keep the bounds of the others so that a
    // further improvement from this step is counted as well.
    std::vector<std::pair<const Variable*, Interval>> previouslyTightened;

    for(const auto& variable : problem->allVariables)
    {
        if(variable->properties.hasLowerBoundBeenTightened || variable->properties.hasUpperBoundBeenTightened)
            previouslyTightened.emplace_back(variable.get(), Interval(variable->lowerBound, variable->upperBound));
    }

    int numberOfContradictionsBefore = problem->numberOfBoundContradictions;
    int numberOfPasses = 0;
    bool anyBoundsUpdated = false;

    // The constraints in the order of a pass: the linear, quadratic and, if used, nonlinear ones
    std::vector<NumericConstraintPtr> constraints;
    constraints.reserve(problem->linearConstraints.size() + problem->quadraticConstraints.size()
        + (useNonlinearBoundTightening ? problem->nonlinearConstraints.size() : 0));

    // Tightening with a constraint only reads and changes the bounds of its variables, so it gives the same bounds
    // again unless one of them has changed since it was last used, also by the constraint itself. Later passes skip
    // the other constraints. The indexes of the variables of constraint c are at [variableStart[c],
    // variableStart[c + 1]) in variableIndexes, and a constraint with a variable that is not in the problem at its
    // index is used in every pass.
    size_t numberOfVariables = problem->allVariables.size();
    std::vector<size_t> variableStart;
    std::vector<int> variableIndexes;
    std::vector<bool> isAlwaysUsed;
    variableStart.reserve(constraints.capacity() + 1);
    isAlwaysUsed.reserve(constraints.capacity());

    auto addVariable = [&](const VariablePtr& V)
    {
        int index = V->getIndex();

        if(index < 0 || index >= static_cast<int>(numberOfVariables) || problem->allVariables[index] != V)
            isAlwaysUsed.back() = true;
        else
            variableIndexes.push_back(index);
    };

    auto startConstraint = [&](const NumericConstraintPtr& C)
    {
        constraints.push_back(C);
        variableStart.push_back(variableIndexes.size());
        isAlwaysUsed.push_back(false);
    };

    // The terms of a constraint can have a variable several times
    auto endConstraint = [&]()
    {
        auto first = variableIndexes.begin() + static_cast<std::ptrdiff_t>(variableStart.back());
        std::sort(first, variableIndexes.end());
        variableIndexes.erase(std::unique(first, variableIndexes.end()), variableIndexes.end());
    };

    auto addLinearTerms = [&](const LinearTerms& terms)
    {
        for(auto& T : terms)
            addVariable(T->variable);
    };

    auto addQuadraticTerms = [&](const QuadraticTerms& terms)
    {
        for(auto& T : terms)
        {
            addVariable(T->firstVariable);
            addVariable(T->secondVariable);
        }
    };

    for(auto& C : problem->linearConstraints)
    {
        startConstraint(C);
        addLinearTerms(C->linearTerms);
        endConstraint();
    }

    for(auto& C : problem->quadraticConstraints)
    {
        startConstraint(C);
        addLinearTerms(C->linearTerms);
        addQuadraticTerms(C->quadraticTerms);
        endConstraint();
    }

    if(useNonlinearBoundTightening)
    {
        for(auto& C : problem->nonlinearConstraints)
        {
            startConstraint(C);
            addLinearTerms(C->linearTerms);
            addQuadraticTerms(C->quadraticTerms);

            for(auto& T : C->monomialTerms)
            {
                for(auto& V : T->variables)
                    addVariable(V);
            }

            for(auto& T : C->signomialTerms)
            {
                for(auto& E : T->elements)
                    addVariable(E->variable);
            }

            if(C->nonlinearExpression)
            {
                Variables variables;
                C->nonlinearExpression->appendNonlinearVariables(variables);

                for(auto& V : variables)
                    addVariable(V);
            }

            endConstraint();
        }
    }

    variableStart.push_back(variableIndexes.size());

    // Each use of a constraint gets the next stamp. A variable has the stamp of the use that last changed its bounds,
    // which are kept to find the changes.
    std::vector<size_t> lastUseOfConstraint(constraints.size(), 0);
    std::vector<size_t> lastChangeOfVariable(numberOfVariables, 0);
    std::vector<double> lowerBounds(numberOfVariables);
    std::vector<double> upperBounds(numberOfVariables);
    size_t stamp = 0;

    for(size_t i = 0; i < numberOfVariables; i++)
    {
        lowerBounds[i] = problem->allVariables[i]->lowerBound;
        upperBounds[i] = problem->allVariables[i]->upperBound;
    }

    auto hasChangedVariable = [&](size_t c)
    {
        if(isAlwaysUsed[c] || lastUseOfConstraint[c] == 0)
            return (true);

        for(size_t k = variableStart[c]; k < variableStart[c + 1]; k++)
        {
            if(lastChangeOfVariable[variableIndexes[k]] >= lastUseOfConstraint[c])
                return (true);
        }

        return (false);
    };

    for(int i = 0; i < numberOfIterations; i++)
    {
        bool boundsUpdated = false;
        numberOfPasses++;

        env->output->outputDebug(fmt::format("  Bound tightening pass {} of {}.", i + 1, numberOfIterations));

        for(size_t c = 0; c < constraints.size(); c++)
        {
            if(stopwatch.elapsed() > timeEnd)
            {
                stopTightening = true;
                break;
            }

            if(!hasChangedVariable(c))
                continue;

            stamp++;
            lastUseOfConstraint[c] = stamp;

            boundsUpdated = problem->doFBBTOnConstraint(constraints[c], stopwatch, timeEnd) || boundsUpdated;

            for(size_t k = variableStart[c]; k < variableStart[c + 1]; k++)
            {
                int index = variableIndexes[k];
                auto& V = problem->allVariables[index];

                if(V->lowerBound != lowerBounds[index] || V->upperBound != upperBounds[index])
                {
                    lowerBounds[index] = V->lowerBound;
                    upperBounds[index] = V->upperBound;
                    lastChangeOfVariable[index] = stamp;
                }
            }
        }

        anyBoundsUpdated = anyBoundsUpdated || boundsUpdated;

        if(stopTightening || !boundsUpdated)
            break;
    }

    // The bounds of the original variables tightened in the reformulated problem are also bounds in the original
    // problem
    if(anyBoundsUpdated)
        problem->copyTightenedBoundsToOriginalProblem();

    int numberOfTightenedVariablesAfter
        = static_cast<int>(std::count_if(problem->allVariables.begin(), problem->allVariables.end(), [](auto V)
            { return (V->properties.hasLowerBoundBeenTightened || V->properties.hasUpperBoundBeenTightened); }));

    BoundTighteningResult result;
    result.numberOfTightenedVariables = numberOfTightenedVariablesAfter - static_cast<int>(previouslyTightened.size());
    result.hasNewlyTightenedVariable = result.numberOfTightenedVariables > 0;

    if(anyBoundsUpdated)
    {
        for(const auto& [variable, before] : previouslyTightened)
        {
            if(variable->lowerBound > before.l() || variable->upperBound < before.u())
                ++result.numberOfTightenedVariables;
        }
    }

    result.numberOfContradictions = problem->numberOfBoundContradictions - numberOfContradictionsBefore;
    result.isInterrupted = stopTightening;
    result.numberOfPasses = numberOfPasses;

    stopwatch.stop();
    result.time = stopwatch.elapsed();
    env->timing->stopTimer(usedTimer);

    env->output->outputDebug(fmt::format("  - Feasibility-based: {} variables tightened in {} {}, {} contradicting "
                                         "bounds, in {:.2f} s{}.",
        result.numberOfTightenedVariables, numberOfPasses, numberOfPasses == 1 ? "pass" : "passes",
        result.numberOfContradictions, result.time, result.isInterrupted ? " (stopped: time limit)" : ""));

    return (result);
}

} // namespace SHOT
