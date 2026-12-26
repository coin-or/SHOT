/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "FeasibilityRestarts.h"

#include "../Settings.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <cmath>

namespace SHOT
{

namespace
{
    bool isDiscrete(const VariablePtr& variable)
    {
        return (variable->properties.type == E_VariableType::Binary
            || variable->properties.type == E_VariableType::Integer
            || variable->properties.type == E_VariableType::Semiinteger);
    }

    // Whether a term keeps a nonlinear dependence on the continuous variables when the discrete ones are fixed
    bool hasNonlinearContinuousTerm(const QuadraticTerms& terms)
    {
        return (std::any_of(terms.begin(), terms.end(), [](const QuadraticTermPtr& T)
            { return (!isDiscrete(T->firstVariable) && !isDiscrete(T->secondVariable)); }));
    }

    bool hasNonlinearContinuousTerm(const MonomialTerms& terms)
    {
        return (std::any_of(terms.begin(), terms.end(),
            [](const MonomialTermPtr& T)
            {
                return (std::count_if(T->variables.begin(), T->variables.end(),
                            [](const VariablePtr& V) { return (!isDiscrete(V)); })
                    > 1);
            }));
    }

    bool hasNonlinearContinuousTerm(const SignomialTerms& terms)
    {
        return (std::any_of(terms.begin(), terms.end(),
            [](const SignomialTermPtr& T)
            {
                return (std::any_of(T->elements.begin(), T->elements.end(),
                    [](const SignomialElementPtr& E) { return (!isDiscrete(E->variable) && E->power != 1.0); }));
            }));
    }

    bool hasContinuousVariable(const Variables& variables)
    {
        return (std::any_of(variables.begin(), variables.end(), [](const VariablePtr& V) { return (!isDiscrete(V)); }));
    }

    // The relative size of a perturbation of a variable, see FeasibilityRestarts::perturb()
    const double perturbationSize = 0.25;

    // Two starting points closer than this in each variable, relative to max(1, |value|), are the same point
    const double duplicateTolerance = 1e-3;

    // The number of times a consensus step is halved when the functions have no finite value at its end
    const int maxStepHalvings = 5;
} // namespace

FeasibilityRestarts::FeasibilityRestarts(EnvironmentPtr envPtr, ProblemPtr sourceProblem)
    : env(envPtr), problem(sourceProblem)
{
    for(auto& C : problem->quadraticConstraints)
    {
        if(C->properties.convexity > E_Convexity::Convex && hasNonlinearContinuousTerm(C->quadraticTerms))
        {
            isFixedProblemNonconvex = true;
            return;
        }
    }

    for(auto& C : problem->nonlinearConstraints)
    {
        if(C->properties.convexity <= E_Convexity::Convex)
            continue;

        if(hasNonlinearContinuousTerm(C->quadraticTerms) || hasNonlinearContinuousTerm(C->monomialTerms)
            || hasNonlinearContinuousTerm(C->signomialTerms)
            || hasContinuousVariable(C->variablesInNonlinearExpression))
        {
            isFixedProblemNonconvex = true;
            return;
        }
    }

    auto objective = problem->objectiveFunction;
    auto convexity = objective->properties.convexity;

    bool isObjectiveConvex = convexity == E_Convexity::Linear
        || (objective->properties.isMinimize && convexity == E_Convexity::Convex)
        || (!objective->properties.isMinimize && convexity == E_Convexity::Concave);

    if(isObjectiveConvex)
        return;

    if(auto quadraticObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective);
        quadraticObjective && hasNonlinearContinuousTerm(quadraticObjective->quadraticTerms))
    {
        isFixedProblemNonconvex = true;
        return;
    }

    if(auto nonlinearObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective); nonlinearObjective
        && (hasNonlinearContinuousTerm(nonlinearObjective->monomialTerms)
            || hasNonlinearContinuousTerm(nonlinearObjective->signomialTerms)
            || hasContinuousVariable(nonlinearObjective->variablesInNonlinearExpression)))
    {
        isFixedProblemNonconvex = true;
    }
}

std::optional<double> FeasibilityRestarts::calculateScaledViolation(const VectorDouble& point)
{
    return (calculateScaledViolation(point, false));
}

std::optional<double> FeasibilityRestarts::calculateScaledViolation(
    const VectorDouble& point, bool onlyWithFreeVariables)
{
    double maxViolation = 0.0;

    for(size_t i = 0; i < problem->numericConstraints.size(); i++)
    {
        if(onlyWithFreeVariables && i < hasOnlyFixedVariables.size() && hasOnlyFixedVariables[i])
            continue;

        auto& C = problem->numericConstraints[i];
        double value = C->calculateFunctionValue(point);

        if(!std::isfinite(value))
            return (std::nullopt);

        // Both sides of a constraint, e.g., of an equality constraint, are checked
        if(value > C->valueRHS)
            maxViolation = std::max(maxViolation, (value - C->valueRHS) / std::max(1.0, std::abs(C->valueRHS)));
        else if(value < C->valueLHS)
            maxViolation = std::max(maxViolation, (C->valueLHS - value) / std::max(1.0, std::abs(C->valueLHS)));
    }

    return (maxViolation);
}

bool FeasibilityRestarts::hasFiniteObjectiveValue(const VectorDouble& point)
{
    return (std::isfinite(problem->objectiveFunction->calculateValue(point)));
}

VectorDouble FeasibilityRestarts::takeConsensusSteps(
    const VectorDouble& point, const std::vector<bool>& isFixed, int maxSteps)
{
    auto& constraints = problem->numericConstraints;
    size_t numberOfVariables = static_cast<size_t>(problem->properties.numberOfVariables);

    hasOnlyFixedVariables.assign(constraints.size(), true);

    for(size_t i = 0; i < constraints.size(); i++)
    {
        for(auto& V : *constraints[i]->getGradientSparsityPattern())
        {
            if(!isFixed[V->getIndex()])
            {
                hasOnlyFixedVariables[i] = false;
                break;
            }
        }
    }

    VectorDouble lowerBounds(numberOfVariables);
    VectorDouble upperBounds(numberOfVariables);

    for(auto& V : problem->allVariables)
    {
        lowerBounds[V->getIndex()] = V->lowerBound;
        upperBounds[V->getIndex()] = V->upperBound;
    }

    double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

    VectorDouble current(point);
    VectorDouble best(point);

    auto currentViolation = calculateScaledViolation(current, true);

    if(!currentViolation)
        return (best);

    double bestViolation = *currentViolation;

    for(int step = 0; step < maxSteps && *currentViolation > tolerance; step++)
    {
        VectorDouble sums(numberOfVariables, 0.0);
        std::vector<int> counts(numberOfVariables, 0);
        bool hasViolatedConstraint = false;

        for(size_t i = 0; i < constraints.size(); i++)
        {
            if(hasOnlyFixedVariables[i])
                continue;

            auto& C = constraints[i];
            double value = C->calculateFunctionValue(current);
            double bound;

            if(value > C->valueRHS)
                bound = C->valueRHS;
            else if(value < C->valueLHS)
                bound = C->valueLHS;
            else
                continue;

            double residual = value - bound;

            if(std::abs(residual) / std::max(1.0, std::abs(bound)) <= tolerance)
                continue;

            auto gradient = C->calculateGradient(current, true);
            double squaredNorm = 0.0;

            for(auto& G : gradient)
            {
                if(!isFixed[G.first->getIndex()])
                    squaredNorm += G.second * G.second;
            }

            if(!(squaredNorm > 1e-20) || !std::isfinite(squaredNorm))
                continue;

            // The Newton step of the linearization of the constraint to its bound
            for(auto& G : gradient)
            {
                int index = G.first->getIndex();

                if(isFixed[index])
                    continue;

                sums[index] -= residual * G.second / squaredNorm;
                counts[index]++;
            }

            hasViolatedConstraint = true;
        }

        if(!hasViolatedConstraint)
            break;

        VectorDouble direction(numberOfVariables, 0.0);

        for(size_t j = 0; j < numberOfVariables; j++)
        {
            if(counts[j] > 0)
                direction[j] = sums[j] / counts[j];
        }

        // A step can end where a function is undefined, e.g., a logarithm of a negative value, and is then shortened
        VectorDouble trial;
        std::optional<double> trialViolation;
        double stepLength = 1.0;

        for(int halving = 0; halving <= maxStepHalvings; halving++)
        {
            trial = current;

            for(size_t j = 0; j < numberOfVariables; j++)
            {
                if(direction[j] != 0.0)
                    trial[j] = std::clamp(current[j] + stepLength * direction[j], lowerBounds[j], upperBounds[j]);
            }

            trialViolation = calculateScaledViolation(trial, true);

            if(trialViolation && hasFiniteObjectiveValue(trial))
                break;

            trialViolation = std::nullopt;
            stepLength *= 0.5;
        }

        if(!trialViolation)
            break;

        numberOfConsensusSteps++;
        current = trial;
        currentViolation = trialViolation;

        if(*currentViolation < bestViolation)
        {
            best = current;
            bestViolation = *currentViolation;
        }
    }

    return (best);
}

double FeasibilityRestarts::getNextRandomNumber()
{
    // SplitMix64, mapped to [-1, 1]
    randomState += 0x9E3779B97F4A7C15ull;
    uint64_t z = randomState;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    z = z ^ (z >> 31);

    return (2.0 * static_cast<double>(z >> 11) / 9007199254740992.0 - 1.0);
}

VectorDouble FeasibilityRestarts::perturb(const VectorDouble& point, const std::vector<bool>& isFixed)
{
    VectorDouble perturbed(point);

    // Each variable moves by up to a fraction of max(1, |value|), and at most of the same fraction of its domain
    for(auto& V : problem->allVariables)
    {
        int index = V->getIndex();

        if(isFixed[index])
            continue;

        double scale = std::max(1.0, std::abs(point[index]));

        if(V->lowerBound > SHOT_DBL_MIN && V->upperBound < SHOT_DBL_MAX)
            scale = std::min(scale, V->upperBound - V->lowerBound);

        perturbed[index]
            = std::clamp(point[index] + perturbationSize * scale * getNextRandomNumber(), V->lowerBound, V->upperBound);
    }

    return (perturbed);
}

bool FeasibilityRestarts::areSamePoints(
    const VectorDouble& first, const VectorDouble& second, const std::vector<bool>& isFixed)
{
    for(size_t j = 0; j < isFixed.size(); j++)
    {
        if(isFixed[j])
            continue;

        double scale = std::max({ 1.0, std::abs(first[j]), std::abs(second[j]) });

        if(std::abs(first[j] - second[j]) > duplicateTolerance * scale)
            return (false);
    }

    return (true);
}

std::vector<VectorDouble> FeasibilityRestarts::createStarts(const VectorInteger& fixedVariableIndexes,
    const VectorDouble& fixedVariableValues, const std::vector<VectorDouble>& seeds,
    const std::vector<VectorDouble>& triedStarts, int numberOfStarts)
{
    size_t numberOfVariables = static_cast<size_t>(problem->properties.numberOfVariables);
    std::vector<bool> isFixed(numberOfVariables, false);

    for(auto I : fixedVariableIndexes)
        isFixed[I] = true;

    // The seeds get the values of the fixed variables and are moved within the bounds of the others
    std::vector<VectorDouble> initialPoints;

    for(auto& S : seeds)
    {
        if(S.size() < numberOfVariables)
            continue;

        VectorDouble point(S);

        for(size_t k = 0; k < fixedVariableIndexes.size(); k++)
            point[fixedVariableIndexes[k]] = fixedVariableValues[k];

        bool isFinite = true;

        for(auto& V : problem->allVariables)
        {
            int index = V->getIndex();

            if(isFixed[index])
                continue;

            if(!std::isfinite(point[index]))
            {
                isFinite = false;
                break;
            }

            point[index] = std::clamp(point[index], V->lowerBound, V->upperBound);
        }

        if(isFinite)
            initialPoints.push_back(point);
    }

    if(initialPoints.empty() || numberOfStarts <= 0)
        return { };

    for(int k = 0; k < numberOfStarts; k++)
        initialPoints.push_back(perturb(initialPoints[0], isFixed));

    int maxSteps = env->settings->getSetting<int>("Primal.FixedInteger.Restarts.ConsensusSteps");
    double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");
    double timeLimit = env->settings->getSetting<double>("Termination.TimeLimit");
    double sign = problem->objectiveFunction->properties.isMinimize ? 1.0 : -1.0;

    struct Start
    {
        VectorDouble point;
        double violation;
        double objectiveValue;
    };

    std::vector<Start> starts;

    for(auto& P : initialPoints)
    {
        if(env->timing->getElapsedTime("Total") >= timeLimit)
            break;

        // A point where the functions have no finite value cannot start the NLP solver
        if(!calculateScaledViolation(P, false) || !hasFiniteObjectiveValue(P))
            continue;

        auto point = takeConsensusSteps(P, isFixed, maxSteps);
        auto violation = calculateScaledViolation(point, true);

        if(!violation)
            continue;

        auto isSame = [&](const VectorDouble& other) { return (areSamePoints(point, other, isFixed)); };

        if(std::any_of(triedStarts.begin(), triedStarts.end(),
               [&](const VectorDouble& T) { return (T.size() >= numberOfVariables && isSame(T)); })
            || std::any_of(starts.begin(), starts.end(), [&](const Start& S) { return (isSame(S.point)); }))
            continue;

        double objectiveValue = sign * problem->objectiveFunction->calculateValue(point);
        starts.push_back({ std::move(point), *violation, objectiveValue });
    }

    // The points that fulfil the constraints within the tolerance are ranked by their objective values
    std::stable_sort(starts.begin(), starts.end(),
        [&](const Start& first, const Start& second)
        {
            double firstViolation = std::max(first.violation, tolerance);
            double secondViolation = std::max(second.violation, tolerance);

            if(firstViolation != secondViolation)
                return (firstViolation < secondViolation);

            return (first.objectiveValue < second.objectiveValue);
        });

    std::vector<VectorDouble> points;

    for(auto& S : starts)
    {
        if(static_cast<int>(points.size()) >= numberOfStarts)
            break;

        points.push_back(std::move(S.point));
    }

    return (points);
}
} // namespace SHOT
