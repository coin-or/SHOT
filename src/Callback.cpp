/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Callback.h"

#include "DualSolver.h"
#include "Iteration.h"
#include "Output.h"
#include "Results.h"
#include "TaskHandler.h"
#include "Timing.h"

#include "MIPSolver/IMIPSolver.h"
#include "Model/ObjectiveFunction.h"
#include "Model/Problem.h"

#include "spdlog/fmt/fmt.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace SHOT
{

namespace
{
    // Set while the callbacks are called on this thread, so that a callback that causes callbacks to be called, or
    // registers or removes one, is detected instead of deadlocking on the mutex of the handler
    thread_local bool isInvokingCallbacks = false;

    struct InvocationGuard
    {
        InvocationGuard() { isInvokingCallbacks = true; }
        ~InvocationGuard() { isInvokingCallbacks = false; }
    };

    void throwIfInvoking(const std::string& action)
    {
        if(isInvokingCallbacks)
            throw std::logic_error("A callback cannot " + action);
    }
} // namespace

std::string getCallbackLocationName(E_CallbackLocation location)
{
    switch(location)
    {
    case E_CallbackLocation::None:
        return ("None");
    case E_CallbackLocation::InteriorPointSearch:
        return ("InteriorPointSearch");
    case E_CallbackLocation::DualBoundUpdate:
        return ("DualBoundUpdate");
    case E_CallbackLocation::PrimalCandidateSearch:
        return ("PrimalCandidateSearch");
    case E_CallbackLocation::PrimalCandidateCheck:
        return ("PrimalCandidateCheck");
    case E_CallbackLocation::NewPrimalSolution:
        return ("NewPrimalSolution");
    case E_CallbackLocation::TerminationCheck:
        return ("TerminationCheck");
    case E_CallbackLocation::HyperplaneSelection:
        return ("HyperplaneSelection");
    case E_CallbackLocation::BoundsUpdated:
        return ("BoundsUpdated");
    case E_CallbackLocation::BoundTightening:
        return ("BoundTightening");
    case E_CallbackLocation::Presolve:
        return ("Presolve");
    }

    return ("Unknown");
}

CallbackContext::CallbackContext(EnvironmentPtr envPtr, E_CallbackLocation location)
    : location(location)
    , env(envPtr)
    , originalProblem(envPtr->problem)
    , presolvedProblem(envPtr->isPresolved ? envPtr->presolvedProblem : nullptr)
    , reformulatedProblem(envPtr->reformulatedProblem)
{
    const double infinity = std::numeric_limits<double>::infinity();

    if(originalProblem)
        minimization = originalProblem->objectiveFunction->properties.isMinimize;

    if(env->results->getNumberOfIterations() > 0)
        iterationNumber = env->results->getCurrentIteration()->iterationNumber;

    // Before the elapsed time, so that the integral, which is up to the solution time, is not over a later time. The
    // time is read once, so that the integral and the average gap are over the same time.
    primalDualIntegralTime = env->results->getPrimalDualIntegralTime();
    primalDualIntegral = env->results->boundHistory.getPrimalDualIntegral(primalDualIntegralTime);
    averagePrimalDualGap = env->results->getAveragePrimalDualGap(primalDualIntegralTime);
    primalIntegral = env->results->boundHistory.getPrimalIntegral(primalDualIntegralTime);
    averagePrimalGap = env->results->getAveragePrimalGap(primalDualIntegralTime);
    dualIntegral = env->results->boundHistory.getDualIntegral(primalDualIntegralTime);
    averageDualGap = env->results->getAverageDualGap(primalDualIntegralTime);

    elapsedTime = env->timing->getElapsedTime("Total");

    // SHOT uses NaN for a dual bound that has not been set yet, and the largest double for a missing primal bound
    auto isUnavailable = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };

    double currentDualBound = env->results->getCurrentDualBound();
    dualBound = isUnavailable(currentDualBound) ? (minimization ? -infinity : infinity) : currentDualBound;

    double currentGlobalDualBound = env->results->getGlobalDualBound();
    globalDualBound
        = isUnavailable(currentGlobalDualBound) ? (minimization ? -infinity : infinity) : currentGlobalDualBound;

    primalSolutionAvailable = env->results->hasPrimalSolution();

    double currentPrimalBound = primalSolutionAvailable ? env->results->getPrimalBound() : SHOT_DBL_MAX;
    primalBound = isUnavailable(currentPrimalBound) ? (minimization ? infinity : -infinity) : currentPrimalBound;

    if(std::isinf(dualBound) || std::isinf(primalBound))
    {
        relativeGap = infinity;
        absoluteGap = infinity;
    }
    else
    {
        relativeGap = env->results->getRelativeCurrentObjectiveGap();
        absoluteGap = env->results->getAbsoluteCurrentObjectiveGap();
    }

    terminationPending = env->tasks->isTerminated();
    finalizing = env->tasks->isFinalizing();

    solutionStatistics = env->solutionStatistics;
}

void CallbackContext::checkValid() const
{
    if(!valid)
    {
        throw CallbackContextExpired("The context of a callback at location " + getCallbackLocationName(location)
            + " was used after the callback returned.");
    }
}

bool CallbackContext::isMinimization() const
{
    checkValid();
    return (minimization);
}

int CallbackContext::getIterationNumber() const
{
    checkValid();
    return (iterationNumber);
}

double CallbackContext::getElapsedTime() const
{
    checkValid();
    return (elapsedTime);
}

double CallbackContext::getDualBound() const
{
    checkValid();
    return (dualBound);
}

double CallbackContext::getGlobalDualBound() const
{
    checkValid();
    return (globalDualBound);
}

double CallbackContext::getPrimalDualIntegral() const
{
    checkValid();
    return (primalDualIntegral);
}

double CallbackContext::getAveragePrimalDualGap() const
{
    checkValid();
    return (averagePrimalDualGap);
}

double CallbackContext::getPrimalDualIntegralTime() const
{
    checkValid();
    return (primalDualIntegralTime);
}

std::optional<double> CallbackContext::getPrimalIntegral() const
{
    checkValid();
    return (primalIntegral);
}

std::optional<double> CallbackContext::getAveragePrimalGap() const
{
    checkValid();
    return (averagePrimalGap);
}

std::optional<double> CallbackContext::getDualIntegral() const
{
    checkValid();
    return (dualIntegral);
}

std::optional<double> CallbackContext::getAverageDualGap() const
{
    checkValid();
    return (averageDualGap);
}

double CallbackContext::getPrimalBound() const
{
    checkValid();
    return (primalBound);
}

double CallbackContext::getRelativeGap() const
{
    checkValid();
    return (relativeGap);
}

double CallbackContext::getAbsoluteGap() const
{
    checkValid();
    return (absoluteGap);
}

SolutionStatistics CallbackContext::getSolutionStatistics() const
{
    checkValid();
    return (solutionStatistics);
}

ProblemPtr CallbackContext::getOriginalProblem() const
{
    checkValid();
    return (originalProblem);
}

ProblemPtr CallbackContext::getPresolvedProblem() const
{
    checkValid();
    return (presolvedProblem);
}

ProblemPtr CallbackContext::getReformulatedProblem() const
{
    checkValid();
    return (reformulatedProblem);
}

bool CallbackContext::hasPrimalSolution() const
{
    checkValid();
    return (primalSolutionAvailable);
}

VectorDouble CallbackContext::getPrimalSolution() const
{
    checkValid();

    if(!primalSolutionAvailable)
        throw std::logic_error("There is no primal solution.");

    return (env->results->primalSolution);
}

void CallbackContext::terminate()
{
    checkValid();
    terminationRequested = true;
}

bool CallbackContext::isTerminationRequested() const
{
    checkValid();
    return (terminationRequested);
}

bool CallbackContext::isTerminationPending() const
{
    checkValid();
    return (terminationPending);
}

bool CallbackContext::isFinalizing() const
{
    checkValid();
    return (finalizing);
}

void CallbackContext::invalidate()
{
    valid = false;

    env.reset();
    originalProblem.reset();
    presolvedProblem.reset();
    reformulatedProblem.reset();

    releaseData();
}

void CallbackContext::discardActions() { terminationRequested = false; }

void CallbackContext::validatePoint(
    const VectorDouble& point, bool allowOriginal, bool allowReformulated, const std::string& description) const
{
    int originalSize = originalProblem ? originalProblem->properties.numberOfVariables : -1;
    int reformulatedSize = reformulatedProblem ? reformulatedProblem->properties.numberOfVariables : -1;
    int size = static_cast<int>(point.size());

    if(!((allowOriginal && size == originalSize) || (allowReformulated && size == reformulatedSize)))
    {
        std::string expected;

        if(allowOriginal && allowReformulated && originalSize != reformulatedSize)
            expected = std::to_string(originalSize) + " (original problem) or " + std::to_string(reformulatedSize)
                + " (reformulated problem)";
        else
            expected = std::to_string(allowOriginal ? originalSize : reformulatedSize);

        throw std::invalid_argument(
            description + " has " + std::to_string(size) + " values, but " + expected + " are required.");
    }

    for(size_t i = 0; i < point.size(); i++)
    {
        if(!std::isfinite(point[i]))
            throw std::invalid_argument(description + " has a value that is not finite at index " + std::to_string(i)
                + ": " + std::to_string(point[i]) + ".");
    }
}

PrimalCandidateCheckContext::PrimalCandidateCheckContext(
    EnvironmentPtr envPtr, VectorDouble candidatePoint, double candidateObjective, E_PrimalSolutionSource source)
    : CallbackContext(envPtr, Location)
    , point(std::move(candidatePoint))
    , objectiveValue(candidateObjective)
    , sourceType(source)
{
}

const VectorDouble& PrimalCandidateCheckContext::getPoint() const
{
    checkValid();
    return (point);
}

double PrimalCandidateCheckContext::getObjectiveValue() const
{
    checkValid();
    return (objectiveValue);
}

E_PrimalSolutionSource PrimalCandidateCheckContext::getSource() const
{
    checkValid();
    return (sourceType);
}

void PrimalCandidateCheckContext::rejectCandidate()
{
    checkValid();
    rejected = true;
}

bool PrimalCandidateCheckContext::isCandidateRejected() const
{
    checkValid();
    return (rejected);
}

void PrimalCandidateCheckContext::discardActions()
{
    CallbackContext::discardActions();
    rejected = false;
}

void PrimalCandidateCheckContext::releaseData() { VectorDouble().swap(point); }

NewPrimalSolutionContext::NewPrimalSolutionContext(EnvironmentPtr envPtr, VectorDouble solutionPoint,
    double solutionObjective, E_PrimalSolutionSource source, bool isIncumbentSolution)
    : CallbackContext(envPtr, Location)
    , point(std::move(solutionPoint))
    , objectiveValue(solutionObjective)
    , sourceType(source)
    , incumbent(isIncumbentSolution)
{
}

const VectorDouble& NewPrimalSolutionContext::getPoint() const
{
    checkValid();
    return (point);
}

double NewPrimalSolutionContext::getObjectiveValue() const
{
    checkValid();
    return (objectiveValue);
}

E_PrimalSolutionSource NewPrimalSolutionContext::getSource() const
{
    checkValid();
    return (sourceType);
}

bool NewPrimalSolutionContext::isIncumbent() const
{
    checkValid();
    return (incumbent);
}

void NewPrimalSolutionContext::releaseData() { VectorDouble().swap(point); }

BoundsUpdatedContext::BoundsUpdatedContext(
    EnvironmentPtr envPtr, double previousPrimal, double previousDual, double previousGlobalDual)
    : CallbackContext(envPtr, Location)
{
    const bool isMinimization = envPtr->problem->objectiveFunction->properties.isMinimize;
    const double infinity = std::numeric_limits<double>::infinity();
    auto unavailable = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };

    previousPrimalBound = unavailable(previousPrimal) ? (isMinimization ? infinity : -infinity) : previousPrimal;
    previousDualBound = unavailable(previousDual) ? (isMinimization ? -infinity : infinity) : previousDual;
    previousGlobalDualBound
        = unavailable(previousGlobalDual) ? (isMinimization ? -infinity : infinity) : previousGlobalDual;

    primalBoundChanged = (previousPrimalBound != getPrimalBound());
    dualBoundChanged = (previousDualBound != getDualBound());
    globalDualBoundChanged = (previousGlobalDualBound != getGlobalDualBound());
}

double BoundsUpdatedContext::getPreviousPrimalBound() const
{
    checkValid();
    return (previousPrimalBound);
}

double BoundsUpdatedContext::getPreviousDualBound() const
{
    checkValid();
    return (previousDualBound);
}

double BoundsUpdatedContext::getPreviousGlobalDualBound() const
{
    checkValid();
    return (previousGlobalDualBound);
}

bool BoundsUpdatedContext::isPrimalBoundChanged() const
{
    checkValid();
    return (primalBoundChanged);
}

bool BoundsUpdatedContext::isDualBoundChanged() const
{
    checkValid();
    return (dualBoundChanged);
}

bool BoundsUpdatedContext::isGlobalDualBoundChanged() const
{
    checkValid();
    return (globalDualBoundChanged);
}

bool BoundsUpdatedContext::hasChanged() const
{
    checkValid();
    return (primalBoundChanged || dualBoundChanged || globalDualBoundChanged);
}

DualBoundUpdateContext::DualBoundUpdateContext(EnvironmentPtr envPtr) : CallbackContext(envPtr, Location) { }

void DualBoundUpdateContext::setDualBound(double value)
{
    checkValid();

    if(!std::isfinite(value))
        throw std::invalid_argument("The dual bound must be finite, but it is " + std::to_string(value) + ".");

    if(!proposedDualBound.has_value())
        proposedDualBound = value;
    else if(isMinimization())
        proposedDualBound = std::max(*proposedDualBound, value);
    else
        proposedDualBound = std::min(*proposedDualBound, value);
}

std::optional<double> DualBoundUpdateContext::getProposedDualBound() const
{
    checkValid();
    return (proposedDualBound);
}

void DualBoundUpdateContext::discardActions()
{
    CallbackContext::discardActions();
    proposedDualBound.reset();
}

PrimalCandidateSearchContext::PrimalCandidateSearchContext(EnvironmentPtr envPtr)
    : CallbackContext(envPtr, Location) { }

void PrimalCandidateSearchContext::addPrimalSolution(const VectorDouble& point)
{
    checkValid();
    validatePoint(point, true, true, "The primal solution");
    addedPrimalSolutions.push_back(point);
}

const std::vector<VectorDouble>& PrimalCandidateSearchContext::getAddedPrimalSolutions() const
{
    checkValid();
    return (addedPrimalSolutions);
}

void PrimalCandidateSearchContext::discardActions()
{
    CallbackContext::discardActions();
    addedPrimalSolutions.clear();
}

void PrimalCandidateSearchContext::releaseData() { std::vector<VectorDouble>().swap(addedPrimalSolutions); }

HyperplaneSelectionContext::HyperplaneSelectionContext(EnvironmentPtr envPtr, std::vector<SolutionPoint> points)
    : CallbackContext(envPtr, Location), solutionPoints(std::move(points)), dualSolver(envPtr->dualSolver)
{
}

const std::vector<SolutionPoint>& HyperplaneSelectionContext::getSolutionPoints() const
{
    checkValid();
    return (solutionPoints);
}

void HyperplaneSelectionContext::addHyperplane(const ExternalHyperplane& hyperplane)
{
    checkValid();

    if(hyperplane.variableIndexes.size() != hyperplane.variableCoefficients.size())
    {
        throw std::invalid_argument("The hyperplane has " + std::to_string(hyperplane.variableIndexes.size())
            + " variable indexes but " + std::to_string(hyperplane.variableCoefficients.size()) + " coefficients.");
    }

    if(hyperplane.variableIndexes.empty())
        throw std::invalid_argument("The hyperplane has no variables.");

    // The indexes are those of the variables in the dual problem: the variables of the reformulated problem, and the
    // auxiliary objective variable if the dual problem has one
    int numberOfVariables = getReformulatedProblem()->properties.numberOfVariables;
    int auxiliaryObjectiveVariableIndex = -1;

    if(dualSolver && dualSolver->MIPSolver && dualSolver->MIPSolver->hasDualAuxiliaryObjectiveVariable())
        auxiliaryObjectiveVariableIndex = dualSolver->MIPSolver->getDualAuxiliaryObjectiveVariableIndex();

    for(size_t i = 0; i < hyperplane.variableIndexes.size(); i++)
    {
        int index = hyperplane.variableIndexes[i];

        if(index < 0 || (index >= numberOfVariables && index != auxiliaryObjectiveVariableIndex))
        {
            throw std::invalid_argument("The hyperplane has the variable index " + std::to_string(index)
                + ", but the reformulated problem has " + std::to_string(numberOfVariables) + " variables.");
        }

        if(!std::isfinite(hyperplane.variableCoefficients[i]))
        {
            throw std::invalid_argument("The hyperplane has a coefficient that is not finite for the variable index "
                + std::to_string(index) + ".");
        }
    }

    if(!std::isfinite(hyperplane.rhsValue))
        throw std::invalid_argument("The right-hand side of the hyperplane is not finite.");

    // A variable eliminated by presolve is an unused column of the dual problem. Every elimination is affine, so the
    // hyperplane on the variables that replaced it is still linear.
    if(auto presolved = getPresolvedProblem(); presolved && presolved->hasEliminatedVariables())
    {
        auto translated = hyperplane;
        double constant = 0.0;
        presolved->translateLinearFunction(translated.variableIndexes, translated.variableCoefficients, constant);
        translated.rhsValue -= constant;
        addedHyperplanes.push_back(translated);
        return;
    }

    addedHyperplanes.push_back(hyperplane);
}

const std::vector<ExternalHyperplane>& HyperplaneSelectionContext::getAddedHyperplanes() const
{
    checkValid();
    return (addedHyperplanes);
}

void HyperplaneSelectionContext::discardActions()
{
    CallbackContext::discardActions();
    addedHyperplanes.clear();
}

void HyperplaneSelectionContext::releaseData()
{
    std::vector<SolutionPoint>().swap(solutionPoints);
    std::vector<ExternalHyperplane>().swap(addedHyperplanes);
    dualSolver.reset();
}

InteriorPointSearchContext::InteriorPointSearchContext(EnvironmentPtr envPtr, std::vector<VectorDouble> points)
    : CallbackContext(envPtr, Location), interiorPoints(std::move(points))
{
}

const std::vector<VectorDouble>& InteriorPointSearchContext::getInteriorPoints() const
{
    checkValid();
    return (interiorPoints);
}

void InteriorPointSearchContext::setInteriorPoints(const std::vector<VectorDouble>& points)
{
    checkValid();

    if(points.empty())
    {
        throw std::invalid_argument(
            "At least one interior point must be given. To keep the current points, do not set any.");
    }

    for(size_t i = 0; i < points.size(); i++)
        validatePoint(points[i], true, true, "The interior point " + std::to_string(i));

    replacementInteriorPoints = points;
}

const std::optional<std::vector<VectorDouble>>& InteriorPointSearchContext::getReplacementInteriorPoints() const
{
    checkValid();
    return (replacementInteriorPoints);
}

void InteriorPointSearchContext::discardActions()
{
    CallbackContext::discardActions();
    replacementInteriorPoints.reset();
}

void InteriorPointSearchContext::releaseData()
{
    std::vector<VectorDouble>().swap(interiorPoints);
    replacementInteriorPoints.reset();
}

BoundTighteningContext::BoundTighteningContext(EnvironmentPtr envPtr, ProblemPtr problem)
    : CallbackContext(envPtr, Location), boundedProblem(problem)
{
    const double infinity = std::numeric_limits<double>::infinity();

    // SHOT stores a missing bound as the largest double, which is reported as infinite as the other missing values
    for(auto& V : problem->allVariables)
    {
        variableLowerBounds.push_back(V->lowerBound <= SHOT_DBL_MIN ? -infinity : V->lowerBound);
        variableUpperBounds.push_back(V->upperBound >= SHOT_DBL_MAX ? infinity : V->upperBound);
    }

    proposedVariableLowerBounds = variableLowerBounds;
    proposedVariableUpperBounds = variableUpperBounds;
}

ProblemPtr BoundTighteningContext::getProblem() const
{
    checkValid();
    return (boundedProblem);
}

bool BoundTighteningContext::isReformulatedProblem() const
{
    checkValid();
    return (boundedProblem->properties.isReformulated);
}

const VectorDouble& BoundTighteningContext::getVariableLowerBounds() const
{
    checkValid();
    return (variableLowerBounds);
}

const VectorDouble& BoundTighteningContext::getVariableUpperBounds() const
{
    checkValid();
    return (variableUpperBounds);
}

void BoundTighteningContext::setVariableBounds(int variableIndex, double lowerBound, double upperBound)
{
    checkValid();

    int numberOfVariables = static_cast<int>(boundedProblem->allVariables.size());

    if(variableIndex < 0 || variableIndex >= numberOfVariables)
    {
        throw std::invalid_argument("The variable index " + std::to_string(variableIndex) + " is not in the problem, "
            + "which has " + std::to_string(numberOfVariables) + " variables.");
    }

    auto& variable = boundedProblem->allVariables[variableIndex];

    if(std::isnan(lowerBound) || std::isnan(upperBound) || lowerBound > upperBound
        || lowerBound == std::numeric_limits<double>::infinity()
        || upperBound == -std::numeric_limits<double>::infinity())
    {
        throw std::invalid_argument(fmt::format(
            "The bounds [{}, {}] of the variable {} are not valid.", lowerBound, upperBound, variable->name));
    }

    // As in Variable::tightenBounds(), a bound of a discrete variable is only rounded to the next integer when it
    // exceeds an integer by more than a tolerance
    double integerTolerance = 1e-5;
    bool isDiscrete
        = (variable->properties.type == E_VariableType::Binary || variable->properties.type == E_VariableType::Integer
            || variable->properties.type == E_VariableType::Semiinteger);

    if(isDiscrete)
    {
        lowerBound = std::ceil(lowerBound - integerTolerance) + 0.0;
        upperBound = std::floor(upperBound + integerTolerance) + 0.0;
    }

    double newLowerBound = std::max(proposedVariableLowerBounds[variableIndex], lowerBound);
    double newUpperBound = std::min(proposedVariableUpperBounds[variableIndex], upperBound);

    if(newLowerBound > newUpperBound)
    {
        throw std::invalid_argument(fmt::format("The bounds [{}, {}] of the variable {} do not intersect its bounds "
                                                "[{}, {}], so the problem would be infeasible.",
            lowerBound, upperBound, variable->name, proposedVariableLowerBounds[variableIndex],
            proposedVariableUpperBounds[variableIndex]));
    }

    proposedVariableLowerBounds[variableIndex] = newLowerBound;
    proposedVariableUpperBounds[variableIndex] = newUpperBound;
}

void BoundTighteningContext::setVariableBounds(const VectorDouble& lowerBounds, const VectorDouble& upperBounds)
{
    checkValid();

    if(lowerBounds.size() != variableLowerBounds.size() || upperBounds.size() != variableUpperBounds.size())
    {
        throw std::invalid_argument("There are " + std::to_string(lowerBounds.size()) + " lower and "
            + std::to_string(upperBounds.size()) + " upper bounds, but the problem has "
            + std::to_string(variableLowerBounds.size()) + " variables.");
    }

    // Validated before any is set, so that invalid bounds of one variable do not leave the others half set
    auto lowerBefore = proposedVariableLowerBounds;
    auto upperBefore = proposedVariableUpperBounds;

    try
    {
        for(size_t i = 0; i < lowerBounds.size(); i++)
            setVariableBounds(static_cast<int>(i), lowerBounds[i], upperBounds[i]);
    }
    catch(...)
    {
        proposedVariableLowerBounds = std::move(lowerBefore);
        proposedVariableUpperBounds = std::move(upperBefore);
        throw;
    }
}

const VectorDouble& BoundTighteningContext::getProposedVariableLowerBounds() const
{
    checkValid();
    return (proposedVariableLowerBounds);
}

const VectorDouble& BoundTighteningContext::getProposedVariableUpperBounds() const
{
    checkValid();
    return (proposedVariableUpperBounds);
}

void BoundTighteningContext::discardActions()
{
    CallbackContext::discardActions();
    proposedVariableLowerBounds = variableLowerBounds;
    proposedVariableUpperBounds = variableUpperBounds;
}

void BoundTighteningContext::releaseData()
{
    boundedProblem.reset();
    VectorDouble().swap(variableLowerBounds);
    VectorDouble().swap(variableUpperBounds);
    VectorDouble().swap(proposedVariableLowerBounds);
    VectorDouble().swap(proposedVariableUpperBounds);
}

PresolveContext::PresolveContext(EnvironmentPtr envPtr, ProblemPtr problem, int round)
    : CallbackContext(envPtr, Location), presolvedProblem(problem), round(round)
{
    const double infinity = std::numeric_limits<double>::infinity();

    for(auto& V : problem->allVariables)
    {
        variableLowerBounds.push_back(V->lowerBound <= SHOT_DBL_MIN ? -infinity : V->lowerBound);
        variableUpperBounds.push_back(V->upperBound >= SHOT_DBL_MAX ? infinity : V->upperBound);
    }

    proposedVariableLowerBounds = variableLowerBounds;
    proposedVariableUpperBounds = variableUpperBounds;
    firstVariableLowerBounds = variableLowerBounds;
    firstVariableUpperBounds = variableUpperBounds;
    fixedValues.assign(variableLowerBounds.size(), std::numeric_limits<double>::quiet_NaN());
}

ProblemPtr PresolveContext::getProblem() const
{
    checkValid();
    return (presolvedProblem);
}

int PresolveContext::getRound() const
{
    checkValid();
    return (round);
}

const VectorDouble& PresolveContext::getVariableLowerBounds() const
{
    checkValid();
    return (variableLowerBounds);
}

const VectorDouble& PresolveContext::getVariableUpperBounds() const
{
    checkValid();
    return (variableUpperBounds);
}

void PresolveContext::checkNotSemiVariable(int variableIndex) const
{
    // The domain of a semicontinuous or semi-integer variable is zero and an interval, which bounds cannot fix it to
    auto& variable = presolvedProblem->allVariables[variableIndex];

    if(variable->properties.type == E_VariableType::Semicontinuous
        || variable->properties.type == E_VariableType::Semiinteger)
    {
        throw std::invalid_argument(fmt::format(
            "The variable {} is semicontinuous or semi-integer, which a callback cannot fix.", variable->name));
    }
}

void PresolveContext::checkVariableIndex(int variableIndex) const
{
    int numberOfVariables = static_cast<int>(presolvedProblem->allVariables.size());

    if(variableIndex < 0 || variableIndex >= numberOfVariables)
    {
        throw std::invalid_argument("The variable index " + std::to_string(variableIndex) + " is not in the problem, "
            + "which has " + std::to_string(numberOfVariables) + " variables.");
    }

    if(presolvedProblem->isEliminated(variableIndex))
    {
        throw std::invalid_argument(fmt::format(
            "The variable {} has been eliminated by presolve.", presolvedProblem->allVariables[variableIndex]->name));
    }
}

void PresolveContext::checkConstraintIndex(int constraintIndex) const
{
    int numberOfConstraints = static_cast<int>(presolvedProblem->numericConstraints.size());

    if(constraintIndex < 0 || constraintIndex >= numberOfConstraints)
    {
        throw std::invalid_argument("The constraint index " + std::to_string(constraintIndex)
            + " is not in the problem, which has " + std::to_string(numberOfConstraints) + " constraints.");
    }
}

void PresolveContext::checkGuarantee(E_PresolveReductionClass guarantee) const
{
    if(guarantee == E_PresolveReductionClass::Cutoff)
        throw std::invalid_argument("A presolve action cannot depend on an objective cutoff.");
}

void PresolveContext::setVariableBounds(
    int variableIndex, double lowerBound, double upperBound, E_PresolveReductionClass guarantee)
{
    checkValid();
    checkVariableIndex(variableIndex);
    checkGuarantee(guarantee);

    auto& variable = presolvedProblem->allVariables[variableIndex];

    if(std::isnan(lowerBound) || std::isnan(upperBound) || lowerBound > upperBound
        || lowerBound == std::numeric_limits<double>::infinity()
        || upperBound == -std::numeric_limits<double>::infinity())
    {
        throw std::invalid_argument(fmt::format(
            "The bounds [{}, {}] of the variable {} are not valid.", lowerBound, upperBound, variable->name));
    }

    // As in BoundTighteningContext, a bound of a discrete variable is only rounded to the next integer when it exceeds
    // an integer by more than a tolerance
    double integerTolerance = 1e-5;
    bool isDiscrete
        = (variable->properties.type == E_VariableType::Binary || variable->properties.type == E_VariableType::Integer
            || variable->properties.type == E_VariableType::Semiinteger);

    if(isDiscrete)
    {
        lowerBound = std::ceil(lowerBound - integerTolerance) + 0.0;
        upperBound = std::floor(upperBound + integerTolerance) + 0.0;
    }

    double newLowerBound = std::max(proposedVariableLowerBounds[variableIndex], lowerBound);
    double newUpperBound = std::min(proposedVariableUpperBounds[variableIndex], upperBound);

    if(newLowerBound > newUpperBound)
    {
        throw std::invalid_argument(fmt::format("The bounds [{}, {}] of the variable {} do not intersect its bounds "
                                                "[{}, {}], so the problem would be infeasible.",
            lowerBound, upperBound, variable->name, proposedVariableLowerBounds[variableIndex],
            proposedVariableUpperBounds[variableIndex]));
    }

    // A fixing made before by a callback must stay within the bounds, also one that only keeps some optimal solutions
    double fixedValue = fixedValues[variableIndex];

    if(!std::isnan(fixedValue) && (fixedValue < newLowerBound || fixedValue > newUpperBound))
    {
        throw std::invalid_argument(fmt::format("The bounds [{}, {}] of the variable {} exclude the value {} that it "
                                                "was fixed to by a callback.",
            lowerBound, upperBound, variable->name, fixedValue));
    }

    proposedVariableLowerBounds[variableIndex] = newLowerBound;
    proposedVariableUpperBounds[variableIndex] = newUpperBound;

    // Until an action with another guarantee has been made, all the bounds proposed hold for every feasible point
    if(guarantee == E_PresolveReductionClass::Equivalent && !hasNonEquivalentAction)
    {
        firstVariableLowerBounds[variableIndex] = newLowerBound;
        firstVariableUpperBounds[variableIndex] = newUpperBound;
        return;
    }

    // The context reports a missing bound as infinite, which SHOT stores as the largest double
    auto edit = PresolveEdit::tightenVariableBounds(
        variableIndex, std::max(newLowerBound, SHOT_DBL_MIN), std::min(newUpperBound, SHOT_DBL_MAX), guarantee);
    edit.reason = fmt::format("tighten the bounds of {} by a callback", variable->name);
    edits.push_back(edit);

    if(guarantee != E_PresolveReductionClass::Equivalent)
        hasNonEquivalentAction = true;
}

void PresolveContext::fixVariable(int variableIndex, double value, E_PresolveReductionClass guarantee)
{
    checkValid();
    checkVariableIndex(variableIndex);
    checkGuarantee(guarantee);
    checkNotSemiVariable(variableIndex);

    auto& variable = presolvedProblem->allVariables[variableIndex];
    bool isDiscrete
        = (variable->properties.type == E_VariableType::Binary || variable->properties.type == E_VariableType::Integer);

    if(!std::isfinite(value) || value < variableLowerBounds[variableIndex] || value > variableUpperBounds[variableIndex]
        || (isDiscrete && value != std::round(value)))
    {
        throw std::invalid_argument(fmt::format("The variable {} cannot be fixed to {}, which is not a value within "
                                                "its bounds [{}, {}].",
            variable->name, value, variableLowerBounds[variableIndex], variableUpperBounds[variableIndex]));
    }

    // Two fixings, e.g., by two callbacks that each choose one of several optimal solutions, are not both valid, so
    // a fixing has to agree with the earlier fixings and bounds of the callbacks instead of making the problem
    // infeasible
    double fixedValue = fixedValues[variableIndex];

    if((!std::isnan(fixedValue) && value != fixedValue) || value < proposedVariableLowerBounds[variableIndex]
        || value > proposedVariableUpperBounds[variableIndex])
    {
        throw std::invalid_argument(fmt::format("The variable {} cannot be fixed to {}, since a callback has fixed it "
                                                "to {} or given it the bounds [{}, {}].",
            variable->name, value, std::isnan(fixedValue) ? value : fixedValue,
            proposedVariableLowerBounds[variableIndex], proposedVariableUpperBounds[variableIndex]));
    }

    fixedValues[variableIndex] = value;

    auto edit = PresolveEdit::tightenVariableBounds(variableIndex, value, value, guarantee);
    edit.reason = fmt::format("fix {} to {} by a callback", variable->name, value);
    edits.push_back(edit);

    if(guarantee != E_PresolveReductionClass::Equivalent)
        hasNonEquivalentAction = true;
}

void PresolveContext::removeConstraint(int constraintIndex)
{
    checkValid();
    checkConstraintIndex(constraintIndex);

    auto edit = PresolveEdit::removeConstraint(presolvedProblem->numericConstraints[constraintIndex]);
    edit.reason = "remove a constraint by a callback";
    edits.push_back(edit);
}

void PresolveContext::removeConstraintSide(int constraintIndex, E_ConstraintSide side)
{
    checkValid();
    checkConstraintIndex(constraintIndex);

    auto edit = PresolveEdit::removeConstraintSide(presolvedProblem->numericConstraints[constraintIndex], side);
    edit.reason = "remove a constraint side by a callback";
    edits.push_back(edit);
}

void PresolveContext::addLinearConstraint(const std::vector<int>& variableIndexes, const VectorDouble& coefficients,
    double lowerBound, double upperBound, E_PresolveReductionClass guarantee)
{
    checkValid();
    checkGuarantee(guarantee);

    if(variableIndexes.empty() || variableIndexes.size() != coefficients.size())
    {
        throw std::invalid_argument("A linear constraint needs at least one term, and as many variable indexes ("
            + std::to_string(variableIndexes.size()) + ") as coefficients (" + std::to_string(coefficients.size())
            + ").");
    }

    if(std::isnan(lowerBound) || std::isnan(upperBound) || lowerBound > upperBound
        || lowerBound == std::numeric_limits<double>::infinity()
        || upperBound == -std::numeric_limits<double>::infinity() || (std::isinf(lowerBound) && std::isinf(upperBound)))
    {
        throw std::invalid_argument(
            fmt::format("The sides [{}, {}] of a linear constraint are not valid.", lowerBound, upperBound));
    }

    std::vector<std::pair<int, double>> terms;

    for(size_t i = 0; i < variableIndexes.size(); i++)
    {
        checkVariableIndex(variableIndexes[i]);

        if(!std::isfinite(coefficients[i]))
            throw std::invalid_argument("The coefficients of a linear constraint must be finite.");

        terms.emplace_back(variableIndexes[i], coefficients[i]);
    }

    auto edit = PresolveEdit::addLinearConstraint(std::move(terms), std::max(lowerBound, SHOT_DBL_MIN),
        std::min(upperBound, SHOT_DBL_MAX), fmt::format("callback_{}_{}", round, edits.size()), guarantee);
    edit.reason = "add a linear constraint by a callback";
    edits.push_back(edit);

    if(guarantee != E_PresolveReductionClass::Equivalent)
        hasNonEquivalentAction = true;
}

void PresolveContext::substituteVariable(int variableIndex, int representativeIndex, double factor, double offset)
{
    checkValid();
    checkVariableIndex(variableIndex);
    checkVariableIndex(representativeIndex);

    if(variableIndex == representativeIndex || !std::isfinite(factor) || factor == 0.0 || !std::isfinite(offset))
    {
        throw std::invalid_argument(fmt::format("The substitution of the variable {} by {} * {} + {} is not valid.",
            presolvedProblem->allVariables[variableIndex]->name, factor,
            presolvedProblem->allVariables[representativeIndex]->name, offset));
    }

    auto edit = PresolveEdit::substituteVariable(variableIndex, representativeIndex, factor, offset);
    edit.reason = "substitute a variable by a callback";
    edits.push_back(edit);
}

PresolveEdits PresolveContext::getEdits() const
{
    checkValid();

    PresolveEdits result;

    for(size_t i = 0; i < firstVariableLowerBounds.size(); i++)
    {
        if(firstVariableLowerBounds[i] == variableLowerBounds[i]
            && firstVariableUpperBounds[i] == variableUpperBounds[i])
            continue;

        // The context reports a missing bound as infinite, which SHOT stores as the largest double
        auto edit = PresolveEdit::tightenVariableBounds(static_cast<int>(i),
            std::max(firstVariableLowerBounds[i], SHOT_DBL_MIN), std::min(firstVariableUpperBounds[i], SHOT_DBL_MAX));
        edit.reason = fmt::format("tighten the bounds of {} by a callback", presolvedProblem->allVariables[i]->name);
        result.push_back(edit);
    }

    result.insert(result.end(), edits.begin(), edits.end());

    return (result);
}

void PresolveContext::discardActions()
{
    CallbackContext::discardActions();
    proposedVariableLowerBounds = variableLowerBounds;
    proposedVariableUpperBounds = variableUpperBounds;
    firstVariableLowerBounds = variableLowerBounds;
    firstVariableUpperBounds = variableUpperBounds;
    hasNonEquivalentAction = false;
    fixedValues.assign(variableLowerBounds.size(), std::numeric_limits<double>::quiet_NaN());
    edits.clear();
}

void PresolveContext::releaseData()
{
    presolvedProblem.reset();
    VectorDouble().swap(variableLowerBounds);
    VectorDouble().swap(variableUpperBounds);
    VectorDouble().swap(proposedVariableLowerBounds);
    VectorDouble().swap(proposedVariableUpperBounds);
    VectorDouble().swap(firstVariableLowerBounds);
    VectorDouble().swap(firstVariableUpperBounds);
    VectorDouble().swap(fixedValues);
    PresolveEdits().swap(edits);
}

TerminationCheckContext::TerminationCheckContext(EnvironmentPtr envPtr) : CallbackContext(envPtr, Location) { }

CallbackHandler::CallbackHandler(EnvironmentPtr envPtr) : env(envPtr) { }

int CallbackHandler::add(E_CallbackLocation locations, CallbackFunction callback)
{
    throwIfInvoking("register a callback");

    if(!callback)
        throw std::invalid_argument("The callback is empty.");

    auto mask = static_cast<std::uint64_t>(locations);

    if(mask == 0)
        throw std::invalid_argument("A callback must be registered for at least one location.");

    if((mask & ~static_cast<std::uint64_t>(AllCallbackLocations)) != 0)
        throw std::invalid_argument("The mask " + std::to_string(mask) + " contains an unknown callback location.");

    std::lock_guard<std::mutex> lock(invokeMutex);

    int handle = nextHandle++;
    callbacks.push_back({ handle, locations, std::move(callback) });
    updateActiveLocations();

    return (handle);
}

bool CallbackHandler::remove(int handle)
{
    throwIfInvoking("remove a callback");

    std::lock_guard<std::mutex> lock(invokeMutex);

    auto callback = std::find_if(
        callbacks.begin(), callbacks.end(), [handle](const RegisteredCallback& C) { return (C.handle == handle); });

    if(callback == callbacks.end())
        return (false);

    callbacks.erase(callback);
    updateActiveLocations();

    return (true);
}

void CallbackHandler::updateActiveLocations()
{
    std::uint64_t mask = 0;

    if(!failed)
    {
        for(auto& C : callbacks)
            mask |= static_cast<std::uint64_t>(C.locations);
    }

    activeLocations.store(mask);
}

void CallbackHandler::invoke(CallbackContext& context)
{
    throwIfInvoking("cause other callbacks to be called");

    std::lock_guard<std::mutex> lock(invokeMutex);

    // A callback has failed at another location, possibly in another thread, since the caller checked isActive()
    if(failed)
    {
        context.discardActions();
        return;
    }

    {
        InvocationGuard guard;

        for(auto& C : callbacks)
        {
            if(!hasCallbackLocation(C.locations, context.getLocation()))
                continue;

            try
            {
                C.function(context);
            }
            catch(...)
            {
                failure = std::current_exception();
                failed = true;
                activeLocations.store(0);
                context.discardActions();

                try
                {
                    std::rethrow_exception(failure);
                }
                catch(const std::exception& e)
                {
                    failureMessage = e.what();
                }
                catch(...)
                {
                    failureMessage = "unknown exception";
                }

                env->output->outputError(" A callback at location " + getCallbackLocationName(context.getLocation())
                        + " failed, so SHOT will terminate:",
                    failureMessage);

                env->tasks->terminate();
                return;
            }
        }
    }

    if(context.isTerminationRequested())
    {
        env->output->outputInfo("        Termination requested by a callback at location "
            + getCallbackLocationName(context.getLocation()) + ".");
        env->tasks->terminate();
    }
}

void CallbackHandler::rethrowFailure()
{
    std::exception_ptr exception;

    {
        std::lock_guard<std::mutex> lock(invokeMutex);
        std::swap(exception, failure);
    }

    if(exception)
        std::rethrow_exception(exception);
}

} // namespace SHOT
