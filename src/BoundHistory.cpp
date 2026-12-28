/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "BoundHistory.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace SHOT
{

double BoundHistory::getGapFunctionValue(double primalBound, double dualBound)
{
    // SHOT_DBL_MAX and SHOT_DBL_MIN are the infinite bounds, and a bound that has not been set is NaN
    auto isInfinite = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };

    if(isInfinite(primalBound) || isInfinite(dualBound))
        return (1.0);

    if(primalBound == dualBound)
        return (0.0);

    if(primalBound * dualBound < 0.0)
        return (1.0);

    return (std::min(1.0, std::abs(primalBound - dualBound) / std::max(std::abs(primalBound), std::abs(dualBound))));
}

double BoundHistory::getPrimalReferenceGap(double primalBound, double reference, bool isMinimization)
{
    if(isMinimization ? primalBound < reference : primalBound > reference)
        return (0.0);

    return (getGapFunctionValue(primalBound, reference));
}

double BoundHistory::getDualReferenceGap(double dualBound, double reference, bool isMinimization)
{
    // A missing dual bound is SHOT_DBL_MIN for a minimization problem and SHOT_DBL_MAX for a maximization problem, or
    // NaN, so it is never past the reference
    if(isMinimization ? dualBound > reference : dualBound < reference)
        return (0.0);

    return (getGapFunctionValue(reference, dualBound));
}

std::string BoundHistory::getPrimalSourceName(E_PrimalSolutionSource source)
{
    switch(source)
    {
    case E_PrimalSolutionSource::Rootsearch:
        return ("Rootsearch");
    case E_PrimalSolutionSource::RootsearchFixedIntegers:
        return ("RootsearchFixedIntegers");
    case E_PrimalSolutionSource::NLPFixedIntegers:
        return ("NLPFixedIntegers");
    case E_PrimalSolutionSource::NLPRelaxed:
        return ("NLPRelaxed");
    case E_PrimalSolutionSource::MIPSolutionPool:
        return ("MIPSolutionPool");
    case E_PrimalSolutionSource::LPFixedIntegers:
        return ("LPFixedIntegers");
    case E_PrimalSolutionSource::MIPCallback:
        return ("MIPCallback");
    case E_PrimalSolutionSource::InteriorPointSearch:
        return ("InteriorPointSearch");
    case E_PrimalSolutionSource::ConvexBounding:
        return ("ConvexBounding");
    case E_PrimalSolutionSource::ExternalPrimalSolution:
        return ("ExternalPrimalSolution");
    case E_PrimalSolutionSource::AccurateIncumbent:
        return ("AccurateIncumbent");
    case E_PrimalSolutionSource::FeasibilityPump:
        return ("FeasibilityPump");
    case E_PrimalSolutionSource::NLPDiving:
        return ("NLPDiving");
    case E_PrimalSolutionSource::FeasibilityRestart:
        return ("FeasibilityRestart");
    case E_PrimalSolutionSource::RINS:
        return ("RINS");
    case E_PrimalSolutionSource::CenterCut:
        return ("CenterCut");
    }

    return ("Unknown");
}

void BoundHistory::record(double eventTime, double primalBound, double globalDualBound, double currentDualBound,
    int iteration, std::optional<E_PrimalSolutionSource> primalSource)
{
    // A bound that has not been set (NaN) and one that is SHOT_DBL_MAX or SHOT_DBL_MIN are all missing
    auto isMissing = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };
    auto isSame = [&isMissing](double first, double second)
    { return (first == second || (isMissing(first) && isMissing(second))); };

    if(!events.empty() && isSame(primalBound, events.back().primalBound)
        && isSame(globalDualBound, events.back().globalDualBound)
        && isSame(currentDualBound, events.back().currentDualBound))
        return;

    // A source is only kept for a change of the primal bound, which is missing before the first bounds
    double previousPrimalBound = events.empty() ? std::numeric_limits<double>::quiet_NaN() : events.back().primalBound;

    if(isSame(primalBound, previousPrimalBound))
        primalSource.reset();

    eventTime = std::max(eventTime, lastTime);

    addToIntegrals(eventTime);
    lastGap = getGapFunctionValue(primalBound, globalDualBound);
    endTime.reset();

    events.push_back({ eventTime, primalBound, globalDualBound, currentDualBound, iteration, primalSource });
    updateReferenceGaps(events.back());
}

void BoundHistory::addToIntegrals(double untilTime)
{
    double duration = untilTime - lastTime;

    integral += lastGap * duration;
    primalIntegral += lastPrimalReferenceGap * duration;
    dualIntegral += lastDualReferenceGap * duration;
    lastTime = untilTime;
}

void BoundHistory::updateReferenceGaps(const BoundHistoryEvent& event)
{
    // A bound passes a reference when its gap to it is 0 but the gap function of the two is above the tolerance
    auto isPassed = [](double referenceGap, double first, double second)
    { return (referenceGap == 0.0 && getGapFunctionValue(first, second) > referenceTolerance); };

    if(primalReference)
    {
        lastPrimalReferenceGap = getPrimalReferenceGap(event.primalBound, *primalReference, isMinimization);

        if(isPassed(lastPrimalReferenceGap, event.primalBound, *primalReference))
            primalBoundPassedPrimalReference = true;

        // A feasible objective value is a limit for every valid dual bound
        if(isPassed(getDualReferenceGap(event.globalDualBound, *primalReference, isMinimization), *primalReference,
               event.globalDualBound))
            dualBoundPassedPrimalReference = true;
    }

    if(dualReference)
    {
        lastDualReferenceGap = getDualReferenceGap(event.globalDualBound, *dualReference, isMinimization);

        if(isPassed(lastDualReferenceGap, *dualReference, event.globalDualBound))
            dualBoundPassedDualReference = true;
    }
}

void BoundHistory::setReferences(
    std::optional<double> primalReferenceValue, std::optional<double> dualReferenceValue, bool isMinimizationProblem)
{
    primalReference = primalReferenceValue;
    dualReference = dualReferenceValue;
    isMinimization = isMinimizationProblem;

    // The primal-dual integral does not depend on the references, so only the reference integrals are summed again,
    // in the same order as when the bounds were recorded
    primalIntegral = 0.0;
    dualIntegral = 0.0;
    lastPrimalReferenceGap = 1.0;
    lastDualReferenceGap = 1.0;
    primalBoundPassedPrimalReference = false;
    dualBoundPassedDualReference = false;
    dualBoundPassedPrimalReference = false;

    double previousTime = 0.0;

    for(auto& E : events)
    {
        primalIntegral += lastPrimalReferenceGap * (E.time - previousTime);
        dualIntegral += lastDualReferenceGap * (E.time - previousTime);
        previousTime = E.time;
        updateReferenceGaps(E);
    }
}

void BoundHistory::finish(double finishTime) { endTime = std::max(finishTime, lastTime); }

void BoundHistory::clear()
{
    events.clear();
    integral = 0.0;
    lastTime = 0.0;
    lastGap = 1.0;
    endTime.reset();
    setReferences(std::nullopt, std::nullopt, true);
}

double BoundHistory::getPrimalDualIntegral(double untilTime) const
{
    return (integral + lastGap * std::max(0.0, untilTime - lastTime));
}

std::optional<double> BoundHistory::getPrimalIntegral(double untilTime) const
{
    if(!primalReference)
        return (std::nullopt);

    return (primalIntegral + lastPrimalReferenceGap * std::max(0.0, untilTime - lastTime));
}

std::optional<double> BoundHistory::getDualIntegral(double untilTime) const
{
    if(!dualReference)
        return (std::nullopt);

    return (dualIntegral + lastDualReferenceGap * std::max(0.0, untilTime - lastTime));
}

std::optional<double> BoundHistory::getCurrentPrimalReferenceGap() const
{
    if(!primalReference)
        return (std::nullopt);

    return (lastPrimalReferenceGap);
}

std::optional<double> BoundHistory::getCurrentDualReferenceGap() const
{
    if(!dualReference)
        return (std::nullopt);

    return (lastDualReferenceGap);
}

} // namespace SHOT
