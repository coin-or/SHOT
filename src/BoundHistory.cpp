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

    integral += lastGap * (eventTime - lastTime);
    lastTime = eventTime;
    lastGap = getGapFunctionValue(primalBound, globalDualBound);
    endTime.reset();

    events.push_back({ eventTime, primalBound, globalDualBound, currentDualBound, iteration, primalSource });
}

void BoundHistory::finish(double finishTime) { endTime = std::max(finishTime, lastTime); }

void BoundHistory::clear()
{
    events.clear();
    integral = 0.0;
    lastTime = 0.0;
    lastGap = 1.0;
    endTime.reset();
}

double BoundHistory::getPrimalDualIntegral(double untilTime) const
{
    return (integral + lastGap * std::max(0.0, untilTime - lastTime));
}

} // namespace SHOT
