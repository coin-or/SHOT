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

void BoundHistory::record(
    double eventTime, double primalBound, double globalDualBound, double currentDualBound, int iteration)
{
    // A bound that has not been set (NaN) and one that is SHOT_DBL_MAX or SHOT_DBL_MIN are all missing
    auto isMissing = [](double value) { return (std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX); };
    auto isSame = [&isMissing](double first, double second)
    { return (first == second || (isMissing(first) && isMissing(second))); };

    if(!events.empty() && isSame(primalBound, events.back().primalBound)
        && isSame(globalDualBound, events.back().globalDualBound)
        && isSame(currentDualBound, events.back().currentDualBound))
        return;

    eventTime = std::max(eventTime, lastTime);

    integral += lastGap * (eventTime - lastTime);
    lastTime = eventTime;
    lastGap = getGapFunctionValue(primalBound, globalDualBound);
    endTime.reset();

    events.push_back({ eventTime, primalBound, globalDualBound, currentDualBound, iteration });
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
