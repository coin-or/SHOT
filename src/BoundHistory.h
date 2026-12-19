/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <optional>
#include <string>
#include <vector>

#include "Structs.h"

namespace SHOT
{

struct BoundHistoryEvent
{
    double time;
    double primalBound;
    double globalDualBound;
    double currentDualBound;
    int iteration;

    // The source of the solution that changed the primal bound, if the primal bound changed at this time
    std::optional<E_PrimalSolutionSource> primalSource;
};

// The primal and dual bounds over the solution time, and the primal-dual integral, i.e., the area under the
// primal-dual gap function over the time (Berthold, "Measuring the impact of primal heuristics", 2013). The gap is
// between the primal and the global dual bound, and it is 1 before the first bounds are recorded.
class DllExport BoundHistory
{
public:
    // The primal-dual gap function: 0 if the bounds are equal, 1 if either of them is infinite or they have different
    // signs, and abs(primal - dual) / max(abs(primal), abs(dual)) otherwise, so it is in [0, 1]
    static double getGapFunctionValue(double primalBound, double dualBound);

    // The name of a source of primal solutions, as in the enumeration, e.g., NLPFixedIntegers
    static std::string getPrimalSourceName(E_PrimalSolutionSource source);

    // Adds the bounds at the time if any of them has changed, where all missing bounds (NaN, SHOT_DBL_MAX and
    // SHOT_DBL_MIN) are the same. A time before the last one is moved to it, so that the times do not decrease. Bounds
    // recorded after finish() continue the history, which is then no longer finished. The source of the primal
    // solution is kept only if the primal bound has changed.
    void record(double eventTime, double primalBound, double globalDualBound, double currentDualBound, int iteration,
        std::optional<E_PrimalSolutionSource> primalSource = std::nullopt);

    // Ends the integral at the time, e.g., when the solution process has terminated
    void finish(double finishTime);

    // Forgets the bounds, when the solution time starts again
    void clear();

    // The integral from time 0 to the time, which is at or after the time of the last bounds
    double getPrimalDualIntegral(double untilTime) const;

    bool isFinished() const { return (endTime.has_value()); }

    // The time the integral was ended at by finish(), or the time of the last bounds if it has not been ended
    double getEndTime() const { return (endTime.value_or(lastTime)); }

    // The gap function value of the last bounds, or 1 if no bounds have been recorded
    double getCurrentGap() const { return (lastGap); }

    const std::vector<BoundHistoryEvent>& getEvents() const { return (events); }

private:
    std::vector<BoundHistoryEvent> events;

    // The integral up to the time of the last bounds
    double integral = 0.0;
    double lastTime = 0.0;
    double lastGap = 1.0;

    std::optional<double> endTime;
};

} // namespace SHOT
