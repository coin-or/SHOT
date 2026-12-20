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
// between the primal and the global dual bound, and it is 1 before the first bounds are recorded. With a reference
// value of the primal bound, e.g., the optimal or best known objective value, the primal integral is the area under the
// gap between the primal bound and the reference, and with a reference value of the dual bound, the dual integral is
// that between the global dual bound and its reference.
class DllExport BoundHistory
{
public:
    // The primal-dual gap function: 0 if the bounds are equal, 1 if either of them is infinite or they have different
    // signs, and abs(primal - dual) / max(abs(primal), abs(dual)) otherwise, so it is in [0, 1]
    static double getGapFunctionValue(double primalBound, double dualBound);

    // The gap function value between a primal bound and its reference, which is 0 when the bound is better than the
    // reference, i.e., when the reference was not optimal
    static double getPrimalReferenceGap(double primalBound, double reference, bool isMinimization);

    // The gap function value between a dual bound and its reference, which is 0 when the bound is past the reference,
    // i.e., when the reference was not the optimal value or the dual bound is not valid
    static double getDualReferenceGap(double dualBound, double reference, bool isMinimization);

    // The largest gap function value by which a bound may pass a reference before the reference counts as passed, as in
    // the primal integral of the MIPfeas benchmark
    static constexpr double referenceTolerance = 1e-6;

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

    // Forgets the bounds and the references, when the solution time starts again
    void clear();

    // Sets the references of the primal and the dual bound, either of which may be missing, in the objective sense of
    // the problem, and computes the primal and dual integrals of the bounds recorded so far again
    void setReferences(std::optional<double> primalReference, std::optional<double> dualReference, bool isMinimization);

    std::optional<double> getPrimalReference() const { return (primalReference); }
    std::optional<double> getDualReference() const { return (dualReference); }

    // The integral from time 0 to the time, which is at or after the time of the last bounds
    double getPrimalDualIntegral(double untilTime) const;

    // The integral of the gap between the primal bound and its reference from time 0 to the time, which is at or after
    // the time of the last bounds; missing without a reference of the primal bound
    std::optional<double> getPrimalIntegral(double untilTime) const;

    // The integral of the gap between the global dual bound and its reference, as getPrimalIntegral()
    std::optional<double> getDualIntegral(double untilTime) const;

    // Whether a primal bound was better than its reference by more than referenceTolerance, so that the reference was
    // not optimal
    bool hasPrimalBoundPassedPrimalReference() const { return (primalBoundPassedPrimalReference); }

    // Whether a global dual bound was past its reference by more than referenceTolerance, so that the reference was not
    // the optimal value or the dual bound is not valid
    bool hasDualBoundPassedDualReference() const { return (dualBoundPassedDualReference); }

    // Whether a global dual bound was past the reference of the primal bound by more than referenceTolerance. The
    // reference is the objective value of a feasible solution, so the dual bound is then not valid.
    bool hasDualBoundPassedPrimalReference() const { return (dualBoundPassedPrimalReference); }

    bool isFinished() const { return (endTime.has_value()); }

    // The time the integral was ended at by finish(), or the time of the last bounds if it has not been ended
    double getEndTime() const { return (endTime.value_or(lastTime)); }

    // The gap function value of the last bounds, or 1 if no bounds have been recorded
    double getCurrentGap() const { return (lastGap); }

    // The gaps of the last bounds to their references, or 1 if no bounds have been recorded; missing without a
    // reference
    std::optional<double> getCurrentPrimalReferenceGap() const;
    std::optional<double> getCurrentDualReferenceGap() const;

    const std::vector<BoundHistoryEvent>& getEvents() const { return (events); }

private:
    // Adds the gaps from the time of the last bounds to the time to the integrals
    void addToIntegrals(double untilTime);

    // Sets the gaps to the references of the bounds, and whether a bound has passed a reference
    void updateReferenceGaps(const BoundHistoryEvent& event);

    std::vector<BoundHistoryEvent> events;

    // The integrals up to the time of the last bounds
    double integral = 0.0;
    double primalIntegral = 0.0;
    double dualIntegral = 0.0;
    double lastTime = 0.0;
    double lastGap = 1.0;
    double lastPrimalReferenceGap = 1.0;
    double lastDualReferenceGap = 1.0;

    std::optional<double> primalReference;
    std::optional<double> dualReference;
    bool isMinimization = true;

    bool primalBoundPassedPrimalReference = false;
    bool dualBoundPassedDualReference = false;
    bool dualBoundPassedPrimalReference = false;

    std::optional<double> endTime;
};

} // namespace SHOT
