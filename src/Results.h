/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <map>
#include <memory>
#include <vector>
#include <optional>

#include "BoundHistory.h"
#include "Environment.h"
#include "Iteration.h"
#include "SHOTConfig.h"
#include "Structs.h"

#include "tinyxml2.h"

namespace SHOT
{

class Variables;

class DllExport Results
{
public:
    Results(EnvironmentPtr envPtr);
    ~Results();

    VectorDouble primalSolution;
    std::vector<PrimalSolution> primalSolutions;
    std::map<E_PrimalSolutionSource, int> primalSolutionSourceStatistics;
    std::map<E_AuxiliaryVariableType, int> auxiliaryVariablesIntroduced;

    // Returns whether the solution is a new incumbent, is added to the solution pool or is not saved
    E_PrimalCandidateOutcome addPrimalSolution(PrimalSolution solution);

    // The best primal solution that fulfils the constraints to Termination.ConstraintTolerance, see
    // useAccuratePrimalSolution()
    std::optional<PrimalSolution> accuratePrimalSolution;

    // Replaces an incumbent that does not fulfil the constraints to Termination.ConstraintTolerance with
    // accuratePrimalSolution, if its objective value is within the termination gap tolerances of the incumbent, and
    // otherwise puts it in the solution pool if that has room for more than the incumbent
    void useAccuratePrimalSolution();
    double getPrimalBound();
    // Sets the primal bound; the source of the solution that gives it, if any, is recorded in the bound history
    void setPrimalBound(
        double value, bool resetStagnationCounters = true, std::optional<E_PrimalSolutionSource> source = std::nullopt);

    std::vector<DualSolution> dualSolutions;
    void addDualSolution(DualSolution solution);
    double getCurrentDualBound();
    double getGlobalDualBound();
    void setDualBound(double value, bool forceGlobal = false);
    /// Forget the current dual bound, and optionally the global one, when their validity is lost
    void resetDualBounds(bool resetGlobal);

    // For minimization problems, the lower bound is the dual while the upper bound is the primal objective value
    // for maximization problems, the lower bound is the primal while the upper bound is the dual objective value
    double currentDualBound = NAN;
    double currentPrimalBound = NAN;

    double globalDualBound = NAN;

    // Whether the best primal solution has a variable at a bound that has replaced a missing bound when the problem was
    // read, in which case the gap is not considered closed
    bool isPrimalSolutionAtArtificialBound();

    bool isRelativeObjectiveGapToleranceMet();
    bool isAbsoluteObjectiveGapToleranceMet();

    double getAbsoluteGlobalObjectiveGap();
    double getRelativeGlobalObjectiveGap();

    double getAbsoluteCurrentObjectiveGap();
    double getRelativeCurrentObjectiveGap();

    // The primal and global dual bounds over the solution time. It is cleared when the solution time starts again.
    BoundHistory boundHistory;

    // The time the primal-dual integral is over: the solution time when the solution process terminated, or the
    // current solution time while it runs
    double getPrimalDualIntegralTime();

    // The integral of the primal-dual gap function over the solution time, see BoundHistory
    double getPrimalDualIntegral();

    // The primal-dual integral divided by the time it is over, i.e., the average of the primal-dual gap function
    double getAveragePrimalDualGap();

    // The average of the primal-dual gap function up to the given time, e.g., one read once from
    // getPrimalDualIntegralTime(), so that it agrees with the integral up to the same time
    double getAveragePrimalDualGap(double integralTime);

    // Sets the references of the primal and dual integrals from the settings Output.BoundHistory.ReferencePrimalBound
    // and Output.BoundHistory.ReferenceDualBound. Without a reference of the primal bound, the objective value of a
    // valid reference solution (Output.Debug.ReferenceSolution) is used instead.
    void setBoundHistoryReferences();

    // The integral of the gap between the primal bound and its reference over the solution time, and its average, as
    // for the primal-dual integral; missing without a reference of the primal bound
    std::optional<double> getPrimalIntegral();
    std::optional<double> getAveragePrimalGap();
    std::optional<double> getAveragePrimalGap(double integralTime);

    // The integral of the gap between the global dual bound and its reference, and its average; missing without a
    // reference of the dual bound
    std::optional<double> getDualIntegral();
    std::optional<double> getAverageDualGap();
    std::optional<double> getAverageDualGap(double integralTime);

    // Whether the integrals with the global dual bound can be trusted, which they cannot when the dual bound was not
    // valid, i.e., when the primal bound or the reference of the primal bound has passed it
    bool isDualBoundIntegralReliable();

    // The bound history as CSV, with a row for each change and a last row at the time the integral is over. A missing
    // bound is inf or -inf, with the sign of a bound that excludes nothing. The gap is the one from the time of the row
    // on, and the integral the one up to it.
    std::string getBoundHistoryCSV();

    // The bound history in the format of a GAMS solve trace file with the given name: a line at the start (S), at
    // each change of the primal bound (I), every timeFrequency seconds (T, none if 0) and at the end (E), with the
    // number of explored nodes, the time, the primal and the global dual bound, or na for a missing bound
    std::string getSolveTrace(const std::string& fileName, double timeFrequency);

    // The primal solution in the format of a point file of --evaluate-point and Output.Debug.ReferenceSolution: comment
    // lines with the problem, the objective value and the termination, and a line with the name and the value of each
    // variable of the original problem, or only a comment if there is no primal solution
    std::string getSolutionPointText();

    void createIteration();
    IterationPtr getCurrentIteration();
    IterationPtr getPreviousIteration();
    std::vector<IterationPtr> iterations;
    int getNumberOfIterations();

    E_TerminationReason terminationReason = E_TerminationReason::NotTerminated;
    std::string terminationReasonDescription;

    E_ModelReturnStatus getModelReturnStatus();
    bool hasPrimalSolution();

    // A message that the convexity of the problem, or of its objective function or some of its constraints, has been
    // specified by the user instead of detected, in which case the global optimality of a solution depends on it. Empty
    // otherwise.
    std::string getUserSpecifiedConvexityDescription();

    E_SolutionStrategy usedSolutionStrategy = E_SolutionStrategy::None;

    ES_MIPSolver usedMIPSolver = ES_MIPSolver::NotUsed;
    ES_PrimalNLPSolver usedPrimalNLPSolver = ES_PrimalNLPSolver::NotUsed;
    std::string usedPrimalNLPSolverDescription = "";
    std::string usedPrimalGAMSNLPSolver = "";

    bool solutionIsGlobal = true;

    // Whether a relaxation of the problem, e.g. the convex bounding problem, has been infeasible, which proves that the
    // problem is infeasible also when the dual problem is no longer a relaxation
    bool isInfeasibilityProven = false;

    // Whether a primal bound has passed a dual bound that is regarded as global by more than the objective gap
    // tolerances, which means that the dual bound was not valid
    bool hasPrimalBoundPassedGlobalDualBound = false;

    std::string getResultsOSrL();
    std::string getResultsTrace();
    std::string getResultsSol();

    void savePrimalSolutionToFile(
        const PrimalSolution& solution, const VectorString& variables, const std::string& fileName);
    void savePrimalSolutionToFile(
        const PrimalSolution& solution, const Variables& variables, const std::string& fileName);

    void increaseAuxiliaryVariableCounter(E_AuxiliaryVariableType type);
    int getAuxiliaryVariableCounter(E_AuxiliaryVariableType type);

private:
    void notifyBoundsUpdated(double previousPrimalBound, double previousDualBound, double previousGlobalDualBound,
        std::optional<E_PrimalSolutionSource> primalSource = std::nullopt);

    // The largest violation of the constraints of the original problem in the point
    double getMaximumConstraintError(const VectorDouble& point);

    // Whether the solution fulfils the constraints, and is integral, to Termination.ConstraintTolerance, unless its
    // discrete variables were rounded
    bool isAccurate(const PrimalSolution& solution);

    // Warns once of each reference of the bound history that a bound has passed
    void warnOfPassedReferences();

    bool hasWarnedOfPassedPrimalReference = false;
    bool hasWarnedOfPassedDualReference = false;
    bool hasWarnedOfDualBoundPastPrimalReference = false;

    EnvironmentPtr env;
};

} // namespace SHOT
