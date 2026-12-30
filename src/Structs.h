/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "Enums.h"

#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

// For DLL support in Windows
#if defined(_WIN32)
#if !defined(STDCALL)
#define STDCALL __stdcall
#endif
#if !defined(DllExport)
#if !defined(_MSC_VER) || defined(SHOT_BUILDING_LIBRARY)
#define DllExport __declspec(dllexport)
#else
#define DllExport __declspec(dllimport)
#endif
#endif
#else
#if !defined(STDCALL)
#define STDCALL
#endif
#if !defined(DllExport)
#ifdef __GNUC__
#define DllExport __attribute__((__visibility__("default")))
#else
#define DllExport
#endif
#endif
#endif

namespace SHOT
{
const double SHOT_DBL_MIN = std::numeric_limits<double>::lowest();
const double SHOT_DBL_MAX = std::numeric_limits<double>::max();
const double SHOT_DBL_INF = std::numeric_limits<double>::infinity();
const double SHOT_DBL_EPS = std::numeric_limits<double>::epsilon();
const double SHOT_DBL_SIG_MIN = 0.00001; // Minimal value for base in power function if power is noninteger
const int SHOT_INT_MAX = std::numeric_limits<int>::max();
const long SHOT_LONG_MAX = std::numeric_limits<long>::max();

class Results;
class Settings;
class Model;
class Problem;
class ReformulatedProblem;
class IModelingSystem;
class IMIPSolver;
class Output;
class Report;
class TaskHandler;
class CallbackHandler;
class Timing;
class Iteration;
class DualSolver;
class PrimalSolver;

class Constraint;
class NumericConstraint;

struct Hyperplane;
struct GeneratedHyperplane;

using ResultsPtr = std::shared_ptr<Results>;
using SettingsPtr = std::shared_ptr<Settings>;
using ModelPtr = std::shared_ptr<Model>;
using ProblemPtr = std::shared_ptr<Problem>;
using ReformulatedProblemPtr = std::shared_ptr<ReformulatedProblem>;
using ModelingSystemPtr = std::shared_ptr<IModelingSystem>;
using MIPSolverPtr = std::shared_ptr<IMIPSolver>;
using OutputPtr = std::shared_ptr<Output>;
using CallbackHandlerPtr = std::shared_ptr<CallbackHandler>;
using ReportPtr = std::shared_ptr<Report>;
using TaskHandlerPtr = std::shared_ptr<TaskHandler>;
using TimingPtr = std::shared_ptr<Timing>;
using DualSolverPtr = std::shared_ptr<DualSolver>;
using PrimalSolverPtr = std::shared_ptr<PrimalSolver>;
using IterationPtr = std::shared_ptr<Iteration>;

using ConstraintPtr = std::shared_ptr<Constraint>;
using NumericConstraintPtr = std::shared_ptr<NumericConstraint>;

using HyperplanePtr = std::shared_ptr<Hyperplane>;
using GeneratedHyperplanePtr = std::shared_ptr<GeneratedHyperplane>;

using PairInteger = std::pair<int, int>;
using PairDouble = std::pair<double, double>;
using PairString = std::pair<std::string, std::string>;

using VectorDouble = std::vector<double>;
using VectorInteger = std::vector<int>;
using VectorString = std::vector<std::string>;
using VectorPairString = std::vector<PairString>;

struct PairIndexValue
{
    int index = -1;
    double value = 0.0;

public:
    PairIndexValue() = default;
    PairIndexValue(int index, double value) : index(index), value(value) { };
};

struct PairCoordinateValue
{
    PairInteger indexes;
    double value;
};

// The result of one or more bound tightening passes, which are combined with +=
struct BoundTighteningResult
{
    int numberOfTightenedVariables = 0;

    // Bounds that would have emptied the domain of a variable, which were not applied
    int numberOfContradictions = 0;

    // Whether a time limit stopped the tightening before it converged or reached its iteration limit
    bool isInterrupted = false;

    // Feasibility-based tightening starts another reduction round when it reaches a previously untightened variable.
    bool hasNewlyTightenedVariable = false;

    // The passes over the constraints of feasibility-based bound tightening and their time
    int numberOfPasses = 0;
    double time = 0.0;

    E_BoundTighteningOutcome getOutcome() const
    {
        if(numberOfContradictions > 0)
            return (E_BoundTighteningOutcome::Infeasible);
        else if(isInterrupted)
            return (E_BoundTighteningOutcome::Interrupted);
        else if(numberOfTightenedVariables > 0)
            return (E_BoundTighteningOutcome::Reduced);

        return (E_BoundTighteningOutcome::Unchanged);
    }

    BoundTighteningResult& operator+=(const BoundTighteningResult& other)
    {
        hasNewlyTightenedVariable = hasNewlyTightenedVariable || other.hasNewlyTightenedVariable;
        numberOfTightenedVariables += other.numberOfTightenedVariables;
        numberOfContradictions += other.numberOfContradictions;
        isInterrupted = isInterrupted || other.isInterrupted;
        numberOfPasses += other.numberOfPasses;
        time += other.time;
        return (*this);
    }
};

// One step of presolve, e.g., a round of optimality-based bound tightening, and what it did
struct PresolveStep
{
    E_PresolveStepType type = E_PresolveStepType::FeasibilityBased;

    // E.g., "feasibility-based after optimality-based"
    std::string description;

    int numberOfTightenedVariables = 0;

    // The passes over the constraints of feasibility-based bound tightening, or the LP problems solved in
    // optimality-based bound tightening
    int numberOfPasses = 0;

    // Bounds that would have emptied the domain of a variable, which were not applied
    int numberOfContradictions = 0;

    // The fixed variables replaced by their values in the nonlinear terms, and the constraints and constraint sides
    // removed since the bounds of the variables imply them
    int numberOfFoldedVariables = 0;
    int numberOfRemovedConstraints = 0;
    int numberOfRemovedConstraintSides = 0;

    // The big-M coefficients of binary variables tightened, together with the side of their constraint
    int numberOfTightenedCoefficients = 0;

    // The variables eliminated by substituting them with another variable
    int numberOfSubstitutedVariables = 0;

    // The occurrences of expressions defined by an equality that were replaced by their variables
    int numberOfReplacedExpressions = 0;

    // The constraints added, e.g., by a Presolve callback
    int numberOfAddedConstraints = 0;
    // The linear constraints added by the initial polyhedral outer approximation, and the problems minimizing or
    // maximizing a variable it solved after the problem with the objective function
    int numberOfAddedLinearizations = 0;
    int numberOfDirectionalSolves = 0;

    // The round of the reductions the step is in, or 0 for the bound tightening before them
    int round = 0;

    // Why the step stopped before it was completed, e.g., "time limit", or empty if it was completed
    std::string stopReason;

    // The objective cutoff used by optimality-based bound tightening, in the sense of the original problem
    std::optional<double> objectiveCutoff;

    double time = 0.0;
};

// A bound that would have emptied the domain of a variable, or a constraint left by presolve without variables that
// cannot be fulfilled, which shows that a problem is infeasible
struct BoundContradiction
{
    // The presolve step that found it, e.g., "Feasibility-based" or "Probing", or empty if it is not known
    std::string technique;

    // The constraint that gave the bound, or that cannot be fulfilled, or empty if there is none, e.g., for a bound
    // from optimality-based bound tightening
    std::string constraint;

    // The variable whose domain the bound would have emptied, or empty for a constraint that cannot be fulfilled
    std::string variable;

    // The bound that was not applied and the bounds of the variable it contradicts, if it is a bound of the variable
    std::optional<double> lowerBound;
    std::optional<double> upperBound;
    std::optional<double> domainLowerBound;
    std::optional<double> domainUpperBound;

    // Why the presolve edit that found it was made, e.g., "fix z to 0, since probing shows that 1 is infeasible", or a
    // description of a contradiction that is not a bound of the variable
    std::string reason;

    // The number of contradictions of the problem when it was counted, which tells which step it is from
    int number = 0;
};

// What presolve did to one problem, the original or the reformulated one
struct PresolveProblemSummary
{
    // Whether presolve was run on the problem
    bool isPerformed = false;

    std::vector<PresolveStep> steps;

    // The variables whose bounds were tightened, counting a variable tightened by several steps once for each step
    int numberOfTightenedVariables = 0;

    int numberOfContradictions = 0;
    E_BoundTighteningOutcome outcome = E_BoundTighteningOutcome::Unchanged;

    // The first contradiction, which the presolve report gives as the reason that the problem is infeasible
    std::optional<BoundContradiction> firstContradiction;

    // The totals of the reductions, and the number of rounds they were performed in
    int numberOfFoldedVariables = 0;
    int numberOfRemovedConstraints = 0;
    int numberOfRemovedConstraintSides = 0;
    int numberOfTightenedCoefficients = 0;
    int numberOfSubstitutedVariables = 0;
    int numberOfReplacedExpressions = 0;
    int numberOfRounds = 0;

    // The bounds of the objective function after presolve, in the sense of the problem, if presolve has given them
    std::optional<double> objectiveLowerBound;
    std::optional<double> objectiveUpperBound;

    // The time of presolve, for the original problem including the time to copy it into the presolved problem
    double time = 0.0;
};

// A warning in the solution report. There is one for each type, with what all warnings of the type are about, e.g., the
// names of variables or settings.
struct ReportedWarning
{
    E_WarningType type;
    std::string description;
    VectorString details;
};

// What presolve did, first to the original problem and then to the reformulated problem
struct PresolveSummary
{
    PresolveProblemSummary originalProblem;
    PresolveProblemSummary reformulatedProblem;

    // The time to copy the problem given by the user into the presolved problem, which presolve changes
    double copyTime = 0.0;
};

struct SolutionPoint
{
    VectorDouble point;
    double objectiveValue = NAN;
    int iterFound = -1;
    PairIndexValue maxDeviation;
    bool isRelaxedPoint = false;
    double hashValue = NAN;
};

struct InteriorPoint
{
    VectorDouble point;
    PairIndexValue maxDeviatingConstraint;

    // A point is only usable as an interior point when it is strictly inside every nonlinear constraint. A
    // nonfinite deviation compares false against any bound, so a test that only looks for a value that is too
    // large lets a point on the boundary of the domain of a function, where it is infinite, through.
    static bool isUsableDeviation(double maxDeviation) { return (std::isfinite(maxDeviation) && maxDeviation < 0); }
};

struct PrimalSolution
{
    VectorDouble point;
    E_PrimalSolutionSource sourceType;
    std::string sourceDescription;
    double objValue = NAN;
    int iterFound = -1;
    PairIndexValue maxDeviatingConstraintLinear { -1, SHOT_DBL_INF };
    PairIndexValue maxDeviatingConstraintQuadratic { -1, SHOT_DBL_INF };
    PairIndexValue maxDeviatingConstraintNonlinear { -1, SHOT_DBL_INF };
    double maxIntegerToleranceError = 0.0; // The maximum integer error before rounding
    bool boundProjectionPerformed = false; // Has the variable bounds been corrected to either upper or lower bounds?
    bool integerRoundingPerformed = false; // Has the integers been rounded?
    bool displayed = false; // Has the primal solution been displayed on console?
};

struct PrimalFixedNLPCandidate
{
    VectorDouble point;
    E_PrimalNLPSource sourceType;
    double objValue = NAN;
    int iterFound = -1;
    PairIndexValue maxDeviatingConstraint;
    PairDouble discreteVariablePointHashes;
};

struct DualSolution
{
    VectorDouble point;
    E_DualSolutionSource sourceType;
    double objValue = SHOT_DBL_INF;
    int iterFound = -1;
    bool displayed = false; // Has the dual solution been displayed on console?
};

struct Hyperplane
{
    E_HyperplaneSource source;
    bool isGlobal = false;

public:
    virtual ~Hyperplane() = default;
};

struct NumericHyperplane : public Hyperplane
{
    VectorDouble generatedPoint;
    double pointHash;

public:
    virtual ~NumericHyperplane() = default;
};

using NumericHyperplanePtr = std::shared_ptr<NumericHyperplane>;

struct ObjectiveHyperplane : public NumericHyperplane
{
    double objectiveFunctionValue;

public:
    virtual ~ObjectiveHyperplane() = default;
};

using ObjectiveHyperplanePtr = std::shared_ptr<ObjectiveHyperplane>;

struct ConstraintHyperplane : public NumericHyperplane
{
    NumericConstraintPtr sourceConstraint;

public:
    virtual ~ConstraintHyperplane() = default;
};

using ConstraintHyperplanePtr = std::shared_ptr<ConstraintHyperplane>;

struct ExternalHyperplane : public Hyperplane
{
    VectorInteger variableIndexes;
    VectorDouble variableCoefficients;
    std::string description;
    double rhsValue = 0.0; // Right-hand side value of the hyperplane

public:
    virtual ~ExternalHyperplane() = default;
};

using ExternalHyperplanePtr = std::shared_ptr<ExternalHyperplane>;

struct GeneratedHyperplane
{
    HyperplanePtr sourceHyperplane; // The hyperplane that was used to generate this hyperplane
    bool isLazy = false;
    bool isRemoved = false;
    int iterationGenerated = -1;

public:
    virtual ~GeneratedHyperplane() = default;
};

struct IntegerCut
{
    VectorInteger variableIndexes;
    VectorInteger variableValues;
    E_IntegerCutSource source = E_IntegerCutSource::None;
    bool areAllVariablesBinary = false;
    int iterationGenerated = -1;
    PairDouble pointHashes;
};

// The fixed-integer NLP problems of one source problem, i.e., the original, reformulated or presolved problem
struct FixedNLPStatistics
{
    int numberOfProblems = 0; // Including an NLP problem solved again, e.g., from another starting point
    int numberOfProblemsWithSolution = 0; // Those where the NLP solver returned a feasible or optimal solution
    int numberOfPrimalSolutions = 0; // The new primal solutions; one that was already known is not counted
    int numberOfPrimalImprovements = 0; // Those of the primal solutions that improved the primal bound
    double time = 0.0; // The time (s) in the NLP solver
};

struct SolutionStatistics
{
    int numberOfIterations = 0;
    int numberOfProblemsLP = 0;
    int numberOfProblemsQP = 0;
    int numberOfProblemsQCQP = 0;
    int numberOfProblemsFeasibleMILP = 0;
    int numberOfProblemsOptimalMILP = 0;
    int numberOfProblemsFeasibleMIQP = 0;
    int numberOfProblemsOptimalMIQP = 0;
    int numberOfProblemsFeasibleMIQCQP = 0;
    int numberOfProblemsOptimalMIQCQP = 0;

    int numberOfFunctionEvaluations = 0;
    int numberOfGradientEvaluations = 0;

    int numberOfProblemsMinimaxLP = 0;

    int numberOfProblemsFixedNLP = 0;

    // The fixed-integer NLP problems in numberOfProblemsFixedNLP for each source problem with at least one, including
    // those of the other primal strategies, e.g., the feasibility pump. Never contains Both
    std::map<ES_PrimalNLPProblemSource, FixedNLPStatistics> fixedNLPStatistics;

    // The time of presolve, of the original and the reformulated problem, before the solution process
    double presolveTime = 0.0;

    // The exhaustive search of the combinations of the discrete variables in the fixed-integer strategy. A combination
    // is feasible if a solution was returned for its NLP problem, infeasible if the NLP problem was returned as
    // infeasible, and otherwise unresolved. The skipped ones had already been used in the fixed-integer strategy
    // The numbers are those of the last search, if it has been run both before the dual strategy and as a fallback
    bool hasFixedIntegerEnumerationBeenRun = false;
    bool hasFixedIntegerEnumerationFallbackBeenRun = false;
    int numberOfFixedIntegerEnumerationCombinations = 0;
    int numberOfFixedIntegerEnumerationCombinationsFeasible = 0;
    int numberOfFixedIntegerEnumerationCombinationsInfeasible = 0;
    int numberOfFixedIntegerEnumerationCombinationsUnresolved = 0;
    int numberOfFixedIntegerEnumerationCombinationsSkipped = 0;

    // The feasibility pump: its calls, the calls that gave a primal solution, its rounds, the perturbations of its
    // assignment after a stall, its NLP problems with integrality relaxed, its MIP problems and their times (s). The
    // fixed-integer NLP problems it solves are counted in numberOfProblemsFixedNLP
    int numberOfFeasibilityPumpCalls = 0;
    int numberOfFeasibilityPumpSuccessfulCalls = 0;
    int numberOfFeasibilityPumpRounds = 0;
    int numberOfFeasibilityPumpPerturbations = 0;
    int numberOfFeasibilityPumpNLPs = 0;
    int numberOfFeasibilityPumpMIPs = 0;
    double feasibilityPumpNLPTime = 0.0;
    double feasibilityPumpMIPTime = 0.0;

    // NLP diving: its calls, the calls that gave a primal solution, the reversed batches of bounds, its NLP problems
    // with integrality relaxed and their time (s). The fixed-integer NLP problems it solves are counted in
    // numberOfProblemsFixedNLP
    int numberOfNLPDivingCalls = 0;
    int numberOfNLPDivingSuccessfulCalls = 0;
    int numberOfNLPDivingReversals = 0;
    int numberOfNLPDivingNLPs = 0;
    double NLPDivingNLPTime = 0.0;

    // The feasibility-directed restarts of the fixed-integer strategy: the calls with a restart, the restarted
    // assignments, the NLP problems solved from the restarts and those that improved the primal bound, the
    // constraint-consensus steps, the time (s) to create the starting points and the total time (s) of the restarts,
    // which includes their NLP problems. The NLP problems are also counted in numberOfProblemsFixedNLP
    int numberOfFeasibilityRestartCalls = 0;
    int numberOfFeasibilityRestartAssignments = 0;
    int numberOfFeasibilityRestartStarts = 0;
    int numberOfFeasibilityRestartSuccessfulStarts = 0;
    int numberOfFeasibilityRestartConsensusSteps = 0;
    double feasibilityRestartTime = 0.0;
    double feasibilityRestartTotalTime = 0.0;

    // RINS; its fixed-integer NLP problems are also in numberOfProblemsFixedNLP and its time in the timer
    int numberOfRINSCalls = 0;
    int numberOfRINSSuccessfulCalls = 0;
    int numberOfRINSSubMIPs = 0;
    int numberOfRINSSubMIPTimeLimits = 0;
    int numberOfRINSAssignments = 0;
    double RINSMeanFreeVariableShare = 0.0;
    double RINSSubMIPTime = 0.0;

    // The feasibility subproblems of infeasible fixed-integer NLP problems: the subproblems, those solved, the cutting
    // planes in their solutions, the fixed-integer NLP problems solved again from them, the infeasible problems
    // skipped and the time (s) of the subproblems. The NLP problems solved again are also counted in
    // numberOfProblemsFixedNLP
    int numberOfFeasibilitySubproblems = 0;
    int numberOfFeasibilitySubproblemSolutions = 0;
    int numberOfFeasibilitySubproblemCuts = 0;
    int numberOfFeasibilitySubproblemRetries = 0;
    int numberOfSkippedFeasibilitySubproblems = 0;
    double feasibilitySubproblemTime = 0.0;

    // The center-cut heuristic: its calls, those that gave a primal solution, the new assignments, the cuts in its MIP
    // problem at the last call, the calls with a center with the objective target and those where it gave the primal
    // solution, and the time (s) of the MIP problems; its fixed-integer NLP problems are also in
    // numberOfProblemsFixedNLP and its time in the timer
    int numberOfCenterCutCalls = 0;
    int numberOfCenterCutSuccessfulCalls = 0;
    int numberOfCenterCutAssignments = 0;
    int numberOfCenterCutCuts = 0;
    int numberOfCenterCutTargetCenters = 0;
    int numberOfCenterCutTargetSuccessfulCalls = 0;
    double centerCutMIPTime = 0.0;

    int numberOfHyperplanesWithConvexSource = 0;
    int numberOfHyperplanesWithNonconvexSource = 0;
    int numberOfIntegerCuts = 0;

    int numberOfIterationsWithDualStagnation = 0;
    int lastIterationWithSignificantDualUpdate = 0;
    int numberOfIterationsWithPrimalStagnation = 0;
    int lastIterationWithSignificantPrimalUpdate = 0;
    int numberOfIterationsWithoutNLPCallMIP = 0;

    int iterationLastPrimalBoundUpdate = 0;
    int iterationLastDualBoundUpdate = 0;
    int iterationLastLazyAdded = 0;
    int iterationLastDualCutAdded = 0;

    double timeLastDualBoundUpdate = 0;
    double timeLastFixedNLPCall = 0;

    // The number of iterations and the time between the calls of the fixed-integer NLP strategy, when adapted with
    // Primal.FixedInteger.Frequency.Dynamic; until then, Primal.FixedInteger.Frequency.Iteration and .Time are used
    std::optional<int> fixedNLPIterationFrequency;
    std::optional<double> fixedNLPTimeFrequency;

    int numberOfOriginalInteriorPoints = 0;

    int numberOfFoundPrimalSolutions = 0;

    int numberOfExploredNodes = 0;
    int numberOfOpenNodes = 0;

    int numberOfPrimalReductionCutsUpdatesWithoutEffect = 0;
    int numberOfDualRepairsSinceLastPrimalUpdate = 0;
    int numberOfCutResetsSinceLastPrimalUpdate = 0;

    int numberOfPrimalReductionsPerformed = 0;
    int numberOfSuccessfulDualRepairsPerformed = 0;
    int numberOfUnsuccessfulDualRepairsPerformed = 0;
    // The number of times the cuts of the nonconvex constraints were removed, since the repair looped or failed
    int numberOfCutResetsPerformed = 0;

    int numberOfPrimalImprovementsAfterInfeasibilityRepair = 0;
    int numberOfPrimalImprovementsAfterReductionCut = 0;

    bool hasInfeasibilityRepairBeenPerformedSincePrimalImprovement = false;
    bool hasReductionCutBeenAddedSincePrimalImprovement = false;

    // Related to callbacks
    bool hasExternalDualBoundBeenSet = false;

    int getNumberOfTotalDualProblems()
    {
        return (numberOfProblemsLP + numberOfProblemsQP + numberOfProblemsQCQP + numberOfProblemsFeasibleMILP
            + numberOfProblemsOptimalMILP + numberOfProblemsFeasibleMIQP + numberOfProblemsOptimalMIQP
            + numberOfProblemsOptimalMIQCQP + numberOfProblemsFeasibleMIQCQP);
    };
};

class Exception : public std::exception
{
private:
    std::string message;

public:
    Exception(std::string message) : message(message) { }

    inline const char* what() const throw() override { return (message.c_str()); }
};

class VariableNotFoundException : public Exception
{
public:
    VariableNotFoundException(std::string message) : Exception(message) { }
};

class ConstraintNotFoundException : public Exception
{
public:
    ConstraintNotFoundException(std::string message) : Exception(message) { }
};

class OperationNotImplementedException : public Exception
{
public:
    OperationNotImplementedException(std::string message) : Exception(message) { }
};

class NoPrimalSolutionException : public Exception
{
public:
    NoPrimalSolutionException(std::string message) : Exception(message) { }
};

class UnsolvedProblemException : public Exception
{
public:
    UnsolvedProblemException(std::string message) : Exception(message) { }
};

} // namespace SHOT
