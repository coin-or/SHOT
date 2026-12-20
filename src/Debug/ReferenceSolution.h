/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Enums.h"
#include "../Structs.h"

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace SHOT
{

struct BoundChange;
class Environment;
class PointEvaluationFile;
struct PresolveEdit;
struct PresolveEditResult;
enum class E_PresolveReductionClass;
using EnvironmentPtr = std::shared_ptr<Environment>;

// Checks a known solution, given in Output.Debug.ReferenceSolution, against the stages of the solution process, so
// that the first stage that cuts it off is found without turning features off one at a time. The reference is first
// checked in the original problem; if it is incomplete or infeasible there, nothing else is checked. Then each bound
// change, the constraints after each presolve step, the reformulated problem, each cut, the dual bound and the result
// are checked. The first violation of each stage is written as a warning. A violation of at most 1e-6 above the
// tolerance is suspicious, since a reference from another solver has errors of its own, and is only written at the
// info level, as is one by a presolve edit that only keeps some optimal solutions, or one that follows such an edit
// that has excluded the reference. With Output.Debug.ReferenceSolutionIsOptimal, the reference is optimal, so that an
// edit that keeps all optimal solutions cannot exclude it, and SHOT checks the claim with its primal bound when it
// terminates. With Output.Debug.StopOnReferenceViolation, the first violation that is not suspicious stops SHOT with an
// error.
class DllExport ReferenceSolution
{
public:
    struct Stage
    {
        int numberOfChecks = 0;
        int numberOfViolations = 0;
        int numberOfSuspiciousViolations = 0;

        // The checks that were not made, e.g., of the bounds that only hold for points better than an objective
        // cutoff when the reference is worse
        int numberOfSkippedChecks = 0;

        double largestViolation = 0.0;
        std::string firstViolation;

        // The reduction class of the presolve edit of the first violation, e.g., "equivalent", if it has one
        std::string firstViolationClass;
    };

    // Reads the reference of the setting, if any, and checks it in the original problem with the bounds it was given
    void initialize(const EnvironmentPtr& env);

    // Lifts the reference to the reformulated problem and checks it there, with the current bounds
    void checkReformulatedProblem(const EnvironmentPtr& env);

    // Whether the reference is complete and feasible in the original problem, so that the stages are checked
    inline bool isActive() const { return (status == "valid"); }

    // Whether the reference has values for the variables of the reformulated problem
    inline bool isLifted() const { return (isActive() && !reformulatedPoint.empty()); }

    // Checks the new bounds of a variable in the original, presolved or reformulated problem. A presolve edit that only
    // keeps some optimal solutions, e.g., a dual reduction, can exclude a feasible reference, and so can the bounds
    // that follow from it, so their violations are suspicious, as are those after a bound tightened with an objective
    // cutoff has excluded a reference that is worse than the cutoff.
    void checkBoundChange(const EnvironmentPtr& env, const BoundChange& change, int variableIndex,
        const std::string& stage, const std::string& technique, const std::string& cause);

    // Checks the constraints of the problem after presolve has applied the edits of a step: a constraint that the
    // reference violates now, but not before, is a violation of the edit that changed or added it, or else of the
    // step. An affine substitution is also checked at the reference.
    void checkPresolveEdits(const EnvironmentPtr& env, const ProblemPtr& problem,
        const std::vector<PresolveEdit>& edits, const PresolveEditResult& result);

    // Checks the cut sum(a_i x_i) + c <= 0 in the variables of the dual MIP problem. A cut that is not global, e.g., of
    // a nonconvex constraint, can cut off a feasible point, so it is counted but not checked.
    void checkCut(const EnvironmentPtr& env, const std::string& description, const std::map<int, double>& elements,
        double constant, bool isGlobal);

    // Checks a global dual bound, which is not better than the objective value of a feasible reference
    void checkDualBound(const EnvironmentPtr& env, double dualBound);

    // Checks the result when SHOT has terminated: a feasible reference is not better than the primal bound by more
    // than the gap, and the problem is not reported as infeasible. A reference that is given as optimal is not worse
    // than the primal bound by more than the gap either.
    void checkTermination(const EnvironmentPtr& env);

    const std::string& getFilename() const { return (filename); }
    // none, valid, invalid or unreadable
    const std::string& getStatus() const { return (status); }
    const std::string& getStatusDescription() const { return (statusDescription); }
    double getObjectiveValue() const { return (objectiveValue); }
    const std::string& getLiftDescription() const { return (liftDescription); }
    const std::map<std::string, Stage>& getStages() const { return (stages); }

    // Whether the reference is given as optimal, and why the primal bound shows that it is not, if it does
    bool isOptimal() const { return (isGivenAsOptimal); }
    const std::string& getOptimalityDisproof() const { return (optimalityDisproof); }

    // Whether a violation has stopped SHOT, and the error, which starts with "reference solution"
    bool isStopped() const { return (!stopReason.empty()); }
    const std::string& getStopReason() const { return (stopReason); }

private:
    friend class ScopedReferenceCutoff;
    friend class ScopedReferenceReductionClass;

    // Adds a violation of a stage, which is a violation if it is larger than the tolerance by more than 1e-6, and
    // otherwise suspicious
    void addViolation(const EnvironmentPtr& env, const std::string& stage, const std::string& description,
        double violation, double tolerance, bool isSuspicious = false,
        std::optional<E_PresolveReductionClass> reductionClass = std::nullopt);

    // Whether a presolve edit of the reduction class can exclude a feasible reference: one that only keeps some optimal
    // solutions can, unless it keeps all of them and the reference is optimal
    bool canExcludeReference(E_PresolveReductionClass reductionClass) const;

    // Whether a violation by a presolve edit of the reduction class, if any, is suspicious, since the edit can exclude
    // the reference, or since an earlier bound or edit that can has excluded it, and the note on why
    bool isSuspiciousExclusion(const std::optional<E_PresolveReductionClass>& reductionClass) const;
    std::string describeExclusion(const std::optional<E_PresolveReductionClass>& reductionClass) const;

    std::string filename;
    std::string status = "none";
    std::string statusDescription;
    std::string liftDescription;
    std::string stopReason;

    VectorDouble originalPoint;
    double objectiveValue = 0.0;
    bool isMinimize = true;

    // Whether the reference is given as optimal, and why the primal bound shows that it is not
    bool isGivenAsOptimal = false;
    std::string optimalityDisproof;
    std::unordered_map<std::string, double> valuesByName;

    // The point in the reformulated problem, and the value of its objective function there
    VectorDouble reformulatedPoint;
    double reformulatedObjectiveValue = 0.0;

    std::map<std::string, Stage> stages;

    // The objective cutoff of the bounds that are tightened, e.g., by optimality-based bound tightening with a cutoff,
    // in the sense of the original problem
    std::optional<double> activeCutoff;

    // Whether a bound with a cutoff has excluded the reference, so that the bounds that follow from it can as well
    bool isExcludedByCutoff = false;

    // The reduction class of the presolve edit that is applied, if any
    std::optional<E_PresolveReductionClass> activeReductionClass;

    // Whether a presolve edit that can exclude a feasible reference has excluded it, so that the bounds and
    // constraints that follow from it can as well
    bool isExcludedBySomeOptima = false;

    // The constraints that the reference violates in the original, presolved or reformulated problem, by their names,
    // so that a presolve step is only blamed for those it makes violated
    std::map<std::string, std::unordered_set<std::string>> violatedConstraints;

    // reference_evaluation.csv in the debug directory, with the reference in the original problem with the bounds it
    // was given and, when it is lifted, with the current bounds and in the reformulated problem
    std::shared_ptr<PointEvaluationFile> evaluationFile;
};

// Sets the objective cutoff that the bound changes hold for during its lifetime, so that they are not checked against
// a reference that is worse than the cutoff
class DllExport ScopedReferenceCutoff
{
public:
    ScopedReferenceCutoff(std::shared_ptr<ReferenceSolution> referenceSolution, double cutoff);
    ~ScopedReferenceCutoff();

    ScopedReferenceCutoff(const ScopedReferenceCutoff&) = delete;
    ScopedReferenceCutoff& operator=(const ScopedReferenceCutoff&) = delete;

private:
    std::shared_ptr<ReferenceSolution> reference;
    std::optional<double> previousCutoff;
};

// Sets the reduction class of the presolve edit that is applied during its lifetime, so that the bounds of an edit
// that only keeps some optimal solutions are not violations
class DllExport ScopedReferenceReductionClass
{
public:
    ScopedReferenceReductionClass(
        std::shared_ptr<ReferenceSolution> referenceSolution, E_PresolveReductionClass reductionClass);
    ~ScopedReferenceReductionClass();

    ScopedReferenceReductionClass(const ScopedReferenceReductionClass&) = delete;
    ScopedReferenceReductionClass& operator=(const ScopedReferenceReductionClass&) = delete;

private:
    std::shared_ptr<ReferenceSolution> reference;
    std::optional<E_PresolveReductionClass> previousReductionClass;
};

} // namespace SHOT
