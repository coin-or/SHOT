/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "ReferenceSolution.h"

#include "BoundChangeLog.h"
#include "PointEvaluation.h"
#include "RunRecord.h"

#include "../DualSolver.h"
#include "../Environment.h"
#include "../Iteration.h"
#include "../Model/Problem.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../MIPSolver/IMIPSolver.h"

#include "spdlog/fmt/fmt.h"

#include <algorithm>
#include <cmath>

namespace SHOT
{

namespace
{
    // A violation of at most this much above the tolerance is suspicious rather than a violation, since a reference
    // from another solver has errors of its own
    constexpr double suspiciousViolation = 1e-6;
} // namespace

void ReferenceSolution::initialize(const EnvironmentPtr& env)
{
    filename = env->settings->getSetting<std::string>("Output.Debug.ReferenceSolution");
    status = "none";
    statusDescription.clear();
    liftDescription.clear();
    stopReason.clear();
    originalPoint.clear();
    reformulatedPoint.clear();
    valuesByName.clear();
    stages.clear();
    activeCutoff.reset();
    isExcludedByCutoff = false;
    evaluationFile.reset();
    objectiveValue = 0.0;
    reformulatedObjectiveValue = 0.0;

    auto boundChangeLog = getBoundChangeLog(env);

    if(boundChangeLog)
        boundChangeLog->setReferenceChecked(false);

    if(filename.empty())
        return;

    try
    {
        originalPoint = readPoint(env->problem, filename);
    }
    catch(const std::exception& e)
    {
        status = "unreadable";
        statusDescription = e.what();
        env->output->outputWarning(
            fmt::format(" The reference solution {} is not checked, since it cannot be read: {}", filename, e.what()));
        return;
    }

    // The bounds the problem was given, without the artificial bounds that replace missing ones
    std::vector<std::pair<double, double>> bounds;
    bounds.reserve(env->problem->allVariables.size());

    for(auto& V : env->problem->allVariables)
    {
        bounds.emplace_back(V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound,
            V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
    }

    evaluationFile = std::make_shared<PointEvaluationFile>(env, "reference_evaluation.csv");
    std::string fileNote
        = evaluationFile->isOpen() ? " Its values are in reference_evaluation.csv in the debug directory." : "";
    PointEvaluation evaluation;

    try
    {
        evaluation = evaluatePoint(env->problem, originalPoint,
            env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint"),
            env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint"),
            env->settings->getSetting<double>("Primal.Tolerance.Integer"), bounds);
    }
    catch(const std::exception& e)
    {
        status = "invalid";
        statusDescription = e.what();
        evaluationFile->addLine("original", "inconclusive", e.what(), std::nullopt, std::nullopt, std::nullopt, 0.0);
        env->output->outputWarning(fmt::format(
            " The reference solution {} is not checked, since it cannot be evaluated: {}", filename, e.what()));
        return;
    }

    evaluationFile->addEvaluation("original", env->problem, originalPoint, evaluation, bounds);

    objectiveValue = evaluation.objectiveValue;
    isMinimize = env->problem->objectiveFunction->properties.isMinimize;

    if(!evaluation.violations.empty())
    {
        auto& V = evaluation.violations.front();
        status = "invalid";
        statusDescription = fmt::format(
            "{} violations, the largest of {} {} by {}", evaluation.violations.size(), V.type, V.name, V.amount);
        env->output->outputWarning(
            fmt::format(" The reference solution {} is not checked, since it is not feasible in the problem: {}.{}",
                filename, statusDescription, fileNote));
        return;
    }

    for(auto& V : env->problem->allVariables)
        valuesByName.emplace(V->name, originalPoint[V->getIndex()]);

    status = "valid";
    statusDescription = fmt::format("objective value {}", objectiveValue);

    // The causes of the bound changes are kept, so that a violation can name them
    if(boundChangeLog)
        boundChangeLog->setReferenceChecked(true);

    env->output->outputInfo(fmt::format(
        " The reference solution {} is feasible, with the objective value {}, and is checked in the stages of the "
        "solution process.{}",
        filename, objectiveValue, fileNote));
}

void ReferenceSolution::checkReformulatedProblem(const EnvironmentPtr& env)
{
    reformulatedPoint.clear();

    if(!isActive())
        return;

    VectorString notes;
    auto liftedPoint = liftPointToReformulatedProblem(env, originalPoint, liftDescription, notes);
    auto& stage = stages["reformulation"];

    // The bounds of the original problem after presolve, which show the bounds that exclude the reference
    evaluationFile->addVariables("original", "current bounds", env->problem, originalPoint, { });

    if(!liftedPoint)
    {
        stage.numberOfSkippedChecks++;
        evaluationFile->addLine(
            "reformulated", "inconclusive", liftDescription, std::nullopt, std::nullopt, std::nullopt, 0.0);
        env->output->outputInfo(fmt::format(
            " The reference solution is not checked in the reformulated problem, its cuts and the dual bound, since it "
            "cannot be lifted to the reformulated problem: {}.",
            liftDescription));
        return;
    }

    for(auto& N : notes)
        env->output->outputDebug("  Reference solution: " + N);

    stage.numberOfChecks++;

    try
    {
        auto evaluation = evaluatePoint(env->reformulatedProblem, *liftedPoint,
            env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint"),
            env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint"),
            env->settings->getSetting<double>("Primal.Tolerance.Integer"));

        evaluationFile->addEvaluation("reformulated", env->reformulatedProblem, *liftedPoint, evaluation, { });

        // Bounds that only hold for some optimal solutions reach the reformulated problem from the presolved problem
        bool holdsForSomeOptima = env->presolvedProblem && env->presolvedProblem->hasNonGlobalBounds();

        for(auto& V : evaluation.violations)
        {
            auto description
                = fmt::format("the reformulated problem has the {} {} violated by {}", V.type, V.name, V.amount);

            if(holdsForSomeOptima)
                description += ", where the bounds of the problem only hold for some optimal solutions";

            addViolation(env, "reformulation", description, V.amount, 0.0, holdsForSomeOptima || isExcludedByCutoff);
        }
    }
    catch(const std::exception& e)
    {
        stage.numberOfSkippedChecks++;
        liftDescription = e.what();
        evaluationFile->addLine(
            "reformulated", "inconclusive", liftDescription, std::nullopt, std::nullopt, std::nullopt, 0.0);
        return;
    }

    reformulatedPoint = *liftedPoint;
    reformulatedObjectiveValue = env->reformulatedProblem->objectiveFunction->calculateValue(reformulatedPoint);
}

void ReferenceSolution::checkBoundChange(const EnvironmentPtr& env, const BoundChange& change, int variableIndex,
    bool holdsForSomeOptima, const std::string& stage, const std::string& technique, const std::string& cause)
{
    if(!isActive())
        return;

    // The value of the variable in the reference: by index in the original problem and in the lifted point, and
    // otherwise by name, as the presolved problem keeps the names
    double value = std::nan("");

    if(change.problem == "original" && variableIndex >= 0 && variableIndex < static_cast<int>(originalPoint.size()))
    {
        value = originalPoint[variableIndex];
    }
    else if(change.problem == "reformulated" && variableIndex >= 0
        && variableIndex < static_cast<int>(reformulatedPoint.size()))
    {
        value = reformulatedPoint[variableIndex];
    }
    else if(auto entry = valuesByName.find(change.variable); entry != valuesByName.end())
    {
        value = entry->second;
    }

    auto& summary = stages["bounds"];

    if(std::isnan(value))
    {
        summary.numberOfSkippedChecks++;
        return;
    }

    double tolerance
        = env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint") * std::max(1.0, std::abs(value));

    auto violation = [&](double lowerBound, double upperBound)
    { return (std::max({ lowerBound - value, value - upperBound, 0.0 })); };

    double newViolation = violation(change.newLowerBound, change.newUpperBound);
    bool isNewViolation
        = newViolation > tolerance && violation(change.oldLowerBound, change.oldUpperBound) <= tolerance;

    // Bounds that hold for the points that are better than a cutoff can exclude a worse reference, and so can the
    // bounds that follow from them later
    if(activeCutoff && (isMinimize ? objectiveValue > *activeCutoff : objectiveValue < *activeCutoff))
    {
        summary.numberOfSkippedChecks++;

        if(isNewViolation)
            isExcludedByCutoff = true;

        return;
    }

    summary.numberOfChecks++;

    // A reference that an earlier bound already excluded has been reported then
    if(!isNewViolation)
        return;

    std::string source = technique.empty() ? stage : stage + "/" + technique;

    if(!cause.empty())
        source += ", " + cause + ",";

    auto description
        = fmt::format("{} gives {} in the {} problem the bounds [{}, {}], which exclude the value {} of the reference",
            source, change.variable, change.problem, change.newLowerBound, change.newUpperBound, value);

    if(isExcludedByCutoff)
        description += ", after a bound for the points better than an objective cutoff excluded the reference";
    else if(holdsForSomeOptima)
        description += ", where the bounds of the problem only hold for some optimal solutions";

    addViolation(env, "bounds", description, newViolation, tolerance, holdsForSomeOptima || isExcludedByCutoff);
}

void ReferenceSolution::checkCut(const EnvironmentPtr& env, const std::string& description,
    const std::map<int, double>& elements, double constant, bool isGlobal)
{
    if(!isLifted())
        return;

    auto& stage = stages["cuts"];

    // The cuts of a nonconvex constraint can cut off feasible points
    if(!isGlobal)
    {
        stage.numberOfSkippedChecks++;
        return;
    }

    // The objective variable of the dual problem, if it has one of its own after the variables of the reformulated
    // problem, has the value of the objective function of the reformulated problem, which is minimized
    int objectiveVariableIndex = -1;

    if(env->dualSolver && env->dualSolver->MIPSolver && env->dualSolver->MIPSolver->hasDualAuxiliaryObjectiveVariable())
        objectiveVariableIndex = env->dualSolver->MIPSolver->getDualAuxiliaryObjectiveVariableIndex();

    double value = constant;
    double largestCoefficient = 1.0;

    for(auto& [index, coefficient] : elements)
    {
        double variableValue = std::nan("");

        if(index >= 0 && index < static_cast<int>(reformulatedPoint.size()))
            variableValue = reformulatedPoint[index];
        else if(index == objectiveVariableIndex)
            variableValue = reformulatedObjectiveValue;

        if(std::isnan(variableValue))
        {
            stage.numberOfSkippedChecks++;
            return;
        }

        value += coefficient * variableValue;
        largestCoefficient = std::max(largestCoefficient, std::abs(coefficient));
    }

    stage.numberOfChecks++;

    double violation = value / largestCoefficient;

    if(violation <= env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint"))
        return;

    addViolation(env, "cuts", fmt::format("{} cuts off the reference by {}", description, violation), violation,
        env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint"));
}

void ReferenceSolution::checkDualBound(const EnvironmentPtr& env, double dualBound)
{
    if(!isActive() || std::abs(dualBound) >= SHOT_DBL_MAX)
        return;

    auto& stage = stages["dual bound"];
    stage.numberOfChecks++;

    double scale = std::max(1.0, std::abs(objectiveValue));
    double violation = (isMinimize ? dualBound - objectiveValue : objectiveValue - dualBound) / scale;
    double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

    if(violation <= tolerance)
        return;

    int iteration
        = env->results->getNumberOfIterations() > 0 ? env->results->getCurrentIteration()->iterationNumber : 0;

    addViolation(env, "dual bound",
        fmt::format("the global dual bound {} in iteration {} passes the objective value {} of the reference",
            dualBound, iteration, objectiveValue),
        violation, tolerance);
}

void ReferenceSolution::checkTermination(const EnvironmentPtr& env)
{
    if(!isActive())
        return;

    auto& stage = stages["termination"];
    auto reason = env->results->terminationReason;

    // Only a result that SHOT reports as optimal or infeasible is wrong for a better feasible reference
    if(reason == E_TerminationReason::InfeasibleProblem)
    {
        stage.numberOfChecks++;
        addViolation(
            env, "termination", "the problem is reported as infeasible, but the reference is feasible", 1.0, 0.0);
        return;
    }

    if(reason != E_TerminationReason::AbsoluteGap && reason != E_TerminationReason::RelativeGap
        && reason != E_TerminationReason::ConstraintTolerance)
    {
        stage.numberOfSkippedChecks++;
        return;
    }

    stage.numberOfChecks++;

    if(!env->results->hasPrimalSolution())
    {
        addViolation(env, "termination",
            "SHOT terminated as optimal without a primal solution, but the reference is "
            "feasible",
            1.0, 0.0);
        return;
    }

    double primalBound = env->results->getPrimalBound();
    double difference = isMinimize ? primalBound - objectiveValue : objectiveValue - primalBound;
    double tolerance = std::max(env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute"),
        env->settings->getSetting<double>("Termination.ObjectiveGap.Relative") * std::abs(objectiveValue));

    if(difference <= tolerance)
        return;

    addViolation(env, "termination",
        fmt::format("the reference has the objective value {}, which is better than the primal bound {} by more than "
                    "the objective gap",
            objectiveValue, primalBound),
        difference, tolerance);
}

void ReferenceSolution::addViolation(const EnvironmentPtr& env, const std::string& stage,
    const std::string& description, double violation, double tolerance, bool isSuspicious)
{
    auto& summary = stages[stage];
    isSuspicious = isSuspicious || violation <= tolerance + suspiciousViolation;

    if(isSuspicious)
    {
        if(summary.numberOfSuspiciousViolations == 0)
            env->output->outputInfo(fmt::format(
                " The reference solution has a suspicious violation at the stage {}: {}.", stage, description));

        summary.numberOfSuspiciousViolations++;
        return;
    }

    summary.numberOfViolations++;
    summary.largestViolation = std::max(summary.largestViolation, violation);

    if(summary.numberOfViolations > 1)
        return;

    summary.firstViolation = description;

    if(!env->settings->getSetting<bool>("Output.Debug.StopOnReferenceViolation"))
    {
        env->output->outputWarning(
            fmt::format(" The reference solution is cut off at the stage {}: {}.", stage, description));
        return;
    }

    if(!stopReason.empty())
        return;

    stopReason = fmt::format("reference solution is cut off at the stage {}: {}.", stage, description);
    env->output->outputError(" The " + stopReason);

    if(env->tasks)
        env->tasks->terminate();
}

ScopedReferenceCutoff::ScopedReferenceCutoff(std::shared_ptr<ReferenceSolution> referenceSolution, double cutoff)
    : reference(std::move(referenceSolution))
{
    if(!reference)
        return;

    previousCutoff = reference->activeCutoff;
    reference->activeCutoff = cutoff;
}

ScopedReferenceCutoff::~ScopedReferenceCutoff()
{
    if(reference)
        reference->activeCutoff = previousCutoff;
}

} // namespace SHOT
