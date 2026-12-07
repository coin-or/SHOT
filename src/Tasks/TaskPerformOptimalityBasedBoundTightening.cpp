/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPerformOptimalityBasedBoundTightening.h"

#include "../DualSolver.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../Model/OptimalityBasedBoundTighteningRelaxation.h"
#include "../Model/Problem.h"

#ifdef HAS_CPLEX
#include "../MIPSolver/MIPSolverCplex.h"
#endif

#ifdef HAS_GUROBI
#include "../MIPSolver/MIPSolverGurobi.h"
#endif

#ifdef HAS_CBC
#include "../MIPSolver/MIPSolverCbc.h"
#endif

#ifdef HAS_HIGHS
#include "../MIPSolver/MIPSolverHighs.h"
#endif

#ifdef HAS_SCIP
#include "../MIPSolver/MIPSolverSCIP.h"
#endif

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace SHOT
{

namespace
{
    constexpr double infiniteBound = OptimalityBasedBoundTighteningRelaxation::infiniteBound;

    MIPSolverPtr createMIPSolver(EnvironmentPtr env)
    {
        // The MIP solver has been changed to an available one before bound tightening
        switch(static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver")))
        {
#ifdef HAS_CPLEX
        case ES_MIPSolver::Cplex:
            return (std::make_shared<MIPSolverCplex>(env));
#endif
#ifdef HAS_GUROBI
        case ES_MIPSolver::Gurobi:
            return (std::make_shared<MIPSolverGurobi>(env));
#endif
#ifdef HAS_CBC
        case ES_MIPSolver::Cbc:
        {
            // Cbc solves a copy of the problem without the previous basis, while Clp continues from it
            auto solver = std::make_shared<MIPSolverCbc>(env);
            solver->solveLPsWithLPSolver = true;
            return (solver);
        }
#endif
#ifdef HAS_HIGHS
        case ES_MIPSolver::Highs:
            return (std::make_shared<MIPSolverHighs>(env));
#endif
#ifdef HAS_SCIP
        case ES_MIPSolver::SCIP:
        {
            // SCIP itself gives no reliable dual values, which the bounds are computed from
            auto solver = std::make_shared<MIPSolverSCIP>(env);
            solver->solveLPsWithLPSolver = true;
            return (solver);
        }
#endif
        default:
            return (nullptr);
        }
    }
} // namespace

TaskPerformOptimalityBasedBoundTightening::TaskPerformOptimalityBasedBoundTightening(
    EnvironmentPtr envPtr, ProblemPtr source, VectorDouble point)
    : TaskBase(envPtr), sourceProblem(source), startingPoint(std::move(point))
{
}

TaskPerformOptimalityBasedBoundTightening::~TaskPerformOptimalityBasedBoundTightening() = default;

void TaskPerformOptimalityBasedBoundTightening::run()
{
    if(timer.empty())
        timer = sourceProblem->properties.isReformulated ? "PresolveOBBTReformulated" : "PresolveOBBTOriginal";

    env->timing->startTimer(timer);

    double startTime = env->timing->getElapsedTime("Total");
    double timeLimit = env->settings->getSetting<double>("Presolve.OptimalityBased.TimeLimit") - timeOfEarlierRounds;
    double solveTimeLimit = env->settings->getSetting<double>("Presolve.OptimalityBased.SolveTimeLimit");
    double totalTimeLimit = env->settings->getSetting<double>("Termination.TimeLimit");
    int maxVariables = env->settings->getSetting<int>("Presolve.OptimalityBased.MaxVariables");
    double minImprovementAbsolute
        = env->settings->getSetting<double>("Presolve.OptimalityBased.MinImprovement.Absolute");
    double minImprovementRelative
        = env->settings->getSetting<double>("Presolve.OptimalityBased.MinImprovement.Relative");
    auto variableSelection = static_cast<ES_OptimalityBasedVariableSelection>(
        env->settings->getSetting<int>("Presolve.OptimalityBased.VariableSelection"));
    bool useObjectiveCutoff = env->settings->getSetting<bool>("Presolve.OptimalityBased.UseObjectiveCutoff");
    bool useFiltering = env->settings->getSetting<bool>("Presolve.OptimalityBased.Filtering");

    int numberOfSkippedRows = 0;
    int numberOfOptimalSolves = 0;
    int numberOfNewlyFiniteBounds = 0;
    int numberOfMissingSafeBounds = 0;
    int numberOfDualSimplexSolves = 0;
    int numberOfFilteredProblems = 0;

    OptimalityBasedBoundTighteningRelaxation relaxation(sourceProblem);

    // A constraint with a part without an envelope is left out, since leaving out only that part is not a relaxation
    for(auto& C : sourceProblem->numericConstraints)
    {
        if(!relaxation.addConstraint(C))
            numberOfSkippedRows++;
    }

    // The objective function is not worse than a cutoff, which only removes points that cannot improve on it: the
    // cutoff of the dual problems when it is given by the user or a known solution, or the objective value of a
    // feasible starting point, whichever is better. An objective bound from feasibility-based bound tightening holds
    // over the whole domain, so it is not used. The cutoff is relaxed by the same tolerance as in the dual problems.
    if(useObjectiveCutoff)
    {
        // The cutoff and the starting point are in the sense of the original problem
        bool isMinimize = getOriginalProblem()->objectiveFunction->properties.isMinimize;
        std::optional<double> cutoff;

        if(givenCutoff)
        {
            cutoff = givenCutoff;
        }
        else if((env->settings->getSetting<bool>("Dual.MIP.CutOff.UseInitialValue")
                    || env->results->hasPrimalSolution())
            && std::abs(env->dualSolver->cutOffToUse) < infiniteBound)
        {
            cutoff = env->dualSolver->cutOffToUse;
        }

        if(auto value = getStartingPointObjectiveValue();
            value && (!cutoff || (isMinimize ? *value < *cutoff : *value > *cutoff)))
        {
            cutoff = value;
        }

        if(cutoff)
        {
            double tolerance = env->settings->getSetting<double>("Dual.MIP.CutOff.Tolerance");
            double relaxedCutoff = isMinimize ? *cutoff + tolerance : *cutoff - tolerance;

            // The objective function of a reformulated problem has the value of the original one, with the sign
            // reversed if its direction is, e.g., when a maximization problem is reformulated as a minimization
            double signFactor
                = (sourceProblem->objectiveFunction->direction == getOriginalProblem()->objectiveFunction->direction)
                ? 1.0
                : -1.0;

            if(relaxation.addObjectiveCutoff(sourceProblem->objectiveFunction, signFactor * relaxedCutoff))
                objectiveCutoff = relaxedCutoff;
        }
    }

    // The variables with a missing bound first, then those with the widest domains, with the index as tie-breaker
    // In a reformulated problem, the bounds of the variables of the original problem have been tightened already,
    // so only the auxiliary variables of the reformulations are tightened
    Variables candidates;

    if(sourceProblem->properties.isReformulated)
    {
        for(auto& V : sourceProblem->auxiliaryVariables)
            candidates.push_back(V);

        if(sourceProblem->auxiliaryObjectiveVariable)
            candidates.push_back(sourceProblem->auxiliaryObjectiveVariable);
    }
    else
    {
        candidates = (variableSelection == ES_OptimalityBasedVariableSelection::All)
            ? sourceProblem->allVariables
            : sourceProblem->nonlinearVariables;
    }

    std::vector<VariablePtr> targets;

    for(auto& V : candidates)
    {
        if(V->properties.type == E_VariableType::Semicontinuous || V->properties.type == E_VariableType::Semiinteger
            || V->upperBound - V->lowerBound <= 0.0)
            continue;

        targets.push_back(V);
    }

    auto getPriority = [](const VariablePtr& V)
    {
        int missing = (V->lowerBound <= -infiniteBound ? 1 : 0) + (V->upperBound >= infiniteBound ? 1 : 0);
        return (std::make_pair(-missing, -(V->upperBound - V->lowerBound)));
    };

    std::stable_sort(targets.begin(), targets.end(),
        [&](const VariablePtr& first, const VariablePtr& second)
        {
            auto firstPriority = getPriority(first);
            auto secondPriority = getPriority(second);
            return (firstPriority != secondPriority ? firstPriority < secondPriority
                                                    : first->getIndex() < second->getIndex());
        });

    if(maxVariables > 0 && static_cast<int>(targets.size()) > maxVariables)
        targets.resize(maxVariables);

    auto solver = createMIPSolver(env);

    if(!solver || !solver->initializeProblem() || !relaxation.build(*solver))
    {
        env->output->outputWarning("  - Optimality-based bound tightening not performed, since its relaxation could "
                                   "not be created.");
        stopReason = "no relaxation";
        env->timing->stopTimer(timer);
        return;
    }

    solver->initializeSolverSettings();
    solver->setSolutionLimit(2100000000);

    double constructionTime = env->timing->getElapsedTime("Total") - startTime;

    VectorDouble validLowerBounds;
    VectorDouble validUpperBounds;

    auto getMinimumImprovement = [&](const VariablePtr& V)
    {
        double width = V->upperBound - V->lowerBound;
        return (std::max(minImprovementAbsolute, (width < infiniteBound) ? minImprovementRelative * width : 0.0));
    };

    // Filtering: the LP problem of a bound cannot tighten it if a point of the relaxation is within the minimum
    // improvement of the bound, since the optimum of the LP problem is at least as close to it. The points of earlier
    // LP problems are kept, and for each variable the point, if any, near its lower and its upper bound. A point
    // outside a bound tightened later is no longer a point of the relaxation and is not used.
    size_t numberOfVariables = sourceProblem->allVariables.size();
    std::vector<VectorDouble> filterPoints;
    std::vector<bool> isFilterPointValid;
    std::vector<int> lowerFilterPoint(numberOfVariables, -1);
    std::vector<int> upperFilterPoint(numberOfVariables, -1);

    auto hasValidFilterPoint
        = [&](int point) { return (point >= 0 && isFilterPointValid[static_cast<size_t>(point)]); };

    // The minimum improvement shrinks with the width of the domain, so whether the point is still within it is checked
    // again with the current bounds
    auto canFilter = [&](const VariablePtr& V, bool isMinimize)
    {
        auto index = static_cast<size_t>(V->getIndex());
        int point = (isMinimize ? lowerFilterPoint : upperFilterPoint)[index];

        if(!hasValidFilterPoint(point))
            return (false);

        double value = filterPoints[static_cast<size_t>(point)][index];
        double minimumImprovement = getMinimumImprovement(V);

        return (isMinimize ? value <= V->lowerBound + minimumImprovement : value >= V->upperBound - minimumImprovement);
    };

    auto addFilterPoint = [&](const VectorDouble& solution)
    {
        if(solution.size() < numberOfVariables)
            return;

        int point = static_cast<int>(filterPoints.size());
        bool isUsed = false;

        for(auto& T : targets)
        {
            auto index = static_cast<size_t>(T->getIndex());
            double value = solution[index];
            double minimumImprovement = getMinimumImprovement(T);

            if(!canFilter(T, true) && T->lowerBound > -infiniteBound && value <= T->lowerBound + minimumImprovement)
            {
                lowerFilterPoint[index] = point;
                isUsed = true;
            }

            if(!canFilter(T, false) && T->upperBound < infiniteBound && value >= T->upperBound - minimumImprovement)
            {
                upperFilterPoint[index] = point;
                isUsed = true;
            }
        }

        if(isUsed)
        {
            filterPoints.emplace_back(solution.begin(), solution.begin() + static_cast<long>(numberOfVariables));
            isFilterPointValid.push_back(true);
        }
    };

    auto removeFilterPointsOutsideBounds = [&](const VariablePtr& V)
    {
        auto index = static_cast<size_t>(V->getIndex());
        double lowerTolerance = 1e-9 * std::max(1.0, std::abs(V->lowerBound));
        double upperTolerance = 1e-9 * std::max(1.0, std::abs(V->upperBound));

        for(size_t k = 0; k < filterPoints.size(); k++)
        {
            if(isFilterPointValid[k]
                && (filterPoints[k][index] < V->lowerBound - lowerTolerance
                    || filterPoints[k][index] > V->upperBound + upperTolerance))
            {
                isFilterPointValid[k] = false;
            }
        }
    };

    for(auto& V : targets)
    {
        bool isVariableTightened = false;

        for(bool isMinimize : { true, false })
        {
            double elapsed = env->timing->getElapsedTime("Total");
            double timeLeft = std::min(timeLimit - (elapsed - startTime), totalTimeLimit - elapsed);

            if(env->tasks->isTerminated())
            {
                stopReason = "terminated";
                break;
            }

            if(timeLeft <= 0.0)
            {
                stopReason = "time limit";
                break;
            }

            if(useFiltering && canFilter(V, isMinimize))
            {
                numberOfFilteredProblems++;
                continue;
            }

            if(!solver->replaceLinearObjective({ { V->getIndex(), 1.0 } }, isMinimize))
            {
                stopReason = "objective not replaced";
                break;
            }

            solver->setTimeLimit(std::min(solveTimeLimit, timeLeft));
            auto status = solver->solveProblem();
            numberOfSolves++;

            // The status of a badly scaled LP problem is not reliable, so this does not show that the problem is
            // infeasible
            if(status == E_ProblemSolutionStatus::Infeasible)
            {
                isStoppedByInfeasibleLP = true;
                stopReason = "infeasible LP problem";
                break;
            }

            if(status != E_ProblemSolutionStatus::Optimal)
                continue;

            numberOfOptimalSolves++;

            if(useFiltering)
                addFilterPoint(solver->getVariableSolution(0));

            // The objective value is only used where the safe bound is stronger, i.e., within the accuracy of the LP
            // solver, and the bound is relaxed outwards by a numerical allowance
            double value = solver->getObjectiveValue();

            if(!std::isfinite(value))
                continue;

            double minimumImprovement = getMinimumImprovement(V);

            double current = isMinimize ? V->lowerBound : V->upperBound;
            bool isCurrentFinite = isMinimize ? current > -infiniteBound : current < infiniteBound;

            auto getBound = [&](double objectiveValue)
            {
                double allowance = 1e-6 * std::max(1.0, std::abs(objectiveValue));
                return (isMinimize ? objectiveValue - allowance : objectiveValue + allowance);
            };

            auto isImprovement = [&](double bound)
            { return (isMinimize ? bound > current + minimumImprovement : bound < current - minimumImprovement); };

            auto duals = solver->getConstraintDualSolution();

            // The bounds are only applied when they are safe, e.g., SCIP gives no dual values
            if(duals.empty() && !relaxation.rows.empty())
            {
                stopReason = "no dual values from the MIP solver";
                break;
            }

            relaxation.getValidColumnBounds(sourceProblem, validLowerBounds, validUpperBounds);
            auto safeBound
                = relaxation.getSafeBound(V->getIndex(), isMinimize, duals, validLowerBounds, validUpperBounds);

            auto isSafeImprovement = [&]()
            {
                return (safeBound
                    && isImprovement(getBound(isMinimize ? std::min(value, *safeBound) : std::max(value, *safeBound))));
            };

            // The dual values of the primal simplex are only feasible within the tolerance of the LP solver, and such
            // an error times a large column bound can make the safe bound useless. If the safe bound then prevents a
            // tightening that the objective value gives, the problem is solved again with the dual simplex.
            if(!isSafeImprovement() && isImprovement(getBound(value)))
            {
                elapsed = env->timing->getElapsedTime("Total");
                timeLeft = std::min(timeLimit - (elapsed - startTime), totalTimeLimit - elapsed);

                if(timeLeft > 0.0)
                {
                    solver->setTimeLimit(std::min(solveTimeLimit, timeLeft));

                    if(solver->solveLPProblemWithDualSimplex() == E_ProblemSolutionStatus::Optimal)
                    {
                        numberOfDualSimplexSolves++;
                        double dualSimplexValue = solver->getObjectiveValue();
                        auto dualSimplexDuals = solver->getConstraintDualSolution();

                        if(std::isfinite(dualSimplexValue) && (!dualSimplexDuals.empty() || relaxation.rows.empty()))
                        {
                            auto dualSimplexSafeBound = relaxation.getSafeBound(
                                V->getIndex(), isMinimize, dualSimplexDuals, validLowerBounds, validUpperBounds);

                            // Both safe bounds are valid, so the stronger one is used
                            if(dualSimplexSafeBound)
                            {
                                value = dualSimplexValue;
                                safeBound = !safeBound ? *dualSimplexSafeBound
                                    : isMinimize       ? std::max(*safeBound, *dualSimplexSafeBound)
                                                       : std::min(*safeBound, *dualSimplexSafeBound);
                            }
                        }
                    }
                }
            }

            if(!safeBound)
            {
                numberOfMissingSafeBounds++;
                continue;
            }

            value = isMinimize ? std::min(value, *safeBound) : std::max(value, *safeBound);
            double bound = getBound(value);

            if(!isImprovement(bound))
                continue;

            // A bound beyond the other bound of the variable is not applied
            if((isMinimize && bound > V->upperBound + 1e-6 * std::max(1.0, std::abs(V->upperBound)))
                || (!isMinimize && bound < V->lowerBound - 1e-6 * std::max(1.0, std::abs(V->lowerBound))))
                continue;

            auto interval = isMinimize ? Interval(std::min(bound, V->upperBound), V->upperBound)
                                       : Interval(V->lowerBound, std::max(bound, V->lowerBound));

            if(!V->tightenBounds(interval))
                continue;

            numberOfTightenedBounds++;
            isVariableTightened = true;

            if(useFiltering)
                removeFilterPointsOutsideBounds(V);

            if(!isCurrentFinite)
                numberOfNewlyFiniteBounds++;

            // The relaxation implies the bound, so its variable gets it as well, e.g., after integer rounding. A
            // missing bound is given as the infinity of the MIP solver, as when the variable was added.
            double infinity = solver->getUnboundedVariableBoundValue();
            solver->updateVariableBound(V->getIndex(),
                std::max(OptimalityBasedBoundTighteningRelaxation::getRelaxationLowerBound(V), -infinity),
                std::min(OptimalityBasedBoundTighteningRelaxation::getRelaxationUpperBound(V), infinity));
        }

        if(isVariableTightened)
            numberOfTightenedVariables++;

        if(!stopReason.empty())
            break;
    }

    double totalTime = env->timing->getElapsedTime("Total") - startTime;
    time = totalTime;
    isCompleted = stopReason.empty();

    // The reason is only given when not all variables were done, e.g., at the time limit
    std::string stopped = stopReason.empty() ? "" : fmt::format(" (stopped: {})", stopReason);

    // The objective cutoff is given since the bounds depend on it
    std::string cutoffText = objectiveCutoff ? fmt::format(" with the objective cutoff {}", *objectiveCutoff) : "";

    std::string roundText = (round > 1) ? fmt::format(" (round {})", round) : "";

    std::string summary = fmt::format("  - Optimality-based{}: {} variables tightened in {} LP {}{}{}.", roundText,
        numberOfTightenedVariables, numberOfSolves, numberOfSolves == 1 ? "problem" : "problems", cutoffText, stopped);

    env->output->outputDebug(summary);

    env->output->outputDebug(
        fmt::format("  - Optimality-based relaxation: {} linear, {} quadratic and {} nonlinear constraints ({} left "
                    "out); {} products, {} functions and {} linear subexpressions with {} envelope rows ({} left "
                    "out), and {} subexpressions bounded by their interval enclosures.",
            relaxation.numberOfLinearConstraints, relaxation.numberOfQuadraticConstraints,
            relaxation.numberOfNonlinearConstraints, numberOfSkippedRows, relaxation.numberOfProductColumns,
            relaxation.numberOfFunctionColumns, relaxation.numberOfLinearColumns, relaxation.numberOfEnvelopeRows,
            relaxation.numberOfSkippedEnvelopeRows, relaxation.numberOfEnclosureColumns));

    env->output->outputDebug(fmt::format("  - Optimality-based: {} bounds tightened, {} newly finite, {} of {} LP "
                                         "problems solved to optimality, {} skipped by filtering, {} without a safe "
                                         "bound, {} solved again with the dual simplex, in {:.2f} s ({:.2f} s "
                                         "construction).",
        numberOfTightenedBounds, numberOfNewlyFiniteBounds, numberOfOptimalSolves, numberOfSolves,
        numberOfFilteredProblems, numberOfMissingSafeBounds, numberOfDualSimplexSolves, totalTime, constructionTime));

    env->timing->stopTimer(timer);
}

ProblemPtr TaskPerformOptimalityBasedBoundTightening::getOriginalProblem()
{
    return ((sourceProblem->properties.isReformulated && env->problem) ? env->problem : sourceProblem);
}

std::optional<double> TaskPerformOptimalityBasedBoundTightening::getStartingPointObjectiveValue()
{
    // The starting point is one of the original problem, also when the reformulated problem is tightened
    auto originalProblem = getOriginalProblem();
    auto& point = startingPoint;

    if(point.size() != static_cast<size_t>(originalProblem->properties.numberOfVariables))
        return (std::nullopt);

    for(auto& value : point)
    {
        if(!std::isfinite(value))
            return (std::nullopt);
    }

    double linearTolerance = env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint");
    double nonlinearTolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

    std::string violation;

    if(!originalProblem->areVariableBoundsFulfilled(point, linearTolerance))
        violation = "the variable bounds";
    else if(!originalProblem->areIntegralityConstraintsFulfilled(
                point, env->settings->getSetting<double>("Primal.Tolerance.Integer")))
        violation = "the integrality";
    else if(!originalProblem->areSpecialOrderedSetsFulfilled(point, linearTolerance))
        violation = "the special ordered sets";
    else if(!originalProblem->areLinearConstraintsFulfilled(point, linearTolerance)
        || !originalProblem->areQuadraticConstraintsFulfilled(point, nonlinearTolerance)
        || !originalProblem->areNonlinearConstraintsFulfilled(point, nonlinearTolerance))
    {
        auto mostDeviating = originalProblem->getMaxNumericConstraintValue(point, originalProblem->numericConstraints);
        violation = fmt::format("the constraints, e.g., {} by {}", mostDeviating.constraint->name, mostDeviating.error);
    }

    if(!violation.empty())
    {
        env->output->outputDebug(fmt::format(
            "  - Optimality-based: the starting point is not used as cutoff, since it violates {}.", violation));
        return (std::nullopt);
    }

    double value = originalProblem->objectiveFunction->calculateValue(point);

    if(!std::isfinite(value) || std::abs(value) >= infiniteBound)
        return (std::nullopt);

    return (value);
}

std::string TaskPerformOptimalityBasedBoundTightening::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
