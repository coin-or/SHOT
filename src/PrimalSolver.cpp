/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "PrimalSolver.h"

#include "Callback.h"
#include "Output.h"
#include "Results.h"
#include "Settings.h"
#include "Timing.h"

#include "Debug/RunRecord.h"

#include "Model/Problem.h"
#include "Model/ObjectiveFunction.h"
#include "Model/Constraints.h"

namespace SHOT
{

namespace
{
    // The constraint and by how much its value exceeds the tolerance
    std::string describeViolation(const NumericConstraintValue& value, double violation, double tolerance)
    {
        return (fmt::format("{}: {:.3e} > {:g}", value.constraint->name, violation, tolerance));
    }
} // namespace

void PrimalSolver::recoverEliminatedVariables(VectorDouble& point, E_PrimalSolutionSource source) const
{
    // A variable eliminated by presolve is an unused column of the reformulated problem, so a point that SHOT has made
    // there has no value for it. A point from outside SHOT, e.g., from a callback, is used as given and checked in the
    // original problem.
    if(source == E_PrimalSolutionSource::ExternalPrimalSolution || !env->presolvedProblem
        || !env->presolvedProblem->hasEliminatedVariables())
        return;

    env->presolvedProblem->recoverEliminatedVariables(point);
}

bool PrimalSolver::addPrimalSolutionCandidate(VectorDouble pt, E_PrimalSolutionSource source, int iter)
{
    recoverEliminatedVariables(pt, source);

    // Only keep variables from the original problem (remove auxiliary variables from reformulated problem)
    if((int)pt.size() > env->problem->properties.numberOfVariables)
        pt.resize(env->problem->properties.numberOfVariables);

    PrimalSolution sol;

    sol.point = pt;
    sol.sourceType = source;
    sol.objValue = env->problem->objectiveFunction->calculateValue(pt);
    sol.iterFound = iter;

    if(env->problem->properties.numberOfNonlinearConstraints > 0)
    {
        auto maxDevNonlinear = env->problem->getMaxNumericConstraintValue(pt, env->problem->nonlinearConstraints);
        sol.maxDeviatingConstraintNonlinear
            = PairIndexValue(maxDevNonlinear.constraint->getIndex(), maxDevNonlinear.normalizedValue);
    }

    if(env->problem->properties.numberOfLinearConstraints > 0)
    {
        auto maxDevLinear = env->problem->getMaxNumericConstraintValue(pt, env->problem->linearConstraints);
        sol.maxDeviatingConstraintLinear
            = PairIndexValue(maxDevLinear.constraint->getIndex(), maxDevLinear.normalizedValue);
    }

    env->primalSolver->primalSolutionCandidates.push_back(sol);

    return this->checkPrimalSolutionCandidates();
}

void PrimalSolver::addPrimalSolutionCandidates(std::vector<VectorDouble> pts, E_PrimalSolutionSource source, int iter)
{
    for(auto& PT : pts)
    {
        addPrimalSolutionCandidate(PT, source, iter);
    }
}

bool PrimalSolver::addPrimalSolutionCandidate(SolutionPoint pt, E_PrimalSolutionSource source)
{
    recoverEliminatedVariables(pt.point, source);

    // Only keep variables from the original problem (remove auxiliary variables from reformulated problem)
    if((int)pt.point.size() > env->problem->properties.numberOfVariables)
        pt.point.resize(env->problem->properties.numberOfVariables);

    PrimalSolution sol;

    sol.point = pt.point;
    sol.sourceType = source;
    sol.objValue = env->problem->objectiveFunction->calculateValue(sol.point);
    sol.iterFound = pt.iterFound;

    env->primalSolver->primalSolutionCandidates.push_back(sol);

    return this->checkPrimalSolutionCandidates();
}

void PrimalSolver::addPrimalSolutionCandidates(std::vector<SolutionPoint> pts, E_PrimalSolutionSource source)
{
    for(auto& PT : pts)
    {
        addPrimalSolutionCandidate(PT, source);
    }
}

bool PrimalSolver::checkPrimalSolutionCandidates()
{
    ScopedTimer primalTimer(env->timing, "PrimalStrategy");

    bool isAccepted = false;

    for(auto& cand : env->primalSolver->primalSolutionCandidates)
    {
        bool checkCandidate = true;

        if(env->callbacks->isActive(E_CallbackLocation::PrimalCandidateCheck))
        {
            VectorDouble candidatePoint(cand.point.begin(),
                cand.point.begin() + std::min((int)cand.point.size(), env->problem->properties.numberOfVariables));

            auto context = std::make_shared<PrimalCandidateCheckContext>(
                env, std::move(candidatePoint), cand.objValue, cand.sourceType);
            env->callbacks->invoke(*context);

            // Check if the candidate has been rejected by a callback
            if(context->isCandidateRejected())
                checkCandidate = false;

            context->invalidate();

            if(!checkCandidate)
            {
                PrimalCandidate candidate;
                candidate.iteration = cand.iterFound;
                candidate.source = cand.sourceType;
                candidate.objectiveValue = cand.objValue;
                candidate.outcome = E_PrimalCandidateOutcome::RejectedByCallback;
                candidate.detail = "PrimalCandidateCheck";
                recordCandidate(candidate);
            }
        }

        isAccepted = checkCandidate && this->checkPrimalSolutionPoint(cand);

        // An external point, e.g., the starting point of the model, is a starting point for the NLP solver only if it
        // is not a primal solution itself, so that the NLP problem can repair a point that is almost feasible
        if(!isAccepted && cand.sourceType == E_PrimalSolutionSource::ExternalPrimalSolution)
            startingPointsForNLP.push_back(cand.point);
    }

    env->primalSolver->primalSolutionCandidates.clear();

    return isAccepted;
}

bool PrimalSolver::checkPrimalSolutionPoint(PrimalSolution primalSol)
{
    PrimalCandidate candidate;
    candidate.iteration = primalSol.iterFound;
    candidate.source = primalSol.sourceType;

    bool isAccepted = checkPrimalSolutionPoint(std::move(primalSol), candidate);
    recordCandidate(candidate);

    return (isAccepted);
}

void PrimalSolver::recordCandidate(const PrimalCandidate& candidate)
{
    if(env->runRecord && env->settings->getSetting<bool>("Output.Debug.Enable"))
        lastCandidateNumber = env->runRecord->addPrimalCandidate(candidate);
}

bool PrimalSolver::checkPrimalSolutionPoint(PrimalSolution primalSol, PrimalCandidate& candidate)
{
    std::string sourceDesc;

    VectorDouble tmpPoint(
        primalSol.point.begin(), primalSol.point.begin() + env->problem->properties.numberOfVariables);

    double tmpObjVal = primalSol.objValue;

    bool isVariableBoundsFulfilled = true;

    switch(primalSol.sourceType)
    {
    case E_PrimalSolutionSource::Rootsearch:
        sourceDesc = "line search";
        break;
    case E_PrimalSolutionSource::RootsearchFixedIntegers:
        sourceDesc = "line search fixed";
        break;
    case E_PrimalSolutionSource::NLPFixedIntegers:
        sourceDesc = "NLP fixed";
        break;
    case E_PrimalSolutionSource::MIPSolutionPool:
        sourceDesc = "MIP sol. pool";
        break;
    case E_PrimalSolutionSource::LPFixedIntegers:
        sourceDesc = "LP fixed";
        break;
    case E_PrimalSolutionSource::MIPCallback:
        sourceDesc = "MIP callback";
        break;
    case E_PrimalSolutionSource::InteriorPointSearch:
        sourceDesc = "Interior point search";
        break;
    case E_PrimalSolutionSource::ConvexBounding:
        sourceDesc = "Convex MIP bounding";
        break;
    case E_PrimalSolutionSource::FeasibilityPump:
        sourceDesc = "feasibility pump";
        break;
    case E_PrimalSolutionSource::NLPDiving:
        sourceDesc = "NLP diving";
        break;
    case E_PrimalSolutionSource::FeasibilityRestart:
        sourceDesc = "feasibility restart";
        break;
    case E_PrimalSolutionSource::RINS:
        sourceDesc = "RINS";
        break;
    case E_PrimalSolutionSource::CenterCut:
        sourceDesc = "center-cut";
        break;
    default:
        sourceDesc = "other";
        break;
    }

    env->output->outputDebug(fmt::format(
        "        Checking primal solution point with objective value {} from {}.", primalSol.objValue, sourceDesc));

    primalSol.sourceDescription = sourceDesc;

    // Recalculate the objective to be sure it is correct
    primalSol.objValue = env->problem->objectiveFunction->calculateValue(primalSol.point);
    tmpObjVal = primalSol.objValue;
    candidate.objectiveValue = tmpObjVal;

    // Check that solution fulfills bounds, project back otherwise
    bool reCalculateObjective = false;

    // A continuous variable may exceed its bounds by as much as Ipopt relaxes them (bound_relax_factor), since
    // projecting it to the bound can violate a linear constraint with a large coefficient, e.g., 1000 * 1e-8 > 1e-6
    auto boundTolerance = [](double bound) { return (1e-8 * std::max(1.0, std::abs(bound))); };

    auto integerTol = env->settings->getSetting<double>("Primal.Tolerance.Integer");

    // An integer variable outside its bounds is projected to the nearest integer within them
    auto integerUpperBound = [integerTol](double bound) { return (std::floor(bound + integerTol)); };
    auto integerLowerBound = [integerTol](double bound) { return (std::ceil(bound - integerTol)); };

    for(auto& V : env->problem->realVariables)
    {
        auto value = V->calculate(tmpPoint);

        if(value > V->upperBound + boundTolerance(V->upperBound))
        {
            isVariableBoundsFulfilled = false;
            tmpPoint.at(V->getIndex()) = V->upperBound;
        }
        else if(value < V->lowerBound - boundTolerance(V->lowerBound))
        {
            isVariableBoundsFulfilled = false;
            tmpPoint.at(V->getIndex()) = V->lowerBound;
        }
    }

    for(auto& V : env->problem->semicontinuousVariables)
    {
        auto value = V->calculate(tmpPoint);

        if(value == 0.0)
        {
        }
        else if(Utilities::isAlmostZero(value, 1e-7))
        {
            tmpPoint.at(V->getIndex()) = 0.0;
            isVariableBoundsFulfilled = false;
        }
        else
        {
            double lb, ub;

            if(V->semiBound < 0.0)
            {
                lb = V->lowerBound;
                ub = V->semiBound;
            }
            else
            {
                lb = V->semiBound;
                ub = V->upperBound;
            }

            if(value > ub)
            {
                isVariableBoundsFulfilled = false;
                double diffToZero = std::abs(value);
                double diffToLowerBound = std::abs(V->lowerBound - value);

                if(diffToZero < diffToLowerBound)
                    tmpPoint.at(V->getIndex()) = 0.0;
                else
                    tmpPoint.at(V->getIndex()) = ub;
            }
            else if(value < lb)
            {
                isVariableBoundsFulfilled = false;
                double diffToZero = std::abs(value);
                double diffToLowerBound = std::abs(V->lowerBound - value);

                if(diffToZero < diffToLowerBound)
                    tmpPoint.at(V->getIndex()) = 0.0;
                else
                    tmpPoint.at(V->getIndex()) = lb;
            }
        }
    }

    for(auto& V : env->problem->semiintegerVariables)
    {
        auto value = V->calculate(tmpPoint);

        if(value == 0.0)
        {
        }
        else if(Utilities::isAlmostZero(value, 1e-7))
        {
            tmpPoint.at(V->getIndex()) = 0.0;
            isVariableBoundsFulfilled = false;
        }
        else
        {
            double lb, ub;
            if(V->semiBound < 0.0)
            {
                lb = V->lowerBound;
                ub = V->semiBound;
            }
            else
            {
                lb = V->semiBound;
                ub = V->upperBound;
            }

            if(value > ub)
            {
                isVariableBoundsFulfilled = false;
                double diffToZero = std::abs(value);
                double diffToLowerBound = std::abs(V->lowerBound - value);

                if(diffToZero < diffToLowerBound)
                    tmpPoint.at(V->getIndex()) = 0.0;
                else
                    tmpPoint.at(V->getIndex()) = integerUpperBound(ub);
            }
            else if(value < lb)
            {
                isVariableBoundsFulfilled = false;
                double diffToZero = std::abs(value);
                double diffToLowerBound = std::abs(V->lowerBound - value);

                if(diffToZero < diffToLowerBound)
                    tmpPoint.at(V->getIndex()) = 0.0;
                else
                    tmpPoint.at(V->getIndex()) = integerLowerBound(lb);
            }
        }
    }

    for(auto& V : env->problem->integerVariables)
    {
        auto value = V->calculate(tmpPoint);

        if(value > V->upperBound)
        {
            isVariableBoundsFulfilled = false;
            tmpPoint.at(V->getIndex()) = integerUpperBound(V->upperBound);
        }
        else if(value < V->lowerBound)
        {
            isVariableBoundsFulfilled = false;
            tmpPoint.at(V->getIndex()) = integerLowerBound(V->lowerBound);
        }
    }

    // A binary variable is projected to its bound, which is 0 or 1. A binary variable fixed to 1 can be slightly below
    // 1 in an NLP solution, since the NLP solver relaxes the bounds, and would otherwise be set to 0.
    for(auto& V : env->problem->binaryVariables)
    {
        auto value = V->calculate(tmpPoint);

        if(value > V->upperBound)
        {
            isVariableBoundsFulfilled = false;
            tmpPoint.at(V->getIndex()) = integerUpperBound(V->upperBound);
        }
        else if(value < V->lowerBound)
        {
            isVariableBoundsFulfilled = false;
            tmpPoint.at(V->getIndex()) = integerLowerBound(V->lowerBound);
        }
    }

    if(!isVariableBoundsFulfilled)
    {
        reCalculateObjective = true;
        env->output->outputDebug("         Variable bounds not fulfilled. Projection to bounds performed.");
        primalSol.boundProjectionPerformed = true;
    }
    else
    {
        env->output->outputDebug("         All variable bounds fulfilled.");
        primalSol.boundProjectionPerformed = false;
    }

    candidate.isProjectedOntoBounds = primalSol.boundProjectionPerformed;

    // Check that it fulfills integer constraints, round otherwise
    if(env->problem->properties.numberOfDiscreteVariables > 0)
    {
        bool isRounded = false;

        VectorDouble ptRounded(tmpPoint);

        double maxIntegerError = 0.0;

        for(auto& V : env->problem->integerVariables)
        {
            auto value = V->calculate(tmpPoint);
            int index = V->getIndex();

            double rounded = std::round(value);
            double error = std::abs(rounded - value);

            maxIntegerError = std::max(maxIntegerError, error);

            if(error > integerTol)
            {
                ptRounded.at(index) = rounded;
                isRounded = true;
            }
        }

        for(auto& V : env->problem->binaryVariables)
        {
            auto value = V->calculate(tmpPoint);
            int index = V->getIndex();

            double rounded = std::round(value);
            double error = std::abs(rounded - value);

            maxIntegerError = std::max(maxIntegerError, error);

            if(error > integerTol)
            {
                ptRounded.at(index) = rounded;
                isRounded = true;
            }
        }

        for(auto& V : env->problem->semiintegerVariables)
        {
            auto value = V->calculate(tmpPoint);
            int index = V->getIndex();

            double rounded = std::round(value);
            double error = std::abs(rounded - value);

            maxIntegerError = std::max(maxIntegerError, error);

            if(error > integerTol)
            {
                ptRounded.at(index) = rounded;
                isRounded = true;
            }
        }

        if(isRounded)
        {
            reCalculateObjective = true;
            tmpPoint = ptRounded;

            auto tmpLine = fmt::format(
                "         Discrete variables were not fulfilled to tolerance {}. Rounding performed...", integerTol);
            env->output->outputDebug(tmpLine);
        }
        else
        {
            auto tmpLine = fmt::format("         All discrete variables are fulfilled to tolerance {}.", integerTol);
            env->output->outputDebug(tmpLine);
        }

        primalSol.integerRoundingPerformed = isRounded;
        primalSol.maxIntegerToleranceError = maxIntegerError;
        candidate.isRounded = isRounded;
        candidate.maximumIntegerError = maxIntegerError;

        // A discrete variable within the integer tolerance of an integer is set to that integer if the constraints are
        // still fulfilled. Otherwise, a point with, e.g., a binary variable at 1e-6 that the objective function
        // penalizes can have an objective value better than the optimal one. If the constraints are not fulfilled,
        // e.g., when a continuous variable is bounded by a multiple of the binary variable, a point from a line search
        // is not used, since it is only an interpolation and the fixed NLP problem is solved for its integer
        // combination. Other points are kept as they are, since a solution of the MIP problem can be the only primal
        // solution found.
        VectorDouble ptIntegral(tmpPoint);
        bool isIntegralPointDifferent = false;

        for(auto& V : env->problem->allVariables)
        {
            if(V->properties.type != E_VariableType::Binary && V->properties.type != E_VariableType::Integer
                && V->properties.type != E_VariableType::Semiinteger)
                continue;

            int index = V->getIndex();
            double rounded = std::round(ptIntegral.at(index));

            if(rounded != ptIntegral.at(index))
            {
                ptIntegral.at(index) = rounded;
                isIntegralPointDifferent = true;
            }
        }

        if(isIntegralPointDifferent)
        {
            std::string violation;

            if(areConstraintsFulfilled(ptIntegral, violation))
            {
                reCalculateObjective = true;
                tmpPoint = ptIntegral;

                env->output->outputDebug("         Discrete variables set to the integers within the tolerance.");
            }
            else if(primalSol.sourceType == E_PrimalSolutionSource::Rootsearch
                || primalSol.sourceType == E_PrimalSolutionSource::RootsearchFixedIntegers)
            {
                env->output->outputDebug("         The constraints are not fulfilled with the discrete variables set "
                                         "to the integers within the tolerance.");

                candidate.outcome = E_PrimalCandidateOutcome::IntegersNotSnappable;
                candidate.detail = violation;
                return (false);
            }
        }
    }

    // Check that solution fulfills special ordered sets
    if(env->problem->properties.numberOfSpecialOrderedSets > 0
        && !env->problem->areSpecialOrderedSetsFulfilled(tmpPoint, integerTol))
    {
        env->output->outputDebug(
            fmt::format("         Special ordered sets not fulfilled to tolerance {}.", integerTol));

        candidate.outcome = E_PrimalCandidateOutcome::SpecialOrderedSetsViolated;
        candidate.detail = fmt::format("tolerance {:g}", integerTol);
        return (false);
    }

    // Recalculate the objective if rounding or projection has been performed
    if(reCalculateObjective)
    {
        tmpObjVal = env->problem->objectiveFunction->calculateValue(tmpPoint);
        candidate.objectiveValue = tmpObjVal;
    }

    // A point where the objective is not finite, e.g. 1/x in x = 0, is not a solution: it would be the incumbent and
    // be reported as a feasible solution without a primal bound
    if(!std::isfinite(tmpObjVal))
    {
        env->output->outputDebug(
            fmt::format("         The objective value {} of the primal solution candidate is not finite.", tmpObjVal));

        candidate.outcome = E_PrimalCandidateOutcome::ObjectiveNotFinite;
        candidate.detail = fmt::format("{}", tmpObjVal);
        return (false);
    }

    // For example rootsearches may violate linear constraints
    // An interior point is not trusted, since it can be a point moved toward the center of the variable bounds when
    // the minimax problem gave no usable one (TaskFindInteriorPoint), which need not fulfill any linear constraint
    // MIP solutions can violate the original linear constraints after numerical recovery. Callbacks may run before
    // the iteration is marked repaired, so these points must always be checked, regardless of the repair flag.
    bool acceptableType = (primalSol.sourceType == E_PrimalSolutionSource::NLPFixedIntegers
        || primalSol.sourceType == E_PrimalSolutionSource::FeasibilityPump
        || primalSol.sourceType == E_PrimalSolutionSource::NLPDiving
        || primalSol.sourceType == E_PrimalSolutionSource::FeasibilityRestart
        || primalSol.sourceType == E_PrimalSolutionSource::RINS
        || primalSol.sourceType == E_PrimalSolutionSource::CenterCut
        || primalSol.sourceType == E_PrimalSolutionSource::LPFixedIntegers);

    if(!primalSol.integerRoundingPerformed && !primalSol.boundProjectionPerformed && acceptableType
        && env->settings->getSetting<bool>("Primal.Tolerance.TrustLinearConstraintValues"))
    {
        env->output->outputDebug(
            "         Assuming that linear constraints are fulfilled since solution is from a subsolver.");
    }
    else
    {
        // Without linear constraints, the default value of the solution is kept
        PairIndexValue mostDevLinearConstraints = primalSol.maxDeviatingConstraintLinear;

        if(env->problem->properties.numberOfLinearConstraints > 0)
        {
            auto maxLinearConstraintValue
                = env->problem->getMaxNumericConstraintValue(tmpPoint, env->problem->linearConstraints);

            mostDevLinearConstraints.index = maxLinearConstraintValue.constraint->getIndex();
            mostDevLinearConstraints.value = maxLinearConstraintValue.normalizedValue;

            auto linTol = env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint");

            if(maxLinearConstraintValue.error > linTol)
            {
                auto tmpLine = fmt::format("         Linear constraints are not fulfilled. Most deviating {}: {} > {}.",
                    maxLinearConstraintValue.constraint->name, maxLinearConstraintValue.error, linTol);
                env->output->outputDebug(tmpLine);

                candidate.outcome = E_PrimalCandidateOutcome::LinearConstraintViolated;
                candidate.detail = describeViolation(maxLinearConstraintValue, maxLinearConstraintValue.error, linTol);
                return (false);
            }
            else
            {
                auto tmpLine = fmt::format("         Linear constraints are fulfilled. Most deviating {}: {} < {}.",
                    maxLinearConstraintValue.constraint->getIndex(), maxLinearConstraintValue.error, linTol);
                env->output->outputDebug(tmpLine);
            }
        }

        primalSol.maxDeviatingConstraintLinear = mostDevLinearConstraints;
    }

    // Check if quadratic constraints are fulfilled
    if(env->problem->properties.numberOfQuadraticConstraints > 0)
    {
        PairIndexValue mostDevQuadraticConstraints;

        auto maxQuadraticConstraintValue
            = env->problem->getMaxNumericConstraintValue(tmpPoint, env->problem->quadraticConstraints);

        mostDevQuadraticConstraints.index = maxQuadraticConstraintValue.constraint->getIndex();
        mostDevQuadraticConstraints.value = maxQuadraticConstraintValue.normalizedValue;

        auto nonlinTol = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

        if(mostDevQuadraticConstraints.value > nonlinTol)
        {
            auto tmpLine = fmt::format("         Quadratic constraints are not fulfilled. Most deviating {}: {} > {}.",
                maxQuadraticConstraintValue.constraint->getIndex(), maxQuadraticConstraintValue.error, nonlinTol);
            env->output->outputDebug(tmpLine);

            candidate.outcome = E_PrimalCandidateOutcome::QuadraticConstraintViolated;
            candidate.detail = describeViolation(
                maxQuadraticConstraintValue, maxQuadraticConstraintValue.normalizedValue, nonlinTol);
            return (false);
        }
        else
        {
            auto tmpLine = fmt::format("         Quadratic constraints are fulfilled. Most deviating {}: {} < {}.",
                maxQuadraticConstraintValue.constraint->getIndex(), maxQuadraticConstraintValue.error, nonlinTol);
            env->output->outputDebug(tmpLine);
        }

        primalSol.maxDeviatingConstraintQuadratic = mostDevQuadraticConstraints;
    }

    // Check if nonlinear constraints are fulfilled
    if(env->problem->properties.numberOfNonlinearConstraints > 0)
    {
        PairIndexValue mostDevNonlinearConstraints;

        auto maxNonlinearConstraintValue
            = env->problem->getMaxNumericConstraintValue(tmpPoint, env->problem->nonlinearConstraints);

        mostDevNonlinearConstraints.index = maxNonlinearConstraintValue.constraint->getIndex();
        mostDevNonlinearConstraints.value = maxNonlinearConstraintValue.normalizedValue;

        auto nonlinTol = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

        if(mostDevNonlinearConstraints.value > nonlinTol)
        {
            auto tmpLine = fmt::format("         Nonlinear constraints are not fulfilled. Most deviating {}: {} > {}.",
                maxNonlinearConstraintValue.constraint->getIndex(), mostDevNonlinearConstraints.value, nonlinTol);
            env->output->outputDebug(tmpLine);

            candidate.outcome = E_PrimalCandidateOutcome::NonlinearConstraintViolated;
            candidate.detail = describeViolation(
                maxNonlinearConstraintValue, maxNonlinearConstraintValue.normalizedValue, nonlinTol);
            return (false);
        }
        else
        {
            auto tmpLine = fmt::format("         Nonlinear constraints are fulfilled. Most deviating {}: {} < {}.",
                maxNonlinearConstraintValue.constraint->getIndex(), mostDevNonlinearConstraints.value, nonlinTol);
            env->output->outputDebug(tmpLine);
        }

        primalSol.maxDeviatingConstraintNonlinear = mostDevNonlinearConstraints;
    }

    primalSol.objValue = tmpObjVal;

    // Make sure no extra (auxiliary) values are in the vector
    if((int)tmpPoint.size() > env->problem->properties.numberOfVariables)
        tmpPoint.resize(env->problem->properties.numberOfVariables);

    primalSol.point = tmpPoint;

    // The primal bound before the solution is added, to which a solution that is not a new incumbent is compared
    bool hadPrimalSolution = env->results->hasPrimalSolution();
    double previousPrimalBound = env->results->getPrimalBound();

    candidate.isAccepted = true;
    candidate.outcome = env->results->addPrimalSolution(primalSol);

    if(candidate.outcome != E_PrimalCandidateOutcome::Duplicate
        && candidate.outcome != E_PrimalCandidateOutcome::PoolFull)
        candidate.solutionNumber = env->solutionStatistics.numberOfFoundPrimalSolutions;

    if(hadPrimalSolution && candidate.outcome != E_PrimalCandidateOutcome::Duplicate)
        candidate.detail = fmt::format("incumbent {:.10g}", previousPrimalBound);

    return (true);
}

bool PrimalSolver::areConstraintsFulfilled(const VectorDouble& point, std::string& violation)
{
    if(env->problem->properties.numberOfLinearConstraints > 0)
    {
        auto linearTolerance = env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint");
        auto value = env->problem->getMaxNumericConstraintValue(point, env->problem->linearConstraints);

        if(value.error > linearTolerance)
        {
            violation = describeViolation(value, value.error, linearTolerance);
            return (false);
        }
    }

    auto nonlinearTolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

    if(env->problem->properties.numberOfQuadraticConstraints > 0)
    {
        auto value = env->problem->getMaxNumericConstraintValue(point, env->problem->quadraticConstraints);

        if(value.normalizedValue > nonlinearTolerance)
        {
            violation = describeViolation(value, value.normalizedValue, nonlinearTolerance);
            return (false);
        }
    }

    if(env->problem->properties.numberOfNonlinearConstraints > 0)
    {
        auto value = env->problem->getMaxNumericConstraintValue(point, env->problem->nonlinearConstraints);

        if(value.normalizedValue > nonlinearTolerance)
        {
            violation = describeViolation(value, value.normalizedValue, nonlinearTolerance);
            return (false);
        }
    }

    return (true);
}

void PrimalSolver::addFixedNLPCandidate(
    VectorDouble pt, E_PrimalNLPSource source, double objVal, int iter, PairIndexValue maxConstrDev)
{
    auto candidate = createFixedNLPCandidate(pt, source, objVal, iter, maxConstrDev);

    if(!hasFixedNLPCandidateBeenTested(candidate.discreteVariablePointHashes))
    {
        fixedPrimalNLPCandidates.push_back(candidate);
    }
    else
        env->output->outputDebug(
            fmt::format("        Candidate for fixed integer search with hash {} has been used already.",
                candidate.discreteVariablePointHashes.first));
}

PrimalFixedNLPCandidate PrimalSolver::createFixedNLPCandidate(
    VectorDouble pt, E_PrimalNLPSource source, double objVal, int iter, PairIndexValue maxConstrDev)
{
    VectorDouble candidate(pt);

    if((int)candidate.size() < env->reformulatedProblem->properties.numberOfVariables)
        env->reformulatedProblem->augmentAuxiliaryVariableValues(candidate);

    assert((int)candidate.size() == env->reformulatedProblem->properties.numberOfVariables);

    // The values are rounded rather than truncated, so that values on either side of an integer within the tolerance
    // give the same combination; they are kept as doubles since they may be outside the range of an int
    VectorDouble discreteVariableValues;
    discreteVariableValues.reserve(env->reformulatedProblem->properties.numberOfDiscreteVariables);

    for(auto& VAR : env->reformulatedProblem->allVariables)
    {
        if(VAR->properties.type == E_VariableType::Binary || VAR->properties.type == E_VariableType::Integer
            || VAR->properties.type == E_VariableType::Semiinteger)
            discreteVariableValues.push_back(std::round(candidate[VAR->getIndex()]));
    }

    // The fixed NLP problem also has the choices in the special ordered sets fixed, so they are part of the combination
    if(env->reformulatedProblem->hasNondiscreteSpecialOrderedSetVariables())
    {
        for(auto C : env->reformulatedProblem->getSpecialOrderedSetChoices(candidate))
            discreteVariableValues.push_back(C);
    }

    PairDouble pointHashes;

    // Without discrete variables, every point would have the same integer combination
    if(env->settings->getSetting<bool>("Primal.FixedInteger.OnlyUniqueIntegerCombinations")
        && !discreteVariableValues.empty())
    {
        pointHashes = Utilities::calculateHashes(discreteVariableValues);
    }
    else
    {
        pointHashes = Utilities::calculateHashes(candidate);
    }

    return (PrimalFixedNLPCandidate { candidate, source, objVal, iter, maxConstrDev, pointHashes });
}

bool PrimalSolver::hasFixedNLPCandidateBeenTested(const PairDouble& hashes)
{
    for(auto& IC : usedPrimalNLPCandidates)
    {
        if(Utilities::haveSameHashes(IC.discreteVariablePointHashes, hashes))
        {
            return (true);
        }
    }

    return (false);
}

} // namespace SHOT
