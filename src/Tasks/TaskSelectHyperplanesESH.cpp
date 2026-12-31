/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskSelectHyperplanesESH.h"

#include "../DualSolver.h"
#include "../MIPSolver/IMIPSolver.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Utilities.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include "TaskSelectHyperplanesECP.h"
#include "../RootsearchMethod/IRootsearchMethod.h"

#include <algorithm>
#include <cmath>

namespace SHOT
{

TaskSelectHyperplanesESH::TaskSelectHyperplanesESH(EnvironmentPtr envPtr) : TaskBase(envPtr) { }

TaskSelectHyperplanesESH::~TaskSelectHyperplanesESH() = default;

void TaskSelectHyperplanesESH::run() { this->run(env->results->getPreviousIteration()->solutionPoints); }

VectorDouble TaskSelectHyperplanesESH::selectHyperplanePoint(
    const VectorDouble& externalPoint, const VectorDouble& solutionPoint, const NumericConstraintPtr& constraint)
{
    // The linearization of a constraint in a point only cuts off a solution point on the other side of it. The
    // root search can return a point where this is not the case, e.g. when the interior point is not strictly
    // interior, and the hyperplane then makes no progress: the same solution point is returned again, and with it
    // the same hyperplane. Since the linearization in the solution point itself cuts the point off whenever the
    // constraint is violated there, that point is used instead.
    auto nonlinearConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(constraint);

    if(!nonlinearConstraint)
        return (externalPoint);

    // The solution point can be the one the constraint is not finite in, e.g. when the root search could not be
    // performed and the solution point was used as the external point as well. The point is otherwise not moved.
    auto selectSolutionPoint = [&]() -> VectorDouble
    {
        if(auto point = env->dualSolver->getHyperplaneGenerationPoint(solutionPoint, constraint))
            return (*point);

        return (externalPoint);
    };

    auto isFinite = [](const NumericConstraintValue& value, const SparseVariableVector& gradient)
    {
        return (std::isfinite(value.normalizedValue)
            && std::all_of(gradient.begin(), gradient.end(), [](const auto& G) { return (std::isfinite(G.second)); }));
    };

    auto hyperplanePoint = externalPoint;
    auto constraintValue = nonlinearConstraint->calculateNumericValue(hyperplanePoint);
    auto gradient = nonlinearConstraint->calculateGradient(hyperplanePoint, true);

    // A convex constraint is infinite outside its domain, e.g. a perspective whose denominator is zero, and
    // neither its value nor its gradient can be used for a hyperplane there. On the boundary of the domain, only the
    // gradient can be infinite, e.g. of a square root in zero. The point is then moved toward one where the
    // constraint is finite. There is no such point if the hyperplanes in all of them have already been added.
    if(!isFinite(constraintValue, gradient))
    {
        auto point = env->dualSolver->getHyperplaneGenerationPoint(externalPoint, constraint);

        if(!point)
            return (selectSolutionPoint());

        env->output->outputDebug("         The constraint is not finite in the point from the root search, "
                                 "using a point where it is finite instead.");

        hyperplanePoint = *point;
        constraintValue = nonlinearConstraint->calculateNumericValue(hyperplanePoint);
        gradient = nonlinearConstraint->calculateGradient(hyperplanePoint, true);
    }

    // The hyperplane is generated for the side of the constraint that is violated, and it is the negated function
    // that is linearized for the lower bound, the same way as when the hyperplane is created for the dual problem
    double signFactor = (constraintValue.isFulfilledRHS && !constraintValue.isFulfilledLHS) ? -1.0 : 1.0;

    double valueInSolutionPoint
        = (signFactor < 0.0) ? constraintValue.normalizedLHSValue : constraintValue.normalizedRHSValue;

    double largestCoefficient = 1.0;

    for(auto& G : gradient)
    {
        valueInSolutionPoint += signFactor * G.second
            * (solutionPoint.at(G.first->getIndex()) - hyperplanePoint.at(G.first->getIndex()));
        largestCoefficient = std::max(largestCoefficient, std::abs(G.second));
    }

    // The MIP solver allows the hyperplane to be violated by its feasibility tolerance. A hyperplane violated by less,
    // e.g., one that was already active in the solution point and is only violated by a rounding error, makes no
    // progress either.
    double scaledViolation = valueInSolutionPoint / largestCoefficient;

    if(scaledViolation > env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint"))
        return (hyperplanePoint);

    // The hyperplane is still better than the one in the solution point if the latter is violated by even less in
    // relation to its coefficients, or cannot be generated, e.g., since the derivative of a square root is infinite in
    // zero
    if(scaledViolation > 0.0)
    {
        auto solutionPointValue = nonlinearConstraint->calculateNumericValue(solutionPoint);
        double solutionPointViolation
            = (signFactor < 0.0) ? solutionPointValue.normalizedLHSValue : solutionPointValue.normalizedRHSValue;
        double solutionPointLargestCoefficient = 1.0;
        bool isGradientFinite = true;

        for(auto& G : nonlinearConstraint->calculateGradient(solutionPoint, true))
        {
            isGradientFinite = isGradientFinite && std::isfinite(G.second);
            solutionPointLargestCoefficient = std::max(solutionPointLargestCoefficient, std::abs(G.second));
        }

        if(!isGradientFinite || solutionPointViolation / solutionPointLargestCoefficient <= scaledViolation)
            return (hyperplanePoint);
    }

    env->output->outputDebug("         Hyperplane in the point from the root search does not cut off the solution "
                             "point, using the solution point instead.");

    return (selectSolutionPoint());
}

void TaskSelectHyperplanesESH::run(std::vector<SolutionPoint> solPoints)
{
    if(env->reformulatedProblem->properties.numberOfNonlinearConstraints == 0)
        return;

    env->output->outputDebug("        Selecting separating hyperplanes using the ESH method:");

    ScopedTimer rootSearchTimer(env->timing, "DualCutGenerationRootSearch");

    if(env->dualSolver->interiorPts.size() == 0)
    {
        if(!tSelectHPPts)
            tSelectHPPts = std::make_unique<TaskSelectHyperplanesECP>(env);

        env->output->outputDebug("         Adding cutting plane since no interior point is known.");
        tSelectHPPts->run(solPoints);

        return;
    }
    else if(env->solutionStatistics.numberOfIterationsWithDualStagnation > 2
        && env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex)
    {
        if(!tSelectHPPts)
            tSelectHPPts = std::make_unique<TaskSelectHyperplanesECP>(env);

        env->output->outputDebug("         Adding cutting plane since the dual has stagnated.");
        tSelectHPPts->run(solPoints);

        return;
    }

    int addedHyperplanes = 0;
    auto currIter = env->results->getCurrentIteration(); // The unsolved new iteration

    auto constraintSelectionFactor = env->settings->getSetting<double>("Dual.HyperplaneCuts.ConstraintSelectionFactor");
    bool useUniqueConstraints = env->settings->getSetting<bool>("Dual.HyperplaneCuts.UniqueConstraints");

    int rootMaxIter = env->settings->getSetting<int>("Subsolver.Rootsearch.MaxIterations");
    double rootTerminationTolerance = env->settings->getSetting<double>("Subsolver.Rootsearch.TerminationTolerance");
    int maxHyperplanesPerIter = env->settings->getSetting<int>("Dual.HyperplaneCuts.MaxPerIteration");
    double rootsearchConstraintTolerance = env->settings->getSetting<double>("Dual.ESH.Rootsearch.ConstraintTolerance");
    double constraintMaxSelectionFactor = env->settings->getSetting<double>("Dual.HyperplaneCuts.MaxConstraintFactor");

    // Contains boolean array that indicates if a constraint has been added or not
    std::vector<bool> hyperplaneAddedToConstraint(
        env->reformulatedProblem->properties.numberOfNumericConstraints, false);

    std::vector<std::tuple<int, int, NumericConstraintValues>> selectedNumericValues;
    std::vector<std::tuple<int, int, NumericConstraintValues>> nonconvexSelectedNumericValues;

    bool useMaxFunction = env->settings->getSetting<bool>("Dual.ESH.Rootsearch.UseMaxFunction");

    if(useMaxFunction)
        constraintSelectionFactor = 1.0;

    // Used to explain why no cuts were added
    size_t numberOfDeviatingValues = 0;
    size_t numberOfValuesAlreadyCut = 0;

    // First find the interior point - solution point - constraint combination that will be used for root search
    for(size_t i = 0; i < solPoints.size(); i++)
    {
        auto numericConstraintValues = env->reformulatedProblem->getFractionOfDeviatingNonlinearConstraints(
            solPoints.at(i).point, 0.0, constraintSelectionFactor);

        numberOfDeviatingValues += numericConstraintValues.size();

        if(numericConstraintValues.size() == 0)
            continue;

        if(useMaxFunction)
        {
            for(size_t j = 0; j < env->dualSolver->interiorPts.size(); j++)
            {
                auto numericConstraintValuesConvex = NumericConstraintValues();
                auto numericConstraintValuesAll = NumericConstraintValues();

                for(auto& NCV : numericConstraintValues)
                {
                    // Do not add hyperplane if there are numerical errors
                    if(std::isnan(NCV.error) || std::isnan(NCV.normalizedValue))
                    {
                        env->output->outputDebug("        Not generating hyperplane using ESH: Numerical error.");
                        continue;
                    }

                    // Do not add hyperplane if less than this tolerance or negative
                    if(NCV.normalizedValue < rootsearchConstraintTolerance)
                        continue;

                    if(NCV.constraint->properties.convexity == E_Convexity::Convex)
                        numericConstraintValuesConvex.push_back(NCV);
                    else
                        numericConstraintValuesAll.push_back(NCV);
                }

                if(numericConstraintValuesConvex.size() > 0)
                {
                    selectedNumericValues.emplace_back(
                        static_cast<int>(i), static_cast<int>(j), numericConstraintValuesConvex);
                }

                if(numericConstraintValuesAll.size() > 0)
                    nonconvexSelectedNumericValues.emplace_back(
                        static_cast<int>(i), static_cast<int>(j), numericConstraintValuesAll);
            }
        }
        else
        {
            for(size_t j = 0; j < env->dualSolver->interiorPts.size(); j++)
            {
                for(auto& NCV : numericConstraintValues)
                {
                    // Do not add hyperplane if one has been added for this constraint already
                    if(useUniqueConstraints && hyperplaneAddedToConstraint.at(NCV.constraint->getIndex()))
                    {
                        env->output->outputDebug("        Not generating hyperplane using ESH: Hyperplane generated "
                                                 "for constraint already.");
                        continue;
                    }

                    // Do not add hyperplane if there are numerical errors
                    if(std::isnan(NCV.error) || std::isnan(NCV.normalizedValue))
                    {
                        env->output->outputDebug("        Not generating hyperplane using ESH: Numerical error.");
                        continue;
                    }

                    // Do not add hyperplane if less than this tolerance or negative
                    if(NCV.normalizedValue < rootsearchConstraintTolerance)
                    {
                        env->output->outputDebug(
                            "        Not generating hyperplane using ESH: Rootsearch tolerance reached.");
                        continue;
                    }

                    // Do not add hyperplane if constraint value is much less than largest
                    if(NCV.error < constraintMaxSelectionFactor * numericConstraintValues.at(0).error)
                    {
                        env->output->outputDebug(
                            "        Not generating hyperplane using ESH: Constraint value much smaller than largest.");
                        continue;
                    }

                    if(NCV.constraint->properties.convexity != E_Convexity::Convex)
                    {
                        auto nonconvexValues = NumericConstraintValues();
                        nonconvexValues.push_back(NCV);
                        nonconvexSelectedNumericValues.emplace_back(
                            static_cast<int>(i), static_cast<int>(j), nonconvexValues);
                        continue;
                    }

                    auto selectedValues = NumericConstraintValues();
                    selectedValues.push_back(NCV);
                    selectedNumericValues.emplace_back(static_cast<int>(i), static_cast<int>(j), selectedValues);
                }
            }
        }
    }

    // First try to do root search on convex constraints only
    for(auto& values : selectedNumericValues)
    {
        int solutionPtIndex = std::get<0>(values);
        int interiorPtIndex = std::get<1>(values);

        if(addedHyperplanes >= maxHyperplanesPerIter)
            break;

        if(useMaxFunction)
        {
            VectorDouble externalPoint;
            VectorDouble internalPoint;

            std::vector<NumericConstraint*> currentConstraints;
            NumericConstraints convexConstraints;

            for(auto& NCV : std::get<2>(values))
            {
                currentConstraints.push_back(NCV.constraint.get());
                convexConstraints.push_back(NCV.constraint);
            }

            try
            {
                auto xNewc = env->rootsearchMethod->findZero(env->dualSolver->interiorPts.at(interiorPtIndex)->point,
                    solPoints.at(solutionPtIndex).point, rootMaxIter, rootTerminationTolerance, currentConstraints,
                    true);

                internalPoint = xNewc.first;
                externalPoint = xNewc.second;
            }
            catch(std::exception&)
            {
                externalPoint = solPoints.at(solutionPtIndex).point;

                env->output->outputDebug(
                    "         Cannot find solution with rootsearch, using solution point instead.");
            }

            // Only the convex constraints used in the rootsearch are considered, since a nonconvex constraint can have
            // a larger value in the external point, and its linearization is not globally valid
            auto externalConstraintValue
                = env->reformulatedProblem->getMaxNumericConstraintValue(externalPoint, convexConstraints);

            // When the interior point is on the boundary, e.g., a primal solution, the rootsearch can return a point on
            // the boundary where the constraint value is rounded to slightly below zero, and nothing would be added.
            // The solution point, where the constraints are violated, is used instead.
            if(externalConstraintValue.normalizedValue < 0)
            {
                auto solutionConstraintValue = env->reformulatedProblem->getMaxNumericConstraintValue(
                    solPoints.at(solutionPtIndex).point, convexConstraints);

                if(solutionConstraintValue.normalizedValue > 0)
                {
                    externalPoint = solPoints.at(solutionPtIndex).point;
                    externalConstraintValue = solutionConstraintValue;
                }
            }

            if(externalConstraintValue.normalizedValue >= 0)
            {
                auto& solutionPoint = solPoints.at(solutionPtIndex).point;
                auto constraintIndex = externalConstraintValue.constraint->getIndex();

                auto hyperplanePoint
                    = selectHyperplanePoint(externalPoint, solutionPoint, externalConstraintValue.constraint);

                // The rootsearch returns the same point over and over when it cannot make progress, e.g. when the
                // interior point is not strictly interior, and the hyperplane there has then already been added. The
                // solution point is used instead whenever the constraint is violated in it, since the linearization
                // in a point always cuts off that point, and the solution point is a new one as long as the dual
                // problem changes. Without this nothing is added, and the solution stops with the message that no
                // additional dual cuts can be added although the constraint is violated by a large amount.
                if(env->dualSolver->hasHyperplaneBeenAdded(hyperplanePoint, constraintIndex))
                {
                    auto valueInSolutionPoint
                        = externalConstraintValue.constraint->calculateNumericValue(solutionPoint);

                    if(valueInSolutionPoint.normalizedValue <= 0
                        || env->dualSolver->hasHyperplaneBeenAdded(solutionPoint, constraintIndex))
                    {
                        env->output->outputDebug(fmt::format("         Hyperplane already added for constraint {} "
                                                             "in this point.",
                            externalConstraintValue.constraint->name));
                        numberOfValuesAlreadyCut++;
                        continue;
                    }

                    env->output->outputDebug(
                        fmt::format("         Hyperplane already added for constraint {} in the point from the "
                                    "rootsearch, using the solution point, where the deviation is {}, instead.",
                            externalConstraintValue.constraint->name, valueInSolutionPoint.normalizedValue));

                    hyperplanePoint = solutionPoint;
                }

                auto hyperplane = std::make_shared<ConstraintHyperplane>();
                hyperplane->sourceConstraint = externalConstraintValue.constraint;
                hyperplane->generatedPoint = hyperplanePoint;
                hyperplane->isGlobal = true; // Only convex constraints used so far

                if(solPoints.at(solutionPtIndex).isRelaxedPoint)
                {
                    hyperplane->source = E_HyperplaneSource::MIPCallbackRelaxed;
                }
                else if(solutionPtIndex == 0 && currIter->isMIP())
                {
                    hyperplane->source = E_HyperplaneSource::MIPOptimalRootsearch;
                }
                else if(currIter->isMIP())
                {
                    hyperplane->source = E_HyperplaneSource::MIPSolutionPoolRootsearch;
                }
                else
                {
                    hyperplane->source = E_HyperplaneSource::LPRelaxedRootsearch;
                }

                env->dualSolver->addHyperplane(hyperplane);

                hyperplaneAddedToConstraint.at(externalConstraintValue.constraint->getIndex()) = true;

                env->output->outputDebug("         Added hyperplane to waiting list with deviation: "
                    + Utilities::toString(externalConstraintValue.error));

                addedHyperplanes++;
            }
            else
            {
                env->output->outputDebug("         Could not add hyperplane to waiting list since constraint value is "
                    + std::to_string(externalConstraintValue.normalizedValue));
            }
        }
        else
        {
            for(auto& NCV : std::get<2>(values))
            {
                if(NCV.error <= 0.0)
                    continue;

                VectorDouble externalPoint;
                VectorDouble internalPoint;

                std::vector<NumericConstraint*> currentConstraint;
                currentConstraint.push_back(std::dynamic_pointer_cast<NumericConstraint>(NCV.constraint).get());

                try
                {
                    auto xNewc = env->rootsearchMethod->findZero(
                        env->dualSolver->interiorPts.at(interiorPtIndex)->point, solPoints.at(solutionPtIndex).point,
                        rootMaxIter, rootTerminationTolerance, currentConstraint, true);

                    internalPoint = xNewc.first;
                    externalPoint = xNewc.second;
                }
                catch(std::exception&)
                {
                    externalPoint = solPoints.at(solutionPtIndex).point;

                    env->output->outputDebug(
                        "         Cannot find solution with rootsearch, using solution point instead.");
                }

                auto externalConstraintValue = NCV.constraint->calculateNumericValue(externalPoint);

                // When the interior point is on the boundary, e.g., a primal solution, the rootsearch can return a
                // point on the boundary where the constraint value is rounded to slightly below zero, and nothing
                // would be added. The solution point, where the constraint is violated, is used instead.
                if(externalConstraintValue.normalizedValue < 0)
                {
                    externalPoint = solPoints.at(solutionPtIndex).point;
                    externalConstraintValue = NCV.constraint->calculateNumericValue(externalPoint);
                }

                if(externalConstraintValue.normalizedValue >= 0)
                {
                    auto& solutionPoint = solPoints.at(solutionPtIndex).point;
                    auto constraintIndex = externalConstraintValue.constraint->getIndex();

                    auto hyperplanePoint
                        = selectHyperplanePoint(externalPoint, solutionPoint, externalConstraintValue.constraint);

                    // The rootsearch returns the same point over and over when it cannot make progress, e.g. when
                    // the interior point is not strictly interior, and the hyperplane there has then already been
                    // added. The solution point is used instead whenever the constraint is violated in it, since the
                    // linearization in a point always cuts off that point, and the solution point is a new one as
                    // long as the dual problem changes. Without this nothing is added and the solution stops with
                    // the message that no additional dual cuts can be added, although the constraint is violated.
                    if(env->dualSolver->hasHyperplaneBeenAdded(hyperplanePoint, constraintIndex))
                    {
                        auto valueInSolutionPoint
                            = externalConstraintValue.constraint->calculateNumericValue(solutionPoint);

                        if(valueInSolutionPoint.normalizedValue <= 0
                            || env->dualSolver->hasHyperplaneBeenAdded(solutionPoint, constraintIndex))
                        {
                            env->output->outputDebug(fmt::format("         Hyperplane already added for constraint {} "
                                                                 "in this point.",
                                externalConstraintValue.constraint->name));
                            numberOfValuesAlreadyCut++;
                            continue;
                        }

                        env->output->outputDebug(fmt::format(
                            "         Hyperplane already added for constraint {} in the point from the rootsearch, "
                            "using the solution point, where the deviation is {}, instead.",
                            externalConstraintValue.constraint->name, valueInSolutionPoint.normalizedValue));

                        hyperplanePoint = solutionPoint;
                    }

                    auto hyperplane = std::make_shared<ConstraintHyperplane>();
                    hyperplane->sourceConstraint = externalConstraintValue.constraint;
                    hyperplane->generatedPoint = hyperplanePoint;
                    hyperplane->isGlobal
                        = (externalConstraintValue.constraint->properties.convexity <= E_Convexity::Convex);

                    if(solPoints.at(solutionPtIndex).isRelaxedPoint)
                    {
                        hyperplane->source = E_HyperplaneSource::MIPCallbackRelaxed;
                    }
                    else if(solutionPtIndex == 0 && currIter->isMIP())
                    {
                        hyperplane->source = E_HyperplaneSource::MIPOptimalRootsearch;
                    }
                    else if(currIter->isMIP())
                    {
                        hyperplane->source = E_HyperplaneSource::MIPSolutionPoolRootsearch;
                    }
                    else
                    {
                        hyperplane->source = E_HyperplaneSource::LPRelaxedRootsearch;
                    }

                    env->dualSolver->addHyperplane(hyperplane);

                    hyperplaneAddedToConstraint.at(externalConstraintValue.constraint->getIndex()) = true;

                    env->output->outputDebug("         Added hyperplane to waiting list with deviation: "
                        + Utilities::toString(externalConstraintValue.error));

                    addedHyperplanes++;
                }
                else
                {
                    env->output->outputDebug(
                        "         Could not add hyperplane to waiting list since constraint value is "
                        + std::to_string(externalConstraintValue.normalizedValue));
                }
            }
        }
    }

    std::vector<std::pair<ConstraintHyperplanePtr, double>> hyperplanesCuttingAwayPrimals;

    // If no hyperplanes added, do rootsearch also on nonconvex constraints
    if(addedHyperplanes == 0 && nonconvexSelectedNumericValues.size() > 0)
    {
        env->output->outputDebug(
            fmt::format("         No cutting planes added for convex constraints, {} candidates from nonconvex "
                        "constraints.",
                nonconvexSelectedNumericValues.size()));

        // The primal solutions are points of the original problem, while the terms of the hyperplanes use the variable
        // indices of the MIP solver, which also has the auxiliary variables of the reformulated problem
        std::vector<VectorDouble> primalSolutionPoints;

        for(auto& P : env->results->primalSolutions)
            primalSolutionPoints.push_back(env->dualSolver->getAugmentedPrimalSolutionPoint(P));

        for(auto& values : nonconvexSelectedNumericValues)
        {
            int solutionPtIndex = std::get<0>(values);
            int interiorPtIndex = std::get<1>(values);

            if(addedHyperplanes >= maxHyperplanesPerIter)
                break;

            if(useMaxFunction)
            {
                VectorDouble externalPoint;
                VectorDouble internalPoint;

                std::vector<NumericConstraint*> currentConstraints;

                for(auto& NCV : std::get<2>(values))
                    currentConstraints.push_back(NCV.constraint.get());

                try
                {
                    auto xNewc = env->rootsearchMethod->findZero(
                        env->dualSolver->interiorPts.at(interiorPtIndex)->point, solPoints.at(solutionPtIndex).point,
                        rootMaxIter, rootTerminationTolerance, currentConstraints, true);

                    internalPoint = xNewc.first;
                    externalPoint = xNewc.second;
                }
                catch(std::exception&)
                {
                    externalPoint = solPoints.at(solutionPtIndex).point;

                    env->output->outputDebug(
                        "         Cannot find solution with rootsearch, using solution point instead.");
                }

                auto externalConstraintValue = env->reformulatedProblem->getMaxNumericConstraintValue(
                    externalPoint, env->reformulatedProblem->nonlinearConstraints);

                if(externalConstraintValue.normalizedValue >= 0)
                {
                    // The check is made for the point the hyperplane is generated in, which is not always the
                    // point from the root search
                    auto hyperplanePoint = selectHyperplanePoint(
                        externalPoint, solPoints.at(solutionPtIndex).point, externalConstraintValue.constraint);

                    if(env->dualSolver->hasHyperplaneBeenAdded(
                           hyperplanePoint, externalConstraintValue.constraint->getIndex()))
                    {
                        env->output->outputDebug(fmt::format("         Hyperplane already added for constraint {} "
                                                             "in this point.",
                            externalConstraintValue.constraint->name));
                        numberOfValuesAlreadyCut++;
                        continue;
                    }

                    auto hyperplane = std::make_shared<ConstraintHyperplane>();
                    hyperplane->sourceConstraint = externalConstraintValue.constraint;
                    hyperplane->generatedPoint = hyperplanePoint;
                    hyperplane->isGlobal
                        = (externalConstraintValue.constraint->properties.convexity == E_Convexity::Convex);

                    if(solPoints.at(solutionPtIndex).isRelaxedPoint)
                    {
                        hyperplane->source = E_HyperplaneSource::MIPCallbackRelaxed;
                    }
                    else if(solutionPtIndex == 0 && currIter->isMIP())
                    {
                        hyperplane->source = E_HyperplaneSource::MIPOptimalRootsearch;
                    }
                    else if(currIter->isMIP())
                    {
                        hyperplane->source = E_HyperplaneSource::MIPSolutionPoolRootsearch;
                    }
                    else
                    {
                        hyperplane->source = E_HyperplaneSource::LPRelaxedRootsearch;
                    }

                    bool cutsAwayPrimalSolution = false;

                    for(auto& point : primalSolutionPoints)
                    {
                        if(auto terms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane))
                        {
                            double constraintValue = terms->second;

                            for(auto& T : terms->first)
                            {
                                constraintValue += T.second * point.at(T.first);
                            }

                            if(constraintValue > 0)
                            {
                                cutsAwayPrimalSolution = true;
                                hyperplanesCuttingAwayPrimals.emplace_back(hyperplane, constraintValue);
                                break;
                            }
                        }
                    }

                    if(!cutsAwayPrimalSolution)
                    {
                        env->output->outputDebug("         Added hyperplane to waiting list with deviation: "
                            + Utilities::toString(externalConstraintValue.error));

                        env->dualSolver->addHyperplane(hyperplane);
                        hyperplaneAddedToConstraint.at(externalConstraintValue.constraint->getIndex()) = true;
                        addedHyperplanes++;
                    }
                    else
                    {
                        env->output->outputDebug(
                            "         Postponing hyperplane since it cuts away a primal solution.");
                    }
                }
                else
                {
                    env->output->outputDebug(
                        "         Could not add hyperplane to waiting list since constraint value is "
                        + std::to_string(externalConstraintValue.normalizedValue));
                }
            }
            else
            {
                for(auto& NCV : std::get<2>(values))
                {
                    if(NCV.error <= 0.0)
                        continue;

                    VectorDouble externalPoint;
                    VectorDouble internalPoint;

                    std::vector<NumericConstraint*> currentConstraint;
                    currentConstraint.push_back(std::dynamic_pointer_cast<NumericConstraint>(NCV.constraint).get());

                    try
                    {
                        auto xNewc
                            = env->rootsearchMethod->findZero(env->dualSolver->interiorPts.at(interiorPtIndex)->point,
                                solPoints.at(solutionPtIndex).point, rootMaxIter, rootTerminationTolerance,
                                currentConstraint, true);

                        internalPoint = xNewc.first;
                        externalPoint = xNewc.second;
                    }
                    catch(std::exception&)
                    {
                        externalPoint = solPoints.at(solutionPtIndex).point;

                        env->output->outputDebug(
                            "         Cannot find solution with rootsearch, using solution point instead.");
                    }

                    auto externalConstraintValue = NCV.constraint->calculateNumericValue(externalPoint);

                    if(externalConstraintValue.normalizedValue >= 0)
                    {
                        // The check is made for the point the hyperplane is generated in, which is not always the
                        // point from the root search
                        auto hyperplanePoint = selectHyperplanePoint(
                            externalPoint, solPoints.at(solutionPtIndex).point, externalConstraintValue.constraint);

                        if(env->dualSolver->hasHyperplaneBeenAdded(
                               hyperplanePoint, externalConstraintValue.constraint->getIndex()))
                        {
                            env->output->outputTrace(fmt::format("         Hyperplane already added for constraint {} "
                                                                 "in this point.",
                                externalConstraintValue.constraint->name));
                            numberOfValuesAlreadyCut++;
                            continue;
                        }

                        auto hyperplane = std::make_shared<ConstraintHyperplane>();
                        hyperplane->sourceConstraint = externalConstraintValue.constraint;
                        hyperplane->generatedPoint = hyperplanePoint;
                        hyperplane->isGlobal = (NCV.constraint->properties.convexity <= E_Convexity::Convex);

                        if(solPoints.at(solutionPtIndex).isRelaxedPoint)
                        {
                            hyperplane->source = E_HyperplaneSource::MIPCallbackRelaxed;
                        }
                        else if(solutionPtIndex == 0 && currIter->isMIP())
                        {
                            hyperplane->source = E_HyperplaneSource::MIPOptimalRootsearch;
                        }
                        else if(currIter->isMIP())
                        {
                            hyperplane->source = E_HyperplaneSource::MIPSolutionPoolRootsearch;
                        }
                        else
                        {
                            hyperplane->source = E_HyperplaneSource::LPRelaxedRootsearch;
                        }

                        bool cutsAwayPrimalSolution = false;

                        for(auto& point : primalSolutionPoints)
                        {
                            if(auto terms = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane))
                            {
                                double constraintValue = terms->second;

                                for(auto& T : terms->first)
                                {
                                    constraintValue += T.second * point.at(T.first);
                                }

                                if(constraintValue > 0)
                                {
                                    cutsAwayPrimalSolution = true;
                                    hyperplanesCuttingAwayPrimals.emplace_back(hyperplane, constraintValue);
                                    break;
                                }
                            }
                        }

                        if(!cutsAwayPrimalSolution)
                        {
                            env->output->outputDebug("         Added hyperplane to waiting list with deviation: "
                                + Utilities::toString(externalConstraintValue.error));

                            env->dualSolver->addHyperplane(hyperplane);
                            hyperplaneAddedToConstraint.at(NCV.constraint->getIndex()) = true;
                            addedHyperplanes++;
                        }
                        else
                        {
                            env->output->outputDebug(
                                "         Postponing hyperplane since it cuts away a primal solution.");
                        }
                    }
                    else
                    {
                        env->output->outputDebug(
                            "         Could not add hyperplane to waiting list since constraint value is "
                            + std::to_string(externalConstraintValue.normalizedValue));
                    }
                }
            }
        }
    }

    // Finally also add the hyperplanes cutting away primal solutions
    if(addedHyperplanes == 0 && hyperplanesCuttingAwayPrimals.size() > 0)
    {
        env->output->outputDebug("         Adding hyperplanes that cut away primal solutions");

        std::sort(hyperplanesCuttingAwayPrimals.begin(), hyperplanesCuttingAwayPrimals.end(),
            [](const auto& element1, const auto& element2) { return (element1.second < element2.second); });

        for(auto& HP : hyperplanesCuttingAwayPrimals)
        {
            if(env->dualSolver->hasHyperplaneBeenAdded(
                   HP.first->generatedPoint, HP.first->sourceConstraint->getIndex()))
            {
                env->output->outputTrace(fmt::format("         Hyperplane already added for constraint {} "
                                                     "in this point.",
                    HP.first->sourceConstraint->name));
                continue;
            }

            env->dualSolver->addHyperplane(HP.first);
            hyperplaneAddedToConstraint.at(HP.first->sourceConstraint->getIndex()) = true;
            addedHyperplanes++;
            env->output->outputDebug(fmt::format("         Selected hyperplane cut for constraint {} that cuts away "
                                                 "previous primal solution with error {}",
                HP.first->sourceConstraint->getIndex(), HP.second));

            if(addedHyperplanes >= maxHyperplanesPerIter)
                break;
        }
    }

    if(addedHyperplanes == 0 && solPoints.size() == 0)
    {
        env->output->outputDebug("         No solution points to generate constraint cuts in.");
    }
    else if(addedHyperplanes == 0 && numberOfDeviatingValues == 0)
    {
        env->output->outputDebug("         All nonlinear constraints fulfilled, so no constraint cuts added.");
    }
    else if(addedHyperplanes == 0)
    {
        env->output->outputDebug(fmt::format("         No constraint cuts added although {} constraint values "
                                             "deviate in the solution points, {} of them already cut in the same "
                                             "point.",
            numberOfDeviatingValues, numberOfValuesAlreadyCut));
    }
}

std::string TaskSelectHyperplanesESH::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT