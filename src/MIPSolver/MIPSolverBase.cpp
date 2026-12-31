/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverBase.h"
#include "MIPSolutionCheck.h"
#include "../Debug/RunRecord.h"
#include "../Model/Problem.h"
#include "../DualSolver.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Utilities.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace SHOT
{

PairDouble MIPSolverBase::getAuxiliaryVariableBoundsForSolver(double lowerBound, double upperBound, double infinity)
{
    if(lowerBound == upperBound)
        return { lowerBound, upperBound };

    // Even bounds below the solvers' infinity thresholds can destabilize presolve, e.g. a square bounded by 4e18.
    return { lowerBound <= -largeAuxiliaryBound ? -infinity : lowerBound,
        upperBound >= largeAuxiliaryBound ? infinity : upperBound };
}

PairDouble MIPSolverBase::widenNarrowInterval(PairDouble bounds, PairDouble outerBounds)
{
    auto [lowerBound, upperBound] = bounds;

    if(lowerBound >= upperBound || upperBound - lowerBound >= smallestIntervalWidth)
        return (bounds);

    double smallestLowerBound = (lowerBound >= 0.0) ? std::max(outerBounds.first, 0.0) : outerBounds.first;
    double largestUpperBound = (upperBound <= 0.0) ? std::min(outerBounds.second, 0.0) : outerBounds.second;
    double center = lowerBound + 0.5 * (upperBound - lowerBound);

    lowerBound = std::max(
        smallestLowerBound, std::min(center - 0.5 * smallestIntervalWidth, largestUpperBound - smallestIntervalWidth));

    return { lowerBound, std::min(largestUpperBound, lowerBound + smallestIntervalWidth) };
}

bool MIPSolverBase::isVariableUnboundedInSolver(int variableIndex)
{
    auto bounds = getCurrentVariableBounds(variableIndex);
    double infinity = getUnboundedVariableBoundValue();
    return bounds.first <= -infinity || bounds.second >= infinity;
}

bool MIPSolverBase::hasUnboundedObjectiveVariableInSolver()
{
    for(auto& variable : env->reformulatedProblem->allVariables)
    {
        if(variable->properties.inObjectiveFunction && isVariableUnboundedInSolver(variable->getIndex()))
            return true;
    }
    return false;
}

VectorInteger MIPSolverBase::addLinearConstraints(const std::vector<std::map<int, double>>& elements,
    const VectorDouble& constants, const VectorString& names, bool isGreaterThan, bool allowRepair)
{
    VectorInteger constraintIndexes;
    constraintIndexes.reserve(elements.size());

    for(size_t i = 0; i < elements.size(); i++)
        constraintIndexes.push_back(
            addLinearConstraint(elements[i], constants[i], names[i], isGreaterThan, allowRepair));

    return (constraintIndexes);
}

MIPSolverBase::~MIPSolverBase() { lastSolutions.clear(); }

void MIPSolverBase::initializeModelCopy()
{
    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        modelCopy = std::make_shared<MIPSolutionCheck>();
    else
        modelCopy.reset();
}

void MIPSolverBase::checkSolutionsAgainstModelCopy(int iteration)
{
    if(!modelCopy)
        return;

    int numberOfSolutions = getNumberOfSolutions();

    if(numberOfSolutions <= 0)
        return;

    double feasibilityTolerance = env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint");
    double integerTolerance = env->settings->getSetting<double>("Primal.Tolerance.Integer");
    double objectiveTolerance = env->settings->getSetting<double>("Dual.MIP.OptimalityTolerance");
    bool checkIntegrality = getDiscreteVariableStatus();

    MIPSolutionViolations largest;
    int numberOfSolutionsWithViolations = 0;
    int numberOfObjectivesNotChecked = 0;

    for(int i = 0; i < numberOfSolutions; i++)
    {
        auto violations = modelCopy->check(
            getVariableSolution(i), getObjectiveValue(i), checkIntegrality, feasibilityTolerance, integerTolerance);

        VectorString parts;

        if(violations.numberOfViolatedRows > 0)
        {
            parts.push_back(fmt::format("{} rows, most {} by {:.2e}", violations.numberOfViolatedRows, violations.row,
                violations.rowViolation));
        }

        if(violations.numberOfViolatedBounds > 0)
        {
            parts.push_back(fmt::format("{} bounds, most of {} by {:.2e}", violations.numberOfViolatedBounds,
                violations.boundVariable, violations.boundViolation));
        }

        if(violations.numberOfFractionalVariables > 0)
        {
            parts.push_back(fmt::format("{} integer variables, most {} by {:.2e}",
                violations.numberOfFractionalVariables, violations.integerVariable, violations.integralityViolation));
        }

        if(violations.numberOfViolatedSOS > 0)
            parts.push_back(fmt::format("{} SOS constraints", violations.numberOfViolatedSOS));

        if(violations.numberOfViolatedIntegerCuts > 0)
            parts.push_back(fmt::format("{} integer cuts", violations.numberOfViolatedIntegerCuts));

        if(violations.objectiveDifference > objectiveTolerance)
        {
            parts.push_back(fmt::format("objective {} instead of {} (relative difference {:.2e})",
                Utilities::toString(getObjectiveValue(i)), Utilities::toString(violations.objectiveAtPoint),
                violations.objectiveDifference));
        }

        std::string description;

        if(!parts.empty())
        {
            numberOfSolutionsWithViolations++;
            description = fmt::format("MIP solution {} of iteration {} violates ", i, iteration);

            for(size_t j = 0; j < parts.size(); j++)
                description += (j > 0 ? "; " : "") + parts[j];

            // The warnings are limited, since a wrong solution may be returned in every iteration
            if(numberOfModelCopyWarnings < 10)
                env->output->outputWarning(" " + description);
            else if(numberOfModelCopyWarnings == 10)
                env->output->outputWarning(" Further violations of the MIP solutions are only shown at Debug level.");
            else
                env->output->outputDebug("        " + description);

            numberOfModelCopyWarnings++;
        }

        if(env->runRecord)
            env->runRecord->addMIPSolutionCheck(violations, !parts.empty(), description);

        largest.rowViolation = std::max(largest.rowViolation, violations.rowViolation);
        largest.boundViolation = std::max(largest.boundViolation, violations.boundViolation);
        largest.integralityViolation = std::max(largest.integralityViolation, violations.integralityViolation);
        largest.objectiveDifference = std::max(largest.objectiveDifference, violations.objectiveDifference);
        largest.numberOfUncheckedRows = std::max(largest.numberOfUncheckedRows, violations.numberOfUncheckedRows);

        if(!violations.isObjectiveChecked)
            numberOfObjectivesNotChecked++;
    }

    std::string notChecked;

    // E.g., when the MIP solver returns only the values of the problem's variables
    if(largest.numberOfUncheckedRows > 0 || numberOfObjectivesNotChecked > 0)
    {
        notChecked = fmt::format("; not checked, since the solutions lack their variables: up to {} rows, the "
                                 "objective of {} solutions",
            largest.numberOfUncheckedRows, numberOfObjectivesNotChecked);
    }

    env->output->outputDebug(fmt::format("        MIP solution check of iteration {} against {} variables and {} "
                                         "rows: {} solutions, {} with violations; largest violation of a row {:.2e}, "
                                         "of a bound {:.2e}, of integrality {:.2e}, objective difference {:.2e}{}",
        iteration, modelCopy->getNumberOfVariables(), modelCopy->getNumberOfRows(), numberOfSolutions,
        numberOfSolutionsWithViolations, largest.rowViolation, largest.boundViolation, largest.integralityViolation,
        largest.objectiveDifference, notChecked));
}

double MIPSolverBase::getObjectiveValue()
{
    double objval = getObjectiveValue(0);
    return (objval);
}

E_DualProblemClass MIPSolverBase::getProblemClass()
{
    bool isMIP = getDiscreteVariableStatus();

    if(hasQuadraticObjective && hasQuadraticConstraint)
        return (isMIP ? E_DualProblemClass::MIQCQP : E_DualProblemClass::QCQP);
    else if(hasQuadraticObjective)
        return (isMIP ? E_DualProblemClass::MIQP : E_DualProblemClass::QP);
    else if(hasQuadraticConstraint)
        return (isMIP ? E_DualProblemClass::MIQCQP : E_DualProblemClass::QCQP);
    else
        return (isMIP ? E_DualProblemClass::MIP : E_DualProblemClass::LP);
}

bool MIPSolverBase::getDiscreteVariableStatus()
{
    // The discrete variables and special ordered sets of this instance, which for the main dual MIP solver are those of
    // the reformulated problem
    if(!isProblemDiscrete)
        return (false);

    return (discreteVariablesActivated);
}

PairDouble MIPSolverBase::getTemporaryBoundsForUnboundedVariable(
    double lowerBound, double upperBound, double center, double maxBound)
{
    const double initialDistance = 1e4;
    const double growthFactor = 100.0;

    // All variables bounded in the same iteration get the same distance
    int iteration = (env->results->iterations.size() > 0) ? env->results->getCurrentIteration()->iterationNumber : -1;

    if(iteration != temporaryBoundsIteration)
    {
        if(iteration >= 0 && iteration == temporaryBoundsIteration + 1)
            temporaryBoundsConsecutiveIterations++;
        else
            temporaryBoundsConsecutiveIterations = 0;

        temporaryBoundsIteration = iteration;
    }

    double distance = initialDistance * std::pow(growthFactor, std::min(temporaryBoundsConsecutiveIterations, 10));

    center = std::min(std::max(center, lowerBound), upperBound);

    double lower = std::max(std::min(center, 0.0) - distance, std::min(center, -maxBound));
    double upper = std::min(std::max(center, 0.0) + distance, std::max(center, maxBound));

    return (PairDouble(std::max(lowerBound, lower), std::min(upperBound, upper)));
}

PairDouble MIPSolverBase::getTemporaryBoundsForAuxiliaryObjectiveVariable(double maxBound)
{
    double center = 0.0;

    // The primal bound is in the sense of the original problem, and the variable in that of the reformulated problem
    if(env->results->hasPrimalSolution())
    {
        bool hasSameDirection
            = env->reformulatedProblem->objectiveFunction->direction == env->problem->objectiveFunction->direction;
        center = (hasSameDirection ? 1.0 : -1.0) * env->results->getPrimalBound();
    }

    auto originalBounds = getCurrentVariableBounds(getDualAuxiliaryObjectiveVariableIndex());
    auto bounds = getTemporaryBoundsForUnboundedVariable(originalBounds.first, originalBounds.second, center, maxBound);

    if(isMinimizationProblem)
        return (PairDouble(bounds.first, originalBounds.second));

    return (PairDouble(originalBounds.first, bounds.second));
}

bool MIPSolverBase::hasSemiVariables() const
{
    return (std::any_of(variableTypes.begin(), variableTypes.end(), [](E_VariableType type)
        { return (type == E_VariableType::Semicontinuous || type == E_VariableType::Semiinteger); }));
}

void MIPSolverBase::executeRelaxationStrategy()
{
    if(this->relaxationStrategy == nullptr || this->relaxationStrategy.get() == nullptr)
    {
        relaxationStrategy = std::make_unique<RelaxationStrategyStandard>(env);
    }

    MIPSolverBase::relaxationStrategy->executeStrategy();
}

std::vector<SolutionPoint> MIPSolverBase::getAllVariableSolutions()
{
    if(cachedSolutionHasChanged == false)
        return (lastSolutions);

    int numSol = getNumberOfSolutions();

    lastSolutions.assign(numSol, SolutionPoint());

    for(int i = 0; i < numSol; i++)
    {
        SolutionPoint tmpSolPt;

        auto tmpPt = getVariableSolution(i);

        while((int)tmpPt.size() > env->reformulatedProblem->properties.numberOfVariables)
        {
            tmpPt.pop_back();
        }

        env->reformulatedProblem->projectOntoVariableBounds(tmpPt);

        tmpSolPt.point = tmpPt;
        tmpSolPt.hashValue = Utilities::calculateHash(tmpPt);

        tmpSolPt.objectiveValue = getObjectiveValue(i);
        tmpSolPt.iterFound = env->results->getCurrentIteration()->iterationNumber;

        if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
        {
            auto maxDev = env->reformulatedProblem->getMaxNumericConstraintValue(
                tmpPt, env->reformulatedProblem->nonlinearConstraints);
            tmpSolPt.maxDeviation = PairIndexValue(maxDev.constraint->getIndex(), maxDev.normalizedValue);
        }
        else
        {
            tmpSolPt.maxDeviation = PairIndexValue(-1, 0.0);
        }

        lastSolutions.at(i) = tmpSolPt;
    }

    cachedSolutionHasChanged = false;

    return (lastSolutions);
}

bool MIPSolverBase::createHyperplane(HyperplanePtr hyperplane)
{
    auto currIter = env->results->getCurrentIteration(); // The unsolved new iteration
    auto optionalHyperplanes = createHyperplaneTerms(hyperplane);

    if(!optionalHyperplanes)
    {
        recordCut(hyperplane, std::nullopt, "", false, "no terms");
        return (false);
    }

    std::string identifier = getConstraintIdentifier(hyperplane->source);

    if(auto constraintHyperplane = std::dynamic_pointer_cast<ConstraintHyperplane>(hyperplane))
    {
        identifier += "_" + constraintHyperplane->sourceConstraint->name;
    }
    else if(auto externalHyperplane = std::dynamic_pointer_cast<ExternalHyperplane>(hyperplane))
    {
        identifier += "_" + externalHyperplane->description;
    }

    identifier += "_" + std::to_string(constraintCounter);
    constraintCounter++;

    auto tmpPair = optionalHyperplanes.value();

    if(auto numericHyperplane = std::dynamic_pointer_cast<NumericHyperplane>(hyperplane))
    {
        for(auto& E : tmpPair.first)
        {
            if(E.second != E.second || std::isinf(E.second)) // Check for NaN or inf
            {
                env->output->outputError("        Warning: hyperplane not generated, NaN or inf "
                                         "found in linear terms for "
                    + env->reformulatedProblem->getVariable(E.first)->name + " = "
                    + std::to_string(numericHyperplane->generatedPoint.at(E.first)));

                recordCut(hyperplane, tmpPair, identifier, false, "not finite");
                return (false);
            }
        }
    }
    else if(auto externalHyperplane = std::dynamic_pointer_cast<ExternalHyperplane>(hyperplane))
    {
        for(auto& E : tmpPair.first)
        {
            if(E.second != E.second || std::isinf(E.second)) // Check for NaN or inf
            {
                env->output->outputError("        Warning: external hyperplane not generated, NaN or inf "
                                         "found in linear terms for "
                    + env->reformulatedProblem->getVariable(E.first)->name);

                recordCut(hyperplane, tmpPair, identifier, false, "not finite");
                return (false);
            }
        }
    }

    if(tmpPair.second != tmpPair.second || std::isinf(tmpPair.second)) // Check for NaN or inf
    {
        env->output->outputError("        Warning: hyperplane not generated, NaN or inf found in RHS.");
        recordCut(hyperplane, tmpPair, identifier, false, "not finite");
        return (false);
    }

    if(scaleHyperplaneTerms(tmpPair) && !warningMessageShownLargeRHS)
    {
        env->output->outputWarning(
            "        Large values found in RHS or coefficients of cut, you might want to consider reducing the "
            "bounds of the nonlinear variables.");
        env->output->addReportedWarning(E_WarningType::LargeCutCoefficients);
        warningMessageShownLargeRHS = true;
    }

    int constraintIndex = addLinearConstraint(tmpPair.first, tmpPair.second, identifier, false, !hyperplane->isGlobal);
    recordCut(hyperplane, tmpPair, identifier, false, constraintIndex < 0 ? "rejected by the solver" : "added");

    if(constraintIndex < 0)
        return (false);

    // A cut that is not global, i.e. of a nonconvex constraint, is recorded so that it can be relaxed or removed later
    if(!hyperplane->isGlobal)
    {
        int sourceConstraintIndex = -1;

        if(auto constraintHyperplane = std::dynamic_pointer_cast<ConstraintHyperplane>(hyperplane))
            sourceConstraintIndex = constraintHyperplane->sourceConstraint->getIndex();

        repairableCuts.push_back({ constraintIndex, tmpPair.first, sourceConstraintIndex });
    }

    return (true);
}

void MIPSolverBase::recordCut(const HyperplanePtr& hyperplane,
    const std::optional<std::pair<std::map<int, double>, double>>& terms, const std::string& name, bool isLazy,
    const std::string& status)
{
    if(!env->runRecord)
        return;

    auto& cutLog = env->runRecord->getCutLog();
    auto reference = env->runRecord->getReferenceSolution();
    bool isReferenceChecked = reference->isLifted() && terms && status == "added";

    // The cuts of auxiliary MIP solvers, e.g., of convex bounding, are copies of those of the main one
    if((!cutLog.isActive() && !isReferenceChecked) || !isMainDualMIPSolver())
        return;

    Cut cut;
    cut.iteration
        = env->results->getNumberOfIterations() > 0 ? env->results->getCurrentIteration()->iterationNumber : 0;
    cut.name = name;
    cut.source = CutLog::getSourceName(hyperplane->source);
    cut.isLazy = isLazy;
    cut.isGlobal = hyperplane->isGlobal;
    cut.status = status;

    if(auto boundChangeLog = getBoundChangeLog(env))
        cut.task = boundChangeLog->getTechnique();

    // The perspective flag only describes terms that were created
    bool isPerspective = terms && isLastHyperplanePerspective;

    if(std::dynamic_pointer_cast<ObjectiveHyperplane>(hyperplane))
    {
        cut.kind = isPerspective ? "objective perspective cut" : "objective hyperplane";
    }
    else if(auto constraintHyperplane = std::dynamic_pointer_cast<ConstraintHyperplane>(hyperplane))
    {
        cut.kind = isPerspective ? "perspective cut" : "hyperplane";
        cut.constraint = constraintHyperplane->sourceConstraint->name;
        cut.constraintValue
            = constraintHyperplane->sourceConstraint->calculateNumericValue(constraintHyperplane->generatedPoint)
                  .normalizedValue;
    }
    else if(std::dynamic_pointer_cast<ExternalHyperplane>(hyperplane))
    {
        cut.kind = "external";
    }
    else
    {
        cut.kind = "unknown";
    }

    if(auto numericHyperplane = std::dynamic_pointer_cast<NumericHyperplane>(hyperplane);
        numericHyperplane && cutLog.isActive())
    {
        auto& variables = env->reformulatedProblem->allVariables;

        cut.point = cutLog.addPoint(numericHyperplane->generatedPoint, [&variables](size_t index)
            { return (index < variables.size() ? variables[index]->name : fmt::format("x{}", index)); });
    }

    if(terms)
        CutLog::setTerms(cut, terms->first, terms->second);

    int cutNumber = cutLog.add(cut);

    if(!isReferenceChecked)
        return;

    bool isExternal = std::dynamic_pointer_cast<ExternalHyperplane>(hyperplane) != nullptr;
    std::string description = (cut.isLazy ? "lazy " : "") + (isExternal ? std::string("external cut") : cut.kind);

    if(!cut.name.empty())
        description += " " + cut.name;

    // The cuts of an iteration are added before its MIP problem is solved, which is written to the debug directory as
    // dualiter{N}_problem.lp with N one less than the iteration
    if(cutNumber > 0 && !cut.isLazy && !cut.name.empty() && cut.iteration > 0)
        description
            += fmt::format(" (cut {} in cuts.csv, first in dualiter{}_problem.lp)", cutNumber, cut.iteration - 1);
    else if(cutNumber > 0)
        description += fmt::format(" (cut {} in cuts.csv)", cutNumber);

    if(!cut.constraint.empty())
        description += " of " + cut.constraint;

    if(!isExternal)
        description += " from the " + cut.source;

    reference->checkCut(env, description, terms->first, terms->second, cut.isGlobal);
}

int MIPSolverBase::relaxRepairableCutsViolatedByPoint(const VectorDouble& point, size_t firstCut)
{
    int numberOfRelaxedCuts = 0;

    for(size_t i = firstCut; i < repairableCuts.size(); i++)
    {
        auto& cut = repairableCuts[i];

        if(cut.isRemoved)
            continue;

        double value = 0.0;
        bool isPointComplete = true;

        for(auto& [variableIndex, coefficient] : cut.elements)
        {
            if(variableIndex < 0 || variableIndex >= (int)point.size())
            {
                isPointComplete = false;
                break;
            }

            value += coefficient * point[variableIndex];
        }

        if(!isPointComplete)
            continue;

        double upperBound = getConstraintUpperBound(cut.constraintIndex);
        double tolerance = 1e-6 * std::max(1.0, std::abs(upperBound));

        if(value <= upperBound + tolerance)
            continue;

        // The cut is moved so that the point fulfills it, which keeps it as a cut of the other points
        if(setConstraintUpperBound(cut.constraintIndex, value + tolerance))
        {
            numberOfRelaxedCuts++;

            env->output->outputDebug(
                fmt::format("        Cut {} relaxed from {} to {}, since a primal solution violates it.",
                    cut.constraintIndex, upperBound, value + tolerance));
        }
    }

    return (numberOfRelaxedCuts);
}

VectorInteger MIPSolverBase::removeRepairableCuts()
{
    std::set<int> sourceConstraintIndexes;

    for(auto& cut : repairableCuts)
    {
        if(cut.isRemoved)
            continue;

        if(setConstraintUpperBound(cut.constraintIndex, SHOT_DBL_MAX))
        {
            cut.isRemoved = true;
            sourceConstraintIndexes.insert(cut.sourceConstraintIndex);
        }
    }

    return (VectorInteger(sourceConstraintIndexes.begin(), sourceConstraintIndexes.end()));
}

size_t MIPSolverBase::getNumberOfActiveRepairableCuts()
{
    return (static_cast<size_t>(std::count_if(
        repairableCuts.begin(), repairableCuts.end(), [](const RepairableCut& cut) { return (!cut.isRemoved); })));
}

bool MIPSolverBase::scaleHyperplaneTerms(std::pair<std::map<int, double>, double>& terms)
{
    // Considers both the RHS and the linear term coefficients, since a cut gradient evaluated far out on a loosely
    // bounded nonlinear term (e.g. exp() of a large argument) can have large coefficients even when the RHS itself is
    // modest, and handing such a cut to the MIP solver as-is can crash or numerically break it.
    double maxAbsCutValue = std::abs(terms.second);

    for(auto& E : terms.first)
        maxAbsCutValue = std::max(maxAbsCutValue, std::abs(E.second));

    if(maxAbsCutValue <= 1e9)
        return (false);

    double scalingFactor = maxAbsCutValue / 1e9;

    for(auto& E : terms.first)
        E.second /= scalingFactor;

    terms.second /= scalingFactor;

    return (true);
}

// An estimate of the rounding error in the constant of the cut elements * x + constant <= 0 generated in the point, or
// zero if it is too small to matter. A derivative that is almost zero, but calculated as a difference of larger values,
// has an error proportional to these. In a point where the variable has a large value, the constant then has an error
// that can make the cut invalid, e.g., 0 <= -1e-8 when the other variables are zero.
static double getCutRoundingError(const std::map<int, double>& elements, const VectorDouble& point)
{
    // Relative to the largest coefficient. MIP solvers use such tolerances when they fix variables in presolve.
    constexpr double smallestRelativeError = 1e-9;

    double largestCoefficient = 0.0;
    double sumOfValues = 0.0;

    for(const auto& [variableIndex, coefficient] : elements)
    {
        // The objective variable of the dual problem is not in the point
        if(variableIndex >= static_cast<int>(point.size()))
            continue;

        largestCoefficient = std::max(largestCoefficient, std::abs(coefficient));
        sumOfValues += std::abs(point[variableIndex]);
    }

    double relativeError = std::numeric_limits<double>::epsilon() * sumOfValues;

    return (relativeError > smallestRelativeError ? relativeError * largestCoefficient : 0.0);
}

std::optional<std::pair<std::map<int, double>, double>> MIPSolverBase::createHyperplaneTerms(HyperplanePtr hyperplane)
{
    std::map<int, double> elements;
    double constant = 0.0;
    bool isConstantZero = false; // If so, the calculated constant is only a rounding error
    SparseVariableVector gradient;
    double signFactor = 1.0; // Will be -1.0 for greater than constraints
    isLastHyperplanePerspective = false;

    if(auto objectiveHP = std::dynamic_pointer_cast<ObjectiveHyperplane>(hyperplane))
    {
        if(auto perspectiveSwitch = env->dualSolver->perspectiveSwitches.find(-1);
            perspectiveSwitch != env->dualSolver->perspectiveSwitches.end())
        {
            if(auto terms = createPerspectiveHyperplaneTerms(objectiveHP, perspectiveSwitch->second))
            {
                isLastHyperplanePerspective = true;
                return (terms);
            }
        }

        constant = objectiveHP->objectiveFunctionValue;

        if(env->reformulatedProblem->objectiveFunction->properties.hasNonlinearExpression)
        {
            gradient
                = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction)
                      ->calculateGradient(objectiveHP->generatedPoint, true);
        }
        else
        {
            gradient
                = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(env->reformulatedProblem->objectiveFunction)
                      ->calculateGradient(objectiveHP->generatedPoint, true);
        }

        elements.emplace(dualAuxiliaryObjectiveVariableIndex, -1.0);

        env->output->outputTrace("        HP point generated for objective function with "
            + std::to_string(gradient.size()) + " elements and constant " + std::to_string(constant));
    }
    else if(auto constraintHyperplane = std::dynamic_pointer_cast<ConstraintHyperplane>(hyperplane))
    {
        assert(constraintHyperplane->sourceConstraint != nullptr);

        if(auto perspectiveSwitch
            = env->dualSolver->perspectiveSwitches.find(constraintHyperplane->sourceConstraint->getIndex());
            perspectiveSwitch != env->dualSolver->perspectiveSwitches.end())
        {
            if(auto terms = createPerspectiveHyperplaneTerms(constraintHyperplane, perspectiveSwitch->second))
            {
                isLastHyperplanePerspective = true;
                return (terms);
            }
        }

        auto maxDev
            = constraintHyperplane->sourceConstraint->calculateNumericValue(constraintHyperplane->generatedPoint);

        if(maxDev.isFulfilledRHS && !maxDev.isFulfilledLHS)
        {
            signFactor = -1.0;
            constant = maxDev.normalizedLHSValue;
        }
        else
        {
            constant = maxDev.normalizedRHSValue;
        }

        auto nonlinearConstraint
            = std::dynamic_pointer_cast<NonlinearConstraint>(constraintHyperplane->sourceConstraint);
        gradient = nonlinearConstraint->calculateGradient(constraintHyperplane->generatedPoint, true);

        auto nonzeroes
            = std::count_if(gradient.begin(), gradient.end(), [](auto element) { return (element.second != 0.0); });

        if(nonzeroes == 0)
        {
            gradient = nonlinearConstraint->calculateGradient(constraintHyperplane->generatedPoint, false);

            double eps = 0.000001;

            for(auto& G : gradient)
            {
                if(G.second == 0.0)
                    G.second = eps;
            }

            env->output->outputDebug("        All gradients nonzero, adding tolerance.");
        }
        else
        {
            double side = signFactor > 0.0 ? nonlinearConstraint->valueRHS : nonlinearConstraint->valueLHS;
            isConstantZero = side == 0.0 && nonlinearConstraint->isPositivelyHomogeneous();
        }

        env->output->outputTrace("        HP point generated for constraint index "
            + std::to_string(constraintHyperplane->sourceConstraint->getIndex()) + " with "
            + std::to_string(gradient.size()) + " elements.");
    }
    else if(auto externalHyperplane = std::dynamic_pointer_cast<ExternalHyperplane>(hyperplane))
    {
        int addedElements = 0;

        for(size_t i = 0; i < externalHyperplane->variableIndexes.size(); i++)
        {
            auto variableIndex = externalHyperplane->variableIndexes.at(i);
            auto coefficient = externalHyperplane->variableCoefficients.at(i);

            if(coefficient != 0.0)
            {
                auto element = elements.emplace(variableIndex, coefficient);

                if(!element.second)
                {
                    // Element already exists for the variable
                    element.first->second += coefficient;
                }
                else
                {
                    addedElements++;
                }
            }
        }

        constant = -externalHyperplane->rhsValue;

        env->output->outputInfo("        HP generated for external hyperplane " + externalHyperplane->description
            + " with " + std::to_string(addedElements) + " terms.");
    }
    else
    {
        env->output->outputError("        Hyperplane type not supported!");
        return (std::nullopt);
    }

    if(auto numericHyperplane = std::dynamic_pointer_cast<NumericHyperplane>(hyperplane))
    {
        for(auto const& G : gradient)
        {
            double coefficient = signFactor * G.second;
            int variableIndex = G.first->getIndex();

            auto element = elements.emplace(variableIndex, coefficient);

            if(!element.second)
            {
                // Element already exists for the variable
                element.first->second += coefficient;
            }

            constant += signFactor * (-G.second) * numericHyperplane->generatedPoint.at(variableIndex);

            env->output->outputTrace("         Gradient for variable " + G.first->name + " in point "
                + std::to_string(numericHyperplane->generatedPoint.at(variableIndex)) + ": "
                + std::to_string(coefficient));
        }

        // The constant is kept if it is not finite, so that the cut is not used
        if(isConstantZero && std::isfinite(constant))
            constant = 0.0;
        else
            constant -= getCutRoundingError(elements, numericHyperplane->generatedPoint);
    }

    std::optional<std::pair<std::map<int, double>, double>> optional;

    if(elements.size() > 0)
        optional = std::make_pair(elements, constant);

    elements.clear();

    return (optional);
}

std::optional<std::pair<std::map<int, double>, double>> MIPSolverBase::createPerspectiveHyperplaneTerms(
    const NumericHyperplanePtr& hyperplane, const PerspectiveSwitch& perspectiveSwitch)
{
    const auto& point = hyperplane->generatedPoint;

    // The cut is g(x) <= 0 for a constraint g(x) <= rhs with g(x) = its function - rhs, and g(x) - mu <= 0 for the
    // objective function g(x), where mu is the objective variable of the MIP solver
    NumericConstraintPtr constraint;

    if(auto constraintHyperplane = std::dynamic_pointer_cast<ConstraintHyperplane>(hyperplane))
        constraint = constraintHyperplane->sourceConstraint;
    else if(!std::dynamic_pointer_cast<ObjectiveHyperplane>(hyperplane))
        return (std::nullopt);

    auto objective = env->reformulatedProblem->objectiveFunction;

    auto calculateValue = [&](const VectorDouble& x)
    {
        return (
            constraint ? constraint->calculateFunctionValue(x) - constraint->valueRHS : objective->calculateValue(x));
    };

    int binaryIndex = perspectiveSwitch.binary->getIndex();

    // The cut is the tangent in the point itself, lifted by the binary, which is at least as strong as the usual cut
    // wherever the binary is in [0, 1]. The tangent of the perspective in a fractional point, i.e., in x0 + (x - x0) /
    // b, where x0 are the off values and b the value of the binary when on, is not used: in a point found by a root
    // search towards an interior point, that ratio is mostly that of the interior point, and the cut is then weak in
    // integer points.
    VectorDouble onPoint = point;
    VectorDouble offPoint = point;

    for(size_t i = 0; i < perspectiveSwitch.variables.size(); i++)
    {
        int variableIndex = perspectiveSwitch.variables[i]->getIndex();

        onPoint[variableIndex] = std::clamp(point.at(variableIndex), perspectiveSwitch.variables[i]->lowerBound,
            perspectiveSwitch.variables[i]->upperBound);
        offPoint[variableIndex] = perspectiveSwitch.offValues[i];
    }

    double onFunctionValue = calculateValue(onPoint);
    double offFunctionValue = calculateValue(offPoint);

    if(!std::isfinite(onFunctionValue) || !std::isfinite(offFunctionValue))
        return (std::nullopt);

    auto gradient
        = constraint ? constraint->calculateGradient(onPoint, true) : objective->calculateGradient(onPoint, true);

    std::map<int, double> elements;
    double constant = onFunctionValue;

    if(!constraint)
        elements.emplace(dualAuxiliaryObjectiveVariableIndex, -1.0);

    // The difference between the tangent and the function in the off point, which is at most zero for a convex
    // function, is the coefficient of the binary: the cut is g(x^) + grad g(x^) (x - x^) + difference * (on - 1) <= 0
    // with the difference g(x^) - grad g(x^) (x^ - x0) - g(x0) in the variables of the nonlinear part
    double difference = onFunctionValue - offFunctionValue;

    for(auto const& G : gradient)
    {
        if(!std::isfinite(G.second))
            return (std::nullopt);

        int variableIndex = G.first->getIndex();

        elements[variableIndex] += G.second;
        constant -= G.second * onPoint.at(variableIndex);
    }

    for(size_t i = 0; i < perspectiveSwitch.variables.size(); i++)
    {
        int variableIndex = perspectiveSwitch.variables[i]->getIndex();

        if(auto element = elements.find(variableIndex); element != elements.end())
            difference -= element->second * (onPoint.at(variableIndex) - perspectiveSwitch.offValues[i]);
    }

    // A positive difference, which only rounding can give, would weaken the cut
    difference = std::min(difference, 0.0);

    // When all the variables of the constraint are switched off, the constraint is a constant in the off point. If it
    // is negative there, the cut uses zero instead, which is still fulfilled in the off point.
    if(constraint && perspectiveSwitch.areAllVariablesSwitched)
    {
        for(size_t i = 0; i < perspectiveSwitch.linearVariables.size(); i++)
            offPoint[perspectiveSwitch.linearVariables[i]->getIndex()] = perspectiveSwitch.linearOffValues[i];

        offPoint[binaryIndex] = perspectiveSwitch.isOffWhenOne ? 1.0 : 0.0;

        double offConstraintValue = calculateValue(offPoint);

        if(std::isfinite(offConstraintValue) && offConstraintValue < 0)
            difference += offConstraintValue;
    }

    if(difference < 0)
    {
        if(perspectiveSwitch.isOffWhenOne)
        {
            elements[binaryIndex] -= difference;
        }
        else
        {
            elements[binaryIndex] += difference;
            constant -= difference;
        }
    }

    if(elements.empty())
        return (std::nullopt);

    constant -= getCutRoundingError(elements, onPoint);

    env->output->outputTrace("        Perspective cut generated for "
        + (constraint ? "constraint " + constraint->name : std::string("the objective function"))
        + " with binary coefficient " + std::to_string(difference));

    return (std::make_pair(elements, constant));
}

void MIPSolverBase::fixVariables(VectorInteger variableIndexes, VectorDouble variableValues)
{
    if(isVariablesFixed)
    {
        unfixVariables();
    }

    auto size = variableIndexes.size();

    if(size == 0)
        return;

    std::vector<PairDouble> originalBounds(size);

    activateDiscreteVariables(false);

    for(size_t i = 0; i < size; i++)
    {
        originalBounds.at(i) = this->getCurrentVariableBounds(variableIndexes.at(i));
        this->fixVariable(variableIndexes.at(i), variableValues.at(i));
    }

    fixedVariableIndexes = variableIndexes;
    fixedVariableOriginalBounds = originalBounds;

    isVariablesFixed = true;
}

void MIPSolverBase::unfixVariables()
{
    for(size_t i = 0; i < fixedVariableIndexes.size(); i++)
    {
        updateVariableBound(fixedVariableIndexes.at(i), fixedVariableOriginalBounds.at(i).first,
            fixedVariableOriginalBounds.at(i).second);
    }

    isVariablesFixed = false;
}

int MIPSolverBase::getNumberOfOpenNodes() { return (env->solutionStatistics.numberOfOpenNodes); }

void MIPSolverBase::mergeConstraintTerms()
{
    size_t numberOfMergedTerms = 0;

    for(size_t i = 0; i < constraintTermIndexes.size(); i++)
    {
        int variableIndex = constraintTermIndexes[i];

        if(variableIndex >= static_cast<int>(constraintTermPositions.size()))
            constraintTermPositions.resize(std::max(variableIndex + 1, numberOfVariables), -1);

        int& position = constraintTermPositions[variableIndex];

        if(position >= 0)
        {
            constraintTermCoefficients[position] += constraintTermCoefficients[i];
        }
        else
        {
            position = static_cast<int>(numberOfMergedTerms);
            constraintTermIndexes[numberOfMergedTerms] = variableIndex;
            constraintTermCoefficients[numberOfMergedTerms] = constraintTermCoefficients[i];
            numberOfMergedTerms++;
        }
    }

    constraintTermIndexes.resize(numberOfMergedTerms);
    constraintTermCoefficients.resize(numberOfMergedTerms);

    for(int variableIndex : constraintTermIndexes)
        constraintTermPositions[variableIndex] = -1;
}

int MIPSolverBase::getNumberOfThreadsSetting()
{
    return (numberOfThreadsOverride ? *numberOfThreadsOverride
                                    : env->settings->getSetting<int>("Dual.MIP.NumberOfThreads"));
}

bool MIPSolverBase::isMainDualMIPSolver()
{
    return (env->dualSolver && dynamic_cast<MIPSolverBase*>(env->dualSolver->MIPSolver.get()) == this);
}

double MIPSolverBase::getToleranceForSolver(
    const std::string& settingName, double minValue, double maxValue, const std::string& solverParameter)
{
    double value = env->settings->getSetting<double>(settingName);
    double usedValue = std::min(std::max(value, minValue), maxValue);

    if(usedValue != value && !toleranceSettingsWarned.count(settingName) && isMainDualMIPSolver())
    {
        auto range = (maxValue == SHOT_DBL_MAX) ? fmt::format("values of at least {}", minValue)
                                                : fmt::format("values in [{},{}]", minValue, maxValue);

        env->output->outputWarning(fmt::format(" The MIP solver only accepts {} for {}, so {} is used instead of the "
                                               "value {} of {} there.",
            range, solverParameter, usedValue, value, settingName));
        toleranceSettingsWarned.insert(settingName);
    }

    return (usedValue);
}

void MIPSolverBase::warnToleranceNotAccepted(const std::string& settingName, const std::string& solverParameter)
{
    if(toleranceSettingsWarned.count(settingName) || !isMainDualMIPSolver())
        return;

    env->output->outputWarning(
        fmt::format(" The MIP solver does not accept the value {} of {} for {}, so its own value "
                    "is used there.",
            env->settings->getSetting<double>(settingName), settingName, solverParameter));
    toleranceSettingsWarned.insert(settingName);
}

bool MIPSolverBase::canCreateIntegerCut(const IntegerCut& integerCut)
{
    double minimumLowerBound = env->settings->getSetting<double>("Model.Variables.Integer.MinimumLowerBound");
    double maximumUpperBound = env->settings->getSetting<double>("Model.Variables.Integer.MaximumUpperBound");

    for(size_t i = 0; i < integerCut.variableIndexes.size(); i++)
    {
        auto VAR = env->reformulatedProblem->getVariable(integerCut.variableIndexes[i]);
        int variableValue = integerCut.variableValues[i];

        if(variableValue < VAR->lowerBound || variableValue > VAR->upperBound)
            return (false);

        if(integerCut.areAllVariablesBinary)
            continue;

        // The variables of the reformulated problem do not have the flags for artificial bounds, but those of the
        // problem given by the user have the same indexes. A bound of the reformulated problem is artificial if it is
        // that of the problem and artificial there.
        bool hasArtificialLowerBound = false;
        bool hasArtificialUpperBound = false;

        if(env->problem && VAR->getIndex() < (int)env->problem->allVariables.size())
        {
            auto originalVariable = env->problem->getVariable(VAR->getIndex());
            hasArtificialLowerBound = originalVariable->properties.hasArtificialLowerBound
                && VAR->lowerBound <= originalVariable->lowerBound;
            hasArtificialUpperBound = originalVariable->properties.hasArtificialUpperBound
                && VAR->upperBound >= originalVariable->upperBound;
        }

        // A variable at a bound is in the cut with that bound, and one that is not with a big-M from both bounds. The
        // artificial bounds are removed when the dual problem has a solution at one, and a cut that has used one
        // would then still exclude the values past it.
        bool usesArtificialBound = (variableValue == VAR->lowerBound)
            ? hasArtificialLowerBound
            : ((variableValue == VAR->upperBound) ? hasArtificialUpperBound
                                                  : (hasArtificialLowerBound || hasArtificialUpperBound));

        if(usesArtificialBound)
        {
            env->output->outputDebug(fmt::format(
                "        Integer cut not added: it would use an artificial bound of variable {} in [{}, {}].",
                VAR->name, VAR->lowerBound, VAR->upperBound));
            return (false);
        }

        // A variable at a bound is in the cut without a big-M
        if(variableValue == VAR->lowerBound || variableValue == VAR->upperBound)
            continue;

        if(VAR->lowerBound < minimumLowerBound || VAR->upperBound > maximumUpperBound)
        {
            env->output->outputDebug(fmt::format(
                "        Integer cut not added: variable {} has the bounds [{}, {}], which give no usable big-M.",
                VAR->name, VAR->lowerBound, VAR->upperBound));
            return (false);
        }
    }

    return (true);
}

bool MIPSolverBase::isDualBoundAvailable(E_ProblemSolutionStatus status, bool isMIP)
{
    switch(status)
    {
    case E_ProblemSolutionStatus::Optimal:
        return (true);

    // An interrupted branch-and-bound search still has a valid bound over its open nodes, while an interrupted
    // continuous solve only has the objective value of its current point, which is not a bound
    case E_ProblemSolutionStatus::Feasible:
    case E_ProblemSolutionStatus::IterationLimit:
    case E_ProblemSolutionStatus::TimeLimit:
    case E_ProblemSolutionStatus::SolutionLimit:
    case E_ProblemSolutionStatus::NodeLimit:
    case E_ProblemSolutionStatus::Abort:
        return (isMIP);

    // The solvers may return default or stale values in these cases, e.g. zero for HiGHS
    default:
        return (false);
    }
}
} // namespace SHOT
