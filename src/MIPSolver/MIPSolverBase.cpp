/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverBase.h"
#include "../Model/Problem.h"
#include "../DualSolver.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Utilities.h"

#include <algorithm>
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

                return (false);
            }
        }
    }

    if(tmpPair.second != tmpPair.second || std::isinf(tmpPair.second)) // Check for NaN or inf
    {
        env->output->outputError("        Warning: hyperplane not generated, NaN or inf found in RHS.");
        return (false);
    }

    if(scaleHyperplaneTerms(tmpPair) && !warningMessageShownLargeRHS)
    {
        env->output->outputWarning(
            "        Large values found in RHS or coefficients of cut, you might want to consider reducing the "
            "bounds of the nonlinear variables.");
        warningMessageShownLargeRHS = true;
    }

    int constraintIndex = addLinearConstraint(tmpPair.first, tmpPair.second, identifier, false, !hyperplane->isGlobal);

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

std::optional<std::pair<std::map<int, double>, double>> MIPSolverBase::createHyperplaneTerms(HyperplanePtr hyperplane)
{
    std::map<int, double> elements;
    double constant = 0.0;
    SparseVariableVector gradient;
    double signFactor = 1.0; // Will be -1.0 for greater than constraints

    if(auto objectiveHP = std::dynamic_pointer_cast<ObjectiveHyperplane>(hyperplane))
    {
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

        gradient = std::dynamic_pointer_cast<NonlinearConstraint>(constraintHyperplane->sourceConstraint)
                       ->calculateGradient(constraintHyperplane->generatedPoint, true);

        auto nonzeroes
            = std::count_if(gradient.begin(), gradient.end(), [](auto element) { return (element.second != 0.0); });

        if(nonzeroes == 0)
        {
            gradient = std::dynamic_pointer_cast<NonlinearConstraint>(constraintHyperplane->sourceConstraint)
                           ->calculateGradient(constraintHyperplane->generatedPoint, false);

            double eps = 0.000001;

            for(auto& G : gradient)
            {
                if(G.second == 0.0)
                    G.second = eps;
            }

            env->output->outputDebug("        All gradients nonzero, adding tolerance.");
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
    }

    std::optional<std::pair<std::map<int, double>, double>> optional;

    if(elements.size() > 0)
        optional = std::make_pair(elements, constant);

    elements.clear();

    return (optional);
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
