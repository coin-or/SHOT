/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "DualSolver.h"
#include "Output.h"
#include "Settings.h"
#include "Results.h"
#include "Iteration.h"
#include "Utilities.h"
#include "Timing.h"
#include "Problem.h"
#include "ObjectiveFunction.h"
#include "MIPSolver/IMIPSolver.h"
#include "Debug/RunRecord.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>

namespace SHOT
{

DualSolver::DualSolver(EnvironmentPtr envPtr) { env = envPtr; }

int DualSolver::detectPerspectiveSwitches()
{
    perspectiveSwitches.clear();

    auto problem = env->reformulatedProblem;

    // A switch is a binary variable and whether its value one (instead of zero) is the off value
    using Switch = std::pair<int, bool>;

    // The interval that the linear constraints with two variables imply for a continuous variable x when a binary
    // variable b is zero or one, by (x, b, value of b)
    std::map<std::tuple<int, int, int>, std::pair<double, double>> impliedBounds;

    for(auto& C : problem->linearConstraints)
    {
        if(C->linearTerms.size() != 2)
            continue;

        VariablePtr variable;
        VariablePtr binary;
        double variableCoefficient = 0.0;
        double binaryCoefficient = 0.0;

        for(auto& T : C->linearTerms)
        {
            if(T->variable->properties.type == E_VariableType::Binary && !binary)
            {
                binary = T->variable;
                binaryCoefficient = T->coefficient;
            }
            else if(T->variable->properties.type == E_VariableType::Real)
            {
                variable = T->variable;
                variableCoefficient = T->coefficient;
            }
        }

        if(!variable || !binary || variableCoefficient == 0.0)
            continue;

        for(int binaryValue : { 0, 1 })
        {
            // variableCoefficient * x is in [lower, upper] for this value of the binary
            double lower = (C->valueLHS == SHOT_DBL_MIN) ? SHOT_DBL_MIN
                                                         : C->valueLHS - C->constant - binaryCoefficient * binaryValue;
            double upper = (C->valueRHS == SHOT_DBL_MAX) ? SHOT_DBL_MAX
                                                         : C->valueRHS - C->constant - binaryCoefficient * binaryValue;

            double variableLower = SHOT_DBL_MIN;
            double variableUpper = SHOT_DBL_MAX;

            if(variableCoefficient > 0)
            {
                if(lower != SHOT_DBL_MIN)
                    variableLower = lower / variableCoefficient;

                if(upper != SHOT_DBL_MAX)
                    variableUpper = upper / variableCoefficient;
            }
            else
            {
                if(upper != SHOT_DBL_MAX)
                    variableLower = upper / variableCoefficient;

                if(lower != SHOT_DBL_MIN)
                    variableUpper = lower / variableCoefficient;
            }

            auto key = std::make_tuple(variable->getIndex(), binary->getIndex(), binaryValue);
            auto bounds = impliedBounds.emplace(key, std::make_pair(variable->lowerBound, variable->upperBound)).first;

            bounds->second.first = std::max(bounds->second.first, variableLower);
            bounds->second.second = std::min(bounds->second.second, variableUpper);
        }
    }

    // The value that each switch fixes a variable to when it is off, by variable index
    std::map<int, std::map<Switch, double>> offValues;

    for(auto& [key, bounds] : impliedBounds)
    {
        auto [variableIndex, binaryIndex, binaryValue] = key;

        if(bounds.second - bounds.first <= 1e-9 * std::max(1.0, std::abs(bounds.first)))
            offValues[variableIndex][{ binaryIndex, binaryValue == 1 }] = 0.5 * (bounds.first + bounds.second);
    }

    if(offValues.empty())
        return (0);

    // The switches that the variables have in common, with the off values of the variables
    auto getCommonSwitches = [&](const std::vector<VariablePtr>& variables)
    {
        std::map<Switch, std::vector<double>> commonSwitches;

        for(size_t i = 0; i < variables.size(); i++)
        {
            auto values = offValues.find(variables[i]->getIndex());

            if(variables[i]->properties.type != E_VariableType::Real || values == offValues.end())
                return (std::map<Switch, std::vector<double>>());

            if(i == 0)
            {
                for(auto& [S, value] : values->second)
                    commonSwitches[S].push_back(value);

                continue;
            }

            for(auto S = commonSwitches.begin(); S != commonSwitches.end();)
            {
                if(auto value = values->second.find(S->first); value != values->second.end())
                {
                    S->second.push_back(value->second);
                    S++;
                }
                else
                {
                    S = commonSwitches.erase(S);
                }
            }

            if(commonSwitches.empty())
                break;
        }

        return (commonSwitches);
    };

    // A variable defined by a linear equality in other variables that a binary switches off is switched off by it as
    // well, e.g., an auxiliary variable for a linear argument of a nonlinear function
    bool isSwitchAdded = true;

    for(int pass = 0; pass < 5 && isSwitchAdded; pass++)
    {
        isSwitchAdded = false;

        for(auto& C : problem->linearConstraints)
        {
            if(C->valueLHS != C->valueRHS || C->linearTerms.size() < 2)
                continue;

            LinearTermPtr undecidedTerm;
            std::vector<VariablePtr> switchedVariables;
            bool isCandidate = true;

            for(auto& T : C->linearTerms)
            {
                if(offValues.count(T->variable->getIndex()) > 0)
                {
                    switchedVariables.push_back(T->variable);
                }
                else if(!undecidedTerm && T->variable->properties.type == E_VariableType::Real)
                {
                    undecidedTerm = T;
                }
                else
                {
                    isCandidate = false;
                    break;
                }
            }

            if(!isCandidate || !undecidedTerm || switchedVariables.empty())
                continue;

            for(auto& [S, values] : getCommonSwitches(switchedVariables))
            {
                // undecidedCoefficient * w = rhs - constant - sum of the other terms in the off values
                double value = C->valueRHS - C->constant;

                for(size_t i = 0; i < switchedVariables.size(); i++)
                {
                    for(auto& T : C->linearTerms)
                    {
                        if(T->variable == switchedVariables[i])
                            value -= T->coefficient * values[i];
                    }
                }

                offValues[undecidedTerm->variable->getIndex()][S] = value / undecidedTerm->coefficient;
                isSwitchAdded = true;
            }
        }
    }

    // The switch of a function whose nonlinear part is in the variables, if they have a common one
    auto createSwitch = [&](const std::vector<VariablePtr>& variables) -> std::optional<PerspectiveSwitch>
    {
        if(variables.empty())
            return (std::nullopt);

        auto commonSwitches = getCommonSwitches(variables);

        if(commonSwitches.empty())
            return (std::nullopt);

        auto [binarySwitch, values] = *commonSwitches.begin();
        auto [binaryIndex, isOffWhenOne] = binarySwitch;

        PerspectiveSwitch perspectiveSwitch;
        perspectiveSwitch.binary = problem->getVariable(binaryIndex);
        perspectiveSwitch.isOffWhenOne = isOffWhenOne;
        perspectiveSwitch.variables = variables;
        perspectiveSwitch.offValues = values;

        for(auto& V : variables)
        {
            auto bounds = impliedBounds.find(std::make_tuple(V->getIndex(), binaryIndex, isOffWhenOne ? 0 : 1));

            if(bounds != impliedBounds.end())
                perspectiveSwitch.onBounds.push_back(bounds->second);
            else
                perspectiveSwitch.onBounds.emplace_back(V->lowerBound, V->upperBound);
        }

        return (perspectiveSwitch);
    };

    // The variables of the quadratic and nonlinear parts, in the order they are first found
    auto getNonlinearVariables = [](const QuadraticTerms& quadraticTerms, const std::vector<Variables>& variableLists)
    {
        std::vector<VariablePtr> variables;
        std::set<int> variableIndexes;

        auto addVariable = [&](const VariablePtr& variable)
        {
            if(variableIndexes.insert(variable->getIndex()).second)
                variables.push_back(variable);
        };

        for(auto& T : quadraticTerms)
        {
            addVariable(T->firstVariable);
            addVariable(T->secondVariable);
        }

        for(auto& L : variableLists)
        {
            for(auto& V : L)
                addVariable(V);
        }

        return (variables);
    };

    for(auto& C : problem->nonlinearConstraints)
    {
        if(C->properties.functionConvexity != E_Convexity::Convex || C->valueLHS != SHOT_DBL_MIN)
            continue;

        auto variables = getNonlinearVariables(C->quadraticTerms,
            { C->variablesInMonomialTerms, C->variablesInSignomialTerms, C->variablesInNonlinearExpression });

        auto perspectiveSwitch = createSwitch(variables);

        if(!perspectiveSwitch)
            continue;

        int binaryIndex = perspectiveSwitch->binary->getIndex();
        std::pair<int, bool> binarySwitch(binaryIndex, perspectiveSwitch->isOffWhenOne);
        perspectiveSwitch->areAllVariablesSwitched = true;

        for(auto& T : C->linearTerms)
        {
            int variableIndex = T->variable->getIndex();

            if(variableIndex == binaryIndex
                || std::any_of(variables.begin(), variables.end(),
                    [&](const VariablePtr& V) { return (V->getIndex() == variableIndex); }))
            {
                continue;
            }

            auto variableOffValues = offValues.find(variableIndex);

            if(variableOffValues == offValues.end() || variableOffValues->second.count(binarySwitch) == 0)
            {
                perspectiveSwitch->areAllVariablesSwitched = false;
                continue;
            }

            perspectiveSwitch->linearVariables.push_back(T->variable);
            perspectiveSwitch->linearOffValues.push_back(variableOffValues->second[binarySwitch]);
        }

        perspectiveSwitches.emplace(C->getIndex(), *perspectiveSwitch);
    }

    // A convex nonlinear objective function that is minimized, whose cuts bound the objective variable of the MIP
    // solver, which is not switched off
    auto objective = problem->objectiveFunction;

    if(objective->properties.isMinimize && objective->properties.convexity == E_Convexity::Convex
        && objective->properties.classification > E_ObjectiveFunctionClassification::Quadratic)
    {
        std::vector<VariablePtr> variables;

        if(auto nonlinearObjective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective))
        {
            variables = getNonlinearVariables(nonlinearObjective->quadraticTerms,
                { nonlinearObjective->variablesInMonomialTerms, nonlinearObjective->variablesInSignomialTerms,
                    nonlinearObjective->variablesInNonlinearExpression });
        }
        else if(auto quadraticObjective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective))
        {
            variables = getNonlinearVariables(quadraticObjective->quadraticTerms, { });
        }

        if(auto perspectiveSwitch = createSwitch(variables))
            perspectiveSwitches.emplace(-1, *perspectiveSwitch);
    }

    return (static_cast<int>(perspectiveSwitches.size()));
}

void DualSolver::addDualSolutionCandidate(DualSolution solution)
{
    dualSolutionCandidates.push_back(solution);

    this->checkDualSolutionCandidates();
}

// A dual bound that passes the primal bound by more than the tolerance is not valid for the problem: the cuts of the
// dual problem have then cut off the optimal solution, or the problem is so badly scaled that the bound is
// meaningless. The bound is ignored, which is only visible as an objective gap that does not close, so it is reported.
void DualSolver::warnAboutInvalidDualBound(double dualBound, double primalBound, double tolerance)
{
    auto message = fmt::format("        Dual bound {} passes the primal bound {} by more than the tolerance {}, so it "
                               "is not a valid bound for the problem and is ignored.",
        dualBound, primalBound, tolerance);

    if(invalidDualBoundWarningShown)
    {
        env->output->outputDebug(message);
        return;
    }

    env->output->outputWarning(message);
    env->output->addReportedWarning(E_WarningType::InvalidDualBound);
    invalidDualBoundWarningShown = true;
}

void DualSolver::checkDualSolutionCandidates()
{
    double currDualBound = env->results->getCurrentDualBound();
    double currPrimalBound = env->results->getPrimalBound();

    // The optimal value lies between the dual and the primal bound, so a valid dual bound can only pass the primal
    // bound by numerical error. Such a candidate is accepted as the primal bound, but only when it is within this
    // tolerance; passing the primal bound by more means that the candidate is not a valid bound for the problem,
    // and it is then ignored instead of closing the objective gap by force.
    //
    // The error is the one the primal solutions are accepted with: a primal solution whose constraint violations are
    // within the primal tolerances can have an objective value slightly better than the optimum of the problem,
    // while the dual bound is valid for the problem itself. How large the difference in the objective value is
    // depends on the problem, so the violation is scaled by the magnitude of the bound.
    double primalTolerance = std::max(env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint"),
        env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint"));

    double crossoverTolerance = primalTolerance * std::max(1.0, std::abs(currPrimalBound));

    for(auto& C : this->dualSolutionCandidates)
    {
        bool updateDual = false;

        if(env->problem->objectiveFunction->properties.isMinimize)
        {
            if(C.objValue > currPrimalBound && C.objValue <= currPrimalBound + crossoverTolerance)
            {
                C.objValue = currPrimalBound;
                updateDual = true;
            }
            else if(C.objValue > currDualBound && (C.objValue <= currPrimalBound))
            {
                updateDual = true;
            }
            else if(C.objValue > currPrimalBound + crossoverTolerance)
            {
                warnAboutInvalidDualBound(C.objValue, currPrimalBound, crossoverTolerance);
            }
        }
        else
        {
            if(C.objValue < currPrimalBound && C.objValue >= currPrimalBound - crossoverTolerance)
            {
                C.objValue = currPrimalBound;
                updateDual = true;
            }
            else if(C.objValue < currDualBound && (C.objValue >= currPrimalBound))
            {
                updateDual = true;
            }
            else if(C.objValue < currPrimalBound - crossoverTolerance)
            {
                warnAboutInvalidDualBound(C.objValue, currPrimalBound, crossoverTolerance);
            }
        }

        if(updateDual)
        {
            if(C.sourceType == E_DualSolutionSource::ConvexBounding)
                env->results->setDualBound(C.objValue, true); // Force valid dual bound update
            else
                env->results->setDualBound(C.objValue);

            currDualBound = C.objValue;

            if(env->results->getNumberOfIterations() > 0)
                env->solutionStatistics.iterationLastDualBoundUpdate
                    = env->results->getCurrentIteration()->iterationNumber;
            else
                env->solutionStatistics.iterationLastDualBoundUpdate = 0;

            if(C.sourceType == E_DualSolutionSource::MIPSolutionOptimal
                || C.sourceType == E_DualSolutionSource::LPSolution
                || C.sourceType == E_DualSolutionSource::MIPSolverBound
                || C.sourceType == E_DualSolutionSource::ConvexBounding)
            {
                env->results->addDualSolution(C);
            }

            std::string sourceDesc;

            switch(C.sourceType)
            {
            case E_DualSolutionSource::LPSolution:
                sourceDesc = "LP solution";
                break;
            case E_DualSolutionSource::MIPSolutionOptimal:
                sourceDesc = "MIP solution";
                break;
            case E_DualSolutionSource::ObjectiveConstraint:
                sourceDesc = "Obj. constr. rootsearch";
                break;
            case E_DualSolutionSource::MIPSolverBound:
                sourceDesc = "MIP solver bound";
                break;
            case E_DualSolutionSource::ConvexBounding:
                sourceDesc = "Convex MIP bounding";
                break;
            case E_DualSolutionSource::InfeasibleWithCutOff:
                sourceDesc = "infeasible dual problem with cutoff";
                break;
            default:
                break;
            }

            if(C.sourceType == E_DualSolutionSource::ConvexBounding)
            {
                env->output->outputInfo(fmt::format("        New dual bound {}, source: {}", C.objValue, sourceDesc));
            }
            else
            {
                env->output->outputDebug(fmt::format("        New dual bound {}, source: {}", C.objValue, sourceDesc));
            }
        }
    }

    this->dualSolutionCandidates.clear();
}

std::pair<double, double> DualSolver::calculateHashes(const VectorDouble& point)
{
    return (Utilities::calculateHashes(point));
}

std::pair<double, double> DualSolver::calculateHyperplaneHashes(NumericHyperplanePtr hyperplane)
{
    // A constraint cut is determined by its point, but an objective cut also depends on the objective value used
    if(auto objectiveHP = std::dynamic_pointer_cast<ObjectiveHyperplane>(hyperplane))
    {
        auto pointAndValue = objectiveHP->generatedPoint;
        pointAndValue.push_back(objectiveHP->objectiveFunctionValue);
        return (calculateHashes(pointAndValue));
    }

    return (calculateHashes(hyperplane->generatedPoint));
}

void DualSolver::addHyperplane(HyperplanePtr hyperplane)
{
    // The point the hyperplane is generated in is kept, so that the distance the points move between iterations
    // can be calculated. Only the first point of an iteration is kept, since that is the one the distance is
    // calculated from, and keeping every point would grow with the number of hyperplanes generated. Hyperplanes
    // reused from the interior point search are added before the first iteration, and then there is no iteration
    // to keep the point in.
    if(auto numericHP = std::dynamic_pointer_cast<NumericHyperplane>(hyperplane);
        numericHP && env->results->getNumberOfIterations() > 0)
    {
        auto currentIteration = env->results->getCurrentIteration();

        if(currentIteration->hyperplanePoints.size() == 0)
            currentIteration->hyperplanePoints.push_back(numericHP->generatedPoint);
    }

    if(auto objectiveHP = std::dynamic_pointer_cast<ObjectiveHyperplane>(hyperplane))
    {
        assert((int)objectiveHP->generatedPoint.size() == env->reformulatedProblem->properties.numberOfVariables);

        auto hashes = calculateHyperplaneHashes(objectiveHP);
        objectiveHP->pointHash = hashes.first;

        if(!hasHyperplaneBeenAdded(hashes, -1))
        {
            this->hyperplaneWaitingList.push_back(hyperplane);
        }
        else
        {
            env->output->outputDebug(fmt::format(
                "        Objective hyperplane with hash {} has been added already.", objectiveHP->pointHash));
        }
    }
    else if(auto constraintHP = std::dynamic_pointer_cast<ConstraintHyperplane>(hyperplane))
    {
        assert((int)constraintHP->generatedPoint.size() == env->reformulatedProblem->properties.numberOfVariables);

        auto hashes = calculateHyperplaneHashes(constraintHP);
        constraintHP->pointHash = hashes.first;

        if(!hasHyperplaneBeenAdded(hashes, constraintHP->sourceConstraint->getIndex()))
        {
            this->hyperplaneWaitingList.push_back(hyperplane);
        }
        else
        {
            env->output->outputDebug(
                fmt::format("        Hyperplane with hash {} has been added already.", constraintHP->pointHash));
        }
    }
    else if(auto externalHP = std::dynamic_pointer_cast<ExternalHyperplane>(hyperplane))
    {
        // TODO check for already added hyperplanes
        this->hyperplaneWaitingList.push_back(externalHP);
    }
}

void DualSolver::addGeneratedHyperplane(const HyperplanePtr hyperplane)
{
    std::string source = "";

    switch(hyperplane->source)
    {
    case E_HyperplaneSource::MIPOptimalRootsearch:
        source = "MIP rootsearch";
        break;
    case E_HyperplaneSource::LPRelaxedRootsearch:
        source = "LP rootsearch";
        break;
    case E_HyperplaneSource::MIPOptimalSolutionPoint:
        source = "MIP optimal solution";
        break;
    case E_HyperplaneSource::MIPSolutionPoolSolutionPoint:
        source = "MIP solution pool";
        break;
    case E_HyperplaneSource::LPRelaxedSolutionPoint:
        source = "LP solution";
        break;
    case E_HyperplaneSource::LPFixedIntegers:
        source = "LP fixed integer";
        break;
    case E_HyperplaneSource::PrimalSolutionSearch:
        source = "primal heuristic";
        break;
    case E_HyperplaneSource::InteriorPointSearch:
        source = "interior point search";
        break;
    case E_HyperplaneSource::MIPCallbackRelaxed:
        source = "MIP callback relaxed";
        break;
    case E_HyperplaneSource::ObjectiveRootsearch:
        source = "objective rootsearch";
        break;
    case E_HyperplaneSource::ObjectiveCuttingPlane:
        source = "objective cutting plane";
        break;
    case E_HyperplaneSource::External:
        source = "external";
        break;
    case E_HyperplaneSource::FixedIntegerNLPSolution:
        source = "fixed-integer NLP solution";
        break;
    case E_HyperplaneSource::FeasibilitySubproblem:
        source = "feasibility subproblem";
        break;
    default:
        break;
    }

    auto genHyperplane = std::make_shared<GeneratedHyperplane>();
    genHyperplane->sourceHyperplane = hyperplane;
    genHyperplane->iterationGenerated = env->results->getCurrentIteration()->iterationNumber;
    genHyperplane->isLazy = false;

    if(!genHyperplane->sourceHyperplane->isGlobal)
    {
        if(env->results->solutionIsGlobal)
            env->output->outputDebug("        Solution is no longer global since hyperplane has been added to "
                                     "nonconvex objective or constraint.");

        env->results->solutionIsGlobal = false;
    }
    else
    {
        env->output->outputTrace("        Convex HP added.");
    }

    generatedHyperplanes.push_back(genHyperplane);

    if(auto numericHP = std::dynamic_pointer_cast<NumericHyperplane>(hyperplane))
    {
        // The hashes are recalculated since not all hyperplanes pass through addHyperplane(), e.g. in single-tree
        // callbacks
        auto hashes = calculateHyperplaneHashes(numericHP);
        numericHP->pointHash = hashes.first;

        auto constraintHP = std::dynamic_pointer_cast<ConstraintHyperplane>(numericHP);
        int constraintIndex = constraintHP ? constraintHP->sourceConstraint->getIndex() : -1;

        bool isRepeatedHyperplane = isHyperplaneInGeneratedList(hashes, constraintIndex);
        generatedHyperplaneHashes[constraintIndex].emplace(hashes.first, hashes.second);

        // A hyperplane generated again for a point it has already been generated in does not cut off the solution
        // point it was generated for, so the dual problem is not making any progress. Duplicates are not rejected
        // in the single-tree strategy, since a lazy constraint is not always kept by the MIP solver, and this is
        // therefore only reported.
        if(isRepeatedHyperplane)
        {
            numberOfRepeatedHyperplanes++;

            if(numberOfRepeatedHyperplanes == 100 && !repeatedHyperplaneWarningShown)
            {
                bool isMultiTree = env->settings->getSetting<int>("Dual.TreeStrategy")
                    == static_cast<int>(ES_TreeStrategy::MultiTree);

                env->output->outputWarning(
                    fmt::format("        {} hyperplanes have been generated in points they were already generated "
                                "in, the last one for constraint {}. The dual problem is not making progress.{}",
                        numberOfRepeatedHyperplanes, constraintIndex,
                        isMultiTree ? " Solving the remaining MIP problems to optimality." : ""));
                repeatedHyperplaneWarningShown = true;

                // Solutions found at the solution limit do not give new cuts, so the remaining MIP problems are solved
                // to optimality
                if(isMultiTree)
                    MIPSolver->setSolutionLimit(2100000000);
            }
        }
    }

    auto currentIteration = env->results->getCurrentIteration();
    currentIteration->numHyperplanesAdded++;
    currentIteration->totNumHyperplanes++;
    env->solutionStatistics.iterationLastDualCutAdded = currentIteration->iterationNumber;

    if(hyperplane->isGlobal)
        env->solutionStatistics.numberOfHyperplanesWithConvexSource++;
    else
        env->solutionStatistics.numberOfHyperplanesWithNonconvexSource++;

    env->output->outputTrace("        Hyperplane generated from: " + source);
}

bool DualSolver::hasHyperplaneBeenAdded(const std::pair<double, double>& hashes, int constraintIndex)
{
    // Cuts added as lazy might not actually always be added (e.g. in different threads), thus we have to allow them
    // to be added again
    if(env->settings->getSetting<int>("Dual.TreeStrategy") == static_cast<int>(ES_TreeStrategy::SingleTree))
        return false;

    return (isHyperplaneInGeneratedList(hashes, constraintIndex));
}

bool DualSolver::hasHyperplaneBeenAdded(const HyperplanePtr& hyperplane)
{
    if(auto objectiveHP = std::dynamic_pointer_cast<ObjectiveHyperplane>(hyperplane))
        return (hasHyperplaneBeenAdded(calculateHyperplaneHashes(objectiveHP), -1));

    if(auto constraintHP = std::dynamic_pointer_cast<ConstraintHyperplane>(hyperplane))
        return (hasHyperplaneBeenAdded(
            calculateHyperplaneHashes(constraintHP), constraintHP->sourceConstraint->getIndex()));

    return (false);
}

bool DualSolver::isHyperplaneInGeneratedList(const std::pair<double, double>& hashes, int constraintIndex)
{
    auto generated = generatedHyperplaneHashes.find(constraintIndex);

    if(generated == generatedHyperplaneHashes.end())
        return (false);

    // The hashes of two identical points only differ by rounding errors, and since the values are mapped into
    // (-1, 1) before they are hashed, a point differing in any single variable differs by much more than this.
    double firstTolerance = 1e-10 * std::max(1.0, std::abs(hashes.first));
    double secondTolerance = 1e-10 * std::max(1.0, std::abs(hashes.second));

    auto candidate = generated->second.lower_bound(hashes.first - firstTolerance);

    for(; candidate != generated->second.end() && candidate->first <= hashes.first + firstTolerance; candidate++)
    {
        // Both hashes are compared, since two different points can match in one of them
        if(std::abs(candidate->second - hashes.second) <= secondTolerance)
            return (true);
    }

    return (false);
}

std::optional<std::pair<double, double>> DualSolver::evaluateHyperplaneTerms(
    const HyperplanePtr& hyperplane, const VectorDouble& pointToCutOff)
{
    auto terms = MIPSolver->createHyperplaneTerms(hyperplane);

    if(!terms)
        return (std::nullopt);

    double magnitude = std::abs(terms->second);
    double valueInPointToCutOff = terms->second;

    for(auto& E : terms->first)
    {
        magnitude = std::max(magnitude, std::abs(E.second));

        // The objective variable of the dual problem is after the variables of the problem, and the point does not
        // contain a value for it, so its term is left out of the value. A hyperplane for a constraint does not
        // contain it, and the value is only used to see whether the point is cut off.
        if(E.first < (int)pointToCutOff.size())
            valueInPointToCutOff += E.second * pointToCutOff.at(E.first);
    }

    return (std::make_pair(magnitude, valueInPointToCutOff));
}

std::vector<VectorDouble> DualSolver::getFinitePointCandidates()
{
    std::vector<VectorDouble> candidates;

    for(auto& IP : interiorPts)
        candidates.push_back(IP->point);

    if(env->results->hasPrimalSolution())
        candidates.push_back(env->results->primalSolution);

    candidates.push_back(Utilities::calculateBoxCenterPoint(
        env->reformulatedProblem->getVariableLowerBounds(), env->reformulatedProblem->getVariableUpperBounds()));

    return (candidates);
}

std::optional<VectorDouble> DualSolver::getHyperplaneGenerationPoint(
    const VectorDouble& point, const NumericConstraintPtr& constraint)
{
    auto createHyperplane = [&constraint](const VectorDouble& generationPoint) -> HyperplanePtr
    {
        auto hyperplane = std::make_shared<ConstraintHyperplane>();
        hyperplane->sourceConstraint = constraint;
        hyperplane->generatedPoint = generationPoint;
        hyperplane->isGlobal = (constraint->properties.convexity <= E_Convexity::Convex);
        return (hyperplane);
    };

    return (findHyperplaneGenerationPoint(point, createHyperplane, constraint->getIndex()));
}

std::optional<VectorDouble> DualSolver::getObjectiveHyperplaneGenerationPoint(const VectorDouble& point)
{
    auto objective = env->reformulatedProblem->objectiveFunction;

    auto createHyperplane = [&objective](const VectorDouble& generationPoint) -> HyperplanePtr
    {
        auto hyperplane = std::make_shared<ObjectiveHyperplane>();
        hyperplane->generatedPoint = generationPoint;
        hyperplane->objectiveFunctionValue = objective->calculateValue(generationPoint);
        return (hyperplane);
    };

    // The hashes of an objective hyperplane include the objective value, so generated ones are not skipped
    return (findHyperplaneGenerationPoint(point, createHyperplane, std::nullopt));
}

std::optional<VectorDouble> DualSolver::findHyperplaneGenerationPoint(const VectorDouble& point,
    const std::function<HyperplanePtr(const VectorDouble&)>& createHyperplane, std::optional<int> constraintIndex)
{
    // The largest magnitude accepted of a hyperplane generated in a point that has been moved. A hyperplane whose
    // largest value is above 1e9 is rescaled by MIPSolverBase::createHyperplane, so this keeps the generated
    // constraint within a few orders of magnitude of the rest of the dual problem, where the MIP solvers behave.
    const double maximumMagnitude = 1e6;
    const double fractionMultiplier = 10.0;
    const int maximumNumberOfTrials = 10;

    if(auto terms = evaluateHyperplaneTerms(createHyperplane(point), point); terms && std::isfinite(terms->first))
        return (point);

    double smallestFraction = env->settings->getSetting<double>("Dual.HyperplaneCuts.NonfinitePointRetreatFactor");
    VectorDouble fractionsFromPoint;

    for(double fraction = smallestFraction; (int)fractionsFromPoint.size() < maximumNumberOfTrials && fraction <= 0.5;
        fraction *= fractionMultiplier)
        fractionsFromPoint.push_back(fraction);

    // A variable without bounds can have a value of up to 1e20 in the point, and, e.g., an exponential function is then
    // not finite until close to the target. These are the remaining fractions of the distance to it.
    VectorDouble fractionsFromTarget;

    for(double fraction = 0.1; fraction > 1e-20; fraction /= fractionMultiplier)
        fractionsFromTarget.push_back(fraction);

    auto targets = getFinitePointCandidates();

    for(bool isSearchFromTarget : { false, true })
    {
        for(auto& target : targets)
        {
            if(target.size() != point.size())
                continue;

            std::optional<VectorDouble> firstFinitePoint;

            for(double fraction : isSearchFromTarget ? fractionsFromTarget : fractionsFromPoint)
            {
                auto trialPoint = isSearchFromTarget ? Utilities::getPointOnSegment(target, point, fraction)
                                                     : Utilities::getPointOnSegment(point, target, fraction);
                auto terms = evaluateHyperplaneTerms(createHyperplane(trialPoint), point);

                // The function is still outside its domain in the point, or a hyperplane has already been generated
                // there, which would only repeat a cut that did not help
                if(!terms || !std::isfinite(terms->first)
                    || (constraintIndex && hasHyperplaneBeenAdded(trialPoint, *constraintIndex)))
                    continue;

                if(!firstFinitePoint)
                    firstFinitePoint = trialPoint;

                // The hyperplanes get flatter the further away the point is, so the first one that is both usable by
                // the MIP solver and cuts the point off is the tightest one of those. Whether an objective cut cuts
                // the point off depends on the value of the objective variable, which is not in the point.
                if(terms->first <= maximumMagnitude && (!constraintIndex || terms->second > 0.0))
                    return (trialPoint);
            }

            if(firstFinitePoint)
                return (firstFinitePoint);
        }
    }

    return (std::nullopt);
}

bool DualSolver::hasHyperplaneBeenAdded(const VectorDouble& generatedPoint, int constraintIndex)
{
    return (hasHyperplaneBeenAdded(calculateHashes(generatedPoint), constraintIndex));
}

void DualSolver::addIntegerCut(IntegerCut integerCut)
{
    // A discrete variable eliminated by presolve is a function of the others, and an unused column of the dual problem,
    // so the cut leaves it out; otherwise it would cut off nothing
    if(env->presolvedProblem && env->presolvedProblem->hasEliminatedVariables())
    {
        IntegerCut keptCut = integerCut;
        keptCut.variableIndexes.clear();
        keptCut.variableValues.clear();

        for(size_t i = 0; i < integerCut.variableIndexes.size(); i++)
        {
            if(env->presolvedProblem->isEliminated(integerCut.variableIndexes[i]))
                continue;

            keptCut.variableIndexes.push_back(integerCut.variableIndexes[i]);

            if(i < integerCut.variableValues.size())
                keptCut.variableValues.push_back(integerCut.variableValues[i]);
        }

        if(keptCut.variableIndexes.empty())
            return;

        integerCut = std::move(keptCut);
    }

    if(env->reformulatedProblem->properties.numberOfIntegerVariables > 0
        || env->reformulatedProblem->properties.numberOfSemiintegerVariables > 0)
    {
        integerCut.areAllVariablesBinary = false;
    }
    else
    {
        integerCut.areAllVariablesBinary = true;
    }

    integerCut.pointHashes = Utilities::calculateHashes(integerCut.variableValues);

    // Several fixed NLP problems can have the same integer combination, e.g., with different continuous starting points
    bool isWaiting = std::any_of(integerCutWaitingList.begin(), integerCutWaitingList.end(),
        [&](const IntegerCut& IC) { return (IC.variableValues == integerCut.variableValues); });

    if(!isWaiting && !hasIntegerCutBeenAdded(integerCut))
        this->integerCutWaitingList.push_back(integerCut);
    else
        env->output->outputDebug(
            fmt::format("        Integer cut with hash {} has been added already.", integerCut.pointHashes.first));
}

void DualSolver::addGeneratedIntegerCut(IntegerCut integerCut)
{
    std::string source = "";

    switch(integerCut.source)
    {
    case E_IntegerCutSource::NLPFixedInteger:
        source = "NLP fixed integer";
        break;

    default:
        break;
    }

    integerCut.iterationGenerated = env->results->getCurrentIteration()->iterationNumber;

    if(env->results->solutionIsGlobal && env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex)
    {
        env->results->solutionIsGlobal = false;
        env->output->outputInfo("        Solution is no longer global since integer cut has been added.");
    }

    env->output->outputDebug(fmt::format("        Added integer cut with hash {}", integerCut.pointHashes.first));

    generatedIntegerCuts.push_back(integerCut);

    auto currentIteration = env->results->getCurrentIteration();
    currentIteration->numHyperplanesAdded++;
    currentIteration->totNumHyperplanes++;

    env->solutionStatistics.numberOfIntegerCuts++;

    env->output->outputDebug("        Integer cut generated from: " + source);

    recordIntegerCut(integerCut, "added");
}

void DualSolver::recordIntegerCut(const IntegerCut& integerCut, const std::string& status)
{
    if(!env->runRecord || !env->runRecord->getCutLog().isActive())
        return;

    auto& cutLog = env->runRecord->getCutLog();

    Cut cut;
    cut.iteration
        = env->results->getNumberOfIterations() > 0 ? env->results->getCurrentIteration()->iterationNumber : 0;
    cut.kind = "integer cut";
    cut.source = integerCut.source == E_IntegerCutSource::NLPFixedInteger ? "NLP fixed integer" : "unknown";
    cut.isLazy = isSingleTree;
    cut.numberOfTerms = (int)integerCut.variableIndexes.size();
    cut.status = status;

    // An integer cut is only known to keep the optimal solutions of a convex problem, as for the global solution status
    cut.isGlobal = env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex;

    if(auto boundChangeLog = getBoundChangeLog(env))
        cut.task = boundChangeLog->getTechnique();

    // The point of an integer cut has only the values of the discrete variables
    VectorDouble values(integerCut.variableValues.begin(), integerCut.variableValues.end());
    auto& variables = env->reformulatedProblem->allVariables;
    auto& indexes = integerCut.variableIndexes;

    cut.point = cutLog.addPoint(values,
        [&variables, &indexes](size_t position)
        {
            int index = position < indexes.size() ? indexes[position] : -1;
            return (index >= 0 && index < (int)variables.size() ? variables[index]->name : fmt::format("x{}", index));
        });

    cutLog.add(cut);
}

bool DualSolver::hasIntegerCutBeenAdded(const IntegerCut& integerCut)
{
    // The hashes map each value v to v / (1 + |v|) so that values of small magnitude are not lost next to large ones,
    // but then they cannot tell apart integer values of large magnitude, e.g., near an artificial bound. Matching
    // hashes are therefore not enough, and the values must be the same as well
    for(auto& IC : generatedIntegerCuts)
    {
        if(Utilities::haveSameHashes(IC.pointHashes, integerCut.pointHashes)
            && IC.variableIndexes == integerCut.variableIndexes && IC.variableValues == integerCut.variableValues)
        {
            return (true);
        }
    }

    return (false);
}

void DualSolver::removeArtificialBounds(const std::vector<VariablePtr>& variables)
{
    if(variables.size() == 0)
        return;

    double lowerLimit = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double upperLimit = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");
    double unboundedValue = MIPSolver->getUnboundedVariableBoundValue();

    for(auto& V : variables)
    {
        if(!V->properties.hasArtificialLowerBound && !V->properties.hasArtificialUpperBound)
            continue;

        env->output->outputDebug(fmt::format("        Removing the artificial bounds of variable {}.", V->name));

        env->problem->setVariableBounds(V->getIndex(),
            V->properties.hasArtificialLowerBound ? lowerLimit : V->lowerBound,
            V->properties.hasArtificialUpperBound ? upperLimit : V->upperBound);

        if(env->reformulatedProblem)
            env->reformulatedProblem->setVariableBounds(V->getIndex(), V->lowerBound, V->upperBound);

        MIPSolver->updateVariableBound(V->getIndex(),
            V->properties.hasArtificialLowerBound ? -unboundedValue : V->lowerBound,
            V->properties.hasArtificialUpperBound ? unboundedValue : V->upperBound);

        V->properties.hasArtificialLowerBound = false;
        V->properties.hasArtificialUpperBound = false;
        hasRemovedArtificialBounds = true;
    }

    // The dual bounds may only be valid with the artificial bounds
    env->results->resetDualBounds(true);

    if(MIPSolver->hasDualAuxiliaryObjectiveVariable())
    {
        // Both bounds may have been calculated with the artificial bounds
        MIPSolver->updateVariableBound(
            MIPSolver->getDualAuxiliaryObjectiveVariableIndex(), -unboundedValue, unboundedValue);
    }
}

bool DualSolver::hasObjectiveVariableOnlyInMIPSolver()
{
    return (MIPSolver->hasDualAuxiliaryObjectiveVariable() && !env->reformulatedProblem->auxiliaryObjectiveVariable);
}

VectorDouble DualSolver::getAugmentedPrimalSolutionPoint(const PrimalSolution& solution)
{
    VectorDouble point = solution.point;

    if((int)point.size() < env->reformulatedProblem->properties.numberOfVariables)
        env->reformulatedProblem->augmentAuxiliaryVariableValues(point);

    // The objective variable of the MIP solver has the value of the reformulated objective function, whose direction
    // may differ from that of the original problem
    if(hasObjectiveVariableOnlyInMIPSolver())
    {
        double objectiveSignFactor
            = (env->reformulatedProblem->objectiveFunction->direction == env->problem->objectiveFunction->direction)
            ? 1.0
            : -1.0;

        point.push_back(objectiveSignFactor * solution.objValue);
    }

    return (point);
}

bool DualSolver::isDualProblemExact()
{
    // Nonlinear constraints and nonlinear objectives are only represented by cuts in the dual problem
    return (env->reformulatedProblem->properties.numberOfNonlinearConstraints == 0
        && env->reformulatedProblem->objectiveFunction->properties.classification
            <= E_ObjectiveFunctionClassification::Quadratic);
}

int DualSolver::relaxCutsViolatedByPrimalSolutions()
{
    if(isSingleTree || !env->settings->getSetting<bool>("Dual.MIP.InfeasibilityRepair.RelaxCutsViolatedByPrimal"))
        return (0);

    size_t numberOfCuts = MIPSolver->getNumberOfRepairableCuts();

    // Not all solutions are in the pool any longer, so only those that are are kept
    std::vector<double> primalSolutionHashes;
    int numberOfRelaxedCuts = 0;

    for(auto& S : env->results->primalSolutions)
    {
        double hash = Utilities::calculateHash(S.point);
        primalSolutionHashes.push_back(hash);

        // A solution checked before is only checked against the cuts added since
        bool isChecked = std::find(checkedPrimalSolutionHashes.begin(), checkedPrimalSolutionHashes.end(), hash)
            != checkedPrimalSolutionHashes.end();
        size_t firstCut = isChecked ? numberOfCheckedRepairableCuts : 0;

        if(firstCut >= numberOfCuts)
            continue;

        VectorDouble point = getAugmentedPrimalSolutionPoint(S);

        numberOfRelaxedCuts += MIPSolver->relaxRepairableCutsViolatedByPoint(point, firstCut);
    }

    checkedPrimalSolutionHashes = primalSolutionHashes;
    numberOfCheckedRepairableCuts = numberOfCuts;

    if(numberOfRelaxedCuts > 0)
        env->output->outputDebug(
            fmt::format("        {} cuts of nonconvex constraints relaxed, since primal solutions violate them.",
                numberOfRelaxedCuts));

    return (numberOfRelaxedCuts);
}

int DualSolver::removeCutsOfNonconvexConstraints()
{
    auto sourceConstraintIndexes = MIPSolver->removeRepairableCuts();

    // All cuts that are not global are repairable, so all have been removed
    if(!sourceConstraintIndexes.empty())
    {
        for(auto& HP : generatedHyperplanes)
        {
            if(!HP->sourceHyperplane->isGlobal)
                HP->isRemoved = true;
        }
    }

    // The cuts can then be generated again in the same points
    for(auto& I : sourceConstraintIndexes)
        generatedHyperplaneHashes.erase(I);

    return ((int)sourceConstraintIndexes.size());
}

int DualSolver::getNumberOfCutsOfNonconvexConstraints()
{
    if(isSingleTree || !MIPSolver)
        return (-1);

    return (static_cast<int>(MIPSolver->getNumberOfActiveRepairableCuts()));
}

} // namespace SHOT
