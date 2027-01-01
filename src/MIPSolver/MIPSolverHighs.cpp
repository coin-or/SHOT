/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section∏LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverHighs.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <mutex>
#include "MIPSolverCallbackBase.h"
#include "MIPSolutionCheck.h"

#include "../DualSolver.h"
#include "../SolverVersions.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../PrimalSolver.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/Problem.h"
#include "../Model/ObjectiveFunction.h"

namespace SHOT
{

// HiGHS has one scheduler of threads for the process, which keeps the number of threads it was created with. A solve
// that asks for another number fails, while a solve with the automatic number (0) uses the scheduler there is. The
// scheduler is therefore reset before a solve that asks for another number than the one it was created with, which
// another solver in the process can have changed after this one was set up, e.g., a nested SHOT solver or another
// solver in the same Python program.
static void prepareGlobalScheduler(int numberOfThreads)
{
    static std::mutex schedulerMutex;

    // The number of threads the scheduler was created with, 0 if automatic and -1 if it has not been created
    static int schedulerThreads = -1;

    std::lock_guard<std::mutex> lock(schedulerMutex);

    if(numberOfThreads == 0)
    {
        if(schedulerThreads == -1)
            schedulerThreads = 0;

        return;
    }

    if(schedulerThreads != -1 && schedulerThreads != numberOfThreads)
        Highs::resetGlobalScheduler(true);

    schedulerThreads = numberOfThreads;
}

// Callback that correctly indents Highs log messages and prints them using SHOT's logging functionality
HighsCallbackFunctionType highsCallback
    = [](int callback_type, const std::string& message, const HighsCallbackOutput* data_out,
          HighsCallbackInput* data_in, void* user_callback_data)
{
    HighsMipData callback_data = *(static_cast<HighsMipData*>(user_callback_data));
    auto env = callback_data.env;

    if(callback_type == kCallbackLogging)
    {
        if(message.empty() || !env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
            return;

        auto lines = Utilities::splitStringByCharacter(std::string(message), '\n');

        for(auto const& line : lines)
            env->output->outputInfo(fmt::format("      | {} ", line));

        return;
    }

    // data_in should be valid for all non-logging callbacks
    assert(data_in != nullptr);

    // Set user_interrupt to false by default for all non-logging callbacks
    data_in->user_interrupt = false;

    auto MIPSolver = callback_data.solver;

    // Check for user termination
    if(callback_type == kCallbackSimplexInterrupt || callback_type == kCallbackIpmInterrupt
        || callback_type == kCallbackMipInterrupt)
    {
        // Check the shared solve budget before throttling user callbacks. Some HiGHS solves without presolve do
        // not enforce their native time limit reliably, including when only a few iterations have been performed.
        if(std::chrono::duration<double>(std::chrono::steady_clock::now() - callback_data.solveStarted).count()
            >= callback_data.timeLimit)
        {
            MIPSolver->interruptedByTimeLimit = true;
            data_in->user_interrupt = true;
            return;
        }

        // For LP/IPM solves, only check termination every 1000 iterations to avoid overhead
        if(callback_type == kCallbackSimplexInterrupt && data_out->simplex_iteration_count % 1000 != 0)
            return;

        if(callback_type == kCallbackIpmInterrupt && data_out->ipm_iteration_count % 1000 != 0)
            return;

        if(callback_data.terminationHandler && callback_data.terminationHandler->checkTermination())
        {
            env->output->outputDebug("        Terminated by user.");
            MIPSolver->interruptedByTermination = true;
            data_in->user_interrupt = true;
            return;
        }
    }

    // Solution limit only applies to MIP solves
    if(callback_type == kCallbackMipInterrupt
        && MIPSolver->currentSolutions.size() - static_cast<size_t>(MIPSolver->numberOfPartialMIPStartSolutions)
            >= static_cast<size_t>(MIPSolver->getSolutionLimit()))
    {
        env->output->outputDebug(fmt::format("      | solution limit reached "));
        MIPSolver->interruptedBySolutionLimit = true;
        data_in->user_interrupt = true;
        return;
    }

    if(callback_type == kCallbackMipSolution)
    {
        std::vector<double> solution = data_out->mip_solution;

        // Remove auxiliary variables if present (e.g., shot_dual_objvar and variables from integer cuts)
        // Only keep the first numberOfVariables elements that correspond to the reformulated problem
        if(MIPSolver->isMainDualMIPSolver())
            solution.resize(env->reformulatedProblem->properties.numberOfVariables);

        double hashValue = Utilities::calculateHash(solution);

        for(int i = 0; i < (int)MIPSolver->currentSolutions.size(); i++)
        {
            if(MIPSolver->currentSolutions[i].hashValue == hashValue)
            {
                return;
            }
        }

        SolutionPoint currentSolution;

        // Use HiGHS's reported objective value directly
        currentSolution.objectiveValue = data_out->objective_function_value;
        currentSolution.point = solution;
        currentSolution.hashValue = hashValue;
        MIPSolver->currentSolutions.push_back(currentSolution);

        if(MIPSolver->isPartialMIPStart(solution))
            MIPSolver->numberOfPartialMIPStartSolutions++;

        env->output->outputDebug(fmt::format("      | #sols: {} \t obj.val: {:.4f} \t gap: {:.4f} ",
            MIPSolver->currentSolutions.size(), data_out->objective_function_value, data_out->mip_gap));

        // Sorts the solutions so that the best one is at the first position
        if(MIPSolver->isMinimizingObjective())
        {
            std::sort(MIPSolver->currentSolutions.begin(), MIPSolver->currentSolutions.end(),
                [](const SolutionPoint& firstSolution, const SolutionPoint& secondSolution)
                { return (firstSolution.objectiveValue < secondSolution.objectiveValue); });
        }
        else
        {
            std::sort(MIPSolver->currentSolutions.begin(), MIPSolver->currentSolutions.end(),
                [](const SolutionPoint& firstSolution, const SolutionPoint& secondSolution)
                { return (firstSolution.objectiveValue > secondSolution.objectiveValue); });
        }

        return;
    }
};

MIPSolverHighs::MIPSolverHighs(EnvironmentPtr envPtr)
{
    env = envPtr;

    // The callback is also used for the feasibility problem of the infeasibility repair, which can be solved before the
    // solver settings are initialized
    highsCallbackData.env = env;
    highsCallbackData.solver = this;

    // Model loading can log before initializeSolverSettings() installs the logging callback.
    highsInstance.setOptionValue("log_to_console", false);
}

// A solver is usually solved on the thread that destroys it. If another solver of the thread is still used, its next
// solve creates the scheduler again.
MIPSolverHighs::~MIPSolverHighs() { stopThreadScheduler(); }

void MIPSolverHighs::stopThreadScheduler()
{
#ifdef __MINGW32__
    // When a thread ends, HiGHS only signals and detaches the worker threads of its scheduler, and with MinGW-w64 the
    // process can then hang at exit
    Highs::resetGlobalScheduler(true);
#endif
}

bool MIPSolverHighs::initializeProblem()
{
    discreteVariablesActivated = true;
    repairableCuts.clear();

    aMatrixStart.push_back(0);

    cachedSolutionHasChanged = true;
    isVariablesFixed = false;

    initializeModelCopy();
    checkParameters();

    return (true);
}

bool MIPSolverHighs::addVariable(
    std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound)
{
    if((type == E_VariableType::Semicontinuous || type == E_VariableType::Semiinteger) && semiBound < 0.0)
    {
        env->output->outputError(" Negative semi-variable branches are not supported by SHOT's HiGHS interface.");
        return false;
    }

    if(lowerBound < -getUnboundedVariableBoundValue())
        lowerBound = -getUnboundedVariableBoundValue();

    if(upperBound > getUnboundedVariableBoundValue())
        upperBound = getUnboundedVariableBoundValue();

    variableNames.push_back(name);
    variableCosts.push_back(0.0);

    variableTypes.push_back(type);
    variableLowerBounds.push_back(lowerBound);
    variableUpperBounds.push_back(upperBound);

    switch(type)
    {
    case E_VariableType::Real:
        variableTypesHighs.push_back(HighsVarType::kContinuous);
        break;

    case E_VariableType::Integer:
        isProblemDiscrete = true;
        variableTypesHighs.push_back(HighsVarType::kInteger);
        break;

    case E_VariableType::Binary:
        isProblemDiscrete = true;
        variableTypesHighs.push_back(HighsVarType::kInteger);
        break;

    case E_VariableType::Semiinteger:
        isProblemDiscrete = true;
        variableLowerBounds.back() = semiBound;
        variableTypesHighs.push_back(HighsVarType::kSemiInteger);
        break;
    case E_VariableType::Semicontinuous:
    {
        isProblemDiscrete = true;
        variableLowerBounds.back() = semiBound;
        variableTypesHighs.push_back(HighsVarType::kSemiContinuous);
        break;
    }

    default:
        break;
    }

    if(modelCopy)
        modelCopy->setVariable(numberOfVariables, name, type, lowerBound, upperBound, semiBound);

    numberOfVariables++;
    return (true);
}

bool MIPSolverHighs::initializeObjective()
{
    if(modelCopy)
        modelCopy->clearObjective();

    return (true);
}

bool MIPSolverHighs::addLinearTermToObjective(double coefficient, int variableIndex)
{
    variableCosts.at(variableIndex) += coefficient;

    if(modelCopy)
        modelCopy->addObjectiveLinearTerm(variableIndex, coefficient);

    return (true);
}

bool MIPSolverHighs::addQuadraticTermToObjective([[maybe_unused]] double coefficient,
    [[maybe_unused]] int firstVariableIndex, [[maybe_unused]] int secondVariableIndex)
{
    // TODO: Not implemented
    throw OperationNotImplementedException("Quadratic objective functions not yet implemented in HiGHS interface.");
}

bool MIPSolverHighs::finalizeObjective(bool isMinimize, double constant)
{
    if(!isMinimize)
    {
        this->objectiveSense = ObjSense::kMaximize;
        isMinimizationProblem = false;
    }
    else
    {
        this->objectiveSense = ObjSense::kMinimize;
        isMinimizationProblem = true;
    }

    this->objectiveConstant = constant;

    if(modelCopy)
        modelCopy->setObjectiveConstant(constant);

    return (true);
}

bool MIPSolverHighs::replaceLinearObjective(const std::vector<PairIndexValue>& terms, bool isMinimize, double constant)
{
    if(hasQuadraticObjective)
        return (false);

    std::fill(variableCosts.begin(), variableCosts.end(), 0.0);

    for(auto& T : terms)
        variableCosts.at(T.index) += T.value;

    objectiveSense = isMinimize ? ObjSense::kMinimize : ObjSense::kMaximize;
    isMinimizationProblem = isMinimize;
    objectiveConstant = constant;

    // The live model is changed as well, since the construction data above is only passed to HiGHS when the problem is
    // finalized. HiGHS keeps the basis.
    //
    // The basis stays primal feasible when only the objective function changes, so the primal simplex continues from
    // it, while the dual simplex first has to restore dual feasibility. E.g., when an LP problem is unbounded in the
    // new direction, the primal simplex finds this in a few iterations and the dual simplex in thousands. The dual
    // simplex is kept for the LP problems of a MIP problem.
    if(!highsInstance.getLp().isMip())
        highsInstance.setOptionValue("simplex_strategy", kSimplexStrategyPrimal);

    if(numberOfVariables > 0
        && (highsInstance.changeColsCost(0, numberOfVariables - 1, variableCosts.data()) == HighsStatus::kError
            || highsInstance.changeObjectiveOffset(constant) == HighsStatus::kError
            || highsInstance.changeObjectiveSense(objectiveSense) == HighsStatus::kError))
    {
        env->output->outputError("        HiGHS error when replacing objective function.");
        return (false);
    }

    if(modelCopy)
        modelCopy->replaceLinearObjective(terms, constant);

    return (true);
}

bool MIPSolverHighs::initializeConstraint()
{
    currentConstraintTerms.clear();

    if(modelCopy)
        modelCopy->beginRow();

    return (true);
}

bool MIPSolverHighs::addLinearTermToConstraint(double coefficient, int variableIndex)
{
    if(currentConstraintTerms.find(variableIndex) == currentConstraintTerms.end())
    {
        currentConstraintTerms.insert(std::make_pair(variableIndex, coefficient));
    }
    else
    {
        currentConstraintTerms[variableIndex] += coefficient;
    }

    return (true);
}

bool MIPSolverHighs::addQuadraticTermToConstraint([[maybe_unused]] double coefficient,
    [[maybe_unused]] int firstVariableIndex, [[maybe_unused]] int secondVariableIndex)
{
    // TODO: Not implemented
    throw OperationNotImplementedException("Quadratic constraints not yet implemented in HiGHS interface.");
}

PairDouble MIPSolverHighs::getPermanentVariableBounds(int variableIndex)
{
    PairDouble bounds = { variableLowerBounds[variableIndex], variableUpperBounds[variableIndex] };

    if(isVariablesFixed)
    {
        auto fixedVariable = std::find(fixedVariableIndexes.begin(), fixedVariableIndexes.end(), variableIndex);

        if(fixedVariable != fixedVariableIndexes.end())
            bounds = fixedVariableOriginalBounds[fixedVariable - fixedVariableIndexes.begin()];
    }

    // The lower bound of a semicontinuous or semiinteger variable is that of its nonzero values
    if(variableTypes[variableIndex] == E_VariableType::Semicontinuous
        || variableTypes[variableIndex] == E_VariableType::Semiinteger)
        bounds.first = std::min(bounds.first, 0.0);

    // The artificial bounds may be removed later
    if(env->problem && variableIndex < static_cast<int>(env->problem->allVariables.size()))
    {
        const auto& properties = env->problem->allVariables[variableIndex]->properties;

        if(properties.hasArtificialLowerBound)
            bounds.first = -SHOT_DBL_MAX;

        if(properties.hasArtificialUpperBound)
            bounds.second = SHOT_DBL_MAX;
    }

    // HiGHS regards these bounds as infinite
    if(bounds.first <= -capabilities.unboundedVariableBound)
        bounds.first = -SHOT_DBL_MAX;

    if(bounds.second >= capabilities.unboundedVariableBound)
        bounds.second = SHOT_DBL_MAX;

    return (bounds);
}

// HiGHS scales a row in a MIP problem with a power of two, so that the largest coefficient of a continuous variable is
// between 1/sqrt(2) and sqrt(2), and then removes the coefficients up to 1e-9. Coefficients up to 1e-9 are also removed
// before the scaling. All coefficients of at least the size given here are kept.
static double getSmallestKeptCoefficient(double largestContinuousCoefficient)
{
    return (2e-9 * std::max(1.0, largestContinuousCoefficient));
}

void MIPSolverHighs::replaceSmallCoefficients(std::map<int, double>& terms, double& lower, double& upper)
{
    double largestContinuousCoefficient = 0.0;

    for(const auto& [variableIndex, coefficient] : terms)
    {
        if(variableTypes[variableIndex] != E_VariableType::Integer
            && variableTypes[variableIndex] != E_VariableType::Binary)
            largestContinuousCoefficient = std::max(largestContinuousCoefficient, std::abs(coefficient));
    }

    const double smallestCoefficient = getSmallestKeptCoefficient(largestContinuousCoefficient);

    const bool hasLower = lower > -capabilities.unboundedVariableBound;
    const bool hasUpper = upper < capabilities.unboundedVariableBound;

    for(auto term = terms.begin(); term != terms.end();)
    {
        const double coefficient = term->second;

        if(coefficient == 0.0 || std::abs(coefficient) >= smallestCoefficient)
        {
            ++term;
            continue;
        }

        const auto [variableLower, variableUpper] = getPermanentVariableBounds(term->first);
        const bool hasLowerBound = variableLower > -SHOT_DBL_MAX;
        const bool hasUpperBound = variableUpper < SHOT_DBL_MAX;

        // The term of a bounded variable is removed, also if this weakens the row. HiGHS would otherwise remove it
        // without relaxing the row, which can then cut off feasible solutions.
        if(hasLowerBound && hasUpperBound)
        {
            const double valueAtLower = coefficient * variableLower;
            const double valueAtUpper = coefficient * variableUpper;

            if(hasLower)
                lower -= std::max(valueAtLower, valueAtUpper);

            if(hasUpper)
                upper -= std::min(valueAtLower, valueAtUpper);

            term = terms.erase(term);
            continue;
        }

        // In a row with one side, the coefficient of a variable with only one bound is changed around this bound, so
        // that the row is only relaxed. E.g., for x >= l and -c <= a <= 0, a*x = a*l + a*(x - l) >= a*l - c*(x - l). It
        // gets the smallest size that is kept if the variable can fulfill the row by becoming large, and is otherwise
        // removed.
        if(hasLower != hasUpper && hasLowerBound != hasUpperBound)
        {
            const bool isFulfilledByIncreasing = hasUpper == (coefficient < 0.0);
            const double newCoefficient
                = isFulfilledByIncreasing == hasLowerBound ? std::copysign(smallestCoefficient, coefficient) : 0.0;
            const double change = (newCoefficient - coefficient) * (hasLowerBound ? variableLower : variableUpper);

            if(hasLower)
                lower += change;
            else
                upper += change;

            if(newCoefficient == 0.0)
            {
                term = terms.erase(term);
                continue;
            }

            term->second = newCoefficient;
            ++term;
            continue;
        }

        // The row cannot be relaxed for the whole domain of the variable, and HiGHS may remove the coefficient
        ++term;
    }
}

bool MIPSolverHighs::finalizeConstraint(std::string name, double valueLHS, double valueRHS, double constant)
{
    double lowerBound = std::min(valueLHS, valueRHS) - constant;
    double upperBound = std::max(valueLHS, valueRHS) - constant;

    replaceSmallCoefficients(currentConstraintTerms, lowerBound, upperBound);

    constraintLBs.push_back(lowerBound);
    constraintUBs.push_back(upperBound);

    constraintNames.push_back(name);

    aMatrixStart.push_back(aMatrixStart.back() + static_cast<int>(currentConstraintTerms.size()));

    for(auto const& [variableIndex, coefficient] : currentConstraintTerms)
    {
        aMatrixIndex.push_back(variableIndex);
        aMatrixValue.push_back(coefficient);

        if(modelCopy)
            modelCopy->addRowLinearTerm(variableIndex, coefficient);
    }

    if(modelCopy)
        modelCopy->endRow(name, lowerBound, upperBound, 0.0);

    allowRepairOfConstraint.push_back(false);
    numberOfConstraints++;

    return (true);
}

bool MIPSolverHighs::finalizeProblem()
{
    highsModel.lp_.a_matrix_.start_ = aMatrixStart;
    highsModel.lp_.a_matrix_.index_ = aMatrixIndex;
    highsModel.lp_.a_matrix_.value_ = aMatrixValue;
    highsModel.lp_.a_matrix_.format_ = MatrixFormat::kRowwise;
    highsModel.lp_.a_matrix_.num_col_ = numberOfVariables;
    highsModel.lp_.a_matrix_.num_row_ = numberOfConstraints;

    highsModel.lp_.num_col_ = numberOfVariables;
    highsModel.lp_.col_lower_ = variableLowerBounds;
    highsModel.lp_.col_upper_ = variableUpperBounds;
    highsModel.lp_.col_names_ = variableNames;
    highsModel.lp_.integrality_ = variableTypesHighs;

    highsModel.lp_.num_row_ = numberOfConstraints;
    highsModel.lp_.row_lower_ = constraintLBs;
    highsModel.lp_.row_upper_ = constraintUBs;
    highsModel.lp_.row_names_ = constraintNames;

    highsModel.lp_.offset_ = objectiveConstant;
    highsModel.lp_.col_cost_ = variableCosts;
    highsModel.lp_.sense_ = objectiveSense;

    if(highsInstance.passModel(highsModel) == HighsStatus::kError)
        return (false);

    setSolutionLimit(1);

    return (true);
}

void MIPSolverHighs::initializeSolverSettings()
{
    highsInstance.setOptionValue("mip_rel_gap", env->settings->getSetting<double>("Termination.ObjectiveGap.Relative"));
    highsInstance.setOptionValue("mip_abs_gap", env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute"));

    // HiGHS does not only use mip_feasibility_tolerance for integrality, but as the feasibility tolerance of the rows
    // and cuts in the whole MIP solver, e.g. in the domain propagation. A larger value than its default can therefore
    // make HiGHS report a solution as optimal that is not (e.g. with RPOPwCaTC5_100, whose rows have coefficients up to
    // 1e5), so the integer tolerance is only used when it is smaller than the default.
    highsInstance.setOptionValue("mip_feasibility_tolerance",
        std::min(getToleranceForSolver(
                     "Primal.Tolerance.Integer", kMinimumMipTolerance, SHOT_DBL_MAX, "mip_feasibility_tolerance"),
            kDefaultMipTolerance));
    // Use SHOT's linear feasibility contract also for LP solves used to complete MIP starts.
    // HiGHS validates postsolve row residuals against this tolerance before its MIP search.
    highsInstance.setOptionValue("primal_feasibility_tolerance",
        getToleranceForSolver(
            "Primal.Tolerance.LinearConstraint", kMinimumKktTolerance, SHOT_DBL_MAX, "primal_feasibility_tolerance"));
    // The reduced-cost tolerance, as for the other MIP solvers
    highsInstance.setOptionValue("dual_feasibility_tolerance",
        getToleranceForSolver(
            "Dual.MIP.OptimalityTolerance", kMinimumKktTolerance, SHOT_DBL_MAX, "dual_feasibility_tolerance"));

    // Adds a user-provided node limit
    if(int nodeLimit = env->settings->getSetting<int>("Dual.MIP.NodeLimit"); nodeLimit > 0)
        highsInstance.setOptionValue("mip_max_nodes", nodeLimit);

    highsInstance.setOptionValue(
        "mip_allow_restart", env->settings->getSetting<bool>("Subsolver.Highs.MIPAllowRestart"));
    highsInstance.setOptionValue(
        "mip_detect_symmetry", env->settings->getSetting<bool>("Subsolver.Highs.MIPDetectSymmetry"));
    highsInstance.setOptionValue(
        "mip_heuristic_effort", env->settings->getSetting<double>("Subsolver.Highs.MIPHeuristicEffort"));
    highsInstance.setOptionValue(
        "mip_heuristic_run_zi_round", env->settings->getSetting<bool>("Subsolver.Highs.MIPHeuristicRunZiRound"));
    highsInstance.setOptionValue(
        "mip_heuristic_run_shifting", env->settings->getSetting<bool>("Subsolver.Highs.MIPHeuristicRunShifting"));

    // highsInstance.setOptionValue("mip_improving_solution_save", true);
    // highsInstance.setOptionValue("mip_improving_solution_file", "higssol.sol");

    std::string mipIpmSolver;

    switch(env->settings->getSetting<int>("Subsolver.Highs.MIPIPMSolver"))
    {
    case 1:
        mipIpmSolver = "ipx";
        break;
    case 2:
        mipIpmSolver = "hipo";
        break;
    default:
        mipIpmSolver = "choose";
        break;
    }

    // HiPO is only available if HiGHS has been built with it, otherwise HiGHS keeps its own choice. Only warned for the
    // main dual MIP solver, not for the other HiGHS instances used for auxiliary problems.
    if(highsInstance.setOptionValue("mip_ipm_solver", mipIpmSolver) != HighsStatus::kOk && !mipIpmSolverWarningShown
        && env->dualSolver && env->dualSolver->MIPSolver.get() == this)
    {
        env->output->outputWarning(fmt::format(
            " HiGHS cannot use the MIP IPM solver {}, so Subsolver.Highs.MIPIPMSolver is ignored.", mipIpmSolver));
        mipIpmSolverWarningShown = true;
    }

    switch(env->settings->getSetting<int>("Subsolver.Highs.Parallel"))
    {
    case 0:
        highsInstance.setOptionValue("parallel", "off");
        break;
    case 1:
        highsInstance.setOptionValue("parallel", "choose");
        break;
    case 2:
        highsInstance.setOptionValue("parallel", "on");
        break;
    default:
        highsInstance.setOptionValue("parallel", "choose");
        break;
    }

    switch(env->settings->getSetting<int>("Subsolver.Highs.Presolve"))
    {
    case 0:
        highsInstance.setOptionValue("presolve", "off");
        break;
    case 1:
        highsInstance.setOptionValue("presolve", "choose");
        break;
    case 2:
        highsInstance.setOptionValue("presolve", "on");
        break;
    default:
        highsInstance.setOptionValue("presolve", "choose");
        break;
    }

    int numberOfThreads = getNumberOfThreadsSetting();

    // The scheduler of HiGHS belongs to the thread that runs it, so an instance with its own number of threads, which
    // runs in a thread of its own, leaves the scheduler of the calling thread alone
    if(!numberOfThreadsOverride)
        prepareGlobalScheduler(numberOfThreads);

    highsInstance.setOptionValue("threads", numberOfThreads);

    // The random seed is only set when it is not left at the default of the solver
    if(int randomSeed = env->settings->getSetting<int>("Dual.MIP.RandomSeed"); randomSeed != 0)
        highsInstance.setOptionValue("random_seed", randomSeed);

    switch(env->settings->getSetting<int>("Subsolver.Highs.RunCrossover"))
    {
    case 1:
        highsInstance.setOptionValue("run_crossover", "choose");
        break;
    case 2:
        highsInstance.setOptionValue("run_crossover", "on");
        break;
    default:
        highsInstance.setOptionValue("run_crossover", "off");
        break;
    }

    highsInstance.setOptionValue("highs_debug_level", env->settings->getSetting<int>("Subsolver.Highs.DebugLevel"));

    // highsInstance.setOptionValue("simplex_strategy", 0);
    // highsInstance.setOptionValue("solver", "choose");
    // highsInstance.setOptionValue("primal_feasibility_tolerance", 1e-6);

    // highsInstance.setOptionValue("mip_report_level", 2);

    highsCallbackData.env = env;
    highsCallbackData.solver = this;
    terminationHelper = std::make_unique<HighsTerminationHelper>(env);
    highsCallbackData.terminationHandler = terminationHelper.get();

    highsInstance.setCallback(highsCallback, reinterpret_cast<void*>(&highsCallbackData));
    highsInstance.startCallback(kCallbackMipSolution);
    highsInstance.startCallback(kCallbackMipInterrupt);
    highsInstance.startCallback(kCallbackSimplexInterrupt);
    highsInstance.startCallback(kCallbackIpmInterrupt);
    highsInstance.startCallback(kCallbackLogging);
}

VectorInteger MIPSolverHighs::addLinearConstraints(const std::vector<std::map<int, double>>& elements,
    const VectorDouble& constants, const VectorString& names, bool isGreaterThan, bool allowRepair)
{
    // The rows are added in one call, since HiGHS copies the matrix of the model for every call to addRow
    VectorInteger constraintIndexes;

    if(elements.size() == 0)
        return (constraintIndexes);

    VectorInteger rowStarts;
    VectorInteger variableIndexes;
    VectorDouble coefficients;
    VectorDouble lowerBounds;
    VectorDouble upperBounds;

    rowStarts.reserve(elements.size());
    lowerBounds.reserve(elements.size());
    upperBounds.reserve(elements.size());

    auto rows = elements;

    for(size_t i = 0; i < rows.size(); i++)
    {
        lowerBounds.push_back(isGreaterThan ? -constants[i] : -highsInstance.getInfinity());
        upperBounds.push_back(isGreaterThan ? highsInstance.getInfinity() : -constants[i]);

        replaceSmallCoefficients(rows[i], lowerBounds.back(), upperBounds.back());

        rowStarts.push_back(static_cast<int>(variableIndexes.size()));

        for(auto& E : rows[i])
        {
            variableIndexes.push_back(E.first);
            coefficients.push_back(E.second);
        }
    }

    int numConstraintsBefore = highsInstance.getNumRow();

    highsInstance.addRows(static_cast<HighsInt>(elements.size()), lowerBounds.data(), upperBounds.data(),
        static_cast<HighsInt>(variableIndexes.size()), rowStarts.data(), variableIndexes.data(), coefficients.data());

    if(highsInstance.getNumRow() != numConstraintsBefore + (int)elements.size())
    {
        env->output->outputWarning("        Linear constraints not added by Highs");
        return (VectorInteger(elements.size(), -1));
    }

    constraintIndexes.reserve(elements.size());

    for(size_t i = 0; i < elements.size(); i++)
    {
        int constraintIndex = numConstraintsBefore + static_cast<int>(i);
        highsInstance.passRowName(constraintIndex, names[i]);
        allowRepairOfConstraint.push_back(allowRepair);
        constraintIndexes.push_back(constraintIndex);

        if(modelCopy)
        {
            modelCopy->setRow(constraintIndex, names[i], rows[i], isGreaterThan ? lowerBounds[i] : -SHOT_DBL_MAX,
                isGreaterThan ? SHOT_DBL_MAX : upperBounds[i]);
        }
    }

    return (constraintIndexes);
}

int MIPSolverHighs::addLinearConstraint(
    const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan, bool allowRepair)
{
    auto terms = elements;
    double lowerBound = isGreaterThan ? -constant : -highsInstance.getInfinity();
    double upperBound = isGreaterThan ? highsInstance.getInfinity() : -constant;

    replaceSmallCoefficients(terms, lowerBound, upperBound);

    VectorInteger variableIndexes;
    VectorDouble coefficients;

    int numConstraintsBefore = highsInstance.getNumRow();

    for(auto E : terms)
    {
        variableIndexes.push_back(E.first);
        coefficients.push_back(E.second);
    }

    // Adds the cutting plane
    highsInstance.addRow(lowerBound, upperBound, static_cast<HighsInt>(variableIndexes.size()), variableIndexes.data(),
        coefficients.data());

    if(highsInstance.getNumRow() > numConstraintsBefore)
    {
        highsInstance.passRowName(highsInstance.getNumRow() - 1, name);
        allowRepairOfConstraint.push_back(allowRepair);

        if(modelCopy)
        {
            modelCopy->setRow(highsInstance.getNumRow() - 1, name, terms, isGreaterThan ? lowerBound : -SHOT_DBL_MAX,
                isGreaterThan ? SHOT_DBL_MAX : upperBound);
        }
    }
    else
    {
        env->output->outputWarning("        Linear constraint not added by Highs");
        return (-1);
    }

    return (highsInstance.getNumRow() - 1);
}

bool MIPSolverHighs::addSpecialOrderedSet(
    E_SOSType /*type*/, VectorInteger /*variableIndexes*/, VectorDouble /*variableWeights*/)
{
    env->output->outputError(" Special ordered sets are not supported by SHOT's HiGHS interface.");
    return (false);
}

void MIPSolverHighs::activateDiscreteVariables(bool activate)
{
    assert(variableTypes.size() == variableTypesHighs.size());

    if(activate)
    {
        env->output->outputDebug("        Activating MIP strategy");

        for(int i = 0; i < numberOfVariables; i++)
        {
            if(variableTypes.at(i) == E_VariableType::Integer || variableTypes.at(i) == E_VariableType::Binary)
            {
                this->variableTypesHighs.at(i) = HighsVarType::kInteger;
            }
            else if(variableTypes.at(i) == E_VariableType::Semicontinuous)
            {
                // Restore kSemiContinuous type and the original semicontinuous lower bound
                this->variableTypesHighs.at(i) = HighsVarType::kSemiContinuous;
                highsInstance.changeColBounds(i, variableLowerBounds.at(i), variableUpperBounds.at(i));
            }
            else if(variableTypes.at(i) == E_VariableType::Semiinteger)
            {
                // Restore kSemiInteger type and the original semiinteger lower bound
                this->variableTypesHighs.at(i) = HighsVarType::kSemiInteger;
                highsInstance.changeColBounds(i, variableLowerBounds.at(i), variableUpperBounds.at(i));
            }
        }

        // The types are changed in one call, since HiGHS invalidates its solver data for every call, which takes
        // long for a problem with many variables
        if(numberOfVariables > 0)
            highsInstance.changeColsIntegrality(0, numberOfVariables - 1, variableTypesHighs.data());

        discreteVariablesActivated = true;
    }
    else
    {
        env->output->outputDebug("        Activating LP strategy");
        for(int i = 0; i < numberOfVariables; i++)
        {
            if(variableTypes.at(i) == E_VariableType::Integer || variableTypes.at(i) == E_VariableType::Binary)
            {
                this->variableTypesHighs.at(i) = HighsVarType::kContinuous;
            }
            else if(variableTypes.at(i) == E_VariableType::Semicontinuous
                || variableTypes.at(i) == E_VariableType::Semiinteger)
            {
                // x=0 must be feasible, so reset lower bound to 0
                this->variableTypesHighs.at(i) = HighsVarType::kContinuous;
                highsInstance.changeColBounds(i, 0.0, variableUpperBounds.at(i));
            }
        }

        // The types are changed in one call, since HiGHS invalidates its solver data for every call, which takes
        // long for a problem with many variables
        if(numberOfVariables > 0)
            highsInstance.changeColsIntegrality(0, numberOfVariables - 1, variableTypesHighs.data());

        discreteVariablesActivated = false;
    }
}

// Whether HiGHS ran into trouble instead of solving the problem: it leaves the status unset when it gives up
// inside the simplex, e.g. when the ratio test fails on excessive dual values
bool MIPSolverHighs::isFailedSolve(HighsModelStatus modelStatus)
{
    return (modelStatus == HighsModelStatus::kUnknown || modelStatus == HighsModelStatus::kSolveError
        || modelStatus == HighsModelStatus::kNotset);
}

E_ProblemSolutionStatus MIPSolverHighs::getSolutionStatus()
{
    if(interruptedByTimeLimit)
        return E_ProblemSolutionStatus::TimeLimit;
    if(unsafeIntegerDomainWithoutPresolve)
        return E_ProblemSolutionStatus::Numeric;

    E_ProblemSolutionStatus MIPSolutionStatus;

    auto modelStatus = highsInstance.getModelStatus();

    if(modelStatus == HighsModelStatus::kOptimal)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Optimal;
    }
    else if(modelStatus == HighsModelStatus::kInfeasible)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Infeasible;
    }
    else if(modelStatus == HighsModelStatus::kUnbounded || modelStatus == HighsModelStatus::kUnboundedOrInfeasible)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
    }
    else if(modelStatus == HighsModelStatus::kObjectiveBound)
    {
        // The dual simplex method ends an LP problem when its bound passes the cutoff, so there is no solution better
        // than the cutoff, which is what a MIP problem being infeasible with the cutoff means as well
        MIPSolutionStatus = E_ProblemSolutionStatus::Infeasible;
    }
    else if(modelStatus == HighsModelStatus::kObjectiveTarget)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::CutOff;
    }
    else if(modelStatus == HighsModelStatus::kTimeLimit)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::TimeLimit;
    }
    else if(modelStatus == HighsModelStatus::kIterationLimit)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::IterationLimit;
    }
    else if(modelStatus == HighsModelStatus::kSolutionLimit)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::SolutionLimit;
    }
    else if(isFailedSolve(modelStatus))
    {
        // HiGHS ends without a status, or with a solve error, when it runs into numerical trouble, and solveProblem
        // has then already tried to solve again from a clean state. The iteration has no solution to generate cuts
        // in, but this is a numerical issue and not an error of the solver.
        MIPSolutionStatus = E_ProblemSolutionStatus::Numeric;
        env->output->outputWarning(fmt::format(
            "        The MIP solver did not return a solution (HiGHS returned status {}), which is treated as a "
            "numerical issue.",
            static_cast<int>(modelStatus)));
    }
    else if(modelStatus == HighsModelStatus::kInterrupt)
    {
        // HiGHS only reports that it was interrupted, so the cause recorded by the callback decides the status
        if(!interruptedByTermination && interruptedBySolutionLimit)
            MIPSolutionStatus = E_ProblemSolutionStatus::SolutionLimit;
        else
            MIPSolutionStatus = E_ProblemSolutionStatus::Abort;
    }
    else
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
        env->output->outputError(fmt::format(
            "        MIP solver return status unknown (HiGHS returned status {}).", static_cast<int>(modelStatus)));
    }

    return (MIPSolutionStatus);
}

E_ProblemSolutionStatus MIPSolverHighs::solveLPProblemWithDualSimplex()
{
    if(highsInstance.getLp().isMip())
        return (E_ProblemSolutionStatus::Error);

    // The basis is cleared, since the dual simplex otherwise ends at the same optimal basis with the same dual values
    highsInstance.clearSolver();
    highsInstance.setOptionValue("simplex_strategy", kSimplexStrategyDual);

    auto status = solveProblem();

    highsInstance.setOptionValue("simplex_strategy", kSimplexStrategyPrimal);
    return (status);
}

E_ProblemSolutionStatus MIPSolverHighs::solveProblem()
{
    E_ProblemSolutionStatus MIPSolutionStatus;
    cachedSolutionHasChanged = true;
    currentSolutions.clear();

    interruptedBySolutionLimit = false;
    interruptedByTermination = false;
    interruptedByTimeLimit = false;
    unsafeIntegerDomainWithoutPresolve = false;
    numberOfPartialMIPStartSolutions = 0;

    // Created with the solver settings
    if(terminationHelper)
        terminationHelper->isForMainDualMIPSolver = isMainDualMIPSolver();

    highsCallbackData.solveStarted = std::chrono::steady_clock::now();
    highsInstance.getOptionValue("time_limit", highsCallbackData.timeLimit);

    for(auto& I : variableBoundsToRestore)
        highsInstance.changeColBounds(I, variableLowerBounds[I], variableUpperBounds[I]);

    variableBoundsToRestore.clear();

    highsReturnStatus = runSolver();

    // HiGHS gives no status, or a solve error, when it runs into numerical trouble, which it does e.g. when a warm
    // started simplex does not converge on a badly scaled problem. Solving again from a clean state, which lets it
    // presolve and factorize from scratch, often succeeds.
    if(isFailedSolve(highsInstance.getModelStatus()) && !unsafeIntegerDomainWithoutPresolve && !interruptedByTimeLimit)
    {
        env->output->outputDebug("        The MIP solver did not return a solution, solving again from a clean state.");
        highsInstance.clearSolver();
        highsReturnStatus = runSolver();
    }

    // HiGHS also changes the status of a MIP problem it has solved to a solve error if the solution violates a row by
    // more than the feasibility tolerance when it is transformed back from the presolved problem, and it then gives
    // neither the solution nor the bound. When this happens to every solution found, it instead reports a feasible MIP
    // problem as infeasible. This is not affected by the state of the solver, but solving without presolve gives a
    // solution of the problem as it was given.
    std::string presolve;
    highsInstance.getOptionValue("presolve", presolve);

    if(presolve != "off"
        && (highsInstance.getModelStatus() == HighsModelStatus::kSolveError
            || (highsInstance.getModelStatus() == HighsModelStatus::kInfeasible && highsInstance.getLp().isMip())))
    {
        env->output->outputDebug(fmt::format("        The MIP solver returned the status {}, solving again without "
                                             "presolve.",
            highsInstance.modelStatusToString(highsInstance.getModelStatus())));

        highsInstance.setOptionValue("presolve", "off");
        currentSolutions.clear();
        highsInstance.clearSolver();
        highsReturnStatus = runSolver();
        highsInstance.setOptionValue("presolve", presolve);
    }

    if(highsInstance.getModelStatus() == HighsModelStatus::kInfeasible && highsInstance.getLp().isMip())
        confirmInfeasibilityWithScaledBounds();

    MIPSolutionStatus = getSolutionStatus();

    partialMIPStartIndexes.clear();
    partialMIPStartValues.clear();

    // The solutions of a MIP problem are collected in the callback, but HiGHS does not report a solution there that it
    // has not found itself. E.g. when presolve shows that no solution is better than the cutoff, HiGHS returns the MIP
    // start, which is the primal solution, as optimal solution. Without it, the iteration would have no solution.
    if(isProblemDiscrete && getDiscreteVariableStatus() && currentSolutions.empty()
        && (MIPSolutionStatus == E_ProblemSolutionStatus::Optimal
            || MIPSolutionStatus == E_ProblemSolutionStatus::Feasible)
        && highsInstance.getSolution().value_valid)
    {
        SolutionPoint solution;
        solution.point = highsInstance.getSolution().col_value;

        if(isMainDualMIPSolver())
            solution.point.resize(env->reformulatedProblem->properties.numberOfVariables);
        solution.objectiveValue = highsInstance.getInfo().objective_function_value;
        solution.hashValue = Utilities::calculateHash(solution.point);
        currentSolutions.push_back(solution);

        env->output->outputDebug("        Using the solution returned by the MIP solver, which was not reported in "
                                 "the callback.");
    }

    // An unbounded exact dual problem means that the problem is unbounded, so no point is needed
    if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded
        && (!isMainDualMIPSolver()
            || (env->results->getNumberOfIterations() > 0 && env->dualSolver->isDualProblemExact())))
    {
        MIPSolutionStatus = resolveInfeasibleOrUnbounded(MIPSolutionStatus);
    }
    // To find a feasible point for an unbounded dual problem and not when solving the minimax-problem
    else if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded && isMainDualMIPSolver()
        && env->results->getNumberOfIterations() > 0)
    {
        bool problemUpdated = false;

        auto objectiveClass = env->reformulatedProblem->objectiveFunction->properties.classification;
        if((objectiveClass == E_ObjectiveFunctionClassification::Linear
               || objectiveClass == E_ObjectiveFunctionClassification::Quadratic)
            && (env->reformulatedProblem->objectiveFunction->isUnbounded() || hasUnboundedObjectiveVariableInSolver()))
        {
            for(auto& V : env->reformulatedProblem->allVariables)
            {
                if(!V->properties.inObjectiveFunction)
                    continue;

                if(V->isUnbounded() || isVariableUnboundedInSolver(V->getIndex()))
                {
                    // Temporarily bound the variable, keeping the objective so that the point found is in the
                    // direction of improvement
                    // The primal solution only contains the variables of the original problem
                    double center = (V->getIndex() < (int)env->results->primalSolution.size())
                        ? env->results->primalSolution[V->getIndex()]
                        : 0.0;

                    auto bounds = getTemporaryBoundsForUnboundedVariable(
                        variableLowerBounds[V->getIndex()], variableUpperBounds[V->getIndex()], center);
                    highsInstance.changeColBounds(V->getIndex(), bounds.first, bounds.second);
                    variableBoundsToRestore.push_back(V->getIndex());
                    problemUpdated = true;
                }
            }
        }
        else if(env->reformulatedProblem->objectiveFunction->properties.classification
                >= E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear
            && hasDualAuxiliaryObjectiveVariable())
        {
            // The auxiliary variable in the dual problem is unbounded. It is temporarily given finite bounds, since
            // HiGHS' infinity is inf, and bounds from 1e20 are treated as infinite anyway
            int objectiveVariableIndex = getDualAuxiliaryObjectiveVariableIndex();
            highsInstance.changeColBounds(objectiveVariableIndex,
                std::max(variableLowerBounds[objectiveVariableIndex], -1e9),
                std::min(variableUpperBounds[objectiveVariableIndex], 1e9));
            variableBoundsToRestore.push_back(objectiveVariableIndex);
            problemUpdated = true;
        }

        if(problemUpdated)
        {
            currentSolutions.clear();
            highsReturnStatus = runSolver();
            MIPSolutionStatus = getSolutionStatus();

            // The point is only feasible since the problem has been changed
            if(MIPSolutionStatus == E_ProblemSolutionStatus::Optimal)
                MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;

            if(env->results->iterations.size() > 0) // Might not have iterations if we are using the minimax solver
                env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = true;
        }
    }

    return (MIPSolutionStatus);
}

HighsStatus MIPSolverHighs::runSolver()
{
    int numberOfThreads = 0;
    highsInstance.getOptionValue("threads", numberOfThreads);
    prepareGlobalScheduler(numberOfThreads);

    double remainingTime = highsCallbackData.timeLimit
        - std::chrono::duration<double>(std::chrono::steady_clock::now() - highsCallbackData.solveStarted).count();

    if(remainingTime <= 0.0)
    {
        // Clear stale solutions and bounds from the preceding attempt before returning without another solve.
        highsInstance.clearSolver();
        currentSolutions.clear();
        interruptedByTimeLimit = true;
        return HighsStatus::kOk;
    }

    std::string presolve;
    highsInstance.getOptionValue("presolve", presolve);
    if(presolve == "off")
    {
        auto& lp = highsInstance.getLp();
        // HiGHS 1.15.1 root reduced-cost probing computes (range + 1023) in HighsInt and increments integral
        // bounds in the same type. Overflow can cause a loop with no interrupt callbacks or time-limit checks.
        const long double limit = std::numeric_limits<HighsInt>::max();
        for(size_t i = 0; i < lp.integrality_.size(); ++i)
        {
            if(lp.integrality_[i] == HighsVarType::kContinuous || lp.integrality_[i] == HighsVarType::kSemiContinuous)
                continue;
            long double lower = lp.col_lower_[i];
            long double upper = lp.col_upper_[i];
            if(lower == upper)
                continue;
            long double range = upper - lower;
            // The probing routine takes between 32 and 1024 steps, including one increment beyond its last bound.
            long double maxStep = std::max(1.0L, std::ceil(range / 32.0L));
            if(lower - maxStep <= -limit || upper + maxStep >= limit || range + 1024 >= limit)
            {
                env->output->outputWarning("        HiGHS solve without presolve skipped: an integer domain risks "
                                           "overflow in reduced-cost probing. Returning a numerical status.");
                highsInstance.clearSolver();
                currentSolutions.clear();
                unsafeIntegerDomainWithoutPresolve = true;
                return HighsStatus::kOk;
            }
        }
    }

    double originalLimit;
    highsInstance.getOptionValue("time_limit", originalLimit);
    highsInstance.setOptionValue("time_limit", remainingTime);

    // HiGHS compares the time limit of an LP with the run time accumulated over all solves of the instance, so
    // without zeroing its clocks an LP returns at once with a time limit status after earlier solves have used up
    // the remaining time. MIP solves use a timer of their own.
    highsInstance.zeroAllClocks();
    auto status = highsInstance.run();
    highsInstance.setOptionValue("time_limit", originalLimit);
    return status;
}

void MIPSolverHighs::confirmInfeasibilityWithScaledBounds()
{
    // The rounding errors in a row with variables of this size are close to the feasibility tolerance
    const double veryLargeBound = 1e9;
    const double largestScaledBound = 1e6;

    const auto& lp = highsInstance.getLp();
    double largestBound = 0.0;

    for(size_t i = 0; i < lp.integrality_.size(); i++)
    {
        // HiGHS does not scale the bounds of discrete variables
        if(lp.integrality_[i] != HighsVarType::kContinuous)
            continue;

        for(double bound : { lp.col_lower_[i], lp.col_upper_[i] })
        {
            if(std::abs(bound) < kHighsInf)
                largestBound = std::max(largestBound, std::abs(bound));
        }
    }

    if(largestBound < veryLargeBound)
        return;

    double feasibilityTolerance;
    highsInstance.getOptionValue("mip_feasibility_tolerance", feasibilityTolerance);

    // HiGHS multiplies the bounds and the objective function with two to the power of the option. The interval of a
    // variable between zero and one can then become smaller than the feasibility tolerance, and HiGHS can report a
    // feasible problem as infeasible also for this reason, so a value of one is kept well above the tolerance.
    const double smallestScale = std::min(1.0, 100.0 * feasibilityTolerance);
    const int boundScale
        = static_cast<int>(std::ceil(std::log2(std::max(largestScaledBound / largestBound, smallestScale))));

    env->output->outputDebug(fmt::format("        The MIP solver reports infeasibility for a problem with bounds of up "
                                         "to {:.1e}, solving again with the bounds scaled.",
        largestBound));

    double objectiveBound;
    double absoluteGap;
    highsInstance.getOptionValue("objective_bound", objectiveBound);
    highsInstance.getOptionValue("mip_abs_gap", absoluteGap);

    // HiGHS does not scale these options. The cutoff is not needed to confirm the infeasibility.
    highsInstance.setOptionValue("objective_bound", kHighsInf);
    highsInstance.setOptionValue("mip_abs_gap", std::ldexp(absoluteGap, boundScale));
    highsInstance.setOptionValue("user_bound_scale", boundScale);

    // The solutions given in the callback are scaled, but not the one HiGHS returns, which is used instead
    highsInstance.stopCallback(kCallbackMipSolution);
    currentSolutions.clear();
    highsInstance.clearSolver();
    highsReturnStatus = runSolver();
    highsInstance.startCallback(kCallbackMipSolution);

    highsInstance.setOptionValue("user_bound_scale", 0);
    highsInstance.setOptionValue("mip_abs_gap", absoluteGap);
    highsInstance.setOptionValue("objective_bound", objectiveBound);
}

E_ProblemSolutionStatus MIPSolverHighs::resolveInfeasibleOrUnbounded(E_ProblemSolutionStatus status)
{
    if(highsInstance.getModelStatus() != HighsModelStatus::kUnboundedOrInfeasible)
        return (status);

    // An unbounded root LP does not establish integer feasibility. Check that separately before disabling
    // presolve, which can be unsafe for unbounded integer domains in HiGHS's reduced-cost probing.
    if(highsInstance.getLp().isMip())
    {
        auto model = highsInstance.getModel();
        std::fill(model.lp_.col_cost_.begin(), model.lp_.col_cost_.end(), 0.0);
        model.lp_.offset_ = 0.0;
        model.lp_.sense_ = ObjSense::kMinimize;

        Highs feasibilityModel;
        feasibilityModel.passOptions(highsInstance.getOptions());
        feasibilityModel.setOptionValue("output_flag", false);
        feasibilityModel.passModel(model);
        feasibilityModel.setOptionValue("presolve", "on");
        feasibilityModel.setOptionValue("objective_bound", kHighsInf);
        feasibilityModel.setOptionValue("objective_target", -kHighsInf);
        feasibilityModel.setOptionValue("time_limit",
            std::max(0.0,
                highsCallbackData.timeLimit
                    - std::chrono::duration<double>(std::chrono::steady_clock::now() - highsCallbackData.solveStarted)
                        .count()));
        feasibilityModel.setCallback(highsCallback, reinterpret_cast<void*>(&highsCallbackData));
        feasibilityModel.startCallback(kCallbackMipInterrupt);
        feasibilityModel.startCallback(kCallbackSimplexInterrupt);
        feasibilityModel.startCallback(kCallbackIpmInterrupt);
        feasibilityModel.run();

        if(feasibilityModel.getModelStatus() == HighsModelStatus::kOptimal)
            return E_ProblemSolutionStatus::Unbounded;

        if(feasibilityModel.getModelStatus() == HighsModelStatus::kInfeasible)
            return E_ProblemSolutionStatus::Infeasible;

        if(interruptedByTermination)
            return E_ProblemSolutionStatus::Abort;

        if(interruptedByTimeLimit || feasibilityModel.getModelStatus() == HighsModelStatus::kTimeLimit)
            return E_ProblemSolutionStatus::TimeLimit;
    }

    std::string presolve;
    highsInstance.getOptionValue("presolve", presolve);

    highsInstance.setOptionValue("presolve", "off");
    highsReturnStatus = runSolver();
    status = getSolutionStatus();
    highsInstance.setOptionValue("presolve", presolve);

    return (status);
}

bool MIPSolverHighs::repairInfeasibility()
{
    if(env->dualSolver->generatedHyperplanes.size() == 0)
        return (false);

    try
    {
        int numOrigConstraints = env->reformulatedProblem->properties.numberOfLinearConstraints;
        int numCurrConstraints = highsInstance.getNumRow();

        // The cuts that may be relaxed, with decreasing penalties for newer cuts
        VectorInteger repairConstraints;
        VectorDouble penalties;

        for(int i = numOrigConstraints; i < numCurrConstraints; i++)
        {
            if(allowRepairOfConstraint[i])
            {
                repairConstraints.push_back(i);
                penalties.push_back(1.0 / (static_cast<double>(i - numOrigConstraints) + 1.0));
            }
        }

        if(repairConstraints.empty())
        {
            env->output->outputDebug("        No constraints available for repair.");
            return (false);
        }

        // The relaxation is a copy of the problem where each finite side of a repairable row has a nonnegative slack,
        // and the penalized slacks are minimized. HiGHS's own feasibility relaxation is not used, since it gives no
        // solution when it reaches the time limit, although any feasible solution of the relaxation repairs the
        // problem. The options, e.g., the time limit of the repair (Dual.MIP.InfeasibilityRepair.TimeLimit), the number
        // of threads and the tolerances, are copied as well
        HighsModel relaxationModel = highsInstance.getModel();
        relaxationModel.lp_.sense_ = ObjSense::kMinimize;
        relaxationModel.lp_.offset_ = 0.0;
        std::fill(relaxationModel.lp_.col_cost_.begin(), relaxationModel.lp_.col_cost_.end(), 0.0);
        relaxationModel.hessian_.clear();

        Highs relaxation;
        relaxation.passOptions(highsInstance.getOptions());
        relaxation.setOptionValue("output_flag", false);
        // The cutoff is on the objective of the problem, not on the violations
        relaxation.setOptionValue("objective_bound", kHighsInf);
        relaxation.setOptionValue("objective_target", -kHighsInf);
        relaxation.passModel(relaxationModel);

        double infinity = relaxation.getInfinity();
        const auto& rowLower = relaxationModel.lp_.row_lower_;
        const auto& rowUpper = relaxationModel.lp_.row_upper_;

        // The row and side (true for the lower side) of each slack, which raises the activity of the row for its lower
        // side and lowers it for its upper side
        std::vector<std::pair<int, bool>> slackRows;
        VectorDouble slackCosts;
        VectorInteger slackStarts;
        VectorInteger slackIndexes;
        VectorDouble slackCoefficients;

        for(size_t i = 0; i < repairConstraints.size(); i++)
        {
            int row = repairConstraints[i];

            for(bool isLowerSide : { true, false })
            {
                double side = isLowerSide ? rowLower[row] : rowUpper[row];

                if(std::abs(side) >= infinity)
                    continue;

                slackRows.emplace_back(row, isLowerSide);
                slackCosts.push_back(penalties[i]);
                slackStarts.push_back(static_cast<int>(slackIndexes.size()));
                slackIndexes.push_back(row);
                slackCoefficients.push_back(isLowerSide ? 1.0 : -1.0);
            }
        }

        if(slackRows.empty())
        {
            env->output->outputDebug("        No constraints available for repair.");
            return (false);
        }

        int numberOfColumns = relaxation.getNumCol();
        int numberOfSlacks = static_cast<int>(slackRows.size());
        VectorDouble slackLower(numberOfSlacks, 0.0);
        VectorDouble slackUpper(numberOfSlacks, infinity);

        relaxation.addCols(numberOfSlacks, slackCosts.data(), slackLower.data(), slackUpper.data(),
            static_cast<HighsInt>(slackIndexes.size()), slackStarts.data(), slackIndexes.data(),
            slackCoefficients.data());

        if(relaxationModel.lp_.isMip())
        {
            std::vector<HighsVarType> slackTypes(numberOfSlacks, HighsVarType::kContinuous);
            relaxation.changeColsIntegrality(numberOfColumns, numberOfColumns + numberOfSlacks - 1, slackTypes.data());
        }

        // Saves the relaxation weights and the relaxation to files
        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            VectorString constraints(repairConstraints.size());

            for(size_t i = 0; i < repairConstraints.size(); i++)
                highsInstance.getRowName(repairConstraints[i], constraints[i]);

            auto filename
                = fmt::format("{}/dualiter{}_infeasrelax", env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1);

            Utilities::saveVariablePointVectorToFile(penalties, constraints, filename + "weights.txt");

            try
            {
                relaxation.writeModel(filename + ".lp");
                relaxation.writeModel(filename + ".mps");
            }
            catch(std::exception& e)
            {
                env->output->outputError("        Error when saving relaxed infeasibility model to file", e.what());
            }
        }

        double repairTimeLimit = 0.0;
        relaxation.getOptionValue("time_limit", repairTimeLimit);

        std::string presolve;
        relaxation.getOptionValue("presolve", presolve);

        // HiGHS's presolve can make the relaxation look infeasible, or reject every solution, when its solutions
        // violate a row by more than the feasibility tolerance in the problem that was given, e.g., with many big-M
        // rows of integer cuts. The relaxation is then solved again without presolve in the time that is left, so the
        // first solve with presolve gets at most half the time
        bool canSolveWithoutPresolve = presolve != "off";

        if(canSolveWithoutPresolve)
            relaxation.setOptionValue("time_limit", 0.5 * repairTimeLimit);

        auto solveRelaxation = [&](bool withPresolve)
        {
            relaxation.zeroAllClocks();
            relaxation.run();

            env->output->outputDebug(fmt::format("        Infeasibility repair {} presolve: {}, {} in {:.2f} s.",
                withPresolve ? "with" : "without", relaxation.modelStatusToString(relaxation.getModelStatus()),
                relaxation.getInfo().primal_solution_status == kSolutionStatusFeasible ? "with a solution"
                                                                                       : "without a solution",
                relaxation.getRunTime()));

            return (relaxation.getInfo().primal_solution_status == kSolutionStatusFeasible);
        };

        bool hasSolution = solveRelaxation(presolve != "off");

        if(!hasSolution && canSolveWithoutPresolve)
        {
            double timeLeft = repairTimeLimit - relaxation.getRunTime();

            if(timeLeft > 0.0)
            {
                relaxation.setOptionValue("presolve", "off");
                relaxation.setOptionValue("time_limit", timeLeft);
                relaxation.clearSolver();
                hasSolution = solveRelaxation(false);
            }
        }

        if(!hasSolution)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");
            return (false);
        }

        // Relaxes each row by one and a half times its slack
        auto columnValues = relaxation.getSolution().col_value;
        int numRepairs = 0;

        for(int i = 0; i < numberOfSlacks; i++)
        {
            double slackValue = columnValues[numberOfColumns + i];

            if(slackValue <= 1e-6)
                continue;

            auto [row, isLowerSide] = slackRows[i];

            std::string rowName;
            highsInstance.getRowName(row, rowName);

            if(isLowerSide)
            {
                double newLower = rowLower[row] - 1.5 * slackValue;
                highsInstance.changeRowBounds(row, newLower, highsInstance.getLp().row_upper_[row]);

                if(modelCopy)
                    modelCopy->setRowLowerBound(row, newLower);

                env->output->outputDebug("        Constraint: " + rowName
                    + " repaired with infeasibility = " + std::to_string(-1.5 * slackValue));
            }
            else
            {
                double newUpper = rowUpper[row] + 1.5 * slackValue;
                highsInstance.changeRowBounds(row, highsInstance.getLp().row_lower_[row], newUpper);

                if(modelCopy)
                    modelCopy->setRowUpperBound(row, newUpper);

                env->output->outputDebug("        Constraint: " + rowName
                    + " repaired with infeasibility = " + std::to_string(1.5 * slackValue));
            }

            numRepairs++;
        }

        env->results->getCurrentIteration()->numberOfInfeasibilityRepairedConstraints = numRepairs;

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename
                = fmt::format("{}/dualiter{}_repaired", env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1);

            writeProblemToDebugFiles(filename);
        }

        if(numRepairs == 0)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");
            return (false);
        }

        env->output->outputDebug("        Number of constraints modified: " + std::to_string(numRepairs));

        return (true);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when trying to repair infeasibility", e.what());
    }

    return (false);
}

int MIPSolverHighs::increaseSolutionLimit(int increment)
{
    this->solutionLimit += increment;

    return (static_cast<int>(std::min<long>(this->solutionLimit, std::numeric_limits<int>::max())));
}

void MIPSolverHighs::setSolutionLimit(long int limit)
{
    if(limit > kHighsIInf)
    {
        this->solutionLimit = kHighsIInf;
    }
    else
    {
        this->solutionLimit = limit;
    }
}

int MIPSolverHighs::getSolutionLimit()
{
    return (static_cast<int>(std::min<long>(this->solutionLimit, std::numeric_limits<int>::max())));
}

void MIPSolverHighs::setTimeLimit(double seconds)
{
    // HiGHS only accepts nonnegative time limits, and rejecting the value leaves the previous one, e.g. the default
    // of no limit at all, so the problem would then be solved without a time limit. The other solvers do the same
    // with a nonpositive limit.
    highsInstance.setOptionValue("time_limit", seconds > 0 ? seconds : 0.00001);
}

void MIPSolverHighs::setCutOff(double cutOff)
{
    if(cutOff == SHOT_DBL_MAX || cutOff == SHOT_DBL_MIN)
        return;

    // Before HiGHS 1.16.1, the bound is on the objective HiGHS minimizes, which has its signs changed when the problem
    // is maximized. From 1.16.1 on, it is on the objective of the problem, and HiGHS changes its sign itself, so a
    // changed sign would cut off the optimum of a maximized LP. The MIP solver of 1.16.1 does not use the bound. The
    // version is that of the library loaded, which can be another than the headers' for a shared external HiGHS. The
    // cutoff given already includes the tolerance Dual.MIP.CutOff.Tolerance
    const bool isBoundOnProblemObjective = highsVersionMajor() > 1
        || (highsVersionMajor() == 1
            && (highsVersionMinor() > 16 || (highsVersionMinor() == 16 && highsVersionPatch() >= 1)));
    highsInstance.setOptionValue(
        "objective_bound", isMinimizationProblem || isBoundOnProblemObjective ? cutOff : -cutOff);

    env->output->outputDebug(fmt::format(
        "        Setting cutoff value to {} for {}.", cutOff, isMinimizationProblem ? "minimization" : "maximization"));
}

void MIPSolverHighs::setCutOffAsConstraint(double cutOff)
{
    if(cutOff == SHOT_DBL_MAX || cutOff == SHOT_DBL_MIN)
        return;

    if(!cutOffConstraintDefined)
    {
        VectorInteger variableIndexes;
        VectorDouble coefficients;

        for(size_t i = 0; i < variableCosts.size(); i++)
        {
            if(variableCosts[i] != 0.0)
            {
                variableIndexes.push_back(static_cast<int>(i));
                coefficients.push_back(variableCosts[i]);
            }
        }

        if(isMinimizationProblem)
        {
            highsInstance.addRow(-highsInstance.getInfinity(), (cutOff - this->objectiveConstant),
                static_cast<HighsInt>(variableIndexes.size()), variableIndexes.data(), coefficients.data());
            env->output->outputDebug(
                "        Setting cutoff constraint to " + Utilities::toString(cutOff) + " for minimization.");
        }
        else
        {
            highsInstance.addRow(cutOff - this->objectiveConstant, highsInstance.getInfinity(),
                static_cast<HighsInt>(variableIndexes.size()), variableIndexes.data(), coefficients.data());
            env->output->outputDebug(
                "        Setting cutoff constraint value to " + Utilities::toString(cutOff) + " for maximization.");
        }

        allowRepairOfConstraint.push_back(false);

        cutOffConstraintDefined = true;
        cutOffConstraintIndex = highsInstance.getNumRow() - 1;
        highsInstance.passRowName(cutOffConstraintIndex, "CUTOFF_C");

        if(modelCopy)
            modelCopy->setCutOffRow(cutOffConstraintIndex, isMinimizationProblem, cutOff);
    }
    else
    {
        if(isMinimizationProblem)
        {
            highsInstance.changeRowBounds(
                cutOffConstraintIndex, -highsInstance.getInfinity(), cutOff - this->objectiveConstant);
            env->output->outputDebug(
                "        Setting cutoff constraint value to " + Utilities::toString(cutOff) + " for minimization.");
        }
        else
        {
            highsInstance.changeRowBounds(
                cutOffConstraintIndex, cutOff - this->objectiveConstant, highsInstance.getInfinity());
            env->output->outputDebug(
                "        Setting cutoff constraint value to " + Utilities::toString(cutOff) + " for maximization.");
        }

        if(modelCopy)
            modelCopy->setCutOffRowValue(cutOffConstraintIndex, isMinimizationProblem, cutOff);
    }

    return;
}

void MIPSolverHighs::addMIPStart(VectorDouble point)
{
    assert(point.size() == static_cast<size_t>(this->numberOfVariables - numberOfIntegerCutVariables));

    if(!partialMIPStartIndexes.empty())
    {
        env->output->outputDebug("        MIP start not added in Highs, since it keeps only the partial start.");
        return;
    }

    // Clamp to the live column bounds: a warm-start value that is (even marginally) outside a variable's current
    // bound, e.g. due to a bound having been tightened since this point was found, is rejected by HiGHS's own
    // internal consistency check (an assert in debug builds of HiGHS) rather than just being treated as infeasible.
    const auto& colLower = highsInstance.getLp().col_lower_;
    const auto& colUpper = highsInstance.getLp().col_upper_;

    for(size_t i = 0; i < point.size() && i < colLower.size(); i++)
    {
        if(point[i] < colLower[i])
            point[i] = colLower[i];
        else if(point[i] > colUpper[i])
            point[i] = colUpper[i];
    }

    std::vector<HighsInt> indices(point.size());
    for(HighsInt i = 0; i < static_cast<HighsInt>(point.size()); i++)
        indices[i] = i;

    auto return_status = highsInstance.setSolution(static_cast<HighsInt>(point.size()), indices.data(), point.data());

    if(return_status != HighsStatus::kOk)
        env->output->outputDebug("        Could not add MIP start in Highs.");
}

void MIPSolverHighs::addPartialMIPStart(VectorInteger variableIndexes, VectorDouble variableValues)
{
    assert(variableIndexes.size() == variableValues.size());

    // Clamped to the live column bounds, as in addMIPStart
    const auto& colLower = highsInstance.getLp().col_lower_;
    const auto& colUpper = highsInstance.getLp().col_upper_;

    std::vector<HighsInt> indices(variableIndexes.begin(), variableIndexes.end());

    for(size_t i = 0; i < variableValues.size(); i++)
        variableValues[i] = std::clamp(variableValues[i], colLower[indices[i]], colUpper[indices[i]]);

    // Before the solve, HiGHS fixes the discrete variables to these values and solves the LP for the others
    auto return_status
        = highsInstance.setSolution(static_cast<HighsInt>(indices.size()), indices.data(), variableValues.data());

    if(return_status == HighsStatus::kError)
    {
        env->output->outputDebug("        Could not add partial MIP start in Highs.");
        return;
    }

    partialMIPStartIndexes = variableIndexes;
    partialMIPStartValues = variableValues;
    env->output->outputDebug("        Added partial MIP starting point.");
}

bool MIPSolverHighs::isPartialMIPStart(const VectorDouble& point)
{
    if(partialMIPStartIndexes.empty())
        return (false);

    for(size_t i = 0; i < partialMIPStartIndexes.size(); i++)
    {
        if(std::abs(point.at(partialMIPStartIndexes[i]) - partialMIPStartValues[i]) > 0.5)
            return (false);
    }

    return (true);
}

void MIPSolverHighs::writeProblemToFile(std::string filename)
{
    // HiGHS does not check whether the file could be opened, and crashes if it cannot
    if(std::ofstream file(filename); !file)
    {
        env->output->outputError("        Could not open the file " + filename + " to save the model in HiGHS");
        return;
    }

    try
    {
        highsInstance.writeModel(filename.c_str());
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when saving model to file in HiGHS", e.what());
    }
}

double MIPSolverHighs::getObjectiveValue(int solIdx)
{
    double objectiveValue;
    bool isMIP = getDiscreteVariableStatus();

    if(isProblemDiscrete && isMIP)
    {
        objectiveValue = currentSolutions.at(solIdx).objectiveValue;
    }
    else
    {
        objectiveValue = highsInstance.getInfo().objective_function_value;
    }

    return (objectiveValue);
}

void MIPSolverHighs::deleteMIPStarts()
{
    // TODO: not yet implemented

    MIPStart.clear();
}

bool MIPSolverHighs::createIntegerCut(IntegerCut& integerCut)
{
    // Not necessarily all discrete variables in the reformulated problem: e.g. an NLP-sourced cut built against the
    // original problem (Primal.FixedInteger.SourceProblem = OriginalProblem) only lists the original
    // problem's discrete variables, while reformulation may have added auxiliary discrete variables.
    assert(integerCut.variableValues.size() == integerCut.variableIndexes.size());
    bool allowIntegerCutRepair = env->settings->getSetting<bool>("Dual.MIP.InfeasibilityRepair.IntegerCuts");

    int numConstraintsBefore = highsInstance.getNumRow();
    int rowIndex = highsInstance.getNumRow();

    if(!canCreateIntegerCut(integerCut))
        return (false);

    try
    {
        if(integerCut.areAllVariablesBinary) // Integer cut for problem with binary variables only
        {
            size_t index = 0;
            VectorInteger cutIndexes;
            VectorDouble cutCoeffs;
            int numberOfOnes = 0;

            for(auto& I : integerCut.variableIndexes)
            {
                auto VAR = env->reformulatedProblem->getVariable(I);
                int variableValue = integerCut.variableValues[index];

                if(variableValue == 1.0)
                {
                    cutIndexes.push_back(VAR->getIndex());
                    cutCoeffs.push_back(1.0);
                    numberOfOnes++;
                }
                else if(variableValue == 0.0)
                {
                    cutIndexes.push_back(VAR->getIndex());
                    cutCoeffs.push_back(-1.0);
                }
                else
                {
                    env->output->outputDebug("        Integer cut not added by HiGHS ");
                    return (false);
                }

                index++;
            }

            int tmpNumConstraints = highsInstance.getNumRow();

            // The sum of the variables that are one minus those that are zero is at most the number of ones minus one,
            // which only excludes the given combination
            highsInstance.addRow(-highsInstance.getInfinity(), numberOfOnes - 1.0,
                static_cast<HighsInt>(cutIndexes.size()), cutIndexes.data(), cutCoeffs.data());

            if(highsInstance.getNumRow() > tmpNumConstraints)
            {
                highsInstance.passRowName(rowIndex, fmt::format("IC_{}", env->solutionStatistics.numberOfIntegerCuts));
                allowRepairOfConstraint.push_back(allowIntegerCutRepair);
                integerCuts.push_back(rowIndex);
                rowIndex++;
            }
        }
        else // Integer cut for problem with general integers
        {
            env->output->outputDebug("        Adding general integer cut in HiGHS ");
            size_t index = 0;
            VectorInteger cutIndexes;
            VectorDouble cutCoeffs;
            double sumLB = 0.0;
            double sumUB = 0.0;

            for(auto& I : integerCut.variableIndexes)
            {
                auto VAR = env->reformulatedProblem->getVariable(I);
                int variableValue = integerCut.variableValues[index];

                assert(VAR->properties.type == E_VariableType::Binary || VAR->properties.type == E_VariableType::Integer
                    || VAR->properties.type == E_VariableType::Semiinteger);

                if(variableValue == VAR->upperBound)
                {
                    sumUB += VAR->upperBound;
                    cutIndexes.push_back(VAR->getIndex());
                    cutCoeffs.push_back(-1.0);
                }
                else if(variableValue == VAR->lowerBound)
                {
                    sumLB -= VAR->lowerBound;
                    cutIndexes.push_back(VAR->getIndex());
                    cutCoeffs.push_back(1.0);
                }
                else
                {
                    int wIndex = numberOfVariables;
                    int vIndex = numberOfVariables + 1;
                    numberOfVariables += 2;
                    numberOfIntegerCutVariables += 2;

                    // The data of the variables is indexed up to numberOfVariables, e.g. when the discrete variables
                    // are activated again after the relaxation strategy, so the auxiliary variables w (continuous) and
                    // v (binary) are included
                    variableTypes.push_back(E_VariableType::Real);
                    variableTypes.push_back(E_VariableType::Binary);
                    variableNames.push_back(
                        fmt::format("wIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                    variableNames.push_back(
                        fmt::format("vIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                    variableLowerBounds.push_back(0.0);
                    variableLowerBounds.push_back(0.0);
                    variableUpperBounds.push_back(getUnboundedVariableBoundValue());
                    variableUpperBounds.push_back(1.0);
                    variableCosts.push_back(0.0);
                    variableCosts.push_back(0.0);
                    variableTypesHighs.push_back(HighsVarType::kContinuous);
                    variableTypesHighs.push_back(HighsVarType::kInteger);

                    double M1 = 2 * (variableValue - VAR->lowerBound);
                    double M2 = 2 * (VAR->upperBound - variableValue);

                    // Add auxiliary variables w (continuous) and v (binary)
                    highsInstance.addCol(0.0, 0.0, highsInstance.getInfinity(), 0, nullptr, nullptr);
                    highsInstance.addCol(0.0, 0.0, 1.0, 0, nullptr, nullptr);
                    highsInstance.changeColIntegrality(wIndex, HighsVarType::kContinuous);
                    highsInstance.changeColIntegrality(vIndex, HighsVarType::kInteger);
                    highsInstance.passColName(
                        wIndex, fmt::format("wIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                    highsInstance.passColName(
                        vIndex, fmt::format("vIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));

                    cutIndexes.push_back(wIndex);
                    cutCoeffs.push_back(1.0);

                    // Constraint 1a: x + w >= variableValue  =>  -w <= x - variableValue
                    VectorInteger cut1aIndexes = { VAR->getIndex(), wIndex };
                    VectorDouble cut1aCoeffs = { 1.0, 1.0 };
                    int tmpNumConstraints = highsInstance.getNumRow();
                    highsInstance.addRow(variableValue, highsInstance.getInfinity(),
                        static_cast<HighsInt>(cut1aIndexes.size()), cut1aIndexes.data(), cut1aCoeffs.data());

                    if(highsInstance.getNumRow() > tmpNumConstraints)
                    {
                        highsInstance.passRowName(
                            rowIndex, fmt::format("IC{}_{}_1a", env->solutionStatistics.numberOfIntegerCuts, index));
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }

                    // Constraint 1b: x - w <= variableValue
                    VectorInteger cut1bIndexes = { VAR->getIndex(), wIndex };
                    VectorDouble cut1bCoeffs = { 1.0, -1.0 };
                    tmpNumConstraints = highsInstance.getNumRow();
                    highsInstance.addRow(-highsInstance.getInfinity(), variableValue,
                        static_cast<HighsInt>(cut1bIndexes.size()), cut1bIndexes.data(), cut1bCoeffs.data());

                    if(highsInstance.getNumRow() > tmpNumConstraints)
                    {
                        highsInstance.passRowName(
                            rowIndex, fmt::format("IC{}_{}_1b", env->solutionStatistics.numberOfIntegerCuts, index));
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }

                    // Constraint 2: w - x + M1*v <= -variableValue + M1
                    VectorInteger cut2Indexes = { wIndex, VAR->getIndex(), vIndex };
                    VectorDouble cut2Coeffs = { 1.0, -1.0, M1 };
                    tmpNumConstraints = highsInstance.getNumRow();
                    highsInstance.addRow(-highsInstance.getInfinity(), -variableValue + M1,
                        static_cast<HighsInt>(cut2Indexes.size()), cut2Indexes.data(), cut2Coeffs.data());

                    if(highsInstance.getNumRow() > tmpNumConstraints)
                    {
                        highsInstance.passRowName(
                            rowIndex, fmt::format("IC{}_{}_2", env->solutionStatistics.numberOfIntegerCuts, index));
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }

                    // Constraint 3: w + x - M2*v <= variableValue
                    VectorInteger cut3Indexes = { wIndex, VAR->getIndex(), vIndex };
                    VectorDouble cut3Coeffs = { 1.0, 1.0, -M2 };
                    tmpNumConstraints = highsInstance.getNumRow();
                    highsInstance.addRow(-highsInstance.getInfinity(), variableValue,
                        static_cast<HighsInt>(cut3Indexes.size()), cut3Indexes.data(), cut3Coeffs.data());

                    if(highsInstance.getNumRow() > tmpNumConstraints)
                    {
                        highsInstance.passRowName(
                            rowIndex, fmt::format("IC{}_{}_3", env->solutionStatistics.numberOfIntegerCuts, index));
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }
                }

                index++;
            }

            // Final constraint: sum >= 1 - sumLB - sumUB
            int tmpNumConstraints = highsInstance.getNumRow();
            highsInstance.addRow(1 - sumLB - sumUB, highsInstance.getInfinity(),
                static_cast<HighsInt>(cutIndexes.size()), cutIndexes.data(), cutCoeffs.data());

            if(highsInstance.getNumRow() > tmpNumConstraints)
            {
                highsInstance.passRowName(rowIndex, fmt::format("IC{}_4", env->solutionStatistics.numberOfIntegerCuts));
                allowRepairOfConstraint.push_back(allowIntegerCutRepair);
                integerCuts.push_back(rowIndex);
                rowIndex++;
            }
        }

        if(rowIndex == numConstraintsBefore)
        {
            env->output->outputDebug("        Integer cut not added by HiGHS");
            return (false);
        }

        // The last row is the one that excludes the values, and the one the repair may relax
        if(modelCopy)
            modelCopy->addIntegerCut(rowIndex - 1, integerCut.variableIndexes, integerCut.variableValues);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when adding integer cut in HiGHS: ", e.what());
        return (false);
    }

    return (true);
}

VectorDouble MIPSolverHighs::getVariableSolution(int solIdx)
{
    VectorDouble solution;
    bool isMIP = getDiscreteVariableStatus();

    if(isProblemDiscrete && isMIP)
    {
        solution = currentSolutions.at(solIdx).point;
    }
    else
    {
        solution = highsInstance.getSolution().col_value;
    }

    return (solution);
}

int MIPSolverHighs::getNumberOfSolutions()
{
    int numSols = 0;
    bool isMIP = getDiscreteVariableStatus();

    if(isProblemDiscrete && isMIP)
    {
        // All solutions found are kept, since the solution limit counts them, but only the best ones are used. They
        // are sorted with the best one first.
        numSols = std::min(static_cast<int>(currentSolutions.size()),
            env->settings->getSetting<int>("Dual.MIP.SolutionPool.Capacity"));
    }
    else
    {
        // LP problem: col_value only holds a meaningful point when HiGHS actually found one. For
        // Infeasible/Unbounded/Error, it may hold stale data from a previous solve.
        switch(getSolutionStatus())
        {
        case E_ProblemSolutionStatus::Optimal:
        case E_ProblemSolutionStatus::Feasible:
            numSols = 1;
            break;
        case E_ProblemSolutionStatus::TimeLimit:
        case E_ProblemSolutionStatus::IterationLimit:
        case E_ProblemSolutionStatus::SolutionLimit:
        case E_ProblemSolutionStatus::CutOff:
            // An LP problem that ended on a limit only has a point if HiGHS reports it as primal feasible. The dual
            // simplex method has otherwise not reached a feasible point, and col_value is then, e.g., all zeros,
            // which would be trusted to fulfill the linear constraints as a primal solution candidate.
            numSols = (highsInstance.getInfo().primal_solution_status == kSolutionStatusFeasible) ? 1 : 0;
            break;
        default:
            numSols = 0;
            break;
        }
    }

    return (numSols);
}

void MIPSolverHighs::fixVariable(int varIndex, double value) { updateVariableBound(varIndex, value, value); }

void MIPSolverHighs::updateVariableBound(int varIndex, double lowerBound, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableBounds(varIndex, lowerBound, upperBound);

    variableLowerBounds[varIndex] = lowerBound;
    variableUpperBounds[varIndex] = upperBound;
    highsInstance.changeColBounds(varIndex, lowerBound, upperBound);
}

void MIPSolverHighs::updateVariableLowerBound(int varIndex, double lowerBound)
{
    if(modelCopy)
        modelCopy->setVariableLowerBound(varIndex, lowerBound);

    variableLowerBounds[varIndex] = lowerBound;
    highsInstance.changeColBounds(varIndex, lowerBound, variableUpperBounds[varIndex]);
}

void MIPSolverHighs::updateVariableUpperBound(int varIndex, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableUpperBound(varIndex, upperBound);

    variableUpperBounds[varIndex] = upperBound;
    highsInstance.changeColBounds(varIndex, variableLowerBounds[varIndex], upperBound);
}

PairDouble MIPSolverHighs::getCurrentVariableBounds(int varIndex)
{
    PairDouble tmpBounds;

    tmpBounds.first = variableLowerBounds[varIndex];
    tmpBounds.second = variableUpperBounds[varIndex];

    return (tmpBounds);
}

double MIPSolverHighs::getUnboundedVariableBoundValue() { return (highsInstance.getInfinity()); }

VectorDouble MIPSolverHighs::getConstraintDualSolution()
{
    // E.g., a problem with discrete variables has no dual values
    const auto& solution = highsInstance.getSolution();

    if(!solution.dual_valid)
        return { };

    return (solution.row_dual);
}

double MIPSolverHighs::getDualObjectiveValue()
{
    bool isMIP = getDiscreteVariableStatus();
    double objVal = (isMinimizationProblem ? SHOT_DBL_MIN : SHOT_DBL_MAX);

    if(!highsInstance.getInfo().valid)
        return objVal;

    if(!isDualBoundAvailable(getSolutionStatus(), isMIP))
        return (objVal);

    if(isMIP)
    {
        objVal = highsInstance.getInfo().mip_dual_bound;

        // When presolve shows that no solution is better than the cutoff, HiGHS returns the MIP start as an optimal
        // solution, but without a dual bound. The objective value of the optimal solution is then the dual bound.
        if(!std::isfinite(objVal) && getSolutionStatus() == E_ProblemSolutionStatus::Optimal
            && highsInstance.getInfo().primal_solution_status == kSolutionStatusFeasible)
            objVal = highsInstance.getInfo().objective_function_value;
    }
    else if(getSolutionStatus() == E_ProblemSolutionStatus::Optimal)
    {
        objVal = highsInstance.getInfo().objective_function_value;
    }

    return (objVal);
}

void MIPSolverHighs::checkParameters() { }

int MIPSolverHighs::getNumberOfExploredNodes()
{
    // HiGHS gives -1 when no MIP problem has been solved, e.g., for an LP problem
    return (std::max(0, static_cast<int>(highsInstance.getInfo().mip_node_count)));
}

int MIPSolverHighs::getNumberOfThreads() { return (getNumberOfThreadsSetting()); }

std::string SolverVersions::getHighsVersion()
{
    return (fmt::format("{}.{}.{}", HIGHS_VERSION_MAJOR, HIGHS_VERSION_MINOR, HIGHS_VERSION_PATCH));
}

std::string MIPSolverHighs::getSolverVersion() { return (SolverVersions::getHighsVersion()); }

double MIPSolverHighs::getConstraintUpperBound(int constraintIndex)
{
    return (highsInstance.getLp().row_upper_[constraintIndex]);
}

bool MIPSolverHighs::setConstraintUpperBound(int constraintIndex, double upperBound)
{
    double lowerBound = highsInstance.getLp().row_lower_[constraintIndex];

    if(modelCopy)
        modelCopy->setRowUpperBound(constraintIndex, upperBound >= 1e20 ? SHOT_DBL_MAX : upperBound);

    return (highsInstance.changeRowBounds(
                constraintIndex, lowerBound, upperBound >= 1e20 ? highsInstance.getInfinity() : upperBound)
        == HighsStatus::kOk);
}

} // namespace SHOT
