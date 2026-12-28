/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverCbc.h"
#include "MIPSolverCallbackBase.h"
#include "MIPSolutionCheck.h"

#include "../DualSolver.h"
#include "../SolverVersions.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../PrimalSolver.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <map>
#include <thread>

#include "CoinBuild.hpp"
#include "CoinModel.hpp"
#include "CoinPragma.hpp"
#include "CbcModel.hpp"
#include "CbcSolver.hpp"
#include "CbcBranchLotsize.hpp"
#include "CbcSOS.hpp"
#include "ClpSimplex.hpp"
#include "OsiClpSolverInterface.hpp"

namespace SHOT
{

class TerminationEventHandler : public CbcEventHandler, public MIPSolverCallbackBase
{

public:
    TerminationEventHandler(EnvironmentPtr envPtr, bool isForMain)
    {
        env = envPtr;
        isForMainDualMIPSolver = isForMain;
    };

    virtual ~TerminationEventHandler() { };

    TerminationEventHandler(const TerminationEventHandler& rhs) : CbcEventHandler(rhs) { };

    TerminationEventHandler& operator=(const TerminationEventHandler& rhs)
    {
        if(this != &rhs)
        {
            CbcEventHandler::operator=(rhs);
        }
        return *this;
    }

    virtual TerminationEventHandler* clone() const { return new TerminationEventHandler(env, isForMainDualMIPSolver); };

    virtual CbcAction event(CbcEvent whichEvent)
    {
        if(whichEvent == CbcEventHandler::CbcEvent::node && checkUserTermination())
        {
            env->output->outputDebug("        Terminated by user.");

            return (CbcEventHandler::CbcAction::stop);
        }

        return (CbcEventHandler::CbcAction::noAction);
    }
};

static int dummyCallback(CbcModel* /*model*/, int /*whereFrom*/) { return 0; }

// CoinModel aborts the process on an empty or a duplicate name, so these are replaced by a unique name
static std::string getUniqueName(
    const std::string& name, const std::string& prefix, int index, std::unordered_set<std::string>& usedNames)
{
    std::string uniqueName = name;

    if(uniqueName.empty() || usedNames.count(uniqueName) > 0)
    {
        uniqueName = fmt::format("{}{}", prefix, index);

        for(int suffix = 1; usedNames.count(uniqueName) > 0; suffix++)
            uniqueName = fmt::format("{}{}_{}", prefix, index, suffix);
    }

    usedNames.insert(uniqueName);
    return (uniqueName);
}

MIPSolverCbc::MIPSolverCbc(EnvironmentPtr envPtr) { env = envPtr; }

MIPSolverCbc::~MIPSolverCbc() = default;

bool MIPSolverCbc::initializeProblem()
{
    discreteVariablesActivated = true;
    repairableCuts.clear();

    this->cutOff = 1e100;

    osiInterface = std::make_unique<OsiClpSolverInterface>();
    coinModel = std::make_unique<CoinModel>();
    columnNames.clear();
    rowNames.clear();

    messageHandler = std::make_unique<CbcMessageHandler>(env);

    cachedSolutionHasChanged = true;
    isVariablesFixed = false;

    initializeModelCopy();
    checkParameters();

    return (true);
}

bool MIPSolverCbc::addVariable(
    std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound)
{
    int index = numberOfVariables;
    name = getUniqueName(name, "x", index, columnNames);

    if(lowerBound < -getUnboundedVariableBoundValue())
        lowerBound = -getUnboundedVariableBoundValue();

    if(upperBound > getUnboundedVariableBoundValue())
        upperBound = getUnboundedVariableBoundValue();

    try
    {
        coinModel->setColumnBounds(index, lowerBound, upperBound);
        coinModel->setColName(index, name.c_str());

        switch(type)
        {
        case E_VariableType::Real:
            break;

        case E_VariableType::Integer:
            isProblemDiscrete = true;
            coinModel->setInteger(index);
            break;

        case E_VariableType::Binary:
            isProblemDiscrete = true;
            coinModel->setInteger(index);
            break;

        case E_VariableType::Semiinteger:
            coinModel->setInteger(index);
            [[fallthrough]];
        case E_VariableType::Semicontinuous:
        {
            // variable is either {0} or in [semiBound,upperBound]
            std::array<double, 4> points = { 0.0, 0.0, semiBound, upperBound };
            if(semiBound < 0.0)
            {
                // variable is actually either {0} or in [lowerBound,semiBound]
                points[2] = lowerBound;
                points[3] = semiBound;
            }
            lotsizes.push_back(std::make_pair(index, points));

            isProblemDiscrete = true;
            break;
        }

        default:
            break;
        }
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Cbc exception caught when adding variable to model: ", e.what());
        return (false);
    }

    if(modelCopy)
        modelCopy->setVariable(index, name, type, lowerBound, upperBound, semiBound);

    variableTypes.push_back(type);
    variableNames.push_back(name);
    variableLowerBounds.push_back(lowerBound);
    variableUpperBounds.push_back(upperBound);
    numberOfVariables++;
    return (true);
}

bool MIPSolverCbc::initializeObjective()
{
    if(modelCopy)
        modelCopy->clearObjective();

    return (true);
}

bool MIPSolverCbc::addLinearTermToObjective(double coefficient, int variableIndex)
{
    if(modelCopy)
        modelCopy->addObjectiveLinearTerm(variableIndex, coefficient);

    try
    {
        // In case there is already a linear term  for the variable present in the objective we need to take this into
        // consideration
        double currentValue = coinModel->getColObjective(variableIndex);

        coinModel->setColObjective(variableIndex, coefficient + currentValue);
    }
    catch(CoinError& e)
    {
        env->output->outputError("        Cbc exception caught when adding linear term to objective: ", e.message());
        return (false);
    }

    return (true);
}

bool MIPSolverCbc::addQuadraticTermToObjective([[maybe_unused]] double coefficient,
    [[maybe_unused]] int firstVariableIndex, [[maybe_unused]] int secondVariableIndex)
{
    // TODO: Not implemented
    throw OperationNotImplementedException("Quadratic objective functions not yet implemented in Cbc interface.");
}

bool MIPSolverCbc::finalizeObjective(bool isMinimize, double constant)
{
    try
    {
        objectiveLinearExpression.clear();

        for(int i = 0; i < coinModel->numberColumns(); i++)
        {
            if(auto coefficient = coinModel->getColObjective(i); coefficient != 0.0)
            {
                if(!isMinimize) // if maximize, we need to change the sign
                    coefficient *= -1;

                objectiveLinearExpression.insert(i, coefficient);
                coinModel->setColObjective(i, coefficient);
            }
        }

        if(!isMinimize)
            isMinimizationProblem = false;
        else
            isMinimizationProblem = true;

        this->objectiveConstant = constant;

        if(modelCopy)
            modelCopy->setObjectiveConstant(constant);

        coinModel->setOptimizationDirection(1.0);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Cbc exception caught when adding objective function to model: ", e.what());
        return (false);
    }

    return (true);
}

bool MIPSolverCbc::replaceLinearObjective(const std::vector<PairIndexValue>& terms, bool isMinimize, double constant)
{
    if(hasQuadraticObjective)
        return (false);

    try
    {
        // The previous coefficients are removed from the model and from the loaded problem
        for(int i = 0; i < objectiveLinearExpression.getNumElements(); i++)
        {
            int index = objectiveLinearExpression.getIndices()[i];
            coinModel->setColObjective(index, 0.0);
            osiInterface->setObjCoeff(index, 0.0);
        }

        objectiveLinearExpression.clear();

        std::map<int, double> coefficients;

        for(auto& T : terms)
            coefficients[T.index] += T.value;

        // Cbc minimizes, so the signs of the coefficients of a maximization problem are changed, as in
        // finalizeObjective()
        double sign = isMinimize ? 1.0 : -1.0;

        for(auto& [index, coefficient] : coefficients)
        {
            if(coefficient == 0.0)
                continue;

            objectiveLinearExpression.insert(index, sign * coefficient);
            coinModel->setColObjective(index, sign * coefficient);
            osiInterface->setObjCoeff(index, sign * coefficient);
        }

        isMinimizationProblem = isMinimize;
        objectiveConstant = constant;
        osiInterface->setDblParam(OsiObjOffset, getCbcObjectiveOffset());

        if(modelCopy)
            modelCopy->replaceLinearObjective(terms, constant);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Cbc exception caught when replacing objective function: ", e.what());
        return (false);
    }

    return (true);
}

bool MIPSolverCbc::initializeConstraint()
{
    constraintTermIndexes.clear();
    constraintTermCoefficients.clear();

    if(modelCopy)
        modelCopy->beginRow();

    return (true);
}

bool MIPSolverCbc::addLinearTermToConstraint(double coefficient, int variableIndex)
{
    constraintTermIndexes.push_back(variableIndex);
    constraintTermCoefficients.push_back(coefficient);

    if(modelCopy)
        modelCopy->addRowLinearTerm(variableIndex, coefficient);

    return (true);
}

bool MIPSolverCbc::addQuadraticTermToConstraint([[maybe_unused]] double coefficient,
    [[maybe_unused]] int firstVariableIndex, [[maybe_unused]] int secondVariableIndex)
{
    // TODO: Not implemented
    throw OperationNotImplementedException("Quadratic constraints not yet implemented in Cbc interface.");
}

bool MIPSolverCbc::finalizeConstraint(std::string name, double valueLHS, double valueRHS, double constant)
{
    assert(coinModel->numberRows() == numberOfConstraints);

    name = getUniqueName(name, "c", numberOfConstraints, rowNames);

    try
    {
        // The row is added at once, since setting the elements one at a time looks each of them up in the model.
        // The terms of the same variable are summed first, as when they were added to the element.
        mergeConstraintTerms();

        coinModel->addRow(static_cast<int>(constraintTermIndexes.size()), constraintTermIndexes.data(),
            constraintTermCoefficients.data(), std::min(valueLHS, valueRHS) - constant,
            std::max(valueLHS, valueRHS) - constant, name.c_str());
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Cbc exception caught when adding constraint to model: ", e.what());
        return (false);
    }

    if(modelCopy)
        modelCopy->endRow(name, valueLHS, valueRHS, constant);

    allowRepairOfConstraint.push_back(false);

    numberOfConstraints++;
    return (true);
}

bool MIPSolverCbc::finalizeProblem()
{
    try
    {
        osiInterface->loadFromCoinModel(*coinModel);
        cbcModel = std::make_unique<CbcModel>(*osiInterface);

        CbcSolverUsefulData solverData;
        CbcMain0(*cbcModel, solverData);

        if(!env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
        {
            cbcModel->setLogLevel(0);
            osiInterface->setHintParam(OsiDoReducePrint, false, OsiHintTry);
        }

        osiInterface->setDblParam(OsiObjOffset, getCbcObjectiveOffset());

        setSolutionLimit(1);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Cbc exception caught when finalizing model", e.what());
        return (false);
    }

    return (true);
}

void MIPSolverCbc::initializeSolverSettings()
{
    // Set termination tolerances
    cbcModel->setAllowableGap(env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute") / 1.0);
    cbcModel->setAllowableFractionGap(env->settings->getSetting<double>("Termination.ObjectiveGap.Relative") / 1.0);
    // Clp and Cbc reject values outside their ranges, e.g. a primal tolerance of zero, and keep their own values
    if(!osiInterface->setDblParam(
           OsiPrimalTolerance, env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint")))
        warnToleranceNotAccepted("Primal.Tolerance.LinearConstraint", "OsiPrimalTolerance");

    if(!cbcModel->setIntegerTolerance(env->settings->getSetting<double>("Primal.Tolerance.Integer")))
        warnToleranceNotAccepted("Primal.Tolerance.Integer", "CbcIntegerTolerance");
    osiInterface->setDblParam(OsiDualTolerance, env->settings->getSetting<double>("Dual.MIP.OptimalityTolerance"));

    // Adds a user-provided node limit
    if(int nodeLimit = env->settings->getSetting<int>("Dual.MIP.NodeLimit"); nodeLimit > 0)
        cbcModel->setMaximumNodes(nodeLimit);

    // Set solution pool settings
    if(forceUnlimitedSolutionLimitNextSolve)
    {
        usedSolutionLimit = 2100000000;
        forceUnlimitedSolutionLimitNextSolve = false;
    }
    else
    {
        usedSolutionLimit = solLimit;
    }

    cbcModel->setMaximumSolutions(static_cast<int>(std::min<long>(usedSolutionLimit, std::numeric_limits<int>::max())));
    cbcModel->setMaximumSavedSolutions(env->settings->getSetting<int>("Dual.MIP.SolutionPool.Capacity"));

    // Set number of threads
    if(cbcModel->haveMultiThreadSupport())
    {
        // Cbc runs deterministcally if 100 is added to the number of threads
        if(env->settings->getSetting<bool>("Subsolver.Cbc.DeterministicParallelMode"))
            numberOfThreads = getNumberOfThreads() + 100;
        else
            numberOfThreads = getNumberOfThreads();
    }
    else
    {
        numberOfThreads = 1;

        // Only warned for the main dual MIP solver, not for the other Cbc instances used for auxiliary problems
        if(!threadSupportWarningShown && env->dualSolver && env->dualSolver->MIPSolver.get() == this
            && env->settings->getSetting<int>("Dual.MIP.NumberOfThreads") > 1)
        {
            env->output->outputWarning(" Cbc has been compiled without thread support, so it runs single-threaded and "
                                       "Dual.MIP.NumberOfThreads is ignored. Rebuild Cbc with --enable-cbc-parallel "
                                       "to use multiple threads.");
            threadSupportWarningShown = true;
        }
    }

    cbcModel->passInMessageHandler(messageHandler.get());
}

int MIPSolverCbc::addLinearConstraint(
    const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan, bool allowRepair)
{
    try
    {
        int numConstraintsBefore = osiInterface->getNumRows();
        CoinPackedVector cut;

        for(auto E : elements)
        {
            cut.insert(E.first, E.second);
        }

        // Adds the cutting plane
        if(isGreaterThan)
        {
            osiInterface->addRow(cut, -constant, osiInterface->getInfinity(), name);
            assert(osiInterface->getRowLower()[osiInterface->getNumRows() - 1] == -constant);
        }
        else
        {
            osiInterface->addRow(cut, -osiInterface->getInfinity(), -constant, name);
            assert(osiInterface->getRowUpper()[osiInterface->getNumRows() - 1] == -constant);
        }

        if(osiInterface->getNumRows() > numConstraintsBefore)
        {
            allowRepairOfConstraint.push_back(allowRepair);

            if(modelCopy)
            {
                modelCopy->setRow(osiInterface->getNumRows() - 1, name, elements,
                    isGreaterThan ? -constant : -SHOT_DBL_MAX, isGreaterThan ? SHOT_DBL_MAX : -constant);
            }
        }
        else
        {
            env->output->outputDebug("        Linear constraint  not added by Cbc");
            return (-1);
        }
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when adding term to linear constraint in Cbc: ", e.what());
        return (-1);
    }
    catch(CoinError& e)
    {
        env->output->outputError("        Error when adding term to linear constraint in Cbc: ", e.message());
        return (-1);
    }

    return (osiInterface->getNumRows() - 1);
}

void MIPSolverCbc::addBranchingObjects()
{
    // The objects are given to the Cbc model and not to the solver interface. Cbc creates its own objects from those
    // of the solver interface only after it has preprocessed the problem, and the special ordered sets then referred
    // to the columns of the problem before the preprocessing, i.e., to other variables or to columns that did not
    // exist. Cbc updates the column indexes of the objects of its model.
    std::vector<CbcObject*> cbcobjects;
    cbcobjects.reserve(lotsizes.size() + specialOrderedSets.size());

    for(const auto& l : lotsizes)
    {
        if(l.second[2] == l.second[3]) // special case where second interval is singleton, too
            cbcobjects.push_back(new CbcLotsize(cbcModel.get(), l.first, 2, l.second.data() + 1, false));
        else
            cbcobjects.push_back(new CbcLotsize(cbcModel.get(), l.first, 2, l.second.data(), true));
    }

    int identifier = 0;

    for(const auto& [type, variableIndexes, variableWeights] : specialOrderedSets)
    {
        cbcobjects.push_back(new CbcSOS(cbcModel.get(), (int)variableIndexes.size(), variableIndexes.data(),
            variableWeights.data(), identifier++, type));
    }

    if(cbcobjects.empty())
        return;

    cbcModel->addObjects(static_cast<int>(cbcobjects.size()), cbcobjects.data());

    for(CbcObject* o : cbcobjects)
        delete o;
}

bool MIPSolverCbc::addSpecialOrderedSet(E_SOSType type, VectorInteger variableIndexes, VectorDouble variableWeights)
{
    // A special ordered set makes the problem discrete, also without discrete variables
    isProblemDiscrete = true;

    try
    {
        if(variableWeights.size() == 0)
        {
            variableWeights.resize(variableIndexes.size());

            for(size_t i = 0; i < variableIndexes.size(); i++)
                variableWeights[i] = static_cast<double>(i);
        }

        assert(variableWeights.size() == variableIndexes.size());

        // The sets are added to the Cbc model before it is solved, see addBranchingObjects()
        specialOrderedSets.emplace_back((type == E_SOSType::One) ? 1 : 2, variableIndexes, variableWeights);

        if(modelCopy)
            modelCopy->addSpecialOrderedSet(type, variableIndexes, variableWeights);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when adding special ordered set constraint in Cbc:", e.what());
        return (false);
    }
    catch(CoinError& e)
    {
        env->output->outputError("        Error when adding special ordered set constraint in Cbc:", e.message());
        return (false);
    }

    return (true);
}

void MIPSolverCbc::activateDiscreteVariables(bool activate)
{
    if(hasSemiVariables())
        return;

    if(activate)
    {
        env->output->outputDebug("        Activating MIP strategy");

        for(int i = 0; i < numberOfVariables; i++)
        {
            assert(variableTypes.at(i) != E_VariableType::Semicontinuous
                && variableTypes.at(i) != E_VariableType::Semiinteger);

            if(variableTypes.at(i) == E_VariableType::Integer || variableTypes.at(i) == E_VariableType::Binary)
            {
                osiInterface->setInteger(i);
                assert(osiInterface->isInteger(i));
            }
        }

        discreteVariablesActivated = true;
    }
    else
    {
        env->output->outputDebug("        Activating LP strategy");
        for(int i = 0; i < numberOfVariables; i++)
        {
            assert(variableTypes.at(i) != E_VariableType::Semicontinuous
                && variableTypes.at(i) != E_VariableType::Semiinteger);

            if(variableTypes.at(i) == E_VariableType::Integer || variableTypes.at(i) == E_VariableType::Binary)
            {
                osiInterface->setContinuous(i);
                assert(osiInterface->isContinuous(i));
            }
        }

        discreteVariablesActivated = false;
    }
}

E_ProblemSolutionStatus MIPSolverCbc::getSolutionStatus()
{
    if(isSolvedWithLPSolver)
        return (lpSolutionStatus);

    E_ProblemSolutionStatus MIPSolutionStatus;

    // When the time limit is reached while the LP relaxation in the root node is solved, Cbc regards the relaxation
    // as not solved to optimality and reports the problem as proven infeasible, which it does when a problem is
    // started with very little time left. The LP solver of the model then has no infeasible problem, and its limit
    // has expired.
    bool isInfeasibleDueToTimeLimit = false;

    if(cbcModel->isProvenInfeasible() || (cbcModel->status() == 0 && cbcModel->secondaryStatus() == 1))
    {
        if(auto clpInterface = dynamic_cast<OsiClpSolverInterface*>(cbcModel->solver()))
            isInfeasibleDueToTimeLimit
                = !clpInterface->isProvenPrimalInfeasible() && clpInterface->getModelPtr()->hitMaximumIterations();
    }

    if(cbcModel->isProvenOptimal() && cbcModel->numberSavedSolutions() > 0)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Optimal;
    }
    else if(isInfeasibleDueToTimeLimit)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::TimeLimit;
    }
    else if(cbcModel->isProvenInfeasible())
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Infeasible;
    }
    else if(cbcModel->isProvenDualInfeasible())
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
    }
    else if(cbcModel->isSolutionLimitReached())
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::SolutionLimit;
        // Cbc can count a start or heuristic point toward the limit without retaining a feasible solution.
        if(cbcModel->numberSavedSolutions() == 0)
            forceUnlimitedSolutionLimitNextSolve = true;
    }
    else if(cbcModel->isSecondsLimitReached())
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::TimeLimit;
    }
    else if(cbcModel->isNodeLimitReached())
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::NodeLimit;
    }
    else if(cbcModel->isAbandoned())
    {
        // Cbc abandons the problem when it runs into numerical difficulties, which is not an interruption
        MIPSolutionStatus = E_ProblemSolutionStatus::Numeric;
    }
    else if(cbcModel->isContinuousUnbounded())
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
    }
    else if(cbcModel->status() == 5)
    {
        // Stopped by the event handler, i.e. interrupted
        MIPSolutionStatus = E_ProblemSolutionStatus::Abort;
    }
    // A finished search that has not proven anything is explained by the secondary status. Cbc stops as soon as the
    // gap between its bound and the cutoff is within the gap tolerance, which can happen already in the root node
    // and without a solution, since the cutoff of SHOT is the best solution found so far.
    else if(cbcModel->status() == 0 && cbcModel->secondaryStatus() == 2)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::CutOff;
    }
    else if(cbcModel->status() == 0 && cbcModel->secondaryStatus() == 1)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Infeasible;
    }
    else if(cbcModel->status() == 0 && cbcModel->secondaryStatus() == 7)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
    }
    else
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
        env->output->outputError(
            fmt::format("        MIP solver return status unknown (Cbc returned status {} and secondary status {}, "
                        "with {} solutions and {} nodes).",
                cbcModel->status(), cbcModel->secondaryStatus(), cbcModel->numberSavedSolutions(),
                cbcModel->getNodeCount()));
    }

    return (MIPSolutionStatus);
}

bool MIPSolverCbc::isLinearProgram() const
{
    return (!isProblemDiscrete && !hasSemiVariables() && specialOrderedSets.empty());
}

E_ProblemSolutionStatus MIPSolverCbc::solveLPProblemWithDualSimplex()
{
    if(!solveLPsWithLPSolver || !isLinearProgram())
        return (E_ProblemSolutionStatus::Error);

    return (solveWithLPSolver(true));
}

E_ProblemSolutionStatus MIPSolverCbc::solveWithLPSolver(bool isDualSimplex)
{
    cachedSolutionHasChanged = true;
    isSolvedWithLPSolver = true;
    lpPrimalSolution.clear();
    lpDualSolution.clear();

    try
    {
        // The problem of the interface is the one Clp solves, so it keeps its basis between the solves, while Cbc
        // solves a copy
        ClpSimplex* clp = osiInterface->getModelPtr();
        clp->setMaximumWallSeconds(std::max(timeLimit, 1e-3));

        if(!env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
            clp->setLogLevel(0);

        // The basis stays primal feasible when only the objective function changes, so the primal simplex continues
        // from it, while the dual simplex first has to restore dual feasibility. The dual simplex is started from
        // scratch, since it otherwise ends at the same optimal basis.
        auto solveSimplex = [&]()
        {
            if(isDualSimplex)
            {
                clp->allSlackBasis(true);
                clp->dual();
            }
            else
                clp->primal();
        };

        solveSimplex();

        // A solve that ends with an error is repeated from scratch, since the next solves otherwise start from the same
        // basis, e.g., a singular one
        if(clp->isAbandoned())
        {
            clp->allSlackBasis(true);
            solveSimplex();
        }

        // An optimal solution of the scaled problem can be infeasible or not optimal in the original one, and the
        // primal simplex then continues from its basis without scaling, which usually takes a few iterations
        auto isUnscaledProblemNotSolved = [&]()
        {
            return (clp->isProvenOptimal()
                && (clp->secondaryStatus() == 2 || clp->secondaryStatus() == 3 || clp->secondaryStatus() == 4));
        };

        if(isUnscaledProblemNotSolved())
        {
            int scaling = clp->scalingFlag();
            clp->scaling(0);
            clp->primal();
            clp->scaling(scaling);
        }

        if(clp->isProvenOptimal() && !isUnscaledProblemNotSolved())
        {
            lpPrimalSolution.assign(clp->primalColumnSolution(), clp->primalColumnSolution() + clp->numberColumns());
            lpDualSolution.assign(clp->dualRowSolution(), clp->dualRowSolution() + clp->numberRows());
            lpSolutionStatus = E_ProblemSolutionStatus::Optimal;
        }
        else if(clp->isProvenOptimal())
            lpSolutionStatus = E_ProblemSolutionStatus::Numeric;
        else if(clp->isProvenPrimalInfeasible())
            lpSolutionStatus = E_ProblemSolutionStatus::Infeasible;
        else if(clp->isProvenDualInfeasible())
            lpSolutionStatus = E_ProblemSolutionStatus::Unbounded;
        else if(clp->status() == 3)
            lpSolutionStatus = (clp->numberIterations() >= clp->maximumIterations())
                ? E_ProblemSolutionStatus::IterationLimit
                : E_ProblemSolutionStatus::TimeLimit;
        else
            lpSolutionStatus = E_ProblemSolutionStatus::Error;
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when solving LP problem with Clp", e.what());
        lpSolutionStatus = E_ProblemSolutionStatus::Error;
    }

    return (lpSolutionStatus);
}

E_ProblemSolutionStatus MIPSolverCbc::solveProblem()
{
    if(solveLPsWithLPSolver && isLinearProgram())
        return (solveWithLPSolver(false));

    isSolvedWithLPSolver = false;

    E_ProblemSolutionStatus MIPSolutionStatus;
    cachedSolutionHasChanged = true;

    // The arguments are counted as they are added, since some of them are only passed on conditionally
    const int maxArguments = 31;
    char* argv[maxArguments];
    int numArguments = 0;
    std::string arg;

    argv[numArguments++] = strdup("");
    argv[numArguments++] = strdup("-autoscale");
    if(env->settings->getSetting<bool>("Subsolver.Cbc.AutoScale"))
        argv[numArguments++] = strdup("on");
    else
        argv[numArguments++] = strdup("off");

    argv[numArguments++] = strdup("-nodestrategy");

    switch(env->settings->getSetting<int>("Subsolver.Cbc.NodeStrategy"))
    {
    case 0:
        arg = "depth";
        break;

    case 1:
        arg = "downdepth";
        break;

    case 2:
        arg = "downfewest";
        break;

    case 3:
        arg = "fewest";
        break;

    case 4:
        arg = "hybrid";
        break;

    case 5:
        arg = "updepth";
        break;

    case 6:
        arg = "upfewest";
        break;

    default:
        arg = "hybrid";
        break;
    }

    argv[numArguments++] = strdup(arg.c_str());

    argv[numArguments++] = strdup("-scaling");

    switch(env->settings->getSetting<int>("Subsolver.Cbc.Scaling"))
    {
    case 0:
        arg = "automatic";
        break;

    case 1:
        arg = "dynamic";
        break;

    case 2:
        arg = "equilibrium";
        break;

    case 3:
        arg = "geometric";
        break;

    case 4:
        arg = "off";
        break;

    case 5:
        arg = "rowsonly";
        break;

    default:
        arg = "automatic";
        break;
    }

    argv[numArguments++] = strdup(arg.c_str());

    argv[numArguments++] = strdup("-strategy");
    arg = std::to_string(env->settings->getSetting<int>("Subsolver.Cbc.Strategy"));
    argv[numArguments++] = strdup(arg.c_str());

    // Cbc fathoms nodes with a fast dual simplex method below a depth it selects for small problems, and this ends
    // in an invalid memory access in Clp (ClpSimplex::fastDual2) when the time limit is reached during it. The value
    // -999 is the one Cbc changes to no fast fathoming, while -1 lets it select the depth.
    argv[numArguments++] = strdup("-depthMiniBab");
    argv[numArguments++] = strdup("-999");

    // The cut generators of Cbc can together give cuts that are not valid, after which Cbc returns a solution that is
    // not optimal as the optimal one, e.g., with the objective value 7530 instead of 6545 for a dual problem of
    // clay0204hfsg. Each generator alone has not been seen to do this.
    if(!env->settings->getSetting<bool>("Subsolver.Cbc.Cuts"))
    {
        argv[numArguments++] = strdup("-cuts");
        argv[numArguments++] = strdup("off");
    }

    // The cutoff is in the sense of the objective Cbc minimizes, see setCutOff
    if(std::abs(this->cutOff) < 1e100)
    {
        argv[numArguments++] = strdup("-cutoff");
        arg = fmt::format("{}", this->cutOff);
        argv[numArguments++] = strdup(arg.c_str());
    }

    // Cbc measures its time limit in CPU time summed over all threads unless told otherwise, so with n threads it
    // would stop after a fraction 1/n of the time limit, which is wall-clock time in SHOT
    argv[numArguments++] = strdup("-timeMode");
    argv[numArguments++] = strdup("elapsed");

    argv[numArguments++] = strdup("-sec");
    arg = fmt::format("{}", this->timeLimit);
    argv[numArguments++] = strdup(arg.c_str());

    // A seed of zero leaves Cbc and Clp at their own defaults. Otherwise both of them are given it, since
    // they draw from separate generators: Cbc's covers the heuristics and Clp's the simplex perturbation.
    if(int randomSeed = env->settings->getSetting<int>("Dual.MIP.RandomSeed"); randomSeed != 0)
    {
        arg = std::to_string(randomSeed);
        argv[numArguments++] = strdup("-randomCbcSeed");
        argv[numArguments++] = strdup(arg.c_str());
        argv[numArguments++] = strdup("-randomSeed");
        argv[numArguments++] = strdup(arg.c_str());
    }

    // pass threads option if not running single-threaded (101 = 1 thread + deterministic multithreading)
    if(numberOfThreads != 1 && numberOfThreads != 101)
    {
        argv[numArguments++] = strdup("-threads");
        arg = std::to_string(numberOfThreads);
        argv[numArguments++] = strdup(arg.c_str());
    }

    argv[numArguments++] = strdup("-solve");
    argv[numArguments++] = strdup("-quit");

    auto solveModel = [&]()
    {
        try
        {
            cbcModel = std::make_unique<CbcModel>(*osiInterface);

            initializeSolverSettings();

            // Adding the MIP start provided, so far only if there are no special variable types included, since the MIP
            // start functionality in Cbc version 2 is unstable
            if(MIPStart.size() > 0 && !hasSemiVariables() && specialOrderedSets.empty())
            {
                cbcModel->setMIPStart(MIPStart);

                // Cbc counts the completed partial start as a solution, so the solve would otherwise stop at the start
                // when the limit is one
                if(partialMIPStartAdded && usedSolutionLimit < 2100000000)
                    cbcModel->setMaximumSolutions(static_cast<int>(usedSolutionLimit) + 1);
            }

            // The partial start is only for this solve, the primal start is given again in the next iteration
            if(partialMIPStartAdded)
            {
                MIPStart.clear();
                partialMIPStartAdded = false;
            }

            addBranchingObjects();

            CbcSolverUsefulData solverData;
            CbcMain0(*cbcModel, solverData);

            if(!env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
            {
                cbcModel->setLogLevel(0);
                osiInterface->setHintParam(OsiDoReducePrint, false, OsiHintTry);
            }

            osiInterface->setDblParam(OsiObjOffset, getCbcObjectiveOffset());

            TerminationEventHandler eventHandler(env, isMainDualMIPSolver());
            cbcModel->passInEventHandler(&eventHandler);

            CbcMain1(numArguments, const_cast<const char**>(argv), *cbcModel, dummyCallback, solverData);

            MIPSolutionStatus = getSolutionStatus();

            // Cbc's own optimality proof cannot be fully trusted when a finite solution-count cap was active for
            // this solve (see investigation): downgrade the status so this iteration's incumbent isn't used as a
            // rigorous dual bound, and force the next solve to use an unlimited solution cap so it gets a chance
            // to correct course on the (by-then cut-augmented) problem. The limit is the one this solve was given:
            // testing solLimit instead also downgraded the unlimited solve, so no solve was ever optimal and the
            // dual bound stagnated
            if(MIPSolutionStatus == E_ProblemSolutionStatus::Optimal && usedSolutionLimit < 2100000000)
            {
                MIPSolutionStatus = E_ProblemSolutionStatus::SolutionLimit;
                forceUnlimitedSolutionLimitNextSolve = true;
            }
        }
        catch(std::exception& e)
        {
            env->output->outputError("        Error when solving subproblem with Cbc", e.what());
            MIPSolutionStatus = E_ProblemSolutionStatus::Error;
        }
    };

    auto setArgument = [&](const std::string& name, const std::string& value)
    {
        for(int i = 0; i < numArguments - 1; ++i)
        {
            if(std::string(argv[i]) == name)
            {
                free(argv[i + 1]);
                argv[i + 1] = strdup(value.c_str());
            }
        }
    };

    auto solveStarted = std::chrono::steady_clock::now();

    // Solves the model again in the time left
    auto solveModelAgain = [&]()
    {
        double remainingTime
            = timeLimit - std::chrono::duration<double>(std::chrono::steady_clock::now() - solveStarted).count();

        if(remainingTime <= 0.0)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::TimeLimit;
            return;
        }

        setArgument("-sec", fmt::format("{}", remainingTime));
        solveModel();
    };

    solveModel();

    // Clp stops when its dual objective value passes the cutoff. This value is wrong if a variable without bounds has
    // an objective coefficient smaller than the dual tolerance, so the cutoff is then only given as a constraint.
    if(MIPSolutionStatus == E_ProblemSolutionStatus::Infeasible && cutOffConstraintDefined
        && std::abs(this->cutOff) < 1e100 && env->dualSolver->hasRemovedArtificialBounds)
    {
        env->output->outputDebug("        Cbc reports infeasibility after artificial bounds have been removed, so the "
                                 "problem is solved again with the cutoff only as a constraint.");

        setArgument("-cutoff", "1e50");
        solveModelAgain();
    }

    if(MIPSolutionStatus == E_ProblemSolutionStatus::Infeasible)
    {
        env->output->outputDebug("        Cbc reports infeasibility, so the problem is solved again without "
                                 "presolve, preprocessing or scaling.");

        // Put the recovery options before -solve, retaining every other option of this solve.
        argv[numArguments + 2] = argv[numArguments - 2];
        argv[numArguments + 3] = argv[numArguments - 1];
        argv[numArguments - 2] = strdup("-presolve");
        argv[numArguments - 1] = strdup("off");
        argv[numArguments] = strdup("-preprocess");
        argv[numArguments + 1] = strdup("off");
        numArguments += 4;

        setArgument("-scaling", "off");
        setArgument("-autoscale", "off");
        solveModelAgain();
    }

    if(MIPSolutionStatus == E_ProblemSolutionStatus::Infeasible && isMainDualMIPSolver())
    {
        if(env->reformulatedProblem->objectiveFunction->properties.classification
                == E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear
            && hasDualAuxiliaryObjectiveVariable())
        {
            osiInterface->setColBounds(getDualAuxiliaryObjectiveVariableIndex(), -1000000000.0, 1000000000.0);

            cbcModel = std::make_unique<CbcModel>(*osiInterface);

            initializeSolverSettings();

            addBranchingObjects();

            CbcSolverUsefulData solverData;
            CbcMain0(*cbcModel, solverData);

            if(!env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
            {
                cbcModel->setLogLevel(0);
                osiInterface->setHintParam(OsiDoReducePrint, false, OsiHintTry);
            }

            osiInterface->setDblParam(OsiObjOffset, getCbcObjectiveOffset());

            CbcMain1(numArguments, const_cast<const char**>(argv), *cbcModel, dummyCallback, solverData);

            MIPSolutionStatus = getSolutionStatus();

            if(MIPSolutionStatus == E_ProblemSolutionStatus::Optimal)
                MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;

            osiInterface->setColBounds(getDualAuxiliaryObjectiveVariableIndex(), -getUnboundedVariableBoundValue(),
                getUnboundedVariableBoundValue());
        }
    }

    // To find a feasible point for an unbounded dual problem and not when solving the minimax-problem
    if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded && isMainDualMIPSolver()
        && env->results->getNumberOfIterations() > 0)
    {
        std::vector<std::pair<int, PairDouble>> variablesWithChangedBounds;
        bool problemUpdated = false;

        auto objectiveClass = env->reformulatedProblem->objectiveFunction->properties.classification;
        if((objectiveClass == E_ObjectiveFunctionClassification::Linear
               || objectiveClass == E_ObjectiveFunctionClassification::Quadratic)
            && (env->reformulatedProblem->objectiveFunction->isUnbounded() || hasUnboundedObjectiveVariableInSolver()))
        {
            for(auto& V : env->reformulatedProblem->allVariables)
            {
                if(V->isUnbounded() || isVariableUnboundedInSolver(V->getIndex()))
                {
                    // The primal solution only contains the variables of the original problem
                    double center = (V->getIndex() < (int)env->results->primalSolution.size())
                        ? env->results->primalSolution[V->getIndex()]
                        : 0.0;

                    auto originalBounds = getCurrentVariableBounds(V->getIndex());
                    auto bounds
                        = getTemporaryBoundsForUnboundedVariable(originalBounds.first, originalBounds.second, center);
                    updateVariableBound(V->getIndex(), bounds.first, bounds.second);
                    variablesWithChangedBounds.emplace_back(V->getIndex(), originalBounds);
                    problemUpdated = true;
                }
            }
        }
        else if(env->reformulatedProblem->objectiveFunction->properties.classification
                >= E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear
            && hasDualAuxiliaryObjectiveVariable())
        {
            // The auxiliary variable in the dual problem is unbounded
            updateVariableBound(getDualAuxiliaryObjectiveVariableIndex(), -getUnboundedVariableBoundValue() / 10e40,
                getUnboundedVariableBoundValue() / 10e40);
            problemUpdated = true;
        }

        if(problemUpdated)
        {
            if(env->settings->getSetting<bool>("Output.Debug.Enable"))
            {

                auto filename = fmt::format("{}/dualiter{}_unbounded",
                    env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1);

                writeProblemToDebugFiles(filename);
            }

            cbcModel = std::make_unique<CbcModel>(*osiInterface);

            initializeSolverSettings();

            addBranchingObjects();

            CbcSolverUsefulData solverData;
            CbcMain0(*cbcModel, solverData);

            if(!env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
            {
                cbcModel->setLogLevel(0);
                osiInterface->setHintParam(OsiDoReducePrint, false, OsiHintTry);
            }

            osiInterface->setDblParam(OsiObjOffset, getCbcObjectiveOffset());

            CbcMain1(numArguments, const_cast<const char**>(argv), *cbcModel, dummyCallback, solverData);

            MIPSolutionStatus = getSolutionStatus();

            if(MIPSolutionStatus == E_ProblemSolutionStatus::Optimal)
                MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;

            for(auto& [index, bounds] : variablesWithChangedBounds)
            {
                updateVariableBound(index, bounds.first, bounds.second);
            }

            // Cbc reports an unbounded continuous relaxation, so for an exact dual problem the bounded one only shows
            // whether the problem is feasible. A feasible MILP with an unbounded continuous relaxation is unbounded.
            if(env->dualSolver->isDualProblemExact()
                && (MIPSolutionStatus == E_ProblemSolutionStatus::Feasible
                    || MIPSolutionStatus == E_ProblemSolutionStatus::SolutionLimit))
            {
                MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
            }

            env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = true;
        }
    }

    for(int i = numArguments - 1; i >= 0; --i)
        free(argv[i]);

    return (MIPSolutionStatus);
}

bool MIPSolverCbc::repairInfeasibility()
{
    if(env->dualSolver->generatedHyperplanes.size() == 0)
        return (false);

    try
    {
        // auto repairedInterface = std::make_unique<OsiClpSolverInterface>(*osiInterface->clone());
        auto repairedInterface = osiInterface->clone();

        int numOrigConstraints = env->reformulatedProblem->properties.numberOfLinearConstraints;
        int numOrigVariables = osiInterface->getNumCols();
        int numCurrConstraints = osiInterface->getNumRows();

        VectorInteger repairConstraints;
        VectorDouble relaxParameters;

        int numConstraintsToRepair = 0;

        auto rowSense = osiInterface->getRowSense();

        for(int i = numOrigConstraints; i < numCurrConstraints; i++)
        {
            // Disabled cuts have two infinite bounds (sense N), so they need no
            // slack column. Count only rows for which a column is actually added.
            if(allowRepairOfConstraint[i] && (rowSense[i] == 'L' || rowSense[i] == 'G'))
            {
                repairConstraints.push_back(i);
                relaxParameters.push_back(1 / (((double)i) - numOrigConstraints + 1.0));
                numConstraintsToRepair++;
            }
        }

        if(numConstraintsToRepair == 0)
        {
            delete repairedInterface;
            return (false);
        }

        // Saves the relaxation weights to a file
        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            VectorString constraints(relaxParameters.size());

            for(size_t i = 0; i < relaxParameters.size(); i++)
            {
                std::ostringstream expression;
                constraints[i] = osiInterface->getRowName(repairConstraints[i]);
            }

            auto filename = fmt::format("{}/dualiter{}_infeasrelaxweights.txt",
                env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->results->getCurrentIteration()->iterationNumber - 1);

            Utilities::saveVariablePointVectorToFile(relaxParameters, constraints, filename);
        }

        for(int i = 0; i < numConstraintsToRepair; i++)
        {
            if(rowSense[repairConstraints.at(i)] == 'L')
            {
                int tmpConstraint[1] = { repairConstraints.at(i) };
                double tmpCoefficient[1] = { -1.0 };
                repairedInterface->addCol(
                    1, tmpConstraint, tmpCoefficient, 0.0, osiInterface->getInfinity(), relaxParameters.at(i));
            }
            else if(rowSense[repairConstraints.at(i)] == 'G')
            {
                int tmpConstraint[1] = { repairConstraints.at(i) };
                double tmpCoefficient[1] = { 1.0 };
                repairedInterface->addCol(
                    1, tmpConstraint, tmpCoefficient, 0.0, osiInterface->getInfinity(), relaxParameters.at(i));
            }
            else
            {
                std::cout << " constraint not supported\n";
            }
        }

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename
                = fmt::format("{}/dualiter{}_infeasrelax", env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1);

            try
            {
                repairedInterface->writeLp((filename + ".lp").c_str(), "", 1e-7, 10, 10, 0.0, true);
                repairedInterface->writeMps((filename + ".mps").c_str(), "");
            }
            catch(std::exception& e)
            {
                env->output->outputError(
                    "        Error when saving relaxed infesibility model to file in Cbc", e.what());
            }
        }

        cbcModel = std::make_unique<CbcModel>(*repairedInterface);

        initializeSolverSettings();

        addBranchingObjects();

        CbcSolverUsefulData solverData;
        CbcMain0(*cbcModel, solverData);

        if(!env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
        {
            cbcModel->setLogLevel(0);
            osiInterface->setHintParam(OsiDoReducePrint, false, OsiHintTry);
        }

        osiInterface->setDblParam(OsiObjOffset, getCbcObjectiveOffset());

        cachedSolutionHasChanged = true;

        // The arguments are counted as they are added, since some of them are only passed on conditionally
        const int maxArguments = 27;
        char* argv[maxArguments];
        int numArguments = 0;
        std::string arg;

        argv[numArguments++] = strdup("");
        argv[numArguments++] = strdup("-autoscale");
        if(env->settings->getSetting<bool>("Subsolver.Cbc.AutoScale"))
            argv[numArguments++] = strdup("on");
        else
            argv[numArguments++] = strdup("off");

        argv[numArguments++] = strdup("-nodestrategy");

        switch(env->settings->getSetting<int>("Subsolver.Cbc.NodeStrategy"))
        {
        case 0:
            arg = "depth";
            break;

        case 1:
            arg = "downdepth";
            break;

        case 2:
            arg = "downfewest";
            break;

        case 3:
            arg = "fewest";
            break;

        case 4:
            arg = "hybrid";
            break;

        case 5:
            arg = "updepth";
            break;

        case 6:
            arg = "upfewest";
            break;

        default:
            arg = "hybrid";
            break;
        }

        argv[numArguments++] = strdup(arg.c_str());

        argv[numArguments++] = strdup("-scaling");

        switch(env->settings->getSetting<int>("Subsolver.Cbc.Scaling"))
        {
        case 0:
            arg = "automatic";
            break;

        case 1:
            arg = "dynamic";
            break;

        case 2:
            arg = "equilibrium";
            break;

        case 3:
            arg = "geometric";
            break;

        case 4:
            arg = "off";
            break;

        case 5:
            arg = "rowsonly";
            break;

        default:
            arg = "automatic";
            break;
        }

        argv[numArguments++] = strdup(arg.c_str());

        argv[numArguments++] = strdup("-strategy");
        arg = std::to_string(env->settings->getSetting<int>("Subsolver.Cbc.Strategy"));
        argv[numArguments++] = strdup(arg.c_str());

        // See the comments in solveProblem()
        argv[numArguments++] = strdup("-depthMiniBab");
        argv[numArguments++] = strdup("-999");

        if(!env->settings->getSetting<bool>("Subsolver.Cbc.Cuts"))
        {
            argv[numArguments++] = strdup("-cuts");
            argv[numArguments++] = strdup("off");
        }

        /*
        argv[numArguments++] = strdup("-cutoff");

        if(this->cutOff > 1e100)
            arg = "1e100";
        else if(this->cutOff < -1e100)
            arg = "-1e100";
        else
            arg = fmt::format("{}", this->cutOff);

        argv[numArguments++] = strdup(arg.c_str());*/

        // See the comment in solveProblem()
        argv[numArguments++] = strdup("-timeMode");
        argv[numArguments++] = strdup("elapsed");

        argv[numArguments++] = strdup("-sec");
        arg = fmt::format("{}", this->timeLimit);
        argv[numArguments++] = strdup(arg.c_str());

        // A seed of zero leaves Cbc and Clp at their own defaults. Otherwise both of them are given it, since
        // they draw from separate generators: Cbc's covers the heuristics and Clp's the simplex perturbation.
        if(int randomSeed = env->settings->getSetting<int>("Dual.MIP.RandomSeed"); randomSeed != 0)
        {
            arg = std::to_string(randomSeed);
            argv[numArguments++] = strdup("-randomCbcSeed");
            argv[numArguments++] = strdup(arg.c_str());
            argv[numArguments++] = strdup("-randomSeed");
            argv[numArguments++] = strdup(arg.c_str());
        }

        // pass threads option if not running single-threaded (101 = 1 thread + deterministic multithreading)
        if(numberOfThreads != 1 && numberOfThreads != 101)
        {
            argv[numArguments++] = strdup("-threads");
            arg = std::to_string(numberOfThreads);
            argv[numArguments++] = strdup(arg.c_str());
        }

        argv[numArguments++] = strdup("-solve");
        argv[numArguments++] = strdup("-quit");

        CbcMain1(numArguments, const_cast<const char**>(argv), *cbcModel, dummyCallback, solverData);

        for(int i = numArguments - 1; i >= 0; --i)
            free(argv[i]);

        auto MIPSolutionStatus = getSolutionStatus();

        if(MIPSolutionStatus != E_ProblemSolutionStatus::Optimal)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");

            delete repairedInterface;
            return (false);
        }

        auto solution = getVariableSolution(0);
        int numRepairs = 0;

        for(int i = 0; i < numConstraintsToRepair; i++)
        {
            double slackValue = solution.at(numOrigVariables + i);

            if(slackValue == 0.0)
                continue;

            if(rowSense[repairConstraints.at(i)] == 'L')
            {
                double oldRHS = osiInterface->getRowUpper()[repairConstraints[i]];
                osiInterface->setRowUpper(repairConstraints[i], oldRHS + 1.5 * slackValue);

                if(modelCopy)
                    modelCopy->setRowUpperBound(repairConstraints[i], oldRHS + 1.5 * slackValue);

                env->output->outputDebug("        Constraint: " + osiInterface->getRowName(repairConstraints[i])
                    + " repaired with infeasibility = " + std::to_string(1.5 * slackValue));
            }
            else if(rowSense[repairConstraints.at(i)] == 'G')
            {
                double oldRHS = osiInterface->getRowLower()[repairConstraints[i]];
                env->output->outputDebug("        Constraint: " + osiInterface->getRowName(repairConstraints[i])
                    + " repaired with infeasibility = " + std::to_string(-1.5 * slackValue));
                osiInterface->setRowLower(repairConstraints[i], oldRHS - 1.5 * slackValue);

                if(modelCopy)
                    modelCopy->setRowLowerBound(repairConstraints[i], oldRHS - 1.5 * slackValue);
            }

            numRepairs++;
        }

        env->results->getCurrentIteration()->numberOfInfeasibilityRepairedConstraints = numRepairs;

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename
                = fmt::format("{}/dualiter{}_infeasrelax", env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1);

            writeProblemToDebugFiles(filename);
        }

        delete repairedInterface;

        if(numRepairs == 0)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");
            return (false);
        }

        env->output->outputDebug("        Number of constraints modified: " + std::to_string(numRepairs));

        cbcModel = std::make_unique<CbcModel>(*osiInterface);

        return (true);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when trying to repair infeasibility", e.what());
    }

    return (false);
}

int MIPSolverCbc::increaseSolutionLimit(int increment)
{
    this->solLimit += increment;

    this->setSolutionLimit(this->solLimit);

    return (static_cast<int>(std::min<long>(this->solLimit, std::numeric_limits<int>::max())));
}

void MIPSolverCbc::setSolutionLimit(long int limit) { this->solLimit = limit; }

int MIPSolverCbc::getSolutionLimit()
{
    return (static_cast<int>(std::min<long>(this->solLimit, std::numeric_limits<int>::max())));
}

void MIPSolverCbc::setTimeLimit(double seconds)
{
    if(seconds > 1e100)
        timeLimit = 1e100;
    else if(seconds < 0)
        timeLimit = 0.00001;
    else
        timeLimit = seconds;

    // The time limit given to Cbc as -sec only applies to the branch and bound, so it is given to Clp as well,
    // which otherwise solves the LP problems without any time limit
    if(osiInterface)
        osiInterface->getModelPtr()->setMaximumSeconds(timeLimit);
}

void MIPSolverCbc::setCutOff(double value)
{
    if(value == SHOT_DBL_MAX || value == SHOT_DBL_MIN)
        return;

    // Cbc minimizes also when the problem is maximized, with the signs of the objective changed, and the cutoff is
    // on the objective it minimizes. The cutoff given already includes the tolerance Dual.MIP.CutOff.Tolerance
    this->cutOff = isMinimizationProblem ? value : -value;

    env->output->outputDebug(fmt::format(
        "        Setting cutoff value to {} for {}.", value, isMinimizationProblem ? "minimization" : "maximization"));
}

void MIPSolverCbc::setCutOffAsConstraint([[maybe_unused]] double value)
{
    if(value == SHOT_DBL_MAX || value == SHOT_DBL_MIN)
        return;

    // A constant objective function, e.g., when presolve has fixed all variables, gives a constraint without variables.
    // Cbc regards it as infeasible for any negative right-hand side, without a tolerance, and the difference between
    // the cutoff and the constant can be negative due to rounding.
    if(!cutOffConstraintDefined && objectiveLinearExpression.getNumElements() == 0)
        return;

    try
    {
        if(!cutOffConstraintDefined)
        {
            if(isMinimizationProblem)
            {
                osiInterface->addRow(objectiveLinearExpression, -osiInterface->getInfinity(),
                    (value - this->objectiveConstant), "CUTOFF_C");

                env->output->outputDebug(
                    "        Setting cutoff constraint to " + Utilities::toString(value) + " for minimization.");
            }
            else
            {
                osiInterface->addRow(objectiveLinearExpression, -osiInterface->getInfinity(),
                    -1.0 * (value - this->objectiveConstant), "CUTOFF_C");

                env->output->outputDebug(
                    "        Setting cutoff constraint value to " + Utilities::toString(value) + " for maximization.");
            }

            allowRepairOfConstraint.push_back(false);

            cutOffConstraintDefined = true;
            cutOffConstraintIndex = osiInterface->getNumRows() - 1;

            if(modelCopy)
                modelCopy->setCutOffRow(cutOffConstraintIndex, isMinimizationProblem, value);

            modelUpdated = true;
        }
        else
        {
            if(isMinimizationProblem)
            {
                osiInterface->setRowUpper(cutOffConstraintIndex, value - this->objectiveConstant);

                env->output->outputDebug(
                    "        Setting cutoff constraint value to " + Utilities::toString(value) + " for minimization.");
            }
            else
            {
                osiInterface->setRowUpper(cutOffConstraintIndex, -(value - this->objectiveConstant));

                env->output->outputDebug(
                    "        Setting cutoff constraint value to " + Utilities::toString(value) + " for maximization.");
            }

            if(modelCopy)
                modelCopy->setCutOffRowValue(cutOffConstraintIndex, isMinimizationProblem, value);

            modelUpdated = true;
        }
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when setting cut off constraint value", e.what());
    }
}

void MIPSolverCbc::addMIPStart(VectorDouble point)
{
    assert(point.size() == static_cast<size_t>(this->numberOfVariables - numberOfIntegerCutVariables));

    if(partialMIPStartAdded)
    {
        env->output->outputDebug("        MIP start not added in Cbc, since it keeps only the partial start.");
        return;
    }

    MIPStart.clear();

    for(size_t i = 0; i < point.size(); i++)
    {
        MIPStart.emplace_back(variableNames.at(i).c_str(), point.at(i));
    }
}

void MIPSolverCbc::addPartialMIPStart(VectorInteger variableIndexes, VectorDouble variableValues)
{
    assert(variableIndexes.size() == variableValues.size());

    // Cbc fixes the discrete variables in the start and solves the LP for the others
    MIPStart.clear();

    for(size_t i = 0; i < variableIndexes.size(); i++)
        MIPStart.emplace_back(variableNames.at(variableIndexes[i]).c_str(), variableValues[i]);

    partialMIPStartAdded = true;
    env->output->outputDebug("        Added partial MIP starting point.");
}

void MIPSolverCbc::writeProblemToFile(std::string filename)
{
    try
    {
        if(filename.size() >= 4 && filename.compare(filename.size() - 4, 4, ".mps") == 0)
            osiInterface->writeMps(filename.c_str(), "");
        else
            osiInterface->writeLp(filename.c_str(), "", 1e-7, 10, 10, 0.0, true);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when saving model to file in Cbc", e.what());
    }
}

double MIPSolverCbc::getObjectiveValue(int solIdx)
{
    bool isMIP = getDiscreteVariableStatus();

    if(!isMIP && solIdx > 0) // LP problems only have one solution!
    {
        env->output->outputError("        Cannot obtain solution with index " + std::to_string(solIdx)
            + " in Cbc since the problem is LP/QP!");

        return (NAN);
    }

    double objectiveValue = NAN;

    if(isSolvedWithLPSolver && lpPrimalSolution.empty())
        return (objectiveValue);

    // Cannot trust Cbc to give the correct sign of the objective back se we recalculate it
    try
    {
        auto variableSolution = getVariableSolution(solIdx);
        double factor = (isMinimizationProblem) ? 1.0 : -1.0;

        objectiveValue = factor * coinModel->objectiveOffset();

        for(int i = 0; i < objectiveLinearExpression.getNumElements(); i++)
        {
            objectiveValue += factor * objectiveLinearExpression.getElements()[i]
                * variableSolution[objectiveLinearExpression.getIndices()[i]];
        }

        objectiveValue += this->objectiveConstant;
    }
    catch(std::exception& e)
    {
        env->output->outputError(
            "        Error when obtaining objective value for solution index " + std::to_string(solIdx) + " in Cbc",
            e.what());
    }

    return (objectiveValue);
}

void MIPSolverCbc::deleteMIPStarts() { MIPStart.clear(); }

bool MIPSolverCbc::createIntegerCut(IntegerCut& integerCut)
{
    // Not necessarily all discrete variables in the reformulated problem: e.g. an NLP-sourced cut built against the
    // original problem (Primal.FixedInteger.SourceProblem = OriginalProblem) only lists the original
    // problem's discrete variables, while reformulation may have added auxiliary discrete variables.
    assert(integerCut.variableValues.size() == integerCut.variableIndexes.size());
    bool allowIntegerCutRepair = env->settings->getSetting<bool>("Dual.MIP.InfeasibilityRepair.IntegerCuts");

    int numConstraintsBefore = osiInterface->getNumRows();
    int rowIndex = osiInterface->getNumRows();

    if(!canCreateIntegerCut(integerCut))
        return (false);

    try
    {
        if(integerCut.areAllVariablesBinary) // Integer cut for problem with binary variables only
        {
            size_t index = 0;
            CoinPackedVector cut;
            int numberOfOnes = 0;

            for(auto& I : integerCut.variableIndexes)
            {
                auto VAR = env->reformulatedProblem->getVariable(I);
                int variableValue = integerCut.variableValues[index];

                if(variableValue == 1.0)
                {
                    cut.insert(VAR->getIndex(), 1.0);
                    numberOfOnes++;
                }
                else if(variableValue == 0.0)
                    cut.insert(VAR->getIndex(), -1.0);
                else
                {
                    env->output->outputDebug("        Integer cut not added by Cbc ");
                    return (false);
                }

                index++;
            }

            int tmpNumConstraints = osiInterface->getNumRows();

            // The sum of the variables that are one minus those that are zero is at most the number of ones minus one,
            // which only excludes the given combination
            osiInterface->addRow(cut, -osiInterface->getInfinity(), numberOfOnes - 1.0,
                fmt::format("IC_{}", env->solutionStatistics.numberOfIntegerCuts));

            if(osiInterface->getNumRows() > tmpNumConstraints)
            {
                allowRepairOfConstraint.push_back(allowIntegerCutRepair);
                integerCuts.push_back(rowIndex);
                rowIndex++;
            }
        }
        else // Integer cut for problem with general integers
        {
            size_t index = 0;
            CoinPackedVector cut;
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
                    cut.insert(VAR->getIndex(), -1.0);
                }
                else if(variableValue == VAR->lowerBound)
                {
                    sumLB -= VAR->lowerBound;
                    cut.insert(VAR->getIndex(), 1.0);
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

                    double M1 = 2 * (variableValue - VAR->lowerBound);
                    double M2 = 2 * (VAR->upperBound - variableValue);

                    double tmpCoefficient[1] = { 0.0 };
                    int tmpConstraint[1] = { 0 };
                    osiInterface->addCol(1, tmpConstraint, tmpCoefficient, 0.0, osiInterface->getInfinity(), 0.0,
                        fmt::format("wIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                    osiInterface->addCol(1, tmpConstraint, tmpCoefficient, 0.0, osiInterface->getInfinity(), 0.0,
                        fmt::format("vIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));

                    cut.insert(wIndex, 1.0);

                    CoinPackedVector cut1a, cut1b, cut2, cut3;

                    int tmpNumConstraints = osiInterface->getNumRows();
                    cut1a.insert(VAR->getIndex(), 1.0);
                    cut1a.insert(wIndex, 1.0);
                    osiInterface->addRow(cut1a, variableValue, osiInterface->getInfinity(),
                        fmt::format("IC{}_{}_1a", env->solutionStatistics.numberOfIntegerCuts, index));

                    if(osiInterface->getNumRows() > tmpNumConstraints)
                    {
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }

                    tmpNumConstraints = osiInterface->getNumRows();
                    cut1b.insert(VAR->getIndex(), 1.0);
                    cut1b.insert(wIndex, -1.0);

                    osiInterface->addRow(cut1b, -osiInterface->getInfinity(), variableValue,
                        fmt::format("IC{}_{}_1b", env->solutionStatistics.numberOfIntegerCuts, index));

                    if(osiInterface->getNumRows() > tmpNumConstraints)
                    {
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }

                    tmpNumConstraints = osiInterface->getNumRows();
                    cut2.insert(wIndex, 1.0);
                    cut2.insert(VAR->getIndex(), -1.0);
                    cut2.insert(vIndex, M1);
                    osiInterface->addRow(cut2, -osiInterface->getInfinity(), -variableValue + M1,
                        fmt::format("IC{}_{}_2", env->solutionStatistics.numberOfIntegerCuts, index));

                    if(osiInterface->getNumRows() > tmpNumConstraints)
                    {
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }

                    tmpNumConstraints = osiInterface->getNumRows();
                    cut3.insert(wIndex, 1.0);
                    cut3.insert(VAR->getIndex(), 1.0);
                    cut3.insert(vIndex, -M2);
                    osiInterface->addRow(cut3, -osiInterface->getInfinity(), variableValue,
                        fmt::format("IC{}_{}_3", env->solutionStatistics.numberOfIntegerCuts, index));

                    if(osiInterface->getNumRows() > tmpNumConstraints)
                    {
                        allowRepairOfConstraint.push_back(false);
                        integerCuts.push_back(rowIndex);
                        rowIndex++;
                    }

                    osiInterface->setContinuous(wIndex);
                    osiInterface->setInteger(vIndex);
                    osiInterface->setColLower(wIndex, 0);
                    osiInterface->setColLower(vIndex, 0);
                    osiInterface->setColUpper(vIndex, 1);
                }

                // Also after a value at a bound, or the values of the following variables are those of earlier ones
                index++;
            }

            int tmpNumConstraints = osiInterface->getNumRows();

            osiInterface->addRow(cut, 1 - sumLB - sumUB, osiInterface->getInfinity(),
                fmt::format("IC{}_4", env->solutionStatistics.numberOfIntegerCuts));

            if(osiInterface->getNumRows() > tmpNumConstraints)
            {
                allowRepairOfConstraint.push_back(allowIntegerCutRepair);
                integerCuts.push_back(rowIndex);
                rowIndex++;
            }
        }

        if(rowIndex == numConstraintsBefore)
        {
            env->output->outputDebug("        Integer cut not added by Cbc");
            return (false);
        }

        // The last row is the one that excludes the values, and the one the repair may relax
        if(modelCopy)
            modelCopy->addIntegerCut(rowIndex - 1, integerCut.variableIndexes, integerCut.variableValues);
    }
    catch(CoinError& e)
    {
        env->output->outputError("        Error when adding term to integer cut in Cbc: ", e.message());
        return (false);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when adding term to integer cut in Cbc: ", e.what());
        return (false);
    }

    return (true);
}

VectorDouble MIPSolverCbc::getVariableSolution(int solIdx)
{
    if(isSolvedWithLPSolver)
        return (lpPrimalSolution);

    bool isMIP = getDiscreteVariableStatus();
    int numVar = cbcModel->getNumCols();
    VectorDouble solution(numVar);

    try
    {
        if(isMIP)
        {
            auto tmpSol = cbcModel->savedSolution(solIdx);
            for(int i = 0; i < numVar; i++)
            {
                solution.at(i) = tmpSol[i];
            }
        }
        else
        {
            auto tmpSol = cbcModel->bestSolution();

            for(int i = 0; i < numVar; i++)
            {
                solution.at(i) = tmpSol[i];
            }
        }
    }
    catch(std::exception& e)
    {
        env->output->outputError(
            "        Error when reading solution with index " + std::to_string(solIdx) + " in Cbc", e.what());
    }
    return (solution);
}

int MIPSolverCbc::getNumberOfSolutions()
{
    if(isSolvedWithLPSolver)
        return (lpSolutionStatus == E_ProblemSolutionStatus::Optimal ? 1 : 0);

    int numSols = 0;

    try
    {
        numSols = cbcModel->numberSavedSolutions();
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when obtaining number of solutions in Cbc", e.what());
    }

    return (numSols);
}

void MIPSolverCbc::fixVariable(int varIndex, double value) { updateVariableBound(varIndex, value, value); }

void MIPSolverCbc::updateVariableBound(int varIndex, double lowerBound, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableBounds(varIndex, lowerBound, upperBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.first == lowerBound && currentVariableBounds.second == upperBound)
        return;

    try
    {
        osiInterface->setColBounds(varIndex, lowerBound, upperBound);
        // TODO: activate these again, cf. issue #77
        // assert(osiInterface->getColLower()[varIndex] == lowerBound);
        // assert(osiInterface->getColUpper()[varIndex] == upperBound);
    }
    catch(std::exception& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex) + " in Cbc",
            e.what());
    }
}

void MIPSolverCbc::updateVariableLowerBound(int varIndex, double lowerBound)
{
    if(modelCopy)
        modelCopy->setVariableLowerBound(varIndex, lowerBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.first == lowerBound)
        return;

    try
    {
        osiInterface->setColLower(varIndex, lowerBound);
        // TODO: activate these again, cf. issue #77
        // assert(osiInterface->getColLower()[varIndex] == lowerBound);
    }
    catch(std::exception& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex) + " in Cbc",
            e.what());
    }
}

void MIPSolverCbc::updateVariableUpperBound(int varIndex, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableUpperBound(varIndex, upperBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.second == upperBound)
        return;

    try
    {
        osiInterface->setColUpper(varIndex, upperBound);
        // TODO: activate these again, cf. issue #77
        // assert(osiInterface->getColUpper()[varIndex] == upperBound);
    }
    catch(std::exception& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex) + " in Cbc",
            e.what());
    }
}

PairDouble MIPSolverCbc::getCurrentVariableBounds(int varIndex)
{
    PairDouble tmpBounds;

    try
    {
        tmpBounds.first = osiInterface->getColLower()[varIndex];
        tmpBounds.second = osiInterface->getColUpper()[varIndex];
    }
    catch(std::exception& e)
    {
        env->output->outputError(
            "        Error when obtaining variable bounds for variable index" + std::to_string(varIndex) + " in Cbc",
            e.what());
    }

    return (tmpBounds);
}

double MIPSolverCbc::getUnboundedVariableBoundValue() { return capabilities.unboundedVariableBound; }

VectorDouble MIPSolverCbc::getConstraintDualSolution()
{
    if(isSolvedWithLPSolver)
        return (lpDualSolution);

    // A problem with discrete variables has no dual values
    if(!cbcModel || !cbcModel->solver() || isProblemDiscrete)
        return { };

    auto solver = cbcModel->solver();
    const double* values = solver->getRowPrice();

    if(values == nullptr)
        return { };

    return (VectorDouble(values, values + solver->getNumRows()));
}

double MIPSolverCbc::getDualObjectiveValue()
{
    bool isMIP = getDiscreteVariableStatus();
    double objVal = (isMinimizationProblem ? SHOT_DBL_MIN : SHOT_DBL_MAX);

    if(isSolvedWithLPSolver)
        return (lpSolutionStatus == E_ProblemSolutionStatus::Optimal ? getObjectiveValue() : objVal);

    if(!isDualBoundAvailable(getSolutionStatus(), isMIP))
        return (objVal);

    // When the time limit is reached before the first node has been solved, the best possible objective value of Cbc
    // can be the objective value of an LP relaxation that was not solved, e.g., 2.8e12 for a problem with the optimal
    // value 8092.5, so it is not a bound
    if(cbcModel->isSecondsLimitReached() && cbcModel->getNodeCount() == 0)
        return (objVal);

    try
    {
        if(isMIP)
        {
            objVal = cbcModel->getBestPossibleObjValue();
            if(!isMinimizationProblem)
                objVal *= -1.0;
        }
        else if(getSolutionStatus() == E_ProblemSolutionStatus::Optimal)
        {
            objVal = getObjectiveValue();
        }
        else
        {
            objVal = cbcModel->getBestPossibleObjValue();
        }
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when obtaining dual objective value in Cbc", e.what());
    }

    return (objVal);
}

// Primal.Tolerance.TrustLinearConstraintValues is turned off with Cbc as a recommended value in SolverSettings.cpp, so
// that creating an auxiliary instance does not change the settings
void MIPSolverCbc::checkParameters() { }

int MIPSolverCbc::getNumberOfExploredNodes()
{
    try
    {
        return (cbcModel->getNodeCount());
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when getting number of explored nodes", e.what());
        return 0;
    }
}

std::string SolverVersions::getCbcVersion() { return (CBC_VERSION); }

std::string MIPSolverCbc::getSolverVersion() { return (SolverVersions::getCbcVersion()); }

int MIPSolverCbc::getNumberOfThreads()
{
    if(!cbcModel || !cbcModel->haveMultiThreadSupport())
        return (1);

    int threads = getNumberOfThreadsSetting();

    // Cbc runs serially if zero threads are given, so the automatic number of threads is one per logical core, as
    // with the other MIP solvers
    if(threads == 0)
        threads = std::max(1, static_cast<int>(std::thread::hardware_concurrency()));

    return (threads);
}

int CbcMessageHandler::print()
{
    if(!env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
        return 0;

    auto lines = Utilities::splitStringByCharacter(CoinMessageHandler::messageBuffer(), '\n');

    for(auto const& line : lines)
        env->output->outputInfo(fmt::format("      | {} ", line));

    return 0;
}
double MIPSolverCbc::getConstraintUpperBound(int constraintIndex)
{
    return (osiInterface->getRowUpper()[constraintIndex]);
}

bool MIPSolverCbc::setConstraintUpperBound(int constraintIndex, double upperBound)
{
    osiInterface->setRowUpper(constraintIndex, upperBound >= 1e20 ? osiInterface->getInfinity() : upperBound);

    if(modelCopy)
        modelCopy->setRowUpperBound(constraintIndex, upperBound >= 1e20 ? SHOT_DBL_MAX : upperBound);

    return (true);
}

} // namespace SHOT
