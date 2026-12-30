/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverSCIP.h"
#include "MIPSolutionCheck.h"
#include "SCIPLPSolver.h"

#include "../DualSolver.h"
#include "../SolverVersions.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/Problem.h"
#include "../Model/ObjectiveFunction.h"

#include "scip/cons_nonlinear.h"
#include "scip/scip.h"
#include "scip/scipdefplugins.h"
#include "scip/struct_primal.h"
#include "scip/struct_scip.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

// The data of SHOT's event and message handlers in SCIP, which SCIP declares but leaves to be defined. They refer to
// the solver, which owns the SCIP instance, and not to the environment, which would then be kept by its own dual
// solver.
struct SCIP_EventhdlrData
{
    SHOT::MIPSolverSCIP* solver;
};

struct SCIP_MessagehdlrData
{
    SHOT::MIPSolverSCIP* solver;
};

namespace SHOT
{

namespace
{
    // The value of SCIP's parameter numerics/epsilon when artificial bounds have been removed
    constexpr double smallestCoefficientWithoutBounds = 1e-12;

    // Throws when a SCIP function fails, so that the calls do not each need their own error handling
    void scipCall(SCIP_RETCODE returnCode, const char* function)
    {
        if(returnCode != SCIP_OKAY)
            throw std::runtime_error(fmt::format("SCIP error {} in {}", static_cast<int>(returnCode), function));
    }

#define SCIP_CHECK(x) scipCall((x), #x)

    // The events at which SHOT's termination is checked, also during presolving and the LPs of a node, as the other MIP
    // solvers do in their callbacks
#define SHOT_EVENTTYPES                                                                                                \
    (SCIP_EVENTTYPE_NODESOLVED | SCIP_EVENTTYPE_BESTSOLFOUND | SCIP_EVENTTYPE_LPSOLVED | SCIP_EVENTTYPE_PRESOLVEROUND)

    // Interrupts the solve when SHOT terminates, e.g., through a callback, and records the number of nodes
    SCIP_DECL_EVENTEXEC(eventExecSHOT)
    {
        (void)event;
        (void)eventdata;

        auto data = SCIPeventhdlrGetData(eventhdlr);

        if(data->solver->terminationHelper && data->solver->terminationHelper->isForMainDualMIPSolver
            && data->solver->env->results->getNumberOfIterations() > 0)
        {
            auto currentIteration = data->solver->env->results->getCurrentIteration();
            currentIteration->numberOfExploredNodes = static_cast<int>(SCIPgetNNodes(scip));
            currentIteration->numberOfOpenNodes = SCIPgetNNodesLeft(scip);
        }

        if(data->solver->terminationHelper && data->solver->terminationHelper->checkTermination())
        {
            data->solver->env->output->outputDebug("        Terminated by user.");
            SCIP_CALL(SCIPinterruptSolve(scip));
        }

        return (SCIP_OKAY);
    }

    SCIP_DECL_EVENTINIT(eventInitSHOT)
    {
        SCIP_CALL(SCIPcatchEvent(scip, SHOT_EVENTTYPES, eventhdlr, nullptr, nullptr));

        return (SCIP_OKAY);
    }

    SCIP_DECL_EVENTEXIT(eventExitSHOT)
    {
        SCIP_CALL(SCIPdropEvent(scip, SHOT_EVENTTYPES, eventhdlr, nullptr, -1));

        return (SCIP_OKAY);
    }

    SCIP_DECL_EVENTFREE(eventFreeSHOT)
    {
        (void)scip;

        delete SCIPeventhdlrGetData(eventhdlr);
        SCIPeventhdlrSetData(eventhdlr, nullptr);

        return (SCIP_OKAY);
    }

    // Writes the output of SCIP to SHOT's log, indented as the output of the other MIP solvers. SCIP also writes
    // files, e.g. of the problem, through the message handler, which are written as they are.
    void writeMessage(SCIP_MESSAGEHDLR* messagehdlr, FILE* file, const char* message, bool isWarning)
    {
        if(message == nullptr)
            return;

        if(file != nullptr && file != stdout && file != stderr)
        {
            fputs(message, file);
            return;
        }

        auto data = (SCIPmessagehdlrGetData(messagehdlr));

        if(data == nullptr)
            return;

        for(auto& line : Utilities::splitStringByCharacter(std::string(message), '\n'))
        {
            if(line.empty())
                continue;

            if(isWarning)
                data->solver->env->output->outputDebug(fmt::format("      | {} ", line));
            else
                data->solver->env->output->outputInfo(fmt::format("      | {} ", line));
        }
    }

    SCIP_DECL_MESSAGEINFO(messageInfoSHOT) { writeMessage(messagehdlr, file, msg, false); }

    SCIP_DECL_MESSAGEWARNING(messageWarningSHOT) { writeMessage(messagehdlr, file, msg, true); }

    SCIP_DECL_MESSAGEDIALOG(messageDialogSHOT) { writeMessage(messagehdlr, file, msg, false); }

    SCIP_DECL_MESSAGEHDLRFREE(messageFreeSHOT)
    {
        // SCIPmessagehdlrGetData is a macro without outer parentheses in optimized builds of SCIP
        delete(SCIPmessagehdlrGetData(messagehdlr));
        SCIP_CALL(SCIPmessagehdlrSetData(messagehdlr, nullptr));

        return (SCIP_OKAY);
    }

    // The environment of the SCIP calls running in this thread, whose log gets SCIP's error messages
    thread_local SHOT::Environment* currentEnvironment = nullptr;

    // SCIP prints the location and the text of an error message separately, so they are collected into lines
    thread_local std::string errorLine;

    // SCIP prints its error messages through one method for the whole process, and not through the message handler.
    // They are written to the debug log, since SHOT handles the errors, e.g., by solving the problem again.
    SCIP_DECL_ERRORPRINTING(errorPrintingSHOT)
    {
        (void)data;

        if(currentEnvironment == nullptr)
        {
            fputs(msg, file != nullptr ? file : stderr);
            return;
        }

        errorLine += msg;

        for(auto position = errorLine.find('\n'); position != std::string::npos; position = errorLine.find('\n'))
        {
            auto line = errorLine.substr(0, position);
            errorLine.erase(0, position + 1);

            if(!line.empty())
                currentEnvironment->output->outputDebug(fmt::format("      | {} ", line));
        }
    }

    // Sets the environment that gets SCIP's error messages while SCIP is called
    struct ErrorPrintingScope
    {
        SHOT::Environment* previousEnvironment;

        ErrorPrintingScope(SHOT::Environment* environment) : previousEnvironment(currentEnvironment)
        {
            currentEnvironment = environment;
            SCIPmessageSetErrorPrinting(errorPrintingSHOT, nullptr);
        }

        ~ErrorPrintingScope() { currentEnvironment = previousEnvironment; }
    };

    // SHOT's infinite bounds are given to SCIP as its infinity
    double toSCIPBound(SCIP* scip, double value)
    {
        if(value >= SCIPinfinity(scip))
            return (SCIPinfinity(scip));

        if(value <= -SCIPinfinity(scip))
            return (-SCIPinfinity(scip));

        return (value);
    }

    // The number of partial solutions that SCIP keeps for the next solve. SCIPgetNPartialSols() is declared in
    // SCIP 10.1, but not exported from its library, so the number is read from SCIP's data structure.
    int getNumberOfPartialSolutions(SCIP* scip) { return (scip->origprimal->npartialsols); }

    // How restrictive a variable type is, where a binary variable is the most restrictive
    int getTypeRestrictiveness(SCIP_VARTYPE type)
    {
        switch(type)
        {
        case SCIP_VARTYPE_BINARY:
            return (2);
        case SCIP_VARTYPE_CONTINUOUS:
            return (0);
        default:
            return (1);
        }
    }
} // namespace

void MIPSolverSCIP::SCIPInstance::SCIPDeleter::operator()(SCIP* scip) const { SCIPfree(&scip); }

MIPSolverSCIP::MIPSolverSCIP(EnvironmentPtr envPtr)
{
    env = envPtr;
    terminationHelper = std::make_unique<SCIPTerminationHelper>(env);
}

MIPSolverSCIP::~MIPSolverSCIP() = default;

bool MIPSolverSCIP::initializeProblem()
{
    discreteVariablesActivated = true;
    repairableCuts.clear();

    if(!alreadyInitialized)
    {
        prevSolutionLimit = 1;
        alreadyInitialized = true;
    }

    cachedSolutionHasChanged = true;
    isVariablesFixed = false;

    initializeModelCopy();
    checkParameters();

    return (true);
}

bool MIPSolverSCIP::addVariable(
    std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound)
{
    bool isSemiVariable = (type == E_VariableType::Semicontinuous || type == E_VariableType::Semiinteger);

    if(isSemiVariable && semiBound < 0.0)
    {
        env->output->outputError(" Negative semi-variable branches are not supported by SHOT's SCIP interface.");
        return (false);
    }

    if(modelCopy)
        modelCopy->setVariable(numberOfVariables, name, type, lowerBound, upperBound, semiBound);

    // A semi-variable is zero or in [semiBound, upperBound], so its lower bound is semiBound
    if(isSemiVariable)
        lowerBound = semiBound;

    if(lowerBound < -getUnboundedVariableBoundValue())
        lowerBound = -getUnboundedVariableBoundValue();

    if(upperBound > getUnboundedVariableBoundValue())
        upperBound = getUnboundedVariableBoundValue();

    if(type != E_VariableType::Real)
        isProblemDiscrete = true;

    variableTypes.push_back(type);
    variableNames.push_back(name);
    variableLowerBounds.push_back(lowerBound);
    variableUpperBounds.push_back(upperBound);
    currentLowerBounds.push_back(lowerBound);
    currentUpperBounds.push_back(upperBound);
    objectiveCoefficients.push_back(0.0);
    numberOfVariables++;

    return (true);
}

bool MIPSolverSCIP::initializeObjective()
{
    std::fill(objectiveCoefficients.begin(), objectiveCoefficients.end(), 0.0);
    objectiveQuadraticTerms.clear();
    objectiveConstant = 0.0;

    // The quadratic terms of the objective function are not changed in an instance
    rebuildInstance = true;

    if(modelCopy)
        modelCopy->clearObjective();

    return (true);
}

bool MIPSolverSCIP::addLinearTermToObjective(double coefficient, int variableIndex)
{
    objectiveCoefficients.at(variableIndex) += coefficient;

    if(modelCopy)
        modelCopy->addObjectiveLinearTerm(variableIndex, coefficient);

    return (true);
}

bool MIPSolverSCIP::addQuadraticTermToObjective(double coefficient, int firstVariableIndex, int secondVariableIndex)
{
    objectiveQuadraticTerms.push_back(QuadraticTerm { firstVariableIndex, secondVariableIndex, coefficient });
    hasQuadraticObjective = true;

    if(modelCopy)
        modelCopy->addObjectiveQuadraticTerm(firstVariableIndex, secondVariableIndex, coefficient);

    return (true);
}

bool MIPSolverSCIP::finalizeObjective(bool isMinimize, double constant)
{
    objectiveConstant = constant;
    isMinimizationProblem = isMinimize;

    if(modelCopy)
        modelCopy->setObjectiveConstant(constant);

    return (true);
}

bool MIPSolverSCIP::replaceLinearObjective(const std::vector<PairIndexValue>& terms, bool isMinimize, double constant)
{
    if(hasQuadraticObjective)
        return (false);

    // The coefficients changed temporarily for an unbounded dual problem are not restored over the new ones
    objectiveCoefficientsToRestore.clear();

    std::fill(objectiveCoefficients.begin(), objectiveCoefficients.end(), 0.0);

    for(auto& T : terms)
        objectiveCoefficients.at(T.index) += T.value;

    // The coefficients, the direction and the constant are changed in the instance before the next solve, without
    // creating a new instance as initializeObjective() does
    objectiveConstant = constant;
    isMinimizationProblem = isMinimize;

    if(modelCopy)
        modelCopy->replaceLinearObjective(terms, constant);

    return (true);
}

bool MIPSolverSCIP::initializeConstraint()
{
    currentConstraintTerms.clear();
    currentConstraintQuadraticTerms.clear();

    if(modelCopy)
        modelCopy->beginRow();

    return (true);
}

bool MIPSolverSCIP::addLinearTermToConstraint(double coefficient, int variableIndex)
{
    currentConstraintTerms[variableIndex] += coefficient;

    if(modelCopy)
        modelCopy->addRowLinearTerm(variableIndex, coefficient);

    return (true);
}

bool MIPSolverSCIP::addQuadraticTermToConstraint(double coefficient, int firstVariableIndex, int secondVariableIndex)
{
    currentConstraintQuadraticTerms.push_back(QuadraticTerm { firstVariableIndex, secondVariableIndex, coefficient });
    hasQuadraticConstraint = true;

    if(modelCopy)
        modelCopy->addRowQuadraticTerm(firstVariableIndex, secondVariableIndex, coefficient);

    return (true);
}

bool MIPSolverSCIP::finalizeConstraint(std::string name, double valueLHS, double valueRHS, double constant)
{
    if(modelCopy)
        modelCopy->endRow(name, valueLHS, valueRHS, constant);

    VectorInteger indexes;
    VectorDouble coefficients;

    for(auto& [index, coefficient] : currentConstraintTerms)
    {
        indexes.push_back(index);
        coefficients.push_back(coefficient);
    }

    // The sides are swapped if they are given in the opposite order, as in the other MIP solvers
    if(valueLHS > valueRHS)
        std::swap(valueLHS, valueRHS);

    double lhs = (valueLHS > SHOT_DBL_MIN) ? valueLHS - constant : -1e20;
    double rhs = (valueRHS < SHOT_DBL_MAX) ? valueRHS - constant : 1e20;

    if(currentConstraintQuadraticTerms.empty())
    {
        addRow(name, indexes, coefficients, lhs, rhs, false);
    }
    else
    {
        quadraticRows.push_back(
            Row { name, std::move(indexes), std::move(coefficients), lhs, rhs, currentConstraintQuadraticTerms });
        modelUpdated = true;
    }

    numberOfConstraints++;

    return (true);
}

bool MIPSolverSCIP::finalizeProblem()
{
    if(env->settings->getSetting<bool>("Dual.TreeStrategy.Multi.Reinitialize"))
    {
        int setSolLimit;
        bool isMIP = getDiscreteVariableStatus();

        if(isMainDualMIPSolver() && env->results->getNumberOfIterations() > 0)
        {
            setSolLimit = env->results->getCurrentIteration()->usedMIPSolutionLimit;
            isMIP = env->results->getCurrentIteration()->isMIP();
        }
        else
        {
            setSolLimit = env->settings->getSetting<int>("Dual.MIP.SolutionLimit.Initial");
        }

        setSolutionLimit(setSolLimit);

        if(!isMIP)
            activateDiscreteVariables(false);
    }

    modelUpdated = true;

    return (true);
}

// The settings are given to SCIP before every solve
void MIPSolverSCIP::initializeSolverSettings()
{
    // Only warned about once, for the main dual MIP solver
    if(isMainDualMIPSolver() && env->settings->getSetting<int>("Dual.MIP.NumberOfThreads") > 1)
        env->output->outputWarning(" SCIP solves the MIP problems with one thread, so Dual.MIP.NumberOfThreads is "
                                   "ignored.");
}

int MIPSolverSCIP::addRow(const std::string& name, VectorInteger variableIndexes, VectorDouble coefficients, double lhs,
    double rhs, bool allowRepair)
{
    rows.push_back(Row { name, std::move(variableIndexes), std::move(coefficients), lhs, rhs, { } });
    allowRepairOfConstraint.push_back(allowRepair);
    modelUpdated = true;

    return (static_cast<int>(rows.size()) - 1);
}

int MIPSolverSCIP::addLinearConstraint(
    const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan, bool allowRepair)
{
    VectorInteger indexes;
    VectorDouble coefficients;

    for(auto& [index, coefficient] : elements)
    {
        if(coefficient == 0.0)
            continue;

        indexes.push_back(index);
        coefficients.push_back(coefficient);
    }

    int rowIndex = isGreaterThan ? addRow(name, indexes, coefficients, -constant, 1e20, allowRepair)
                                 : addRow(name, indexes, coefficients, -1e20, -constant, allowRepair);

    if(modelCopy)
    {
        modelCopy->setRow(rowIndex, name, elements, isGreaterThan ? -constant : -SHOT_DBL_MAX,
            isGreaterThan ? SHOT_DBL_MAX : -constant);
    }

    return (rowIndex);
}

bool MIPSolverSCIP::addSpecialOrderedSet(E_SOSType type, VectorInteger variableIndexes, VectorDouble variableWeights)
{
    // A special ordered set makes the problem discrete, also without discrete variables
    isProblemDiscrete = true;

    if(variableWeights.size() == 0)
    {
        variableWeights.resize(variableIndexes.size());

        for(size_t i = 0; i < variableIndexes.size(); i++)
            variableWeights[i] = static_cast<double>(i + 1);
    }

    assert(variableWeights.size() == variableIndexes.size());

    if(modelCopy)
        modelCopy->addSpecialOrderedSet(type, variableIndexes, variableWeights);

    specialOrderedSets.push_back(SpecialOrderedSet { type, std::move(variableIndexes), std::move(variableWeights) });
    modelUpdated = true;

    return (true);
}

bool MIPSolverSCIP::createIntegerCut(IntegerCut& integerCut)
{
    bool allowIntegerCutRepair = env->settings->getSetting<bool>("Dual.MIP.InfeasibilityRepair.IntegerCuts");

    if(!canCreateIntegerCut(integerCut))
        return (false);

    // The cut sum(terms) + constant >= 1, where the terms are variables at a bound, and the auxiliary variable w with
    // |x - value| = w for the other variables
    std::map<int, double> cutTerms;
    double cutConstant = 0.0;
    size_t index = 0;

    for(auto& I : integerCut.variableIndexes)
    {
        auto VAR = env->reformulatedProblem->getVariable(I);
        int variableValue = integerCut.variableValues[index];

        assert(VAR->properties.type == E_VariableType::Binary || VAR->properties.type == E_VariableType::Integer
            || VAR->properties.type == E_VariableType::Semiinteger);

        if(variableValue == VAR->upperBound)
        {
            cutTerms[I] -= 1.0;
            cutConstant += variableValue;
        }
        else if(variableValue == VAR->lowerBound)
        {
            cutTerms[I] += 1.0;
            cutConstant -= variableValue;
        }
        else
        {
            auto name = fmt::format("IC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index);

            int w = numberOfVariables;
            addVariable("w" + name, E_VariableType::Real, 0.0, getUnboundedVariableBoundValue(), 0.0);
            int v = numberOfVariables;
            addVariable("v" + name, E_VariableType::Binary, 0.0, 1.0, 0.0);
            numberOfIntegerCutVariables += 2;

            cutTerms[w] += 1.0;

            double M1 = 2 * (variableValue - VAR->lowerBound);
            double M2 = 2 * (VAR->upperBound - variableValue);

            // -w <= x - value, x - value <= w, w <= x - value + M1 * (1 - v) and w <= value - x + M2 * v
            integerCuts.push_back(addRow(name + "_1a", { I, w }, { 1.0, 1.0 }, variableValue, 1e20, false));
            integerCuts.push_back(addRow(name + "_1b", { I, w }, { 1.0, -1.0 }, -1e20, variableValue, false));
            integerCuts.push_back(
                addRow(name + "_2", { w, I, v }, { 1.0, -1.0, M1 }, -1e20, M1 - variableValue, false));
            integerCuts.push_back(
                addRow(name + "_3", { w, I, v }, { 1.0, 1.0, -M2 }, -1e20, static_cast<double>(variableValue), false));
        }

        index++;
    }

    VectorInteger indexes;
    VectorDouble coefficients;

    for(auto& [variableIndex, coefficient] : cutTerms)
    {
        if(coefficient == 0.0)
            continue;

        indexes.push_back(variableIndex);
        coefficients.push_back(coefficient);
    }

    int cutRowIndex = addRow(fmt::format("IC{}_4", env->solutionStatistics.numberOfIntegerCuts), indexes, coefficients,
        1.0 - cutConstant, 1e20, allowIntegerCutRepair);
    integerCuts.push_back(cutRowIndex);

    // The row that excludes the values, and the one the repair may relax
    if(modelCopy)
        modelCopy->addIntegerCut(cutRowIndex, integerCut.variableIndexes, integerCut.variableValues);

    return (true);
}

std::unique_ptr<MIPSolverSCIP::SCIPInstance> MIPSolverSCIP::createInstance(
    bool allowDualReductions, const std::map<int, double>* repairPenalties, std::map<int, SCIP_VAR*>* repairSlacks)
{
    auto result = std::make_unique<SCIPInstance>();
    bool isRepair = (repairPenalties != nullptr);

    SCIP* scip = nullptr;
    SCIP_CHECK(SCIPcreate(&scip));
    result->scip.reset(scip);

    // The output is written to SHOT's log, or not at all
    bool showOutput = !isRepair && env->settings->getSetting<bool>("Output.Console.DualSolver.Show");

    // The data of the handlers is owned here until SCIP frees it through their free callbacks
    auto messageData = std::make_unique<SCIP_MessagehdlrData>(SCIP_MessagehdlrData { this });
    SCIP_MESSAGEHDLR* messageHandler = nullptr;
    SCIP_CHECK(SCIPmessagehdlrCreate(&messageHandler, TRUE, nullptr, !showOutput, messageWarningSHOT, messageDialogSHOT,
        messageInfoSHOT, messageFreeSHOT, messageData.get()));
    static_cast<void>(messageData.release());

    // The instance keeps a reference to the handler, which is released here also when setting it fails
    std::unique_ptr<SCIP_MESSAGEHDLR, void (*)(SCIP_MESSAGEHDLR*)> messageHandlerReference(
        messageHandler, [](SCIP_MESSAGEHDLR* handler) { SCIPmessagehdlrRelease(&handler); });
    SCIP_CHECK(SCIPsetMessagehdlr(scip, messageHandler));
    messageHandlerReference.reset();

    SCIP_CHECK(SCIPincludeDefaultPlugins(scip));

    auto eventData = std::make_unique<SCIP_EventhdlrData>(SCIP_EventhdlrData { this });
    SCIP_EVENTHDLR* eventHandler = nullptr;
    SCIP_CHECK(SCIPincludeEventhdlrBasic(
        scip, &eventHandler, "shot", "Termination and node counts of SHOT", eventExecSHOT, eventData.get()));
    SCIP_CHECK(SCIPsetEventhdlrFree(scip, eventHandler, eventFreeSHOT));
    static_cast<void>(eventData.release());

    SCIP_CHECK(SCIPsetEventhdlrInit(scip, eventHandler, eventInitSHOT));
    SCIP_CHECK(SCIPsetEventhdlrExit(scip, eventHandler, eventExitSHOT));

    setParameters(scip, allowDualReductions, isRepair);

    SCIP_CHECK(SCIPcreateProbBasic(scip, "SHOT"));

    updateModel(*result, repairPenalties, repairSlacks);

    bool hasCutOff = cutOffDefined && std::abs(cutOff) < getUnboundedVariableBoundValue();

    // The repair must find a solution that is better than the cutoff, or it finds that no constraint needs to be
    // relaxed. Without a cutoff constraint in the model, the objective function is bounded by a constraint.
    if(isRepair && hasCutOff && !cutOffConstraintDefined)
    {
        std::vector<SCIP_VAR*> constraintVariables;
        VectorInteger indexes;
        VectorDouble coefficients;

        for(int i = 0; i < numberOfVariables; i++)
        {
            if(objectiveCoefficients[i] == 0.0)
                continue;

            constraintVariables.push_back(result->variables[i]);
            indexes.push_back(i);
            coefficients.push_back(objectiveCoefficients[i]);
        }

        double bound = cutOff - objectiveConstant;

        if(objectiveQuadraticTerms.empty())
        {
            SCIP_CONS* constraint = nullptr;
            SCIP_CHECK(SCIPcreateConsBasicLinear(scip, &constraint, "CUTOFF_REPAIR",
                static_cast<int>(constraintVariables.size()), constraintVariables.data(), coefficients.data(),
                isMinimizationProblem ? -SCIPinfinity(scip) : bound,
                isMinimizationProblem ? bound : SCIPinfinity(scip)));
            SCIP_CHECK(SCIPaddCons(scip, constraint));
            SCIP_CHECK(SCIPreleaseCons(scip, &constraint));
        }
        else
        {
            addQuadraticConstraint(scip, result->variables, "CUTOFF_REPAIR", indexes, coefficients,
                objectiveQuadraticTerms, isMinimizationProblem ? -1e20 : bound, isMinimizationProblem ? bound : 1e20);
        }
    }

    return (result);
}

void MIPSolverSCIP::setParameters(SCIP* scip, bool allowDualReductions, bool isRepair)
{
    // The parameters of an earlier solve, e.g., the numerics emphasis, are not kept
    SCIP_CHECK(SCIPresetParams(scip));

    // The emphases are set before SHOT's parameters, so that SHOT's tolerances are kept and the presolving and
    // heuristics settings override those of the emphases when they are not the default
    switch(env->settings->getSetting<int>("Subsolver.SCIP.MIPEmphasis"))
    {
    case 1:
        SCIP_CHECK(SCIPsetEmphasis(scip, SCIP_PARAMEMPHASIS_FEASIBILITY, TRUE));
        break;
    case 2:
        SCIP_CHECK(SCIPsetEmphasis(scip, SCIP_PARAMEMPHASIS_OPTIMALITY, TRUE));
        break;
    case 3:
        SCIP_CHECK(SCIPsetEmphasis(scip, SCIP_PARAMEMPHASIS_HARDLP, TRUE));
        break;
    default:
        break;
    }

    if(useNumericsEmphasis || env->settings->getSetting<bool>("Subsolver.SCIP.NumericFocus"))
        SCIP_CHECK(SCIPsetEmphasis(scip, SCIP_PARAMEMPHASIS_NUMERICS, TRUE));

    bool showOutput = !isRepair && env->settings->getSetting<bool>("Output.Console.DualSolver.Show");
    SCIP_CHECK(SCIPsetIntParam(scip, "display/verblevel", showOutput ? SCIP_VERBLEVEL_NORMAL : SCIP_VERBLEVEL_NONE));

    // Limits and tolerances
    SCIP_CHECK(SCIPsetRealParam(scip, "limits/time", std::max(0.0, std::min(timeLimit, 1e20))));

    SCIP_CHECK(SCIPsetRealParam(
        scip, "limits/gap", getToleranceForSolver("Termination.ObjectiveGap.Relative", 0.0, 1e20, "limits/gap")));
    SCIP_CHECK(SCIPsetRealParam(
        scip, "limits/absgap", getToleranceForSolver("Termination.ObjectiveGap.Absolute", 0.0, 1e20, "limits/absgap")));

    // SCIP regards coefficients smaller than this as zero, which is not valid for a variable without bounds
    if(env->dualSolver->hasRemovedArtificialBounds)
        SCIP_CHECK(SCIPsetRealParam(scip, "numerics/epsilon", smallestCoefficientWithoutBounds));

    // SCIP's integrality tolerance is its feasibility tolerance
    SCIP_CHECK(SCIPsetRealParam(scip, "numerics/feastol",
        std::min(getToleranceForSolver("Primal.Tolerance.LinearConstraint", 1e-17, 1e-3, "numerics/feastol"),
            getToleranceForSolver("Primal.Tolerance.Integer", 1e-17, 1e-3, "numerics/feastol"))));
    SCIP_CHECK(SCIPsetRealParam(scip, "numerics/dualfeastol",
        getToleranceForSolver("Dual.MIP.OptimalityTolerance", 1e-17, 1e-3, "numerics/dualfeastol")));

    // The number of solutions SCIP keeps, which are the solutions given to SHOT
    SCIP_CHECK(SCIPsetIntParam(
        scip, "limits/maxsol", std::max(1, env->settings->getSetting<int>("Dual.MIP.SolutionPool.Capacity"))));

    if(int nodeLimit = env->settings->getSetting<int>("Dual.MIP.NodeLimit"); nodeLimit > 0)
        SCIP_CHECK(SCIPsetLongintParam(scip, "limits/totalnodes", static_cast<SCIP_Longint>(nodeLimit)));

    // The random seed, where zero means that the default of the solver is kept
    if(int randomSeed = env->settings->getSetting<int>("Dual.MIP.RandomSeed"); randomSeed > 0)
        SCIP_CHECK(SCIPsetIntParam(scip, "randomization/randomseedshift", randomSeed));

    switch(disablePresolve ? 0 : env->settings->getSetting<int>("Subsolver.SCIP.Presolve"))
    {
    case 0:
        SCIP_CHECK(SCIPsetPresolving(scip, SCIP_PARAMSETTING_OFF, TRUE));
        break;
    case 1:
        SCIP_CHECK(SCIPsetPresolving(scip, SCIP_PARAMSETTING_FAST, TRUE));
        break;
    case 3:
        SCIP_CHECK(SCIPsetPresolving(scip, SCIP_PARAMSETTING_AGGRESSIVE, TRUE));
        break;
    default:
        break;
    }

    // The MILP presolver of SCIP 10.1 can end with a solution that is not optimal when the problem is unbounded, and
    // SCIP then reports it as optimal, which would give an invalid dual bound. SCIP only has this presolver, and its
    // parameters, if it has been built with PaPILO.
    if(SCIPgetParam(scip, "presolving/milp/maxrounds") != nullptr
        && (env->dualSolver->hasRemovedArtificialBounds
            || (hasDualAuxiliaryObjectiveVariable()
                && isVariableUnboundedInSolver(getDualAuxiliaryObjectiveVariableIndex()))))
        SCIP_CHECK(SCIPsetIntParam(scip, "presolving/milp/maxrounds", 0));

    switch(env->settings->getSetting<int>("Subsolver.SCIP.Heuristics"))
    {
    case 0:
        SCIP_CHECK(SCIPsetHeuristics(scip, SCIP_PARAMSETTING_OFF, TRUE));
        break;
    case 1:
        SCIP_CHECK(SCIPsetHeuristics(scip, SCIP_PARAMSETTING_FAST, TRUE));
        break;
    case 3:
        SCIP_CHECK(SCIPsetHeuristics(scip, SCIP_PARAMSETTING_AGGRESSIVE, TRUE));
        break;
    default:
        break;
    }

    if(!env->settings->getSetting<bool>("Subsolver.SCIP.MIPAllowRestart"))
        SCIP_CHECK(SCIPsetIntParam(scip, "presolving/maxrestarts", 0));

    // A feasible point of an unbounded problem does not need the symmetry handling, which can add very many
    // constraints when the objective variable is fixed at its bound, and the sub-NLP heuristic can then get stuck in
    // a factorization of Ipopt past the time limit
    if(!env->settings->getSetting<bool>("Subsolver.SCIP.MIPDetectSymmetry") || isSearchingFeasiblePoint)
        SCIP_CHECK(SCIPsetIntParam(scip, "misc/usesymmetry", 0));

    // Dual reductions can make SCIP report a problem as infeasible or unbounded without telling which
    if(!allowDualReductions)
    {
        SCIP_CHECK(SCIPsetBoolParam(scip, "misc/allowstrongdualreds", FALSE));
        SCIP_CHECK(SCIPsetBoolParam(scip, "misc/allowweakdualreds", FALSE));
    }
}

void MIPSolverSCIP::updateVariable(SCIPInstance& scipInstance, int index, bool isRepair)
{
    SCIP* scip = scipInstance.scip.get();
    SCIP_VARTYPE type = SCIP_VARTYPE_CONTINUOUS;

    if(discreteVariablesActivated)
    {
        if(variableTypes[index] == E_VariableType::Binary)
            type = SCIP_VARTYPE_BINARY;
        else if(variableTypes[index] == E_VariableType::Integer || variableTypes[index] == E_VariableType::Semiinteger)
            type = SCIP_VARTYPE_INTEGER;
    }

    // A binary variable in SCIP must have bounds in [0, 1]
    if(type == SCIP_VARTYPE_BINARY && (currentLowerBounds[index] < 0.0 || currentUpperBounds[index] > 1.0))
        type = SCIP_VARTYPE_INTEGER;

    // A semi-variable can also be zero, which is its lower bound in SCIP, and in the relaxation it is in
    // [0, upperBound]
    bool isSemiVariable = (variableTypes[index] == E_VariableType::Semicontinuous
        || variableTypes[index] == E_VariableType::Semiinteger);
    double lowerBound
        = toSCIPBound(scip, isSemiVariable ? std::min(0.0, currentLowerBounds[index]) : currentLowerBounds[index]);
    double upperBound = toSCIPBound(scip, currentUpperBounds[index]);
    double objectiveCoefficient = isRepair ? 0.0 : objectiveCoefficients[index];

    if(index >= static_cast<int>(scipInstance.variables.size()))
    {
        SCIP_VAR* variable = nullptr;
        SCIP_CHECK(SCIPcreateVarBasic(
            scip, &variable, variableNames[index].c_str(), lowerBound, upperBound, objectiveCoefficient, type));
        SCIP_CHECK(SCIPaddVar(scip, variable));

        scipInstance.variables.push_back(variable);
        scipInstance.semiConstraints.push_back(nullptr);
        scipInstance.semiBounds.push_back(0.0);

        SCIP_CHECK(SCIPreleaseVar(scip, &variable));
    }
    else
    {
        SCIP_VAR* variable = scipInstance.variables[index];
        SCIP_VARTYPE previousType = SCIPvarGetType(variable);
        SCIP_Bool infeasible = FALSE;

        // A less restrictive type is set before the bounds, so that they are neither rounded nor restricted to [0, 1],
        // and a more restrictive one after them
        bool isTypeChanged = (type != previousType);
        bool isTypeLessRestrictive = (getTypeRestrictiveness(type) < getTypeRestrictiveness(previousType));

        if(isTypeChanged && isTypeLessRestrictive)
            SCIP_CHECK(SCIPchgVarType(scip, variable, type, &infeasible));

        // The bounds are changed in an order where the lower bound is never above the upper bound
        if(lowerBound > SCIPvarGetUbOriginal(variable))
        {
            SCIP_CHECK(SCIPchgVarUb(scip, variable, upperBound));
            SCIP_CHECK(SCIPchgVarLb(scip, variable, lowerBound));
        }
        else
        {
            if(SCIPvarGetLbOriginal(variable) != lowerBound)
                SCIP_CHECK(SCIPchgVarLb(scip, variable, lowerBound));

            if(SCIPvarGetUbOriginal(variable) != upperBound)
                SCIP_CHECK(SCIPchgVarUb(scip, variable, upperBound));
        }

        if(isTypeChanged && !isTypeLessRestrictive)
            SCIP_CHECK(SCIPchgVarType(scip, variable, type, &infeasible));

        if(SCIPvarGetObj(variable) != objectiveCoefficient)
            SCIP_CHECK(SCIPchgVarObj(scip, variable, objectiveCoefficient));
    }

    // The semi-variable is zero or at least its semi bound, x <= 0 or x >= semiBound, and the constraint is replaced
    // when the semi bound changes
    bool hasSemiConstraint = isSemiVariable && discreteVariablesActivated && currentLowerBounds[index] > 0.0;
    auto& semiConstraint = scipInstance.semiConstraints[index];

    if(semiConstraint != nullptr && (!hasSemiConstraint || scipInstance.semiBounds[index] != currentLowerBounds[index]))
    {
        SCIP_CHECK(SCIPdelCons(scip, semiConstraint));
        semiConstraint = nullptr;
    }

    if(hasSemiConstraint && semiConstraint == nullptr)
    {
        SCIP_VAR* disjunctionVariables[2] = { scipInstance.variables[index], scipInstance.variables[index] };
        SCIP_BOUNDTYPE boundTypes[2] = { SCIP_BOUNDTYPE_UPPER, SCIP_BOUNDTYPE_LOWER };
        SCIP_Real bounds[2] = { 0.0, currentLowerBounds[index] };

        SCIP_CHECK(SCIPcreateConsBasicBounddisjunction(scip, &semiConstraint, ("semi_" + variableNames[index]).c_str(),
            2, disjunctionVariables, boundTypes, bounds));
        SCIP_CHECK(SCIPaddCons(scip, semiConstraint));

        // The problem keeps the constraint, so it stays valid until it is deleted
        SCIP_CONS* constraint = semiConstraint;
        SCIP_CHECK(SCIPreleaseCons(scip, &constraint));

        scipInstance.semiBounds[index] = currentLowerBounds[index];
    }
}

void MIPSolverSCIP::updateModel(
    SCIPInstance& scipInstance, const std::map<int, double>* repairPenalties, std::map<int, SCIP_VAR*>* repairSlacks)
{
    SCIP* scip = scipInstance.scip.get();
    bool isRepair = (repairPenalties != nullptr);

    if(isRepair)
    {
        SCIP_CHECK(SCIPsetObjsense(scip, SCIP_OBJSENSE_MINIMIZE));
    }
    else
    {
        SCIP_CHECK(SCIPsetObjsense(scip, isMinimizationProblem ? SCIP_OBJSENSE_MINIMIZE : SCIP_OBJSENSE_MAXIMIZE));

        if(double offset = SCIPgetOrigObjoffset(scip); offset != objectiveConstant)
            SCIP_CHECK(SCIPaddOrigObjoffset(scip, objectiveConstant - offset));
    }

    for(int i = 0; i < numberOfVariables; i++)
        updateVariable(scipInstance, i, isRepair);

    std::vector<SCIP_VAR*> constraintVariables;

    for(size_t i = 0; i < rows.size(); i++)
    {
        auto& row = rows[i];
        double lhs = toSCIPBound(scip, row.lhs);
        double rhs = toSCIPBound(scip, row.rhs);

        // The sides of a constraint in the instance are changed, e.g., by a repair or a new cutoff, in an order where
        // the left-hand side is never above the right-hand side
        if(i < scipInstance.rows.size())
        {
            SCIP_CONS* constraint = scipInstance.rows[i];

            if(lhs > SCIPgetRhsLinear(scip, constraint))
            {
                SCIP_CHECK(SCIPchgRhsLinear(scip, constraint, rhs));
                SCIP_CHECK(SCIPchgLhsLinear(scip, constraint, lhs));
            }
            else
            {
                if(SCIPgetLhsLinear(scip, constraint) != lhs)
                    SCIP_CHECK(SCIPchgLhsLinear(scip, constraint, lhs));

                if(SCIPgetRhsLinear(scip, constraint) != rhs)
                    SCIP_CHECK(SCIPchgRhsLinear(scip, constraint, rhs));
            }

            continue;
        }

        constraintVariables.clear();

        for(int index : row.variableIndexes)
            constraintVariables.push_back(scipInstance.variables[index]);

        SCIP_CONS* constraint = nullptr;
        SCIP_CHECK(
            SCIPcreateConsBasicLinear(scip, &constraint, row.name.c_str(), static_cast<int>(constraintVariables.size()),
                constraintVariables.data(), const_cast<double*>(row.coefficients.data()), lhs, rhs));

        if(isRepair)
        {
            if(auto penalty = repairPenalties->find(static_cast<int>(i)); penalty != repairPenalties->end())
            {
                SCIP_VAR* slack = nullptr;
                SCIP_CHECK(SCIPcreateVarBasic(scip, &slack, ("slack_" + row.name).c_str(), 0.0, SCIPinfinity(scip),
                    penalty->second, SCIP_VARTYPE_CONTINUOUS));
                SCIP_CHECK(SCIPaddVar(scip, slack));

                // A <= constraint is relaxed by decreasing its left-hand side and a >= constraint by increasing it
                bool isLessThan = !SCIPisInfinity(scip, rhs);
                SCIP_CHECK(SCIPaddCoefLinear(scip, constraint, slack, isLessThan ? -1.0 : 1.0));

                (*repairSlacks)[static_cast<int>(i)] = slack;
                SCIP_CHECK(SCIPreleaseVar(scip, &slack));
            }
        }

        SCIP_CHECK(SCIPaddCons(scip, constraint));
        scipInstance.rows.push_back(constraint);
        SCIP_CHECK(SCIPreleaseCons(scip, &constraint));
    }

    for(size_t i = scipInstance.numberOfQuadraticRows; i < quadraticRows.size(); i++)
    {
        auto& row = quadraticRows[i];

        addQuadraticConstraint(scip, scipInstance.variables, row.name, row.variableIndexes, row.coefficients,
            row.quadraticTerms, row.lhs, row.rhs);
    }

    scipInstance.numberOfQuadraticRows = quadraticRows.size();

    // SCIP only has a linear objective function, so the quadratic terms are given by a variable z with
    // quadratic terms - z <= 0 for a minimization problem and >= 0 for a maximization problem. A changed objective
    // function creates a new instance, so the terms are only added once.
    if(!isRepair && !objectiveQuadraticTerms.empty() && !scipInstance.hasQuadraticObjective)
    {
        SCIP_VAR* objectiveVariable = nullptr;
        SCIP_CHECK(SCIPcreateVarBasic(scip, &objectiveVariable, "shot_quadobjvar", -SCIPinfinity(scip),
            SCIPinfinity(scip), 1.0, SCIP_VARTYPE_CONTINUOUS));
        SCIP_CHECK(SCIPaddVar(scip, objectiveVariable));

        addQuadraticConstraint(scip, scipInstance.variables, "shot_quadobj", { }, { }, objectiveQuadraticTerms,
            isMinimizationProblem ? -1e20 : 0.0, isMinimizationProblem ? 0.0 : 1e20, objectiveVariable);

        SCIP_CHECK(SCIPreleaseVar(scip, &objectiveVariable));
        scipInstance.hasQuadraticObjective = true;
    }

    for(size_t i = scipInstance.numberOfSpecialOrderedSets; i < specialOrderedSets.size(); i++)
    {
        auto& set = specialOrderedSets[i];

        constraintVariables.clear();

        for(int index : set.variableIndexes)
            constraintVariables.push_back(scipInstance.variables[index]);

        SCIP_CONS* constraint = nullptr;
        auto name = fmt::format("sos{}", i);

        if(set.type == E_SOSType::One)
            SCIP_CHECK(SCIPcreateConsBasicSOS1(scip, &constraint, name.c_str(),
                static_cast<int>(constraintVariables.size()), constraintVariables.data(), set.weights.data()));
        else
            SCIP_CHECK(SCIPcreateConsBasicSOS2(scip, &constraint, name.c_str(),
                static_cast<int>(constraintVariables.size()), constraintVariables.data(), set.weights.data()));

        SCIP_CHECK(SCIPaddCons(scip, constraint));
        SCIP_CHECK(SCIPreleaseCons(scip, &constraint));
    }

    scipInstance.numberOfSpecialOrderedSets = specialOrderedSets.size();
}

void MIPSolverSCIP::setSolveLimitsAndStarts(SCIPInstance& scipInstance)
{
    SCIP* scip = scipInstance.scip.get();

    bool hasCutOff = cutOffDefined && std::abs(cutOff) < getUnboundedVariableBoundValue();

    // The cutoff applies to the objective function, which no longer is the original one when coefficients have been
    // removed to find a point of an unbounded problem. Otherwise, the limit of an earlier solve is removed.
    if(hasCutOff && objectiveCoefficientsToRestore.empty())
        SCIP_CHECK(SCIPsetObjlimit(scip, cutOff));
    else
        SCIP_CHECK(SCIPsetObjlimit(scip, (isMinimizationProblem ? 1.0 : -1.0) * SCIPinfinity(scip)));

    // The starting points, which SCIP counts as found solutions, so the solution limit is increased by their number,
    // since the solve would otherwise stop at a start when the limit is one
    long numberOfStarts = 0;

    auto addStart = [&](const VectorInteger& indexes, const VectorDouble& values, bool isPartial)
    {
        SCIP_SOL* solution = nullptr;

        if(isPartial)
            SCIP_CHECK(SCIPcreatePartialSol(scip, &solution, nullptr));
        else
            SCIP_CHECK(SCIPcreateSol(scip, &solution, nullptr));

        for(size_t i = 0; i < indexes.size(); i++)
            SCIP_CHECK(SCIPsetSolVal(scip, solution, scipInstance.variables[indexes[i]], values[i]));

        SCIP_Bool isStored = FALSE;
        SCIP_CHECK(SCIPaddSolFree(scip, &solution, &isStored));

        if(isStored)
            numberOfStarts++;
    };

    if(!MIPStart.empty())
    {
        VectorInteger indexes(MIPStart.size());

        for(size_t i = 0; i < MIPStart.size(); i++)
            indexes[i] = static_cast<int>(i);

        // The auxiliary variables of integer cuts are not given, so SCIP completes such a start
        addStart(indexes, MIPStart, static_cast<int>(MIPStart.size()) < numberOfVariables);
    }

    if(!partialMIPStartIndexes.empty())
        addStart(partialMIPStartIndexes, partialMIPStartValues, true);

    // The solution limit only applies to discrete problems, as in the other MIP solvers. SCIP solves also a
    // continuous problem with branch and bound, where it would stop at the first solution found.
    bool isDiscrete = discreteVariablesActivated && (isProblemDiscrete || !specialOrderedSets.empty());

    // In 64 bits, since a long has 32 bits with MSVC, and the default limit plus a start would otherwise overflow
    long long limit = std::max(1LL, static_cast<long long>(solutionLimit)) + numberOfStarts;

    SCIP_CHECK(SCIPsetIntParam(scip, "limits/solutions",
        (!isDiscrete || limit >= std::numeric_limits<int>::max()) ? -1 : static_cast<int>(limit)));
}

void MIPSolverSCIP::prepareInstance(bool allowDualReductions)
{
    // The instance does not contain the coefficients that were regarded as zero when they were added
    if(instance && env->dualSolver->hasRemovedArtificialBounds
        && SCIPepsilon(instance->scip.get()) > smallestCoefficientWithoutBounds)
        rebuildInstance = true;

    if(!instance || rebuildInstance)
    {
        // The previous instance is freed before the new one is created
        instance.reset();
        instance = createInstance(allowDualReductions);
        rebuildInstance = false;
    }
    else
    {
        SCIP* scip = instance->scip.get();

        // SCIP otherwise keeps the solutions of a solve when the transformed problem is freed, and gives those that
        // are still feasible to the next solve, where they count towards the solution limit, so that it stops at once
        // with a solution of an earlier problem. The parameter also limits the number of partial starts, so it is
        // reset to SCIP's default by setParameters() afterwards.
        SCIP_CHECK(SCIPsetIntParam(scip, "limits/maxorigsol", 0));
        SCIP_CHECK(SCIPfreeTransform(scip));

        // SCIP only uses the partial starts when it completes them after presolving, and otherwise keeps them, e.g.,
        // when the problem is found to be infeasible in presolving. They cannot be removed, and the starts of later
        // solves would then fill SCIP's storage of them, so a new instance is created instead.
        if(getNumberOfPartialSolutions(scip) > 0)
        {
            env->output->outputDebug(
                "        Creating a new SCIP instance, since the previous one kept partial starts.");

            instance.reset();
            instance = createInstance(allowDualReductions);
        }
        else
        {
            setParameters(scip, allowDualReductions, false);
            updateModel(*instance);
        }
    }

    setSolveLimitsAndStarts(*instance);
}

bool MIPSolverSCIP::isInstanceSolved()
{
    if(!instance)
        return (false);

    auto stage = SCIPgetStage(instance->scip.get());

    return (stage >= SCIP_STAGE_TRANSFORMED && stage <= SCIP_STAGE_SOLVED);
}

void MIPSolverSCIP::addQuadraticConstraint(SCIP* scip, const std::vector<SCIP_VAR*>& variables, const std::string& name,
    const VectorInteger& variableIndexes, const VectorDouble& coefficients,
    const std::vector<QuadraticTerm>& quadraticTerms, double lhs, double rhs, SCIP_VAR* objectiveVariable)
{
    std::vector<SCIP_VAR*> linearVariables;
    VectorDouble linearCoefficients(coefficients);

    for(int index : variableIndexes)
        linearVariables.push_back(variables[index]);

    if(objectiveVariable != nullptr)
    {
        linearVariables.push_back(objectiveVariable);
        linearCoefficients.push_back(-1.0);
    }

    std::vector<SCIP_VAR*> firstVariables;
    std::vector<SCIP_VAR*> secondVariables;
    VectorDouble quadraticCoefficients;

    for(auto& term : quadraticTerms)
    {
        firstVariables.push_back(variables[term.firstVariableIndex]);
        secondVariables.push_back(variables[term.secondVariableIndex]);
        quadraticCoefficients.push_back(term.coefficient);
    }

    SCIP_CONS* constraint = nullptr;
    SCIP_CHECK(SCIPcreateConsBasicQuadraticNonlinear(scip, &constraint, name.c_str(),
        static_cast<int>(linearVariables.size()), linearVariables.data(), linearCoefficients.data(),
        static_cast<int>(firstVariables.size()), firstVariables.data(), secondVariables.data(),
        quadraticCoefficients.data(), toSCIPBound(scip, lhs), toSCIPBound(scip, rhs)));
    SCIP_CHECK(SCIPaddCons(scip, constraint));
    SCIP_CHECK(SCIPreleaseCons(scip, &constraint));
}

E_ProblemSolutionStatus MIPSolverSCIP::getSolutionStatus(SCIP* scip)
{
    switch(SCIPgetStatus(scip))
    {
    case SCIP_STATUS_OPTIMAL:
    // The gap limit is SHOT's termination tolerance, as the MIP gap of the other solvers
    case SCIP_STATUS_GAPLIMIT:
        return (E_ProblemSolutionStatus::Optimal);

    case SCIP_STATUS_INFEASIBLE:
        return (E_ProblemSolutionStatus::Infeasible);

    case SCIP_STATUS_UNBOUNDED:
    case SCIP_STATUS_INFORUNBD:
        return (E_ProblemSolutionStatus::Unbounded);

    case SCIP_STATUS_USERINTERRUPT:
    case SCIP_STATUS_TERMINATE:
    case SCIP_STATUS_MEMLIMIT:
        return (E_ProblemSolutionStatus::Abort);

    case SCIP_STATUS_NODELIMIT:
    case SCIP_STATUS_TOTALNODELIMIT:
    case SCIP_STATUS_STALLNODELIMIT:
        return (E_ProblemSolutionStatus::NodeLimit);

    case SCIP_STATUS_TIMELIMIT:
        return (E_ProblemSolutionStatus::TimeLimit);

    case SCIP_STATUS_SOLLIMIT:
    case SCIP_STATUS_BESTSOLLIMIT:
        return (E_ProblemSolutionStatus::SolutionLimit);

    default:
        env->output->outputError(
            "        MIP solver return status " + std::to_string(static_cast<int>(SCIPgetStatus(scip))));
        return (E_ProblemSolutionStatus::Error);
    }
}

E_ProblemSolutionStatus MIPSolverSCIP::getSolutionStatus()
{
    if(isSolvedWithLPSolver)
        return (lpSolutionStatus);

    if(!isInstanceSolved())
        return (E_ProblemSolutionStatus::Error);

    auto status = getSolutionStatus(instance->scip.get());

    // The point is only feasible when the objective function has been changed
    if(status == E_ProblemSolutionStatus::Optimal && !objectiveCoefficientsToRestore.empty())
        status = E_ProblemSolutionStatus::Feasible;

    return (status);
}

E_ProblemSolutionStatus MIPSolverSCIP::solveInstance(bool allowDualReductions)
{
    currentSolutions.clear();
    isSolvedWithLPSolver = false;
    cachedSolutionHasChanged = true;

    ErrorPrintingScope errorPrinting(env.get());

    try
    {
        prepareInstance(allowDualReductions);

        // SCIP gives up on an LP with unresolved numerical trouble, and the problem is then solved once more with
        // SCIP's numerics emphasis, in the time left, unless it was already used
        if(auto returnCode = SCIPsolve(instance->scip.get()); returnCode == SCIP_LPERROR && !useNumericsEmphasis
            && !env->settings->getSetting<bool>("Subsolver.SCIP.NumericFocus"))
        {
            env->output->outputDebug("        Numerical trouble in SCIP, so the problem is solved again with numerics "
                                     "emphasis.");

            double originalTimeLimit = timeLimit;
            timeLimit = std::max(0.0, timeLimit - SCIPgetSolvingTime(instance->scip.get()));
            useNumericsEmphasis = true;

            try
            {
                prepareInstance(allowDualReductions);
                SCIP_CHECK(SCIPsolve(instance->scip.get()));
            }
            catch(...)
            {
                timeLimit = originalTimeLimit;
                useNumericsEmphasis = false;
                throw;
            }

            timeLimit = originalTimeLimit;
            useNumericsEmphasis = false;
        }
        else
        {
            SCIP_CHECK(returnCode);
        }
    }
    catch(...)
    {
        // The instance can be in any stage after an error, so a new one is created for the next solve
        instance.reset();
        throw;
    }

    SCIP* scip = instance->scip.get();

    int numberOfSolutions = SCIPgetNSols(scip);
    SCIP_SOL** solutions = SCIPgetSols(scip);

    for(int i = 0; i < numberOfSolutions; i++)
    {
        SolutionPoint solution;
        solution.point.resize(numberOfVariables);

        SCIP_CHECK(
            SCIPgetSolVals(scip, solutions[i], numberOfVariables, instance->variables.data(), solution.point.data()));
        solution.objectiveValue = SCIPgetSolOrigObj(scip, solutions[i]);

        currentSolutions.push_back(std::move(solution));
    }

    modelUpdated = false;

    return (getSolutionStatus());
}

E_ProblemSolutionStatus MIPSolverSCIP::solveWithTemporaryBounds(int varIndex, const PairDouble& bounds)
{
    auto originalBounds = getCurrentVariableBounds(varIndex);

    auto setBounds = [&](const PairDouble& newBounds)
    {
        currentLowerBounds.at(varIndex) = newBounds.first;
        currentUpperBounds.at(varIndex) = newBounds.second;
    };

    E_ProblemSolutionStatus status;
    setBounds(bounds);

    try
    {
        status = solveInstance();
    }
    catch(...)
    {
        setBounds(originalBounds);
        throw;
    }

    // The instance is updated with the original bounds before the next solve
    setBounds(originalBounds);
    modelUpdated = true;

    // The point is only feasible since the problem has been changed
    return (status == E_ProblemSolutionStatus::Optimal ? E_ProblemSolutionStatus::Feasible : status);
}

E_ProblemSolutionStatus MIPSolverSCIP::solveInfeasibleAgain()
{
    auto status = E_ProblemSolutionStatus::Infeasible;
    double originalTimeLimit = timeLimit;

    // Solves the problem again with an option set, in the time left, while it is still reported as infeasible
    auto solveAgain = [&](bool& option, const std::string& description)
    {
        if(option || status != E_ProblemSolutionStatus::Infeasible
            || SCIPgetStatus(instance->scip.get()) != SCIP_STATUS_INFEASIBLE)
            return;

        timeLimit = std::max(0.0, timeLimit - SCIPgetSolvingTime(instance->scip.get()));

        if(timeLimit <= 0.0)
            return;

        env->output->outputDebug("        SCIP reports infeasibility, so the problem is solved again " + description);

        option = true;

        try
        {
            status = solveInstance();
        }
        catch(...)
        {
            option = false;
            timeLimit = originalTimeLimit;
            throw;
        }

        option = false;
    };

    // As for Gurobi, a problem that is wrongly reported as infeasible, e.g., after numerical trouble or reductions in
    // presolving, is solved with SCIP's numerics emphasis and then without presolving
    if(!env->settings->getSetting<bool>("Subsolver.SCIP.NumericFocus"))
        solveAgain(useNumericsEmphasis, "with numerics emphasis.");

    solveAgain(disablePresolve, "without presolving.");

    timeLimit = originalTimeLimit;

    return (status);
}

void MIPSolverSCIP::restoreObjectiveCoefficients()
{
    for(auto& coefficient : objectiveCoefficientsToRestore)
        objectiveCoefficients[coefficient.index] = coefficient.value;

    objectiveCoefficientsToRestore.clear();
}

E_ProblemSolutionStatus MIPSolverSCIP::solveProblem()
{
    if(solveLPsWithLPSolver && isLinearProgram())
        return (solveWithLPSolver());

    E_ProblemSolutionStatus MIPSolutionStatus;

    try
    {
        restoreObjectiveCoefficients();

        if(terminationHelper)
            terminationHelper->isForMainDualMIPSolver = isMainDualMIPSolver();

        MIPSolutionStatus = solveInstance();

        // SCIP also reports a problem as infeasible when the objective limit removes all solutions, which Gurobi
        // reports as a cutoff, and which is not solved again
        bool hasObjectiveLimit = cutOffDefined && std::abs(cutOff) < getUnboundedVariableBoundValue()
            && objectiveCoefficientsToRestore.empty();

        if(MIPSolutionStatus == E_ProblemSolutionStatus::Infeasible && !hasObjectiveLimit
            && SCIPgetStatus(instance->scip.get()) == SCIP_STATUS_INFEASIBLE)
            MIPSolutionStatus = solveInfeasibleAgain();

        // An unbounded exact dual problem means that the problem is unbounded, so no point is needed. SCIP can report
        // a problem as infeasible or unbounded because of dual reductions, so this and the problems solved before the
        // main iterations, e.g., the minimax problem, are solved again without them to find out.
        if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded
            && (!isMainDualMIPSolver() || env->results->getNumberOfIterations() == 0
                || env->dualSolver->isDualProblemExact()))
        {
            if(SCIPgetStatus(instance->scip.get()) == SCIP_STATUS_INFORUNBD)
                MIPSolutionStatus = solveInstance(false);
        }
        // To find a feasible point for an unbounded dual problem and not when solving the minimax-problem
        else if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded && isMainDualMIPSolver()
            && env->results->getNumberOfIterations() > 0)
        {
            bool problemUpdated = false;
            std::optional<PairDouble> auxiliaryVariableBounds;

            auto objectiveClass = env->reformulatedProblem->objectiveFunction->properties.classification;

            if((objectiveClass == E_ObjectiveFunctionClassification::Linear
                   || objectiveClass == E_ObjectiveFunctionClassification::Quadratic)
                && (env->reformulatedProblem->objectiveFunction->isUnbounded()
                    || hasUnboundedObjectiveVariableInSolver()))
            {
                for(auto& V : env->reformulatedProblem->allVariables)
                {
                    if(!V->properties.inObjectiveFunction)
                        continue;

                    if(V->isUnbounded() || isVariableUnboundedInSolver(V->getIndex()))
                    {
                        // Temporarily remove unbounded terms from the objective function
                        objectiveCoefficientsToRestore.emplace_back(
                            V->getIndex(), objectiveCoefficients[V->getIndex()]);
                        objectiveCoefficients[V->getIndex()] = 0.0;
                        problemUpdated = true;
                    }
                }
            }
            else if(objectiveClass >= E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear
                && hasDualAuxiliaryObjectiveVariable())
            {
                // The auxiliary variable in the dual problem is unbounded. It is only bounded in this solve, and the
                // bound is of moderate size, since SCIP's LP solver can fail with bounds from about 1e15.
                auxiliaryVariableBounds = getTemporaryBoundsForAuxiliaryObjectiveVariable(1e12);
                problemUpdated = true;
            }

            if(problemUpdated)
            {
                isSearchingFeasiblePoint = true;

                if(auxiliaryVariableBounds)
                    MIPSolutionStatus
                        = solveWithTemporaryBounds(getDualAuxiliaryObjectiveVariableIndex(), *auxiliaryVariableBounds);
                else
                    MIPSolutionStatus = solveInstance();

                isSearchingFeasiblePoint = false;

                // Might not have iterations if we are using the minimax solver
                if(env->results->iterations.size() > 0)
                    env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = true;
            }
        }
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when solving MIP/LP problem with SCIP", e.what());
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
        isSearchingFeasiblePoint = false;
    }

    // A partial start is only used in the next solve
    partialMIPStartIndexes.clear();
    partialMIPStartValues.clear();

    return (MIPSolutionStatus);
}

bool MIPSolverSCIP::repairInfeasibility()
{
    if(env->dualSolver->generatedHyperplanes.size() == 0)
        return (false);

    try
    {
        int numOrigConstraints = env->reformulatedProblem->properties.numberOfLinearConstraints;
        int numCurrConstraints = static_cast<int>(rows.size());

        // Newer constraints get smaller penalties, so that they are relaxed first
        std::map<int, double> penalties;

        for(int i = numOrigConstraints; i < numCurrConstraints; i++)
        {
            if(allowRepairOfConstraint[i])
                penalties[i] = 1.0 / (static_cast<double>(i - numOrigConstraints) + 1.0);
        }

        if(penalties.empty())
        {
            env->output->outputDebug("        No constraints available for repair.");
            return (false);
        }

        // Saves the relaxation weights to a file
        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            VectorString constraints;
            VectorDouble relaxParameters;

            for(auto& [index, penalty] : penalties)
            {
                constraints.push_back(rows[index].name);
                relaxParameters.push_back(penalty);
            }

            auto filename = fmt::format("{}/dualiter{}_infeasrelaxweights.txt",
                env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->results->getCurrentIteration()->iterationNumber - 1);

            Utilities::saveVariablePointVectorToFile(relaxParameters, constraints, filename);
        }

        ErrorPrintingScope errorPrinting(env.get());

        std::map<int, SCIP_VAR*> slacks;
        auto repairInstance = createInstance(true, &penalties, &slacks);
        SCIP* scip = repairInstance->scip.get();

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename = fmt::format("{}/dualiter{}_infeasrelax.lp",
                env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->results->getCurrentIteration()->iterationNumber - 1);

            SCIP_CHECK(SCIPwriteOrigProblem(scip, filename.c_str(), nullptr, FALSE));
            SCIP_CHECK(
                SCIPwriteOrigProblem(scip, (filename.substr(0, filename.size() - 3) + ".mps").c_str(), nullptr, FALSE));
        }

        SCIP_CHECK(SCIPsolve(scip));

        if(SCIPgetStatus(scip) != SCIP_STATUS_OPTIMAL && SCIPgetStatus(scip) != SCIP_STATUS_GAPLIMIT)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");
            return (false);
        }

        SCIP_SOL* solution = SCIPgetBestSol(scip);
        int numRepairs = 0;

        for(auto& [index, slack] : slacks)
        {
            double slackValue = SCIPgetSolVal(scip, solution, slack);

            if(slackValue <= 0.0)
                continue;

            auto& row = rows[index];

            // A <= constraint, e.g. a cut, is relaxed by increasing its right-hand side and a >= constraint, e.g.
            // an integer cut, by decreasing its left-hand side
            if(row.rhs < 1e20)
            {
                row.rhs += 1.5 * slackValue;

                if(modelCopy)
                    modelCopy->setRowUpperBound(index, row.rhs);

                env->output->outputDebug("        Constraint: " + row.name
                    + " repaired with infeasibility = " + std::to_string(1.5 * slackValue));
            }
            else
            {
                row.lhs -= 1.5 * slackValue;

                if(modelCopy)
                    modelCopy->setRowLowerBound(index, row.lhs);

                env->output->outputDebug("        Constraint: " + row.name
                    + " repaired with infeasibility = " + std::to_string(-1.5 * slackValue));
            }

            numRepairs++;
        }

        env->results->getCurrentIteration()->numberOfInfeasibilityRepairedConstraints = numRepairs;

        if(numRepairs == 0)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");
            return (false);
        }

        modelUpdated = true;

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename
                = fmt::format("{}/dualiter{}_repaired", env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1);

            writeProblemToDebugFiles(filename);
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

VectorDouble MIPSolverSCIP::getVariableSolution(int solIdx)
{
    if(solIdx < 0 || solIdx >= static_cast<int>(currentSolutions.size()))
    {
        env->output->outputError("        Error when reading solution with index " + std::to_string(solIdx));
        return (VectorDouble(numberOfVariables, 0.0));
    }

    return (currentSolutions[solIdx].point);
}

int MIPSolverSCIP::getNumberOfSolutions() { return (static_cast<int>(currentSolutions.size())); }

double MIPSolverSCIP::getObjectiveValue(int solIdx)
{
    if(solIdx < 0 || solIdx >= static_cast<int>(currentSolutions.size()))
    {
        env->output->outputError(
            "        Error when obtaining objective value for solution index " + std::to_string(solIdx));
        return (NAN);
    }

    // With removed objective coefficients, the value of the original objective function is calculated
    if(!objectiveCoefficientsToRestore.empty())
        return (calculateObjectiveValue(currentSolutions[solIdx].point));

    return (currentSolutions[solIdx].objectiveValue);
}

double MIPSolverSCIP::calculateObjectiveValue(const VectorDouble& point)
{
    double value = objectiveConstant;

    for(int i = 0; i < numberOfVariables; i++)
        value += objectiveCoefficients[i] * point[i];

    for(auto& coefficient : objectiveCoefficientsToRestore)
        value += coefficient.value * point[coefficient.index];

    for(auto& term : objectiveQuadraticTerms)
        value += term.coefficient * point[term.firstVariableIndex] * point[term.secondVariableIndex];

    return (value);
}

void MIPSolverSCIP::activateDiscreteVariables(bool activate)
{
    if(activate)
        env->output->outputDebug("        Activating MIP strategy.");
    else
        env->output->outputDebug("        Activating LP strategy.");

    discreteVariablesActivated = activate;
    modelUpdated = true;
}

int MIPSolverSCIP::increaseSolutionLimit(int increment)
{
    // A long has 32 bits with MSVC, so the default limit plus the increment would overflow
    solutionLimit = static_cast<long>(
        std::min<long long>(static_cast<long long>(solutionLimit) + increment, std::numeric_limits<long>::max()));

    return (static_cast<int>(std::min<long>(solutionLimit, std::numeric_limits<int>::max())));
}

void MIPSolverSCIP::setSolutionLimit(long limit) { solutionLimit = limit; }

int MIPSolverSCIP::getSolutionLimit()
{
    return (static_cast<int>(std::min<long>(solutionLimit, std::numeric_limits<int>::max())));
}

void MIPSolverSCIP::setTimeLimit(double seconds) { timeLimit = (seconds > 0) ? seconds : 0.0; }

void MIPSolverSCIP::setCutOff(double value)
{
    if(std::abs(value) > 1e20)
        return;

    // The cutoff given already includes the tolerance Dual.MIP.CutOff.Tolerance
    this->cutOff = value;
    cutOffDefined = true;

    env->output->outputDebug(fmt::format(
        "        Setting cutoff value to {} for {}.", value, isMinimizationProblem ? "minimization" : "maximization"));
}

void MIPSolverSCIP::setCutOffAsConstraint(double value)
{
    if(value == SHOT_DBL_MAX || value == SHOT_DBL_MIN)
        return;

    // With a quadratic objective function, the objective limit of SCIP is used, since it applies to the whole
    // objective function, including the variable that gives the quadratic terms
    if(!objectiveQuadraticTerms.empty())
    {
        setCutOff(value);
        return;
    }

    // The constraint is objective(x) <= cutoff for a minimization problem and -objective(x) <= -cutoff for a
    // maximization problem
    double sign = isMinimizationProblem ? 1.0 : -1.0;
    double rhs = sign * (value - objectiveConstant);

    if(!cutOffConstraintDefined)
    {
        VectorInteger indexes;
        VectorDouble coefficients;

        for(int i = 0; i < numberOfVariables; i++)
        {
            if(objectiveCoefficients[i] == 0.0)
                continue;

            indexes.push_back(i);
            coefficients.push_back(sign * objectiveCoefficients[i]);
        }

        cutOffConstraintIndex = addRow("CUTOFF_C", indexes, coefficients, -1e20, rhs, false);
        cutOffConstraintDefined = true;

        if(modelCopy)
            modelCopy->setCutOffRow(cutOffConstraintIndex, isMinimizationProblem, value);
    }
    else
    {
        rows[cutOffConstraintIndex].rhs = rhs;
        modelUpdated = true;

        if(modelCopy)
            modelCopy->setCutOffRowValue(cutOffConstraintIndex, isMinimizationProblem, value);
    }

    env->output->outputDebug(fmt::format("        Setting cutoff constraint to {} for {}.", value,
        isMinimizationProblem ? "minimization" : "maximization"));
}

void MIPSolverSCIP::addMIPStart(VectorDouble point)
{
    assert(point.size() == static_cast<size_t>(this->numberOfVariables - numberOfIntegerCutVariables));

    // A new start replaces the previous one, as in the other MIP solvers
    MIPStart = std::move(point);

    env->output->outputDebug("        Added MIP starting point.");
}

void MIPSolverSCIP::addPartialMIPStart(VectorInteger variableIndexes, VectorDouble variableValues)
{
    assert(variableIndexes.size() == variableValues.size());

    partialMIPStartIndexes = std::move(variableIndexes);
    partialMIPStartValues = std::move(variableValues);

    env->output->outputDebug("        Added partial MIP starting point.");
}

void MIPSolverSCIP::deleteMIPStarts()
{
    MIPStart.clear();

    env->output->outputDebug("        Deleted MIP starting points.");
}

void MIPSolverSCIP::writeProblemToFile(std::string filename)
{
    try
    {
        ErrorPrintingScope errorPrinting(env.get());

        auto fileInstance = createInstance();
        SCIP_CHECK(SCIPwriteOrigProblem(fileInstance->scip.get(), filename.c_str(), nullptr, FALSE));
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when saving model to file", e.what());
    }
}

void MIPSolverSCIP::fixVariable(int varIndex, double value) { updateVariableBound(varIndex, value, value); }

void MIPSolverSCIP::updateVariableBound(int varIndex, double lowerBound, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableBounds(varIndex, lowerBound, upperBound);

    currentLowerBounds.at(varIndex) = lowerBound;
    currentUpperBounds.at(varIndex) = upperBound;
    modelUpdated = true;
}

void MIPSolverSCIP::updateVariableLowerBound(int varIndex, double lowerBound)
{
    if(modelCopy)
        modelCopy->setVariableLowerBound(varIndex, lowerBound);

    currentLowerBounds.at(varIndex) = lowerBound;
    modelUpdated = true;
}

void MIPSolverSCIP::updateVariableUpperBound(int varIndex, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableUpperBound(varIndex, upperBound);

    currentUpperBounds.at(varIndex) = upperBound;
    modelUpdated = true;
}

PairDouble MIPSolverSCIP::getCurrentVariableBounds(int varIndex)
{
    return (PairDouble(currentLowerBounds.at(varIndex), currentUpperBounds.at(varIndex)));
}

double MIPSolverSCIP::getUnboundedVariableBoundValue() { return (capabilities.unboundedVariableBound); }

VectorDouble MIPSolverSCIP::getConstraintDualSolution()
{
    // SCIP does not give reliable dual values of the linear constraints, e.g., none after presolving or when
    // propagation solves the problem, so they are only returned from the LP solver
    if(!isSolvedWithLPSolver)
        return { };

    return (lpSolver->dualSolution);
}

bool MIPSolverSCIP::isLinearProgram() const
{
    return (!isProblemDiscrete && !hasSemiVariables() && specialOrderedSets.empty() && quadraticRows.empty()
        && !hasQuadraticObjective);
}

E_ProblemSolutionStatus MIPSolverSCIP::solveLPProblemWithDualSimplex()
{
    if(!solveLPsWithLPSolver || !isLinearProgram())
        return (E_ProblemSolutionStatus::Error);

    return (solveWithLPSolver(true));
}

E_ProblemSolutionStatus MIPSolverSCIP::solveWithLPSolver(bool isDualSimplex)
{
    currentSolutions.clear();
    cachedSolutionHasChanged = true;
    isSolvedWithLPSolver = true;

    try
    {
        // The rows are only added, so the LP solver is created again if any have been removed
        if(!lpSolver || lpSolver->getNumberOfRows() > static_cast<int>(rows.size()))
            lpSolver = std::make_unique<SCIPLPSolver>();

        int numberOfColumns = lpSolver->getNumberOfColumns();

        lpSolver->addColumns(VectorDouble(currentLowerBounds.begin() + numberOfColumns, currentLowerBounds.end()),
            VectorDouble(currentUpperBounds.begin() + numberOfColumns, currentUpperBounds.end()));

        for(size_t i = lpSolver->getNumberOfRows(); i < rows.size(); i++)
            lpSolver->addRow(rows[i].variableIndexes, rows[i].coefficients, rows[i].lhs, rows[i].rhs);

        lpSolver->setBounds(currentLowerBounds, currentUpperBounds);
        lpSolver->setObjective(objectiveCoefficients, isMinimizationProblem);

        lpSolutionStatus = lpSolver->solve(timeLimit,
            getToleranceForSolver("Primal.Tolerance.LinearConstraint", 1e-17, 1e-3, "SCIP_LPPAR_FEASTOL"),
            getToleranceForSolver("Dual.MIP.OptimalityTolerance", 1e-17, 1e-3, "SCIP_LPPAR_DUALFEASTOL"),
            isDualSimplex);
    }
    catch(std::exception& e)
    {
        env->output->outputError("        Error when solving LP problem with SCIP's LP solver", e.what());
        lpSolver.reset();
        lpSolutionStatus = E_ProblemSolutionStatus::Error;
    }

    if(lpSolutionStatus == E_ProblemSolutionStatus::Optimal)
    {
        SolutionPoint solution;
        solution.point = lpSolver->primalSolution;
        solution.objectiveValue = lpSolver->objectiveValue + objectiveConstant;
        currentSolutions.push_back(std::move(solution));
    }

    modelUpdated = false;

    return (lpSolutionStatus);
}

double MIPSolverSCIP::getDualObjectiveValue()
{
    double objVal = (isMinimizationProblem ? SHOT_DBL_MIN : SHOT_DBL_MAX);

    if(isSolvedWithLPSolver)
        return (lpSolutionStatus == E_ProblemSolutionStatus::Optimal ? currentSolutions[0].objectiveValue : objVal);

    // SCIP solves also a continuous problem with branch and bound, so its bound is valid when it is interrupted. With
    // removed objective coefficients, the bound is not one of the original problem.
    if(!isInstanceSolved() || !objectiveCoefficientsToRestore.empty()
        || !isDualBoundAvailable(getSolutionStatus(), true))
        return (objVal);

    double bound = SCIPgetDualbound(instance->scip.get());

    if(!SCIPisInfinity(instance->scip.get(), std::abs(bound)))
        objVal = bound;

    return (objVal);
}

void MIPSolverSCIP::checkParameters() { }

int MIPSolverSCIP::getNumberOfExploredNodes()
{
    if(!isInstanceSolved())
        return (0);

    return (
        static_cast<int>(std::min<SCIP_Longint>(SCIPgetNNodes(instance->scip.get()), std::numeric_limits<int>::max())));
}

// SCIP solves a problem with one thread
int MIPSolverSCIP::getNumberOfThreads() { return (1); }

std::string SolverVersions::getSCIPVersion()
{
    return (fmt::format("{}.{}.{}", SCIPmajorVersion(), SCIPminorVersion(), SCIPtechVersion()));
}

std::string MIPSolverSCIP::getSolverVersion() { return (SolverVersions::getSCIPVersion()); }

double MIPSolverSCIP::getConstraintUpperBound(int constraintIndex)
{
    double rhs = rows.at(constraintIndex).rhs;

    return (rhs >= 1e20 ? SHOT_DBL_MAX : rhs);
}

bool MIPSolverSCIP::setConstraintUpperBound(int constraintIndex, double upperBound)
{
    rows.at(constraintIndex).rhs = (upperBound >= 1e20) ? 1e20 : upperBound;
    modelUpdated = true;

    if(modelCopy)
        modelCopy->setRowUpperBound(constraintIndex, upperBound >= 1e20 ? SHOT_DBL_MAX : upperBound);

    return (true);
}

} // namespace SHOT
