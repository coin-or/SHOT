/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverCplex.h"
#include "MIPSolutionCheck.h"

#include "../DualSolver.h"
#include "../SolverVersions.h"
#include "../Iteration.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <limits>

namespace SHOT
{

UserTerminationCallbackI::UserTerminationCallbackI(EnvironmentPtr envPtr, IloEnv iloEnv)
    : IloCplex::MIPInfoCallbackI(iloEnv)
{
    env = envPtr;
}

IloCplex::CallbackI* UserTerminationCallbackI::duplicateCallback() const
{
    return (new(getEnv()) UserTerminationCallbackI(*this));
}

void UserTerminationCallbackI::main() // Called at each node...
{
    if(checkUserTermination())
    {
        env->output->outputDebug("        Terminated by user.");

        this->abort();
        return;
    }

    return;
}

MIPSolverCplex::MIPSolverCplex()
{
    // Should not be called
}

MIPSolverCplex::MIPSolverCplex(EnvironmentPtr envPtr)
{
    env = envPtr;
    cplexModel = IloModel(cplexEnv);

    cplexVars = IloNumVarArray(cplexEnv);
    cplexConstrs = IloRangeArray(cplexEnv);
}

MIPSolverCplex::~MIPSolverCplex()
{
    // End the solver before its model; otherwise Concert removes each extracted row and column from CPLEX,
    // which can take much longer than the solve itself for large models.
    cplexInstance.end();
    cplexVarConvers.clear();
    cplexModel.end();
    cplexVars.end();
    cplexConstrs.end();
    cplexEnv.end();
}
bool MIPSolverCplex::initializeProblem()
{
    discreteVariablesActivated = true;
    repairableCuts.clear();

    if(alreadyInitialized)
    {
        cplexInstance.end();
        cplexVarConvers.clear();
        cplexModel.end();
        cplexVars.end();
        cplexConstrs.end();
    }
    else
    {
        prevSolutionLimit = 1;
        alreadyInitialized = true;
    }

    try
    {
        cplexModel = IloModel(cplexEnv);

        cplexVars = IloNumVarArray(cplexEnv);
        cplexConstrs = IloRangeArray(cplexEnv);
    }
    catch(IloException& e)
    {
        env->output->outputError("        Cplex exception caught when initializing model", e.getMessage());
        return (false);
    }

    cachedSolutionHasChanged = true;
    isVariablesFixed = false;
    modelUpdated = false;

    initializeModelCopy();
    checkParameters();

    return (true);
}

bool MIPSolverCplex::addVariable(
    std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound)
{
    if(lowerBound < -getUnboundedVariableBoundValue())
        lowerBound = -getUnboundedVariableBoundValue();

    if(upperBound > getUnboundedVariableBoundValue())
        upperBound = getUnboundedVariableBoundValue();

    // Before the lower bound of a semi-variable is changed below
    if(modelCopy)
        modelCopy->setVariable(numberOfVariables, name, type, lowerBound, upperBound, semiBound);

    try
    {
        switch(type)
        {
        case E_VariableType::Real:
        {
            auto cplexVar = IloNumVar(cplexEnv, lowerBound, upperBound, ILOFLOAT, name.c_str());
            cplexVars.add(cplexVar);
            cplexModel.add(cplexVar);
            break;
        }
        case E_VariableType::Integer:
        case E_VariableType::Binary:
        {
            isProblemDiscrete = true;
            auto cplexVar = IloNumVar(cplexEnv, lowerBound, upperBound, ILOINT, name.c_str());
            cplexVars.add(cplexVar);
            cplexModel.add(cplexVar);
            break;
        }
        case E_VariableType::Semicontinuous:
        case E_VariableType::Semiinteger:
        {
            if(semiBound < 0.0)
            {
                env->output->outputError(
                    " Negative semi-variable branches are not supported by SHOT's CPLEX interface.");
                return false;
            }

            isProblemDiscrete = true;
            lowerBound = semiBound;
            auto cplexVar = IloSemiContVar(cplexEnv, lowerBound, upperBound,
                (type == E_VariableType::Semicontinuous) ? ILOFLOAT : ILOINT, name.c_str());
            cplexVars.add(cplexVar);
            cplexModel.add(cplexVar);
            break;
        }
        default:
        {
            break;
        }
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Cplex exception caught when adding variable to model: ", e.getMessage());
        return (false);
    }

    variableTypes.push_back(type);
    variableNames.push_back(name);
    variableLowerBounds.push_back(lowerBound);
    variableUpperBounds.push_back(upperBound);
    numberOfVariables++;
    return (true);
}

bool MIPSolverCplex::initializeObjective()
{
    try
    {
        objExpression = IloExpr(cplexEnv);

        if(modelCopy)
            modelCopy->clearObjective();
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Cplex exception caught when initializing objective function: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverCplex::addLinearTermToObjective(double coefficient, int variableIndex)
{
    try
    {
        objExpression += coefficient * cplexVars[variableIndex];

        if(modelCopy)
            modelCopy->addObjectiveLinearTerm(variableIndex, coefficient);
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Cplex exception caught when adding linear term to objective: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverCplex::addQuadraticTermToObjective(double coefficient, int firstVariableIndex, int secondVariableIndex)
{
    try
    {
        objExpression += coefficient * cplexVars[firstVariableIndex] * cplexVars[secondVariableIndex];

        if(modelCopy)
            modelCopy->addObjectiveQuadraticTerm(firstVariableIndex, secondVariableIndex, coefficient);
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Cplex exception caught when adding quadratic term to objective: ", e.getMessage());
        return (false);
    }

    hasQuadraticObjective = true;

    return (true);
}

bool MIPSolverCplex::finalizeObjective(bool isMinimize, double constant)
{
    try
    {
        if(constant != 0.0 && !this->hasDualAuxiliaryObjectiveVariable())
            objExpression += constant;

        if(modelCopy)
            modelCopy->setObjectiveConstant(constant);

        if(isMinimize)
        {
            cplexObjectiveExpression = objExpression;
            cplexModel.add(IloMinimize(cplexEnv, cplexObjectiveExpression));
            isMinimizationProblem = true;
        }
        else
        {
            cplexObjectiveExpression = objExpression;
            cplexModel.add(IloMaximize(cplexEnv, cplexObjectiveExpression));
            isMinimizationProblem = false;
        }
    }
    catch(IloException& e)
    {
        objExpression.end();
        env->output->outputError(
            "        Cplex exception caught when adding objective function to model: ", e.getMessage());
        return (false);
    }

    objExpression.end();
    return (true);
}

bool MIPSolverCplex::replaceLinearObjective(const std::vector<PairIndexValue>& terms, bool isMinimize, double constant)
{
    if(hasQuadraticObjective)
        return (false);

    try
    {
        IloExpr expression(cplexEnv, constant);

        for(auto& T : terms)
            expression += T.value * cplexVars[T.index];

        // The objective is replaced in the model, and CPLEX is notified of the change without extracting the model
        // again, so that it keeps the basis
        auto previousObjective = cplexInstance.getObjective();
        cplexModel.remove(previousObjective);
        previousObjective.end();

        if(isMinimize)
            cplexModel.add(IloMinimize(cplexEnv, expression));
        else
            cplexModel.add(IloMaximize(cplexEnv, expression));

        // Kept, as by finalizeObjective(), for the cutoff and for restoring the objective function after it has been
        // replaced with zero
        cplexObjectiveExpression = expression;
        objectiveFunctionReplacedWithZero = false;
        isMinimizationProblem = isMinimize;

        if(modelCopy)
            modelCopy->replaceLinearObjective(terms, constant);
    }
    catch(IloException& e)
    {
        env->output->outputError("        Cplex exception caught when replacing objective function: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverCplex::initializeConstraint()
{
    try
    {
        constrExpression = IloExpr(cplexEnv);

        if(modelCopy)
            modelCopy->beginRow();
    }
    catch(IloException& e)
    {
        objExpression.end();
        env->output->outputError("        Cplex exception caught when initializing constraint: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverCplex::addLinearTermToConstraint(double coefficient, int variableIndex)
{
    try
    {
        constrExpression += coefficient * cplexVars[variableIndex];

        if(modelCopy)
            modelCopy->addRowLinearTerm(variableIndex, coefficient);
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Cplex exception caught when adding linear term to constraint: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverCplex::addQuadraticTermToConstraint(double coefficient, int firstVariableIndex, int secondVariableIndex)
{
    try
    {
        constrExpression += coefficient * cplexVars[firstVariableIndex] * cplexVars[secondVariableIndex];

        if(modelCopy)
            modelCopy->addRowQuadraticTerm(firstVariableIndex, secondVariableIndex, coefficient);
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Cplex exception caught when adding quadratic term to constraint: ", e.getMessage());
        return (false);
    }

    hasQuadraticConstraint = true;

    return (true);
}

bool MIPSolverCplex::finalizeConstraint(std::string name, double valueLHS, double valueRHS, double constant)
{
    try
    {
        if(constant != 0.0)
            constrExpression += constant;

        if(valueLHS <= valueRHS)
        {
            IloRange tmpRange = IloRange(cplexEnv, valueLHS, constrExpression, valueRHS, name.c_str());
            cplexModel.add(tmpRange);
            cplexConstrs.add(tmpRange);
            allowRepairOfConstraint.push_back(false);
        }
        else
        {
            IloRange tmpRange = IloRange(cplexEnv, valueRHS, constrExpression, valueLHS, name.c_str());
            cplexModel.add(tmpRange);
            cplexConstrs.add(tmpRange);
            allowRepairOfConstraint.push_back(false);
        }
    }
    catch(IloException& e)
    {
        constrExpression.end();
        env->output->outputError("        Cplex exception caught when adding constraint to model: ", e.getMessage());
        return (false);
    }

    constrExpression.end();

    if(modelCopy)
        modelCopy->endRow(name, valueLHS, valueRHS, constant);

    numberOfConstraints++;
    return (true);
}

bool MIPSolverCplex::finalizeProblem()
{
    try
    {
        // A model can be rebuilt between iterations. End the previous extractor before replacing its handle,
        // so the environment does not retain an active CPLEX instance for the old model.
        if(cplexInstance.getImpl())
            cplexInstance.end();

        if(env->settings->getSetting<bool>("Dual.TreeStrategy.Multi.Reinitialize"))
        {
            int setSolLimit;
            bool discreteVariablesActivated = getDiscreteVariableStatus();

            if(isMainDualMIPSolver() && env->results->getNumberOfIterations() > 0)
            {
                setSolLimit = env->results->getCurrentIteration()->usedMIPSolutionLimit;
                discreteVariablesActivated = env->results->getCurrentIteration()->isMIP();
            }
            else
            {
                setSolLimit = env->settings->getSetting<int>("Dual.MIP.SolutionLimit.Initial");
            }

            cplexInstance = IloCplex(cplexModel);
            setSolutionLimit(setSolLimit);

            if(!discreteVariablesActivated)
            {
                activateDiscreteVariables(false);
            }
        }
        else
        {
            cplexInstance = IloCplex(cplexModel);
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Cplex exception caught when finalizing model", e.getMessage());
        return (false);
    }

    return (true);
}

void MIPSolverCplex::initializeSolverSettings()
{
    try
    {
        // Control solver output
        if(env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
        {
            cplexOutputStream = std::make_unique<OutputStream>(env, E_LogLevel::Info);
            cplexInstance.setOut(*cplexOutputStream);
            cplexInstance.setWarning(cplexEnv.getNullStream());
        }
        else
        {
            cplexInstance.setOut(cplexEnv.getNullStream());

            if(env->settings->getSetting<int>("Output.Console.LogLevel") <= static_cast<int>(E_LogLevel::Debug))
            {
                cplexOutputStream = std::make_unique<OutputStream>(env, E_LogLevel::Info);
                cplexInstance.setWarning(*cplexOutputStream);
            }
            else
                cplexInstance.setWarning(cplexEnv.getNullStream());
        }

        // Set termination tolerances
        cplexInstance.setParam(IloCplex::Param::MIP::Tolerances::MIPGap,
            getToleranceForSolver("Termination.ObjectiveGap.Relative", 0.0, 1.0, "MIP.Tolerances.MIPGap"));
        cplexInstance.setParam(IloCplex::Param::MIP::Tolerances::AbsMIPGap,
            env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute") / 1.0);
        cplexInstance.setParam(IloCplex::Param::Simplex::Tolerances::Feasibility,
            getToleranceForSolver("Primal.Tolerance.LinearConstraint", 1e-9, 1e-1, "Simplex.Tolerances.Feasibility"));
        cplexInstance.setParam(IloCplex::Param::MIP::Tolerances::Integrality,
            getToleranceForSolver("Primal.Tolerance.Integer", 0.0, 0.5, "MIP.Tolerances.Integrality"));
        cplexInstance.setParam(IloCplex::Param::Simplex::Tolerances::Optimality,
            env->settings->getSetting<double>("Dual.MIP.OptimalityTolerance"));

        // Adds a user-provided node limit
        if(int nodeLimit = env->settings->getSetting<int>("Dual.MIP.NodeLimit"); nodeLimit > 0)
            cplexInstance.setParam(IloCplex::Param::MIP::Limits::Nodes, static_cast<CPXLONG>(nodeLimit));

        // Set solution pool settings
        cplexInstance.setParam(IloCplex::Param::MIP::Pool::Intensity,
            env->settings->getSetting<int>("Subsolver.Cplex.SolutionPoolIntensity")); // Don't use 3 with heuristics
        cplexInstance.setParam(
            IloCplex::Param::MIP::Pool::Replace, env->settings->getSetting<int>("Subsolver.Cplex.SolutionPoolReplace"));
        cplexInstance.setParam(
            IloCplex::Param::MIP::Pool::RelGap, env->settings->getSetting<double>("Subsolver.Cplex.SolutionPoolGap"));
        cplexInstance.setParam(
            IloCplex::Param::MIP::Pool::Capacity, env->settings->getSetting<int>("Dual.MIP.SolutionPool.Capacity"));

        if(env->settings->getSetting<bool>("Dual.TreeStrategy.Multi.Reinitialize"))
        {
            if(!isMainDualMIPSolver() || env->results->getNumberOfIterations() == 0)
                cplexInstance.setParam(IloCplex::Param::MIP::Limits::Solutions,
                    env->settings->getSetting<int>("Dual.MIP.SolutionLimit.Initial"));
        }
        else
        {
            cplexInstance.setParam(IloCplex::Param::MIP::Limits::Solutions, 21000000);
        }

        // Set solver emphasis
        cplexInstance.setParam(
            IloCplex::Param::Emphasis::Numerical, env->settings->getSetting<int>("Subsolver.Cplex.NumericalEmphasis"));
        cplexInstance.setParam(
            IloCplex::Param::Emphasis::Memory, env->settings->getSetting<int>("Subsolver.Cplex.MemoryEmphasis"));

        // Set parameters for quadratics
        cplexInstance.setParam(
            IloCplex::Param::OptimalityTarget, env->settings->getSetting<int>("Subsolver.Cplex.OptimalityTarget"));

        // Set various solver specific MIP settings
        cplexInstance.setParam(
            IloCplex::Param::MIP::Strategy::Probe, env->settings->getSetting<int>("Subsolver.Cplex.Probe"));
        cplexInstance.setParam(
            IloCplex::Param::Emphasis::MIP, env->settings->getSetting<int>("Subsolver.Cplex.MIPEmphasis"));
        cplexInstance.setParam(
            IloCplex::Param::Parallel, env->settings->getSetting<int>("Subsolver.Cplex.ParallelMode"));

        // Set number of threads
        cplexInstance.setParam(IloCplex::Param::Threads, getNumberOfThreadsSetting());

        // Set the random seed, where zero means that the default of the solver is kept
        if(int randomSeed = env->settings->getSetting<int>("Dual.MIP.RandomSeed"); randomSeed != 0)
            cplexInstance.setParam(IloCplex::Param::RandomSeed, randomSeed);

        // Options for using swap file
        if(auto workdir = env->settings->getSetting<std::string>("Subsolver.Cplex.WorkDirectory"); workdir != "")
            cplexInstance.setParam(IloCplex::Param::WorkDir, workdir.c_str());

        if(auto workmem = env->settings->getSetting<double>("Subsolver.Cplex.WorkMemory"); workmem > 0)
            cplexInstance.setParam(IloCplex::Param::WorkMem, workmem);

        cplexInstance.setParam(
            IloCplex::Param::MIP::Strategy::File, env->settings->getSetting<int>("Subsolver.Cplex.NodeFile"));

        // Set feasibility relaxation parameters
        cplexInstance.setParam(
            IloCplex::Param::Feasopt::Mode, env->settings->getSetting<int>("Subsolver.Cplex.FeasOptMode"));
    }
    catch(IloException& e)
    {
        env->output->outputError(" Error when initializing Cplex parameters: ", e.getMessage());
    }
}

int MIPSolverCplex::addLinearConstraint(
    const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan, bool allowRepair)
{
    try
    {
        int numConstraintsBefore = static_cast<int>(cplexInstance.getNrows());

        IloExpr expr(cplexEnv);

        for(auto E : elements)
        {
            expr += E.second * cplexVars[E.first];
        }

        if(isGreaterThan)
        {
            IloRange tmpRange(cplexEnv, -constant, expr, IloInfinity);
            tmpRange.setName(name.c_str());

            cplexModel.add(tmpRange);
            extractModel();

            // Make sure that Cplex actually has added the constraint
            if(cplexInstance.getNrows() > numConstraintsBefore)
            {
                cplexConstrs.add(tmpRange);
                allowRepairOfConstraint.push_back(allowRepair);

                if(modelCopy)
                {
                    modelCopy->setRow(static_cast<int>(cplexConstrs.getSize()) - 1, name, elements,
                        isGreaterThan ? -constant : -SHOT_DBL_MAX, isGreaterThan ? SHOT_DBL_MAX : -constant);
                }
            }
            else
            {
                env->output->outputDebug("        Hyperplane not added by Cplex");
                tmpRange.end();
                return (-1);
            }
        }
        else
        {
            IloRange tmpRange(cplexEnv, -IloInfinity, expr, -constant);
            tmpRange.setName(name.c_str());

            cplexModel.add(tmpRange);
            extractModel();

            // Make sure that Cplex actually has added the constraint
            if(cplexInstance.getNrows() > numConstraintsBefore)
            {
                cplexConstrs.add(tmpRange);
                allowRepairOfConstraint.push_back(allowRepair);

                if(modelCopy)
                {
                    modelCopy->setRow(static_cast<int>(cplexConstrs.getSize()) - 1, name, elements,
                        isGreaterThan ? -constant : -SHOT_DBL_MAX, isGreaterThan ? SHOT_DBL_MAX : -constant);
                }
            }
            else
            {
                env->output->outputDebug("        Hyperplane not added by Cplex");
                tmpRange.end();
                return (-1);
            }
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when adding linear constraint", e.getMessage());
        return (-1);
    }

    // The index is used for cplexConstrs, which also contains the quadratic constraints, while CPLEX only counts the
    // linear rows
    return (static_cast<int>(cplexConstrs.getSize()) - 1);
}

bool MIPSolverCplex::addSpecialOrderedSet(E_SOSType type, VectorInteger variableIndexes, VectorDouble variableWeights)
{
    // A special ordered set makes the problem discrete, also without discrete variables
    isProblemDiscrete = true;

    try
    {
        IloNumVarArray variables(cplexEnv, variableIndexes.size());

        for(size_t i = 0; i < variableIndexes.size(); i++)
            variables[i] = cplexVars[variableIndexes[i]];

        if(variableWeights.size() > 0)
        {
            assert(variableWeights.size() == variableIndexes.size());

            IloNumArray weights(cplexEnv, variableWeights.size());

            for(size_t i = 0; i < variableWeights.size(); i++)
                weights[i] = variableWeights[i];

            if(type == E_SOSType::One)
                cplexModel.add(IloSOS1(cplexEnv, variables, weights));
            else if(type == E_SOSType::Two)
                cplexModel.add(IloSOS2(cplexEnv, variables, weights));
            else
            {
                env->output->outputError(
                    "        Error when adding special ordered set constraint: type not specified!");
                return (false);
            }
        }
        else
        {
            if(type == E_SOSType::One)
                cplexModel.add(IloSOS1(cplexEnv, variables));
            else if(type == E_SOSType::Two)
                cplexModel.add(IloSOS2(cplexEnv, variables));
            else
            {
                env->output->outputError(
                    "        Error when adding special ordered set constraint: type not specified!");
                return (false);
            }
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when adding special ordered set constraint", e.getMessage());
        return (false);
    }

    if(modelCopy)
        modelCopy->addSpecialOrderedSet(type, variableIndexes, variableWeights);

    return (true);
}

void MIPSolverCplex::activateDiscreteVariables(bool activate)
{
    if(hasSemiVariables())
        return;

    try
    {
        for(auto& C : cplexVarConvers)
        {
            C.end();
        }

        cplexVarConvers.clear();

        if(activate)
        {
            env->output->outputDebug("        Activating MIP strategy.");
            // Discrete variables were created as integers; ending the LP conversion restores those types.
            discreteVariablesActivated = true;
        }
        else
        {
            env->output->outputDebug("        Activating LP strategy.");
            // One conversion over the array avoids ending thousands of individual Concert extractables when
            // switching back to the MIP strategy. Continuous variables already have this type.
            auto conversion = IloConversion(cplexEnv, cplexVars, ILOFLOAT);
            cplexModel.add(conversion);
            cplexVarConvers.push_back(conversion);

            discreteVariablesActivated = false;
        }

        modelUpdated = true;
    }
    catch(IloException& e)
    {
        if(activate)
            env->output->outputError("        Error when activating discrete variables", e.getMessage());
    }
}

E_ProblemSolutionStatus MIPSolverCplex::getSolutionStatus()
{
    E_ProblemSolutionStatus MIPSolutionStatus;

    try
    {
        auto status = cplexInstance.getCplexStatus();

        if(status == IloCplex::CplexStatus::Optimal || status == IloCplex::CplexStatus::OptimalTol)
        {
            auto statusInstance = cplexInstance.getStatus();

            if(statusInstance == IloAlgorithm::Status::Optimal)
            {
                MIPSolutionStatus = E_ProblemSolutionStatus::Optimal;
            }
            else
            {
                MIPSolutionStatus = E_ProblemSolutionStatus::SolutionLimit;
            }
        }
        else if(status == IloCplex::CplexStatus::OptimalInfeas)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;
        }
        else if(status == IloCplex::CplexStatus::Feasible)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;
        }
        else if(status == IloCplex::CplexStatus::OptimalRelaxedQuad)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;
        }
        else if(status == IloCplex::CplexStatus::Infeasible)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Infeasible;
        }
        else if(status == IloCplex::CplexStatus::InfOrUnbd)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
        }
        else if(status == IloCplex::CplexStatus::Unbounded)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
        }
        else if(status == IloCplex::CplexStatus::NodeLimFeas)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::NodeLimit;
        }
        else if(status == IloCplex::CplexStatus::NumBest)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;
        }
        else if(status == IloCplex::CplexStatus::AbortTimeLim || status == IloCplex::CplexStatus::AbortDetTimeLim)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::TimeLimit;
        }
        else if(status == IloCplex::CplexStatus::SolLim)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::SolutionLimit;
        }
        else if(status == IloCplex::CplexStatus::AbortUser)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Abort;
        }
        // CPLEX stopped because of a failure, e.g., numerical trouble, with or without an integer solution. The
        // solutions are used, but the bound is not.
        else if(status == IloCplex::CplexStatus::FailFeas || status == IloCplex::CplexStatus::FailInfeas
            || status == IloCplex::CplexStatus::FailFeasNoTree || status == IloCplex::CplexStatus::FailInfeasNoTree)
        {
            MIPSolutionStatus = E_ProblemSolutionStatus::Numeric;
        }
        else
        {
            env->output->outputError("        MIP solver return status " + std::to_string(status));
            MIPSolutionStatus = E_ProblemSolutionStatus::Error;
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when obtaining solution status", e.getMessage());
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
    }

    return (MIPSolutionStatus);
}

E_ProblemSolutionStatus MIPSolverCplex::solveProblem()
{
    E_ProblemSolutionStatus MIPSolutionStatus;
    cachedSolutionHasChanged = true;

    // Keep the callback within this solve, including exception paths. It must be detached before a retry
    // replaces it, and while the CPLEX instance and environment are still alive.
    bool callbackAttached = false;
    auto removeCallback = [&](UserTerminationCallbackI* callback)
    {
        if(callbackAttached)
            cplexInstance.remove(callback);
        delete callback;
        callbackAttached = false;
    };
    std::unique_ptr<UserTerminationCallbackI, decltype(removeCallback)> infoCallback(nullptr, removeCallback);

    try
    {
        // If we in previous iteration solved a feasibility problem since the objective was unbounded, the original
        // objective needs to be restored
        if(objectiveFunctionReplacedWithZero)
        {
            cplexModel.remove(cplexInstance.getObjective());

            if(isMinimizationProblem)
                cplexModel.add(IloMinimize(cplexEnv, cplexObjectiveExpression));
            else
                cplexModel.add(IloMaximize(cplexEnv, cplexObjectiveExpression));

            modelUpdated = true;
        }

        restoreTemporaryVariableBounds();

        if(modelUpdated)
        {
            extractModel();
        }

        auto solveStarted = cplexInstance.getCplexTime();

        if(objectiveFunctionReplacedWithZero || !getDiscreteVariableStatus())
        {
            objectiveFunctionReplacedWithZero = false;

            // Fixes a deadlock bug in Cplex 12.7 and 12.8
            cplexEnv.setNormalizer(false);

            cplexInstance.solve();
            MIPSolutionStatus = MIPSolverCplex::getSolutionStatus();
        }
        else
        {
            infoCallback.reset(new(cplexEnv) UserTerminationCallbackI(env, cplexEnv));
            infoCallback->isForMainDualMIPSolver = isMainDualMIPSolver();
            cplexInstance.use(infoCallback.get());
            callbackAttached = true;

            // Fixes a deadlock bug in Cplex 12.7 and 12.8
            cplexEnv.setNormalizer(false);

            cplexInstance.solve();
            MIPSolutionStatus = getSolutionStatus();
        }

        MIPSolutionStatus = resolveWithNumericalEmphasis(MIPSolutionStatus, solveStarted);

        // An unbounded exact dual problem means that the problem is unbounded, so no point is needed. A problem of an
        // auxiliary instance is not a dual problem, so it is solved as is.
        bool isUnboundedExactDualProblem = MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded
            && (!isMainDualMIPSolver()
                || (env->results->getNumberOfIterations() > 0 && env->dualSolver->isDualProblemExact()));

        if(isUnboundedExactDualProblem)
            MIPSolutionStatus = resolveInfeasibleOrUnbounded(MIPSolutionStatus);

        // To find a point of an unbounded dual problem, its objective is temporarily bounded
        if(!isUnboundedExactDualProblem && MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded
            && isMainDualMIPSolver() && env->results->getNumberOfIterations() > 0)
            MIPSolutionStatus = resolveWithTemporaryVariableBounds(MIPSolutionStatus);

        // Try to solve a feasibility problem to get a valid solution point if unbounded and not when solving the
        // minimax-problem
        if(!isUnboundedExactDualProblem && MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded
            && isMainDualMIPSolver() && env->results->getNumberOfIterations() > 0)
        {
            cplexModel.remove(cplexInstance.getObjective());

            if(isMinimizationProblem)
                cplexModel.add(IloMinimize(cplexEnv, 0.0));
            else
                cplexModel.add(IloMaximize(cplexEnv, 0.0));

            extractModel();

            // The cutoff applies to the objective function value, which is now zero, so it would cut off all points
            auto cutOffParameter = isMinimizationProblem ? IloCplex::Param::MIP::Tolerances::UpperCutoff
                                                         : IloCplex::Param::MIP::Tolerances::LowerCutoff;
            double cutOff = cplexInstance.getParam(cutOffParameter);
            cplexInstance.setParam(cutOffParameter, isMinimizationProblem ? 1e75 : -1e75);

            cplexInstance.solve();
            MIPSolutionStatus = getSolutionStatus();

            cplexInstance.setParam(cutOffParameter, cutOff);

            if(MIPSolutionStatus == E_ProblemSolutionStatus::Optimal)
                MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;

            objectiveFunctionReplacedWithZero = true;
            modelUpdated = true;
            env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = true;
        }

        // If the previous repair failed, we can try this
        if(!isUnboundedExactDualProblem && MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded
            && isMainDualMIPSolver() && env->results->getNumberOfIterations() > 0)
        {
            repairInfeasibility();
            MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
            env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = true;
        }
    }

    catch(IloException& e)
    {
        infoCallback.reset();
        std::string errorString = e.getMessage();

        // Retry once if the problem is nonconvex. The optimality target only helps for nonconvex objectives, so a
        // nonconvex quadratic constraint gives the same error again, which would otherwise recurse indefinitely
        if(errorString.rfind("CPLEX Error  5002", 0) == 0
            && cplexInstance.getParam(IloCplex::Param::OptimalityTarget) != CPX_OPTIMALITYTARGET_OPTIMALGLOBAL)
        {
            cplexInstance.setParam(IloCplex::Param::OptimalityTarget, CPX_OPTIMALITYTARGET_OPTIMALGLOBAL);
            return (solveProblem());
        }

        env->output->outputError("        Error when solving MIP/LP problem", e.getMessage());
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
    }

    return (MIPSolutionStatus);
}

void MIPSolverCplex::restoreTemporaryVariableBounds()
{
    for(auto& [index, bounds] : variableBoundsToRestore)
        cplexVars[index].setBounds(bounds.first, bounds.second);

    variableBoundsToRestore.clear();
}

E_ProblemSolutionStatus MIPSolverCplex::resolveWithTemporaryVariableBounds(E_ProblemSolutionStatus status)
{
    auto objective = env->reformulatedProblem->objectiveFunction;
    auto objectiveClass = objective->properties.classification;
    bool isAuxiliaryVariableBounded = false;

    auto setTemporaryBounds = [&](int index, const PairDouble& originalBounds, const PairDouble& bounds)
    {
        cplexVars[index].setBounds(bounds.first, bounds.second);
        variableBoundsToRestore.emplace(index, originalBounds);
    };

    if(objectiveClass == E_ObjectiveFunctionClassification::Linear
        || objectiveClass == E_ObjectiveFunctionClassification::Quadratic)
    {
        if(!objective->isUnbounded() && !hasUnboundedObjectiveVariableInSolver())
            return (status);

        for(auto& V : env->reformulatedProblem->allVariables)
        {
            if(!V->properties.inObjectiveFunction)
                continue;

            if(V->isUnbounded() || isVariableUnboundedInSolver(V->getIndex()))
            {
                // The primal solution only contains the variables of the original problem
                double center = (V->getIndex() < (int)env->results->primalSolution.size())
                    ? env->results->primalSolution[V->getIndex()]
                    : 0.0;

                auto originalBounds = getCurrentVariableBounds(V->getIndex());
                setTemporaryBounds(V->getIndex(), originalBounds,
                    getTemporaryBoundsForUnboundedVariable(originalBounds.first, originalBounds.second, center));
            }
        }
    }
    else if(hasDualAuxiliaryObjectiveVariable())
    {
        // The primal bound is in the sense of the original problem, and the auxiliary variable in that of the
        // reformulated problem
        double center = 0.0;

        if(env->results->hasPrimalSolution())
            center = (objective->direction == env->problem->objectiveFunction->direction)
                ? env->results->getPrimalBound()
                : -env->results->getPrimalBound();

        // Only bounded in the direction of improvement, since the variable can always have a worse value than the
        // objective function. The problem is thus not made infeasible.
        int index = getDualAuxiliaryObjectiveVariableIndex();
        auto originalBounds = getCurrentVariableBounds(index);
        auto bounds = getTemporaryBoundsForUnboundedVariable(originalBounds.first, originalBounds.second, center);

        if(isMinimizationProblem)
            bounds.second = originalBounds.second;
        else
            bounds.first = originalBounds.first;

        setTemporaryBounds(index, originalBounds, bounds);
        isAuxiliaryVariableBounded = true;
    }

    if(variableBoundsToRestore.empty())
        return (status);

    cplexInstance.solve();
    status = MIPSolverCplex::getSolutionStatus();

    // The point is only feasible since the problem has been changed
    if(status == E_ProblemSolutionStatus::Optimal)
        status = E_ProblemSolutionStatus::Feasible;

    // CPLEX can also report an infeasible problem as infeasible or unbounded. The bound of the auxiliary variable does
    // not make a problem infeasible, so the result is then valid for the dual problem without it.
    if(status != E_ProblemSolutionStatus::Infeasible || !isAuxiliaryVariableBounded)
        env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = true;

    return (status);
}

E_ProblemSolutionStatus MIPSolverCplex::resolveInfeasibleOrUnbounded(E_ProblemSolutionStatus status)
{
    try
    {
        auto cplexStatus = cplexInstance.getCplexStatus();

        if(cplexStatus != IloCplex::CplexStatus::InfOrUnbd && cplexStatus != IloCplex::CplexStatus::Unbounded)
            return (status);

        auto reduce = cplexInstance.getParam(IloCplex::Param::Preprocessing::Reduce);

        if(cplexStatus == IloCplex::CplexStatus::InfOrUnbd)
        {
            cplexInstance.setParam(IloCplex::Param::Preprocessing::Reduce, 0);
            cplexInstance.solve();
            status = MIPSolverCplex::getSolutionStatus();
            cplexInstance.setParam(IloCplex::Param::Preprocessing::Reduce, reduce);
        }

        // CPLEX reports a problem as unbounded when it finds an improving ray, which says nothing about whether the
        // problem has a feasible point, e.g., for contradicting rows y >= x and y <= x - 1 when minimizing y. Without
        // a solution, the problem is therefore solved without an objective, and thus without the cutoff that refers
        // to it, to find out whether it is infeasible.
        if(cplexInstance.getCplexStatus() == IloCplex::CplexStatus::Unbounded && !cplexInstance.isPrimalFeasible())
        {
            auto cutOffParameter = isMinimizationProblem ? IloCplex::Param::MIP::Tolerances::UpperCutoff
                                                         : IloCplex::Param::MIP::Tolerances::LowerCutoff;
            double cutOff = cplexInstance.getParam(cutOffParameter);

            cplexModel.remove(cplexInstance.getObjective());
            cplexModel.add(isMinimizationProblem ? IloMinimize(cplexEnv, 0.0) : IloMaximize(cplexEnv, 0.0));
            extractModel();

            cplexInstance.setParam(cutOffParameter, isMinimizationProblem ? 1e75 : -1e75);
            cplexInstance.setParam(IloCplex::Param::Preprocessing::Reduce, 0);
            cplexInstance.solve();

            if(cplexInstance.getCplexStatus() == IloCplex::CplexStatus::Infeasible)
            {
                env->output->outputDebug("        CPLEX reports an unbounded ray, but the problem is infeasible.");
                status = E_ProblemSolutionStatus::Infeasible;
            }

            cplexInstance.setParam(cutOffParameter, cutOff);
            cplexInstance.setParam(IloCplex::Param::Preprocessing::Reduce, reduce);

            cplexModel.remove(cplexInstance.getObjective());

            if(isMinimizationProblem)
                cplexModel.add(IloMinimize(cplexEnv, cplexObjectiveExpression));
            else
                cplexModel.add(IloMaximize(cplexEnv, cplexObjectiveExpression));

            extractModel();
        }
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Error when solving MIP/LP problem without presolve reductions", e.getMessage());
        status = E_ProblemSolutionStatus::Error;
    }

    return (status);
}

E_ProblemSolutionStatus MIPSolverCplex::resolveInfeasibleWithoutPresolve(E_ProblemSolutionStatus status)
{
    try
    {
        if(!cplexInstance.getParam(IloCplex::Param::Preprocessing::Presolve))
            return (status);

        env->output->outputDebug("        CPLEX reports the problem as infeasible, so it is solved again without "
                                 "presolve.");

        // Without turning off the advanced start, CPLEX reuses the infeasibility found in the previous solve
        auto advance = cplexInstance.getParam(IloCplex::Param::Advance);

        cplexInstance.setParam(IloCplex::Param::Preprocessing::Presolve, false);
        cplexInstance.setParam(IloCplex::Param::Advance, 0);
        cplexInstance.solve();
        status = MIPSolverCplex::getSolutionStatus();
        cplexInstance.setParam(IloCplex::Param::Preprocessing::Presolve, true);
        cplexInstance.setParam(IloCplex::Param::Advance, advance);
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when solving MIP/LP problem without presolve", e.getMessage());
        status = E_ProblemSolutionStatus::Error;
    }

    return (status);
}

E_ProblemSolutionStatus MIPSolverCplex::resolveWithNumericalEmphasis(
    E_ProblemSolutionStatus status, double solveStarted)
{
    // A cutoff or another stopping condition must not trigger infeasibility recovery.
    if(status != E_ProblemSolutionStatus::Numeric
        && !(status == E_ProblemSolutionStatus::Infeasible
            && cplexInstance.getCplexStatus() == IloCplex::CplexStatus::Infeasible))
        return status;

    try
    {
        auto numericalEmphasis = cplexInstance.getParam(IloCplex::Param::Emphasis::Numerical);
        auto advance = cplexInstance.getParam(IloCplex::Param::Advance);
        auto presolve = cplexInstance.getParam(IloCplex::Param::Preprocessing::Presolve);
        auto timeLimit = cplexInstance.getParam(IloCplex::Param::TimeLimit);

        auto solve = [&](bool withoutPresolve)
        {
            double remainingTime = timeLimit - (cplexInstance.getCplexTime() - solveStarted);
            if(remainingTime <= 0.0)
                return E_ProblemSolutionStatus::TimeLimit;

            cplexInstance.setParam(IloCplex::Param::TimeLimit, remainingTime);
            if(withoutPresolve)
                return resolveInfeasibleWithoutPresolve(status);

            cplexInstance.setParam(IloCplex::Param::Emphasis::Numerical, true);
            // Discard the failed state rather than reusing its basis or search tree.
            cplexInstance.setParam(IloCplex::Param::Advance, 0);
            cplexInstance.solve();
            return MIPSolverCplex::getSolutionStatus();
        };

        // Restore the original settings also if a retry throws.
        try
        {
            if(!numericalEmphasis)
            {
                env->output->outputDebug("        Numerical trouble or infeasibility in CPLEX, so the problem is "
                                         "solved again with numerical emphasis.");
                status = solve(false);
            }

            if(status == E_ProblemSolutionStatus::Infeasible
                && cplexInstance.getCplexStatus() == IloCplex::CplexStatus::Infeasible && presolve)
                status = solve(true);
        }
        catch(...)
        {
            cplexInstance.setParam(IloCplex::Param::TimeLimit, timeLimit);
            cplexInstance.setParam(IloCplex::Param::Emphasis::Numerical, numericalEmphasis);
            cplexInstance.setParam(IloCplex::Param::Advance, advance);
            cplexInstance.setParam(IloCplex::Param::Preprocessing::Presolve, presolve);
            throw;
        }

        cplexInstance.setParam(IloCplex::Param::TimeLimit, timeLimit);
        cplexInstance.setParam(IloCplex::Param::Emphasis::Numerical, numericalEmphasis);
        cplexInstance.setParam(IloCplex::Param::Advance, advance);
        cplexInstance.setParam(IloCplex::Param::Preprocessing::Presolve, presolve);
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when solving MIP/LP problem with numerical emphasis", e.getMessage());
        status = E_ProblemSolutionStatus::Error;
    }

    return (status);
}

bool MIPSolverCplex::repairInfeasibility()
{
    if(env->dualSolver->generatedHyperplanes.size() == 0)
        return (false);

    try
    {
        if(modelUpdated)
        {
            extractModel();
        }

        IloNumArray relax(cplexEnv);

        int numCurrConstraints = static_cast<int>(cplexConstrs.getSize());
        int numOrigConstraints = env->reformulatedProblem->properties.numberOfLinearConstraints
            + env->reformulatedProblem->properties.numberOfConvexQuadraticConstraints;

        relax.add(numOrigConstraints, 0.0);

        for(int i = numOrigConstraints; i < numCurrConstraints; i++)
        {
            if(allowRepairOfConstraint[i])
            {
                relax.add(1 / (((double)i) - numOrigConstraints + 1.0));
            }
            else
            {
                relax.add(0.0);
            }
        }

        // Saves the relaxation weights to a file
        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            VectorDouble weights(relax.getSize());

            for(int i = 0; i < relax.getSize(); i++)
                weights[i] = relax[i];

            VectorString constraints(cplexConstrs.getSize());

            for(int i = 0; i < cplexConstrs.getSize(); i++)
            {
                std::ostringstream expression;
                expression << cplexConstrs[i];
                constraints[i] = expression.str();
            }

            auto filename = fmt::format("{}/dualiter{}_infeasrelaxweights.txt",
                env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->results->getCurrentIteration()->iterationNumber - 1);

            Utilities::saveVariablePointVectorToFile(weights, constraints, filename);
        }

        if(cplexInstance.feasOpt(cplexConstrs, relax))
        {
            IloNumArray infeas(cplexEnv);
            IloNumArray vals(cplexEnv);

            cplexInstance.getInfeasibilities(infeas, cplexConstrs);

            int numRepairs = 0;

            for(int i = numOrigConstraints; i < numCurrConstraints; i++)
            {
                if(infeas[i] > 1e-10) // Cplex does not accept too small values, so zero cannot be used
                {
                    numRepairs++;
                    env->output->outputDebug("        Constraint: " + std::to_string(i)
                        + " repaired with infeasibility = " + std::to_string(infeas[i]));
                    double newRHS = cplexConstrs[i].getUB() + 1.5 * infeas[i];

                    cplexConstrs[i].setUB(newRHS);

                    if(modelCopy)
                        modelCopy->setRowUpperBound(i, newRHS);
                }
                else if(infeas[i] < -1e-10) // Should not happen for generated cuts
                {
                    numRepairs++;
                    env->output->outputDebug("        Constraint: " + std::to_string(i)
                        + " repaired with infeasibility = " + std::to_string(infeas[i]));
                    double newLHS = cplexConstrs[i].getLB() + 1.5 * infeas[i];
                    cplexConstrs[i].setLB(newLHS);

                    if(modelCopy)
                        modelCopy->setRowLowerBound(i, newLHS);
                }
            }

            extractModel();

            env->results->getCurrentIteration()->numberOfInfeasibilityRepairedConstraints = numRepairs;

            if(env->settings->getSetting<bool>("Output.Debug.Enable"))
            {
                auto filename = fmt::format("{}/dualiter{}_infeasrelax",
                    env->settings->getSetting<std::string>("Output.Debug.Path"),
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

        env->output->outputDebug("        Could not repair the infeasible dual problem.");
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when trying to repair infeasibility", e.getMessage());
    }

    return (false);
}

int MIPSolverCplex::increaseSolutionLimit(int increment)
{
    int sollim = 0;

    try
    {
        cplexInstance.setParam(IloCplex::Param::MIP::Limits::Solutions,
            cplexInstance.getParam(IloCplex::Param::MIP::Limits::Solutions) + increment);
        sollim = static_cast<int>(std::min<CPXLONG>(
            cplexInstance.getParam(IloCplex::Param::MIP::Limits::Solutions), std::numeric_limits<int>::max()));
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when increasing solution limit", e.getMessage());
    }

    return (sollim);
}

void MIPSolverCplex::setSolutionLimit(long limit)
{
    if(limit <= 1)
        limit = 1;

    try
    {
        cplexInstance.setParam(IloCplex::Param::MIP::Limits::Solutions, limit);
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when setting solution limit", e.getMessage());
    }
}

int MIPSolverCplex::getSolutionLimit()
{
    int solLim = 0;

    try
    {
        solLim = static_cast<int>(std::min<CPXLONG>(
            cplexInstance.getParam(IloCplex::Param::MIP::Limits::Solutions), std::numeric_limits<int>::max()));
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when obtaining solution limit", e.getMessage());
    }

    return (solLim);
}

VectorDouble MIPSolverCplex::getVariableSolution(int solIdx)
{
    bool isMIP = getDiscreteVariableStatus() && isProblemDiscrete;
    int numVar = static_cast<int>(cplexVars.getSize());
    VectorDouble solution(numVar);

    IloNumArray tmpSolsCplex(cplexEnv);

    try
    {
        if(isMIP)
        {
            cplexInstance.getValues(cplexVars, tmpSolsCplex, solIdx);
        }
        else
        {
            cplexInstance.getValues(cplexVars, tmpSolsCplex);
        }

        for(int i = 0; i < numVar; i++)
        {
            solution.at(i) = tmpSolsCplex[i];
        }
    }
    catch(IloException& e)
    {
        if(isMIP)
            env->output->outputError(
                "        Error when reading solution with index for MIP " + std::to_string(solIdx), e.getMessage());
        else
            env->output->outputError("        Error when reading solution for LP", e.getMessage());
    }

    tmpSolsCplex.end();
    return (solution);
}

int MIPSolverCplex::getNumberOfSolutions()
{
    int numSols = 0;
    bool isMIP = getDiscreteVariableStatus();

    try
    {
        if(isProblemDiscrete && isMIP)
        {
            numSols = static_cast<int>(cplexInstance.getSolnPoolNsolns());
        }
        else
        {
            // LP problem
            auto cplexStatus = cplexInstance.getStatus();

            if(cplexStatus == IloAlgorithm::Status::Optimal || cplexStatus == IloAlgorithm::Status::Feasible)
                numSols = 1;
            else
                numSols = 0;
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when obtaining number of solutions", e.getMessage());
    }

    return (numSols);
}

double MIPSolverCplex::getObjectiveValue(int solIdx)
{
    bool isMIP = getDiscreteVariableStatus() && isProblemDiscrete;

    double objVal = NAN;

    if(!isMIP && solIdx > 0) // LP problems only have one solution!
    {
        env->output->outputError(
            "        Cannot obtain solution with index " + std::to_string(solIdx) + " since the problem is LP/QP!");
        return (objVal);
    }

    try
    {
        if(isMIP)
        {
            objVal = cplexInstance.getObjValue(solIdx);
        }
        else
        {
            objVal = cplexInstance.getObjValue();
        }
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Error when obtaining objective value for solution index " + std::to_string(solIdx),
            e.getMessage());
    }

    return (objVal);
}

void MIPSolverCplex::setTimeLimit(double seconds)
{
    try
    {
        if(seconds > 1e+75)
        {
            // The largest value CPLEX accepts, since an earlier limit can be shorter
            cplexInstance.setParam(IloCplex::Param::TimeLimit, 1e+75);
        }
        else if(seconds > 0)
        {
            cplexInstance.setParam(IloCplex::Param::TimeLimit, seconds);
        }
        else
        {
            cplexInstance.setParam(IloCplex::Param::TimeLimit, 0.01);
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when setting time limit", e.getMessage());
    }
}

void MIPSolverCplex::setCutOff(double cutOff)
{
    try
    {
        if(isMinimizationProblem)
        {
            cplexInstance.setParam(IloCplex::Param::MIP::Tolerances::UpperCutoff, cutOff);
            env->output->outputDebug(fmt::format("        Setting cutoff value to  {} for minimization.", cutOff));
        }
        else
        {
            cplexInstance.setParam(IloCplex::Param::MIP::Tolerances::LowerCutoff, cutOff);
            env->output->outputDebug(fmt::format("        Setting cutoff value to  {} for maximization.", cutOff));
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when setting cut off value", e.getMessage());
    }
}

void MIPSolverCplex::setCutOffAsConstraint(double cutOff)
{
    if(cutOff == SHOT_DBL_MAX || cutOff == SHOT_DBL_MIN)
        return;

    try
    {
        if(!cutOffConstraintDefined)
        {
            if(env->reformulatedProblem->objectiveFunction->properties.isMaximize)
            {
                IloRange tmpRange(cplexEnv, cutOff, cplexObjectiveExpression);
                tmpRange.setName("CUTOFF_C");
                cplexModel.add(tmpRange);
                cplexConstrs.add(tmpRange);
                allowRepairOfConstraint.push_back(false);

                env->output->outputDebug(
                    "        Setting cutoff constraint to " + Utilities::toString(cutOff) + " for maximization.");
            }
            else
            {
                IloRange tmpRange(cplexEnv, -IloInfinity, cplexObjectiveExpression, cutOff);
                tmpRange.setName("CUTOFF_C");
                cplexModel.add(tmpRange);
                cplexConstrs.add(tmpRange);
                allowRepairOfConstraint.push_back(false);

                env->output->outputDebug(
                    "        Setting cutoff constraint to " + Utilities::toString(cutOff) + " for minimization.");
            }

            cutOffConstraintIndex = static_cast<int>(cplexConstrs.getSize()) - 1;

            if(modelCopy)
                modelCopy->setCutOffRow(cutOffConstraintIndex, isMinimizationProblem, cutOff);

            modelUpdated = true;

            cutOffConstraintDefined = true;
        }
        else
        {
            if(env->reformulatedProblem->objectiveFunction->properties.isMaximize)
            {
                if(hasDualAuxiliaryObjectiveVariable())
                    cplexConstrs[cutOffConstraintIndex].setLB(cutOff);
                else
                    cplexConstrs[cutOffConstraintIndex].setLB(
                        cutOff - env->reformulatedProblem->objectiveFunction->constant);

                env->output->outputDebug(
                    "        Setting cutoff constraint value to " + Utilities::toString(cutOff) + " for maximization.");
            }
            else
            {
                if(hasDualAuxiliaryObjectiveVariable())
                    cplexConstrs[cutOffConstraintIndex].setUB(cutOff);
                else
                    cplexConstrs[cutOffConstraintIndex].setUB(
                        cutOff - env->reformulatedProblem->objectiveFunction->constant);

                env->output->outputDebug(
                    "        Setting cutoff constraint to " + Utilities::toString(cutOff) + " for minimization.");
            }

            if(modelCopy)
                modelCopy->setCutOffRowValue(cutOffConstraintIndex, isMinimizationProblem, cutOff);

            modelUpdated = true;
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when setting cut off value through constraint", e.getMessage());
    }
}

void MIPSolverCplex::addMIPStart(VectorDouble point)
{
    assert(point.size() == static_cast<size_t>(this->numberOfVariables - numberOfIntegerCutVariables));

    IloNumArray startVal(cplexEnv);

    for(double P : point)
        startVal.add(P);

    auto startVars = IloNumVarArray(cplexEnv);

    // Not all variables in cplexVars are yet in the MIP start (e.g. variables from integer cuts)
    for(int i = 0; i < startVal.getSize(); i++)
        startVars.add(cplexVars[i]);

    assert(variableNames.size() == static_cast<size_t>(this->numberOfVariables));
    assert(startVars.getSize() == startVal.getSize());

    try
    {
        // A new primal solution is at least as good as the previous ones, so only the latest one is kept
        deleteMIPStartsWithName("shot_primalstart");
        cplexInstance.addMIPStart(startVars, startVal, IloCplex::MIPStartAuto, "shot_primalstart");
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when adding MIP starting point", e.getMessage());
    }

    startVal.end();
    startVars.end();

    env->output->outputDebug("        Added MIP starting point.");
}

void MIPSolverCplex::addPartialMIPStart(VectorInteger variableIndexes, VectorDouble variableValues)
{
    assert(variableIndexes.size() == variableValues.size());

    IloNumArray startVal(cplexEnv);
    auto startVars = IloNumVarArray(cplexEnv);

    for(size_t i = 0; i < variableIndexes.size(); i++)
    {
        startVars.add(cplexVars[variableIndexes[i]]);
        startVal.add(variableValues[i]);
    }

    try
    {
        // Cplex tries all stored starts in each solve, so only the latest partial start is kept
        deleteMIPStartsWithName("shot_partialstart");

        // The values are fixed and the LP solved for the other variables
        cplexInstance.addMIPStart(startVars, startVal, IloCplex::MIPStartSolveFixed, "shot_partialstart");
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when adding partial MIP starting point", e.getMessage());
    }

    startVal.end();
    startVars.end();

    env->output->outputDebug("        Added partial MIP starting point.");
}

void MIPSolverCplex::deleteMIPStarts()
{
    int numStarts = cplexInstance.getNMIPStarts();

    if(numStarts > 0)
    {
        try
        {
            cplexInstance.deleteMIPStarts(0, numStarts);
        }
        catch(IloException& e)
        {
            env->output->outputError("        Error when deleting MIP starting points", e.getMessage());
        }

        env->output->outputDebug("        Deleted " + std::to_string(numStarts) + " MIP starting points.");
    }
}

void MIPSolverCplex::deleteMIPStartsWithName(const char* name)
{
    for(int i = cplexInstance.getNMIPStarts() - 1; i >= 0; i--)
    {
        auto startName = cplexInstance.getMIPStartName(i);

        if(startName != nullptr && std::strcmp(startName, name) == 0)
            cplexInstance.deleteMIPStarts(i);
    }
}

void MIPSolverCplex::extractModel()
{
    struct MIPStart
    {
        VectorInteger variableIndexes;
        VectorDouble values;
        IloCplex::MIPStartEffort effort;
        std::string name;
    };

    std::vector<MIPStart> starts;

    // The starts can only be read when the problem is a MIP, e.g. not when the discrete variables are relaxed. The
    // model must be extracted also if this fails, since the callers rely on it.
    try
    {
        int numStarts = cplexInstance.isMIP() ? cplexInstance.getNMIPStarts() : 0;

        // Only the variables in the previously extracted model can be queried
        auto extractedVars = IloNumVarArray(cplexEnv);
        VectorInteger extractedIndexes;

        if(numStarts > 0)
        {
            for(int i = 0; i < cplexVars.getSize(); i++)
            {
                if(cplexInstance.isExtracted(cplexVars[i]))
                {
                    extractedVars.add(cplexVars[i]);
                    extractedIndexes.push_back(i);
                }
            }
        }

        for(int i = 0; i < numStarts; i++)
        {
            IloNumArray values(cplexEnv);
            IloBoolArray isSet(cplexEnv);

            MIPStart start;
            start.effort = cplexInstance.getMIPStart(i, extractedVars, values, isSet);

            auto name = cplexInstance.getMIPStartName(i);
            start.name = (name != nullptr) ? name : "";

            for(int j = 0; j < values.getSize(); j++)
            {
                if(isSet[j])
                {
                    start.variableIndexes.push_back(extractedIndexes[j]);
                    start.values.push_back(values[j]);
                }
            }

            starts.push_back(start);

            values.end();
            isSet.end();
        }

        extractedVars.end();
    }
    catch(IloException& e)
    {
        starts.clear();
        env->output->outputDebug(fmt::format("        Could not keep the MIP starts in Cplex: {}", e.getMessage()));
    }

    cplexInstance.extract(cplexModel);
    modelUpdated = false;

    if(starts.empty() || !cplexInstance.isMIP())
        return;

    try
    {
        for(auto& S : starts)
        {
            auto startVars = IloNumVarArray(cplexEnv);
            IloNumArray startVal(cplexEnv);

            for(size_t j = 0; j < S.variableIndexes.size(); j++)
            {
                startVars.add(cplexVars[S.variableIndexes[j]]);
                startVal.add(S.values[j]);
            }

            cplexInstance.addMIPStart(startVars, startVal, S.effort, S.name.empty() ? nullptr : S.name.c_str());

            startVars.end();
            startVal.end();
        }
    }
    catch(IloException& e)
    {
        env->output->outputDebug(fmt::format("        Could not add back the MIP starts in Cplex: {}", e.getMessage()));
    }
}

void MIPSolverCplex::writeProblemToFile(std::string filename)
{
    try
    {
        if(objectiveFunctionReplacedWithZero)
        {
            cplexModel.remove(cplexInstance.getObjective());

            if(isMinimizationProblem)
                cplexModel.add(IloMinimize(cplexEnv, cplexObjectiveExpression));
            else
                cplexModel.add(IloMaximize(cplexEnv, cplexObjectiveExpression));

            modelUpdated = true;
            objectiveFunctionReplacedWithZero = false;
        }

        if(modelUpdated)
        {
            // Extract the model if we have updated the constraints
            extractModel();
        }

        cplexInstance.exportModel(filename.c_str());
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when saving model to file", e.getMessage());
    }
}

void MIPSolverCplex::fixVariable(int varIndex, double value) { updateVariableBound(varIndex, value, value); }

void MIPSolverCplex::updateVariableBound(int varIndex, double lowerBound, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableBounds(varIndex, lowerBound, upperBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.first == lowerBound && currentVariableBounds.second == upperBound)
        return;

    try
    {
        variableBoundsToRestore.erase(varIndex);
        cplexVars[varIndex].setBounds(lowerBound, upperBound);
        modelUpdated = true;
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }
}

void MIPSolverCplex::updateVariableLowerBound(int varIndex, double lowerBound)
{
    if(modelCopy)
        modelCopy->setVariableLowerBound(varIndex, lowerBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.first == lowerBound)
        return;

    try
    {
        variableBoundsToRestore.erase(varIndex);
        cplexVars[varIndex].setBounds(lowerBound, currentVariableBounds.second);
        modelUpdated = true;
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }
}

void MIPSolverCplex::updateVariableUpperBound(int varIndex, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableUpperBound(varIndex, upperBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.second == upperBound)
        return;

    try
    {
        variableBoundsToRestore.erase(varIndex);
        cplexVars[varIndex].setBounds(currentVariableBounds.first, upperBound);
        modelUpdated = true;
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }
}

PairDouble MIPSolverCplex::getCurrentVariableBounds(int varIndex)
{
    // The temporary bounds are only for finding a point
    if(auto bounds = variableBoundsToRestore.find(varIndex); bounds != variableBoundsToRestore.end())
        return (bounds->second);

    PairDouble tmpBounds;

    try
    {
        tmpBounds.first = cplexVars[varIndex].getLB();
        tmpBounds.second = cplexVars[varIndex].getUB();
    }
    catch(IloException& e)
    {
        env->output->outputError(
            "        Error when obtaining variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }
    return (tmpBounds);
}

double MIPSolverCplex::getUnboundedVariableBoundValue() { return capabilities.unboundedVariableBound; }

VectorDouble MIPSolverCplex::getConstraintDualSolution()
{
    VectorDouble duals;

    try
    {
        // A problem with discrete variables has no dual values
        if(cplexInstance.isMIP())
            return (duals);

        IloNumArray values(cplexEnv);
        cplexInstance.getDuals(values, cplexConstrs);

        for(IloInt i = 0; i < values.getSize(); i++)
            duals.push_back(values[i]);

        values.end();
    }
    catch(IloException& e)
    {
        env->output->outputDebug(fmt::format("        Dual values not available from Cplex: {}", e.getMessage()));
        duals.clear();
    }

    return (duals);
}

double MIPSolverCplex::getDualObjectiveValue()
{
    bool isMIP = getDiscreteVariableStatus();
    double objVal = (isMinimizationProblem ? SHOT_DBL_MIN : SHOT_DBL_MAX);

    // With the global optimality target, CPLEX solves a continuous problem with nonconvex quadratic terms with branch
    // and bound, which has a bound also when it is interrupted, and whose objective value is not a bound when the gap
    // is not zero. Only then is the best bound available for a continuous problem.
    bool isBranchAndBound = isMIP;

    if(!isMIP && cplexInstance.getParam(IloCplex::Param::OptimalityTarget) == CPX_OPTIMALITYTARGET_OPTIMALGLOBAL)
    {
        try
        {
            cplexInstance.getBestObjValue();
            isBranchAndBound = true;
        }
        catch(IloException&)
        {
        }
    }

    if(!isDualBoundAvailable(getSolutionStatus(), isBranchAndBound))
        return (objVal);

    try
    {
        // CPLEX gives a missing bound as 1e75 or -1e75, which is a finite value to SHOT
        if(isBranchAndBound)
        {
            double bound = cplexInstance.getBestObjValue();

            // The bound is on the other side of the objective value when no nodes remain, since they have all been
            // pruned, e.g., with the objective value of a MIP start. The solution is then optimal.
            bool areAllNodesPruned = isMinimizationProblem ? bound >= 1e75 : bound <= -1e75;

            if(std::abs(bound) < 1e75)
                objVal = bound;
            else if(areAllNodesPruned && cplexInstance.getCplexStatus() == IloCplex::Optimal)
                objVal = cplexInstance.getObjValue();
        }
        else if(getSolutionStatus() == E_ProblemSolutionStatus::Optimal)
        {
            objVal = cplexInstance.getObjValue();
        }
    }
    catch(IloException&)
    {
        // Happens for infeasible LP
    }

    return (objVal);
}

void MIPSolverCplex::checkParameters() { }

bool MIPSolverCplex::createIntegerCut(IntegerCut& integerCut)
{
    bool allowIntegerCutRepair = env->settings->getSetting<bool>("Dual.MIP.InfeasibilityRepair.IntegerCuts");

    if(!canCreateIntegerCut(integerCut))
        return (false);

    try
    {
        int numConstraintsBefore = static_cast<int>(cplexInstance.getNrows());
        IloExpr expr(cplexEnv);
        size_t index = 0;

        for(auto& I : integerCut.variableIndexes)
        {
            auto VAR = env->reformulatedProblem->getVariable(I);
            int variableValue = integerCut.variableValues[index];
            auto variable = cplexVars[VAR->getIndex()];

            assert(VAR->properties.type == E_VariableType::Binary || VAR->properties.type == E_VariableType::Integer
                || VAR->properties.type == E_VariableType::Semiinteger);

            if(variableValue == VAR->upperBound)
            {
                expr += (variableValue - variable);
            }
            else if(variableValue == VAR->lowerBound)
            {
                expr += (variable - variableValue);
            }
            else
            {
                numberOfVariables += 2;
                numberOfIntegerCutVariables += 2;

                // The data of the variables is indexed up to numberOfVariables, e.g. when the discrete variables are
                // activated again after the relaxation strategy, so the auxiliary variables w (continuous) and v
                // (binary) are included
                variableTypes.push_back(E_VariableType::Real);
                variableTypes.push_back(E_VariableType::Binary);
                variableNames.push_back(fmt::format("wIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                variableNames.push_back(fmt::format("vIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                variableLowerBounds.push_back(0.0);
                variableLowerBounds.push_back(0.0);
                variableUpperBounds.push_back(getUnboundedVariableBoundValue());
                variableUpperBounds.push_back(1.0);

                auto w = IloNumVar(cplexEnv, 0, getUnboundedVariableBoundValue(), ILOFLOAT,
                    fmt::format("wIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index).c_str());
                cplexVars.add(w);
                cplexModel.add(w);

                auto v = IloNumVar(cplexEnv, 0, 1, ILOBOOL,
                    fmt::format("vIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index).c_str());
                cplexVars.add(v);
                cplexModel.add(v);

                expr += 1.0 * w;

                double M1 = 2 * (variableValue - VAR->lowerBound);
                double M2 = 2 * (VAR->upperBound - variableValue);

                int tmpNumConstraints = static_cast<int>(cplexInstance.getNrows());
                IloRange cut1(cplexEnv, -IloInfinity, -w - variable, -variableValue,
                    fmt::format("IC{}_{}_1a", env->solutionStatistics.numberOfIntegerCuts, index).c_str());
                cplexModel.add(cut1);

                if(cplexInstance.getNrows() > tmpNumConstraints)
                {
                    extractModel();
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    cplexConstrs.add(cut1);
                    allowRepairOfConstraint.push_back(false);
                }

                tmpNumConstraints = static_cast<int>(cplexInstance.getNrows());
                IloRange cut2(cplexEnv, -variableValue, w - variable, IloInfinity,
                    fmt::format("IC{}_{}_1b", env->solutionStatistics.numberOfIntegerCuts, index).c_str());
                cplexModel.add(cut2);

                if(cplexInstance.getNrows() > tmpNumConstraints)
                {
                    extractModel();
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    cplexConstrs.add(cut2);
                    allowRepairOfConstraint.push_back(false);
                }

                tmpNumConstraints = static_cast<int>(cplexInstance.getNrows());
                IloRange cut3(cplexEnv, -IloInfinity, w - variable + M1 * v, -variableValue + M1,
                    fmt::format("IC{}_{}_2", env->solutionStatistics.numberOfIntegerCuts, index).c_str());
                cplexModel.add(cut3);

                if(cplexInstance.getNrows() > tmpNumConstraints)
                {
                    extractModel();
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    cplexConstrs.add(cut3);
                    allowRepairOfConstraint.push_back(false);
                }

                tmpNumConstraints = static_cast<int>(cplexInstance.getNrows());
                IloRange cut4(cplexEnv, -IloInfinity, w + variable - M2 * v, variableValue,
                    fmt::format("IC{}_{}_3", env->solutionStatistics.numberOfIntegerCuts, index).c_str());
                cplexModel.add(cut4);

                if(cplexInstance.getNrows() > tmpNumConstraints)
                {
                    extractModel();
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    cplexConstrs.add(cut4);
                    allowRepairOfConstraint.push_back(false);
                }
            }

            index++;
        }

        int tmpNumConstraints = static_cast<int>(cplexInstance.getNrows());
        IloRange cut5(
            cplexEnv, 1, expr, IloInfinity, fmt::format("IC{}_4", env->solutionStatistics.numberOfIntegerCuts).c_str());
        cplexModel.add(cut5);

        if(cplexInstance.getNrows() > tmpNumConstraints)
        {
            extractModel();
            integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
            cplexConstrs.add(cut5);
            allowRepairOfConstraint.push_back(allowIntegerCutRepair);

            // The row that excludes the values, and the one the repair may relax
            if(modelCopy)
            {
                modelCopy->addIntegerCut(static_cast<int>(cplexConstrs.getSize()) - 1, integerCut.variableIndexes,
                    integerCut.variableValues);
            }
        }

        auto addedConstraints = cplexInstance.getNrows() - numConstraintsBefore;

        if(addedConstraints == 0)
        {
            env->output->outputDebug("        Integer cut not added by Cplex");
            return (false);
        }
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when creating integer cut in Cplex", e.getMessage());
        return (false);
    }

    return (true);
}

int MIPSolverCplex::getNumberOfExploredNodes()
{
    try
    {
        return (static_cast<int>(cplexInstance.getNnodes()));
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when getting number of explored nodes", e.getMessage());
        return 0;
    }
}

int MIPSolverCplex::getNumberOfOpenNodes()
{
    try
    {
        int nodesLeft = static_cast<int>(cplexInstance.getNnodesLeft());

        env->solutionStatistics.numberOfOpenNodes = nodesLeft;

        return (static_cast<int>(cplexInstance.getNnodesLeft()));
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when getting number of open nodes", e.getMessage());
        return 0;
    }
}

int MIPSolverCplex::getNumberOfThreads() { return (getNumberOfThreadsSetting()); }

std::string SolverVersions::getCplexVersion()
{
    // The CPLEX instance is created only when the problem is finalized, so the version is taken from the headers like
    // for the other MIP solvers; the report also asks for it when the solution process stops before that
    return (fmt::format("{}.{}", CPX_VERSION_VERSION, CPX_VERSION_RELEASE));
}

std::string MIPSolverCplex::getSolverVersion() { return (SolverVersions::getCplexVersion()); }

double MIPSolverCplex::getConstraintUpperBound(int constraintIndex)
{
    try
    {
        return (cplexConstrs[constraintIndex].getUB());
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when getting the upper bound of a constraint", e.getMessage());
    }

    return (SHOT_DBL_MAX);
}

bool MIPSolverCplex::setConstraintUpperBound(int constraintIndex, double upperBound)
{
    try
    {
        cplexConstrs[constraintIndex].setUB(upperBound >= 1e20 ? IloInfinity : upperBound);
        modelUpdated = true;

        if(modelCopy)
            modelCopy->setRowUpperBound(constraintIndex, upperBound >= 1e20 ? SHOT_DBL_MAX : upperBound);
        return (true);
    }
    catch(IloException& e)
    {
        env->output->outputError("        Error when setting the upper bound of a constraint", e.getMessage());
    }

    return (false);
}

} // namespace SHOT
