/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverGurobi.h"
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
#ifdef HAS_GAMS
#include "../ModelingSystem/ModelingSystemGAMS.h"
#endif

#include <set>

namespace SHOT
{

MIPSolverGurobi::MIPSolverGurobi()
{
    // Should not be called
}

MIPSolverGurobi::MIPSolverGurobi(EnvironmentPtr envPtr)
{
    env = envPtr;
    gurobiCallback = std::make_unique<GurobiCallbackMultiTree>(env);
}

MIPSolverGurobi::~MIPSolverGurobi()
{
    objectiveLinearExpression.clear();
    objectiveQuadraticExpression.clear();
}

bool MIPSolverGurobi::initializeProblem()
{
    discreteVariablesActivated = true;
    repairableCuts.clear();
    secondSideConstraints.clear();

    if(!alreadyInitialized)
    {
        prevSolutionLimit = 1;
        alreadyInitialized = true;
    }

    try
    {
        // Start an empty environment with console output off, so that the licence messages are not printed
        GRBEnv env = GRBEnv(true);
        env.set(GRB_IntParam_LogToConsole, 0);
#ifdef HAS_GAMS
        if(auto modelingSystemGAMS = std::dynamic_pointer_cast<ModelingSystemGAMS>(this->env->modelingSystem))
            modelingSystemGAMS->setGurobiLicense(env);
#endif
        env.start();

        gurobiModel = std::make_shared<GRBModel>(env);
    }
    catch(GRBException& e)
    {
        env->output->outputError(" Error when initializing Gurobi:", e.getMessage());
        return (false);
    }

    cachedSolutionHasChanged = true;
    isVariablesFixed = false;

    initializeModelCopy();
    checkParameters();

    return (true);
}

bool MIPSolverGurobi::addVariable(
    std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound)
{
    if(lowerBound < -getUnboundedVariableBoundValue())
        lowerBound = -getUnboundedVariableBoundValue();

    if(upperBound > getUnboundedVariableBoundValue())
        upperBound = getUnboundedVariableBoundValue();

    // Before the bounds of a semi-variable are changed below
    if(modelCopy)
        modelCopy->setVariable(numberOfVariables, name, type, lowerBound, upperBound, semiBound);

    try
    {
        switch(type)
        {
        case E_VariableType::Real:
            gurobiModel->addVar(lowerBound, upperBound, 0.0, GRB_CONTINUOUS, name);
            break;

        case E_VariableType::Integer:
            isProblemDiscrete = true;
            gurobiModel->addVar(lowerBound, upperBound, 0.0, GRB_INTEGER, name);
            break;

        case E_VariableType::Binary:
            isProblemDiscrete = true;
            gurobiModel->addVar(lowerBound, upperBound, 0.0, GRB_BINARY, name);
            break;

        case E_VariableType::Semicontinuous:
            isProblemDiscrete = true;
            if(semiBound < 0.0)
                upperBound = semiBound;
            else
                lowerBound = semiBound;
            gurobiModel->addVar(lowerBound, upperBound, 0.0, GRB_SEMICONT, name);
            break;

        case E_VariableType::Semiinteger:
            isProblemDiscrete = true;
            if(semiBound < 0.0)
                upperBound = semiBound;
            else
                lowerBound = semiBound;
            gurobiModel->addVar(lowerBound, upperBound, 0.0, GRB_SEMIINT, name);
            break;

        default:
            break;
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi exception caught when adding variable to model: ", e.getMessage());
        return (false);
    }

    variableTypes.push_back(type);
    variableNames.push_back(name);
    variableLowerBounds.push_back(lowerBound);
    variableUpperBounds.push_back(upperBound);
    numberOfVariables++;
    return (true);
}

bool MIPSolverGurobi::initializeObjective()
{
    try
    {
        gurobiModel->update(); // Needed to make sure variables are available
        objectiveQuadraticExpression = GRBQuadExpr(0);
        objectiveLinearExpression = GRBLinExpr(0);

        if(modelCopy)
            modelCopy->clearObjective();
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Gurobi exception caught when initializing objective function: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverGurobi::addLinearTermToObjective(double coefficient, int variableIndex)
{
    try
    {
        objectiveLinearExpression += coefficient * gurobiModel->getVar(variableIndex);

        if(modelCopy)
            modelCopy->addObjectiveLinearTerm(variableIndex, coefficient);
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Gurobi exception caught when adding linear term to objective: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverGurobi::addQuadraticTermToObjective(double coefficient, int firstVariableIndex, int secondVariableIndex)
{
    try
    {
        objectiveQuadraticExpression
            += coefficient * gurobiModel->getVar(firstVariableIndex) * gurobiModel->getVar(secondVariableIndex);

        if(modelCopy)
            modelCopy->addObjectiveQuadraticTerm(firstVariableIndex, secondVariableIndex, coefficient);
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Gurobi exception caught when adding quadratic term to objective: ", e.getMessage());
        return (false);
    }

    hasQuadraticObjective = true;

    return (true);
}

bool MIPSolverGurobi::finalizeObjective(bool isMinimize, double constant)
{
    try
    {
        if(constant != 0.0)
            objectiveLinearExpression += constant;

        if(modelCopy)
            modelCopy->setObjectiveConstant(constant);

        if(isMinimize)
        {
            gurobiModel->setObjective(objectiveLinearExpression + objectiveQuadraticExpression, GRB_MINIMIZE);
            isMinimizationProblem = true;
        }
        else
        {
            gurobiModel->setObjective(objectiveLinearExpression + objectiveQuadraticExpression, GRB_MAXIMIZE);
            isMinimizationProblem = false;
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Gurobi exception caught when adding objective function to model: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverGurobi::replaceLinearObjective(const std::vector<PairIndexValue>& terms, bool isMinimize, double constant)
{
    if(hasQuadraticObjective)
        return (false);

    try
    {
        // The basis stays primal feasible when only the objective function changes, so the primal simplex continues
        // from it, while the dual simplex first has to restore dual feasibility
        if(!isProblemDiscrete)
            gurobiModel->set(GRB_IntParam_Method, GRB_METHOD_PRIMAL);

        objectiveLinearExpression = GRBLinExpr(constant);
        objectiveQuadraticExpression = GRBQuadExpr(0);

        for(auto& T : terms)
            objectiveLinearExpression += T.value * gurobiModel->getVar(T.index);

        // Replaces all the coefficients, and Gurobi keeps the basis
        gurobiModel->setObjective(objectiveLinearExpression, isMinimize ? GRB_MINIMIZE : GRB_MAXIMIZE);
        isMinimizationProblem = isMinimize;
        modelUpdated = true;

        if(modelCopy)
            modelCopy->replaceLinearObjective(terms, constant);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi exception caught when replacing objective function: ", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverGurobi::initializeConstraint()
{
    constraintTermIndexes.clear();
    constraintTermCoefficients.clear();
    constraintQuadraticCoefficients.clear();
    constraintQuadraticFirstVariables.clear();
    constraintQuadraticSecondVariables.clear();

    if(modelCopy)
        modelCopy->beginRow();

    return (true);
}

bool MIPSolverGurobi::addLinearTermToConstraint(double coefficient, int variableIndex)
{
    constraintTermIndexes.push_back(variableIndex);
    constraintTermCoefficients.push_back(coefficient);

    if(modelCopy)
        modelCopy->addRowLinearTerm(variableIndex, coefficient);

    return (true);
}

bool MIPSolverGurobi::addQuadraticTermToConstraint(double coefficient, int firstVariableIndex, int secondVariableIndex)
{
    try
    {
        constraintQuadraticCoefficients.push_back(coefficient);
        constraintQuadraticFirstVariables.push_back(gurobiModel->getVar(firstVariableIndex));
        constraintQuadraticSecondVariables.push_back(gurobiModel->getVar(secondVariableIndex));

        if(modelCopy)
            modelCopy->addRowQuadraticTerm(firstVariableIndex, secondVariableIndex, coefficient);
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Gurobi exception caught when adding quadratic term to constraint: ", e.getMessage());
        return (false);
    }

    hasQuadraticConstraint = true;

    return (true);
}

bool MIPSolverGurobi::finalizeConstraint(std::string name, double valueLHS, double valueRHS, double constant)
{
    try
    {
        // The terms are added to the expression at once, since adding them one at a time allocates for every term
        constraintTermVariables.clear();

        for(int variableIndex : constraintTermIndexes)
            constraintTermVariables.push_back(gurobiModel->getVar(variableIndex));

        GRBLinExpr linearExpression;
        linearExpression.addTerms(constraintTermCoefficients.data(), constraintTermVariables.data(),
            static_cast<int>(constraintTermVariables.size()));

        if(constant != 0.0)
            linearExpression += constant;

        if(constraintQuadraticCoefficients.size() == 0)
        {
            if(valueLHS == valueRHS)
            {
                gurobiModel->addConstr(linearExpression, GRB_EQUAL, valueRHS, name);
            }
            else if(valueLHS < valueRHS)
            {
                if(valueLHS > SHOT_DBL_MIN)
                    gurobiModel->addConstr(linearExpression, GRB_GREATER_EQUAL, valueLHS, name + "_a");

                if(valueRHS < SHOT_DBL_MAX)
                {
                    auto constraint = gurobiModel->addConstr(linearExpression, GRB_LESS_EQUAL, valueRHS, name + "_b");

                    if(valueLHS > SHOT_DBL_MIN)
                        secondSideConstraints.push_back(constraint);
                }
            }
            else
            {
                if(valueLHS < SHOT_DBL_MAX)
                    gurobiModel->addConstr(linearExpression, GRB_LESS_EQUAL, valueLHS, name + "_a");

                if(valueRHS > SHOT_DBL_MIN)
                {
                    auto constraint
                        = gurobiModel->addConstr(linearExpression, GRB_GREATER_EQUAL, valueRHS, name + "_b");

                    if(valueLHS < SHOT_DBL_MAX)
                        secondSideConstraints.push_back(constraint);
                }
            }
        }
        else
        {
            GRBQuadExpr quadraticExpression(linearExpression);
            quadraticExpression.addTerms(constraintQuadraticCoefficients.data(),
                constraintQuadraticFirstVariables.data(), constraintQuadraticSecondVariables.data(),
                static_cast<int>(constraintQuadraticCoefficients.size()));

            if(valueLHS == valueRHS)
            {
                gurobiModel->addQConstr(quadraticExpression, GRB_EQUAL, valueRHS, name);
            }
            else if(valueLHS < valueRHS)
            {
                if(valueLHS > SHOT_DBL_MIN)
                    gurobiModel->addQConstr(quadraticExpression, GRB_GREATER_EQUAL, valueLHS, name + "_a");

                if(valueRHS < SHOT_DBL_MAX)
                    gurobiModel->addQConstr(quadraticExpression, GRB_LESS_EQUAL, valueRHS, name + "_b");
            }
            else
            {
                if(valueLHS < SHOT_DBL_MAX)
                    gurobiModel->addQConstr(quadraticExpression, GRB_LESS_EQUAL, valueLHS, name + "_a");

                if(valueRHS > SHOT_DBL_MIN)
                    gurobiModel->addQConstr(quadraticExpression, GRB_GREATER_EQUAL, valueRHS, name + "_b");
            }
        }

        if(constraintQuadraticCoefficients.size() == 0)
            allowRepairOfConstraint.push_back(false);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi exception caught when adding constraint to model: ", e.getMessage());
        return (false);
    }

    if(modelCopy)
        modelCopy->endRow(name, valueLHS, valueRHS, constant);

    numberOfConstraints++;
    return (true);
}

bool MIPSolverGurobi::finalizeProblem()
{
    try
    {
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

            setSolutionLimit(setSolLimit);

            if(!discreteVariablesActivated)
            {
                activateDiscreteVariables(false);
            }
        }

        modelUpdated = true;
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi exception caught when finalizing model", e.getMessage());
        return (false);
    }

    return (true);
}

void MIPSolverGurobi::initializeSolverSettings()
{
    try
    {
        // Console output controlled in callback, but need to disable it so messages won't appear twice
        gurobiModel->set(GRB_IntParam_LogToConsole, 0);

        // Set termination tolerances
        gurobiModel->set(
            GRB_DoubleParam_MIPGap, env->settings->getSetting<double>("Termination.ObjectiveGap.Relative") / 1.0);
        gurobiModel->set(
            GRB_DoubleParam_MIPGapAbs, env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute") / 1.0);
        gurobiModel->set(GRB_DoubleParam_FeasibilityTol,
            getToleranceForSolver("Primal.Tolerance.LinearConstraint", 1e-9, 1e-2, "FeasibilityTol"));
        gurobiModel->set(
            GRB_DoubleParam_IntFeasTol, getToleranceForSolver("Primal.Tolerance.Integer", 1e-9, 1e-1, "IntFeasTol"));
        gurobiModel->set(
            GRB_DoubleParam_OptimalityTol, env->settings->getSetting<double>("Dual.MIP.OptimalityTolerance"));

        // Add a user-provided node limit
        if(int nodeLimit = env->settings->getSetting<int>("Dual.MIP.NodeLimit"); nodeLimit > 0)
            gurobiModel->set(GRB_DoubleParam_NodeLimit, static_cast<double>(nodeLimit));

        // Set solution pool settings
        gurobiModel->set(GRB_IntParam_SolutionLimit, GRB_MAXINT);
        gurobiModel->set(
            GRB_IntParam_PoolSearchMode, env->settings->getSetting<int>("Subsolver.Gurobi.PoolSearchMode"));
        gurobiModel->set(GRB_IntParam_PoolSolutions,
            std::min(env->settings->getSetting<int>("Dual.MIP.SolutionPool.Capacity"), 2000000000));

        // Set solver emphasis
        gurobiModel->set(GRB_IntParam_NumericFocus, env->settings->getSetting<int>("Subsolver.Gurobi.NumericFocus"));

        // Set parameters for quadratics
        gurobiModel->set(GRB_DoubleParam_PSDTol,
            env->settings->getSetting<double>("Model.Convexity.Quadratics.EigenValueTolerance"));

        // A nonconvex quadratic objective can also be passed under the other quadratic strategies.
        if(hasQuadraticObjective
            || static_cast<ES_QuadraticProblemStrategy>(
                   env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"))
                == ES_QuadraticProblemStrategy::NonconvexQuadraticallyConstrained)
        {
            gurobiModel->set(GRB_IntParam_NonConvex, 2);
        }

        // Set various solver specific MIP settings
        gurobiModel->set(GRB_IntParam_ScaleFlag, env->settings->getSetting<int>("Subsolver.Gurobi.ScaleFlag"));
        gurobiModel->set(GRB_IntParam_MIPFocus, env->settings->getSetting<int>("Subsolver.Gurobi.MIPFocus"));
        gurobiModel->set(GRB_DoubleParam_Heuristics, env->settings->getSetting<double>("Subsolver.Gurobi.Heuristics"));

        // Set number of threads
        gurobiModel->set(GRB_IntParam_Threads, getNumberOfThreadsSetting());

        // Set the random seed, where zero means that the default of the solver is kept
        if(int randomSeed = env->settings->getSetting<int>("Dual.MIP.RandomSeed"); randomSeed != 0)
            gurobiModel->set(GRB_IntParam_Seed, randomSeed);
    }
    catch(GRBException& e)
    {
        env->output->outputError(" Error when initializing Gurobi parameters: ", e.getMessage());
    }
}

int MIPSolverGurobi::addLinearConstraint(
    const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan, bool allowRepair)
{
    try
    {
        int numConstraintsBefore = gurobiModel->get(GRB_IntAttr_NumConstrs);

        auto expr = std::make_unique<GRBLinExpr>(0.0);

        for(auto E : elements)
        {
            auto variable = gurobiModel->getVar(E.first);

            if(std::abs(E.second) > 1e-13) // Gurobi might crash otherwise
                *expr.get() = *expr.get() + E.second * variable;
        }

        if(isGreaterThan)
        {
            gurobiModel->addConstr(*expr >= -constant, name);
        }
        else
        {
            gurobiModel->addConstr(*expr <= -constant, name);
        }

        gurobiModel->update();

        if(gurobiModel->get(GRB_IntAttr_NumConstrs) > numConstraintsBefore)
        {
            allowRepairOfConstraint.push_back(allowRepair);

            if(modelCopy)
            {
                modelCopy->setRow(gurobiModel->get(GRB_IntAttr_NumConstrs) - 1, name, elements,
                    isGreaterThan ? -constant : -SHOT_DBL_MAX, isGreaterThan ? SHOT_DBL_MAX : -constant);
            }
        }
        else
        {
            env->output->outputInfo("        Hyperplane not added by Gurobi");
            return (-1);
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when adding linear constraint", e.getMessage());
        return (-1);
    }

    return (gurobiModel->get(GRB_IntAttr_NumConstrs) - 1);
}

bool MIPSolverGurobi::addSpecialOrderedSet(E_SOSType type, VectorInteger variableIndexes, VectorDouble variableWeights)
{
    // A special ordered set makes the problem discrete, also without discrete variables
    isProblemDiscrete = true;

    try
    {
        std::vector<GRBVar> variables;

        for(auto I : variableIndexes)
            variables.push_back(gurobiModel->getVar(I));

        if(variableWeights.size() == 0)
        {
            variableWeights.resize(variableIndexes.size());

            for(size_t i = 0; i < variableIndexes.size(); i++)
                variableWeights[i] = i;
        }

        assert(variableWeights.size() == variableIndexes.size());

        gurobiModel->addSOS(variables.data(), variableWeights.data(), static_cast<int>(variables.size()),
            (type == E_SOSType::One) ? GRB_SOS_TYPE1 : GRB_SOS_TYPE2);

        if(modelCopy)
            modelCopy->addSpecialOrderedSet(type, variableIndexes, variableWeights);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when adding special ordered set constraint", e.getMessage());
        return (false);
    }

    return (true);
}

bool MIPSolverGurobi::createIntegerCut(IntegerCut& integerCut)
{
    bool allowIntegerCutRepair = env->settings->getSetting<bool>("Dual.MIP.InfeasibilityRepair.IntegerCuts");

    try
    {
        int numConstraintsBefore = gurobiModel->get(GRB_IntAttr_NumConstrs);
        GRBLinExpr expr = 0;
        size_t index = 0;

        if(!canCreateIntegerCut(integerCut))
            return (false);

        for(auto& I : integerCut.variableIndexes)
        {
            auto VAR = env->reformulatedProblem->getVariable(I);
            int variableValue = integerCut.variableValues[index];
            auto variable = gurobiModel->getVar(I);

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

                auto w = gurobiModel->addVar(0, getUnboundedVariableBoundValue(), 0.0, GRB_CONTINUOUS,
                    fmt::format("wIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                auto v = gurobiModel->addVar(
                    0, 1, 0.0, GRB_BINARY, fmt::format("vIC{}_{}", env->solutionStatistics.numberOfIntegerCuts, index));
                gurobiModel->update();

                expr += 1.0 * w;

                double M1 = 2 * (variableValue - VAR->lowerBound);
                double M2 = 2 * (VAR->upperBound - variableValue);

                int tmpNumConstraints = gurobiModel->get(GRB_IntAttr_NumConstrs);
                gurobiModel->addConstr(-w <= variable - variableValue,
                    fmt::format("IC{}_{}_1a", env->solutionStatistics.numberOfIntegerCuts, index));
                gurobiModel->update();

                if(gurobiModel->get(GRB_IntAttr_NumConstrs) > tmpNumConstraints)
                {
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    allowRepairOfConstraint.push_back(false);
                }

                tmpNumConstraints = gurobiModel->get(GRB_IntAttr_NumConstrs);
                gurobiModel->addConstr(variable - variableValue <= w,
                    fmt::format("IC{}_{}_1b", env->solutionStatistics.numberOfIntegerCuts, index));
                gurobiModel->update();

                if(gurobiModel->get(GRB_IntAttr_NumConstrs) > tmpNumConstraints)
                {
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    allowRepairOfConstraint.push_back(false);
                }

                tmpNumConstraints = gurobiModel->get(GRB_IntAttr_NumConstrs);
                gurobiModel->addConstr(w <= variable - variableValue + M1 * (1 - v),
                    fmt::format("IC{}_{}_2", env->solutionStatistics.numberOfIntegerCuts, index));
                gurobiModel->update();

                if(gurobiModel->get(GRB_IntAttr_NumConstrs) > tmpNumConstraints)
                {
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    allowRepairOfConstraint.push_back(false);
                }

                tmpNumConstraints = gurobiModel->get(GRB_IntAttr_NumConstrs);
                gurobiModel->addConstr(w <= variableValue - variable + M2 * v,
                    fmt::format("IC{}_{}_3", env->solutionStatistics.numberOfIntegerCuts, index));
                gurobiModel->update();

                if(gurobiModel->get(GRB_IntAttr_NumConstrs) > tmpNumConstraints)
                {
                    integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
                    allowRepairOfConstraint.push_back(false);
                }
            }

            index++;
        }

        int tmpNumConstraints = gurobiModel->get(GRB_IntAttr_NumConstrs);
        gurobiModel->addConstr(expr >= 1, fmt::format("IC{}_4", env->solutionStatistics.numberOfIntegerCuts));
        gurobiModel->update();

        if(gurobiModel->get(GRB_IntAttr_NumConstrs) > tmpNumConstraints)
        {
            integerCuts.push_back(numConstraintsBefore + static_cast<int>(index));
            allowRepairOfConstraint.push_back(allowIntegerCutRepair);
        }

        gurobiModel->update();

        auto addedConstraints = gurobiModel->get(GRB_IntAttr_NumConstrs) - numConstraintsBefore;

        if(addedConstraints == 0)
        {
            env->output->outputInfo("        Integer cut not added by Gurobi");
            return (false);
        }

        // The last row is the one that excludes the values, and the one the repair may relax
        if(modelCopy)
        {
            modelCopy->addIntegerCut(
                gurobiModel->get(GRB_IntAttr_NumConstrs) - 1, integerCut.variableIndexes, integerCut.variableValues);
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi error when adding integer cut", e.getMessage());
        return (false);
    }

    return (true);
}

VectorDouble MIPSolverGurobi::getVariableSolution(int solIdx)
{
    bool isMIP = getDiscreteVariableStatus();

    int numVar = gurobiModel->get(GRB_IntAttr_NumVars);
    VectorDouble solution(numVar);

    try
    {
        if(isMIP && solIdx > 0)
        {
            gurobiModel->set(GRB_IntParam_SolutionNumber, solIdx);

            for(int i = 0; i < numVar; i++)
            {
                GRBVar tmpVar = gurobiModel->getVar(i);
                solution.at(i) = tmpVar.get(GRB_DoubleAttr_Xn);
            }
        }
        else
        {
            for(int i = 0; i < numVar; i++)
            {
                GRBVar tmpVar = gurobiModel->getVar(i);
                solution.at(i) = tmpVar.get(GRB_DoubleAttr_X);
            }
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Error when reading solution with index " + std::to_string(solIdx), e.getMessage());
    }

    return (solution);
}

int MIPSolverGurobi::getNumberOfSolutions()
{
    int numSols = 0;

    numSols = gurobiModel->get(GRB_IntAttr_SolCount);

    return (numSols);
}

void MIPSolverGurobi::activateDiscreteVariables(bool activate)
{

    if(hasSemiVariables())
        return;

    if(activate)
    {
        env->output->outputDebug("        Activating MIP strategy.");

        for(int i = 0; i < numberOfVariables; i++)
        {
            assert(variableTypes.at(i) != E_VariableType::Semicontinuous
                && variableTypes.at(i) != E_VariableType::Semiinteger);

            if(variableTypes.at(i) == E_VariableType::Integer)
            {
                GRBVar tmpVar = gurobiModel->getVar(i);

                tmpVar.set(GRB_CharAttr_VType, 'I');
            }
            else if(variableTypes.at(i) == E_VariableType::Binary)
            {
                GRBVar tmpVar = gurobiModel->getVar(i);
                tmpVar.set(GRB_CharAttr_VType, 'B');
            }
        }

        discreteVariablesActivated = true;
    }
    else
    {
        env->output->outputDebug("        Activating LP strategy.");

        for(int i = 0; i < numberOfVariables; i++)
        {
            assert(variableTypes.at(i) != E_VariableType::Semicontinuous
                && variableTypes.at(i) != E_VariableType::Semiinteger);

            if(variableTypes.at(i) == E_VariableType::Integer || variableTypes.at(i) == E_VariableType::Binary)
            {
                GRBVar tmpVar = gurobiModel->getVar(i);

                tmpVar.set(GRB_CharAttr_VType, 'C');
            }
        }

        discreteVariablesActivated = false;
    }

    modelUpdated = true;
}

E_ProblemSolutionStatus MIPSolverGurobi::getSolutionStatus()
{
    E_ProblemSolutionStatus MIPSolutionStatus;

    int status = gurobiModel->get(GRB_IntAttr_Status);

    if(status == GRB_OPTIMAL)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Optimal;
    }
    else if(status == GRB_INFEASIBLE)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Infeasible;
    }
    else if(status == GRB_INF_OR_UNBD)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
    }
    else if(status == GRB_UNBOUNDED)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Unbounded;
    }
    else if(status == GRB_ITERATION_LIMIT)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::IterationLimit;
    }
    else if(status == GRB_NODE_LIMIT)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::NodeLimit;
    }
    else if(status == GRB_TIME_LIMIT)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::TimeLimit;
    }
    else if(status == GRB_SOLUTION_LIMIT)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::SolutionLimit;
    }
    else if(status == GRB_INTERRUPTED)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Abort;
    }
    else if(status == GRB_NUMERIC)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Numeric;
    }
    else if(status == GRB_CUTOFF)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Infeasible;
    }
    else if(status == GRB_SUBOPTIMAL)
    {
        MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;
    }
    else if(status == GRB_LOADED)
    {
        // The model has been loaded but not solved, so nothing is known about it
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
    }
    else
    {
        env->output->outputError("        MIP solver return status " + std::to_string(status));
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
    }

    return (MIPSolutionStatus);
}

void MIPSolverGurobi::restoreTemporaryVariableBounds()
{
    for(auto& [index, bounds] : variableBoundsToRestore)
    {
        auto variable = gurobiModel->getVar(index);
        variable.set(GRB_DoubleAttr_LB, bounds.first);
        variable.set(GRB_DoubleAttr_UB, bounds.second);
        modelUpdated = true;
    }

    variableBoundsToRestore.clear();
}

E_ProblemSolutionStatus MIPSolverGurobi::solveLPProblemWithDualSimplex()
{
    if(isProblemDiscrete)
        return (E_ProblemSolutionStatus::Error);

    try
    {
        // The basis is cleared, since the dual simplex otherwise ends at the same optimal basis with the same dual
        // values
        gurobiModel->reset();
        gurobiModel->set(GRB_IntParam_Method, GRB_METHOD_DUAL);

        auto status = solveProblem();

        gurobiModel->set(GRB_IntParam_Method, GRB_METHOD_PRIMAL);
        return (status);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when solving LP problem with the dual simplex", e.getMessage());
        return (E_ProblemSolutionStatus::Error);
    }
}

E_ProblemSolutionStatus MIPSolverGurobi::solveProblem()
{
    E_ProblemSolutionStatus MIPSolutionStatus;
    cachedSolutionHasChanged = true;

    try
    {
        restoreTemporaryVariableBounds();

        // An old partial start, which is start number 1, is not removed until now, since updating the model discards
        // the solution of the previous solve
        if(!partialMIPStartAdded && gurobiModel->get(GRB_IntAttr_NumStart) > 1)
        {
            gurobiModel->set(GRB_IntAttr_NumStart, 1);
            modelUpdated = true;
        }

        if(modelUpdated)
        {
            gurobiModel->update();
            modelUpdated = false;
        }

        if(gurobiCallback)
            gurobiCallback->isForMainDualMIPSolver = isMainDualMIPSolver();

        gurobiModel->setCallback(gurobiCallback.get());
        gurobiModel->optimize();

        MIPSolutionStatus = getSolutionStatus();
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when solving MIP/LP problem", e.getMessage());
        MIPSolutionStatus = E_ProblemSolutionStatus::Error;
    }

    // A sub-optimal result has a point but no dual bound, e.g., when the barrier stalls on a convex quadratic
    // problem, so it is also solved again
    if(MIPSolutionStatus == E_ProblemSolutionStatus::Numeric
        || (MIPSolutionStatus == E_ProblemSolutionStatus::Infeasible && mustInfeasibilityBeConfirmed())
        || (MIPSolutionStatus == E_ProblemSolutionStatus::Feasible
            && gurobiModel->get(GRB_IntAttr_Status) == GRB_SUBOPTIMAL))
        MIPSolutionStatus = resolveWithNumericFocus(MIPSolutionStatus);

    // An unbounded exact dual problem means that the problem is unbounded, so no point is needed. Gurobi's presolve
    // can report a bounded problem as infeasible or unbounded, e.g., the minimax problem, whose objective variable has
    // a large lower bound, so this and the problems solved before the main iterations are solved again to find out
    if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded
        && (!isMainDualMIPSolver() || env->results->getNumberOfIterations() == 0
            || env->dualSolver->isDualProblemExact()))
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
                    // direction of improvement. Without the objective, the point lies on the cutoff row: if it is
                    // feasible, it improves the primal bound only by the reduction of the cutoff, so that every
                    // reduction cut is followed by another one.
                    // The primal solution only contains the variables of the original problem
                    double center = (V->getIndex() < (int)env->results->primalSolution.size())
                        ? env->results->primalSolution[V->getIndex()]
                        : 0.0;

                    auto originalBounds = getCurrentVariableBounds(V->getIndex());
                    auto bounds
                        = getTemporaryBoundsForUnboundedVariable(originalBounds.first, originalBounds.second, center);
                    auto variable = gurobiModel->getVar(V->getIndex());
                    variable.set(GRB_DoubleAttr_LB, bounds.first);
                    variable.set(GRB_DoubleAttr_UB, bounds.second);
                    variableBoundsToRestore.emplace_back(V->getIndex(), originalBounds);
                    problemUpdated = true;
                }
            }
        }
        else if(env->reformulatedProblem->objectiveFunction->properties.classification
                >= E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear
            && hasDualAuxiliaryObjectiveVariable())
        {
            // The auxiliary variable in the dual problem is unbounded. It is temporarily given bounds that are small
            // enough for the relaxation to be solved, since Gurobi still reports it as unbounded with bounds close to
            // its infinity
            int objectiveVariableIndex = getDualAuxiliaryObjectiveVariableIndex();
            auto originalBounds = getCurrentVariableBounds(objectiveVariableIndex);
            auto variable = gurobiModel->getVar(objectiveVariableIndex);
            variable.set(GRB_DoubleAttr_LB, std::max(originalBounds.first, -1e9));
            variable.set(GRB_DoubleAttr_UB, std::min(originalBounds.second, 1e9));
            variableBoundsToRestore.emplace_back(objectiveVariableIndex, originalBounds);
            problemUpdated = true;
        }

        if(problemUpdated)
        {
            gurobiModel->update();
            gurobiModel->setCallback(gurobiCallback.get());
            gurobiModel->optimize();

            MIPSolutionStatus = getSolutionStatus();

            // The point is only feasible since the problem has been changed
            if(MIPSolutionStatus == E_ProblemSolutionStatus::Optimal)
                MIPSolutionStatus = E_ProblemSolutionStatus::Feasible;

            if(env->results->iterations.size() > 0) // Might not have iterations if we are using the minimax solver
                env->results->getCurrentIteration()->hasInfeasibilityRepairBeenPerformed = true;
        }
    }

    partialMIPStartAdded = false;

    return (MIPSolutionStatus);
}

E_ProblemSolutionStatus MIPSolverGurobi::resolveInfeasibleOrUnbounded(E_ProblemSolutionStatus status)
{
    try
    {
        int gurobiStatus = gurobiModel->get(GRB_IntAttr_Status);

        if(gurobiStatus != GRB_INF_OR_UNBD && gurobiStatus != GRB_UNBOUNDED)
            return (status);

        int dualReductions = gurobiModel->get(GRB_IntParam_DualReductions);
        int presolve = gurobiModel->get(GRB_IntParam_Presolve);

        if(gurobiStatus == GRB_INF_OR_UNBD)
        {
            // Solved again after INF_OR_UNBD with only the dual reductions turned off, Gurobi can report a bounded
            // problem as unbounded, e.g., a minimax problem whose rows presolve removes, so presolve is turned off too
            gurobiModel->set(GRB_IntParam_DualReductions, 0);
            gurobiModel->set(GRB_IntParam_Presolve, 0);
            gurobiModel->optimize();
            status = getSolutionStatus();
            gurobiModel->set(GRB_IntParam_DualReductions, dualReductions);
            gurobiModel->set(GRB_IntParam_Presolve, presolve);
        }

        // Gurobi reports a problem as unbounded when it finds an improving ray, which says nothing about whether the
        // problem has a feasible point, e.g., for contradicting rows y >= x and y <= x - 1 when minimizing y. Without
        // a solution, the problem is therefore solved without an objective, and thus without callbacks and cutoff
        // that refer to it, to find out whether it is infeasible. Each solve attaches its own callback again.
        if(gurobiModel->get(GRB_IntAttr_Status) == GRB_UNBOUNDED && gurobiModel->get(GRB_IntAttr_SolCount) == 0)
        {
            auto objective = gurobiModel->getObjective();
            double cutOff = gurobiModel->get(GRB_DoubleParam_Cutoff);

            gurobiModel->setObjective(GRBLinExpr(0.0));
            gurobiModel->set(GRB_DoubleParam_Cutoff, isMinimizationProblem ? GRB_INFINITY : -GRB_INFINITY);
            gurobiModel->set(GRB_IntParam_DualReductions, 0);
            gurobiModel->setCallback(nullptr);
            gurobiModel->optimize();

            if(gurobiModel->get(GRB_IntAttr_Status) == GRB_INFEASIBLE)
            {
                env->output->outputDebug("        Gurobi reports an unbounded ray, but the problem is infeasible.");
                status = E_ProblemSolutionStatus::Infeasible;
            }

            gurobiModel->setObjective(objective);
            gurobiModel->set(GRB_DoubleParam_Cutoff, cutOff);
            gurobiModel->set(GRB_IntParam_DualReductions, dualReductions);
            gurobiModel->update();
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when solving MIP/LP problem without dual reductions", e.getMessage());
        status = E_ProblemSolutionStatus::Error;
    }

    return (status);
}

bool MIPSolverGurobi::mustInfeasibilityBeConfirmed()
{
    int status = gurobiModel->get(GRB_IntAttr_Status);

    // That no solution is better than the cutoff is the normal result when the gap has been closed, so it is only
    // confirmed when it is more likely to be wrong
    return (status == GRB_INFEASIBLE || (status == GRB_CUTOFF && env->dualSolver->hasRemovedArtificialBounds));
}

E_ProblemSolutionStatus MIPSolverGurobi::resolveWithNumericFocus(E_ProblemSolutionStatus status)
{
    try
    {
        int numericFocus = gurobiModel->get(GRB_IntParam_NumericFocus);

        int presolve = gurobiModel->get(GRB_IntParam_Presolve);
        double timeLimit = gurobiModel->get(GRB_DoubleParam_TimeLimit);
        double remainingTime = timeLimit;

        auto optimize = [&]()
        {
            remainingTime -= gurobiModel->get(GRB_DoubleAttr_Runtime);
            if(remainingTime <= 0.0)
                return E_ProblemSolutionStatus::TimeLimit;

            gurobiModel->set(GRB_DoubleParam_TimeLimit, remainingTime);
            // Discard the previous infeasibility result so parameter changes cause a fresh solve.
            gurobiModel->reset();
            gurobiModel->optimize();
            return getSolutionStatus();
        };

        if(numericFocus != 3)
        {
            env->output->outputDebug("        Numerical trouble, infeasibility or a sub-optimal result in Gurobi, "
                                     "so the problem is solved again with NumericFocus 3.");

            gurobiModel->set(GRB_IntParam_NumericFocus, 3);
            status = optimize();
        }

        if(status == E_ProblemSolutionStatus::Infeasible && gurobiModel->get(GRB_IntAttr_Status) == GRB_INFEASIBLE
            && presolve != 0)
        {
            env->output->outputDebug(
                "        Gurobi reports infeasibility, so the problem is solved again without presolve.");
            gurobiModel->set(GRB_IntParam_Presolve, 0);
            status = optimize();
        }

        gurobiModel->set(GRB_DoubleParam_TimeLimit, timeLimit);
        gurobiModel->set(GRB_IntParam_Presolve, presolve);
        gurobiModel->set(GRB_IntParam_NumericFocus, numericFocus);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when solving MIP/LP problem with NumericFocus 3", e.getMessage());
        status = E_ProblemSolutionStatus::Error;
    }

    return (status);
}

bool MIPSolverGurobi::repairInfeasibility()
{
    if(env->dualSolver->generatedHyperplanes.size() == 0)
        return (false);

    try
    {
        gurobiModel->update();
        auto feasModel = GRBModel(*gurobiModel);

        int numOrigConstraints = env->reformulatedProblem->properties.numberOfLinearConstraints;
        int numCurrConstraints = feasModel.get(GRB_IntAttr_NumConstrs);

        std::vector<GRBConstr> repairConstraints;
        std::vector<GRBConstr> originalConstraints;
        VectorDouble relaxParameters;
        int numConstraintsToRepair = 0;

        for(int i = numOrigConstraints; i < numCurrConstraints; i++)
        {
            if(allowRepairOfConstraint[i])
            {
                repairConstraints.push_back(feasModel.getConstr(i));
                originalConstraints.push_back(gurobiModel->getConstr(i));
                relaxParameters.push_back(1 / (((double)i - numOrigConstraints) + 1.0));
                numConstraintsToRepair++;
            }
        }

        // Saves the relaxation weights to a file
        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            VectorString constraints(relaxParameters.size());

            for(size_t i = 0; i < relaxParameters.size(); i++)
            {
                std::ostringstream expression;
                constraints[i] = repairConstraints[i].get(GRB_StringAttr_ConstrName);
            }

            auto filename = fmt::format("{}/dualiter{}_infeasrelaxweights.txt",
                env->settings->getSetting<std::string>("Output.Debug.Path"),
                env->results->getCurrentIteration()->iterationNumber - 1);

            Utilities::saveVariablePointVectorToFile(relaxParameters, constraints, filename);
        }

        if(numConstraintsToRepair == 0)
        {
            env->output->outputDebug("        No constraints available for repair.");
            return (false);
        }

        // The repair must find a solution that is better than the cutoff, or it finds that no constraint needs to be
        // relaxed. Without a cutoff constraint in the model, e.g. for a quadratic objective function, the cutoff is
        // only a parameter, which the objective function of the repair replaces, so the objective function is
        // bounded by a constraint instead
        double cutOff = gurobiModel->get(GRB_DoubleParam_Cutoff);

        if(!cutOffConstraintDefined && std::abs(cutOff) < GRB_INFINITY)
        {
            auto objective = feasModel.getObjective();

            if(objective.size() > 0)
            {
                if(isMinimizationProblem)
                    feasModel.addQConstr(objective <= cutOff, "CUTOFF_REPAIR");
                else
                    feasModel.addQConstr(objective >= cutOff, "CUTOFF_REPAIR");

                // A quadratic objective function is not convex in general
                feasModel.set(GRB_IntParam_NonConvex, 2);
            }
            else
            {
                if(isMinimizationProblem)
                    feasModel.addConstr(objective.getLinExpr() <= cutOff, "CUTOFF_REPAIR");
                else
                    feasModel.addConstr(objective.getLinExpr() >= cutOff, "CUTOFF_REPAIR");
            }

            feasModel.update();
        }

        // Gurobi modifies the value when running feasModel.optimize()
        int numConstraintsToRepairOrig = numConstraintsToRepair;

        if(feasModel.feasRelax(GRB_FEASRELAX_LINEAR, false, 0, nullptr, nullptr, nullptr, numConstraintsToRepair,
               repairConstraints.data(), relaxParameters.data())
            < 0)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");
            return (false);
        }

        // Gurobi copies the cutoff of the original model, which must be removed. The relaxation minimizes the
        // violation of the constraints also for a maximization problem, so the cutoff is removed with plus infinity:
        // the minus infinity of a maximization problem made every solution worse than the cutoff, and the repair
        // always failed
        feasModel.set(GRB_DoubleParam_Cutoff, GRB_INFINITY);

        feasModel.optimize();

        // Saves the relaxation model to file
        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename
                = fmt::format("{}/dualiter{}_infeasrelax", env->settings->getSetting<std::string>("Output.Debug.Path"),
                    env->results->getCurrentIteration()->iterationNumber - 1);

            try
            {
                feasModel.write(filename + ".lp");
                feasModel.write(filename + ".mps");
            }
            catch(GRBException& e)
            {
                env->output->outputError("        Error when saving model to file", e.getMessage());
            }
        }

        int status = feasModel.get(GRB_IntAttr_Status);

        if(status != GRB_OPTIMAL)
        {
            env->output->outputDebug("        Could not repair the infeasible dual problem.");
            return (false);
        }

        int numRepairs = 0;

        for(int i = 0; i < numConstraintsToRepairOrig; i++)
        {
            auto constraint = originalConstraints.at(i);
            std::string name = constraint.get(GRB_StringAttr_ConstrName);
            char sense = constraint.get(GRB_CharAttr_Sense);

            // feasRelax relaxes a <= constraint with the artificial variable ArtN_<name> and a >= constraint with
            // ArtP_<name>, which are found by name
            double slackValue = 0.0;

            try
            {
                slackValue = feasModel.getVarByName((sense == GRB_GREATER_EQUAL ? "ArtP_" : "ArtN_") + name)
                                 .get(GRB_DoubleAttr_X);
            }
            catch(GRBException&)
            {
                continue;
            }

            if(slackValue <= 0.0)
                continue;

            // A >= constraint, e.g. an integer cut, is relaxed by decreasing its right-hand side
            double oldRHS = constraint.get(GRB_DoubleAttr_RHS);
            double newRHS = sense == GRB_GREATER_EQUAL ? oldRHS - 1.5 * slackValue : oldRHS + 1.5 * slackValue;
            constraint.set(GRB_DoubleAttr_RHS, newRHS);

            if(modelCopy)
            {
                int index = constraint.index();

                if(sense == GRB_GREATER_EQUAL)
                    modelCopy->setRowLowerBound(index, newRHS);
                else
                    modelCopy->setRowUpperBound(index, newRHS);
            }

            numRepairs++;

            env->output->outputDebug("        Constraint: " + constraint.get(GRB_StringAttr_ConstrName)
                + " repaired with infeasibility = " + std::to_string(1.5 * slackValue));
        }

        env->results->getCurrentIteration()->numberOfInfeasibilityRepairedConstraints = numRepairs;

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            auto filename
                = fmt::format("{}/dualiter{}_infeasrelax", env->settings->getSetting<std::string>("Output.Debug.Path"),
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
    catch(GRBException& e)
    {
        env->output->outputError("        Error when trying to repair infeasibility",
            e.getMessage() + " (" + std::to_string(e.getErrorCode()) + ")");
    }

    return (false);
}

int MIPSolverGurobi::increaseSolutionLimit(int increment)
{
    gurobiModel->set(GRB_IntParam_SolutionLimit, gurobiModel->get(GRB_IntParam_SolutionLimit) + increment);

    return (gurobiModel->get(GRB_IntParam_SolutionLimit));
}

void MIPSolverGurobi::setSolutionLimit(long limit)
{
    if(limit > GRB_MAXINT)
        gurobiModel->set(GRB_IntParam_SolutionLimit, GRB_MAXINT);
    else
        gurobiModel->set(GRB_IntParam_SolutionLimit, static_cast<int>(limit));
}

int MIPSolverGurobi::getSolutionLimit() { return (gurobiModel->get(GRB_IntParam_SolutionLimit)); }

void MIPSolverGurobi::setTimeLimit(double seconds)
{
    try
    {
        if(seconds > 0)
        {
            gurobiModel->set(GRB_DoubleParam_TimeLimit, seconds);
        }
        else
        {
            gurobiModel->set(GRB_DoubleParam_TimeLimit, 0.00001);
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when setting time limit", e.getMessage());
    }
}

void MIPSolverGurobi::setCutOff(double cutOff)
{
    if(std::abs(cutOff) > 1e20)
        return;

    try
    {
        // The cutoff given already includes the tolerance Dual.MIP.CutOff.Tolerance
        gurobiModel->set(GRB_DoubleParam_Cutoff, cutOff);
        env->output->outputDebug(fmt::format("        Setting cutoff value to {} for {}.", cutOff,
            isMinimizationProblem ? "minimization" : "maximization"));
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when setting cut off value", e.getMessage());
    }
}

void MIPSolverGurobi::setCutOffAsConstraint(double cutOff)
{
    if(cutOff == SHOT_DBL_MAX || cutOff == SHOT_DBL_MIN)
        return;

    try
    {
        if(!cutOffConstraintDefined)
        {
            if(env->reformulatedProblem->objectiveFunction->properties.isMaximize)
            {
                gurobiModel->addConstr(-objectiveLinearExpression <= -cutOff, "CUTOFF_C");

                env->output->outputDebug(
                    "        Setting cutoff constraint to " + Utilities::toString(cutOff) + " for maximization.");
            }
            else
            {
                gurobiModel->addConstr(objectiveLinearExpression <= cutOff, "CUTOFF_C");

                env->output->outputDebug(
                    "        Setting cutoff constraint to " + Utilities::toString(cutOff) + " for minimization.");
            }

            allowRepairOfConstraint.push_back(false);
            gurobiModel->update();
            modelUpdated = false;

            cutOffConstraintDefined = true;
            cutOffConstraintIndex = gurobiModel->get(GRB_IntAttr_NumConstrs) - 1;

            if(modelCopy)
                modelCopy->setCutOffRow(cutOffConstraintIndex, isMinimizationProblem, cutOff);
        }
        else
        {
            auto constraint = gurobiModel->getConstr(cutOffConstraintIndex);

            if(env->reformulatedProblem->objectiveFunction->properties.isMaximize)
            {

                if(hasDualAuxiliaryObjectiveVariable())
                    constraint.set(GRB_DoubleAttr_RHS, -cutOff);
                else
                    constraint.set(
                        GRB_DoubleAttr_RHS, -(cutOff - env->reformulatedProblem->objectiveFunction->constant));

                env->output->outputDebug(
                    "        Setting cutoff constraint value to " + Utilities::toString(cutOff) + " for maximization.");
            }
            else
            {

                if(hasDualAuxiliaryObjectiveVariable())
                    constraint.set(GRB_DoubleAttr_RHS, cutOff);
                else
                    constraint.set(GRB_DoubleAttr_RHS, cutOff - env->reformulatedProblem->objectiveFunction->constant);

                env->output->outputDebug(
                    "        Setting cutoff constraint to " + Utilities::toString(cutOff) + " for minimization.");
            }

            if(modelCopy)
                modelCopy->setCutOffRowValue(cutOffConstraintIndex, isMinimizationProblem, cutOff);

            modelUpdated = true;
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when setting cut off value through constraint", e.getMessage());
    }
}

void MIPSolverGurobi::addMIPStart(VectorDouble point)
{
    assert(point.size() == static_cast<size_t>(this->numberOfVariables - numberOfIntegerCutVariables));

    try
    {
        VectorDouble startVal;

        for(double P : point)
            startVal.push_back(P);

        for(size_t i = 0; i < startVal.size(); i++)
        {
            GRBVar tmpVar = gurobiModel->getVar(static_cast<int>(i));
            tmpVar.set(GRB_DoubleAttr_Start, startVal.at(i));
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when adding MIP starting point", e.getMessage());
    }

    env->output->outputDebug("        Added MIP starting point.");
}

void MIPSolverGurobi::addPartialMIPStart(VectorInteger variableIndexes, VectorDouble variableValues)
{
    assert(variableIndexes.size() == variableValues.size());

    try
    {
        // The start from addMIPStart is number 0 and the partial start number 1; the variables not in the partial
        // start are undefined, so that Gurobi completes it
        if(gurobiModel->get(GRB_IntAttr_NumStart) < 2)
        {
            gurobiModel->set(GRB_IntAttr_NumStart, 2);
            gurobiModel->update();
        }

        gurobiModel->set(GRB_IntParam_StartNumber, 1);

        int numVar = gurobiModel->get(GRB_IntAttr_NumVars);

        for(int i = 0; i < numVar; i++)
            gurobiModel->getVar(i).set(GRB_DoubleAttr_Start, GRB_UNDEFINED);

        for(size_t i = 0; i < variableIndexes.size(); i++)
            gurobiModel->getVar(variableIndexes[i]).set(GRB_DoubleAttr_Start, variableValues[i]);

        gurobiModel->update();
        gurobiModel->set(GRB_IntParam_StartNumber, 0);
        partialMIPStartAdded = true;
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when adding partial MIP starting point", e.getMessage());
    }

    env->output->outputDebug("        Added partial MIP starting point.");
}

void MIPSolverGurobi::writeProblemToFile(std::string filename)
{
    try
    {
        gurobiModel->write(filename);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when saving model to file", e.getMessage());
    }
}

double MIPSolverGurobi::getObjectiveValue(int solIdx)
{
    bool isMIP = getDiscreteVariableStatus();

    double objVal = NAN;

    /* Does not seem to be true for nonconvex MIQCQP
    if(!isMIP && solIdx > 0) // LP problems only have one solution!
    {
        env->output->outputError(
            "Cannot obtain solution with index " + std::to_string(solIdx) + " since the problem is LP/QP!");

        return (objVal);
    }*/

    try
    {
        if((isMIP && solIdx == 0) || !isMIP)
        {
            objVal = gurobiModel->get(GRB_DoubleAttr_ObjVal);
        }
        else // Gurobi has no functionality to access the objective value of a specific solution
        {
            gurobiModel->set(GRB_IntParam_SolutionNumber, solIdx);

            auto objective = gurobiModel->getObjective();
            objVal = objective.getLinExpr().getConstant();

            for(size_t i = 0; i < objective.size(); i++)
            {
                objVal += objective.getCoeff(static_cast<int>(i))
                    * objective.getVar1(static_cast<int>(i)).get(GRB_DoubleAttr_Xn)
                    * objective.getVar2(static_cast<int>(i)).get(GRB_DoubleAttr_Xn);
            }

            auto linexpr = objective.getLinExpr();

            for(size_t i = 0; i < linexpr.size(); i++)
            {
                objVal += linexpr.getCoeff(static_cast<int>(i))
                    * linexpr.getVar(static_cast<int>(i)).get(GRB_DoubleAttr_Xn);
            }
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Error when obtaining objective value for solution index " + std::to_string(solIdx),
            e.getMessage());
    }

    return (objVal);
}

void MIPSolverGurobi::deleteMIPStarts()
{
    int numVar = gurobiModel->get(GRB_IntAttr_NumVars);

    try
    {
        for(int i = 0; i < numVar; i++)
        {
            GRBVar tmpVar = gurobiModel->getVar(i);
            tmpVar.set(GRB_DoubleAttr_Start, GRB_UNDEFINED);
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when deleting MIP starting points", e.getMessage());
    }

    env->output->outputDebug("        Deleted MIP starting points.");
}

void MIPSolverGurobi::fixVariable(int varIndex, double value) { updateVariableBound(varIndex, value, value); }

void MIPSolverGurobi::updateVariableBound(int varIndex, double lowerBound, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableBounds(varIndex, lowerBound, upperBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.first == lowerBound && currentVariableBounds.second == upperBound)
        return;

    try
    {
        GRBVar tmpVar = gurobiModel->getVar(varIndex);

        tmpVar.set(GRB_DoubleAttr_LB, lowerBound);
        tmpVar.set(GRB_DoubleAttr_UB, upperBound);

        modelUpdated = true;
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }
}

void MIPSolverGurobi::updateVariableLowerBound(int varIndex, double lowerBound)
{
    if(modelCopy)
        modelCopy->setVariableLowerBound(varIndex, lowerBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.first == lowerBound)
        return;

    try
    {
        GRBVar tmpVar = gurobiModel->getVar(varIndex);

        tmpVar.set(GRB_DoubleAttr_LB, lowerBound);

        modelUpdated = true;
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }
}

void MIPSolverGurobi::updateVariableUpperBound(int varIndex, double upperBound)
{
    if(modelCopy)
        modelCopy->setVariableUpperBound(varIndex, upperBound);

    auto currentVariableBounds = getCurrentVariableBounds(varIndex);

    if(currentVariableBounds.second == upperBound)
        return;

    try
    {
        GRBVar tmpVar = gurobiModel->getVar(varIndex);

        tmpVar.set(GRB_DoubleAttr_UB, upperBound);

        modelUpdated = true;
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Error when updating variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }
}

PairDouble MIPSolverGurobi::getCurrentVariableBounds(int varIndex)
{
    PairDouble tmpBounds;

    try
    {
        GRBVar tmpVar = gurobiModel->getVar(varIndex);

        tmpBounds.first = tmpVar.get(GRB_DoubleAttr_LB);
        tmpBounds.second = tmpVar.get(GRB_DoubleAttr_UB);
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Error when obtaining variable bounds for variable index" + std::to_string(varIndex),
            e.getMessage());
    }

    return (tmpBounds);
}

double MIPSolverGurobi::getUnboundedVariableBoundValue() { return capabilities.unboundedVariableBound; }

VectorDouble MIPSolverGurobi::getConstraintDualSolution()
{
    VectorDouble duals;

    try
    {
        int numberOfConstraints = gurobiModel->get(GRB_IntAttr_NumConstrs);
        std::unique_ptr<GRBConstr[]> constraints(gurobiModel->getConstrs());
        std::unique_ptr<double[]> values(gurobiModel->get(GRB_DoubleAttr_Pi, constraints.get(), numberOfConstraints));
        std::set<int> secondSides;

        for(auto& C : secondSideConstraints)
            secondSides.insert(C.index());

        // One value for each constraint given to the solver. At most one side of a constraint with two is active, and
        // the dual value of the other one is zero.
        for(int i = 0; i < numberOfConstraints; i++)
        {
            if(i > 0 && secondSides.count(i) > 0)
                duals.back() += values[i];
            else
                duals.push_back(values[i]);
        }
    }
    catch(GRBException& e)
    {
        // E.g., a problem with discrete variables has no dual values
        env->output->outputDebug(fmt::format("        Dual values not available from Gurobi: {}", e.getMessage()));
        duals.clear();
    }

    return (duals);
}

double MIPSolverGurobi::getDualObjectiveValue()
{
    bool isMIP = getDiscreteVariableStatus();
    double objVal = (isMinimizationProblem ? SHOT_DBL_MIN : SHOT_DBL_MAX);

    // Gurobi solves a continuous problem with nonconvex quadratic terms with branch and bound, which has a bound also
    // when it is interrupted, and IsMIP is then one as for a discrete problem. ObjBound cannot be used to detect this,
    // since it can have a finite value for an interrupted LP problem as well. That value is not a bound if presolve has
    // replaced the problem by its dual, which it can do when there are many more constraints than variables.
    bool isBranchAndBound = isMIP;

    if(!isMIP)
    {
        try
        {
            isBranchAndBound = (gurobiModel->get(GRB_IntAttr_IsMIP) == 1);
        }
        catch(GRBException&)
        {
        }
    }

    if(!isDualBoundAvailable(getSolutionStatus(), isBranchAndBound))
        return (objVal);

    try
    {
        double bound = GRB_INFINITY;

        try
        {
            bound = gurobiModel->get(GRB_DoubleAttr_ObjBound);
        }
        catch(GRBException&)
        {
            // Not available for all continuous problems in all versions of Gurobi
            if(isBranchAndBound)
                throw;
        }

        // The objective value of the optimal solution of a continuous problem is the bound if there is no other, e.g.,
        // for a convex problem with quadratic constraints, where the bound can be available but infinite
        if(!isBranchAndBound && std::abs(bound) >= GRB_INFINITY)
            bound = gurobiModel->get(GRB_DoubleAttr_ObjVal);

        // Gurobi gives a missing bound as GRB_INFINITY or -GRB_INFINITY, which is a finite value to SHOT
        if(std::abs(bound) < GRB_INFINITY)
            objVal = bound;
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when obtaining dual objective value",
            e.getMessage() + " (" + std::to_string(e.getErrorCode()) + ")");
    }

    return (objVal);
}

void MIPSolverGurobi::checkParameters() { }

int MIPSolverGurobi::getNumberOfExploredNodes()
{
    try
    {
        return ((int)gurobiModel->get(GRB_DoubleAttr_NodeCount));
    }
    catch(GRBException&)
    {
        env->output->outputDebug("        Error when getting number of nodes.");
        return 0;
    }
}

int MIPSolverGurobi::getNumberOfThreads() { return (getNumberOfThreadsSetting()); }

std::string SolverVersions::getGurobiVersion()
{
    return (fmt::format("{}.{}", std::to_string(GRB_VERSION_MAJOR), std::to_string(GRB_VERSION_MINOR)));
}

std::string MIPSolverGurobi::getSolverVersion() { return (SolverVersions::getGurobiVersion()); }

GurobiCallbackMultiTree::GurobiCallbackMultiTree(EnvironmentPtr envPtr)
{
    env = envPtr;
    showOutput = env->settings->getSetting<bool>("Output.Console.DualSolver.Show");
}

void GurobiCallbackMultiTree::callback()
{
    try
    {
        if(where == GRB_CB_MESSAGE && showOutput) // Show output on console and log
        {
            auto message = getStringInfo(GRB_CB_MSG_STRING);
            message.erase(std::remove(message.begin(), message.end(), '\n'), message.end());
            env->output->outputInfo(fmt::format("      | {} ", message));
        }
        else if(where == GRB_CB_MIP && isForMainDualMIPSolver && env->results->getNumberOfIterations() > 0)
        // Used to get the number of open nodes
        {
            auto currIter = env->results->getCurrentIteration();
            currIter->numberOfExploredNodes = (int)getDoubleInfo(GRB_CB_MIP_NODCNT);
            currIter->numberOfOpenNodes = (int)getDoubleInfo(GRB_CB_MIP_NODLFT);
        }

        if(checkUserTermination())
            this->abort();
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi error when running main callback method", e.getMessage());
    }
    catch(...)
    {
        env->output->outputError("        Gurobi error when running main callback method");
    }
}
double MIPSolverGurobi::getConstraintUpperBound(int constraintIndex)
{
    try
    {
        return (gurobiModel->getConstr(constraintIndex).get(GRB_DoubleAttr_RHS));
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when getting the upper bound of a constraint", e.getMessage());
    }

    return (SHOT_DBL_MAX);
}

bool MIPSolverGurobi::setConstraintUpperBound(int constraintIndex, double upperBound)
{
    try
    {
        gurobiModel->getConstr(constraintIndex).set(GRB_DoubleAttr_RHS, upperBound >= 1e20 ? GRB_INFINITY : upperBound);
        gurobiModel->update();

        if(modelCopy)
            modelCopy->setRowUpperBound(constraintIndex, upperBound >= 1e20 ? SHOT_DBL_MAX : upperBound);
        return (true);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Error when setting the upper bound of a constraint", e.getMessage());
    }

    return (false);
}

} // namespace SHOT
