/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskCreateMIPProblem.h"

#include "../DualSolver.h"
#include "../Output.h"
#include "../Settings.h"
#include "../Timing.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverBase.h"
#include "../Model/Problem.h"

namespace SHOT
{

TaskCreateMIPProblem::TaskCreateMIPProblem(
    EnvironmentPtr envPtr, MIPSolverPtr MIPSolver, ProblemPtr sourceProblem, MIPSolverCapabilities capabilities)
    : TaskBase(envPtr), capabilities(capabilities)
{
    this->MIPSolver = MIPSolver;
    this->sourceProblem = sourceProblem;
}

TaskCreateMIPProblem::~TaskCreateMIPProblem() = default;

void TaskCreateMIPProblem::run()
{
    env->output->outputPhase("Build MIP model");
    env->output->outputDebug(" Creating MIP problem");

    if(!createProblem(this->MIPSolver, this->sourceProblem))
        throw Exception(" Could not create MIP problem.");

    this->MIPSolver->initializeSolverSettings();

    env->output->outputDebug(" MIP problem created");
}

bool TaskCreateMIPProblem::createProblem(MIPSolverPtr destination, ProblemPtr source)
{
    if(auto feature = getUnsupportedMIPFeature(capabilities, *source))
    {
        env->output->outputError(" MIP backend does not support " + *feature + ".");
        return false;
    }

    // Now creating the variables

    bool variablesInitialized = true;

    for(auto& V : source->allVariables)
    {
        PairDouble bounds { V->lowerBound, V->upperBound };
        if(V->properties.isAuxiliary)
            bounds = MIPSolverBase::getAuxiliaryVariableBoundsForSolver(
                bounds.first, bounds.second, destination->getUnboundedVariableBoundValue());

        if(V->properties.type == E_VariableType::Real)
            bounds = MIPSolverBase::widenNarrowInterval(bounds);

        variablesInitialized = variablesInitialized
            && destination->addVariable(V->name.c_str(), V->properties.type, bounds.first, bounds.second, V->semiBound);
    }

    if(!variablesInitialized)
        return false;

    if(source->auxiliaryObjectiveVariable) // The source problem already has a nonlinear objective variable
    {
        destination->setDualAuxiliaryObjectiveVariableIndex(source->auxiliaryObjectiveVariable->getIndex());
    }
    else if(source->objectiveFunction->properties.classification > E_ObjectiveFunctionClassification::Quadratic)
    {
        double objVarBound = env->settings->getSetting<double>("Model.Variables.NonlinearObjectiveVariable.Bound");

        Interval objectiveBound;

        try
        {
            objectiveBound = source->objectiveFunction->getBounds();
        }
        catch(IntervalError&)
        {
            objectiveBound = Interval(-objVarBound, objVarBound);
        }

        destination->setDualAuxiliaryObjectiveVariableIndex(source->properties.numberOfVariables);

        auto bounds = MIPSolverBase::getAuxiliaryVariableBoundsForSolver(
            objectiveBound.l(), objectiveBound.u(), destination->getUnboundedVariableBoundValue());

        if(!destination->addVariable("shot_dual_objvar", E_VariableType::Real, bounds.first, bounds.second, 0.0))
            return false;

        env->output->outputDebug(fmt::format(
            "         SHOT internal dual objective variable created with index {} and bounds [{},{}] created.",
            source->properties.numberOfVariables, bounds.first, bounds.second));
    }

    // Now creating the objective function

    bool objectiveInitialized = true;

    objectiveInitialized = objectiveInitialized && destination->initializeObjective();

    if(destination->hasDualAuxiliaryObjectiveVariable())
    {
        objectiveInitialized = objectiveInitialized
            && destination->addLinearTermToObjective(1.0, destination->getDualAuxiliaryObjectiveVariableIndex());

        objectiveInitialized
            = objectiveInitialized && destination->finalizeObjective(source->objectiveFunction->properties.isMinimize);
    }
    else
    {
        // Linear terms
        for(auto& T : std::dynamic_pointer_cast<LinearObjectiveFunction>(source->objectiveFunction)->linearTerms)
        {
            objectiveInitialized = objectiveInitialized
                && destination->addLinearTermToObjective(T->coefficient, T->variable->getIndex());
        }

        // Quadratic terms
        if(source->objectiveFunction->properties.hasQuadraticTerms)
        {
            for(auto& T :
                std::dynamic_pointer_cast<QuadraticObjectiveFunction>(source->objectiveFunction)->quadraticTerms)
            {
                objectiveInitialized = objectiveInitialized
                    && destination->addQuadraticTermToObjective(
                        T->coefficient, T->firstVariable->getIndex(), T->secondVariable->getIndex());
            }
        }

        objectiveInitialized = objectiveInitialized
            && destination->finalizeObjective(
                source->objectiveFunction->properties.isMinimize, source->objectiveFunction->constant);
    }

    if(!objectiveInitialized)
        return false;

    // Now creating the constraints

    bool constraintsInitialized = true;

    for(auto& C : source->linearConstraints)
    {
        constraintsInitialized = constraintsInitialized && destination->initializeConstraint();

        if(C->properties.hasLinearTerms)
        {
            for(auto& T : C->linearTerms)
            {
                constraintsInitialized = constraintsInitialized
                    && destination->addLinearTermToConstraint(T->coefficient, T->variable->getIndex());
            }
        }

        constraintsInitialized
            = constraintsInitialized && destination->finalizeConstraint(C->name, C->valueLHS, C->valueRHS, C->constant);
    }

    for(auto& C : source->quadraticConstraints)
    {
        constraintsInitialized = constraintsInitialized && destination->initializeConstraint();

        if(C->properties.hasLinearTerms)
        {
            for(auto& T : C->linearTerms)
            {
                constraintsInitialized = constraintsInitialized
                    && destination->addLinearTermToConstraint(T->coefficient, T->variable->getIndex());
            }
        }

        if(C->properties.hasQuadraticTerms)
        {
            for(auto& T : C->quadraticTerms)
            {
                constraintsInitialized = constraintsInitialized
                    && destination->addQuadraticTermToConstraint(
                        T->coefficient, T->firstVariable->getIndex(), T->secondVariable->getIndex());
            }
        }

        constraintsInitialized
            = constraintsInitialized && destination->finalizeConstraint(C->name, C->valueLHS, C->valueRHS, C->constant);
    }

    if(!constraintsInitialized)
        return false;

    bool SOSInitialized = true;

    for(auto& S : source->specialOrderedSets)
    {
        std::vector<int> variableIndexes;
        std::vector<double> variableWeights;

        for(auto& V : S->variables)
            variableIndexes.push_back(V->getIndex());

        if(S->weights.size() > 0)
        {
            for(auto& W : S->weights)
                variableWeights.push_back(W);

            SOSInitialized
                = SOSInitialized && destination->addSpecialOrderedSet(S->type, variableIndexes, variableWeights);
        }
        else
        {
            SOSInitialized = SOSInitialized && destination->addSpecialOrderedSet(S->type, variableIndexes);
        }
    }

    if(!SOSInitialized)
        return false;

    bool problemFinalized = destination->finalizeProblem();

    return (problemFinalized);
}

std::string TaskCreateMIPProblem::getType()
{
    std::string type = typeid(this).name();
    return (type);
}
} // namespace SHOT
