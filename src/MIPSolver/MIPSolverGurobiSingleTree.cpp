/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverGurobiSingleTree.h"

#include "../Callback.h"
#include "../DualSolver.h"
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

#include <fstream>
#include <iomanip>
#include <sstream>

namespace SHOT
{

MIPSolverGurobiSingleTree::MIPSolverGurobiSingleTree(EnvironmentPtr envPtr)
{
    env = envPtr;
    discreteVariablesActivated = true;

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
        env->output->outputError(" Error when initializing Gurobi: ", e.getMessage());
        return;
    }

    cachedSolutionHasChanged = true;
    isVariablesFixed = false;
}

MIPSolverGurobiSingleTree::~MIPSolverGurobiSingleTree() = default;

void MIPSolverGurobiSingleTree::initializeSolverSettings()
{
    MIPSolverGurobi::initializeSolverSettings();

    try
    {
        gurobiModel->set(GRB_IntParam_LazyConstraints, 1);
    }
    catch(GRBException& e)
    {
        env->output->outputError(" Error when initializing Gurobi parameters: ", e.getMessage());
    }
}

int MIPSolverGurobiSingleTree::increaseSolutionLimit(int increment)
{
    gurobiModel->set(GRB_IntParam_SolutionLimit, gurobiModel->get(GRB_IntParam_SolutionLimit) + increment);

    return (gurobiModel->get(GRB_IntParam_SolutionLimit));
}

void MIPSolverGurobiSingleTree::setSolutionLimit(long limit)
{
    if(limit > GRB_MAXINT)
        gurobiModel->set(GRB_IntParam_SolutionLimit, GRB_MAXINT);
    else
        gurobiModel->set(GRB_IntParam_SolutionLimit, static_cast<int>(limit));
}

int MIPSolverGurobiSingleTree::getSolutionLimit() { return (gurobiModel->get(GRB_IntParam_SolutionLimit)); }

void MIPSolverGurobiSingleTree::checkParameters() { }

E_ProblemSolutionStatus MIPSolverGurobiSingleTree::solveProblem()
{
    E_ProblemSolutionStatus MIPSolutionStatus;
    cachedSolutionHasChanged = true;

    try
    {
        restoreTemporaryVariableBounds();

        if(!isCallbackInitialized)
        {
            gurobiCallback = std::make_unique<GurobiCallbackSingleTree>(gurobiModel->getVars(), env);
            isCallbackInitialized = true;
        }
        else
        {
            // Integer cuts of nonbinary variables add variables to the model between the solves, and the callback
            // reads the solution values of all variables in the model
            gurobiCallback->updateVariables(gurobiModel->getVars());
        }

        gurobiModel->set(GRB_IntParam_LazyConstraints, 1);
        gurobiModel->setCallback(gurobiCallback.get());

        gurobiModel->optimize();

        MIPSolutionStatus = getSolutionStatus();

        // The lazy constraints are not part of the model, so they are added as constraints to a copy of it, which can
        // then be solved without the callback
        if(env->settings->getSetting<bool>("Output.Debug.Enable") && !gurobiCallback->lazyConstraints.empty())
        {
            GRBModel modelWithLazyConstraints(*gurobiModel);
            auto variables = modelWithLazyConstraints.getVars();

            for(auto& L : gurobiCallback->lazyConstraints)
            {
                GRBLinExpr expr = 0;

                for(auto& T : L.terms)
                    expr += T.second * variables[T.first];

                modelWithLazyConstraints.addConstr(expr, L.sense, L.rhs, L.name);
            }

            delete[] variables;

            modelWithLazyConstraints.write(fmt::format(
                "{}/singletree_problem_with_lazycuts.lp", env->settings->getSetting<std::string>("Output.Debug.Path")));
        }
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

    // An unbounded exact dual problem means that the problem is unbounded, so no point is needed
    if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded && env->dualSolver->isDualProblemExact())
    {
        MIPSolutionStatus = resolveInfeasibleOrUnbounded(MIPSolutionStatus);
    }
    // Recovery only needs a point for generating cuts, not an optimal solution. Use the shared feasibility solve
    // rather than huge temporary bounds, whose values can destroy the constant of a cut through cancellation.
    else if(MIPSolutionStatus == E_ProblemSolutionStatus::Unbounded)
    {
        MIPSolutionStatus = MIPSolverGurobi::solveProblem();
    }

    return (MIPSolutionStatus);
}

void GurobiCallbackSingleTree::callback()
{
    if(where == GRB_CB_POLLING || where == GRB_CB_PRESOLVE || where == GRB_CB_SIMPLEX || where == GRB_CB_BARRIER)
        return;

    if(where == GRB_CB_MESSAGE && showOutput) // Show output on console and log
    {
        auto message = getStringInfo(GRB_CB_MSG_STRING);
        message.erase(std::remove(message.begin(), message.end(), '\n'), message.end());
        env->output->outputInfo(fmt::format("      | {} ", message));
    }

    try
    {
        // Add current primal bound as new incumbent candidate (only valid during GRB_CB_MIPNODE)
        if(where == GRB_CB_MIPNODE)
        {
            auto primalBound = env->results->getPrimalBound();

            if(env->results->hasPrimalSolution()
                && ((isMinimization && lastUpdatedPrimal > primalBound)
                    || (!isMinimization && lastUpdatedPrimal < primalBound)))
            {
                auto primalSol = env->results->primalSolution;

                if((int)primalSol.size() < env->reformulatedProblem->properties.numberOfVariables)
                    env->reformulatedProblem->augmentAuxiliaryVariableValues(primalSol);

                assert(static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables) == primalSol.size());

                if(env->dualSolver->hasObjectiveVariableOnlyInMIPSolver())
                    primalSol.push_back(env->reformulatedProblem->objectiveFunction->calculateValue(primalSol));

                for(size_t i = 0; i < primalSol.size(); i++)
                {
                    setSolution(vars[i], primalSol.at(i));
                }

                lastUpdatedPrimal = env->results->getPrimalBound();
            }
        }

        // Check if better dual bound
        double tmpDualObjBound;

        if(where == GRB_CB_MIP || where == GRB_CB_MIPSOL || where == GRB_CB_MIPNODE)
        {
            switch(where)
            {
            case GRB_CB_MIP:
                tmpDualObjBound = getDoubleInfo(GRB_CB_MIP_OBJBND);
                break;
            case GRB_CB_MIPSOL:
                tmpDualObjBound = getDoubleInfo(GRB_CB_MIPSOL_OBJBND);
                break;
            case GRB_CB_MIPNODE:
                tmpDualObjBound = getDoubleInfo(GRB_CB_MIPNODE_OBJBND);
                break;
            default:
                tmpDualObjBound = 0.0; // just to suppress a compiler warning
                break;
            }

            // Gurobi gives a missing bound as GRB_INFINITY or -GRB_INFINITY, which is a finite value to SHOT
            if(std::abs(tmpDualObjBound) < GRB_INFINITY
                && ((isMinimization && tmpDualObjBound > env->results->getCurrentDualBound())
                    || (!isMinimization && tmpDualObjBound < env->results->getCurrentDualBound())))
            {
                VectorDouble doubleSolution; // Empty since we have no point

                DualSolution sol = { doubleSolution, E_DualSolutionSource::MIPSolverBound, tmpDualObjBound,
                    env->results->getCurrentIteration()->iterationNumber, false };
                env->dualSolver->addDualSolutionCandidate(sol);
            }
        }

        if(where == GRB_CB_MIPSOL)
        {
            // Check for new primal solution
            double tmpPrimalObjBound = getDoubleInfo(GRB_CB_MIPSOL_OBJ);

            if((tmpPrimalObjBound < 1e100)
                && ((isMinimization && tmpPrimalObjBound < env->results->getPrimalBound())
                    || (!isMinimization && tmpPrimalObjBound > env->results->getPrimalBound())))
            {
                int numberOfVariables = env->problem->properties.numberOfVariables;
                VectorDouble primalSolution(numberOfVariables);

                for(int i = 0; i < numberOfVariables; i++)
                {
                    primalSolution.at(i) = getSolution(vars[i]);
                }

                env->problem->projectOntoVariableBounds(primalSolution);

                SolutionPoint tmpPt;

                if(env->problem->properties.numberOfNonlinearConstraints > 0)
                {
                    auto maxDev = env->problem->getMaxNumericConstraintValue(
                        primalSolution, env->problem->nonlinearConstraints);
                    tmpPt.maxDeviation = PairIndexValue(maxDev.constraint->getIndex(), maxDev.normalizedValue);
                }
                else
                {
                    tmpPt.maxDeviation = PairIndexValue(-1, 0.0);
                }

                tmpPt.iterFound = env->results->getCurrentIteration()->iterationNumber;
                tmpPt.objectiveValue = env->problem->objectiveFunction->calculateValue(primalSolution);
                tmpPt.point = primalSolution;

                env->primalSolver->addPrimalSolutionCandidate(tmpPt, E_PrimalSolutionSource::MIPCallback);
            }
        }

        if(env->results->isAbsoluteObjectiveGapToleranceMet() || env->results->isRelativeObjectiveGapToleranceMet()
            || checkIterationLimit() || checkUserTermination())
        {
            abort();
            return;
        }

        if(where == GRB_CB_MIPNODE && getIntInfo(GRB_CB_MIPNODE_STATUS) == GRB_OPTIMAL)
        {
            if(env->results->getCurrentIteration()->relaxedLazyHyperplanesAdded
                < env->settings->getSetting<int>("Dual.Relaxation.MaxLazyConstraints"))
            {
                int waitingListSize = static_cast<int>(env->dualSolver->hyperplaneWaitingList.size());

                int numModelVars = static_cast<MIPSolverGurobiSingleTree*>(env->dualSolver->MIPSolver.get())
                                       ->gurobiModel->get(GRB_IntAttr_NumVars);

                int numberOfVariables
                    = (env->dualSolver->hasObjectiveVariableOnlyInMIPSolver()) ? numModelVars - 1 : numModelVars;

                VectorDouble solution(numberOfVariables);

                for(int i = 0; i < numberOfVariables; i++)
                {
                    solution.at(i) = getNodeRel(vars[i]);
                }

                env->reformulatedProblem->projectOntoVariableBounds(solution);

                SolutionPoint solutionRelaxed;

                if(env->problem->properties.numberOfNonlinearConstraints > 0)
                {
                    auto maxDev = env->reformulatedProblem->getMaxNumericConstraintValue(
                        solution, env->reformulatedProblem->nonlinearConstraints);
                    solutionRelaxed.maxDeviation
                        = PairIndexValue(maxDev.constraint->getIndex(), maxDev.normalizedValue);
                }
                else
                {
                    solutionRelaxed.maxDeviation = PairIndexValue(-1, 0.0);
                }

                solutionRelaxed.point = solution;
                solutionRelaxed.objectiveValue = env->reformulatedProblem->objectiveFunction->calculateValue(solution);
                solutionRelaxed.iterFound = env->results->getCurrentIteration()->iterationNumber;
                solutionRelaxed.isRelaxedPoint = true;

                std::vector<SolutionPoint> solutionPoints = { solutionRelaxed };

                if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
                {
                    if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
                        == ES_HyperplaneCutStrategy::ESH)
                    {
                        tUpdateInteriorPoint->run();
                        static_cast<TaskSelectHyperplanesESH*>(taskSelectHPPts.get())->run(solutionPoints);
                    }
                    else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
                        == ES_HyperplaneCutStrategy::ECP)
                    {
                        static_cast<TaskSelectHyperplanesECP*>(taskSelectHPPts.get())->run(solutionPoints);
                    }
                }

                if(env->reformulatedProblem->objectiveFunction->properties.classification
                    > E_ObjectiveFunctionClassification::Quadratic)
                {
                    taskSelectHPPtsByObjectiveRootsearch->run(solutionPoints);
                }

                taskSelectExternalHPs->run(solutionPoints);

                // The hyperplanes of the iteration have all been generated here, so the distance to the point
                // of the previous one can be calculated
                taskCalculateSolutionChangeNorm->run();

                env->results->getCurrentIteration()->relaxedLazyHyperplanesAdded
                    += (env->dualSolver->hyperplaneWaitingList.size() - waitingListSize);
            }
        }

        if(where == GRB_CB_MIPSOL)
        {
            auto currIter = env->results->getCurrentIteration();

            if(currIter->isSolved)
            {
                env->results->createIteration();
                currIter = env->results->getCurrentIteration();
                currIter->isDualProblemDiscrete = true;
                currIter->dualProblemClass = env->dualSolver->MIPSolver->getProblemClass();
            }

            int numModelVars = static_cast<MIPSolverGurobiSingleTree*>(env->dualSolver->MIPSolver.get())
                                   ->gurobiModel->get(GRB_IntAttr_NumVars);

            int numberOfVariables
                = (env->dualSolver->hasObjectiveVariableOnlyInMIPSolver()) ? numModelVars - 1 : numModelVars;

            VectorDouble solution(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
            {
                solution.at(i) = getSolution(vars[i]);
            }

            env->reformulatedProblem->projectOntoVariableBounds(solution);

            // The bounds cannot be changed in the callback, so the MIP solver is interrupted and the artificial
            // bounds are removed before it solves again
            if(auto variables = env->problem->getVariablesAtArtificialBounds(solution); variables.size() > 0)
            {
                env->dualSolver->variablesAtArtificialBounds = variables;
                abort();
                return;
            }

            SolutionPoint solutionCandidate;

            if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
            {
                auto maxDev = env->reformulatedProblem->getMaxNumericConstraintValue(
                    solution, env->reformulatedProblem->nonlinearConstraints);

                solutionCandidate.maxDeviation = PairIndexValue(maxDev.constraint->getIndex(), maxDev.normalizedValue);
            }
            else
            {
                solutionCandidate.maxDeviation = PairIndexValue(-1, 0.0);
            }

            solutionCandidate.point = solution;
            solutionCandidate.objectiveValue = getDoubleInfo(GRB_CB_MIPSOL_OBJ);
            solutionCandidate.iterFound = env->results->getCurrentIteration()->iterationNumber;

            std::vector<SolutionPoint> candidatePoints { solutionCandidate };

            addLazyConstraint(candidatePoints);

            addExternalDualBoundLazyConstraint();

            currIter->maxDeviation = solutionCandidate.maxDeviation.value;
            currIter->maxDeviationConstraint = solutionCandidate.maxDeviation.index;
            currIter->solutionStatus = E_ProblemSolutionStatus::Feasible;
            currIter->objectiveValue = getDoubleInfo(GRB_CB_MIPSOL_OBJ);

            currIter->numberOfExploredNodes = lastExploredNodes - env->solutionStatistics.numberOfExploredNodes;
            env->solutionStatistics.numberOfExploredNodes = lastExploredNodes;
            currIter->numberOfOpenNodes = lastOpenNodes;

            auto bounds = std::make_pair(env->results->getCurrentDualBound(), env->results->getPrimalBound());
            currIter->currentObjectiveBounds = bounds;

            if(env->settings->getSetting<bool>("Primal.Rootsearch.Use")
                && env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
            {
                taskSelectPrimalSolutionFromRootsearch.get()->run(candidatePoints);
                env->primalSolver->checkPrimalSolutionCandidates();
            }

            if(checkFixedNLPStrategy(candidatePoints.at(0)))
            {
                env->primalSolver->addFixedNLPCandidate(candidatePoints.at(0).point, E_PrimalNLPSource::FirstSolution,
                    getDoubleInfo(GRB_CB_MIPSOL_OBJ), env->results->getCurrentIteration()->iterationNumber,
                    candidatePoints.at(0).maxDeviation);

                // Solved on both problems before it is cleared, since a tested candidate is not added again
                if(taskSelectPrimNLPOriginal)
                    taskSelectPrimNLPOriginal->run();

                if(taskSelectPrimNLPReformulated)
                    taskSelectPrimNLPReformulated->run();

                env->primalSolver->fixedPrimalNLPCandidates.clear();

                env->primalSolver->checkPrimalSolutionCandidates();
            }

            // After the fixed-integer NLP problems, whose number determines when it is called
            if(taskPrimalSearchCenterCut)
            {
                taskPrimalSearchCenterCut->run(candidatePoints);
                env->primalSolver->checkPrimalSolutionCandidates();
            }

            if(env->callbacks->isActive(E_CallbackLocation::PrimalCandidateSearch))
            {
                taskSelectPrimalSolutionFromExternal->run();
            }

            if(env->settings->getSetting<bool>("Dual.HyperplaneCuts.UseIntegerCuts"))
            {
                int addedIntegerCuts = 0;

                for(auto& IC : env->dualSolver->integerCutWaitingList)
                {
                    if(this->createIntegerCut(IC))
                    {
                        env->dualSolver->addGeneratedIntegerCut(IC);
                        addedIntegerCuts++;
                    }
                    else
                    {
                        env->dualSolver->recordIntegerCut(IC, "not created");
                    }
                }

                if(addedIntegerCuts > 0)
                    env->output->outputDebug(fmt::format("        Added {} integer cut(s)", addedIntegerCuts));

                env->dualSolver->integerCutWaitingList.clear();
            }

            currIter->isSolved = true;

            auto threadId = "";
            printIterationReport(candidatePoints.at(0), threadId);
        }

        if(where == GRB_CB_MIP)
        {
            lastExploredNodes = (int)getDoubleInfo(GRB_CB_MIP_NODCNT);
            lastOpenNodes = (int)getDoubleInfo(GRB_CB_MIP_NODLFT);
        }
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi error when running main callback method", e.getMessage());
    }
}

bool GurobiCallbackSingleTree::createHyperplane(HyperplanePtr hyperplane)
{
    auto mainMIPSolver = std::dynamic_pointer_cast<MIPSolverBase>(env->dualSolver->MIPSolver);
    std::optional<std::pair<std::map<int, double>, double>> optionalHyperplanes;

    // Writes the cut to the cut log in the debug mode
    auto recordCut = [&](const std::string& name, const std::string& status)
    {
        if(mainMIPSolver)
            mainMIPSolver->recordCut(hyperplane, optionalHyperplanes, name, true, status);
    };

    try
    {
        auto currIter = env->results->getCurrentIteration(); // The unsolved new iteration
        optionalHyperplanes = env->dualSolver->MIPSolver->createHyperplaneTerms(hyperplane);

        if(!optionalHyperplanes)
        {
            recordCut("", "no terms");
            return (false);
        }

        auto& tmpPair = optionalHyperplanes.value();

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

                    recordCut("", "not finite");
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

                    recordCut("", "not finite");
                    return (false);
                }
            }
        }

        // The lazy cuts are scaled as the cuts added to the dual problem between the solves
        if(MIPSolverBase::scaleHyperplaneTerms(tmpPair) && !warningMessageShownLargeRHS)
        {
            env->output->outputWarning(
                "        Large values found in RHS or coefficients of cut, you might want to consider reducing the "
                "bounds of the nonlinear variables.");
            env->output->addReportedWarning(E_WarningType::LargeCutCoefficients);
            warningMessageShownLargeRHS = true;
        }

        GRBLinExpr expr = 0;

        for(auto& P : tmpPair.first)
        {
            expr += P.second * vars[P.first];
        }

        auto name = addAndRecordLazy(expr, GRB_LESS_EQUAL, -tmpPair.second, "HP");
        recordCut(name, "added");

        env->dualSolver->addGeneratedHyperplane(hyperplane);
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi error when creating lazy hyperplane", e.getMessage());
        recordCut("", "rejected by the solver");
        return (false);
    }

    return (true);
}

GurobiCallbackSingleTree::GurobiCallbackSingleTree(GRBVar* xvars, EnvironmentPtr envPtr)
{
    env = envPtr;
    vars = xvars;

    showOutput = env->settings->getSetting<bool>("Output.Console.DualSolver.Show");

    lastUpdatedPrimal = env->results->getPrimalBound();
    isMinimization = env->reformulatedProblem->objectiveFunction->properties.isMinimize;

    env->solutionStatistics.iterationLastLazyAdded = 0;

    if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
    {
        if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
            == ES_HyperplaneCutStrategy::ESH)
        {
            tUpdateInteriorPoint = std::make_shared<TaskUpdateInteriorPoint>(env);
            taskSelectHPPts = std::make_shared<TaskSelectHyperplanesESH>(env);
        }
        else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
            == ES_HyperplaneCutStrategy::ECP)
        {
            taskSelectHPPts = std::make_shared<TaskSelectHyperplanesECP>(env);
        }
    }

    taskSelectExternalHPs = std::make_shared<TaskSelectHyperplanesExternal>(env);

    taskCalculateSolutionChangeNorm = std::make_shared<TaskCalculateSolutionChangeNorm>(env);

    auto NLPProblemSource
        = static_cast<ES_PrimalNLPProblemSource>(env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"));

    // The tasks create the NLP problem, which is not needed when the fixed-integer NLP strategy is not used
    bool useFixedNLP = env->settings->getSetting<bool>("Primal.FixedInteger.Use");

    if(useFixedNLP
        && (NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::OriginalProblem))
    {
        taskSelectPrimNLPOriginal = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, false);
    }

    if(useFixedNLP
        && (NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::ReformulatedProblem))
    {
        taskSelectPrimNLPReformulated = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, true);
    }

    if(env->reformulatedProblem->objectiveFunction->properties.classification
        > E_ObjectiveFunctionClassification::Quadratic)
    {
        taskSelectHPPtsByObjectiveRootsearch = std::make_shared<TaskSelectHyperplanesObjectiveFunction>(env);
    }

    if(env->settings->getSetting<bool>("Primal.Rootsearch.Use")
        && env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
    {
        taskSelectPrimalSolutionFromRootsearch = std::make_shared<TaskSelectPrimalCandidatesFromRootsearch>(env);
    }

    if(env->callbacks->isActive(E_CallbackLocation::PrimalCandidateSearch))
    {
        taskSelectPrimalSolutionFromExternal = std::make_shared<TaskSelectPrimalCandidatesFromExternalSource>(env);
    }

    if(env->settings->getSetting<bool>("Primal.CenterCut.Use") && env->reformulatedProblem->properties.isDiscrete)
        taskPrimalSearchCenterCut = std::make_shared<TaskPrimalSearchCenterCut>(env);

    lastUpdatedPrimal = env->results->getPrimalBound();
}

GurobiCallbackSingleTree::~GurobiCallbackSingleTree() { delete[] vars; }

void GurobiCallbackSingleTree::updateVariables(GRBVar* xvars)
{
    delete[] vars;
    vars = xvars;
}

bool GurobiCallbackSingleTree::createIntegerCut(IntegerCut& integerCut)
{
    if(!integerCut.areAllVariablesBinary)
    {
        env->output->outputDebug("        Integer cut for nonbinary variables not supported in single-tree strategy.");
        return (false);
    }

    try
    {
        GRBLinExpr expr = 0;
        size_t index = 0;

        for(auto& VAR : env->reformulatedProblem->allVariables)
        {
            if(!(VAR->properties.type == E_VariableType::Binary || VAR->properties.type == E_VariableType::Integer
                   || VAR->properties.type == E_VariableType::Semiinteger))
                continue;

            int variableValue = integerCut.variableValues[index];
            auto variable = vars[VAR->getIndex()];

            if(variableValue == VAR->upperBound)
            {
                expr += (variableValue - variable);
            }
            else if(variableValue == VAR->lowerBound)
            {
                expr += variable;
            }

            index++;
        }

        addAndRecordLazy(expr, GRB_GREATER_EQUAL, 1.0, "IC");
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi error when adding lazy integer cut", e.getMessage());
        return (false);
    }

    return (true);
}

std::string GurobiCallbackSingleTree::addAndRecordLazy(
    const GRBLinExpr& expr, char sense, double rhs, const std::string& type)
{
    addLazy(expr, sense, rhs);

    if(!env->settings->getSetting<bool>("Output.Debug.Enable"))
        return ("");

    LazyConstraint constraint;
    constraint.sense = sense;
    constraint.rhs = rhs - expr.getConstant();
    constraint.name = fmt::format("LAZY{}_{}", lazyConstraints.size(), type);

    std::stringstream line;
    line << std::setprecision(17) << constraint.name << ":";

    for(unsigned int i = 0; i < expr.size(); i++)
    {
        auto variable = expr.getVar(i);
        constraint.terms.emplace_back(variable.index(), expr.getCoeff(i));
        line << " " << std::showpos << expr.getCoeff(i) << std::noshowpos << " "
             << variable.get(GRB_StringAttr_VarName);
    }

    line << (sense == GRB_LESS_EQUAL ? " <= " : (sense == GRB_GREATER_EQUAL ? " >= " : " = ")) << constraint.rhs
         << '\n';

    // The cuts are appended as they are added, so that they are also available if the solver stops before the end
    std::ofstream file(
        fmt::format("{}/lazycuts.txt", env->settings->getSetting<std::string>("Output.Debug.Path")), std::ios::app);
    file << line.str();

    lazyConstraints.push_back(constraint);

    return (constraint.name);
}

void GurobiCallbackSingleTree::addLazyConstraint(std::vector<SolutionPoint> candidatePoints)
{
    try
    {
        if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
        {
            if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
                == ES_HyperplaneCutStrategy::ESH)
            {
                tUpdateInteriorPoint->run();
                static_cast<TaskSelectHyperplanesESH*>(taskSelectHPPts.get())->run(candidatePoints);
            }
            else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
                == ES_HyperplaneCutStrategy::ECP)
            {
                static_cast<TaskSelectHyperplanesECP*>(taskSelectHPPts.get())->run(candidatePoints);
            }
        }

        if(env->reformulatedProblem->objectiveFunction->properties.classification
            > E_ObjectiveFunctionClassification::Quadratic)
        {
            taskSelectHPPtsByObjectiveRootsearch->run(candidatePoints);
        }

        taskSelectExternalHPs->run(candidatePoints);

        // The hyperplanes of the iteration have all been generated here, so the distance to the point
        // of the previous one can be calculated
        taskCalculateSolutionChangeNorm->run();

        for(auto& hp : env->dualSolver->hyperplaneWaitingList)
        {
            if(this->createHyperplane(hp))
                this->lastNumAddedHyperplanes++;
        }

        env->dualSolver->hyperplaneWaitingList.clear();
    }
    catch(GRBException& e)
    {
        env->output->outputError("        Gurobi error when invoking adding lazy constraint", e.getMessage());
    }
}
void GurobiCallbackSingleTree::addExternalDualBoundLazyConstraint()
{
    auto newBound = queryAndUpdateExternalDualBound();
    if(!newBound.has_value())
        return;

    try
    {
        GRBLinExpr objExpr = 0;

        if(env->dualSolver->MIPSolver->hasDualAuxiliaryObjectiveVariable())
        {
            int objVarIdx = env->dualSolver->MIPSolver->getDualAuxiliaryObjectiveVariableIndex();
            objExpr = vars[objVarIdx];

            env->output->outputDebug(
                fmt::format("        Adding external dual bound lazy constraint with auxiliary variable, new bound: {}",
                    newBound.value()));
        }
        else
        {
            auto linObj
                = std::dynamic_pointer_cast<LinearObjectiveFunction>(env->reformulatedProblem->objectiveFunction);

            if(linObj)
            {
                for(auto& T : linObj->linearTerms)
                    objExpr += T->coefficient * vars[T->variable->getIndex()];
            }

            env->output->outputDebug(fmt::format(
                "        Adding external dual bound lazy constraint without auxiliary variable, new bound: {}",
                newBound.value()));
        }

        if(isMinimization)
            addAndRecordLazy(objExpr, GRB_GREATER_EQUAL, *newBound, "DB");
        else
            addAndRecordLazy(objExpr, GRB_LESS_EQUAL, *newBound, "DB");
    }
    catch(GRBException& e)
    {
        env->output->outputError(
            "        Gurobi error when adding external dual bound lazy constraint", e.getMessage());
    }
}

} // namespace SHOT
