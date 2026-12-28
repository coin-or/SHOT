/** - env->timing->createTimer std::dynamic_pointer_cast<TaskSequential>
    std::dynamic_pointer_cast<TaskSequential> std::dynamic_pointer_cast<TaskSequential>
        std::dynamic_pointer_cast<TaskSequential>
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "SolutionStrategyMultiTree.h"

#include "../TaskHandler.h"

#include "../Tasks/TaskAddIntegerCuts.h"
#include "../Tasks/TaskFindInteriorPoint.h"
#include "../Tasks/TaskBase.h"
#include "../Tasks/TaskSequential.h"
#include "../Tasks/TaskGoto.h"
#include "../Tasks/TaskConditional.h"

#include "../Tasks/TaskInitializeIteration.h"
#include "../Tasks/TaskTerminate.h"

#include "../Tasks/TaskInitializeDualSolver.h"
#include "../Tasks/TaskCreateDualProblem.h"

#include "../Tasks/TaskExecuteSolutionLimitStrategy.h"
#include "../Tasks/TaskExecuteRelaxationStrategy.h"

#include "../Tasks/TaskPrintIterationReport.h"

#include "../Tasks/TaskSolveIteration.h"

#include "../Tasks/TaskRepairInfeasibleDualProblem.h"

#include "../Tasks/TaskCheckAbsoluteGap.h"
#include "../Tasks/TaskCheckIterationError.h"
#include "../Tasks/TaskCheckIterationLimit.h"
#include "../Tasks/TaskCheckDualStagnation.h"
#include "../Tasks/TaskCheckPrimalStagnation.h"
#include "../Tasks/TaskCheckRelativeGap.h"
#include "../Tasks/TaskCheckTimeLimit.h"
#include "../Tasks/TaskCheckUserTermination.h"

#include "../Tasks/TaskInitializeRootsearch.h"
#include "../Tasks/TaskSelectHyperplanesESH.h"
#include "../Tasks/TaskSelectHyperplanesECP.h"
#include "../Tasks/TaskSelectHyperplanesObjectiveFunction.h"
#include "../Tasks/TaskSelectHyperplanesExternal.h"
#include "../Tasks/TaskAddHyperplanes.h"
#include "../Tasks/TaskCalculateSolutionChangeNorm.h"

#include "../Tasks/TaskAddIntegerCuts.h"

#include "../Tasks/TaskAddPrimalReductionCut.h"
#include "../Tasks/TaskCheckMaxNumberOfPrimalReductionCuts.h"

#include "../Tasks/TaskSelectPrimalCandidatesFromSolutionPool.h"
#include "../Tasks/TaskSelectPrimalCandidatesFromRootsearch.h"
#include "../Tasks/TaskEnumerateFixedIntegerCombinations.h"
#include "../Tasks/TaskFeasibilityPump.h"
#include "../Tasks/TaskNLPDiving.h"
#include "../Tasks/TaskPrimalSearchCenterCut.h"
#include "../Tasks/TaskPrimalSearchRINS.h"
#include "../Tasks/TaskSelectPrimalCandidatesFromNLP.h"
#include "../Tasks/TaskSelectPrimalFixedNLPPointsFromSolutionPool.h"
#include "../Tasks/TaskSelectPrimalCandidatesFromExternalSource.h"
#include "../Tasks/TaskClearFixedPrimalCandidates.h"

#include "../Tasks/TaskUpdateInteriorPoint.h"

#include "../Tasks/TaskUpdateExternalDualBound.h"

#include "../Tasks/TaskPerformConvexBounding.h"
#include "../Tasks/TaskPerformIncumbentOptimalityBasedBoundTightening.h"

#include "../Output.h"
#include "../Model/Problem.h"
#include "../Model/ObjectiveFunction.h"
#include "../Settings.h"

namespace SHOT
{

SolutionStrategyMultiTree::SolutionStrategyMultiTree(EnvironmentPtr envPtr)
{
    env = envPtr;

    auto tFinalizeSolution = std::make_shared<TaskSequential>(env);

    auto tInitMIPSolver = std::make_shared<TaskInitializeDualSolver>(env, false);
    env->tasks->addTask(tInitMIPSolver, "InitMIPSolver");

    // auto tReformulateProblem = std::make_shared<TaskReformulateProblem>(env);
    // env->tasks->addTask(tReformulateProblem, "ReformulateProb");

    if(env->settings->getSetting<int>("Dual.CutStrategy") == (int)ES_HyperplaneCutStrategy::ESH
        && env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
    {
        auto tFindIntPoint = std::make_shared<TaskFindInteriorPoint>(env);
        env->tasks->addTask(tFindIntPoint, "FindIntPoint");
    }

    auto tCreateDualProblem = std::make_shared<TaskCreateDualProblem>(env);
    env->tasks->addTask(tCreateDualProblem, "CreateMILPProblem");

    auto tInitializeRootsearch = std::make_shared<TaskInitializeRootsearch>(env);
    env->tasks->addTask(tInitializeRootsearch, "InitializeRootsearch");

    auto tInitializeIteration = std::make_shared<TaskInitializeIteration>(env);
    env->tasks->addTask(tInitializeIteration, "InitIter");

    auto tAddHPs = std::make_shared<TaskAddHyperplanes>(env);
    env->tasks->addTask(tAddHPs, "AddHPs");

    auto tUpdateExternalDualBound = std::make_shared<TaskUpdateExternalDualBound>(env);
    env->tasks->addTask(tUpdateExternalDualBound, "UpdateExternalDualBound");

    // NLP problems are solved for all combinations of the discrete variables before the dual problem is solved, if
    // there are few enough of them. A termination requested by a callback during this is handled by the check below
    if(env->settings->getSetting<bool>("Primal.FixedInteger.Use")
        && env->settings->getSetting<bool>("Primal.FixedInteger.Enumeration.UseInitially")
        && env->reformulatedProblem->properties.isDiscrete)
    {
        auto tEnumerateFixedInteger = std::make_shared<TaskEnumerateFixedIntegerCombinations>(env, false);
        env->tasks->addTask(tEnumerateFixedInteger, "EnumerateFixedInteger");
    }

    // An NLP problem is solved from a given starting point, e.g. the levels of the variables of a GAMS model, with
    // its discrete variables fixed, before the first dual problem, which can take the remaining time of a nonconvex
    // problem. Without a starting point, there are no candidates and nothing is solved.
    if(env->settings->getSetting<bool>("Primal.FixedInteger.Use")
        && env->settings->getSetting<bool>("Primal.FixedInteger.UseStartingPoint"))
    {
        auto NLPProblemSource = static_cast<ES_PrimalNLPProblemSource>(
            env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"));

        // With both problems, the points are solved on each, since they are only cleared after the last task
        if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::OriginalProblem)
        {
            auto tSolveStartingPointNLP = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, false);
            env->tasks->addTask(tSolveStartingPointNLP, "SolveStartingPointNLPOriginal");
        }

        if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::ReformulatedProblem)
        {
            auto tSolveStartingPointNLP = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, true);
            env->tasks->addTask(tSolveStartingPointNLP, "SolveStartingPointNLPReformulated");
        }

        auto tClearStartingPointNLP = std::make_shared<TaskClearFixedPrimalCandidates>(env);
        env->tasks->addTask(tClearStartingPointNLP, "ClearStartingPointNLP");
    }

    // Review externally supplied primal candidates before solving the first dual problem, so approved points
    // can be used as MIP starts and a callback can stop after a solution has been stored.
    auto tSelectPrimExternalInitial = std::make_shared<TaskSelectPrimalCandidatesFromExternalSource>(env);
    env->tasks->addTask(tSelectPrimExternalInitial, "SelectPrimExternalInitial");

    // An exact MILP needs no outer approximation. Let user cuts queued by seed review reach the model before
    // solving, and process cuts queued by later primal reviews before a gap check can finalize the solution.
    bool externalCutsBeforeTermination = env->reformulatedProblem->properties.isMILPProblem;
    auto tSelectExternalHPs = std::make_shared<TaskSelectHyperplanesExternal>(env, externalCutsBeforeTermination);
    if(externalCutsBeforeTermination)
    {
        env->tasks->addTask(tSelectExternalHPs, "SelectExternalHPsInitial");
        env->tasks->addTask(tAddHPs, "AddExternalHPsInitial");
    }

    // A termination requested by a callback before the first dual problem is solved, e.g., at the interior point
    // search, stops the solution process here
    auto tCheckInitialUserTerm = std::make_shared<TaskCheckUserTermination>(env, "FinalizeSolution", false);
    env->tasks->addTask(tCheckInitialUserTerm, "CheckUserTerminationInitial");

    if(env->settings->getSetting<bool>("Dual.Relaxation.Use")
        && env->reformulatedProblem->properties.numberOfSemicontinuousVariables == 0
        && env->reformulatedProblem->properties.numberOfSemiintegerVariables == 0)
    {
        auto tExecuteRelaxStrategy = std::make_shared<TaskExecuteRelaxationStrategy>(env);
        env->tasks->addTask(tExecuteRelaxStrategy, "ExecRelaxStrategyInitial");
    }

    auto tSolveIteration = std::make_shared<TaskSolveIteration>(env);
    env->tasks->addTask(tSolveIteration, "SolveIter");

    if(env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex
        && env->settings->getSetting<bool>("Dual.ConvexBounding.Use"))
    {
        auto tPerformConvexBounding = std::make_shared<TaskPerformConvexBounding>(env);
        env->tasks->addTask(tPerformConvexBounding, "ConvexBounding");
    }

    auto tSelectPrimSolPool = std::make_shared<TaskSelectPrimalCandidatesFromSolutionPool>(env);
    env->tasks->addTask(tSelectPrimSolPool, "SelectPrimSolPool");
    std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tSelectPrimSolPool);

    if(env->settings->getSetting<bool>("Primal.Rootsearch.Use")
        && env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
    {
        auto tSelectPrimRootsearch = std::make_shared<TaskSelectPrimalCandidatesFromRootsearch>(env);
        env->tasks->addTask(tSelectPrimRootsearch, "SelectPrimRootsearch");
        std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tSelectPrimRootsearch);
    }

    auto tSelectPrimExternal = std::make_shared<TaskSelectPrimalCandidatesFromExternalSource>(env);
    env->tasks->addTask(tSelectPrimExternal, "SelectPrimExternal");
    std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tSelectPrimExternal);

    if(externalCutsBeforeTermination)
    {
        env->tasks->addTask(tSelectExternalHPs, "SelectExternalHPs");
        env->tasks->addTask(tAddHPs, "AddExternalHPs");
    }

    auto tPrintIterReport = std::make_shared<TaskPrintIterationReport>(env);
    env->tasks->addTask(tPrintIterReport, "PrintIterReport");

    bool useReductionCuts = env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex
        && env->settings->getSetting<bool>("Dual.ReductionCut.Use");

    if(env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex
        && env->settings->getSetting<bool>("Dual.MIP.InfeasibilityRepair.Use"))
    {
        // The primal stagnation is only checked if reduction cuts can be added
        auto tRepairInfeasibility = std::make_shared<TaskRepairInfeasibleDualProblem>(
            env, useReductionCuts ? "CheckPrimalStag" : "CheckDualStag", "CheckIterError");
        env->tasks->addTask(tRepairInfeasibility, "RepairInfeasibility");
    }

    auto tCheckIterError
        = std::make_shared<TaskCheckIterationError>(env, "FinalizeSolution", useReductionCuts ? "AddObjectiveCut" : "");
    env->tasks->addTask(tCheckIterError, "CheckIterError");

    auto tCheckAbsGap = std::make_shared<TaskCheckAbsoluteGap>(env, "FinalizeSolution");
    env->tasks->addTask(tCheckAbsGap, "CheckAbsGap");

    auto tCheckRelGap = std::make_shared<TaskCheckRelativeGap>(env, "FinalizeSolution");
    env->tasks->addTask(tCheckRelGap, "CheckRelGap");

    auto tCheckIterLim = std::make_shared<TaskCheckIterationLimit>(env, "FinalizeSolution");
    env->tasks->addTask(tCheckIterLim, "CheckIterLim");

    auto tCheckTimeLim = std::make_shared<TaskCheckTimeLimit>(env, "FinalizeSolution");
    env->tasks->addTask(tCheckTimeLim, "CheckTimeLim");

    auto tCheckUserTerm = std::make_shared<TaskCheckUserTermination>(env, "FinalizeSolution");
    env->tasks->addTask(tCheckUserTerm, "CheckUserTermination");

    if(useReductionCuts)
    {
        auto tCheckMaxNumberOfObjectiveCuts
            = std::make_shared<TaskCheckMaxNumberOfPrimalReductionCuts>(env, "FinalizeSolution");
        env->tasks->addTask(tCheckMaxNumberOfObjectiveCuts, "CheckMaxObjectiveCuts");

        auto tCheckPrimalStag = std::make_shared<TaskCheckPrimalStagnation>(env, "AddObjectiveCut", "CheckDualStag");
        env->tasks->addTask(tCheckPrimalStag, "CheckPrimalStag");

        auto tAddObjectiveCut = std::make_shared<TaskAddPrimalReductionCut>(env, "CheckDualStag", "CheckDualStag");
        env->tasks->addTask(tAddObjectiveCut, "AddObjectiveCut");
    }

    auto tCheckDualStag = std::make_shared<TaskCheckDualStagnation>(env, "FinalizeSolution");
    env->tasks->addTask(tCheckDualStag, "CheckDualStag");

    auto tCheckMaxNumberOfObjectiveCuts
        = std::make_shared<TaskCheckMaxNumberOfPrimalReductionCuts>(env, "FinalizeSolution");
    env->tasks->addTask(tCheckMaxNumberOfObjectiveCuts, "CheckMaxObjectiveCuts");

    if(env->settings->getSetting<bool>("Primal.FixedInteger.Use") && env->reformulatedProblem->properties.isDiscrete)
    {
        auto tSelectPrimFixedNLPSolPool = std::make_shared<TaskSelectPrimalFixedNLPPointsFromSolutionPool>(env);
        env->tasks->addTask(tSelectPrimFixedNLPSolPool, "SelectPrimFixedNLPSolPool");
        std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tSelectPrimFixedNLPSolPool);

        auto NLPProblemSource = static_cast<ES_PrimalNLPProblemSource>(
            env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"));

        if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::OriginalProblem)
        {
            auto tSelectPrimNLPCheck = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, false);
            env->tasks->addTask(tSelectPrimNLPCheck, "SelectPrimNLPCheckOriginal");
            std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tSelectPrimNLPCheck);
        }

        if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::ReformulatedProblem)
        {
            auto tSelectPrimNLPCheck = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, true);
            env->tasks->addTask(tSelectPrimNLPCheck, "SelectPrimNLPCheckReformulated");
            std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tSelectPrimNLPCheck);
        }

        // Only during the search, not in the finalize sequence, since it looks for a first primal solution
        if(env->settings->getSetting<bool>("Primal.FeasibilityPump.Use"))
        {
            auto tFeasibilityPump = std::make_shared<TaskFeasibilityPump>(env);
            env->tasks->addTask(tFeasibilityPump, "FeasibilityPump");
        }

        // As the feasibility pump, it looks for a first primal solution
        if(env->settings->getSetting<bool>("Primal.NLPDiving.Use"))
        {
            auto tNLPDiving = std::make_shared<TaskNLPDiving>(env);
            env->tasks->addTask(tNLPDiving, "NLPDiving");
        }

        // Improves the incumbent when the primal bound has stalled, so only during the search
        if(env->settings->getSetting<bool>("Primal.RINS.Use"))
        {
            auto tPrimalSearchRINS = std::make_shared<TaskPrimalSearchRINS>(env);
            env->tasks->addTask(tPrimalSearchRINS, "PrimalSearchRINS");
        }

        auto tClearPrimNLPCands = std::make_shared<TaskClearFixedPrimalCandidates>(env);
        env->tasks->addTask(tClearPrimNLPCands, "SelectClearNLPCandidates");
        std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tClearPrimNLPCands);

        env->tasks->addTask(tCheckAbsGap, "CheckAbsGap");
        env->tasks->addTask(tCheckRelGap, "CheckRelGap");
    }

    // As the feasibility pump, it looks for a first primal solution. It solves its own fixed-integer NLP problems, so
    // it is also used without the fixed-integer NLP strategy
    if(env->settings->getSetting<bool>("Primal.CenterCut.Use") && env->reformulatedProblem->properties.isDiscrete)
    {
        auto tPrimalSearchCenterCut = std::make_shared<TaskPrimalSearchCenterCut>(env);
        env->tasks->addTask(tPrimalSearchCenterCut, "PrimalSearchCenterCut");
    }

    // If the objective gap could not be closed, e.g., due to numerical issues in the dual strategy, NLP problems are
    // solved for all combinations of the discrete variables, if this has not been done and there are few enough of
    // them
    if(env->settings->getSetting<bool>("Primal.FixedInteger.Use")
        && env->settings->getSetting<bool>("Primal.FixedInteger.Enumeration.UseAsFallback")
        && env->reformulatedProblem->properties.isDiscrete)
    {
        auto tEnumerateFixedIntegerFallback = std::make_shared<TaskEnumerateFixedIntegerCombinations>(env, true);
        std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tEnumerateFixedIntegerFallback);
    }

    // Once the search has finished, solve an NLP problem starting from the solution found to try to improve it.
    // The dual solver's own tolerances bound how accurate its point is -- for a MIQCQP solver those are its
    // internal (barrier) tolerances, which SHOT's termination settings do not control -- and near an optimum the
    // objective is often flat, so a converged objective can still sit on a point that is some way off. Discrete
    // variables, when there are any, are fixed at the values found, so the NLP solved is the continuous problem
    // that remains. This is a separate task instance from any used during the search: it must not be paced by
    // the iteration and time heuristics that apply there.
    // Not for MILP problems, where the MIP solver has already solved the LP problem that remains with the discrete
    // variables fixed.
    if(env->settings->getSetting<int>("Primal.PolishSolution.NumberOfPoints") > 0
        && !env->reformulatedProblem->properties.isMILPProblem)
    {
        auto tPolishPoint = std::make_shared<TaskSelectPrimalFixedNLPPointsFromSolutionPool>(env, true);
        std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tPolishPoint);

        auto NLPProblemSource = static_cast<ES_PrimalNLPProblemSource>(
            env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"));

        // With both problems, the points are solved on each, since they are only cleared after the last task
        if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::OriginalProblem)
        {
            auto tPolishNLP = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, false, true);
            std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tPolishNLP);
        }

        if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
            || NLPProblemSource == ES_PrimalNLPProblemSource::ReformulatedProblem)
        {
            auto tPolishNLP = std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, true, true);
            std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tPolishNLP);
        }

        auto tPolishClear = std::make_shared<TaskClearFixedPrimalCandidates>(env);
        std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tPolishClear);
    }

    env->tasks->addTask(tInitializeIteration, "InitIter2");

    // Before the dual problem is reinitialized, so that it gets the tightened bounds
    if(TaskPerformIncumbentOptimalityBasedBoundTightening::isUsed(env))
    {
        auto tPerformIncumbentOBBT = std::make_shared<TaskPerformIncumbentOptimalityBasedBoundTightening>(env);
        env->tasks->addTask(tPerformIncumbentOBBT, "PerformIncumbentOBBT");
    }

    if(env->settings->getSetting<bool>("Dual.TreeStrategy.Multi.Reinitialize"))
    {
        env->tasks->addTask(tInitMIPSolver, "InitMIPSolver");
        env->tasks->addTask(tCreateDualProblem, "CreateMILPProblem");
    }

    if(env->settings->getSetting<bool>("Dual.Relaxation.Use")
        && env->reformulatedProblem->properties.numberOfSemicontinuousVariables == 0
        && env->reformulatedProblem->properties.numberOfSemiintegerVariables == 0)
    {
        auto tExecuteRelaxStrategy = std::make_shared<TaskExecuteRelaxationStrategy>(env);
        env->tasks->addTask(tExecuteRelaxStrategy, "ExecRelaxStrategy");
    }

    // The task sets the initial solution limit in the MIP solver, which has no problem if it was not created since the
    // time limit was reached; then the solution is finalized directly and the task is never run
    if(tCreateDualProblem->isDualProblemCreated())
    {
        auto tExecuteSolLimStrategy = std::make_shared<TaskExecuteSolutionLimitStrategy>(env);
        env->tasks->addTask(tExecuteSolLimStrategy, "ExecSolLimStrategy");
    }

    if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
    {
        if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
            == ES_HyperplaneCutStrategy::ESH)
        {
            auto tUpdateInteriorPoint = std::make_shared<TaskUpdateInteriorPoint>(env);
            env->tasks->addTask(tUpdateInteriorPoint, "UpdateInteriorPoint");

            auto tSelectHPPts = std::make_shared<TaskSelectHyperplanesESH>(env);
            env->tasks->addTask(tSelectHPPts, "SelectHPPts");
        }
        else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
            == ES_HyperplaneCutStrategy::ECP)
        {
            auto tSelectHPPts = std::make_shared<TaskSelectHyperplanesECP>(env);
            env->tasks->addTask(tSelectHPPts, "SelectHPPts");
        }
    }

    if(env->reformulatedProblem->objectiveFunction->properties.classification
        > E_ObjectiveFunctionClassification::Quadratic)
    {
        auto tSelectObjectiveHPPts = std::make_shared<TaskSelectHyperplanesObjectiveFunction>(env);
        env->tasks->addTask(tSelectObjectiveHPPts, "SelectObjectiveHPPts");
    }

    if(!externalCutsBeforeTermination)
        env->tasks->addTask(tSelectExternalHPs, "SelectExternalHPs");

    env->tasks->addTask(tAddHPs, "AddHPs");

    // The distance between the points the hyperplanes are generated in is calculated once they have been
    // generated, and is used by the relaxation strategy in the next iteration
    if(env->reformulatedProblem->properties.numberOfNonlinearConstraints > 0)
    {
        auto tCalculateSolutionChangeNorm = std::make_shared<TaskCalculateSolutionChangeNorm>(env);
        env->tasks->addTask(tCalculateSolutionChangeNorm, "CalculateSolutionChangeNorm");
    }

    if(env->settings->getSetting<bool>("Dual.HyperplaneCuts.UseIntegerCuts"))
    {
        auto tAddICs = std::make_shared<TaskAddIntegerCuts>(env);
        env->tasks->addTask(tAddICs, "AddICs");
    }

    env->tasks->addTask(tUpdateExternalDualBound, "UpdateExternalDualBound");

    auto tGoto = std::make_shared<TaskGoto>(env, "SolveIter");
    env->tasks->addTask(tGoto, "Goto");

    env->tasks->addTask(tFinalizeSolution, "FinalizeSolution");

    if(useReductionCuts)
    {
        auto tAddObjectiveCutFinal = std::make_shared<TaskAddPrimalReductionCut>(env, "InitIter2", "Terminate", true);
        std::dynamic_pointer_cast<TaskSequential>(tFinalizeSolution)->addTask(tAddObjectiveCutFinal);
    }

    auto tTerminate = std::make_shared<TaskTerminate>(env);
    env->tasks->addTask(tTerminate, "Terminate");
}

SolutionStrategyMultiTree::~SolutionStrategyMultiTree() = default;

bool SolutionStrategyMultiTree::solveProblem()
{
    TaskPtr nextTask;

    try
    {
        while(env->tasks->getNextTask(nextTask))
        {
#ifdef SIMPLE_OUTPUT_CHARS
            env->output->outputTrace("---- Started task:  " + nextTask->getType());
            nextTask->run();
            env->output->outputTrace("---- Finished task: " + nextTask->getType());
#else
            env->output->outputTrace("┌─── Started task:  " + nextTask->getType());
            nextTask->run();
            env->output->outputTrace("└─── Finished task: " + nextTask->getType());
#endif
        }
    }
    catch(Exception& e)
    {
        env->output->outputCritical(fmt::format(" Cannot solve problem:  {}", e.what()));
        return (false);
    }

    return (true);
}

void SolutionStrategyMultiTree::initializeStrategy() { }
} // namespace SHOT
