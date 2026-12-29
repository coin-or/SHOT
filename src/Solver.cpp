/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Solver.h"

#include "DualSolver.h"
#include "MIPSolver/MIPSolverCapabilities.h"
#include "PrimalSolver.h"
#include "Report.h"
#include "Results.h"
#include "Settings.h"
#include "TaskHandler.h"
#include "Timing.h"
#include "Utilities.h"

#ifdef HAS_GAMS
#include "ModelingSystem/ModelingSystemGAMS.h"
#endif
#ifdef HAS_AMPL
#include "ModelingSystem/ModelingSystemAMPL.h"
#endif
#include "ModelingSystem/ModelingSystemOSiL.h"

#include "SolutionStrategy/SolutionStrategySingleTree.h"
#include "SolutionStrategy/SolutionStrategyMultiTree.h"
#include "SolutionStrategy/SolutionStrategyMIQCQP.h"
#include "SolutionStrategy/SolutionStrategyNLP.h"

#include "Presolve/PresolveStrategy.h"
#include "Tasks/TaskPresolveInitialize.h"

#include "Tasks/TaskReformulateProblem.h"

#include "Debug/RunRecord.h"

#include <algorithm>
#include <exception>
#include <map>

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif

namespace SHOT
{
namespace
{
    // Whether an existing path is the directory or is inside it. Both paths are made canonical, so that links and
    // ".." in them do not hide this. A path that does not exist cannot be moved with the directory.
    bool isInDirectory(const fs::filesystem::path& path, const fs::filesystem::path& directory)
    {
        std::error_code error;
        auto canonicalDirectory = fs::filesystem::canonical(directory, error);

        if(error)
            return false;

        auto canonicalPath = fs::filesystem::canonical(path, error);

        if(error)
            return false;

        auto mismatch = std::mismatch(
            canonicalDirectory.begin(), canonicalDirectory.end(), canonicalPath.begin(), canonicalPath.end());

        return (mismatch.first == canonicalDirectory.end());
    }

    // Ends the run as failed when setProblem() or solveProblem() returns without success, or with the state exception
    // when an exception leaves it
    class RunFailureGuard
    {
    public:
        RunFailureGuard(EnvironmentPtr environment, bool isActive)
            : runEnvironment(std::move(environment)), active(isActive), exceptionsAtStart(std::uncaught_exceptions())
        {
        }

        RunFailureGuard(const RunFailureGuard&) = delete;
        RunFailureGuard& operator=(const RunFailureGuard&) = delete;

        ~RunFailureGuard()
        {
            if(!active)
                return;

            try
            {
                runEnvironment->runRecord->finishRun(
                    runEnvironment, std::uncaught_exceptions() > exceptionsAtStart ? "exception" : "failed");
            }
            catch(...)
            {
                // The record is for debugging, and a destructor must not throw
            }
        }

        void succeed() { active = false; }

    private:
        EnvironmentPtr runEnvironment;
        bool active;
        int exceptionsAtStart;
    };

    // Pauses the solution time when solveProblem() is left, also by an early return or an exception, as setProblem()
    // does at its end, so that the time until the next call, e.g., while the caller writes the results or waits in
    // another cell of a notebook, is not part of it. The timer is paused also if it was already running at the start.
    class TotalTimerPause
    {
    public:
        explicit TotalTimerPause(TimingPtr timingPtr) : solverTiming(std::move(timingPtr)) { }

        TotalTimerPause(const TotalTimerPause&) = delete;
        TotalTimerPause& operator=(const TotalTimerPause&) = delete;

        ~TotalTimerPause() { solverTiming->stopTimer("Total"); }

    private:
        TimingPtr solverTiming;
    };

    fs::filesystem::path archiveDebugDirectory(const fs::filesystem::path& directory)
    {
        fs::filesystem::path archive;
        size_t number = 1;

        do
        {
            archive = directory.string() + ".old" + std::to_string(number++);
        } while(fs::filesystem::symlink_status(archive).type() != fs::filesystem::file_type::not_found);

        fs::filesystem::rename(directory, archive);

        try
        {
            fs::filesystem::create_directory(directory);
        }
        catch(...)
        {
            std::error_code error;
            fs::filesystem::rename(archive, directory, error);
            throw;
        }

        return archive;
    }

    bool supportsQuadraticModel(const MIPSolverCapabilities& capabilities, const Problem& problem)
    {
        const auto& objective = problem.objectiveFunction->properties;

        if(objective.classification > E_ObjectiveFunctionClassification::Quadratic)
            return false;

        bool nonconvexObjective = objective.classification == E_ObjectiveFunctionClassification::Quadratic
            && objective.convexity != E_Convexity::Linear
            && objective.convexity != (objective.isMinimize ? E_Convexity::Convex : E_Convexity::Concave);

        if(objective.classification == E_ObjectiveFunctionClassification::Quadratic
            && !(nonconvexObjective ? capabilities.nonconvexQuadraticObjective : capabilities.convexQuadraticObjective))
            return false;

        if(nonconvexObjective && capabilities.nonconvexObjectiveExcludesQuadraticConstraints
            && !problem.quadraticConstraints.empty())
            return false;

        for(const auto& constraint : problem.quadraticConstraints)
        {
            bool convex = constraint->properties.convexity == E_Convexity::Convex
                || constraint->properties.convexity == E_Convexity::Linear;

            if(!(convex ? capabilities.convexQuadraticConstraints : capabilities.nonconvexQuadraticConstraints))
                return false;
        }

        return problem.nonlinearConstraints.empty();
    }
} // namespace

void Solver::createTimers()
{
    env->timing->createTimer("Total", "Total solution time");
    env->timing->startTimer("Total");

    env->timing->createTimer("ProblemInitialization", "- problem initialization");
    env->timing->createTimer("ProblemInitializationGAMS", "  - reading the model in GAMS");
    env->timing->createTimer("EigenvalueComputation", "- eigenvalue and eigenvector computation");
    env->timing->createTimer("ProblemReformulation", "- problem reformulation");
    env->timing->createTimer("ProblemReformulationEigenDecomp", "  - eigenvalue decomposition");
    env->timing->createTimer("ProblemReformulationLDLDecomp", "  - LDL decomposition");
    env->timing->createTimer("Presolve", "- presolve");
    env->timing->createTimer("PresolveInitialPOA", "  - initial POA (reformulated problem)");
    env->timing->createTimer("PresolveOBBTOriginal", "  - optimality-based (original problem)");
    env->timing->createTimer("PresolveOBBTReformulated", "  - optimality-based (reformulated problem)");
    env->timing->createTimer("PresolveFBBTOriginal", "  - feasibility-based (original problem)");
    env->timing->createTimer("PresolveFBBTReformulated", "  - feasibility-based (reformulated problem)");
    env->timing->createTimer("BoundTighteningDuringSolution", "- bound tightening during the solution");

    // The timers of the solution strategies are also created here, all of them and only once, since a strategy can be
    // selected several times for the same solver, and since the time of a task is lost if its strategy lacks the timer
    env->timing->createTimer("InteriorPointSearch", "- interior point search");

    env->timing->createTimer("DualStrategy", "- dual strategy");
    env->timing->createTimer("DualProblemsRelaxed", "  - solving relaxed problems");
    env->timing->createTimer("DualProblemsDiscrete", "  - solving MIP problems");
    env->timing->createTimer("DualCutGenerationRootSearch", "  - root search for constraint cuts");
    env->timing->createTimer("DualObjectiveRootSearch", "  - root search for objective cut");

    env->timing->createTimer("PrimalStrategy", "- primal strategy");
    env->timing->createTimer("PrimalBoundStrategyNLP", "  - solving NLP problems");
    env->timing->createTimer("PrimalBoundStrategyRootSearch", "  - performing root searches");
    env->timing->createTimer("PrimalBoundStrategyFeasibilityPump", "  - feasibility pump");
    env->timing->createTimer("PrimalBoundStrategyNLPDiving", "  - NLP diving");
    env->timing->createTimer("PrimalBoundStrategyRINS", "  - RINS");
    env->timing->createTimer("PrimalBoundStrategyCenterCut", "  - center-cut");

    env->timing->createTimer("CallbackExternalHyperplaneGeneration", "  - callback: external hyperplane generation");
}

Solver::Solver()
{
    env = std::make_shared<Environment>();

    env->output = std::make_shared<Output>();

    env->results = std::make_shared<Results>(env);
    env->timing = std::make_shared<Timing>();

    createTimers();

    env->settings = std::make_shared<Settings>(env->output);
    env->tasks = std::make_shared<TaskHandler>(env);
    env->callbacks = std::make_shared<CallbackHandler>(env);
    env->report = std::make_shared<Report>(env);

    env->dualSolver = std::make_shared<DualSolver>(env);
    env->primalSolver = std::make_shared<PrimalSolver>(env);
    env->runRecord = std::make_shared<RunRecord>();
    initializeSettings();
}

Solver::Solver(std::shared_ptr<spdlog::sinks::sink> consoleSink)
{
    env = std::make_shared<Environment>();

    env->output = std::make_shared<Output>();
    if(consoleSink != nullptr)
        env->output->setConsoleSink(consoleSink);

    env->results = std::make_shared<Results>(env);
    env->timing = std::make_shared<Timing>();

    createTimers();

    env->settings = std::make_shared<Settings>(env->output);
    env->tasks = std::make_shared<TaskHandler>(env);
    env->callbacks = std::make_shared<CallbackHandler>(env);
    env->report = std::make_shared<Report>(env);

    env->dualSolver = std::make_shared<DualSolver>(env);
    env->primalSolver = std::make_shared<PrimalSolver>(env);
    env->runRecord = std::make_shared<RunRecord>();
    initializeSettings();
}

Solver::Solver(EnvironmentPtr envPtr) : env(envPtr)
{
    // The environment may come from somewhere that does not register callbacks
    if(!env->callbacks)
        env->callbacks = std::make_shared<CallbackHandler>(env);

    if(!env->runRecord)
        env->runRecord = std::make_shared<RunRecord>();

    initializeSettings();
}

// Most components of the environment refer back to it, so the environment would never be freed with them. A problem
// that is still used keeps the environment, with the settings, output and timing that the problem uses.
Solver::~Solver()
{
    env->tasks.reset();
    env->dualSolver.reset();
    env->primalSolver.reset();
    env->rootsearchMethod.reset();
    env->modelingSystem.reset();
    env->report.reset();
    env->results.reset();
    env->callbacks.reset();
    env->reformulatedProblem.reset();
    env->presolvedProblem.reset();
    env->problem.reset();
}

EnvironmentPtr Solver::getEnvironment() { return env; }

bool Solver::setOptionsFromFile(std::string fileName)
{
    bool result = true;

    std::error_code error;
    auto absoluteFileName = fs::filesystem::absolute(fileName, error);
    env->runRecord->optionsFiles.push_back(error ? fileName : absoluteFileName.string());

    try
    {
        std::string fileContents;
        std::string fileExtension = fs::filesystem::path(fileName).extension().string();

        if(fileExtension == ".xml" || fileExtension == ".osol")
        {
            fileContents = Utilities::getFileAsString(fileName);

            result = env->settings->readSettingsFromOSoL(fileContents);

            verifySettings();
        }
        else if(fileExtension == ".opt")
        {
            fileContents = Utilities::getFileAsString(fileName);
            result = env->settings->readSettingsFromString(fileContents);
        }
        else
        {
            env->output->outputError(
                " Error when reading options from \"" + fileName + "\". File extension must be osol, xml or opt.");
            result = false;
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(" Error when reading options from \"" + fileName + "\"", e.what());
        result = false;
    }

    env->settings->updateSetting("Input.OptionsFile", fileName);

    env->output->outputDebug(" Options read from file \"" + fileName + "\"");

    return (result);
}

bool Solver::setOptionsFromString(std::string options)
{
    bool status = env->settings->readSettingsFromString(options);

    env->output->outputDebug(" Options read.");

    return (status);
}

bool Solver::setOptionsFromOSoL(std::string options)
{
    bool status = env->settings->readSettingsFromOSoL(options);

    verifySettings();

    env->output->outputDebug(" Options read.");

    return (status);
}

std::string Solver::getSettingsAsMarkup() { return (env->settings->getSettingsAsMarkup()); }

bool Solver::setLogFile(std::string filename)
{
    env->output->setFileSink(filename);
    return (true);
}

void Solver::updateLogLevels()
{
    env->output->setLogLevels(static_cast<E_LogLevel>(env->settings->getSetting<int>("Output.Console.LogLevel")),
        static_cast<E_LogLevel>(env->settings->getSetting<int>("Output.File.LogLevel")));
}

void Solver::clearEarlierProblem()
{
    // The strategy has tasks that refer to the dual and primal solvers, so it goes first
    solutionStrategy.reset();
    isProblemInitialized = false;
    isProblemSolved = false;

    env->tasks = std::make_shared<TaskHandler>(env);
    env->dualSolver = std::make_shared<DualSolver>(env);
    env->primalSolver = std::make_shared<PrimalSolver>(env);
    env->rootsearchMethod.reset();
    env->results = std::make_shared<Results>(env);
    env->solutionStatistics = SolutionStatistics();
    env->reformulatedProblem.reset();
    env->output->resetReportedWarnings();

    // A caller that read the first problem of the solver itself, as the GAMS entry point does, has timed that as the
    // problem initialization, which is part of the solution time of this problem. The initialization of an earlier
    // problem is not, and its time would also keep the solution time of a problem set as an object from starting.
    bool hasEarlierProblem = (env->problem != nullptr);

    for(auto& T : env->timing->timers)
    {
        if(T.name == "Total" || (T.name == "ProblemInitialization" && !hasEarlierProblem))
            continue;

        T.reset();
    }
}

bool Solver::setProblem(std::string fileName)
{
    env->runRecord->beginRun(env);
    RunFailureGuard runGuard(env, true);

    env->output->setPhaseLog("");
    env->output->setFlushLog(env->settings->getSetting<bool>("Output.Debug.FlushLog"));

    startingPoint.clear();
    clearEarlierProblem();

    // The presolved problem of an earlier problem is not shown for this one, also if it cannot be set
    env->presolvedProblem.reset();
    env->isPresolved = false;
    env->presolveSummary = PresolveSummary();

    // The solution time starts here and not when the solver was created, since the time in between is spent in the
    // caller's code, e.g., waiting between the cells of a notebook, and would count against the time limit. The bounds
    // recorded over the earlier solution time are forgotten with it.
    env->timing->restartTimer("Total");
    env->results->boundHistory.clear();

    if(!fs::filesystem::exists(fileName))
    {
        env->output->outputError(" Problem file \"" + fileName + "\" does not exist.");

        return (false);
    }

    fs::filesystem::path problemFile(fileName);

    if(!problemFile.has_extension())
    {
        env->output->outputError(" Problem file \"" + fileName + "\" does not specify a file extension.");

        return (false);
    }

    fs::filesystem::path problemExtension = problemFile.extension();
    fs::filesystem::path problemPath = problemFile.parent_path();

    env->settings->updateSetting("Input.ProblemFile", fs::filesystem::absolute(problemFile).string());

    // Removes path
    fs::filesystem::path problemName = problemFile.stem();
    env->settings->updateSetting("Input.ProblemName", problemName.string());
    env->settings->updateSetting("Input.ProblemFile", fs::filesystem::absolute(problemFile).string());

    // Sets the result path
    if(static_cast<ES_OutputDirectory>(env->settings->getSetting<int>("Output.OutputDirectory"))
        == ES_OutputDirectory::Program)
    {
        env->settings->updateSetting("Output.ResultPath", fs::filesystem::current_path().string());
    }
    else
    {
        env->settings->updateSetting("Output.ResultPath", problemPath.string());
    }

    if(env->settings->getSetting<bool>("Output.Debug.Enable") && !initializeDebugMode())
        return (false);

    setReformulationSettings();

#ifndef HAS_GAMS
    if(problemExtension == ".gms")
    {
        env->output->outputError(" SHOT has not been compiled with support for GAMS files.");
        return (false);
    }
#endif

#ifndef HAS_AMPL
    if(problemExtension == ".nl")
    {
        env->output->outputError(" SHOT has not been compiled with support for AMPL .nl files.");
        return (false);
    }
#endif

    try
    {
        if(env->output->isPhaseLogActive())
            env->output->outputPhase("Read problem " + fileName);

        if(problemExtension == ".osil" || problemExtension == ".xml")
        {
            env->report->outputModelingSystemReport(ES_ModelingSystem::OSiL, fileName);

            auto modelingSystem = std::make_shared<ModelingSystemOSiL>(env);
            ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

            if(modelingSystem->createProblem(problem, fileName) != E_ProblemCreationStatus::NormalCompletion)
            {
                return (false);
            }

            env->modelingSystem = modelingSystem;
            env->problem = problem;

            env->settings->updateSetting("Input.ModelingSystem", static_cast<int>(ES_ModelingSystem::OSiL));
        }

#ifdef HAS_AMPL
        if(problemExtension == ".nl")
        {
            env->report->outputModelingSystemReport(ES_ModelingSystem::AMPL, fileName);

            auto modelingSystem = std::make_shared<ModelingSystemAMPL>(env);
            ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

            if(modelingSystem->createProblem(problem, fileName) != E_ProblemCreationStatus::NormalCompletion)

            {
                return (false);
            }

            env->modelingSystem = modelingSystem;
            env->problem = problem;

            env->settings->updateSetting("Input.ModelingSystem", static_cast<int>(ES_ModelingSystem::AMPL));
        }
#endif

#ifdef HAS_GAMS
        if(problemExtension == ".gms")
        {
            env->report->outputModelingSystemReport(ES_ModelingSystem::GAMS, fileName);

            auto modelingSystem = std::make_shared<SHOT::ModelingSystemGAMS>(env);
            SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

            if(modelingSystem->createProblem(problem, fileName, E_GAMSInputSource::ProblemFile)
                != E_ProblemCreationStatus::NormalCompletion)
            {
                return (false);
            }

            env->modelingSystem = modelingSystem;
            env->problem = problem;

            env->settings->updateSetting("Input.ModelingSystem", static_cast<int>(ES_ModelingSystem::GAMS));
        }
#endif

        if(env->problem->name == "")
            env->problem->name = problemName.string();

        env->runRecord->setPhase(env, "problem read");
        getReferenceSolution(env)->initialize(env);

#ifdef SIMPLE_OUTPUT_CHARS
        env->output->outputInfo("- Presolve "
                                "------------------------------------------------------"
                                "------------------------------------------------------");
#else
        env->output->outputInfo("- Presolve "
                                "──────────────────────────────────────────────────────"
                                "─────────────────────────────────────────────────────╴");
#endif

        if(env->settings->getSetting<bool>("Dual.MIP.CutOff.UseInitialValue")
            && std::abs(env->settings->getSetting<double>("Dual.MIP.CutOff.InitialValue")) < SHOT_DBL_MAX)
        {
            env->dualSolver->cutOffToUse = env->settings->getSetting<double>("Dual.MIP.CutOff.InitialValue");
            env->dualSolver->useCutOff = true;
            env->output->outputDebug(
                fmt::format("  Setting user defined cutoff value to {}.", env->dualSolver->cutOffToUse));
        }
        else
        {
            env->dualSolver->cutOffToUse = env->results->getPrimalBound();
        }

        if(!initializeStartingPoint())
            return (false);

        setConvexityBasedSettingsPrePresolve();
        createPresolvedProblem();

        env->isPresolved = true;
        isPresolvedWithHyperplaneCallback = env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection);
        PresolveStrategy(env, env->presolvedProblem, startingPoint).run();

        // The exception of a failed BoundTightening callback is passed on to the caller, as from solveProblem()
        env->callbacks->rethrowFailure();

        env->runRecord->setPhase(env, "presolved");

        setConvexityBasedSettingsPreReformulation();
        verifySettings();

        auto taskReformulateProblem = std::make_unique<TaskReformulateProblem>(env, startingPoint);
        taskReformulateProblem->run();

        env->callbacks->rethrowFailure();

        env->runRecord->setPhase(env, "reformulated");
        getReferenceSolution(env)->checkReformulatedProblem(env);

        if(env->problem->objectiveFunction->properties.isMinimize)
        {
            env->results->setDualBound(SHOT_DBL_MIN);

            if(!env->results->hasPrimalSolution())
                env->results->setPrimalBound(SHOT_DBL_MAX);
        }
        else
        {
            env->results->setDualBound(SHOT_DBL_MAX);

            if(!env->results->hasPrimalSolution())
                env->results->setPrimalBound(SHOT_DBL_MIN);
        }

        if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        {
            fs::filesystem::path problemFilename(env->settings->getSetting<std::string>("Output.Debug.Path"));
            problemFilename /= "originalproblem.txt";

            std::stringstream problemText;
            problemText << env->problem;

            Utilities::writeStringToFile(problemFilename.string(), problemText.str());
        }
    }
    catch(const std::exception& e)
    {
        env->runRecord->setException(e.what());

        if(env->callbacks->hasFailed())
            throw;

        env->output->outputError(fmt::format(" Error when reading problem from \"{0}\"", e.what()));

        return (false);
    }

    setConvexityBasedSettings();
    verifySettings();

    bool isStrategySelected = selectStrategy();

    // The time until solveProblem() is called, e.g., in another cell of a notebook, is not part of the solution time
    env->timing->stopTimer("Total");

    if(isStrategySelected)
    {
        env->runRecord->setPhase(env, "problem set");
        runGuard.succeed();
    }

    return (isStrategySelected);
}

bool Solver::setProblem(
    SHOT::ProblemPtr problem, SHOT::ProblemPtr reformulatedProblem, SHOT::ModelingSystemPtr modelingSystem)
{
    // When solveProblem() presolves the problem again, it is the same run
    if(!isPresolvingAgain)
        env->runRecord->beginRun(env);

    RunFailureGuard runGuard(env, !isPresolvingAgain);

    env->output->setPhaseLog("");
    env->output->setFlushLog(env->settings->getSetting<bool>("Output.Debug.FlushLog"));

    startingPoint.clear();

    // The problem that is presolved again keeps its results, e.g., the time of its bound tightening
    if(!isPresolvingAgain)
        clearEarlierProblem();

    // The presolved problem of an earlier problem is not shown for this one, also if it cannot be set
    env->presolvedProblem.reset();
    env->isPresolved = false;
    env->presolveSummary = PresolveSummary();

    // The solution time starts here for a problem built through the API, e.g. in Python, since the time since the
    // solver was created is spent in the caller's code, or waiting between the cells of a notebook, and would count
    // against the time limit. A caller that read the problem itself, as the GAMS entry point does, has timed that as
    // the problem initialization, which is kept in the solution time as when reading a problem file. When
    // solveProblem() presolves the problem again, it is the same run, which keeps its time.
    if(!isPresolvingAgain && env->timing->getElapsedTime("ProblemInitialization") == 0.0)
    {
        env->timing->restartTimer("Total");
        env->results->boundHistory.clear();
    }

    env->modelingSystem = modelingSystem;
    env->problem = problem;

    if(!problem->objectiveFunction)
    {
        env->output->outputError(" Problem has no objective function. The solver cannot proceed correctly.");
        return false;
    }

    if(problem->allVariables.size() == 0)
    {
        env->output->outputError(" Problem has no variables. The solver cannot proceed correctly.");
        return false;
    }

    env->settings->updateSetting("Input.ProblemName", problem->name);

    if(env->settings->getSetting<bool>("Output.Debug.Enable") && !initializeDebugMode())
        return (false);

    // A problem built through the API may not have been finalized, and its properties, e.g., the number of variables,
    // are only set when it is
    if(!problem->hasBeenFinalized())
        problem->finalize();

    env->runRecord->setPhase(env, "problem read");
    getReferenceSolution(env)->initialize(env);

    setReformulationSettings();

    // The cutoff the dual solver starts from, as in the overload reading the problem from a file. Without this
    // Dual.MIP.CutOff.InitialValue would silently have no effect on this path.
    if(env->settings->getSetting<bool>("Dual.MIP.CutOff.UseInitialValue")
        && std::abs(env->settings->getSetting<double>("Dual.MIP.CutOff.InitialValue")) < SHOT_DBL_MAX)
    {
        env->dualSolver->cutOffToUse = env->settings->getSetting<double>("Dual.MIP.CutOff.InitialValue");
        env->dualSolver->useCutOff = true;
        env->output->outputDebug(
            fmt::format("  Setting user defined cutoff value to {}.", env->dualSolver->cutOffToUse));
    }
    else
    {
        env->dualSolver->cutOffToUse = env->results->getPrimalBound();
    }

    // Presolve is performed here as well as in the overload that reads the problem from a file, so that a problem
    // provided directly through the API (e.g. from the Python interface or the GAMS entry point) is treated the same
    // way. Its steps are controlled by the Presolve settings like everywhere else.
    //
    // It is skipped when the caller supplies its own reformulated problem: no reformulation is performed in that
    // case either, and the nested solver created by NLPSolverSHOT -- which the initial outer approximation in the
    // presolve of the reformulated problem creates when Presolve.InitialPOA.Use is active -- passes its problem that
    // way, so it would otherwise recurse indefinitely.
    if(!initializeStartingPoint())
        return (false);

    // Without presolve, the problem given is also the presolved problem, so that the code paths stay the same
    env->presolvedProblem = env->problem;

    if(!reformulatedProblem)
    {
        setConvexityBasedSettingsPrePresolve();
        createPresolvedProblem();

        env->isPresolved = true;
        isPresolvedWithHyperplaneCallback = env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection);
        PresolveStrategy(env, env->presolvedProblem, startingPoint).run();

        // The exception of a failed BoundTightening callback is passed on to the caller, as from solveProblem()
        env->callbacks->rethrowFailure();

        env->runRecord->setPhase(env, "presolved");
    }

    setConvexityBasedSettingsPreReformulation();
    verifySettings();

    if(reformulatedProblem)
    {
        env->reformulatedProblem = reformulatedProblem;
        getReferenceSolution(env)->checkReformulatedProblem(env);
    }
    else
    {
        auto taskReformulateProblem = std::make_unique<TaskReformulateProblem>(env, startingPoint);
        taskReformulateProblem->run();

        env->callbacks->rethrowFailure();

        env->runRecord->setPhase(env, "reformulated");
        getReferenceSolution(env)->checkReformulatedProblem(env);
    }

    if(env->problem->objectiveFunction->properties.isMinimize)
    {
        env->results->setDualBound(SHOT_DBL_MIN);

        if(!env->results->hasPrimalSolution())
            env->results->setPrimalBound(SHOT_DBL_MAX);
    }
    else
    {
        env->results->setDualBound(SHOT_DBL_MAX);

        if(!env->results->hasPrimalSolution())
            env->results->setPrimalBound(SHOT_DBL_MIN);
    }

    // Written after the reformulation, as in the overload reading the problem from a file, so that the dumped
    // problem reflects the bound tightening performed above.
    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        fs::filesystem::path filename(env->settings->getSetting<std::string>("Output.Debug.Path"));
        filename /= "originalproblem.txt";

        std::stringstream problemText;
        problemText << env->problem;

        Utilities::writeStringToFile(filename.string(), problemText.str());
    }

    setConvexityBasedSettings();
    verifySettings();

    bool isStrategySelected = selectStrategy();

    // The time until solveProblem() is called, e.g., in another cell of a notebook, is not part of the solution time
    env->timing->stopTimer("Total");

    if(isStrategySelected)
    {
        env->runRecord->setPhase(env, "problem set");
        runGuard.succeed();
    }

    return (isStrategySelected);
}

// Called before the problem is read and bound tightening is performed, since these use the reformulation settings
void Solver::setReformulationSettings()
{
    // Resolve an unavailable backend before reading the model, without changing the numerical bound defaults
    // used by the reader and bound tightening. Full settings verification still runs after reading the model.
    setMIPSolverCompatibilitySettings();

    // Do not do convexifying reformulations if the problem is assumed to be convex
    if(env->settings->getSetting<bool>("Model.Convexity.AssumeConvex"))
    {
        env->settings->updateSetting("Model.Reformulation.Bilinear.IntegerFormulation",
            (int)ES_ReformulateBilinearInteger::No, E_SettingPriority::RecommendedInternal);

        env->settings->updateSetting("Model.Reformulation.Monomials.Formulation",
            (int)ES_ReformulationBinaryMonomials::None, E_SettingPriority::RecommendedInternal);
    }
}

bool Solver::setStartingPoint(const VectorDouble& point)
{
    for(size_t i = 0; i < point.size(); i++)
    {
        if(!std::isfinite(point[i]))
        {
            env->output->outputError(fmt::format(" The starting point has the value {} for variable {}.", point[i],
                env->problem ? env->problem->allVariables.at(i)->name : std::to_string(i)));
            return (false);
        }
    }

    // Kept for the next problem, whose size is not known yet
    if(!env->problem)
    {
        pendingStartingPoint = point;
        return (true);
    }

    if(point.size() > 0 && point.size() != static_cast<size_t>(env->problem->properties.numberOfVariables))
    {
        env->output->outputError(fmt::format(" The starting point has {} values, but the problem has {} variables.",
            point.size(), env->problem->properties.numberOfVariables));
        return (false);
    }

    startingPoint = point;
    return (true);
}

bool Solver::initializeStartingPoint()
{
    startingPoint.clear();

    if(!pendingStartingPoint.empty())
    {
        auto point = std::move(pendingStartingPoint);
        pendingStartingPoint.clear();
        return (setStartingPoint(point));
    }

    // The starting point in the model, e.g., the initial values in an AMPL .nl file or the levels of the variables
    // when SHOT is called from GAMS
    if(env->modelingSystem)
        setStartingPoint(env->modelingSystem->getStartingPoint());

    return (true);
}

void Solver::setMIPSolverCompatibilitySettings()
{
    auto solver = static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver"));
    auto capabilities = getMIPSolverCapabilities(solver);

    if(!capabilities)
    {
        env->output->outputWarning(" SHOT has not been compiled with support for selected MIP solver.");
#ifdef HAS_GUROBI
        solver = ES_MIPSolver::Gurobi;
#elif defined(HAS_CPLEX)
        solver = ES_MIPSolver::Cplex;
#elif defined(HAS_HIGHS)
        solver = ES_MIPSolver::Highs;
#elif defined(HAS_SCIP)
        solver = ES_MIPSolver::SCIP;
#elif defined(HAS_CBC)
        solver = ES_MIPSolver::Cbc;
#else
        throw Exception(" SHOT has not been compiled with support for any MIP solver.");
#endif
        // Availability must override an explicit user selection too.
        env->settings->updateSetting(
            "Dual.MIP.Solver", static_cast<int>(solver), E_SettingPriority::SolverCompatibility);
        capabilities = getMIPSolverCapabilities(solver);
    }

    // The solver may have been replaced before the problem was set, which clears the warnings
    if(env->settings->getSettingPriority("Dual.MIP.Solver") == E_SettingPriority::SolverCompatibility)
    {
        for(auto& [value, name] : env->settings->getEnumDescription("MIP.Solver", "Dual"))
        {
            if(value == static_cast<int>(solver))
                env->output->addReportedWarning(E_WarningType::MIPSolverReplaced, { name });
        }
    }

    if(!capabilities->singleTree)
        env->settings->updateSetting(
            "Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree), E_SettingPriority::SolverCompatibility);

    if(!capabilities->convexQuadraticObjective && !capabilities->nonconvexQuadraticObjective
        && !capabilities->convexQuadraticConstraints && !capabilities->nonconvexQuadraticConstraints)
        env->settings->updateSetting("Model.Reformulation.Quadratics.Strategy",
            static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear), E_SettingPriority::SolverCompatibility);
    else if(!capabilities->convexQuadraticConstraints && !capabilities->nonconvexQuadraticConstraints
        && env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy")
            > static_cast<int>(ES_QuadraticProblemStrategy::QuadraticObjective))
        env->settings->updateSetting("Model.Reformulation.Quadratics.Strategy",
            static_cast<int>(ES_QuadraticProblemStrategy::QuadraticObjective), E_SettingPriority::SolverCompatibility);
}

bool Solver::validateMIPFeatures(ProblemPtr problem)
{
    auto solver = static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver"));
    auto capabilities = getMIPSolverCapabilities(solver);

    if(!capabilities)
        return false;

    auto feature = getUnsupportedMIPFeature(*capabilities, *problem);

    if(!feature)
        return true;

    auto solverNames = env->settings->getEnumDescription("MIP.Solver", "Dual");
    std::string alternatives;

    for(int i = 0; i < static_cast<int>(ES_MIPSolver::NotUsed); i++)
    {
        auto otherCapabilities = getMIPSolverCapabilities(static_cast<ES_MIPSolver>(i));

        if(i == static_cast<int>(solver) || !otherCapabilities
            || getUnsupportedMIPFeature(*otherCapabilities, *problem))
            continue;

        alternatives += (alternatives.empty() ? "" : ", ") + solverNames.at(i).second;
    }

    env->output->outputError(fmt::format(" The selected MIP solver ({}) does not support {}.{}",
        solverNames.at(static_cast<int>(solver)).second, *feature,
        alternatives.empty() ? "" : fmt::format(" These MIP solvers do: {} (Dual.MIP.Solver).", alternatives)));

    return false;
}

bool Solver::selectStrategy()
{
    try
    {
        auto solver = static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver"));
        auto capabilities = getMIPSolverCapabilities(solver);

        if(!capabilities || !validateMIPFeatures(env->reformulatedProblem))
            return false;

        auto quadraticStrategy = static_cast<ES_QuadraticProblemStrategy>(
            env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"));
        bool useQuadraticConstraints
            = (quadraticStrategy >= ES_QuadraticProblemStrategy::ConvexQuadraticallyConstrained);
        bool useQuadraticObjective
            = (useQuadraticConstraints || quadraticStrategy == ES_QuadraticProblemStrategy::QuadraticObjective);

        // Select from the model we actually solve: quadratic terms can disappear during linearization.
        const auto& properties = env->reformulatedProblem->properties;
        bool isConvex = properties.convexity == E_ProblemConvexity::Convex;
        bool canSolveQuadraticDirectly = supportsQuadraticModel(*capabilities, *env->reformulatedProblem);

        if(properties.isMILPProblem && !env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection))
        {
            env->settings->updateSetting(
                "Output.Console.DualSolver.Show", true, E_SettingPriority::RecommendedInternal);
            env->output->outputDebug(" Using direct MILP solution strategy.");
            solutionStrategy = std::make_unique<SolutionStrategyMIQCQP>(env);
            env->results->usedSolutionStrategy = E_SolutionStrategy::MILP;
        }
        else if(canSolveQuadraticDirectly && (useQuadraticObjective || useQuadraticConstraints)
            && properties.isMIQPProblem)
        // MIQP problem
        {
            env->settings->updateSetting(
                "Output.Console.DualSolver.Show", true, E_SettingPriority::RecommendedInternal);
            env->output->outputDebug(" Using MIQP solution strategy.");
            solutionStrategy = std::make_unique<SolutionStrategyMIQCQP>(env);
            env->results->usedSolutionStrategy = E_SolutionStrategy::MIQP;
        }
        else if(canSolveQuadraticDirectly && (useQuadraticObjective || useQuadraticConstraints)
            && properties.isQPProblem)
        // QP problem
        {
            env->output->outputDebug(" Using QP solution strategy.");
            env->settings->updateSetting(
                "Output.Console.DualSolver.Show", true, E_SettingPriority::RecommendedInternal);
            solutionStrategy = std::make_unique<SolutionStrategyMIQCQP>(env);
            env->results->usedSolutionStrategy = E_SolutionStrategy::MIQP;
        }
        // MIQCQP problem
        else if(canSolveQuadraticDirectly && useQuadraticConstraints && properties.isMIQCQPProblem)
        {
            env->output->outputDebug(" Using MIQCQP solution strategy.");
            env->settings->updateSetting(
                "Output.Console.DualSolver.Show", true, E_SettingPriority::RecommendedInternal);
            solutionStrategy = std::make_unique<SolutionStrategyMIQCQP>(env);
            env->results->usedSolutionStrategy = E_SolutionStrategy::MIQCQP;
        }
        // QCQP problem
        else if(canSolveQuadraticDirectly && useQuadraticConstraints && properties.isQCQPProblem)
        {
            env->output->outputDebug(" Using QCQP solution strategy.");
            env->settings->updateSetting(
                "Output.Console.DualSolver.Show", true, E_SettingPriority::RecommendedInternal);
            solutionStrategy = std::make_unique<SolutionStrategyMIQCQP>(env);
            env->results->usedSolutionStrategy = E_SolutionStrategy::MIQCQP;
        }
        // Continuous linear and convex nonlinear problems use the continuous strategy.
        else if(isConvex && (properties.isLPProblem || properties.isNLPProblem))
        {
            env->output->outputDebug(" Using continuous solution strategy.");
            solutionStrategy = std::make_unique<SolutionStrategyNLP>(env);
            env->results->usedSolutionStrategy = E_SolutionStrategy::NLP;
        }
        else
        {
            if(!properties.isDiscrete)
            {
                env->output->outputDebug(" Using continuous solution strategy.");
                solutionStrategy = std::make_unique<SolutionStrategyNLP>(env);
                env->results->usedSolutionStrategy = E_SolutionStrategy::NLP;
            }
            else
            {
                switch(static_cast<ES_TreeStrategy>(env->settings->getSetting<int>("Dual.TreeStrategy")))
                {
                case(ES_TreeStrategy::SingleTree):
                    env->output->outputDebug(" Using single-tree solution strategy.");
                    solutionStrategy = std::make_unique<SolutionStrategySingleTree>(env);
                    env->results->usedSolutionStrategy = E_SolutionStrategy::SingleTree;
                    env->dualSolver->isSingleTree = true;
                    break;
                case(ES_TreeStrategy::MultiTree):
                    env->output->outputDebug(" Using multi-tree solution strategy.");
                    solutionStrategy = std::make_unique<SolutionStrategyMultiTree>(env);
                    env->results->usedSolutionStrategy = E_SolutionStrategy::MultiTree;
                    break;
                default:
                    break;
                }
            }
        }

        isProblemInitialized = true;
    }
    catch(Exception& e)
    {
        env->output->outputCritical(e.what());
        return (false);
    }

    return (true);
}

bool Solver::solveProblem()
{
    // No strategy exists if setProblem() failed or was not called, e.g. when the MIP solver does not support the
    // problem
    if(solutionStrategy == nullptr)
    {
        env->output->outputCritical(" Cannot solve the problem since it has not been set successfully.");
        return (false);
    }

    // A problem that is solved again is a new run
    if(!env->runRecord->isRunning())
        env->runRecord->beginRun(env);

    RunFailureGuard runGuard(env, true);

    // Paused at the end of setProblem(), and again when this function is left
    env->timing->startTimer("Total");
    TotalTimerPause totalTimerPause(env->timing);

    // Verify settings in case they were changed after setProblem() was called
    verifySettings();

    // A HyperplaneSelection callback registered after setProblem() adds constraints that presolve did not know of, so
    // its fixings by monotonicity and its substitutions may not hold for them. The problem is then presolved again.
    if(env->isPresolved && !isPresolvedWithHyperplaneCallback
        && env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection)
        && (env->presolvedProblem->hasNonGlobalBounds() || env->presolvedProblem->hasEliminatedVariables()))
    {
        env->output->outputInfo(
            " The problem is presolved again, since a hyperplane selection callback was registered after it was set.");

        env->tasks->clearTasks();
        env->dualSolver->isSingleTree = false;
        pendingStartingPoint = startingPoint;

        isPresolvingAgain = true;
        bool isSet = setProblem(env->problem, nullptr, env->modelingSystem);
        isPresolvingAgain = false;

        // setProblem() pauses the timer at its end
        env->timing->startTimer("Total");

        if(!isSet)
            return (false);
    }

    // The references of the primal and dual integrals can be set after setProblem(), and the integrals of the bounds
    // recorded since then are computed again with them
    env->results->setBoundHistoryReferences();

    // Cut callbacks can be registered or removed after setProblem(). They need a tree strategy to add their
    // restrictions during the search, whereas a complete MILP can be solved directly without them.
    bool useDirectMILP = !env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection);

    if(env->reformulatedProblem->properties.isMILPProblem
        && (env->results->usedSolutionStrategy == E_SolutionStrategy::MILP) != useDirectMILP)
    {
        env->tasks->clearTasks();
        env->dualSolver->isSingleTree = false;

        if(!selectStrategy())
            return false;
    }

    // The debug mode can also be enabled, or its directory changed, after setProblem() was called
    if(!env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        env->output->setPhaseLog("");
        env->runRecord->setDebugDirectory(env, "", "");

        initializedDebugPath.clear();
    }
    else if(initializedDebugPath.empty()
        || initializedDebugPath != env->settings->getSetting<std::string>("Output.Debug.Path")
        || !fs::filesystem::exists(initializedDebugPath))
    {
        if(!initializeDebugMode())
            return (false);
    }

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        fs::filesystem::path filename(env->settings->getSetting<std::string>("Output.Debug.Path"));
        filename /= "usedsettings.opt";

        auto usedSettings = env->settings->getSettingsAsString(false, false);

        Utilities::writeStringToFile(filename.string(), usedSettings);
    }

    env->runRecord->setPhase(env, "solving");

    // Callbacks cannot be registered or removed while the problem is solved
    struct SolvingGuard
    {
        bool& isSolving;
        SolvingGuard(bool& flag) : isSolving(flag) { isSolving = true; }
        ~SolvingGuard() { isSolving = false; }
    } solvingGuard(isSolving);

    // Bound tightening in setProblem() can show that the problem is infeasible
    if(env->results->isInfeasibilityProven)
    {
        env->output->outputInfo(" The problem is not solved, since it has been shown to be infeasible.");
        isProblemSolved = true;
    }
    else
    {
        // Added here rather than in setStartingPoint(), so that the point can be replaced until the problem is
        // solved. A feasible point is the first primal solution and the MIP start of the dual problems
        if(!startingPoint.empty())
        {
            env->primalSolver->addPrimalSolutionCandidate(
                startingPoint, E_PrimalSolutionSource::ExternalPrimalSolution, 0);
        }

        try
        {
            isProblemSolved = solutionStrategy->solveProblem();
        }
        catch(const std::exception& e)
        {
            env->runRecord->setException(e.what());
            throw;
        }

        env->results->useAccuratePrimalSolution();
        checkMaximumVariableBounds();
    }

    // A failed callback overrides the reason SHOT terminated for, and its exception is passed on to the caller
    if(env->callbacks->hasFailed())
    {
        isProblemSolved = false;
        env->results->terminationReason = E_TerminationReason::Error;
        env->results->terminationReasonDescription
            = "Terminated since a callback failed: " + env->callbacks->getFailureMessage();
    }

    // A reference solution that a stage has cut off stops SHOT with an error, if so set
    if(auto reference = getReferenceSolution(env))
    {
        if(reference->isStopped())
        {
            isProblemSolved = false;
            env->results->terminationReason = E_TerminationReason::Error;
            env->results->terminationReasonDescription = "Terminated since the " + reference->getStopReason();
        }
        else
        {
            reference->checkTermination(env);
        }
    }

    // The solution time continues while the results are written below, but the primal-dual integral ends here
    env->results->boundHistory.finish(env->timing->getElapsedTime("Total"));
    writeBoundHistory();
    writeSolveTrace();
    writeSolutionPoint();

    this->finalizeSolution();

    env->runRecord->finishRun(env, "finished", env->results->terminationReasonDescription);
    runGuard.succeed();

    env->callbacks->rethrowFailure();

    return (isProblemSolved);
}

int Solver::registerCallback(E_CallbackLocation locations, CallbackFunction callback)
{
    if(isSolving)
        throw std::logic_error("Callbacks cannot be registered while the problem is solved.");

    return (env->callbacks->add(locations, std::move(callback)));
}

bool Solver::removeCallback(int handle)
{
    if(isSolving)
        throw std::logic_error("Callbacks cannot be removed while the problem is solved.");

    return (env->callbacks->remove(handle));
}

void Solver::checkMaximumVariableBounds()
{
    if(!env->results->hasPrimalSolution())
        return;

    double minLBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double maxUBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");
    double minLBInt = env->settings->getSetting<double>("Model.Variables.Integer.MinimumLowerBound");
    double maxUBInt = env->settings->getSetting<double>("Model.Variables.Integer.MaximumUpperBound");

    if(minLBInt == 0)
        minLBInt = -maxUBInt; // In case a min lower bound of zero is used, we do not want to give false warnings

    VectorString names;

    auto addVariablesAtBounds = [&](const Variables& variables, double lowerBound, double upperBound)
    {
        for(auto& V : variables)
        {
            double value = env->results->primalSolution.at(V->getIndex());

            if(value == lowerBound || value == upperBound)
                names.push_back(V->name);
        }
    };

    addVariablesAtBounds(env->problem->realVariables, minLBCont, maxUBCont);
    addVariablesAtBounds(env->problem->integerVariables, minLBInt, maxUBInt);

    if(!names.empty())
        env->output->addReportedWarning(E_WarningType::VariablesAtMaximumBounds, names);
}

void Solver::writeBoundHistory()
{
    VectorString fileNames;

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        fs::filesystem::path debugFile(env->settings->getSetting<std::string>("Output.Debug.Path"));
        debugFile /= "bounds.csv";
        fileNames.push_back(debugFile.string());
    }

    if(auto path = env->settings->getSetting<std::string>("Output.BoundHistory.Path"); !path.empty())
        fileNames.push_back(path);

    if(fileNames.empty())
        return;

    std::string csv = env->results->getBoundHistoryCSV();

    for(auto& F : fileNames)
    {
        if(!Utilities::writeStringToFile(F, csv))
            env->output->outputWarning(fmt::format(" Could not write the bound history to {}.", F));
    }
}

void Solver::writeSolveTrace()
{
    auto path = env->settings->getSetting<std::string>("Output.SolveTrace.Path");

    if(path.empty())
        return;

    std::string trace
        = env->results->getSolveTrace(path, env->settings->getSetting<double>("Output.SolveTrace.TimeFrequency"));

    if(!Utilities::writeStringToFile(path, trace))
        env->output->outputWarning(fmt::format(" Could not write the solve trace to {}.", path));
}

void Solver::writeSolutionPoint()
{
    VectorString fileNames;

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
    {
        fs::filesystem::path debugFile(env->settings->getSetting<std::string>("Output.Debug.Path"));
        debugFile /= "solution.txt";
        fileNames.push_back(debugFile.string());
    }

    if(auto path = env->settings->getSetting<std::string>("Output.SolutionPoint.Path"); !path.empty())
        fileNames.push_back(path);

    if(fileNames.empty())
        return;

    std::string text = env->results->getSolutionPointText();

    for(auto& F : fileNames)
    {
        if(!Utilities::writeStringToFile(F, text))
            env->output->outputWarning(fmt::format(" Could not write the primal solution to {}.", F));
    }
}

void Solver::finalizeSolution()
{
    if(env->modelingSystem)
        env->modelingSystem->finalizeSolution();
}

void Solver::outputSolverHeader() { env->report->outputSolverHeader(); }
void Solver::outputOptionsReport() { env->report->outputOptionsReport(); }
void Solver::outputProblemInstanceReport() { env->report->outputProblemInstanceReport(); }
void Solver::outputSolutionReport() { env->report->outputSolutionReport(); }

std::string Solver::getResultsOSrL() { return (env->results->getResultsOSrL()); }

std::string Solver::getOptionsOSoL()
{
    if(!env->settings->settingsInitialized)
        initializeSettings();

    return (env->settings->getSettingsAsOSoL());
}

std::string Solver::getOptions()
{
    if(!env->settings->settingsInitialized)
        initializeSettings();

    return (env->settings->getSettingsAsString(false, false));
}

std::string Solver::getResultsTrace() { return (env->results->getResultsTrace()); }

std::string Solver::getResultsSol() { return (env->results->getResultsSol()); }

bool Solver::initializeDebugMode()
{
    auto debugPath = env->settings->getSetting<std::string>("Output.Debug.Path");
    std::string archivePath;
    env->output->setPhaseLog("");

    try
    {
        if(debugPath.empty())
        {
            debugPath = Utilities::createTemporaryDirectory("SHOT_debug_");

            if(debugPath.empty())
            {
                env->output->outputError(" Could not create debug directory.");
                return false;
            }

            env->settings->updateSetting("Output.Debug.Path", debugPath);
        }
        else
        {
            fs::filesystem::path debugDir(debugPath);

            if(env->settings->getSetting<bool>("Output.Debug.RotateDirectory")
                && fs::filesystem::is_directory(debugDir))
            {
                auto directory = fs::filesystem::absolute(debugDir);

                while(directory.has_relative_path() && (!directory.has_filename() || directory.filename() == "."))
                    directory = directory.parent_path();

                if(directory.filename() == "..")
                    directory = fs::filesystem::canonical(directory);

                // Rotation moves the whole directory, so it must not hold the working directory or files SHOT uses
                std::vector<std::pair<std::string, std::string>> usedPaths {
                    { "the working directory", fs::filesystem::current_path().string() },
                    { "the problem file", env->settings->getSetting<std::string>("Input.ProblemFile") },
                    { "the point file", env->pointEvaluationFile }, { "the log file", env->output->getLogFile() }
                };

                for(auto& [description, usedPath] : usedPaths)
                {
                    if(!usedPath.empty() && isInDirectory(usedPath, directory))
                    {
                        env->output->outputError(fmt::format(" Output.Debug.RotateDirectory would move {} {}, since "
                                                             "it is in the debug directory {}. Choose another debug "
                                                             "directory.",
                            description, usedPath, directory.string()));
                        return false;
                    }
                }

                auto archive = archiveDebugDirectory(directory);
                archivePath = archive.string();
                debugPath = directory.string();
                env->settings->updateSetting<std::string>(
                    "Output.Debug.Path", debugPath, env->settings->getSettingPriority("Output.Debug.Path"));
                env->output->outputInfo(fmt::format(" Previous debug directory archived at {}.", archive.string()));
            }
            else
            {
                fs::filesystem::create_directories(debugDir);
            }
        }

        fs::filesystem::path debugDir(debugPath);
        fs::filesystem::path source(env->settings->getSetting<std::string>("Input.ProblemFile"));
        fs::filesystem::path pointFile(env->pointEvaluationFile);

        auto isInputFile = [&](const fs::filesystem::path& path)
        {
            if(!fs::filesystem::exists(path))
                return false;

            return (!source.empty() && fs::filesystem::exists(source) && fs::filesystem::equivalent(source, path))
                || (!pointFile.empty() && fs::filesystem::exists(pointFile)
                    && fs::filesystem::equivalent(pointFile, path));
        };

        if(!source.empty())
        {
            auto destination = debugDir / source.filename();

            // The copy is only for reference, so a failure to make it does not stop SHOT
            try
            {
                if(!isInputFile(destination))
                    fs::filesystem::copy_file(source, destination, fs::filesystem::copy_options::overwrite_existing);
            }
            catch(const fs::filesystem::filesystem_error& e)
            {
                env->output->outputError(
                    fmt::format(" Error when copying problem file to debug directory: {}", e.what()));
            }
        }

        auto phaseLog = debugDir / "phases.log";

        if(!isInputFile(phaseLog))
            env->output->setPhaseLog(phaseLog.string());

        initializedDebugPath = debugPath;
        env->output->outputInfo(fmt::format(" Debug directory: {}", initializedDebugPath));
        env->runRecord->setDebugDirectory(env, initializedDebugPath, archivePath);
        return true;
    }
    catch(const fs::filesystem::filesystem_error& e)
    {
        env->output->outputError(fmt::format(" Could not initialize the debug directory: {}", e.what()));
        return false;
    }
}

void Solver::verifySettings()
{
    env->output->setFlushLog(env->settings->getSetting<bool>("Output.Debug.FlushLog"));
    env->output->setLogLevels(static_cast<E_LogLevel>(env->settings->getSetting<int>("Output.Console.LogLevel")),
        static_cast<E_LogLevel>(env->settings->getSetting<int>("Output.File.LogLevel")));

    // The settings of all backends are defined in every build, so that options files work with all builds, but they
    // only have an effect if SHOT has been compiled with the backend
    std::vector<std::pair<std::string, std::string>> unavailableSettingGroups;
#ifndef HAS_CPLEX
    unavailableSettingGroups.emplace_back("Subsolver.Cplex", "CPLEX");
#endif
#ifndef HAS_GUROBI
    unavailableSettingGroups.emplace_back("Subsolver.Gurobi", "Gurobi");
#endif
#ifndef HAS_CBC
    unavailableSettingGroups.emplace_back("Subsolver.Cbc", "Cbc");
#endif
#ifndef HAS_HIGHS
    unavailableSettingGroups.emplace_back("Subsolver.Highs", "HiGHS");
#endif
#ifndef HAS_SCIP
    unavailableSettingGroups.emplace_back("Subsolver.SCIP", "SCIP");
#endif
#ifndef HAS_CONOPT
    unavailableSettingGroups.emplace_back("Subsolver.Conopt", "CONOPT");
#endif
#ifndef HAS_IPOPT
    unavailableSettingGroups.emplace_back("Subsolver.Ipopt", "Ipopt");
#endif
#ifndef HAS_UNO
    unavailableSettingGroups.emplace_back("Subsolver.Uno", "Uno");
#endif
#ifndef HAS_GAMS
    unavailableSettingGroups.emplace_back("Subsolver.GAMS", "GAMS");
    unavailableSettingGroups.emplace_back("ModelingSystem.GAMS", "GAMS");
#endif

    for(auto type : { E_SettingType::String, E_SettingType::Integer, E_SettingType::Double, E_SettingType::Enum,
            E_SettingType::Boolean })
    {
        for(auto& name : env->settings->getSettingIdentifiers(type))
        {
            // Only settings given by the user with another value than the default, since an options file written by
            // SHOT contains all settings with their default values
            if(env->settings->getSettingPriority(name) < E_SettingPriority::OptionsFile)
                continue;

            bool isDefaultValue;

            if(type == E_SettingType::String)
                isDefaultValue = env->settings->getSetting<std::string>(name)
                    == env->settings->getSettingAtPriority<std::string>(name, E_SettingPriority::Default);
            else if(type == E_SettingType::Double)
                isDefaultValue = env->settings->getSetting<double>(name)
                    == env->settings->getSettingAtPriority<double>(name, E_SettingPriority::Default);
            else if(type == E_SettingType::Boolean)
                isDefaultValue = env->settings->getSetting<bool>(name)
                    == env->settings->getSettingAtPriority<bool>(name, E_SettingPriority::Default);
            else
                isDefaultValue = env->settings->getSetting<int>(name)
                    == env->settings->getSettingAtPriority<int>(name, E_SettingPriority::Default);

            if(isDefaultValue)
                continue;

            for(auto& [group, backend] : unavailableSettingGroups)
            {
                if(name.rfind(group + ".", 0) != 0)
                    continue;

                env->output->addReportedWarning(E_WarningType::SettingsIgnored, { name });

                if(warnedUnavailableSettingGroups.insert(group).second)
                {
                    env->output->outputWarning(fmt::format(
                        " The settings in {} are ignored, since SHOT has not been compiled with {}.", group, backend));
                }
            }
        }
    }

    // Checking for errors in NLP solver selection

    // The GAMS NLP solvers can only be used for problems from GAMS. The settings can be verified before the problem is
    // read, e.g. from an options file, and the modeling system is then not known yet.
#ifdef HAS_GAMS
    bool isNonGAMSProblem = env->problem
        && env->settings->getSetting<int>("Input.ModelingSystem") != static_cast<int>(ES_ModelingSystem::GAMS);
#endif

    // Returns why the NLP solver cannot be used, or an empty string if it can
    auto getReasonNLPSolverUnavailable = [&](ES_PrimalNLPSolver solver) -> std::string
    {
        switch(solver)
        {
        case ES_PrimalNLPSolver::Ipopt:
#ifdef HAS_IPOPT
            return ("");
#else
            return ("SHOT has not been compiled with support for the Ipopt NLP solver");
#endif
        case ES_PrimalNLPSolver::Conopt:
#ifdef HAS_CONOPT
            return ("");
#else
            return ("SHOT has not been compiled with support for CONOPT");
#endif
        case ES_PrimalNLPSolver::GAMS:
#ifdef HAS_GAMS
            return (isNonGAMSProblem ? "the GAMS NLP solvers cannot be used for problems not originating from GAMS "
                                       "(OSiL, nl, or API-built problems)"
                                     : "");
#else
            return ("SHOT has not been compiled with support for GAMS NLP solvers");
#endif
        case ES_PrimalNLPSolver::Uno:
#ifdef HAS_UNO
            return ("");
#else
            return ("SHOT has not been compiled with support for the Uno NLP solver");
#endif
        case ES_PrimalNLPSolver::SHOT:
            return ("");
        default:
            return ("the NLP solver is not valid");
        }
    };

    auto NLPSolver = static_cast<ES_PrimalNLPSolver>(env->settings->getSetting<int>("Primal.FixedInteger.Solver"));

    if(auto reason = getReasonNLPSolverUnavailable(NLPSolver); !reason.empty())
    {
        // The default solver, Ipopt, is replaced without a warning if it is not available
        bool isChosenByUser
            = env->settings->getSettingPriority("Primal.FixedInteger.Solver") > E_SettingPriority::Default;

        for(auto alternative : { ES_PrimalNLPSolver::Ipopt, ES_PrimalNLPSolver::Conopt, ES_PrimalNLPSolver::GAMS,
                ES_PrimalNLPSolver::Uno, ES_PrimalNLPSolver::SHOT })
        {
            if(!getReasonNLPSolverUnavailable(alternative).empty())
                continue;

            env->settings->updateSetting(
                "Primal.FixedInteger.Solver", static_cast<int>(alternative), E_SettingPriority::SolverCompatibility);

            std::map<ES_PrimalNLPSolver, std::string> names = { { ES_PrimalNLPSolver::Ipopt, "Ipopt" },
                { ES_PrimalNLPSolver::Conopt, "CONOPT" }, { ES_PrimalNLPSolver::GAMS, "the GAMS NLP solvers" },
                { ES_PrimalNLPSolver::Uno, "Uno" }, { ES_PrimalNLPSolver::SHOT, "SHOT" } };

            auto message = fmt::format(
                " The selected NLP solver cannot be used since {}. Using {} instead.", reason, names[alternative]);

            if(isChosenByUser)
                env->output->outputWarning(message);
            else
                env->output->outputDebug(message);

            break;
        }
    }

#ifdef HAS_GAMS
    // This is checked after the NLP solver may have been replaced with a GAMS solver above
    if((static_cast<ES_PrimalNLPSolver>(env->settings->getSetting<int>("Primal.FixedInteger.Solver"))
           == ES_PrimalNLPSolver::GAMS)
        && (static_cast<ES_PrimalNLPProblemSource>(env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"))
            != ES_PrimalNLPProblemSource::OriginalProblem))
    {
        // The reformulated problem is the default, so the warning is only given if another problem has been selected
        if(env->settings->getSettingPriority("Primal.FixedInteger.SourceProblem") > E_SettingPriority::Default)
            env->output->outputWarning(" Cannot use GAMS NLP solvers when solving fixed NLP problems based on the "
                                       "reformulated or presolved model. Use Ipopt instead!");

        env->settings->updateSetting("Primal.FixedInteger.SourceProblem",
            static_cast<int>(ES_PrimalNLPProblemSource::OriginalProblem), E_SettingPriority::SolverCompatibility);
    }
#endif

    // Checking for errors in MIP solver selection

    setMIPSolverCompatibilitySettings();
    auto solver = static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver"));

    double unboundedVariableBound = getMIPSolverCapabilities(solver)->unboundedVariableBound;

    // Updating max bound setting for unbounded variables
    double minLB = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double maxUB = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");

    if(minLB < -unboundedVariableBound)
    {
        env->settings->updateSetting("Model.Variables.Continuous.MinimumLowerBound", -unboundedVariableBound,
            E_SettingPriority::RecommendedInternal);
    }

    if(maxUB > unboundedVariableBound)
    {
        env->settings->updateSetting("Model.Variables.Continuous.MaximumUpperBound", unboundedVariableBound,
            E_SettingPriority::RecommendedInternal);
    }

    // Set correct iteration detail output when showing dual solver output
    if(env->settings->getSetting<bool>("Output.Console.DualSolver.Show"))
        env->settings->updateSetting("Output.Console.Iteration.Detail",
            static_cast<int>(ES_IterationOutputDetail::Full), E_SettingPriority::RecommendedInternal);

    // Set correct iteration detail output when showing primal solver output
    if(env->settings->getSetting<bool>("Output.Console.PrimalSolver.Show"))
        env->settings->updateSetting("Output.Console.Iteration.Detail",
            static_cast<int>(ES_IterationOutputDetail::Full), E_SettingPriority::RecommendedInternal);
}

std::set<E_SettingCondition> Solver::getSettingConditions(ProblemPtr problem)
{
    std::set<E_SettingCondition> conditions;

    if(problem->properties.convexity != E_ProblemConvexity::Convex)
        conditions.insert(E_SettingCondition::Nonconvex);

    if(!problem->properties.isDiscrete)
        conditions.insert(E_SettingCondition::Continuous);

    switch(static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver")))
    {
    case ES_MIPSolver::Cplex:
        conditions.insert(E_SettingCondition::MIPSolverCplex);
        break;
    case ES_MIPSolver::Gurobi:
        conditions.insert(E_SettingCondition::MIPSolverGurobi);
        break;
    case ES_MIPSolver::Cbc:
        conditions.insert(E_SettingCondition::MIPSolverCbc);
        break;
    case ES_MIPSolver::Highs:
        conditions.insert(E_SettingCondition::MIPSolverHighs);
        break;
    case ES_MIPSolver::SCIP:
        conditions.insert(E_SettingCondition::MIPSolverSCIP);
        break;
    default:
        break;
    }

    if(isSolvedByMIPSolver(problem))
        conditions.insert(E_SettingCondition::SolvedByMIPSolver);

    return (conditions);
}

bool Solver::isSolvedByMIPSolver(ProblemPtr problem)
{
    const auto& properties = problem->properties;

    if(properties.isLPProblem || properties.isMILPProblem)
        return (!env->callbacks->isActive(E_CallbackLocation::HyperplaneSelection));

    if(!(properties.isQPProblem || properties.isMIQPProblem || properties.isQCQPProblem || properties.isMIQCQPProblem))
        return (false);

    auto capabilities
        = getMIPSolverCapabilities(static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver")));

    if(!capabilities)
        return (false);

    // The quadratic strategy decides which quadratic functions are kept. Its default is not used, since the recommended
    // value, set before the reformulation, keeps the quadratic functions that the MIP solver supports.
    if(env->settings->getSettingPriority("Model.Reformulation.Quadratics.Strategy") > E_SettingPriority::Default)
    {
        auto quadraticStrategy = static_cast<ES_QuadraticProblemStrategy>(
            env->settings->getSetting<int>("Model.Reformulation.Quadratics.Strategy"));

        if(quadraticStrategy == ES_QuadraticProblemStrategy::Nonlinear)
            return (false);

        if(quadraticStrategy < ES_QuadraticProblemStrategy::ConvexQuadraticallyConstrained)
        {
            capabilities->convexQuadraticConstraints = false;
            capabilities->nonconvexQuadraticConstraints = false;
        }
        else if(quadraticStrategy < ES_QuadraticProblemStrategy::NonconvexQuadraticallyConstrained)
        {
            capabilities->nonconvexQuadraticConstraints = false;
        }
    }

    // A quadratic objective made an epigraph is a quadratic constraint, which the MIP solver has to support as such
    if(env->settings->getSetting<int>("Model.Reformulation.ObjectiveFunction.EpigraphStrategy")
        == static_cast<int>(ES_ObjectiveEpigraphStrategy::EpigraphConstraint))
    {
        capabilities->convexQuadraticObjective = capabilities->convexQuadraticConstraints;
        capabilities->nonconvexQuadraticObjective = capabilities->nonconvexQuadraticConstraints;
        capabilities->nonconvexObjectiveExcludesQuadraticConstraints = false;
    }

    return (supportsQuadraticModel(*capabilities, *problem));
}

void Solver::createPresolvedProblem()
{
    // Presolve changes a copy, so that the problem given by the user keeps all its constraints, also when the MIP
    // solver solves the problem directly

    // Read before the timer starts, so that all the time it runs is in the time of the copy
    double startTime = env->timing->getElapsedTime("Presolve");
    ScopedTimer presolveTimer(env->timing, "Presolve");

    if(!env->pointEvaluationFile.empty())
    {
        env->originalVariableBounds.clear();
        env->originalVariableBounds.reserve(env->problem->allVariables.size());

        for(auto& V : env->problem->allVariables)
            env->originalVariableBounds.emplace_back(
                V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : V->lowerBound,
                V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : V->upperBound);
    }

    env->presolvedProblem = env->problem->createPresolveCopy();

    presolveTimer.stop();
    env->presolveSummary.copyTime = env->timing->getElapsedTime("Presolve") - startTime;
    env->output->outputDebug(
        fmt::format("  The presolved problem was copied in {:.3f} s.", env->presolveSummary.copyTime));
}

void Solver::setConvexityBasedSettingsPrePresolve()
{
    // The presolve settings use the original problem, since presolve is performed before the reformulation
    if(env->settings->getSetting<bool>("Strategy.UseRecommendedSettings"))
        env->settings->applyConditionalValues(
            getSettingConditions(env->problem), E_SettingPriority::RecommendedInternal, "Presolve", true);
}

void Solver::setConvexityBasedSettingsPreReformulation()
{
    // The reformulation settings use the presolved problem, since it is the one that is reformulated
    if(env->settings->getSetting<bool>("Strategy.UseRecommendedSettings"))
        env->settings->applyConditionalValues(getSettingConditions(env->presolvedProblem),
            E_SettingPriority::RecommendedInternal, "Model.Reformulation", true);
}

void Solver::setConvexityBasedSettings()
{
    // Nonconvex problems are always solved with the multi-tree strategy
    if(env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex)
    {
        if(env->settings->getSetting<int>("Dual.TreeStrategy") == static_cast<int>(ES_TreeStrategy::SingleTree)
            && env->settings->getSettingPriority("Dual.TreeStrategy") > E_SettingPriority::Default)
        {
            env->output->outputWarning(
                " The problem is nonconvex, so the multi-tree strategy is used instead of the single-tree strategy.");
            env->output->addReportedWarning(E_WarningType::TreeStrategyReplaced);
        }

        env->settings->updateSetting(
            "Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree), E_SettingPriority::SolverCompatibility);
    }

    if(env->settings->getSetting<bool>("Strategy.UseRecommendedSettings"))
    {
        // The other settings use the reformulated problem, so that a problem that the reformulation makes convex keeps
        // the defaults for convex problems
        env->settings->applyConditionalValues(getSettingConditions(env->reformulatedProblem),
            E_SettingPriority::RecommendedInternal, "Model.Reformulation", false);

        if(env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex)
        {
#ifdef HAS_CPLEX

            if(static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver")) == ES_MIPSolver::Cplex)
            {
                if(env->reformulatedProblem->objectiveFunction->properties.classification
                        == E_ObjectiveFunctionClassification::Quadratic
                    || env->reformulatedProblem->properties.numberOfQuadraticConstraints > 0)
                    env->settings->updateSetting(
                        "Subsolver.Cplex.OptimalityTarget", 3, E_SettingPriority::RecommendedInternal);
            }

#endif
        }

        // When the reformulated problem is a MILP problem, e.g., when all nonlinear terms are products of binary
        // variables, the MIP solver has already solved the LP problem that remains with the discrete variables fixed.
        // Such an NLP problem can also be much larger than the original problem, since it contains the auxiliary
        // variables and the linearizations.
        if(env->reformulatedProblem->properties.isMILPProblem)
            env->settings->updateSetting("Primal.FixedInteger.Use", false, E_SettingPriority::RecommendedInternal);
    }
}

VectorString Solver::getSettingIdentifiers(E_SettingType type) { return (env->settings->getSettingIdentifiers(type)); }

void Solver::setNumberOfThreads(EnvironmentPtr env, int numberOfThreads, E_SettingPriority priority)
{
    env->settings->updateSetting("Dual.MIP.NumberOfThreads", numberOfThreads, priority);

    // Also for at most one thread, so that the last call sets the threads of the NLP problems too
    env->settings->updateSetting(
        "Primal.FixedInteger.NumberOfThreads", (numberOfThreads > 1) ? numberOfThreads : 1, priority);
}

double Solver::getCurrentDualBound() { return (env->results->getCurrentDualBound()); }

double Solver::getGlobalDualBound() { return (env->results->getGlobalDualBound()); }

double Solver::getPrimalBound() { return (env->results->getPrimalBound()); }

double Solver::getAbsoluteObjectiveGap() { return (env->results->getAbsoluteGlobalObjectiveGap()); }

double Solver::getRelativeObjectiveGap() { return (env->results->getRelativeGlobalObjectiveGap()); }

double Solver::getPrimalDualIntegral() { return (env->results->getPrimalDualIntegral()); }

double Solver::getAveragePrimalDualGap() { return (env->results->getAveragePrimalDualGap()); }

double Solver::getPrimalDualIntegralTime() { return (env->results->getPrimalDualIntegralTime()); }

std::optional<double> Solver::getPrimalIntegral() { return (env->results->getPrimalIntegral()); }

std::optional<double> Solver::getAveragePrimalGap() { return (env->results->getAveragePrimalGap()); }

std::optional<double> Solver::getDualIntegral() { return (env->results->getDualIntegral()); }

std::optional<double> Solver::getAverageDualGap() { return (env->results->getAverageDualGap()); }

std::vector<BoundHistoryEvent> Solver::getBoundHistory() { return (env->results->boundHistory.getEvents()); }

bool Solver::hasPrimalSolution() { return (isProblemSolved && env->results->hasPrimalSolution() ? true : false); }

PrimalSolution Solver::getPrimalSolution()
{
    if(hasPrimalSolution())
        return (env->results->primalSolutions[0]);

    throw NoPrimalSolutionException("Can not get primal solution since none has been found.");
}

std::vector<PrimalSolution> Solver::getPrimalSolutions() { return (env->results->primalSolutions); }

E_TerminationReason Solver::getTerminationReason() { return (env->results->terminationReason); }

E_ModelReturnStatus Solver::getModelReturnStatus() { return (env->results->getModelReturnStatus()); }

std::string Solver::getUserSpecifiedConvexityDescription()
{
    return (env->results->getUserSpecifiedConvexityDescription());
}

std::string Solver::getVersion()
{
    return (fmt::format("{}.{}.{}{}", SHOT_VERSION_MAJOR, SHOT_VERSION_MINOR, SHOT_VERSION_PATCH, SHOT_VERSION_SUFFIX));
}

std::vector<ES_ModelingSystem> Solver::getSupportedModelingSystems()
{
    std::vector<ES_ModelingSystem> systems;
    systems.push_back(ES_ModelingSystem::OSiL); // Always available
#ifdef HAS_GAMS
    systems.push_back(ES_ModelingSystem::GAMS);
#endif
#ifdef HAS_AMPL
    systems.push_back(ES_ModelingSystem::AMPL);
#endif
    return systems;
}

std::vector<ES_MIPSolver> Solver::getSupportedMIPSolvers()
{
    std::vector<ES_MIPSolver> solvers;
#ifdef HAS_CPLEX
    solvers.push_back(ES_MIPSolver::Cplex);
#endif
#ifdef HAS_GUROBI
    solvers.push_back(ES_MIPSolver::Gurobi);
#endif
#ifdef HAS_CBC
    solvers.push_back(ES_MIPSolver::Cbc);
#endif
#ifdef HAS_HIGHS
    solvers.push_back(ES_MIPSolver::Highs);
#endif
#ifdef HAS_SCIP
    solvers.push_back(ES_MIPSolver::SCIP);
#endif
    return solvers;
}

std::vector<ES_PrimalNLPSolver> Solver::getSupportedNLPSolvers()
{
    std::vector<ES_PrimalNLPSolver> solvers;
    solvers.push_back(ES_PrimalNLPSolver::SHOT); // Always available
#ifdef HAS_CONOPT
    solvers.push_back(ES_PrimalNLPSolver::Conopt);
#endif
#ifdef HAS_IPOPT
    solvers.push_back(ES_PrimalNLPSolver::Ipopt);
#endif
#ifdef HAS_GAMS
    solvers.push_back(ES_PrimalNLPSolver::GAMS);
#endif
#ifdef HAS_UNO
    solvers.push_back(ES_PrimalNLPSolver::Uno);
#endif
    return solvers;
}

bool Solver::hasModelingSystem(ES_ModelingSystem format)
{
    switch(format)
    {
    case ES_ModelingSystem::OSiL:
        return true; // Always available
    case ES_ModelingSystem::GAMS:
#ifdef HAS_GAMS
        return true;
#else
        return false;
#endif
    case ES_ModelingSystem::AMPL:
#ifdef HAS_AMPL
        return true;
#else
        return false;
#endif
    default:
        return false;
    }
}

bool Solver::hasMIPSolver(ES_MIPSolver solver) { return getMIPSolverCapabilities(solver).has_value(); }

bool Solver::hasNLPSolver(ES_PrimalNLPSolver solver)
{
    switch(solver)
    {
    case ES_PrimalNLPSolver::Conopt:
#ifdef HAS_CONOPT
        return true;
#else
        return false;
#endif
    case ES_PrimalNLPSolver::SHOT:
        return true; // Always available
    case ES_PrimalNLPSolver::Ipopt:
#ifdef HAS_IPOPT
        return true;
#else
        return false;
#endif
    case ES_PrimalNLPSolver::GAMS:
#ifdef HAS_GAMS
        return true;
#else
        return false;
#endif
    case ES_PrimalNLPSolver::Uno:
#ifdef HAS_UNO
        return true;
#else
        return false;
#endif
    default:
        return false;
    }
}

} // namespace SHOT
