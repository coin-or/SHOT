/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "RunRecord.h"

#include "../DualSolver.h"
#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolutionCheck.h"
#include "../Model/Problem.h"
#include "../Output.h"
#include "../Results.h"
#include "../Settings.h"
#include "../SolverVersions.h"
#include "../Utilities.h"
#include "SHOTConfig.h"
#include "SHOTGitHash.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <thread>

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif

#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

namespace SHOT
{

namespace
{
    nlohmann::ordered_json nullIfEmpty(const std::string& text)
    {
        if(text.empty())
            return (nullptr);

        return (text);
    }

    // A bound that is missing (NaN, SHOT_DBL_MAX or SHOT_DBL_MIN) is null, since JSON has no infinity
    nlohmann::ordered_json nullIfMissing(double value)
    {
        if(std::isnan(value) || std::abs(value) >= SHOT_DBL_MAX)
            return (nullptr);

        return (value);
    }

    // The final bounds of a run, or those so far while it runs, with the primal-dual integral up to the end of the run
    // or up to now, the time of the first primal bound and the number of changes of the primal bound by the source of
    // the solution
    nlohmann::ordered_json getRunBounds(const EnvironmentPtr& env)
    {
        auto& results = env->results;
        auto& history = results->boundHistory;

        nlohmann::ordered_json firstPrimalTime = nullptr;
        auto primalChangesBySource = nlohmann::ordered_json::object();

        for(auto& E : history.getEvents())
        {
            if(firstPrimalTime.is_null() && !nullIfMissing(E.primalBound).is_null())
                firstPrimalTime = E.time;

            if(E.primalSource)
            {
                auto name = BoundHistory::getPrimalSourceName(*E.primalSource);
                primalChangesBySource[name] = primalChangesBySource.value(name, 0) + 1;
            }
        }

        // The time is read once, so that the integral and the average gap are at the same time while the run goes on
        double integralTime = results->getPrimalDualIntegralTime();
        double integral = history.getPrimalDualIntegral(integralTime);
        double averageGap = integralTime > 0.0 ? std::min(1.0, integral / integralTime) : history.getCurrentGap();

        return { { "primal", nullIfMissing(results->currentPrimalBound) },
            { "global_dual", nullIfMissing(results->globalDualBound) },
            { "current_dual", nullIfMissing(results->currentDualBound) }, { "primal_dual_integral", integral },
            { "average_primal_dual_gap", averageGap }, { "integral_time", integralTime },
            { "integral_is_reliable", !results->hasPrimalBoundPassedGlobalDualBound },
            { "changes", history.getEvents().size() }, { "first_primal_time", firstPrimalTime },
            { "primal_changes_by_source", primalChangesBySource } };
    }

    // The value of an environment variable, or null if it is not set
    nlohmann::ordered_json getEnvironmentVariable(const char* name)
    {
#ifdef _WIN32
        char* value = nullptr;
        size_t length = 0;

        if(_dupenv_s(&value, &length, name) != 0 || value == nullptr)
            return (nullptr);

        std::string text(value);
        free(value);
        return (text);
#else
        auto value = std::getenv(name);

        if(value == nullptr)
            return (nullptr);

        return (std::string(value));
#endif
    }

    int getProcessId()
    {
#ifdef _WIN32
        return (_getpid());
#else
        return (static_cast<int>(getpid()));
#endif
    }

    // The 64-bit FNV-1a hash of a file, which identifies the file and is not meant to be secure
    std::string hashFile(const std::string& filename)
    {
        std::ifstream file(filename, std::ios::binary);

        if(!file)
            return ("");

        std::uint64_t hash = 14695981039346656037ULL;
        std::vector<char> buffer(1 << 16);

        while(file)
        {
            file.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
            auto count = file.gcount();

            for(std::streamsize i = 0; i < count; i++)
            {
                hash ^= static_cast<unsigned char>(buffer[static_cast<size_t>(i)]);
                hash *= 1099511628211ULL;
            }
        }

        return (fmt::format("{:016x}", hash));
    }

    std::string getCompiler()
    {
#if defined(__clang__)
        return (fmt::format("clang {}", __clang_version__));
#elif defined(__GNUC__)
        return (fmt::format("gcc {}.{}.{}", __GNUC__, __GNUC_MINOR__, __GNUC_PATCHLEVEL__));
#elif defined(_MSC_VER)
        return (fmt::format("MSVC {}", _MSC_FULL_VER));
#else
        return ("unknown");
#endif
    }

    std::string getOperatingSystem()
    {
#if defined(_WIN32)
        return ("Windows");
#elif defined(__APPLE__)
        return ("macOS");
#elif defined(__linux__)
        return ("Linux");
#else
        return ("unknown");
#endif
    }

    std::string getArchitecture()
    {
#if defined(__aarch64__) || defined(__arm64__) || defined(_M_ARM64)
        return ("arm64");
#elif defined(__x86_64__) || defined(_M_X64)
        return ("x86_64");
#else
        return ("unknown");
#endif
    }

    // The backends this build is compiled with and their versions, null for a version that is not known
    nlohmann::ordered_json createCompiledBackends()
    {
        nlohmann::ordered_json backends = nlohmann::ordered_json::object();

#ifdef HAS_CBC
        backends["Cbc"] = { { "version", SolverVersions::getCbcVersion() } };
#endif
#ifdef HAS_CPLEX
        backends["CPLEX"] = { { "version", SolverVersions::getCplexVersion() } };
#endif
#ifdef HAS_GUROBI
        backends["Gurobi"] = { { "version", SolverVersions::getGurobiVersion() } };
#endif
#ifdef HAS_HIGHS
        backends["HiGHS"] = { { "version", SolverVersions::getHighsVersion() } };
#endif
#ifdef HAS_SCIP
        backends["SCIP"] = { { "version", SolverVersions::getSCIPVersion() } };
#endif
#ifdef HAS_IPOPT
        nlohmann::ordered_json ipopt { { "version", SolverVersions::getIpoptVersion() } };

        auto linkedLinearSolvers = SolverVersions::getIpoptLinearSolvers(true);
        auto availableLinearSolvers = SolverVersions::getIpoptLinearSolvers(false);

        if(linkedLinearSolvers && availableLinearSolvers)
        {
            // The ones not linked into Ipopt can be loaded from a library at runtime, if the library is found
            VectorString loadableLinearSolvers;

            for(auto& L : *availableLinearSolvers)
            {
                if(std::find(linkedLinearSolvers->begin(), linkedLinearSolvers->end(), L) == linkedLinearSolvers->end())
                    loadableLinearSolvers.push_back(L);
            }

            ipopt["linear_solvers"] = *linkedLinearSolvers;
            ipopt["loadable_linear_solvers"] = loadableLinearSolvers;
        }
        else
        {
            ipopt["linear_solvers"] = nullptr;
            ipopt["loadable_linear_solvers"] = nullptr;
        }

        backends["Ipopt"] = ipopt;
#endif
#ifdef HAS_UNO
        backends["Uno"] = { { "version", SolverVersions::getUnoVersion() } };
#endif
#ifdef HAS_CONOPT
        backends["CONOPT"] = { { "version", nullIfEmpty(SolverVersions::getConoptVersion()) } };
#endif
#ifdef HAS_GAMS
        // The version of the GAMS system is known only when GAMS is called
        backends["GAMS"] = { { "version", nullptr } };
#endif
#ifdef HAS_AMPL
        // The AMPL reader is part of SHOT's sources
        backends["AMPL"] = { { "version", nullptr } };
#endif

        return (backends);
    }

    // Asked once, since the record is written at every phase and, e.g., CONOPT is loaded to give its version
    const nlohmann::ordered_json& getCompiledBackends()
    {
        static const nlohmann::ordered_json backends = createCompiledBackends();
        return (backends);
    }

    std::string getSource(E_SettingPriority priority, const std::string& interfaceName)
    {
        switch(priority)
        {
        case E_SettingPriority::Default:
            return ("default");
        case E_SettingPriority::RecommendedInternal:
            return ("recommended");
        case E_SettingPriority::OptionsFile:
            return ("options file");
        case E_SettingPriority::UserAPI:
            // The command line sets its settings through the API
            return (interfaceName == "command line" || interfaceName == "AMPL (ASL)" ? "command line" : "API");
        case E_SettingPriority::SolverInternal:
            return ("SHOT");
        case E_SettingPriority::SolverCompatibility:
            return ("compatibility");
        }

        return ("unknown");
    }

    nlohmann::ordered_json getSettingValue(
        Settings& settings, const std::string& name, E_SettingType type, E_SettingPriority priority)
    {
        switch(type)
        {
        case E_SettingType::String:
            return (settings.getSettingAtPriority<std::string>(name, priority));
        case E_SettingType::Integer:
        case E_SettingType::Enum:
            return (settings.getSettingAtPriority<int>(name, priority));
        case E_SettingType::Double:
            return (settings.getSettingAtPriority<double>(name, priority));
        case E_SettingType::Boolean:
            return (settings.getSettingAtPriority<bool>(name, priority));
        }

        return (nullptr);
    }

    // The settings that are not at their default value, with the value from each source that has set them
    nlohmann::ordered_json getSettings(Settings& settings, const std::string& interfaceName)
    {
        auto result = nlohmann::ordered_json::array();

        for(auto type : { E_SettingType::String, E_SettingType::Integer, E_SettingType::Enum, E_SettingType::Double,
                E_SettingType::Boolean })
        {
            for(auto& name : settings.getSettingIdentifiers(type))
            {
                if(settings.isSettingAtDefault(name))
                    continue;

                auto priority = settings.getSettingPriority(name);
                nlohmann::ordered_json setting { { "name", name },
                    { "value", getSettingValue(settings, name, type, priority) },
                    { "default", getSettingValue(settings, name, type, E_SettingPriority::Default) },
                    { "source", getSource(priority, interfaceName) } };

                auto history = nlohmann::ordered_json::array();

                for(auto earlierPriority : settings.getSettingPriorityHistory(name))
                {
                    if(earlierPriority == E_SettingPriority::Default)
                        continue;

                    history.push_back({ { "source", getSource(earlierPriority, interfaceName) },
                        { "value", getSettingValue(settings, name, type, earlierPriority) } });
                }

                if(history.size() > 1)
                    setting["sources"] = history;

                result.push_back(setting);
            }
        }

        std::sort(result.begin(), result.end(),
            [](const nlohmann::ordered_json& first, const nlohmann::ordered_json& second)
            { return (first["name"].get<std::string>() < second["name"].get<std::string>()); });

        return (result);
    }

    std::string getProblemType(const ProblemProperties& properties)
    {
        if(properties.isMINLPProblem)
            return ("MINLP");
        if(properties.isNLPProblem)
            return ("NLP");
        if(properties.isMIQCQPProblem)
            return ("MIQCQP");
        if(properties.isQCQPProblem)
            return ("QCQP");
        if(properties.isMIQPProblem)
            return ("MIQP");
        if(properties.isQPProblem)
            return ("QP");
        if(properties.isMILPProblem)
            return ("MILP");
        if(properties.isLPProblem)
            return ("LP");

        return ("unknown");
    }

    std::string getConvexity(E_ProblemConvexity convexity)
    {
        switch(convexity)
        {
        case E_ProblemConvexity::Convex:
            return ("convex");
        case E_ProblemConvexity::Nonconvex:
            return ("nonconvex");
        case E_ProblemConvexity::NotSet:
            return ("not set");
        }

        return ("unknown");
    }

    nlohmann::ordered_json getProblemSize(const ProblemPtr& problem)
    {
        if(!problem)
            return (nullptr);

        auto& properties = problem->properties;

        return (nlohmann::ordered_json { { "type", getProblemType(properties) },
            { "convexity", getConvexity(properties.convexity) }, { "variables", properties.numberOfVariables },
            { "discrete_variables", properties.numberOfDiscreteVariables },
            { "auxiliary_variables", properties.numberOfAuxiliaryVariables },
            { "constraints", properties.numberOfNumericConstraints },
            { "linear_constraints", properties.numberOfLinearConstraints },
            { "quadratic_constraints", properties.numberOfQuadraticConstraints },
            { "nonlinear_constraints", properties.numberOfNonlinearConstraints } });
    }

    std::string getMIPSolverName(ES_MIPSolver solver)
    {
        switch(solver)
        {
        case ES_MIPSolver::Cplex:
            return ("CPLEX");
        case ES_MIPSolver::Gurobi:
            return ("Gurobi");
        case ES_MIPSolver::Cbc:
            return ("Cbc");
        case ES_MIPSolver::Highs:
            return ("HiGHS");
        case ES_MIPSolver::SCIP:
            return ("SCIP");
        case ES_MIPSolver::NotUsed:
            return ("");
        }

        return ("");
    }
} // namespace

void RunRecord::beginRun(const EnvironmentPtr& env)
{
    if(isRunning())
        finishRun(env, "superseded");

    if(processStarted.empty())
    {
        processStarted = Utilities::getCurrentTimeISO8601();

        std::error_code error;
        workingDirectory = fs::filesystem::current_path(error).string();
    }

    runNumber++;
    state = "running";
    phase = "starting";
    started = Utilities::getCurrentTimeISO8601();
    ended.clear();
    exception.clear();
    termination.clear();
    mipSolutionCheck = MIPSolutionCheckSummary();
    nlpCallLog.beginRun(runNumber);
    primalCandidateLog.beginRun(runNumber);
    boundChangeLog->beginRun(runNumber);
    cutLog.beginRun(runNumber);

    env->output->resetMessageSummary();
}

void RunRecord::addMIPSolutionCheck(
    const MIPSolutionViolations& violations, bool hasViolations, const std::string& description)
{
    auto& S = mipSolutionCheck;
    S.numberOfSolutions++;
    S.largestRowViolation = std::max(S.largestRowViolation, violations.rowViolation);
    S.largestBoundViolation = std::max(S.largestBoundViolation, violations.boundViolation);
    S.largestIntegralityViolation = std::max(S.largestIntegralityViolation, violations.integralityViolation);
    S.largestObjectiveDifference = std::max(S.largestObjectiveDifference, violations.objectiveDifference);
    S.largestNumberOfUncheckedRows = std::max(S.largestNumberOfUncheckedRows, violations.numberOfUncheckedRows);

    if(!violations.isObjectiveChecked)
        S.numberOfUncheckedObjectives++;

    if(!hasViolations)
        return;

    S.numberOfSolutionsWithViolations++;

    if(S.firstViolations.size() < 5)
        S.firstViolations.push_back(description);
}

void RunRecord::setDebugDirectory(
    const EnvironmentPtr& env, const std::string& debugDirectory, const std::string& archiveDirectory)
{
    if(debugDirectory != directory)
    {
        endedRuns.clear();
        numberOfDroppedRuns = 0;
    }

    directory = debugDirectory;
    archive = archiveDirectory;
    hasWarnedAboutWriting = false;
    nlpCallLog.setDirectory(debugDirectory);
    primalCandidateLog.setDirectory(debugDirectory);
    boundChangeLog->setDirectory(debugDirectory);
    cutLog.setDirectory(debugDirectory);

    write(env);
}

void RunRecord::setPhase(const EnvironmentPtr& env, const std::string& newPhase)
{
    phase = newPhase;
    write(env);
}

void RunRecord::setException(const std::string& message) { exception = message; }

void RunRecord::finishRun(const EnvironmentPtr& env, std::string newState, const std::string& newTermination)
{
    if(!isRunning())
        return;

    if(newState == "failed" && !exception.empty())
        newState = "exception";

    state = newState;
    termination = newTermination;
    ended = Utilities::getCurrentTimeISO8601();

    endedRuns.push_back(createRun(env));

    if(endedRuns.size() > maximumNumberOfRuns)
    {
        endedRuns.erase(endedRuns.begin());
        numberOfDroppedRuns++;
    }

    write(env);
}

std::string RunRecord::createRun(const EnvironmentPtr& env)
{
    auto problemFile = env->settings->getSetting<std::string>("Input.ProblemFile");
    nlohmann::ordered_json problem { { "file", nullIfEmpty(problemFile) } };

    if(!problemFile.empty())
    {
        std::error_code error;
        auto size = fs::filesystem::file_size(problemFile, error);
        problem["file_size"] = error ? nlohmann::ordered_json(nullptr) : nlohmann::ordered_json(size);

        if(problemFile != hashedProblemFile)
        {
            hashedProblemFile = problemFile;
            problemFileHash = hashFile(problemFile);
        }

        problem["file_hash_fnv1a64"] = nullIfEmpty(problemFileHash);
    }

    problem["name"] = env->problem ? nullIfEmpty(env->problem->name) : nlohmann::ordered_json(nullptr);
    problem["original"] = getProblemSize(env->problem);
    problem["reformulated"] = getProblemSize(env->reformulatedProblem);

    nlohmann::ordered_json solvers { { "mip", nullptr },
        { "nlp", nullIfEmpty(env->results->usedPrimalNLPSolverDescription) } };

    if(env->dualSolver && env->dualSolver->MIPSolver)
    {
        auto name = getMIPSolverName(env->results->usedMIPSolver);
        auto version = env->dualSolver->MIPSolver->getSolverVersion();
        solvers["mip"] = name.empty() ? version : name + " " + version;
    }

    auto& messages = env->output->getMessageSummary();
    auto& nlpCalls = nlpCallLog.getSummary();

    nlohmann::ordered_json slowestNLPCall = nullptr;

    if(nlpCalls.numberOfCalls > 0)
    {
        slowestNLPCall = { { "call", nlpCalls.slowestCall }, { "iteration", nlpCalls.slowestCallIteration },
            { "time", nlpCalls.slowestCallTime }, { "status", nlpCalls.slowestCallStatus } };
    }

    auto& primalCandidates = primalCandidateLog.getSummary();
    auto primalCandidateSources = nlohmann::ordered_json::object();

    for(auto& [source, count] : primalCandidates.numberOfCandidatesBySource)
        primalCandidateSources[source] = { { "candidates", count.first }, { "accepted", count.second } };

    auto& boundChanges = boundChangeLog->getSummary();

    nlohmann::ordered_json reference = nullptr;

    if(referenceSolution->getStatus() != "none")
    {
        auto referenceStages = nlohmann::ordered_json::object();

        for(auto& [name, stage] : referenceSolution->getStages())
        {
            referenceStages[name] = { { "checks", stage.numberOfChecks }, { "violations", stage.numberOfViolations },
                { "suspicious", stage.numberOfSuspiciousViolations }, { "skipped", stage.numberOfSkippedChecks },
                { "largest_violation", stage.largestViolation },
                { "first_violation", nullIfEmpty(stage.firstViolation) } };
        }

        reference = { { "file", referenceSolution->getFilename() }, { "status", referenceSolution->getStatus() },
            { "description", referenceSolution->getStatusDescription() },
            { "objective",
                referenceSolution->isActive() ? nlohmann::ordered_json(referenceSolution->getObjectiveValue())
                                              : nlohmann::ordered_json(nullptr) },
            { "lifted", referenceSolution->isLifted() },
            { "lift_description", nullIfEmpty(referenceSolution->getLiftDescription()) },
            { "stopped", nullIfEmpty(referenceSolution->getStopReason()) }, { "stages", referenceStages } };
    }

    auto& cuts = cutLog.getSummary();
    nlohmann::ordered_json largestCoefficientRatio = nullptr;

    if(cuts.cutWithLargestCoefficientRatio > 0)
        largestCoefficientRatio
            = { { "ratio", cuts.largestCoefficientRatio }, { "cut", cuts.cutWithLargestCoefficientRatio } };

    nlohmann::ordered_json run { { "number", runNumber }, { "state", state }, { "phase", phase },
        { "started", started }, { "ended", nullIfEmpty(ended) }, { "exception", nullIfEmpty(exception) },
        { "termination", nullIfEmpty(termination) }, { "bounds", getRunBounds(env) }, { "problem", problem },
        { "solvers", solvers }, { "settings", getSettings(*env->settings, interfaceName) },
        { "messages",
            { { "warnings", messages.numberOfWarnings }, { "errors", messages.numberOfErrors },
                { "first_warnings", messages.firstWarnings }, { "first_errors", messages.firstErrors } } },
        { "mip_solution_check",
            { { "solutions", mipSolutionCheck.numberOfSolutions },
                { "solutions_with_violations", mipSolutionCheck.numberOfSolutionsWithViolations },
                { "largest_row_violation", mipSolutionCheck.largestRowViolation },
                { "largest_bound_violation", mipSolutionCheck.largestBoundViolation },
                { "largest_integrality_violation", mipSolutionCheck.largestIntegralityViolation },
                { "largest_objective_difference", mipSolutionCheck.largestObjectiveDifference },
                { "largest_number_of_unchecked_rows", mipSolutionCheck.largestNumberOfUncheckedRows },
                { "unchecked_objectives", mipSolutionCheck.numberOfUncheckedObjectives },
                { "first_violations", mipSolutionCheck.firstViolations } } },
        { "nlp_calls",
            { { "calls", nlpCalls.numberOfCalls }, { "retries", nlpCalls.numberOfRetries },
                { "accepted_solutions", nlpCalls.numberOfAcceptedSolutions },
                { "statuses", nlpCalls.numberOfCallsByStatus }, { "time", nlpCalls.totalTime },
                { "iterations", nlpCalls.totalIterations }, { "slowest", slowestNLPCall } } },
        { "primal_candidates",
            { { "candidates", primalCandidates.numberOfCandidates },
                { "accepted", primalCandidates.numberOfAcceptedCandidates },
                { "projected", primalCandidates.numberOfProjectedCandidates },
                { "rounded", primalCandidates.numberOfRoundedCandidates },
                { "outcomes", primalCandidates.numberOfCandidatesByOutcome }, { "sources", primalCandidateSources } } },
        { "bound_changes",
            { { "changes", boundChanges.numberOfChanges }, { "temporary", boundChanges.numberOfTemporaryChanges },
                { "kinds", boundChanges.numberOfChangesByKind }, { "problems", boundChanges.numberOfChangesByProblem },
                { "techniques", boundChanges.numberOfChangesByTechnique } } },
        { "cuts",
            { { "cuts", cuts.numberOfCuts }, { "lazy", cuts.numberOfLazyCuts }, { "points", cuts.numberOfPoints },
                { "kinds", cuts.numberOfCutsByKind }, { "statuses", cuts.numberOfCutsByStatus },
                { "largest_coefficient_ratio", largestCoefficientRatio } } },
        { "reference_solution", reference },
        { "debug",
            { { "directory", directory }, { "archive", nullIfEmpty(archive) },
                { "phase_log", env->output->isPhaseLogActive() },
                { "flush_log", env->settings->getSetting<bool>("Output.Debug.FlushLog") } } } };

    return (run.dump());
}

void RunRecord::write(const EnvironmentPtr& env)
{
    if(directory.empty() || runNumber == 0)
        return;

    try
    {
        auto runs = nlohmann::ordered_json::array();

        for(auto& R : endedRuns)
            runs.push_back(nlohmann::ordered_json::parse(R));

        if(isRunning())
            runs.push_back(nlohmann::ordered_json::parse(createRun(env)));

        auto buildType = std::string(SHOT_BUILD_TYPE);

        nlohmann::ordered_json record { { "schema_version", 1 },
            { "process",
                { { "interface", interfaceName }, { "command_line", commandLine },
                    { "working_directory", workingDirectory }, { "process_id", getProcessId() },
                    { "started", processStarted }, { "options_files", optionsFiles } } },
            { "build",
                { { "version",
                      fmt::format("{}.{}.{}{}", SHOT_VERSION_MAJOR, SHOT_VERSION_MINOR, SHOT_VERSION_PATCH,
                          SHOT_VERSION_SUFFIX) },
                    // The hash at configure time is also shown in the console output; it is older than the one at build
                    // time after later commits without a new configure
                    { "git_hash_at_configure", SHOT_GITHASH }, { "git_hash_at_build", SHOT_GITHASH_AT_BUILD },
                    { "build_type", nullIfEmpty(buildType) },
#ifdef NDEBUG
                    { "assertions", false },
#else
                    { "assertions", true },
#endif
                    { "compiler", getCompiler() }, { "operating_system", getOperatingSystem() },
                    { "architecture", getArchitecture() }, { "backends", getCompiledBackends() } } },
            { "environment",
                { { "variables",
                      { { "OPENBLAS_NUM_THREADS", getEnvironmentVariable("OPENBLAS_NUM_THREADS") },
                          { "OMP_NUM_THREADS", getEnvironmentVariable("OMP_NUM_THREADS") },
                          { "MKL_NUM_THREADS", getEnvironmentVariable("MKL_NUM_THREADS") } } },
                    { "hardware_threads", std::thread::hardware_concurrency() },
                    { "mip_threads", env->settings->getSetting<int>("Dual.MIP.NumberOfThreads") } } },
            { "number_of_dropped_runs", numberOfDroppedRuns }, { "runs", runs } };

        // Written to another file that then replaces the record, so that the record is never partly written
        fs::filesystem::path filename(directory);
        filename /= "summary.json";
        auto temporaryFilename = filename;
        temporaryFilename += ".tmp";

        {
            std::ofstream file(temporaryFilename.string(), std::ios::binary | std::ios::trunc);
            file << record.dump(2) << '\n';

            if(!file)
                throw std::runtime_error("could not write " + temporaryFilename.string());
        }

        fs::filesystem::rename(temporaryFilename, filename);
    }
    catch(const std::exception& e)
    {
        // The record is for debugging, so the run continues without it
        if(!hasWarnedAboutWriting)
        {
            hasWarnedAboutWriting = true;
            env->output->outputWarning(fmt::format(" Could not write the run record: {}", e.what()));
        }
    }
}

} // namespace SHOT
