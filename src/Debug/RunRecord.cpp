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
#include "../Timing.h"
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

        // The integrals against the references, and the references, are null without a reference
        auto nullIfEmpty = [](std::optional<double> value) -> nlohmann::ordered_json
        {
            if(!value)
                return (nullptr);

            return (*value);
        };

        return { { "primal", nullIfMissing(results->currentPrimalBound) },
            { "global_dual", nullIfMissing(results->globalDualBound) },
            { "current_dual", nullIfMissing(results->currentDualBound) },
            { "primal_dual_integral", history.getPrimalDualIntegral(integralTime) },
            { "average_primal_dual_gap", results->getAveragePrimalDualGap(integralTime) },
            { "integral_time", integralTime }, { "integral_is_reliable", results->isDualBoundIntegralReliable() },
            { "reference_primal", nullIfEmpty(history.getPrimalReference()) },
            { "primal_integral", nullIfEmpty(history.getPrimalIntegral(integralTime)) },
            { "average_primal_gap", nullIfEmpty(results->getAveragePrimalGap(integralTime)) },
            { "reference_dual", nullIfEmpty(history.getDualReference()) },
            { "dual_integral", nullIfEmpty(history.getDualIntegral(integralTime)) },
            { "average_dual_gap", nullIfEmpty(results->getAverageDualGap(integralTime)) },
            { "changes", history.getEvents().size() }, { "first_primal_time", firstPrimalTime },
            { "primal_changes_by_source", primalChangesBySource } };
    }

    // The value of an environment variable, or null if it is not set
    nlohmann::ordered_json getEnvironmentVariable(const char* name)
    {
        auto value = std::getenv(name);

        if(value == nullptr)
            return (nullptr);

        return (std::string(value));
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

    std::string getTerminationReasonName(E_TerminationReason reason)
    {
        switch(reason)
        {
        case E_TerminationReason::ConstraintTolerance:
            return ("ConstraintTolerance");
        case E_TerminationReason::ObjectiveStagnation:
            return ("ObjectiveStagnation");
        case E_TerminationReason::IterationLimit:
            return ("IterationLimit");
        case E_TerminationReason::TimeLimit:
            return ("TimeLimit");
        case E_TerminationReason::InfeasibleProblem:
            return ("InfeasibleProblem");
        case E_TerminationReason::UnboundedProblem:
            return ("UnboundedProblem");
        case E_TerminationReason::Error:
            return ("Error");
        case E_TerminationReason::AbsoluteGap:
            return ("AbsoluteGap");
        case E_TerminationReason::RelativeGap:
            return ("RelativeGap");
        case E_TerminationReason::NumericIssues:
            return ("NumericIssues");
        case E_TerminationReason::UserAbort:
            return ("UserAbort");
        case E_TerminationReason::NoDualCutsAdded:
            return ("NoDualCutsAdded");
        case E_TerminationReason::NotTerminated:
            return ("NotTerminated");
        }

        return ("unknown");
    }

    std::string getModelReturnStatusName(E_ModelReturnStatus status)
    {
        switch(status)
        {
        case E_ModelReturnStatus::NotSet:
            return ("NotSet");
        case E_ModelReturnStatus::OptimalGlobal:
            return ("OptimalGlobal");
        case E_ModelReturnStatus::Unbounded:
            return ("Unbounded");
        case E_ModelReturnStatus::UnboundedNoSolution:
            return ("UnboundedNoSolution");
        case E_ModelReturnStatus::InfeasibleGlobal:
            return ("InfeasibleGlobal");
        case E_ModelReturnStatus::InfeasibleLocal:
            return ("InfeasibleLocal");
        case E_ModelReturnStatus::FeasibleSolution:
            return ("FeasibleSolution");
        case E_ModelReturnStatus::NoSolutionReturned:
            return ("NoSolutionReturned");
        case E_ModelReturnStatus::ErrorUnknown:
            return ("ErrorUnknown");
        case E_ModelReturnStatus::ErrorNoSolution:
            return ("ErrorNoSolution");
        }

        return ("unknown");
    }

    std::string getBoundTighteningOutcomeName(E_BoundTighteningOutcome outcome)
    {
        switch(outcome)
        {
        case E_BoundTighteningOutcome::Unchanged:
            return ("unchanged");
        case E_BoundTighteningOutcome::Reduced:
            return ("reduced");
        case E_BoundTighteningOutcome::Interrupted:
            return ("interrupted");
        case E_BoundTighteningOutcome::Infeasible:
            return ("infeasible");
        }

        return ("unknown");
    }

    nlohmann::ordered_json nullIfMissing(const std::optional<double>& value)
    {
        return (value ? nullIfMissing(*value) : nlohmann::ordered_json(nullptr));
    }

    // What presolve did to a problem, with its steps in the order they were performed
    nlohmann::ordered_json getPresolveSummary(const PresolveProblemSummary& summary)
    {
        auto steps = nlohmann::ordered_json::array();

        for(auto& S : summary.steps)
        {
            steps.push_back({ { "description", S.description }, { "round", S.round },
                { "tightened_variables", S.numberOfTightenedVariables }, { "passes", S.numberOfPasses },
                { "contradictions", S.numberOfContradictions }, { "folded_variables", S.numberOfFoldedVariables },
                { "removed_constraints", S.numberOfRemovedConstraints },
                { "removed_constraint_sides", S.numberOfRemovedConstraintSides },
                { "tightened_coefficients", S.numberOfTightenedCoefficients },
                { "substituted_variables", S.numberOfSubstitutedVariables },
                { "replaced_expressions", S.numberOfReplacedExpressions },
                { "added_constraints", S.numberOfAddedConstraints },
                { "added_linearizations", S.numberOfAddedLinearizations },
                { "directional_solves", S.numberOfDirectionalSolves },
                { "objective_cutoff", nullIfMissing(S.objectiveCutoff) }, { "stop_reason", nullIfEmpty(S.stopReason) },
                { "time", S.time } });
        }

        nlohmann::ordered_json firstContradiction = nullptr;

        if(const auto& C = summary.firstContradiction)
        {
            firstContradiction = { { "technique", nullIfEmpty(C->technique) },
                { "constraint", nullIfEmpty(C->constraint) }, { "variable", nullIfEmpty(C->variable) },
                { "lower_bound", nullIfMissing(C->lowerBound) }, { "upper_bound", nullIfMissing(C->upperBound) },
                { "domain_lower_bound", nullIfMissing(C->domainLowerBound) },
                { "domain_upper_bound", nullIfMissing(C->domainUpperBound) }, { "reason", nullIfEmpty(C->reason) } };
        }

        return { { "performed", summary.isPerformed }, { "outcome", getBoundTighteningOutcomeName(summary.outcome) },
            { "rounds", summary.numberOfRounds }, { "tightened_variables", summary.numberOfTightenedVariables },
            { "contradictions", summary.numberOfContradictions }, { "first_contradiction", firstContradiction },
            { "folded_variables", summary.numberOfFoldedVariables },
            { "removed_constraints", summary.numberOfRemovedConstraints },
            { "removed_constraint_sides", summary.numberOfRemovedConstraintSides },
            { "tightened_coefficients", summary.numberOfTightenedCoefficients },
            { "substituted_variables", summary.numberOfSubstitutedVariables },
            { "replaced_expressions", summary.numberOfReplacedExpressions },
            { "objective_lower_bound", nullIfMissing(summary.objectiveLowerBound) },
            { "objective_upper_bound", nullIfMissing(summary.objectiveUpperBound) }, { "time", summary.time },
            { "steps", steps } };
    }

    // The result of a run, or the result so far while it runs: why SHOT terminated, with the values the termination
    // criteria are checked against, and the counts of the solution process
    nlohmann::ordered_json getRunResult(const EnvironmentPtr& env)
    {
        auto& results = env->results;
        auto& statistics = env->solutionStatistics;
        auto& settings = env->settings;
        bool isTerminated = results->terminationReason != E_TerminationReason::NotTerminated;

        // The largest constraint error of the incumbent, in the linear, quadratic and nonlinear constraints
        nlohmann::ordered_json primalConstraintError = nullptr;

        if(!results->primalSolutions.empty())
        {
            auto& P = results->primalSolutions.front();
            double error = 0.0;

            for(auto& D : { P.maxDeviatingConstraintLinear, P.maxDeviatingConstraintQuadratic,
                    P.maxDeviatingConstraintNonlinear })
            {
                if(D.index >= 0 && std::isfinite(D.value))
                    error = std::max(error, D.value);
            }

            primalConstraintError = error;
        }

        nlohmann::ordered_json enumeration = nullptr;

        if(statistics.hasFixedIntegerEnumerationBeenRun || statistics.hasFixedIntegerEnumerationFallbackBeenRun)
        {
            enumeration = { { "fallback", statistics.hasFixedIntegerEnumerationFallbackBeenRun },
                { "combinations", statistics.numberOfFixedIntegerEnumerationCombinations },
                { "feasible", statistics.numberOfFixedIntegerEnumerationCombinationsFeasible },
                { "infeasible", statistics.numberOfFixedIntegerEnumerationCombinationsInfeasible },
                { "unresolved", statistics.numberOfFixedIntegerEnumerationCombinationsUnresolved },
                { "skipped", statistics.numberOfFixedIntegerEnumerationCombinationsSkipped } };
        }

        nlohmann::ordered_json feasibilityPump = nullptr;

        if(statistics.numberOfFeasibilityPumpCalls > 0)
        {
            feasibilityPump = { { "calls", statistics.numberOfFeasibilityPumpCalls },
                { "successful_calls", statistics.numberOfFeasibilityPumpSuccessfulCalls },
                { "rounds", statistics.numberOfFeasibilityPumpRounds },
                { "perturbations", statistics.numberOfFeasibilityPumpPerturbations },
                { "nlp_problems", statistics.numberOfFeasibilityPumpNLPs },
                { "mip_problems", statistics.numberOfFeasibilityPumpMIPs },
                { "nlp_time", statistics.feasibilityPumpNLPTime }, { "mip_time", statistics.feasibilityPumpMIPTime } };
        }

        nlohmann::ordered_json NLPDiving = nullptr;

        if(statistics.numberOfNLPDivingCalls > 0)
        {
            NLPDiving = { { "calls", statistics.numberOfNLPDivingCalls },
                { "successful_calls", statistics.numberOfNLPDivingSuccessfulCalls },
                { "reversals", statistics.numberOfNLPDivingReversals },
                { "nlp_problems", statistics.numberOfNLPDivingNLPs }, { "nlp_time", statistics.NLPDivingNLPTime } };
        }

        nlohmann::ordered_json feasibilityRestarts = nullptr;

        if(statistics.numberOfFeasibilityRestartCalls > 0)
        {
            feasibilityRestarts = { { "calls", statistics.numberOfFeasibilityRestartCalls },
                { "assignments", statistics.numberOfFeasibilityRestartAssignments },
                { "nlp_problems", statistics.numberOfFeasibilityRestartStarts },
                { "primal_improvements", statistics.numberOfFeasibilityRestartSuccessfulStarts },
                { "consensus_steps", statistics.numberOfFeasibilityRestartConsensusSteps },
                { "start_time", statistics.feasibilityRestartTime },
                { "time", statistics.feasibilityRestartTotalTime } };
        }

        nlohmann::ordered_json RINS = nullptr;

        if(statistics.numberOfRINSCalls > 0)
        {
            RINS = { { "calls", statistics.numberOfRINSCalls },
                { "successful_calls", statistics.numberOfRINSSuccessfulCalls },
                { "sub_mips", statistics.numberOfRINSSubMIPs },
                { "sub_mip_time_limits", statistics.numberOfRINSSubMIPTimeLimits },
                { "assignments", statistics.numberOfRINSAssignments },
                { "mean_free_share", statistics.RINSMeanFreeVariableShare },
                { "sub_mip_time", statistics.RINSSubMIPTime } };
        }

        nlohmann::ordered_json feasibilitySubproblems = nullptr;

        if(statistics.numberOfFeasibilitySubproblems > 0 || statistics.numberOfSkippedFeasibilitySubproblems > 0)
        {
            feasibilitySubproblems = { { "subproblems", statistics.numberOfFeasibilitySubproblems },
                { "solved", statistics.numberOfFeasibilitySubproblemSolutions },
                { "cuts", statistics.numberOfFeasibilitySubproblemCuts },
                { "retries", statistics.numberOfFeasibilitySubproblemRetries },
                { "skipped", statistics.numberOfSkippedFeasibilitySubproblems },
                { "time", statistics.feasibilitySubproblemTime } };
        }

        nlohmann::ordered_json centerCut = nullptr;

        if(statistics.numberOfCenterCutCalls > 0)
        {
            centerCut = { { "calls", statistics.numberOfCenterCutCalls },
                { "successful_calls", statistics.numberOfCenterCutSuccessfulCalls },
                { "assignments", statistics.numberOfCenterCutAssignments },
                { "cuts", statistics.numberOfCenterCutCuts },
                { "target_centers", statistics.numberOfCenterCutTargetCenters },
                { "target_successful_calls", statistics.numberOfCenterCutTargetSuccessfulCalls },
                { "mip_time", statistics.centerCutMIPTime } };
        }

        auto fixedNLPSources = nlohmann::ordered_json::object();

        for(auto& [source, sourceStatistics] : statistics.fixedNLPStatistics)
        {
            fixedNLPSources[Utilities::getProblemSourceDescription(source)]
                = { { "nlp_problems", sourceStatistics.numberOfProblems },
                      { "with_solution", sourceStatistics.numberOfProblemsWithSolution },
                      { "primal_solutions", sourceStatistics.numberOfPrimalSolutions },
                      { "primal_improvements", sourceStatistics.numberOfPrimalImprovements },
                      { "time", sourceStatistics.time } };
        }

        double timeLimit = settings->getSetting<double>("Termination.TimeLimit");

        return { { "termination_reason", getTerminationReasonName(results->terminationReason) },
            { "model_status",
                isTerminated ? nlohmann::ordered_json(getModelReturnStatusName(results->getModelReturnStatus()))
                             : nlohmann::ordered_json(nullptr) },
            { "solution_is_global", results->solutionIsGlobal },
            { "absolute_gap", nullIfMissing(results->getAbsoluteGlobalObjectiveGap()) },
            { "relative_gap", nullIfMissing(results->getRelativeGlobalObjectiveGap()) },
            { "absolute_gap_tolerance", settings->getSetting<double>("Termination.ObjectiveGap.Absolute") },
            { "relative_gap_tolerance", settings->getSetting<double>("Termination.ObjectiveGap.Relative") },
            { "primal_constraint_error", primalConstraintError },
            { "constraint_tolerance", settings->getSetting<double>("Termination.ConstraintTolerance") },
            { "time_limit", nullIfMissing(timeLimit) },
            { "iteration_limit", settings->getSetting<int>("Termination.IterationLimit") },
            { "iterations", results->getNumberOfIterations() },
            { "primal_solutions",
                { { "found", statistics.numberOfFoundPrimalSolutions },
                    { "in_pool", results->primalSolutions.size() } } },
            { "dual_problems",
                { { "total", statistics.getNumberOfTotalDualProblems() }, { "lp", statistics.numberOfProblemsLP },
                    { "qp", statistics.numberOfProblemsQP }, { "qcqp", statistics.numberOfProblemsQCQP },
                    { "milp_feasible", statistics.numberOfProblemsFeasibleMILP },
                    { "milp_optimal", statistics.numberOfProblemsOptimalMILP },
                    { "miqp_feasible", statistics.numberOfProblemsFeasibleMIQP },
                    { "miqp_optimal", statistics.numberOfProblemsOptimalMIQP },
                    { "miqcqp_feasible", statistics.numberOfProblemsFeasibleMIQCQP },
                    { "miqcqp_optimal", statistics.numberOfProblemsOptimalMIQCQP },
                    { "minimax_lp", statistics.numberOfProblemsMinimaxLP } } },
            { "fixed_nlp_problems", statistics.numberOfProblemsFixedNLP }, { "fixed_nlp_sources", fixedNLPSources },
            { "nodes", { { "explored", statistics.numberOfExploredNodes }, { "open", statistics.numberOfOpenNodes } } },
            { "hyperplanes",
                { { "convex_source", statistics.numberOfHyperplanesWithConvexSource },
                    { "nonconvex_source", statistics.numberOfHyperplanesWithNonconvexSource },
                    { "integer_cuts", statistics.numberOfIntegerCuts } } },
            { "repairs",
                { { "successful", statistics.numberOfSuccessfulDualRepairsPerformed },
                    { "unsuccessful", statistics.numberOfUnsuccessfulDualRepairsPerformed },
                    { "cut_resets", statistics.numberOfCutResetsPerformed },
                    { "reduction_cuts", statistics.numberOfPrimalReductionsPerformed },
                    { "primal_improvements_after_repair",
                        statistics.numberOfPrimalImprovementsAfterInfeasibilityRepair },
                    { "primal_improvements_after_reduction_cut",
                        statistics.numberOfPrimalImprovementsAfterReductionCut } } },
            { "last_updates",
                { { "primal_iteration", statistics.iterationLastPrimalBoundUpdate },
                    { "dual_iteration", statistics.iterationLastDualBoundUpdate },
                    { "dual_time", statistics.timeLastDualBoundUpdate },
                    { "significant_primal_iteration", statistics.lastIterationWithSignificantPrimalUpdate },
                    { "significant_dual_iteration", statistics.lastIterationWithSignificantDualUpdate },
                    { "primal_stagnation_iterations", statistics.numberOfIterationsWithPrimalStagnation },
                    { "dual_stagnation_iterations", statistics.numberOfIterationsWithDualStagnation } } },
            { "fixed_integer_enumeration", enumeration }, { "feasibility_pump", feasibilityPump },
            { "nlp_diving", NLPDiving }, { "feasibility_restarts", feasibilityRestarts }, { "rins", RINS },
            { "feasibility_subproblems", feasibilitySubproblems }, { "center_cut", centerCut } };
    }

    // The time of every timer, in the order they were created
    nlohmann::ordered_json getTimers(const EnvironmentPtr& env)
    {
        auto timers = nlohmann::ordered_json::object();

        if(env->timing)
        {
            for(auto& T : env->timing->timers)
                timers[T.name] = T.elapsed();
        }

        return (timers);
    }

    // The transformations of the reformulation, as in the solution report
    nlohmann::ordered_json getReformulation(const EnvironmentPtr& env)
    {
        auto transformations = nlohmann::ordered_json::object();
        int total = 0;

        for(auto& [type, count] : env->results->auxiliaryVariablesIntroduced)
        {
            if(count <= 0)
                continue;

            transformations[getAuxiliaryVariableTransformationName(type)] = count;
            total += count;
        }

        return { { "transformations", total }, { "kinds", transformations } };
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

std::string getAuxiliaryVariableTransformationName(E_AuxiliaryVariableType type)
{
    switch(type)
    {
    case E_AuxiliaryVariableType::None:
        return ("none");
    case E_AuxiliaryVariableType::NonlinearObjectiveFunction:
        return ("epigraph");
    case E_AuxiliaryVariableType::NonlinearExpressionPartitioning:
        return ("nonlinear expression partitioning");
    case E_AuxiliaryVariableType::MonomialTermsPartitioning:
        return ("monomial terms partitioning");
    case E_AuxiliaryVariableType::SignomialTermsPartitioning:
        return ("signomial terms partitioning");
    case E_AuxiliaryVariableType::SquareTermsPartitioning:
        return ("square terms partitioning");
    case E_AuxiliaryVariableType::ContinuousBilinear:
        return ("continuous bilinear term extraction");
    case E_AuxiliaryVariableType::BinaryBilinear:
        return ("binary bilinear term reformulation");
    case E_AuxiliaryVariableType::BinaryContinuousBilinear:
        return ("binary/continuous bilinear term reformulation");
    case E_AuxiliaryVariableType::IntegerBilinear:
        return ("integer bilinear term reformulation");
    case E_AuxiliaryVariableType::BinaryMonomial:
        return ("binary monomial term reformulation");
    case E_AuxiliaryVariableType::BinaryMonomialFactor:
        return ("factored binary monomial reformulation");
    case E_AuxiliaryVariableType::AbsoluteValue:
        return ("absolute value reformulation");
    case E_AuxiliaryVariableType::AbsoluteValueSign:
        return ("absolute value sign (binary)");
    case E_AuxiliaryVariableType::EigenvalueDecomposition:
        return ("quadratic eigenvalue decomposition");
    case E_AuxiliaryVariableType::LDLDecomposition:
        return ("quadratic LDL decomposition");
    case E_AuxiliaryVariableType::IntegerDiscretization:
        return ("integer discretization");
    case E_AuxiliaryVariableType::LinearArgument:
        return ("linear arguments of nonlinear expressions");
    case E_AuxiliaryVariableType::QuadraticArgument:
        return ("quadratic arguments of nonlinear expressions");
    case E_AuxiliaryVariableType::Complementarity:
        return ("complementarity constraints (binary)");
    case E_AuxiliaryVariableType::ComplementaritySOS1:
        return ("complementarity constraints (SOS1)");
    case E_AuxiliaryVariableType::SpecialOrderedSet1:
        return ("SOS1 sets as binaries");
    }

    return ("unknown");
}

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
    iterationLog.beginRun(runNumber);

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
    iterationLog.setDirectory(debugDirectory);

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
                { "first_violation", nullIfEmpty(stage.firstViolation) },
                { "first_violation_class", nullIfEmpty(stage.firstViolationClass) } };
        }

        reference = { { "file", referenceSolution->getFilename() }, { "status", referenceSolution->getStatus() },
            { "description", referenceSolution->getStatusDescription() },
            { "objective",
                referenceSolution->isActive() ? nlohmann::ordered_json(referenceSolution->getObjectiveValue())
                                              : nlohmann::ordered_json(nullptr) },
            { "optimal", referenceSolution->isOptimal() },
            { "optimality_disproof", nullIfEmpty(referenceSolution->getOptimalityDisproof()) },
            { "lifted", referenceSolution->isLifted() },
            { "lift_description", nullIfEmpty(referenceSolution->getLiftDescription()) },
            { "stopped", nullIfEmpty(referenceSolution->getStopReason()) }, { "stages", referenceStages } };
    }

    auto& cuts = cutLog.getSummary();
    auto& iterationRows = iterationLog.getSummary();
    nlohmann::ordered_json largestCoefficientRatio = nullptr;

    if(cuts.cutWithLargestCoefficientRatio > 0)
        largestCoefficientRatio
            = { { "ratio", cuts.largestCoefficientRatio }, { "cut", cuts.cutWithLargestCoefficientRatio } };

    // The sections of the logs of debug mode are null without it, e.g., in a record of Output.RunRecord.Path, since
    // the logs then collect nothing
    bool isDebug = !directory.empty();

    auto debugOnly = [isDebug](nlohmann::ordered_json section) -> nlohmann::ordered_json
    { return (isDebug ? std::move(section) : nlohmann::ordered_json(nullptr)); };

    auto reportedWarnings = nlohmann::ordered_json::array();

    for(auto& W : env->output->getReportedWarnings())
        reportedWarnings.push_back({ { "description", W.description }, { "details", W.details } });

    nlohmann::ordered_json run { { "number", runNumber }, { "state", state }, { "phase", phase },
        { "started", started }, { "ended", nullIfEmpty(ended) }, { "exception", nullIfEmpty(exception) },
        { "termination", nullIfEmpty(termination) }, { "bounds", getRunBounds(env) }, { "result", getRunResult(env) },
        { "problem", problem }, { "solvers", solvers }, { "settings", getSettings(*env->settings, interfaceName) },
        { "messages",
            { { "warnings", messages.numberOfWarnings }, { "errors", messages.numberOfErrors },
                { "first_warnings", messages.firstWarnings }, { "first_errors", messages.firstErrors },
                { "reported_warnings", reportedWarnings } } },
        { "presolve",
            { { "copy_time", env->presolveSummary.copyTime },
                { "original", getPresolveSummary(env->presolveSummary.originalProblem) },
                { "reformulated", getPresolveSummary(env->presolveSummary.reformulatedProblem) } } },
        { "reformulation", getReformulation(env) },
        { "iteration_rows",
            debugOnly({ { "rows", iterationRows.numberOfRows }, { "hidden", iterationRows.numberOfHiddenRows },
                { "kinds", iterationRows.numberOfRowsByKind } }) },
        { "mip_solution_check",
            debugOnly({ { "solutions", mipSolutionCheck.numberOfSolutions },
                { "solutions_with_violations", mipSolutionCheck.numberOfSolutionsWithViolations },
                { "largest_row_violation", mipSolutionCheck.largestRowViolation },
                { "largest_bound_violation", mipSolutionCheck.largestBoundViolation },
                { "largest_integrality_violation", mipSolutionCheck.largestIntegralityViolation },
                { "largest_objective_difference", mipSolutionCheck.largestObjectiveDifference },
                { "largest_number_of_unchecked_rows", mipSolutionCheck.largestNumberOfUncheckedRows },
                { "unchecked_objectives", mipSolutionCheck.numberOfUncheckedObjectives },
                { "first_violations", mipSolutionCheck.firstViolations } }) },
        { "nlp_calls",
            debugOnly({ { "calls", nlpCalls.numberOfCalls }, { "retries", nlpCalls.numberOfRetries },
                { "accepted_solutions", nlpCalls.numberOfAcceptedSolutions },
                { "statuses", nlpCalls.numberOfCallsByStatus }, { "time", nlpCalls.totalTime },
                { "iterations", nlpCalls.totalIterations }, { "slowest", slowestNLPCall } }) },
        { "primal_candidates",
            debugOnly({ { "candidates", primalCandidates.numberOfCandidates },
                { "accepted", primalCandidates.numberOfAcceptedCandidates },
                { "projected", primalCandidates.numberOfProjectedCandidates },
                { "rounded", primalCandidates.numberOfRoundedCandidates },
                { "outcomes", primalCandidates.numberOfCandidatesByOutcome },
                { "sources", primalCandidateSources } }) },
        { "bound_changes",
            debugOnly({ { "changes", boundChanges.numberOfChanges },
                { "temporary", boundChanges.numberOfTemporaryChanges }, { "kinds", boundChanges.numberOfChangesByKind },
                { "problems", boundChanges.numberOfChangesByProblem },
                { "techniques", boundChanges.numberOfChangesByTechnique } }) },
        { "cuts",
            debugOnly(
                { { "cuts", cuts.numberOfCuts }, { "lazy", cuts.numberOfLazyCuts }, { "points", cuts.numberOfPoints },
                    { "kinds", cuts.numberOfCutsByKind }, { "statuses", cuts.numberOfCutsByStatus },
                    { "largest_coefficient_ratio", largestCoefficientRatio } }) },
        { "reference_solution", reference }, { "timers", getTimers(env) },
        { "debug",
            debugOnly({ { "directory", directory }, { "archive", nullIfEmpty(archive) },
                { "phase_log", env->output->isPhaseLogActive() },
                { "flush_log", env->settings->getSetting<bool>("Output.Debug.FlushLog") } }) } };

    return (run.dump());
}

void RunRecord::write(const EnvironmentPtr& env)
{
    // The record is written as summary.json in the debug directory and to the file of Output.RunRecord.Path, which
    // needs no debug mode, e.g., for benchmarks
    auto recordPath = env->settings->getSetting<std::string>("Output.RunRecord.Path");

    if((directory.empty() && recordPath.empty()) || runNumber == 0)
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

        auto text = record.dump(2);
        std::vector<fs::filesystem::path> filenames;

        if(!directory.empty())
            filenames.push_back(fs::filesystem::path(directory) / "summary.json");

        if(!recordPath.empty())
            filenames.emplace_back(recordPath);

        for(auto& filename : filenames)
        {
            // Written to another file that then replaces the record, so that the record is never partly written
            auto temporaryFilename = filename;
            temporaryFilename += ".tmp";

            {
                std::ofstream file(temporaryFilename.string(), std::ios::binary | std::ios::trunc);
                file << text << '\n';

                if(!file)
                    throw std::runtime_error("could not write " + temporaryFilename.string());
            }

            fs::filesystem::rename(temporaryFilename, filename);
        }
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
