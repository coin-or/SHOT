/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <memory>
#include <set>
#include <string>
#include <vector>

#include "BoundHistory.h"
#include "Environment.h"
#include "Enums.h"
#include "Callback.h"
#include "Settings.h"
#include "Structs.h"

#include "ModelingSystem/IModelingSystem.h"
#include "SolutionStrategy/ISolutionStrategy.h"

#include "spdlog/spdlog.h"
#include "spdlog/sinks/stdout_sinks.h"
#include "spdlog/sinks/basic_file_sink.h"

namespace SHOT
{
class DllExport Solver
{
private:
    std::unique_ptr<ISolutionStrategy> solutionStrategy;

    // Creates the timers of the timing report, in the order they are reported
    void createTimers();

    void initializeSettings();
    void verifySettings();

    // Warns if the primal solution is at the bounds SHOT sets for otherwise unbounded variables
    void checkMaximumVariableBounds();

    // Writes the bound history to bounds.csv in the debug directory and to Output.BoundHistory.Path
    void writeBoundHistory();
    // Writes the bound history as a GAMS solve trace file to Output.SolveTrace.Path
    void writeSolveTrace();
    // Writes the primal solution as a point file to solution.txt in the debug directory and to
    // Output.SolutionPoint.Path
    void writeSolutionPoint();
    void setMIPSolverCompatibilitySettings();

    // The conditions of the conditional setting values that hold for the problem and the selected MIP solver
    std::set<E_SettingCondition> getSettingConditions(ProblemPtr problem);

    // Whether the MIP solver solves the problem directly, i.e., it is linear, or quadratic with quadratic functions
    // that the MIP solver supports and that the quadratic strategy keeps
    bool isSolvedByMIPSolver(ProblemPtr problem);

    // Sets the reformulation settings given by Model.Convexity.AssumeConvex and the MIP solver
    void setReformulationSettings();

    // Sets env->presolvedProblem to a copy of the problem, which presolve changes
    void createPresolvedProblem();

    void setConvexityBasedSettingsPrePresolve();
    void setConvexityBasedSettingsPreReformulation();
    void setConvexityBasedSettings();

    bool initializeDebugMode();
    std::string initializedDebugPath;

    // Whether solveProblem() presolves the problem again, which is part of the same run
    bool isPresolvingAgain = false;

    // Forgets an earlier problem when a new one is set, so that it is solved from the start: the results, e.g., the
    // primal solutions, bounds and iterations, the cuts and the state of the dual and primal solvers, the solution
    // strategy and the times of the solution process
    void clearEarlierProblem();

    bool validateMIPFeatures(ProblemPtr problem);
    bool selectStrategy();

    void finalizeSolution();

    bool isProblemInitialized = false;
    bool isProblemSolved = false;
    bool isSolving = false;

    // Whether a HyperplaneSelection callback was active when presolve ran, since presolve only makes the reductions
    // that assume that the constraints of the problem are all its constraints without one
    bool isPresolvedWithHyperplaneCallback = false;

    // Given to the primal solver when solveProblem() is called, see setStartingPoint()
    VectorDouble startingPoint;

    // A starting point given before a problem has been set, which the next setProblem() uses
    VectorDouble pendingStartingPoint;

    // Sets the starting point of a new problem before bound tightening, which can use its objective value as cutoff:
    // the point given before the problem was set, or else the one of the modeling system. Returns false if the point
    // given before has the wrong size.
    bool initializeStartingPoint();

    // The setting groups of backends that are not compiled in, which a warning has been given about
    std::set<std::string> warnedUnavailableSettingGroups;

    EnvironmentPtr env;

public:
    Solver();
    Solver(std::shared_ptr<spdlog::sinks::sink> consoleSink);
    Solver(EnvironmentPtr environment);

    // Frees the components of the environment, e.g., the results and the problems, which are only available while the
    // solver exists. A problem that is still used keeps its environment, with the settings and output.
    ~Solver();

    EnvironmentPtr getEnvironment();

    bool setOptionsFromFile(std::string fileName);
    bool setOptionsFromString(std::string options);
    bool setOptionsFromOSoL(std::string options);

    std::string getSettingsAsMarkup();

    bool setLogFile(std::string filename);
    void updateLogLevels();

    bool setProblem(std::string fileName);
    bool setProblem(ProblemPtr problem, ProblemPtr reformulatedProblem, ModelingSystemPtr modelingSystem = nullptr);
    bool setProblem(ProblemPtr problem, ModelingSystemPtr modelingSystem = nullptr)
    {
        return setProblem(problem, nullptr, modelingSystem);
    };

    ProblemPtr getOriginalProblem() { return (env->problem); };

    // The problem after presolve, which is reformulated, or empty if presolve has not started or was skipped since a
    // reformulated problem was given. It is a copy of the original problem, which presolve changes and whose bounds it
    // tightens.
    ProblemPtr getPresolvedProblem() { return (env->isPresolved ? env->presolvedProblem : nullptr); };

    ProblemPtr getReformulatedProblem() { return (env->reformulatedProblem); };

    /**
     * @brief Sets a starting point, i.e., a value for each variable of the original problem
     *
     * The point is given to SHOT when solveProblem() is called. If it is feasible, it is the first primal solution,
     * so it is the cutoff and the MIP start of the dual problems with discrete variables. It is also the starting
     * point of an NLP problem with the discrete variables fixed to their rounded values if
     * Primal.FixedInteger.UseStartingPoint is true and the point is not feasible.
     *
     * Before the first setProblem(), the point is kept for the problem that is set next, and takes precedence over
     * the starting point of the modeling system, e.g., the initial values in an AMPL .nl file or the levels of the
     * variables in GAMS. Its size is then checked by setProblem(). If it is feasible, its objective value is also the
     * cutoff of optimality-based bound tightening, which setProblem() performs. After setProblem(), the point replaces
     * the one of the problem, and a later setProblem() replaces it with the one of the modeling system or removes it.
     *
     * @param point The values of the variables in the order of the variables of the original problem, or an empty
     * vector to remove the starting point
     * @return False if the point has the wrong size for the problem that has been set or a value that is not finite
     */
    bool setStartingPoint(const VectorDouble& point);

    // The starting point given to setStartingPoint() or by the modeling system, or an empty vector if there is none
    VectorDouble getStartingPoint() { return (startingPoint); };

    bool solveProblem();

    void outputSolverHeader();
    void outputOptionsReport();
    void outputProblemInstanceReport();
    void outputSolutionReport();

    /**
     * @brief Registers a callback for one or several locations in the solution process
     *
     * The callback is given a context with the state of the solver and the actions that are available at the
     * location. The context is of the class for the location, which CallbackContext::as<T>() returns:
     *
     * solver.registerCallback(E_CallbackLocation::PrimalCandidateCheck | E_CallbackLocation::TerminationCheck,
     *     [](CallbackContext& context) {
     *         auto candidate = context.as<PrimalCandidateCheckContext>();
     *
     *         if(candidate != nullptr && reject(candidate->getPoint()))
     *             candidate->rejectCandidate();
     *
     *         if(context.getElapsedTime() > 60)
     *             context.terminate();
     *     });
     *
     * Callbacks can be registered before or after setProblem(), but not while solveProblem() runs. If a callback
     * throws, SHOT terminates and solveProblem() rethrows the exception. See docs/Callbacks.md for the locations.
     *
     * @param locations The locations to call the callback at, combined with operator|
     * @param callback The callback
     * @return A handle for removeCallback()
     */
    int registerCallback(E_CallbackLocation locations, CallbackFunction callback);

    /**
     * @brief Registers a callback for the location of a context class, e.g., PrimalCandidateCheckContext
     *
     * solver.registerCallback<TerminationCheckContext>([](TerminationCheckContext& context) { context.terminate(); });
     */
    template <typename T> int registerCallback(std::function<void(T&)> callback)
    {
        return (registerCallback(
            T::Location, [callback = std::move(callback)](CallbackContext& context) { callback(*context.as<T>()); }));
    }

    /// Removes a registered callback; returns false if there is no callback with the handle
    bool removeCallback(int handle);

    std::string getOptionsOSoL();
    std::string getOptions();

    std::string getResultsOSrL();
    std::string getResultsTrace();
    std::string getResultsSol();

    void updateSetting(std::string settingName, int value)
    {
        env->settings->updateSetting(settingName, value, E_SettingPriority::UserAPI);
    }
    void updateSetting(std::string settingName, std::string value)
    {
        env->settings->updateSetting<std::string>(settingName, value, E_SettingPriority::UserAPI);
    }
    void updateSetting(std::string settingName, double value)
    {
        env->settings->updateSetting(settingName, value, E_SettingPriority::UserAPI);
    }
    void updateSetting(std::string settingName, bool value)
    {
        env->settings->updateSetting(settingName, value, E_SettingPriority::UserAPI);
    }

    void updateSetting(std::string settingName, int value, E_SettingPriority priority)
    {
        env->settings->updateSetting(settingName, value, priority);
    }
    void updateSetting(std::string settingName, std::string value, E_SettingPriority priority)
    {
        env->settings->updateSetting<std::string>(settingName, value, priority);
    }
    void updateSetting(std::string settingName, double value, E_SettingPriority priority)
    {
        env->settings->updateSetting(settingName, value, priority);
    }
    void updateSetting(std::string settingName, bool value, E_SettingPriority priority)
    {
        env->settings->updateSetting(settingName, value, priority);
    }

    // Sets the number of threads as the command line and GAMS interfaces do: Dual.MIP.NumberOfThreads (0: automatic)
    // to the value, and Primal.FixedInteger.NumberOfThreads to the value if it is more than one, and to one otherwise.
    // Throws SettingOutsideBoundsException for an invalid value.
    void setNumberOfThreads(int numberOfThreads)
    {
        setNumberOfThreads(env, numberOfThreads, E_SettingPriority::UserAPI);
    }
    static void setNumberOfThreads(EnvironmentPtr env, int numberOfThreads, E_SettingPriority priority);

    template <typename T> T getSetting(std::string settingName) { return (env->settings->getSetting<T>(settingName)); }

    E_SettingPriority getSettingPriority(std::string settingName)
    {
        return (env->settings->getSettingPriority(settingName));
    }

    VectorString getSettingIdentifiers(E_SettingType type);

    // The dual bound of the current dual problem. For a nonconvex problem, it is not a valid bound for the problem once
    // cuts have been added to nonconvex functions; getGlobalDualBound() is a valid bound.
    double getCurrentDualBound();
    // The best dual bound that is valid for the problem, also when it is nonconvex. The objective gaps are calculated
    // from it.
    double getGlobalDualBound();
    double getPrimalBound();
    double getAbsoluteObjectiveGap();
    double getRelativeObjectiveGap();

    // The integral of the primal-dual gap between the primal and the global dual bound over the solution time, in
    // seconds, up to the termination of the solution process, or up to now while it runs. The gap is 0 for equal
    // bounds, 1 for an infinite bound or bounds of different signs, and abs(p - d) / max(abs(p), abs(d)) otherwise.
    double getPrimalDualIntegral();
    // The primal-dual integral divided by the solution time it is over, i.e., the average primal-dual gap, in [0, 1]
    double getAveragePrimalDualGap();
    // The solution time the primal-dual integral is over, in seconds: up to the termination of the solution process,
    // or up to now while it runs. The gap after the last change in the bound history lasts until this time.
    double getPrimalDualIntegralTime();
    // The integral of the gap between the primal bound and Output.BoundHistory.ReferencePrimalBound, or the objective
    // value of a valid Output.Debug.ReferenceSolution, over the same time as the primal-dual integral, with the same
    // gap function, which is 0 when the primal bound is better than the reference. Missing without a reference.
    std::optional<double> getPrimalIntegral();
    // The primal integral divided by the solution time it is over, in [0, 1]; missing without a reference
    std::optional<double> getAveragePrimalGap();
    // The integral of the gap between the global dual bound and Output.BoundHistory.ReferenceDualBound, as for the
    // primal integral, which is 0 when the dual bound is past the reference. Missing without a reference.
    std::optional<double> getDualIntegral();
    // The dual integral divided by the solution time it is over, in [0, 1]; missing without a reference
    std::optional<double> getAverageDualGap();
    // The primal, global dual and current dual bounds at each time one of them has changed since the solution time
    // started. A bound that is missing is SHOT_DBL_MAX or SHOT_DBL_MIN, or NaN for a primal bound before the first one.
    std::vector<BoundHistoryEvent> getBoundHistory();

    bool hasPrimalSolution();
    PrimalSolution getPrimalSolution();
    std::vector<PrimalSolution> getPrimalSolutions();

    SolutionStatistics getSolutionStatistics() { return env->solutionStatistics; };

    // The warnings shown at the end of the solution report, for the problem set last
    std::vector<ReportedWarning> getWarnings() { return env->output->getReportedWarnings(); };

    // What presolve did to the original and the reformulated problem; a problem has isPerformed false if presolve was
    // not run on it, e.g., since a reformulated problem was given
    PresolveSummary getPresolveSummary() { return env->presolveSummary; };

    E_TerminationReason getTerminationReason();
    E_ModelReturnStatus getModelReturnStatus();

    // A message that the convexity of the problem, the objective function or some constraints has been specified by
    // the user instead of detected, empty otherwise
    std::string getUserSpecifiedConvexityDescription();

    // The version of SHOT, e.g., 2.0.0, or 2.0.0rc1 for a prerelease, the same as the version of the SHOTpy package
    static std::string getVersion();

    // Static methods to query available solvers and modeling systems
    static std::vector<ES_ModelingSystem> getSupportedModelingSystems();
    static std::vector<ES_MIPSolver> getSupportedMIPSolvers();
    static std::vector<ES_PrimalNLPSolver> getSupportedNLPSolvers();

    // Static methods to check availability of specific components
    static bool hasModelingSystem(ES_ModelingSystem format);
    static bool hasMIPSolver(ES_MIPSolver solver);
    static bool hasNLPSolver(ES_PrimalNLPSolver solver);
};
} // namespace SHOT