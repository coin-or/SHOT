/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Environment.h"
#include "BoundChangeLog.h"
#include "CutLog.h"
#include "IterationLog.h"
#include "NLPCallLog.h"
#include "PrimalCandidateLog.h"
#include "ReferenceSolution.h"

#include <string>
#include <vector>

namespace SHOT
{

struct MIPSolutionViolations;

// The run record, summary.json in the debug directory: how SHOT was run, with which build, problem and settings, and
// how far each run came. It is rewritten at each phase, so that it shows where SHOT stopped after a crash or a hang.
// A run starts when a problem is set, and again when a solved problem is solved once more. The record keeps no
// reference to the environment, so that it does not keep the environment alive.
class DllExport RunRecord
{
public:
    // Set by the program that runs SHOT, e.g., the command line or the Python module
    std::string interfaceName = "C++ API";
    VectorString commandLine;
    VectorString optionsFiles;

    // Starts a new run. A run that has not ended is ended as superseded.
    void beginRun(const EnvironmentPtr& env);

    // Called when the debug directory has been set up, with the archive of the earlier directory after rotation. The
    // runs written to another directory are not kept. An empty directory stops the writing.
    void setDebugDirectory(
        const EnvironmentPtr& env, const std::string& debugDirectory, const std::string& archiveDirectory);

    void setPhase(const EnvironmentPtr& env, const std::string& newPhase);

    // The message of an exception that ends the run
    void setException(const std::string& message);

    // Ends the run. A failed run with an exception message ends with the state exception.
    void finishRun(const EnvironmentPtr& env, std::string newState, const std::string& newTermination = "");

    bool isRunning() const { return (runNumber > 0 && state == "running"); }

    // Adds the check of a MIP solution against SHOT's copy of the MIP, with the description of its violations, if
    // any
    void addMIPSolutionCheck(
        const MIPSolutionViolations& violations, bool hasViolations, const std::string& description);
    // Writes a fixed-integer NLP call to primalnlp_summary.csv and adds it to the summary of the run
    void addNLPCall(const NLPCall& call) { nlpCallLog.add(call); }
    // Writes a primal solution candidate to primal_candidates.csv and adds it to the summary of the run. Returns the
    // number of the candidate in the run.
    int addPrimalCandidate(const PrimalCandidate& candidate) { return (primalCandidateLog.add(candidate)); }
    // The log of the bound changes, which writes bounds_changes.csv
    std::shared_ptr<BoundChangeLog> getBoundChangeLog() const { return (boundChangeLog); }
    // The log of the cuts, which writes cuts.csv and the points in cutpoints/
    CutLog& getCutLog() { return (cutLog); }
    // The checks of the reference solution of Output.Debug.ReferenceSolution
    std::shared_ptr<ReferenceSolution> getReferenceSolution() const { return (referenceSolution); }
    // The log of the rows of the iteration table, which writes iterations.csv
    IterationLog& getIterationLog() { return (iterationLog); }

private:
    std::string processStarted;
    std::string workingDirectory;

    int runNumber = 0;
    std::string state;
    std::string phase;
    std::string started;
    std::string ended;
    std::string exception;
    std::string termination;

    std::string directory;
    std::string archive;

    // The hash of the problem file, which is computed once per file
    std::string hashedProblemFile;
    std::string problemFileHash;

    // The ended runs, as JSON text, of which at most maximumNumberOfRuns are kept
    std::vector<std::string> endedRuns;
    int numberOfDroppedRuns = 0;
    static constexpr size_t maximumNumberOfRuns = 100;

    bool hasWarnedAboutWriting = false;

    // The checks of the MIP solutions of the run, with the largest violations and the first descriptions
    struct MIPSolutionCheckSummary
    {
        int numberOfSolutions = 0;
        int numberOfSolutionsWithViolations = 0;
        double largestRowViolation = 0.0;
        double largestBoundViolation = 0.0;
        double largestIntegralityViolation = 0.0;
        double largestObjectiveDifference = 0.0;
        int largestNumberOfUncheckedRows = 0;
        int numberOfUncheckedObjectives = 0;
        VectorString firstViolations;
    };

    MIPSolutionCheckSummary mipSolutionCheck;
    NLPCallLog nlpCallLog;
    PrimalCandidateLog primalCandidateLog;
    std::shared_ptr<BoundChangeLog> boundChangeLog = std::make_shared<BoundChangeLog>();
    CutLog cutLog;
    IterationLog iterationLog;
    std::shared_ptr<ReferenceSolution> referenceSolution = std::make_shared<ReferenceSolution>();

    std::string createRun(const EnvironmentPtr& env);
    void write(const EnvironmentPtr& env);
};

// The name of the transformation that introduces auxiliary variables of the type, as in the solution report
DllExport std::string getAuxiliaryVariableTransformationName(E_AuxiliaryVariableType type);

// The log of the bound changes of the environment, or nothing if it has no run record
inline std::shared_ptr<BoundChangeLog> getBoundChangeLog(const EnvironmentPtr& env)
{
    return (env && env->runRecord ? env->runRecord->getBoundChangeLog() : nullptr);
}

// The checks of the reference solution of the environment, or nothing if it has no run record
inline std::shared_ptr<ReferenceSolution> getReferenceSolution(const EnvironmentPtr& env)
{
    return (env && env->runRecord ? env->runRecord->getReferenceSolution() : nullptr);
}

} // namespace SHOT
