/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Enums.h"
#include "../Structs.h"

#include <cmath>
#include <fstream>
#include <map>
#include <optional>
#include <string>

namespace SHOT
{

// One solve of a fixed-integer NLP problem. A retry of a failed solve is a call of its own that names the call it
// retries.
struct NLPCall
{
    int call = 0;
    int iteration = 0;

    // The candidate in the list of candidates solved in the iteration, from one
    int candidate = 0;
    int numberOfCandidates = 0;

    // Where the candidate comes from, e.g., SOLPT for the dual solution and START for a given starting point
    std::string source;
    // original or reformulated
    std::string problem;
    std::string solver;
    // candidate, when the continuous variables start from the candidate, or discrete, when only the fixed variables
    // have a starting point
    std::string start;

    int numberOfFixedVariables = 0;
    // The hash of the fixed variables and their values, which is the same for calls with the same fixed values
    std::string fixedValuesHash;

    E_NLPSolutionStatus status = E_NLPSolutionStatus::Error;
    double objectiveValue = NAN;

    // The largest violation of a constraint of the problem in the solution, and the constraint
    double maximumViolation = NAN;
    std::string maximumViolationConstraint;

    // -1 if the solver does not give the number
    int iterations = -1;
    double time = 0.0;

    // The call that this one retries, or 0
    int retryOf = 0;

    // Whether the solution was accepted as a primal solution, if it was given to the primal solver
    std::optional<bool> isAccepted;

    // The number of the solution as a candidate in primal_candidates.csv, or 0 if it was not given to the primal solver
    int primalCandidate = 0;
};

// The NLP calls of a run, written to primalnlp_summary.csv in the debug directory with one line per call, and
// summarized in the run record
class DllExport NLPCallLog
{
public:
    struct Summary
    {
        int numberOfCalls = 0;
        int numberOfRetries = 0;
        int numberOfAcceptedSolutions = 0;
        std::map<std::string, int> numberOfCallsByStatus;
        double totalTime = 0.0;
        int totalIterations = 0;

        // The call that took longest
        int slowestCall = 0;
        int slowestCallIteration = 0;
        double slowestCallTime = 0.0;
        std::string slowestCallStatus;
    };

    // The file is created at the first call after the directory is set, and the calls of all runs written to the same
    // directory are in it. An empty directory stops the writing.
    void setDirectory(const std::string& directory);

    // Starts the summary of a run
    void beginRun(int run);

    void add(const NLPCall& call);

    const Summary& getSummary() const { return (summary); }

    static std::string getStatusName(E_NLPSolutionStatus status);

    // A 64-bit FNV-1a hash of the indexes and the values rounded to integers, which identifies a combination of fixed
    // values and is not meant to be secure
    static std::string hashFixedValues(const VectorInteger& indexes, const VectorDouble& values);

private:
    std::string filename;
    std::ofstream file;
    bool isFileOpened = false;
    bool hasWritingFailed = false;

    int runNumber = 0;
    Summary summary;
};

} // namespace SHOT
