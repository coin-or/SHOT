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
#include <string>

namespace SHOT
{

// A point given to the primal solver and what it did with it
struct PrimalCandidate
{
    int iteration = 0;
    E_PrimalSolutionSource source = E_PrimalSolutionSource::ExternalPrimalSolution;

    // The objective value at the point that was checked, i.e., after projection and rounding
    double objectiveValue = NAN;

    // Whether the point fulfilled the checks, also if it was already known or not saved
    bool isAccepted = false;

    // Why the point was rejected, or what was done with an accepted one
    E_PrimalCandidateOutcome outcome = E_PrimalCandidateOutcome::RejectedByCallback;

    // The constraint and its violation, or the value, that the outcome is about
    std::string detail;

    bool isProjectedOntoBounds = false;
    bool isRounded = false;
    double maximumIntegerError = 0.0;

    // The number N of the file primal_solpt{N}.txt of a saved solution, or 0
    int solutionNumber = 0;
};

// The primal solution candidates of a run, written to primal_candidates.csv in the debug directory with one line per
// candidate, and summarized in the run record
class DllExport PrimalCandidateLog
{
public:
    struct Summary
    {
        int numberOfCandidates = 0;
        int numberOfAcceptedCandidates = 0;
        int numberOfProjectedCandidates = 0;
        int numberOfRoundedCandidates = 0;
        std::map<std::string, int> numberOfCandidatesByOutcome;

        // The candidates and the accepted ones from each source
        std::map<std::string, std::pair<int, int>> numberOfCandidatesBySource;
    };

    // The file is created at the first candidate after the directory is set, and the candidates of all runs written
    // to the same directory are in it. An empty directory stops the writing.
    void setDirectory(const std::string& directory);

    // Starts the summary and the numbering of the candidates of a run
    void beginRun(int run);

    // Returns the number of the candidate in the run, from one
    int add(const PrimalCandidate& candidate);

    const Summary& getSummary() const { return (summary); }

    static std::string getSourceName(E_PrimalSolutionSource source);
    static std::string getOutcomeName(E_PrimalCandidateOutcome outcome);

private:
    std::string filename;
    std::ofstream file;
    bool isFileOpened = false;
    bool hasWritingFailed = false;

    int runNumber = 0;
    Summary summary;
};

} // namespace SHOT
