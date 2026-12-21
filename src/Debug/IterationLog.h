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

// A row of the iteration table of the console, or one that the console hides at the iteration detail of
// Output.Console.Iteration.Detail
struct IterationRow
{
    // The SHOT iteration the row is written in, and the number in the first column of the console, which is, e.g., the
    // number of the fixed-integer NLP problem or of the repair for those rows
    int iteration = 0;
    int number = 0;

    // The type in the console, e.g., MILP-O or NLP, and the kind of row: dual solution, dual callback, dual integer
    // fixed, dual repair, dual reduction cut, primal NLP, bound tightening or interior point
    std::string type;
    std::string kind;

    // Whether the console shows the row at the iteration detail, or only at the debug level
    bool isPrinted = false;

    double time = NAN;

    // The cuts added in the iteration and in total; for a repair, the number of relaxed constraints, and for bound
    // tightening, the numbers of tightened variables in the original and the dual problem
    int cutsAdded = 0;
    int cutsTotal = 0;

    // In the sense of the original problem; the primal bound of a reduction cut row is the cutoff
    double dualBound = NAN;
    double primalBound = NAN;
    double absoluteGap = NAN;
    double relativeGap = NAN;

    // Whether the dual bound is valid for the whole problem, which it is not with nonconvex cuts or a repair
    bool isGlobal = true;

    // The objective value of the solution of the iteration and its most violated constraint
    double objectiveValue = NAN;
    int maxConstraint = -1;
    double maxConstraintError = NAN;

    int exploredNodes = 0;
    int openNodes = 0;

    // The cuts of nonconvex constraints in the dual problem after the row, which the infeasibility repair can remove,
    // or -1 when they are not kept, e.g., in the single-tree strategy
    int nonconvexCuts = -1;
};

// The rows of the iteration table of a run, written to iterations.csv in the debug directory with one line per row,
// also the ones the console hides, and counted in the run record
class DllExport IterationLog
{
public:
    struct Summary
    {
        int numberOfRows = 0;
        int numberOfHiddenRows = 0;
        std::map<std::string, int> numberOfRowsByKind;
    };

    // The file is created at the first row after the directory is set, and the rows of all runs written to the same
    // directory are in it. The rows are only recorded while a directory is set.
    void setDirectory(const std::string& directory);

    // Starts the summary and the numbering of the rows of a run
    void beginRun(int run);

    inline bool isActive() const { return (!directoryPath.empty()); }

    void add(const IterationRow& row);

    const Summary& getSummary() const { return (summary); }

    static std::string getKindName(E_IterationLineType lineType);

private:
    std::string directoryPath;
    std::ofstream file;
    bool isFileOpened = false;
    bool hasWritingFailed = false;

    int runNumber = 0;
    Summary summary;
};

} // namespace SHOT
