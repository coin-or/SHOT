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
#include <cstddef>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <unordered_map>
#include <vector>

namespace SHOT
{

// A cut given to the MIP solver, or one that could not be given to it
struct Cut
{
    int iteration = 0;
    // The task that runs, e.g., AddHyperplanes, or SolveIteration for a lazy cut in single-tree
    std::string task;
    // The name of the row in the LP files, or of the lazy constraint in lazycuts.txt, if it has one
    std::string name;
    // hyperplane, objective hyperplane, perspective cut, objective perspective cut, external or integer cut
    std::string kind;
    std::string source;
    // Added as a lazy constraint in a callback of the single-tree strategy
    bool isLazy = false;

    // The constraint of a hyperplane and its value at the generating point, which is about zero for a supporting
    // hyperplane, positive for a cutting plane, and zero or slightly negative for a nearly active constraint in a
    // fixed-integer NLP solution
    std::string constraint;
    double constraintValue = NAN;

    // The number of the file cutpoints/{N}.txt with the generating point, or 0. The points are numbered from one in
    // each directory, so that the points of several runs in the same directory are kept.
    int point = 0;

    int numberOfTerms = 0;
    double smallestCoefficient = NAN;
    double largestCoefficient = NAN;
    double rightHandSide = NAN;

    bool isGlobal = false;

    // added, rejected by the solver, not finite, no terms or, for an integer cut, not created
    std::string status = "added";
};

// The cuts of a run, written to cuts.csv in the debug directory with one line per cut, and summarized in the run
// record. The generating points are written to cutpoints/{N}.txt, once for each point.
class DllExport CutLog
{
public:
    struct Summary
    {
        int numberOfCuts = 0;
        int numberOfLazyCuts = 0;
        int numberOfPoints = 0;
        std::map<std::string, int> numberOfCutsByKind;
        std::map<std::string, int> numberOfCutsByStatus;

        // The largest ratio of the largest to the smallest absolute coefficient of a cut, and the cut
        double largestCoefficientRatio = 0.0;
        int cutWithLargestCoefficientRatio = 0;
    };

    // The files are created at the first cut after the directory is set, and the cuts of all runs written to the
    // same directory are in it. The cuts are only recorded while a directory is set.
    void setDirectory(const std::string& directory);

    // Starts the summary and the numbering of the cuts of a run
    void beginRun(int run);

    inline bool isActive() const { return (!directoryPath.empty()); }

    // Returns the number of the point, which is that of an earlier point with the same values, or 0 if it cannot be
    // written. A new point is written with the names of the variables.
    int addPoint(const VectorDouble& point, const std::function<std::string(size_t)>& getVariableName);

    // Returns the number of the cut in the run, from one
    int add(const Cut& cut);

    const Summary& getSummary() const { return (summary); }

    // The coefficients and right-hand side of the cut sum(a_i x_i) + c <= 0 in cut
    static void setTerms(Cut& cut, const std::map<int, double>& elements, double constant);

    static std::string getSourceName(E_HyperplaneSource source);

private:
    std::string directoryPath;
    std::ofstream file;
    bool isFileOpened = false;
    bool hasWritingFailed = false;
    bool hasPointWritingFailed = false;

    int runNumber = 0;
    Summary summary;

    int numberOfWrittenPoints = 0;

    // The points written to the directory by a hash of their values, with their numbers
    std::unordered_multimap<std::size_t, std::pair<int, VectorDouble>> points;
};

} // namespace SHOT
