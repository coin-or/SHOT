/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "IterationLog.h"

#include "spdlog/fmt/fmt.h"

namespace SHOT
{

namespace
{
    // A field that has a comma, a quote or a line break is quoted, with its quotes doubled
    std::string escapeField(const std::string& field)
    {
        if(field.find_first_of(",\"\n\r") == std::string::npos)
            return (field);

        std::string escaped = "\"";

        for(char c : field)
        {
            if(c == '"')
                escaped += '"';

            escaped += c;
        }

        return (escaped + "\"");
    }

    // The shortest representation that reads back as the same value, a missing bound (SHOT_DBL_MAX or SHOT_DBL_MIN) as
    // inf or -inf, or an empty field for a value that is not known
    std::string formatValue(double value)
    {
        if(std::isnan(value))
            return ("");

        if(value >= SHOT_DBL_MAX)
            return ("inf");

        if(value <= SHOT_DBL_MIN)
            return ("-inf");

        return (fmt::format("{}", value));
    }
} // namespace

void IterationLog::setDirectory(const std::string& directory)
{
    if(directory == directoryPath)
        return;

    if(file.is_open())
        file.close();

    directoryPath = directory;
    isFileOpened = false;
    hasWritingFailed = false;
}

void IterationLog::beginRun(int run)
{
    runNumber = run;
    summary = Summary();
}

void IterationLog::add(const IterationRow& row)
{
    if(!isActive())
        return;

    summary.numberOfRows++;
    summary.numberOfRowsByKind[row.kind]++;

    if(!row.isPrinted)
        summary.numberOfHiddenRows++;

    if(hasWritingFailed)
        return;

    if(!isFileOpened)
    {
        file.open(directoryPath + "/iterations.csv", std::ios::out | std::ios::trunc);
        isFileOpened = true;

        if(!file)
        {
            hasWritingFailed = true;
            return;
        }

        file << "run,row,iteration,number,type,kind,printed,time,cuts_added,cuts_total,dual_bound,primal_bound,"
                "absolute_gap,relative_gap,global,objective,max_constraint,max_constraint_error,explored_nodes,"
                "open_nodes,nonconvex_cuts\n";
    }

    file << runNumber << ',' << summary.numberOfRows << ',' << row.iteration << ',' << row.number << ','
         << escapeField(row.type) << ',' << row.kind << ',' << (row.isPrinted ? "true" : "false") << ','
         << formatValue(row.time) << ',' << row.cutsAdded << ',' << row.cutsTotal << ',' << formatValue(row.dualBound)
         << ',' << formatValue(row.primalBound) << ',' << formatValue(row.absoluteGap) << ','
         << formatValue(row.relativeGap) << ',' << (row.isGlobal ? "true" : "false") << ','
         << formatValue(row.objectiveValue) << ',' << (row.maxConstraint >= 0 ? std::to_string(row.maxConstraint) : "")
         << ',' << formatValue(row.maxConstraintError) << ',' << row.exploredNodes << ',' << row.openNodes << ','
         << (row.nonconvexCuts >= 0 ? std::to_string(row.nonconvexCuts) : "") << '\n';

    // Flushed after each row, so that the file shows the last iteration after a crash or a hang
    file.flush();

    if(!file)
        hasWritingFailed = true;
}

std::string IterationLog::getKindName(E_IterationLineType lineType)
{
    switch(lineType)
    {
    case E_IterationLineType::DualSolution:
        return ("dual solution");
    case E_IterationLineType::DualCallback:
        return ("dual callback");
    case E_IterationLineType::DualIntegerFixed:
        return ("dual integer fixed");
    case E_IterationLineType::DualRepair:
        return ("dual repair");
    case E_IterationLineType::DualReductionCut:
        return ("dual reduction cut");
    case E_IterationLineType::PrimalNLP:
        return ("primal NLP");
    case E_IterationLineType::BoundTightening:
        return ("bound tightening");
    }

    return ("unknown");
}

} // namespace SHOT
