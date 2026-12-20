/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "BoundChangeLog.h"

#include "spdlog/fmt/fmt.h"

#include <algorithm>
#include <cmath>
#include <utility>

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

    // Whether the bound changes by more than 1e-9 relative to its size
    bool isChanged(double oldBound, double newBound)
    {
        if(oldBound == newBound)
            return (false);

        if(!std::isfinite(oldBound) || !std::isfinite(newBound))
            return (true);

        return (std::abs(newBound - oldBound) > 1e-9 * std::max(1.0, std::abs(oldBound)));
    }
} // namespace

ScopedBoundChangeContext::ScopedBoundChangeContext(
    std::shared_ptr<BoundChangeLog> boundChangeLog, const std::string& newStage, const std::string& newTechnique)
    : changeLog(std::move(boundChangeLog))
{
    if(!changeLog)
        return;

    previousStage = changeLog->stage;
    previousTechnique = changeLog->technique;
    previousRound = changeLog->roundNumber;
    previousCause = changeLog->cause;

    changeLog->stage = newStage;
    changeLog->technique = newTechnique;
    changeLog->roundNumber = 0;
    changeLog->cause.clear();
}

ScopedBoundChangeContext::~ScopedBoundChangeContext()
{
    if(!changeLog)
        return;

    changeLog->stage = previousStage;
    changeLog->technique = previousTechnique;
    changeLog->roundNumber = previousRound;
    changeLog->cause = previousCause;
}

ScopedBoundChangeCause::ScopedBoundChangeCause(
    std::shared_ptr<BoundChangeLog> boundChangeLog, const std::string& newCause)
    : changeLog(std::move(boundChangeLog))
{
    if(!changeLog || !changeLog->isContextNeeded())
        return;

    isSet = true;
    previousCause = changeLog->cause;
    changeLog->cause = newCause;
}

ScopedBoundChangeCause::~ScopedBoundChangeCause()
{
    if(isSet)
        changeLog->cause = previousCause;
}

ScopedBoundChangeCopy::ScopedBoundChangeCopy(
    std::shared_ptr<BoundChangeLog> boundChangeLog, const std::string& sourceProblem)
    : changeLog(boundChangeLog), sourceCause(boundChangeLog, "from " + sourceProblem)
{
    if(changeLog)
        changeLog->copyDepth++;
}

ScopedBoundChangeCopy::~ScopedBoundChangeCopy()
{
    if(changeLog)
        changeLog->copyDepth--;
}

ScopedTemporaryBoundChanges::ScopedTemporaryBoundChanges(std::shared_ptr<BoundChangeLog> boundChangeLog)
    : changeLog(std::move(boundChangeLog))
{
    if(changeLog)
        changeLog->temporaryDepth++;
}

ScopedTemporaryBoundChanges::~ScopedTemporaryBoundChanges()
{
    if(changeLog)
        changeLog->temporaryDepth--;
}

void BoundChangeLog::setDirectory(const std::string& directory)
{
    std::string newFilename = directory.empty() ? "" : directory + "/bounds_changes.csv";

    if(newFilename == filename)
        return;

    if(file.is_open())
        file.close();

    filename = newFilename;
    isFileOpened = false;
    hasWritingFailed = false;
}

void BoundChangeLog::beginRun(int run)
{
    runNumber = run;
    summary = Summary();
    stage = "setup";
    technique.clear();
    roundNumber = 0;
    cause.clear();
}

void BoundChangeLog::add(const BoundChange& change)
{
    if(!isActive())
        return;

    if(!isChanged(change.oldLowerBound, change.newLowerBound) && !isChanged(change.oldUpperBound, change.newUpperBound)
        && change.kind != E_BoundChangeKind::Contradiction)
        return;

    if(temporaryDepth > 0)
    {
        summary.numberOfTemporaryChanges++;
        return;
    }

    auto kindName
        = getKindName(copyDepth > 0 && change.kind == E_BoundChangeKind::Set ? E_BoundChangeKind::Copied : change.kind);

    summary.numberOfChanges++;
    summary.numberOfChangesByKind[kindName]++;
    summary.numberOfChangesByProblem[change.problem]++;
    summary.numberOfChangesByTechnique[technique.empty() ? stage : technique]++;

    if(hasWritingFailed)
        return;

    if(!isFileOpened)
    {
        file.open(filename, std::ios::out | std::ios::trunc);
        isFileOpened = true;

        if(!file)
        {
            hasWritingFailed = true;
            return;
        }

        file << "run,change,problem,stage,round,technique,variable,old_lb,old_ub,new_lb,new_ub,kind,cause\n";
    }

    // The shortest representation that reads back as the same value
    file << runNumber << ',' << summary.numberOfChanges << ',' << change.problem << ',' << escapeField(stage) << ','
         << roundNumber << ',' << escapeField(technique) << ',' << escapeField(change.variable) << ','
         << fmt::format(
                "{},{},{},{}", change.oldLowerBound, change.oldUpperBound, change.newLowerBound, change.newUpperBound)
         << ',' << kindName << ',' << escapeField(cause) << '\n';

    // Flushed after each change, so that the file shows the last change after a crash or a hang
    file.flush();

    if(!file)
        hasWritingFailed = true;
}

std::string BoundChangeLog::getKindName(E_BoundChangeKind kind)
{
    switch(kind)
    {
    case E_BoundChangeKind::Tightened:
        return ("tightened");
    case E_BoundChangeKind::Contradiction:
        return ("contradiction");
    case E_BoundChangeKind::Set:
        return ("set");
    case E_BoundChangeKind::Copied:
        return ("copied");
    }

    return ("unknown");
}

} // namespace SHOT
