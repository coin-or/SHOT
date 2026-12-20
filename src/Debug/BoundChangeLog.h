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

#include <fstream>
#include <map>
#include <memory>
#include <string>

namespace SHOT
{

// A change of the bounds of a variable in the original, presolved or reformulated problem
struct BoundChange
{
    // original, presolved or reformulated
    std::string problem;
    std::string variable;

    double oldLowerBound = 0.0;
    double oldUpperBound = 0.0;
    double newLowerBound = 0.0;
    double newUpperBound = 0.0;

    E_BoundChangeKind kind = E_BoundChangeKind::Tightened;
};

class ScopedBoundChangeContext;
class ScopedBoundChangeCause;
class ScopedBoundChangeCopy;
class ScopedTemporaryBoundChanges;

// The bound changes of a run, written to bounds_changes.csv in the debug directory with one line per change, and
// summarized in the run record. Where a change comes from is given by a context: the stage (setup, presolve or solve),
// the technique, which is the task that runs, e.g., FBBT or Probing, the round of the technique, and the cause, e.g.,
// the constraint of feasibility-based bound tightening or the reason of a presolve edit. The bounds that probing sets
// in its trial boxes and restores afterwards are only counted. The scoped classes below set the context.
class DllExport BoundChangeLog
{
public:
    struct Summary
    {
        int numberOfChanges = 0;
        int numberOfTemporaryChanges = 0;
        std::map<std::string, int> numberOfChangesByKind;
        std::map<std::string, int> numberOfChangesByProblem;
        std::map<std::string, int> numberOfChangesByTechnique;
    };

    // The file is created at the first change after the directory is set, and the changes of all runs written to the
    // same directory are in it. The changes are only recorded while a directory is set.
    void setDirectory(const std::string& directory);

    // Starts the summary and the numbering of the changes of a run, with the context outside the tasks
    void beginRun(int run);

    inline bool isActive() const { return (!filename.empty()); }

    // Whether the context of the changes is kept, which it is for the file and for the checks of a reference solution
    inline bool isContextNeeded() const { return (isActive() || isReferenceChecked); }
    void setReferenceChecked(bool isChecked) { isReferenceChecked = isChecked; }

    // Sets the stage and the technique, e.g., when a task starts, and clears the cause
    void setTask(const std::string& newStage, const std::string& newTechnique)
    {
        stage = newStage;
        technique = newTechnique;
        cause.clear();
    }

    void setRound(int newRound) { roundNumber = newRound; }

    // The ID of the task that runs, or empty outside a task
    const std::string& getTechnique() const { return (technique); }
    const std::string& getStage() const { return (stage); }
    int getRound() const { return (roundNumber); }
    const std::string& getCause() const { return (cause); }

    // Whether the changes are those of a trial box of probing, which are restored afterwards
    bool isTemporary() const { return (temporaryDepth > 0); }

    // Adds the change, unless it changes no bound by more than 1e-9 relative to the bound
    void add(const BoundChange& change);

    const Summary& getSummary() const { return (summary); }

    static std::string getKindName(E_BoundChangeKind kind);

private:
    friend class ScopedBoundChangeContext;
    friend class ScopedBoundChangeCause;
    friend class ScopedBoundChangeCopy;
    friend class ScopedTemporaryBoundChanges;

    std::string filename;
    std::ofstream file;
    bool isFileOpened = false;
    bool hasWritingFailed = false;

    int runNumber = 0;
    Summary summary;

    // Outside the tasks, e.g., when a problem is set
    std::string stage = "setup";
    std::string technique;
    int roundNumber = 0;
    std::string cause;
    int temporaryDepth = 0;
    int copyDepth = 0;

    bool isReferenceChecked = false;
};

// The scoped classes below do nothing without a log, e.g., in an environment without a run record

// Sets the context of the bound changes for its lifetime and restores the earlier one at its end
class DllExport ScopedBoundChangeContext
{
public:
    ScopedBoundChangeContext(
        std::shared_ptr<BoundChangeLog> boundChangeLog, const std::string& newStage, const std::string& newTechnique);
    ~ScopedBoundChangeContext();

    ScopedBoundChangeContext(const ScopedBoundChangeContext&) = delete;
    ScopedBoundChangeContext& operator=(const ScopedBoundChangeContext&) = delete;

private:
    std::shared_ptr<BoundChangeLog> changeLog;
    std::string previousStage;
    std::string previousTechnique;
    int previousRound = 0;
    std::string previousCause;
};

// Sets the cause of the bound changes for its lifetime and restores the earlier one at its end. Nothing is done when
// the context is not needed, so that it costs little in the loops of bound tightening.
class DllExport ScopedBoundChangeCause
{
public:
    ScopedBoundChangeCause(std::shared_ptr<BoundChangeLog> boundChangeLog, const std::string& newCause);
    ~ScopedBoundChangeCause();

    ScopedBoundChangeCause(const ScopedBoundChangeCause&) = delete;
    ScopedBoundChangeCause& operator=(const ScopedBoundChangeCause&) = delete;

private:
    std::shared_ptr<BoundChangeLog> changeLog;
    bool isSet = false;
    std::string previousCause;
};

// Marks the bounds set during its lifetime as copied from the named problem
class DllExport ScopedBoundChangeCopy
{
public:
    ScopedBoundChangeCopy(std::shared_ptr<BoundChangeLog> boundChangeLog, const std::string& sourceProblem);
    ~ScopedBoundChangeCopy();

    ScopedBoundChangeCopy(const ScopedBoundChangeCopy&) = delete;
    ScopedBoundChangeCopy& operator=(const ScopedBoundChangeCopy&) = delete;

private:
    std::shared_ptr<BoundChangeLog> changeLog;
    ScopedBoundChangeCause sourceCause;
};

// Marks the bound changes during its lifetime as temporary, so that they are only counted
class DllExport ScopedTemporaryBoundChanges
{
public:
    explicit ScopedTemporaryBoundChanges(std::shared_ptr<BoundChangeLog> boundChangeLog);
    ~ScopedTemporaryBoundChanges();

    ScopedTemporaryBoundChanges(const ScopedTemporaryBoundChanges&) = delete;
    ScopedTemporaryBoundChanges& operator=(const ScopedTemporaryBoundChanges&) = delete;

private:
    std::shared_ptr<BoundChangeLog> changeLog;
};

} // namespace SHOT
