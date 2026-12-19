/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <memory>

#include "Structs.h"

namespace SHOT
{

class IRootsearchMethod;
class RunRecord;

class DllExport Environment
{
public:
    inline Environment() = default;
    inline ~Environment() = default;

    ResultsPtr results;
    SettingsPtr settings;
    ProblemPtr problem;

    // Presolve can tighten the original problem's bounds in place. Save the input bounds for point evaluation.
    std::string pointEvaluationFile;
    std::vector<std::pair<double, double>> originalVariableBounds;

    // The problem after presolve, which the reformulation starts from. It is a copy of the problem, which presolve
    // changes, so that the problem given by the user keeps all its constraints; the bounds presolve tightens are also
    // copied to it. It is the problem itself when presolve is skipped since a reformulated problem is given, so that
    // the code paths stay the same.
    ProblemPtr presolvedProblem;

    // Whether presolve has started for the current problem, i.e., whether presolvedProblem is shown to the user
    bool isPresolved = false;

    // What presolve did to the original and the reformulated problem
    PresolveSummary presolveSummary;

    ProblemPtr reformulatedProblem;
    ModelingSystemPtr modelingSystem;
    DualSolverPtr dualSolver;
    PrimalSolverPtr primalSolver;
    OutputPtr output;
    ReportPtr report;
    TaskHandlerPtr tasks;
    TimingPtr timing;
    CallbackHandlerPtr callbacks;

    std::shared_ptr<IRootsearchMethod> rootsearchMethod;

    // The run record written to summary.json in the debug directory
    std::shared_ptr<RunRecord> runRecord;

    SolutionStatistics solutionStatistics;

private:
};

using EnvironmentPtr = std::shared_ptr<Environment>;
} // namespace SHOT
