/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "Report.h"

#include "Debug/RunRecord.h"
#include "DualSolver.h"
#include "Iteration.h"
#include "MIPSolver/IMIPSolver.h"
#include "Output.h"
#include "PrimalSolver.h"
#include "Results.h"
#include "Settings.h"
#include "TaskHandler.h"
#include "Timing.h"
#include "Utilities.h"
#include "SHOTConfig.h"
#include "SHOTGitHash.h"

#include "Model/Problem.h"

#include <algorithm>
#include <cctype>

namespace SHOT
{

Report::Report(EnvironmentPtr envPtr) : env(envPtr) { }

Report::~Report() = default;

void Report::outputIterationDetail(int iterationNumber, std::string iterationDesc, double totalTime, int dualCutsAdded,
    int dualCutsTotal, double dualObjectiveValue, double primalObjectiveValue, double absoluteObjectiveGap,
    double relativeObjectiveGap, double currentObjectiveValue, int maxConstraintIndex, double maxConstraintError,
    E_IterationLineType lineType, bool forcePrint)
{
    try
    {
        bool printLine = forcePrint;

        if(env->results->getNumberOfIterations() == 1)
        {
            printLine = true;
        }

        if(dualObjectiveValue != lastDualObjectiveValue)
        {
            lastDualObjectiveValue = dualObjectiveValue;
            printLine = true;
        }

        if(primalObjectiveValue != lastPrimalObjectiveValue)
        {
            lastPrimalObjectiveValue = primalObjectiveValue;
            printLine = true;
        }

        if(iterationsWithoutPrintoutCounter > 100
            || env->timing->getElapsedTime("Total") - lastIterationOutputTimeStamp > 2)
        {
            printLine = true;
        }

        switch(static_cast<ES_IterationOutputDetail>(env->settings->getSetting<int>("Output.Console.Iteration.Detail")))
        {
        case ES_IterationOutputDetail::Full:
            printLine = true;
            break;

        case ES_IterationOutputDetail::ObjectiveGapUpdatesAndNLPCalls:
            if(lineType == E_IterationLineType::PrimalNLP)
                printLine = true;
            break;

        default:
            break;
        }

        // The cuts of nonconvex constraints left in the dual problem, which the infeasibility repair can still remove,
        // so that a stop as infeasible after the repair shows whether there were any. Counted only when written
        bool isIterationLogActive = env->runRecord && env->runRecord->getIterationLog().isActive();
        int nonconvexCuts = -1;

        if(env->dualSolver && (isIterationLogActive || lineType == E_IterationLineType::DualRepair))
            nonconvexCuts = env->dualSolver->getNumberOfCutsOfNonconvexConstraints();

        // Every row is written to iterations.csv, also the ones that the console hides
        if(isIterationLogActive)
        {
            IterationRow row;
            row.iteration
                = env->results->getNumberOfIterations() > 0 ? env->results->getCurrentIteration()->iterationNumber : 0;
            row.number = iterationNumber;
            row.type = iterationDesc;
            row.kind = IterationLog::getKindName(lineType);
            row.isPrinted = printLine;
            row.time = totalTime;
            row.cutsAdded = dualCutsAdded;
            row.cutsTotal = dualCutsTotal;
            row.dualBound = dualObjectiveValue;
            row.primalBound = primalObjectiveValue;
            row.absoluteGap = absoluteObjectiveGap;
            row.relativeGap = relativeObjectiveGap;
            row.isGlobal = env->results->solutionIsGlobal;
            row.objectiveValue = currentObjectiveValue;
            row.maxConstraint = maxConstraintIndex;
            row.maxConstraintError = maxConstraintError;

            if(env->results->getNumberOfIterations() > 0)
            {
                row.exploredNodes = env->solutionStatistics.numberOfExploredNodes;
                row.openNodes = env->results->getCurrentIteration()->numberOfOpenNodes;
            }

            row.nonconvexCuts = nonconvexCuts;

            env->runRecord->getIterationLog().add(row);
        }

        // The iterations hidden by the iteration detail are written as debug messages, so that they are shown when
        // the console or file log level is Debug or Trace
        if(!printLine)
        {
            iterationsWithoutPrintoutCounter++;

            if(std::min(env->settings->getSetting<int>("Output.Console.LogLevel"),
                   env->settings->getSetting<int>("Output.File.LogLevel"))
                > static_cast<int>(E_LogLevel::Debug))
                return;
        }

        if(!firstIterationHeaderPrinted)
        {
            this->outputIterationDetailHeader();
        }

        if(printLine)
        {
            if(iterationPrintoutsSinceLastHeader > 75)
            {
                env->output->outputInfo("");
                this->outputIterationDetailHeader();
            }

            iterationsWithoutPrintoutCounter = 0;
            iterationPrintoutsSinceLastHeader++;
            lastIterationOutputTimeStamp = env->timing->getElapsedTime("Total");
        }

        auto outputLine = [&](const std::string& line)
        {
            if(printLine)
                env->output->outputInfo(line);
            else
                env->output->outputDebug(line);
        };

        std::string combDualCuts = "";

        if(lineType == E_IterationLineType::DualRepair)
        {
            combDualCuts = fmt::format("Relaxed constraints: {}. ", dualCutsAdded);

            if(nonconvexCuts >= 0)
                combDualCuts += fmt::format("Nonconvex cuts: {}. ", nonconvexCuts);

            combDualCuts += fmt::format("Total primal improvements after repair / reduction cut: {} / {}",
                env->solutionStatistics.numberOfPrimalImprovementsAfterInfeasibilityRepair,
                env->solutionStatistics.numberOfPrimalImprovementsAfterReductionCut);
        }
        else if(lineType == E_IterationLineType::DualReductionCut)
        {
            combDualCuts = fmt::format("Obj.cut: {:<4g}", primalObjectiveValue);
        }
        else if(dualCutsAdded > 0 && lineType != E_IterationLineType::BoundTightening)
        {
            combDualCuts = fmt::format("{:>4d} | {:<6d}", dualCutsAdded, dualCutsTotal);
        }

        std::string combObjectiveValue;
        if(env->problem->objectiveFunction->properties.isMinimize)
        {
            combObjectiveValue = fmt::format("{:>12s}{}| {:<12s}",
                Utilities::toStringFormat(dualObjectiveValue, "{:g}"), env->results->solutionIsGlobal ? " " : "*",
                Utilities::toStringFormat(primalObjectiveValue, "{:g}"));
        }
        else
        {
            combObjectiveValue
                = fmt::format("{:>12s} |{}{:<12s}", Utilities::toStringFormat(primalObjectiveValue, "{:g}"),
                    env->results->solutionIsGlobal ? " " : "*", Utilities::toStringFormat(dualObjectiveValue, "{:g}"));
        }

        std::string combObjectiveGap
            = fmt::format("{:>8s} | {:<8s}", Utilities::toStringFormat(absoluteObjectiveGap, "{:.1e}"),
                Utilities::toStringFormat(relativeObjectiveGap, "{:.1e}"));

        std::string combCurrSol;

        // The numbers of tightened variables of the original problem and of the dual problem are given instead of the
        // current solution, short enough to fit the column for up to seven digits
        if(lineType == E_IterationLineType::BoundTightening)
        {
            combCurrSol = fmt::format("{:>12s} | {} in dual", fmt::format("{} vars", dualCutsAdded), dualCutsTotal);
        }
        else if(std::isnan(currentObjectiveValue))
        {
            combCurrSol = fmt::format("{:>12s} | {}", "", "inf.");
        }
        else if(env->reformulatedProblem->properties.numberOfNonlinearConstraints == 0)
        {
            combCurrSol = fmt::format("{:>12g} | {}", currentObjectiveValue, 0.0);
        }
        else
        {
            combCurrSol
                = fmt::format("{:>12g} | {}: {:.2e}", currentObjectiveValue, maxConstraintIndex, maxConstraintError);
        }

        if(lineType == E_IterationLineType::DualRepair || lineType == E_IterationLineType::DualReductionCut)
        {
            env->output->outputDebug("");
            outputLine(fmt::format("{:>6d}: {:<10s}{:^10.2f}{:^13s}{:>27s}{:>19s}{:<32s}", iterationNumber,
                iterationDesc, totalTime, combDualCuts, "", "", ""));
            env->output->outputDebug("");
        }
        else
        {
            env->output->outputDebug("");
            outputLine(fmt::format("{:>6d}: {:<10s}{:^10.2f}{:>13s}{:>27s}{:>19s}{:<32s}", iterationNumber,
                iterationDesc, totalTime, combDualCuts, combObjectiveValue, combObjectiveGap, combCurrSol));
            env->output->outputDebug("");
        }

        if(env->results->getCurrentIteration()->numberOfExploredNodes > 0
            || env->results->getCurrentIteration()->numberOfOpenNodes > 0)
        {
            env->output->outputDebug(fmt::format("        Explored nodes: {}. Open nodes: {}.",
                env->solutionStatistics.numberOfExploredNodes, env->results->getCurrentIteration()->numberOfOpenNodes));
        }
    }
    catch(...)
    {
        env->output->outputError("        Cannot write iteration solution report!");
    }
}

void Report::outputIterationDetailMinimax(int iterationNumber, std::string iterationDesc, double totalTime,
    int dualCutsAdded, int dualCutsTotal, double dualObjectiveValue, double primalObjectiveValue,
    double absoluteObjectiveGap, double relativeObjectiveGap)
{
    try
    {
        std::string combDualCuts = "";

        if(dualCutsAdded > 0)
        {
            combDualCuts = fmt::format("{:>4d} | {:<6d}", dualCutsAdded, dualCutsTotal);
        }

        if(dualObjectiveValue != lastDualObjectiveValue)
        {
            lastDualObjectiveValue = dualObjectiveValue;
        }

        if(primalObjectiveValue != lastPrimalObjectiveValue)
        {
            lastPrimalObjectiveValue = primalObjectiveValue;
        }

        std::string combObjectiveValue
            = fmt::format("{:>12s} | {:<12s}", Utilities::toStringFormat(dualObjectiveValue, "{:g}"),
                Utilities::toStringFormat(primalObjectiveValue, "{:g}"));

        if(absoluteObjectiveGap != lastAbsoluteObjectiveGap)
        {
            lastAbsoluteObjectiveGap = absoluteObjectiveGap;
        }

        if(relativeObjectiveGap != lastRelativeObjectiveGap)
        {
            lastRelativeObjectiveGap = relativeObjectiveGap;
        }

        std::string combObjectiveGap
            = fmt::format("{:>8s} | {:<8s}", Utilities::toStringFormat(absoluteObjectiveGap, "{:.1e}"),
                Utilities::toStringFormat(relativeObjectiveGap, "{:.1e}"));

        env->output->outputInfo(fmt::format("{:6d}: {:<10s}{:^10.2f}{:13s}{:27s}{:19s}", iterationNumber, iterationDesc,
            totalTime, combDualCuts, combObjectiveValue, combObjectiveGap));

        // The rows of the interior point search, which has its own table
        if(env->runRecord && env->runRecord->getIterationLog().isActive())
        {
            IterationRow row;
            row.number = iterationNumber;
            row.type = iterationDesc;
            row.kind = "interior point";
            row.isPrinted = true;
            row.time = totalTime;
            row.cutsAdded = dualCutsAdded;
            row.cutsTotal = dualCutsTotal;
            row.dualBound = dualObjectiveValue;
            row.primalBound = primalObjectiveValue;
            row.absoluteGap = absoluteObjectiveGap;
            row.relativeGap = relativeObjectiveGap;

            env->runRecord->getIterationLog().add(row);
        }
    }
    catch(...)
    {
        env->output->outputError("Cannot write iteration solution report!");
    }
}

void Report::outputIterationDetailHeader()
{
    firstIterationHeaderPrinted = true;

#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo(
        "    Iteration     |  Time  |  Dual cuts  |     Objective value     |   Objective gap   |     Current "
        "solution");

    if(env->problem->objectiveFunction->properties.isMinimize)
    {
        env->output->outputInfo(
            "     #: type      |  tot.  |   + | tot.  |       dual | primal     |    abs. | rel.    |    obj.fn. | "
            "max.err.");
    }
    else
    {
        env->output->outputInfo(
            "     #: type      |  tot.  |   + | tot.  |     primal | dual       |    abs. | rel.    |    obj.fn. | "
            "max.err.");
    }

    env->output->outputInfo(
        "----------------------------------------------------------------------------------------------------"
        "----------------");
#else
    env->output->outputInfo(
        "    Iteration     │  Time  │  Dual cuts  │     Objective value     │   Objective gap   │     Current "
        "solution");

    if(env->problem->objectiveFunction->properties.isMinimize)
    {
        env->output->outputInfo(
            "     #: type      │  tot.  │   + | tot.  │       dual | primal     │    abs. | rel.    │    obj.fn. | "
            "max.err.");
    }
    else
    {
        env->output->outputInfo(
            "     #: type      │  tot.  │   + | tot.  │     primal | dual       │    abs. | rel.    │    obj.fn. | "
            "max.err.)");
    }

    env->output->outputInfo("╶─────────────────┴────────┴─────────────┴─────────────────────────┴───────────────────┴──"
                            "────────────────────────────╴");
#endif

    env->output->outputInfo("");
    iterationPrintoutsSinceLastHeader = 0;
}

void Report::outputIterationDetailHeaderMinimax()
{

#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo(
        "    Iteration      |  Time  |    Cuts     |     Objective value     |  Objective diff.   ");
    env->output->outputInfo("     #: type       |  tot.  |   + | tot.  |    problem | line srch  |    abs. | rel.    ");
    env->output->outputInfo("---------------------------------------------------------------------------------------");
#else
    env->output->outputInfo("    Iteration     │  Time  │    Cuts     │     Objective value     │  Objective diff.   ");
    env->output->outputInfo("     #: type      │  tot.  │   + | tot.  │    problem | line srch  │    abs. | rel.    ");
    env->output->outputInfo("╶─────────────────┴────────┴─────────────┴─────────────────────────┴──────────────────╴");
#endif
}

void Report::outputSolverHeader()
{
#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo("");
    env->output->outputInfo("- Supporting Hyperplane Optimization Toolkit (SHOT) "
                            "-------------------------------------------------------------------");
#else
    env->output->outputInfo("");
    env->output->outputInfo("- Supporting Hyperplane Optimization Toolkit (SHOT) "
                            "──────────────────────────────────────────────────────────────────╴");
#endif

    env->output->outputInfo("");

    env->output->outputInfo(fmt::format(" Andreas Lundell and Jan Kronqvist, Åbo Akademi University, Finland."));
    env->output->outputInfo(
        " See https://shotsolver.dev for more information, including contributors and utilized software libraries.");

    env->output->outputInfo("");

    // The hash of the sources that were built, which is newer than the one at configure time after later commits
    if(SHOT_VERSION_PATCH[0] != '0')
    {
        env->output->outputInfo(fmt::format(" Version: {}.{}.{}{}. Git hash: {}. Released: {}.", SHOT_VERSION_MAJOR,
            SHOT_VERSION_MINOR, SHOT_VERSION_PATCH, SHOT_VERSION_SUFFIX, SHOT_GITHASH_AT_BUILD, __DATE__));
    }
    else
    {
        env->output->outputInfo(fmt::format(" Version: {}.{}{}. Git hash: {}. Released: {}.", SHOT_VERSION_MAJOR,
            SHOT_VERSION_MINOR, SHOT_VERSION_SUFFIX, SHOT_GITHASH_AT_BUILD, __DATE__));
    }

    env->output->outputInfo("");
    env->output->outputInfo(" If you publish work using this software, please cite publications from "
                            "https://shotsolver.dev/publications, such as:");
    env->output->outputInfo("");
    env->output->outputInfo("  - A. Lundell, J. Kronqvist and T. Westerlund. The supporting hyperplane optimization "
                            "toolkit for convex MINLP.");
    env->output->outputInfo("    Journal of Global Optimization, 84(1):1-41, 2022. doi:10.1007/s10898-022-01128-0");
    env->output->outputInfo("");
    env->output->outputInfo("  - A. Lundell and J. Kronqvist. Polyhedral approximation strategies for nonconvex "
                            "mixed-integer nonlinear");
    env->output->outputInfo("    programming in SHOT. Journal of Global Optimization, 82(4):863-896, 2022. "
                            "doi:10.1007/s10898-021-01006-1");
    env->output->outputInfo("");
}

void Report::outputOptionsReport()
{
    env->output->outputInfo("");

#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo("- Options "
                            "------------------------------------------------------------------------------------------"
                            "-------------------");
#else
    env->output->outputInfo("- Options "
                            "──────────────────────────────────────────────────────────────────────────────────────────"
                            "──────────────────╴");
#endif

    env->output->outputInfo("");

    if(auto optionsFile = env->settings->getSetting<std::string>("Input.OptionsFile"); optionsFile == "")
    {
        env->output->outputDebug(" No options file specified.");
        env->output->outputDebug("");
    }
    else
    {
        env->output->outputInfo(fmt::format(" Options read from file:     {}", optionsFile));
        env->output->outputInfo("");
    }

    if(auto nonDefaultSettings = env->settings->getChangedSettings(); nonDefaultSettings.size() > 0)
    {
        env->output->outputInfo(" Non-default options:");
        env->output->outputInfo("");

        for(auto& S : nonDefaultSettings)
            env->output->outputInfo(fmt::format("  - {}", S));

        env->output->outputInfo("");
    }

    std::string cutAlgorithm, dualSolver;

    if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
        == ES_HyperplaneCutStrategy::ESH)
    {
        cutAlgorithm = "ESH";
    }
    else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
        == ES_HyperplaneCutStrategy::ECP)
    {
        cutAlgorithm = "ECP";
    }
    else if(static_cast<ES_HyperplaneCutStrategy>(env->settings->getSetting<int>("Dual.CutStrategy"))
        == ES_HyperplaneCutStrategy::OnlyExternal)
    {
        cutAlgorithm = "Only external cuts";
    }
    else
    {
        cutAlgorithm = "Unknown";
    }

    auto solver = static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver"));

#ifdef HAS_CPLEX
    if(solver == ES_MIPSolver::Cplex)
        dualSolver = "CPLEX";
#endif

#ifdef HAS_GUROBI
    if(solver == ES_MIPSolver::Gurobi)
        dualSolver = "Gurobi";
#endif

#ifdef HAS_CBC
    if(solver == ES_MIPSolver::Cbc)
        dualSolver = "Cbc";
#endif

#ifdef HAS_HIGHS
    if(solver == ES_MIPSolver::Highs)
        dualSolver = "HiGHS";
#endif

#ifdef HAS_SCIP
    if(solver == ES_MIPSolver::SCIP)
        dualSolver = "SCIP";
#endif

    switch(static_cast<E_SolutionStrategy>(env->results->usedSolutionStrategy))
    {
    case(E_SolutionStrategy::SingleTree):
        env->output->outputInfo(" Dual strategy:              Single-tree");
        env->output->outputInfo(fmt::format("  - cut algorithm:           {}", cutAlgorithm));
        break;
    case(E_SolutionStrategy::MultiTree):
        env->output->outputInfo(" Dual strategy:              Multi-tree");
        env->output->outputInfo(fmt::format("  - cut algorithm:           {}", cutAlgorithm));
        break;
    case(E_SolutionStrategy::NLP):
        env->output->outputInfo(" Dual strategy:              NLP version");
        env->output->outputInfo(fmt::format("  - cut algorithm:           {}", cutAlgorithm));
        break;
    case(E_SolutionStrategy::MIQP):
        env->output->outputInfo(" Dual strategy:              MIQP version");
        break;
    case(E_SolutionStrategy::MIQCQP):
        env->output->outputInfo(" Dual strategy:              Direct MIQCQP");
        break;
    case(E_SolutionStrategy::MILP):
        env->output->outputInfo(" Dual strategy:              Direct MILP");
        break;
    default:
        break;
    }

    int numberOfMIPThreads = env->dualSolver->MIPSolver->getNumberOfThreads();
    std::string threadDescription = (numberOfMIPThreads == 0) ? "automatic number of threads"
        : (numberOfMIPThreads == 1)                           ? "1 thread"
                                                              : fmt::format("{} threads", numberOfMIPThreads);

    env->output->outputInfo(fmt::format("  - solver:                  {} {} with {}", dualSolver,
        env->dualSolver->MIPSolver->getSolverVersion(), threadDescription));

    env->output->outputInfo("");

    env->output->outputInfo(fmt::format(" Primal NLP solver:          {}",
        (static_cast<ES_PrimalNLPSolver>(env->results->usedPrimalNLPSolver) == ES_PrimalNLPSolver::NotUsed)
            ? "none"
            : env->results->usedPrimalNLPSolverDescription));

    env->output->outputInfo("");

    if(env->settings->getSetting<bool>("Output.Debug.Enable"))
        env->output->outputInfo(fmt::format(
            " Debug directory:            {}", env->settings->getSetting<std::string>("Output.Debug.Path")));
}

void Report::outputModelingSystemReport(ES_ModelingSystem system, std::string filename)
{
#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo(
        "- Modeling system "
        "-----------------------------------------------------------------------------------------------------");
#else
    env->output->outputInfo(
        "- Modeling system "
        "────────────────────────────────────────────────────────────────────────────────────────────────────╴");
#endif

    env->output->outputInfo("");

    switch(system)
    {
    case(ES_ModelingSystem::GAMS):
        env->output->outputInfo(" Modeling system:            GAMS");
        break;
    case(ES_ModelingSystem::OSiL):
        env->output->outputInfo(" Modeling system:            OSiL");
        break;
    case(ES_ModelingSystem::AMPL):
        env->output->outputInfo(" Modeling system:            AMPL");
        break;
    case(ES_ModelingSystem::API):
        env->output->outputInfo(" Modeling system:            SHOT API");
        break;

    default:
        break;
    }

    if(filename != "")
        env->output->outputInfo(fmt::format(" Problem read from file:     {}", filename));

    env->output->outputInfo("");
}

namespace
{
    struct PresolveTechnique
    {
        PresolveStep total;
        int tighteningSteps = 0;
    };

    std::vector<PresolveTechnique> summarizePresolveTechniques(const std::vector<PresolveStep>& steps)
    {
        // Keep the execution order, combining follow-up tightening and repeated reduction rounds by technique.
        std::vector<PresolveTechnique> totals;

        for(const auto& step : steps)
        {
            auto it = totals.begin();

            while(it != totals.end() && it->total.type != step.type)
                ++it;

            if(it == totals.end())
            {
                totals.emplace_back();
                it = std::prev(totals.end());
                it->total.type = step.type;
                it->total.description = step.description;

                if(step.type == E_PresolveStepType::FeasibilityBased)
                    it->total.description = "Feasibility-based";
                else if(step.type == E_PresolveStepType::OptimalityBased)
                    it->total.description = "Optimality-based";
                else if(step.type == E_PresolveStepType::FoldFixedVariables)
                    it->total.description = "Fixed-variable folding";
            }

            if(step.numberOfTightenedVariables > 0)
                ++it->tighteningSteps;

            auto& total = it->total;
            total.numberOfTightenedVariables += step.numberOfTightenedVariables;
            total.numberOfFoldedVariables += step.numberOfFoldedVariables;
            total.numberOfRemovedConstraints += step.numberOfRemovedConstraints;
            total.numberOfRemovedConstraintSides += step.numberOfRemovedConstraintSides;
            total.numberOfAddedConstraints += step.numberOfAddedConstraints;
            total.numberOfTightenedCoefficients += step.numberOfTightenedCoefficients;
            total.numberOfSubstitutedVariables += step.numberOfSubstitutedVariables;
            total.numberOfReplacedExpressions += step.numberOfReplacedExpressions;
            total.numberOfAddedLinearizations += step.numberOfAddedLinearizations;
            total.numberOfContradictions += step.numberOfContradictions;

            if(!step.stopReason.empty())
                total.stopReason = step.stopReason;
        }

        return totals;
    }

    // A row of the presolve summary, with the label as " - label:"
    std::string formatPresolveRow(const std::string& label, const std::string& result)
    {
        return (fmt::format(" {:35s}{}", label.empty() ? "" : " - " + label + ":", result));
    }

    void writePresolveRow(const EnvironmentPtr& env, const std::string& label, const std::string& result)
    {
        env->output->outputInfo(formatPresolveRow(label, result));
    }

    // The entries are separated by commas and wrapped between entries within the 116-column console report
    void writePresolveList(const EnvironmentPtr& env, std::string label, const std::vector<std::string>& entries)
    {
        std::string line;

        for(const auto& name : entries)
        {
            if(!line.empty() && line.size() + 2 + name.size() > 80)
            {
                writePresolveRow(env, label, line);
                label.clear();
                line.clear();
            }

            if(!line.empty())
                line += ", ";

            line += name;
        }

        if(!line.empty())
            writePresolveRow(env, label, line);
    }

    void addPresolveChange(std::vector<std::string>& changes, int count, const char* singular, const char* plural)
    {
        if(count > 0)
            changes.push_back(fmt::format("{} {}", count, count == 1 ? singular : plural));
    }

    void writePresolveDetailLine(const EnvironmentPtr& env, const std::string& line, bool debug)
    {
        if(debug)
            env->output->outputDebug(line);
        else
            env->output->outputInfo(line);
    }

    // A label too long for its column is on a line of its own
    void writePresolveDetailRow(const EnvironmentPtr& env, bool debug, std::string label, const std::string& tightened,
        const std::string& work, const std::string& time)
    {
        if(label.size() >= 35)
        {
            writePresolveDetailLine(env, " " + label, debug);
            label.clear();
        }

        writePresolveDetailLine(env, fmt::format(" {:35s}{:20s} {:20s} {}", label, tightened, work, time), debug);
    }
} // namespace

std::string Report::describeBoundContradiction(const BoundContradiction& contradiction)
{
    const auto& C = contradiction;
    std::string description;
    bool isReasonUsed = false;

    auto formatValue = [](double value) { return (Utilities::toStringFormat(value, "{:g}", true, "inf")); };

    if(!C.variable.empty() && C.lowerBound && C.upperBound && C.domainLowerBound && C.domainUpperBound)
    {
        // A bound with an infinite side is a bound on the other side
        std::string bound = (*C.upperBound > 1e20) ? "the lower bound " + formatValue(*C.lowerBound)
            : (*C.lowerBound < -1e20)
            ? "the upper bound " + formatValue(*C.upperBound)
            : fmt::format("the bounds [{}, {}]", formatValue(*C.lowerBound), formatValue(*C.upperBound));

        description = C.constraint.empty() ? fmt::format("{} gets {}", C.variable, bound)
                                           : fmt::format("constraint {} gives {} {}", C.constraint, C.variable, bound);

        description += fmt::format(
            ", outside its domain [{}, {}]", formatValue(*C.domainLowerBound), formatValue(*C.domainUpperBound));
    }
    else if(!C.variable.empty())
    {
        // A bound of an expression of the variable, e.g., of a*x^2+b*x, that the reason describes
        description = C.constraint.empty() ? C.reason : fmt::format("constraint {}: {}", C.constraint, C.reason);
        isReasonUsed = true;
    }
    else
    {
        description = C.constraint.empty() ? "a constraint cannot be fulfilled"
                                           : fmt::format("constraint {} cannot be fulfilled", C.constraint);
    }

    if(!isReasonUsed && !C.reason.empty())
        description += fmt::format(" ({})", C.reason);

    if(C.technique.empty())
    {
        if(!description.empty())
            description[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(description[0])));
    }
    else
    {
        description = C.technique + ": " + description;
    }

    return (description + ".");
}

void Report::outputPresolveReport(const PresolveProblemSummary& summary, const ProblemPtr& problem)
{
    bool reformulated = problem->properties.isReformulated;
    env->output->outputInfo("");
    env->output->outputInfo(
        fmt::format(" {:35s}{:.2f} s", reformulated ? "Reformulated problem:" : "Original problem:", summary.time));

    if(env->results->isInfeasibilityProven)
    {
        writePresolveRow(env, "Infeasible", "Presolve proved the problem infeasible.");

        if(summary.firstContradiction)
            writePresolveRow(env, "Cause", describeBoundContradiction(*summary.firstContradiction));
    }
    else if(summary.numberOfContradictions > 0)
    {
        if(problem->hasArtificialBounds() || env->problem->hasArtificialBounds())
            env->output->outputWarning(
                formatPresolveRow("Bound contradiction", "Artificial bounds prevent an infeasibility proof."));
        else
            env->output->outputWarning(
                formatPresolveRow("Bound contradiction", "SHOT continues with Presolve.TerminateIfInfeasible off."));

        if(summary.firstContradiction)
            env->output->outputWarning(
                formatPresolveRow("Cause", describeBoundContradiction(*summary.firstContradiction)));
    }

    if(env->tasks->isTerminated())
        writePresolveRow(env, "Stopped early", "Solver termination requested.");

    std::vector<std::string> unchanged;

    for(const auto& technique : summarizePresolveTechniques(summary.steps))
    {
        const auto& total = technique.total;
        std::vector<std::string> changes;

        if(total.type == E_PresolveStepType::Monotonicity)
            addPresolveChange(changes, total.numberOfTightenedVariables, "variable fixed", "variables fixed");
        else if(technique.tighteningSteps > 1)
            changes.push_back(fmt::format("{} variable tightenings across {} steps", total.numberOfTightenedVariables,
                technique.tighteningSteps));
        else
            addPresolveChange(changes, total.numberOfTightenedVariables, "variable tightened", "variables tightened");

        addPresolveChange(changes, total.numberOfFoldedVariables, "variable folded", "variables folded");
        addPresolveChange(changes, total.numberOfSubstitutedVariables, "variable substituted", "variables substituted");
        addPresolveChange(changes, total.numberOfReplacedExpressions, "expression replaced", "expressions replaced");
        addPresolveChange(changes, total.numberOfRemovedConstraints, "constraint removed", "constraints removed");
        addPresolveChange(
            changes, total.numberOfRemovedConstraintSides, "constraint side removed", "constraint sides removed");
        addPresolveChange(changes, total.numberOfAddedConstraints, "constraint added", "constraints added");
        addPresolveChange(
            changes, total.numberOfTightenedCoefficients, "coefficient tightened", "coefficients tightened");
        addPresolveChange(changes, total.numberOfAddedLinearizations, "linearization added", "linearizations added");
        addPresolveChange(changes, total.numberOfContradictions, "bound contradiction", "bound contradictions");

        if(!changes.empty())
            writePresolveList(env, total.description, changes);
        else if(total.stopReason.empty())
            unchanged.push_back(total.description);

        if(!total.stopReason.empty())
            writePresolveRow(env, "Stopped early", fmt::format("{} ({})", total.description, total.stopReason));
    }

    if(summary.steps.empty() && !env->tasks->isTerminated())
        writePresolveRow(env, "Techniques", "None run");

    if(!reformulated && summary.numberOfRounds > 0)
    {
        const auto& original = env->problem->properties;
        const auto& presolved = problem->properties;

        if(original.numberOfNumericConstraints != presolved.numberOfNumericConstraints)
            writePresolveRow(env, "Constraints",
                fmt::format("{} -> {}", original.numberOfNumericConstraints, presolved.numberOfNumericConstraints));

        if(original.getClassification() != presolved.getClassification())
            writePresolveRow(env, "Problem class",
                fmt::format("{} -> {}", original.getClassification(), presolved.getClassification()));
    }

    if(summary.objectiveLowerBound && summary.objectiveUpperBound)
    {
        double lower = *summary.objectiveLowerBound;
        double upper = *summary.objectiveUpperBound;

        if(problem->objectiveFunction->direction != env->problem->objectiveFunction->direction)
        {
            std::swap(lower, upper);
            lower = -lower;
            upper = -upper;
        }

        const auto& original = env->presolveSummary.originalProblem;

        if(!reformulated || !original.objectiveLowerBound || !original.objectiveUpperBound
            || lower > *original.objectiveLowerBound || upper < *original.objectiveUpperBound)
            writePresolveRow(env, "Objective bounds", fmt::format("[{:g}, {:g}]", lower, upper));
    }

    writePresolveList(env, "No change", unchanged);

    if(!summary.steps.empty() && env->output->isDebugActive())
        outputPresolveDetails(summary.steps, reformulated, true);
}

void Report::outputPresolveReport(const std::vector<PresolveStep>& steps, bool isReformulatedProblem)
{
    outputPresolveDetails(steps, isReformulatedProblem, false);
}

void Report::outputPresolveDetails(const std::vector<PresolveStep>& steps, bool isReformulatedProblem, bool debug)
{
    writePresolveDetailLine(env, "", debug);

    if(steps.empty())
    {
        writePresolveDetailLine(env,
            fmt::format(
                " Presolve is not used on the {} problem.", isReformulatedProblem ? "reformulated" : "original"),
            debug);
        return;
    }

    writePresolveDetailRow(env, debug,
        isReformulatedProblem ? "Reformulated problem:" : "Original problem:", "Variables tightened", "Work",
        "Time (s)");

    for(auto& S : steps)
    {
        std::string work;

        // The reductions do not tighten bounds, so they show what they changed instead
        std::string tightened = fmt::format("{}", S.numberOfTightenedVariables);

        switch(S.type)
        {
        case E_PresolveStepType::FeasibilityBased:
            work = fmt::format("{} {}", S.numberOfPasses, S.numberOfPasses == 1 ? "pass" : "passes");
            break;
        case E_PresolveStepType::OptimalityBased:
            work = fmt::format("{} LP {}", S.numberOfPasses, S.numberOfPasses == 1 ? "problem" : "problems");
            break;
        case E_PresolveStepType::Callback:
            // A Presolve callback in a round of the reductions can also change the constraints
            if(S.round > 0)
            {
                work = fmt::format("{} removed, {} added",
                    S.numberOfRemovedConstraints + S.numberOfRemovedConstraintSides, S.numberOfAddedConstraints);
            }

            break;
        case E_PresolveStepType::FoldFixedVariables:
            tightened = "";
            work = fmt::format(
                "{} {} folded", S.numberOfFoldedVariables, S.numberOfFoldedVariables == 1 ? "variable" : "variables");
            break;
        case E_PresolveStepType::RedundantConstraints:
            tightened = "";
            work = fmt::format("{} removed, {} {}", S.numberOfRemovedConstraints, S.numberOfRemovedConstraintSides,
                S.numberOfRemovedConstraintSides == 1 ? "side" : "sides");
            break;
        case E_PresolveStepType::BigM:
            work = fmt::format("{} {}", S.numberOfTightenedCoefficients,
                S.numberOfTightenedCoefficients == 1 ? "coefficient" : "coefficients");
            break;
        case E_PresolveStepType::ProportionalVariables:
            work = fmt::format("{} substituted", S.numberOfSubstitutedVariables);
            break;
        case E_PresolveStepType::Monotonicity:
            tightened = "";
            work = fmt::format("{} fixed", S.numberOfTightenedVariables);
            break;
        case E_PresolveStepType::Substitution:
            tightened = "";
            work = fmt::format("{} substituted", S.numberOfSubstitutedVariables);
            break;
        case E_PresolveStepType::DefinedExpressions:
            tightened = "";
            work = fmt::format("{} replaced", S.numberOfReplacedExpressions);
            break;
        case E_PresolveStepType::Probing:
            work = fmt::format("{} probed", S.numberOfPasses);
            break;
        case E_PresolveStepType::InitialPOA:
            tightened = "";
            work = fmt::format("{} {}", S.numberOfAddedLinearizations,
                S.numberOfAddedLinearizations == 1 ? "linearization" : "linearizations");
            break;
        }

        // The first round of the reductions follows the bound tightening, and the later ones are numbered
        std::string description = (S.round > 1) ? fmt::format("{}, round {}", S.description, S.round) : S.description;

        writePresolveDetailRow(env, debug, " - " + description + ":", tightened, work, fmt::format("{:.2f}", S.time));

        if(S.objectiveCutoff)
            writePresolveDetailLine(
                env, fmt::format("      with the objective cutoff {:g}", *S.objectiveCutoff), debug);

        if(S.numberOfDirectionalSolves > 0)
        {
            writePresolveDetailLine(env,
                fmt::format("      with {} {} minimizing or maximizing a variable", S.numberOfDirectionalSolves,
                    S.numberOfDirectionalSolves == 1 ? "problem" : "problems"),
                debug);
        }

        if(S.numberOfContradictions > 0)
        {
            writePresolveDetailLine(env,
                fmt::format("      {} bounds would have emptied the domains of variables", S.numberOfContradictions),
                debug);
        }

        if(!S.stopReason.empty())
            writePresolveDetailLine(env, fmt::format("      stopped: {}", S.stopReason), debug);
    }
}

namespace
{
    std::string describeObjective(const ObjectiveFunctionProperties& objective)
    {
        std::string description;

        switch(objective.classification)
        {
        case(E_ObjectiveFunctionClassification::Linear):
            description = "linear";
            break;

        case(E_ObjectiveFunctionClassification::Quadratic):
            description = "quadratic";
            break;

        case(E_ObjectiveFunctionClassification::QuadraticConsideredAsNonlinear):
            description = "quadratic but considered as nonlinear";
            break;

        case(E_ObjectiveFunctionClassification::Signomial):
            description = "signomial";
            break;

        case(E_ObjectiveFunctionClassification::Nonlinear):
            description = "nonlinear";
            break;

        case(E_ObjectiveFunctionClassification::GeneralizedSignomial):
            description = "generalized signomial";
            break;

        case(E_ObjectiveFunctionClassification::Nonalgebraic):
            description = "nonalgebraic";
            break;

        default:
            description = "unknown";
            break;
        }

        switch(objective.convexity)
        {
        case(E_Convexity::Linear):
            break;

        case(E_Convexity::Convex):
            description += ", convex";
            break;

        case(E_Convexity::Concave):
            description += ", concave";
            break;

        case(E_Convexity::Nonconvex):
            description += ", nonconvex";
            break;

        default:
            break;
        }

        return (description);
    }

    // A column of the problem instance report: the original, presolved or reformulated problem
    struct ModelColumn
    {
        const char* heading;
        const Problem* problem;
        std::string classification;
        std::string objectiveType;
        size_t width;
    };

    ModelColumn createModelColumn(const char* heading, const ProblemPtr& problem)
    {
        auto classification = problem->properties.getClassification();
        auto objectiveType = describeObjective(problem->objectiveFunction->properties);
        // Keep the customary spacing, allowing extra room for longer classifications.
        size_t width = std::max({ size_t(21), classification.size() + 1, objectiveType.size() + 1 });
        return (ModelColumn { heading, problem.get(), std::move(classification), std::move(objectiveType), width });
    }

    // A row with a value for each column, where the last value is not padded
    void writeModelRow(const EnvironmentPtr& env, const char* label, const std::vector<ModelColumn>& columns,
        const std::vector<std::string>& values)
    {
        std::string row = fmt::format(" {:35s}", label);

        for(size_t i = 0; i < columns.size(); i++)
        {
            if(i + 1 == columns.size())
                row += values[i];
            else
                row += fmt::format("{:{}}", values[i], columns[i].width);
        }

        env->output->outputInfo(row);
    }

    // A row of counts, which is left out if they are all zero
    void writeModelCounts(const EnvironmentPtr& env, const char* label, const std::vector<ModelColumn>& columns,
        const std::vector<int>& counts)
    {
        bool hasNonzeroCount = false;
        std::vector<std::string> values;

        for(int count : counts)
        {
            hasNonzeroCount = hasNonzeroCount || (count != 0);
            values.push_back(std::to_string(count));
        }

        if(hasNonzeroCount)
            writeModelRow(env, label, columns, values);
    }

    void writeModelCount(const EnvironmentPtr& env, const char* label, const std::vector<ModelColumn>& columns,
        int ProblemProperties::* count)
    {
        std::vector<int> counts;

        for(const auto& column : columns)
            counts.push_back(column.problem->properties.*count);

        writeModelCounts(env, label, columns, counts);
    }

    void writeTransformation(const EnvironmentPtr& env, const char* label, size_t resultColumn, int count)
    {
        env->output->outputInfo(fmt::format(" {:{}}{}", label, resultColumn, count));
    }
} // namespace

void Report::outputProblemInstanceReport()
{
    std::vector<ModelColumn> columns;
    columns.push_back(createModelColumn("Original", env->problem));

    if(env->isPresolved && env->presolvedProblem)
        columns.push_back(createModelColumn("Presolved", env->presolvedProblem));

    bool isReformulated = env->reformulatedProblem && env->problem != env->reformulatedProblem;

    if(isReformulated)
        columns.push_back(createModelColumn("Reformulated", env->reformulatedProblem));

    env->output->outputInfo("");

#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo(
        "- Problem instance "
        "----------------------------------------------------------------------------------------------------");
#else
    env->output->outputInfo(
        "- Problem instance "
        "───────────────────────────────────────────────────────────────────────────────────────────────────╴");
#endif

    env->output->outputInfo("");

    std::vector<std::string> headings;
    std::vector<std::string> classifications;
    std::vector<std::string> directions;
    std::vector<std::string> objectiveTypes;
    std::vector<int> numbersOfConstraints;
    std::vector<int> numbersOfLinearConstraints;
    bool hasSpecialOrderedSets = false;

    for(const auto& column : columns)
    {
        const auto& properties = column.problem->properties;

        headings.push_back(column.heading);
        classifications.push_back(column.classification);
        directions.push_back(column.problem->objectiveFunction->properties.isMinimize ? "minimize" : "maximize");
        objectiveTypes.push_back(column.objectiveType);
        numbersOfConstraints.push_back(
            properties.numberOfNumericConstraints - (isReformulated ? 0 : properties.numberOfAddedLinearizations));
        numbersOfLinearConstraints.push_back(
            properties.numberOfLinearConstraints - properties.numberOfAddedLinearizations);
        hasSpecialOrderedSets = hasSpecialOrderedSets || (properties.numberOfSpecialOrderedSets > 0);
    }

    writeModelRow(env, "", columns, headings);
    env->output->outputInfo("");
    writeModelRow(env, "Problem classification:", columns, classifications);

    env->output->outputInfo("");
    writeModelRow(env, "Objective function direction:", columns, directions);
    writeModelRow(env, "Objective function type:", columns, objectiveTypes);

    env->output->outputInfo("");
    writeModelCounts(env, "Number of constraints:", columns, numbersOfConstraints);
    writeModelCounts(env, " - linear:", columns, numbersOfLinearConstraints);

    if(columns.size() > 1)
    {
        writeModelCount(env, " - convex quadratic:", columns, &ProblemProperties::numberOfConvexQuadraticConstraints);
        writeModelCount(
            env, " - nonconvex quadratic:", columns, &ProblemProperties::numberOfNonconvexQuadraticConstraints);
        writeModelCount(env, " - convex nonlinear:", columns, &ProblemProperties::numberOfConvexNonlinearConstraints);
        writeModelCount(
            env, " - nonconvex nonlinear:", columns, &ProblemProperties::numberOfNonconvexNonlinearConstraints);
    }
    else
    {
        writeModelCount(env, " - quadratic:", columns, &ProblemProperties::numberOfQuadraticConstraints);
        writeModelCount(env, " - nonlinear:", columns, &ProblemProperties::numberOfNonlinearConstraints);
    }

    writeModelCount(env, " - added linearizations:", columns, &ProblemProperties::numberOfAddedLinearizations);

    env->output->outputInfo("");
    writeModelCount(env, "Number of variables:", columns, &ProblemProperties::numberOfVariables);
    writeModelCount(env, " - real:", columns, &ProblemProperties::numberOfRealVariables);
    writeModelCount(env, " - binary:", columns, &ProblemProperties::numberOfBinaryVariables);
    writeModelCount(env, " - integer:", columns, &ProblemProperties::numberOfIntegerVariables);
    writeModelCount(env, " - semicontinuous:", columns, &ProblemProperties::numberOfSemicontinuousVariables);
    writeModelCount(env, " - semiinteger:", columns, &ProblemProperties::numberOfSemiintegerVariables);

    if(columns.size() > 1)
        writeModelCount(env, " - nonlinear:", columns, &ProblemProperties::numberOfNonlinearVariables);

    if(hasSpecialOrderedSets)
    {
        env->output->outputInfo("");
        writeModelCount(
            env, "Number of special ordered sets:", columns, &ProblemProperties::numberOfSpecialOrderedSets);
    }

    if(env->results->auxiliaryVariablesIntroduced.size() > 0)
    {
        size_t resultColumn = 35;

        for(const auto& column : columns)
        {
            if(&column == &columns.back() && isReformulated)
                break;

            resultColumn += column.width;
        }

        int totalNumberOfTransformations = 0;

        for(auto& AUXVAR : env->results->auxiliaryVariablesIntroduced)
            totalNumberOfTransformations += AUXVAR.second;

        env->output->outputInfo("");

        writeTransformation(env, "Number of transformations performed:", resultColumn, totalNumberOfTransformations);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::NonlinearObjectiveFunction);
            value > 0)
            writeTransformation(env, " - epigraph:", resultColumn, value);

        if(auto value
            = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::NonlinearExpressionPartitioning);
            value > 0)
            writeTransformation(env, " - nonlinear expression partitioning:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::MonomialTermsPartitioning);
            value > 0)
            writeTransformation(env, " - monomial terms partitioning:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::SignomialTermsPartitioning);
            value > 0)
            writeTransformation(env, " - signomial terms partitioning:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::SquareTermsPartitioning);
            value > 0)
            writeTransformation(env, " - square terms partitioning:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::ContinuousBilinear);
            value > 0)
            writeTransformation(env, " - continuous bilinear term extraction:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryBilinear); value > 0)
            writeTransformation(env, " - binary bilinear term reformulation:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryContinuousBilinear);
            value > 0)
            writeTransformation(env, " - binary/continuous bilinear term reformulation:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::IntegerBilinear); value > 0)
            writeTransformation(env, " - integer bilinear term reformulation:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomial); value > 0)
            writeTransformation(env, " - binary monomial term reformulation:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::BinaryMonomialFactor);
            value > 0)
            writeTransformation(env, " - factored binary monomial reformulation:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::AbsoluteValue); value > 0)
            writeTransformation(env, " - absolute value reformulation:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::AbsoluteValueSign);
            value > 0)
            writeTransformation(env, " - absolute value upper bound (binary):", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::EigenvalueDecomposition);
            value > 0)
            writeTransformation(env, " - quadratic eigenvalue decomposition:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::LDLDecomposition); value > 0)
            writeTransformation(env, " - quadratic LDL decomposition:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::LinearArgument); value > 0)
            writeTransformation(env, " - linear arguments of nonlinear expressions:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::QuadraticArgument);
            value > 0)
            writeTransformation(env, " - quadratic arguments of nonlinear expressions:", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::Complementarity); value > 0)
            writeTransformation(env, " - complementarity constraints (binary):", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::ComplementaritySOS1);
            value > 0)
            writeTransformation(env, " - complementarity constraints (SOS1):", resultColumn, value);

        if(auto value = env->results->getAuxiliaryVariableCounter(E_AuxiliaryVariableType::SpecialOrderedSet1);
            value > 0)
            writeTransformation(env, " - SOS1 sets as binaries:", resultColumn, value);
    }
}

void Report::outputSolutionReport()
{
    env->output->outputInfo("");

#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo(
        "- Solution report "
        "-----------------------------------------------------------------------------------------------------");
#else
    env->output->outputInfo(
        "- Solution report "
        "────────────────────────────────────────────────────────────────────────────────────────────────────╴");
#endif

    env->output->outputInfo("");

    bool primalSolutionFound = env->results->hasPrimalSolution();

    if(env->results->terminationReasonDescription != "")
        env->output->outputInfo(fmt::format(" {}", env->results->terminationReasonDescription));

    env->output->outputInfo("");

    switch(env->results->getModelReturnStatus())
    {
    case E_ModelReturnStatus::OptimalGlobal:
        env->output->outputInfo(" Globally optimal primal solution found.");
        break;
    case E_ModelReturnStatus::FeasibleSolution:
        if(env->reformulatedProblem->properties.convexity == E_ProblemConvexity::Convex)
            env->output->outputInfo(
                " Feasible primal solution found to convex problem. Can not guarantee optimality to the given "
                "termination criteria.");
        else
            env->output->outputInfo(
                " Feasible primal solution found to nonconvex problem. Can not guarantee optimality to the given "
                "termination criteria.");
        break;
    case E_ModelReturnStatus::InfeasibleLocal:
        env->output->outputInfo(
            " Problem found to be infeasible, but globality could not be verified since the problem seems to be "
            "nonconvex.");
        break;
    case E_ModelReturnStatus::InfeasibleGlobal:
        env->output->outputInfo(" Problem is infeasible.");
        break;
    case E_ModelReturnStatus::Unbounded:
        env->output->outputInfo(" Problem is unbounded, but a primal solution was found.");
        break;
    case E_ModelReturnStatus::UnboundedNoSolution:
        env->output->outputInfo(" Problem is unbounded, and no primal solution was found.");
        break;
    case E_ModelReturnStatus::NoSolutionReturned:
        env->output->outputInfo(" No solution found. Try modifying the termination criteria.");
        break;
    case E_ModelReturnStatus::ErrorUnknown:
        env->output->outputInfo(" An error occurred, but a primal solution was found.");
        break;
    case E_ModelReturnStatus::NotSet:
    case E_ModelReturnStatus::ErrorNoSolution:
        env->output->outputInfo(" An error occurred, and no primal solution was found.");
    };

    if(auto convexityDescription = env->results->getUserSpecifiedConvexityDescription(); convexityDescription != "")
        env->output->outputInfo(fmt::format(" {}.", convexityDescription));

    env->output->outputInfo("");

    // Warn the user if variables are at maximum bound limits
    if(primalSolutionFound)
    {
        bool variablesAreBounded = true;
        double minLBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
        double maxUBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");
        double minLBInt = env->settings->getSetting<double>("Model.Variables.Integer.MinimumLowerBound");
        double maxUBInt = env->settings->getSetting<double>("Model.Variables.Integer.MaximumUpperBound");

        if(minLBInt == 0)
            minLBInt = -maxUBInt; // In case a min lower bound of zero is used, we do not want to give false warnings

        for(auto& V : env->problem->realVariables)
        {
            if(env->results->primalSolution.at(V->getIndex()) == minLBCont
                || env->results->primalSolution.at(V->getIndex()) == maxUBCont)
            {
                variablesAreBounded = false;
                break;
            }
        }

        if(variablesAreBounded)
        {
            for(auto& V : env->problem->integerVariables)
            {
                if(env->results->primalSolution.at(V->getIndex()) == minLBInt
                    || env->results->primalSolution.at(V->getIndex()) == maxUBInt)
                {
                    variablesAreBounded = false;
                    break;
                }
            }
        }

        if(!variablesAreBounded)
        {
            env->output->outputInfo(
                " Warning! Solution point is at maximum variable bounds. Problem might be artificially bounded.");
            env->output->outputInfo("");
        }
    }

    if(env->problem->objectiveFunction->properties.isMinimize)
    {
        env->output->outputInfo(fmt::format(" Objective bound (minimization) [dual, primal]:  [{:g}, {:g}].",
            env->results->getGlobalDualBound(), env->results->getPrimalBound()));
    }
    else
    {
        env->output->outputInfo(fmt::format(" Objective bound (maximization) [primal, dual]:  [{:g}, {:g}].",
            env->results->getPrimalBound(), env->results->getGlobalDualBound()));
    }

    env->output->outputInfo(fmt::format(" Objective gap absolute / relative:              {:g} / {:g}.",
        env->results->getAbsoluteGlobalObjectiveGap(), env->results->getRelativeGlobalObjectiveGap()));
    env->output->outputInfo(fmt::format(" Primal-dual integral / average gap:             {:.4g} s / {:.4g} %.",
        env->results->getPrimalDualIntegral(), 100.0 * env->results->getAveragePrimalDualGap()));

    if(auto primalIntegral = env->results->getPrimalIntegral())
    {
        env->output->outputInfo(fmt::format(" Primal integral / average gap:                  {:.4g} s / {:.4g} %.",
            *primalIntegral, 100.0 * env->results->getAveragePrimalGap().value_or(1.0)));
    }

    if(auto dualIntegral = env->results->getDualIntegral())
    {
        env->output->outputInfo(fmt::format(" Dual integral / average gap:                    {:.4g} s / {:.4g} %.",
            *dualIntegral, 100.0 * env->results->getAverageDualGap().value_or(1.0)));
    }

    if(!env->results->isDualBoundIntegralReliable())
    {
        env->output->outputInfo(fmt::format(" The primal-dual {}not reliable, since {}.",
            env->results->getDualIntegral() ? "and dual integrals are " : "integral is ",
            env->results->hasPrimalBoundPassedGlobalDualBound
                ? "the dual bound was not valid"
                : "the dual bound passed the reference primal bound, or the reference is not feasible"));
    }

    if(env->results->boundHistory.hasPrimalBoundPassedPrimalReference())
        env->output->outputInfo(" The primal bound passed the reference primal bound, which is thus not optimal.");

    if(env->results->boundHistory.hasDualBoundPassedDualReference())
        env->output->outputInfo(" The global dual bound passed the reference dual bound.");

    env->output->outputInfo("");

    std::vector<std::string> fulfilled;
    std::vector<std::string> unfulfilled;

    if(env->results->isAbsoluteObjectiveGapToleranceMet())
    {
        fulfilled.push_back(fmt::format("  - absolute objective gap tolerance             {:g} <= {:g}",
            env->results->getAbsoluteGlobalObjectiveGap(),
            env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute")));
    }
    else
    {
        unfulfilled.push_back(fmt::format("  - absolute objective gap tolerance             {:g} > {:g}",
            env->results->getAbsoluteGlobalObjectiveGap(),
            env->settings->getSetting<double>("Termination.ObjectiveGap.Absolute")));
    }

    if(env->results->isRelativeObjectiveGapToleranceMet())
    {
        fulfilled.push_back(fmt::format("  - relative objective gap tolerance             {:g} <= {:g}",
            env->results->getRelativeGlobalObjectiveGap(),
            env->settings->getSetting<double>("Termination.ObjectiveGap.Relative")));
    }
    else
    {
        unfulfilled.push_back(fmt::format("  - relative objective gap tolerance             {:g} > {:g}",
            env->results->getRelativeGlobalObjectiveGap(),
            env->settings->getSetting<double>("Termination.ObjectiveGap.Relative")));
    }

    // There are no iterations if SHOT terminated before solving the problem, e.g., since bound tightening showed that
    // it is infeasible
    int numberOfIterations = env->results->getNumberOfIterations();

    if(numberOfIterations > 0
        && static_cast<ES_TreeStrategy>(env->settings->getSetting<int>("Dual.TreeStrategy"))
            != ES_TreeStrategy::SingleTree)
    {
        if(env->results->getCurrentIteration()->maxDeviation
            <= env->settings->getSetting<double>("Termination.ConstraintTolerance"))
        {
            fulfilled.push_back(fmt::format("  - maximal constraint tolerance                 {:g} <= {:g}",
                env->results->getCurrentIteration()->maxDeviation,
                env->settings->getSetting<double>("Termination.ConstraintTolerance")));
        }
        else
        {
            unfulfilled.push_back(fmt::format("  - maximal constraint tolerance                 {:g} > {:g}",
                env->results->getCurrentIteration()->maxDeviation,
                env->settings->getSetting<double>("Termination.ConstraintTolerance")));
        }
    }

    int iterationNumber = numberOfIterations > 0 ? env->results->getCurrentIteration()->iterationNumber : 0;

    if(int iterLim = env->settings->getSetting<int>("Termination.IterationLimit"); iterationNumber > iterLim)
    {
        fulfilled.push_back(
            fmt::format("  - iteration limit                              {} > {}", iterationNumber, iterLim));
    }
    else
    {
        unfulfilled.push_back(
            fmt::format("  - iteration limit                              {} <= {}", iterationNumber, iterLim));
    }

    auto timeLimit = env->settings->getSetting<double>("Termination.TimeLimit");

    if(auto totalTime = env->timing->getElapsedTime("Total"); totalTime > timeLimit)
    {
        fulfilled.push_back(
            fmt::format("  - solution time limit (s)                      {:g} > {:g}", totalTime, timeLimit));
    }
    else
    {
        unfulfilled.push_back(
            fmt::format("  - solution time limit (s)                      {:g} <= {:g}", totalTime, timeLimit));
    }

    env->output->outputInfo(" Fulfilled termination criteria: ");

    for(auto const& COND : fulfilled)
        env->output->outputInfo(COND);

    env->output->outputInfo("");

    env->output->outputInfo(" Unfulfilled termination criteria:");

    for(auto const& COND : unfulfilled)
        env->output->outputInfo(COND);

    env->output->outputInfo("");

    env->output->outputInfo(fmt::format(
        " Dual problems solved in main step:              {}", env->solutionStatistics.getNumberOfTotalDualProblems()));

    if(env->solutionStatistics.numberOfProblemsLP > 0)
    {
        env->output->outputInfo(fmt::format(
            "  - LP problems                                  {}", env->solutionStatistics.numberOfProblemsLP));
    }

    if(env->solutionStatistics.numberOfProblemsQP > 0)
    {
        env->output->outputInfo(fmt::format(
            "  - QP problems                                  {}", env->solutionStatistics.numberOfProblemsQP));
    }

    if(env->solutionStatistics.numberOfProblemsQCQP > 0)
    {
        env->output->outputInfo(fmt::format(
            "  - QCQP problems                                {}", env->solutionStatistics.numberOfProblemsQCQP));
    }

    if(env->solutionStatistics.numberOfProblemsOptimalMILP > 0)
    {
        env->output->outputInfo(fmt::format("  - MILP problems, optimal                       {}",
            env->solutionStatistics.numberOfProblemsOptimalMILP));
    }

    if(env->solutionStatistics.numberOfProblemsFeasibleMILP > 0)
    {
        env->output->outputInfo(fmt::format("  - MILP problems, feasible                      {}",
            env->solutionStatistics.numberOfProblemsFeasibleMILP));
    }

    if(env->solutionStatistics.numberOfProblemsOptimalMIQP > 0)
    {
        env->output->outputInfo(fmt::format("  - MIQP problems, optimal                       {}",
            env->solutionStatistics.numberOfProblemsOptimalMIQP));
    }

    if(env->solutionStatistics.numberOfProblemsFeasibleMIQP > 0)
    {
        env->output->outputInfo(fmt::format("  - MIQP problems, feasible                      {}",
            env->solutionStatistics.numberOfProblemsFeasibleMIQP));
    }

    env->output->outputInfo("");

    if(env->solutionStatistics.numberOfExploredNodes > 0)
    {
        env->output->outputInfo(fmt::format(
            " Number of explored nodes:                       {}", env->solutionStatistics.numberOfExploredNodes));
        env->output->outputInfo("");
    }

    if(env->solutionStatistics.numberOfProblemsMinimaxLP > 0)
    {
        env->output->outputInfo(" Problems solved during interior point search:");
        env->output->outputInfo(fmt::format(
            " - LP problems:                                  {}", env->solutionStatistics.numberOfProblemsMinimaxLP));
        env->output->outputInfo("");
    }

    if(env->solutionStatistics.numberOfProblemsFixedNLP > 0)
    {
        env->output->outputInfo(fmt::format(
            " Fixed primal NLP problems solved:               {}", env->solutionStatistics.numberOfProblemsFixedNLP));
        env->output->outputInfo("");
    }

    if(env->results->hasPrimalSolution())
    {
        env->output->outputInfo(fmt::format(
            " {:<48}{:d}", "Number of primal solutions found:", env->solutionStatistics.numberOfFoundPrimalSolutions));

        for(auto& S : env->results->primalSolutionSourceStatistics)
        {
            std::string sourceDesc;

            switch(S.first)
            {
            case E_PrimalSolutionSource::Rootsearch:
                sourceDesc = "root search";
                break;
            case E_PrimalSolutionSource::RootsearchFixedIntegers:
                sourceDesc = "root search with fixed integers";
                break;
            case E_PrimalSolutionSource::NLPFixedIntegers:
                sourceDesc = "NLP problem with fixed integers";
                break;
            case E_PrimalSolutionSource::MIPSolutionPool:
                sourceDesc = "MILP solution pool";
                break;
            case E_PrimalSolutionSource::LPFixedIntegers:
                sourceDesc = "LP problem with fixed integers";
                break;
            case E_PrimalSolutionSource::MIPCallback:
                sourceDesc = "MIP callback";
                break;
            case E_PrimalSolutionSource::InteriorPointSearch:
                sourceDesc = "Interior point search";
                break;
            case E_PrimalSolutionSource::FeasibilityPump:
                sourceDesc = "feasibility pump";
                break;
            case E_PrimalSolutionSource::NLPDiving:
                sourceDesc = "NLP diving";
                break;
            case E_PrimalSolutionSource::FeasibilityRestart:
                sourceDesc = "feasibility-directed restart";
                break;
            case E_PrimalSolutionSource::RINS:
                sourceDesc = "RINS";
                break;
            case E_PrimalSolutionSource::CenterCut:
                sourceDesc = "center-cut";
                break;
            default:
                sourceDesc = "other";
                break;
            }

            env->output->outputInfo(fmt::format(" - {:<46}{:d}", sourceDesc + ':', S.second));
        }

        env->output->outputInfo("");
    }

    for(auto& T : env->timing->timers)
    {
        T.stop();
        auto elapsed = T.elapsed();

        if(elapsed > 0)
            env->output->outputInfo(fmt::format(" {:<48}{:g}", T.description + ':', elapsed));
    }
}

void Report::outputInteriorPointPreReport()
{
#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo(
        "- Interior point search "
        "-----------------------------------------------------------------------------------------------");
#else
    env->output->outputInfo(
        "- Interior point search "
        "──────────────────────────────────────────────────────────────────────────────────────────────╴");
#endif

    env->output->outputInfo("");
    env->output->outputInfo(" Strategy selected:          cutting plane minimax");
}

void Report::outputPreReport()
{
    std::stringstream report;

    env->output->outputInfo("");

#ifdef SIMPLE_OUTPUT_CHARS
    env->output->outputInfo(
        "- Main iteration step "
        "-------------------------------------------------------------------------------------------------");
#else
    env->output->outputInfo(
        "- Main iteration step "
        "────────────────────────────────────────────────────────────────────────────────────────────────╴");
#endif

    env->output->outputInfo(report.str());
}
} // namespace SHOT
