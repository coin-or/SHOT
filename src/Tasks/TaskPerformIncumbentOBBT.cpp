/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPerformIncumbentOBBT.h"

#include "../DualSolver.h"
#include "../Output.h"
#include "../Report.h"
#include "../Results.h"
#include "../Settings.h"
#include "../Timing.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverBase.h"
#include "../Model/OBBTRelaxation.h"
#include "../Model/Problem.h"

#include "TaskPerformOBBT.h"

#include <cmath>
#include <vector>

namespace SHOT
{

TaskPerformIncumbentOBBT::TaskPerformIncumbentOBBT(EnvironmentPtr envPtr) : TaskBase(envPtr)
{
    // Bound tightening before the solution process has used this cutoff already, if it had one. An objective bound
    // from feasibility-based bound tightening is also a cutoff of the dual problems, but it is not used there.
    if(env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.Use"))
        lastCutoff = getCutoff();
}

TaskPerformIncumbentOBBT::~TaskPerformIncumbentOBBT() = default;

void TaskPerformIncumbentOBBT::run()
{
    if(!env->results->hasPrimalSolution()
        || numberOfRuns >= env->settings->getSetting<int>("Model.BoundTightening.OptimalityBased.Incumbent.MaxRuns"))
        return;

    auto givenCutoff = getCutoff();

    if(!givenCutoff)
        return;

    double cutoff = *givenCutoff;

    if(lastCutoff)
    {
        double improvement
            = env->problem->objectiveFunction->properties.isMinimize ? *lastCutoff - cutoff : cutoff - *lastCutoff;

        // The same measure as the relative objective gap
        if(improvement
            < env->settings->getSetting<double>("Model.BoundTightening.OptimalityBased.Incumbent.MinImprovement")
                * (1e-10 + std::abs(cutoff)))
            return;
    }

    env->timing->startTimer("BoundTightening");

    numberOfRuns++;
    lastCutoff = cutoff;

    env->output->outputDebug(fmt::format(
        "        Performing optimality-based bound tightening again, since the primal bound has improved to {}.",
        cutoff));

    int numberOfContradictionsBefore = env->problem->numberOfBoundContradictions;

    TaskPerformOBBT taskPerformOBBT(env, env->problem);
    taskPerformOBBT.givenCutoff = cutoff;
    taskPerformOBBT.isSummaryShown = false;
    taskPerformOBBT.run();

    if(taskPerformOBBT.numberOfTightenedBounds > 0
        && env->settings->getSetting<bool>("Model.BoundTightening.FeasibilityBased.Use"))
        env->problem->doFBBT("Feasibility-based after optimality-based", false);

    int numberOfUpdatedVariables = 0;

    // A contradiction shows that no solution is better than the cutoff, up to the tolerances, but not that the
    // problem is infeasible. The bounds are then not passed on, since they may be from a numerical issue.
    if(env->problem->numberOfBoundContradictions > numberOfContradictionsBefore)
        env->output->outputDebug("        The bounds are not passed to the dual problem, since bound tightening gave "
                                 "bounds that would empty the domains of variables.");
    else if(taskPerformOBBT.numberOfTightenedBounds > 0)
        numberOfUpdatedVariables = updateBounds();

    env->timing->stopTimer("BoundTightening");

    // A row in the iteration output, like those of the primal NLP problems
    env->report->outputIterationDetail(numberOfRuns, "OBBT", env->timing->getElapsedTime("Total"),
        taskPerformOBBT.numberOfTightenedVariables, numberOfUpdatedVariables, env->results->getCurrentDualBound(),
        env->results->getPrimalBound(), env->results->getAbsoluteGlobalObjectiveGap(),
        env->results->getRelativeGlobalObjectiveGap(), NAN, -1, NAN, E_IterationLineType::BoundTightening, true);
}

int TaskPerformIncumbentOBBT::updateBounds()
{
    auto& reformulatedVariables = env->reformulatedProblem->allVariables;

    std::vector<std::pair<double, double>> boundsBefore;
    boundsBefore.reserve(reformulatedVariables.size());

    for(auto& V : reformulatedVariables)
        boundsBefore.emplace_back(V->lowerBound, V->upperBound);

    // The variables of the original problem are the first ones of the reformulated problem
    int numberOfTightenedVariables = 0;

    for(auto& V : env->problem->allVariables)
    {
        if(reformulatedVariables.at(V->getIndex())->tightenBounds(Interval(V->lowerBound, V->upperBound)))
            numberOfTightenedVariables++;
    }

    if(numberOfTightenedVariables == 0)
        return (0);

    // The auxiliary variables of the reformulations get bounds from those of the original variables
    if(env->settings->getSetting<bool>("Model.BoundTightening.FeasibilityBased.Use"))
        env->reformulatedProblem->doFBBT("Feasibility-based of reformulated problem", false);

    // A bound in the MIP solver is only tightened, and not to a huge value, which can destabilize its presolve as
    // when the dual problem is created
    auto& MIPSolver = env->dualSolver->MIPSolver;
    int numberOfUpdatedVariables = 0;

    for(size_t i = 0; i < reformulatedVariables.size(); i++)
    {
        auto& V = reformulatedVariables[i];
        auto current = MIPSolver->getCurrentVariableBounds(V->getIndex());

        bool isLowerTightened = V->lowerBound > boundsBefore[i].first && V->lowerBound > current.first
            && V->lowerBound > -MIPSolverBase::largeAuxiliaryBound;
        bool isUpperTightened = V->upperBound < boundsBefore[i].second && V->upperBound < current.second
            && V->upperBound < MIPSolverBase::largeAuxiliaryBound;

        if(!isLowerTightened && !isUpperTightened)
            continue;

        MIPSolver->updateVariableBound(V->getIndex(), isLowerTightened ? V->lowerBound : current.first,
            isUpperTightened ? V->upperBound : current.second);
        numberOfUpdatedVariables++;
    }

    env->output->outputDebug(
        fmt::format("        Bounds of {} variables of the dual problem tightened.", numberOfUpdatedVariables));

    return (numberOfUpdatedVariables);
}

std::optional<double> TaskPerformIncumbentOBBT::getCutoff()
{
    bool isMinimize = env->problem->objectiveFunction->properties.isMinimize;
    std::optional<double> cutoff;

    if(env->results->hasPrimalSolution())
        cutoff = env->results->getPrimalBound();

    if(env->settings->getSetting<bool>("Dual.MIP.CutOff.UseInitialValue"))
    {
        double initialValue = env->settings->getSetting<double>("Dual.MIP.CutOff.InitialValue");

        if(!cutoff || (isMinimize ? initialValue < *cutoff : initialValue > *cutoff))
            cutoff = initialValue;
    }

    if(cutoff && std::abs(*cutoff) >= OBBTRelaxation::infiniteBound)
        cutoff.reset();

    return (cutoff);
}

bool TaskPerformIncumbentOBBT::isUsed(EnvironmentPtr env)
{
    return (env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.Incumbent.Use")
        && env->settings->getSetting<bool>("Model.BoundTightening.OptimalityBased.UseObjectiveCutoff")
        && env->problem->properties.numberOfNonlinearVariables > 0);
}

std::string TaskPerformIncumbentOBBT::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
