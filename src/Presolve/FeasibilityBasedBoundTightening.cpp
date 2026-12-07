/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "FeasibilityBasedBoundTightening.h"

#include "../Output.h"
#include "../Settings.h"
#include "../Timer.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>

namespace SHOT
{

BoundTighteningResult FeasibilityBasedBoundTightening::run(ProblemPtr problem, const std::string& timer)
{
    auto& env = problem->env;

    std::string usedTimer = timer;

    if(usedTimer.empty())
        usedTimer = problem->properties.isReformulated ? "PresolveFBBTReformulated" : "PresolveFBBTOriginal";

    env->timing->startTimer(usedTimer);
    // A new timer is not running until it is restarted
    Timer stopwatch("FBBT");
    stopwatch.restart();

    int numberOfIterations = env->settings->getSetting<int>("Presolve.FeasibilityBased.MaxPasses");
    double timeLimit = env->settings->getSetting<double>("Presolve.FeasibilityBased.TimeLimit");
    bool useNonlinearBoundTightening = env->settings->getSetting<bool>("Presolve.FeasibilityBased.UseNonlinear");

    bool stopTightening = false;

    // The bound tightening is also stopped by the time limit of the solver, since it is performed when the problem is
    // set, and the solution time would otherwise run over the limit before the solution has even started
    double timeLeft = env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total");
    double timeEnd = std::min(timeLimit, std::max(timeLeft, 0.0));

    int numberOfTightenedVariablesBefore
        = static_cast<int>(std::count_if(problem->allVariables.begin(), problem->allVariables.end(), [](auto V)
            { return (V->properties.hasLowerBoundBeenTightened || V->properties.hasUpperBoundBeenTightened); }));

    int numberOfContradictionsBefore = problem->numberOfBoundContradictions;
    int numberOfPasses = 0;
    bool anyBoundsUpdated = false;

    for(int i = 0; i < numberOfIterations; i++)
    {
        bool boundsUpdated = false;
        numberOfPasses++;

        env->output->outputDebug(fmt::format("  Bound tightening pass {} of {}.", i + 1, numberOfIterations));

        for(auto& C : problem->linearConstraints)
        {
            if(stopwatch.elapsed() > timeEnd)
            {
                stopTightening = true;
                break;
            }

            boundsUpdated = problem->doFBBTOnConstraint(C, stopwatch, timeEnd) || boundsUpdated;
        }

        anyBoundsUpdated = anyBoundsUpdated || boundsUpdated;

        if(stopTightening)
            break;

        for(auto& C : problem->quadraticConstraints)
        {
            if(stopwatch.elapsed() > timeEnd)
            {
                stopTightening = true;
                break;
            }

            boundsUpdated = problem->doFBBTOnConstraint(C, stopwatch, timeEnd) || boundsUpdated;
        }

        anyBoundsUpdated = anyBoundsUpdated || boundsUpdated;

        if(stopTightening)
            break;

        if(useNonlinearBoundTightening)
        {
            for(auto& C : problem->nonlinearConstraints)
            {
                if(stopwatch.elapsed() > timeEnd)
                {
                    stopTightening = true;
                    break;
                }

                boundsUpdated = problem->doFBBTOnConstraint(C, stopwatch, timeEnd) || boundsUpdated;
            }
        }

        anyBoundsUpdated = anyBoundsUpdated || boundsUpdated;

        if(stopTightening || !boundsUpdated)
            break;
    }

    // The bounds of the original variables tightened in the reformulated problem are also bounds in the original
    // problem
    if(anyBoundsUpdated)
        problem->copyTightenedBoundsToOriginalProblem();

    int numberOfTightenedVariablesAfter
        = static_cast<int>(std::count_if(problem->allVariables.begin(), problem->allVariables.end(), [](auto V)
            { return (V->properties.hasLowerBoundBeenTightened || V->properties.hasUpperBoundBeenTightened); }));

    BoundTighteningResult result;
    result.numberOfTightenedVariables = numberOfTightenedVariablesAfter - numberOfTightenedVariablesBefore;
    result.numberOfContradictions = problem->numberOfBoundContradictions - numberOfContradictionsBefore;
    result.isInterrupted = stopTightening;
    result.numberOfPasses = numberOfPasses;

    stopwatch.stop();
    result.time = stopwatch.elapsed();
    env->timing->stopTimer(usedTimer);

    env->output->outputDebug(fmt::format("  - Feasibility-based: {} variables tightened in {} {}, {} contradicting "
                                         "bounds, in {:.2f} s{}.",
        result.numberOfTightenedVariables, numberOfPasses, numberOfPasses == 1 ? "pass" : "passes",
        result.numberOfContradictions, result.time, result.isInterrupted ? " (stopped: time limit)" : ""));

    return (result);
}

} // namespace SHOT
