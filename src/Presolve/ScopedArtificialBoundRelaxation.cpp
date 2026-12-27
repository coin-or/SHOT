/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "ScopedArtificialBoundRelaxation.h"

#include "../Environment.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <utility>

namespace SHOT
{

ScopedArtificialBoundRelaxation::ScopedArtificialBoundRelaxation(ProblemPtr relaxedProblem)
    : problem(std::move(relaxedProblem))
{
    // The variables of a reformulated problem have no flags for artificial bounds, but the first ones have the same
    // indexes as those of the problem it was created from
    auto flaggedProblem = problem;

    if(problem->properties.isReformulated)
        flaggedProblem = problem->env->presolvedProblem ? problem->env->presolvedProblem : problem->env->problem;

    if(!flaggedProblem)
        return;

    size_t numberOfVariables = std::min(problem->allVariables.size(), flaggedProblem->allVariables.size());

    for(size_t i = 0; i < numberOfVariables; i++)
    {
        auto& V = problem->allVariables[i];
        auto& flagged = flaggedProblem->allVariables[i];

        // A bound that differs from the flagged one has been tightened or removed since, and a variable that is fixed,
        // e.g., in a subproblem, stays fixed
        bool isFixed = V->lowerBound == V->upperBound;
        bool isLowerBoundRelaxed
            = !isFixed && flagged->properties.hasArtificialLowerBound && V->lowerBound == flagged->lowerBound;
        bool isUpperBoundRelaxed
            = !isFixed && flagged->properties.hasArtificialUpperBound && V->upperBound == flagged->upperBound;

        if(!isLowerBoundRelaxed && !isUpperBoundRelaxed)
            continue;

        relaxedVariables.push_back(
            { V, V->lowerBound, V->upperBound, V->properties, isLowerBoundRelaxed, isUpperBoundRelaxed });

        if(isLowerBoundRelaxed)
            V->lowerBound = SHOT_DBL_MIN;

        if(isUpperBoundRelaxed)
            V->upperBound = SHOT_DBL_MAX;

        problem->updateVariableBoundVectors(*V);
    }
}

ScopedArtificialBoundRelaxation::~ScopedArtificialBoundRelaxation() { restore(); }

void ScopedArtificialBoundRelaxation::restore()
{
    for(auto& R : relaxedVariables)
    {
        auto& V = R.variable;

        // A bound found beyond the opposite artificial bound cannot be used together with it. The variable then keeps
        // its bounds, and the artificial ones are removed when the dual problem is infeasible.
        bool isBeyondArtificialBound = (R.isLowerBoundRelaxed && V->upperBound < R.lowerBound)
            || (R.isUpperBoundRelaxed && V->lowerBound > R.upperBound);

        if(isBeyondArtificialBound || (R.isLowerBoundRelaxed && V->lowerBound <= R.lowerBound))
        {
            V->lowerBound = R.lowerBound;
            V->properties.hasArtificialLowerBound = R.properties.hasArtificialLowerBound;
            V->properties.hasLowerBoundBeenTightened = R.properties.hasLowerBoundBeenTightened;
        }

        if(isBeyondArtificialBound || (R.isUpperBoundRelaxed && V->upperBound >= R.upperBound))
        {
            V->upperBound = R.upperBound;
            V->properties.hasArtificialUpperBound = R.properties.hasArtificialUpperBound;
            V->properties.hasUpperBoundBeenTightened = R.properties.hasUpperBoundBeenTightened;
        }

        problem->updateVariableBoundVectors(*V);
    }

    relaxedVariables.clear();
}

} // namespace SHOT
