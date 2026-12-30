/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPushBoundsToDualProblem.h"

#include "../Debug/RunRecord.h"
#include "../DualSolver.h"
#include "../Output.h"
#include "../Settings.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../MIPSolver/MIPSolverBase.h"
#include "../Model/Problem.h"
#include "../Presolve/FeasibilityBasedBoundTightening.h"

#include <utility>
#include <vector>

namespace SHOT
{

TaskPushBoundsToDualProblem::TaskPushBoundsToDualProblem(EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord)
    : TaskBase(envPtr), record(std::move(presolveRecord))
{
}

TaskPushBoundsToDualProblem::~TaskPushBoundsToDualProblem() = default;

void TaskPushBoundsToDualProblem::run()
{
    record->numberOfUpdatedDualVariables = 0;

    // A contradiction shows that no solution is better than the cutoff, up to the tolerances, but not that the
    // problem is infeasible. The bounds are then not passed on, since they may be from a numerical issue.
    if(record->problem->numberOfBoundContradictions > record->numberOfContradictionsBefore)
    {
        env->output->outputDebug("        The bounds are not passed to the dual problem, since bound tightening gave "
                                 "bounds that would empty the domains of variables.");
        return;
    }

    if(!record->isTightenedByOBBT)
        return;

    auto& reformulatedVariables = env->reformulatedProblem->allVariables;

    // Copying the bounds and propagating them in the reformulated problem can also give contradictions there
    int numberOfReformulatedContradictionsBefore = env->reformulatedProblem->numberOfBoundContradictions;

    std::vector<std::pair<double, double>> boundsBefore;
    boundsBefore.reserve(reformulatedVariables.size());

    for(auto& V : reformulatedVariables)
        boundsBefore.emplace_back(V->lowerBound, V->upperBound);

    // The variables of the original problem are the first ones of the reformulated problem
    int numberOfTightenedVariables = 0;

    {
        ScopedBoundChangeCause boundCause(getBoundChangeLog(env), "from " + record->problem->getNameInBoundChangeLog());

        for(auto& V : record->problem->allVariables)
        {
            if(reformulatedVariables.at(V->getIndex())->tightenBounds(Interval(V->lowerBound, V->upperBound)))
                numberOfTightenedVariables++;
        }
    }

    if(numberOfTightenedVariables == 0)
        return;

    // The auxiliary variables of the reformulations get bounds from those of the original variables
    if(env->settings->getSetting<bool>("Presolve.FeasibilityBased.Use"))
        FeasibilityBasedBoundTightening::run(
            env->reformulatedProblem, record->isDuringSolution ? "BoundTighteningDuringSolution" : "");

    if(env->reformulatedProblem->numberOfBoundContradictions > numberOfReformulatedContradictionsBefore)
    {
        env->output->outputDebug("        The bounds are not passed to the dual problem, since they give bounds in the "
                                 "reformulated problem that would empty the domains of variables.");
        return;
    }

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

        PairDouble bounds { isLowerTightened ? V->lowerBound : current.first,
            isUpperTightened ? V->upperBound : current.second };

        if(V->properties.type == E_VariableType::Real)
            bounds = MIPSolverBase::widenNarrowInterval(bounds, current);

        MIPSolver->updateVariableBound(V->getIndex(), bounds.first, bounds.second);
        numberOfUpdatedVariables++;
    }

    env->output->outputDebug(
        fmt::format("        Bounds of {} variables of the dual problem tightened.", numberOfUpdatedVariables));

    record->numberOfUpdatedDualVariables = numberOfUpdatedVariables;
}

std::string TaskPushBoundsToDualProblem::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
