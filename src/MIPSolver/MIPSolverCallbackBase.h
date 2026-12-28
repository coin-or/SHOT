/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Environment.h"

#include "../Tasks/TaskPrimalSearchCenterCut.h"
#include "../Tasks/TaskSelectHyperplanesObjectiveFunction.h"
#include "../Tasks/TaskSelectPrimalCandidatesFromRootsearch.h"
#include "../Tasks/TaskSelectPrimalCandidatesFromNLP.h"
#include "../Tasks/TaskSelectPrimalCandidatesFromExternalSource.h"
#include "../Tasks/TaskSelectHyperplanesESH.h"
#include "../Tasks/TaskSelectHyperplanesECP.h"
#include "../Tasks/TaskSelectHyperplanesExternal.h"
#include "../Tasks/TaskUpdateInteriorPoint.h"
#include "../Tasks/TaskCalculateSolutionChangeNorm.h"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace SHOT
{
class MIPSolverCallbackBase
{
public:
    virtual ~MIPSolverCallbackBase() = default;

    // Whether the callback belongs to the main dual MIP solver, set by the solver before solving. The callback of an
    // auxiliary instance only checks for termination, and neither invokes the user's callbacks nor updates the
    // iterations.
    bool isForMainDualMIPSolver = true;

private:
protected:
    bool isMinimization = true;
    int lastNumAddedHyperplanes = 0;
    double lastUpdatedPrimal;

    bool warningMessageShownLargeRHS = false;

    std::shared_ptr<TaskUpdateInteriorPoint> tUpdateInteriorPoint;

    std::shared_ptr<TaskBase> taskSelectHPPts;
    std::shared_ptr<TaskSelectHyperplanesObjectiveFunction> taskSelectHPPtsByObjectiveRootsearch;
    std::shared_ptr<TaskSelectHyperplanesExternal> taskSelectExternalHPs;

    // The iterations of the single-tree strategy are created in the callbacks, so the distance between the points
    // the hyperplanes are generated in is calculated there as well
    std::shared_ptr<TaskCalculateSolutionChangeNorm> taskCalculateSolutionChangeNorm;

    std::shared_ptr<TaskSelectPrimalCandidatesFromNLP> taskSelectPrimNLPOriginal;
    std::shared_ptr<TaskSelectPrimalCandidatesFromNLP> taskSelectPrimNLPReformulated;
    std::shared_ptr<TaskSelectPrimalCandidatesFromRootsearch> taskSelectPrimalSolutionFromRootsearch;
    std::shared_ptr<TaskSelectPrimalCandidatesFromExternalSource> taskSelectPrimalSolutionFromExternal;
    std::shared_ptr<TaskPrimalSearchCenterCut> taskPrimalSearchCenterCut;

    bool checkFixedNLPStrategy(SolutionPoint point);

    bool checkIterationLimit();

    bool checkUserTermination();

    /// Invokes the DualBoundUpdate callbacks and, if they propose an improved bound,
    /// updates env->results and solutionStatistics.
    /// Returns the new bound value when an improvement was applied, nullopt otherwise.
    std::optional<double> queryAndUpdateExternalDualBound();

    void addLazyConstraint(std::vector<SolutionPoint> candidatePoints);

    void printIterationReport(SolutionPoint solution, std::string threadId);

    EnvironmentPtr env;
};
} // namespace SHOT