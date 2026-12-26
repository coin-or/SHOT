/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <memory>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "../Structs.h"

namespace SHOT
{

class INLPSolver;
class LinearTerm;
class QuadraticObjectiveFunction;
class TaskSelectPrimalCandidatesFromNLP;

// A nonlinear feasibility pump for the first primal solution when the fixed-integer NLP problems give none. From an
// integer assignment, it alternates between an NLP problem with integrality relaxed, which minimizes the squared
// distance of the discrete variables to the assignment, and a MIP problem over the linear constraints and the global
// cuts, which minimizes the distance of a new assignment to the NLP solution. The fixed-integer NLP problem is solved
// for each assignment, with the NLP solution as starting point.
class TaskFeasibilityPump : public TaskBase
{
public:
    TaskFeasibilityPump(EnvironmentPtr envPtr);
    ~TaskFeasibilityPump() override;

    void run() override;
    std::string getType() override;

private:
    bool isCallNeeded();

    // Creates the NLP problem and solver and the fixed-integer NLP tasks, and returns false if the pump cannot be used
    bool createPump();

    // Creates the MIP problem with the cuts that are valid when the pump is called
    bool createMIPProblem();

    // The dual solution of the current iteration with the smallest constraint deviation
    std::optional<VectorDouble> selectStartingPoint();

    // Returns the NLP solution, and sets NLPStatus
    std::optional<VectorDouble> solveNLPProblem(
        const VectorDouble& assignment, const VectorDouble& startingPoint, double timeLimit);

    std::optional<VectorDouble> solveMIPProblem(const VectorDouble& point, double timeLimit);

    // Adds a cut to the MIP problem that excludes the assignment
    bool excludeAssignment(const VectorDouble& assignment);

    // Solves the fixed-integer NLP problems for the assignment from the continuous values of the point, and returns
    // whether there is a primal solution afterwards
    bool solveFixedNLPProblems(const VectorDouble& assignment, const VectorDouble& point, double timeLimit);

    // The rounded values of the discrete variables
    VectorDouble getAssignment(const VectorDouble& point);

    // The largest distance of a discrete variable to the closest integer
    double getFractionality(const VectorDouble& point);

    // The squared distance of the discrete variables in the point to the assignment
    double getSquaredDistance(const VectorDouble& point, const VectorDouble& assignment);

    // Flips the binary variables of the assignment whose distance to the point, increased by a random amount, is
    // more than one half, and returns whether any was flipped
    bool perturbAssignment(const VectorDouble& point, VectorDouble& assignment);

    bool isInitialized = false;
    bool isUsable = true;

    int numberOfFixedNLPsAtLastCall = 0;

    VectorInteger discreteVariableIndexes;
    bool areAllDiscreteVariablesBinary = true;

    ProblemPtr NLPProblem;
    std::shared_ptr<INLPSolver> NLPSolver;
    E_NLPSolutionStatus NLPStatus = E_NLPSolutionStatus::Error;

    // The linear terms of the distance in the objective function of the NLP problem, in the order of
    // discreteVariableIndexes, whose coefficients depend on the assignment
    std::vector<std::shared_ptr<LinearTerm>> distanceTerms;
    std::shared_ptr<QuadraticObjectiveFunction> distanceObjective;

    MIPSolverPtr MIPSolver;

    // The assignments of the current call, which the MIP problem should not return again
    std::set<VectorDouble> assignments;

    // With a fixed seed, so that a run gives the same perturbations every time
    std::mt19937 randomGenerator;

    std::vector<std::shared_ptr<TaskSelectPrimalCandidatesFromNLP>> fixedNLPTasks;
};
} // namespace SHOT
