/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "TaskBase.h"

#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "../Structs.h"

namespace SHOT
{
class INLPSolver;
class FeasibilityRestarts;
class FeasibilitySubproblem;

class TaskSelectPrimalCandidatesFromNLP : public TaskBase
{
public:
    // The problems selected with Primal.FixedInteger.SourceProblem, i.e., two for Both, each solved by its own task
    static std::vector<ES_PrimalNLPProblemSource> getSelectedProblemSources(const EnvironmentPtr& env);

    // The name used in the names of the tasks, e.g., Original
    static std::string getProblemSourceName(ES_PrimalNLPProblemSource source);

    // The source is one problem, i.e., not Both. isFinalPolish marks the instance added to the finalize sequence
    TaskSelectPrimalCandidatesFromNLP(
        EnvironmentPtr envPtr, ES_PrimalNLPProblemSource source, bool isFinalPolish = false);
    ~TaskSelectPrimalCandidatesFromNLP() override;
    void run() override;
    std::string getType() override;

    // Whether the NLP solver could be initialized
    bool hasNLPSolver() { return (NLPSolver != nullptr); }

    // Whether the NLP problems are created from the reformulated problem, which also depends on the NLP solver
    bool usesReformulatedProblem() const { return (problemSource == ES_PrimalNLPProblemSource::ReformulatedProblem); }

    // Solves the NLP problems with the discrete variables fixed to their values in the candidates, and returns the
    // status of the last one. For the candidates of another primal strategy, i.e., the exhaustive search, the
    // feasibility pump, NLP diving, RINS or the center-cut heuristic, as given by their source, no cuts are added, and
    // neither the call frequency nor the used candidates of the fixed-integer strategy are updated. The candidates of
    // the exhaustive search give no starting point for the continuous variables
    E_NLPSolutionStatus solveFixedNLPCandidates(
        const std::vector<PrimalFixedNLPCandidate>& candidates, double timeLimit = SHOT_DBL_MAX);

private:
    bool isFinalPolish;

    // The outcome of the NLP problem of each candidate in the last call of solveFixedNLPCandidates(), in the order of
    // the candidates: whether its solution improved the primal bound, and the solution where the NLP solver stopped,
    // if any
    struct CandidateOutcome
    {
        E_NLPSolutionStatus status = E_NLPSolutionStatus::Error;
        bool isPrimalImprovement = false;
        VectorDouble solution;
    };

    std::vector<CandidateOutcome> candidateOutcomes;

    // The discrete variables and the variables of the special ordered sets that are zero in the point, and their
    // values in the fixed-integer NLP problem
    void getFixedVariables(const VectorDouble& point, VectorInteger& indexes, VectorDouble& values);

    // Whether a linear constraint is violated when the discrete variables, whose values in the NLP solution can differ
    // slightly from those they are fixed to, are rounded. They can also already be integers, since Ipopt can move the
    // solution to the original bounds, as it does by default before version 3.14.
    bool violatesLinearConstraints(VectorDouble solution);

    // The feasibility-directed restarts (Primal.FixedInteger.Restarts): after the candidates of a call, solves the
    // NLP problems of the assignments that did not improve the primal bound again from new starting points
    void solveFeasibilityRestarts(const std::vector<PrimalFixedNLPCandidate>& candidates);

    // Only created when the restarts are used and the fixed-integer NLP problem can be nonconvex
    std::shared_ptr<FeasibilityRestarts> feasibilityRestarts;

    // The number of restarts of each assignment, as the values of the fixed variables, during the solution process
    std::map<VectorDouble, int> restartsPerAssignment;

    // The given starting points, e.g., of the modeling system, which are also seeds for the restarts
    std::vector<VectorDouble> givenStartingPoints;

    // The feasibility subproblem (Primal.FixedInteger.FeasibilitySubproblem) of an infeasible fixed-integer NLP
    // problem of the candidate point, which has the size of the reformulated problem: adds the cutting planes of the
    // violated convex constraints in its solution, and returns the solution, in the variables of the NLP problem, if
    // it fulfills the nonlinear constraints
    std::optional<VectorDouble> solveFeasibilitySubproblem(const VectorDouble& point, double timeLimit);

    // Created at the first infeasible fixed-integer NLP problem; nullptr if it cannot be used
    std::shared_ptr<FeasibilitySubproblem> feasibilitySubproblem;
    bool isFeasibilitySubproblemCreated = false;

    // The time (s) of the fixed-integer NLP problems other than the restarts, against which the time of the restarts
    // is limited by Primal.FixedInteger.Restarts.MaxTimeShare
    double fixedNLPTime = 0.0;

    // Makes the calls of the fixed-integer NLP strategy more frequent after a successful NLP solve and less frequent
    // otherwise, within 0.1 and 10 times Primal.FixedInteger.Frequency.Iteration and .Time
    void updateFrequencies(bool isSuccessful);

    virtual bool solveFixedNLP();

    // Whether the objective function and the nonlinear constraints have finite values in the point
    bool hasFiniteFunctionValues(const VectorDouble& point);

    void createInfeasibilityCut(const VectorDouble point);

    // Adds hyperplanes in a feasible solution of the fixed-integer NLP problem for the convex nonlinear constraints
    // of the reformulated problem that are active in it, ranked by how much they cut away of the dual solution the
    // integer assignment comes from
    void createSupportingHyperplanes(
        const VectorDouble& point, const VectorDouble& dualSolution, double dualObjectiveValue);
    void createIntegerCut(VectorDouble point);

    std::shared_ptr<INLPSolver> NLPSolver;

    VectorInteger discreteVariableIndexes;
    bool hasNondiscreteSpecialOrderedSetVariables = false;
    std::vector<VectorDouble> testedPoints;

    VectorString variableNames;

    std::shared_ptr<TaskBase> taskSelectHPPts;

    ProblemPtr sourceProblem;
    ES_PrimalNLPProblemSource problemSource;

    // The problem in the output, e.g., original
    std::string getProblemDescription() const;
};
} // namespace SHOT