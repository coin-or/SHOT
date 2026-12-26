/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "../Enums.h"
#include "../Environment.h"
#include "../Structs.h"

namespace SHOT
{

class TaskSelectPrimalCandidatesFromNLP;

// The common parts of the primal strategies that look for an integer assignment with NLP problems where integrality is
// relaxed, i.e., the feasibility pump and NLP diving: the point they start from, and the fixed-integer NLP problems for
// the assignments they find. All points and assignments are those of the reformulated problem.
class IntegerAssignmentSolver
{
public:
    IntegerAssignmentSolver(EnvironmentPtr envPtr);
    ~IntegerAssignmentSolver();

    // Creates the fixed-integer NLP problems selected by Primal.FixedInteger.SourceProblem, and returns false if there
    // are none
    bool initialize();

    // The indexes of the binary and integer variables, in the order of the values in an assignment
    const VectorInteger& getDiscreteVariableIndexes() const { return (discreteVariableIndexes); }

    // The dual solution of the current iteration with the smallest constraint deviation
    std::optional<VectorDouble> selectStartingPoint() const;

    // The rounded values of the discrete variables
    VectorDouble getAssignment(const VectorDouble& point) const;

    // The largest distance of a discrete variable to the closest integer
    double getFractionality(const VectorDouble& point) const;

    // A candidate with the discrete variables of the assignment and the other variables of the point
    PrimalFixedNLPCandidate createCandidate(
        const VectorDouble& assignment, const VectorDouble& point, E_PrimalNLPSource source) const;

    // Solves the fixed-integer NLP problems for the candidate, and returns whether there is a primal solution
    // afterwards
    bool solveFixedNLPProblems(const PrimalFixedNLPCandidate& candidate, double timeLimit);

private:
    EnvironmentPtr env;

    VectorInteger discreteVariableIndexes;
    std::vector<std::shared_ptr<TaskSelectPrimalCandidatesFromNLP>> fixedNLPTasks;
};

} // namespace SHOT
