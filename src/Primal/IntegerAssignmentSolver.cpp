/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "IntegerAssignmentSolver.h"

#include "../Iteration.h"
#include "../PrimalSolver.h"
#include "../Results.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include "../Tasks/TaskSelectPrimalCandidatesFromNLP.h"

#include <algorithm>
#include <cmath>

namespace SHOT
{

IntegerAssignmentSolver::IntegerAssignmentSolver(EnvironmentPtr envPtr) : env(envPtr)
{
    for(auto& V : env->reformulatedProblem->allVariables)
    {
        if(V->properties.type == E_VariableType::Binary || V->properties.type == E_VariableType::Integer)
            discreteVariableIndexes.push_back(V->getIndex());
    }
}

IntegerAssignmentSolver::~IntegerAssignmentSolver() = default;

bool IntegerAssignmentSolver::initialize()
{
    auto NLPProblemSource
        = static_cast<ES_PrimalNLPProblemSource>(env->settings->getSetting<int>("Primal.FixedInteger.SourceProblem"));

    if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
        || NLPProblemSource == ES_PrimalNLPProblemSource::ReformulatedProblem)
        fixedNLPTasks.push_back(std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, true));

    if(NLPProblemSource == ES_PrimalNLPProblemSource::Both
        || NLPProblemSource == ES_PrimalNLPProblemSource::OriginalProblem)
        fixedNLPTasks.push_back(std::make_shared<TaskSelectPrimalCandidatesFromNLP>(env, false));

    fixedNLPTasks.erase(
        std::remove_if(fixedNLPTasks.begin(), fixedNLPTasks.end(), [](auto& T) { return (!T->hasNLPSolver()); }),
        fixedNLPTasks.end());

    return (!fixedNLPTasks.empty());
}

std::optional<VectorDouble> IntegerAssignmentSolver::selectStartingPoint() const
{
    auto& solutions = env->results->getCurrentIteration()->solutionPoints;
    auto numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);

    std::optional<size_t> best;

    for(size_t i = 0; i < solutions.size(); i++)
    {
        if(solutions[i].point.size() < numberOfVariables)
            continue;

        if(!best || solutions[i].maxDeviation.value < solutions[*best].maxDeviation.value)
            best = i;
    }

    if(!best)
        return (std::nullopt);

    auto& point = solutions[*best].point;
    return (VectorDouble(point.begin(), point.begin() + static_cast<long>(numberOfVariables)));
}

VectorDouble IntegerAssignmentSolver::getAssignment(const VectorDouble& point) const
{
    VectorDouble assignment;
    assignment.reserve(discreteVariableIndexes.size());

    for(auto I : discreteVariableIndexes)
        assignment.push_back(std::round(point[I]));

    return (assignment);
}

double IntegerAssignmentSolver::getFractionality(const VectorDouble& point) const
{
    double fractionality = 0.0;

    for(auto I : discreteVariableIndexes)
        fractionality = std::max(fractionality, std::abs(point[I] - std::round(point[I])));

    return (fractionality);
}

PrimalFixedNLPCandidate IntegerAssignmentSolver::createCandidate(
    const VectorDouble& assignment, const VectorDouble& point, E_PrimalNLPSource source) const
{
    VectorDouble candidatePoint(point);

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
        candidatePoint[discreteVariableIndexes[k]] = assignment[k];

    return (env->primalSolver->createFixedNLPCandidate(
        candidatePoint, source, NAN, env->results->getCurrentIteration()->iterationNumber, PairIndexValue(-1, 0.0)));
}

bool IntegerAssignmentSolver::solveFixedNLPProblems(const PrimalFixedNLPCandidate& candidate, double timeLimit)
{
    double startTime = env->timing->getElapsedTime("Total");

    for(auto& T : fixedNLPTasks)
    {
        double timeLeft = timeLimit - (env->timing->getElapsedTime("Total") - startTime);

        if(timeLeft <= 0.0 || env->tasks->isTerminated())
            break;

        T->solveFixedNLPCandidates(
            { candidate }, std::min(timeLeft, env->settings->getSetting<double>("Primal.FixedInteger.TimeLimit")));

        if(env->results->hasPrimalSolution())
            return (true);
    }

    return (false);
}

} // namespace SHOT
