/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "FeasibilitySubproblem.h"

#include "../Output.h"
#include "../Settings.h"

#include "../Model/ObjectiveFunction.h"
#include "../Model/Problem.h"
#include "../NLPSolver/INLPSolver.h"

#ifdef HAS_IPOPT
#include "../NLPSolver/NLPSolverIpoptRelaxed.h"
#endif

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>

namespace SHOT
{

FeasibilitySubproblem::FeasibilitySubproblem(EnvironmentPtr envPtr) : env(envPtr) { }

FeasibilitySubproblem::~FeasibilitySubproblem() = default;

bool FeasibilitySubproblem::initialize()
{
#ifdef HAS_IPOPT
    auto reformulatedProblem = env->reformulatedProblem;

    if(static_cast<ES_PrimalNLPSolver>(env->settings->getSetting<int>("Primal.FixedInteger.Solver"))
        != ES_PrimalNLPSolver::Ipopt)
    {
        env->output->outputInfo(" Feasibility subproblem not used: it needs Ipopt as Primal.FixedInteger.Solver.");
        return (false);
    }

    // The NLP solver does not know the special ordered sets or the semicontinuous variables
    if(reformulatedProblem->properties.numberOfSpecialOrderedSets > 0
        || reformulatedProblem->properties.numberOfSemicontinuousVariables > 0)
    {
        env->output->outputInfo(
            " Feasibility subproblem not used: the problem has special ordered sets or semicontinuous variables.");
        return (false);
    }

    for(auto& V : reformulatedProblem->binaryVariables)
        discreteVariableIndexes.push_back(V->getIndex());

    for(auto& V : reformulatedProblem->integerVariables)
        discreteVariableIndexes.push_back(V->getIndex());

    for(auto& V : reformulatedProblem->semiintegerVariables)
        discreteVariableIndexes.push_back(V->getIndex());

    problem = reformulatedProblem->createCopy(env, true, false, false);

    // A slack variable for each finite side of a quadratic or nonlinear constraint: L <= g(x) - p + n <= U. They are
    // linear terms, so the factorable functions of the copy remain valid.
    for(auto& C : problem->numericConstraints)
    {
        if(!C->properties.hasQuadraticTerms && !C->properties.hasMonomialTerms && !C->properties.hasSignomialTerms
            && !C->properties.hasNonlinearExpression)
            continue;

        auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(C);

        if(!linearConstraint)
            continue;

        auto addSlack = [&](const std::string& suffix, double coefficient)
        {
            auto variable
                = std::make_shared<Variable>("s_" + suffix + "_" + C->name, E_VariableType::Real, 0.0, SHOT_DBL_MAX);
            problem->add(variable);

            auto term = std::make_shared<LinearTerm>(coefficient, variable);

            if(auto nonlinearConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(C))
                nonlinearConstraint->add(term);
            else if(auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(C))
                quadraticConstraint->add(term);
            else
                linearConstraint->add(term);

            slacks.push_back({ C, variable, coefficient });
        };

        if(C->valueRHS < INLPSolver::infinity)
            addSlack("p", -1.0);

        if(C->valueLHS > -INLPSolver::infinity)
            addSlack("n", 1.0);

        C->takeOwnership(problem);
    }

    if(slacks.empty())
        return (false);

    auto norm = static_cast<ES_FeasibilitySubproblemNorm>(
        env->settings->getSetting<int>("Primal.FixedInteger.FeasibilitySubproblem.Norm"));

    if(norm == ES_FeasibilitySubproblemNorm::L2)
    {
        auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

        for(auto& S : slacks)
            objective->add(std::make_shared<QuadraticTerm>(1.0, S.variable, S.variable));

        problem->add(objective);
    }
    else
    {
        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

        if(norm == ES_FeasibilitySubproblemNorm::L1)
        {
            for(auto& S : slacks)
                objective->add(std::make_shared<LinearTerm>(1.0, S.variable));
        }
        else
        {
            // The largest slack: p_i <= u and n_i <= u
            maximumSlack = std::make_shared<Variable>("s_max", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
            problem->add(maximumSlack);

            for(auto& S : slacks)
            {
                auto constraint = std::make_shared<LinearConstraint>("s_max_" + S.variable->name, SHOT_DBL_MIN, 0.0);
                constraint->add(std::make_shared<LinearTerm>(1.0, S.variable));
                constraint->add(std::make_shared<LinearTerm>(-1.0, maximumSlack));
                problem->add(constraint);
            }

            objective->add(std::make_shared<LinearTerm>(1.0, maximumSlack));
        }

        problem->add(objective);
    }

    problem->updateProperties();

    try
    {
        NLPSolver = std::make_shared<NLPSolverIpoptRelaxed>(env, problem);
    }
    catch(const std::exception& e)
    {
        env->output->outputWarning(
            fmt::format(" Feasibility subproblem not used: the NLP solver could not be created: {}", e.what()));
        return (false);
    }

    env->output->outputDebug(fmt::format(
        "        Feasibility subproblem created with {} slack variables.", slacks.size() + (maximumSlack ? 1 : 0)));

    return (true);
#else
    env->output->outputInfo(" Feasibility subproblem not used: it needs Ipopt.");
    return (false);
#endif
}

std::optional<VectorDouble> FeasibilitySubproblem::solve(const VectorDouble& point, double timeLimit)
{
    auto started = std::chrono::steady_clock::now();
    env->solutionStatistics.numberOfFeasibilitySubproblems++;

    size_t numberOfVariables = static_cast<size_t>(env->reformulatedProblem->properties.numberOfVariables);
    assert(point.size() >= numberOfVariables);

    VectorDouble fixedValues;
    fixedValues.reserve(discreteVariableIndexes.size());

    for(auto I : discreteVariableIndexes)
        fixedValues.push_back(std::round(point.at(I)));

    // The point with the discrete variables fixed and the slacks zero; the slacks then start from the violations
    VectorDouble startingPoint(problem->properties.numberOfVariables, 0.0);
    std::copy(point.begin(), point.begin() + static_cast<std::ptrdiff_t>(numberOfVariables), startingPoint.begin());

    for(size_t k = 0; k < discreteVariableIndexes.size(); k++)
        startingPoint.at(discreteVariableIndexes[k]) = fixedValues[k];

    bool isStartFinite = true;
    double largestViolation = 0.0;
    VectorDouble slackValues(slacks.size(), 0.0);

    for(size_t k = 0; k < slacks.size(); k++)
    {
        auto& S = slacks[k];
        double value = S.constraint->calculateFunctionValue(startingPoint);

        if(!std::isfinite(value))
        {
            isStartFinite = false;
            break;
        }

        slackValues[k] = (S.coefficient < 0.0) ? std::max(0.0, value - S.constraint->valueRHS)
                                               : std::max(0.0, S.constraint->valueLHS - value);
        largestViolation = std::max(largestViolation, slackValues[k]);
    }

    VectorInteger startingPointIndexes;
    VectorDouble startingPointValues;

    if(isStartFinite)
    {
        for(size_t k = 0; k < slacks.size(); k++)
            startingPoint.at(slacks[k].variable->getIndex()) = slackValues[k];

        if(maximumSlack)
            startingPoint.at(maximumSlack->getIndex()) = largestViolation;

        for(size_t i = 0; i < startingPoint.size(); i++)
        {
            startingPointIndexes.push_back(static_cast<int>(i));
            startingPointValues.push_back(startingPoint[i]);
        }
    }
    else
    {
        startingPointIndexes = discreteVariableIndexes;
        startingPointValues = fixedValues;
    }

    NLPSolver->clearStartingPoint();
    NLPSolver->setStartingPoint(startingPointIndexes, startingPointValues);
    NLPSolver->fixVariables(discreteVariableIndexes, fixedValues);
    NLPSolver->setTimeLimit(timeLimit);

    auto status = NLPSolver->solveProblem();
    auto solution = NLPSolver->getSolution();
    normValue = NLPSolver->getObjectiveValue();

    NLPSolver->unfixVariables();

    env->solutionStatistics.feasibilitySubproblemTime
        += std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();

    env->output->outputDebug(fmt::format("         Feasibility subproblem: status {}, norm {} (start {}).",
        static_cast<int>(status), normValue, largestViolation));

    if((status != E_NLPSolutionStatus::Optimal && status != E_NLPSolutionStatus::Feasible)
        || solution.size() < numberOfVariables)
        return (std::nullopt);

    env->solutionStatistics.numberOfFeasibilitySubproblemSolutions++;

    solution.resize(numberOfVariables);
    return (solution);
}
} // namespace SHOT
