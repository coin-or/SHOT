/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "../src/Solver.h"
#include "../src/DualSolver.h"
#include "../src/Iteration.h"
#include "../src/PrimalSolver.h"
#include "../src/Report.h"
#include "../src/Results.h"
#include "../src/Timing.h"
#include "../src/Utilities.h"
#include "../src/Model/Problem.h"
#include "../src/Primal/FeasibilityRestarts.h"
#include "../src/Primal/RINSNeighborhood.h"
#include "../src/Tasks/TaskSelectPrimalCandidatesFromNLP.h"
#include "../src/Tasks/TaskSelectPrimalFixedNLPPointsFromSolutionPool.h"

#include "spdlog/sinks/ostream_sink.h"
#include "TestSolverCommon.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>

using namespace SHOT;

namespace
{
bool expect(bool condition, const std::string& description)
{
    if(!condition)
        std::cout << "  FAILED: " << description << '\n';

    return condition;
}

ProblemPtr makeProblem(EnvironmentPtr env, bool discrete, bool convex = false)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
    problem->add({ x, y });
    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    objective->add(std::make_shared<QuadraticTerm>(1.0, convex ? y : x, y));

    if(discrete)
    {
        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        problem->add(b);
        objective->add(std::make_shared<LinearTerm>(0.1, b));
    }

    problem->add(objective);
    problem->finalize();

    return problem;
}

// Two special ordered sets of type 1 on continuous variables that share the variable s, a binary variable, and a
// bilinear constraint with variables of both sets. The objective is smallest with a1 and a2 both nonzero, so a solution
// of the NLP problem without the sets would not fulfill them.
ProblemPtr makeSpecialOrderedSetProblem(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    auto a1 = std::make_shared<Variable>("a1", E_VariableType::Real, 0.0, 2.0);
    auto a2 = std::make_shared<Variable>("a2", E_VariableType::Real, 0.0, 2.0);
    auto s = std::make_shared<Variable>("s", E_VariableType::Real, 0.0, 2.0);
    auto c1 = std::make_shared<Variable>("c1", E_VariableType::Real, 0.0, 2.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ a1, a2, s, c1, b });

    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, a1));
    objective->add(std::make_shared<LinearTerm>(-1.0, a2));
    objective->add(std::make_shared<LinearTerm>(-1.2, c1));
    objective->add(std::make_shared<LinearTerm>(0.1, b));
    objective->add(std::make_shared<QuadraticTerm>(1.0, a1, a1));
    objective->add(std::make_shared<QuadraticTerm>(1.0, a2, a2));
    objective->add(std::make_shared<QuadraticTerm>(1.0, c1, c1));
    objective->constant = 0.5 + 0.36;
    problem->add(objective);

    auto first = std::make_shared<LinearConstraint>("first", 1.0, 1.0);
    first->add(std::make_shared<LinearTerm>(1.0, a1));
    first->add(std::make_shared<LinearTerm>(1.0, a2));
    first->add(std::make_shared<LinearTerm>(1.0, s));
    problem->add(first);

    auto second = std::make_shared<LinearConstraint>("second", 1.0, 1.0);
    second->add(std::make_shared<LinearTerm>(1.0, s));
    second->add(std::make_shared<LinearTerm>(1.0, c1));
    problem->add(second);

    auto product = std::make_shared<QuadraticConstraint>("product", 0.5, SHOT_DBL_MAX);
    product->add(std::make_shared<QuadraticTerm>(1.0, a1, c1));
    product->add(std::make_shared<QuadraticTerm>(1.0, a2, c1));
    problem->add(product);

    problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::One, Variables { a1, a2, s }));
    problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::One, Variables { s, c1 }));
    problem->finalize();

    return problem;
}

bool defaultsTest()
{
    bool passed = true;

    for(bool discrete : { false, true })
    {
        for(bool convex : { false, true })
        {
            for(int overrideSource : { -1, 0, 1, 3 })
            {
                Solver solver;
                applyTestMIPSolver(solver);
                solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
                solver.updateSetting("Presolve.FeasibilityBased.Use", false);
                solver.updateSetting("Primal.FixedInteger.Use", false);
                auto env = solver.getEnvironment();

                if(overrideSource >= 0)
                    env->settings->updateSetting(
                        "Primal.FixedInteger.Source", overrideSource, E_SettingPriority::OptionsFile);

                if(!solver.setProblem(makeProblem(env, discrete, convex)))
                    return expect(false, "could not set the problem");

                int expected = overrideSource >= 0 ? overrideSource : (convex ? 3 : (discrete ? 0 : 1));
                passed = expect(solver.getSetting<int>("Primal.FixedInteger.Source") == expected,
                             "wrong source for discrete=" + std::to_string(discrete) + ", convex="
                                 + std::to_string(convex) + ", override=" + std::to_string(overrideSource))
                    && passed;
            }
        }
    }

    Solver solver;
    applyTestMIPSolver(solver);
    auto markup = solver.getSettingsAsMarkup();
    passed = expect(markup.find("Nonconvex continuous default: 1") != std::string::npos,
                 "the continuous recommendation is missing from the options reference")
        && passed;

    return passed;
}

bool selectionTest()
{
    bool passed = true;

    for(bool discrete : { false, true })
    {
        for(int limit : { -1, 1, 2, 0 })
        {
            Solver solver;
            applyTestMIPSolver(solver);
            solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver.updateSetting("Primal.FixedInteger.Source", 0);
            solver.updateSetting("Primal.FixedInteger.CallStrategy", 0);
            solver.updateSetting("Primal.FixedInteger.OnlyUniqueIntegerCombinations", false);
            auto env = solver.getEnvironment();
            env->problem = makeProblem(env, discrete);
            env->reformulatedProblem = env->problem;

            if(limit >= 0)
                solver.updateSetting("Primal.FixedInteger.MaxStartsPerCall", limit);

            for(int i = 0; i < 8; i++)
            {
                env->results->createIteration();
                auto iteration = env->results->getCurrentIteration();
                iteration->isDualProblemDiscrete = discrete;
                iteration->solutionStatus = E_ProblemSolutionStatus::Feasible;
                VectorDouble point { 0.1 * i, 1.0 };

                if(discrete)
                    point.push_back(i % 2);

                iteration->solutionPoints.push_back(
                    SolutionPoint { point, 0.0, iteration->iterationNumber, { 0, 1.0 }, false, 0.0 });
            }

            auto iteration = env->results->getCurrentIteration();
            iteration->solutionPoints.clear();

            for(auto& previous : env->results->iterations)
            {
                if(previous != iteration)
                    iteration->solutionPoints.push_back(previous->solutionPoints.front());
            }

            VectorDouble lastPoint { 0.7, 1.0 };

            if(discrete)
                lastPoint.push_back(1.0);

            iteration->solutionPoints.push_back(SolutionPoint { lastPoint, 0.0, 8, { 0, 1.0 }, false, 0.0 });
            TaskSelectPrimalFixedNLPPointsFromSolutionPool select(env);
            select.run();
            auto& candidates = env->primalSolver->fixedPrimalNLPCandidates;
            size_t expected = limit == -1 ? 5 : (limit == 0 ? 8 : limit);
            passed = expect(candidates.size() == expected, "wrong number of selected starts") && passed;
            passed = expect(env->primalSolver->usedPrimalNLPCandidates.empty(),
                         "selection marked unsolved candidates as tested")
                && passed;

            if(candidates.size() >= 2)
            {
                env->primalSolver->usedPrimalNLPCandidates.assign(candidates.begin(), candidates.begin() + 2);
                candidates.clear();
                select.run();
                passed = expect(candidates.size() == std::min(expected, size_t(6))
                                 && candidates.front().point.front() == 0.2,
                             "previously unselected starts were lost")
                    && passed;
            }

            candidates.clear();
            env->primalSolver->usedPrimalNLPCandidates.clear();
            solver.updateSetting("Primal.FixedInteger.MaxStartsPerCall", 1);
            solver.updateSetting("Primal.PolishSolution.NumberOfPoints", 8);
            TaskSelectPrimalFixedNLPPointsFromSolutionPool polish(env, true);
            polish.run();
            passed = expect(candidates.size() == 8, "the search limit incorrectly capped final polishing") && passed;
        }
    }

    return passed;
}

#ifdef HAS_IPOPT
bool loggingTest()
{
    std::ostringstream log;
    Solver solver(std::make_shared<spdlog::sinks::ostream_sink_mt>(log));
    solver.updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver.updateSetting("Primal.FixedInteger.CreateSupportingHyperplanes", false);
    solver.updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
    auto env = solver.getEnvironment();
    env->output->setLogLevels(E_LogLevel::Debug, E_LogLevel::Off);
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
    problem->add({ x, y });
    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    objective->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(objective);
    auto constraint = std::make_shared<LinearConstraint>("lower", 1.0, SHOT_DBL_MAX);
    constraint->add(std::make_shared<LinearTerm>(1.0, problem->allVariables[0]));
    constraint->add(std::make_shared<LinearTerm>(1.0, problem->allVariables[1]));
    problem->add(constraint);
    auto quadratic = std::make_shared<QuadraticConstraint>("product", SHOT_DBL_MIN, 0.5);
    quadratic->add(std::make_shared<QuadraticTerm>(1.0, problem->allVariables[0], problem->allVariables[1]));
    problem->add(quadratic);
    problem->finalize();
    env->problem = problem;
    env->reformulatedProblem = problem;

    for(int i = 0; i < 7; i++)
        env->results->createIteration();

    env->solutionStatistics.numberOfProblemsFixedNLP = 40;
    std::vector<PrimalFixedNLPCandidate> candidates;
    candidates.push_back(env->primalSolver->createFixedNLPCandidate(
        { 0.7, 0.7 }, E_PrimalNLPSource::FirstSolution, 0.98, 7, { 0, 0.0 }));
    candidates.push_back(env->primalSolver->createFixedNLPCandidate(
        { 1.0, 1.0 }, E_PrimalNLPSource::InfeasibleSolution, 2.0, 7, { 0, 0.5 }));
    TaskSelectPrimalCandidatesFromNLP solve(env, ES_PrimalNLPProblemSource::OriginalProblem);
    auto status = solve.solveFixedNLPCandidates(candidates);
    env->output->flush();
    auto output = log.str();

    return expect(status == E_NLPSolutionStatus::Optimal || status == E_NLPSolutionStatus::Feasible,
               "the NLP did not converge")
        && expect(std::abs(solver.getPrimalBound() - 0.5) < 1e-6, "the NLP solution has the wrong objective")
        && expect(output.find("NLP solve #41 (SHOT iteration 7), start 1/2") != std::string::npos,
            "the first NLP solve and batch counters are missing")
        && expect(output.find("NLP solve #42 (SHOT iteration 7), start 2/2") != std::string::npos,
            "the second NLP solve and batch counters are missing")
        && expect(
            output.find("dual pool point violating the nonlinear constraints (original problem)") != std::string::npos,
            "the candidate source is unclear")
        && expect(output.find("    42: NLPPOOL-O") != std::string::npos,
            "the NLP row does not show the NLP solve number and the new pool label")
        && expect(output.find("NLPUNFEA") == std::string::npos, "the ambiguous infeasibility label remains");
}
#endif

bool specialOrderedSetChoicesTest()
{
    bool passed = true;

    Solver solver;
    applyTestMIPSolver(solver);
    solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver.updateSetting("Primal.FixedInteger.OnlyUniqueIntegerCombinations", true);
    auto env = solver.getEnvironment();
    auto problem = makeSpecialOrderedSetProblem(env);
    env->problem = problem;
    env->reformulatedProblem = problem;

    // The point does not fulfill the first set, and the largest value decides the choice
    VectorDouble point { 0.3, 0.7, 0.0, 1.0, 1.0 };
    passed = expect(problem->hasNondiscreteSpecialOrderedSetVariables(), "the continuous set variables are not found")
        && passed;
    passed = expect(problem->getSpecialOrderedSetChoices(point) == VectorInteger { 1, 1 }, "wrong choices in the sets")
        && passed;
    passed = expect(problem->getSpecialOrderedSetZeroVariables(point) == VectorInteger { 0, 2 },
                 "wrong variables fixed to zero, or the shared variable is not listed once")
        && passed;

    // With the same binary value, the other choice in the first set is another combination
    auto firstCandidate = env->primalSolver->createFixedNLPCandidate(
        { 1.0, 0.0, 0.0, 1.0, 1.0 }, E_PrimalNLPSource::FirstSolution, 0.0, 1, { 0, 0.0 });
    auto secondCandidate = env->primalSolver->createFixedNLPCandidate(
        { 0.0, 1.0, 0.0, 1.0, 1.0 }, E_PrimalNLPSource::FirstSolution, 0.0, 1, { 0, 0.0 });
    auto sameCandidate = env->primalSolver->createFixedNLPCandidate(
        { 0.9, 0.0, 0.0, 0.8, 1.0 }, E_PrimalNLPSource::FirstSolution, 0.0, 1, { 0, 0.0 });
    passed = expect(firstCandidate.discreteVariablePointHashes != secondCandidate.discreteVariablePointHashes,
                 "candidates with different choices in the sets have the same combination")
        && passed;
    passed = expect(firstCandidate.discreteVariablePointHashes == sameCandidate.discreteVariablePointHashes,
                 "candidates with the same choices in the sets have different combinations")
        && passed;

    // In a set of type 2, the adjacent pair with the largest sum is chosen, and both of them can be nonzero
    problem->specialOrderedSets[0]->type = E_SOSType::Two;
    point = { 0.1, 0.4, 0.5, 0.4, 1.0 };
    passed = expect(problem->getSpecialOrderedSetChoices(point) == VectorInteger { 1, 0 },
                 "wrong choices in the set of type 2")
        && passed;
    passed = expect(problem->getSpecialOrderedSetZeroVariables(point) == VectorInteger { 0, 3 },
                 "wrong variables fixed to zero with a set of type 2")
        && passed;

    return passed;
}

// The starting points of the feasibility-directed restarts for two continuous variables in the nonconvex constraints
// x*y = 4 and x^2 + y^2 + b <= 10, with the binary variable b fixed: the consensus steps reach the feasible set from an
// infeasible seed within the bounds, the starts are distinct and differ from the tried ones, and a product of a binary
// and a continuous variable is linear when the binary variable is fixed
bool feasibilityRestartStartsTest()
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, y, b });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(objective);

    auto product = std::make_shared<QuadraticConstraint>("product", 4.0, 4.0);
    product->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    problem->add(product);

    auto ball = std::make_shared<QuadraticConstraint>("ball", SHOT_DBL_MIN, 10.0);
    ball->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    ball->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    ball->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(ball);
    problem->finalize();

    FeasibilityRestarts restarts(env, problem);

    VectorInteger fixedIndexes { b->getIndex() };
    VectorDouble fixedValues { 1.0 };
    std::vector<bool> isFixed { false, false, true };
    VectorDouble seed { 0.5, 0.5, 0.0 };

    auto seedViolation = restarts.calculateScaledViolation(seed);
    auto moved = restarts.takeConsensusSteps({ 0.5, 0.5, 1.0 }, isFixed, 20);
    auto movedViolation = restarts.calculateScaledViolation(moved);

    bool isMovedWithinBounds = moved[0] >= 0.0 && moved[0] <= 10.0 && moved[1] >= 0.0 && moved[1] <= 10.0;

    auto starts = restarts.createStarts(fixedIndexes, fixedValues, { seed }, { }, 3);

    bool areStartsValid = !starts.empty() && starts.size() <= 3;

    for(size_t i = 0; i < starts.size(); i++)
    {
        areStartsValid = areStartsValid && starts[i].size() == 3 && starts[i][2] == 1.0;

        for(size_t j = 0; j < i; j++)
        {
            areStartsValid = areStartsValid
                && (std::abs(starts[i][0] - starts[j][0]) > 1e-6 || std::abs(starts[i][1] - starts[j][1]) > 1e-6);
        }
    }

    auto firstViolation = starts.empty() ? std::nullopt : restarts.calculateScaledViolation(starts[0]);

    // The best start is a tried one the next time
    auto otherStarts = starts.empty() ? std::vector<VectorDouble>()
                                      : restarts.createStarts(fixedIndexes, fixedValues, { seed }, { starts[0] }, 3);

    bool isTriedStartSkipped = std::none_of(otherStarts.begin(), otherStarts.end(), [&](const VectorDouble& P)
        { return (std::abs(P[0] - starts[0][0]) < 1e-6 && std::abs(P[1] - starts[0][1]) < 1e-6); });

    // z*c + z*d = 1 with the binary variables c and d fixed is linear in z
    auto linearProblem = std::make_shared<Problem>(env);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 10.0);
    auto c = std::make_shared<Variable>("c", E_VariableType::Binary, 0.0, 1.0);
    auto d = std::make_shared<Variable>("d", E_VariableType::Binary, 0.0, 1.0);
    linearProblem->add({ z, c, d });

    auto linearObjective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    linearObjective->add(std::make_shared<LinearTerm>(1.0, z));
    linearProblem->add(linearObjective);

    auto bilinear = std::make_shared<QuadraticConstraint>("bilinear", 1.0, 1.0);
    bilinear->add(std::make_shared<QuadraticTerm>(1.0, z, c));
    bilinear->add(std::make_shared<QuadraticTerm>(1.0, z, d));
    linearProblem->add(bilinear);
    linearProblem->finalize();

    FeasibilityRestarts linearRestarts(env, linearProblem);

    return expect(restarts.canFixedProblemBeNonconvex(), "the fixed problem was not considered nonconvex")
        && expect(!linearRestarts.canFixedProblemBeNonconvex(),
            "products of binary and continuous variables were considered nonconvex")
        && expect(seedViolation && *seedViolation > 0.5, "the seed is not infeasible")
        && expect(movedViolation && *movedViolation <= 1e-5, "the consensus steps did not reach the feasible set")
        && expect(isMovedWithinBounds, "the consensus steps left the bounds")
        && expect(areStartsValid, "the starts are not distinct points with the fixed value")
        && expect(firstViolation && *firstViolation <= 1e-5, "the best start is not feasible")
        && expect(isTriedStartSkipped, "a tried start was selected again");
}

// Two assignments that share fixed variables: positions 0 and 4 agree with the incumbent in both, 2 differs in both
// and 1 and 3 in one each
bool RINSNeighborhoodTest()
{
    VectorDouble incumbent { 1.0, 0.0, 2.0, 0.0, 1.0 };
    std::vector<VectorDouble> assignments { { 1.0, 1.0, 3.0, 0.0, 1.0 }, { 1.0, 0.0, 0.0, 1.0, 1.0 } };

    auto all = selectRINSFreeVariables(incumbent, assignments, 5);
    auto limited = selectRINSFreeVariables(incumbent, assignments, 2);
    auto none = selectRINSFreeVariables(incumbent, { incumbent }, 5);

    return expect(all == VectorInteger({ 1, 2, 3 }), "the free variables are not those that differ")
        && expect(limited == VectorInteger({ 1, 2 }),
            "the limited free variables are not those that differ most often, then the first ones")
        && expect(none.empty(), "an assignment equal to the incumbent gives free variables")
        && expect(isInRINSNeighborhood(assignments[0], incumbent, all)
                && isInRINSNeighborhood(assignments[1], incumbent, all),
            "an assignment that gives the free variables is not in the neighborhood")
        && expect(!isInRINSNeighborhood(assignments[1], incumbent, limited),
            "an assignment that differs at a fixed variable is in the neighborhood")
        && expect(isInRINSNeighborhood({ 1.0, 1.0, 5.0, 0.0, 1.0 }, incumbent, limited),
            "an assignment that differs only at free variables is not in the neighborhood");
}

#ifdef HAS_IPOPT
bool specialOrderedSetNLPTest()
{
    std::ostringstream log;
    Solver solver(std::make_shared<spdlog::sinks::ostream_sink_mt>(log));
    solver.updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver.updateSetting("Primal.FixedInteger.CreateSupportingHyperplanes", false);
    solver.updateSetting("Dual.HyperplaneCuts.UseIntegerCuts", true);
    auto env = solver.getEnvironment();
    env->output->setLogLevels(E_LogLevel::Debug, E_LogLevel::Off);
    auto problem = makeSpecialOrderedSetProblem(env);
    env->problem = problem;
    env->reformulatedProblem = problem;
    env->results->createIteration();

    // a1 is chosen in the first set and c1 in the second, so a2 and s are zero, and a1 = c1 = 1 with objective value
    // 0.66. Without the sets, the optimum would be a1 = a2 = 0.5 and c1 = 1 with objective value 0.16.
    std::vector<PrimalFixedNLPCandidate> candidates;
    candidates.push_back(env->primalSolver->createFixedNLPCandidate(
        { 0.8, 0.1, 0.0, 0.9, 0.0 }, E_PrimalNLPSource::FirstSolution, 0.0, 1, { 0, 0.0 }));
    TaskSelectPrimalCandidatesFromNLP solve(env, ES_PrimalNLPProblemSource::OriginalProblem);
    auto status = solve.solveFixedNLPCandidates(candidates);
    env->output->flush();
    auto output = log.str();

    return expect(status == E_NLPSolutionStatus::Optimal || status == E_NLPSolutionStatus::Feasible,
               "the NLP did not converge")
        && expect(env->results->hasPrimalSolution(), "the NLP solution was not accepted as a primal solution")
        && expect(std::abs(solver.getPrimalBound() - 0.66) < 1e-6,
            "the NLP solution has the wrong objective, so the choices in the sets were not kept")
        && expect(
            output.find("No integer cut: the discrete variables do not determine the choices") != std::string::npos,
            "an integer cut was created although it would exclude the other choices in the sets");
}

// Two binary variables that share a nonlinear equality constraint with a continuous variable: exp(x) + b1 + b2 = 2.5.
// The objective rewards all of them, so the first MIP solution has b1 = b2 = 1, for which the fixed-integer NLP problem
// is infeasible. The feasibility pump then has to give the first primal solution with one binary variable equal to one.
bool feasibilityPumpTest()
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver->updateSetting("Primal.FeasibilityPump.Use", true);
    solver->updateSetting("Primal.FeasibilityPump.FixedNLPAttempts", 1);
    solver->updateSetting("Primal.Rootsearch.Use", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseAsFallback", false);
    solver->updateSetting("Dual.Relaxation.Use", false);
    solver->updateSetting("Presolve.Probing.Use", false);
    solver->updateSetting("Presolve.InitialPOA.Use", false);
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, b1, b2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, b1));
    objective->add(std::make_shared<LinearTerm>(-1.0, b2));
    problem->add(objective);

    auto constraint = std::make_shared<NonlinearConstraint>("constraint", 2.5, 2.5);
    constraint->add(std::make_shared<LinearTerm>(1.0, b1));
    constraint->add(std::make_shared<LinearTerm>(1.0, b2));
    constraint->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));
    problem->add(constraint);
    problem->finalize();

    if(!solver->setProblem(problem))
        return expect(false, "could not set the problem");

    if(!solver->solveProblem())
        return expect(false, "the problem was not solved");

    auto& statistics = env->solutionStatistics;
    auto& events = env->results->boundHistory.getEvents();
    auto firstPrimal = std::find_if(
        events.begin(), events.end(), [](const BoundHistoryEvent& event) { return event.primalSource.has_value(); });

    return expect(statistics.numberOfFeasibilityPumpCalls >= 1, "the feasibility pump was not called")
        && expect(statistics.numberOfFeasibilityPumpSuccessfulCalls >= 1, "the feasibility pump found no solution")
        && expect(firstPrimal != events.end() && firstPrimal->primalSource == E_PrimalSolutionSource::FeasibilityPump,
            "the first primal solution does not come from the feasibility pump")
        && expect(std::abs(solver->getPrimalBound() - (-1.0 - std::log(1.5))) < 1e-4, "wrong optimal value");
}

// Two discrete variables that share a nonlinear equality constraint with a continuous variable:
// exp(x) + y1 + y2 = rightHandSide. The relaxed NLP problem has fractional values. The objective rewards all variables,
// so the first MIP solution has both at their upper bounds, for which the fixed-integer NLP problem is infeasible. The
// direction of the MIP solution makes a batch of NLP diving infeasible, so the first primal solution also needs a
// reversal.
bool NLPDivingTest(E_VariableType type, double upperBound, double rightHandSide, double optimalSum)
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver->updateSetting("Primal.NLPDiving.Use", true);
    solver->updateSetting("Primal.NLPDiving.FixedNLPAttempts", 1);
    // A second solution in the pool could give another starting point
    solver->updateSetting("Dual.MIP.SolutionPool.Capacity", 1);
    solver->updateSetting("Primal.Rootsearch.Use", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseAsFallback", false);
    solver->updateSetting("Dual.Relaxation.Use", false);
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    solver->updateSetting("Presolve.Probing.Use", false);
    solver->updateSetting("Presolve.InitialPOA.Use", false);
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
    auto y1 = std::make_shared<Variable>("y1", type, 0.0, upperBound);
    auto y2 = std::make_shared<Variable>("y2", type, 0.0, upperBound);
    problem->add({ x, y1, y2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y1));
    objective->add(std::make_shared<LinearTerm>(-1.0, y2));
    problem->add(objective);

    auto constraint = std::make_shared<NonlinearConstraint>("constraint", rightHandSide, rightHandSide);
    constraint->add(std::make_shared<LinearTerm>(1.0, y1));
    constraint->add(std::make_shared<LinearTerm>(1.0, y2));
    constraint->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));
    problem->add(constraint);
    problem->finalize();

    if(!solver->setProblem(problem))
        return expect(false, "could not set the problem");

    if(!solver->solveProblem())
        return expect(false, "the problem was not solved");

    auto& statistics = env->solutionStatistics;
    auto& events = env->results->boundHistory.getEvents();
    auto firstPrimal = std::find_if(
        events.begin(), events.end(), [](const BoundHistoryEvent& event) { return event.primalSource.has_value(); });

    double optimalValue = -optimalSum - std::log(rightHandSide - optimalSum);

    return expect(statistics.numberOfNLPDivingCalls >= 1, "NLP diving was not called")
        && expect(statistics.numberOfNLPDivingSuccessfulCalls >= 1, "NLP diving found no solution")
        && expect(statistics.numberOfNLPDivingReversals >= 1, "NLP diving reversed no batch")
        && expect(firstPrimal != events.end() && firstPrimal->primalSource == E_PrimalSolutionSource::NLPDiving,
            "the first primal solution does not come from NLP diving")
        && expect(std::abs(solver->getPrimalBound() - optimalValue) < 1e-4, "wrong optimal value");
}

// Minimize 50 * b1 - x - y with x <= 10000 * b1 and x^2 + y^2 <= 100, where the sums of b1 and b2, b3 and b4, and b5
// and b6 are 1. In the NLP problem with the binary variables fixed, there are more equalities than free variables, and
// Ipopt then relaxes the bounds of the fixed variables. With b1 = 1e-8 in its solution, x is 1e-4 instead of 0, and the
// objective value is better than the optimal one, so that the NLP problem must be solved again with the exact bounds.
// This must also be done if Ipopt moves its solution to the original bounds, so that b1 is 0 but x is still 1e-4.
bool exactBoundsTest(bool useOriginalBounds)
{
    auto solver = createTestSolver();

    // The test is run with several MIP solvers at the same time
    auto optionsFile = "exactbounds_" + std::to_string(solver->getSetting<int>("Dual.MIP.Solver")) + ".opt";
    std::ofstream(optionsFile) << "honor_original_bounds " << (useOriginalBounds ? "yes" : "no") << "\n";
    solver->updateSetting("Subsolver.Ipopt.OptionsFile", optionsFile);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver->updateSetting("Primal.FixedInteger.SourceProblem", 0);
    solver->updateSetting("Primal.Rootsearch.Use", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseAsFallback", false);

    // Only one candidate for the NLP problem, with the same integer values for all solvers
    solver->updateSetting("Termination.IterationLimit", 1);
    solver->updateSetting("Dual.MIP.SolutionPool.Capacity", 1);
    solver->updateSetting("Dual.CutStrategy", static_cast<int>(ES_HyperplaneCutStrategy::ECP));
    solver->updateSetting("Dual.Relaxation.Use", false);

    // Otherwise the binary variables are removed before the NLP problem is solved
    for(auto& step : { "FeasibilityBased", "OptimalityBased", "FoldFixedVariables", "Monotonicity", "Probing",
            "ProportionalVariables", "RedundantConstraints", "Substitution" })
        solver->updateSetting(std::string("Presolve.") + step + ".Use", false);

    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 20.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 20.0);
    problem->add({ x, y });

    std::vector<VariablePtr> binaries;

    for(int i = 1; i <= 6; i++)
    {
        binaries.push_back(std::make_shared<Variable>("b" + std::to_string(i), E_VariableType::Binary, 0.0, 1.0));
        problem->add(binaries.back());
    }

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(50.0, binaries[0]));
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y));
    problem->add(objective);

    auto switched = std::make_shared<LinearConstraint>("switched", SHOT_DBL_MIN, 0.0);
    switched->add(std::make_shared<LinearTerm>(1.0, x));
    switched->add(std::make_shared<LinearTerm>(-10000.0, binaries[0]));
    problem->add(switched);

    for(size_t i = 0; i < binaries.size(); i += 2)
    {
        auto sum = std::make_shared<LinearConstraint>("sum" + std::to_string(i / 2 + 1), 1.0, 1.0);
        sum->add(std::make_shared<LinearTerm>(1.0, binaries[i]));
        sum->add(std::make_shared<LinearTerm>(1.0, binaries[i + 1]));
        problem->add(sum);
    }

    auto circle = std::make_shared<QuadraticConstraint>("circle", SHOT_DBL_MIN, 100.0);
    circle->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    circle->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(circle);
    problem->finalize();

    if(!solver->setProblem(problem))
        return expect(false, "could not set the problem");

    solver->solveProblem();
    std::remove(optionsFile.c_str());

    return expect(env->solutionStatistics.numberOfProblemsFixedNLP == 2, "the NLP problem was not solved again")
        && expect(env->results->hasPrimalSolution(), "the solution of the NLP problem was rejected")
        && expect(std::abs(solver->getPrimalBound() + 10.0) < 1e-5, "wrong primal bound");
}

// Minimize z - 10 * b with x + y + b = 1 and x^0.8 + y^0.8 <= z, where the powers are not defined for negative values.
// With b = 1, x and y are zero, and Ipopt moves slightly below their lower bounds if these are relaxed. The fixed NLP
// problem must be solved in the first attempt.
bool undefinedOutsideBoundsTest()
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver->updateSetting("Primal.FixedInteger.SourceProblem", 0);
    solver->updateSetting("Primal.Rootsearch.Use", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseAsFallback", false);

    // Only one NLP problem, with the same MIP solution for all solvers
    solver->updateSetting("Termination.IterationLimit", 1);
    solver->updateSetting("Dual.MIP.SolutionPool.Capacity", 1);
    solver->updateSetting("Dual.CutStrategy", static_cast<int>(ES_HyperplaneCutStrategy::ECP));
    solver->updateSetting("Dual.Relaxation.Use", false);

    // Otherwise x and y are removed or bounded away from zero before the NLP problem is solved
    for(auto& step : { "FeasibilityBased", "OptimalityBased", "FoldFixedVariables", "Monotonicity", "Probing",
            "ProportionalVariables", "RedundantConstraints", "Substitution" })
        solver->updateSetting(std::string("Presolve.") + step + ".Use", false);

    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 4.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 4.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 50.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, y, z, b });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    objective->add(std::make_shared<LinearTerm>(-10.0, b));
    problem->add(objective);

    auto sum = std::make_shared<LinearConstraint>("sum", 1.0, 1.0);
    sum->add(std::make_shared<LinearTerm>(1.0, x));
    sum->add(std::make_shared<LinearTerm>(1.0, y));
    sum->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(sum);

    auto createPower = [](const VariablePtr& variable)
    {
        return (std::make_shared<ExpressionPower>(
            std::make_shared<ExpressionVariable>(variable), std::make_shared<ExpressionConstant>(0.8)));
    };

    auto constraint = std::make_shared<NonlinearConstraint>("constraint", SHOT_DBL_MIN, 0.0);
    constraint->add(std::make_shared<ExpressionSum>(createPower(x), createPower(y)));
    constraint->add(std::make_shared<LinearTerm>(-1.0, z));
    problem->add(constraint);
    problem->finalize();

    if(!solver->setProblem(problem))
        return expect(false, "could not set the problem");

    solver->solveProblem();

    // A failed solve is followed by another one without a starting point for the continuous variables
    return expect(env->solutionStatistics.numberOfProblemsFixedNLP == 1, "the NLP problem was not solved once")
        && expect(std::abs(solver->getPrimalBound() + 10.0) < 1e-4, "wrong primal bound");
}

// A nonconvex problem with binary variables whose fixed-integer NLP problems often give no new incumbent, so that the
// feasibility-directed restarts solve them again from other starting points without changing the optimal value
bool feasibilityRestartsTest()
{
    // Solves the problem with the restarts and the given time share of the restarts
    auto solve = [](double maxTimeShare) -> std::optional<std::pair<SolutionStatistics, double>>
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
        solver->updateSetting("Primal.FixedInteger.Restarts.Use", true);
        solver->updateSetting("Primal.FixedInteger.Restarts.MaxTimeShare", maxTimeShare);
        solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver->updateSetting("Termination.TimeLimit", 60.0);

        if(!solver->setProblem("data/windfac.osil") || !solver->solveProblem())
            return (std::nullopt);

        return (std::make_pair(solver->getEnvironment()->solutionStatistics, solver->getPrimalBound()));
    };

    // A share large enough that the time does not limit the restarts
    auto restarts = solve(100.0);

    if(!restarts)
        return expect(false, "the problem was not solved with the restarts");

    auto& [statistics, primalBound] = *restarts;

    if(!(expect(statistics.numberOfFeasibilityRestartCalls >= 1, "the restarts were not called")
           && expect(statistics.numberOfFeasibilityRestartStarts >= 1, "no NLP problem was solved from a restart")
           && expect(statistics.numberOfFeasibilityRestartAssignments <= statistics.numberOfFeasibilityRestartStarts,
               "an assignment was restarted without an NLP problem")
           && expect(statistics.feasibilityRestartTotalTime >= statistics.feasibilityRestartTime,
               "the total time of the restarts is less than the time to create their starts")
           && expect(std::abs(primalBound - 0.254487) < 1e-5, "wrong optimal value")))
        return (false);

    // Without time for the restarts, none is solved
    auto noTime = solve(0.0);

    if(!noTime)
        return expect(false, "the problem was not solved without time for the restarts");

    return expect(noTime->first.numberOfFeasibilityRestartCalls == 0, "the restarts were called without time")
        && expect(noTime->first.numberOfFeasibilityRestartStarts == 0, "a restart was solved without time")
        && expect(std::abs(noTime->second - 0.254487) < 1e-5, "wrong optimal value without time for the restarts");
}

// A problem without a solution, whose relaxed NLP problem has one: exp(x) is in [1, 1.35], so y1 + y2 = 4.7 - exp(x)
// has no integer value. The primal strategy, i.e., Primal.FeasibilityPump or Primal.NLPDiving, is therefore called
// until its limit unless it turns itself off, which it should only do if an NLP problem reaches its time limit before
// any has been solved. An NLP problem reaches its time limit immediately from the call isLimitReachedFrom.
// A convex problem, min -x - b1 - b2 s.t. exp(x) + 2 b1 + 2 b2 <= 4, whose first MIP solution has both binary variables
// at one, for which the fixed-integer NLP problem is infeasible. The feasibility subproblem has its solution in x = 0
// with the slack one, and the cutting plane there, 1 + x + 2 b1 + 2 b2 <= 4, excludes the assignment.
bool feasibilitySubproblemTest(ES_FeasibilitySubproblemNorm norm)
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver->updateSetting("Primal.FixedInteger.FeasibilitySubproblem.Use", true);
    solver->updateSetting("Primal.FixedInteger.FeasibilitySubproblem.Norm", static_cast<int>(norm));
    // In the single-tree strategy, the first MIP solution comes after the cuts of the interior point
    solver->updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::MultiTree));
    solver->updateSetting("Primal.Rootsearch.Use", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseAsFallback", false);
    solver->updateSetting("Dual.Relaxation.Use", false);
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    solver->updateSetting("Presolve.Probing.Use", false);
    solver->updateSetting("Presolve.InitialPOA.Use", false);
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 1.0);
    problem->add({ x, b1, b2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, b1));
    objective->add(std::make_shared<LinearTerm>(-1.0, b2));
    problem->add(objective);

    auto constraint = std::make_shared<NonlinearConstraint>("constraint", SHOT_DBL_MIN, 4.0);
    constraint->add(std::make_shared<LinearTerm>(2.0, b1));
    constraint->add(std::make_shared<LinearTerm>(2.0, b2));
    constraint->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));
    problem->add(constraint);
    problem->finalize();

    if(!solver->setProblem(problem))
        return expect(false, "could not set the problem");

    if(!solver->solveProblem())
        return expect(false, "the problem was not solved");

    auto& statistics = env->solutionStatistics;
    auto& hyperplanes = env->dualSolver->generatedHyperplanes;

    // The cutting plane of the subproblem, evaluated in the excluded assignment with x at its lower bound
    bool isAssignmentExcluded = std::any_of(hyperplanes.begin(), hyperplanes.end(),
        [&](const GeneratedHyperplanePtr& HP)
        {
            if(HP->sourceHyperplane->source != E_HyperplaneSource::FeasibilitySubproblem)
                return (false);

            auto hyperplane = std::dynamic_pointer_cast<ConstraintHyperplane>(HP->sourceHyperplane);
            auto& point = hyperplane->generatedPoint;
            auto gradient = hyperplane->sourceConstraint->calculateGradient(point, true);
            double value
                = hyperplane->sourceConstraint->calculateFunctionValue(point) - hyperplane->sourceConstraint->valueRHS;
            VectorDouble assignment = { 0.0, 1.0, 1.0 };

            for(auto& G : gradient)
                value += G.second * (assignment[G.first->getIndex()] - point[G.first->getIndex()]);

            return (value > 0.5);
        });

    return expect(statistics.numberOfFeasibilitySubproblems >= 1, "the feasibility subproblem was not solved")
        && expect(statistics.numberOfFeasibilitySubproblemSolutions >= 1, "the feasibility subproblem has no solution")
        && expect(statistics.numberOfFeasibilitySubproblemCuts >= 1, "the feasibility subproblem added no cuts")
        && expect(isAssignmentExcluded, "no cut of the feasibility subproblem excludes the infeasible assignment")
        && expect(std::abs(solver->getPrimalBound() - (-1.0 - std::log(2.0))) < 1e-4, "wrong optimal value");
}

bool turnOffTest(const std::string& strategy, int isLimitReachedFrom, int expectedCalls)
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
    solver->updateSetting(strategy + ".Use", true);
    solver->updateSetting(strategy + ".FixedNLPAttempts", 1);
    solver->updateSetting(strategy + ".MaxCalls", 3);
    solver->updateSetting("Primal.FixedInteger.CallStrategy", static_cast<int>(ES_PrimalNLPStrategy::AlwaysUse));
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
    solver->updateSetting("Primal.FixedInteger.Enumeration.UseAsFallback", false);
    solver->updateSetting("Dual.Relaxation.Use", false);
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    solver->updateSetting("Presolve.OptimalityBased.Use", false);
    solver->updateSetting("Presolve.Probing.Use", false);
    solver->updateSetting("Presolve.InitialPOA.Use", false);
    auto env = solver->getEnvironment();

    auto getNumberOfCalls = [&]()
    {
        return (strategy == "Primal.NLPDiving" ? env->solutionStatistics.numberOfNLPDivingCalls
                                               : env->solutionStatistics.numberOfFeasibilityPumpCalls);
    };

    if(isLimitReachedFrom == 1)
        solver->updateSetting(strategy + ".NLPTimeLimit", 0.0);

    // Called in each iteration
    solver->registerCallback<TerminationCheckContext>(
        [&](TerminationCheckContext&)
        {
            if(getNumberOfCalls() >= isLimitReachedFrom - 1)
                solver->updateSetting(strategy + ".NLPTimeLimit", 0.0);
        });

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 0.3);
    auto y1 = std::make_shared<Variable>("y1", E_VariableType::Integer, 0.0, 3.0);
    auto y2 = std::make_shared<Variable>("y2", E_VariableType::Integer, 0.0, 3.0);
    problem->add({ x, y1, y2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y1));
    objective->add(std::make_shared<LinearTerm>(-1.0, y2));
    problem->add(objective);

    auto constraint = std::make_shared<NonlinearConstraint>("constraint", 4.7, 4.7);
    constraint->add(std::make_shared<LinearTerm>(1.0, y1));
    constraint->add(std::make_shared<LinearTerm>(1.0, y2));
    constraint->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));
    problem->add(constraint);
    problem->finalize();

    if(!solver->setProblem(problem))
        return expect(false, "could not set the problem");

    solver->solveProblem();

    return expect(!env->results->hasPrimalSolution(), "a problem without a solution has a primal solution")
        && expect(getNumberOfCalls() == expectedCalls,
            strategy + " was called " + std::to_string(getNumberOfCalls()) + " times instead of "
                + std::to_string(expectedCalls));
}

// A nonconvex problem whose primal bound stalls, so that RINS is called; the dual bound must stay valid
// A convex problem, min -x - sum b_i s.t. exp(x) + 2 sum b_i <= 4 with five binary variables, whose first MIP solutions
// have too many binary variables at one. The point farthest from the cuts has them all at zero, which is a feasible
// assignment, and the optimum has one of them at one.
// A problem with binary variables, min -x - sum b_i (or max x + sum b_i) s.t. exp(x) + 2 sum b_i <= 4 and
// exp(0.5 - x) <= 1, solved with the center-cut heuristic as the only source of fixed-integer NLP problems
bool centerCutTest()
{
    struct Result
    {
        SolutionStatistics statistics;
        double primalBound;
        bool isCenterCutSolution;
        bool areTimesRecorded;
    };

    auto solve = [](bool isMaximization, ES_TreeStrategy treeStrategy, double objectiveTarget,
                     double minRadius) -> std::optional<Result>
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
        // Without the fixed-integer NLP strategy, the heuristic is called for the first MIP solution, whichever it is
        solver->updateSetting("Primal.FixedInteger.Use", false);
        solver->updateSetting("Primal.CenterCut.Use", true);
        solver->updateSetting("Primal.CenterCut.FixedNLPAttempts", 0);
        solver->updateSetting("Primal.CenterCut.UseObjectiveTarget", true);
        solver->updateSetting("Primal.CenterCut.ObjectiveTarget", objectiveTarget);
        solver->updateSetting("Primal.CenterCut.MinRadius", minRadius);
        // The MIP solvers without the single-tree strategy use the multi-tree strategy. The interior point and the
        // line searches of ESH give primal solutions before the heuristic is called
        solver->updateSetting("Dual.TreeStrategy", static_cast<int>(treeStrategy));
        solver->updateSetting("Dual.CutStrategy", static_cast<int>(ES_HyperplaneCutStrategy::ECP));
        solver->updateSetting("Primal.Rootsearch.Use", false);
        solver->updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
        solver->updateSetting("Primal.FixedInteger.Enumeration.UseAsFallback", false);
        solver->updateSetting("Dual.Relaxation.Use", false);
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        solver->updateSetting("Presolve.Probing.Use", false);
        solver->updateSetting("Presolve.InitialPOA.Use", false);
        auto env = solver->getEnvironment();

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
        problem->add(x);

        double sign = isMaximization ? 1.0 : -1.0;
        auto objective = std::make_shared<LinearObjectiveFunction>(
            isMaximization ? E_ObjectiveFunctionDirection::Maximize : E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(sign, x));

        auto constraint = std::make_shared<NonlinearConstraint>("constraint", SHOT_DBL_MIN, 4.0);
        constraint->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));

        // x >= 0.5, so that the MIP solutions with x at a bound, e.g., the first one of a MIP solver, are infeasible
        auto lowerConstraint = std::make_shared<NonlinearConstraint>("lower", SHOT_DBL_MIN, 1.0);
        lowerConstraint->add(
            std::make_shared<ExpressionExp>(std::make_shared<ExpressionSum>(std::make_shared<ExpressionConstant>(0.5),
                std::make_shared<ExpressionNegate>(std::make_shared<ExpressionVariable>(x)))));

        for(int i = 1; i <= 5; i++)
        {
            auto b = std::make_shared<Variable>("b" + std::to_string(i), E_VariableType::Binary, 0.0, 1.0);
            problem->add(b);
            objective->add(std::make_shared<LinearTerm>(sign, b));
            constraint->add(std::make_shared<LinearTerm>(2.0, b));
        }

        problem->add(objective);
        problem->add(constraint);
        problem->add(lowerConstraint);
        problem->finalize();

        if(!solver->setProblem(problem) || !solver->solveProblem())
            return (std::nullopt);

        return (Result { env->solutionStatistics, solver->getPrimalBound(),
            env->results->primalSolutionSourceStatistics.count(E_PrimalSolutionSource::CenterCut) > 0,
            env->solutionStatistics.centerCutMIPTime > 0.0
                && env->timing->getElapsedTime("PrimalBoundStrategyCenterCut")
                    >= env->solutionStatistics.centerCutMIPTime });
    };

    double optimalValue = 1.0 + std::log(2.0);

    // The center with the objective target is used if its objective value is better, so only with the right sign of the
    // target. The single-tree strategy has no finite dual bound at the first MIP solution, so no target.
    for(bool isMaximization : { false, true })
    {
        for(auto treeStrategy : { ES_TreeStrategy::MultiTree, ES_TreeStrategy::SingleTree })
        {
            std::string description = fmt::format("{}, {}", isMaximization ? "maximization" : "minimization",
                treeStrategy == ES_TreeStrategy::MultiTree ? "multi-tree" : "single-tree");

            auto result = solve(isMaximization, treeStrategy, 0.01, 1e-8);

            if(!result)
                return expect(false, "the problem was not solved: " + description);

            auto& statistics = result->statistics;

            if(!(expect(
                     statistics.numberOfCenterCutCalls >= 1, "the center-cut heuristic was not called: " + description)
                   && expect(statistics.numberOfCenterCutCuts >= 1,
                       "the MIP problem of the center-cut heuristic has no cuts: " + description)
                   && expect(statistics.numberOfCenterCutSuccessfulCalls >= 1 && result->isCenterCutSolution,
                       "the center-cut heuristic gave no primal solution: " + description)
                   && expect(
                       treeStrategy == ES_TreeStrategy::SingleTree || statistics.numberOfCenterCutTargetCenters >= 1,
                       "no center with the objective target: " + description)
                   && expect(result->areTimesRecorded, "the times of the center-cut heuristic are not recorded")
                   && expect(std::abs(result->primalBound - (isMaximization ? optimalValue : -optimalValue)) < 1e-4,
                       "wrong optimal value: " + description)))
                return (false);
        }
    }

    // With a smallest radius above the largest one, the heuristic is stopped after the first call without the target
    // or a fixed-integer NLP problem
    auto stopped = solve(false, ES_TreeStrategy::MultiTree, 0.5, 1e6);

    if(!stopped)
        return expect(false, "the problem was not solved with the large smallest radius");

    return expect(stopped->statistics.numberOfCenterCutCalls == 1, "the heuristic was not stopped after one call")
        && expect(
            stopped->statistics.numberOfCenterCutTargetCenters == 0, "a center with the objective target was used")
        && expect(stopped->statistics.numberOfCenterCutAssignments == 0 && !stopped->isCenterCutSolution,
            "the heuristic tried an assignment without a center")
        && expect(
            std::abs(stopped->primalBound + optimalValue) < 1e-4, "wrong optimal value with the stopped heuristic");
}

bool RINSTest()
{
    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver->updateSetting("Primal.RINS.Use", true);
    solver->updateSetting("Primal.RINS.StallIterations", 1);
    auto env = solver->getEnvironment();

    if(!solver->setProblem("data/windfac.osil"))
        return expect(false, "could not set the problem");

    if(!solver->solveProblem())
        return expect(false, "the problem was not solved");

    auto& statistics = env->solutionStatistics;
    double optimalValue = 0.254487;

    return expect(statistics.numberOfRINSCalls >= 1, "RINS was not called")
        && expect(statistics.numberOfRINSAssignments >= 1, "RINS gave no assignment")
        && expect(statistics.numberOfRINSSubMIPs >= 1 && statistics.RINSSubMIPTime > 0.0
                && env->timing->getElapsedTime("PrimalBoundStrategyRINS") >= statistics.RINSSubMIPTime,
            "the times of RINS are not recorded")
        && expect(std::abs(solver->getPrimalBound() - optimalValue) < 1e-5, "wrong optimal value")
        && expect(solver->getCurrentDualBound() <= optimalValue + 1e-5, "the dual bound is not valid");
}

// The fixed-integer NLP problems of the presolved problem, where a variable in two terms is eliminated: it is missing
// in the functions of the NLP problem, and gets its value in the primal solution from presolve
bool presolvedSourceTest()
{
    auto solve = [](ES_PrimalNLPProblemSource source, ES_TreeStrategy treeStrategy, bool useSubstitution,
                     const std::string& label) -> std::optional<double>
    {
        std::ostringstream log;
        Solver solver(std::make_shared<spdlog::sinks::ostream_sink_mt>(log));
        applyTestMIPSolver(solver);
        solver.updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
        solver.updateSetting("Primal.FixedInteger.Solver", static_cast<int>(ES_PrimalNLPSolver::Ipopt));
        solver.updateSetting("Primal.FixedInteger.SourceProblem", static_cast<int>(source));
        solver.updateSetting("Primal.FixedInteger.CallStrategy", 0);
        solver.updateSetting("Primal.FixedInteger.Enumeration.UseInitially", false);
        solver.updateSetting("Presolve.ProportionalVariables.Use", useSubstitution);
        solver.updateSetting("Presolve.Substitution.Use", useSubstitution);
        solver.updateSetting("Dual.TreeStrategy", static_cast<int>(treeStrategy));
        auto env = solver.getEnvironment();

        auto problem = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.1, 4.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.1, 4.0);
        auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.2, 8.0);
        auto r = std::make_shared<Variable>("r", E_VariableType::Binary, 0.0, 1.0);
        auto k = std::make_shared<Variable>("k", E_VariableType::Binary, 0.0, 1.0);
        auto i = std::make_shared<Variable>("i", E_VariableType::Integer, 0.0, 3.0);
        problem->add({ x, y, w, r, k, i });

        // minimize (x - 3)^2 + w + 1.5 r + 0.7 k + 0.6 i
        auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        objective->add(std::make_shared<LinearTerm>(-6.0, x));
        objective->add(std::make_shared<LinearTerm>(1.0, w));
        objective->add(std::make_shared<LinearTerm>(1.5, r));
        objective->add(std::make_shared<LinearTerm>(0.7, k));
        objective->add(std::make_shared<LinearTerm>(0.6, i));
        objective->constant = 9.0;
        problem->add(objective);

        // w = 2 y
        auto proportional = std::make_shared<LinearConstraint>("proportional", 0.0, 0.0);
        proportional->add(std::make_shared<LinearTerm>(1.0, w));
        proportional->add(std::make_shared<LinearTerm>(-2.0, y));
        problem->add(proportional);

        // k = 1 - r
        auto complement = std::make_shared<LinearConstraint>("complement", 1.0, 1.0);
        complement->add(std::make_shared<LinearTerm>(1.0, r));
        complement->add(std::make_shared<LinearTerm>(1.0, k));
        problem->add(complement);

        // exp(x) + exp(y) <= 6 + 2 i
        LinearTerms exponentialTerms;
        exponentialTerms.add(std::make_shared<LinearTerm>(-2.0, i));
        problem->add(std::make_shared<NonlinearConstraint>("exponentials", exponentialTerms,
            std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)),
                std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(y))),
            SHOT_DBL_MIN, 6.0));

        // log(x) + log(w) + 2 r >= 1.5
        LinearTerms logarithmTerms;
        logarithmTerms.add(std::make_shared<LinearTerm>(2.0, r));
        problem->add(std::make_shared<NonlinearConstraint>("logarithms", logarithmTerms,
            std::make_shared<ExpressionSum>(std::make_shared<ExpressionLog>(std::make_shared<ExpressionVariable>(x)),
                std::make_shared<ExpressionLog>(std::make_shared<ExpressionVariable>(w))),
            1.5, SHOT_DBL_MAX));

        problem->finalize();

        if(!solver.setProblem(problem) || !solver.solveProblem() || !solver.hasPrimalSolution())
        {
            expect(false, "the problem was not solved");
            return (std::nullopt);
        }

        env->report->outputSolutionReport();
        env->output->flush();

        // The NLP problems are counted for the problems they are created from, and only for these
        auto& statistics = env->solutionStatistics.fixedNLPStatistics;
        std::vector<ES_PrimalNLPProblemSource> expectedSources { source };

        if(source == ES_PrimalNLPProblemSource::Both)
            expectedSources
                = { ES_PrimalNLPProblemSource::OriginalProblem, ES_PrimalNLPProblemSource::ReformulatedProblem };

        int numberOfProblems = 0;
        int numberOfPrimalSolutions = 0;
        int numberOfPrimalImprovements = 0;

        for(auto& [countedSource, counts] : statistics)
        {
            std::cout << Utilities::getProblemSourceDescription(countedSource) << ": " << counts.numberOfProblems
                      << " NLP problems, " << counts.numberOfProblemsWithSolution << " with a solution, "
                      << counts.numberOfPrimalSolutions << " new primal solutions, "
                      << counts.numberOfPrimalImprovements << " improvements\n";

            if(!(expect(counts.numberOfProblems > 0 && counts.time > 0.0, "no NLP problems or time of a source")
                   && expect(counts.numberOfProblemsWithSolution <= counts.numberOfProblems
                           && counts.numberOfPrimalSolutions <= counts.numberOfProblemsWithSolution
                           && counts.numberOfPrimalImprovements <= counts.numberOfPrimalSolutions,
                       "inconsistent numbers of NLP problems and solutions")
                   && expect(log.str().find(" - " + Utilities::getProblemSourceDescription(countedSource) + " problem:")
                           != std::string::npos,
                       "the source is not in the solution report")))
                return (std::nullopt);

            numberOfProblems += counts.numberOfProblems;
            numberOfPrimalSolutions += counts.numberOfPrimalSolutions;
            numberOfPrimalImprovements += counts.numberOfPrimalImprovements;
        }

        if(!(expect(statistics.size() == expectedSources.size()
                     && std::all_of(expectedSources.begin(), expectedSources.end(),
                         [&](auto expected) { return (statistics.count(expected) == 1); }),
                 "wrong source problems in the statistics")
               && expect(numberOfProblems == env->solutionStatistics.numberOfProblemsFixedNLP,
                   "the numbers of NLP problems of the sources do not add up")
               && expect(numberOfPrimalImprovements > 0, "no NLP problem improved the primal bound")
               && expect(numberOfPrimalSolutions
                       == env->results->primalSolutionSourceStatistics[E_PrimalSolutionSource::NLPFixedIntegers],
                   "the numbers of primal solutions of the sources do not add up")))
            return (std::nullopt);

        bool isVariableEliminated
            = env->presolvedProblem->isEliminated(w->getIndex()) || env->presolvedProblem->isEliminated(y->getIndex());

        auto point = solver.getPrimalSolution().point;

        if(!(expect(isVariableEliminated == useSubstitution, "wrong variables eliminated by presolve")
               && expect(log.str().find("NLPSOLPT-" + label) != std::string::npos
                       || log.str().find("NLPNEWDB-" + label) != std::string::npos
                       || log.str().find("NLPFEASP-" + label) != std::string::npos,
                   "no fixed-integer NLP problem of the selected problem")
               && expect(point.size() == 6 && std::abs(point[2] - 2.0 * point[1]) < 1e-6
                       && std::abs(point[3] + point[4] - 1.0) < 1e-6,
                   "wrong value of the eliminated variable")
               && expect(env->problem->areNumericConstraintsFulfilled(point, 1e-5),
                   "the primal solution does not fulfill the original problem")))
            return (std::nullopt);

        return (solver.getPrimalBound());
    };

    auto reference = solve(ES_PrimalNLPProblemSource::OriginalProblem, ES_TreeStrategy::MultiTree, true, "O");

    if(!reference)
        return (false);

    auto both = solve(ES_PrimalNLPProblemSource::Both, ES_TreeStrategy::MultiTree, true, "R");

    if(!both || !expect(std::abs(*both - *reference) < 1e-3, "wrong optimal value with two source problems"))
        return (false);

    for(auto treeStrategy : { ES_TreeStrategy::MultiTree, ES_TreeStrategy::SingleTree })
    {
        for(bool useSubstitution : { true, false })
        {
            auto value = solve(ES_PrimalNLPProblemSource::PresolvedProblem, treeStrategy, useSubstitution, "P");

            if(!value || !expect(std::abs(*value - *reference) < 1e-3, "wrong optimal value"))
                return (false);
        }
    }

    return (true);
}
#endif
} // namespace

int PrimalNLPTest(int argc, char* argv[])
{
    int choice = 1;

    if(argc > 1 && sscanf(argv[1], "%d", &choice) != 1)
        return -1;

    bool passed = false;

    switch(choice)
    {
    case 1:
        passed = defaultsTest();
        break;
    case 2:
        passed = selectionTest();
        break;
    case 4:
        passed = specialOrderedSetChoicesTest();
        break;
    case 9:
        passed = feasibilityRestartStartsTest();
        break;
    case 13:
        passed = RINSNeighborhoodTest();
        break;
#ifdef HAS_IPOPT
    case 3:
        passed = loggingTest();
        break;
    case 5:
        passed = specialOrderedSetNLPTest();
        break;
    case 6:
        passed = feasibilityPumpTest();
        break;
    case 7:
        passed = NLPDivingTest(E_VariableType::Binary, 1.0, 2.5, 1.0);
        break;
    case 8:
        passed = NLPDivingTest(E_VariableType::Integer, 3.0, 4.5, 3.0);
        break;
    case 10:
        passed = feasibilityRestartsTest();
        break;
    case 11:
        passed = turnOffTest("Primal.FeasibilityPump", 1, 1) && turnOffTest("Primal.FeasibilityPump", 2, 3);
        break;
    case 12:
        passed = turnOffTest("Primal.NLPDiving", 1, 1) && turnOffTest("Primal.NLPDiving", 2, 3);
        break;
    case 14:
        passed = RINSTest();
        break;
    case 15:
        passed = feasibilitySubproblemTest(ES_FeasibilitySubproblemNorm::LInfinity)
            && feasibilitySubproblemTest(ES_FeasibilitySubproblemNorm::L1)
            && feasibilitySubproblemTest(ES_FeasibilitySubproblemNorm::L2);
        break;
    case 16:
        passed = centerCutTest();
        break;
    case 17:
        passed = undefinedOutsideBoundsTest();
        break;
    case 18:
        passed = exactBoundsTest(false) && exactBoundsTest(true);
        break;
    case 19:
        passed = presolvedSourceTest();
        break;
#endif
    }

    return passed ? 0 : -1;
}
