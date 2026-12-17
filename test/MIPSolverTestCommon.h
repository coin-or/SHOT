/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../src/Callback.h"
#include "../src/DualSolver.h"
#include "../src/Enums.h"
#include "../src/Environment.h"
#include "../src/Report.h"
#include "../src/Results.h"
#include "../src/Solver.h"
#include "../src/Structs.h"

#include "../src/MIPSolver/IMIPSolver.h"

#include "TestSolverCommon.h"

#include <iostream>
#include <optional>
#include <string>
#include <vector>

// Solves the problem once to collect its primal solutions, and then again with a callback that gives an external dual
// bound and one that gives the collected solutions as primal candidates. Checks that the external dual bound is used.
// Without a MIP solver, the one of SHOT_TEST_MIP_SOLVER or the default one is used.
inline bool externalDualBoundCallbackTest(const std::string& filename, double dualBoundToTest,
    SHOT::ES_TreeStrategy treeStrategy, std::optional<SHOT::ES_MIPSolver> mipSolver = std::nullopt)
{
    using namespace SHOT;

    auto createSolver = [&]()
    {
        auto solver = createTestSolver();

        // A time limit so that a test that does not converge cannot stop the test suite
        solver->updateSetting("Termination.TimeLimit", 60.0);

        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Info));
        solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));
        solver->updateSetting("Dual.TreeStrategy", static_cast<int>(treeStrategy));

        if(mipSolver)
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(*mipSolver));

        return solver;
    };

    auto solver = createSolver();
    auto env = solver->getEnvironment();

    std::cout << "Reading problem:  " << filename << '\n';

    if(!solver->setProblem(filename))
    {
        std::cout << "Error while reading problem\n";
        return (false);
    }

    // Collects all primal solutions found during the first solve
    std::vector<VectorDouble> foundSolutions;

    solver->registerCallback<NewPrimalSolutionContext>(
        [&foundSolutions](NewPrimalSolutionContext& solution)
        {
            std::cout << "New primal solution found with objective value: " << solution.getObjectiveValue()
                      << " from source: " << static_cast<int>(solution.getSource()) << " (iteration "
                      << solution.getIterationNumber() << ")\n";

            foundSolutions.push_back(solution.getPoint());
        });

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving problem\n";
        return (false);
    }

    std::cout << "Total solutions collected: " << foundSolutions.size() << "\n";

    solver = createSolver();
    env = solver->getEnvironment();

    std::cout << "Reading problem:  " << filename << '\n';

    if(!solver->setProblem(filename))
    {
        std::cout << "Error while reading problem\n";
        return (false);
    }

    // Sets the dual bound to a fixed value
    solver->registerCallback<DualBoundUpdateContext>(
        [dualBoundToTest](DualBoundUpdateContext& context)
        {
            if(context.isMinimization() ? context.getDualBound() >= dualBoundToTest
                                        : context.getDualBound() <= dualBoundToTest)
                return;

            std::cout << "Current dual bound is " << context.getDualBound()
                      << ", new external dual bound given as = " << dualBoundToTest << "\n";
            context.setDualBound(dualBoundToTest);
        });

    // Gives the collected solutions as external primal solutions
    solver->registerCallback<PrimalCandidateSearchContext>(
        [&foundSolutions, &env](PrimalCandidateSearchContext& context)
        {
            if(!env->dualSolver->MIPSolver->getDiscreteVariableStatus())
            {
                std::cout
                    << "Still waiting to add primal solution candidates until the relaxation strategy is finished.\n";
                return;
            }

            std::cout << "External primal solution callback requested (iteration " << context.getIterationNumber()
                      << ", current gap: " << context.getRelativeGap() << ")\n";

            if(!foundSolutions.empty())
            {
                std::cout << "Providing " << foundSolutions.size() << " collected solutions as external candidates\n";

                for(auto& solution : foundSolutions)
                    context.addPrimalSolution(solution);

                foundSolutions.clear();
            }
            else
            {
                std::cout << "No collected solutions available to provide\n";
            }
        });

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving problem\n";
        return (false);
    }

    env->report->outputSolutionReport();

    if(!env->solutionStatistics.hasExternalDualBoundBeenSet)
    {
        std::cout << "External dual bound callback was not executed as expected.\n";
        return (false);
    }

    std::cout << "External dual bound callback was executed successfully.\n";

    return (true);
}
