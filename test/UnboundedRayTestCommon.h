/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../src/Enums.h"
#include "../src/Environment.h"
#include "../src/Solver.h"
#include "../src/Model/ObjectiveFunction.h"
#include "../src/Model/Problem.h"
#include "TestSolverCommon.h"

#include <iostream>
#include <memory>

// min y s.t. y >= x and y <= x + upperOffset with free x and y. The direction x = y -> -inf improves the objective in
// both rows, so a MIP solver can report an unbounded ray also when an upper offset of -1 makes the rows contradict
// each other. The problem must then be reported as infeasible, and as unbounded with an upper offset of 1.
inline bool unboundedRayWithoutFeasiblePoint(SHOT::ES_MIPSolver mipSolver)
{
    using namespace SHOT;
    bool passed = true;

    for(double upperOffset : { -1.0, 1.0 })
    {
        for(auto treeStrategy : { ES_TreeStrategy::MultiTree, ES_TreeStrategy::SingleTree })
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Termination.TimeLimit", 10.0);
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
            solver->updateSetting("Dual.TreeStrategy", static_cast<int>(treeStrategy));

            auto problem = std::make_shared<Problem>(env);
            auto x = std::make_shared<Variable>("x", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
            auto y = std::make_shared<Variable>("y", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
            problem->add(Variables { x, y });

            auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
            objective->add(std::make_shared<LinearTerm>(1.0, y));
            problem->add(objective);

            // x - y <= 0
            auto lower = std::make_shared<LinearConstraint>("lower", SHOT_DBL_MIN, 0.0);
            lower->add(std::make_shared<LinearTerm>(1.0, x));
            lower->add(std::make_shared<LinearTerm>(-1.0, y));
            problem->add(lower);

            // y - x <= upperOffset
            auto upper = std::make_shared<LinearConstraint>("upper", SHOT_DBL_MIN, upperOffset);
            upper->add(std::make_shared<LinearTerm>(-1.0, x));
            upper->add(std::make_shared<LinearTerm>(1.0, y));
            problem->add(upper);

            problem->finalize();

            if(!solver->setProblem(problem) || !solver->solveProblem())
                return false;

            auto expectedStatus
                = upperOffset < 0.0 ? E_ModelReturnStatus::InfeasibleGlobal : E_ModelReturnStatus::UnboundedNoSolution;

            if(solver->getModelReturnStatus() != expectedStatus)
            {
                std::cout << "Upper offset " << upperOffset << ", tree strategy " << static_cast<int>(treeStrategy)
                          << ": expected model return status " << static_cast<int>(expectedStatus) << ", got "
                          << static_cast<int>(solver->getModelReturnStatus()) << '\n';
                passed = false;
            }
        }
    }

    return passed;
}
