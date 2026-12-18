/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../src/Enums.h"
#include "../src/Solver.h"

#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>

// The default MIP solver is the first one compiled in, so a test that does not select a MIP solver is otherwise only
// run with that one. CTest runs such tests once for every compiled MIP solver (see SHOT_TEST_MIP_SOLVER_TESTS in
// test/CMakeLists.txt), with the name of the solver in the environment variable SHOT_TEST_MIP_SOLVER. The test
// selects another MIP solver by setting Dual.MIP.Solver after the solver is created.
inline void applyTestMIPSolver(SHOT::Solver& solver)
{
    const char* name = std::getenv("SHOT_TEST_MIP_SOLVER");

    if(name == nullptr || std::string(name).empty())
        return;

    std::string solverName(name);
    SHOT::ES_MIPSolver mipSolver;

    if(solverName == "Cplex")
        mipSolver = SHOT::ES_MIPSolver::Cplex;
    else if(solverName == "Gurobi")
        mipSolver = SHOT::ES_MIPSolver::Gurobi;
    else if(solverName == "Cbc")
        mipSolver = SHOT::ES_MIPSolver::Cbc;
    else if(solverName == "Highs")
        mipSolver = SHOT::ES_MIPSolver::Highs;
    else if(solverName == "SCIP")
        mipSolver = SHOT::ES_MIPSolver::SCIP;
    else
        throw std::invalid_argument("Unknown MIP solver in SHOT_TEST_MIP_SOLVER: " + solverName);

    solver.updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
}

// Creates a solver with the MIP solver of SHOT_TEST_MIP_SOLVER, if it is set
inline std::unique_ptr<SHOT::Solver> createTestSolver()
{
    auto solver = std::make_unique<SHOT::Solver>();
    applyTestMIPSolver(*solver);

    return solver;
}
