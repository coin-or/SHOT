/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "../src/Callback.h"
#include "../src/DualSolver.h"
#include "../src/Environment.h"
#include "../src/Report.h"
#include "../src/Results.h"
#include "../src/Solver.h"
#include "../src/Utilities.h"
#include "../src/TaskHandler.h"

#include "../src/MIPSolver/IMIPSolver.h"
#include "../src/MIPSolver/MIPSolverCbc.h"

#include "../src/Model/Problem.h"
#include "../src/Model/ObjectiveFunction.h"
#include "TestSolverCommon.h"

#include <iostream>

using namespace SHOT;

bool CbcRepairDisabledCutsTest()
{
    for(bool isGreaterThan : { false, true })
    {
        Solver solver;
        applyTestMIPSolver(solver);
        auto env = solver.getEnvironment();
        env->reformulatedProblem = std::make_shared<Problem>(env);
        env->results->createIteration();
        // The repair entry point requires a generated cut to have been recorded.
        env->dualSolver->generatedHyperplanes.push_back(std::make_shared<GeneratedHyperplane>());

        MIPSolverCbc mip(env);
        mip.initializeProblem();
        mip.addVariable("x", E_VariableType::Real, 0.0, 1.0, 0.0);
        mip.initializeObjective();
        mip.addLinearTermToObjective(1.0, 0);
        mip.finalizeObjective(true);
        mip.finalizeProblem();
        mip.setSolutionLimit(2100000000);
        mip.setTimeLimit(10.0);

        // Removed cuts retain their repair flag, but must not consume a slack
        // index. Put several before an active infeasible cut to expose a mismatch.
        std::map<int, double> terms = { { 0, 1.0 } };
        for(int i = 0; i < 32; ++i)
        {
            int row = mip.addLinearConstraint(terms, 1.0, "disabled_" + std::to_string(i), false, true);
            mip.setConstraintUpperBound(row, 1e100);
        }
        if(mip.repairInfeasibility())
            return false;

        // x <= -1 or x >= 2 contradicts the variable bounds. The repair must
        // relax the appropriate side and leave all disabled cuts inactive.
        int activeRow = mip.addLinearConstraint(terms, isGreaterThan ? -2.0 : 1.0, "active", isGreaterThan, true);
        if(!mip.repairInfeasibility())
            return false;
        for(int i = 0; i < 32; ++i)
            if(mip.getConstraintUpperBound(i) < 1e20)
                return false;
        if(!isGreaterThan && std::abs(mip.getConstraintUpperBound(activeRow) - 0.5) > 1e-6)
            return false;
        if(mip.solveProblem() != E_ProblemSolutionStatus::Optimal)
            return false;
    }
    return true;
}

int CbcTest(int argc, char* argv[])
{
    int defaultchoice = 1;

    int choice = defaultchoice;

    if(argc > 1)
    {
        if(sscanf(argv[1], "%d", &choice) != 1)
        {
            printf("Couldn't parse that input as a number\n");
            return -1;
        }
    }

    bool passed = true;

    switch(choice)
    {
    case 12:
        std::cout << "Testing Cbc infeasibility repair with disabled cuts." << std::endl;
        passed = CbcRepairDisabledCutsTest();
        break;
    default:
        passed = false;
        std::cout << "Test #" << choice << " does not exist!\n";
    }

    if(passed)
        return 0;
    else
        return -1;
}
