// Solves a problem file with an installed SHOT. Including the model headers checks that SHOT's CMake package
// supplies the headers of SHOT's dependencies, e.g., CppAD's, and solving a nonlinear problem checks that the
// libraries are found at runtime.
#include "Solver.h"
#include "Model/Problem.h"

#include <iostream>

int main(int argc, char** argv)
{
    if(argc != 2)
    {
        std::cerr << "Usage: shot_package_test problemfile\n";
        return 1;
    }

    SHOT::Solver solver;
    solver.updateSetting("Output.Console.Iteration.Detail", 0);

    if(!solver.setProblem(argv[1]) || !solver.solveProblem())
        return 2;

    std::cout << "Nonlinear constraints: " << solver.getOriginalProblem()->nonlinearConstraints.size() << '\n';

    if(!solver.hasPrimalSolution())
        return 3;

    std::cout << "Objective: " << solver.getPrimalSolution().objValue << '\n';
    return solver.getModelReturnStatus() == SHOT::E_ModelReturnStatus::OptimalGlobal ? 0 : 4;
}
