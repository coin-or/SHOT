/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Environment.h"
#include "../Enums.h"
#include "../Structs.h"

namespace SHOT
{
class INLPSolver
{
public:
    INLPSolver(EnvironmentPtr envPtr) : env(envPtr) { };

    virtual ~INLPSolver() = default;

    // Bounds with at least this absolute value are infinite for the NLP solvers. SHOT gives unbounded continuous
    // variables artificial bounds of 1e20 or 1e50, depending on the MIP solver.
    static constexpr double infinity = 1e20;

    EnvironmentPtr env;

    virtual void setStartingPoint(VectorInteger variableIndexes, VectorDouble variableValues) = 0;
    virtual void clearStartingPoint() = 0;

    // The time limit (s) of the following solves. It is used in addition to the time limits in the settings, i.e.,
    // the smallest one of them applies
    virtual void setTimeLimit(double seconds) { timeLimit = seconds; }

    virtual E_NLPSolutionStatus solveProblem() = 0;
    virtual void fixVariables(VectorInteger variableIndexes, VectorDouble variableValues) = 0;

    virtual void unfixVariables() = 0;

    // Solves the following problems with the exact bounds of the variables. Returns false if the solver already uses
    // these, or cannot change it
    virtual bool disableBoundRelaxation() { return (false); }

    virtual void saveProblemToFile(std::string fileName) = 0;
    virtual void saveOptionsToFile(std::string fileName) = 0;

    virtual VectorDouble getSolution() = 0;
    virtual double getSolution(int i) = 0;
    virtual double getObjectiveValue() = 0;

    virtual VectorDouble getVariableLowerBounds() = 0;
    virtual VectorDouble getVariableUpperBounds() = 0;

    virtual void updateVariableLowerBound(int variableIndex, double bound) = 0;
    virtual void updateVariableUpperBound(int variableIndex, double bound) = 0;

    virtual std::string getSolverDescription() = 0;

    // The number of iterations of the last solve, or -1 if the solver does not give it
    int getNumberOfIterations() const { return (numberOfIterations); }

protected:
    virtual E_NLPSolutionStatus solveProblemInstance() = 0;

    double timeLimit = SHOT_DBL_MAX;
    int numberOfIterations = -1;
};
} // namespace SHOT