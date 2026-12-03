/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Structs.h"

struct SCIP_LPi;

namespace SHOT
{

// Solves an LP problem with the LP solver of SCIP, e.g., SoPlex, through SCIP's LP interface, which gives the dual
// values of the rows. Columns and rows are only added; later solves change the bounds and the objective function and
// start from the previous basis. Values of at least 1e20 in absolute value are infinite.
class SCIPLPSolver
{
public:
    SCIPLPSolver();
    ~SCIPLPSolver();

    SCIPLPSolver(const SCIPLPSolver&) = delete;
    SCIPLPSolver& operator=(const SCIPLPSolver&) = delete;

    int getNumberOfColumns() const { return (numberOfColumns); }
    int getNumberOfRows() const { return (numberOfRows); }

    // Adds columns with the given bounds and a zero objective coefficient after the existing ones
    void addColumns(const VectorDouble& lowerBounds, const VectorDouble& upperBounds);

    // Adds the row lhs <= sum(coefficients * columns) <= rhs
    void addRow(const VectorInteger& columnIndexes, const VectorDouble& coefficients, double lhs, double rhs);

    // Sets the bounds of all columns
    void setBounds(const VectorDouble& lowerBounds, const VectorDouble& upperBounds);

    // Sets the objective coefficients of all columns and the direction
    void setObjective(const VectorDouble& coefficients, bool isMinimize);

    // Solves the problem with the primal simplex method from the current basis, or with the dual simplex method from
    // scratch. The solution and the dual values are only set when the problem is solved to optimality and the solution
    // is stable.
    E_ProblemSolutionStatus solve(
        double timeLimit, double feasibilityTolerance, double optimalityTolerance, bool isDualSimplex = false);

    double objectiveValue = 0.0;
    VectorDouble primalSolution;
    VectorDouble dualSolution;

private:
    SCIP_LPi* lpi = nullptr;
    int numberOfColumns = 0;
    int numberOfRows = 0;

    double toLPValue(double value) const;
};

} // namespace SHOT
