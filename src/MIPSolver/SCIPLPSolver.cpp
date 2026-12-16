/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "SCIPLPSolver.h"

#include "lpi/lpi.h"

#include <algorithm>
#include <numeric>
#include <stdexcept>
#include <string>

namespace SHOT
{

namespace
{
    // Throws when a function of the LP interface fails
    void lpiCall(SCIP_RETCODE returnCode, const char* function)
    {
        if(returnCode != SCIP_OKAY)
            throw std::runtime_error(
                "SCIP LP interface error " + std::to_string(static_cast<int>(returnCode)) + " in " + function);
    }

#define LPI_CHECK(x) lpiCall((x), #x)

    // SHOT's and SCIP's infinity
    constexpr double infinity = 1e20;
} // namespace

SCIPLPSolver::SCIPLPSolver()
{
    // Without a message handler, the LP solver prints nothing
    LPI_CHECK(SCIPlpiCreate(&lpi, nullptr, "shot_lp", SCIP_OBJSEN_MINIMIZE));
}

SCIPLPSolver::~SCIPLPSolver()
{
    if(lpi != nullptr)
        SCIPlpiFree(&lpi);
}

double SCIPLPSolver::toLPValue(double value) const
{
    if(value >= infinity)
        return (SCIPlpiInfinity(lpi));

    if(value <= -infinity)
        return (-SCIPlpiInfinity(lpi));

    return (value);
}

void SCIPLPSolver::addColumns(const VectorDouble& lowerBounds, const VectorDouble& upperBounds)
{
    int number = static_cast<int>(lowerBounds.size());

    if(number == 0)
        return;

    VectorDouble objective(number, 0.0);
    VectorDouble lower(number);
    VectorDouble upper(number);

    for(int i = 0; i < number; i++)
    {
        lower[i] = toLPValue(lowerBounds[i]);
        upper[i] = toLPValue(upperBounds[i]);
    }

    LPI_CHECK(SCIPlpiAddCols(
        lpi, number, objective.data(), lower.data(), upper.data(), nullptr, 0, nullptr, nullptr, nullptr));
    numberOfColumns += number;
}

void SCIPLPSolver::addRow(const VectorInteger& columnIndexes, const VectorDouble& coefficients, double lhs, double rhs)
{
    int begin = 0;
    double lower = toLPValue(lhs);
    double upper = toLPValue(rhs);
    int numberOfNonzeros = static_cast<int>(columnIndexes.size());

    LPI_CHECK(SCIPlpiAddRows(lpi, 1, &lower, &upper, nullptr, numberOfNonzeros, &begin,
        numberOfNonzeros > 0 ? columnIndexes.data() : nullptr, numberOfNonzeros > 0 ? coefficients.data() : nullptr));
    numberOfRows++;
}

void SCIPLPSolver::setBounds(const VectorDouble& lowerBounds, const VectorDouble& upperBounds)
{
    VectorInteger indexes(numberOfColumns);
    std::iota(indexes.begin(), indexes.end(), 0);

    VectorDouble lower(numberOfColumns);
    VectorDouble upper(numberOfColumns);

    for(int i = 0; i < numberOfColumns; i++)
    {
        lower[i] = toLPValue(lowerBounds[i]);
        upper[i] = toLPValue(upperBounds[i]);
    }

    LPI_CHECK(SCIPlpiChgBounds(lpi, numberOfColumns, indexes.data(), lower.data(), upper.data()));
}

void SCIPLPSolver::setObjective(const VectorDouble& coefficients, bool isMinimize)
{
    VectorInteger indexes(numberOfColumns);
    std::iota(indexes.begin(), indexes.end(), 0);

    VectorDouble objective(coefficients.begin(), coefficients.begin() + numberOfColumns);

    LPI_CHECK(SCIPlpiChgObj(lpi, numberOfColumns, indexes.data(), objective.data()));
    LPI_CHECK(SCIPlpiChgObjsen(lpi, isMinimize ? SCIP_OBJSEN_MINIMIZE : SCIP_OBJSEN_MAXIMIZE));
}

E_ProblemSolutionStatus SCIPLPSolver::solve(
    double timeLimit, double feasibilityTolerance, double optimalityTolerance, bool isDualSimplex)
{
    primalSolution.clear();
    dualSolution.clear();

    // The LP interface requires a positive time limit
    LPI_CHECK(SCIPlpiSetRealpar(lpi, SCIP_LPPAR_LPTILIM, std::max(timeLimit, 1e-3)));
    LPI_CHECK(SCIPlpiSetRealpar(lpi, SCIP_LPPAR_FEASTOL, feasibilityTolerance));
    LPI_CHECK(SCIPlpiSetRealpar(lpi, SCIP_LPPAR_DUALFEASTOL, optimalityTolerance));

    // The LP problems of optimality-based bound tightening only differ in the objective function, so the basis of the
    // previous solve stays primal feasible and the primal simplex continues from it. The dual simplex would first have
    // to restore dual feasibility, which takes many iterations, e.g., when the problem is unbounded in the new
    // direction.
    //
    // The dual simplex is started from scratch, since it otherwise ends at the same optimal basis.
    //
    // An error of the LP solver, e.g., with a singular basis, is not an error of the interface
    if(isDualSimplex)
        LPI_CHECK(SCIPlpiClearState(lpi));

    auto solveSimplex = [&]()
    {
        SCIP_RETCODE returnCode = isDualSimplex ? SCIPlpiSolveDual(lpi) : SCIPlpiSolvePrimal(lpi);

        if(returnCode == SCIP_LPERROR)
            return (false);

        LPI_CHECK(returnCode);
        return (true);
    };

    bool isSolved = solveSimplex();

    // A solve that ends with an error or without a result is repeated from scratch, since the LP solver otherwise
    // starts each later solve from the same basis, e.g., a singular one, and ends the same way
    bool hasResult = isSolved
        && (SCIPlpiIsOptimal(lpi) || SCIPlpiIsPrimalInfeasible(lpi) || SCIPlpiIsPrimalUnbounded(lpi)
            || SCIPlpiIsTimelimExc(lpi) || SCIPlpiIsIterlimExc(lpi));

    if(!hasResult)
    {
        LPI_CHECK(SCIPlpiClearState(lpi));
        isSolved = solveSimplex();
    }

    if(!isSolved)
        return (E_ProblemSolutionStatus::Error);

    if(SCIPlpiIsOptimal(lpi))
    {
        // An optimal solution that the LP solver does not consider stable is not used
        if(!SCIPlpiIsStable(lpi))
            return (E_ProblemSolutionStatus::Numeric);

        primalSolution.resize(numberOfColumns);
        dualSolution.resize(numberOfRows);

        LPI_CHECK(SCIPlpiGetSol(lpi, &objectiveValue, primalSolution.data(), dualSolution.data(), nullptr, nullptr));

        return (E_ProblemSolutionStatus::Optimal);
    }

    if(SCIPlpiIsPrimalInfeasible(lpi))
        return (E_ProblemSolutionStatus::Infeasible);

    if(SCIPlpiIsPrimalUnbounded(lpi))
        return (E_ProblemSolutionStatus::Unbounded);

    if(SCIPlpiIsTimelimExc(lpi))
        return (E_ProblemSolutionStatus::TimeLimit);

    if(SCIPlpiIsIterlimExc(lpi))
        return (E_ProblemSolutionStatus::IterationLimit);

    return (E_ProblemSolutionStatus::Error);
}

} // namespace SHOT
