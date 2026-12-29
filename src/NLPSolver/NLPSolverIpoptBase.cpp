/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "NLPSolverIpoptBase.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <utility>

#include "IpSolveStatistics.hpp"

#if IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 14)
#include "IpLibraryLoader.hpp"
#include "IpLinearSolvers.h"
#elif __has_include("HSLLoader.h")
#include "HSLLoader.h"
#define SHOT_IPOPT_HAS_HSL_LOADER
#endif

#include "../Output.h"
#include "../Settings.h"
#include "../SolverVersions.h"
#include "../Timing.h"
#include "../Utilities.h"

namespace SHOT
{

using namespace Ipopt;

void IpoptJournal::PrintImpl(Ipopt::EJournalCategory /*category*/, Ipopt::EJournalLevel level, const char* str)
{
    auto lines = Utilities::splitStringByCharacter(str, '\n');

    switch(level)
    {
    case J_NONE:
        return;
    case J_INSUPPRESSIBLE:
    case J_ERROR:
    case J_STRONGWARNING:
    case J_WARNING:
    case J_SUMMARY:
    case J_ITERSUMMARY:
    case J_DETAILED:

        for(auto const& line : lines)
            env->output->outputInfo(fmt::format("      | {} ", line));

        break;

    case J_MOREDETAILED:

        for(auto const& line : lines)
            env->output->outputDebug(fmt::format("      | {} ", line));

        break;

    default:
        for(auto const& line : lines)
            env->output->outputTrace(fmt::format("      | {} ", line));

        break;
    }
}

void IpoptJournal::PrintfImpl(
    Ipopt::EJournalCategory category, Ipopt::EJournalLevel level, const char* pformat, va_list ap)
{
    if(level == Ipopt::EJournalLevel::J_NONE)
        return;

    // append to output buffer
    int rc = std::vsnprintf(outBuf + outBufPos, sizeof(outBuf) - outBufPos, pformat, ap);

    if(rc < 0) // ignore error
        return;

    outBufPos += rc;

    // if output buffer terminates with newline or is almost full, then print
    if((outBufPos > 0 && outBuf[outBufPos - 1] == '\n') || outBufPos > (int)sizeof(outBuf) - 100)
    {
        PrintImpl(category, level, outBuf);
        outBufPos = 0;
    }
}

void IpoptJournal::FlushBufferImpl()
{
    if(outBufPos > 0)
    {
        // just make up a category and level, as not used in PrintImpl anyway
        PrintImpl(J_LAST_CATEGORY, J_ALL, outBuf);
        outBufPos = 0;
    }

    env->output->flush();
}

IpoptProblem::IpoptProblem(EnvironmentPtr envPtr, ProblemPtr problem) : env(envPtr), sourceProblem(problem) { }

bool IpoptProblem::get_nlp_info(Index& n, Index& m, Index& nnz_jac_g, Index& nnz_h_lag, IndexStyleEnum& index_style)
{
    n = sourceProblem->properties.numberOfVariables;
    m = sourceProblem->properties.numberOfNumericConstraints;

    nnz_jac_g = 0;

    for(auto& E : *sourceProblem->getConstraintsJacobianSparsityPattern())
    {
        nnz_jac_g += static_cast<Ipopt::Index>(E.second.size());
    }

    nnz_h_lag = static_cast<Ipopt::Index>(sourceProblem->getLagrangianHessianSparsityPattern()->size());

    // use the C style indexing (0-based)
    index_style = TNLP::C_STYLE;

    return (true);
}

bool IpoptProblem::get_bounds_info(Index n, Number* x_l, Number* x_u, Index m, Number* g_l, Number* g_u)
{
    std::memcpy(x_l, lowerBounds.data(), n * sizeof(Number));
    std::memcpy(x_u, upperBounds.data(), n * sizeof(Number));

    // Ipopt interprets any bound at least nlp_upper_bound_inf, or at most nlp_lower_bound_inf, as infinite. These are
    // set to INLPSolver::infinity.

    for(int i = 0; i < m; i++)
    {
        auto constraint = sourceProblem->numericConstraints[i];

        g_l[i] = constraint->valueLHS;
        g_u[i] = constraint->valueRHS;
    }

    return (true);
}

// gets the linearity of the variables
bool IpoptProblem::get_variables_linearity(Ipopt::Index n, LinearityType* var_types)
{
    assert(n == sourceProblem->properties.numberOfVariables);

    for(int i = 0; i < n; ++i)
    {
        if(sourceProblem->allVariables[i]->properties.isNonlinear)
            var_types[i] = NON_LINEAR;
        else
            var_types[i] = LINEAR;
    }

    return true;
}

// gets the linearity of the constraints
bool IpoptProblem::get_constraints_linearity(Ipopt::Index m, LinearityType* const_types)
{
    assert(m == sourceProblem->properties.numberOfNumericConstraints);

    for(int i = 0; i < m; ++i)
    {
        if(sourceProblem->numericConstraints[i]->properties.classification > E_ConstraintClassification::Linear)
            const_types[i] = NON_LINEAR;
        else
            const_types[i] = LINEAR;
    }

    return true;
}

Ipopt::Index IpoptProblem::get_number_of_nonlinear_variables()
{
    return (sourceProblem->properties.numberOfNonlinearVariables);
}

bool IpoptProblem::get_list_of_nonlinear_variables(
    [[maybe_unused]] Ipopt::Index num_nonlin_vars, Ipopt::Index* pos_nonlin_vars)
{
    VectorInteger nonlinearVariables;
#ifndef NDEBUG
    int count = 0;
#endif

    for(int i = 0; i < sourceProblem->properties.numberOfNonlinearVariables; i++)
    {
        pos_nonlin_vars[i] = sourceProblem->nonlinearVariables[i]->getIndex();
#ifndef NDEBUG
        count++;
#endif
    }

    assert(count == num_nonlin_vars);

    return true;
}

// returns the initial point for the problem
bool IpoptProblem::get_starting_point(Index n, [[maybe_unused]] bool init_x, [[maybe_unused]] Number* x,
    [[maybe_unused]] bool init_z, [[maybe_unused]] Number* z_L, [[maybe_unused]] Number* z_U, [[maybe_unused]] Index m,
    [[maybe_unused]] bool init_lambda, [[maybe_unused]] Number* lambda)
{
    assert(init_x == true);
    assert(init_z == false);
    assert(init_lambda == false);

    std::vector<bool> isInitialized(n, false);

    for(size_t k = 0; k < startingPointVariableIndexes.size(); k++)
    {
        int variableIndex = startingPointVariableIndexes[k];

        double variableValue = startingPointVariableValues[k];

        double variableLB = sourceProblem->getVariableLowerBound(variableIndex);
        double variableUB = sourceProblem->getVariableUpperBound(variableIndex);

        if(variableUB == SHOT_DBL_MAX)
        {
            if(variableValue < variableLB)
            {
                env->output->outputDebug("         Initial value " + std::to_string(variableValue)
                    + " for variable with index " + std::to_string(variableIndex) + " is less than the lower bound "
                    + std::to_string(variableLB));
                continue;
            }
        }
        else if(variableLB == SHOT_DBL_MIN)
        {
            if(variableValue > variableUB)
            {
                env->output->outputDebug("         Initial value " + std::to_string(variableValue)
                    + " for variable with index " + std::to_string(variableIndex) + " is larger than the upper bound "
                    + std::to_string(variableUB));
                continue;
            }
        }
        else
        {
            if(variableValue < variableLB || variableValue > variableUB)
            {
                env->output->outputDebug("         Initial value " + std::to_string(variableValue)
                    + " for variable with index " + std::to_string(variableIndex) + " is not within variable bounds ["
                    + std::to_string(variableLB) + "," + std::to_string(variableUB));
                continue;
            }
        }

        if(variableValue < -divergingIterativesTolerance)
        {
            variableValue = -0.99 * divergingIterativesTolerance;
            env->output->outputTrace(
                fmt::format("         Starting point value for variable with index {} is below diverging "
                            "iterates tolerance {}. Setting value to {}.",
                    variableIndex, divergingIterativesTolerance, variableValue));
        }
        else if(variableValue > divergingIterativesTolerance)
        {
            variableValue = 0.99 * divergingIterativesTolerance;

            env->output->outputTrace(
                fmt::format("         Starting point value for variable with index {} is above diverging "
                            "iterates tolerance {}. Setting value to {}.",
                    variableIndex, divergingIterativesTolerance, variableValue));
        }

        x[variableIndex] = variableValue;
        isInitialized[variableIndex] = true;
    }

    double defaultInitValue = 1.7171; // TODO: why?

    for(int k = 0; k < n; k++)
    {
        if(isInitialized[k])
            continue;

        double variableLB = sourceProblem->getVariableLowerBound(k);
        double variableUB = sourceProblem->getVariableUpperBound(k);

        // The default value if it is within the bounds, and otherwise the bound closest to it
        if(variableLB > defaultInitValue)
            x[k] = variableLB;
        else if(variableUB < defaultInitValue)
            x[k] = variableUB;
        else
            x[k] = defaultInitValue;
    }

    return (true);
}

// The key of a (row, column) pair in the Jacobian and Hessian placement maps
static inline long getElementKey(int row, int column, int numberOfVariables)
{
    return ((long)row * numberOfVariables + column);
}

bool IpoptProblem::isOutsideBounds(const VectorDouble& point) const
{
    for(size_t j = 0; j < point.size(); j++)
    {
        if(point[j] < lowerBounds[j] || point[j] > upperBounds[j])
            return (true);
    }

    return (false);
}

// Returns the value of the objective function
bool IpoptProblem::eval_f(Index n, const Number* x, [[maybe_unused]] bool new_x, Number& obj_value)
{
    VectorDouble vectorPoint(x, x + n);

    obj_value = sourceProblem->objectiveFunction->calculateValue(vectorPoint);

    if(!std::isfinite(obj_value) && isOutsideBounds(vectorPoint))
        hasInvalidValueOutsideBounds = true;

    return (true);
}

// Returns the gradient of the objective function
bool IpoptProblem::eval_grad_f(Index n, const Number* x, [[maybe_unused]] bool new_x, Number* grad_f)
{
    VectorDouble vectorPoint(x, x + n);

    std::memset(grad_f, 0, n * sizeof(Number));

    for(auto& G : sourceProblem->objectiveFunction->calculateGradient(vectorPoint, false))
        grad_f[G.first->getIndex()] = G.second;

    return (true);
}

// Return the value of the constraints
bool IpoptProblem::eval_g(Index n, const Number* x, [[maybe_unused]] bool new_x, Index m, Number* g)
{
    VectorDouble vectorPoint(x, x + n);

    bool isFinite = true;

    for(int i = 0; i < m; i++)
    {
        g[i] = sourceProblem->numericConstraints[i]->calculateFunctionValue(vectorPoint);
        isFinite = isFinite && std::isfinite(g[i]);
    }

    if(!isFinite && isOutsideBounds(vectorPoint))
        hasInvalidValueOutsideBounds = true;

    return (true);
}

// Return the structure or values of the jacobian
bool IpoptProblem::eval_jac_g(Index n, const Number* x, [[maybe_unused]] bool new_x, [[maybe_unused]] Index m,
    Index nele_jac, Index* iRow, Index* jCol, Number* values)
{
    // The structure
    if(values == nullptr)
    {
        int counter = 0;

        jacobianCounterPlacement.clear();
        constantJacobianElements.clear();

        for(auto& C : sourceProblem->numericConstraints)
        {
            auto jacobian = C->getGradientSparsityPattern();

            for(auto& G : *jacobian)
            {
                iRow[counter] = C->getIndex();
                jCol[counter] = G->getIndex();

                jacobianCounterPlacement.emplace(getElementKey(C->getIndex(), G->getIndex(), n), counter);
                counter++;
            }

            assert(counter <= nele_jac);
        }

        // The gradients of the linear constraints do not depend on the point, so they are calculated once here
        VectorDouble emptyPoint(n, 0.0);

        for(auto& C : sourceProblem->numericConstraints)
        {
            if(C->properties.classification != E_ConstraintClassification::Linear)
                continue;

            for(auto& G : C->calculateGradient(emptyPoint, false))
            {
                int location = jacobianCounterPlacement[getElementKey(C->getIndex(), G.first->getIndex(), n)];
                constantJacobianElements.emplace_back(location, G.second);
            }
        }

        size_t expressionNonzeros = 0;
        size_t expressionConstraints = 0;
        nonlinearExpressionConstraintIndexes.assign(sourceProblem->ADFunctions.Range(), -1);
        for(const auto& C : sourceProblem->nonlinearConstraints)
        {
            if(!C->properties.hasNonlinearExpression)
                continue;

            expressionNonzeros += C->nonlinearGradientSparsityPattern.nnz();
            nonlinearExpressionConstraintIndexes[C->nonlinearExpressionIndex] = C->getIndex();
            ++expressionConstraints;
        }

        // One reverse subgraph sweep can cover all requested rows of the shared tape.
        if(expressionConstraints > 1)
        {
            nonlinearConstraintJacobianPattern.resize(sourceProblem->ADFunctions.Range(),
                sourceProblem->nonlinearExpressionVariables.size(), expressionNonzeros);
            size_t entry = 0;
            for(const auto& C : sourceProblem->nonlinearConstraints)
            {
                if(!C->properties.hasNonlinearExpression)
                    continue;

                const auto& columns = C->nonlinearGradientSparsityPattern.col();
                for(size_t column : columns)
                    nonlinearConstraintJacobianPattern.set(entry++, C->nonlinearExpressionIndex, column);
            }
        }

        return (true);
    }

    // The values

    VectorDouble vectorPoint(x, x + n);

    std::memset(values, 0, nele_jac * sizeof(Number));

    for(auto& E : constantJacobianElements)
        values[E.first] += E.second;

    for(auto& C : sourceProblem->numericConstraints)
    {
        if(C->properties.classification == E_ConstraintClassification::Linear)
            continue;

        SparseVariableVector jacobian;
        if(nonlinearConstraintJacobianPattern.nnz() > 0 && C->properties.hasNonlinearExpression)
            jacobian = std::static_pointer_cast<NonlinearConstraint>(C)->calculateGradientWithoutNonlinearExpression(
                vectorPoint, false);
        else
            jacobian = C->calculateGradient(vectorPoint, false);

        for(auto& G : jacobian)
        {
            int location = jacobianCounterPlacement[getElementKey(C->getIndex(), G.first->getIndex(), n)];

            values[location] += G.second;

            assert(location < nele_jac);
            assert(location >= 0);
        }
    }

    if(nonlinearConstraintJacobianPattern.nnz() > 0)
    {
        std::vector<double> nonlinearPoint(sourceProblem->nonlinearExpressionVariables.size());
        for(const auto& variable : sourceProblem->nonlinearExpressionVariables)
            nonlinearPoint[variable->properties.nonlinearVariableIndex] = vectorPoint[variable->getIndex()];

        CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>> subset(nonlinearConstraintJacobianPattern);
        sourceProblem->calculateNonlinearJacobian(nonlinearPoint, subset);

        const auto& rows = subset.row();
        const auto& columns = subset.col();
        const auto& derivatives = subset.val();
        for(size_t k = 0; k < subset.nnz(); ++k)
        {
            const int constraintIndex = nonlinearExpressionConstraintIndexes[rows[k]];
            const int variableIndex = sourceProblem->nonlinearExpressionVariables[columns[k]]->getIndex();
            const auto location = jacobianCounterPlacement.at(getElementKey(constraintIndex, variableIndex, n));
            values[location] += derivatives[k];
        }
    }

    return (true);
}

// Return the structure or values of the Hessian of the Langragian
bool IpoptProblem::eval_h(Index n, const Number* x, [[maybe_unused]] bool new_x, Number obj_factor,
    [[maybe_unused]] Index m, const Number* lambda, [[maybe_unused]] bool new_lambda, Index nele_hess, Index* iRow,
    Index* jCol, Number* values)
{
    // The structure
    if(values == nullptr)
    {
        int counter = 0;
        lagrangianHessianCounterPlacement.clear();

        for(auto& E : *sourceProblem->getLagrangianHessianSparsityPattern())
        {
            assert(E.first->getIndex() <= E.second->getIndex());

            iRow[counter] = E.first->getIndex();
            jCol[counter] = E.second->getIndex();

            lagrangianHessianCounterPlacement.emplace(
                getElementKey(E.first->getIndex(), E.second->getIndex(), n), counter);

            counter++;
        }

        size_t expressionConstraints = 0;
        for(const auto& C : sourceProblem->nonlinearConstraints)
            expressionConstraints += C->properties.hasNonlinearExpression;

        if(expressionConstraints > 1)
        {
            const size_t dimension = sourceProblem->nonlinearExpressionVariables.size();
            std::vector<size_t> entries;
            for(const auto& C : sourceProblem->nonlinearConstraints)
            {
                if(!C->properties.hasNonlinearExpression)
                    continue;
                const auto& pattern = C->nonlinearHessianSparsityPattern;
                for(size_t k = 0; k < pattern.nnz(); ++k)
                    entries.push_back(pattern.row()[k] * dimension + pattern.col()[k]);
            }

            std::sort(entries.begin(), entries.end());
            entries.erase(std::unique(entries.begin(), entries.end()), entries.end());
            nonlinearConstraintHessianPattern.resize(dimension, dimension, entries.size());
            for(size_t k = 0; k < entries.size(); ++k)
                nonlinearConstraintHessianPattern.set(k, entries[k] / dimension, entries[k] % dimension);
        }

        return (true);
    }

    // The values

    VectorDouble vectorPoint(x, x + n);

    std::memset(values, 0, nele_hess * sizeof(Number));

    if(obj_factor != 0.0)
    {
        // A constant Hessian, e.g. of a quadratic objective function, is used as it is instead of being copied
        auto constantHessian = sourceProblem->objectiveFunction->getConstantHessian();
        SparseVariableMatrix calculatedHessian;

        if(!constantHessian)
            calculatedHessian = sourceProblem->objectiveFunction->calculateHessian(vectorPoint, false);

        for(auto& E : (constantHessian ? *constantHessian : calculatedHessian))
        {
            int location = lagrangianHessianCounterPlacement[getElementKey(
                E.first.first->getIndex(), E.first.second->getIndex(), n)];

            assert(location < nele_hess);
            assert(location >= 0);

            values[location] = obj_factor * E.second;
        }
    }

    for(auto& C : sourceProblem->numericConstraints)
    {
        if(C->properties.classification == E_ConstraintClassification::Linear)
            continue;

        if(lambda[C->getIndex()] == 0.0)
            continue;

        auto constantHessian = C->getConstantHessian();
        SparseVariableMatrix calculatedHessian;

        if(!constantHessian)
        {
            if(nonlinearConstraintHessianPattern.nnz() > 0 && C->properties.hasNonlinearExpression)
                calculatedHessian
                    = std::static_pointer_cast<NonlinearConstraint>(C)->calculateHessianWithoutNonlinearExpression(
                        vectorPoint, false);
            else
                calculatedHessian = C->calculateHessian(vectorPoint, false);
        }

        for(auto& E : (constantHessian ? *constantHessian : calculatedHessian))
        {
            int location = lagrangianHessianCounterPlacement[getElementKey(
                E.first.first->getIndex(), E.first.second->getIndex(), n)];

            assert(location < nele_hess);
            assert(location >= 0);

            values[location] += lambda[C->getIndex()] * E.second;
        }
    }

    if(nonlinearConstraintHessianPattern.nnz() > 0)
    {
        std::vector<double> weights(sourceProblem->ADFunctions.Range(), 0.0);
        bool anyWeight = false;
        for(const auto& C : sourceProblem->nonlinearConstraints)
        {
            if(!C->properties.hasNonlinearExpression)
                continue;
            weights[C->nonlinearExpressionIndex] = lambda[C->getIndex()];
            anyWeight |= lambda[C->getIndex()] != 0.0;
        }

        if(anyWeight)
        {
            std::vector<double> nonlinearPoint(sourceProblem->nonlinearExpressionVariables.size());
            for(const auto& variable : sourceProblem->nonlinearExpressionVariables)
                nonlinearPoint[variable->properties.nonlinearVariableIndex] = vectorPoint[variable->getIndex()];

            CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>> subset(nonlinearConstraintHessianPattern);
            sourceProblem->ADFunctions.sparse_hes(nonlinearPoint, weights, subset, nonlinearConstraintHessianPattern,
                "cppad.symmetric", nonlinearConstraintHessianWork);

            for(size_t k = 0; k < subset.nnz(); ++k)
            {
                const auto& rowVariable = sourceProblem->nonlinearExpressionVariables[subset.row()[k]];
                const auto& columnVariable = sourceProblem->nonlinearExpressionVariables[subset.col()[k]];
                if(rowVariable->getIndex() > columnVariable->getIndex())
                    continue;

                const auto location = lagrangianHessianCounterPlacement.at(
                    getElementKey(rowVariable->getIndex(), columnVariable->getIndex(), n));
                values[location] += subset.val()[k];
            }
        }
    }

    return (true);
}

/*
bool IpoptProblem::get_scaling_parameters(Number& obj_scaling, [[maybe_unused]] bool& use_x_scaling,
    [[maybe_unused]] Index n, [[maybe_unused]] Number* x_scaling, [[maybe_unused]] bool& use_g_scaling,
    [[maybe_unused]] Index m, [[maybe_unused]] Number* g_scaling)
{
    obj_scaling = sourceProblem->objectiveFunction->properties.isMinimize ? 1.0 : -1.0;

    use_x_scaling = false;
    use_g_scaling = false;

    return (true);
}*/

bool IpoptProblem::intermediate_callback([[maybe_unused]] AlgorithmMode mode, [[maybe_unused]] Index iter,
    Number obj_value, Number inf_pr, Number inf_du, Number mu, Number d_norm, Number regularization_size,
    Number alpha_du, Number alpha_pr, [[maybe_unused]] Index ls_trials, [[maybe_unused]] const IpoptData* ip_data,
    [[maybe_unused]] IpoptCalculatedQuantities* ip_cq)
{
    for(Number value : { obj_value, inf_pr, inf_du, mu, d_norm, regularization_size, alpha_du, alpha_pr })
    {
        if(!std::isfinite(value))
        {
            invalidIterationDetected = true;
            return false;
        }
    }

    return true;
}

void IpoptProblem::finalize_solution(SolverReturn status, [[maybe_unused]] Index n, const Number* x,
    [[maybe_unused]] const Number* z_L, [[maybe_unused]] const Number* z_U, [[maybe_unused]] Index m,
    [[maybe_unused]] const Number* g, [[maybe_unused]] const Number* lambda, Number obj_value,
    [[maybe_unused]] const IpoptData* ip_data, [[maybe_unused]] IpoptCalculatedQuantities* ip_cq)
{
    int numberOfVariables = sourceProblem->properties.numberOfVariables;

    switch(status)
    {
    case SUCCESS:
        solutionDescription
            = "Algorithm terminated normally at a locally optimal point satisfying the convergence tolerances.";

        solutionStatus = E_NLPSolutionStatus::Optimal;
        variableSolution = VectorDouble(numberOfVariables);

        for(int i = 0; i < numberOfVariables; i++)
            variableSolution[i] = x[i];

        objectiveValue = obj_value;
        hasSolution = true;

        break;

    case MAXITER_EXCEEDED:
        solutionDescription = "Maximum number of iterations exceeded.";

        solutionStatus = E_NLPSolutionStatus::IterationLimit;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case STOP_AT_TINY_STEP:
        solutionDescription = "Algorithm proceeds with very little progress.";

        solutionStatus = E_NLPSolutionStatus::IterationLimit;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case STOP_AT_ACCEPTABLE_POINT:
        solutionDescription = "Algorithm stopped at a point that was converged, not to desired tolerances, but to "
                              "acceptable tolerances.";

        solutionStatus = E_NLPSolutionStatus::Feasible;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case FEASIBLE_POINT_FOUND:
        // A problem with as many equality constraints as free variables, which e.g. a problem with equality
        // constraints can be after its integer variables have been fixed, is solved by Ipopt as a system of
        // equations. The point returned is then only known to be feasible.
        solutionDescription = "Algorithm found a feasible point for a problem with as many equality constraints as "
                              "free variables.";

        solutionStatus = E_NLPSolutionStatus::Feasible;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case LOCAL_INFEASIBILITY:
        solutionDescription = "Algorithm converged to a point of local infeasibility. Problem may be infeasible.";

        solutionStatus = E_NLPSolutionStatus::Infeasible;

        break;

    case USER_REQUESTED_STOP:

        if(invalidIterationDetected)
        {
            solutionDescription = "Algorithm stopped because an iteration contained non-finite values.";
            solutionStatus = E_NLPSolutionStatus::Error;
            hasSolution = false;
            variableSolution.clear();
            break;
        }

        solutionDescription = "The user requested a premature termination of the optimization.";

        solutionStatus = E_NLPSolutionStatus::Error;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case DIVERGING_ITERATES:
        solutionDescription = "It seems that the iterates diverge.";

        solutionStatus = E_NLPSolutionStatus::Unbounded;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case CPUTIME_EXCEEDED:
#if IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 14)
    case WALLTIME_EXCEEDED:
#endif
        solutionDescription = "Time limit exceeded.";

        solutionStatus = E_NLPSolutionStatus::TimeLimit;

        break;

    case RESTORATION_FAILURE:
        solutionDescription = "Restoration phase failed, algorithm doesn't know how to proceed.";

        solutionStatus = E_NLPSolutionStatus::Error;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case ERROR_IN_STEP_COMPUTATION:
        solutionDescription = "An unrecoverable error occurred while Ipopt tried to compute the search direction.";

        solutionStatus = E_NLPSolutionStatus::Error;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case INVALID_NUMBER_DETECTED:
        solutionDescription = "Algorithm received an invalid number (such as NaN or Inf) from the NLP.";

        solutionStatus = E_NLPSolutionStatus::Error;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    case INTERNAL_ERROR:
        solutionDescription = "An unknown internal error occurred.";

        solutionStatus = E_NLPSolutionStatus::Error;

        if(x != nullptr)
        {
            hasSolution = true;
            variableSolution = VectorDouble(numberOfVariables);

            for(int i = 0; i < numberOfVariables; i++)
                variableSolution[i] = x[i];

            objectiveValue = obj_value;
        }

        break;

    default:
        solutionDescription = "Unknown solution status.";

        solutionStatus = E_NLPSolutionStatus::Error;
    }

    env->output->outputDebug("        Ipopt terminated with status: " + solutionDescription);
}

E_NLPSolutionStatus NLPSolverIpoptBase::solveProblemInstance()
{
    env->output->outputDebug("        Starting solution of Ipopt problem.");

    E_NLPSolutionStatus status;
    ipoptProblem->variableSolution.clear();
    ipoptProblem->invalidIterationDetected = false;
    ipoptProblem->hasInvalidValueOutsideBounds = false;

    // Ipopt is given the time left of the time limit of SHOT, since it otherwise solves without any limit of its
    // own: a single NLP problem could then take longer than the whole solution time allowed, e.g. when its linear
    // solver runs into difficulties. The limit is kept positive, since a nonpositive one is rejected.
    double timeLeft = env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total");
    double solveTimeLimit = std::max(std::min(timeLeft, timeLimit), 0.00001);

    // Ipopt has a limit on the wall-clock time from version 3.14. Before that, the one on the CPU time is used, which
    // is then the smallest one of the limits for the solve and for each problem
#if IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 14)
    std::string timeLimitOption = "max_wall_time";
#else
    std::string timeLimitOption = "max_cpu_time";
    solveTimeLimit = std::min(solveTimeLimit, CPUTimeLimit);
#endif

    // It cannot be set if an options file sets it and Ipopt is older than 3.13, see applyOptionsFile()
    if(!ipoptApplication->Options()->SetNumericValue(timeLimitOption, solveTimeLimit) && !timeLimitWarningShown)
    {
        env->output->outputWarning(fmt::format(" Ipopt does not accept the time limit, since {} is set in the Ipopt "
                                               "options file. The time limit of SHOT is then not applied to Ipopt.",
            timeLimitOption));
        timeLimitWarningShown = true;
    }

    try
    {
        Ipopt::ApplicationReturnStatus ipoptStatus;

        if(!canReoptimize)
        {
            ipoptStatus = ipoptApplication->OptimizeTNLP(ipoptProblem);
        }
        else
        {
            ipoptStatus = ipoptApplication->ReOptimizeTNLP(ipoptProblem);
        }

        if(auto statistics = ipoptApplication->Statistics(); Ipopt::IsValid(statistics))
            numberOfIterations = statistics->IterationCount();

        switch(ipoptStatus)
        {
        case Ipopt::ApplicationReturnStatus::Solve_Succeeded:
            status = E_NLPSolutionStatus::Optimal;
            env->output->outputDebug("        Global solution found with Ipopt.");
            break;

        case Ipopt::ApplicationReturnStatus::Feasible_Point_Found:
        case Ipopt::ApplicationReturnStatus::Solved_To_Acceptable_Level:
            status = E_NLPSolutionStatus::Feasible;
            env->output->outputDebug("        Feasible solution found with Ipopt.");
            break;

        case Ipopt::ApplicationReturnStatus::Infeasible_Problem_Detected:
            status = E_NLPSolutionStatus::Infeasible;
            env->output->outputDebug("        No solution found to problem with Ipopt: Infeasible problem detected.");
            break;

        case Ipopt::ApplicationReturnStatus::Maximum_Iterations_Exceeded:
            status = E_NLPSolutionStatus::IterationLimit;
            env->output->outputDebug("        No solution found to problem with Ipopt: Iteration limit exceeded.");
            break;

        case Ipopt::ApplicationReturnStatus::Maximum_CpuTime_Exceeded:
#if IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 14)
        case Ipopt::ApplicationReturnStatus::Maximum_WallTime_Exceeded:
#endif
            status = E_NLPSolutionStatus::TimeLimit;
            env->output->outputDebug("        No solution found to problem with Ipopt: Time limit exceeded.");
            break;

        case Ipopt::ApplicationReturnStatus::Diverging_Iterates:
            status = E_NLPSolutionStatus::Unbounded;
            env->output->outputDebug("        No solution found to problem with Ipopt: Diverging iterates.");
            break;

        case Ipopt::ApplicationReturnStatus::User_Requested_Stop:
            status = E_NLPSolutionStatus::Error;
            env->output->outputDebug(ipoptProblem->invalidIterationDetected
                    ? "        Ipopt stopped because an iteration contained non-finite values."
                    : "        Ipopt stopped at the user's request.");
            break;

        default:
            status = E_NLPSolutionStatus::Error;
            env->output->outputError("        Error when solving NLP problem with Ipopt.");
            break;
        }
    }

    catch(std::exception& e)
    {
        env->output->outputError("        Error when solving problem with Ipopt!", e.what());
        status = E_NLPSolutionStatus::Error;
    }
    catch(...)
    {
        env->output->outputError("        Unspecified error when solving problem with Ipopt!");
        status = E_NLPSolutionStatus::Error;
    }

    // Errors can leave initialization incomplete. Rebuild for the next solve instead of reusing that state.
    canReoptimize = status != E_NLPSolutionStatus::Error;

    env->output->outputDebug("        Finished solution of Ipopt problem.");

    // A function such as a power with a fractional exponent is not defined below the lower bound zero of its variable
    if(ipoptProblem->hasInvalidValueOutsideBounds
        && (status == E_NLPSolutionStatus::Error || status == E_NLPSolutionStatus::Infeasible
            || status == E_NLPSolutionStatus::IterationLimit)
        && disableBoundRelaxation())
    {
        env->output->outputDebug("        Solving the problem again without relaxed variable bounds, since a function "
                                 "has no finite value outside of them.");

        return (solveProblemInstance());
    }

    return (status);
}

bool NLPSolverIpoptBase::disableBoundRelaxation()
{
    if(!areBoundsRelaxed)
        return (false);

    areBoundsRelaxed = false;
    canReoptimize = false;
    setInitialSettings();

    return (true);
}

double NLPSolverIpoptBase::getSolution(int i) { return (ipoptProblem->variableSolution[i]); }

double NLPSolverIpoptBase::getObjectiveValue() { return (ipoptProblem->objectiveValue); }

void NLPSolverIpoptBase::setStartingPoint(VectorInteger variableIndexes, VectorDouble variableValues)
{
    ipoptProblem->startingPointVariableIndexes = variableIndexes;
    ipoptProblem->startingPointVariableValues = variableValues;

    int startingPointSize = static_cast<int>(ipoptProblem->startingPointVariableIndexes.size());

    if(startingPointSize == 0)
        return;

    env->output->outputDebug("        Adding starting points to Ipopt.");

    for(int k = 0; k < startingPointSize; k++)
    {
        int currVarIndex = ipoptProblem->startingPointVariableIndexes.at(k);
        auto currPt = ipoptProblem->startingPointVariableValues.at(k);

        auto currLB = sourceProblem->getVariableLowerBound(currVarIndex);
        auto currUB = sourceProblem->getVariableUpperBound(currVarIndex);

        if(currPt > currUB)
        {
            env->output->outputDebug("         Starting point value for variable " + std::to_string(currVarIndex)
                + " is larger than ub: " + Utilities::toString(currPt) + " > " + Utilities::toString(currUB)
                + "; resetting to ub.");
            if(currUB == 1 && currPt > 1 && currPt < 1.00001)
            {
                currPt = 1;
            }
            else
            {
                currPt = currUB;
            }
        }

        if(currPt < currLB)
        {
            env->output->outputDebug("         Starting point value for variable " + std::to_string(currVarIndex)
                + " is smaller than lb: " + Utilities::toString(currPt) + " < " + Utilities::toString(currLB)
                + "; resetting to lb.");

            if(currLB == 0 && currPt < 0 && currPt > -0.00001)
            {
                currPt = 0;
            }
            else
            {
                currPt = currLB;
            }
        }

        ipoptProblem->startingPointVariableValues.at(k) = currPt;

        env->output->outputTrace("         Starting point value for " + std::to_string(currVarIndex) + " set: "
            + Utilities::toString(currLB) + " < " + Utilities::toString(currPt) + " < " + Utilities::toString(currUB));
    }

    env->output->outputDebug("        All starting points set.");
}

void NLPSolverIpoptBase::clearStartingPoint()
{
    ipoptProblem->startingPointVariableIndexes.clear();
    ipoptProblem->startingPointVariableValues.clear();
    setInitialSettings();
    setSolverSpecificInitialSettings();
}

VectorDouble NLPSolverIpoptBase::getVariableLowerBounds() { return (ipoptProblem->lowerBounds); }

VectorDouble NLPSolverIpoptBase::getVariableUpperBounds() { return (ipoptProblem->upperBounds); }

VectorDouble NLPSolverIpoptBase::getSolution() { return (ipoptProblem->variableSolution); }

// An HSL linear solver that is not linked into Ipopt is loaded from the library given by the option hsllib, and if it
// cannot be loaded, every solve fails, and Ipopt 3.14.13 even crashes when it destroys the interface to MA97. Ipopt
// reports all the solvers it can load as available, so whether the library can be loaded is checked here
bool NLPSolverIpoptBase::isLinearSolverAvailable([[maybe_unused]] ES_IpoptSolver solver)
{
#if IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 14)
    IpoptLinearSolver flag;

    switch(solver)
    {
    case(ES_IpoptSolver::ma27):
        flag = IPOPTLINEARSOLVER_MA27;
        break;
    case(ES_IpoptSolver::ma57):
        flag = IPOPTLINEARSOLVER_MA57;
        break;
    case(ES_IpoptSolver::ma86):
        flag = IPOPTLINEARSOLVER_MA86;
        break;
    case(ES_IpoptSolver::ma97):
        flag = IPOPTLINEARSOLVER_MA97;
        break;
    case(ES_IpoptSolver::mumps):
        flag = IPOPTLINEARSOLVER_MUMPS;
        break;
    default:
        return (true);
    }

    if(IpoptGetAvailableLinearSolvers(1) & flag)
        return (true);

    if(!(IpoptGetAvailableLinearSolvers(0) & flag))
        return (false);

    std::string library;
    ipoptApplication->Options()->GetStringValue("hsllib", library, "");

    try
    {
        Ipopt::LibraryLoader loader(library);
        loader.loadLibrary();
        return (true);
    }
    catch(Ipopt::DYNAMIC_LIBRARY_FAILURE&)
    {
        return (false);
    }
#elif defined(SHOT_IPOPT_HAS_HSL_LOADER)
    // Before Ipopt 3.14, an HSL solver that cannot be loaded ends the process. An Ipopt with
    // HSL linked instead of loaded is not recognized here, and the default linear solver is then used.
    int (*isAvailable)() = nullptr;

    switch(solver)
    {
    case(ES_IpoptSolver::ma27):
        isAvailable = LSL_isMA27available;
        break;
    case(ES_IpoptSolver::ma57):
        isAvailable = LSL_isMA57available;
        break;
    case(ES_IpoptSolver::ma86):
        isAvailable = LSL_isMA86available;
        break;
    case(ES_IpoptSolver::ma97):
        isAvailable = LSL_isMA97available;
        break;
    default:
        return (true);
    }

    // These versions have no option for the library, so the default one is loaded
    char message[512];

    if(!LSL_isHSLLoaded() && LSL_loadHSL(nullptr, message, sizeof(message)) != 0)
        return (false);

    return (isAvailable() != 0);
#else
    return (true);
#endif
}

void NLPSolverIpoptBase::setInitialSettings()
{
    auto linearSolver = static_cast<ES_IpoptSolver>(env->settings->getSetting<int>("Subsolver.Ipopt.LinearSolver"));

    if(!isLinearSolverAvailable(linearSolver))
    {
        const char* names[] = { "default", "MA27", "MA57", "MA86", "MA97", "MUMPS" };

        env->output->outputWarning(fmt::format(
            " The linear solver {} is not available to Ipopt. Using the default linear solver of Ipopt instead.",
            names[static_cast<int>(linearSolver)]));

        env->settings->updateSetting("Subsolver.Ipopt.LinearSolver", static_cast<int>(ES_IpoptSolver::IpoptDefault),
            E_SettingPriority::SolverCompatibility);

        linearSolver = ES_IpoptSolver::IpoptDefault;
    }

    // Sets the linear solver used
    switch(linearSolver)
    {
    case(ES_IpoptSolver::ma27):
        ipoptApplication->Options()->SetStringValue("linear_solver", "ma27");
        ipoptApplication->Options()->SetStringValue("linear_system_scaling", "mc19", true, true);
        break;

    case(ES_IpoptSolver::ma57):
        ipoptApplication->Options()->SetStringValue("linear_solver", "ma57");
        ipoptApplication->Options()->SetStringValue("linear_system_scaling", "mc19", true, true);
        break;

    case(ES_IpoptSolver::ma86):
        ipoptApplication->Options()->SetStringValue("linear_solver", "ma86");
        ipoptApplication->Options()->SetStringValue("linear_system_scaling", "mc19", true, true);
        break;

    case(ES_IpoptSolver::ma97):
        ipoptApplication->Options()->SetStringValue("linear_solver", "ma97");
        ipoptApplication->Options()->SetStringValue("linear_system_scaling", "mc19", true, true);
        break;

    case(ES_IpoptSolver::mumps):
        ipoptApplication->Options()->SetStringValue("linear_solver", "mumps");
        break;

    case(ES_IpoptSolver::IpoptDefault):
    default:
        break;
    }

    // ipoptApplication->Options()->SetStringValue("fixed_variable_treatment", "make_parameter");

    // The exact Hessian of a nonlinear expression in many variables with a nearly dense Hessian takes one sweep of the
    // whole expression per variable, which can take most of the time of the NLP solution
    auto hessianApproximation = static_cast<ES_IpoptHessianApproximation>(
        env->settings->getSetting<int>("Subsolver.Ipopt.HessianApproximation"));

    bool useLimitedMemoryHessian = (hessianApproximation == ES_IpoptHessianApproximation::LimitedMemory);

    if(hessianApproximation == ES_IpoptHessianApproximation::Automatic)
    {
        if(auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(sourceProblem->objectiveFunction))
            useLimitedMemoryHessian = objective->isHessianCalculatedDensely();

        for(auto& C : sourceProblem->nonlinearConstraints)
        {
            if(useLimitedMemoryHessian)
                break;

            if(auto constraint = std::dynamic_pointer_cast<NonlinearConstraint>(C))
                useLimitedMemoryHessian = constraint->isHessianCalculatedDensely();
        }
    }

    if(useLimitedMemoryHessian)
        ipoptApplication->Options()->SetStringValue("hessian_approximation", "limited-memory");

    // Read when Ipopt is initialized; without it, Ipopt reads ipopt.opt in the working directory if there is one
    if(auto optionsFile = env->settings->getSetting<std::string>("Subsolver.Ipopt.OptionsFile"); !optionsFile.empty())
        ipoptApplication->Options()->SetStringValue("option_file_name", optionsFile);

    if(!env->settings->getSetting<bool>("Output.Console.PrimalSolver.Show"))
    {
        ipoptApplication->Options()->SetIntegerValue("print_level", J_NONE);
        ipoptApplication->Options()->SetStringValue("sb", "yes");
    }

    // ipoptApplication->Options()->SetStringValue("derivative_test", "second-order");
    // ipoptApplication->Options()->SetStringValue("derivative_test_print_all", "no");

    // These are default settings for Ipopt in Bonmin, so should work here as well
    ipoptApplication->Options()->SetNumericValue("bound_relax_factor", areBoundsRelaxed ? 1e-8 : 0.0, true, true);
    ipoptApplication->Options()->SetStringValue("mu_strategy", "adaptive", true, true);
    // ipoptApplication->Options()->SetStringValue("ma86_order", "auto", true, true);
    ipoptApplication->Options()->SetStringValue("mu_oracle", "probing", true, true);
    ipoptApplication->Options()->SetStringValue("expect_infeasible_problem", "yes", true, true);
    ipoptApplication->Options()->SetStringValue("warm_start_init_point", "no", true, true);
    ipoptApplication->Options()->SetNumericValue("gamma_phi", 1e-8, true, true);
    ipoptApplication->Options()->SetNumericValue("gamma_theta", 1e-4, true, true);
    ipoptApplication->Options()->SetNumericValue("required_infeasibility_reduction", 0.1, true, true);

    ipoptApplication->Options()->SetNumericValue("nlp_upper_bound_inf", INLPSolver::infinity, true, true);
    ipoptApplication->Options()->SetNumericValue("nlp_lower_bound_inf", -INLPSolver::infinity, true, true);

    // A derivative that is infinite or NaN at the starting point, e.g. of a square root at zero, was passed on to the
    // linear solver, and MUMPS could then crash with a bus error in dmumps_mtransw_. Ipopt now stops with an invalid
    // number instead.
    ipoptApplication->Options()->SetStringValue("check_derivatives_for_naninf", "yes", true, true);
    // ipoptApplication->Options()->SetStringValue("nlp_scaling_method", "none", true, true);
    ipoptApplication->Options()->SetNumericValue(
        "obj_scaling_factor", sourceProblem->objectiveFunction->properties.isMinimize ? 1.0 : -1.0, true, true);

    // if we have linear constraint and a quadratic objective, then the hessian of the Lagrangian is constant, and
    // Ipopt can make use of this
    if(sourceProblem->properties.isMIQPProblem)
        ipoptApplication->Options()->SetStringValue("hessian_constant", "yes", true, true);

    setSolverSpecificInitialSettings();

    // The settings are also set again before some solves, e.g. in clearStartingPoint(), so the options file is applied
    // after them every time
    applyOptionsFile();
}

void NLPSolverIpoptBase::applyOptionsFile()
{
    // From Ipopt 3.13, the options in the file can be read so that they can still be changed, which is needed for the
    // time limit that is set before each solve. Before that, Ipopt reads the file in Initialize(), and the options set
    // in it cannot be changed afterwards, so they override those set by SHOT anyway.
#if defined(IPOPT_VERSION_MAJOR) && (IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 13))
    // Without a file given, Ipopt uses ipopt.opt in the working directory if there is one
    auto optionsFile = env->settings->getSetting<std::string>("Subsolver.Ipopt.OptionsFile");

    std::ifstream stream(optionsFile.empty() ? "ipopt.opt" : optionsFile);

    if(stream.is_open())
        ipoptApplication->Options()->ReadFromStream(*ipoptApplication->Jnlst(), stream, true);
#endif
}

void NLPSolverIpoptBase::fixVariables(VectorInteger variableIndexes, VectorDouble variableValues)
{
    ipoptProblem->fixedVariableIndexes = variableIndexes;
    ipoptProblem->fixedVariableValues = variableValues;

    int size = static_cast<int>(ipoptProblem->fixedVariableIndexes.size());

    if(size == 0)
        return;

    if(lowerBoundsBeforeFix.size() > 0 || upperBoundsBeforeFix.size() > 0)
    {
        env->output->outputDebug("        Old variable fixes remain for Ipopt solver, resetting!");
        lowerBoundsBeforeFix.clear();
        upperBoundsBeforeFix.clear();
    }

    env->output->outputDebug("        Defining fixed variables in Ipopt.");

    for(int k = 0; k < size; k++)
    {
        int currVarIndex = ipoptProblem->fixedVariableIndexes.at(k);
        double currPt = ipoptProblem->fixedVariableValues.at(k);

        double currLB = sourceProblem->getVariableLowerBound(currVarIndex);
        double currUB = sourceProblem->getVariableUpperBound(currVarIndex);

        lowerBoundsBeforeFix.push_back(currLB);
        upperBoundsBeforeFix.push_back(currUB);

        currPt = std::round(currPt);

        // Fix for negative zero
        if(currPt >= (0.0 - std::numeric_limits<double>::epsilon())
            && currPt <= 0.0 + std::numeric_limits<double>::epsilon())
        {
            currPt = 0.0;
        }

        if(currPt > currUB)
        {
            env->output->outputDebug("         Fixed value for variable " + std::to_string(currVarIndex)
                + " is larger than ub: " + Utilities::toString(currPt) + " > " + std::to_string(currUB));

            if(currUB == 1 && currPt > 1 && currPt < 1.00001)
                currPt = 1;
            else
                continue;
        }
        else if(currPt < currLB)
        {
            env->output->outputDebug("         Fixed value for variable " + std::to_string(currVarIndex)
                + " is smaller than lb: " + Utilities::toString(currPt) + " < " + std::to_string(currLB));

            if(currLB == 0 && currPt < 0 && currPt > -0.00001)
                currPt = 0;
            else
                continue;
        }

        env->output->outputTrace("         Setting fixed value for variable " + std::to_string(currVarIndex) + ": "
            + Utilities::toString(currLB) + " <= " + Utilities::toString(currPt)
            + " <= " + Utilities::toString(currUB));

        if(currPt >= sourceProblem->getVariableLowerBound(currVarIndex)
            && currPt <= sourceProblem->getVariableUpperBound(currVarIndex))
        {
            ipoptProblem->lowerBounds.at(currVarIndex) = currPt;
            ipoptProblem->upperBounds.at(currVarIndex) = currPt;
        }
        else
        {
            env->output->outputDebug("          Cannot fix variable value for variable with index "
                + std::to_string(currVarIndex) + ": not within bounds ("
                + Utilities::toString(sourceProblem->getVariableLowerBound(currVarIndex)) + " < "
                + Utilities::toString(currPt) + " < "
                + Utilities::toString(sourceProblem->getVariableUpperBound(currVarIndex)));
        }
    }

    env->output->outputDebug("        All fixed variables defined.");
}

void NLPSolverIpoptBase::unfixVariables()
{
    env->output->outputDebug("        Starting reset of fixed variables in Ipopt.");

    for(size_t k = 0; k < ipoptProblem->fixedVariableIndexes.size(); k++)
    {
        int currVarIndex = ipoptProblem->fixedVariableIndexes.at(k);
        double newLB = lowerBoundsBeforeFix.at(k);
        double newUB = upperBoundsBeforeFix.at(k);

        ipoptProblem->lowerBounds[currVarIndex] = newLB;
        ipoptProblem->upperBounds[currVarIndex] = newUB;

        env->output->outputTrace("         Resetting initial bounds for variable " + std::to_string(currVarIndex)
            + " lb = " + Utilities::toString(newLB) + " ub = " + Utilities::toString(newUB));
    }

    ipoptProblem->fixedVariableIndexes.clear();
    ipoptProblem->fixedVariableValues.clear();
    lowerBoundsBeforeFix.clear();
    upperBoundsBeforeFix.clear();

    setInitialSettings(); // Must initialize it again since the class contains fixed variable bounds and starting
                          // points

    env->output->outputDebug("        Reset of fixed variables in Ipopt completed.");
}

void NLPSolverIpoptBase::updateVariableLowerBound(int variableIndex, double bound)
{
    ipoptProblem->lowerBounds[variableIndex] = bound;
}

void NLPSolverIpoptBase::updateVariableUpperBound(int variableIndex, double bound)
{
    ipoptProblem->upperBounds[variableIndex] = bound;
}

void NLPSolverIpoptBase::updateSettings() { }

void NLPSolverIpoptBase::saveOptionsToFile([[maybe_unused]] std::string fileName) { }

void NLPSolverIpoptBase::saveProblemToFile([[maybe_unused]] std::string fileName) { }

std::string NLPSolverIpoptBase::getSolverDescription()
{
    std::string linearSolver = "";

    switch(static_cast<ES_IpoptSolver>(env->settings->getSetting<int>("Subsolver.Ipopt.LinearSolver")))
    {
    case(ES_IpoptSolver::ma27):
        linearSolver = "HSL MA27";
        break;

    case(ES_IpoptSolver::ma57):
        linearSolver = "HSL MA57";
        break;

    case(ES_IpoptSolver::ma86):
        linearSolver = "HSL MA86";
        break;

    case(ES_IpoptSolver::ma97):
        linearSolver = "HSL MA97";
        break;

    case(ES_IpoptSolver::mumps):
        linearSolver = "MUMPS";
        break;
    default:
        linearSolver = "default linear solver";
    }

    std::string description = fmt::format("Ipopt {} (with {})", SolverVersions::getIpoptVersion(), linearSolver);

    return (description);
};

std::string SolverVersions::getIpoptVersion() { return (IPOPT_VERSION); }

std::optional<std::vector<std::string>> SolverVersions::getIpoptLinearSolvers([[maybe_unused]] bool linkedOnly)
{
#if IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 14)
    const std::vector<std::pair<IpoptLinearSolver, std::string>> linearSolvers { { IPOPTLINEARSOLVER_MA27, "ma27" },
        { IPOPTLINEARSOLVER_MA57, "ma57" }, { IPOPTLINEARSOLVER_MA77, "ma77" }, { IPOPTLINEARSOLVER_MA86, "ma86" },
        { IPOPTLINEARSOLVER_MA97, "ma97" }, { IPOPTLINEARSOLVER_PARDISO, "pardiso" },
        { IPOPTLINEARSOLVER_PARDISOMKL, "pardisomkl" }, { IPOPTLINEARSOLVER_SPRAL, "spral" },
        { IPOPTLINEARSOLVER_WSMP, "wsmp" }, { IPOPTLINEARSOLVER_MUMPS, "mumps" } };

    auto available = IpoptGetAvailableLinearSolvers(linkedOnly ? 1 : 0);
    std::vector<std::string> names;

    for(auto& [flag, name] : linearSolvers)
    {
        if(available & flag)
            names.push_back(name);
    }

    return (names);
#else
    return (std::nullopt);
#endif
}
} // namespace SHOT
