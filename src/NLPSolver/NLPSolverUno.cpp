/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "NLPSolverUno.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

#include "../Output.h"
#include "../Settings.h"
#include "../SolverVersions.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "Uno_C_API.h"

#if !defined(UNO_VERSION_MAJOR) || UNO_VERSION_MAJOR < 3
#error "SHOT requires Uno 3.0 or newer"
#endif

namespace SHOT
{

namespace
{

    /* Bounds at least this large in magnitude are handed to Uno as actual infinities. Uno considers a bound infinite
       only when it is an infinity, whereas SHOT uses SHOT_DBL_MIN/SHOT_DBL_MAX. The threshold matches the default of
       Ipopt's nlp_lower_bound_inf/nlp_upper_bound_inf options, so that a problem is presented to Uno with the same set
       of variables considered unbounded as it is to Ipopt. */
    const double UNO_BOUND_INFINITY = 1e19;

    /* Uno passes back the user data registered with uno_set_user_data, which is the NLPSolverUno instance that owns
    the model. */

    /* The functions of Uno's C API are noexcept, so an exception must not leave a callback. It stops the solve, which
       Uno then reports as terminated by the user. */
    template <typename Evaluation> uno_int evaluate(void* userData, Evaluation evaluation)
    {
        auto* solver = static_cast<NLPSolverUno*>(userData);

        try
        {
            return (evaluation(*solver) ? 0 : 1);
        }
        catch(const std::exception& e)
        {
            solver->reportEvaluationError(e.what());
        }
        catch(...)
        {
            solver->reportEvaluationError("unspecified error");
        }

        return (-1);
    }

    uno_int objectiveCallback(uno_int numberOfVariables, const double* x, double* value,
        [[maybe_unused]] uno_evaluation_context* context, void* userData)
    {
        return (evaluate(
            userData, [&](NLPSolverUno& solver) { return (solver.evaluateObjective(numberOfVariables, x, value)); }));
    }

    uno_int objectiveGradientCallback(uno_int numberOfVariables, const double* x, double* gradient,
        [[maybe_unused]] uno_evaluation_context* context, void* userData)
    {
        return (evaluate(userData,
            [&](NLPSolverUno& solver) { return (solver.evaluateObjectiveGradient(numberOfVariables, x, gradient)); }));
    }

    uno_int constraintsCallback(uno_int numberOfVariables, uno_int numberOfConstraints, const double* x, double* values,
        [[maybe_unused]] uno_evaluation_context* context, void* userData)
    {
        return (evaluate(userData, [&](NLPSolverUno& solver)
            { return (solver.evaluateConstraints(numberOfVariables, numberOfConstraints, x, values)); }));
    }

    uno_int jacobianCallback(uno_int numberOfVariables, [[maybe_unused]] uno_int numberOfConstraints,
        uno_int numberOfNonzeros, const double* x, double* values, [[maybe_unused]] uno_evaluation_context* context,
        void* userData)
    {
        return (evaluate(userData, [&](NLPSolverUno& solver)
            { return (solver.evaluateJacobian(numberOfVariables, numberOfNonzeros, x, values)); }));
    }

    uno_int lagrangianHessianCallback(uno_int numberOfVariables, uno_int numberOfConstraints, uno_int numberOfNonzeros,
        const double* x, double objectiveMultiplier, const double* multipliers, double* values,
        [[maybe_unused]] uno_evaluation_context* context, void* userData)
    {
        return (evaluate(userData,
            [&](NLPSolverUno& solver)
            {
                return (solver.evaluateLagrangianHessian(numberOfVariables, numberOfConstraints, numberOfNonzeros, x,
                    objectiveMultiplier, multipliers, values));
            }));
    }

    uno_int loggerCallback(const char* buffer, uno_int length, void* userData)
    {
        auto* solver = static_cast<NLPSolverUno*>(userData);
        solver->writeLoggerOutput(buffer, length);
        return (length);
    }

    // Uno reports errors as status codes. A model or a solver that could not be set up as intended cannot be used.
    void checkStatus(uno_int status, const std::string& action)
    {
        if(status != UNO_STATUS_SUCCESS)
            throw std::runtime_error(fmt::format("Uno could not {}: {}.", action, uno_status_message(status)));
    }

} // namespace

double NLPSolverUno::toUnoBound(double bound)
{
    if(bound >= UNO_BOUND_INFINITY)
        return (std::numeric_limits<double>::infinity());

    if(bound <= -UNO_BOUND_INFINITY)
        return (-std::numeric_limits<double>::infinity());

    return (bound);
}

NLPSolverUno::NLPSolverUno(EnvironmentPtr envPtr, ProblemPtr source) : INLPSolver(envPtr)
{
    sourceProblem = source;

    lowerBounds = sourceProblem->getVariableLowerBounds();
    upperBounds = sourceProblem->getVariableUpperBounds();

    variableSolution.resize(sourceProblem->properties.numberOfVariables);

    // The destructor is not run if the constructor throws, so that the handles are released here in that case
    try
    {
        checkStatus(uno_create_solver(&unoSolver), "create a solver");

        // Each solver has its own logger stream, which plays the same role as IpoptJournal does for Ipopt
        checkStatus(uno_set_solver_logger_stream_callback(unoSolver, loggerCallback, this), "set the logger stream");

        createModel();
        setInitialSettings();
    }
    catch(...)
    {
        releaseHandles();
        throw;
    }

    std::string preset;

    switch(static_cast<ES_UnoPreset>(env->settings->getSetting<int>("Subsolver.Uno.Preset")))
    {
    case(ES_UnoPreset::ipopt):
        preset = "Ipopt preset";
        break;

    case(ES_UnoPreset::filtersqp):
        preset = "filterSQP preset";
        break;

    default:
        preset = "automatically selected preset";
        break;
    }

    /* uno_get_method_description() only describes a strategy that has actually been built, so it is not meaningful
       until the first solve. This is called by TaskSelectPrimalCandidatesFromNLP before any solve, so the
       configured preset is reported instead. */
    solverDescription = fmt::format("Uno {} (with the {})", SolverVersions::getUnoVersion(), preset);
}

std::string SolverVersions::getUnoVersion()
{
    uno_int major = 0;
    uno_int minor = 0;
    uno_int patch = 0;
    uno_get_version(&major, &minor, &patch);

    return (fmt::format("{}.{}.{}", major, minor, patch));
}

NLPSolverUno::~NLPSolverUno() { releaseHandles(); }

void NLPSolverUno::releaseHandles()
{
    uno_destroy_model(unoModel);
    unoModel = nullptr;

    uno_destroy_solver(unoSolver);
    unoSolver = nullptr;
}

void NLPSolverUno::createModel()
{
    int numberOfVariables = sourceProblem->properties.numberOfVariables;
    int numberOfConstraints = sourceProblem->properties.numberOfNumericConstraints;

    VectorDouble variableLowerBounds(numberOfVariables);
    VectorDouble variableUpperBounds(numberOfVariables);

    for(int i = 0; i < numberOfVariables; i++)
    {
        variableLowerBounds[i] = toUnoBound(lowerBounds[i]);
        variableUpperBounds[i] = toUnoBound(upperBounds[i]);
    }

    checkStatus(uno_create_model(UNO_PROBLEM_NONLINEAR, numberOfVariables, variableLowerBounds.data(),
                    variableUpperBounds.data(), UNO_ZERO_BASED_INDEXING, &unoModel),
        "create a model");

    // The name is only used in Uno's log, so that a name it does not accept does not matter
    uno_set_model_name(unoModel, sourceProblem->name.c_str());

    checkStatus(uno_set_user_data(unoModel, this), "set the user data");

    checkStatus(uno_set_objective(unoModel,
                    sourceProblem->objectiveFunction->properties.isMinimize ? UNO_MINIMIZE : UNO_MAXIMIZE,
                    objectiveCallback, objectiveGradientCallback),
        "set the objective function");

    /* SHOT accumulates the Lagrangian Hessian as obj_factor*d2f + sum(lambda_i*d2c_i), i.e. with positive
       multipliers, which is the opposite of Uno's default convention. Declaring the convention makes Uno flip the
       multipliers before handing them to the Hessian callback; without this the Hessian is silently wrong. */
    checkStatus(uno_set_lagrangian_sign_convention(unoModel, UNO_MULTIPLIER_POSITIVE),
        "set the sign convention of the multipliers");

    /* Unlike Ipopt, Uno takes the sparsity patterns once when the model is defined rather than through a structure
       pass of the evaluation callbacks, so both patterns and the maps from an entry to its position in the value
       array are built here and then reused by every evaluation. */

    VectorDouble constraintLowerBounds(numberOfConstraints);
    VectorDouble constraintUpperBounds(numberOfConstraints);

    for(int i = 0; i < numberOfConstraints; i++)
    {
        auto constraint = sourceProblem->numericConstraints[i];

        constraintLowerBounds[i] = toUnoBound(constraint->valueLHS);
        constraintUpperBounds[i] = toUnoBound(constraint->valueRHS);
    }

    std::vector<uno_int> jacobianRows;
    std::vector<uno_int> jacobianColumns;

    jacobianCounterPlacement.clear();
    constantJacobianElements.clear();

    // Linear rows never need a lookup in the evaluation callback. Accumulate their coefficients by variable index
    // and record them while the sparsity pattern is built, avoiding a gradient map and a second lookup for each entry.
    std::vector<double> linearCoefficients(numberOfVariables, 0.0);
    std::vector<int> coefficientRow(numberOfVariables, -1);

    for(auto& C : sourceProblem->numericConstraints)
    {
        auto linearConstraint = C->properties.classification == E_ConstraintClassification::Linear
            ? std::dynamic_pointer_cast<LinearConstraint>(C)
            : nullptr;

        if(linearConstraint)
        {
            for(const auto& term : linearConstraint->linearTerms)
            {
                if(term->coefficient == 0.0)
                    continue;

                int index = term->variable->getIndex();
                if(coefficientRow[index] != C->getIndex())
                {
                    coefficientRow[index] = C->getIndex();
                    linearCoefficients[index] = term->coefficient;
                }
                else
                    linearCoefficients[index] += term->coefficient;
            }
        }

        for(auto& G : *C->getGradientSparsityPattern())
        {
            int location = static_cast<int>(jacobianRows.size());
            if(linearConstraint)
                constantJacobianElements.emplace_back(location, linearCoefficients[G->getIndex()]);
            else
                jacobianCounterPlacement.emplace(std::make_pair(C->getIndex(), G->getIndex()), location);

            jacobianRows.push_back(C->getIndex());
            jacobianColumns.push_back(G->getIndex());
        }
    }

    numberOfJacobianNonzeros = static_cast<int>(jacobianRows.size());

    // Uno does not accept an empty set of constraints. A model has no constraints if they are not set.
    if(numberOfConstraints > 0)
    {
        checkStatus(uno_set_constraints(unoModel, numberOfConstraints, constraintsCallback,
                        constraintLowerBounds.data(), constraintUpperBounds.data(), numberOfJacobianNonzeros,
                        jacobianRows.data(), jacobianColumns.data(), jacobianCallback),
            "set the constraints");
    }

    std::vector<uno_int> hessianRows;
    std::vector<uno_int> hessianColumns;

    lagrangianHessianCounterPlacement.clear();

    for(auto& E : *sourceProblem->getLagrangianHessianSparsityPattern())
    {
        assert(E.first->getIndex() <= E.second->getIndex());

        lagrangianHessianCounterPlacement.emplace(
            std::make_pair(E.first->getIndex(), E.second->getIndex()), static_cast<int>(hessianRows.size()));

        hessianRows.push_back(E.first->getIndex());
        hessianColumns.push_back(E.second->getIndex());
    }

    numberOfHessianNonzeros = static_cast<int>(hessianRows.size());

    // With more than one constraint expression on the shared tape, one sweep covers all of them
    size_t expressionConstraints = 0;
    size_t expressionJacobianNonzeros = 0;
    std::vector<size_t> expressionHessianEntries;
    const size_t dimension = sourceProblem->nonlinearExpressionVariables.size();

    nonlinearExpressionConstraintIndexes.assign(sourceProblem->ADFunctions.Range(), -1);

    for(const auto& C : sourceProblem->nonlinearConstraints)
    {
        if(!C->properties.hasNonlinearExpression)
            continue;

        ++expressionConstraints;
        expressionJacobianNonzeros += C->nonlinearGradientSparsityPattern.nnz();
        nonlinearExpressionConstraintIndexes[C->nonlinearExpressionIndex] = C->getIndex();

        const auto& pattern = C->nonlinearHessianSparsityPattern;
        for(size_t k = 0; k < pattern.nnz(); ++k)
            expressionHessianEntries.push_back(pattern.row()[k] * dimension + pattern.col()[k]);
    }

    nonlinearConstraintJacobianPattern = CppAD::sparse_rc<std::vector<size_t>>();
    nonlinearConstraintHessianPattern = CppAD::sparse_rc<std::vector<size_t>>();
    nonlinearConstraintHessianWork.clear();

    if(expressionConstraints > 1)
    {
        nonlinearConstraintJacobianPattern.resize(
            sourceProblem->ADFunctions.Range(), dimension, expressionJacobianNonzeros);
        size_t entry = 0;

        for(const auto& C : sourceProblem->nonlinearConstraints)
        {
            if(!C->properties.hasNonlinearExpression)
                continue;

            for(size_t column : C->nonlinearGradientSparsityPattern.col())
                nonlinearConstraintJacobianPattern.set(entry++, C->nonlinearExpressionIndex, column);
        }

        std::sort(expressionHessianEntries.begin(), expressionHessianEntries.end());
        expressionHessianEntries.erase(std::unique(expressionHessianEntries.begin(), expressionHessianEntries.end()),
            expressionHessianEntries.end());

        nonlinearConstraintHessianPattern.resize(dimension, dimension, expressionHessianEntries.size());
        for(size_t k = 0; k < expressionHessianEntries.size(); ++k)
            nonlinearConstraintHessianPattern.set(
                k, expressionHessianEntries[k] / dimension, expressionHessianEntries[k] % dimension);
    }

    /* SHOT's Lagrangian Hessian sparsity pattern is stored with the row index not exceeding the column index, so
       it is the upper triangle that is provided. Uno transposes it into its own storage. */
    checkStatus(uno_set_lagrangian_hessian(unoModel, numberOfHessianNonzeros, UNO_UPPER_TRIANGLE, hessianRows.data(),
                    hessianColumns.data(), lagrangianHessianCallback),
        "set the Hessian of the Lagrangian");

    // Uno copies the bounds and the sparsity patterns, so the local arrays do not need to be kept alive.
}

void NLPSolverUno::setInitialSettings()
{
    auto checkOption = [this](uno_int status, const std::string& name)
    {
        if(status != UNO_STATUS_SUCCESS)
            env->output->outputWarning(
                fmt::format("        Could not set the Uno option {}: {}.", name, uno_status_message(status)));
    };

    /* The preset assigns whole groups of options, which the options set below override individually. With "auto", Uno
       selects the preset in each solve from the size of the model and the subproblem solvers it is built with. */
    std::string preset;

    switch(static_cast<ES_UnoPreset>(env->settings->getSetting<int>("Subsolver.Uno.Preset")))
    {
    case(ES_UnoPreset::ipopt):
        preset = "ipopt";
        break;

    case(ES_UnoPreset::filtersqp):
        preset = "filtersqp";
        break;

    default:
        preset = "auto";
        break;
    }

    checkOption(uno_set_solver_preset(unoSolver, preset.c_str()), "preset");

    checkOption(uno_set_solver_double_option(unoSolver, "primal_tolerance",
                    env->settings->getSetting<double>("Subsolver.Uno.ConstraintViolationTolerance")),
        "primal_tolerance");

    checkOption(uno_set_solver_double_option(unoSolver, "dual_tolerance",
                    env->settings->getSetting<double>("Subsolver.Uno.RelativeConvergenceTolerance")),
        "dual_tolerance");

    // Without an iteration limit, Uno's own default is used
    if(int iterationLimit = env->settings->getSetting<int>("Primal.FixedInteger.IterationLimit"); iterationLimit > 0)
        checkOption(uno_set_solver_integer_option(unoSolver, "max_iterations", iterationLimit), "max_iterations");

    checkOption(uno_set_solver_double_option(
                    unoSolver, "time_limit", env->settings->getSetting<double>("Primal.FixedInteger.TimeLimit")),
        "time_limit");

    std::string hessianModel;

    switch(static_cast<ES_UnoHessianModel>(env->settings->getSetting<int>("Subsolver.Uno.HessianModel")))
    {
    case(ES_UnoHessianModel::LBFGS):
        hessianModel = "LBFGS";
        break;

    case(ES_UnoHessianModel::LSR1):
        hessianModel = "LSR1";
        break;

    case(ES_UnoHessianModel::exact):
    default:
        hessianModel = "exact";
        break;
    }

    checkOption(uno_set_solver_string_option(unoSolver, "hessian_model", hessianModel.c_str()), "hessian_model");

    /* Uno warns once per fixed variable each time a model is solved, and SHOT fixes every discrete variable on
       every call, so the log has to be quietened rather than only redirected. */
    checkOption(uno_set_solver_string_option(unoSolver, "logger",
                    env->settings->getSetting<bool>("Output.Console.PrimalSolver.Show") ? "INFO" : "SILENT"),
        "logger");

    /* Read last so that an option set explicitly by the user takes precedence over the ones derived from the SHOT
       settings above. */
    auto optionsFile = env->settings->getSetting<std::string>("Subsolver.Uno.OptionsFile");

    if(optionsFile != "")
    {
        uno_int status = uno_load_solver_option_file(unoSolver, optionsFile.c_str());

        if(status != UNO_STATUS_SUCCESS)
            env->output->outputWarning(fmt::format(
                "        Could not read the Uno option file {}: {}.", optionsFile, uno_status_message(status)));
    }
}

void NLPSolverUno::pushBoundsToModel()
{
    int numberOfVariables = sourceProblem->properties.numberOfVariables;

    VectorDouble variableLowerBounds(numberOfVariables);
    VectorDouble variableUpperBounds(numberOfVariables);

    for(int i = 0; i < numberOfVariables; i++)
    {
        variableLowerBounds[i] = toUnoBound(lowerBounds[i]);
        variableUpperBounds[i] = toUnoBound(upperBounds[i]);
    }

    checkStatus(uno_set_variables_lower_bounds(unoModel, variableLowerBounds.data()), "set the lower bounds");
    checkStatus(uno_set_variables_upper_bounds(unoModel, variableUpperBounds.data()), "set the upper bounds");
}

void NLPSolverUno::pushStartingPointToModel()
{
    int numberOfVariables = sourceProblem->properties.numberOfVariables;

    VectorDouble startingPoint(numberOfVariables);
    std::vector<bool> isInitialized(numberOfVariables, false);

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
            variableValue = -0.99 * divergingIterativesTolerance;
        else if(variableValue > divergingIterativesTolerance)
            variableValue = 0.99 * divergingIterativesTolerance;

        startingPoint[variableIndex] = variableValue;
        isInitialized[variableIndex] = true;
    }

    double defaultInitValue = 1.7171;

    for(int k = 0; k < numberOfVariables; k++)
    {
        if(isInitialized[k])
            continue;

        double variableLB = sourceProblem->getVariableLowerBound(k);
        double variableUB = sourceProblem->getVariableUpperBound(k);

        if(variableUB == SHOT_DBL_MAX)
            startingPoint[k] = (defaultInitValue > variableLB) ? defaultInitValue : variableLB;
        else if(variableLB == SHOT_DBL_MIN)
            startingPoint[k] = (defaultInitValue < variableUB) ? defaultInitValue : variableUB;
        else if(variableLB <= defaultInitValue && defaultInitValue <= variableUB)
            startingPoint[k] = defaultInitValue;
        else if(variableLB > defaultInitValue)
            startingPoint[k] = variableLB;
        else
            startingPoint[k] = variableUB;
    }

    checkStatus(uno_set_initial_primal_iterate(unoModel, startingPoint.data()), "set the starting point");
}

bool NLPSolverUno::evaluateObjective(int numberOfVariables, const double* x, double* value)
{
    VectorDouble vectorPoint(x, x + numberOfVariables);

    *value = sourceProblem->objectiveFunction->calculateValue(vectorPoint);

    return (true);
}

bool NLPSolverUno::evaluateObjectiveGradient(int numberOfVariables, const double* x, double* gradient)
{
    VectorDouble vectorPoint(x, x + numberOfVariables);

    std::memset(gradient, 0, numberOfVariables * sizeof(double));

    for(auto& G : sourceProblem->objectiveFunction->calculateGradient(vectorPoint, false))
        gradient[G.first->getIndex()] = G.second;

    return (true);
}

bool NLPSolverUno::evaluateConstraints(int numberOfVariables, int numberOfConstraints, const double* x, double* values)
{
    VectorDouble vectorPoint(x, x + numberOfVariables);

    for(int i = 0; i < numberOfConstraints; i++)
        values[i] = sourceProblem->numericConstraints[i]->calculateFunctionValue(vectorPoint);

    return (true);
}

bool NLPSolverUno::evaluateJacobian(int numberOfVariables, int numberOfNonzeros, const double* x, double* values)
{
    VectorDouble vectorPoint(x, x + numberOfVariables);

    std::memset(values, 0, numberOfNonzeros * sizeof(double));

    for(auto& E : constantJacobianElements)
    {
        assert(E.first < numberOfNonzeros);
        assert(E.first >= 0);

        values[E.first] += E.second;
    }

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
            int location = jacobianCounterPlacement[std::make_pair(C->getIndex(), G.first->getIndex())];

            assert(location < numberOfNonzeros);
            assert(location >= 0);

            values[location] += G.second;
        }
    }

    if(nonlinearConstraintJacobianPattern.nnz() > 0)
    {
        std::vector<double> nonlinearPoint(sourceProblem->nonlinearExpressionVariables.size());
        for(const auto& variable : sourceProblem->nonlinearExpressionVariables)
            nonlinearPoint[variable->properties.nonlinearVariableIndex] = vectorPoint[variable->getIndex()];

        CppAD::sparse_rcv<std::vector<size_t>, std::vector<double>> subset(nonlinearConstraintJacobianPattern);
        sourceProblem->calculateNonlinearJacobian(nonlinearPoint, subset);

        for(size_t k = 0; k < subset.nnz(); ++k)
        {
            const int constraintIndex = nonlinearExpressionConstraintIndexes[subset.row()[k]];
            const int variableIndex = sourceProblem->nonlinearExpressionVariables[subset.col()[k]]->getIndex();
            const int location = jacobianCounterPlacement.at(std::make_pair(constraintIndex, variableIndex));

            assert(location < numberOfNonzeros);

            values[location] += subset.val()[k];
        }
    }

    return (true);
}

bool NLPSolverUno::evaluateLagrangianHessian(int numberOfVariables, [[maybe_unused]] int numberOfConstraints,
    int numberOfNonzeros, const double* x, double objectiveMultiplier, const double* multipliers, double* values)
{
    VectorDouble vectorPoint(x, x + numberOfVariables);

    std::memset(values, 0, numberOfNonzeros * sizeof(double));

    if(objectiveMultiplier != 0.0)
    {
        /* The Hessian of a quadratic function is the same in every point, and getConstantHessian gives the stored
           one, so that nothing is calculated or copied for it here */
        auto constantHessian = sourceProblem->objectiveFunction->getConstantHessian();
        SparseVariableMatrix calculatedHessian;

        if(!constantHessian)
            calculatedHessian = sourceProblem->objectiveFunction->calculateHessian(vectorPoint, false);

        for(auto& E : (constantHessian ? *constantHessian : calculatedHessian))
        {
            int location = lagrangianHessianCounterPlacement[std::make_pair(
                E.first.first->getIndex(), E.first.second->getIndex())];

            assert(location < numberOfNonzeros);
            assert(location >= 0);

            values[location] = objectiveMultiplier * E.second;
        }
    }

    for(auto& C : sourceProblem->numericConstraints)
    {
        if(C->properties.classification == E_ConstraintClassification::Linear)
            continue;

        if(multipliers[C->getIndex()] == 0.0)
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
            int location = lagrangianHessianCounterPlacement[std::make_pair(
                E.first.first->getIndex(), E.first.second->getIndex())];

            assert(location < numberOfNonzeros);
            assert(location >= 0);

            values[location] += multipliers[C->getIndex()] * E.second;
        }
    }

    // The Hessians of the constraint expressions, weighted by their multipliers, in one sweep of the shared tape
    if(nonlinearConstraintHessianPattern.nnz() > 0)
    {
        std::vector<double> weights(sourceProblem->ADFunctions.Range(), 0.0);
        bool anyWeight = false;

        for(const auto& C : sourceProblem->nonlinearConstraints)
        {
            if(!C->properties.hasNonlinearExpression)
                continue;

            weights[C->nonlinearExpressionIndex] = multipliers[C->getIndex()];
            anyWeight |= multipliers[C->getIndex()] != 0.0;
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

                // The pattern is symmetric, and Uno is given the upper triangle
                if(rowVariable->getIndex() > columnVariable->getIndex())
                    continue;

                const int location = lagrangianHessianCounterPlacement.at(
                    std::make_pair(rowVariable->getIndex(), columnVariable->getIndex()));

                assert(location < numberOfNonzeros);

                values[location] += subset.val()[k];
            }
        }
    }

    return (true);
}

void NLPSolverUno::writeLoggerOutput(const char* buffer, int length)
{
    /* Destroying the Uno solver deletes its logger stream, which flushes whatever it still holds and therefore calls
       back in here. That happens from the destructor, by which point the output of the environment may already be
       gone, so there is nothing left to write to. */
    if(!env || !env->output)
    {
        loggerBuffer.clear();
        return;
    }

    /* Uno writes its output in pieces that do not line up with line boundaries, so the text is buffered here and
       only forwarded once a newline has been seen. Otherwise a message that Uno emits without a trailing newline,
       such as the reason it stopped, is split across calls and lost. */
    loggerBuffer.append(buffer, length);

    size_t lineEnd;

    while((lineEnd = loggerBuffer.find('\n')) != std::string::npos)
    {
        std::string line = loggerBuffer.substr(0, lineEnd);
        loggerBuffer.erase(0, lineEnd + 1);

        if(line != "")
            env->output->outputInfo("      | " + line);
    }
}

void NLPSolverUno::reportEvaluationError(const std::string& message)
{
    env->output->outputError("        Error when evaluating functions for Uno!", message);
}

void NLPSolverUno::flushLoggerOutput()
{
    if(loggerBuffer != "")
        env->output->outputInfo("      | " + loggerBuffer);

    loggerBuffer.clear();
}

E_NLPSolutionStatus NLPSolverUno::solveProblemInstance()
{
    env->output->outputDebug("        Starting solution of Uno problem.");

    E_NLPSolutionStatus status;

    variableSolution.clear();
    variableSolution.resize(sourceProblem->properties.numberOfVariables);
    objectiveValue = 0.0;

    try
    {
        pushBoundsToModel();
        pushStartingPointToModel();

        /* The limit of a single solve is set once in setInitialSettings, but it can still be longer than the time
           left of the overall limit, so it is capped here before every solve, as in the Ipopt interface. Uno rejects
           a nonpositive limit, so it is kept positive. */
        double timeLeft
            = env->settings->getSetting<double>("Termination.TimeLimit") - env->timing->getElapsedTime("Total");
        uno_set_solver_double_option(unoSolver, "time_limit",
            std::max(
                std::min({ env->settings->getSetting<double>("Primal.FixedInteger.TimeLimit"), timeLeft, timeLimit }),
                1e-5));

        uno_int solveStatus = uno_optimize(unoSolver, unoModel);

        // Uno's last message may not end in a newline, so make sure it is not left sitting in the buffer
        flushLoggerOutput();

        checkStatus(solveStatus, "solve the problem");

        uno_int iterations = 0;
        uno_int optimizationStatus = UNO_OPTIMIZATION_ALGORITHMIC_ERROR;
        uno_int solutionStatus = UNO_SOLUTION_NOT_OPTIMAL;

        checkStatus(uno_get_number_iterations(unoSolver, &iterations), "get the number of iterations");
        checkStatus(uno_get_optimization_status(unoSolver, &optimizationStatus), "get the optimization status");
        checkStatus(uno_get_solution_status(unoSolver, &solutionStatus), "get the solution status");

        numberOfIterations = static_cast<int>(iterations);

        if(optimizationStatus == UNO_OPTIMIZATION_ITERATION_LIMIT)
        {
            status = E_NLPSolutionStatus::IterationLimit;
            env->output->outputDebug("        No solution found to problem with Uno: Iteration limit exceeded.");
        }
        else if(optimizationStatus == UNO_OPTIMIZATION_TIME_LIMIT)
        {
            status = E_NLPSolutionStatus::TimeLimit;
            env->output->outputDebug("        No solution found to problem with Uno: Time limit exceeded.");
        }
        else if(optimizationStatus != UNO_OPTIMIZATION_SUCCESS && optimizationStatus != UNO_OPTIMIZATION_STAGNATION)
        {
            status = E_NLPSolutionStatus::Error;

            std::string reason;

            if(optimizationStatus == UNO_OPTIMIZATION_EVALUATION_ERROR)
                reason = "a function evaluation failed";
            else if(optimizationStatus == UNO_OPTIMIZATION_ALGORITHMIC_ERROR)
                reason = "of an algorithmic error";
            else if(optimizationStatus == UNO_OPTIMIZATION_USER_TERMINATION)
                reason = "the solve was terminated";
            else
                reason = fmt::format("of an unknown optimization status {}", optimizationStatus);

            env->output->outputDebug(fmt::format(
                "        Error when solving NLP problem with Uno: {} (solution status {}).", reason, solutionStatus));
        }
        else
        {
            /* Uno reports the reason it stopped separately from the quality of the point it stopped at, so the
               solution status decides what the point can be used for. This is also the case when Uno could not make
               further progress, since the final point can then still be feasible. */
            if(solutionStatus == UNO_SOLUTION_FEASIBLE_KKT_POINT)
            {
                status = E_NLPSolutionStatus::Optimal;
                env->output->outputDebug("        Local solution found with Uno.");
            }
            else if(solutionStatus == UNO_SOLUTION_FEASIBLE_FJ_POINT
                || solutionStatus == UNO_SOLUTION_FEASIBLE_SMALL_STEP)
            {
                status = E_NLPSolutionStatus::Feasible;
                env->output->outputDebug("        Feasible solution found with Uno.");
            }
            else if(solutionStatus == UNO_SOLUTION_INFEASIBLE_STATIONARY_POINT
                || solutionStatus == UNO_SOLUTION_INFEASIBLE_SMALL_STEP)
            {
                status = E_NLPSolutionStatus::Infeasible;
                env->output->outputDebug("        No solution found to problem with Uno: Locally infeasible.");
            }
            else if(solutionStatus == UNO_SOLUTION_DIVERGING_ITERATE
                || solutionStatus == UNO_SOLUTION_UNBOUNDED_OBJECTIVE)
            {
                status = E_NLPSolutionStatus::Unbounded;
                env->output->outputDebug("        No solution found to problem with Uno: Diverging iterates.");
            }
            else
            {
                status = E_NLPSolutionStatus::Error;
                env->output->outputDebug("        No solution found to problem with Uno.");
            }
        }

        /* The result is held by the solver rather than the model, so it is copied out before anything else can be
           solved. Uno converts the objective back into the sense of the model, so no sign correction is needed. */
        if(status != E_NLPSolutionStatus::Error)
        {
            checkStatus(uno_get_primal_solution(
                            unoSolver, static_cast<uno_int>(variableSolution.size()), variableSolution.data()),
                "get the solution");
            checkStatus(uno_get_solution_objective(unoSolver, &objectiveValue), "get the objective value");
        }
    }
    catch(std::exception& e)
    {
        // Thrown by checkStatus, e.g., if the options cannot be used with the subproblem solvers Uno is built with
        env->output->outputError("        Error when solving problem with Uno!", e.what());
        status = E_NLPSolutionStatus::Error;
    }
    catch(...)
    {
        env->output->outputError("        Unspecified error when solving problem with Uno!");
        status = E_NLPSolutionStatus::Error;
    }

    env->output->outputDebug("        Finished solution of Uno problem.");

    return (status);
}

void NLPSolverUno::setStartingPoint(VectorInteger variableIndexes, VectorDouble variableValues)
{
    startingPointVariableIndexes = variableIndexes;
    startingPointVariableValues = variableValues;

    int startingPointSize = static_cast<int>(startingPointVariableIndexes.size());

    if(startingPointSize == 0)
        return;

    env->output->outputDebug("        Adding starting points to Uno.");

    for(int k = 0; k < startingPointSize; k++)
    {
        int currVarIndex = startingPointVariableIndexes.at(k);
        auto currPt = startingPointVariableValues.at(k);

        auto currLB = sourceProblem->getVariableLowerBound(currVarIndex);
        auto currUB = sourceProblem->getVariableUpperBound(currVarIndex);

        if(currPt > currUB)
        {
            env->output->outputDebug("         Starting point value for variable " + std::to_string(currVarIndex)
                + " is larger than ub: " + Utilities::toString(currPt) + " > " + Utilities::toString(currUB)
                + "; resetting to ub.");

            if(currUB == 1 && currPt > 1 && currPt < 1.00001)
                currPt = 1;
            else
                currPt = currUB;
        }

        if(currPt < currLB)
        {
            env->output->outputDebug("         Starting point value for variable " + std::to_string(currVarIndex)
                + " is smaller than lb: " + Utilities::toString(currPt) + " < " + Utilities::toString(currLB)
                + "; resetting to lb.");

            if(currLB == 0 && currPt < 0 && currPt > -0.00001)
                currPt = 0;
            else
                currPt = currLB;
        }

        startingPointVariableValues.at(k) = currPt;
    }

    env->output->outputDebug("        All starting points set.");
}

void NLPSolverUno::clearStartingPoint()
{
    startingPointVariableIndexes.clear();
    startingPointVariableValues.clear();
    setInitialSettings();
}

void NLPSolverUno::fixVariables(VectorInteger variableIndexes, VectorDouble variableValues)
{
    fixedVariableIndexes = variableIndexes;
    fixedVariableValues = variableValues;

    int size = static_cast<int>(fixedVariableIndexes.size());

    if(size == 0)
        return;

    if(lowerBoundsBeforeFix.size() > 0 || upperBoundsBeforeFix.size() > 0)
    {
        env->output->outputDebug("        Old variable fixes remain for Uno solver, resetting!");
        lowerBoundsBeforeFix.clear();
        upperBoundsBeforeFix.clear();
    }

    env->output->outputDebug("        Defining fixed variables in Uno.");

    for(int k = 0; k < size; k++)
    {
        int currVarIndex = fixedVariableIndexes.at(k);
        double currPt = fixedVariableValues.at(k);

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

        if(currPt >= currLB && currPt <= currUB)
        {
            lowerBounds.at(currVarIndex) = currPt;
            upperBounds.at(currVarIndex) = currPt;
        }
        else
        {
            env->output->outputDebug("          Cannot fix variable value for variable with index "
                + std::to_string(currVarIndex) + ": not within bounds (" + Utilities::toString(currLB) + " < "
                + Utilities::toString(currPt) + " < " + Utilities::toString(currUB));
        }
    }

    env->output->outputDebug("        All fixed variables defined.");
}

void NLPSolverUno::unfixVariables()
{
    env->output->outputDebug("        Starting reset of fixed variables in Uno.");

    for(size_t k = 0; k < fixedVariableIndexes.size(); k++)
    {
        int currVarIndex = fixedVariableIndexes.at(k);

        lowerBounds[currVarIndex] = lowerBoundsBeforeFix.at(k);
        upperBounds[currVarIndex] = upperBoundsBeforeFix.at(k);
    }

    fixedVariableIndexes.clear();
    fixedVariableValues.clear();
    lowerBoundsBeforeFix.clear();
    upperBoundsBeforeFix.clear();

    setInitialSettings();

    env->output->outputDebug("        Reset of fixed variables in Uno completed.");
}

VectorDouble NLPSolverUno::getVariableLowerBounds() { return (lowerBounds); }

VectorDouble NLPSolverUno::getVariableUpperBounds() { return (upperBounds); }

void NLPSolverUno::updateVariableLowerBound(int variableIndex, double bound) { lowerBounds[variableIndex] = bound; }

void NLPSolverUno::updateVariableUpperBound(int variableIndex, double bound) { upperBounds[variableIndex] = bound; }

VectorDouble NLPSolverUno::getSolution() { return (variableSolution); }

double NLPSolverUno::getSolution(int i) { return (variableSolution[i]); }

double NLPSolverUno::getObjectiveValue() { return (objectiveValue); }

void NLPSolverUno::saveOptionsToFile([[maybe_unused]] std::string fileName) { }

void NLPSolverUno::saveProblemToFile([[maybe_unused]] std::string fileName) { }

std::string NLPSolverUno::getSolverDescription() { return (solverDescription); }

} // namespace SHOT
