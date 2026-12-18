/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#if defined(_MSC_VER)
#include "gmomcc-import.h"
#endif

#include "../src/Callback.h"
#include "../src/Environment.h"
#include "../src/PrimalSolver.h"
#include "../src/Results.h"
#include "../src/Solver.h"
#include "../src/Structs.h"
#include "../src/Utilities.h"
#include "../src/TaskHandler.h"

#include "../src/RootsearchMethod/RootsearchMethodBoost.h"

#include "../src/ModelingSystem/ModelingSystemGAMS.h"
#include "../src/NLPSolver/NLPSolverGAMS.h"

#include "spdlog/sinks/ostream_sink.h"

#include <array>
#include <sstream>

#include "../src/Model/Problem.h"

#include "../src/Tasks/TaskReformulateProblem.h"
#include "TestSolverCommon.h"

using namespace SHOT;

class GAMSStatusProbe : public NLPSolverGAMS
{
public:
    GAMSStatusProbe(EnvironmentPtr env, gmoHandle_t model, palHandle_t licensing, bool modelStatusLicense,
        bool fallbackFails, int callStatus, bool ordinaryError = false)
        : INLPSolver(env)
        , NLPSolverGAMS(env, model, licensing)
        , model(model)
        , modelStatusLicense(modelStatusLicense)
        , fallbackFails(fallbackFails)
        , callStatus(callStatus)
        , ordinaryError(ordinaryError)
    {
    }

    int requestedCalls = 0;
    int fallbackCalls = 0;
    bool fallbackOptionsCleared = true;

protected:
    int callSolver(double, char* message) override
    {
        message[0] = '\0';
        bool fallback = getSelectedSolverName() == "IPOPT";
        if(fallback)
        {
            ++fallbackCalls;
            fallbackOptionsCleared = fallbackOptionsCleared && gmoOptFile(model) == 0;
        }
        else
            ++requestedCalls;

        if(ordinaryError)
        {
            gmoModelStatSet(model, gmoModelStat_ErrorNoSolution);
            gmoSolveStatSet(model, gmoSolveStat_Solver);
        }
        else if(!fallback || fallbackFails)
        {
            gmoModelStatSet(model, modelStatusLicense ? gmoModelStat_LicenseError : gmoModelStat_ErrorNoSolution);
            gmoSolveStatSet(model, modelStatusLicense ? gmoSolveStat_Normal : gmoSolveStat_License);
        }
        else
        {
            gmoModelStatSet(model, gmoModelStat_OptimalLocal);
            gmoSolveStatSet(model, gmoSolveStat_Normal);
        }
        return fallback ? 0 : callStatus;
    }

private:
    gmoHandle_t model;
    bool modelStatusLicense;
    bool fallbackFails;
    int callStatus;
    bool ordinaryError;
};

bool TestGAMSNLPLicenseFailures()
{
    std::ostringstream warnings;
    auto solver = std::make_unique<Solver>(std::make_shared<spdlog::sinks::ostream_sink_mt>(warnings));
    applyTestMIPSolver(*solver);
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Warning));
    solver->updateSetting("Presolve.FeasibilityBased.Use", false);
    solver->updateSetting("Subsolver.GAMS.NLP.Solver", std::string("conopt"));
    solver->updateSetting("Subsolver.GAMS.NLP.OptionsFilename", std::string("unavailable.opt"));
    auto fail = [&](int line)
    {
        std::cout << "GAMS licence regression failed at line " << line << ":\n" << warnings.str();
        return false;
    };
    if(!solver->setProblem("data/synthes1.gms"))
        return fail(__LINE__);
    auto env = solver->getEnvironment();
    auto modelingSystem = std::dynamic_pointer_cast<ModelingSystemGAMS>(env->modelingSystem);
    auto model = modelingSystem->modelingObject;
    // Independent failure scenarios use fresh state; NLP instances within each scenario share their model's state.
    modelingSystem->nlpLicenseState = std::make_shared<GAMSNLPLicenseState>();
    int altBounds = gmoAltBounds(model);
    int forceCont = gmoForceCont(model);
    auto warningCount = [&](const std::string& text)
    {
        auto log = warnings.str();
        size_t position = 0;
        int count = 0;
        while((position = log.find(text, position)) != std::string::npos)
        {
            ++count;
            position += text.size();
        }
        return count;
    };

    for(bool modelStatusLicense : { false, true })
        for(bool fallbackFails : { false, true })
            for(int callStatus : { 0, 1 })
            {
                modelingSystem->nlpLicenseState->unavailableSolvers.clear();
                warnings.str("");
                GAMSStatusProbe probe(
                    env, model, modelingSystem->auditLicensing, modelStatusLicense, fallbackFails, callStatus);
                auto expected = fallbackFails ? E_NLPSolutionStatus::Error : E_NLPSolutionStatus::Optimal;
                if(probe.solveProblem() != expected || probe.requestedCalls != 1 || probe.fallbackCalls != 1
                    || !probe.fallbackOptionsCleared || probe.getSelectedSolverName() != "IPOPT")
                    return fail(__LINE__);
                if(probe.solveProblem() != expected || probe.requestedCalls != 1
                    || probe.fallbackCalls != (fallbackFails ? 1 : 2))
                    return fail(__LINE__);

                // A second NLP task shares the licence cache and must not invoke the failed solver or warn again.
                GAMSStatusProbe second(
                    env, model, modelingSystem->auditLicensing, modelStatusLicense, fallbackFails, callStatus);
                if(second.solveProblem() != expected || second.requestedCalls != 0
                    || second.fallbackCalls != (fallbackFails ? 0 : 1) || !second.fallbackOptionsCleared
                    || warningCount("GAMS CONOPT licence error") != 1
                    || warningCount("GAMS IPOPT licence error") != (fallbackFails ? 1 : 0)
                    || gmoAltBounds(model) != altBounds || gmoForceCont(model) != forceCont
                    || env->results->usedPrimalGAMSNLPSolver != "IPOPT")
                    return fail(__LINE__);
            }

    // Ordinary solver errors still follow the existing retry/error policy and must not blacklist the solver.
    modelingSystem->nlpLicenseState->unavailableSolvers.clear();
    GAMSStatusProbe ordinary(env, model, modelingSystem->auditLicensing, false, false, 0, true);
    if(ordinary.solveProblem() != E_NLPSolutionStatus::Error || ordinary.solveProblem() != E_NLPSolutionStatus::Error
        || ordinary.requestedCalls != 2 || ordinary.fallbackCalls != 0
        || !modelingSystem->nlpLicenseState->unavailableSolvers.empty())
        return fail(__LINE__);

    GAMSStatusProbe invocationError(env, model, modelingSystem->auditLicensing, false, false, 1, true);
    try
    {
        invocationError.solveProblem();
        return fail(__LINE__);
    }
    catch(const std::logic_error&)
    {
    }
    if(gmoAltBounds(model) != altBounds || gmoForceCont(model) != forceCont
        || !modelingSystem->nlpLicenseState->unavailableSolvers.empty())
        return fail(__LINE__);

    GAMSStatusProbe expired(env, model, modelingSystem->auditLicensing, false, false, 0);
    expired.setTimeLimit(0.0);
    if(expired.solveProblem() != E_NLPSolutionStatus::TimeLimit || expired.requestedCalls != 0
        || expired.fallbackCalls != 0)
        return fail(__LINE__);

    modelingSystem->nlpLicenseState->unavailableSolvers.insert("CONOPT");
    auto oldState = modelingSystem->nlpLicenseState;
    if(!solver->setProblem("data/synthes1.gms"))
        return fail(__LINE__);
    auto nextModelingSystem = std::dynamic_pointer_cast<ModelingSystemGAMS>(env->modelingSystem);
    return nextModelingSystem != modelingSystem
        && (!nextModelingSystem->nlpLicenseState || nextModelingSystem->nlpLicenseState->unavailableSolvers.empty())
        && oldState->unavailableSolvers.count("CONOPT") == 1;
}

bool TestGamsFunctions(std::string filename)
{
    // arcsin, arccos, arctan, sinh, cosh, tanh, arctan2, entropy, centropy (with and without its third argument),
    // sigmoid, poly and edist are read as expressions SHOT has. Their values are compared with the definitions in the
    // GAMS documentation, also where an argument is zero, and their gradients with central differences.

    bool passed = true;

    auto solver = createTestSolver();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Error));

    if(!solver->setProblem(filename))
    {
        std::cout << "  FAILED: could not read " << filename << ".\n";
        return (false);
    }

    auto problem = solver->getOriginalProblem();

    auto index = [&](const std::string& name)
    {
        for(auto& V : problem->allVariables)
            if(V->name == name)
                return (V->getIndex());
        return (-1);
    };

    std::vector<std::array<double, 3>> points = { { 0.7, -1.3, 2.5 }, { 0.0, 2.0, 0.1 }, { 0.3, 0.0, 1.0 } };

    for(auto& [x, y, z] : points)
    {
        VectorDouble point(problem->allVariables.size(), 0.0);
        point[index("x")] = x;
        point[index("y")] = y;
        point[index("z")] = z;

        std::map<std::string, double> expected = { { "e1", std::asin(x) }, { "e2", std::acos(x) },
            { "e3", std::atan(y) }, { "e4", std::sinh(y) }, { "e5", std::cosh(y) }, { "e6", std::tanh(y) },
            { "e7", std::atan2(y, x) }, { "e8", -z * std::log(z) }, { "e9", x > 0 ? x * std::log(x / z) : 0.0 },
            { "e10", x * std::log((x + 0.1) / (z + 0.1)) }, { "e11", 1.0 / (1.0 + std::exp(-y)) },
            { "e12", 1 + 2 * y + 3 * y * y + 4 * y * y * y }, { "e13", std::atan2(x, y) },
            { "e14", std::sqrt(x * x + y * y + z * z) + y } };

        int numberOfChecked = 0;

        for(auto& C : problem->numericConstraints)
        {
            if(expected.count(C->name) == 0)
                continue;

            numberOfChecked++;

            double value = C->calculateFunctionValue(point);
            double reference = expected[C->name];

            if(std::abs(value - reference) > 1e-9 * std::max(1.0, std::abs(reference)))
            {
                std::cout << "  FAILED: " << C->name << " is " << value << " in (" << x << ", " << y << ", " << z
                          << "), expected " << reference << ".\n";
                passed = false;
            }

            // The gradient is compared with central differences where every argument is inside its domain
            if(x <= 0.0 || y == 0.0)
                continue;

            auto gradient = C->calculateGradient(point, false);

            for(auto& V : problem->allVariables)
            {
                if(V->name != "x" && V->name != "y" && V->name != "z")
                    continue;

                double step = 1e-6;
                VectorDouble forward(point), backward(point);
                forward[V->getIndex()] += step;
                backward[V->getIndex()] -= step;
                double difference
                    = (C->calculateFunctionValue(forward) - C->calculateFunctionValue(backward)) / (2 * step);
                double derivative = gradient.count(V) ? gradient[V] : 0.0;

                if(std::abs(derivative - difference) > 1e-5 * std::max(1.0, std::abs(difference)))
                {
                    std::cout << "  FAILED: the derivative of " << C->name << " with respect to " << V->name << " is "
                              << derivative << ", expected " << difference << ".\n";
                    passed = false;
                }
            }
        }

        std::cout << "  Checked " << numberOfChecked << " functions in (" << x << ", " << y << ", " << z << ").\n";

        if(numberOfChecked != 14)
        {
            std::cout << "  FAILED: expected 14 functions.\n";
            passed = false;
        }
    }

    return (passed);
}

// In ModelTest.cpp
bool SolveMinimumAndMaximumProblem(const std::string& filename);
bool SolveConstrainedNonlinearSystem(const std::string& filename);
bool SolveProblemWithInfeasibleDualProblemAfterSolutionLimitGAMS(const std::string& filename);

bool SolveProblemGAMS(std::string filename, bool requiresSOS = false)
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    if(requiresSOS)
    {
#if defined(HAS_CBC)
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Cbc));
#elif defined(HAS_CPLEX)
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Cplex));
#elif defined(HAS_GUROBI)
        solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Gurobi));
#endif
    }

    if(!solver->setProblem(filename))
    {
        return (false);
    }

    solver->solveProblem();
    std::string osrl = solver->getResultsOSrL();
    std::string trace = solver->getResultsTrace();
    if(!SHOT::Utilities::writeStringToFile("result.osrl", osrl))
    {
        std::cout << "Could not write results to OSrL file." << std::endl;
        passed = false;
    }

    if(!SHOT::Utilities::writeStringToFile("trace.trc", trace))
    {
        std::cout << "Could not write results to trace file." << std::endl;
        passed = false;
    }

    if(solver->getPrimalSolutions().size() > 0)
    {
        std::cout << std::endl << "Objective value: " << solver->getPrimalSolution().objValue << std::endl;
    }
    else
    {
        passed = false;
    }

    return passed;
}

bool TestRootsearchGAMS(const std::string& problemFile)
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Debug));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

    env->modelingSystem = std::make_shared<SHOT::ModelingSystemGAMS>(env);
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    std::cout << "Reading problem:  " << problemFile << '\n';

    if(std::dynamic_pointer_cast<ModelingSystemGAMS>(env->modelingSystem)
            ->createProblem(problem, problemFile, E_GAMSInputSource::ProblemFile)
        != E_ProblemCreationStatus::NormalCompletion)
    {
        std::cout << "Error while reading problem";
        return false;
    }
    else
    {
        env->problem = problem;
        env->reformulatedProblem = env->problem;
        std::cout << "Problem read successfully:\n\n";
        std::cout << env->problem << "\n\n";
    }

    // The objective variable is reformulated out, so the points are given in x1 and x2
    if(env->problem->properties.numberOfVariables != 2)
    {
        std::cout << "FAILED: expected 2 variables, got " << env->problem->properties.numberOfVariables << '\n';
        return false;
    }

    // The interior point fulfills both nonlinear constraints, and each exterior point violates at least one of them
    VectorDouble interiorPoint { 7.44902, 8.53506 };
    auto& constraints = env->problem->nonlinearConstraints;
    auto rootsearch = std::make_unique<RootsearchMethodBoost>(env);

    for(auto& exteriorPoint :
        { VectorDouble { 20.0, 20.0 }, VectorDouble { 8.47199, 20.0 }, VectorDouble { 1.0, 10.0 } })
    {
        std::cout << "Interior point:\n";
        Utilities::displayVector(interiorPoint);

        std::cout << "Exterior point:\n";
        Utilities::displayVector(exteriorPoint);

        auto root = rootsearch->findZero(interiorPoint, exteriorPoint, 100, 1e-12, constraints, false);

        std::cout << "Root found:\n";
        Utilities::displayVector(root.first, root.second);

        // The first point fulfills the constraints and the second does not, and both are on the boundary within the
        // tolerance of the root search
        double insideValue = env->problem->getMaxNumericConstraintValue(root.first, constraints).normalizedValue;
        double outsideValue = env->problem->getMaxNumericConstraintValue(root.second, constraints).normalizedValue;

        if(insideValue > 0.0 || insideValue < -1e-6 || outsideValue < insideValue || outsideValue > 1e-6)
        {
            std::cout << "FAILED: the root search did not end on the boundary, the maximum constraint values are "
                      << insideValue << " and " << outsideValue << '\n';
            passed = false;
        }

        // Both points are on the line segment between the interior and the exterior point
        for(auto& point : { root.first, root.second })
        {
            for(size_t i = 0; i < point.size(); i++)
            {
                if(point[i] < std::min(interiorPoint[i], exteriorPoint[i]) - 1e-9
                    || point[i] > std::max(interiorPoint[i], exteriorPoint[i]) + 1e-9)
                {
                    std::cout << "FAILED: the root is not on the line segment\n";
                    passed = false;
                }
            }
        }
    }

    return passed;
}

bool TestGradientGAMS(const std::string& problemFile)
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Debug));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

    env->modelingSystem = std::make_shared<SHOT::ModelingSystemGAMS>(env);
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    std::cout << "Reading problem: " << problemFile << '\n';

    if(std::dynamic_pointer_cast<ModelingSystemGAMS>(env->modelingSystem)
            ->createProblem(problem, problemFile, E_GAMSInputSource::ProblemFile)
        != E_ProblemCreationStatus::NormalCompletion)
    {
        std::cout << "Error while reading problem";
        return false;
    }
    else
    {
        std::cout << "Problem read successfully:\n\n";
        std::cout << problem << "\n\n";
    }

    // A point inside the bounds; variables without an upper bound are put one above their lower bound
    VectorDouble point;

    for(auto& V : problem->allVariables)
        point.push_back((V->lowerBound + std::min(V->upperBound, V->lowerBound + 2.0)) / 2.0);

    std::cout << "Point to evaluate gradients in:\n";
    Utilities::displayVector(point);

    bool foundE6 = false;

    for(auto& C : problem->numericConstraints)
    {
        std::cout << "\nCalculating gradient for constraint:\t" << C << ":\n";

        auto gradient = C->calculateGradient(point, false);

        for(auto const& G : gradient)
            std::cout << G.first->name << ":  " << G.second << '\n';

        // The gradient agrees with central differences
        for(auto& V : problem->allVariables)
        {
            double step = 1e-6;
            VectorDouble forward(point), backward(point);
            forward[V->getIndex()] += step;
            backward[V->getIndex()] -= step;
            double difference = (C->calculateFunctionValue(forward) - C->calculateFunctionValue(backward)) / (2 * step);
            double derivative = gradient.count(V) ? gradient[V] : 0.0;

            if(std::abs(derivative - difference) > 1e-5 * std::max(1.0, std::abs(difference)))
            {
                std::cout << "FAILED: the derivative of " << C->name << " with respect to " << V->name << " is "
                          << derivative << ", expected " << difference << '\n';
                passed = false;
            }
        }

        if(C->name != "e6")
            continue;

        // e6: 40/x7 - x5 <= 0 with x7 = (1 + 3) / 2 = 2 has the gradient -1 in x5 and -40/x7^2 = -10 in x7
        foundE6 = true;
        double dx5 = 0.0, dx7 = 0.0;

        for(auto const& G : gradient)
        {
            if(G.first->name == "x5")
                dx5 = G.second;
            else if(G.first->name == "x7")
                dx7 = G.second;
        }

        if(std::abs(dx5 + 1.0) > 1e-9 || std::abs(dx7 + 10.0) > 1e-9)
        {
            std::cout << "FAILED: the gradient of e6 is " << dx5 << " in x5 and " << dx7
                      << " in x7, expected -1 and -10\n";
            passed = false;
        }
    }

    if(!foundE6)
    {
        std::cout << "FAILED: the constraint e6 was not found\n";
        passed = false;
    }

    return passed;
}

bool TestReformulateProblemGAMS(const std::string& problemFile)
{
    bool passed = true;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Debug));
    solver->updateSetting("Output.Console.Iteration.Detail", static_cast<int>(ES_IterationOutputDetail::Full));

    env->modelingSystem = std::make_shared<SHOT::ModelingSystemGAMS>(env);
    SHOT::ProblemPtr problem = std::make_shared<SHOT::Problem>(env);

    std::cout << "Reading problem: " << problemFile << '\n';

    if(std::dynamic_pointer_cast<ModelingSystemGAMS>(env->modelingSystem)
            ->createProblem(problem, problemFile, E_GAMSInputSource::ProblemFile)
        != E_ProblemCreationStatus::NormalCompletion)
    {
        std::cout << "Error while reading problem";
        return false;
    }
    else
    {
        std::cout << "Problem read successfully:\n\n";
        std::cout << problem << "\n\n";
    }

    // The reformulation starts from the presolved problem, which setProblem() otherwise sets
    env->problem = problem;
    env->presolvedProblem = problem;
    auto taskReformulate = std::make_unique<TaskReformulateProblem>(env);

    taskReformulate->run();

    std::cout << env->reformulatedProblem << std::endl;

    auto reformulated = env->reformulatedProblem;

    if(!reformulated || !reformulated->properties.isReformulated
        || reformulated->properties.numberOfVariables - reformulated->properties.numberOfAuxiliaryVariables
            != problem->properties.numberOfVariables)
    {
        std::cout << "FAILED: the reformulated problem does not have the variables of the original one\n";
        return false;
    }

    // x1, x2, x3, b4, b5, b6: a feasible point, with linear constraints active, and an infeasible one
    std::array<std::string, 6> names { "x1", "x2", "x3", "b4", "b5", "b6" };
    std::vector<std::pair<std::array<double, 6>, bool>> points
        = { { { 1.0, 1.0, 0.3, 1.0, 0.0, 0.0 }, true }, { { 1.0, 0.5, 0.5, 1.0, 0.0, 0.0 }, false } };

    for(auto& [values, isFeasible] : points)
    {
        VectorDouble point(problem->properties.numberOfVariables, 0.0);

        for(auto& V : problem->allVariables)
        {
            for(size_t i = 0; i < names.size(); i++)
            {
                if(V->name == names[i])
                    point[V->getIndex()] = values[i];
            }
        }

        VectorDouble augmented = point;
        reformulated->augmentAuxiliaryVariableValues(augmented);

        double originalObjective = problem->objectiveFunction->calculateValue(point);
        double reformulatedObjective = reformulated->objectiveFunction->calculateValue(augmented);

        if(std::abs(originalObjective - reformulatedObjective) > 1e-8 * std::max(1.0, std::abs(originalObjective)))
        {
            std::cout << "FAILED: the objective value is " << reformulatedObjective
                      << " in the reformulated problem and " << originalObjective << " in the original one\n";
            passed = false;
        }

        if(problem->areNumericConstraintsFulfilled(point, 1e-9) != isFeasible
            || reformulated->areNumericConstraintsFulfilled(augmented, 1e-9) != isFeasible)
        {
            std::cout << "FAILED: the point is not " << (isFeasible ? "feasible" : "infeasible")
                      << " in both the original and the reformulated problem\n";
            passed = false;
        }
    }

    return passed;
}

bool SolveProblemWithStartingPointGAMS(std::string filename)
{
    bool passed = true;

    std::cout << "The following test solves a problem with a provided starting point and verifies\n"
                 "that the starting-point solution is accepted as a primal solution via callback.\n";

    auto solver = createTestSolver();

    bool startingPointAccepted = false;
    bool startingPointPosted = false;

    // Subscribe to PrimalCandidateCheck to verify the starting point is posted as a candidate
    solver->registerCallback<PrimalCandidateCheckContext>(
        [&startingPointPosted](PrimalCandidateCheckContext& candidate)
        {
            if(candidate.getSource() == E_PrimalSolutionSource::ExternalPrimalSolution)
            {
                std::cout << "Starting point posted as candidate: objective = " << candidate.getObjectiveValue()
                          << '\n';
                startingPointPosted = true;
            }
        });

    // Subscribe to NewPrimalSolution to verify the starting point is accepted
    solver->registerCallback<NewPrimalSolutionContext>(
        [&startingPointAccepted](NewPrimalSolutionContext& solution)
        {
            if(solution.getSource() == E_PrimalSolutionSource::ExternalPrimalSolution)
            {
                std::cout << "Starting point accepted as primal solution: objective = " << solution.getObjectiveValue()
                          << '\n';
                startingPointAccepted = true;
            }
        });

    // setProblem() submits the GAMS variable levels and can accept the starting
    // point immediately, so both callbacks must be registered before loading.
    if(!solver->setProblem(filename))
    {
        return (false);
    }

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving problem\n";
        return (false);
    }

    if(!startingPointPosted)
    {
        std::cout << "Starting point was not posted as an ExternalPrimalSolution candidate\n";
        passed = false;
    }
    else
    {
        std::cout << "Starting point was successfully posted as an ExternalPrimalSolution candidate.\n";
    }

    if(!startingPointAccepted)
    {
        std::cout << "Starting point was not accepted as a primal solution via callback\n";
        passed = false;
    }
    else
    {
        std::cout << "Starting point was successfully accepted as a primal solution.\n";
    }

    return passed;
}

bool TestCallbackGAMS(std::string filename)
{
    bool passed = true;

    std::cout << "The following test will solve a problem, and terminate as soon as the first primal solution has been "
                 "found.\n";

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    if(!solver->setProblem(filename))
    {
        return (false);
    }

    // Registers a callback that terminates when a primal solution has been found
    solver->registerCallback<TerminationCheckContext>(
        [](TerminationCheckContext& context)
        {
            std::cout << "Checking whether to terminate SHOT... ";

            if(context.hasPrimalSolution())
            {
                std::cout << "Sure, do it.\n";
                context.terminate();
            }
            else
            {
                std::cout << "Not yet!\n";
            }
        });

    // Solving the problem
    if(!solver->solveProblem())
    {
        std::cout << "Error while solving problem\n";
        return (false);
    }

    if(env->results->terminationReason != E_TerminationReason::UserAbort)
    {
        std::cout << "Termination callback did not seem to work as expected\n";
        passed = false;
    }

    return passed;
}

// A constraint whose quadratic terms only involve fixed variables holds nothing quadratic once those terms are
// folded into the constant, and must be classified as the linear constraint it has become rather than being left
// among the quadratic constraints where it is counted in none of the classes.
bool TestConstraintClassesForFixedVariablesGAMS(const std::string& problemFile)
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Critical));

    if(!solver->setProblem(problemFile))
    {
        std::cout << "Error while reading " << problemFile << '\n';
        return (false);
    }

    bool passed = true;

    for(auto& problem : { env->problem, env->reformulatedProblem })
    {
        auto& properties = problem->properties;

        if(properties.numberOfNumericConstraints
            != properties.numberOfLinearConstraints + properties.numberOfQuadraticConstraints
                + properties.numberOfNonlinearConstraints)
        {
            std::cout << "The constraint classes do not add up to the number of constraints: "
                      << properties.numberOfNumericConstraints << " != " << properties.numberOfLinearConstraints
                      << " + " << properties.numberOfQuadraticConstraints << " + "
                      << properties.numberOfNonlinearConstraints << '\n';
            passed = false;
        }
    }

    if(!solver->solveProblem())
    {
        std::cout << "Error while solving " << problemFile << '\n';
        return (false);
    }

    double objectiveValue = env->results->getPrimalBound();

    if(std::abs(objectiveValue - 1.0) > 1e-6)
    {
        std::cout << "Expected an objective value of 1, got " << objectiveValue << '\n';
        passed = false;
    }

    return passed;
}

// With HiGHS, the starting point gives the NLP solution first, the next MIP problem stops at the solution limit, and
// the one after it, with only the solution limit updated and the cutoff not set again, is infeasible because of the
// cutoff set before. That cutoff must then close the gap, instead of the dual problem being taken as infeasible.
bool SolveProblemWithInfeasibleDualProblemAfterSolutionLimitGAMS(const std::string& filename)
{
#ifdef HAS_HIGHS
    auto solver = createTestSolver();

    solver->updateSetting("Dual.MIP.Solver", static_cast<int>(ES_MIPSolver::Highs));
    solver->updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver->updateSetting("Primal.FixedInteger.UseStartingPoint", true);
    solver->updateSetting("Termination.TimeLimit", 60.0);

    if(!solver->setProblem(filename))
        return (false);

    solver->solveProblem();

    auto env = solver->getEnvironment();
    bool isGapClosed
        = env->results->isAbsoluteObjectiveGapToleranceMet() || env->results->isRelativeObjectiveGapToleranceMet();

    std::cout << "Termination: " << env->results->terminationReasonDescription << '\n'
              << "Primal bound: " << solver->getPrimalBound() << ", dual bound: " << env->results->getCurrentDualBound()
              << '\n';

    if(!isGapClosed || std::abs(solver->getPrimalBound() - 1296.12) > 1e-2)
    {
        std::cout << "FAILED: expected the gap to be closed with the primal bound 1296.12.\n";
        return (false);
    }

    return (true);
#else
    std::cout << "Skipped, since the test needs HiGHS.\n";
    return (true);
#endif
}

int GAMSTest(int argc, char* argv[])
{
    int defaultchoice = 2;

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
    case 2:
        std::cout << "Starting test to solve a MINLP problem in GAMS syntax:" << std::endl;
        passed = SolveProblemGAMS("data/tls2.gms");
        std::cout << "Finished test to solve a MINLP problem in GAMS syntax." << std::endl;
        break;
    case 3:
        passed = TestRootsearchGAMS("data/shot_ex_jogo.gms");
        break;
    case 4:
        passed = TestGradientGAMS("data/flay02h.gms");
        break;
    case 5:
        passed = TestReformulateProblemGAMS("data/synthes1.gms");
        break;
    case 6:
        passed = TestCallbackGAMS("data/synthes1.gms");
        break;
    case 7:
        std::cout << "Starting test to solve a MILP problem in GAMS syntax:" << std::endl;
        passed = SolveProblemGAMS("data/milp.gms");
        std::cout << "Finished test to solve a MILP problem in GAMS syntax." << std::endl;
        break;
    case 8:
        std::cout << "Starting test to solve problem sos1a with SOS1 constraints in GAMS syntax:" << std::endl;
        passed = SolveProblemGAMS("data/sos1a.gms", true);
        std::cout << "Finished test to solve problem sos1a with SOS1 constraints in GAMS syntax." << std::endl;
        break;
    case 9:
        std::cout << "Starting test to solve problem sos2a with SOS2 constraints in GAMS syntax:" << std::endl;
        passed = SolveProblemGAMS("data/sos2a.gms", true);
        std::cout << "Finished test to solve problem sos2a with SOS2 constraints in GAMS syntax." << std::endl;
        break;
    case 10:
        std::cout << "Starting test to solve problem sos3 with SOS1 and SOS2 constraints in GAMS syntax:" << std::endl;
        passed = SolveProblemGAMS("data/sos3.gms", true);
        std::cout << "Finished test to solve problem sos3 with SOS1 and SOS2 constraints in GAMS syntax." << std::endl;
        break;
    case 11:
        std::cout << "Starting test to solve problem meanvarxsc with semi continuous variables in GAMS syntax:"
                  << std::endl;
        passed = SolveProblemGAMS("data/meanvarxsc.gms");
        std::cout << "Finished test to solve problem meanvarxsc with semi continuous variables in GAMS syntax."
                  << std::endl;
        break;
    case 12:
        std::cout << "Starting test to solve tls2 with MINLPLib starting point p1 and verify primal solution callback:"
                  << std::endl;
        passed = SolveProblemWithStartingPointGAMS("data/tls2_sp.gms");
        std::cout << "Finished test to solve tls2 with MINLPLib starting point p1 and verify primal solution callback."
                  << std::endl;
        break;
    case 13:
        std::cout << "Starting test for constraint classes with fixed variables in GAMS syntax:" << std::endl;
        passed = TestConstraintClassesForFixedVariablesGAMS("data/fixedvars.gms");
        std::cout << "Finished test for constraint classes with fixed variables in GAMS syntax." << std::endl;
        break;
    case 14:
        std::cout << "Starting test of the GAMS functions given by other expressions:" << std::endl;
        passed = TestGamsFunctions("data/gamsfunctions.gms");
        std::cout << "Finished test of the GAMS functions given by other expressions." << std::endl;
        break;
    case 15:
        std::cout << "Starting test of the GAMS functions min and max:" << std::endl;
        passed = SolveMinimumAndMaximumProblem("data/minmax.gms");
        std::cout << "Finished test of the GAMS functions min and max." << std::endl;
        break;
    case 16:
        std::cout << "Starting test of an infeasible dual problem after a solution limit update:" << std::endl;
        passed = SolveProblemWithInfeasibleDualProblemAfterSolutionLimitGAMS("data/rsyn0805m_sp.gms");
        std::cout << "Finished test of an infeasible dual problem after a solution limit update." << std::endl;
        break;
    case 17:
        std::cout << "Testing GAMS NLP licence failures and fallback without relying on local licences.\n";
        passed = TestGAMSNLPLicenseFailures();
        break;
    case 18:
        std::cout << "Starting test to solve a constrained nonlinear system (CNS) in GAMS syntax:" << std::endl;
        passed = SolveConstrainedNonlinearSystem("data/cns.gms");
        std::cout << "Finished test to solve a constrained nonlinear system (CNS) in GAMS syntax." << std::endl;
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
