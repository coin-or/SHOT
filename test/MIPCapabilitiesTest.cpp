/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "../src/Solver.h"
#include "../src/DualSolver.h"
#include "../src/Results.h"
#include "../src/MIPSolver/MIPSolverCapabilities.h"
#include "../src/Model/Problem.h"
#include "../src/Tasks/TaskCreateMIPProblem.h"
#include "TestSolverCommon.h"

#ifdef HAS_CBC
#include "../src/MIPSolver/MIPSolverCbc.h"
#endif
#ifdef HAS_CPLEX
#include "../src/MIPSolver/MIPSolverCplex.h"
#endif
#ifdef HAS_GUROBI
#include "../src/MIPSolver/MIPSolverGurobi.h"
#endif
#ifdef HAS_HIGHS
#include "../src/MIPSolver/MIPSolverHighs.h"
#endif
#ifdef HAS_SCIP
#include "../src/MIPSolver/MIPSolverSCIP.h"
#endif

#include <cmath>
#include <cstdio>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

using namespace SHOT;

namespace
{
void configure(Solver& solver, ES_MIPSolver backend)
{
    solver.updateSetting("Dual.MIP.Solver", static_cast<int>(backend));
    solver.updateSetting("Dual.MIP.NumberOfThreads", 1);
    solver.updateSetting("Primal.FixedInteger.Use", false);
    solver.updateSetting("Primal.PolishSolution.NumberOfPoints", 0);
    solver.updateSetting("Presolve.FeasibilityBased.Use", false);
    solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    solver.updateSetting("Termination.TimeLimit", 10.0);
}

ProblemPtr makeLinearProblem(EnvironmentPtr env, E_VariableType type = E_VariableType::Real, double semiBound = 0.0,
    bool negative = false, bool forceNonzero = false)
{
    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", type, negative ? -5.0 : 0.0, negative ? 0.0 : 5.0, semiBound);
    problem->add(x);
    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(negative ? -1.0 : 1.0, x));
    problem->add(objective);

    if(forceNonzero)
    {
        auto constraint = std::make_shared<LinearConstraint>(
            "nonzero", negative ? SHOT_DBL_MIN : 1.0, negative ? -1.0 : SHOT_DBL_MAX);
        constraint->add(std::make_shared<LinearTerm>(1.0, x));
        problem->add(constraint);
    }

    problem->finalize();

    return problem;
}

bool lookupTest()
{
    for(auto backend : { ES_MIPSolver::Cbc, ES_MIPSolver::Cplex, ES_MIPSolver::Gurobi, ES_MIPSolver::Highs,
            ES_MIPSolver::SCIP, ES_MIPSolver::NotUsed })
    {
        auto caps = getMIPSolverCapabilities(backend);

        if(caps.has_value() != Solver::hasMIPSolver(backend))
            return false;

        if(!caps)
            continue;

        bool singleTree = backend == ES_MIPSolver::Cplex || backend == ES_MIPSolver::Gurobi;
        bool quadratic = singleTree || backend == ES_MIPSolver::SCIP;

        if(caps->convexQuadraticObjective != quadratic || caps->nonconvexQuadraticObjective != quadratic
            || caps->convexQuadraticConstraints != quadratic || caps->singleTree != singleTree
            || caps->nonconvexQuadraticConstraints != (backend == ES_MIPSolver::Gurobi || backend == ES_MIPSolver::SCIP)
            || caps->nonconvexObjectiveExcludesQuadraticConstraints != (backend == ES_MIPSolver::Cplex)
            || caps->SOS1 != (backend != ES_MIPSolver::Highs) || caps->SOS2 != (backend != ES_MIPSolver::Highs))
            return false;

        auto semi = backend == ES_MIPSolver::Highs || backend == ES_MIPSolver::Cplex || backend == ES_MIPSolver::SCIP
            ? E_SemiVariableSupport::NonnegativeInterval
            : E_SemiVariableSupport::SignedInterval;

        if(caps->semicontinuous != semi || caps->semiinteger != semi)
            return false;

        // Settings verification must use the selected backend's finite default without overriding user bounds.
        for(bool userBounds : { false, true })
        {
            Solver solver;
            applyTestMIPSolver(solver);
            configure(solver, backend);

            if(userBounds)
            {
                solver.updateSetting("Model.Variables.Continuous.MinimumLowerBound", -1e60);
                solver.updateSetting("Model.Variables.Continuous.MaximumUpperBound", 1e60);
            }

            if(!solver.setProblem(makeLinearProblem(solver.getEnvironment())))
                return false;

            double expectedBound = userBounds ? 1e60 : (backend == ES_MIPSolver::Cbc ? 1e50 : 1e20);

            if(caps->unboundedVariableBound != (backend == ES_MIPSolver::Cbc ? 1e50 : 1e20)
                || solver.getSetting<double>("Model.Variables.Continuous.MinimumLowerBound") != -expectedBound
                || solver.getSetting<double>("Model.Variables.Continuous.MaximumUpperBound") != expectedBound)
                return false;
        }
    }

    return !getMIPSolverCapabilities(static_cast<ES_MIPSolver>(-1));
}

bool validationTest()
{
    Solver solver;
    applyTestMIPSolver(solver);
    auto problem = makeLinearProblem(solver.getEnvironment());
    MIPSolverCapabilities caps;

    if(getUnsupportedMIPFeature(caps, *problem))
        return false;

    problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::One, problem->allVariables));

    if(!getUnsupportedMIPFeature(caps, *problem))
        return false;

    caps.SOS1 = true;

    if(getUnsupportedMIPFeature(caps, *problem))
        return false;

    problem->specialOrderedSets.front()->type = E_SOSType::Two;

    if(!getUnsupportedMIPFeature(caps, *problem))
        return false;

    caps.SOS2 = true;

    if(getUnsupportedMIPFeature(caps, *problem))
        return false;

    for(auto type : { E_VariableType::Semicontinuous, E_VariableType::Semiinteger })
    {
        caps = { };
        problem = makeLinearProblem(solver.getEnvironment(), type, 2.5);

        if(!getUnsupportedMIPFeature(caps, *problem))
            return false;

        auto& support = type == E_VariableType::Semicontinuous ? caps.semicontinuous : caps.semiinteger;
        support = E_SemiVariableSupport::NonnegativeInterval;

        if(getUnsupportedMIPFeature(caps, *problem))
            return false;

        problem = makeLinearProblem(solver.getEnvironment(), type, -2.5, true);

        if(!getUnsupportedMIPFeature(caps, *problem))
            return false;

        support = E_SemiVariableSupport::SignedInterval;

        if(getUnsupportedMIPFeature(caps, *problem))
            return false;
    }

    return true;
}

bool sosTest()
{
    for(auto backend : Solver::getSupportedMIPSolvers())
    {
        for(auto type : { E_SOSType::One, E_SOSType::Two })
        {
            Solver solver;
            applyTestMIPSolver(solver);
            configure(solver, backend);
            auto problem = std::make_shared<Problem>(solver.getEnvironment());
            Variables variables;
            auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Maximize);

            for(int i = 0; i < 3; ++i)
            {
                auto variable = std::make_shared<Variable>("x" + std::to_string(i), E_VariableType::Real, 0.0, 2.0);
                variables.push_back(variable);
                problem->add(variable);
                objective->add(std::make_shared<LinearTerm>(i == 1 ? 1.0 : 3.0, variable));
            }

            problem->add(objective);
            problem->add(std::make_shared<SpecialOrderedSet>(type, variables, VectorDouble { 1.0, 2.0, 3.0 }));
            problem->finalize();
            bool accepted = solver.setProblem(problem);

            // SOS1 sets are replaced with binaries for a MIP solver without them, but SOS2 sets are not
            if(backend == ES_MIPSolver::Highs && type == E_SOSType::Two)
            {
                if(accepted)
                    return false;

                continue;
            }

            if(!accepted || solver.getEnvironment()->results->usedSolutionStrategy == E_SolutionStrategy::NLP
                || !solver.solveProblem() || !solver.hasPrimalSolution()
                || std::abs(solver.getPrimalBound() - (type == E_SOSType::One ? 6.0 : 8.0)) > 1e-6
                || std::abs(solver.getGlobalDualBound() - solver.getPrimalBound()) > 1e-6)
            {
                std::cout << "SOS model failed for backend " << static_cast<int>(backend) << '\n';

                return false;
            }
        }
    }

    return true;
}

bool semiTest()
{
    for(auto backend : Solver::getSupportedMIPSolvers())
    {
        for(auto type : { E_VariableType::Semicontinuous, E_VariableType::Semiinteger })
        {
            for(bool negative : { false, true })
            {
                for(bool forceNonzero : { false, true })
                {
                    Solver solver;
                    applyTestMIPSolver(solver);
                    configure(solver, backend);
                    auto problem = makeLinearProblem(
                        solver.getEnvironment(), type, negative ? -2.5 : 2.5, negative, forceNonzero);
                    bool accepted = solver.setProblem(problem);

                    if(negative
                        && (backend == ES_MIPSolver::Highs || backend == ES_MIPSolver::Cplex
                            || backend == ES_MIPSolver::SCIP))
                    {
                        if(accepted)
                            return false;

                        continue;
                    }

                    double expected = !forceNonzero ? 0.0 : (type == E_VariableType::Semiinteger ? 3.0 : 2.5);

                    if(!accepted || !solver.solveProblem() || !solver.hasPrimalSolution()
                        || std::abs(solver.getPrimalBound() - expected) > 1e-6
                        || std::abs(solver.getGlobalDualBound() - expected) > 1e-6)
                    {
                        std::cout << "Semi-variable model failed for backend " << static_cast<int>(backend)
                                  << ", negative " << negative << ", nonzero " << forceNonzero << ", accepted "
                                  << accepted << ", bound " << solver.getPrimalBound() << '\n';

                        return false;
                    }
                }
            }
        }
    }

    return true;
}

bool freeVariableParsingTest()
{
    for(auto backend : Solver::getSupportedMIPSolvers())
    {
        if(!getMIPSolverCapabilities(backend)->convexQuadraticConstraints)
            continue;

        Solver solver;
        applyTestMIPSolver(solver);
        configure(solver, backend);
        solver.updateSetting("Presolve.FeasibilityBased.Use", true);

        // Early compatibility checks must not replace the reader's missing-bound defaults with solver infinity
        // thresholds. Propagating those thresholds through a linear row can create huge finite bounds in the QCP.
        if(!solver.setProblem("data/instances/ampl_mp/ellipse_min_rot.osil") || !solver.solveProblem()
            || !solver.hasPrimalSolution() || std::abs(solver.getPrimalBound() + 4.0909618) > 1e-5
            || std::abs(solver.getGlobalDualBound() + 4.0909618) > 1e-5)
            return false;
    }

    return true;
}

#if defined(HAS_HIGHS)
using TrackingBackend = MIPSolverHighs;
constexpr auto trackingSolver = ES_MIPSolver::Highs;
#elif defined(HAS_CBC)
using TrackingBackend = MIPSolverCbc;
constexpr auto trackingSolver = ES_MIPSolver::Cbc;
#elif defined(HAS_CPLEX)
using TrackingBackend = MIPSolverCplex;
constexpr auto trackingSolver = ES_MIPSolver::Cplex;
#else
using TrackingBackend = MIPSolverGurobi;
constexpr auto trackingSolver = ES_MIPSolver::Gurobi;
#endif

class TrackingMIPSolver : public TrackingBackend
{
public:
    using TrackingBackend::TrackingBackend;
    bool failVariable = false;
    bool failFinalization = false;
    int finalizations = 0;
    int settingsInitializations = 0;

    bool addVariable(std::string name, E_VariableType type, double lower, double upper, double semiBound) override
    {
        return !failVariable && TrackingBackend::addVariable(name, type, lower, upper, semiBound);
    }

    bool finalizeProblem() override
    {
        ++finalizations;

        return !failFinalization && TrackingBackend::finalizeProblem();
    }

    void initializeSolverSettings() override
    {
        ++settingsInitializations;
        TrackingBackend::initializeSolverSettings();
    }
};

bool constructionTest()
{
    for(int failure : { 0, 1, 2 })
    {
        Solver solver;
        applyTestMIPSolver(solver);
        configure(solver, trackingSolver);
        auto env = solver.getEnvironment();
        auto problem = makeLinearProblem(env);
        env->problem = problem;
        env->reformulatedProblem = problem;
        auto backend = std::make_shared<TrackingMIPSolver>(env);

        if(!backend->initializeProblem())
            return false;

        backend->failVariable = failure == 1;
        backend->failFinalization = failure == 2;
        bool threw = false;

        try
        {
            TaskCreateMIPProblem(env, backend, problem, TrackingBackend::capabilities).run();
        }
        catch(const Exception&)
        {
            threw = true;
        }

        if(threw != (failure != 0) || backend->finalizations != (failure == 1 ? 0 : 1)
            || backend->settingsInitializations != (failure == 0 ? 1 : 0))
            return false;
    }

    return true;
}

bool fallbackTest()
{
    for(auto unavailable :
        { ES_MIPSolver::Cplex, ES_MIPSolver::Gurobi, ES_MIPSolver::Cbc, ES_MIPSolver::Highs, ES_MIPSolver::SCIP })
    {
        if(Solver::hasMIPSolver(unavailable))
            continue;

        for(bool fromFile : { false, true })
        {
            Solver solver;
            applyTestMIPSolver(solver);
            configure(solver, unavailable);
            solver.updateSetting("Dual.TreeStrategy", static_cast<int>(ES_TreeStrategy::SingleTree));
            solver.updateSetting("Model.Reformulation.Quadratics.Strategy",
                static_cast<int>(ES_QuadraticProblemStrategy::NonconvexQuadraticallyConstrained));
            bool checkedBeforeReformulation = false;
            bool compatibleBeforeReformulation = false;
            solver.registerCallback<BoundTighteningContext>(
                [&](BoundTighteningContext&)
                {
                    checkedBeforeReformulation = true;
                    auto effective = static_cast<ES_MIPSolver>(solver.getSetting<int>("Dual.MIP.Solver"));
                    auto caps = getMIPSolverCapabilities(effective);
                    compatibleBeforeReformulation = caps.has_value()
                        && (caps->singleTree
                            || solver.getSetting<int>("Dual.TreeStrategy")
                                == static_cast<int>(ES_TreeStrategy::MultiTree))
                        && (caps->convexQuadraticObjective
                            || solver.getSetting<int>("Model.Reformulation.Quadratics.Strategy")
                                == static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));
                });
            bool accepted = fromFile
                ? solver.setProblem("data/ex4.osil")
                : solver.setProblem(makeLinearProblem(solver.getEnvironment(), E_VariableType::Integer));
            auto effective = static_cast<ES_MIPSolver>(solver.getSetting<int>("Dual.MIP.Solver"));

            if(!accepted || !checkedBeforeReformulation || !compatibleBeforeReformulation
                || !Solver::hasMIPSolver(effective) || effective == unavailable)
                return false;

            auto caps = getMIPSolverCapabilities(effective).value();

            if(!caps.singleTree
                && solver.getSetting<int>("Dual.TreeStrategy") != static_cast<int>(ES_TreeStrategy::MultiTree))
                return false;

            if(!caps.convexQuadraticObjective)
            {
                if(solver.getSetting<int>("Model.Reformulation.Quadratics.Strategy")
                        != static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear)
                    || solver.getReformulatedProblem()->properties.numberOfQuadraticConstraints != 0)
                    return false;
            }
        }
    }

    return true;
}

using MIPSolverInterfaces
    = std::vector<std::pair<std::string, std::function<std::shared_ptr<MIPSolverBase>(EnvironmentPtr)>>>;

// All MIP solver interfaces, and the LP solvers of those that have one
MIPSolverInterfaces getInterfaces()
{
    MIPSolverInterfaces backends;

#ifdef HAS_CBC
    backends.emplace_back("Cbc", [](EnvironmentPtr env) { return (std::make_shared<MIPSolverCbc>(env)); });
    backends.emplace_back("Cbc LP solver",
        [](EnvironmentPtr env)
        {
            auto solver = std::make_shared<MIPSolverCbc>(env);
            solver->solveLPsWithLPSolver = true;
            return (solver);
        });
#endif
#ifdef HAS_CPLEX
    backends.emplace_back("Cplex", [](EnvironmentPtr env) { return (std::make_shared<MIPSolverCplex>(env)); });
#endif
#ifdef HAS_GUROBI
    backends.emplace_back("Gurobi", [](EnvironmentPtr env) { return (std::make_shared<MIPSolverGurobi>(env)); });
#endif
#ifdef HAS_HIGHS
    backends.emplace_back("Highs", [](EnvironmentPtr env) { return (std::make_shared<MIPSolverHighs>(env)); });
#endif
#ifdef HAS_SCIP
    backends.emplace_back("SCIP", [](EnvironmentPtr env) { return (std::make_shared<MIPSolverSCIP>(env)); });
    backends.emplace_back("SCIP LP solver",
        [](EnvironmentPtr env)
        {
            auto solver = std::make_shared<MIPSolverSCIP>(env);
            solver->solveLPsWithLPSolver = true;
            return (solver);
        });
#endif

    return (backends);
}

// An auxiliary instance, e.g., for bound tightening, solves an LP problem with several objective functions, which are
// replaced without rebuilding the problem, before SHOT has a problem, a reformulated problem or a main dual MIP solver.
// The solve must not change the state of the main solution process.
bool auxiliaryObjectiveReplacementTest()
{
    auto backends = getInterfaces();

    struct Objective
    {
        std::string name;
        std::vector<PairIndexValue> terms;
        bool isMinimize;
        double constant;
        double expectedValue;
    };

    // x, y in [0, 4] and z in [-1, 3] with x + y <= 5, y - x <= 1 and z - x <= 0. Each objective function after the
    // first one omits variables of the previous one, whose coefficients must then be zero.
    std::vector<Objective> objectives = {
        { "max x + 2y + 10", { { 0, 1.0 }, { 1, 2.0 } }, false, 10.0, 18.0 },
        { "min z", { { 2, 1.0 } }, true, 0.0, -1.0 },
        { "max y", { { 1, 1.0 } }, false, 0.0, 3.0 },
        { "max z", { { 2, 1.0 } }, false, 0.0, 3.0 },
        { "min y - x - 3", { { 1, 1.0 }, { 0, -1.0 } }, true, -3.0, -7.0 },
        { "min x, as two terms", { { 0, 0.5 }, { 0, 0.5 } }, true, 0.0, 0.0 },
    };

    bool passed = true;

    for(auto& backend : backends)
    {
        const std::string& name = backend.first;
        auto& create = backend.second;

        Solver solver;
        applyTestMIPSolver(solver);
        solver.updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        auto env = solver.getEnvironment();

        auto mip = create(env);
        auto interface = std::dynamic_pointer_cast<IMIPSolver>(mip);

        bool built = interface->initializeProblem() && interface->addVariable("x", E_VariableType::Real, 0.0, 4.0, 0.0)
            && interface->addVariable("y", E_VariableType::Real, 0.0, 4.0, 0.0)
            && interface->addVariable("z", E_VariableType::Real, -1.0, 3.0, 0.0) && interface->initializeObjective()
            && interface->addLinearTermToObjective(1.0, 0) && interface->finalizeObjective(true);

        auto addRow = [&](std::vector<PairIndexValue> terms, double upperBound, const std::string& rowName)
        {
            bool isAdded = interface->initializeConstraint();

            for(auto& T : terms)
                isAdded = isAdded && interface->addLinearTermToConstraint(T.value, T.index);

            return (isAdded && interface->finalizeConstraint(rowName, SHOT_DBL_MIN, upperBound));
        };

        built = built && addRow({ { 0, 1.0 }, { 1, 1.0 } }, 5.0, "r1") && addRow({ { 1, 1.0 }, { 0, -1.0 } }, 1.0, "r2")
            && addRow({ { 2, 1.0 }, { 0, -1.0 } }, 0.0, "r3") && interface->finalizeProblem();

        if(!built)
        {
            std::cout << name << ": the problem could not be built.\n";
            passed = false;
            continue;
        }

        // As the main solution process, the caller sets the limits, e.g., Cbc stops at its first solution otherwise
        interface->initializeSolverSettings();
        interface->setSolutionLimit(2100000000);
        interface->setTimeLimit(10.0);

        if(mip->isMainDualMIPSolver())
        {
            std::cout << name << ": the instance is the main dual MIP solver.\n";
            passed = false;
        }

        // The objective function of the construction, min x
        auto check = [&](const std::string& objectiveName, double expectedValue)
        {
            auto status = interface->solveProblem();
            double value = interface->getObjectiveValue();
            double dualValue = interface->getDualObjectiveValue();

            std::cout << name << ", " << objectiveName << ": status " << static_cast<int>(status) << ", objective "
                      << value << ", dual bound " << dualValue << "\n";

            if(status != E_ProblemSolutionStatus::Optimal || std::abs(value - expectedValue) > 1e-6
                || std::abs(dualValue - expectedValue) > 1e-6)
            {
                std::cout << "  FAILED: expected an optimal objective value of " << expectedValue << ".\n";
                passed = false;
            }
        };

        check("min x", 0.0);

        for(auto& O : objectives)
        {
            if(!interface->replaceLinearObjective(O.terms, O.isMinimize, O.constant))
            {
                std::cout << name << ", " << O.name << ": the objective function could not be replaced.\n";
                passed = false;
                continue;
            }

            check(O.name, O.expectedValue);

            // At the optimum x = 2, y = 3 of max x + 2y, (1, 2) = 1.5 * (1, 1) + 0.5 * (-1, 1) with the rows x + y <= 5
            // and y - x <= 1. The signs of the dual values of a maximization problem differ between the solvers.
            if(O.name == "max x + 2y + 10" && name != "SCIP")
            {
                auto duals = interface->getConstraintDualSolution();

                if(duals.size() != 3 || std::abs(std::abs(duals[0]) - 1.5) > 1e-6
                    || std::abs(std::abs(duals[1]) - 0.5) > 1e-6 || std::abs(duals[2]) > 1e-6)
                {
                    std::cout << "  FAILED: expected the dual values 1.5, 0.5 and 0 in absolute value.\n";
                    passed = false;
                }
            }

            // Solving again from scratch with the dual simplex gives the same solution and dual values, and is an
            // error for the solvers without it
            if(O.name == "max x + 2y + 10")
            {
                bool hasDualSimplex
                    = (name == "Cbc LP solver" || name == "Gurobi" || name == "Highs" || name == "SCIP LP solver");
                auto status = interface->solveLPProblemWithDualSimplex();
                auto duals = interface->getConstraintDualSolution();

                std::cout << name << ", " << O.name << " with the dual simplex: status " << static_cast<int>(status)
                          << "\n";

                if(hasDualSimplex
                    && (status != E_ProblemSolutionStatus::Optimal
                        || std::abs(interface->getObjectiveValue() - O.expectedValue) > 1e-6 || duals.size() != 3
                        || std::abs(std::abs(duals[0]) - 1.5) > 1e-6 || std::abs(std::abs(duals[1]) - 0.5) > 1e-6
                        || std::abs(duals[2]) > 1e-6))
                {
                    std::cout << "  FAILED: expected the same solution and dual values as before.\n";
                    passed = false;
                }
                else if(!hasDualSimplex && status != E_ProblemSolutionStatus::Error)
                {
                    std::cout << "  FAILED: expected an error from a solver without the dual simplex solve.\n";
                    passed = false;
                }
            }
        }

        // A changed bound, x <= 1, and a row added after the solves, y <= 1.5, are used in the next solves
        interface->updateVariableBound(0, 0.0, 1.0);
        interface->replaceLinearObjective({ { 1, 1.0 } }, false, 0.0);
        check("max y with x <= 1", 2.0);

        // A row added after the problem is finalized, as a cut: y - 1.5 <= 0
        std::map<int, double> cut = { { 1, 1.0 } };

        if(interface->addLinearConstraint(cut, -1.5, "r4") < 0)
        {
            std::cout << name << ": the row could not be added.\n";
            passed = false;
        }

        check("max y with y <= 1.5", 1.5);

        // The state of the main solution process is unchanged
        if(env->results->getNumberOfIterations() != 0 || env->dualSolver->MIPSolver != nullptr
            || env->reformulatedProblem != nullptr
            || !env->settings->getSetting<bool>("Primal.Tolerance.TrustLinearConstraintValues"))
        {
            std::cout << name << ": the state of the main solution process was changed.\n";
            passed = false;
        }
    }

    return passed;
}

// A linear constraint with two finite sides has one dual value also in a solver where it is added as two constraints
bool twoSidedConstraintDualsTest()
{
    bool passed = true;

    for(auto& [name, create] : getInterfaces())
    {
        // Has no dual values without its LP solver
        if(name == "SCIP")
            continue;

        Solver solver;
        applyTestMIPSolver(solver);
        solver.updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto mip = create(solver.getEnvironment());
        auto interface = std::dynamic_pointer_cast<IMIPSolver>(mip);

        auto addRow = [&](double coefficient, double lowerBound, double upperBound, const std::string& rowName)
        {
            return (interface->initializeConstraint() && interface->addLinearTermToConstraint(1.0, 0)
                && interface->addLinearTermToConstraint(coefficient, 1)
                && interface->finalizeConstraint(rowName, lowerBound, upperBound));
        };

        // 1 <= x + y <= 5, -2 <= x - y <= 3 and x + 2y <= 100 with x, y in [-10, 10]
        bool isBuilt = interface->initializeProblem()
            && interface->addVariable("x", E_VariableType::Real, -10.0, 10.0, 0.0)
            && interface->addVariable("y", E_VariableType::Real, -10.0, 10.0, 0.0) && interface->initializeObjective()
            && interface->addLinearTermToObjective(1.0, 0) && interface->finalizeObjective(true)
            && addRow(1.0, 1.0, 5.0, "r1") && addRow(-1.0, -2.0, 3.0, "r2") && addRow(2.0, SHOT_DBL_MIN, 100.0, "r3")
            && interface->finalizeProblem();

        if(!isBuilt)
        {
            std::cout << name << ": the problem could not be built.\n";
            passed = false;
            continue;
        }

        interface->initializeSolverSettings();
        interface->setSolutionLimit(2100000000);
        interface->setTimeLimit(10.0);

        // 3x + y = 2(x + y) + (x - y), so its largest value is 13 at the upper sides, and its smallest one 0 at the
        // lower sides
        for(bool isMinimize : { false, true })
        {
            interface->replaceLinearObjective({ { 0, 3.0 }, { 1, 1.0 } }, isMinimize, 0.0);

            auto status = interface->solveProblem();
            double value = interface->getObjectiveValue();
            auto duals = interface->getConstraintDualSolution();

            if(status != E_ProblemSolutionStatus::Optimal || std::abs(value - (isMinimize ? 0.0 : 13.0)) > 1e-6
                || duals.size() != 3 || std::abs(std::abs(duals[0]) - 2.0) > 1e-6
                || std::abs(std::abs(duals[1]) - 1.0) > 1e-6 || std::abs(duals[2]) > 1e-6)
            {
                std::cout << name << ", " << (isMinimize ? "min" : "max") << ": the objective value is " << value
                          << " with " << duals.size() << " dual values.\n  FAILED: expected the dual values 2, 1 and 0 "
                          << "in absolute value.\n";
                passed = false;
            }
        }
    }

    return passed;
}

// No time limit replaces an earlier short one
bool removedTimeLimitTest()
{
    bool passed = true;

    for(auto& [name, create] : getInterfaces())
    {
        Solver solver;
        applyTestMIPSolver(solver);
        solver.updateSetting("Dual.MIP.NumberOfThreads", 1);
        solver.updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto mip = create(solver.getEnvironment());
        auto interface = std::dynamic_pointer_cast<IMIPSolver>(mip);

        // Equality constraints with many different coefficients, which need branching
        constexpr int numberOfVariables = 24;
        bool isBuilt = interface->initializeProblem();

        for(int i = 0; i < numberOfVariables; i++)
            isBuilt = isBuilt && interface->addVariable("b" + std::to_string(i), E_VariableType::Binary, 0.0, 1.0, 0.0);

        isBuilt = isBuilt && interface->initializeObjective();

        for(int i = 0; i < numberOfVariables; i++)
            isBuilt = isBuilt && interface->addLinearTermToObjective(1.0 + (i * 7) % 5, i);

        isBuilt = isBuilt && interface->finalizeObjective(true);

        for(int j = 0; j < 2; j++)
        {
            isBuilt = isBuilt && interface->initializeConstraint();
            double sum = 0.0;

            // The sum of the coefficients of every other variable, so that there is a solution
            for(int i = 0; i < numberOfVariables; i++)
            {
                double coefficient = 1.0 + ((i + 3) * (i + 11) * (37 + 24 * j)) % 97;
                sum += (i % 2 == 0) ? coefficient : 0.0;
                isBuilt = isBuilt && interface->addLinearTermToConstraint(coefficient, i);
            }

            isBuilt = isBuilt && interface->finalizeConstraint("r" + std::to_string(j), sum, sum);
        }

        if(!isBuilt || !interface->finalizeProblem())
        {
            std::cout << name << ": the problem could not be built.\n";
            passed = false;
            continue;
        }

        interface->initializeSolverSettings();
        interface->setSolutionLimit(2100000000);
        interface->setTimeLimit(-1.0);
        interface->setTimeLimit(SHOT_DBL_MAX);

        auto status = interface->solveProblem();

        if(status != E_ProblemSolutionStatus::Optimal)
        {
            std::cout << name << ": the status is " << static_cast<int>(status)
                      << ".\n  FAILED: expected an optimal solution without a time limit.\n";
            passed = false;
        }
    }

    return passed;
}
} // namespace

int MIPCapabilitiesTest(int argc, char* argv[])
{
    int choice = 0;

    if(argc < 2 || std::sscanf(argv[1], "%d", &choice) != 1)
        return -1;

    bool passed = false;

    switch(choice)
    {
    case 1:
        passed = lookupTest() && validationTest();
        break;
    case 2:
        passed = sosTest();
        break;
    case 3:
        passed = semiTest();
        break;
    case 4:
        passed = constructionTest();
        break;
    case 5:
        passed = fallbackTest();
        break;
    case 6:
        passed = freeVariableParsingTest();
        break;
    case 7:
        passed = auxiliaryObjectiveReplacementTest();
        break;
    case 8:
        passed = twoSidedConstraintDualsTest();
        break;
    case 9:
        passed = removedTimeLimitTest();
        break;
    }

    return passed ? 0 : -1;
}
