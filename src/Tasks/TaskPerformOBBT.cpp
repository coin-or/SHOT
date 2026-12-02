/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPerformOBBT.h"

#include "../Output.h"
#include "../Settings.h"
#include "../TaskHandler.h"
#include "../Timing.h"

#include "../MIPSolver/IMIPSolver.h"
#include "../Model/Problem.h"

#ifdef HAS_CPLEX
#include "../MIPSolver/MIPSolverCplex.h"
#endif

#ifdef HAS_GUROBI
#include "../MIPSolver/MIPSolverGurobi.h"
#endif

#ifdef HAS_CBC
#include "../MIPSolver/MIPSolverCbc.h"
#endif

#ifdef HAS_HIGHS
#include "../MIPSolver/MIPSolverHighs.h"
#endif

#ifdef HAS_SCIP
#include "../MIPSolver/MIPSolverSCIP.h"
#endif

#include <algorithm>
#include <cmath>
#include <map>
#include <optional>
#include <vector>

namespace SHOT
{

namespace
{
    // Bounds at least this large are treated as missing, both in the relaxation and when counting newly finite bounds
    constexpr double infiniteBound = 1e10;

    // The envelopes are only built from bounds up to this size. Larger bounds, e.g., those derived by dividing by a
    // small lower bound of another variable, give envelope rows that LP solvers cannot solve accurately.
    constexpr double maximumEnvelopeBound = 1e6;

    // Envelope rows with a larger ratio between their coefficients are left out, and terms whose contribution is at
    // most this over the bounds of their variable are moved to the right-hand side. Both keep the relaxation valid.
    constexpr double maximumCoefficientRatio = 1e6;
    constexpr double minimumTermContribution = 1e-6;

    bool isFinite(double value) { return (value > SHOT_DBL_MIN && value < SHOT_DBL_MAX); }

    // An artificial bound is not a bound of the problem, and a semi-variable can also be zero, so its relaxation is
    // the interval hull including zero
    double getRelaxationLowerBound(const VariablePtr& variable)
    {
        double bound = variable->lowerBound;

        if(variable->properties.type == E_VariableType::Semicontinuous
            || variable->properties.type == E_VariableType::Semiinteger)
            bound = std::min(bound, 0.0);

        return (bound <= -infiniteBound || variable->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : bound);
    }

    double getRelaxationUpperBound(const VariablePtr& variable)
    {
        double bound = variable->upperBound;

        if(variable->properties.type == E_VariableType::Semicontinuous
            || variable->properties.type == E_VariableType::Semiinteger)
            bound = std::max(bound, 0.0);

        return (bound >= infiniteBound || variable->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : bound);
    }

    MIPSolverPtr createMIPSolver(EnvironmentPtr env)
    {
        // The MIP solver has been changed to an available one before bound tightening
        switch(static_cast<ES_MIPSolver>(env->settings->getSetting<int>("Dual.MIP.Solver")))
        {
#ifdef HAS_CPLEX
        case ES_MIPSolver::Cplex:
            return (std::make_shared<MIPSolverCplex>(env));
#endif
#ifdef HAS_GUROBI
        case ES_MIPSolver::Gurobi:
            return (std::make_shared<MIPSolverGurobi>(env));
#endif
#ifdef HAS_CBC
        case ES_MIPSolver::Cbc:
            return (std::make_shared<MIPSolverCbc>(env));
#endif
#ifdef HAS_HIGHS
        case ES_MIPSolver::Highs:
            return (std::make_shared<MIPSolverHighs>(env));
#endif
#ifdef HAS_SCIP
        case ES_MIPSolver::SCIP:
        {
            // SCIP itself gives no reliable dual values, which the bounds are computed from
            auto solver = std::make_shared<MIPSolverSCIP>(env);
            solver->solveLPsWithLPSolver = true;
            return (solver);
        }
#endif
        default:
            return (nullptr);
        }
    }

    // The LP relaxation: the variables of the problem, with the same indexes, then one variable for each product of
    // variables in the quadratic terms, shared between the constraints, with its envelope rows. The rows are collected
    // first, since the MIP solver gets the variables before the constraints.
    class Relaxation
    {
    public:
        struct Column
        {
            std::string name;
            double lowerBound;
            double upperBound;
        };

        struct Row
        {
            std::string name;
            std::vector<PairIndexValue> terms;
            double lowerBound;
            double upperBound;
        };

        explicit Relaxation(const ProblemPtr& problem)
        {
            for(auto& V : problem->allVariables)
                columns.push_back({ "x_" + V->name, getRelaxationLowerBound(V), getRelaxationUpperBound(V) });
        }

        // Adds lowerBound <= terms + constant <= upperBound
        void addRow(
            const std::string& name, std::vector<PairIndexValue> terms, double constant, double lower, double upper)
        {
            rows.push_back({ name, std::move(terms), isFinite(lower) ? lower - constant : SHOT_DBL_MIN,
                isFinite(upper) ? upper - constant : SHOT_DBL_MAX });
        }

        // The column of x*y or x^2
        int getProductColumn(const VariablePtr& first, const VariablePtr& second)
        {
            std::pair<int, int> key = std::minmax(first->getIndex(), second->getIndex());

            if(auto found = productColumns.find(key); found != productColumns.end())
                return (found->second);

            int x = key.first;
            int y = key.second;
            double xL = getEnvelopeBound(columns[x].lowerBound);
            double xU = getEnvelopeBound(columns[x].upperBound);
            double yL = getEnvelopeBound(columns[y].lowerBound);
            double yU = getEnvelopeBound(columns[y].upperBound);

            int z = static_cast<int>(columns.size());
            std::string name = "z_" + std::to_string(x) + "_" + std::to_string(y);

            if(x == y)
            {
                // x^2 is nonnegative and at most the larger square of the bounds
                double upper = (isFinite(xL) && isFinite(xU)) ? std::max(xL * xL, xU * xU) : SHOT_DBL_MAX;
                columns.push_back({ name, 0.0, upper });

                // The tangents at the bounds and the midpoint underestimate x^2: z >= 2a*x - a^2
                std::vector<double> points;

                if(isFinite(xL))
                    points.push_back(xL);

                if(isFinite(xU))
                    points.push_back(xU);

                if(isFinite(xL) && isFinite(xU))
                    points.push_back(0.5 * (xL + xU));

                // The rows need unique names, e.g., for Cbc
                for(size_t k = 0; k < points.size(); k++)
                {
                    double a = points[k];

                    if(a != 0.0)
                    {
                        addEnvelopeRow(
                            name + "_t" + std::to_string(k), { { z, 1.0 }, { x, -2.0 * a } }, -a * a, SHOT_DBL_MAX);
                    }
                }

                // The secant overestimates x^2 over a finite domain: z <= (xL + xU)*x - xL*xU
                if(isFinite(xL) && isFinite(xU))
                    addEnvelopeRow(name + "_s", { { z, 1.0 }, { x, -(xL + xU) } }, SHOT_DBL_MIN, -xL * xU);
            }
            else
            {
                double lower = SHOT_DBL_MIN;
                double upper = SHOT_DBL_MAX;

                if(isFinite(xL) && isFinite(xU) && isFinite(yL) && isFinite(yU))
                {
                    auto products = { xL * yL, xL * yU, xU * yL, xU * yU };
                    lower = std::min(products);
                    upper = std::max(products);
                }

                columns.push_back({ name, lower, upper });

                // The McCormick envelope: z >= xL*y + yL*x - xL*yL, z >= xU*y + yU*x - xU*yU,
                // z <= xU*y + yL*x - xU*yL and z <= xL*y + yU*x - xL*yU
                if(isFinite(xL) && isFinite(yL))
                    addEnvelopeRow(name + "_u1", { { z, 1.0 }, { y, -xL }, { x, -yL } }, -xL * yL, SHOT_DBL_MAX);

                if(isFinite(xU) && isFinite(yU))
                    addEnvelopeRow(name + "_u2", { { z, 1.0 }, { y, -xU }, { x, -yU } }, -xU * yU, SHOT_DBL_MAX);

                if(isFinite(xU) && isFinite(yL))
                    addEnvelopeRow(name + "_o1", { { z, 1.0 }, { y, -xU }, { x, -yL } }, SHOT_DBL_MIN, -xU * yL);

                if(isFinite(xL) && isFinite(yU))
                    addEnvelopeRow(name + "_o2", { { z, 1.0 }, { y, -xL }, { x, -yU } }, SHOT_DBL_MIN, -xL * yU);
            }

            productColumns.emplace(key, z);
            productFactors.emplace(z, key);
            return (z);
        }

        // Gives the relaxation to the MIP solver, with a zero objective function
        bool build(IMIPSolver& solver)
        {
            for(auto& C : columns)
            {
                if(!solver.addVariable(C.name, E_VariableType::Real, C.lowerBound, C.upperBound, 0.0))
                    return (false);
            }

            if(!solver.initializeObjective() || !solver.finalizeObjective(true))
                return (false);

            for(auto& R : rows)
            {
                if(!solver.initializeConstraint())
                    return (false);

                for(auto& T : R.terms)
                {
                    if(!solver.addLinearTermToConstraint(T.value, T.index))
                        return (false);
                }

                if(!solver.finalizeConstraint(R.name, R.lowerBound, R.upperBound))
                    return (false);
            }

            return (solver.finalizeProblem());
        }

        std::vector<Column> columns;
        std::vector<Row> rows;
        int numberOfEnvelopeRows = 0;
        int numberOfSkippedEnvelopeRows = 0;

        int getNumberOfProductColumns() const { return (static_cast<int>(productColumns.size())); }

        // A bound on the target column that holds for any dual values of the rows (Neumaier and Shcherbina), so that
        // it is valid also when the LP problem has not been solved accurately. The column bounds are valid bounds of
        // the problem, also those that the relaxation leaves out. The bound is computed with the dual values and their
        // negations, since the sign convention depends on the MIP solver.
        std::optional<double> getSafeBound(int target, bool isMinimize, const VectorDouble& duals,
            const VectorDouble& lowerBounds, const VectorDouble& upperBounds) const
        {
            if(duals.size() != rows.size())
                return (std::nullopt);

            std::optional<double> best;

            for(double sign : { 1.0, -1.0 })
            {
                VectorDouble reducedCosts(columns.size(), 0.0);
                reducedCosts[target] = 1.0;
                double bound = 0.0;
                double magnitude = 0.0;

                // A row whose side needed by the sign of its dual value is missing gets the dual value zero
                for(size_t i = 0; i < rows.size(); i++)
                {
                    double dual = sign * duals[i];

                    if(dual == 0.0 || !std::isfinite(dual))
                        continue;

                    double side = ((dual > 0.0) == isMinimize) ? rows[i].lowerBound : rows[i].upperBound;

                    if(!isFinite(side))
                        continue;

                    bound += dual * side;
                    magnitude += std::abs(dual * side);

                    for(auto& T : rows[i].terms)
                        reducedCosts[T.index] -= dual * T.value;
                }

                bool isValid = true;

                for(size_t j = 0; j < columns.size(); j++)
                {
                    double reducedCost = reducedCosts[j];

                    if(reducedCost == 0.0)
                        continue;

                    double columnBound = ((reducedCost > 0.0) == isMinimize) ? lowerBounds[j] : upperBounds[j];

                    if(!isFinite(columnBound))
                    {
                        isValid = false;
                        break;
                    }

                    bound += reducedCost * columnBound;
                    magnitude += std::abs(reducedCost * columnBound);
                }

                if(!isValid || !std::isfinite(bound))
                    continue;

                // The rounding errors of the sum are covered by an allowance
                bound += (isMinimize ? -1.0 : 1.0) * 1e-12 * magnitude;

                if(!best || (isMinimize ? bound > *best : bound < *best))
                    best = bound;
            }

            return (best);
        }

        // Valid bounds of the columns for the safe bounds: the current bounds of the variables, also those the
        // relaxation leaves out, and the bounds of the products over these
        void getValidColumnBounds(const ProblemPtr& problem, VectorDouble& lowerBounds, VectorDouble& upperBounds) const
        {
            lowerBounds.clear();
            upperBounds.clear();

            for(auto& V : problem->allVariables)
            {
                double lower = V->lowerBound;
                double upper = V->upperBound;

                if(V->properties.type == E_VariableType::Semicontinuous
                    || V->properties.type == E_VariableType::Semiinteger)
                {
                    lower = std::min(lower, 0.0);
                    upper = std::max(upper, 0.0);
                }

                lowerBounds.push_back(V->properties.hasArtificialLowerBound ? SHOT_DBL_MIN : lower);
                upperBounds.push_back(V->properties.hasArtificialUpperBound ? SHOT_DBL_MAX : upper);
            }

            for(size_t j = lowerBounds.size(); j < columns.size(); j++)
            {
                auto [x, y] = productFactors.at(static_cast<int>(j));
                double xL = lowerBounds[x];
                double xU = upperBounds[x];
                double yL = lowerBounds[y];
                double yU = upperBounds[y];
                double lower = (x == y) ? 0.0 : SHOT_DBL_MIN;
                double upper = SHOT_DBL_MAX;

                if(isFinite(xL) && isFinite(xU) && isFinite(yL) && isFinite(yU))
                {
                    auto products = { xL * yL, xL * yU, xU * yL, xU * yU };
                    lower = std::max(lower, std::min(products));
                    upper = std::max(products);
                }

                // The envelope bounds of the column are valid as well
                lowerBounds.push_back(std::max(lower, columns[j].lowerBound));
                upperBounds.push_back(std::min(upper, columns[j].upperBound));
            }
        }

    private:
        static double getEnvelopeBound(double bound)
        {
            if(bound < -maximumEnvelopeBound)
                return (SHOT_DBL_MIN);

            if(bound > maximumEnvelopeBound)
                return (SHOT_DBL_MAX);

            return (bound);
        }

        void addEnvelopeRow(const std::string& name, std::vector<PairIndexValue> terms, double lower, double upper)
        {
            // A term with a small contribution over the bounds of its variable is replaced by its extreme values
            std::vector<PairIndexValue> keptTerms;

            for(auto& T : terms)
            {
                if(T.value == 0.0)
                    continue;

                double columnLower = columns[T.index].lowerBound;
                double columnUpper = columns[T.index].upperBound;

                if(isFinite(columnLower) && isFinite(columnUpper)
                    && std::abs(T.value) * std::max(std::abs(columnLower), std::abs(columnUpper))
                        <= minimumTermContribution)
                {
                    if(isFinite(lower))
                        lower -= std::max(T.value * columnLower, T.value * columnUpper);

                    if(isFinite(upper))
                        upper -= std::min(T.value * columnLower, T.value * columnUpper);

                    continue;
                }

                keptTerms.push_back(T);
            }

            double largest = 0.0;
            double smallest = SHOT_DBL_MAX;

            for(auto& T : keptTerms)
            {
                largest = std::max(largest, std::abs(T.value));
                smallest = std::min(smallest, std::abs(T.value));
            }

            if(keptTerms.empty() || largest > maximumCoefficientRatio * smallest)
            {
                numberOfSkippedEnvelopeRows++;
                return;
            }

            rows.push_back({ name, std::move(keptTerms), lower, upper });
            numberOfEnvelopeRows++;
        }

        std::map<std::pair<int, int>, int> productColumns;
        std::map<int, std::pair<int, int>> productFactors;
    };
} // namespace

TaskPerformOBBT::TaskPerformOBBT(EnvironmentPtr envPtr, ProblemPtr source) : TaskBase(envPtr), sourceProblem(source) { }

TaskPerformOBBT::~TaskPerformOBBT() = default;

void TaskPerformOBBT::run()
{
    env->timing->startTimer("BoundTighteningOBBT");

    double startTime = env->timing->getElapsedTime("Total");
    double timeLimit = env->settings->getSetting<double>("Model.BoundTightening.OptimalityBased.TimeLimit");
    double solveTimeLimit = env->settings->getSetting<double>("Model.BoundTightening.OptimalityBased.SolveTimeLimit");
    double totalTimeLimit = env->settings->getSetting<double>("Termination.TimeLimit");
    int maxVariables = env->settings->getSetting<int>("Model.BoundTightening.OptimalityBased.MaxVariables");
    double minImprovementAbsolute
        = env->settings->getSetting<double>("Model.BoundTightening.OptimalityBased.MinImprovement.Absolute");
    double minImprovementRelative
        = env->settings->getSetting<double>("Model.BoundTightening.OptimalityBased.MinImprovement.Relative");
    auto variableSelection = static_cast<ES_OBBTVariableSelection>(
        env->settings->getSetting<int>("Model.BoundTightening.OptimalityBased.VariableSelection"));

    int numberOfLinearRows = 0;
    int numberOfQuadraticRows = 0;
    int numberOfSkippedRows = 0;
    int numberOfSolves = 0;
    int numberOfOptimalSolves = 0;
    int numberOfNewlyFiniteBounds = 0;
    int numberOfMissingSafeBounds = 0;
    std::string stopReason = "all variables done";

    Relaxation relaxation(sourceProblem);

    for(auto& C : sourceProblem->numericConstraints)
    {
        auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(C);

        if(!linearConstraint)
        {
            numberOfSkippedRows++;
            continue;
        }

        auto quadraticConstraint = std::dynamic_pointer_cast<QuadraticConstraint>(C);
        auto nonlinearConstraint = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        // A constraint with other nonlinear parts is left out, since leaving out only those parts is not a relaxation
        if(nonlinearConstraint
            && (nonlinearConstraint->properties.hasMonomialTerms || nonlinearConstraint->properties.hasSignomialTerms
                || nonlinearConstraint->properties.hasNonlinearExpression
                || nonlinearConstraint->properties.hasNonalgebraicPart))
        {
            numberOfSkippedRows++;
            continue;
        }

        std::vector<PairIndexValue> terms;

        for(auto& T : linearConstraint->linearTerms)
            terms.push_back({ T->variable->getIndex(), T->coefficient });

        bool hasQuadraticTerms = quadraticConstraint && !quadraticConstraint->quadraticTerms.empty();

        if(hasQuadraticTerms)
        {
            for(auto& T : quadraticConstraint->quadraticTerms)
                terms.push_back({ relaxation.getProductColumn(T->firstVariable, T->secondVariable), T->coefficient });
        }

        relaxation.addRow(C->name, std::move(terms), C->constant, C->valueLHS, C->valueRHS);

        if(hasQuadraticTerms)
            numberOfQuadraticRows++;
        else
            numberOfLinearRows++;
    }

    // The variables with a missing bound first, then those with the widest domains, with the index as tie-breaker
    std::vector<VariablePtr> targets;

    for(auto& V : (variableSelection == ES_OBBTVariableSelection::All) ? sourceProblem->allVariables
                                                                       : sourceProblem->nonlinearVariables)
    {
        if(V->properties.type == E_VariableType::Semicontinuous || V->properties.type == E_VariableType::Semiinteger
            || V->upperBound - V->lowerBound <= 0.0)
            continue;

        targets.push_back(V);
    }

    auto getPriority = [](const VariablePtr& V)
    {
        int missing = (V->lowerBound <= -infiniteBound ? 1 : 0) + (V->upperBound >= infiniteBound ? 1 : 0);
        return (std::make_pair(-missing, -(V->upperBound - V->lowerBound)));
    };

    std::stable_sort(targets.begin(), targets.end(),
        [&](const VariablePtr& first, const VariablePtr& second)
        {
            auto firstPriority = getPriority(first);
            auto secondPriority = getPriority(second);
            return (firstPriority != secondPriority ? firstPriority < secondPriority
                                                    : first->getIndex() < second->getIndex());
        });

    if(maxVariables > 0 && static_cast<int>(targets.size()) > maxVariables)
        targets.resize(maxVariables);

    auto solver = createMIPSolver(env);

    if(!solver || !solver->initializeProblem() || !relaxation.build(*solver))
    {
        env->output->outputWarning("  - Optimality-based bound tightening not performed, since its relaxation could "
                                   "not be created.");
        env->timing->stopTimer("BoundTighteningOBBT");
        return;
    }

    solver->initializeSolverSettings();
    solver->setSolutionLimit(2100000000);

    double constructionTime = env->timing->getElapsedTime("Total") - startTime;

    VectorDouble validLowerBounds;
    VectorDouble validUpperBounds;

    for(auto& V : targets)
    {
        for(bool isMinimize : { true, false })
        {
            double elapsed = env->timing->getElapsedTime("Total");
            double timeLeft = std::min(timeLimit - (elapsed - startTime), totalTimeLimit - elapsed);

            if(env->tasks->isTerminated())
            {
                stopReason = "terminated";
                break;
            }

            if(timeLeft <= 0.0)
            {
                stopReason = "time limit";
                break;
            }

            if(!solver->replaceLinearObjective({ { V->getIndex(), 1.0 } }, isMinimize))
            {
                stopReason = "objective not replaced";
                break;
            }

            solver->setTimeLimit(std::min(solveTimeLimit, timeLeft));
            auto status = solver->solveProblem();
            numberOfSolves++;

            // The status of a badly scaled LP problem is not reliable, so this does not show that the problem is
            // infeasible
            if(status == E_ProblemSolutionStatus::Infeasible)
            {
                isStoppedByInfeasibleLP = true;
                stopReason = "infeasible LP problem";
                break;
            }

            if(status != E_ProblemSolutionStatus::Optimal)
                continue;

            numberOfOptimalSolves++;

            // The objective value is only used where the safe bound is stronger, i.e., within the accuracy of the LP
            // solver, and the bound is relaxed outwards by a numerical allowance
            double value = solver->getObjectiveValue();

            if(!std::isfinite(value))
                continue;

            auto duals = solver->getConstraintDualSolution();

            // The bounds are only applied when they are safe, e.g., SCIP gives no dual values
            if(duals.empty())
            {
                stopReason = "no dual values from the MIP solver";
                break;
            }

            relaxation.getValidColumnBounds(sourceProblem, validLowerBounds, validUpperBounds);
            auto safeBound
                = relaxation.getSafeBound(V->getIndex(), isMinimize, duals, validLowerBounds, validUpperBounds);

            if(!safeBound)
            {
                numberOfMissingSafeBounds++;
                continue;
            }

            value = isMinimize ? std::min(value, *safeBound) : std::max(value, *safeBound);

            double allowance = 1e-6 * std::max(1.0, std::abs(value));
            double bound = isMinimize ? value - allowance : value + allowance;

            double width = V->upperBound - V->lowerBound;
            double minimumImprovement
                = std::max(minImprovementAbsolute, (width < infiniteBound) ? minImprovementRelative * width : 0.0);

            double current = isMinimize ? V->lowerBound : V->upperBound;
            bool isCurrentFinite = isMinimize ? current > -infiniteBound : current < infiniteBound;
            bool isImproved = isMinimize ? bound > current + minimumImprovement : bound < current - minimumImprovement;

            if(!isImproved)
                continue;

            // A bound beyond the other bound of the variable is not applied
            if((isMinimize && bound > V->upperBound + 1e-6 * std::max(1.0, std::abs(V->upperBound)))
                || (!isMinimize && bound < V->lowerBound - 1e-6 * std::max(1.0, std::abs(V->lowerBound))))
                continue;

            auto interval = isMinimize ? Interval(std::min(bound, V->upperBound), V->upperBound)
                                       : Interval(V->lowerBound, std::max(bound, V->lowerBound));

            if(!V->tightenBounds(interval))
                continue;

            numberOfTightenedBounds++;

            if(!isCurrentFinite)
                numberOfNewlyFiniteBounds++;

            // The relaxation implies the bound, so its variable gets it as well, e.g., after integer rounding. A
            // missing bound is given as the infinity of the MIP solver, as when the variable was added.
            double infinity = solver->getUnboundedVariableBoundValue();
            solver->updateVariableBound(V->getIndex(), std::max(getRelaxationLowerBound(V), -infinity),
                std::min(getRelaxationUpperBound(V), infinity));
        }

        if(stopReason != "all variables done")
            break;
    }

    double totalTime = env->timing->getElapsedTime("Total") - startTime;

    env->output->outputInfo(fmt::format("  - Optimality-based: {} linear and {} quadratic constraints ({} left out), "
                                        "{} products with {} envelope rows ({} left out).",
        numberOfLinearRows, numberOfQuadraticRows, numberOfSkippedRows, relaxation.getNumberOfProductColumns(),
        relaxation.numberOfEnvelopeRows, relaxation.numberOfSkippedEnvelopeRows));

    env->output->outputInfo(fmt::format("  - Optimality-based: {} bounds tightened ({} newly finite) with {} of {} LP "
                                        "problems solved to optimality in {:.2f} s ({:.2f} s construction); stopped: "
                                        "{}.",
        numberOfTightenedBounds, numberOfNewlyFiniteBounds, numberOfOptimalSolves, numberOfSolves, totalTime,
        constructionTime, stopReason));

    if(numberOfMissingSafeBounds > 0)
    {
        env->output->outputInfo(fmt::format("  - Optimality-based: {} LP problems without a safe bound, since a "
                                            "variable is unbounded.",
            numberOfMissingSafeBounds));
    }

    env->timing->stopTimer("BoundTighteningOBBT");
}

std::string TaskPerformOBBT::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
