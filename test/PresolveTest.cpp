/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.

   Tests of the presolve infrastructure: the presolve copy of a problem, the edits presolve applies to it, postsolve
   and protection.
*/

#include "../src/Solver.h"
#include "../src/Enums.h"
#include "../src/Environment.h"
#include "../src/Settings.h"
#include "../src/Structs.h"
#include "../src/Model/Constraints.h"
#include "../src/Model/NonlinearExpressions.h"
#include "../src/Model/ObjectiveFunction.h"
#include "../src/Model/Problem.h"
#include "../src/Model/Terms.h"
#include "../src/Model/Variables.h"
#include "../src/Report.h"
#include "../src/Results.h"
#include "TestSolverCommon.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

using namespace SHOT;

namespace
{

// The presolve summary of the original problem gives the first contradiction, from the technique, with the constraint
// and the variable, and a cause in the presolve report that starts with the text
bool hasFirstContradiction(const EnvironmentPtr& env, const std::string& technique, const std::string& constraint,
    const std::string& variable, const std::string& causeStart)
{
    const auto& contradiction = env->presolveSummary.originalProblem.firstContradiction;

    if(!contradiction)
    {
        std::cout << "  The presolve summary has no first contradiction.\n";
        return (false);
    }

    std::string cause = Report::describeBoundContradiction(*contradiction);

    if(contradiction->technique != technique || contradiction->constraint != constraint
        || contradiction->variable != variable || cause.rfind(causeStart, 0) != 0)
    {
        std::cout << "  The first contradiction is from '" << contradiction->technique << "', with the constraint '"
                  << contradiction->constraint << "' and the variable '" << contradiction->variable
                  << "', and its cause is '" << cause << "', instead of from '" << technique << "', with '"
                  << constraint << "' and '" << variable << "', and a cause starting with '" << causeStart << "'.\n";
        return (false);
    }

    return (true);
}

std::string toText(const ProblemPtr& problem)
{
    std::stringstream stream;
    stream << problem;
    return (stream.str());
}

bool isSameValue(double first, double second)
{
    if(std::isnan(first) || std::isnan(second))
        return (std::isnan(first) && std::isnan(second));

    return (first == second);
}

// The copy has the same variables, prints the same, and gives the same function values on random points in the
// bounds
bool isSameProblem(const ProblemPtr& source, const ProblemPtr& copy, const std::string& name)
{
    bool passed = true;

    auto fail = [&](const std::string& message)
    {
        std::cout << "  " << name << ": " << message << "\n";
        passed = false;
    };

    if(auto sourceText = toText(source), copyText = toText(copy); sourceText != copyText)
    {
        std::stringstream sourceStream(sourceText), copyStream(copyText);
        std::string sourceLine, copyLine;

        while(std::getline(sourceStream, sourceLine) && std::getline(copyStream, copyLine) && sourceLine == copyLine)
            ;

        fail("the copy prints differently, first in\n    " + sourceLine + "\n    " + copyLine);
    }

    if(source->allVariables.size() != copy->allVariables.size()
        || source->numericConstraints.size() != copy->numericConstraints.size()
        || source->specialOrderedSets.size() != copy->specialOrderedSets.size())
    {
        fail("the copy has another number of variables, constraints or special ordered sets");
        return (false);
    }

    for(size_t i = 0; i < source->allVariables.size(); i++)
    {
        auto& V = source->allVariables[i];
        auto& W = copy->allVariables[i];

        if(V.get() == W.get())
            fail("variable " + V->name + " is shared with the source");

        if(V->name != W->name || V->properties.type != W->properties.type || V->lowerBound != W->lowerBound
            || V->upperBound != W->upperBound || !isSameValue(V->semiBound, W->semiBound)
            || V->properties.hasArtificialLowerBound != W->properties.hasArtificialLowerBound
            || V->properties.hasArtificialUpperBound != W->properties.hasArtificialUpperBound
            || V->properties.hasLowerBoundBeenTightened != W->properties.hasLowerBoundBeenTightened
            || V->properties.hasUpperBoundBeenTightened != W->properties.hasUpperBoundBeenTightened
            || V->properties.isNonlinear != W->properties.isNonlinear)
            fail("variable " + V->name + " differs");
    }

    if(source->properties.getClassification() != copy->properties.getClassification())
    {
        fail("the classification differs: " + source->properties.getClassification() + " and "
            + copy->properties.getClassification());
    }

    for(size_t i = 0; i < source->numericConstraints.size(); i++)
    {
        auto& C = source->numericConstraints[i];
        auto& D = copy->numericConstraints[i];

        if(C->name != D->name || C->valueLHS != D->valueLHS || C->valueRHS != D->valueRHS
            || C->properties.convexity != D->properties.convexity
            || C->properties.userFunctionConvexity != D->properties.userFunctionConvexity)
            fail("constraint " + C->name + " differs");
    }

    if(source->objectiveFunction->properties.convexity != copy->objectiveFunction->properties.convexity
        || source->objectiveFunction->properties.userFunctionConvexity
            != copy->objectiveFunction->properties.userFunctionConvexity)
        fail("the objective function differs");

    std::mt19937 generator(1);

    for(int k = 0; k < 20; k++)
    {
        VectorDouble point;

        for(auto& V : source->allVariables)
        {
            double lower = std::max(V->lowerBound, -10.0);
            double upper = std::min(V->upperBound, 10.0);

            if(upper < lower)
                upper = lower;

            double value = std::uniform_real_distribution<double>(lower, upper)(generator);

            if(V->properties.type != E_VariableType::Real && V->properties.type != E_VariableType::Semicontinuous)
                value = std::round(value);

            point.push_back(value);
        }

        if(!isSameValue(
               source->objectiveFunction->calculateValue(point), copy->objectiveFunction->calculateValue(point)))
            fail("the objective function has another value");

        for(size_t i = 0; i < source->numericConstraints.size(); i++)
        {
            if(!isSameValue(source->numericConstraints[i]->calculateFunctionValue(point),
                   copy->numericConstraints[i]->calculateFunctionValue(point)))
                fail("constraint " + source->numericConstraints[i]->name + " has another value");
        }
    }

    return (passed);
}

// Whether an NLP solver other than SHOT itself is available. Without one, the solution of a nonconvex problem is only
// feasible to the tolerances of SHOT, and it is a local solution whose gap is not closed.
bool hasExternalNLPSolver()
{
    return (Solver::hasNLPSolver(ES_PrimalNLPSolver::Ipopt) || Solver::hasNLPSolver(ES_PrimalNLPSolver::Uno)
        || Solver::hasNLPSolver(ES_PrimalNLPSolver::Conopt));
}

bool isClose(double first, double second)
{
    if(std::isnan(first) || std::isnan(second))
        return (std::isnan(first) && std::isnan(second));

    return (std::abs(first - second) <= 1e-8 * std::max({ 1.0, std::abs(first), std::abs(second) }));
}

// A random point in the bounds of the variables, limited to [-10, 10], with integer values for discrete variables
VectorDouble getRandomPoint(const ProblemPtr& problem, std::mt19937& generator)
{
    VectorDouble point;

    for(auto& V : problem->allVariables)
    {
        double lower = std::max(V->lowerBound, -10.0);
        double upper = std::min(V->upperBound, 10.0);

        if(upper < lower)
            upper = lower;

        double value = std::uniform_real_distribution<double>(lower, upper)(generator);

        if(V->properties.type != E_VariableType::Real && V->properties.type != E_VariableType::Semicontinuous)
            value = std::round(value);

        point.push_back(value);
    }

    return (point);
}

// The function values and gradients of the problem with x_k = factor * x_j + offset substituted are those of the source
// problem in the point with x_k set by the substitution. The constraints are matched by name, since edits can remove
// some of them.
bool isSameAfterSubstitution(const ProblemPtr& source, const ProblemPtr& edited, int k, int j, double factor,
    double offset, const std::string& name, bool checkGradients = true)
{
    bool passed = true;
    std::mt19937 generator(2);

    auto fail = [&](const std::string& message)
    {
        std::cout << "  " << name << ": " << message << "\n";
        passed = false;
    };

    // The gradient of the edited function is the one of the source function, with the part of x_k moved to x_j
    auto compareGradients = [&](const SparseVariableVector& sourceGradient, const SparseVariableVector& editedGradient,
                                const std::string& function)
    {
        VectorDouble expected(source->allVariables.size(), 0.0), actual(source->allVariables.size(), 0.0);

        for(auto& [V, value] : sourceGradient)
            expected[V->getIndex()] += value;

        expected[j] += factor * expected[k];
        expected[k] = 0.0;

        for(auto& [V, value] : editedGradient)
            actual[V->getIndex()] += value;

        for(size_t i = 0; i < expected.size(); i++)
        {
            // Simplifying a changed expression can replace a fixed variable with its value
            auto& V = edited->allVariables[i];

            if(V->lowerBound == V->upperBound)
                continue;

            if(!isClose(expected[i], actual[i]))
            {
                fail("the gradient of " + function + " differs for variable " + source->allVariables[i]->name + ": "
                    + std::to_string(expected[i]) + " and " + std::to_string(actual[i]));
                return;
            }
        }
    };

    for(int n = 0; n < 20; n++)
    {
        auto point = getRandomPoint(edited, generator);
        point[k] = factor * point[j] + offset;

        if(!isClose(source->objectiveFunction->calculateValue(point), edited->objectiveFunction->calculateValue(point)))
            fail("the objective function has another value");

        if(checkGradients && n < 3)
        {
            compareGradients(source->objectiveFunction->calculateGradient(point, false),
                edited->objectiveFunction->calculateGradient(point, false), "the objective function");
        }

        for(auto& C : edited->numericConstraints)
        {
            auto D = std::find_if(source->numericConstraints.begin(), source->numericConstraints.end(),
                [&C](const NumericConstraintPtr& S) { return (S->name == C->name); });

            if(D == source->numericConstraints.end())
            {
                fail("constraint " + C->name + " is not in the source");
                continue;
            }

            // The constraint may have been standardized, i.e., negated with its bounds
            double sourceValue = (*D)->calculateFunctionValue(point);
            double editedValue = C->calculateFunctionValue(point);
            double sign = (C->valueRHS == -(*D)->valueLHS && (*D)->valueLHS != C->valueLHS) ? -1.0 : 1.0;

            if(!isClose(sign * sourceValue, editedValue))
            {
                fail("constraint " + C->name + " has another value: " + std::to_string(sourceValue) + " and "
                    + std::to_string(editedValue));
            }

            if(checkGradients && n < 3 && sign == 1.0)
                compareGradients(
                    (*D)->calculateGradient(point, false), C->calculateGradient(point, false), "constraint " + C->name);
        }
    }

    // The eliminated variable is no longer used
    auto& V = edited->allVariables[k];

    if(V->properties.inObjectiveFunction || V->properties.inLinearConstraints || V->properties.inQuadraticConstraints
        || V->properties.inNonlinearConstraints || V->properties.isNonlinear)
        fail("the eliminated variable " + V->name + " is still used");

    if(!edited->isEliminated(k) || edited->isEliminated(j))
        fail("the elimination is not recorded");

    for(size_t i = 0; i < edited->numericConstraints.size(); i++)
    {
        if(edited->numericConstraints[i]->getIndex() != static_cast<int>(i))
            fail("the constraints are not numbered by their position");
    }

    return (passed);
}

} // namespace

// The presolve copy of problems read from files, which have all kinds of terms and nonlinear expressions, is the
// same as the problem
bool presolveCopyOfFilesTest()
{
    bool passed = true;
    int numberOfCopies = 0;

    std::vector<std::string> files = { "data/ex1252a.osil", "data/fo7.osil", "data/gear.osil", "data/hyperbolic.osil",
        "data/errorf_signpower.osil", "data/synthes1.osil", "data/tls2.osil", "data/windfac.osil",
        "data/meanvarxsc.osil", "data/cns.osil", "data/inversehyperbolic.nl", "data/ncvx_min_div.nl",
        "data/fixedvars.nl" };

    for(auto& file : files)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        if(!solver->setProblem(file))
        {
            std::cout << "  " << file << " cannot be read in this build and is skipped.\n";
            continue;
        }

        auto problem = solver->getOriginalProblem();
        auto copy = problem->createPresolveCopy();
        numberOfCopies++;

        if(copy->env != problem->env)
        {
            std::cout << "  " << file << ": the copy is in another environment.\n";
            passed = false;
        }

        passed = isSameProblem(problem, copy, file) && passed;
    }

    std::cout << "  " << numberOfCopies << " problems copied.\n";
    return (passed && numberOfCopies > 0);
}

// The copy keeps what createCopy() changes: bounds beyond Model.Variables.*, the flags of the variables,
// semicontinuous variables, special ordered sets and the convexity specified by the user
bool presolveCopyKeepsModelTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = std::make_shared<Problem>(env);
    problem->name = "keeps";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -1e15, 1e15);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.5, 4.0);
    auto i = std::make_shared<Variable>("i", E_VariableType::Integer, -1e12, 1e12);
    auto s = std::make_shared<Variable>("s", E_VariableType::Semicontinuous, 0.0, 3.0, 1.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 1.0);
    problem->add(Variables { x, y, i, s, b1, b2 });

    // Two terms of each kind, sharing variables
    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    objective->add(std::make_shared<QuadraticTerm>(2.0, x, y));
    objective->setFunctionConvexity(E_Convexity::Convex);
    problem->add(objective);

    auto c1 = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 10.0);
    c1->add(std::make_shared<LinearTerm>(1.0, i));
    c1->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(y)));
    c1->add(std::make_shared<ExpressionProduct>(
        std::make_shared<ExpressionVariable>(y), std::make_shared<ExpressionVariable>(s)));
    c1->setFunctionConvexity(E_Convexity::Convex);
    problem->add(c1);

    auto c2 = std::make_shared<LinearConstraint>("c2", 1.0, 1.0);
    c2->add(std::make_shared<LinearTerm>(1.0, b1));
    c2->add(std::make_shared<LinearTerm>(1.0, b2));
    problem->add(c2);

    problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::One, Variables { b1, b2 }, VectorDouble { 1.0, 2.0 }));

    problem->finalize();

    x->properties.hasArtificialLowerBound = true;
    i->properties.hasArtificialUpperBound = true;
    y->properties.hasLowerBoundBeenTightened = true;

    auto copy = problem->createPresolveCopy();
    bool passed = isSameProblem(problem, copy, "keeps");

    if(copy->name != "keeps" || copy->specialOrderedSets.at(0)->weights != VectorDouble { 1.0, 2.0 }
        || copy->specialOrderedSets.at(0)->variables.at(1).get() != copy->allVariables.at(5).get())
    {
        std::cout << "  The name or the special ordered set is not copied.\n";
        passed = false;
    }

    // createCopy() limits the bounds, which the presolve copy must not
    if(copy->allVariables[0]->lowerBound != -1e15 || copy->allVariables[2]->upperBound != 1e12)
    {
        std::cout << "  The bounds are limited in the copy.\n";
        passed = false;
    }

    return (passed);
}

namespace
{

// A model with each kind of term in the objective and the constraints, at least two of each kind with shared
// variables, so that the substituted terms are merged with existing ones
ProblemPtr createEditModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "edits";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.5, 4.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -1.0, 2.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, 1.0, 5.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 1.0);
    auto i = std::make_shared<Variable>("i", E_VariableType::Integer, 0.0, 10.0);
    auto s = std::make_shared<Variable>("s", E_VariableType::Semicontinuous, 0.0, 3.0, 1.0);
    auto u = std::make_shared<Variable>("u", E_VariableType::Real, 0.0, 1.0);
    problem->add(Variables { x, y, z, w, b1, b2, i, s, u });

    auto variable = [](const VariablePtr& V) { return (std::make_shared<ExpressionVariable>(V)); };

    auto objective = std::make_shared<NonlinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, w));
    objective->add(std::make_shared<LinearTerm>(0.5, s));
    objective->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    objective->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    objective->add(std::make_shared<QuadraticTerm>(1.0, z, w));
    objective->add(std::make_shared<MonomialTerm>(2.0, Variables { x, y, z }));
    objective->add(std::make_shared<MonomialTerm>(0.5, Variables { x, w, y }));
    objective->add(std::make_shared<SignomialTerm>(3.0,
        SignomialElements { std::make_shared<SignomialElement>(x, 2.0), std::make_shared<SignomialElement>(y, 0.5) }));
    objective->add(std::make_shared<SignomialTerm>(1.0,
        SignomialElements { std::make_shared<SignomialElement>(y, 1.5), std::make_shared<SignomialElement>(w, -1.0) }));
    objective->add(std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(std::make_shared<ExpressionProduct>(
                                                       std::make_shared<ExpressionConstant>(0.1), variable(x))),
        std::make_shared<ExpressionSin>(std::make_shared<ExpressionProduct>(variable(x), variable(z)))));
    problem->add(objective);

    auto c1 = std::make_shared<LinearConstraint>("c1", SHOT_DBL_MIN, 4.0);
    c1->add(std::make_shared<LinearTerm>(1.0, x));
    c1->add(std::make_shared<LinearTerm>(2.0, y));
    c1->add(std::make_shared<LinearTerm>(-1.0, z));
    problem->add(c1);

    auto c2 = std::make_shared<QuadraticConstraint>("c2", -10.0, SHOT_DBL_MAX);
    c2->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    c2->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    c2->add(std::make_shared<QuadraticTerm>(-1.0, y, z));
    c2->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(c2);

    auto c3 = std::make_shared<NonlinearConstraint>("c3", SHOT_DBL_MIN, 20.0);
    c3->add(std::make_shared<MonomialTerm>(1.0, Variables { x, y, z }));
    c3->add(std::make_shared<MonomialTerm>(-1.0, Variables { x, w, z }));
    c3->add(std::make_shared<SignomialTerm>(1.0,
        SignomialElements { std::make_shared<SignomialElement>(x, 2.0), std::make_shared<SignomialElement>(w, 0.5) }));
    c3->add(std::make_shared<SignomialTerm>(2.0,
        SignomialElements { std::make_shared<SignomialElement>(z, 2.0), std::make_shared<SignomialElement>(y, 0.5) }));
    c3->add(std::make_shared<ExpressionSum>(std::make_shared<ExpressionExp>(variable(x)),
        std::make_shared<ExpressionProduct>(variable(x), std::make_shared<ExpressionSin>(variable(z)))));
    problem->add(c3);

    auto c4 = std::make_shared<LinearConstraint>("c4", 0.5, 0.5);
    c4->add(std::make_shared<LinearTerm>(1.0, x));
    c4->add(std::make_shared<LinearTerm>(-2.0, z));
    problem->add(c4);

    auto c5 = std::make_shared<LinearConstraint>("c5", SHOT_DBL_MIN, 1.0);
    c5->add(std::make_shared<LinearTerm>(1.0, b1));
    c5->add(std::make_shared<LinearTerm>(1.0, b2));
    c5->add(std::make_shared<LinearTerm>(1.0, i));
    problem->add(c5);

    auto c6 = std::make_shared<LinearConstraint>("c6", 0.0, 100.0);
    c6->add(std::make_shared<LinearTerm>(1.0, y));
    c6->add(std::make_shared<LinearTerm>(1.0, w));
    problem->add(c6);

    auto c7 = std::make_shared<NonlinearConstraint>("c7", SHOT_DBL_MIN, 3.0);
    c7->add(std::make_shared<QuadraticTerm>(1.0, u, u));
    c7->add(std::make_shared<LinearTerm>(1.0, s));
    c7->add(std::make_shared<ExpressionExp>(variable(u)));
    c7->setFunctionConvexity(E_Convexity::Convex);
    problem->add(c7);

    auto c8 = std::make_shared<QuadraticConstraint>("c8", SHOT_DBL_MIN, 30.0);
    c8->add(std::make_shared<QuadraticTerm>(1.0, x, z));
    c8->add(std::make_shared<QuadraticTerm>(1.0, z, w));
    c8->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(c8);

    problem->add(std::make_shared<SpecialOrderedSet>(E_SOSType::One, Variables { b1, b2 }, VectorDouble { 1.0, 2.0 }));

    problem->finalize();
    return (problem);
}

NumericConstraintPtr getConstraint(const ProblemPtr& problem, const std::string& name)
{
    for(auto& C : problem->numericConstraints)
    {
        if(C->name == name)
            return (C);
    }

    return (nullptr);
}

bool hasStatuses(
    const PresolveEditResult& result, const std::vector<E_PresolveEditStatus>& expected, const std::string& name)
{
    if(result.statuses == expected)
        return (true);

    std::cout << "  " << name << ": the statuses of the edits are";

    for(auto status : result.statuses)
        std::cout << " " << static_cast<int>(status);

    std::cout << "\n";
    return (false);
}

} // namespace

// Substituting x = 2z + 0.5, and then z = 0.5w - 1, in all kinds of terms and expressions keeps the function values
// and gradients, transfers the bounds and removes the defining constraint
bool presolveSubstitutionTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = createEditModel(env);
    auto copy = problem->createPresolveCopy();

    auto result
        = copy->applyPresolveEdits({ PresolveEdit::substituteVariable(0, 2, 2.0, 0.5, getConstraint(copy, "c4")) });

    bool passed = hasStatuses(result, { E_PresolveEditStatus::Applied }, "first");
    passed = isSameAfterSubstitution(problem, copy, 0, 2, 2.0, 0.5, "x = 2z + 0.5") && passed;

    // x in [-2, 3] gives z in [-1.25, 1.25]
    if(copy->allVariables[2]->lowerBound != -1.0 || copy->allVariables[2]->upperBound != 1.25
        || result.numberOfTightenedVariables != 1 || getConstraint(copy, "c4"))
    {
        std::cout << "  The bounds of z are [" << copy->allVariables[2]->lowerBound << ", "
                  << copy->allVariables[2]->upperBound << "] or the constraint is not removed.\n";
        passed = false;
    }

    // A chain: z, which now has the terms of x as well, is substituted in turn
    auto second = copy->createPresolveCopy();
    result = second->applyPresolveEdits({ PresolveEdit::substituteVariable(2, 3, 0.5, -1.0) });
    passed = hasStatuses(result, { E_PresolveEditStatus::Applied }, "second") && passed;
    passed = isSameAfterSubstitution(copy, second, 2, 3, 0.5, -1.0, "z = 0.5w - 1") && passed;

    if(second->eliminatedVariables.size() != 2 || !second->isEliminated(0))
    {
        std::cout << "  The copy does not keep the eliminated variables.\n";
        passed = false;
    }

    // A negative factor swaps the bounds: y = 3 - x with x in [-2, 3] gives y in [0, 5]
    auto third = problem->createPresolveCopy();
    result = third->applyPresolveEdits({ PresolveEdit::substituteVariable(0, 1, -1.0, 3.0) });
    passed = hasStatuses(result, { E_PresolveEditStatus::Applied }, "third") && passed;
    passed = isSameAfterSubstitution(problem, third, 0, 1, -1.0, 3.0, "x = 3 - y") && passed;

    if(third->allVariables[1]->lowerBound != 0.5 || third->allVariables[1]->upperBound != 4.0)
    {
        std::cout << "  The bounds of y have changed.\n";
        passed = false;
    }

    // The source problem is not changed
    if(problem->isEliminated(0) || problem->allVariables[2]->upperBound != 2.0 || !getConstraint(problem, "c4"))
    {
        std::cout << "  The source problem has changed.\n";
        passed = false;
    }

    return (passed);
}

// Removing constraints and sides, changing coefficients and tightening bounds, and the preconditions of the edits
bool presolveEditPreconditionsTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = createEditModel(env);
    auto copy = problem->createPresolveCopy();
    bool passed = true;

    auto c1 = getConstraint(copy, "c1");
    auto c5 = getConstraint(copy, "c5");
    auto c6 = getConstraint(copy, "c6");

    auto result = copy->applyPresolveEdits({
        PresolveEdit::removeConstraint(c1), // applied
        PresolveEdit::removeConstraint(c1), // already removed
        PresolveEdit::removeConstraintSide(c6, E_ConstraintSide::Upper), // applied
        PresolveEdit::removeConstraintSide(c6, E_ConstraintSide::Upper), // already removed
        PresolveEdit::removeConstraintSide(c6, E_ConstraintSide::Lower), // applied, and removes c6
        PresolveEdit::setLinearCoefficient(c1, 1, 2.0), // c1 has been removed
        PresolveEdit::setLinearCoefficient(c5, 1, 3.0), // adds y to c5
        PresolveEdit::setLinearCoefficient(c5, 4, 0.0), // removes b1 from c5
        PresolveEdit::setLinearCoefficient(c5, 5, 1.0), // b2 already has the coefficient
        PresolveEdit::setLinearCoefficient(nullptr, 3, 7.0), // w in the objective
        PresolveEdit::substituteVariable(6, 4, 0.5, 0.0), // integer with a fractional factor
        PresolveEdit::substituteVariable(7, 1, 1.0, 0.0), // semicontinuous
        PresolveEdit::substituteVariable(8, 1, 1.0, 0.0), // in a constraint with user-specified convexity
        PresolveEdit::substituteVariable(4, 5, -1.0, 1.0), // in a special ordered set
        PresolveEdit::substituteVariable(1, 1, 1.0, 0.0), // itself
        PresolveEdit::substituteVariable(6, 5, 2.0, 1.0), // integer from a binary with integer factors
        PresolveEdit::substituteVariable(6, 3, 1.0, 0.0), // already eliminated
        PresolveEdit::tightenVariableBounds(5, 0.0, 1.0), // not tighter
        PresolveEdit::tightenVariableBounds(3, 2.0, 4.0), // applied
        PresolveEdit::tightenVariableBounds(6, 0.0, 1.0), // eliminated
        PresolveEdit::tightenVariableBounds(3, 10.0, 20.0), // empties the domain
        PresolveEdit::tightenVariableBounds(1, 1.0, 2.0) // after the contradiction
    });

    using S = E_PresolveEditStatus;

    passed = hasStatuses(result,
                 { S::Applied, S::Rejected, S::Applied, S::Unchanged, S::Applied, S::Rejected, S::Applied, S::Applied,
                     S::Unchanged, S::Applied, S::Rejected, S::Rejected, S::Rejected, S::Rejected, S::Rejected,
                     S::Applied, S::Rejected, S::Unchanged, S::Applied, S::Rejected, S::Infeasible, S::NotApplied },
                 "preconditions")
        && passed;

    if(!result.isInfeasible || result.numberOfRemovedConstraints != 2 || result.numberOfRemovedConstraintSides != 2
        || result.numberOfChangedCoefficients != 3 || result.numberOfSubstitutedVariables != 1
        || result.numberOfTightenedVariables != 1 || result.numberOfAppliedEdits != 8)
    {
        std::cout << "  The counts of the result are wrong.\n";
        passed = false;
    }

    if(copy->numericConstraints.size() != problem->numericConstraints.size() - 2 || getConstraint(copy, "c6")
        || copy->properties.numberOfNumericConstraints != static_cast<int>(copy->numericConstraints.size()))
    {
        std::cout << "  The constraints are not removed.\n";
        passed = false;
    }

    for(size_t n = 0; n < copy->numericConstraints.size(); n++)
    {
        if(copy->numericConstraints[n]->getIndex() != static_cast<int>(n))
        {
            std::cout << "  The constraints are not numbered by their position.\n";
            passed = false;
        }
    }

    // c5 is y + b2 + (2 b2 + 1) <= 1 with the integer variable substituted, and w has the coefficient 7 in the
    // objective, which are checked in a point
    VectorDouble point = { 0.5, 1.5, 0.25, 3.0, 1.0, 1.0, 3.0, 0.0, 0.5 };
    double expectedC5 = 3.0 * 1.5 + 1.0 + (2.0 * 1.0 + 1.0);
    double expectedObjective = problem->objectiveFunction->calculateValue(point) + 6.0 * 3.0;

    if(!isClose(getConstraint(copy, "c5")->calculateFunctionValue(point), expectedC5)
        || !isClose(copy->objectiveFunction->calculateValue(point), expectedObjective))
    {
        std::cout << "  The coefficients are not changed: c5 is "
                  << getConstraint(copy, "c5")->calculateFunctionValue(point) << " instead of " << expectedC5 << ".\n";
        passed = false;
    }

    // The bound of w is applied and the empty bound is not, and the problem has counted the contradiction
    if(copy->allVariables[3]->lowerBound != 2.0 || copy->allVariables[3]->upperBound != 4.0
        || copy->allVariables[1]->lowerBound != 0.5 || copy->numberOfBoundContradictions != 1
        || copy->variableLowerBounds[3] != 2.0)
    {
        std::cout << "  The bounds are wrong.\n";
        passed = false;
    }

    // Bounds alone do not change the structure, so the copy keeps the constraints as they are. The state of the
    // problem, which shows whether a task has changed it, only changes with an edit that is applied.
    auto boundsOnly = problem->createPresolveCopy();
    auto state = boundsOnly->getStateHash();
    result = boundsOnly->applyPresolveEdits({ PresolveEdit::tightenVariableBounds(0, -3.0, 4.0),
        PresolveEdit::removeConstraintSide(getConstraint(boundsOnly, "c1"), E_ConstraintSide::Lower) });
    passed = hasStatuses(result, { S::Unchanged, S::Unchanged }, "unchanged") && passed;

    if(boundsOnly->getStateHash() != state)
    {
        std::cout << "  The state of the problem changes without an applied edit.\n";
        passed = false;
    }

    result = boundsOnly->applyPresolveEdits({ PresolveEdit::tightenVariableBounds(0, -1.0, 1.0) });
    passed = hasStatuses(result, { S::Applied }, "bounds only") && passed;

    if(boundsOnly->getStateHash() == state)
    {
        std::cout << "  The state of the problem does not change with its bounds.\n";
        passed = false;
    }

    if(toText(boundsOnly).find("c4") == std::string::npos)
        passed = false;

    return (passed);
}

// Substituting a variable of a nonlinear expression in problems read from files keeps the function values and
// gradients
bool presolveSubstitutionOfFilesTest()
{
    bool passed = true;
    int numberOfSubstitutions = 0;

    std::vector<std::string> files = { "data/ex1252a.osil", "data/fo7.osil", "data/gear.osil", "data/hyperbolic.osil",
        "data/errorf_signpower.osil", "data/synthes1.osil", "data/tls2.osil", "data/windfac.osil",
        "data/meanvarxsc.osil", "data/cns.osil", "data/inversehyperbolic.nl", "data/ncvx_min_div.nl" };

    for(auto& file : files)
    {
        auto solver = createTestSolver();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        if(!solver->setProblem(file))
        {
            std::cout << "  " << file << " cannot be read in this build and is skipped.\n";
            continue;
        }

        auto problem = solver->getOriginalProblem();

        // The first real variable in a nonlinear expression, or else in a nonlinear term, is replaced by an affine
        // function of the next real variable, which maps the middle of its bounds to the middle of the bounds of the
        // replaced one
        auto isReal = [](const VariablePtr& V) { return (V->properties.type == E_VariableType::Real); };
        int k = -1;

        for(int pass = 0; pass < 2 && k < 0; pass++)
        {
            for(auto& V : problem->allVariables)
            {
                if(isReal(V) && (pass == 0 ? V->properties.inNonlinearExpression : V->properties.isNonlinear))
                {
                    k = V->getIndex();
                    break;
                }
            }
        }

        int j = -1;

        for(auto& V : problem->allVariables)
        {
            if(isReal(V) && V->getIndex() != k)
            {
                j = V->getIndex();
                break;
            }
        }

        if(k < 0 || j < 0)
        {
            std::cout << "  " << file << " has no variables to substitute.\n";
            continue;
        }

        auto middle = [](const VariablePtr& V)
        { return (0.5 * (std::max(V->lowerBound, -10.0) + std::min(V->upperBound, 10.0))); };

        double factor = 1.5;
        double offset = middle(problem->allVariables[k]) - factor * middle(problem->allVariables[j]);

        auto copy = problem->createPresolveCopy();
        auto result = copy->applyPresolveEdits({ PresolveEdit::substituteVariable(k, j, factor, offset) });

        if(result.statuses[0] == E_PresolveEditStatus::Rejected)
        {
            std::cout << "  " << file << ": the substitution is rejected.\n";
            continue;
        }

        if(result.statuses[0] != E_PresolveEditStatus::Applied)
        {
            std::cout << "  " << file << ": the substitution is not applied.\n";
            passed = false;
            continue;
        }

        numberOfSubstitutions++;
        passed = isSameAfterSubstitution(problem, copy, k, j, factor, offset,
                     file + " (" + problem->allVariables[k]->name + " by " + problem->allVariables[j]->name + ")")
            && passed;
    }

    std::cout << "  " << numberOfSubstitutions << " substitutions checked.\n";
    return (passed && numberOfSubstitutions > 0);
}

// Postsolve of substitutions: a point of the presolved problem with the eliminated variables recovered is feasible in
// the original problem exactly when it is feasible in the presolved one, and bounds and linear functions on eliminated
// variables are translated to the variables that replaced them
bool presolvePostsolveTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = createEditModel(env);
    auto presolved = problem->createPresolveCopy();
    bool passed = true;

    // x = 2z + 0.5, which removes the constraint x - 2z = 0.5
    presolved->applyPresolveEdits({ PresolveEdit::substituteVariable(0, 2, 2.0, 0.5),
        PresolveEdit::removeConstraint(getConstraint(presolved, "c4")) });

    std::mt19937 generator(3);
    int numberOfFeasiblePoints = 0;
    double tolerance = 1e-9;

    for(int n = 0; n < 5000; n++)
    {
        auto point = getRandomPoint(presolved, generator);
        presolved->recoverEliminatedVariables(point);

        if(auto violation = presolved->getMaxEliminationViolation(point); violation.index != -1)
        {
            std::cout << "  A recovered point violates the definition of variable " << violation.index << " by "
                      << violation.value << ".\n";
            passed = false;
            break;
        }

        bool isPresolvedFeasible = presolved->areNumericConstraintsFulfilled(point, tolerance)
            && presolved->areVariableBoundsFulfilled(point, tolerance);
        bool isOriginalFeasible = problem->areNumericConstraintsFulfilled(point, tolerance)
            && problem->areVariableBoundsFulfilled(point, tolerance);

        if(isPresolvedFeasible != isOriginalFeasible)
        {
            std::cout << "  A recovered point is feasible in only one of the problems.\n";
            passed = false;
            break;
        }

        if(isOriginalFeasible)
            numberOfFeasiblePoints++;
    }

    std::cout << "  " << numberOfFeasiblePoints << " of the points are feasible.\n";

    if(numberOfFeasiblePoints == 0)
        passed = false;

    // A chain, z = 0.5w - 1, is recovered in the reverse order of elimination: w = 3 gives z = 0.5 and x = 1.5
    presolved->applyPresolveEdits({ PresolveEdit::substituteVariable(2, 3, 0.5, -1.0) });

    VectorDouble point(presolved->allVariables.size(), 0.0);
    point[3] = 3.0;
    presolved->recoverEliminatedVariables(point);

    if(point[2] != 0.5 || point[0] != 1.5)
    {
        std::cout << "  The chain is recovered as z = " << point[2] << " and x = " << point[0] << ".\n";
        passed = false;
    }

    // x = 2 instead of 1.5 violates x = 2z + 0.5, and z = 0.5w - 1 still holds
    point[0] = 2.0;
    auto violation = presolved->getMaxEliminationViolation(point);

    if(violation.index != 0 || !isClose(violation.value, 0.25))
    {
        std::cout << "  x = 2 violates the definition of variable " << violation.index << " by " << violation.value
                  << " instead of x by 0.25.\n";
        passed = false;
    }

    // x in [0, 1] is z in [-0.25, 0.25], which is w in [1.5, 2.5]
    auto [index, lowerBound, upperBound] = presolved->translateVariableBounds(0, 0.0, 1.0);

    if(index != 3 || !isClose(lowerBound, 1.5) || !isClose(upperBound, 2.5))
    {
        std::cout << "  The bounds of x are translated to [" << lowerBound << ", " << upperBound << "] of variable "
                  << index << ".\n";
        passed = false;
    }

    // A variable that is not eliminated keeps its bounds
    if(presolved->translateVariableBounds(1, 1.0, 2.0) != std::make_tuple(1, 1.0, 2.0))
    {
        std::cout << "  The bounds of y are translated.\n";
        passed = false;
    }

    // x + z + 2w = (w - 1.5) + (0.5w - 1) + 2w = 3.5w - 2.5
    std::vector<int> indexes = { 0, 2, 3 };
    VectorDouble coefficients = { 1.0, 1.0, 2.0 };
    double constant = 0.0;
    presolved->translateLinearFunction(indexes, coefficients, constant);

    if(indexes != std::vector<int> { 3 } || !isClose(coefficients[0], 3.5) || !isClose(constant, -2.5))
    {
        std::cout << "  The linear function is translated wrongly.\n";
        passed = false;
    }

    // A negative factor swaps the ends, and an infinite end stays infinite: x = 3 - y with x >= 0 is y <= 3
    auto negative = problem->createPresolveCopy();
    negative->applyPresolveEdits({ PresolveEdit::substituteVariable(0, 1, -1.0, 3.0) });

    if(negative->translateVariableBounds(0, 0.0, SHOT_DBL_MAX) != std::make_tuple(1, SHOT_DBL_MIN, 3.0)
        || negative->translateVariableBounds(0, 0.0, 1.0) != std::make_tuple(1, 2.0, 3.0))
    {
        std::cout << "  The bounds with a negative factor are translated wrongly.\n";
        passed = false;
    }

    return (passed);
}

// Presolve does not change protected variables and constraints, but still tightens the bounds of protected variables,
// and the presolve copy keeps the protection
bool presolveProtectionTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = createEditModel(env);
    problem->setVariablePresolveProtected(0);
    getConstraint(problem, "c1")->setPresolveProtected();

    bool passed = true;

    try
    {
        problem->setVariablePresolveProtected(100);
        std::cout << "  An index that is not one of a variable is accepted.\n";
        passed = false;
    }
    catch(const std::out_of_range&)
    {
    }

    auto copy = problem->createPresolveCopy();
    auto c1 = getConstraint(copy, "c1");

    if(!copy->allVariables[0]->properties.isPresolveProtected || !c1->properties.isPresolveProtected
        || copy->allVariables[1]->properties.isPresolveProtected)
    {
        std::cout << "  The copy does not keep the protection.\n";
        passed = false;
    }

    using S = E_PresolveEditStatus;

    auto result = copy->applyPresolveEdits({
        PresolveEdit::substituteVariable(0, 2, 2.0, 0.5), // a protected variable
        PresolveEdit::tightenVariableBounds(0, -1.0, 2.0), // bounds of a protected variable
        PresolveEdit::removeConstraint(c1), // a protected constraint
        PresolveEdit::removeConstraintSide(c1, E_ConstraintSide::Upper), PresolveEdit::setLinearCoefficient(c1, 1, 3.0),
        PresolveEdit::substituteVariable(2, 3, 0.5, -1.0), // z is in the protected constraint
        PresolveEdit::substituteVariable(3, 1, 1.0, 0.0) // w is not
    });

    passed = hasStatuses(result,
                 { S::Protected, S::Applied, S::Protected, S::Protected, S::Protected, S::Protected, S::Applied },
                 "protection")
        && passed;

    if(result.numberOfProtectedEdits != 5 || result.numberOfRejectedEdits != 0 || !getConstraint(copy, "c1"))
    {
        std::cout << "  The protected edits are not counted.\n";
        passed = false;
    }

    return (passed);
}

// Folding the fixed x = 1.5 and w = 2 into all kinds of terms and expressions keeps the function values, and removes
// the variables from the nonlinear terms, but not from the linear ones or a function given as convex
bool presolveFoldFixedVariablesTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = createEditModel(env);
    auto copy = problem->createPresolveCopy();
    bool passed = true;

    copy->setVariableBounds(0, 1.5, 1.5);
    copy->setVariableBounds(3, 2.0, 2.0);
    copy->setVariableBounds(8, 0.5, 0.5);
    copy->setVariableBounds(4, 1.0, 1.0);

    using S = E_PresolveEditStatus;

    auto result = copy->applyPresolveEdits({
        PresolveEdit::foldFixedVariable(0), // x, in every kind of term and expression
        PresolveEdit::foldFixedVariable(3), // w, in terms that x was also in
        PresolveEdit::foldFixedVariable(1), // y is not fixed
        PresolveEdit::foldFixedVariable(8), // u is only in a function given as convex
        PresolveEdit::foldFixedVariable(4), // b1 is only in linear terms
        PresolveEdit::foldFixedVariable(7) // s is semicontinuous
    });

    passed = hasStatuses(
                 result, { S::Applied, S::Applied, S::Rejected, S::Unchanged, S::Unchanged, S::Rejected }, "folding")
        && passed;

    if(result.numberOfFoldedVariables != 2 || copy->eliminatedVariables.size() != 0)
    {
        std::cout << "  " << result.numberOfFoldedVariables << " variables are folded.\n";
        passed = false;
    }

    // The fixed variables keep their linear terms, e.g., in c1 and c4, but are no longer nonlinear
    for(int index : { 0, 3 })
    {
        auto& V = copy->allVariables[index];

        if(V->properties.isNonlinear || !V->properties.inLinearConstraints || !V->properties.inObjectiveFunction)
        {
            std::cout << "  The folded variable " << V->name << " is still nonlinear or lost its linear terms.\n";
            passed = false;
        }
    }

    // The function given as convex keeps its quadratic term of u. Simplifying the changed expressions replaces fixed
    // variables in all of them, so exp(u) becomes a constant and the constraint quadratic.
    auto c7 = std::dynamic_pointer_cast<QuadraticConstraint>(getConstraint(copy, "c7"));

    if(!c7 || c7->quadraticTerms.size() != 1 || !copy->allVariables[8]->properties.isNonlinear)
    {
        std::cout << "  The function given as convex has lost its quadratic term.\n";
        passed = false;
    }

    // c3: x * y * z and x * w * z become the quadratic term 1.5 * y * z and the linear term -3 * z, and x^2 * w^0.5 and
    // exp(x) become constants
    auto c3 = std::dynamic_pointer_cast<NonlinearConstraint>(getConstraint(copy, "c3"));

    if(!c3 || c3->monomialTerms.size() != 0 || c3->quadraticTerms.size() != 1 || c3->signomialTerms.size() != 1)
    {
        std::cout << "  The terms of c3 are not folded.\n";
        passed = false;
    }

    // The function values are those of the source problem
    std::mt19937 generator(3);

    for(int n = 0; n < 20; n++)
    {
        auto point = getRandomPoint(copy, generator);

        if(!isClose(problem->objectiveFunction->calculateValue(point), copy->objectiveFunction->calculateValue(point)))
        {
            std::cout << "  The objective function has another value.\n";
            passed = false;
        }

        for(auto& C : copy->numericConstraints)
        {
            auto source = getConstraint(problem, C->name);

            if(!isClose(source->calculateFunctionValue(point), C->calculateFunctionValue(point)))
            {
                std::cout << "  Constraint " << C->name << " has another value.\n";
                passed = false;
            }
        }
    }

    // A negative power of zero cannot be folded
    auto zero = problem->createPresolveCopy();
    auto objective = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(zero->objectiveFunction);
    objective->signomialTerms.clear();
    objective->add(std::make_shared<SignomialTerm>(1.0,
        SignomialElements { std::make_shared<SignomialElement>(zero->allVariables[2], -1.0),
            std::make_shared<SignomialElement>(zero->allVariables[1], 1.5) }));
    zero->updateProperties();
    zero->setVariableBounds(2, 0.0, 0.0);

    result = zero->applyPresolveEdits({ PresolveEdit::foldFixedVariable(2) });
    passed = hasStatuses(result, { S::Rejected }, "negative power of zero") && passed;

    // Folding x = 0.5 leaves x^2 <= 1 and 2 * x^2 >= 1 without variables: the first is fulfilled and removed, and the
    // second is not, which is counted as a contradiction. The same holds for exp(x) + x^2 <= 2 and exp(x) + x^2 >= 2,
    // whose expressions become constants when they are simplified.
    for(bool isNonlinear : { false, true })
    {
        std::string kind = isNonlinear ? "nonlinear" : "quadratic";

        auto constant = std::make_shared<Problem>(env);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 1.0);
        constant->add(Variables { x, y });

        auto linearObjective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        linearObjective->add(std::make_shared<LinearTerm>(1.0, y));
        constant->add(linearObjective);

        if(isNonlinear)
        {
            for(auto [name, lower, upper] :
                { std::tuple { "fulfilled", SHOT_DBL_MIN, 2.0 }, std::tuple { "violated", 2.0, SHOT_DBL_MAX } })
            {
                auto C = std::make_shared<NonlinearConstraint>(name, lower, upper);
                C->add(std::make_shared<QuadraticTerm>(1.0, x, x));
                C->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x)));
                constant->add(C);
            }
        }
        else
        {
            auto fulfilled = std::make_shared<QuadraticConstraint>("fulfilled", SHOT_DBL_MIN, 1.0);
            fulfilled->add(std::make_shared<QuadraticTerm>(1.0, x, x));
            constant->add(fulfilled);

            auto violated = std::make_shared<QuadraticConstraint>("violated", 1.0, SHOT_DBL_MAX);
            violated->add(std::make_shared<QuadraticTerm>(2.0, x, x));
            constant->add(violated);
        }

        constant->finalize();

        // x is fixed in the constantCopy, since finalizing the problem replaces fixed variables in the expressions
        auto constantCopy = constant->createPresolveCopy();
        constantCopy->setVariableBounds(0, 0.5, 0.5);
        int contradictionsBefore = constantCopy->numberOfBoundContradictions;
        result = constantCopy->applyPresolveEdits({ PresolveEdit::foldFixedVariable(0) });
        // The expression is a constant only after the edits, so the contradiction is not one of the folding edit
        passed = hasStatuses(result, { isNonlinear ? S::Applied : S::Infeasible }, "constant " + kind + " constraint")
            && passed;

        if(!result.isInfeasible || constantCopy->numberOfBoundContradictions != contradictionsBefore + 1
            || getConstraint(constantCopy, "fulfilled") || !getConstraint(constantCopy, "violated"))
        {
            std::cout << "  The " << kind << " constraint left without variables is not checked.\n";
            passed = false;
        }
    }

    // Bound tightening gives z = 0 and then x = 0, so that x^2 >= 1 is left without variables when x is folded, and
    // presolve shows that the problem is infeasible
    {
        auto infeasibleSolver = std::make_unique<Solver>();
        auto infeasibleEnv = infeasibleSolver->getEnvironment();
        infeasibleSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto infeasible = std::make_shared<Problem>(infeasibleEnv);
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5.0, 5.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Binary, 0.0, 1.0);
        infeasible->add(Variables { x, y, z });

        auto linearObjective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        linearObjective->add(std::make_shared<LinearTerm>(1.0, x));
        linearObjective->add(std::make_shared<LinearTerm>(1.0, y));
        infeasible->add(linearObjective);

        auto linear = [&](const std::string& name, std::vector<std::pair<double, VariablePtr>> terms, double upper)
        {
            auto C = std::make_shared<LinearConstraint>(name, SHOT_DBL_MIN, upper);

            for(auto& [coefficient, V] : terms)
                C->add(std::make_shared<LinearTerm>(coefficient, V));

            infeasible->add(C);
        };

        linear("upper", { { 1.0, x }, { -2.0, z } }, 0.0);
        linear("lower", { { -1.0, x }, { -2.0, z } }, 0.0);
        linear("off", { { 1.0, x }, { 10.0, z } }, 5.0);

        auto square = std::make_shared<QuadraticConstraint>("square", 1.0, SHOT_DBL_MAX);
        square->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        infeasible->add(square);

        auto ball = std::make_shared<QuadraticConstraint>("ball", SHOT_DBL_MIN, 30.0);
        ball->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        ball->add(std::make_shared<QuadraticTerm>(1.0, y, y));
        infeasible->add(ball);

        infeasible->finalize();

        if(!infeasibleSolver->setProblem(infeasible))
        {
            std::cout << "  The infeasible problem could not be set.\n";
            return (false);
        }

        if(!infeasibleEnv->results->isInfeasibilityProven)
        {
            std::cout << "  Presolve does not show that the problem is infeasible after folding.\n";
            passed = false;
        }

        // The constraint left without variables is the cause, with the edit that left it
        passed = hasFirstContradiction(infeasibleEnv, "Fixed variables folded", "square", "",
                     "Fixed variables folded: constraint square cannot be fulfilled (fold the fixed variable x).")
            && passed;
    }

    return (passed);
}

namespace
{

// A problem with two redundant constraints, a redundant side, a protected redundant constraint, a constraint that is
// not defined everywhere in the box, a fixed variable in two nonlinear constraints, and two equalities with only fixed
// variables
ProblemPtr createReductionModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "reductions";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 3.0);
    auto v = std::make_shared<Variable>("v", E_VariableType::Real, 0.0, 4.0);
    auto f = std::make_shared<Variable>("f", E_VariableType::Real, 2.0, 2.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    auto g = std::make_shared<Variable>("g", E_VariableType::Real, 3.0, 3.0);
    problem->add(Variables { x, y, v, f, b, g });

    auto variable = [](const VariablePtr& V) { return (std::make_shared<ExpressionVariable>(V)); };

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y));
    objective->add(std::make_shared<LinearTerm>(-1.0, v));
    objective->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(objective);

    // x^2 + y^2 <= 100 and x * y + x * v <= 50 hold everywhere in the box
    auto r1 = std::make_shared<QuadraticConstraint>("r1", SHOT_DBL_MIN, 100.0);
    r1->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    r1->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(r1);

    auto r2 = std::make_shared<QuadraticConstraint>("r2", SHOT_DBL_MIN, 50.0);
    r2->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    r2->add(std::make_shared<QuadraticTerm>(1.0, x, v));
    problem->add(r2);

    // -50 <= exp(x) + y^2 <= 10, whose lower side holds everywhere, so that the constraint becomes convex
    auto s1 = std::make_shared<NonlinearConstraint>("s1", -50.0, 10.0);
    s1->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    s1->add(std::make_shared<ExpressionExp>(variable(x)));
    problem->add(s1);

    // The same as r1, but protected
    auto p1 = std::make_shared<QuadraticConstraint>("p1", SHOT_DBL_MIN, 100.0);
    p1->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    p1->add(std::make_shared<QuadraticTerm>(1.0, y, v));
    p1->setPresolveProtected();
    problem->add(p1);

    // log(v) <= 10 holds where log(v) is defined, but it also keeps v > 0
    auto d1 = std::make_shared<NonlinearConstraint>("d1", SHOT_DBL_MIN, 10.0);
    d1->add(std::make_shared<ExpressionLog>(variable(v)));
    problem->add(d1);

    // f * x * y + y <= 4 and f * x^2 + b >= 5, with f = 2, become 2 * x * y + y <= 4 and 2 * x^2 + b >= 5
    auto n1 = std::make_shared<NonlinearConstraint>("n1", SHOT_DBL_MIN, 4.0);
    n1->add(std::make_shared<MonomialTerm>(1.0, Variables { f, x, y }));
    n1->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(n1);

    auto n2 = std::make_shared<NonlinearConstraint>("n2", 5.0, SHOT_DBL_MAX);
    n2->add(std::make_shared<ExpressionProduct>(variable(f), std::make_shared<ExpressionSquare>(variable(x))));
    n2->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(n2);

    // An equality is kept: x + b - f = 0, i.e., x + b = 2, which tightens x to [1, 2]
    auto e1 = std::make_shared<LinearConstraint>("e1", 0.0, 0.0);
    e1->add(std::make_shared<LinearTerm>(1.0, x));
    e1->add(std::make_shared<LinearTerm>(1.0, b));
    e1->add(std::make_shared<LinearTerm>(-1.0, f));
    problem->add(e1);

    // f + g = 5 and f^2 + g = 7 hold for f = 2 and g = 3, so they are removed
    auto e2 = std::make_shared<LinearConstraint>("e2", 5.0, 5.0);
    e2->add(std::make_shared<LinearTerm>(1.0, f));
    e2->add(std::make_shared<LinearTerm>(1.0, g));
    problem->add(e2);

    auto e3 = std::make_shared<QuadraticConstraint>("e3", 7.0, 7.0);
    e3->add(std::make_shared<QuadraticTerm>(1.0, f, f));
    e3->add(std::make_shared<LinearTerm>(1.0, g));
    problem->add(e3);

    problem->finalize();
    return (problem);
}

// Binary variables in nonlinear constraints whose big-M coefficients presolve can tighten, sharing the variables x and
// y and the binary z1
ProblemPtr createBigMModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "bigm";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 2.0);
    auto z1 = std::make_shared<Variable>("z1", E_VariableType::Binary, 0.0, 1.0);
    auto z2 = std::make_shared<Variable>("z2", E_VariableType::Binary, 0.0, 1.0);
    auto z3 = std::make_shared<Variable>("z3", E_VariableType::Binary, 0.0, 1.0);
    auto z4 = std::make_shared<Variable>("z4", E_VariableType::Binary, 0.0, 1.0);
    problem->add(Variables { x, y, z1, z2, z3, z4 });

    auto variable = [](const VariablePtr& V) { return (std::make_shared<ExpressionVariable>(V)); };

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y));
    objective->add(std::make_shared<LinearTerm>(1.0, z1));
    objective->add(std::make_shared<LinearTerm>(-0.5, z2));
    objective->add(std::make_shared<LinearTerm>(-1.0, z3));
    objective->add(std::make_shared<LinearTerm>(-1.0, z4));
    problem->add(objective);

    // x^2 + y^2 + 8 * z1 <= 10 with x^2 + y^2 <= 8 becomes x^2 + y^2 + 6 * z1 <= 8
    auto c1 = std::make_shared<QuadraticConstraint>("c1", SHOT_DBL_MIN, 10.0);
    c1->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    c1->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    c1->add(std::make_shared<LinearTerm>(8.0, z1));
    problem->add(c1);

    // x * y + 5 * z1 - 20 * z2 <= 3 with x * y + 5 * z1 <= 9 becomes x * y + 5 * z1 - 6 * z2 <= 3, and the coefficient
    // of z1 cannot be tightened
    auto c2 = std::make_shared<QuadraticConstraint>("c2", SHOT_DBL_MIN, 3.0);
    c2->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    c2->add(std::make_shared<LinearTerm>(5.0, z1));
    c2->add(std::make_shared<LinearTerm>(-20.0, z2));
    problem->add(c2);

    // exp(x) - 10 * z3 >= -5 with exp(x) >= 1 becomes exp(x) - 4 * z3 >= 1, which the problem holds as
    // -exp(x) + 4 * z3 <= -1
    auto c3 = std::make_shared<NonlinearConstraint>("c3", -5.0, SHOT_DBL_MAX);
    c3->add(std::make_shared<ExpressionExp>(variable(x)));
    c3->add(std::make_shared<LinearTerm>(-10.0, z3));
    problem->add(c3);

    // x * y + y^2 + 10 * z4 <= 9 with x * y + y^2 >= 0 is infeasible for z4 = 1, so z4 is fixed to 0
    auto c4 = std::make_shared<QuadraticConstraint>("c4", SHOT_DBL_MIN, 9.0);
    c4->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    c4->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    c4->add(std::make_shared<LinearTerm>(10.0, z4));
    problem->add(c4);

    // Kept: x * z2 + y - 10 * z2 <= 1.5 would become x * z2 + y - 2.5 * z2 <= 1.5 if z2 were not also in a nonlinear
    // term
    auto c5 = std::make_shared<QuadraticConstraint>("c5", SHOT_DBL_MIN, 1.5);
    c5->add(std::make_shared<QuadraticTerm>(1.0, x, z2));
    c5->add(std::make_shared<LinearTerm>(1.0, y));
    c5->add(std::make_shared<LinearTerm>(-10.0, z2));
    problem->add(c5);

    // 1 <= x^2 + 3 * z3 <= 20, whose upper side is redundant, so that the problem holds it as -x^2 - 3 * z3 <= -1,
    // which with x^2 >= 0 becomes -x^2 - z3 <= -1
    auto c6 = std::make_shared<QuadraticConstraint>("c6", 1.0, 20.0);
    c6->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    c6->add(std::make_shared<LinearTerm>(3.0, z3));
    problem->add(c6);

    // Kept: two-sided, 1 <= y^2 + 3 * z1 <= 5
    auto c9 = std::make_shared<QuadraticConstraint>("c9", 1.0, 5.0);
    c9->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    c9->add(std::make_shared<LinearTerm>(3.0, z1));
    problem->add(c9);

    // Kept: linear, which the MIP solver tightens itself
    auto c7 = std::make_shared<LinearConstraint>("c7", SHOT_DBL_MIN, 11.0);
    c7->add(std::make_shared<LinearTerm>(1.0, x));
    c7->add(std::make_shared<LinearTerm>(10.0, z1));
    problem->add(c7);

    // Kept: protected
    auto c8 = std::make_shared<QuadraticConstraint>("c8", SHOT_DBL_MIN, 10.0);
    c8->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    c8->add(std::make_shared<LinearTerm>(8.0, z2));
    c8->setPresolveProtected();
    problem->add(c8);

    problem->finalize();
    return (problem);
}

// Big-M constraints with coefficients so large that rounding matters: 0.5 * x^2 + 0.5 * x * y + 1e16 * z1 <= 1e16,
// where adding the upper bound 1 of the quadratic terms to 1e16 loses it, and w * y - 1e17 * z2 <= -1e16, whose
// tightened coefficient -1e16 - 0.5 is rounded to -1e16
ProblemPtr createLargeBigMModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "largebigm";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 1.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 1.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, -1e16, 0.5);
    auto z1 = std::make_shared<Variable>("z1", E_VariableType::Binary, 0.0, 1.0);
    auto z2 = std::make_shared<Variable>("z2", E_VariableType::Binary, 0.0, 1.0);
    problem->add(Variables { x, y, w, z1, z2 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, w));
    problem->add(objective);

    auto r1 = std::make_shared<QuadraticConstraint>("r1", SHOT_DBL_MIN, 1e16);
    r1->add(std::make_shared<QuadraticTerm>(0.5, x, x));
    r1->add(std::make_shared<QuadraticTerm>(0.5, x, y));
    r1->add(std::make_shared<LinearTerm>(1e16, z1));
    problem->add(r1);

    auto r2 = std::make_shared<QuadraticConstraint>("r2", SHOT_DBL_MIN, -1e16);
    r2->add(std::make_shared<QuadraticTerm>(1.0, w, y));
    r2->add(std::make_shared<LinearTerm>(-1e17, z2));
    problem->add(r2);

    problem->finalize();
    return (problem);
}

double getLinearCoefficient(const NumericConstraintPtr& constraint, const VariablePtr& variable)
{
    auto linear = std::dynamic_pointer_cast<LinearConstraint>(constraint);

    if(!linear)
        return (0.0);

    for(auto& T : linear->linearTerms)
    {
        if(T->variable == variable)
            return (T->coefficient);
    }

    return (0.0);
}

// Linear equalities with two variables, sharing variables through the nonlinear constraints: a cycle x = y, y = z and
// z = x; u = 3v, whose substitution would leave an almost cancelled coefficient in r5; integer pairs i2 = 2 * i1, which
// can be substituted, and 2 * i3 = 3 * i1, which cannot; binary variables b1 = b2; and a chain p = 1.2q, q = 1.2s
ProblemPtr createProportionalModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "proportional";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 4.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 4.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 4.0);
    auto u = std::make_shared<Variable>("u", E_VariableType::Real, 0.0, 10.0);
    auto v = std::make_shared<Variable>("v", E_VariableType::Real, 0.0, 10.0);
    auto i1 = std::make_shared<Variable>("i1", E_VariableType::Integer, 0.0, 6.0);
    auto i2 = std::make_shared<Variable>("i2", E_VariableType::Integer, 0.0, 6.0);
    auto i3 = std::make_shared<Variable>("i3", E_VariableType::Integer, 0.0, 6.0);
    auto b1 = std::make_shared<Variable>("b1", E_VariableType::Binary, 0.0, 1.0);
    auto b2 = std::make_shared<Variable>("b2", E_VariableType::Binary, 0.0, 1.0);
    auto p = std::make_shared<Variable>("p", E_VariableType::Real, 0.0, 2.0);
    auto q = std::make_shared<Variable>("q", E_VariableType::Real, 0.0, 2.0);
    auto w = std::make_shared<Variable>("s", E_VariableType::Real, 0.0, 2.0);
    auto g1 = std::make_shared<Variable>("g1", E_VariableType::Real, 1.0, 4.0);
    auto g2 = std::make_shared<Variable>("g2", E_VariableType::Real, 1.0, 4.0);
    auto h = std::make_shared<Variable>("h", E_VariableType::Real, 1.0, 4.0);
    problem->add(Variables { x, y, z, u, v, i1, i2, i3, b1, b2, p, q, w, g1, g2, h });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

    for(auto& V : { x, y, z, u, v, p, q, w, g1, g2, h })
        objective->add(std::make_shared<LinearTerm>(-1.0, V));

    for(auto& V : { i1, i2, i3, b1, b2 })
        objective->add(std::make_shared<LinearTerm>(0.5, V));

    problem->add(objective);

    auto addEquality = [&](const std::string& name, const VariablePtr& first, double firstCoefficient,
                           const VariablePtr& second, double secondCoefficient)
    {
        auto C = std::make_shared<LinearConstraint>(name, 0.0, 0.0);
        C->add(std::make_shared<LinearTerm>(firstCoefficient, first));
        C->add(std::make_shared<LinearTerm>(secondCoefficient, second));
        problem->add(C);
    };

    addEquality("e1", x, 1.0, y, -1.0);
    addEquality("e2", y, 1.0, z, -1.0);
    addEquality("e3", z, 1.0, x, -1.0);
    addEquality("e4", u, 1.0, v, -3.0);
    addEquality("e6", i2, 1.0, i1, -2.0);
    addEquality("e7", i3, 2.0, i1, -3.0);
    addEquality("e8", b1, 1.0, b2, -1.0);
    addEquality("e9", p, 1.0, q, -1.2);
    addEquality("e10", q, 1.0, w, -1.2);

    // g1 = 2 * g2 + 1
    addEquality("e11", g1, 1.0, g2, -2.0);
    problem->numericConstraints.back()->valueLHS = 1.0;
    problem->numericConstraints.back()->valueRHS = 1.0;

    // u - 3.000000000000001 * v + x <= 5, where u = 3v leaves the coefficient -8.9e-16 of v and v = u / 3 the
    // coefficient -2.2e-16 of u
    auto r5 = std::make_shared<LinearConstraint>("r5", SHOT_DBL_MIN, 5.0);
    r5->add(std::make_shared<LinearTerm>(1.0, u));
    r5->add(std::make_shared<LinearTerm>(-3.000000000000001, v));
    r5->add(std::make_shared<LinearTerm>(1.0, x));
    problem->add(r5);

    auto n1 = std::make_shared<QuadraticConstraint>("n1", SHOT_DBL_MIN, 20.0);
    n1->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    n1->add(std::make_shared<QuadraticTerm>(1.0, y, z));
    n1->add(std::make_shared<QuadraticTerm>(1.0, u, v));
    problem->add(n1);

    auto n2 = std::make_shared<QuadraticConstraint>("n2", 1.0, SHOT_DBL_MAX);
    n2->add(std::make_shared<QuadraticTerm>(1.0, i1, x));
    n2->add(std::make_shared<QuadraticTerm>(1.0, i2, y));
    n2->add(std::make_shared<QuadraticTerm>(1.0, i3, z));
    n2->add(std::make_shared<QuadraticTerm>(1.0, b1, x));
    n2->add(std::make_shared<QuadraticTerm>(1.0, b2, y));
    problem->add(n2);

    auto n3 = std::make_shared<QuadraticConstraint>("n3", SHOT_DBL_MIN, 6.0);
    n3->add(std::make_shared<QuadraticTerm>(1.0, p, q));
    n3->add(std::make_shared<QuadraticTerm>(1.0, q, w));
    n3->add(std::make_shared<QuadraticTerm>(1.0, b2, p));
    problem->add(n3);

    // -g1^0.5 * h^0.5 - g2^0.5 * h^0.5 <= -5 is convex, but would become an expression with either g1 or g2
    // substituted
    auto n4 = std::make_shared<NonlinearConstraint>("n4", SHOT_DBL_MIN, -5.0);

    for(auto& V : { g1, g2 })
    {
        n4->add(std::make_shared<SignomialTerm>(-1.0,
            SignomialElements(
                { std::make_shared<SignomialElement>(V, 0.5), std::make_shared<SignomialElement>(h, 0.5) })));
    }

    problem->add(n4);

    problem->finalize();
    return (problem);
}

// The composed factor from each eliminated variable to the representative still in the problem
std::vector<double> getComposedFactors(const ProblemPtr& problem)
{
    std::map<int, std::pair<int, double>> substitutionOf;

    for(auto& S : problem->eliminatedVariables)
        substitutionOf[S.variableIndex] = { S.representativeIndex, S.factor };

    std::vector<double> factors;

    for(auto& S : problem->eliminatedVariables)
    {
        int root = S.representativeIndex;
        double factor = S.factor;

        for(auto link = substitutionOf.find(root); link != substitutionOf.end(); link = substitutionOf.find(root))
        {
            root = link->second.first;
            factor *= link->second.second;
        }

        factors.push_back(factor);
    }

    return (factors);
}

} // namespace

// Presolve removes the redundant constraints, the constant equalities and the redundant side, folds the fixed variable,
// keeps the problem given by the user, and gives the same solution as without the reductions
bool presolveReductionsTest()
{
    bool passed = true;
    double objectiveValues[2] = { 0.0, 0.0 };

    for(int run = 0; run < 2; run++)
    {
        bool useReductions = (run == 0);

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.FoldFixedVariables.Use", useReductions);
        solver->updateSetting("Presolve.RedundantConstraints.Use", useReductions);
        solver->updateSetting("Presolve.BigM.Use", useReductions);
        solver->updateSetting("Presolve.ProportionalVariables.Use", useReductions);
        solver->updateSetting("Presolve.Monotonicity.Use", useReductions);
        solver->updateSetting("Presolve.Substitution.Use", useReductions);
        solver->updateSetting("Presolve.DefinedExpressions.Use", useReductions);
        // Bounds from optimality-based bound tightening depend on the LP solver, and those from probing would remove
        // more constraints
        solver->updateSetting("Presolve.OptimalityBased.Use", false);
        solver->updateSetting("Presolve.Probing.Use", false);

        auto problem = createReductionModel(env);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto summary = solver->getPresolveSummary().originalProblem;

        if(useReductions)
        {
            for(const std::string name : { "r1", "r2", "e2", "e3" })
            {
                if(getConstraint(presolved, name))
                {
                    std::cout << "  The redundant constraint " << name << " is not removed.\n";
                    passed = false;
                }
            }

            for(const std::string name : { "s1", "p1", "d1", "n1", "n2", "e1" })
            {
                if(!getConstraint(presolved, name))
                {
                    std::cout << "  The constraint " << name << " is removed.\n";
                    passed = false;
                }
            }

            auto s1 = getConstraint(presolved, "s1");

            if(s1 && (s1->valueLHS != SHOT_DBL_MIN || s1->valueRHS != 10.0))
            {
                std::cout << "  The redundant side of s1 is not removed.\n";
                passed = false;
            }

            if(presolved->allVariables[3]->properties.isNonlinear)
            {
                std::cout << "  The fixed variable is not folded.\n";
                passed = false;
            }

            if(summary.numberOfRemovedConstraints != 4 || summary.numberOfRemovedConstraintSides != 1
                || summary.numberOfFoldedVariables != 1 || summary.numberOfRounds < 1)
            {
                std::cout << "  The summary has " << summary.numberOfRemovedConstraints << " removed constraints, "
                          << summary.numberOfRemovedConstraintSides << " sides, " << summary.numberOfFoldedVariables
                          << " folded variables and " << summary.numberOfRounds << " rounds.\n";
                passed = false;
            }
        }
        else if(summary.numberOfRounds != 0 || presolved->numericConstraints.size() != 10)
        {
            std::cout << "  The reductions are performed although they are off.\n";
            passed = false;
        }

        // The problem given by the user keeps all its constraints
        if(problem->numericConstraints.size() != 10 || !problem->allVariables[3]->properties.isNonlinear)
        {
            std::cout << "  The problem given by the user has changed.\n";
            passed = false;
        }

        if(!solver->solveProblem())
        {
            std::cout << "  The problem could not be solved.\n";
            return (false);
        }

        objectiveValues[run] = solver->getPrimalSolution().objValue;
    }

    if(std::abs(objectiveValues[0] - objectiveValues[1]) > 1e-6)
    {
        std::cout << "  The objective values with and without the reductions differ: " << objectiveValues[0] << " and "
                  << objectiveValues[1] << ".\n";
        passed = false;
    }

    return (passed);
}

// The edit that tightens a coefficient together with its side, and big-M tightening in presolve, which tightens the
// coefficients of binary variables in one-sided nonlinear constraints, fixes a binary variable and gives the same
// solution as without it
bool presolveBigMTest()
{
    bool passed = true;

    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = createBigMModel(env);
        auto copy = problem->createPresolveCopy();

        using S = E_PresolveEditStatus;
        using Side = E_ConstraintSide;

        auto result = copy->applyPresolveEdits({
            PresolveEdit::tightenCoefficientAndSide(getConstraint(copy, "c1"), 2, 6.0, Side::Upper, 8.0),
            PresolveEdit::tightenCoefficientAndSide(getConstraint(copy, "c1"), 2, 5.0, Side::Upper, 7.0), // twice
            PresolveEdit::tightenCoefficientAndSide(getConstraint(copy, "c2"), 3, -6.0, Side::Upper, 4.0), // looser
            PresolveEdit::tightenCoefficientAndSide(getConstraint(copy, "c9"), 2, 1.0, Side::Lower, 1.0), // two-sided
            PresolveEdit::tightenCoefficientAndSide(getConstraint(copy, "c3"), 2, 1.0, Side::Lower, 1.0), // not in it
            PresolveEdit::tightenCoefficientAndSide(getConstraint(copy, "c8"), 3, 6.0, Side::Upper, 8.0) // protected
        });

        passed = hasStatuses(result, { S::Applied, S::Rejected, S::Rejected, S::Rejected, S::Rejected, S::Protected },
                     "tightening coefficients")
            && passed;

        auto c1 = getConstraint(copy, "c1");

        if(result.numberOfChangedCoefficients != 1 || c1->valueRHS != 8.0
            || getLinearCoefficient(c1, copy->allVariables[2]) != 6.0)
        {
            std::cout << "  The coefficient and side of c1 are not tightened.\n";
            passed = false;
        }

        if(getConstraint(problem, "c1")->valueRHS != 10.0)
        {
            std::cout << "  The problem given by the user has changed.\n";
            passed = false;
        }
    }

    // With large coefficients, the tightened constraints still allow the points (x, y, z1) = (1, 1, 0) and
    // (w, y, z2) = (0.5, 1, 1) of the original ones
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        solver->updateSetting("Presolve.OptimalityBased.Use", false);

        auto problem = createLargeBigMModel(env);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem with large coefficients could not be set.\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto& V = presolved->allVariables;

        // For z1 = 0, the quadratic terms are 1 at (x, y) = (1, 1)
        auto r1 = getConstraint(presolved, "r1");

        if(r1 && r1->valueRHS < 1.0)
        {
            std::cout << "  r1 cuts off a feasible point: its right-hand side is " << r1->valueRHS << ".\n";
            passed = false;
        }

        // For z2 = 1, w * y is 0.5 at (w, y) = (0.5, 1), so the right-hand side minus the coefficient of z2 has to be
        // at least 0.5
        auto r2 = getConstraint(presolved, "r2");

        if(r2 && r2->valueRHS - getLinearCoefficient(r2, V[4]) < 0.5)
        {
            std::cout << "  r2 cuts off a feasible point: for z2 = 1 it gives w * y <= "
                      << r2->valueRHS - getLinearCoefficient(r2, V[4]) << ".\n";
            passed = false;
        }
    }

    double objectiveValues[2] = { 0.0, 0.0 };

    for(int run = 0; run < 2; run++)
    {
        bool useBigM = (run == 0);

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.BigM.Use", useBigM);

        // Bound tightening would change the bounds of g and fix z4 itself
        solver->updateSetting("Presolve.FeasibilityBased.Use", false);
        solver->updateSetting("Presolve.OptimalityBased.Use", false);

        auto problem = createBigMModel(env);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto summary = solver->getPresolveSummary().originalProblem;
        auto& V = presolved->allVariables;

        // The values have the margin of the tolerances
        auto isTightened = [&](const std::string& name, const VariablePtr& variable, double coefficient, double side)
        {
            auto C = getConstraint(presolved, name);

            if(!C)
            {
                std::cout << "  " << name << " is removed.\n";
                return (false);
            }

            double value = (C->valueRHS < SHOT_DBL_MAX) ? C->valueRHS : C->valueLHS;

            if(std::abs(getLinearCoefficient(C, variable) - coefficient) < 1e-6 && std::abs(value - side) < 1e-6)
                return (true);

            std::cout << "  " << name << " has the coefficient " << getLinearCoefficient(C, variable)
                      << " and the side " << value << ".\n";
            return (false);
        };

        if(useBigM)
        {
            passed = isTightened("c1", V[2], 6.0, 8.0) && passed;
            passed = isTightened("c2", V[3], -6.0, 3.0) && passed;
            passed = isTightened("c2", V[2], 5.0, 3.0) && passed;
            passed = isTightened("c3", V[4], 4.0, -1.0) && passed;
            passed = isTightened("c5", V[3], -10.0, 1.5) && passed;
            passed = isTightened("c6", V[4], -1.0, -1.0) && passed;
            passed = isTightened("c7", V[2], 10.0, 11.0) && passed;
            passed = isTightened("c8", V[3], 8.0, 10.0) && passed;

            if(V[5]->upperBound != 0.0)
            {
                std::cout << "  z4 is not fixed to 0.\n";
                passed = false;
            }

            auto c9 = getConstraint(presolved, "c9");

            if(!c9 || c9->valueLHS != 1.0 || c9->valueRHS != 5.0 || getLinearCoefficient(c9, V[2]) != 3.0)
            {
                std::cout << "  The two-sided constraint c9 has changed.\n";
                passed = false;
            }

            if(summary.numberOfTightenedCoefficients != 4)
            {
                std::cout << "  The summary has " << summary.numberOfTightenedCoefficients
                          << " tightened coefficients.\n";
                passed = false;
            }
        }
        else
        {
            passed = isTightened("c1", V[2], 8.0, 10.0) && passed;

            if(summary.numberOfTightenedCoefficients != 0)
            {
                std::cout << "  Coefficients are tightened although big-M tightening is off.\n";
                passed = false;
            }
        }

        // The problem given by the user keeps its coefficients, but gets the bound of z4, which holds for every
        // feasible point
        if(getLinearCoefficient(getConstraint(problem, "c1"), problem->allVariables[2]) != 8.0
            || getConstraint(problem, "c6")->valueRHS != 20.0)
        {
            std::cout << "  The problem given by the user has changed.\n";
            passed = false;
        }

        if(!solver->solveProblem())
        {
            std::cout << "  The problem could not be solved.\n";
            return (false);
        }

        objectiveValues[run] = solver->getPrimalSolution().objValue;
    }

    if(std::abs(objectiveValues[0] - objectiveValues[1]) > 1e-6)
    {
        std::cout << "  The objective values with and without big-M tightening differ: " << objectiveValues[0]
                  << " and " << objectiveValues[1] << ".\n";
        passed = false;
    }

    return (passed);
}

// Substitutions remove their defining equality only when applied, and a cycle of them leaves an identity, which is
// removed, a contradiction, or a constraint in one variable. In presolve, proportional variables are substituted in
// rounds, except for a pair whose substitution would leave an almost cancelled coefficient, integer pairs without an
// integer factor, and chains whose composed factor is too large, and the solution is the same as without it.
bool presolveProportionalVariablesTest()
{
    bool passed = true;
    using S = E_PresolveEditStatus;

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
    auto problem = createProportionalModel(env);

    // x = y and z = y close the cycle, so that z - x = 0 becomes the identity 0 = 0, and a rejected substitution keeps
    // its equality
    {
        auto copy = problem->createPresolveCopy();
        auto result = copy->applyPresolveEdits({
            PresolveEdit::substituteVariable(0, 1, 1.0, 0.0, getConstraint(copy, "e1")),
            PresolveEdit::substituteVariable(2, 1, 1.0, 0.0, getConstraint(copy, "e2")),
            PresolveEdit::substituteVariable(4, 3, 0.0, 0.0, getConstraint(copy, "e4")) // the factor 0 is rejected
        });

        passed = hasStatuses(result, { S::Applied, S::Applied, S::Rejected }, "identity") && passed;

        if(getConstraint(copy, "e1") || getConstraint(copy, "e2") || getConstraint(copy, "e3")
            || !getConstraint(copy, "e4") || result.numberOfRemovedConstraints != 3
            || result.numberOfSubstitutedVariables != 2)
        {
            std::cout << "  The cycle removes " << result.numberOfRemovedConstraints << " constraints.\n";
            passed = false;
        }
    }

    // With z - x = 1 instead, the cycle leaves the contradiction 0 = 1, which is kept
    {
        auto copy = problem->createPresolveCopy();
        auto e3 = getConstraint(copy, "e3");
        e3->valueLHS = 1.0;
        e3->valueRHS = 1.0;

        auto result = copy->applyPresolveEdits({
            PresolveEdit::substituteVariable(0, 1, 1.0, 0.0, getConstraint(copy, "e1")),
            PresolveEdit::substituteVariable(2, 1, 1.0, 0.0, getConstraint(copy, "e2")),
        });

        passed = hasStatuses(result, { S::Applied, S::Infeasible }, "contradiction") && passed;

        // The contradiction empties no domain, but is counted with the bound contradictions, which stop presolve
        if(!result.isInfeasible || !getConstraint(copy, "e3") || copy->numberOfBoundContradictions != 1)
        {
            std::cout << "  The contradiction is not shown.\n";
            passed = false;
        }
    }

    // With z - 2x = 0 instead, the cycle leaves -y = 0, which is kept for bound tightening to fix y
    {
        auto copy = problem->createPresolveCopy();
        auto e3 = std::dynamic_pointer_cast<LinearConstraint>(getConstraint(copy, "e3"));

        for(auto& T : e3->linearTerms)
        {
            if(T->variable == copy->allVariables[0])
                T->coefficient = -2.0;
        }

        auto result = copy->applyPresolveEdits({
            PresolveEdit::substituteVariable(0, 1, 1.0, 0.0, getConstraint(copy, "e1")),
            PresolveEdit::substituteVariable(2, 1, 1.0, 0.0, getConstraint(copy, "e2")),
        });

        passed = hasStatuses(result, { S::Applied, S::Applied }, "one variable") && passed;

        if(!getConstraint(copy, "e3") || e3->linearTerms.size() != 1 || e3->linearTerms[0]->coefficient != -1.0)
        {
            std::cout << "  The constraint in one variable is not kept.\n";
            passed = false;
        }
    }

    double objectiveValues[2] = { 0.0, 0.0 };

    for(int run = 0; run < 3; run++)
    {
        bool useSubstitution = (run != 1);

        auto runSolver = createTestSolver();
        auto runEnv = runSolver->getEnvironment();
        runSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        runSolver->updateSetting("Presolve.ProportionalVariables.Use", useSubstitution);
        runSolver->updateSetting("Presolve.OptimalityBased.Use", false);

        // Otherwise, a variable of the signomial constraint is fixed where the constraints and the objective are
        // monotone in it, and the constraint whose convexity is checked is removed
        runSolver->updateSetting("Presolve.Monotonicity.Use", false);
        // The problem is nonconvex, so that the runs are only compared once the gaps are closed
        runSolver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
        runSolver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);

        // The third run only allows factors in [1 / 1.3, 1.3], so that one of p = 1.2q and q = 1.2s is kept
        if(run == 2)
            runSolver->updateSetting("Presolve.ProportionalVariables.MaxFactor", 1.3);

        auto runProblem = createProportionalModel(runEnv);

        if(!runSolver->setProblem(runProblem))
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        auto presolved = runSolver->getPresolvedProblem();
        auto summary = runSolver->getPresolveSummary().originalProblem;

        auto isKept = [&](const std::string& name, bool expected)
        {
            if((getConstraint(presolved, name) != nullptr) == expected)
                return (true);

            std::cout << "  Run " << run << ": " << name << (expected ? " is removed" : " is kept") << ".\n";
            return (false);
        };

        if(run == 0)
        {
            for(const std::string name : { "e1", "e2", "e3", "e6", "e8", "e9", "e10" })
                passed = isKept(name, false) && passed;

            for(const std::string name : { "e4", "e7", "e11", "r5", "n1", "n2", "n3", "n4" })
                passed = isKept(name, true) && passed;

            if(auto n4 = getConstraint(presolved, "n4"); !n4 || n4->properties.convexity != E_Convexity::Convex)
            {
                std::cout << "  The constraint with the signomial terms is not convex.\n";
                passed = false;
            }

            if(summary.numberOfSubstitutedVariables != 6)
            {
                std::cout << "  The summary has " << summary.numberOfSubstitutedVariables
                          << " substituted variables.\n";
                passed = false;
            }
        }
        else if(run == 1 && (summary.numberOfSubstitutedVariables != 0 || presolved->eliminatedVariables.size() > 0))
        {
            std::cout << "  Variables are substituted although the reduction is off.\n";
            passed = false;
        }
        else if(run == 2)
        {
            for(double factor : getComposedFactors(presolved))
            {
                if(std::abs(factor) > 1.3 + 1e-12 || std::abs(factor) < 1.0 / 1.3 - 1e-12)
                {
                    std::cout << "  A composed factor " << factor << " exceeds the limit.\n";
                    passed = false;
                }
            }

            if(!getConstraint(presolved, "e9") && !getConstraint(presolved, "e10"))
            {
                std::cout << "  The chain with a too large composed factor is substituted.\n";
                passed = false;
            }
        }

        // The problem given by the user keeps all its constraints
        if(runProblem->numericConstraints.size() != 15 || runProblem->eliminatedVariables.size() > 0)
        {
            std::cout << "  The problem given by the user has changed.\n";
            passed = false;
        }

        if(run == 2)
            continue;

        if(!runSolver->solveProblem())
        {
            std::cout << "  The problem could not be solved.\n";
            return (false);
        }

        objectiveValues[run] = runSolver->getPrimalSolution().objValue;

        // The solution has values for the eliminated variables that fulfil the equalities of the original problem
        auto point = runSolver->getPrimalSolution().point;

        if(std::abs(point[0] - point[1]) > 1e-6 || std::abs(point[1] - point[2]) > 1e-6
            || std::abs(point[6] - 2.0 * point[5]) > 1e-6 || std::abs(point[8] - point[9]) > 1e-6
            || std::abs(point[10] - 1.2 * point[11]) > 1e-6 || std::abs(point[11] - 1.2 * point[12]) > 1e-6)
        {
            std::cout << "  Run " << run << ": the solution does not fulfil the equalities.\n";
            passed = false;
        }
    }

    // Each run can end with a primal solution that is worse than the optimal one by the relative gap tolerance
    double difference = std::abs(objectiveValues[0] - objectiveValues[1]);
    std::cout << "  Difference between the objective values with and without the substitutions: " << difference
              << ".\n";

    if(difference > 1e-6 * std::max(1.0, std::abs(objectiveValues[1])))
    {
        std::cout << "  The objective values with and without the substitutions differ too much: " << objectiveValues[0]
                  << " and " << objectiveValues[1] << ".\n";
        passed = false;
    }

    return (passed);
}

// x, w, y, u, v and n are in nonlinear terms that share them. With min x - w - n + t + q:
// - x is fixed to 1, since c1 is nondecreasing in it and the objective strictly increases,
// - n is fixed to 10, since c5 is nonincreasing in it and the objective strictly decreases,
// - v is fixed to 0, since c3 is nondecreasing in it and it is not in the objective, which keeps one optimum,
// - u is fixed to 2 in the second round, when folding v leaves only c2, which is nonincreasing in it,
// - w is kept, since c1 is nondecreasing in it and the objective decreases, and it is in the two-sided c4,
// - y is kept, since c2 and c6 have opposite signs,
// - t is kept, since it is in the two-sided c4,
// - s is kept, since its lower bound is infinite,
// - q is kept, since sqrt(q) is not differentiable at 0,
// - e and m are fixed to 0, since they are in no constraint and not in the objective, which keeps one optimum, also
//   if their bounds are infinite (m is an integer).
// With maximize, the objective is negated, which gives the same fixings.
ProblemPtr createMonotonicityModel(EnvironmentPtr env, bool isMaximize)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "monotonicity";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 1.0, 3.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 5.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 4.0);
    auto u = std::make_shared<Variable>("u", E_VariableType::Real, 1.0, 2.0);
    auto v = std::make_shared<Variable>("v", E_VariableType::Real, 0.0, 2.0);
    auto n = std::make_shared<Variable>("n", E_VariableType::Integer, 0.0, 10.0);
    auto t = std::make_shared<Variable>("t", E_VariableType::Real, 0.0, 1.0);
    auto s = std::make_shared<Variable>("s", E_VariableType::Real, -1e50, 1e50);
    auto q = std::make_shared<Variable>("q", E_VariableType::Real, 0.0, 4.0);
    auto e = std::make_shared<Variable>("e", E_VariableType::Real, SHOT_DBL_MIN, SHOT_DBL_MAX);
    auto m = std::make_shared<Variable>("m", E_VariableType::Integer, SHOT_DBL_MIN, SHOT_DBL_MAX);
    problem->add(Variables { x, y, w, u, v, n, t, s, q, e, m });

    double sign = isMaximize ? -1.0 : 1.0;
    auto objective = std::make_shared<LinearObjectiveFunction>(
        isMaximize ? E_ObjectiveFunctionDirection::Maximize : E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(sign, x));
    objective->add(std::make_shared<LinearTerm>(-sign, w));
    objective->add(std::make_shared<LinearTerm>(-sign, n));
    objective->add(std::make_shared<LinearTerm>(sign, t));
    objective->add(std::make_shared<LinearTerm>(sign, q));
    problem->add(objective);

    // x * y + x * w <= 20
    auto c1 = std::make_shared<QuadraticConstraint>("c1", SHOT_DBL_MIN, 20.0);
    c1->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    c1->add(std::make_shared<QuadraticTerm>(1.0, x, w));
    problem->add(c1);

    // y * u >= 1
    auto c2 = std::make_shared<QuadraticConstraint>("c2", 1.0, SHOT_DBL_MAX);
    c2->add(std::make_shared<QuadraticTerm>(1.0, y, u));
    problem->add(c2);

    // v^2 + v * u <= 6
    auto c3 = std::make_shared<QuadraticConstraint>("c3", SHOT_DBL_MIN, 6.0);
    c3->add(std::make_shared<QuadraticTerm>(1.0, v, v));
    c3->add(std::make_shared<QuadraticTerm>(1.0, v, u));
    problem->add(c3);

    // 1 <= w + t <= 3
    auto c4 = std::make_shared<LinearConstraint>("c4", 1.0, 3.0);
    c4->add(std::make_shared<LinearTerm>(1.0, w));
    c4->add(std::make_shared<LinearTerm>(1.0, t));
    problem->add(c4);

    // n * u >= 0
    auto c5 = std::make_shared<QuadraticConstraint>("c5", 0.0, SHOT_DBL_MAX);
    c5->add(std::make_shared<QuadraticTerm>(1.0, n, u));
    problem->add(c5);

    // s + y <= 4
    auto c6 = std::make_shared<LinearConstraint>("c6", SHOT_DBL_MIN, 4.0);
    c6->add(std::make_shared<LinearTerm>(1.0, s));
    c6->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(c6);

    // sqrt(q) + y <= 6
    auto c7 = std::make_shared<NonlinearConstraint>("c7", SHOT_DBL_MIN, 6.0);
    c7->add(std::make_shared<ExpressionSquareRoot>(std::make_shared<ExpressionVariable>(q)));
    c7->add(std::make_shared<LinearTerm>(1.0, y));
    problem->add(c7);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

// The bounds before the first edit that only keeps some optimal solutions are the ones copied to the problem given by
// the user. In presolve, variables are fixed where the constraints and the objective are monotone in them, with
// Presolve.DualReductions deciding whether a fixing that only keeps one optimal solution is used, and the solution is
// the same as without it.
bool presolveMonotonicityTest()
{
    bool passed = true;

    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = createMonotonicityModel(env, false);
        auto copy = problem->createPresolveCopy();

        using S = E_PresolveEditStatus;
        using C = E_PresolveReductionClass;

        auto result = copy->applyPresolveEdits({
            PresolveEdit::tightenVariableBounds(1, 0.5, 5.0), // y, holds for every feasible point
            PresolveEdit::tightenVariableBounds(0, 1.0, 3.0, C::AllOptima), // x, not tighter, so no snapshot
            PresolveEdit::tightenVariableBounds(2, 0.0, 3.0), // w, still before the snapshot
            PresolveEdit::tightenVariableBounds(0, 1.0, 1.0, C::AllOptima), // x, the snapshot is taken here
            PresolveEdit::tightenVariableBounds(4, 0.0, 0.0, C::OneOptimum), // v
            PresolveEdit::tightenVariableBounds(3, 1.0, 1.5) // u, after the snapshot
        });

        passed = hasStatuses(result, { S::Applied, S::Unchanged, S::Applied, S::Applied, S::Applied, S::Applied },
                     "bounds of different classes")
            && passed;

        if(!copy->hasNonGlobalBounds())
        {
            std::cout << "  The bounds before the first fixing are not saved.\n";
            passed = false;
        }

        copy->copyGlobalBoundsTo(problem);
        auto& V = problem->allVariables;

        if(V[1]->lowerBound != 0.5 || V[2]->upperBound != 3.0 || V[0]->upperBound != 3.0 || V[4]->upperBound != 2.0
            || V[3]->upperBound != 2.0)
        {
            std::cout << "  The problem given by the user has the bounds x <= " << V[0]->upperBound
                      << ", y >= " << V[1]->lowerBound << ", w <= " << V[2]->upperBound << ", u <= " << V[3]->upperBound
                      << " and v <= " << V[4]->upperBound << ", instead of only those from before the fixings.\n";
            passed = false;
        }

        if(!V[1]->properties.hasLowerBoundBeenTightened || V[0]->properties.hasUpperBoundBeenTightened)
        {
            std::cout << "  The problem given by the user has the wrong bounds marked as tightened.\n";
            passed = false;
        }
    }

    // The runs: minimize with all reductions, maximize the negated objective, only those that keep all optimal
    // solutions, and without monotonicity
    struct Run
    {
        bool isMaximize;
        int dualReductions;
        bool useMonotonicity;
        std::vector<std::pair<int, double>> fixed;
    };

    std::vector<Run> runs
        = { { false, 2, true, { { 0, 1.0 }, { 5, 10.0 }, { 4, 0.0 }, { 3, 2.0 }, { 9, 0.0 }, { 10, 0.0 } } },
              { true, 2, true, { { 0, 1.0 }, { 5, 10.0 }, { 4, 0.0 }, { 3, 2.0 }, { 9, 0.0 }, { 10, 0.0 } } },
              { false, 1, true, { { 0, 1.0 }, { 5, 10.0 } } }, { false, 2, false, { } } };

    std::vector<std::string> names = { "x", "y", "w", "u", "v", "n", "t", "s", "q", "e", "m" };
    VectorDouble objectiveValues;

    for(auto& R : runs)
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.Monotonicity.Use", R.useMonotonicity);
        solver->updateSetting("Presolve.DualReductions", R.dualReductions);

        // The NLP solver fails at sqrt(q) for q = 0, which the dual problem does not need
        solver->updateSetting("Primal.FixedInteger.Use", false);
        solver->updateSetting("Primal.PolishSolution.NumberOfPoints", 0);

        auto problem = createMonotonicityModel(env, R.isMaximize);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto summary = solver->getPresolveSummary().originalProblem;
        std::string run = std::string(R.isMaximize ? "maximize" : "minimize")
            + ", Presolve.DualReductions = " + std::to_string(R.dualReductions)
            + ", Presolve.Monotonicity.Use = " + (R.useMonotonicity ? "true" : "false");

        for(size_t k = 0; k < names.size(); k++)
        {
            auto& V = presolved->allVariables[k];
            auto fixed = std::find_if(R.fixed.begin(), R.fixed.end(), [k](auto& F) { return (F.first == (int)k); });
            bool isFixed = (V->lowerBound == V->upperBound);

            if(fixed != R.fixed.end() && (!isFixed || V->lowerBound != fixed->second))
            {
                std::cout << "  " << names[k] << " is not fixed to " << fixed->second << " (" << run
                          << "), but has the bounds [" << V->lowerBound << ", " << V->upperBound << "].\n";
                passed = false;
            }
            else if(fixed == R.fixed.end() && isFixed)
            {
                std::cout << "  " << names[k] << " is fixed to " << V->lowerBound << " (" << run << ").\n";
                passed = false;
            }

            // The problem given by the user only gets the bounds that hold for every feasible point
            auto& original = problem->allVariables[k];

            if(original->lowerBound == original->upperBound)
            {
                std::cout << "  " << names[k] << " is fixed in the problem given by the user (" << run << ").\n";
                passed = false;
            }
        }

        int numberOfFixed = 0;
        bool hasStep = false;

        for(auto& S : summary.steps)
        {
            if(S.type != E_PresolveStepType::Monotonicity)
                continue;

            hasStep = true;
            numberOfFixed += S.numberOfTightenedVariables;
        }

        if(hasStep != R.useMonotonicity || numberOfFixed != static_cast<int>(R.fixed.size()))
        {
            std::cout << "  The summary has " << numberOfFixed << " fixed variables (" << run << ").\n";
            passed = false;
        }

        if(!solver->solveProblem())
        {
            std::cout << "  The problem could not be solved (" << run << ").\n";
            return (false);
        }

        for(size_t k = 0; k < names.size(); k++)
        {
            auto& original = problem->allVariables[k];

            if(original->lowerBound == original->upperBound)
            {
                std::cout << "  " << names[k] << " is fixed in the problem given by the user after the solution ("
                          << run << ").\n";
                passed = false;
            }
        }

        double objectiveValue = solver->getPrimalSolution().objValue;
        objectiveValues.push_back(R.isMaximize ? -objectiveValue : objectiveValue);
    }

    for(size_t i = 0; i < objectiveValues.size(); i++)
    {
        if(std::abs(objectiveValues[i] - (-12.0)) > 1e-6)
        {
            std::cout << "  Run " << i << " has the objective value " << objectiveValues[i] << " instead of -12.\n";
            passed = false;
        }
    }

    return (passed);
}

namespace
{

// A model with variables defined by nonlinear equalities that share the variables x and y:
//   min t1 + z + 0.1 * t6 - x
//   d1: t1 - x^2 - y^2 = 0           substituted in the objective and c1, also though c1 implies t1 <= 6
//   d2: t2 - x^2 - 2 * x * y - y^2 = 0  substituted in c2
//   d3: t3 - x^2 - z^2 = 0           kept, since x^2 + z^2 is not within the bounds [0, 1] of t3, also over the
//                                    bounds x in [-1, 1] and z in [0, 1] that it implies
//   d4: t4 - x * y = 0               kept, since c4 would become nonconvex
//   d6: t6 - exp(x) = 0              substituted in the objective, in the round after d1
//   c1: t1 + z <= 6
//   c2: t2 - z <= 1
//   c3: t3 + x <= 2
//   c4: t4 + z <= 2.5
ProblemPtr createDefinitionModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "definitions";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 3.0);
    auto t1 = std::make_shared<Variable>("t1", E_VariableType::Real, -1e50, 1e50);
    auto t2 = std::make_shared<Variable>("t2", E_VariableType::Real, -1e50, 1e50);
    auto t3 = std::make_shared<Variable>("t3", E_VariableType::Real, 0.0, 1.0);
    auto t4 = std::make_shared<Variable>("t4", E_VariableType::Real, -1e50, 1e50);
    auto t6 = std::make_shared<Variable>("t6", E_VariableType::Real, -1e50, 1e50);
    problem->add(Variables { x, y, z, t1, t2, t3, t4, t6 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, t1));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    objective->add(std::make_shared<LinearTerm>(0.1, t6));
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    problem->add(objective);

    auto d1 = std::make_shared<QuadraticConstraint>("d1", 0.0, 0.0);
    d1->add(std::make_shared<LinearTerm>(1.0, t1));
    d1->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
    d1->add(std::make_shared<QuadraticTerm>(-1.0, y, y));
    problem->add(d1);

    auto d2 = std::make_shared<QuadraticConstraint>("d2", 0.0, 0.0);
    d2->add(std::make_shared<LinearTerm>(1.0, t2));
    d2->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
    d2->add(std::make_shared<QuadraticTerm>(-2.0, x, y));
    d2->add(std::make_shared<QuadraticTerm>(-1.0, y, y));
    problem->add(d2);

    auto d3 = std::make_shared<QuadraticConstraint>("d3", 0.0, 0.0);
    d3->add(std::make_shared<LinearTerm>(1.0, t3));
    d3->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
    d3->add(std::make_shared<QuadraticTerm>(-1.0, z, z));
    problem->add(d3);

    auto d4 = std::make_shared<QuadraticConstraint>("d4", 0.0, 0.0);
    d4->add(std::make_shared<LinearTerm>(1.0, t4));
    d4->add(std::make_shared<QuadraticTerm>(-1.0, x, y));
    problem->add(d4);

    auto d6 = std::make_shared<NonlinearConstraint>("d6", 0.0, 0.0);
    d6->add(std::make_shared<LinearTerm>(1.0, t6));
    d6->add(
        std::make_shared<ExpressionNegate>(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x))));
    problem->add(d6);

    auto addLinear = [&](const std::string& name, double rhs, std::vector<std::pair<double, VariablePtr>> terms)
    {
        auto C = std::make_shared<LinearConstraint>(name, SHOT_DBL_MIN, rhs);

        for(auto& [coefficient, V] : terms)
            C->add(std::make_shared<LinearTerm>(coefficient, V));

        problem->add(C);
    };

    addLinear("c1", 6.0, { { 1.0, t1 }, { 1.0, z } });
    addLinear("c2", 1.0, { { 1.0, t2 }, { -1.0, z } });
    addLinear("c3", 2.0, { { 1.0, t3 }, { 1.0, x } });
    addLinear("c4", 2.5, { { 1.0, t4 }, { 1.0, z } });

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

} // namespace

// Variables defined by nonlinear equalities are substituted in the other functions, which then get the terms of the
// definition, and are recovered from it. A substitution that would make a convex constraint nonconvex, or whose
// definition is not within the bounds of the variable, is not made, and the solution is the same as without it.
bool presolveDefinitionSubstitutionTest()
{
    bool passed = true;
    using S = E_PresolveEditStatus;

    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = createDefinitionModel(env);
        auto copy = problem->createPresolveCopy();
        copy->allVariables[7]->setPresolveProtected(true);

        auto result = copy->applyPresolveEdits({
            PresolveEdit::substituteDefinition(3, getConstraint(copy, "d1"), 1.0), // t1 in the objective and c1
            PresolveEdit::substituteDefinition(4, getConstraint(copy, "d2"), 2.0), // the coefficient is 1
            PresolveEdit::substituteDefinition(0, getConstraint(copy, "d6"), 1.0), // x is in exp(x)
            PresolveEdit::substituteDefinition(7, getConstraint(copy, "d6"), 1.0), // t6 is protected
            PresolveEdit::substituteDefinition(4, getConstraint(copy, "d2"), 1.0) // t2 in c2
        });

        passed = hasStatuses(result, { S::Applied, S::Rejected, S::Rejected, S::Protected, S::Applied },
                     "substituting definitions")
            && passed;

        auto c1 = std::dynamic_pointer_cast<QuadraticConstraint>(getConstraint(copy, "c1"));
        auto c2 = std::dynamic_pointer_cast<QuadraticConstraint>(getConstraint(copy, "c2"));
        auto objective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(copy->objectiveFunction);

        if(getConstraint(copy, "d1") || getConstraint(copy, "d2") || !c1 || c1->quadraticTerms.size() != 2 || !c2
            || c2->quadraticTerms.size() != 3 || !objective || objective->quadraticTerms.size() != 2
            || copy->quadraticConstraints.size() != 4 || copy->linearConstraints.size() != 2)
        {
            std::cout << "  The definitions are not substituted in the objective, c1 and c2:\n" << *copy << '\n';
            passed = false;
        }

        if(c1 && (c1->properties.convexity != E_Convexity::Convex || c2->properties.convexity != E_Convexity::Convex))
        {
            std::cout << "  c1 and c2 are not convex after the substitution.\n";
            passed = false;
        }

        // t1 = x^2 + y^2 and t2 = (x + y)^2 are recovered from x and y
        VectorDouble point = { 1.0, -0.5, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
        copy->recoverEliminatedVariables(point);

        if(std::abs(point[3] - 1.25) > 1e-12 || std::abs(point[4] - 0.25) > 1e-12)
        {
            std::cout << "  The recovered values are t1 = " << point[3] << " and t2 = " << point[4]
                      << " instead of 1.25 and 0.25.\n";
            passed = false;
        }

        // t2 = 1 instead of 0.25 violates t2 - (x + y)^2 = 0 by 0.75, relative to t2 = 1
        auto violation = copy->getMaxEliminationViolation(point);
        point[4] = 1.0;
        auto changedViolation = copy->getMaxEliminationViolation(point);

        if(violation.index != -1 || changedViolation.index != 4 || !isClose(changedViolation.value, 0.75))
        {
            std::cout << "  The definitions are violated by " << violation.value << " at variable " << violation.index
                      << ", and by " << changedViolation.value << " at variable " << changedViolation.index
                      << " with t2 = 1.\n";
            passed = false;
        }

        // A bound on t1 cannot be translated to x and y, and a linear function with t1 keeps it
        auto [index, lower, upper] = copy->translateVariableBounds(3, 0.0, 1.0);
        std::vector<int> indexes = { 3, 0 };
        VectorDouble coefficients = { 2.0, 1.0 };
        double constant = 0.0;
        copy->translateLinearFunction(indexes, coefficients, constant);

        if(index != 3 || lower != 0.0 || upper != 1.0 || indexes != std::vector<int> { 3, 0 } || constant != 0.0)
        {
            std::cout << "  A bound or a linear function with t1 is translated.\n";
            passed = false;
        }
    }

    // The substitutions in presolve, with and without them
    VectorDouble objectiveValues;

    for(bool useSubstitution : { true, false })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.Substitution.Use", useSubstitution);
        solver->updateSetting("Presolve.Monotonicity.Use", false);
        // The problem is nonconvex, so that the runs are only compared once the gaps are closed
        solver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);

        auto problem = createDefinitionModel(env);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto summary = solver->getPresolveSummary().originalProblem;
        std::string run = useSubstitution ? "with substitution" : "without substitution";

        int numberOfSubstituted = 0;
        std::vector<int> rounds;

        for(auto& step : summary.steps)
        {
            if(step.type != E_PresolveStepType::Substitution)
                continue;

            numberOfSubstituted += step.numberOfSubstitutedVariables;

            if(step.numberOfSubstitutedVariables > 0)
                rounds.push_back(step.round);
        }

        std::vector<std::string> removed = { "d1", "d2", "d6" };
        std::vector<std::string> kept = { "d3", "d4", "c1", "c2", "c3", "c4" };

        bool hasExpected = std::all_of(kept.begin(), kept.end(),
            [&](const std::string& name) { return (getConstraint(presolved, name) != nullptr); });

        for(auto& name : removed)
        {
            if((getConstraint(presolved, name) != nullptr) == useSubstitution)
                hasExpected = false;

            if(!getConstraint(problem, name))
            {
                std::cout << "  The problem given by the user does not have " << name << " (" << run << ").\n";
                passed = false;
            }
        }

        if(!hasExpected || numberOfSubstituted != (useSubstitution ? 3 : 0)
            || (useSubstitution && rounds != std::vector<int> { 1, 2 }))
        {
            std::cout << "  The presolved problem has " << numberOfSubstituted << " substituted variables (" << run
                      << "):\n"
                      << *presolved << '\n';
            passed = false;
        }

        if(!solver->solveProblem())
        {
            std::cout << "  The problem could not be solved (" << run << ").\n";
            return (false);
        }

        auto solution = solver->getPrimalSolution();
        auto& point = solution.point;

        // The substituted variables have the values of their definitions in the solution. Without substitution, the
        // definitions are nonlinear equalities, which a primal solution fulfils within the tolerance of SHOT when no
        // NLP solver polishes it, e.g., when the NLP solver fails or none is compiled in
        double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

        if(point.size() < 8 || std::abs(point[3] - (point[0] * point[0] + point[1] * point[1])) > tolerance
            || std::abs(point[7] - std::exp(point[0])) > tolerance)
        {
            std::cout << "  The solution does not fulfil the definitions (" << run << ").\n";
            passed = false;
        }

        objectiveValues.push_back(solution.objValue);
    }

    // A bound from a BoundTightening callback on a substituted variable could not be translated
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->registerCallback<BoundTighteningContext>([](BoundTighteningContext&) { });

        if(!solver->setProblem(createDefinitionModel(env)))
        {
            std::cout << "  The problem could not be set with a callback.\n";
            return (false);
        }

        if(solver->getPresolveSummary().originalProblem.numberOfSubstitutedVariables != 0
            || !getConstraint(solver->getPresolvedProblem(), "d1"))
        {
            std::cout << "  Variables are substituted although a BoundTightening callback is active.\n";
            passed = false;
        }
    }

    if(hasExternalNLPSolver() && objectiveValues.size() == 2
        && std::abs(objectiveValues[0] - objectiveValues[1]) > 1e-4)
    {
        std::cout << "  The objective value is " << objectiveValues[0] << " with substitution and "
                  << objectiveValues[1] << " without.\n";
        passed = false;
    }

    return (passed);
}

namespace
{

// A model with expressions defined by equalities, which share the variables x, y and z:
//   min -x - 2 * y + z + 0.1 * t3 + 0.5 * x * y
//   d1: t1 - x * y = 0                 x * y is replaced in c1, d3 and the objective, but not in c6
//   d2: t2 - y * z = 0                 y * z is replaced in c1
//   d3: 3 * t3 - x * y = 0             the same expression as d1, so it becomes 3 * t3 - t1 = 0
//   d4: t4 - exp(x) = 0                exp(x) is replaced in c3, but not in c2 and c4
//   c1: 2 * x * y + y * z <= 4         becomes 2 * t1 + t2 <= 4
//   c2: exp(x) + z^2 <= 5              convex, which is kept
//   c3: sin(exp(x)) + y >= 0.5         nonconvex, with exp(x) inside, which becomes sin(t4) + y >= 0.5
//   c4: exp(exp(x)) <= 20              convex, which is kept
//   c6: x^2 + 2 * x * y + y^2 + z^2 = 3
//                                      nonconvex, but x * y is kept in the convex quadratic form
// The defined variables are in nonlinear terms, so that substitution does not eliminate them
ProblemPtr createDefinedExpressionModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "definedexpressions";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 2.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 2.0);
    auto t1 = std::make_shared<Variable>("t1", E_VariableType::Real, -1e50, 1e50);
    auto t2 = std::make_shared<Variable>("t2", E_VariableType::Real, -1e50, 1e50);
    auto t3 = std::make_shared<Variable>("t3", E_VariableType::Real, -1e50, 1e50);
    auto t4 = std::make_shared<Variable>("t4", E_VariableType::Real, -1e50, 1e50);
    problem->add(Variables { x, y, z, t1, t2, t3, t4 });

    auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(-1.0, x));
    objective->add(std::make_shared<LinearTerm>(-2.0, y));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    objective->add(std::make_shared<LinearTerm>(0.1, t3));
    objective->add(std::make_shared<QuadraticTerm>(0.5, x, y));
    problem->add(objective);

    auto addDefinition = [&](const std::string& name, double coefficient, const VariablePtr& defined,
                             const VariablePtr& first, const VariablePtr& second)
    {
        auto C = std::make_shared<QuadraticConstraint>(name, 0.0, 0.0);
        C->add(std::make_shared<LinearTerm>(coefficient, defined));
        C->add(std::make_shared<QuadraticTerm>(-1.0, first, second));
        problem->add(C);
    };

    addDefinition("d1", 1.0, t1, x, y);
    addDefinition("d2", 1.0, t2, y, z);
    addDefinition("d3", 3.0, t3, x, y);

    auto createExp = [&]() { return (std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(x))); };

    auto d4 = std::make_shared<NonlinearConstraint>("d4", 0.0, 0.0);
    d4->add(std::make_shared<LinearTerm>(1.0, t4));
    d4->add(std::make_shared<ExpressionNegate>(createExp()));
    problem->add(d4);

    auto c1 = std::make_shared<QuadraticConstraint>("c1", SHOT_DBL_MIN, 4.0);
    c1->add(std::make_shared<QuadraticTerm>(2.0, x, y));
    c1->add(std::make_shared<QuadraticTerm>(1.0, y, z));
    problem->add(c1);

    auto c2 = std::make_shared<NonlinearConstraint>("c2", SHOT_DBL_MIN, 5.0);
    c2->add(std::make_shared<QuadraticTerm>(1.0, z, z));
    c2->add(createExp());
    problem->add(c2);

    auto c3 = std::make_shared<NonlinearConstraint>("c3", 0.5, SHOT_DBL_MAX);
    c3->add(std::make_shared<LinearTerm>(1.0, y));
    c3->add(std::make_shared<ExpressionSin>(createExp()));
    problem->add(c3);

    auto c4 = std::make_shared<NonlinearConstraint>("c4", SHOT_DBL_MIN, 20.0);
    c4->add(std::make_shared<ExpressionExp>(createExp()));
    problem->add(c4);

    // The defined variables are also in nonlinear terms
    auto c5 = std::make_shared<QuadraticConstraint>("c5", SHOT_DBL_MIN, 30.0);
    c5->add(std::make_shared<QuadraticTerm>(1.0, t1, t2));
    c5->add(std::make_shared<QuadraticTerm>(1.0, t3, t4));
    problem->add(c5);

    auto c6 = std::make_shared<QuadraticConstraint>("c6", 3.0, 3.0);
    c6->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    c6->add(std::make_shared<QuadraticTerm>(2.0, x, y));
    c6->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    c6->add(std::make_shared<QuadraticTerm>(1.0, z, z));
    problem->add(c6);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

// Whether the nonlinear expression of a constraint has the variable
bool hasVariableInExpression(const NumericConstraintPtr& constraint, const std::string& name)
{
    auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(constraint);

    if(!nonlinear || !nonlinear->nonlinearExpression)
        return (false);

    Variables variables;
    nonlinear->nonlinearExpression->appendNonlinearVariables(variables);

    return (
        std::any_of(variables.begin(), variables.end(), [&name](const VariablePtr& V) { return (V->name == name); }));
}

} // namespace

// Expressions defined by an equality are replaced by their variables in the other constraints and the objective, also
// when several equalities define them or the definition has a constant factor, but not in a convex constraint or a
// convex quadratic form. The solution is the same as without the replacements.
bool presolveDefinedExpressionsTest()
{
    bool passed = true;
    using S = E_PresolveEditStatus;

    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = createDefinedExpressionModel(env);
        auto copy = problem->createPresolveCopy();

        auto result = copy->applyPresolveEdits({
            PresolveEdit::replaceDefinedExpression(3, getConstraint(copy, "d1")), // x * y in c1, d3 and the objective
            PresolveEdit::replaceDefinedExpression(4, getConstraint(copy, "d2")), // y * z in c1
            PresolveEdit::replaceDefinedExpression(6, getConstraint(copy, "d4")), // exp(x) in c3
            PresolveEdit::replaceDefinedExpression(0, getConstraint(copy, "c1")), // c1 does not define x
            PresolveEdit::replaceDefinedExpression(3, getConstraint(copy, "d1")) // x * y is no longer elsewhere
        });

        passed = hasStatuses(result, { S::Applied, S::Applied, S::Applied, S::Rejected, S::Unchanged },
                     "replacing defined expressions")
            && passed;

        if(result.numberOfReplacedExpressions != 5)
        {
            std::cout << "  " << result.numberOfReplacedExpressions << " expressions are replaced instead of 5.\n";
            passed = false;
        }

        auto c1 = getConstraint(copy, "c1");
        auto c2 = std::dynamic_pointer_cast<NonlinearConstraint>(getConstraint(copy, "c2"));
        auto d3 = getConstraint(copy, "d3");
        auto objective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(copy->objectiveFunction);

        bool isLinear = std::dynamic_pointer_cast<QuadraticConstraint>(c1) == nullptr
            && std::dynamic_pointer_cast<QuadraticConstraint>(d3) == nullptr;

        if(!c1 || !d3 || !isLinear || getLinearCoefficient(c1, copy->allVariables[3]) != 2.0
            || getLinearCoefficient(c1, copy->allVariables[4]) != 1.0
            || getLinearCoefficient(d3, copy->allVariables[3]) != -1.0
            || getLinearCoefficient(d3, copy->allVariables[5]) != 3.0 || !getConstraint(copy, "d1")
            || !getConstraint(copy, "d2"))
        {
            std::cout << "  c1 and d3 are not the linear 2 * t1 + t2 <= 4 and 3 * t3 - t1 = 0:\n" << *copy << '\n';
            passed = false;
        }

        if(!objective || objective->quadraticTerms.size() != 0)
        {
            std::cout << "  The objective still has x * y.\n";
            passed = false;
        }

        if(!c2 || !hasVariableInExpression(c2, "x") || getLinearCoefficient(c2, copy->allVariables[6]) != 0.0
            || !hasVariableInExpression(getConstraint(copy, "c3"), "t4")
            || hasVariableInExpression(getConstraint(copy, "c3"), "x")
            || !hasVariableInExpression(getConstraint(copy, "c4"), "x")
            || hasVariableInExpression(getConstraint(copy, "c4"), "t4"))
        {
            std::cout << "  exp(x) is not replaced in c3 only:\n" << *copy << '\n';
            passed = false;
        }

        auto c6 = std::dynamic_pointer_cast<QuadraticConstraint>(getConstraint(copy, "c6"));

        if(!c6 || c6->quadraticTerms.size() != 4 || getLinearCoefficient(c6, copy->allVariables[3]) != 0.0)
        {
            std::cout << "  x * y is replaced in the convex quadratic form of c6:\n" << *copy << '\n';
            passed = false;
        }
    }

    // The replacements in presolve, with and without them
    VectorDouble objectiveValues;

    for(bool useDefinedExpressions : { true, false })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.DefinedExpressions.Use", useDefinedExpressions);
        // The problem is nonconvex, so that the runs are only compared once the gaps are closed
        solver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);

        auto problem = createDefinedExpressionModel(env);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem could not be set.\n";
            return (false);
        }

        std::string run = useDefinedExpressions ? "with the replacements" : "without the replacements";
        int numberOfReplaced = solver->getPresolveSummary().originalProblem.numberOfReplacedExpressions;

        if((numberOfReplaced > 0) != useDefinedExpressions)
        {
            std::cout << "  " << numberOfReplaced << " expressions are replaced in presolve (" << run << ").\n";
            passed = false;
        }

        if(!solver->solveProblem())
        {
            std::cout << "  The problem could not be solved (" << run << ").\n";
            return (false);
        }

        auto solution = solver->getPrimalSolution();
        auto& point = solution.point;
        double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

        if(point.size() < 7 || std::abs(point[3] - point[0] * point[1]) > tolerance
            || std::abs(point[6] - std::exp(point[0])) > tolerance)
        {
            std::cout << "  The solution does not fulfil the definitions (" << run << ").\n";
            passed = false;
        }

        objectiveValues.push_back(solution.objValue);
    }

    if(hasExternalNLPSolver() && objectiveValues.size() == 2
        && std::abs(objectiveValues[0] - objectiveValues[1]) > 1e-4)
    {
        std::cout << "  The objective value is " << objectiveValues[0] << " with the replacements and "
                  << objectiveValues[1] << " without.\n";
        passed = false;
    }

    return (passed);
}

namespace
{

// min t1 + 2 t2 - t3 + t4 + t5 with one-sided definitions of the variables of the objective that share x:
// - e1: x^2 + y^2 - t1 <= 0 and e2: t2 - (x + y)^2 >= 1, which define t1 and t2 from above and below,
// - e3: x * y - t3 <= 0, a lower bound of t3, which the objective moves up,
// - e4: x^2 - t4 <= 0, with t4 also in c4,
// - e5: x * z - t5 <= 0, which is nonconvex, and so may make the objective nonconvex
ProblemPtr createEpigraphModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "epigraphs";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 3.0);
    auto t1 = std::make_shared<Variable>("t1", E_VariableType::Real, -100.0, 100.0);
    auto t2 = std::make_shared<Variable>("t2", E_VariableType::Real, -100.0, 100.0);
    auto t3 = std::make_shared<Variable>("t3", E_VariableType::Real, -100.0, 3.0);
    auto t4 = std::make_shared<Variable>("t4", E_VariableType::Real, -100.0, 100.0);
    auto t5 = std::make_shared<Variable>("t5", E_VariableType::Real, -100.0, 100.0);
    problem->add(Variables { x, y, z, t1, t2, t3, t4, t5 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, t1));
    objective->add(std::make_shared<LinearTerm>(2.0, t2));
    objective->add(std::make_shared<LinearTerm>(-1.0, t3));
    objective->add(std::make_shared<LinearTerm>(1.0, t4));
    objective->add(std::make_shared<LinearTerm>(1.0, t5));
    problem->add(objective);

    auto e1 = std::make_shared<QuadraticConstraint>("e1", SHOT_DBL_MIN, 0.0);
    e1->add(std::make_shared<LinearTerm>(-1.0, t1));
    e1->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    e1->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(e1);

    auto e2 = std::make_shared<QuadraticConstraint>("e2", 1.0, SHOT_DBL_MAX);
    e2->add(std::make_shared<LinearTerm>(1.0, t2));
    e2->add(std::make_shared<QuadraticTerm>(-1.0, x, x));
    e2->add(std::make_shared<QuadraticTerm>(-2.0, x, y));
    e2->add(std::make_shared<QuadraticTerm>(-1.0, y, y));
    problem->add(e2);

    auto e3 = std::make_shared<QuadraticConstraint>("e3", SHOT_DBL_MIN, 0.0);
    e3->add(std::make_shared<LinearTerm>(-1.0, t3));
    e3->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    problem->add(e3);

    auto e4 = std::make_shared<QuadraticConstraint>("e4", SHOT_DBL_MIN, 0.0);
    e4->add(std::make_shared<LinearTerm>(-1.0, t4));
    e4->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    problem->add(e4);

    auto e5 = std::make_shared<QuadraticConstraint>("e5", SHOT_DBL_MIN, 0.0);
    e5->add(std::make_shared<LinearTerm>(-1.0, t5));
    e5->add(std::make_shared<QuadraticTerm>(1.0, x, z));
    problem->add(e5);

    auto c4 = std::make_shared<LinearConstraint>("c4", SHOT_DBL_MIN, 2.0);
    c4->add(std::make_shared<LinearTerm>(1.0, t4));
    c4->add(std::make_shared<LinearTerm>(-1.0, z));
    problem->add(c4);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

} // namespace

// A variable of the objective that is only in one other constraint, which bounds it from the side the objective moves
// it to, is substituted by the constraint when the objective is asked for as an objective function. A constraint
// that bounds it from the other side, or a variable also in another constraint, is kept, and the solution is the same
// as without the substitutions.
bool presolveEpigraphSubstitutionTest()
{
    bool passed = true;
    using S = E_PresolveEditStatus;

    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = createEpigraphModel(env);
        auto copy = problem->createPresolveCopy();

        // A constraint with a lower side can be given with an upper side in the copy, with the terms negated
        auto e2 = getConstraint(copy, "e2");
        bool isUpper = e2->valueLHS <= SHOT_DBL_MIN;
        auto side = isUpper ? E_ConstraintSide::Upper : E_ConstraintSide::Lower;
        auto otherSide = isUpper ? E_ConstraintSide::Lower : E_ConstraintSide::Upper;
        double coefficient = isUpper ? -1.0 : 1.0;

        auto result = copy->applyPresolveEdits({
            PresolveEdit::substituteDefinition(3, getConstraint(copy, "e1"), -1.0, E_ConstraintSide::Upper),
            PresolveEdit::substituteDefinition(5, getConstraint(copy, "e3"), -1.0, E_ConstraintSide::Upper),
            PresolveEdit::substituteDefinition(6, getConstraint(copy, "e4"), -1.0, E_ConstraintSide::Upper),
            PresolveEdit::substituteDefinition(4, e2, coefficient, otherSide), // the side that is infinite
            PresolveEdit::substituteDefinition(4, e2, coefficient, side),
            PresolveEdit::substituteDefinition(4, e2, coefficient) // not an equality
        });

        passed = hasStatuses(result, { S::Applied, S::Rejected, S::Rejected, S::Rejected, S::Applied, S::Rejected },
                     "substituting one-sided definitions")
            && passed;

        auto objective = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(copy->objectiveFunction);

        if(getConstraint(copy, "e1") || getConstraint(copy, "e2") || !getConstraint(copy, "e3")
            || !getConstraint(copy, "e4") || !objective
            || std::abs(objective->calculateValue(VectorDouble { 1.0, -0.5, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 }) - 3.75)
                > 1e-12)
        {
            std::cout << "  The problem after the substitutions is:\n" << *copy << '\n';
            passed = false;
        }

        VectorDouble point = { 1.0, -0.5, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0 };
        copy->recoverEliminatedVariables(point);

        if(std::abs(point[3] - 1.25) > 1e-12 || std::abs(point[4] - 1.25) > 1e-12)
        {
            std::cout << "  The recovered values are t1 = " << point[3] << " and t2 = " << point[4]
                      << " instead of 1.25 and 1.25.\n";
            passed = false;
        }
    }

    // Only with an objective function as the epigraph strategy and with dual reductions
    VectorDouble objectiveValues;

    for(int variant = 0; variant < 3; variant++)
    {
        bool isSubstituted = variant == 0;
        std::string run = variant == 0 ? "objective function" : variant == 1 ? "unchanged" : "no dual reductions";

        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.Monotonicity.Use", false);
        // The problem is nonconvex, so that the runs are only compared once the gaps are closed
        solver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
        solver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);
        solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy",
            static_cast<int>(variant == 1 ? ES_ObjectiveEpigraphStrategy::Unchanged
                                          : ES_ObjectiveEpigraphStrategy::ObjectiveFunction));

        if(variant == 2)
            solver->updateSetting("Presolve.DualReductions", static_cast<int>(ES_PresolveDualReductions::None));

        auto problem = createEpigraphModel(env);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem could not be set (" << run << ").\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        int numberOfSubstituted = solver->getPresolveSummary().originalProblem.numberOfSubstitutedVariables;

        std::vector<std::string> removed = { "e1", "e2", "e5" };
        std::vector<std::string> kept = { "e3", "e4", "c4" };

        bool hasExpected = std::all_of(kept.begin(), kept.end(),
            [&](const std::string& name) { return (getConstraint(presolved, name) != nullptr); });

        for(auto& name : removed)
        {
            if((getConstraint(presolved, name) != nullptr) == isSubstituted)
                hasExpected = false;
        }

        if(!hasExpected || numberOfSubstituted != (isSubstituted ? 3 : 0))
        {
            std::cout << "  The presolved problem has " << numberOfSubstituted << " substituted variables (" << run
                      << "):\n"
                      << *presolved << '\n';
            passed = false;
        }

        if(!solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "  The problem could not be solved (" << run << ").\n";
            return (false);
        }

        auto solution = solver->getPrimalSolution();
        auto& point = solution.point;

        // The tolerance of SHOT for a nonlinear constraint, when no NLP solver polishes the solution, e.g., when the
        // NLP solver fails or none is compiled in
        double tolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");

        if(!problem->areNumericConstraintsFulfilled(point, tolerance)
            || !problem->areVariableBoundsFulfilled(point, tolerance))
        {
            std::cout << "  The solution is not feasible (" << run << ").\n";
            passed = false;
        }

        objectiveValues.push_back(solution.objValue);
    }

    for(size_t i = 1; hasExternalNLPSolver() && i < objectiveValues.size(); i++)
    {
        if(std::abs(objectiveValues[0] - objectiveValues[i]) > 1e-4)
        {
            std::cout << "  The objective values are " << objectiveValues[0] << " and " << objectiveValues[i] << ".\n";
            passed = false;
        }
    }

    return (passed);
}

namespace
{

// min t5 + t1 + b with one-sided definitions of the variables of the objective that share x and y, and x + y + 2 b >= 1
// with b binary, an MIQCQP problem whose optimum is 0.75 at x = y = 0.5 and b = 0:
// - e5: x * y - t5 <= 0, which is nonconvex, and so makes the objective nonconvex,
// - e1: x^2 + y^2 - t1 <= 0, which is convex
ProblemPtr createDirectSolveMIQCQPModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "directsolvemiqcqp";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
    auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
    auto t1 = std::make_shared<Variable>("t1", E_VariableType::Real, -100.0, 100.0);
    auto t5 = std::make_shared<Variable>("t5", E_VariableType::Real, -100.0, 100.0);
    problem->add(Variables { x, y, b, t1, t5 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, t5));
    objective->add(std::make_shared<LinearTerm>(1.0, t1));
    objective->add(std::make_shared<LinearTerm>(1.0, b));
    problem->add(objective);

    auto e5 = std::make_shared<QuadraticConstraint>("e5", SHOT_DBL_MIN, 0.0);
    e5->add(std::make_shared<LinearTerm>(-1.0, t5));
    e5->add(std::make_shared<QuadraticTerm>(1.0, x, y));
    problem->add(e5);

    auto e1 = std::make_shared<QuadraticConstraint>("e1", SHOT_DBL_MIN, 0.0);
    e1->add(std::make_shared<LinearTerm>(-1.0, t1));
    e1->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    e1->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(e1);

    auto c = std::make_shared<LinearConstraint>("c", 1.0, SHOT_DBL_MAX);
    c->add(std::make_shared<LinearTerm>(1.0, x));
    c->add(std::make_shared<LinearTerm>(1.0, y));
    c->add(std::make_shared<LinearTerm>(2.0, b));
    problem->add(c);

    problem->updateProperties();
    problem->finalize();

    return (problem);
}

} // namespace

// A problem that the MIP solver solves directly is presolved without OBBT, and substitution keeps it one that the MIP
// solver solves directly
bool presolveDirectSolveTest()
{
    bool passed = true;

    // With a MIP solver that solves the MIQCQP problem directly, the problem is presolved and still solved directly
    for(auto mipSolver : { ES_MIPSolver::Gurobi, ES_MIPSolver::SCIP })
    {
        if(!Solver::hasMIPSolver(mipSolver))
            continue;

        VectorDouble objectiveValues;

        for(bool useSubstitution : { true, false })
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Presolve.Substitution.Use", useSubstitution);
            solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy",
                static_cast<int>(ES_ObjectiveEpigraphStrategy::ObjectiveFunction));

            std::string run = std::string(mipSolver == ES_MIPSolver::Gurobi ? "Gurobi" : "SCIP")
                + (useSubstitution ? ", substitution" : ", no substitution");

            if(!solver->setProblem(createDirectSolveMIQCQPModel(env)))
            {
                std::cout << "  The problem could not be set (" << run << ").\n";
                return (false);
            }

            int numberOfSubstituted = solver->getPresolveSummary().originalProblem.numberOfSubstitutedVariables;

            // t5 and t1, in two rounds, since the objective is only changed once in a round
            if(numberOfSubstituted != (useSubstitution ? 2 : 0))
            {
                std::cout << "  The presolved problem has " << numberOfSubstituted << " substituted variables (" << run
                          << "):\n"
                          << *solver->getPresolvedProblem() << '\n';
                passed = false;
            }

            // The problem is nonconvex, but OBBT is not recommended, since the MIP solver solves it directly
            if(env->settings->getSetting<bool>("Presolve.OptimalityBased.Use"))
            {
                std::cout << "  Optimality-based bound tightening is used (" << run << ").\n";
                passed = false;
            }

            if(!solver->solveProblem() || !solver->hasPrimalSolution())
            {
                std::cout << "  The problem could not be solved (" << run << ").\n";
                return (false);
            }

            auto strategy = env->results->usedSolutionStrategy;

            if(strategy != E_SolutionStrategy::MIQP && strategy != E_SolutionStrategy::MIQCQP)
            {
                std::cout << "  The problem is not solved directly by the MIP solver (" << run << ").\n";
                passed = false;
            }

            objectiveValues.push_back(solver->getPrimalSolution().objValue);
        }

        if(std::abs(objectiveValues[0] - 0.75) > 1e-4 || std::abs(objectiveValues[1] - 0.75) > 1e-4)
        {
            std::cout << "  The objective values are " << objectiveValues[0] << " and " << objectiveValues[1]
                      << " instead of 0.75.\n";
            passed = false;
        }

        // min x * y + x * z + b, a nonconvex MIQP problem, is solved directly with its objective, but its epigraph is a
        // nonconvex quadratic constraint, which is not kept with only a quadratic objective, so OBBT is then
        // recommended
        for(bool useEpigraph : { false, true })
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Dual.MIP.Solver", static_cast<int>(mipSolver));
            solver->updateSetting("Model.Reformulation.Quadratics.Strategy",
                static_cast<int>(ES_QuadraticProblemStrategy::QuadraticObjective));
            solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy",
                static_cast<int>(useEpigraph ? ES_ObjectiveEpigraphStrategy::EpigraphConstraint
                                             : ES_ObjectiveEpigraphStrategy::Unchanged));

            auto problem = std::make_shared<Problem>(env);
            problem->name = "nonconvexmiqp";

            auto x = std::make_shared<Variable>("x", E_VariableType::Real, -1.0, 1.0);
            auto y = std::make_shared<Variable>("y", E_VariableType::Real, -1.0, 1.0);
            auto z = std::make_shared<Variable>("z", E_VariableType::Real, -1.0, 1.0);
            auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
            problem->add(Variables { x, y, z, b });

            auto objective = std::make_shared<QuadraticObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
            objective->add(std::make_shared<LinearTerm>(1.0, b));
            objective->add(std::make_shared<QuadraticTerm>(1.0, x, y));
            objective->add(std::make_shared<QuadraticTerm>(1.0, x, z));
            problem->add(objective);

            auto c = std::make_shared<LinearConstraint>("c", 0.5, SHOT_DBL_MAX);
            c->add(std::make_shared<LinearTerm>(1.0, y));
            c->add(std::make_shared<LinearTerm>(1.0, z));
            c->add(std::make_shared<LinearTerm>(1.0, b));
            problem->add(c);

            problem->updateProperties();
            problem->finalize();

            if(!solver->setProblem(problem))
            {
                std::cout << "  The nonconvex MIQP problem could not be set.\n";
                return (false);
            }

            if(env->settings->getSetting<bool>("Presolve.OptimalityBased.Use") != useEpigraph)
            {
                std::cout << "  Optimality-based bound tightening is " << (useEpigraph ? "not " : "")
                          << "used for the nonconvex MIQP problem" << (useEpigraph ? " with an epigraph" : "") << ".\n";
                passed = false;
            }
        }
    }

    return (passed);
}

// min t s.t. e: x^2 + y^2 - t <= 0, p: z - t = 0 and r: t^2 <= 200 with z >= 3, whose optimum is 3. The proportional
// variables move the bound of z onto t, and r is redundant, so no constraint implies the bound of t. Substituting t by
// its one-sided definition would drop it, so the definition is not substituted.
bool presolveSubstitutionTransferredBoundTest()
{
    bool passed = true;

    for(bool useSubstitution : { true, false })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.Substitution.Use", useSubstitution);
        solver->updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy",
            static_cast<int>(ES_ObjectiveEpigraphStrategy::ObjectiveFunction));

        auto problem = std::make_shared<Problem>(env);
        problem->name = "transferredbound";

        auto x = std::make_shared<Variable>("x", E_VariableType::Real, -2.0, 2.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 2.0);
        auto t = std::make_shared<Variable>("t", E_VariableType::Real, -10.0, 10.0);
        auto z = std::make_shared<Variable>("z", E_VariableType::Real, 3.0, 10.0);
        problem->add(Variables { x, y, t, z });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, t));
        problem->add(objective);

        auto e = std::make_shared<QuadraticConstraint>("e", SHOT_DBL_MIN, 0.0);
        e->add(std::make_shared<LinearTerm>(-1.0, t));
        e->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        e->add(std::make_shared<QuadraticTerm>(1.0, y, y));
        problem->add(e);

        auto p = std::make_shared<LinearConstraint>("p", 0.0, 0.0);
        p->add(std::make_shared<LinearTerm>(1.0, z));
        p->add(std::make_shared<LinearTerm>(-1.0, t));
        problem->add(p);

        auto r = std::make_shared<QuadraticConstraint>("r", SHOT_DBL_MIN, 200.0);
        r->add(std::make_shared<QuadraticTerm>(1.0, t, t));
        problem->add(r);

        problem->updateProperties();
        problem->finalize();

        std::string run = useSubstitution ? "substitution" : "no substitution";

        if(!solver->setProblem(problem) || !solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "  The problem could not be solved (" << run << ").\n";
            return (false);
        }

        double primal = solver->getPrimalSolution().objValue;
        double dual = env->results->getCurrentDualBound();

        if(std::abs(primal - 3.0) > 1e-4 || dual < 3.0 - 1e-3)
        {
            std::cout << "  The objective value is " << primal << " and the dual bound " << dual << " instead of 3 ("
                      << run << "):\n"
                      << *solver->getPresolvedProblem() << '\n';
            passed = false;
        }
    }

    return (passed);
}

// min x - y + w + v + u s.t. -2 * z1 <= x <= 2 * z1, x^2 >= 1, y <= 1 + 3 * z2, y <= 4 - 3 * z2, x^2 + y^2 <= 18,
// w <= 10 * z3, v <= z3, exp(w) + v >= 1.5 and u <= z4 + 1, with x in [-5, 5], y, w, u in [0, 10], v in [0, 1] and
// s in [0, 2]. Bound tightening cannot fix z1, since x^2 >= 1 gives nothing for x in [-2, 2], cannot fix z3, and gives
// y <= 4. Probing finds that z1 = 0 forces x = 0, which contradicts x^2 >= 1, so z1 = 1, that z3 = 0 forces
// w = v = 0, which contradicts exp(w) + v >= 1.5, so z3 = 1, and that y <= 1 for both values of z2. z4 is only in a
// linear constraint with variables in no nonlinear term, so it is not probed. With infeasible, s >= 2 * z1 and
// x^2 + s^2 <= 4.5 make z1 = 1 infeasible as well, since s = 2 gives x^2 <= 0.5, so the problem is infeasible.
ProblemPtr createProbingModel(EnvironmentPtr env, bool infeasible)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "probing";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5.0, 5.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 10.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 10.0);
    auto u = std::make_shared<Variable>("u", E_VariableType::Real, 0.0, 10.0);
    auto v = std::make_shared<Variable>("v", E_VariableType::Real, 0.0, 1.0);
    auto s = std::make_shared<Variable>("s", E_VariableType::Real, 0.0, 2.0);
    auto z1 = std::make_shared<Variable>("z1", E_VariableType::Binary, 0.0, 1.0);
    auto z2 = std::make_shared<Variable>("z2", E_VariableType::Binary, 0.0, 1.0);
    auto z3 = std::make_shared<Variable>("z3", E_VariableType::Binary, 0.0, 1.0);
    auto z4 = std::make_shared<Variable>("z4", E_VariableType::Binary, 0.0, 1.0);
    problem->add(Variables { x, y, w, u, v, s, z1, z2, z3, z4 });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(-1.0, y));
    objective->add(std::make_shared<LinearTerm>(1.0, w));
    objective->add(std::make_shared<LinearTerm>(1.0, u));
    objective->add(std::make_shared<LinearTerm>(1.0, v));
    problem->add(objective);

    auto linear = [&](const std::string& name, std::vector<std::pair<double, VariablePtr>> terms, double upper)
    {
        auto C = std::make_shared<LinearConstraint>(name, SHOT_DBL_MIN, upper);

        for(auto& [coefficient, V] : terms)
            C->add(std::make_shared<LinearTerm>(coefficient, V));

        problem->add(C);
    };

    linear("upper", { { 1.0, x }, { -2.0, z1 } }, 0.0);
    linear("lower", { { -1.0, x }, { -2.0, z1 } }, 0.0);

    auto square = std::make_shared<QuadraticConstraint>("square", 1.0, SHOT_DBL_MAX);
    square->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    problem->add(square);

    linear("y1", { { 1.0, y }, { -3.0, z2 } }, 1.0);
    linear("y2", { { 1.0, y }, { 3.0, z2 } }, 4.0);

    auto ball = std::make_shared<QuadraticConstraint>("ball", SHOT_DBL_MIN, 18.0);
    ball->add(std::make_shared<QuadraticTerm>(1.0, x, x));
    ball->add(std::make_shared<QuadraticTerm>(1.0, y, y));
    problem->add(ball);

    linear("onoffw", { { 1.0, w }, { -10.0, z3 } }, 0.0);
    linear("onoffv", { { 1.0, v }, { -1.0, z3 } }, 0.0);

    auto exponential = std::make_shared<NonlinearConstraint>("exponential", 1.5, SHOT_DBL_MAX);
    exponential->add(std::make_shared<ExpressionExp>(std::make_shared<ExpressionVariable>(w)));
    exponential->add(std::make_shared<LinearTerm>(1.0, v));
    problem->add(exponential);

    linear("linearonly", { { 1.0, u }, { -1.0, z4 } }, 1.0);

    if(infeasible)
    {
        linear("s", { { -1.0, s }, { 2.0, z1 } }, 0.0);

        auto ball2 = std::make_shared<QuadraticConstraint>("ball2", SHOT_DBL_MIN, 4.5);
        ball2->add(std::make_shared<QuadraticTerm>(1.0, x, x));
        ball2->add(std::make_shared<QuadraticTerm>(1.0, s, s));
        problem->add(ball2);
    }

    problem->finalize();
    return (problem);
}

bool presolveProbingTest()
{
    bool passed = true;

    // The objective value is that of x = -2, y = 1, w = log(1.5) and u = v = 0
    double optimum = -2.0 - 1.0 + std::log(1.5);

    for(bool useProbing : { true, false })
    {
        std::string run = useProbing ? "probing" : "no probing";

        auto solver = std::make_unique<Solver>();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.Probing.Use", useProbing);
        solver->updateSetting("Presolve.OptimalityBased.Use", false);

        // Monotonicity would fix z2 and z4, which are not in the objective, before they are probed in a later round
        solver->updateSetting("Presolve.Monotonicity.Use", false);

        auto problem = createProbingModel(env, false);

        if(!solver->setProblem(problem))
        {
            std::cout << "  The problem could not be set (" << run << ").\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto summary = solver->getPresolveSummary().originalProblem;
        auto variable = [&](const std::string& name)
        {
            return (*std::find_if(presolved->allVariables.begin(), presolved->allVariables.end(),
                [&](const VariablePtr& V) { return (V->name == name); }));
        };

        auto steps = std::count_if(summary.steps.begin(), summary.steps.end(),
            [](const PresolveStep& S) { return (S.type == E_PresolveStepType::Probing); });

        if(useProbing)
        {
            for(auto name : { "z1", "z3" })
            {
                if(variable(name)->lowerBound != 1.0)
                {
                    std::cout << "  " << name << " is not fixed to 1 by probing.\n";
                    passed = false;
                }
            }

            if(variable("y")->upperBound > 1.0 + 1e-6)
            {
                std::cout << "  The upper bound of y is " << variable("y")->upperBound
                          << " instead of 1 from both values of z2.\n";
                passed = false;
            }

            // The first round probes z1, z2 and z3, but not z4
            auto first = std::find_if(summary.steps.begin(), summary.steps.end(),
                [](const PresolveStep& S) { return (S.type == E_PresolveStepType::Probing); });

            if(first == summary.steps.end() || first->numberOfPasses != 3)
            {
                std::cout << "  The first probing step probed "
                          << (first == summary.steps.end() ? 0 : first->numberOfPasses)
                          << " binary variables instead of 3.\n";
                passed = false;
            }

            // The bounds hold for every feasible point, so the problem given by the user gets them as well
            if(problem->allVariables[6]->lowerBound != 1.0)
            {
                std::cout << "  The problem given by the user does not get the fixing of z1.\n";
                passed = false;
            }
        }
        else
        {
            if(steps > 0 || variable("z1")->lowerBound != 0.0 || variable("z3")->lowerBound != 0.0
                || variable("y")->upperBound < 4.0 - 1e-6)
            {
                std::cout << "  The bounds are tightened by probing although it is off.\n";
                passed = false;
            }
        }

        if(!solver->solveProblem() || !solver->hasPrimalSolution())
        {
            std::cout << "  The problem could not be solved (" << run << ").\n";
            passed = false;
            continue;
        }

        double primal = solver->getPrimalSolution().objValue;

        if(std::abs(primal - optimum) > 1e-4)
        {
            std::cout << "  The objective value is " << primal << " instead of " << optimum << " (" << run << ").\n";
            passed = false;
        }
    }

    // Both values of z1 are infeasible, so presolve shows that the problem is infeasible
    {
        auto solver = std::make_unique<Solver>();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.Probing.Use", true);
        solver->updateSetting("Presolve.OptimalityBased.Use", false);

        if(!solver->setProblem(createProbingModel(env, true)))
        {
            std::cout << "  The infeasible problem could not be set.\n";
            return (false);
        }

        if(!env->results->isInfeasibilityProven)
        {
            std::cout << "  Presolve does not show that the problem is infeasible.\n";
            passed = false;
        }

        // The second fixing of z1 contradicts the first one, and the reason of its edit tells why
        passed = hasFirstContradiction(env, "Probing", "", "z1",
                     "Probing: z1 gets the bounds [0, 0], outside its domain [1, 1] (fix z1 to 0, since probing shows "
                     "that 1 is infeasible).")
            && passed;
    }

    return (passed);
}

bool presolveConditionalProbingTest()
{
    for(int budget : { 0, 1, 25 })
    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        solver->updateSetting("Presolve.Probing.Use", true);

        if(budget != 25)
            solver->updateSetting("Presolve.Probing.MaxConditionalRows", budget);

        if(solver->getSetting<int>("Presolve.Probing.MaxConditionalRows") != budget)
        {
            std::cout << "  Unexpected conditional probing row budget.\n";
            return (false);
        }

        solver->updateSetting("Presolve.OptimalityBased.Use", false);
        solver->updateSetting("Presolve.Monotonicity.Use", false);
        solver->updateSetting(
            "Model.Reformulation.Quadratics.Strategy", static_cast<int>(ES_QuadraticProblemStrategy::Nonlinear));

        auto problem = std::make_shared<Problem>(env);
        problem->name = "conditional probing";
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 3.0);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, -2.0, 0.0);
        auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 4.0);
        auto b = std::make_shared<Variable>("b", E_VariableType::Binary, 0.0, 1.0);
        auto v = std::make_shared<Variable>("v", E_VariableType::Real, 0.0, SHOT_DBL_MAX);
        problem->add(Variables { x, y, w, b, v });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        objective->add(std::make_shared<LinearTerm>(-1.0, y));
        objective->add(std::make_shared<LinearTerm>(-1.0, b));
        problem->add(objective);

        // These constraints give x <= 3*b and y >= -2*(1-b). The bound on w already has a linear row.
        auto addSquare = [&](const VariablePtr& variable, double coefficient, double rhs)
        {
            auto C = std::make_shared<QuadraticConstraint>("square_" + variable->name, SHOT_DBL_MIN, rhs);
            C->add(std::make_shared<QuadraticTerm>(1.0, variable, variable));
            C->add(std::make_shared<LinearTerm>(coefficient, b));
            problem->add(C);
        };

        addSquare(x, -9.0, 0.0);
        addSquare(y, 4.0, 4.0);
        addSquare(w, -16.0, 0.0);

        auto existing = std::make_shared<LinearConstraint>("existing", 0.0, SHOT_DBL_MAX);
        existing->add(std::make_shared<LinearTerm>(-2.0, w));
        existing->add(std::make_shared<LinearTerm>(8.0, b));
        problem->add(existing);

        // v = 0 at b = 0 and v is unbounded at b = 1, which would give a row with a huge coefficient
        auto unbounded = std::make_shared<QuadraticConstraint>("unbounded", SHOT_DBL_MIN, 0.0);
        unbounded->add(std::make_shared<LinearTerm>(1.0, v));
        unbounded->add(std::make_shared<QuadraticTerm>(-1.0, v, b));
        problem->add(unbounded);
        problem->finalize();

        if(!solver->setProblem(problem))
            return (false);

        int expected = std::min(budget, 2);
        auto summary = solver->getPresolveSummary().originalProblem;
        int added = 0;

        for(auto& step : summary.steps)
        {
            if(step.type == E_PresolveStepType::Probing)
                added += step.numberOfAddedConstraints;
        }

        if(added != expected || problem->numericConstraints.size() != 5)
        {
            std::cout << "  Probing added " << added << " rows with budget " << budget << ", expected " << expected
                      << ".\n";
            return (false);
        }

        auto presolved = solver->getPresolvedProblem();
        auto reformulated = solver->getReformulatedProblem();
        auto countRows = [](const ProblemPtr& model)
        {
            return (std::count_if(model->linearConstraints.begin(), model->linearConstraints.end(),
                [](const LinearConstraintPtr& C) { return (C->name.rfind("presolve_probe_", 0) == 0); }));
        };

        if(countRows(presolved) != expected || countRows(reformulated) != expected)
        {
            std::cout << "  The conditional rows are missing or duplicated in the presolved or reformulated problem.\n";
            return (false);
        }

        for(auto& C : presolved->linearConstraints)
        {
            if(C->name.rfind("presolve_probe_", 0) != 0)
                continue;

            // Both extreme integer points remain feasible. At the fractional point both of the new bounds cut.
            if(C->calculateFunctionValue(VectorDouble { 0.0, -2.0, 0.0, 0.0, 0.0 }) > C->valueRHS
                || C->calculateFunctionValue(VectorDouble { 3.0, 0.0, 4.0, 1.0, 0.0 }) > C->valueRHS
                || C->calculateFunctionValue(VectorDouble { 1.8, -1.2, 0.0, 0.5, 0.0 }) < C->valueRHS + 0.1)
            {
                std::cout << "  Invalid or ineffective conditional row: " << C->name << ".\n";
                return (false);
            }
        }

        if(!solver->solveProblem() || !solver->hasPrimalSolution()
            || std::abs(solver->getPrimalSolution().objValue + 1.0) > 1e-4)
        {
            std::cout << "  The conditional probing model did not solve to -1.\n";
            return (false);
        }
    }

    return (true);
}

// A model whose quadratic terms cancel when x = y is substituted: x * z - y * z + z <= 2 and
// x * w - y * w + x * z - y * z + w <= 1 become linear, while x * z + w^2 <= 6 stays quadratic
ProblemPtr createCancellingTermsModel(EnvironmentPtr env)
{
    auto problem = std::make_shared<Problem>(env);
    problem->name = "cancelling_terms";

    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 4.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 4.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 3.0);
    auto w = std::make_shared<Variable>("w", E_VariableType::Real, 0.0, 3.0);
    problem->add(Variables { x, y, z, w });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

    for(auto& V : { x, z, w })
        objective->add(std::make_shared<LinearTerm>(-1.0, V));

    problem->add(objective);

    auto e1 = std::make_shared<LinearConstraint>("e1", 0.0, 0.0);
    e1->add(std::make_shared<LinearTerm>(1.0, x));
    e1->add(std::make_shared<LinearTerm>(-1.0, y));
    problem->add(e1);

    auto q1 = std::make_shared<QuadraticConstraint>("q1", SHOT_DBL_MIN, 2.0);
    q1->add(std::make_shared<QuadraticTerm>(1.0, x, z));
    q1->add(std::make_shared<QuadraticTerm>(-1.0, y, z));
    q1->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(q1);

    auto q2 = std::make_shared<QuadraticConstraint>("q2", SHOT_DBL_MIN, 1.0);
    q2->add(std::make_shared<QuadraticTerm>(1.0, x, w));
    q2->add(std::make_shared<QuadraticTerm>(-1.0, y, w));
    q2->add(std::make_shared<QuadraticTerm>(1.0, x, z));
    q2->add(std::make_shared<QuadraticTerm>(-1.0, y, z));
    q2->add(std::make_shared<LinearTerm>(1.0, w));
    problem->add(q2);

    auto q3 = std::make_shared<QuadraticConstraint>("q3", SHOT_DBL_MIN, 6.0);
    q3->add(std::make_shared<QuadraticTerm>(1.0, x, z));
    q3->add(std::make_shared<QuadraticTerm>(1.0, w, w));
    problem->add(q3);

    problem->finalize();
    return (problem);
}

// A substitution whose terms cancel those of the representative leaves a quadratic constraint without quadratic
// terms, which has to become a linear constraint, also when no variable is folded. Before, it stayed among the
// quadratic constraints and was counted as neither kind.
bool presolveCancellingTermsTest()
{
    bool passed = true;

    {
        auto solver = createTestSolver();
        auto env = solver->getEnvironment();
        solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

        auto problem = createCancellingTermsModel(env);
        auto copy = problem->createPresolveCopy();
        auto result
            = copy->applyPresolveEdits({ PresolveEdit::substituteVariable(0, 1, 1.0, 0.0, getConstraint(copy, "e1")) });

        passed = hasStatuses(result, { E_PresolveEditStatus::Applied }, "substitution") && passed;

        for(const std::string name : { "q1", "q2" })
        {
            auto linearConstraint = std::dynamic_pointer_cast<LinearConstraint>(getConstraint(copy, name));

            if(!linearConstraint || std::dynamic_pointer_cast<QuadraticConstraint>(linearConstraint)
                || std::find(copy->linearConstraints.begin(), copy->linearConstraints.end(), linearConstraint)
                    == copy->linearConstraints.end())
            {
                std::cout << "  " << name << " is not a linear constraint.\n";
                passed = false;
            }
        }

        if(!std::dynamic_pointer_cast<QuadraticConstraint>(getConstraint(copy, "q3")))
        {
            std::cout << "  q3 is not a quadratic constraint.\n";
            passed = false;
        }

        auto& properties = copy->properties;

        if(properties.numberOfNumericConstraints != 3 || properties.numberOfLinearConstraints != 2
            || properties.numberOfQuadraticConstraints != 1 || copy->quadraticConstraints.size() != 1)
        {
            std::cout << "  The constraints are counted as " << properties.numberOfNumericConstraints << " = "
                      << properties.numberOfLinearConstraints << " linear + " << properties.numberOfQuadraticConstraints
                      << " quadratic.\n";
            passed = false;
        }
    }

    // The objective value is that of x = y = 4, z = 1.25 and w = 1, with and without the substitution
    double optimum = -6.25;

    for(bool useSubstitution : { true, false })
    {
        auto runSolver = createTestSolver();
        auto runEnv = runSolver->getEnvironment();
        runSolver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
        runSolver->updateSetting("Presolve.ProportionalVariables.Use", useSubstitution);
        runSolver->updateSetting("Termination.ObjectiveGap.Absolute", 1e-6);
        runSolver->updateSetting("Termination.ObjectiveGap.Relative", 1e-6);

        if(!runSolver->setProblem(createCancellingTermsModel(runEnv)) || !runSolver->solveProblem())
        {
            std::cout << "  The problem could not be solved.\n";
            return (false);
        }

        double objectiveValue = runSolver->getPrimalSolution().objValue;
        std::cout << "  Objective value " << (useSubstitution ? "with" : "without")
                  << " the substitution: " << objectiveValue << "\n";

        if(std::abs(objectiveValue - optimum) > 1e-4)
        {
            std::cout << "  Expected the objective value " << optimum << ".\n";
            passed = false;
        }
    }

    return (passed);
}

// The presolve report and summary give the technique, the constraint and the variable of the first contradiction, also
// when SHOT continues with Presolve.TerminateIfInfeasible off
bool presolveInfeasibilityCauseTest()
{
    bool passed = true;

    // x + y >= 5 and x - y <= 1 with x and y in [0, 2], or x^2 + 2*x <= -1 and y^2 + 2*y + x^2 <= 4 with x and y in
    // [0, 1], where x^2 + 2*x is tightened as a group of a square and a linear term of x
    auto createProblem = [](const EnvironmentPtr& env, bool isQuadratic)
    {
        auto problem = std::make_shared<Problem>(env);
        double upperBound = isQuadratic ? 1.0 : 2.0;
        auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, upperBound);
        auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, upperBound);
        problem->add(Variables { x, y });

        auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
        objective->add(std::make_shared<LinearTerm>(1.0, x));
        objective->add(std::make_shared<LinearTerm>(1.0, y));
        problem->add(objective);

        if(isQuadratic)
        {
            auto group = std::make_shared<QuadraticConstraint>("g1", SHOT_DBL_MIN, -1.0);
            group->add(std::make_shared<LinearTerm>(2.0, x));
            group->add(std::make_shared<QuadraticTerm>(1.0, x, x));
            problem->add(group);

            auto other = std::make_shared<QuadraticConstraint>("g2", SHOT_DBL_MIN, 4.0);
            other->add(std::make_shared<LinearTerm>(2.0, y));
            other->add(std::make_shared<QuadraticTerm>(1.0, y, y));
            other->add(std::make_shared<QuadraticTerm>(1.0, x, x));
            problem->add(other);
        }
        else
        {
            auto sum = std::make_shared<LinearConstraint>("c1", 5.0, SHOT_DBL_MAX);
            sum->add(std::make_shared<LinearTerm>(1.0, x));
            sum->add(std::make_shared<LinearTerm>(1.0, y));
            problem->add(sum);

            auto difference = std::make_shared<LinearConstraint>("c2", SHOT_DBL_MIN, 1.0);
            difference->add(std::make_shared<LinearTerm>(1.0, x));
            difference->add(std::make_shared<LinearTerm>(-1.0, y));
            problem->add(difference);
        }

        problem->finalize();
        return (problem);
    };

    for(bool isQuadratic : { false, true })
    {
        for(bool isTerminated : { true, false })
        {
            auto solver = createTestSolver();
            auto env = solver->getEnvironment();
            solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));
            solver->updateSetting("Presolve.TerminateIfInfeasible", isTerminated);

            if(!solver->setProblem(createProblem(env, isQuadratic)))
            {
                std::cout << "  The problem could not be set.\n";
                return (false);
            }

            if(env->results->isInfeasibilityProven != isTerminated)
            {
                std::cout << "  Presolve " << (isTerminated ? "does not show" : "shows")
                          << " that the problem is infeasible with Presolve.TerminateIfInfeasible "
                          << (isTerminated ? "on" : "off") << ".\n";
                passed = false;
            }

            // The first contradiction is a bound of x from the first constraint, in both problems
            if(isQuadratic)
                passed = hasFirstContradiction(env, "Feasibility-based", "g1", "x",
                             "Feasibility-based: constraint g1: x^2+2*x <= -1 has no solution in the domain [0, 1] of "
                             "x.")
                    && passed;
            else
                passed = hasFirstContradiction(env, "Feasibility-based", "c1", "x",
                             "Feasibility-based: constraint c1 gives x the lower bound 3, outside its domain [0, 2].")
                    && passed;
        }
    }

    // A constraint that cannot be fulfilled, without a technique, and a bound with an upper side
    BoundContradiction constraint;
    constraint.constraint = "e1";
    constraint.reason = "substitute x = y";

    BoundContradiction bound;
    bound.technique = "Optimality-based";
    bound.variable = "y";
    bound.lowerBound = SHOT_DBL_MIN;
    bound.upperBound = -1.0;
    bound.domainLowerBound = 0.0;
    bound.domainUpperBound = SHOT_DBL_MAX;

    for(auto& [contradiction, expected] : std::vector<std::pair<BoundContradiction, std::string>> {
            { constraint,
                "Constraint e1 cannot be fulfilled (substitute x = "
                "y)." },
            { bound, "Optimality-based: y gets the upper bound -1, outside its domain [0, inf]." } })
    {
        std::string cause = Report::describeBoundContradiction(contradiction);

        if(cause != expected)
        {
            std::cout << "  The cause is '" << cause << "' instead of '" << expected << "'.\n";
            passed = false;
        }
    }

    return (passed);
}

// (x + y)^2.5 + (y + z)^1.5 <= 1e9 with variables in [0, 300] is never violated, so all variables are fixed to zero.
// The expressions are then the powers of a base that is exactly zero, whose bounds are the value zero
bool presolvePowersOfZeroTest()
{
    for(double power : { 0.5, 1.5, 2.5, 2.0, 3.0 })
    {
        auto bounds = calculateIntervalPower(Interval(0.0), power);

        if(bounds.l() != 0.0 || bounds.u() != 0.0)
        {
            std::cout << "  The bounds of 0^" << power << " are [" << bounds.l() << ", " << bounds.u() << "].\n";
            return (false);
        }
    }

    auto solver = createTestSolver();
    auto env = solver->getEnvironment();
    solver->updateSetting("Output.Console.LogLevel", static_cast<int>(E_LogLevel::Off));

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, 0.0, 300.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, 0.0, 300.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, 0.0, 300.0);
    problem->add(Variables { x, y, z });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);
    objective->add(std::make_shared<LinearTerm>(1.0, x));
    objective->add(std::make_shared<LinearTerm>(1.0, y));
    objective->add(std::make_shared<LinearTerm>(1.0, z));
    problem->add(objective);

    auto createPower = [](const VariablePtr& first, const VariablePtr& second, double power) -> NonlinearExpressionPtr
    {
        return (std::make_shared<ExpressionPower>(
            std::make_shared<ExpressionSum>(
                std::make_shared<ExpressionVariable>(first), std::make_shared<ExpressionVariable>(second)),
            std::make_shared<ExpressionConstant>(power)));
    };

    auto constraint = std::make_shared<NonlinearConstraint>("c1", SHOT_DBL_MIN, 1e9);
    constraint->add(std::make_shared<ExpressionSum>(createPower(x, y, 2.5), createPower(y, z, 1.5)));
    problem->add(constraint);
    problem->finalize();

    if(!solver->setProblem(problem) || !solver->solveProblem())
    {
        std::cout << "  The problem could not be solved.\n";
        return (false);
    }

    if(!solver->hasPrimalSolution() || std::abs(solver->getPrimalSolution().objValue) > 1e-6)
    {
        std::cout << "  The optimal solution zero is not found.\n";
        return (false);
    }

    return (true);
}

// The domains of the powers in the signomial terms of a constraint give the lower bounds of the variables, also when
// the bounds of the other variables in the terms contain zero. The terms are only convex with these bounds.
bool presolveSignomialDomainTest()
{
    auto solver = createTestSolver();
    auto env = solver->getEnvironment();

    auto problem = std::make_shared<Problem>(env);
    auto x = std::make_shared<Variable>("x", E_VariableType::Real, -5.0, 10.0);
    auto y = std::make_shared<Variable>("y", E_VariableType::Real, -3.0, 10.0);
    auto z = std::make_shared<Variable>("z", E_VariableType::Real, -7.0, 10.0);
    problem->add({ x, y, z });

    auto objective = std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize);

    for(auto& V : { x, y, z })
        objective->add(std::make_shared<LinearTerm>(1.0, V));

    problem->add(objective);

    // -x^0.5 * y^0.5 - y^0.5 * z^0.5 <= -2
    auto constraint = std::make_shared<NonlinearConstraint>("powers", SHOT_DBL_MIN, -2.0);

    for(auto& V : { x, z })
    {
        SignomialElements elements { std::make_shared<SignomialElement>(V, 0.5),
            std::make_shared<SignomialElement>(y, 0.5) };
        constraint->add(std::make_shared<SignomialTerm>(-1.0, elements));
    }

    problem->add(constraint);
    problem->updateProperties();
    problem->finalize();

    if(!solver->setProblem(problem))
        return (false);

    for(auto& V : problem->allVariables)
    {
        if(V->lowerBound < 0.0)
        {
            std::cout << "  The lower bound of " << V->name << " is " << V->lowerBound << ".\n";
            return (false);
        }
    }

    if(env->reformulatedProblem->properties.convexity != E_ProblemConvexity::Convex)
    {
        std::cout << "  The reformulated problem is not convex.\n";
        return (false);
    }

    if(!solver->solveProblem() || !solver->hasPrimalSolution())
        return (false);

    // In the solution, y is twice as large as x and z
    double optimum = 2.0 * std::sqrt(2.0);

    if(std::abs(solver->getPrimalBound() - optimum) > 1e-2 || std::abs(solver->getGlobalDualBound() - optimum) > 1e-2)
    {
        std::cout << "  The bounds are " << solver->getGlobalDualBound() << " and " << solver->getPrimalBound()
                  << " instead of " << optimum << ".\n";
        return (false);
    }

    return (true);
}

int PresolveTest(int argc, char* argv[])
{
    int choice = 0;

    if(argc < 2 || std::sscanf(argv[1], "%d", &choice) != 1)
        return -1;

    bool passed = false;

    switch(choice)
    {
    case 1:
        std::cout << "Starting test of the presolve copy of problems read from files:\n";
        passed = presolveCopyOfFilesTest();
        break;
    case 2:
        std::cout << "Starting test of what the presolve copy keeps:\n";
        passed = presolveCopyKeepsModelTest();
        break;
    case 3:
        std::cout << "Starting test of substituting variables:\n";
        passed = presolveSubstitutionTest();
        break;
    case 4:
        std::cout << "Starting test of the edits and their preconditions:\n";
        passed = presolveEditPreconditionsTest();
        break;
    case 5:
        std::cout << "Starting test of substituting variables in problems read from files:\n";
        passed = presolveSubstitutionOfFilesTest();
        break;
    case 6:
        std::cout << "Starting test of postsolve of substitutions:\n";
        passed = presolvePostsolveTest();
        break;
    case 7:
        std::cout << "Starting test of protected variables and constraints:\n";
        passed = presolveProtectionTest();
        break;
    case 8:
        std::cout << "Starting test of folding fixed variables:\n";
        passed = presolveFoldFixedVariablesTest();
        break;
    case 9:
        std::cout << "Starting test of the reductions in rounds:\n";
        passed = presolveReductionsTest();
        break;
    case 10:
        std::cout << "Starting test of big-M tightening:\n";
        passed = presolveBigMTest();
        break;
    case 11:
        std::cout << "Starting test of substituting proportional variables:\n";
        passed = presolveProportionalVariablesTest();
        break;
    case 12:
        std::cout << "Starting test of fixing variables by monotonicity:\n";
        passed = presolveMonotonicityTest();
        break;
    case 13:
        std::cout << "Starting test of substituting variables defined by nonlinear equalities:\n";
        passed = presolveDefinitionSubstitutionTest();
        break;
    case 14:
        std::cout << "Starting test of substituting variables of the objective defined by one-sided constraints:\n";
        passed = presolveEpigraphSubstitutionTest();
        break;
    case 15:
        std::cout << "Starting test of presolving a problem that the MIP solver solves directly:\n";
        passed = presolveDirectSolveTest();
        break;
    case 16:
        std::cout << "Starting test of keeping a bound moved from a removed constraint in substitution:\n";
        passed = presolveSubstitutionTransferredBoundTest();
        break;
    case 17:
        std::cout << "Starting test of probing binary variables:\n";
        passed = presolveProbingTest();
        break;
    case 18:
        std::cout << "Starting test of conditional bounds from probing binary variables:\n";
        passed = presolveConditionalProbingTest();
        break;
    case 19:
        std::cout << "Starting test of quadratic terms that cancel in a substitution:\n";
        passed = presolveCancellingTermsTest();
        break;
    case 20:
        std::cout << "Starting test of replacing expressions defined by equalities:\n";
        passed = presolveDefinedExpressionsTest();
        break;
    case 21:
        std::cout << "Starting test of the cause of an infeasible problem in the presolve report:\n";
        passed = presolveInfeasibilityCauseTest();
        break;
    case 22:
        std::cout << "Starting test of powers of expressions that presolve fixes to zero:\n";
        passed = presolvePowersOfZeroTest();
        break;
    case 23:
        std::cout << "Starting test of bounds from the domains of the powers in signomial terms:\n";
        passed = presolveSignomialDomainTest();
        break;
    default:
        std::cout << "Test #" << choice << " does not exist!\n";
        return -1;
    }

    if(passed)
        std::cout << "Test passed.\n";
    else
        std::cout << "Test failed.\n";

    return (passed ? 0 : -1);
}
