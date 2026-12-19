/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "PointEvaluation.h"

#include "../Environment.h"
#include "../Model/Problem.h"
#include "../Settings.h"

#include "tinyxml2.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>

namespace SHOT
{

VectorDouble readPoint(const ProblemPtr& problem, const std::string& filename)
{
    std::map<std::string, size_t> variableIndices;

    for(auto& V : problem->allVariables)
    {
        if(!variableIndices.emplace(V->name, V->getIndex()).second)
            throw std::runtime_error("Ambiguous variable name in the model: " + V->name);
    }

    VectorDouble point(problem->allVariables.size());
    std::vector<bool> hasValue(point.size(), false);

    auto addValue = [&](const std::string& name, const std::string& text)
    {
        auto variable = variableIndices.find(name);

        if(variable == variableIndices.end())
            throw std::runtime_error("Unknown variable in point: " + name);

        size_t index = variable->second;

        if(hasValue[index])
            throw std::runtime_error("Duplicate value in point for " + name);

        size_t end = 0;
        double value;

        try
        {
            value = std::stod(text, &end);
        }
        catch(const std::exception&)
        {
            throw std::runtime_error("Invalid value in point for " + name + ": " + text);
        }

        if(text.find_first_not_of(" \t\r\n", end) != std::string::npos)
            throw std::runtime_error("Invalid value in point for " + name + ": " + text);

        if(!std::isfinite(value))
            throw std::runtime_error("Point is not finite: " + name + " = " + text);

        point[index] = value;
        hasValue[index] = true;
    };

    if(filename.size() >= 5 && filename.compare(filename.size() - 5, 5, ".osrl") == 0)
    {
        tinyxml2::XMLDocument document;

        if(document.LoadFile(filename.c_str()) != tinyxml2::XML_SUCCESS)
            throw std::runtime_error(std::string("Could not read OSrL point: ") + document.ErrorStr());

        auto optimization = document.FirstChildElement("osrl");

        if(optimization)
            optimization = optimization->FirstChildElement("optimization");

        auto solution = optimization ? optimization->FirstChildElement("solution") : nullptr;
        bool foundValues = false;

        for(; solution; solution = solution->NextSiblingElement("solution"))
        {
            auto variables = solution->FirstChildElement("variables");
            auto values = variables ? variables->FirstChildElement("values") : nullptr;

            if(!values)
                continue;

            for(auto var = values->FirstChildElement("var"); var; var = var->NextSiblingElement("var"))
            {
                if(!var->Attribute("name") || !var->GetText())
                    throw std::runtime_error("OSrL point requires a name and a value for each variable.");

                addValue(var->Attribute("name"), var->GetText());
            }

            foundValues = true;
            break;
        }

        if(!foundValues)
            throw std::runtime_error("OSrL file has no numeric primal variable values.");
    }
    else
    {
        std::ifstream input(filename);

        if(!input)
            throw std::runtime_error("Could not open point file: " + filename);

        std::string line;
        size_t lineNumber = 0;

        while(std::getline(input, line))
        {
            ++lineNumber;
            std::istringstream row(line);
            row >> std::ws;

            if(row.eof() || row.peek() == '#')
                continue;

            std::string name;
            std::string value;
            std::string extra;

            if(!(row >> std::quoted(name) >> value) || (row >> extra && extra.front() != '#'))
                throw std::runtime_error("Expected a variable name and value on line " + std::to_string(lineNumber));

            addValue(name, value);
        }

        if(input.bad())
            throw std::runtime_error("Could not read point file: " + filename);
    }

    std::string missing;

    for(auto& V : problem->allVariables)
    {
        if(!hasValue[V->getIndex()])
            missing += (missing.empty() ? "" : ", ") + V->name;
    }

    if(!missing.empty())
        throw std::runtime_error("Point is incomplete. Missing values: " + missing);

    return point;
}

PointEvaluation evaluatePoint(const ProblemPtr& problem, const VectorDouble& point, double linearTolerance,
    double nonlinearTolerance, double integerTolerance, const std::vector<std::pair<double, double>>& variableBounds)
{
    if(point.size() != problem->allVariables.size()
        || !std::all_of(point.begin(), point.end(), [](double value) { return std::isfinite(value); }))
        throw std::invalid_argument("Point must have one finite value for each model variable.");

    if(!variableBounds.empty() && variableBounds.size() != point.size())
        throw std::invalid_argument("Variable bounds must have one pair for each model variable.");

    PointEvaluation evaluation;
    evaluation.objectiveValue = problem->objectiveFunction->calculateValue(point);

    auto addViolation = [&](const std::string& type, const std::string& name, double amount, double tolerance)
    {
        if(amount > tolerance)
            evaluation.violations.push_back({ type, name, amount });
    };

    for(auto& V : problem->allVariables)
    {
        auto index = V->getIndex();
        double value = point[index];
        auto [lowerBound, upperBound]
            = variableBounds.empty() ? std::make_pair(V->lowerBound, V->upperBound) : variableBounds[index];

        addViolation("lower bound", V->name, lowerBound - value, linearTolerance);
        addViolation("upper bound", V->name, value - upperBound, linearTolerance);

        auto type = V->properties.type;

        if(type == E_VariableType::Binary || type == E_VariableType::Integer || type == E_VariableType::Semiinteger)
            addViolation("integrality", V->name, std::abs(value - std::round(value)), integerTolerance);

        if(type == E_VariableType::Semicontinuous || type == E_VariableType::Semiinteger)
        {
            double gap = V->semiBound < 0.0 ? value - V->semiBound : V->semiBound - value;
            addViolation("semivariable domain", V->name, std::min(std::abs(value), gap), linearTolerance);
        }
    }

    for(size_t i = 0; i < problem->specialOrderedSets.size(); ++i)
    {
        auto& S = problem->specialOrderedSets[i];
        // An SOS violation is the largest magnitude that must be zeroed, minimized over the allowed supports. The
        // weights give the order of the variables, in which an SOS2 support is two adjacent variables; not every reader
        // stores the variables in this order.
        std::vector<size_t> order(S->variables.size());

        for(size_t j = 0; j < order.size(); ++j)
            order[j] = j;

        if(S->weights.size() == S->variables.size())
        {
            std::stable_sort(order.begin(), order.end(),
                [&](size_t first, size_t second) { return S->weights[first] < S->weights[second]; });
        }

        VectorDouble magnitudes;

        for(auto j : order)
            magnitudes.push_back(std::abs(point[S->variables[j]->getIndex()]));

        if(magnitudes.empty())
            continue;

        VectorDouble suffixMax(magnitudes.size() + 1, 0.0);

        for(size_t j = magnitudes.size(); j > 0; --j)
            suffixMax[j - 1] = std::max(magnitudes[j - 1], suffixMax[j]);

        size_t supportSize = S->type == E_SOSType::Two && magnitudes.size() > 1 ? 2 : 1;
        double violation = suffixMax.front();
        double prefixMax = 0.0;

        for(size_t j = 0; j + supportSize <= magnitudes.size(); ++j)
        {
            violation = std::min(violation, std::max(prefixMax, suffixMax[j + supportSize]));
            prefixMax = std::max(prefixMax, magnitudes[j]);
        }

        addViolation(S->type == E_SOSType::Two ? "SOS2" : "SOS1", std::to_string(i + 1), violation, linearTolerance);
    }

    for(auto& C : problem->numericConstraints)
    {
        auto value = C->calculateNumericValue(point);

        if(!std::isfinite(value.functionValue))
            value.error = std::numeric_limits<double>::infinity();

        double tolerance
            = C->properties.classification == E_ConstraintClassification::Linear ? linearTolerance : nonlinearTolerance;
        addViolation("constraint", C->name, value.error, tolerance);
        evaluation.constraintValues.push_back(std::move(value));
    }

    if(!std::isfinite(evaluation.objectiveValue))
        addViolation("objective", problem->name, std::numeric_limits<double>::infinity(), 0.0);

    std::stable_sort(evaluation.violations.begin(), evaluation.violations.end(),
        [](const PointViolation& first, const PointViolation& second) { return first.amount > second.amount; });

    return evaluation;
}

void reportPointEvaluation(const EnvironmentPtr& env, const std::string& filename, std::ostream& stream)
{
    auto point = readPoint(env->problem, filename);
    stream << "Point is complete and finite (" << point.size() << " variables).\n"
           << std::setprecision(std::numeric_limits<double>::max_digits10);

    double linearTolerance = env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint");
    double nonlinearTolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");
    double integerTolerance = env->settings->getSetting<double>("Primal.Tolerance.Integer");

    auto report = [&](const std::string& name, const ProblemPtr& problem, const VectorDouble& values,
                      const std::vector<std::pair<double, double>>& variableBounds = { })
    {
        auto evaluation
            = evaluatePoint(problem, values, linearTolerance, nonlinearTolerance, integerTolerance, variableBounds);
        stream << '\n' << name << "\nObjective value: " << evaluation.objectiveValue << '\n';

        for(auto& C : evaluation.constraintValues)
        {
            stream << "  " << C.constraint->name << ": value " << C.functionValue << ", bounds ["
                   << C.constraint->valueLHS << ", " << C.constraint->valueRHS << "], violation " << C.error << '\n';
        }

        stream << "Violations above tolerance: " << evaluation.violations.size() << '\n';

        for(auto& V : evaluation.violations)
            stream << "  " << V.type << " " << V.name << ": " << V.amount << '\n';
    };

    report("Original problem (input bounds)", env->problem, point, env->originalVariableBounds);

    stream << "\nCurrent bounds in the original problem\n";
    std::vector<std::pair<double, VariablePtr>> boundViolations;

    for(auto& V : env->problem->allVariables)
    {
        double value = point[V->getIndex()];
        double violation = std::max(V->lowerBound - value, value - V->upperBound);

        if(violation > linearTolerance)
            boundViolations.emplace_back(violation, V);
    }

    std::stable_sort(boundViolations.begin(), boundViolations.end(),
        [](const auto& first, const auto& second) { return first.first > second.first; });

    for(auto& [violation, V] : boundViolations)
        stream << "  " << V->name << ": value " << point[V->getIndex()] << ", bounds [" << V->lowerBound << ", "
               << V->upperBound << "], violation " << violation << '\n';

    if(boundViolations.empty())
        stream << "  No bound violations above tolerance.\n";

    if(!env->presolvedProblem || !env->reformulatedProblem || env->presolvedProblem->hasEliminatedVariables()
        || env->presolvedProblem->allVariables.size() != point.size())
    {
        stream << "\nReformulated problem: inconclusive (no forward mapping after presolve substitutions).\n";
        return;
    }

    auto& reformulatedProblem = env->reformulatedProblem;

    if(reformulatedProblem->allVariables.size() < point.size())
    {
        stream << "\nReformulated problem: inconclusive (model variable counts differ).\n";
        return;
    }

    for(size_t i = 0; i < point.size(); ++i)
    {
        auto& originalName = env->problem->allVariables[i]->name;

        if(env->presolvedProblem->allVariables[i]->name != originalName
            || reformulatedProblem->allVariables[i]->name != originalName)
        {
            stream << "\nReformulated problem: inconclusive (model variable order differs).\n";
            return;
        }
    }

    // Keep unavailable coordinates marked so that a lift cannot silently use a later auxiliary value.
    size_t numberOfOriginalVariables = point.size();
    point.resize(reformulatedProblem->allVariables.size(), std::numeric_limits<double>::quiet_NaN());

    for(size_t i = numberOfOriginalVariables; i < point.size(); ++i)
    {
        auto V = std::dynamic_pointer_cast<AuxiliaryVariable>(reformulatedProblem->allVariables[i]);

        if(!V)
        {
            stream << "\nReformulated problem: inconclusive (no definition for "
                   << reformulatedProblem->allVariables[i]->name << ").\n";
            return;
        }

        try
        {
            auto type = V->properties.auxiliaryType;
            bool isSelector = type == E_AuxiliaryVariableType::Complementarity
                || type == E_AuxiliaryVariableType::AbsoluteValueSign;
            double selectorValue
                = isSelector && V->nonlinearExpression ? V->nonlinearExpression->calculate(point) : 1.0;
            double value = V->calculate(point);

            if(isSelector && selectorValue == 0.0)
            {
                value = V->upperBound < 1.0 ? 0.0 : 1.0;
                stream << "  Auxiliary " << V->name << ": chose " << value << " at a selector tie.\n";
            }

            if(V == reformulatedProblem->auxiliaryObjectiveVariable
                && !reformulatedProblem->objectiveFunction->properties.isMinimize)
                value = -value;

            if(!std::isfinite(value) || !std::isfinite(selectorValue))
            {
                stream << "\nReformulated problem: inconclusive (non-finite value for " << V->name << ").\n";
                return;
            }

            point[i] = value;
        }
        catch(const std::exception& e)
        {
            stream << "\nReformulated problem: inconclusive (could not calculate " << V->name << ": " << e.what()
                   << ").\n";
            return;
        }
    }

    // Bounds that only hold for some optimal solutions reach the reformulated problem from the presolved problem
    if(env->presolvedProblem->hasNonGlobalBounds())
    {
        stream << "\nNote: presolve applied dual reductions (Presolve.DualReductions), which keep only some optimal "
                  "solutions. A feasible point can violate the reformulated problem because of them. Rerun with "
                  "Presolve.DualReductions=0 to check feasibility only.\n";
    }

    report("Reformulated problem (current bounds)", reformulatedProblem, point);
}

} // namespace SHOT
