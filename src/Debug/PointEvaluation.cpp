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
#include "../Output.h"
#include "../Settings.h"

#include "spdlog/fmt/fmt.h"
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

std::optional<VectorDouble> liftPointToReformulatedProblem(
    const EnvironmentPtr& env, const VectorDouble& originalPoint, std::string& reason, VectorString& notes)
{
    // A variable that presolve has eliminated keeps its index as an unused variable, and every substitution follows
    // from an equality that a feasible point fulfills, so the point is also one of the presolved problem
    if(!env->presolvedProblem || !env->reformulatedProblem
        || env->presolvedProblem->allVariables.size() != originalPoint.size())
    {
        reason = "the presolved problem has other variables";
        return (std::nullopt);
    }

    auto& reformulatedProblem = env->reformulatedProblem;

    if(reformulatedProblem->allVariables.size() < originalPoint.size())
    {
        reason = "model variable counts differ";
        return (std::nullopt);
    }

    for(size_t i = 0; i < originalPoint.size(); ++i)
    {
        auto& originalName = env->problem->allVariables[i]->name;

        if(env->presolvedProblem->allVariables[i]->name != originalName
            || reformulatedProblem->allVariables[i]->name != originalName)
        {
            reason = "model variable order differs";
            return (std::nullopt);
        }
    }

    // Keep unavailable coordinates marked so that a lift cannot silently use a later auxiliary value.
    size_t numberOfOriginalVariables = originalPoint.size();
    VectorDouble point = originalPoint;
    point.resize(reformulatedProblem->allVariables.size(), std::numeric_limits<double>::quiet_NaN());

    for(size_t i = numberOfOriginalVariables; i < point.size(); ++i)
    {
        auto V = std::dynamic_pointer_cast<AuxiliaryVariable>(reformulatedProblem->allVariables[i]);

        if(!V)
        {
            reason = "no definition for " + reformulatedProblem->allVariables[i]->name;
            return (std::nullopt);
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
                notes.push_back(fmt::format("Auxiliary {}: chose {} at a selector tie.", V->name, value));
            }

            if(V == reformulatedProblem->auxiliaryObjectiveVariable
                && !reformulatedProblem->objectiveFunction->properties.isMinimize)
                value = -value;

            if(!std::isfinite(value) || !std::isfinite(selectorValue))
            {
                reason = "non-finite value for " + V->name;
                return (std::nullopt);
            }

            point[i] = value;
        }
        catch(const std::exception& e)
        {
            reason = "could not calculate " + V->name + ": " + e.what();
            return (std::nullopt);
        }
    }

    return (point);
}

namespace
{
    // A value with the shortest representation that reads back as the same value, and a missing bound as inf
    std::string formatValue(double value)
    {
        if(value <= SHOT_DBL_MIN)
            return ("-inf");

        if(value >= SHOT_DBL_MAX)
            return ("inf");

        return (fmt::format("{}", value));
    }

    // A field that has a comma, a quote or a line break is quoted, with its quotes doubled
    std::string escapeField(const std::string& field)
    {
        if(field.find_first_of(",\"\n\r") == std::string::npos)
            return (field);

        std::string escaped = "\"";

        for(char c : field)
        {
            if(c == '"')
                escaped += '"';

            escaped += c;
        }

        return (escaped + "\"");
    }
} // namespace

PointEvaluationFile::PointEvaluationFile(const EnvironmentPtr& env, const std::string& filename)
{
    if(!env->settings->getSetting<bool>("Output.Debug.Enable"))
        return;

    auto path = env->settings->getSetting<std::string>("Output.Debug.Path") + "/" + filename;
    file.open(path, std::ios::out | std::ios::trunc);

    if(!file)
    {
        env->output->outputWarning(" Could not write the point evaluation to " + path + ".");
        return;
    }

    file << "problem,kind,name,value,lower,upper,violation\n";
    file.flush();
}

void PointEvaluationFile::write(const std::string& problemName, const std::string& kind, const std::string& name,
    const std::optional<double>& value, const std::optional<double>& lowerBound,
    const std::optional<double>& upperBound, double violation)
{
    auto formatOptional = [](const std::optional<double>& number) { return (number ? formatValue(*number) : ""); };

    file << problemName << ',' << kind << ',' << escapeField(name) << ',' << formatOptional(value) << ','
         << formatOptional(lowerBound) << ',' << formatOptional(upperBound) << ',' << formatValue(violation) << '\n';
}

void PointEvaluationFile::addLine(const std::string& problemName, const std::string& kind, const std::string& name,
    const std::optional<double>& value, const std::optional<double>& lowerBound,
    const std::optional<double>& upperBound, double violation)
{
    if(!file.is_open())
        return;

    write(problemName, kind, name, value, lowerBound, upperBound, violation);
    file.flush();
}

void PointEvaluationFile::addVariables(const std::string& problemName, const std::string& kind,
    const ProblemPtr& problem, const VectorDouble& point, const std::vector<std::pair<double, double>>& variableBounds)
{
    if(!file.is_open())
        return;

    for(auto& V : problem->allVariables)
    {
        auto index = V->getIndex();
        double value = point[index];
        auto [lowerBound, upperBound]
            = variableBounds.empty() ? std::make_pair(V->lowerBound, V->upperBound) : variableBounds[index];

        write(problemName, kind, V->name, value, lowerBound, upperBound,
            std::max({ lowerBound - value, value - upperBound, 0.0 }));
    }

    file.flush();
}

void PointEvaluationFile::addEvaluation(const std::string& problemName, const ProblemPtr& problem,
    const VectorDouble& point, const PointEvaluation& evaluation,
    const std::vector<std::pair<double, double>>& variableBounds)
{
    if(!file.is_open())
        return;

    write(problemName, "objective", "objective", evaluation.objectiveValue, std::nullopt, std::nullopt,
        std::isfinite(evaluation.objectiveValue) ? 0.0 : std::numeric_limits<double>::infinity());

    addVariables(problemName, "variable", problem, point, variableBounds);

    for(auto& V : problem->allVariables)
    {
        auto type = V->properties.type;

        if(type != E_VariableType::Binary && type != E_VariableType::Integer && type != E_VariableType::Semiinteger)
            continue;

        double value = point[V->getIndex()];
        write(problemName, "integrality", V->name, value, std::nullopt, std::nullopt,
            std::abs(value - std::round(value)));
    }

    for(auto& C : evaluation.constraintValues)
    {
        write(problemName, "constraint", C.constraint->name, C.functionValue, C.constraint->valueLHS,
            C.constraint->valueRHS, C.error);
    }

    // The violations of the semicontinuous domains and the special ordered sets, which have no value
    for(auto& V : evaluation.violations)
    {
        if(V.type != "lower bound" && V.type != "upper bound" && V.type != "integrality" && V.type != "constraint"
            && V.type != "objective")
        {
            write(problemName, V.type, V.name, std::nullopt, std::nullopt, std::nullopt, V.amount);
        }
    }

    file.flush();
}

void reportPointEvaluation(const EnvironmentPtr& env, const std::string& filename)
{
    auto& output = env->output;
    auto point = readPoint(env->problem, filename);
    output->outputInfo(fmt::format("Point is complete and finite ({} variables).", point.size()));

    double linearTolerance = env->settings->getSetting<double>("Primal.Tolerance.LinearConstraint");
    double nonlinearTolerance = env->settings->getSetting<double>("Primal.Tolerance.NonlinearConstraint");
    double integerTolerance = env->settings->getSetting<double>("Primal.Tolerance.Integer");

    PointEvaluationFile file(env, "point_evaluation.csv");

    // The value of each constraint is written at the debug level, since a large problem has many
    auto report = [&](const std::string& name, const std::string& problemName, const ProblemPtr& problem,
                      const VectorDouble& values, const std::vector<std::pair<double, double>>& variableBounds = { })
    {
        auto evaluation
            = evaluatePoint(problem, values, linearTolerance, nonlinearTolerance, integerTolerance, variableBounds);
        file.addEvaluation(problemName, problem, values, evaluation, variableBounds);
        output->outputInfo("");
        output->outputInfo(name);
        output->outputInfo("Objective value: " + formatValue(evaluation.objectiveValue));

        for(auto& C : evaluation.constraintValues)
        {
            output->outputDebug(fmt::format("  {}: value {}, bounds [{}, {}], violation {}", C.constraint->name,
                formatValue(C.functionValue), formatValue(C.constraint->valueLHS), formatValue(C.constraint->valueRHS),
                formatValue(C.error)));
        }

        output->outputInfo(fmt::format("Violations above tolerance: {}", evaluation.violations.size()));

        for(auto& V : evaluation.violations)
            output->outputInfo(fmt::format("  {} {}: {}", V.type, V.name, formatValue(V.amount)));
    };

    report("Original problem (input bounds)", "original", env->problem, point, env->originalVariableBounds);

    output->outputInfo("");
    output->outputInfo("Current bounds in the original problem");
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
    {
        output->outputInfo(
            fmt::format("  {}: value {}, bounds [{}, {}], violation {}", V->name, formatValue(point[V->getIndex()]),
                formatValue(V->lowerBound), formatValue(V->upperBound), formatValue(violation)));
    }

    if(boundViolations.empty())
        output->outputInfo("  No bound violations above tolerance.");

    file.addVariables("original", "current bounds", env->problem, point, { });

    std::string reason;
    VectorString notes;
    auto liftedPoint = liftPointToReformulatedProblem(env, point, reason, notes);

    for(auto& N : notes)
        output->outputInfo("  " + N);

    if(!liftedPoint)
    {
        output->outputInfo("");
        output->outputInfo("Reformulated problem: inconclusive (" + reason + ").");
        file.addLine("reformulated", "inconclusive", reason, std::nullopt, std::nullopt, std::nullopt, 0.0);
        return;
    }

    // Bounds that only hold for some optimal solutions reach the reformulated problem from the presolved problem
    if(env->presolvedProblem->hasNonGlobalBounds())
    {
        output->outputInfo("");
        output->outputInfo("Note: presolve applied dual reductions (Presolve.DualReductions), which keep only some "
                           "optimal solutions. A feasible point can violate the reformulated problem because of them. "
                           "Rerun with Presolve.DualReductions=0 to check feasibility only.");
    }

    report("Reformulated problem (current bounds)", "reformulated", env->reformulatedProblem, *liftedPoint);
}

} // namespace SHOT
