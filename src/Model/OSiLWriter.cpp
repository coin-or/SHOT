/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "OSiLWriter.h"

#include "Constraints.h"
#include "NonlinearExpressions.h"
#include "ObjectiveFunction.h"
#include "Problem.h"
#include "Terms.h"
#include "Variables.h"

#include "../Output.h"
#include "../Settings.h"
#include "../Utilities.h"

#include "spdlog/fmt/fmt.h"
#include "tinyxml2.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <vector>

namespace SHOT
{

namespace
{
    bool isMissingBound(double value) { return (value <= SHOT_DBL_MIN || value >= SHOT_DBL_MAX); }

    // The shortest representation that reads back as the same value
    std::string formatNumber(double value, const std::string& where)
    {
        if(!std::isfinite(value))
            throw std::runtime_error(fmt::format("the value {} in {} cannot be written", value, where));

        return (fmt::format("{}", value));
    }

    class OSiLWriter
    {
    public:
        explicit OSiLWriter(const ProblemPtr& writtenProblem) : problem(writtenProblem) { }

        std::string write()
        {
            auto osil = document.NewElement("osil");
            osil->SetAttribute("xmlns", "os.optimizationservices.org");
            document.InsertFirstChild(document.NewDeclaration());
            document.InsertEndChild(osil);

            auto header = document.NewElement("instanceHeader");
            auto name = document.NewElement("name");
            name->SetText(problem->name.c_str());
            header->InsertEndChild(name);
            osil->InsertEndChild(header);

            instanceData = document.NewElement("instanceData");
            osil->InsertEndChild(instanceData);

            writeVariables();
            writeObjective();
            writeConstraints();
            writeLinearCoefficients();
            writeQuadraticCoefficients();
            writeNonlinearExpressions();
            writeSpecialOrderedSets();

            tinyxml2::XMLPrinter printer;
            document.Print(&printer);
            return (printer.CStr());
        }

    private:
        ProblemPtr problem;
        tinyxml2::XMLDocument document;
        tinyxml2::XMLElement* instanceData = nullptr;

        // The quadratic terms and the nonlinear expressions of the objective (index -1) and the constraints
        std::vector<std::tuple<int, double, int, int>> quadraticTerms;
        std::vector<std::pair<int, tinyxml2::XMLElement*>> nonlinearExpressions;

        tinyxml2::XMLElement* createNumber(double value, const std::string& where)
        {
            auto element = document.NewElement("number");
            element->SetAttribute("value", formatNumber(value, where).c_str());
            return (element);
        }

        tinyxml2::XMLElement* createVariable(const VariablePtr& variable)
        {
            auto element = document.NewElement("variable");
            element->SetAttribute("idx", variable->getIndex());
            return (element);
        }

        tinyxml2::XMLElement* createElement(
            const std::string& name, std::initializer_list<tinyxml2::XMLElement*> children)
        {
            auto element = document.NewElement(name.c_str());

            for(auto C : children)
                element->InsertEndChild(C);

            return (element);
        }

        tinyxml2::XMLElement* createExpression(const NonlinearExpressionPtr& expression, const std::string& where)
        {
            auto unary = [&](const std::string& name)
            {
                return (createElement(
                    name, { createExpression(std::static_pointer_cast<ExpressionUnary>(expression)->child, where) }));
            };

            auto binary = [&](const std::string& name)
            {
                auto E = std::static_pointer_cast<ExpressionBinary>(expression);
                return (createElement(
                    name, { createExpression(E->firstChild, where), createExpression(E->secondChild, where) }));
            };

            auto general = [&](const std::string& name)
            {
                auto element = document.NewElement(name.c_str());

                for(auto& C : std::static_pointer_cast<ExpressionGeneral>(expression)->children)
                    element->InsertEndChild(createExpression(C, where));

                return (element);
            };

            switch(expression->getType())
            {
            case E_NonlinearExpressionTypes::Constant:
                return (createNumber(std::static_pointer_cast<ExpressionConstant>(expression)->constant, where));
            case E_NonlinearExpressionTypes::Variable:
                return (createVariable(std::static_pointer_cast<ExpressionVariable>(expression)->variable));
            case E_NonlinearExpressionTypes::Negate:
                return (unary("negate"));
            case E_NonlinearExpressionTypes::Invert:
                return (createElement("divide",
                    { createNumber(1.0, where),
                        createExpression(std::static_pointer_cast<ExpressionUnary>(expression)->child, where) }));
            case E_NonlinearExpressionTypes::SquareRoot:
                return (unary("sqrt"));
            case E_NonlinearExpressionTypes::Log:
                return (unary("ln"));
            case E_NonlinearExpressionTypes::Exp:
                return (unary("exp"));
            case E_NonlinearExpressionTypes::Square:
                return (unary("square"));
            case E_NonlinearExpressionTypes::Cos:
                return (unary("cos"));
            case E_NonlinearExpressionTypes::Sin:
                return (unary("sin"));
            case E_NonlinearExpressionTypes::Tan:
                return (unary("tan"));
            case E_NonlinearExpressionTypes::ArcCos:
                return (unary("arccos"));
            case E_NonlinearExpressionTypes::ArcSin:
                return (unary("arcsin"));
            case E_NonlinearExpressionTypes::ArcTan:
                return (unary("arctan"));
            case E_NonlinearExpressionTypes::Abs:
                return (unary("abs"));
            case E_NonlinearExpressionTypes::ErrorFunction:
            {
                // The function of SHOT is the distribution function of the standard normal distribution (errorf in
                // GAMS), and erf in OSiL is the error function: errorf(x) = (1 + erf(x / sqrt(2))) / 2
                auto argument = createElement("product",
                    { createNumber(1.0 / std::sqrt(2.0), where),
                        createExpression(std::static_pointer_cast<ExpressionUnary>(expression)->child, where) });

                return (createElement("product",
                    { createNumber(0.5, where),
                        createElement("sum", { createNumber(1.0, where), createElement("erf", { argument }) }) }));
            }
            case E_NonlinearExpressionTypes::SignPower:
            {
                auto E = std::static_pointer_cast<ExpressionSignPower>(expression);
                return (createElement(
                    "signpower", { createExpression(E->child, where), createNumber(E->exponent, where) }));
            }
            case E_NonlinearExpressionTypes::Sinh:
                return (unary("sinh"));
            case E_NonlinearExpressionTypes::Cosh:
                return (unary("cosh"));
            case E_NonlinearExpressionTypes::Tanh:
                return (unary("tanh"));
            case E_NonlinearExpressionTypes::Divide:
                return (binary("divide"));
            case E_NonlinearExpressionTypes::Power:
                return (binary("power"));
            case E_NonlinearExpressionTypes::Sum:
                return (general("sum"));
            case E_NonlinearExpressionTypes::Product:
                return (general("product"));
            }

            throw std::runtime_error(fmt::format("the nonlinear expression of type {} in {} cannot be written",
                static_cast<int>(expression->getType()), where));
        }

        // The monomial and signomial terms and the nonlinear expression of a function as one expression, or nothing
        tinyxml2::XMLElement* createNonlinearFunction(const MonomialTerms& monomialTerms,
            const SignomialTerms& signomialTerms, const NonlinearExpressionPtr& expression, const std::string& where)
        {
            std::vector<tinyxml2::XMLElement*> parts;

            for(auto& T : monomialTerms)
            {
                auto product = document.NewElement("product");
                product->InsertEndChild(createNumber(T->coefficient, where));

                for(auto& V : T->variables)
                    product->InsertEndChild(createVariable(V));

                parts.push_back(product);
            }

            for(auto& T : signomialTerms)
            {
                auto product = document.NewElement("product");
                product->InsertEndChild(createNumber(T->coefficient, where));

                for(auto& E : T->elements)
                    product->InsertEndChild(
                        createElement("power", { createVariable(E->variable), createNumber(E->power, where) }));

                parts.push_back(product);
            }

            if(expression)
                parts.push_back(createExpression(expression, where));

            if(parts.empty())
                return (nullptr);

            if(parts.size() == 1)
                return (parts.front());

            auto sum = document.NewElement("sum");

            for(auto P : parts)
                sum->InsertEndChild(P);

            return (sum);
        }

        void writeVariables()
        {
            auto variables = document.NewElement("variables");
            variables->SetAttribute("numberOfVariables", static_cast<int>(problem->allVariables.size()));

            for(size_t i = 0; i < problem->allVariables.size(); i++)
            {
                auto& V = problem->allVariables[i];
                auto where = "the variable " + V->name;

                // The terms refer to the variables by their indices
                if(V->getIndex() != static_cast<int>(i))
                    throw std::runtime_error(
                        fmt::format("{} has the index {} at position {}", where, V->getIndex(), i));

                auto element = document.NewElement("var");
                element->SetAttribute("name", V->name.c_str());

                double lowerBound = V->lowerBound;
                double upperBound = V->upperBound;
                std::string type;

                switch(V->properties.type)
                {
                case E_VariableType::Real:
                    type = "C";
                    break;
                case E_VariableType::Binary:
                    type = "B";
                    break;
                case E_VariableType::Integer:
                    type = "I";
                    break;
                case E_VariableType::Semicontinuous:
                case E_VariableType::Semiinteger:
                    type = V->properties.type == E_VariableType::Semicontinuous ? "D" : "J";

                    // The domain is zero and the values between the semibound and the other bound, and in OSiL the
                    // bound that is not zero is the semibound
                    if(std::isnan(V->semiBound) || V->semiBound == 0.0)
                    {
                        type = V->properties.type == E_VariableType::Semicontinuous ? "C" : "I";
                    }
                    else if(V->semiBound > 0.0)
                    {
                        lowerBound = V->semiBound;
                    }
                    else
                    {
                        upperBound = V->semiBound;
                    }

                    break;
                case E_VariableType::None:
                    throw std::runtime_error(fmt::format("{} has no type", where));
                }

                element->SetAttribute("type", type.c_str());

                // The lower bound is zero by default in OSiL
                if(lowerBound <= SHOT_DBL_MIN)
                    element->SetAttribute("lb", "-INF");
                else
                    element->SetAttribute("lb", formatNumber(lowerBound, where).c_str());

                if(!isMissingBound(upperBound))
                    element->SetAttribute("ub", formatNumber(upperBound, where).c_str());

                variables->InsertEndChild(element);
            }

            instanceData->InsertEndChild(variables);
        }

        void writeObjective()
        {
            auto objectives = document.NewElement("objectives");
            objectives->SetAttribute("numberOfObjectives", 1);

            auto& objective = problem->objectiveFunction;
            auto element = document.NewElement("obj");
            element->SetAttribute(
                "maxOrMin", objective->direction == E_ObjectiveFunctionDirection::Minimize ? "min" : "max");
            element->SetAttribute("constant", formatNumber(objective->constant, "the objective").c_str());

            int numberOfCoefficients = 0;

            if(auto linear = std::dynamic_pointer_cast<LinearObjectiveFunction>(objective))
            {
                for(auto& T : linear->linearTerms)
                {
                    if(T->coefficient == 0.0)
                        continue;

                    auto coefficient = document.NewElement("coef");
                    coefficient->SetAttribute("idx", T->variable->getIndex());
                    coefficient->SetText(formatNumber(T->coefficient, "the objective").c_str());
                    element->InsertEndChild(coefficient);
                    numberOfCoefficients++;
                }
            }

            if(auto quadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective))
            {
                for(auto& T : quadratic->quadraticTerms)
                    quadraticTerms.emplace_back(
                        -1, T->coefficient, T->firstVariable->getIndex(), T->secondVariable->getIndex());
            }

            if(auto nonlinear = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective))
            {
                if(auto expression = createNonlinearFunction(nonlinear->monomialTerms, nonlinear->signomialTerms,
                       nonlinear->nonlinearExpression, "the objective"))
                    nonlinearExpressions.emplace_back(-1, expression);
            }

            element->SetAttribute("numberOfObjCoef", numberOfCoefficients);
            objectives->InsertEndChild(element);
            instanceData->InsertEndChild(objectives);
        }

        void writeConstraints()
        {
            if(problem->numericConstraints.empty())
                return;

            auto constraints = document.NewElement("constraints");
            constraints->SetAttribute("numberOfConstraints", static_cast<int>(problem->numericConstraints.size()));

            for(size_t i = 0; i < problem->numericConstraints.size(); i++)
            {
                auto& C = problem->numericConstraints[i];
                auto where = "the constraint " + C->name;
                auto element = document.NewElement("con");
                element->SetAttribute("name", C->name.c_str());

                // The reader has no constant of a constraint, so it is moved to the bounds
                if(!isMissingBound(C->valueLHS))
                    element->SetAttribute("lb", formatNumber(C->valueLHS - C->constant, where).c_str());

                if(!isMissingBound(C->valueRHS))
                    element->SetAttribute("ub", formatNumber(C->valueRHS - C->constant, where).c_str());

                if(auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(C))
                {
                    for(auto& T : quadratic->quadraticTerms)
                    {
                        quadraticTerms.emplace_back(static_cast<int>(i), T->coefficient, T->firstVariable->getIndex(),
                            T->secondVariable->getIndex());
                    }
                }

                if(auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(C))
                {
                    if(auto expression = createNonlinearFunction(
                           nonlinear->monomialTerms, nonlinear->signomialTerms, nonlinear->nonlinearExpression, where))
                        nonlinearExpressions.emplace_back(static_cast<int>(i), expression);
                }

                constraints->InsertEndChild(element);
            }

            instanceData->InsertEndChild(constraints);
        }

        // In row format, the start of each constraint and the columns and values of its terms
        void writeLinearCoefficients()
        {
            std::vector<int> starts { 0 };
            std::vector<int> columns;
            std::vector<std::string> values;

            for(auto& C : problem->numericConstraints)
            {
                if(auto linear = std::dynamic_pointer_cast<LinearConstraint>(C))
                {
                    for(auto& T : linear->linearTerms)
                    {
                        if(T->coefficient == 0.0)
                            continue;

                        columns.push_back(T->variable->getIndex());
                        values.push_back(formatNumber(T->coefficient, "the constraint " + C->name));
                    }
                }

                starts.push_back(static_cast<int>(columns.size()));
            }

            if(columns.empty())
                return;

            auto coefficients = document.NewElement("linearConstraintCoefficients");
            coefficients->SetAttribute("numberOfValues", static_cast<int>(columns.size()));

            auto addElements = [&](const std::string& name, const auto& elements)
            {
                auto list = document.NewElement(name.c_str());

                for(auto& E : elements)
                {
                    auto element = document.NewElement("el");

                    if constexpr(std::is_same_v<std::decay_t<decltype(E)>, std::string>)
                        element->SetText(E.c_str());
                    else
                        element->SetText(E);

                    list->InsertEndChild(element);
                }

                coefficients->InsertEndChild(list);
            };

            addElements("start", starts);
            addElements("colIdx", columns);
            addElements("value", values);

            instanceData->InsertEndChild(coefficients);
        }

        void writeQuadraticCoefficients()
        {
            if(quadraticTerms.empty())
                return;

            auto coefficients = document.NewElement("quadraticCoefficients");
            coefficients->SetAttribute("numberOfQuadraticTerms", static_cast<int>(quadraticTerms.size()));

            for(auto& [index, coefficient, first, second] : quadraticTerms)
            {
                auto element = document.NewElement("qTerm");
                element->SetAttribute("idx", index);
                element->SetAttribute("idxOne", first);
                element->SetAttribute("idxTwo", second);
                element->SetAttribute("coef", formatNumber(coefficient, "a quadratic term").c_str());
                coefficients->InsertEndChild(element);
            }

            instanceData->InsertEndChild(coefficients);
        }

        void writeNonlinearExpressions()
        {
            if(nonlinearExpressions.empty())
                return;

            auto expressions = document.NewElement("nonlinearExpressions");
            expressions->SetAttribute("numberOfNonlinearExpressions", static_cast<int>(nonlinearExpressions.size()));

            for(auto& [index, expression] : nonlinearExpressions)
            {
                auto element = document.NewElement("nl");
                element->SetAttribute("idx", index);
                element->InsertEndChild(expression);
                expressions->InsertEndChild(element);
            }

            instanceData->InsertEndChild(expressions);
        }

        // The variables of a set are written in the order of their weights, since the reader has no weights
        void writeSpecialOrderedSets()
        {
            if(problem->specialOrderedSets.empty())
                return;

            auto sets = document.NewElement("specialOrderedSets");
            sets->SetAttribute("numberOfSpecialOrderedSets", static_cast<int>(problem->specialOrderedSets.size()));

            for(auto& S : problem->specialOrderedSets)
            {
                std::vector<size_t> order(S->variables.size());
                std::iota(order.begin(), order.end(), 0);

                if(S->weights.size() == S->variables.size())
                {
                    std::stable_sort(order.begin(), order.end(),
                        [&S](size_t first, size_t second) { return (S->weights[first] < S->weights[second]); });
                }

                auto element = document.NewElement("sos");
                element->SetAttribute("type", S->type == E_SOSType::One ? 1 : 2);
                element->SetAttribute("numberOfVar", static_cast<int>(S->variables.size()));

                for(auto i : order)
                    element->InsertEndChild(createVariableReference(S->variables[i]));

                sets->InsertEndChild(element);
            }

            instanceData->InsertEndChild(sets);
        }

        tinyxml2::XMLElement* createVariableReference(const VariablePtr& variable)
        {
            auto element = document.NewElement("var");
            element->SetAttribute("idx", variable->getIndex());
            return (element);
        }
    };
} // namespace

std::string getProblemAsOSiL(const ProblemPtr& problem)
{
    if(!problem || !problem->objectiveFunction)
        throw std::runtime_error("the problem has no objective function");

    return (OSiLWriter(problem).write());
}

void writeDebugProblemOSiL(const EnvironmentPtr& env, const ProblemPtr& problem, const std::string& filename)
{
    auto path = env->settings->getSetting<std::string>("Output.Debug.Path") + "/" + filename;

    try
    {
        if(!Utilities::writeStringToFile(path, getProblemAsOSiL(problem)))
            env->output->outputWarning(fmt::format(" Could not write the problem to {}.", path));
    }
    catch(const std::exception& e)
    {
        env->output->outputWarning(fmt::format(" The problem is not written to {}, since {}.", path, e.what()));
    }
}

} // namespace SHOT
