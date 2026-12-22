/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "ModelingSystemOSiL.h"

#include "../Output.h"
#include "../Settings.h"
#include "../Timing.h"
#include "../Utilities.h"

#include "../Model/Problem.h"

#include "tinyxml2.h"

#ifdef HAS_STD_FILESYSTEM
#include <filesystem>
namespace fs = std;
#endif

#ifdef HAS_STD_EXPERIMENTAL_FILESYSTEM
#include <experimental/filesystem>
namespace fs = std::experimental;
#endif

namespace SHOT
{

namespace
{
    // tinyxml2 gives a null pointer for an element, attribute or value that is missing from the file; these give an
    // error instead, which the sections of createProblem() report as a malformed file

    const tinyxml2::XMLElement* getChildElement(const tinyxml2::XMLElement* parent, const char* name)
    {
        auto child = parent->FirstChildElement(name);

        if(child == nullptr)
            throw Exception(fmt::format("the element {} has no element {}", parent->Name(), name));

        return (child);
    }

    const char* getAttribute(const tinyxml2::XMLElement* element, const char* name)
    {
        auto value = element->Attribute(name);

        if(value == nullptr)
            throw Exception(fmt::format("an element {} has no attribute {}", element->Name(), name));

        return (value);
    }

    const char* getText(const tinyxml2::XMLElement* element)
    {
        auto text = element->GetText();

        if(text == nullptr)
            throw Exception(fmt::format("an element {} has no value", element->Name()));

        return (text);
    }

    // An index into a list of the given size, e.g., of the constraints
    size_t getIndex(int index, size_t size, const char* description)
    {
        if(index < 0 || static_cast<size_t>(index) >= size)
            throw Exception(fmt::format("the {} index {} is not below {}", description, index, size));

        return (static_cast<size_t>(index));
    }

    // The arguments of a function in a nonlinear expression, skipping comments
    tinyxml2::XMLElement* getFirstArgument(tinyxml2::XMLElement* function)
    {
        auto argument = function->FirstChildElement();

        if(argument == nullptr)
            throw Exception(fmt::format("the function {} has no argument", function->Name()));

        return (argument);
    }

    tinyxml2::XMLElement* getSecondArgument(tinyxml2::XMLElement* function, tinyxml2::XMLElement* firstArgument)
    {
        auto argument = firstArgument->NextSiblingElement();

        if(argument == nullptr)
            throw Exception(fmt::format("the function {} has only one argument", function->Name()));

        return (argument);
    }
} // namespace

ModelingSystemOSiL::ModelingSystemOSiL(EnvironmentPtr envPtr) : IModelingSystem(envPtr) { }

ModelingSystemOSiL::~ModelingSystemOSiL() = default;

void ModelingSystemOSiL::updateSettings([[maybe_unused]] SettingsPtr settings) { }

E_ProblemCreationStatus ModelingSystemOSiL::createProblem(ProblemPtr& problem, const std::string& filename)
{
    if(false && !fs::filesystem::exists(fs::filesystem::path(filename)))
    {
        env->output->outputError("Problem file \"" + filename + "\" does not exist.");

        return (E_ProblemCreationStatus::FileDoesNotExist);
    }

    ScopedTimer initializationTimer(env->timing, "ProblemInitialization");

    fs::filesystem::path problemFile(filename);

    using namespace tinyxml2;

    XMLDocument osilDocument;

    auto result = osilDocument.LoadFile(filename.c_str());

    if(result != XML_SUCCESS)
    {
        env->output->outputError(
            fmt::format("Could not read problem from OSiL file {}:", filename), std::to_string(result));
        return (E_ProblemCreationStatus::ErrorInFile);
    }

    auto osilNode = osilDocument.FirstChildElement("osil");
    auto instanceData = (osilNode != nullptr) ? osilNode->FirstChildElement("instanceData") : nullptr;

    if(instanceData == nullptr)
    {
        env->output->outputError(
            fmt::format("The OSiL file {} has no element instanceData in an element osil.", filename));
        return (E_ProblemCreationStatus::ErrorInFile);
    }

    // The name is optional, also the header that has it
    if(auto header = osilNode->FirstChildElement("instanceHeader"))
    {
        if(auto nameNode = header->FirstChildElement("name"); nameNode != nullptr && nameNode->GetText() != nullptr)
            problem->name = nameNode->GetText();
    }

    // A file without variables is reported below
    auto variablesNodes = instanceData->FirstChildElement("variables");

    double minLBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MinimumLowerBound");
    double maxUBCont = env->settings->getSetting<double>("Model.Variables.Continuous.MaximumUpperBound");
    double minLBInt = env->settings->getSetting<double>("Model.Variables.Integer.MinimumLowerBound");
    double maxUBInt = env->settings->getSetting<double>("Model.Variables.Integer.MaximumUpperBound");

    int variableIndex = 0;

    // Read the variables
    for(auto V = (variablesNodes != nullptr) ? variablesNodes->FirstChildElement("var") : nullptr; V != nullptr;
        V = V->NextSiblingElement("var"))
    {
        if(V->Attribute("name") == NULL)
        {
            env->output->outputError(fmt::format("The variable with index {} has no name.", variableIndex));
            return (E_ProblemCreationStatus::ErrorInVariables);
        }

        auto variableName = (V->Attribute("name") != NULL) ? V->Attribute("name") : "x" + std::to_string(variableIndex);

        char type = (V->Attribute("type") != NULL) ? V->Attribute("type")[0] : 'C';

        double variableLB = (V->Attribute("lb") != NULL) ? std::stod(V->Attribute("lb")) : 0.0; // By OSiL definition
        double variableUB = (V->Attribute("ub") != NULL) ? std::stod(V->Attribute("ub")) : SHOT_DBL_MAX;
        double semiBound = NAN;

        // Whether a missing or too large integer bound is replaced with the limit from the settings
        bool hasArtificialLowerBound = false;
        bool hasArtificialUpperBound = false;

        E_VariableType variableType;

        switch(type)
        {
        case 'C':
            variableType = E_VariableType::Real;

            if(variableLB < minLBCont)
                variableLB = minLBCont;

            if(variableUB > maxUBCont)
                variableUB = maxUBCont;

            break;

        case 'B':
            variableType = E_VariableType::Binary;

            if(variableLB < 0.0)
                variableLB = 0.0;

            if(variableUB > 1.0)
                variableUB = 1.0;

            break;

        case 'I':
            variableType = E_VariableType::Integer;

            if(variableLB < minLBInt)
            {
                variableLB = minLBInt;
                hasArtificialLowerBound = true;
            }

            if(variableUB > maxUBInt)
            {
                variableUB = maxUBInt;
                hasArtificialUpperBound = true;
            }

            break;

        case 'D':

            if(variableLB < minLBCont)
                variableLB = minLBCont;

            if(variableUB > maxUBCont)
                variableUB = maxUBCont;

            if(variableLB > 0.0)
            {
                semiBound = variableLB;
                variableLB = 0.0;
                variableType = E_VariableType::Semicontinuous;
            }
            else if(variableUB < 0.0)
            {
                semiBound = variableUB;
                variableUB = 0.0;
                variableType = E_VariableType::Semicontinuous;
            }
            else
            {
                variableType = E_VariableType::Real;
            }

            break;

        case 'J':
            variableType = E_VariableType::Semiinteger;

            if(variableLB < minLBInt)
            {
                variableLB = minLBInt;
                hasArtificialLowerBound = true;
            }

            if(variableUB > maxUBInt)
            {
                variableUB = maxUBInt;
                hasArtificialUpperBound = true;
            }

            if(variableLB > 0.0)
            {
                semiBound = variableLB;
                variableLB = 0.0;
                variableType = E_VariableType::Semiinteger;
            }
            else if(variableUB < 0.0)
            {
                semiBound = variableUB;
                variableUB = 0.0;
                variableType = E_VariableType::Semiinteger;
            }
            else
            {
                variableType = E_VariableType::Integer;
            }

            break;

        default:
            env->output->outputError(fmt::format("The variable {} has the unknown type {}.", variableName, type));
            return (E_ProblemCreationStatus::ErrorInVariables);
        }

        auto variable = std::make_shared<SHOT::Variable>(variableName, variableType, variableLB, variableUB, semiBound);
        variable->properties.hasArtificialLowerBound = hasArtificialLowerBound;
        variable->properties.hasArtificialUpperBound = hasArtificialUpperBound;
        problem->add(std::move(variable));

        variableIndex++;
    }

    if(variableIndex == 0)
    {
        env->output->outputError(fmt::format("No variables defined."));
        return (E_ProblemCreationStatus::ErrorInVariables);
    }

    auto quadraticCoeffNodes = instanceData->FirstChildElement("quadraticCoefficients");

    // Flag constraints (and objective) with quadratic terms, will add the terms themselves later on after objetive
    // and constraint have been created
    std::map<int, bool> containsQuadraticTerms;

    try
    {
        if(quadraticCoeffNodes != NULL)
        {
            for(auto QT = quadraticCoeffNodes->FirstChildElement("qTerm"); QT != nullptr;
                QT = QT->NextSiblingElement("qTerm"))
            {
                int constraintIndex = std::stoi(getAttribute(QT, "idx"));

                // A term with a fixed variable is folded into a linear term or into the constant when the terms are
                // added below, so it does not make the constraint quadratic. Flagging it regardless would create a
                // quadratic constraint that never receives a quadratic term, leaving a linear constraint among the
                // quadratic ones and unaccounted for in the problem properties.
                VariablePtr firstVariable = problem->getVariable(std::stoi(getAttribute(QT, "idxOne")));
                VariablePtr secondVariable = problem->getVariable(std::stoi(getAttribute(QT, "idxTwo")));

                if(firstVariable->lowerBound == firstVariable->upperBound
                    || secondVariable->lowerBound == secondVariable->upperBound)
                    continue;

                containsQuadraticTerms.emplace(constraintIndex, true);
            }
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(fmt::format("Error when parsing quadratic terms: {}", e.what()));
        return (E_ProblemCreationStatus::ErrorInConstraints);
    }

    auto nonlinearExprNodes = instanceData->FirstChildElement("nonlinearExpressions");

    // Flag constraints (and objective) with nonlinear expressions, will add the expressions when creating the
    // objects
    std::map<int, NonlinearExpressionPtr> nonlinearConstraints;

    try
    {
        if(nonlinearExprNodes != NULL)
        {
            for(auto EXPR = nonlinearExprNodes->FirstChildElement("nl"); EXPR != nullptr;
                EXPR = EXPR->NextSiblingElement("nl"))
            {
                int constraintIndex = std::stoi(getAttribute(EXPR, "idx"));
                auto expression = EXPR->FirstChildElement();

                if(expression == nullptr)
                    throw Exception(fmt::format("the expression with index {} is empty", constraintIndex));

                nonlinearConstraints.emplace(constraintIndex, convertNonlinearNode(expression, problem));
            }
        }
    }
    catch(const std::exception& e)
    {
        // The reason, e.g., an operator that SHOT does not support, such as the gamma function
        env->output->outputError(fmt::format("Error when parsing nonlinear expressions: {}", e.what()));
        return (E_ProblemCreationStatus::ErrorInConstraints);
    }

    // Read constraints
    auto constraintsNodes = instanceData->FirstChildElement("constraints");

    int constraintCounter = 0;

    try
    {
        if(constraintsNodes != NULL)
        {
            for(auto C = constraintsNodes->FirstChildElement("con"); C != nullptr; C = C->NextSiblingElement("con"))
            {
                double lowerBound = (C->Attribute("lb") != NULL) ? std::stod(C->Attribute("lb")) : SHOT_DBL_MIN;
                double upperBound = (C->Attribute("ub") != NULL) ? std::stod(C->Attribute("ub")) : SHOT_DBL_MAX;

                auto name
                    = (C->Attribute("name") != NULL) ? C->Attribute("name") : "con" + std::to_string(constraintCounter);

                auto nonlinearExpression = nonlinearConstraints.find(constraintCounter);
                auto hasQuadraticTerms = containsQuadraticTerms.find(constraintCounter);

                if(nonlinearExpression != nonlinearConstraints.end())
                    problem->add(std::make_shared<NonlinearConstraint>(
                        name, nonlinearExpression->second, lowerBound, upperBound));
                else if(hasQuadraticTerms != containsQuadraticTerms.end())
                    problem->add(std::make_shared<QuadraticConstraint>(name, lowerBound, upperBound));
                else
                    problem->add(std::make_shared<LinearConstraint>(name, lowerBound, upperBound));

                constraintCounter++;
            }
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(fmt::format("Error when parsing constraints: {}", e.what()));
        return (E_ProblemCreationStatus::ErrorInConstraints);
    }

    try
    {
        auto objectivesNodes = instanceData->FirstChildElement("objectives");
        auto objective = (objectivesNodes != nullptr) ? objectivesNodes->FirstChildElement("obj") : nullptr;

        // A problem without an objective, e.g., a system of equations, is solved by minimizing zero
        if(objective == nullptr)
        {
            if(nonlinearConstraints.count(-1) > 0 || containsQuadraticTerms.count(-1) > 0)
                throw Exception("there are terms of the objective function, but no objective function");

            problem->add(std::make_shared<LinearObjectiveFunction>(E_ObjectiveFunctionDirection::Minimize));
        }
        else
        {
            if(objective->NextSiblingElement("obj") != nullptr)
                throw Exception("there is more than one objective function");

            E_ObjectiveFunctionDirection direction
                = (std::string("min").compare(getAttribute(objective, "maxOrMin")) == 0)
                ? E_ObjectiveFunctionDirection::Minimize
                : E_ObjectiveFunctionDirection::Maximize;

            double constant
                = (objective->Attribute("constant") != NULL) ? std::stod(objective->Attribute("constant")) : 0.0;

            auto nonlinearObjectiveExpression = nonlinearConstraints.find(-1);
            auto objectiveHasQuadraticTerms = containsQuadraticTerms.find(-1);

            if(nonlinearObjectiveExpression != nonlinearConstraints.end())
                problem->add(std::make_shared<NonlinearObjectiveFunction>(
                    direction, nonlinearObjectiveExpression->second, constant));
            else if(objectiveHasQuadraticTerms != containsQuadraticTerms.end())
                problem->add(std::make_shared<QuadraticObjectiveFunction>(direction, constant));
            else
                problem->add(std::make_shared<LinearObjectiveFunction>(direction, constant));

            for(auto C = objective->FirstChildElement("coef"); C != nullptr; C = C->NextSiblingElement("coef"))
            {
                int index = std::stoi(getAttribute(C, "idx"));
                double coefficient = std::stod(getText(C));

                std::dynamic_pointer_cast<LinearObjectiveFunction>(problem->objectiveFunction)
                    ->add(std::make_shared<LinearTerm>(coefficient, problem->getVariable(index)));
            }
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(fmt::format("Error when parsing objective function: {}", e.what()));
        return (E_ProblemCreationStatus::ErrorInObjective);
    }

    try
    {
        if(quadraticCoeffNodes != NULL)
        {
            for(auto QT = quadraticCoeffNodes->FirstChildElement("qTerm"); QT != nullptr;
                QT = QT->NextSiblingElement("qTerm"))
            {
                int placementIndex = std::stoi(getAttribute(QT, "idx"));
                double coefficient = (QT->Attribute("coef") != NULL) ? std::stod(QT->Attribute("coef")) : 1.0;
                int firstVariableIndex = std::stoi(getAttribute(QT, "idxOne"));
                int secondVariableIndex = std::stoi(getAttribute(QT, "idxTwo"));

                if(placementIndex != -1)
                    getIndex(placementIndex, problem->numericConstraints.size(), "constraint");

                VariablePtr firstVariable = problem->getVariable(firstVariableIndex);
                VariablePtr secondVariable = problem->getVariable(secondVariableIndex);

                bool firstVariableFixed = firstVariable->lowerBound == firstVariable->upperBound;
                bool secondVariableFixed = secondVariable->lowerBound == secondVariable->upperBound;

                if(placementIndex == -1)
                {
                    if(firstVariableFixed && secondVariableFixed)
                    {
                        (std::static_pointer_cast<LinearObjectiveFunction>(problem->objectiveFunction))->constant
                            += coefficient * firstVariable->lowerBound * secondVariable->lowerBound;
                    }
                    else if(firstVariableFixed)
                    {
                        std::dynamic_pointer_cast<LinearObjectiveFunction>(problem->objectiveFunction)
                            ->add(
                                std::make_shared<LinearTerm>(coefficient * firstVariable->lowerBound, secondVariable));
                    }
                    else if(secondVariableFixed)
                    {
                        std::dynamic_pointer_cast<LinearObjectiveFunction>(problem->objectiveFunction)
                            ->add(
                                std::make_shared<LinearTerm>(coefficient * secondVariable->lowerBound, firstVariable));
                    }
                    else
                    {
                        std::dynamic_pointer_cast<QuadraticObjectiveFunction>(problem->objectiveFunction)
                            ->add(std::make_shared<QuadraticTerm>(coefficient, firstVariable, secondVariable));
                    }
                }
                else
                {
                    if(firstVariableFixed && secondVariableFixed)
                    {
                        std::dynamic_pointer_cast<LinearConstraint>(problem->numericConstraints[placementIndex])
                            ->constant += coefficient * firstVariable->lowerBound * secondVariable->lowerBound;
                    }
                    else if(firstVariableFixed)
                    {
                        std::dynamic_pointer_cast<LinearConstraint>(problem->numericConstraints[placementIndex])
                            ->add(
                                std::make_shared<LinearTerm>(coefficient * firstVariable->lowerBound, secondVariable));
                    }
                    else if(secondVariableFixed)
                    {
                        std::dynamic_pointer_cast<LinearConstraint>(problem->numericConstraints[placementIndex])
                            ->add(
                                std::make_shared<LinearTerm>(coefficient * secondVariable->lowerBound, firstVariable));
                    }
                    else
                    {
                        std::dynamic_pointer_cast<QuadraticConstraint>(problem->numericConstraints[placementIndex])
                            ->add(std::make_shared<QuadraticTerm>(coefficient, firstVariable, secondVariable));
                    }
                }
            }
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(fmt::format("Error when parsing quadratic terms: {}", e.what()));
        return (E_ProblemCreationStatus::ErrorInConstraints);
    }

    try
    {
        auto linConCoeffNodes = instanceData->FirstChildElement("linearConstraintCoefficients");

        int numberOfCoeffs
            = (linConCoeffNodes == NULL) ? 0 : std::stoi(getAttribute(linConCoeffNodes, "numberOfValues"));

        if(numberOfCoeffs > 0)
        {
            VectorInteger startIndices;
            VectorInteger indices(numberOfCoeffs);
            VectorDouble coefficients(numberOfCoeffs);

            bool isRowFormat = (linConCoeffNodes->FirstChildElement("colIdx") != NULL) ? true : false;

            for(auto E = getChildElement(linConCoeffNodes, "start")->FirstChildElement("el"); E != nullptr;
                E = E->NextSiblingElement("el"))
            {
                int mult = (E->Attribute("mult") != NULL) ? std::stoi(E->Attribute("mult")) : 1;
                int incr = (E->Attribute("incr") != NULL) ? std::stoi(E->Attribute("incr")) : 0;
                int value = std::stoi(getText(E));

                for(int i = 0; i < mult; i++)
                {
                    int start = value + i * incr;

                    // The number of terms is the end of the last row or column
                    if(start < 0 || start > numberOfCoeffs)
                        throw Exception(
                            fmt::format("the start {} of the linear terms is not between 0 and their number {}", start,
                                numberOfCoeffs));

                    startIndices.push_back(start);
                }
            }

            size_t numberOfStarts
                = (isRowFormat ? problem->numericConstraints.size() : problem->allVariables.size()) + 1;

            if(startIndices.size() < numberOfStarts)
                throw Exception(
                    fmt::format("there are {} starts of the linear terms of {} rows or columns instead of {}",
                        startIndices.size(), numberOfStarts - 1, numberOfStarts));

            std::string rowOrColIdx = isRowFormat ? "colIdx" : "rowIdx";

            int counter = 0;

            for(auto E = getChildElement(linConCoeffNodes, rowOrColIdx.c_str())->FirstChildElement("el"); E != nullptr;
                E = E->NextSiblingElement("el"))
            {
                int mult = (E->Attribute("mult") != NULL) ? std::stoi(E->Attribute("mult")) : 1;
                int incr = (E->Attribute("incr") != NULL) ? std::stoi(E->Attribute("incr")) : 0;
                int value = std::stoi(getText(E));

                for(int i = 0; i < mult; i++)
                {
                    if(counter == numberOfCoeffs)
                        throw Exception(
                            fmt::format("there are more indices of linear terms than their number {}", numberOfCoeffs));

                    indices[counter] = value + i * incr;
                    counter++;
                }
            }

            counter = 0;

            for(auto E = getChildElement(linConCoeffNodes, "value")->FirstChildElement("el"); E != nullptr;
                E = E->NextSiblingElement("el"))
            {
                int mult = (E->Attribute("mult") != NULL) ? std::stoi(E->Attribute("mult")) : 1;
                int incr = (E->Attribute("incr") != NULL) ? std::stoi(E->Attribute("incr")) : 0;
                double value = std::stod(getText(E));

                for(int i = 0; i < mult; i++)
                {
                    if(counter == numberOfCoeffs)
                        throw Exception(
                            fmt::format("there are more values of linear terms than their number {}", numberOfCoeffs));

                    coefficients[counter] = value + i * incr;
                    counter++;
                }
            }

            counter = 0;

            // The terms of a constraint are added all at once, since adding them one by one searches the terms
            // added to the constraint so far for every term
            std::vector<LinearTerms> constraintLinearTerms(problem->numericConstraints.size());

            if(isRowFormat)
            {
                for(size_t i = 0; i < problem->numericConstraints.size(); i++)
                {
                    while(counter < startIndices[i + 1])
                    {
                        auto variable = problem->getVariable(indices[counter]);

                        if(variable->lowerBound == variable->upperBound)
                            std::dynamic_pointer_cast<LinearConstraint>(problem->numericConstraints[i])->constant
                                += coefficients[counter] * variable->lowerBound;
                        else
                            constraintLinearTerms[i].push_back(
                                std::make_shared<LinearTerm>(coefficients[counter], variable));

                        counter++;
                    }
                }
            }
            else
            {
                for(size_t i = 0; i < problem->allVariables.size(); i++)
                {
                    while(counter < startIndices[i + 1])
                    {
                        auto variable = problem->allVariables[i];
                        auto constraintIndex
                            = getIndex(indices[counter], problem->numericConstraints.size(), "constraint");

                        if(variable->lowerBound == variable->upperBound)
                            std::dynamic_pointer_cast<LinearConstraint>(problem->numericConstraints[constraintIndex])
                                ->constant += coefficients[counter] * variable->lowerBound;
                        else
                            constraintLinearTerms[constraintIndex].push_back(
                                std::make_shared<LinearTerm>(coefficients[counter], variable));

                        counter++;
                    }
                }
            }

            for(size_t i = 0; i < problem->numericConstraints.size(); i++)
            {
                if(constraintLinearTerms[i].size() > 0)
                    std::dynamic_pointer_cast<LinearConstraint>(problem->numericConstraints[i])
                        ->add(constraintLinearTerms[i]);
            }
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(fmt::format("Error when parsing linear terms in constraints: {}", e.what()));
        return (E_ProblemCreationStatus::ErrorInConstraints);
    }

    // Read the SOS
    try
    {
        auto SOSNodes = instanceData->FirstChildElement("specialOrderedSets");

        if(SOSNodes != NULL)
        {
            for(auto S = SOSNodes->FirstChildElement("sos"); S != nullptr; S = S->NextSiblingElement("sos"))
            {
                int SOSType = (S->Attribute("type") != NULL) ? std::stoi(S->Attribute("type")) : 1;
                int numVariables = (S->Attribute("numberOfVar") != NULL) ? std::stoi(S->Attribute("numberOfVar")) : 1;

                Variables variables;
                variables.reserve(numVariables);

                for(auto VAR = S->FirstChildElement("var"); VAR != nullptr; VAR = VAR->NextSiblingElement("var"))
                {
                    int sosVariableIndex = std::stoi(getAttribute(VAR, "idx"));
                    variables.push_back(problem->getVariable(sosVariableIndex));
                }

                problem->add(
                    std::make_shared<SpecialOrderedSet>((SOSType == 1) ? E_SOSType::One : E_SOSType::Two, variables));
            }
        }
    }
    catch(const std::exception& e)
    {
        env->output->outputError(fmt::format("Error when parsing special ordered sets: {}", e.what()));
        return (E_ProblemCreationStatus::ErrorInConstraints);
    }

    problem->finalize();

    return (E_ProblemCreationStatus::NormalCompletion);
}

NonlinearExpressionPtr ModelingSystemOSiL::convertNonlinearNode(tinyxml2::XMLNode* node, const ProblemPtr& destination)
{
    auto element = node->ToElement();

    if(element == nullptr)
        throw Exception("a node of a nonlinear expression is not a function");

    std::string expressionType = element->Name();

    if(expressionType.compare("plus") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        auto secondChildNode = getSecondArgument(element, firstChildNode);

        return std::make_shared<ExpressionSum>(
            convertNonlinearNode(firstChildNode, destination), convertNonlinearNode(secondChildNode, destination));
    }
    else if(expressionType.compare("sum") == 0)
    {
        NonlinearExpressions terms;

        for(auto C = node->FirstChildElement(); C != nullptr; C = C->NextSiblingElement())
            terms.push_back(convertNonlinearNode(C, destination));

        switch(terms.size())
        {
        case 0:
            return std::make_shared<ExpressionConstant>(0.);
        case 1:
            return terms[0];
        default:
            return std::make_shared<ExpressionSum>(terms);
        }
    }
    else if(expressionType.compare("minus") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        auto secondChildNode = getSecondArgument(element, firstChildNode);

        return std::make_shared<ExpressionSum>(convertNonlinearNode(firstChildNode, destination),
            std::make_shared<ExpressionNegate>(convertNonlinearNode(secondChildNode, destination)));
    }
    else if(expressionType.compare("negate") == 0)
    {
        auto firstChildNode = getFirstArgument(element);

        return std::make_shared<ExpressionNegate>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("times") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        auto secondChildNode = getSecondArgument(element, firstChildNode);

        return std::make_shared<ExpressionProduct>(
            convertNonlinearNode(firstChildNode, destination), convertNonlinearNode(secondChildNode, destination));
    }
    else if(expressionType.compare("divide") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        auto secondChildNode = getSecondArgument(element, firstChildNode);

        return std::make_shared<ExpressionDivide>(
            convertNonlinearNode(firstChildNode, destination), convertNonlinearNode(secondChildNode, destination));
    }
    else if(expressionType.compare("power") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        auto secondChildNode = getSecondArgument(element, firstChildNode);

        return std::make_shared<ExpressionPower>(
            convertNonlinearNode(firstChildNode, destination), convertNonlinearNode(secondChildNode, destination));
    }
    else if(expressionType.compare("product") == 0)
    {
        NonlinearExpressions factors;

        for(auto C = node->FirstChildElement(); C != nullptr; C = C->NextSiblingElement())
            factors.push_back(convertNonlinearNode(C, destination));

        switch(factors.size())
        {
        case 0:
            return std::make_shared<ExpressionConstant>(0.);
        case 1:
            return factors[0];
        default:
            return std::make_shared<ExpressionProduct>(factors);
        }
    }
    else if(expressionType.compare("max") == 0 || expressionType.compare("min") == 0)
    {
        NonlinearExpressions arguments;

        for(auto C = node->FirstChildElement(); C != nullptr; C = C->NextSiblingElement())
            arguments.push_back(convertNonlinearNode(C, destination));

        if(arguments.size() == 0)
            throw OperationNotImplementedException(fmt::format("{} without arguments", expressionType));

        return ((expressionType.compare("max") == 0) ? createMaximum(arguments) : createMinimum(arguments));
    }
    else if(expressionType.compare("abs") == 0)
    {
        auto firstChildNode = getFirstArgument(element);

        return std::make_shared<ExpressionAbs>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("erf") == 0)
    {
        // The error function is given by the distribution function of the standard normal distribution, which is
        // the function SHOT has (errorf in GAMS): erf(x) = 2 * errorf(sqrt(2) * x) - 1
        auto firstChildNode = getFirstArgument(element);

        auto argument = std::make_shared<ExpressionProduct>(
            std::make_shared<ExpressionConstant>(std::sqrt(2.0)), convertNonlinearNode(firstChildNode, destination));

        return std::make_shared<ExpressionSum>(
            std::make_shared<ExpressionProduct>(
                std::make_shared<ExpressionConstant>(2.0), std::make_shared<ExpressionErrorFunction>(argument)),
            std::make_shared<ExpressionConstant>(-1.0));
    }
    else if(expressionType.compare("signpower") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        auto secondChildNode = getSecondArgument(element, firstChildNode);

        auto exponent = convertNonlinearNode(secondChildNode, destination);

        if(exponent->getType() != E_NonlinearExpressionTypes::Constant)
            throw OperationNotImplementedException(
                "the OSiL function signpower is only supported with a constant exponent");

        double exponentValue = std::static_pointer_cast<ExpressionConstant>(exponent)->constant;

        if(!(exponentValue > 0.0))
            throw OperationNotImplementedException(
                "the OSiL function signpower is only supported with a positive exponent");

        return std::make_shared<ExpressionSignPower>(convertNonlinearNode(firstChildNode, destination), exponentValue);
    }
    else if(expressionType.compare("square") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionSquare>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("sqrt") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionSquareRoot>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("ln") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionLog>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("exp") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionExp>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("sin") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionSin>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("cos") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionCos>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("tan") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionTan>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("arcsin") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionArcSin>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("arccos") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionArcCos>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("arctan") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionArcTan>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("sinh") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionSinh>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("cosh") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionCosh>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("tanh") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionTanh>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("squareRoot") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionSquareRoot>(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("arcsinh") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return createArcSinh(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("arccosh") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return createArcCosh(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("arctanh") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return createArcTanh(convertNonlinearNode(firstChildNode, destination));
    }
    else if(expressionType.compare("cot") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionInvert>(
            std::make_shared<ExpressionTan>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("sec") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionInvert>(
            std::make_shared<ExpressionCos>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("csc") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionInvert>(
            std::make_shared<ExpressionSin>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("coth") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionInvert>(
            std::make_shared<ExpressionTanh>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("sech") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionInvert>(
            std::make_shared<ExpressionCosh>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("csch") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionInvert>(
            std::make_shared<ExpressionSinh>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("log10") == 0)
    {
        auto firstChildNode = getFirstArgument(element);
        return std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(1.0 / std::log(10.0)),
            std::make_shared<ExpressionLog>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("log") == 0)
    {
        // log(b, x) = ln(x)/ln(b), with the base as the first child
        auto firstChildNode = getFirstArgument(element);
        auto secondChildNode = getSecondArgument(element, firstChildNode);

        return std::make_shared<ExpressionDivide>(
            std::make_shared<ExpressionLog>(convertNonlinearNode(secondChildNode, destination)),
            std::make_shared<ExpressionLog>(convertNonlinearNode(firstChildNode, destination)));
    }
    else if(expressionType.compare("number") == 0)
    {
        // The value is optional
        auto value = element->Attribute("value");
        return std::make_shared<ExpressionConstant>((value != nullptr) ? std::stod(value) : 0.0);
    }
    else if(expressionType.compare("pi") == 0 || expressionType.compare("PI") == 0)
    {
        return std::make_shared<ExpressionConstant>(M_PI);
    }
    else if(expressionType.compare("E") == 0)
    {
        return std::make_shared<ExpressionConstant>(M_E);
    }
    else if(expressionType.compare("variable") == 0)
    {
        double coefficient = (element->Attribute("coef") != NULL) ? std::stod(element->Attribute("coef")) : 1.0;

        if(coefficient == 0.)
            return std::make_shared<ExpressionConstant>(0.);

        int variableIndex = std::stoi(getAttribute(element, "idx"));
        auto variable = destination->getVariable(variableIndex);

        if(variable->lowerBound == variable->upperBound)
            return std::make_shared<ExpressionConstant>(coefficient * variable->lowerBound);

        if(coefficient == 1.)
            return std::make_shared<ExpressionVariable>(variable);

        if(coefficient == -1.)
            return std::make_shared<ExpressionNegate>(
                std::make_shared<ExpressionVariable>(destination->getVariable(variableIndex)));

        return std::make_shared<ExpressionProduct>(std::make_shared<ExpressionConstant>(coefficient),
            std::make_shared<ExpressionVariable>(destination->getVariable(variableIndex)));
    }
    else
    {
        throw OperationNotImplementedException(fmt::format("unsupported OSiL function {}", expressionType));
    }

    return nullptr;
}

void ModelingSystemOSiL::finalizeSolution() { }

} // Namespace SHOT