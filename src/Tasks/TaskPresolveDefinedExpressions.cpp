/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveDefinedExpressions.h"

#include "../Output.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace SHOT
{

namespace
{
    // The nonlinear parts of a constraint or the objective, which have different classes but the same kinds of terms
    struct NonlinearParts
    {
        const LinearTerms* linearTerms = nullptr;
        const QuadraticTerms* quadraticTerms = nullptr;
        const MonomialTerms* monomialTerms = nullptr;
        const SignomialTerms* signomialTerms = nullptr;
        NonlinearExpressionPtr expression;
    };

    NonlinearParts getNonlinearParts(const NumericConstraintPtr& constraint)
    {
        NonlinearParts parts;

        if(auto linear = std::dynamic_pointer_cast<LinearConstraint>(constraint))
            parts.linearTerms = &linear->linearTerms;

        if(auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(constraint))
            parts.quadraticTerms = &quadratic->quadraticTerms;

        if(auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(constraint))
        {
            parts.monomialTerms = &nonlinear->monomialTerms;
            parts.signomialTerms = &nonlinear->signomialTerms;
            parts.expression = nonlinear->nonlinearExpression;
        }

        return (parts);
    }

    NonlinearParts getNonlinearParts(const ObjectiveFunctionPtr& objective)
    {
        NonlinearParts parts;

        if(auto linear = std::dynamic_pointer_cast<LinearObjectiveFunction>(objective))
            parts.linearTerms = &linear->linearTerms;

        if(auto quadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(objective))
            parts.quadraticTerms = &quadratic->quadraticTerms;

        if(auto nonlinear = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(objective))
        {
            parts.monomialTerms = &nonlinear->monomialTerms;
            parts.signomialTerms = &nonlinear->signomialTerms;
            parts.expression = nonlinear->nonlinearExpression;
        }

        return (parts);
    }

    // Keys of a term that do not depend on its coefficient or on the order of its variables
    std::string getQuadraticKey(const QuadraticTermPtr& term)
    {
        int first = term->firstVariable->getIndex();
        int second = term->secondVariable->getIndex();
        return ("Q" + std::to_string(std::min(first, second)) + "," + std::to_string(std::max(first, second)));
    }

    std::string getMonomialKey(const MonomialTermPtr& term)
    {
        std::vector<int> indexes;

        for(auto& V : term->variables)
            indexes.push_back(V->getIndex());

        std::sort(indexes.begin(), indexes.end());
        std::string key = "M";

        for(int index : indexes)
            key += std::to_string(index) + ",";

        return (key);
    }

    std::string getSignomialKey(const SignomialTermPtr& term)
    {
        std::vector<std::pair<int, double>> elements;

        for(auto& E : term->elements)
            elements.emplace_back(E->variable->getIndex(), E->power);

        std::sort(elements.begin(), elements.end());
        std::string key = "S";

        for(auto& [index, power] : elements)
            key += std::to_string(index) + "^" + fmt::format("{}", power) + ",";

        return (key);
    }

    // Hashes of the structure of each node of an expression, calculated once for each node, so that equal structures
    // have equal hashes
    class StructuralHashes
    {
    public:
        size_t get(const NonlinearExpressionPtr& expression)
        {
            if(auto it = hashes.find(expression); it != hashes.end())
                return (it->second);

            size_t hash = std::hash<int>()(static_cast<int>(expression->getType()));

            if(auto constant = std::dynamic_pointer_cast<ExpressionConstant>(expression))
                hash = combine(hash, std::hash<double>()(constant->constant));
            else if(auto variable = std::dynamic_pointer_cast<ExpressionVariable>(expression))
                hash = combine(hash, std::hash<int>()(variable->variable->getIndex()));
            else if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(expression))
            {
                if(auto signPower = std::dynamic_pointer_cast<ExpressionSignPower>(expression))
                    hash = combine(hash, std::hash<double>()(signPower->exponent));

                hash = combine(hash, get(unary->child));
            }
            else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(expression))
            {
                hash = combine(combine(hash, get(binary->firstChild)), get(binary->secondChild));
            }
            else if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(expression))
            {
                for(auto& child : general->children)
                    hash = combine(hash, get(child));
            }

            hashes.emplace(expression, hash);
            return (hash);
        }

        // Calls visit for each node of the expression, after its hash is known
        template <typename Visit> void forEachNode(const NonlinearExpressionPtr& expression, Visit&& visit)
        {
            get(expression);
            std::vector<NonlinearExpressionPtr> stack { expression };

            while(!stack.empty())
            {
                auto node = stack.back();
                stack.pop_back();
                visit(node, hashes[node]);

                if(auto unary = std::dynamic_pointer_cast<ExpressionUnary>(node))
                    stack.push_back(unary->child);
                else if(auto binary = std::dynamic_pointer_cast<ExpressionBinary>(node))
                {
                    stack.push_back(binary->firstChild);
                    stack.push_back(binary->secondChild);
                }
                else if(auto general = std::dynamic_pointer_cast<ExpressionGeneral>(node))
                {
                    for(auto& child : general->children)
                        stack.push_back(child);
                }
            }
        }

    private:
        std::unordered_map<NonlinearExpressionPtr, size_t> hashes;

        static size_t combine(size_t seed, size_t value)
        {
            return (seed ^ (value + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2)));
        }
    };

    // The equalities that define the same expression, of which the first is used, and the functions it occurs in, as
    // the indexes of the constraints, with -1 for the objective
    struct DefinitionGroup
    {
        std::vector<std::pair<NumericConstraintPtr, VariablePtr>> definitions;
        NonlinearExpressionPtr expression;
        std::set<int> functions;
    };
} // namespace

TaskPresolveDefinedExpressions::TaskPresolveDefinedExpressions(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveDefinedExpressions::~TaskPresolveDefinedExpressions() = default;

void TaskPresolveDefinedExpressions::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    buffer->step.type = E_PresolveStepType::DefinedExpressions;
    buffer->step.description = "Defined expressions";
    buffer->step.round = record->round;
    buffer->hasStep = true;

    // The definitions by the key of their term, and those of nonlinear expressions by the hash of the expression
    std::map<std::string, DefinitionGroup> termGroups;
    std::unordered_map<size_t, std::vector<DefinitionGroup>> expressionGroups;
    StructuralHashes hashes;

    for(auto& C : problem->numericConstraints)
    {
        if(C->properties.hasNonalgebraicPart || C->properties.userFunctionConvexity != E_Convexity::NotSet
            || C->valueLHS != C->valueRHS || !std::isfinite(C->valueRHS) || std::abs(C->valueRHS) >= SHOT_DBL_MAX)
            continue;

        auto parts = getNonlinearParts(C);

        if(!parts.linearTerms)
            continue;

        // The only variable of the linear terms, with a nonzero coefficient in total
        VariablePtr defined;
        double coefficient = 0.0;
        bool isDefinition = true;

        for(auto& T : *parts.linearTerms)
        {
            if(defined && T->variable != defined)
            {
                isDefinition = false;
                break;
            }

            defined = T->variable;
            coefficient += T->coefficient;
        }

        if(!isDefinition || !defined || coefficient == 0.0 || problem->isEliminated(defined->getIndex()))
            continue;

        size_t numberOfParts = (parts.quadraticTerms ? parts.quadraticTerms->size() : 0)
            + (parts.monomialTerms ? parts.monomialTerms->size() : 0)
            + (parts.signomialTerms ? parts.signomialTerms->size() : 0) + (parts.expression ? 1 : 0);

        if(numberOfParts != 1)
            continue;

        // The defined variable must not be in its own definition
        if(parts.quadraticTerms && parts.quadraticTerms->size() == 1)
        {
            auto& T = (*parts.quadraticTerms)[0];

            if(T->firstVariable == defined || T->secondVariable == defined)
                continue;

            termGroups[getQuadraticKey(T)].definitions.emplace_back(C, defined);
        }
        else if(parts.monomialTerms && parts.monomialTerms->size() == 1)
        {
            auto& T = (*parts.monomialTerms)[0];

            if(std::find(T->variables.begin(), T->variables.end(), defined) != T->variables.end())
                continue;

            termGroups[getMonomialKey(T)].definitions.emplace_back(C, defined);
        }
        else if(parts.signomialTerms && parts.signomialTerms->size() == 1)
        {
            auto& T = (*parts.signomialTerms)[0];

            if(std::any_of(T->elements.begin(), T->elements.end(),
                   [&defined](const SignomialElementPtr& E) { return (E->variable == defined); }))
                continue;

            termGroups[getSignomialKey(T)].definitions.emplace_back(C, defined);
        }
        else
        {
            Variables variables;
            parts.expression->appendNonlinearVariables(variables);

            if(variables.size() == 0 || std::find(variables.begin(), variables.end(), defined) != variables.end())
                continue;

            // E.g., w = exp(x) is w - exp(x) = 0, which defines exp(x)
            auto expression = splitConstantFactor(parts.expression).first;

            if(expression->getType() == E_NonlinearExpressionTypes::Variable
                || expression->getType() == E_NonlinearExpressionTypes::Constant)
                continue;

            auto& groups = expressionGroups[hashes.get(expression)];
            auto group = std::find_if(groups.begin(), groups.end(),
                [&expression](const DefinitionGroup& G) { return (isStructurallyEqual(G.expression, expression)); });

            if(group == groups.end())
            {
                groups.emplace_back();
                group = std::prev(groups.end());
                group->expression = expression;
            }

            group->definitions.emplace_back(C, defined);
        }
    }

    if(termGroups.empty() && expressionGroups.empty())
    {
        buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
        return;
    }

    // The functions each defined expression occurs in
    auto addOccurrences = [&](const NonlinearParts& parts, int function)
    {
        if(!termGroups.empty())
        {
            auto addTerm = [&](const std::string& key)
            {
                if(auto it = termGroups.find(key); it != termGroups.end())
                    it->second.functions.insert(function);
            };

            if(parts.quadraticTerms)
            {
                for(auto& T : *parts.quadraticTerms)
                    addTerm(getQuadraticKey(T));
            }

            if(parts.monomialTerms)
            {
                for(auto& T : *parts.monomialTerms)
                    addTerm(getMonomialKey(T));
            }

            if(parts.signomialTerms)
            {
                for(auto& T : *parts.signomialTerms)
                    addTerm(getSignomialKey(T));
            }
        }

        if(parts.expression && !expressionGroups.empty())
        {
            hashes.forEachNode(parts.expression,
                [&](const NonlinearExpressionPtr& node, size_t hash)
                {
                    auto it = expressionGroups.find(hash);

                    if(it == expressionGroups.end())
                        return;

                    for(auto& G : it->second)
                    {
                        if(isStructurallyEqual(G.expression, node))
                            G.functions.insert(function);
                    }
                });
        }
    };

    for(auto& C : problem->numericConstraints)
    {
        if(!C->properties.hasNonalgebraicPart)
            addOccurrences(getNonlinearParts(C), C->getIndex());
    }

    if(!problem->objectiveFunction->properties.hasNonalgebraicPart)
        addOccurrences(getNonlinearParts(problem->objectiveFunction), -1);

    // The first definition of an expression that also occurs in another function replaces it there
    auto addEdit = [&](const DefinitionGroup& G)
    {
        if(G.functions.size() < 2)
            return;

        auto& [definition, defined] = G.definitions.front();
        auto edit = PresolveEdit::replaceDefinedExpression(defined->getIndex(), definition);
        edit.reason = fmt::format("replace the expression of {} defined by {} in {} other {}", defined->name,
            definition->name, G.functions.size() - 1, G.functions.size() == 2 ? "function" : "functions");
        buffer->edits.push_back(edit);
    };

    for(auto& [key, G] : termGroups)
        addEdit(G);

    // In the order of the constraints, for determinism
    std::vector<DefinitionGroup> groups;

    for(auto& [hash, hashGroups] : expressionGroups)
    {
        for(auto& G : hashGroups)
            groups.push_back(std::move(G));
    }

    std::sort(groups.begin(), groups.end(), [](const DefinitionGroup& first, const DefinitionGroup& second)
        { return (first.definitions.front().first->getIndex() < second.definitions.front().first->getIndex()); });

    for(auto& G : groups)
        addEdit(G);

    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
}

std::string TaskPresolveDefinedExpressions::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
