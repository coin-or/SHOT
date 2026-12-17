/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "TaskPresolveProportionalVariables.h"

#include "../Settings.h"
#include "../Timing.h"

#include "../Model/Problem.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <utility>
#include <vector>

namespace SHOT
{

TaskPresolveProportionalVariables::TaskPresolveProportionalVariables(
    EnvironmentPtr envPtr, PresolveRecordPtr presolveRecord, PresolveEditBufferPtr editBuffer)
    : TaskBase(envPtr), record(std::move(presolveRecord)), buffer(std::move(editBuffer))
{
}

TaskPresolveProportionalVariables::~TaskPresolveProportionalVariables() = default;

void TaskPresolveProportionalVariables::run()
{
    auto& problem = record->problem;
    double startTime = env->timing->getElapsedTime("Total");

#ifndef NDEBUG
    buffer->problemState = problem->getStateHash();
#endif

    double relativeTolerance = env->settings->getSetting<double>("Presolve.Tolerance.Relative");
    double maxFactor = env->settings->getSetting<double>("Presolve.ProportionalVariables.MaxFactor");

    // The data of the variables are found by their indexes, since hash maps of all variables and constraints take
    // most of the time of this step in a large problem. A variable that is not in the problem at its index has none.
    size_t numberOfVariables = problem->allVariables.size();

    auto indexOf = [&](const VariablePtr& V)
    {
        int index = V->getIndex();
        bool isInProblem
            = (index >= 0 && index < static_cast<int>(numberOfVariables) && problem->allVariables[index] == V);

        return (isInProblem ? index : -1);
    };

    // The number of nonlinear terms of each variable, to eliminate the variable whose substitution changes fewer
    // terms
    std::vector<int> numberOfNonlinearTerms(numberOfVariables, 0);

    // A monomial or signomial term with a substituted variable becomes an expression, whose convexity SHOT may not be
    // able to show, e.g., -x^0.5 * y^0.5 with x = 3z + 1, and which the reformulations of these terms no longer see
    std::vector<bool> isInMonomialOrSignomialTerms(numberOfVariables, false);

    auto countNonlinearTerm = [&](const VariablePtr& V, bool isMonomialOrSignomial)
    {
        int index = indexOf(V);

        if(index < 0)
            return;

        numberOfNonlinearTerms[index]++;

        if(isMonomialOrSignomial)
            isInMonomialOrSignomialTerms[index] = true;
    };

    auto countNonlinearTerms = [&](const auto& quadraticTerms, const auto& monomialTerms, const auto& signomialTerms,
                                   const Variables& variablesInExpression)
    {
        if(quadraticTerms)
        {
            for(auto& T : *quadraticTerms)
            {
                countNonlinearTerm(T->firstVariable, false);
                countNonlinearTerm(T->secondVariable, false);
            }
        }

        if(monomialTerms)
        {
            for(auto& T : *monomialTerms)
            {
                for(auto& V : T->variables)
                    countNonlinearTerm(V, true);
            }
        }

        if(signomialTerms)
        {
            for(auto& T : *signomialTerms)
            {
                for(auto& E : T->elements)
                    countNonlinearTerm(E->variable, true);
            }
        }

        for(auto& V : variablesInExpression)
            countNonlinearTerm(V, false);
    };

    // The linear coefficients of each variable in the functions, given by the positions of the constraints in the
    // problem and, for the objective, the number of constraints. The functions are visited in this order, so each
    // list is sorted by function.
    std::vector<std::vector<std::pair<size_t, double>>> linearCoefficients(numberOfVariables);
    size_t objectivePosition = problem->numericConstraints.size();

    auto addLinearCoefficients = [&](const LinearTerms& terms, size_t function)
    {
        for(auto& T : terms)
        {
            int index = indexOf(T->variable);

            if(index < 0)
                continue;

            auto& coefficients = linearCoefficients[index];

            if(!coefficients.empty() && coefficients.back().first == function)
                coefficients.back().second += T->coefficient;
            else
                coefficients.emplace_back(function, T->coefficient);
        }
    };

    for(size_t position = 0; position < problem->numericConstraints.size(); position++)
    {
        auto& C = problem->numericConstraints[position];

        if(auto linear = std::dynamic_pointer_cast<LinearConstraint>(C))
            addLinearCoefficients(linear->linearTerms, position);

        auto quadratic = std::dynamic_pointer_cast<QuadraticConstraint>(C);
        auto nonlinear = std::dynamic_pointer_cast<NonlinearConstraint>(C);

        countNonlinearTerms(quadratic ? &quadratic->quadraticTerms : nullptr,
            nonlinear ? &nonlinear->monomialTerms : nullptr, nonlinear ? &nonlinear->signomialTerms : nullptr,
            nonlinear ? nonlinear->variablesInNonlinearExpression : Variables());
    }

    if(auto linear = std::dynamic_pointer_cast<LinearObjectiveFunction>(problem->objectiveFunction))
        addLinearCoefficients(linear->linearTerms, objectivePosition);

    {
        auto quadratic = std::dynamic_pointer_cast<QuadraticObjectiveFunction>(problem->objectiveFunction);
        auto nonlinear = std::dynamic_pointer_cast<NonlinearObjectiveFunction>(problem->objectiveFunction);

        countNonlinearTerms(quadratic ? &quadratic->quadraticTerms : nullptr,
            nonlinear ? &nonlinear->monomialTerms : nullptr, nonlinear ? &nonlinear->signomialTerms : nullptr,
            nonlinear ? nonlinear->variablesInNonlinearExpression : Variables());
    }

    // A variable eliminated earlier is recovered from its representative with the factors along the chain of
    // substitutions. The smallest and largest of these composed factors are kept for each representative still in the
    // problem, since a new substitution of the representative multiplies them.
    std::unordered_map<int, std::pair<int, double>> substitutionOf;

    for(auto& S : problem->eliminatedVariables)
    {
        if(S.isAffine())
            substitutionOf[S.variableIndex] = { S.representativeIndex, S.factor };
    }

    std::unordered_map<int, std::pair<double, double>> composedFactorRange;

    for(auto& S : problem->eliminatedVariables)
    {
        if(!S.isAffine())
            continue;

        int root = S.representativeIndex;
        double factor = S.factor;

        for(auto link = substitutionOf.find(root); link != substitutionOf.end(); link = substitutionOf.find(root))
        {
            root = link->second.first;
            factor *= link->second.second;
        }

        auto [range, isNew] = composedFactorRange.try_emplace(root, std::abs(factor), std::abs(factor));

        if(!isNew)
        {
            range->second.first = std::min(range->second.first, std::abs(factor));
            range->second.second = std::max(range->second.second, std::abs(factor));
        }
    }

    auto isDiscrete = [](const VariablePtr& V)
    { return (V->properties.type == E_VariableType::Binary || V->properties.type == E_VariableType::Integer); };

    auto isSemi = [](const VariablePtr& V)
    {
        return (
            V->properties.type == E_VariableType::Semicontinuous || V->properties.type == E_VariableType::Semiinteger);
    };

    auto isInteger = [](double value) { return (std::isfinite(value) && value == std::round(value)); };

    auto isFactorAllowed = [maxFactor](double factor) { return (factor >= 1.0 / maxFactor && factor <= maxFactor); };

    struct Substitution
    {
        VariablePtr eliminated;
        VariablePtr representative;
        double factor = 1.0;
        double offset = 0.0;
    };

    // Whether x_k = factor * x_j + offset can be substituted for the equality at the given position
    auto isValid = [&](const Substitution& S, size_t equality)
    {
        auto& k = S.eliminated;
        auto& j = S.representative;
        int indexOfK = indexOf(k);
        int indexOfJ = indexOf(j);

        if(indexOfK < 0 || indexOfJ < 0)
            return (false);

        if(k->properties.isPresolveProtected || isSemi(k) || isSemi(j) || k == problem->auxiliaryObjectiveVariable
            || problem->isEliminated(indexOfK) || problem->isEliminated(indexOfJ)
            || isInMonomialOrSignomialTerms[indexOfK])
            return (false);

        if(!std::isfinite(S.factor) || S.factor == 0.0 || !std::isfinite(S.offset))
            return (false);

        // An integer x_k is only integer for every integer x_j if the factor and offset are integers
        if(isDiscrete(k) && !(isDiscrete(j) && isInteger(S.factor) && isInteger(S.offset)))
            return (false);

        // A deviation of x_j in a solution becomes |factor| times as large in x_k, and a small factor makes the bounds
        // of x_k very wide bounds of x_j. This also holds for the variables recovered from x_k.
        double factor = std::abs(S.factor);

        if(!isFactorAllowed(factor))
            return (false);

        if(auto range = composedFactorRange.find(k->getIndex()); range != composedFactorRange.end()
            && (!isFactorAllowed(range->second.first * factor) || !isFactorAllowed(range->second.second * factor)))
            return (false);

        // A coefficient of x_j that becomes almost but not exactly zero when the linear terms of x_k and x_j are merged
        // in another constraint is mostly rounding error, which would then, e.g., fix x_j far from where it should be
        // The functions of both are found by merging their sorted lists
        auto& coefficientsOfK = linearCoefficients[indexOfK];
        auto& coefficientsOfJ = linearCoefficients[indexOfJ];
        size_t positionOfK = 0;
        size_t positionOfJ = 0;

        while(positionOfK < coefficientsOfK.size() && positionOfJ < coefficientsOfJ.size())
        {
            auto [functionOfK, coefficientOfK] = coefficientsOfK[positionOfK];
            auto [functionOfJ, coefficientOfJ] = coefficientsOfJ[positionOfJ];

            if(functionOfK < functionOfJ)
            {
                positionOfK++;
                continue;
            }

            if(functionOfJ < functionOfK)
            {
                positionOfJ++;
                continue;
            }

            positionOfK++;
            positionOfJ++;

            if(functionOfK == equality)
                continue;

            // The product is rounded on its own, as when the substitution adds it as a term, and not fused with the
            // sum, which compilers do in one expression on some platforms
            double product = coefficientOfK * S.factor;
            double merged = coefficientOfJ + product;
            double scale = std::max(std::abs(coefficientOfJ), std::abs(product));

            if(merged != 0.0 && std::abs(merged) <= relativeTolerance * scale)
                return (false);
        }

        return (true);
    };

    std::vector<bool> isUsed(numberOfVariables, false);

    for(size_t position = 0; position < problem->numericConstraints.size(); position++)
    {
        auto& C = problem->numericConstraints[position];

        if(C->properties.isPresolveProtected || C->properties.hasNonalgebraicPart || C->valueLHS != C->valueRHS
            || !std::isfinite(C->valueRHS) || C->properties.hasQuadraticTerms || C->properties.hasMonomialTerms
            || C->properties.hasSignomialTerms || C->properties.hasNonlinearExpression)
            continue;

        auto linear = std::dynamic_pointer_cast<LinearConstraint>(C);

        if(!linear)
            continue;

        std::vector<LinearTermPtr> terms;

        for(auto& T : linear->linearTerms)
        {
            if(T->coefficient != 0.0)
                terms.push_back(T);
        }

        if(terms.size() != 2 || terms[0]->variable == terms[1]->variable)
            continue;

        auto& first = terms[0]->variable;
        auto& second = terms[1]->variable;

        int indexOfFirst = indexOf(first);
        int indexOfSecond = indexOf(second);

        if(indexOfFirst < 0 || indexOfSecond < 0 || isUsed[indexOfFirst] || isUsed[indexOfSecond])
            continue;

        // Substituting a variable that is only in linear terms is left to the MIP solver
        if(!first->properties.isNonlinear && !second->properties.isNonlinear)
            continue;

        double rightHandSide = C->valueRHS - C->constant;

        // a_j * x_j + a_k * x_k = c gives x_k = -a_j / a_k * x_j + c / a_k
        auto orient = [&](const LinearTermPtr& eliminated, const LinearTermPtr& representative)
        {
            return (Substitution { eliminated->variable, representative->variable,
                -representative->coefficient / eliminated->coefficient, rightHandSide / eliminated->coefficient });
        };

        std::vector<Substitution> candidates;

        for(auto& S : { orient(terms[1], terms[0]), orient(terms[0], terms[1]) })
        {
            if(isValid(S, position))
                candidates.push_back(S);
        }

        if(candidates.empty())
            continue;

        // A continuous variable is eliminated rather than an integer one, then the one in fewer nonlinear terms, and
        // then the one with the higher index, for determinism
        auto rank = [&](const Substitution& S)
        {
            return (std::make_tuple(isDiscrete(S.eliminated) ? 1 : 0, numberOfNonlinearTerms[indexOf(S.eliminated)],
                -S.eliminated->getIndex()));
        };

        auto best = std::min_element(candidates.begin(), candidates.end(),
            [&rank](const Substitution& first, const Substitution& second) { return (rank(first) < rank(second)); });

        auto edit = PresolveEdit::substituteVariable(
            best->eliminated->getIndex(), best->representative->getIndex(), best->factor, best->offset, C);
        edit.reason = fmt::format("substitute {} = {:g} * {} + {:g} from {}", best->eliminated->name, best->factor,
            best->representative->name, best->offset, C->name);
        buffer->edits.push_back(edit);

        isUsed[indexOfFirst] = true;
        isUsed[indexOfSecond] = true;
    }

    buffer->step.type = E_PresolveStepType::ProportionalVariables;
    buffer->step.description = "Proportional variables";
    buffer->step.round = record->round;
    buffer->step.time = env->timing->getElapsedTime("Total") - startTime;
    buffer->hasStep = true;
}

std::string TaskPresolveProportionalVariables::getType()
{
    std::string type = typeid(this).name();
    return (type);
}

} // namespace SHOT
