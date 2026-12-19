/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolutionCheck.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace SHOT
{

namespace
{
    // Solver interfaces give infinite bounds as large finite values, e.g., 1e20 or 1e50
    bool isInfinite(double bound) { return (std::abs(bound) >= 1e20); }

    // The distance of a value below a lower bound or above an upper bound, relative to the bound if it is larger than
    // one in magnitude, since the solvers cannot reach an absolute tolerance at larger magnitudes
    double getViolation(double value, double lowerBound, double upperBound)
    {
        if(!isInfinite(lowerBound) && value < lowerBound)
            return ((lowerBound - value) / std::max(1.0, std::abs(lowerBound)));

        if(!isInfinite(upperBound) && value > upperBound)
            return ((value - upperBound) / std::max(1.0, std::abs(upperBound)));

        return (0.0);
    }
} // namespace

void MIPSolutionCheck::clear()
{
    variables.clear();
    problemRows.clear();
    rows.clear();
    specialOrderedSets.clear();
    integerCuts.clear();
    clearObjective();
    rowBeingCreated = Row();
}

MIPSolutionCheck::Variable& MIPSolutionCheck::getVariable(int index)
{
    if(index >= static_cast<int>(variables.size()))
        variables.resize(index + 1);

    return (variables[index]);
}

MIPSolutionCheck::Row& MIPSolutionCheck::getRow(int index)
{
    if(index >= static_cast<int>(rows.size()))
        rows.resize(index + 1);

    return (rows[index]);
}

std::string MIPSolutionCheck::getVariableName(int index) const
{
    if(index < static_cast<int>(variables.size()) && !variables[index].name.empty())
        return (variables[index].name);

    return ("variable " + std::to_string(index));
}

void MIPSolutionCheck::setVariable(
    int index, std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound)
{
    if(index < 0)
        return;

    auto& V = getVariable(index);
    V.isDefined = true;
    V.name = std::move(name);
    V.type = type;
    V.lowerBound = lowerBound;
    V.upperBound = upperBound;
    V.semiBound = semiBound;
}

void MIPSolutionCheck::setVariableBounds(int index, double lowerBound, double upperBound)
{
    if(index < 0)
        return;

    auto& V = getVariable(index);
    V.lowerBound = lowerBound;
    V.upperBound = upperBound;
}

void MIPSolutionCheck::setVariableLowerBound(int index, double lowerBound)
{
    if(index >= 0)
        getVariable(index).lowerBound = lowerBound;
}

void MIPSolutionCheck::setVariableUpperBound(int index, double upperBound)
{
    if(index >= 0)
        getVariable(index).upperBound = upperBound;
}

void MIPSolutionCheck::clearObjective()
{
    objectiveLinearTerms.clear();
    objectiveQuadraticTerms.clear();
    objectiveConstant = 0.0;
}

void MIPSolutionCheck::addObjectiveLinearTerm(int variableIndex, double coefficient)
{
    objectiveLinearTerms[variableIndex] += coefficient;
}

void MIPSolutionCheck::addObjectiveQuadraticTerm(int firstVariableIndex, int secondVariableIndex, double coefficient)
{
    objectiveQuadraticTerms.emplace_back(firstVariableIndex, secondVariableIndex, coefficient);
}

void MIPSolutionCheck::setObjectiveConstant(double constant) { objectiveConstant = constant; }

void MIPSolutionCheck::replaceLinearObjective(const std::vector<PairIndexValue>& terms, double constant)
{
    clearObjective();

    for(auto& T : terms)
        objectiveLinearTerms[T.index] += T.value;

    objectiveConstant = constant;
}

void MIPSolutionCheck::beginRow() { rowBeingCreated = Row(); }

void MIPSolutionCheck::addRowLinearTerm(int variableIndex, double coefficient)
{
    rowBeingCreated.linearTerms.emplace_back(variableIndex, coefficient);
}

void MIPSolutionCheck::addRowQuadraticTerm(int firstVariableIndex, int secondVariableIndex, double coefficient)
{
    rowBeingCreated.quadraticTerms.emplace_back(firstVariableIndex, secondVariableIndex, coefficient);
}

int MIPSolutionCheck::getNumberOfRows() const
{
    int number = static_cast<int>(problemRows.size());

    for(auto& R : rows)
    {
        if(R.isDefined)
            number++;
    }

    return (number);
}

void MIPSolutionCheck::endRow(std::string name, double lowerBound, double upperBound, double constant)
{
    problemRows.push_back(std::move(rowBeingCreated));
    auto& R = problemRows.back();
    R.isDefined = true;
    R.name = std::move(name);
    R.lowerBound = std::min(lowerBound, upperBound) - constant;
    R.upperBound = std::max(lowerBound, upperBound) - constant;
    rowBeingCreated = Row();
}

void MIPSolutionCheck::setRow(
    int index, std::string name, const std::map<int, double>& linearTerms, double lowerBound, double upperBound)
{
    if(index < 0)
        return;

    auto& R = getRow(index);
    R = Row();
    R.isDefined = true;
    R.name = std::move(name);
    R.linearTerms.assign(linearTerms.begin(), linearTerms.end());
    R.lowerBound = lowerBound;
    R.upperBound = upperBound;
}

void MIPSolutionCheck::setRowLowerBound(int index, double lowerBound)
{
    if(index < 0)
        return;

    getRow(index).lowerBound = lowerBound;
    relaxIntegerCut(index);
}

void MIPSolutionCheck::setRowUpperBound(int index, double upperBound)
{
    if(index < 0)
        return;

    getRow(index).upperBound = upperBound;
    relaxIntegerCut(index);
}

void MIPSolutionCheck::relaxIntegerCut(int rowIndex)
{
    for(auto& C : integerCuts)
    {
        if(C.rowIndex == rowIndex)
            C.isRelaxed = true;
    }
}

void MIPSolutionCheck::setCutOffRow(int index, bool isMinimize, double cutOff)
{
    if(index < 0)
        return;

    auto& R = getRow(index);
    R = Row();
    R.isDefined = true;
    R.name = "CUTOFF_C";
    R.linearTerms.assign(objectiveLinearTerms.begin(), objectiveLinearTerms.end());
    R.quadraticTerms = objectiveQuadraticTerms;
    setCutOffRowValue(index, isMinimize, cutOff);
}

void MIPSolutionCheck::setCutOffRowValue(int index, bool isMinimize, double cutOff)
{
    if(index < 0)
        return;

    auto& R = getRow(index);
    R.lowerBound = isMinimize ? -SHOT_DBL_MAX : cutOff - objectiveConstant;
    R.upperBound = isMinimize ? cutOff - objectiveConstant : SHOT_DBL_MAX;
}

void MIPSolutionCheck::addIntegerCut(
    int rowIndex, const VectorInteger& variableIndexes, const VectorInteger& variableValues)
{
    integerCuts.push_back(ExcludedCombination { rowIndex, variableIndexes, variableValues });
}

void MIPSolutionCheck::addSpecialOrderedSet(
    E_SOSType type, const VectorInteger& variableIndexes, const VectorDouble& weights)
{
    SpecialOrderedSet set { type, variableIndexes, VectorDouble() };

    // The order of an SOS2 is given by the weights, if any
    if(weights.size() == variableIndexes.size())
    {
        VectorInteger order(variableIndexes.size());
        std::iota(order.begin(), order.end(), 0);
        std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return (weights[a] < weights[b]); });

        for(size_t i = 0; i < order.size(); i++)
            set.variableIndexes[i] = variableIndexes[order[i]];
    }

    specialOrderedSets.push_back(set);
}

double MIPSolutionCheck::getRowViolation(const Row& row, const VectorDouble& point) const
{
    double activity = 0.0;

    for(auto& [index, coefficient] : row.linearTerms)
        activity += coefficient * point[index];

    for(auto& [first, second, coefficient] : row.quadraticTerms)
        activity += coefficient * point[first] * point[second];

    return (getViolation(activity, row.lowerBound, row.upperBound));
}

bool MIPSolutionCheck::hasVariablesOutside(const Row& row, int size)
{
    auto isOutside = [&](int index) { return (index < 0 || index >= size); };

    for(auto& [index, coefficient] : row.linearTerms)
    {
        if(isOutside(index))
            return (true);
    }

    for(auto& [first, second, coefficient] : row.quadraticTerms)
    {
        if(isOutside(first) || isOutside(second))
            return (true);
    }

    return (false);
}

MIPSolutionViolations MIPSolutionCheck::check(const VectorDouble& point, double reportedObjectiveValue,
    bool checkIntegrality, double feasibilityTolerance, double integerTolerance) const
{
    MIPSolutionViolations result;
    int size = static_cast<int>(point.size());

    auto isOutside = [&](int index) { return (index < 0 || index >= size); };

    // The rows are evaluated at the point projected onto the bounds, as SHOT uses it. Otherwise, a value within the
    // solver's bound tolerance times a large coefficient violates a row by more than the tolerance.
    VectorDouble projectedPoint = point;

    for(int i = 0; i < static_cast<int>(variables.size()) && i < size; i++)
    {
        auto& V = variables[i];

        if(!V.isDefined)
            continue;

        double value = point[i];
        double violation;

        bool isSemi = V.type == E_VariableType::Semicontinuous || V.type == E_VariableType::Semiinteger;
        double lowerBound = isSemi ? std::min(V.lowerBound, 0.0) : V.lowerBound;
        double upperBound = isSemi ? std::max(V.upperBound, 0.0) : V.upperBound;
        projectedPoint[i] = std::clamp(value, std::min(lowerBound, upperBound), upperBound);

        if(isSemi)
        {
            // The variable is zero, or between semiBound and the upper bound, or for a negative semiBound, between
            // the lower bound and semiBound. Without the discrete variables, it is between zero and the other bound.
            if(!checkIntegrality)
            {
                violation = (V.semiBound < 0.0) ? getViolation(value, std::min(V.lowerBound, 0.0), 0.0)
                                                : getViolation(value, 0.0, std::max(V.upperBound, 0.0));
            }
            else if(std::abs(value) <= feasibilityTolerance)
                violation = 0.0;
            else if(V.semiBound < 0.0)
                violation = getViolation(value, V.lowerBound, V.semiBound);
            else
                violation = getViolation(value, V.semiBound, V.upperBound);
        }
        else
        {
            violation = getViolation(value, V.lowerBound, V.upperBound);
        }

        if(violation > feasibilityTolerance)
            result.numberOfViolatedBounds++;

        if(violation > result.boundViolation)
        {
            result.boundViolation = violation;
            result.boundVariable = V.name;
        }

        bool isDiscrete = V.type == E_VariableType::Binary || V.type == E_VariableType::Integer
            || V.type == E_VariableType::Semiinteger;

        if(checkIntegrality && isDiscrete)
        {
            double fractionality = std::abs(value - std::round(value));

            if(fractionality > integerTolerance)
                result.numberOfFractionalVariables++;

            if(fractionality > result.integralityViolation)
            {
                result.integralityViolation = fractionality;
                result.integerVariable = V.name;
            }
        }
    }

    auto checkRow = [&](const Row& R)
    {
        if(hasVariablesOutside(R, size))
        {
            result.numberOfUncheckedRows++;
            return;
        }

        double violation = getRowViolation(R, projectedPoint);

        if(violation > feasibilityTolerance)
            result.numberOfViolatedRows++;

        if(violation > result.rowViolation)
        {
            result.rowViolation = violation;
            result.row = R.name;
        }
    };

    for(auto& R : problemRows)
        checkRow(R);

    for(auto& R : rows)
    {
        if(R.isDefined)
            checkRow(R);
    }

    for(auto& S : specialOrderedSets)
    {
        if(std::any_of(S.variableIndexes.begin(), S.variableIndexes.end(), isOutside))
        {
            result.numberOfUncheckedRows++;
            continue;
        }

        VectorInteger nonzeros;

        for(size_t i = 0; i < S.variableIndexes.size(); i++)
        {
            if(std::abs(point[S.variableIndexes[i]]) > feasibilityTolerance)
                nonzeros.push_back(static_cast<int>(i));
        }

        bool isViolated = (S.type == E_SOSType::One)
            ? nonzeros.size() > 1
            : nonzeros.size() > 2 || (nonzeros.size() == 2 && nonzeros[1] != nonzeros[0] + 1);

        if(isViolated)
            result.numberOfViolatedSOS++;
    }

    for(auto& C : integerCuts)
    {
        if(C.isRelaxed)
            continue;

        if(std::any_of(C.variableIndexes.begin(), C.variableIndexes.end(), isOutside))
        {
            result.numberOfUncheckedRows++;
            continue;
        }

        bool hasExcludedValues = true;

        for(size_t i = 0; i < C.variableIndexes.size() && hasExcludedValues; i++)
        {
            if(std::abs(point[C.variableIndexes[i]] - C.variableValues[i]) > integerTolerance)
                hasExcludedValues = false;
        }

        if(hasExcludedValues)
            result.numberOfViolatedIntegerCuts++;
    }

    Row objective;
    objective.linearTerms.assign(objectiveLinearTerms.begin(), objectiveLinearTerms.end());
    objective.quadraticTerms = objectiveQuadraticTerms;

    if(hasVariablesOutside(objective, size))
    {
        result.isObjectiveChecked = false;
        return (result);
    }

    double objectiveValue = objectiveConstant;

    for(auto& [index, coefficient] : objectiveLinearTerms)
        objectiveValue += coefficient * point[index];

    for(auto& [first, second, coefficient] : objectiveQuadraticTerms)
        objectiveValue += coefficient * point[first] * point[second];

    result.objectiveAtPoint = objectiveValue;
    result.objectiveDifference
        = std::abs(objectiveValue - reportedObjectiveValue) / std::max(1.0, std::abs(objectiveValue));

    return (result);
}

} // namespace SHOT
