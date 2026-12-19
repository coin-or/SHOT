/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Enums.h"
#include "../Structs.h"

#include <map>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace SHOT
{

// The violations of one MIP solution, measured in SHOT's own copy of the MIP. The largest violations are given also
// when they are within the tolerances, while the numbers count only those that are not.
struct MIPSolutionViolations
{
    // A row is violated by its distance to the nearest of its bounds; one with a bound larger than one in magnitude
    // is measured relative to that bound
    double rowViolation = 0.0;
    std::string row;
    int numberOfViolatedRows = 0;

    double boundViolation = 0.0;
    std::string boundVariable;
    int numberOfViolatedBounds = 0;

    double integralityViolation = 0.0;
    std::string integerVariable;
    int numberOfFractionalVariables = 0;

    int numberOfViolatedSOS = 0;

    // Integer cuts whose excluded combination of values the point has
    int numberOfViolatedIntegerCuts = 0;

    // Rows, SOS constraints and integer cuts with a variable that the point does not have, e.g., when the MIP solver
    // returns only the values of the problem's variables; these are not checked
    int numberOfUncheckedRows = 0;

    // The objective evaluated at the point, and its difference to the value reported by the MIP solver relative to
    // max(1, |value|); not checked if the objective has a variable that the point does not have
    bool isObjectiveChecked = true;
    double objectiveAtPoint = 0.0;
    double objectiveDifference = 0.0;
};

// SHOT's own copy of the MIP given to a MIP solver: the variables with their types and bounds, the objective, the rows
// and the SOS constraints, as SHOT passed them. The solver interfaces fill it as they change the model, also inside
// the solver interface, e.g., for integer cuts, temporary bounds and the infeasibility repair. A solution returned by
// the solver is then checked against this copy and not against the solver's own model, so that errors in passing the
// model to the solver are found as well.
class DllExport MIPSolutionCheck
{
public:
    void clear();

    void setVariable(
        int index, std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound = 0.0);
    void setVariableBounds(int index, double lowerBound, double upperBound);
    void setVariableLowerBound(int index, double lowerBound);
    void setVariableUpperBound(int index, double upperBound);

    // The objective as SHOT gives it, also for a maximization problem whose signs the solver interface changes
    void clearObjective();
    void addObjectiveLinearTerm(int variableIndex, double coefficient);
    void addObjectiveQuadraticTerm(int firstVariableIndex, int secondVariableIndex, double coefficient);
    void setObjectiveConstant(double constant);
    void replaceLinearObjective(const std::vector<PairIndexValue>& terms, double constant);

    // A constraint of the problem is built from terms added after beginRow() and is complete after endRow(). These
    // rows are kept apart from the others, since they are never changed: a solver interface may give a constraint
    // more than one row, and the infeasibility repair only relaxes cuts.
    void beginRow();
    void addRowLinearTerm(int variableIndex, double coefficient);
    void addRowQuadraticTerm(int firstVariableIndex, int secondVariableIndex, double coefficient);
    void endRow(std::string name, double lowerBound, double upperBound, double constant = 0.0);

    // A row added later, e.g. a cut, with the index of its row in the solver, which later changes refer to
    void setRow(
        int index, std::string name, const std::map<int, double>& linearTerms, double lowerBound, double upperBound);
    void setRowLowerBound(int index, double lowerBound);
    void setRowUpperBound(int index, double upperBound);

    // The row that bounds the objective by the cutoff, created from the objective at the time, as the solver
    // interfaces do
    void setCutOffRow(int index, bool isMinimize, double cutOff);
    void setCutOffRowValue(int index, bool isMinimize, double cutOff);

    // An integer cut, checked by whether the point has the excluded values, and not by the rows of its formulation.
    // A change of the bounds of the row with the given index, e.g. by the infeasibility repair, relaxes the cut.
    void addIntegerCut(int rowIndex, const VectorInteger& variableIndexes, const VectorInteger& variableValues);

    void addSpecialOrderedSet(E_SOSType type, const VectorInteger& variableIndexes, const VectorDouble& weights);

    int getNumberOfVariables() const { return (static_cast<int>(variables.size())); }
    int getNumberOfRows() const;

    // Checks a point against the bounds, the rows, the SOS constraints and, if checkIntegrality, the integrality of
    // the discrete variables, and its objective against the value reported by the solver. The rows are evaluated at
    // the point projected onto the bounds.
    MIPSolutionViolations check(const VectorDouble& point, double reportedObjectiveValue, bool checkIntegrality,
        double feasibilityTolerance, double integerTolerance) const;

private:
    struct Variable
    {
        bool isDefined = false;
        std::string name;
        E_VariableType type = E_VariableType::Real;
        double lowerBound = 0.0;
        double upperBound = 0.0;
        double semiBound = 0.0;
    };

    struct Row
    {
        bool isDefined = false;
        std::string name;
        std::vector<std::pair<int, double>> linearTerms;
        std::vector<std::tuple<int, int, double>> quadraticTerms;
        double lowerBound = 0.0;
        double upperBound = 0.0;
    };

    struct ExcludedCombination
    {
        int rowIndex;
        VectorInteger variableIndexes;
        VectorInteger variableValues;
        bool isRelaxed = false;
    };

    struct SpecialOrderedSet
    {
        E_SOSType type;
        VectorInteger variableIndexes;
        VectorDouble weights;
    };

    std::vector<Variable> variables;
    std::vector<Row> problemRows;
    std::vector<Row> rows;
    std::vector<SpecialOrderedSet> specialOrderedSets;
    std::vector<ExcludedCombination> integerCuts;

    std::map<int, double> objectiveLinearTerms;
    std::vector<std::tuple<int, int, double>> objectiveQuadraticTerms;
    double objectiveConstant = 0.0;

    Row rowBeingCreated;

    Variable& getVariable(int index);
    Row& getRow(int index);
    std::string getVariableName(int index) const;
    double getRowViolation(const Row& row, const VectorDouble& point) const;
    static bool hasVariablesOutside(const Row& row, int size);
    void relaxIntegerCut(int rowIndex);
};

} // namespace SHOT
