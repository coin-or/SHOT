/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "MIPSolverBase.h"
#include "MIPSolverCapabilities.h"
#include "MIPSolverCallbackBase.h"

#include <map>

#ifdef __GNUC__
#pragma GCC diagnostic ignored "-Wignored-attributes"
#endif
#include <cstring> // required for compiling ILOG CPLEX headers on some platforms
#include <ilcplex/ilocplex.h>
#ifdef __GNUC__
#pragma GCC diagnostic warning "-Wignored-attributes"
#endif

namespace SHOT
{
class OutputStream;

class UserTerminationCallbackI : public IloCplex::MIPInfoCallbackI, public MIPSolverCallbackBase
{
private:
public:
    IloCplex::CallbackI* duplicateCallback() const override;
    UserTerminationCallbackI(EnvironmentPtr envPtr, IloEnv iloEnv);
    void main() override;

    ~UserTerminationCallbackI() override = default;
};

class MIPSolverCplex : public IMIPSolver, public MIPSolverBase
{
public:
    inline static constexpr MIPSolverCapabilities capabilities = []
    {
        MIPSolverCapabilities result;
        result.convexQuadraticObjective = true;
        result.nonconvexQuadraticObjective = true;
        result.convexQuadraticConstraints = true;
        result.nonconvexQuadraticConstraints = false;
        result.nonconvexObjectiveExcludesQuadraticConstraints = true;
        result.SOS1 = true;
        result.SOS2 = true;
        result.singleTree = true;
        result.semicontinuous = E_SemiVariableSupport::NonnegativeInterval;
        result.semiinteger = E_SemiVariableSupport::NonnegativeInterval;
        result.unboundedVariableBound = 1e20;

        return result;
    }();

    MIPSolverCplex();
    MIPSolverCplex(EnvironmentPtr envPtr);
    ~MIPSolverCplex() override;

    bool initializeProblem() override;

    void checkParameters() override;

    bool addVariable(
        std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound) override;

    bool initializeObjective() override;
    bool addLinearTermToObjective(double coefficient, int variableIndex) override;
    bool addQuadraticTermToObjective(double coefficient, int firstVariableIndex, int secondVariableIndex) override;
    bool finalizeObjective(bool isMinimize, double constant = 0.0) override;
    bool replaceLinearObjective(
        const std::vector<PairIndexValue>& terms, bool isMinimize, double constant = 0.0) override;

    bool initializeConstraint() override;
    bool addLinearTermToConstraint(double coefficient, int variableIndex) override;
    bool addQuadraticTermToConstraint(double coefficient, int firstVariableIndex, int secondVariableIndex) override;
    bool finalizeConstraint(std::string name, double valueLHS, double valueRHS, double constant = 0.0) override;

    bool finalizeProblem() override;

    void initializeSolverSettings() override;

    void writeProblemToFile(std::string filename) override;

    int addLinearConstraint(std::map<int, double>& elements, double constant, std::string name) override
    {
        return (addLinearConstraint(elements, constant, name, false, true));
    }

    int addLinearConstraint(
        const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan) override
    {
        return (addLinearConstraint(elements, constant, name, isGreaterThan, true));
    }

    int addLinearConstraint(const std::map<int, double>& elements, double constant, std::string name,
        bool isGreaterThan, bool allowRepair) override;

    VectorInteger addLinearConstraints(const std::vector<std::map<int, double>>& elements,
        const VectorDouble& constants, const VectorString& names, bool isGreaterThan, bool allowRepair) override
    {
        return (MIPSolverBase::addLinearConstraints(elements, constants, names, isGreaterThan, allowRepair));
    }

    bool addSpecialOrderedSet(
        E_SOSType type, VectorInteger variableIndexes, VectorDouble variableWeights = { }) override;

    bool createHyperplane(HyperplanePtr hyperplane) override { return (MIPSolverBase::createHyperplane(hyperplane)); }

    bool createIntegerCut(IntegerCut& integerCut) override;

    int relaxRepairableCutsViolatedByPoint(const VectorDouble& point, size_t firstCut) override
    {
        return (MIPSolverBase::relaxRepairableCutsViolatedByPoint(point, firstCut));
    }

    VectorInteger removeRepairableCuts() override { return (MIPSolverBase::removeRepairableCuts()); }
    size_t getNumberOfRepairableCuts() override { return (MIPSolverBase::getNumberOfRepairableCuts()); }
    size_t getNumberOfActiveRepairableCuts() override { return (MIPSolverBase::getNumberOfActiveRepairableCuts()); }

    double getConstraintUpperBound(int constraintIndex) override;
    bool setConstraintUpperBound(int constraintIndex, double upperBound) override;

    std::optional<std::pair<std::map<int, double>, double>> createHyperplaneTerms(HyperplanePtr hyperplane) override
    {
        return (MIPSolverBase::createHyperplaneTerms(hyperplane));
    }

    void fixVariable(int varIndex, double value) override;

    void fixVariables(VectorInteger variableIndexes, VectorDouble variableValues) override
    {
        MIPSolverBase::fixVariables(variableIndexes, variableValues);
    }

    void unfixVariables() override { MIPSolverBase::unfixVariables(); }

    void updateVariableBound(int varIndex, double lowerBound, double upperBound) override;
    void updateVariableLowerBound(int varIndex, double lowerBound) override;
    void updateVariableUpperBound(int varIndex, double upperBound) override;

    PairDouble getCurrentVariableBounds(int varIndex) override;

    void activateDiscreteVariables(bool activate) override;
    bool getDiscreteVariableStatus() override { return (MIPSolverBase::getDiscreteVariableStatus()); }

    E_DualProblemClass getProblemClass() override { return (MIPSolverBase::getProblemClass()); }

    void executeRelaxationStrategy() override { MIPSolverBase::executeRelaxationStrategy(); }

    E_ProblemSolutionStatus solveProblem() override;
    bool repairInfeasibility() override;

    E_ProblemSolutionStatus getSolutionStatus() override;
    int getNumberOfSolutions() override;
    VectorDouble getVariableSolution(int solIdx) override;
    std::vector<SolutionPoint> getAllVariableSolutions() override { return (MIPSolverBase::getAllVariableSolutions()); }
    double getDualObjectiveValue() override;
    VectorDouble getConstraintDualSolution() override;
    double getObjectiveValue(int solIdx) override;
    double getObjectiveValue() override { return (MIPSolverBase::getObjectiveValue()); }

    int increaseSolutionLimit(int increment) override;
    void setSolutionLimit(long limit) override;
    int getSolutionLimit() override;

    void setTimeLimit(double seconds) override;

    void setCutOff(double cutOff) override;

    void setCutOffAsConstraint(double cutOff) override;

    void addMIPStart(VectorDouble point) override;
    void addPartialMIPStart(VectorInteger variableIndexes, VectorDouble variableValues) override;
    void deleteMIPStarts() override;

    double getUnboundedVariableBoundValue() override;

    int getNumberOfExploredNodes() override;
    int getNumberOfOpenNodes() override;

    int getNumberOfVariables() override { return (MIPSolverBase::getNumberOfVariables()); }

    bool hasDualAuxiliaryObjectiveVariable() override { return (MIPSolverBase::hasDualAuxiliaryObjectiveVariable()); }

    int getDualAuxiliaryObjectiveVariableIndex() override
    {
        return (MIPSolverBase::getDualAuxiliaryObjectiveVariableIndex());
    }

    void setDualAuxiliaryObjectiveVariableIndex(int index) override
    {
        MIPSolverBase::setDualAuxiliaryObjectiveVariableIndex(index);
    }

    std::string getConstraintIdentifier(E_HyperplaneSource source) override
    {
        return (MIPSolverBase::getConstraintIdentifier(source));
    };

    std::string getSolverVersion() override;

    int getNumberOfThreads() override;

    IloModel cplexModel;
    IloCplex cplexInstance;

    std::unique_ptr<OutputStream> cplexOutputStream;

protected:
    IloEnv cplexEnv;

    IloNumVarArray cplexVars;
    IloRangeArray cplexConstrs;
    IloExpr cplexObjectiveExpression;
    std::vector<IloConversion> cplexVarConvers;

    IloExpr objExpression;
    IloExpr constrExpression;

    bool objectiveFunctionReplacedWithZero = false;

    // The original bounds of the variables that were temporarily bounded to find a point of an unbounded dual problem,
    // restored before the next solve, or replaced if the bounds are updated before it
    std::map<int, PairDouble> variableBoundsToRestore;

    void restoreTemporaryVariableBounds();

    // Solves an unbounded dual problem again with temporary bounds on the unbounded variables in a linear or quadratic
    // objective, or on the auxiliary variable of a nonlinear one, so that the point found is in the direction of
    // improvement. A point found without an objective lies on the cutoff row in the direction of the ray: if it is
    // feasible, it improves the primal bound only by the reduction of the cutoff, so that every reduction cut is
    // followed by another one.
    E_ProblemSolutionStatus resolveWithTemporaryVariableBounds(E_ProblemSolutionStatus status);

    // Extracts the model again after it has been updated, keeping the MIP starts that the extraction removes
    void extractModel();

    void deleteMIPStartsWithName(const char* name);

    // CPLEX can only tell whether a problem is infeasible or unbounded if presolve reductions are not used, so such a
    // problem is solved again without them. An unbounded ray without a solution does not prove that the problem is
    // feasible, so such a problem is solved again without objective.
    E_ProblemSolutionStatus resolveInfeasibleOrUnbounded(E_ProblemSolutionStatus status);

    // Retry numerical trouble or apparent infeasibility with numerical emphasis and, if still infeasible, without
    // presolve. Keep the retries within the time limit measured from solveStarted and restore user parameters.
    E_ProblemSolutionStatus resolveWithNumericalEmphasis(E_ProblemSolutionStatus status, double solveStarted);

    // CPLEX's presolve can report a feasible problem as infeasible, so such a problem is solved again without it
    E_ProblemSolutionStatus resolveInfeasibleWithoutPresolve(E_ProblemSolutionStatus status);
};
} // namespace SHOT
