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

#include "gurobi_c++.h"

namespace SHOT
{

class GurobiCallbackMultiTree : public GRBCallback, public MIPSolverCallbackBase
{
public:
    GurobiCallbackMultiTree(EnvironmentPtr envPtr);

protected:
    void callback() override;

private:
    bool showOutput = false;
};

class MIPSolverGurobi : public IMIPSolver, public MIPSolverBase
{
public:
    inline static constexpr MIPSolverCapabilities capabilities = []
    {
        MIPSolverCapabilities result;
        result.convexQuadraticObjective = true;
        result.nonconvexQuadraticObjective = true;
        result.convexQuadraticConstraints = true;
        result.nonconvexQuadraticConstraints = true;
        result.nonconvexObjectiveExcludesQuadraticConstraints = false;
        result.SOS1 = true;
        result.SOS2 = true;
        result.singleTree = true;
        result.semicontinuous = E_SemiVariableSupport::SignedInterval;
        result.semiinteger = E_SemiVariableSupport::SignedInterval;
        result.unboundedVariableBound = 1e20;

        return result;
    }();

    MIPSolverGurobi();
    MIPSolverGurobi(EnvironmentPtr envPtr);
    ~MIPSolverGurobi() override;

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
    E_ProblemSolutionStatus solveLPProblemWithDualSimplex() override;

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

    int getNumberOfOpenNodes() override { return (MIPSolverBase::getNumberOfOpenNodes()); }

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

    std::shared_ptr<GRBModel> gurobiModel;
    std::unique_ptr<GurobiCallbackMultiTree> gurobiCallback;
    GRBLinExpr objectiveLinearExpression;
    GRBQuadExpr objectiveQuadraticExpression;

    // The quadratic terms of the constraint being created; the linear ones are in MIPSolverBase
    VectorDouble constraintQuadraticCoefficients;
    std::vector<GRBVar> constraintQuadraticFirstVariables;
    std::vector<GRBVar> constraintQuadraticSecondVariables;

    // The variables of the linear terms of the constraint being created, reused between constraints
    std::vector<GRBVar> constraintTermVariables;

    // The second constraints of the linear constraints with two finite sides, which are added as two in Gurobi
    std::vector<GRBConstr> secondSideConstraints;

    // Gurobi can only tell whether a problem is infeasible or unbounded if dual reductions are not used in presolve,
    // so such a problem is solved again without them. An unbounded ray without a solution does not prove that the
    // problem is feasible, so such a problem is solved again without objective.
    E_ProblemSolutionStatus resolveInfeasibleOrUnbounded(E_ProblemSolutionStatus status);

    // Numerical trouble and apparent infeasibility can be caused by badly scaled cuts. Retry with careful numerical
    // settings and, if still infeasible, without presolve, within the remaining time of the solve.
    E_ProblemSolutionStatus resolveWithNumericFocus(E_ProblemSolutionStatus status);

    // Whether an infeasible result can be wrong, so that the problem is solved again to confirm it
    bool mustInfeasibilityBeConfirmed();

protected:
    // Restores the bounds of the variables bounded to find a point of an unbounded dual problem, also before a
    // single-tree solve.
    void restoreTemporaryVariableBounds();

private:
    // The original bounds of the variables temporarily bounded to find a point of an unbounded dual problem. They are
    // restored before the next solve, since changing the model discards the point found.
    std::vector<std::pair<int, PairDouble>> variableBoundsToRestore;

    // The partial start is only for the next solve, so that an old one is not tried again when no new one is given
    bool partialMIPStartAdded = false;
};

} // namespace SHOT
