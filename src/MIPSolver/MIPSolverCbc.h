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

#include <array>
#include <optional>
#include <tuple>
#include <unordered_set>

#include "CoinPackedVector.hpp"
#include "CoinMessageHandler.hpp"

class OsiClpSolverInterface;
class CbcModel;
class CoinModel;
class CbcObject;

namespace SHOT
{

class CbcMessageHandler : public CoinMessageHandler
{
private:
    EnvironmentPtr env;

public:
    CbcMessageHandler(EnvironmentPtr envPtr) : CoinMessageHandler() { env = envPtr; }

    CbcMessageHandler(const CbcMessageHandler& r) : CoinMessageHandler(r), env(r.env) { }

    CbcMessageHandler& operator=(const CbcMessageHandler& r)
    {
        CoinMessageHandler::operator=(r);
        env = r.env;
        return *this;
    }

    virtual CoinMessageHandler* clone() const { return new CbcMessageHandler(*this); }

    virtual int print();
};

class MIPSolverCbc : public IMIPSolver, public MIPSolverBase
{
public:
    inline static constexpr MIPSolverCapabilities capabilities = []
    {
        MIPSolverCapabilities result;
        result.convexQuadraticObjective = false;
        result.nonconvexQuadraticObjective = false;
        result.convexQuadraticConstraints = false;
        result.nonconvexQuadraticConstraints = false;
        result.nonconvexObjectiveExcludesQuadraticConstraints = false;
        result.SOS1 = true;
        result.SOS2 = true;
        result.singleTree = false;
        result.semicontinuous = E_SemiVariableSupport::SignedInterval;
        result.semiinteger = E_SemiVariableSupport::SignedInterval;
        result.unboundedVariableBound = 1e50;

        return result;
    }();

    MIPSolverCbc(EnvironmentPtr envPtr);
    ~MIPSolverCbc() override;

    // Whether an LP problem is solved with Clp directly instead of with Cbc, which starts each solve from a copy of the
    // problem without the previous basis. Clp continues from the previous basis, e.g., when only the objective
    // function has changed, as in optimality-based bound tightening.
    bool solveLPsWithLPSolver = false;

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

private:
    std::unique_ptr<OsiClpSolverInterface> osiInterface;
    std::unique_ptr<CbcModel> cbcModel;
    std::unique_ptr<CoinModel> coinModel;
    std::unique_ptr<CbcMessageHandler> messageHandler;

    // The names given to CoinModel, which must be unique and nonempty
    std::unordered_set<std::string> columnNames;
    std::unordered_set<std::string> rowNames;

    // The result of the latest solve with Clp, when solveLPsWithLPSolver is set
    bool isSolvedWithLPSolver = false;
    E_ProblemSolutionStatus lpSolutionStatus = E_ProblemSolutionStatus::None;
    VectorDouble lpPrimalSolution;
    VectorDouble lpDualSolution;

    bool isLinearProgram() const;
    E_ProblemSolutionStatus solveWithLPSolver(bool isDualSimplex);

    CoinPackedVector objectiveLinearExpression;

    long int solLimit;
    bool forceUnlimitedSolutionLimitNextSolve = false;

    // The solution limit Cbc was given for the latest solve, which may be unlimited even though solLimit is not
    long int usedSolutionLimit = 2100000000;

    // The offset that makes the objective values and bounds of Cbc include the constant of the objective function.
    // Cbc subtracts the offset from the objective, and minimizes the objective with its signs changed when the problem
    // is maximized. The constant was given with the wrong sign, so that the dual bound from Cbc was off by twice the
    // constant: too weak to close the gap for a positive constant, and invalid for a negative one
    double getCbcObjectiveOffset() const { return (isMinimizationProblem ? -objectiveConstant : objectiveConstant); }
    double timeLimit = 1e100;
    double cutOff;
    int numberOfThreads = 1;
    bool threadSupportWarningShown = false;
    double objectiveConstant = 0.0;

    std::vector<std::pair<std::string, double>> MIPStart;

    // Cbc only keeps one start, so a partial start replaces the start from addMIPStart in the next solve
    bool partialMIPStartAdded = false;

    std::vector<std::pair<int, std::array<double, 4>>> lotsizes;

    // The type (1 or 2), the variable indexes and the weights of the special ordered sets
    std::vector<std::tuple<int, VectorInteger, VectorDouble>> specialOrderedSets;

    // Adds the lot sizes and the special ordered sets to the Cbc model
    void addBranchingObjects();
};

} // namespace SHOT
