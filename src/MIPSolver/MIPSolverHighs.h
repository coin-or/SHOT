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

#include <optional>
#include <chrono>

#include "Highs.h"

namespace SHOT
{
class MIPSolverHighs;

class HighsTerminationHelper : public MIPSolverCallbackBase
{
public:
    HighsTerminationHelper(EnvironmentPtr envPtr) { env = envPtr; }
    bool checkTermination() { return checkUserTermination(); }
};

struct HighsMipData
{
    EnvironmentPtr env;

    // The instance that registered the callback, which is not the main dual MIP solver for an auxiliary instance
    MIPSolverHighs* solver = nullptr;
    HighsTerminationHelper* terminationHandler = nullptr;
    std::chrono::steady_clock::time_point solveStarted;
    double timeLimit = SHOT_DBL_MAX;
};

class MIPSolverHighs : public IMIPSolver, public MIPSolverBase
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
        result.SOS1 = false;
        result.SOS2 = false;
        result.singleTree = false;
        result.semicontinuous = E_SemiVariableSupport::NonnegativeInterval;
        result.semiinteger = E_SemiVariableSupport::NonnegativeInterval;
        result.unboundedVariableBound = 1e20;

        return result;
    }();

    MIPSolverHighs(EnvironmentPtr envPtr);
    ~MIPSolverHighs() override;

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
        const VectorDouble& constants, const VectorString& names, bool isGreaterThan, bool allowRepair) override;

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

    static bool isFailedSolve(HighsModelStatus modelStatus);

    // Stops and joins the worker threads of the HiGHS scheduler of the calling thread on MinGW-w64, where a process can
    // hang at exit after HiGHS has detached them. Call it on a thread that solved with HiGHS before it ends.
    static void stopThreadScheduler();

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

    // Objective value, solution point has, solution point
    std::vector<SolutionPoint> currentSolutions;

    // HiGHS reports the same status regardless of why the callback interrupted it, so the cause is recorded here
    bool interruptedBySolutionLimit = false;
    bool interruptedByTermination = false;
    bool interruptedByTimeLimit = false;

    // HiGHS only keeps one start, so a partial start replaces the start from addMIPStart until the next solve. HiGHS
    // reports the completed start as a solution, which is not counted towards the solution limit, since the solve
    // would otherwise stop at the start when the limit is one.
    VectorInteger partialMIPStartIndexes;
    VectorDouble partialMIPStartValues;
    int numberOfPartialMIPStartSolutions = 0;

    bool isPartialMIPStart(const VectorDouble& point);

    bool isMinimizingObjective() const { return (isMinimizationProblem); }

private:
    HighsModel highsModel;
    Highs highsInstance;
    HighsStatus highsReturnStatus;
    HighsMipData highsCallbackData;
    bool mipIpmSolverWarningShown = false;
    bool unsafeIntegerDomainWithoutPresolve = false;

    // Solves the problem, after making sure that the scheduler of HiGHS has the number of threads of this solver
    HighsStatus runSolver();

    // Solves a MIP problem with very large variable bounds, which HiGHS has reported as infeasible, again with the
    // bounds scaled, since the result can be wrong
    void confirmInfeasibilityWithScaledBounds();
    std::unique_ptr<HighsTerminationHelper> terminationHelper;

    long int solutionLimit;
    double objectiveConstant = 0.0;

    std::vector<std::pair<std::string, double>> MIPStart;

    VectorString variableNames;
    VectorDouble variableLBs;
    VectorDouble variableUBs;

    VectorDouble constraintLBs;
    VectorDouble constraintUBs;
    VectorString constraintNames;

    std::map<int, double> currentConstraintTerms;
    VectorInteger aMatrixStart;
    VectorInteger aMatrixIndex;
    VectorDouble aMatrixValue;

    ObjSense objectiveSense;
    VectorDouble variableCosts;

    // The variables temporarily bounded to find a feasible point of an unbounded dual problem. Their bounds are
    // restored before the next solve, since changing the model discards the point found.
    VectorInteger variableBoundsToRestore;

    // HiGHS can only tell whether a problem is infeasible or unbounded if presolve is not used, so such a problem is
    // solved again without it
    E_ProblemSolutionStatus resolveInfeasibleOrUnbounded(E_ProblemSolutionStatus status);

    // HiGHS removes the coefficients of a row that are small compared to the largest one, without considering the
    // bounds of the variables, so that the row can cut off feasible solutions. Here they are instead replaced so that
    // all points fulfilling the row still do so. Lower and upper are the sides of the row, which are relaxed for the
    // coefficients that are removed. Those of variables without the bounds needed for this are not changed, and can
    // still be removed by HiGHS.
    void replaceSmallCoefficients(std::map<int, double>& terms, double& lower, double& upper);

    // The bounds that a variable is certain to have as long as the rows are in the problem
    PairDouble getPermanentVariableBounds(int variableIndex);

protected:
    std::vector<HighsVarType> variableTypesHighs;
};

} // namespace SHOT
