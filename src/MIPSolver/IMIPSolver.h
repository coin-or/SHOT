/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "../Environment.h"
#include "../Enums.h"
#include "../Structs.h"

#include <map>
#include <optional>
#include <string>
#include <vector>
#include <utility>

namespace SHOT
{

class IMIPSolver
{
public:
    virtual ~IMIPSolver() = default;

    virtual bool initializeProblem() = 0;
    virtual void checkParameters() = 0;

    virtual bool addVariable(
        std::string name, E_VariableType type, double lowerBound, double upperBound, double semiBound) = 0;

    virtual bool initializeObjective() = 0;
    virtual bool addLinearTermToObjective(double coefficient, int variableIndex) = 0;
    virtual bool addQuadraticTermToObjective(double coefficient, int firstVariableIndex, int secondVariableIndex) = 0;
    virtual bool finalizeObjective(bool isMinimize, double constant = 0.0) = 0;

    // Replaces the objective function of the finalized problem with a linear one, e.g., to solve the problem again
    // with another objective function. The coefficients of the variables not in the terms become zero, terms of the
    // same variable are summed, and the constant and the direction are replaced as well. The model is not rebuilt, so
    // a solver that keeps the basis of an LP problem can start from it. A quadratic objective function is not
    // replaced, and false is then returned.
    virtual bool replaceLinearObjective(
        const std::vector<PairIndexValue>& terms, bool isMinimize, double constant = 0.0) = 0;

    virtual bool initializeConstraint() = 0;
    virtual bool addLinearTermToConstraint(double coefficient, int variableIndex) = 0;
    virtual bool addQuadraticTermToConstraint(double coefficient, int firstVariableIndex, int secondVariableIndex) = 0;
    virtual bool finalizeConstraint(std::string name, double valueLHS, double valueRHS, double constant = 0.0) = 0;

    virtual bool finalizeProblem() = 0;

    virtual void initializeSolverSettings() = 0;

    virtual VectorDouble getVariableSolution(int solIdx) = 0;
    virtual int getNumberOfSolutions() = 0;

    virtual E_DualProblemClass getProblemClass() = 0;

    virtual void activateDiscreteVariables(bool activate) = 0;
    virtual bool getDiscreteVariableStatus() = 0;

    virtual void executeRelaxationStrategy() = 0;

    virtual E_ProblemSolutionStatus solveProblem() = 0;

    // Solves the LP problem again from scratch with the dual simplex, e.g., when the dual values of a primal simplex
    // solve are not accurate enough. The dual simplex keeps the dual values feasible within its tolerance during the
    // solve, while the primal simplex only reaches dual feasibility at the end. A solver without this returns an error.
    virtual E_ProblemSolutionStatus solveLPProblemWithDualSimplex() { return (E_ProblemSolutionStatus::Error); }
    virtual bool repairInfeasibility() = 0;

    virtual E_ProblemSolutionStatus getSolutionStatus() = 0;
    virtual double getObjectiveValue() = 0;

    virtual double getDualObjectiveValue() = 0;

    virtual double getObjectiveValue(int solIdx) = 0;

    virtual int increaseSolutionLimit(int increment) = 0;
    virtual void setSolutionLimit(long limit) = 0;
    virtual int getSolutionLimit() = 0;

    virtual void writeProblemToFile(std::string filename) = 0;

    // The dual values of the linear constraints, in the order they were added, after an LP problem has been solved, or
    // an empty vector if they are not available, e.g., for a problem with discrete variables
    virtual VectorDouble getConstraintDualSolution() = 0;

    // All current MIP backends support LP and MPS. The caller supplies a path without an extension.
    void writeProblemToDebugFiles(const std::string& filename)
    {
        writeProblemToFile(filename + ".lp");
        writeProblemToFile(filename + ".mps");
    }

    virtual std::vector<SolutionPoint> getAllVariableSolutions() = 0;
    virtual int addLinearConstraint(std::map<int, double>& elements, double constant, std::string name) = 0;
    virtual int addLinearConstraint(
        const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan) = 0;
    virtual int addLinearConstraint(const std::map<int, double>& elements, double constant, std::string name,
        bool isGreaterThan, bool allowRepair) = 0;

    // Adds several linear constraints at once, which is faster in solvers that copy the matrix for every added
    // constraint. Returns the index of each added constraint, or -1 for the ones that were not added.
    virtual VectorInteger addLinearConstraints(const std::vector<std::map<int, double>>& elements,
        const VectorDouble& constants, const VectorString& names, bool isGreaterThan, bool allowRepair) = 0;

    virtual bool addSpecialOrderedSet(E_SOSType type, VectorInteger variableIndexes, VectorDouble variableWeights = { })
        = 0;

    virtual void setTimeLimit(double seconds) = 0;

    virtual void setCutOff(double cutOff) = 0;
    virtual void setCutOffAsConstraint(double cutOff) = 0;

    virtual void addMIPStart(VectorDouble point) = 0;

    // Adds a start that gives values only to some variables, in addition to the one from addMIPStart; the MIP solver
    // completes it, e.g. by solving the LP with these values fixed. Replaces the previous partial start. Solvers that
    // keep only one start (HiGHS, Cbc) use it instead of the one from addMIPStart.
    virtual void addPartialMIPStart(VectorInteger variableIndexes, VectorDouble variableValues) = 0;

    virtual void deleteMIPStarts() = 0;

    virtual void fixVariable(int varIndex, double value) = 0;
    virtual void fixVariables(VectorInteger variableIndexes, VectorDouble variableValues) = 0;
    virtual void unfixVariables() = 0;

    virtual void updateVariableBound(int varIndex, double lowerBound, double upperBound) = 0;
    virtual void updateVariableLowerBound(int varIndex, double lowerBound) = 0;
    virtual void updateVariableUpperBound(int varIndex, double upperBound) = 0;

    virtual PairDouble getCurrentVariableBounds(int varIndex) = 0;

    virtual bool createHyperplane(HyperplanePtr hyperplane) = 0;
    virtual bool createIntegerCut(IntegerCut& integerCut) = 0;

    // The cuts of nonconvex constraints are not valid in general, and may be relaxed. Relaxes those from the cut with
    // index firstCut on that the point violates, so that the point fulfills them, and returns how many were relaxed
    virtual int relaxRepairableCutsViolatedByPoint(const VectorDouble& point, size_t firstCut) = 0;
    // Removes all the cuts that may be relaxed, and returns the indexes of their source constraints, where the
    // objective function is -1
    virtual VectorInteger removeRepairableCuts() = 0;
    virtual size_t getNumberOfRepairableCuts() = 0;
    // The number of cuts that may be relaxed and are not removed, i.e., that are still in the dual problem
    virtual size_t getNumberOfActiveRepairableCuts() = 0;

    virtual std::optional<std::pair<std::map<int, double>, double>> createHyperplaneTerms(HyperplanePtr hyperplane) = 0;

    virtual double getUnboundedVariableBoundValue() = 0;

    virtual int getNumberOfExploredNodes() = 0;
    virtual int getNumberOfOpenNodes() = 0;

    virtual int getNumberOfVariables() = 0;

    virtual bool hasDualAuxiliaryObjectiveVariable() = 0;
    virtual int getDualAuxiliaryObjectiveVariableIndex() = 0;
    virtual void setDualAuxiliaryObjectiveVariableIndex(int index) = 0;

    virtual std::string getConstraintIdentifier(E_HyperplaneSource source) = 0;

    virtual std::string getSolverVersion() = 0;

    // The number of threads the solver uses, where 0 means that the solver chooses automatically
    virtual int getNumberOfThreads() = 0;

protected:
};
} // namespace SHOT