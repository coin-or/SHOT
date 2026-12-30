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
#include "IMIPSolver.h"

#include "IRelaxationStrategy.h"
#include "RelaxationStrategyStandard.h"

#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <cassert>
#include <iostream>

namespace SHOT
{
struct PerspectiveSwitch;
class MIPSolutionCheck;

class MIPSolverBase
{
private:
    bool dualAuxiliaryObjectiveVariableDefined = false;
    int dualAuxiliaryObjectiveVariableIndex = -1;
    int constraintCounter = 0;

    bool warningMessageShownLargeRHS = false;

    // The position of a variable among the merged constraint terms, or -1, used by mergeConstraintTerms()
    VectorInteger constraintTermPositions;

    // The number of warnings about solutions that violate the copy of the MIP, which are limited
    int numberOfModelCopyWarnings = 0;

    // The tolerance settings that have been moved into the range of the MIP solver and warned about
    std::set<std::string> toleranceSettingsWarned;

    // The iteration in which unbounded variables were last temporarily bounded, and the number of consecutive such
    // iterations before it, used by getTemporaryBoundsForUnboundedVariable()
    int temporaryBoundsIteration = -1;
    int temporaryBoundsConsecutiveIterations = 0;

protected:
    // SHOT's own copy of the MIP in debug mode, which the solver interfaces update as they change the model; null
    // otherwise
    std::shared_ptr<MIPSolutionCheck> modelCopy;

    // Creates an empty copy in debug mode, called when the solver interface initializes its problem
    void initializeModelCopy();

    // Whether this instance has semicontinuous or semi-integer variables
    bool hasSemiVariables() const;

    int numberOfVariables = 0; // These include auxiliary variables added for integer cuts
    int numberOfIntegerCutVariables = 0;
    int numberOfConstraints = 0;
    bool isMinimizationProblem;
    bool isProblemDiscrete = false;
    std::vector<E_VariableType> variableTypes;

    VectorInteger fixedVariableIndexes;
    std::vector<PairDouble> fixedVariableOriginalBounds;

    VectorDouble variableLowerBounds;
    VectorDouble variableUpperBounds;
    VectorString variableNames;

    bool cutOffConstraintDefined = false;
    int cutOffConstraintIndex;

    bool hasQuadraticObjective = false;
    bool hasQuadraticConstraint = false;

    // The linear terms of the constraint being created, collected so that the MIP solver can be given the whole row
    // at once, since adding the terms one at a time through its interface allocates for every term
    VectorInteger constraintTermIndexes;
    VectorDouble constraintTermCoefficients;

    // Sums the collected terms of the same variable, in the order in which the variables first appear
    void mergeConstraintTerms();

    // Whether a solve with the given status provides a bound that is valid for the dual problem
    bool isDualBoundAvailable(E_ProblemSolutionStatus status, bool isMIP);

    // Whether the integer cut can be formulated: its values are within the bounds of the variables, and a general
    // integer variable that is not at a bound, whose part of the cut has a big-M from its bounds, has bounds within
    // Model.Variables.Integer.MinimumLowerBound and MaximumUpperBound. Larger bounds are those of a variable whose
    // artificial bounds have been removed, with which the big-M of about 1e50 makes the dual problem numerically
    // infeasible; such a variable has no bounds with which a cut excluding only its value can be formulated. The cut
    // does not use an artificial bound either, i.e., a general integer variable is not at one, or between bounds of
    // which one is artificial, since the cut would still exclude the values past the bound after it is removed.
    bool canCreateIntegerCut(const IntegerCut& integerCut);

    // The MIP model can have relaxed auxiliary bounds even when the interval bounds in the problem are finite.
    bool isVariableUnboundedInSolver(int variableIndex);
    bool hasUnboundedObjectiveVariableInSolver();

    // The value of a SHOT tolerance setting that is also used as a MIP solver parameter, e.g.
    // Primal.Tolerance.Integer or Termination.ObjectiveGap.Relative, moved into the range [minValue, maxValue] that
    // the solver parameter accepts. The settings are SHOT's own tolerances, so they allow values outside the range of
    // a specific solver. A solver that is given a value outside its range may reject the rest of the parameters as
    // well. A warning is shown the first time the value of a setting is changed, and only for the main dual MIP
    // solver.
    double getToleranceForSolver(
        const std::string& settingName, double minValue, double maxValue, const std::string& solverParameter);

    // Warns once, and only for the main dual MIP solver, that the solver parameter did not accept the value of a
    // tolerance setting, for solvers that check the values themselves
    void warnToleranceNotAccepted(const std::string& settingName, const std::string& solverParameter);

    // The finite bounds temporarily given to an unbounded variable to find a point of an unbounded dual problem. The
    // point is only used to generate cuts, so it is kept at a moderate magnitude: LP solvers treat values from 1e20 as
    // infinite, and cuts for, e.g., square terms generated far away are badly scaled. The bounds also contain the
    // center, which is the value of the variable in the best known solution, if any, since the cutoff from that
    // solution may otherwise make the problem with the temporary bounds infeasible. They are not only placed around
    // the center, since a poor solution, e.g. with a huge objective variable value from the interior point, would then
    // give points where all nonlinear constraints are fulfilled, and no cuts can be generated.
    // The distance grows in each consecutive iteration with an unbounded dual problem. Otherwise, for an unbounded
    // problem, the point found in each iteration would improve the primal bound only by the distance, and the
    // objective reduction cut that follows would only make the dual problem infeasible when the reduction is larger
    // than the distance, e.g., after a thousand cuts for a reduction of 0.1 %. The bounds outside the center are at
    // most maxBound in magnitude, so that the reduction cut then makes the dual problem infeasible.
    PairDouble getTemporaryBoundsForUnboundedVariable(
        double lowerBound, double upperBound, double center = 0.0, double maxBound = 1e15);

    // The same for the auxiliary objective variable, with the best known objective value as the center. The variable is
    // only bounded in the direction of improvement, since it can always have a worse value than the objective function,
    // so the bounds do not make the dual problem infeasible.
    PairDouble getTemporaryBoundsForAuxiliaryObjectiveVariable(double maxBound = 1e15);

public:
    // The number of threads of this instance instead of Dual.MIP.NumberOfThreads, e.g., one for each of the instances
    // of parallel bound tightening, so that the threads of the instances do not multiply with those of the solver
    std::optional<int> numberOfThreadsOverride;

    // Dual.MIP.NumberOfThreads, or the number of threads of this instance if set (0: automatic)
    int getNumberOfThreadsSetting();

    // Whether this is the main dual MIP solver, and not one of the instances used for auxiliary problems, e.g., by
    // bound tightening. Only the main instance repairs infeasible or unbounded dual problems, uses the cutoff and the
    // iterations, and invokes the user's termination callbacks, so an auxiliary instance does not change the state of
    // the main solution process.
    bool isMainDualMIPSolver();

    static constexpr double largeAuxiliaryBound = 1e15;

    // Huge interval bounds of auxiliary variables can give incorrect MIP results. Widen only their large outer
    // bounds in the solver model, retaining useful sign bounds, fixed values and the bounds stored in the problem.
    static PairDouble getAuxiliaryVariableBoundsForSolver(double lowerBound, double upperBound, double infinity);

    static constexpr double smallestIntervalWidth = 1e-5;

    // MIP solvers can report a problem as infeasible although it has a solution when the interval of a continuous
    // variable is not much wider than their feasibility tolerance, e.g., [0, 1e-10] from bound tightening. Such an
    // interval is widened within the outer bounds, but not with values of the other sign. Fixed values are kept.
    static PairDouble widenNarrowInterval(PairDouble bounds, PairDouble outerBounds = { SHOT_DBL_MIN, SHOT_DBL_MAX });

    virtual ~MIPSolverBase();

    // Checks the solutions of the last solve against SHOT's copy of the MIP in debug mode: their bounds, rows,
    // integrality, SOS constraints and integer cuts, and the objective value reported for them. Writes one line to
    // the log at Debug level and a warning for a solution with violations, and adds the results to the run record.
    void checkSolutionsAgainstModelCopy(int iteration);

    virtual bool createHyperplane(HyperplanePtr hyperplane);

    int relaxRepairableCutsViolatedByPoint(const VectorDouble& point, size_t firstCut);
    VectorInteger removeRepairableCuts();
    size_t getNumberOfRepairableCuts() { return (repairableCuts.size()); }
    size_t getNumberOfActiveRepairableCuts();

    // The upper bound of a constraint; a value of at least 1e20 removes it
    virtual double getConstraintUpperBound(int constraintIndex) = 0;
    virtual bool setConstraintUpperBound(int constraintIndex, double upperBound) = 0;

    std::optional<std::pair<std::map<int, double>, double>> createHyperplaneTerms(HyperplanePtr hyperplane);

    // Whether the terms last created by createHyperplaneTerms are those of a perspective cut
    bool isLastHyperplanePerspective = false;

    // Writes a cut of the main dual MIP solver to the cut log in the debug mode, with the terms given to the MIP
    // solver, if any. The status is added, rejected by the solver, not finite or no terms.
    void recordCut(const HyperplanePtr& hyperplane,
        const std::optional<std::pair<std::map<int, double>, double>>& terms, const std::string& name, bool isLazy,
        const std::string& status);

    // The terms of a perspective cut of a constraint or the objective function whose nonlinear variables the binary of
    // the switch turns off. Empty if the cut cannot be created, e.g., if the function is not finite in the off point.
    std::optional<std::pair<std::map<int, double>, double>> createPerspectiveHyperplaneTerms(
        const NumericHyperplanePtr& hyperplane, const PerspectiveSwitch& perspectiveSwitch);

    // Scales a cut with large values in the RHS or coefficients, so that the largest is 1e9. Returns whether the cut
    // was scaled.
    static bool scaleHyperplaneTerms(std::pair<std::map<int, double>, double>& terms);

    virtual void setCutOffAsConstraint(double cutOff) = 0;

    virtual E_DualProblemClass getProblemClass();
    virtual bool getDiscreteVariableStatus();

    virtual void executeRelaxationStrategy();

    virtual std::vector<SolutionPoint> getAllVariableSolutions();
    virtual int getNumberOfSolutions() = 0;
    virtual VectorDouble getVariableSolution(int i) = 0;
    virtual double getObjectiveValue(int i) = 0;
    virtual double getObjectiveValue();

    virtual PairDouble getCurrentVariableBounds(int varIndex) = 0;
    virtual double getUnboundedVariableBoundValue() = 0;

    virtual void fixVariable(int varIndex, double value) = 0;
    virtual void fixVariables(VectorInteger variableIndexes, VectorDouble variableValues);
    virtual void unfixVariables();
    virtual void updateVariableBound(int varIndex, double lowerBound, double upperBound) = 0;

    virtual int addLinearConstraint(std::map<int, double>& elements, double constant, std::string name) = 0;
    virtual int addLinearConstraint(
        const std::map<int, double>& elements, double constant, std::string name, bool isGreaterThan) = 0;
    virtual int addLinearConstraint(const std::map<int, double>& elements, double constant, std::string name,
        bool isGreaterThan, bool allowRepair) = 0;

    // Adds several linear constraints at once, which is faster in solvers that copy the matrix for every added
    // constraint. Returns the index of each added constraint, or -1 for the ones that were not added.
    virtual VectorInteger addLinearConstraints(const std::vector<std::map<int, double>>& elements,
        const VectorDouble& constants, const VectorString& names, bool isGreaterThan, bool allowRepair);

    virtual bool addSpecialOrderedSet(E_SOSType type, VectorInteger variableIndexes, VectorDouble variableWeights = { })
        = 0;

    virtual void activateDiscreteVariables(bool activate) = 0;

    virtual int getNumberOfExploredNodes() = 0;
    virtual int getNumberOfOpenNodes();

    virtual int getNumberOfVariables() { return numberOfVariables; }

    virtual bool hasDualAuxiliaryObjectiveVariable() { return dualAuxiliaryObjectiveVariableDefined; };
    virtual int getDualAuxiliaryObjectiveVariableIndex()
    {
        assert(dualAuxiliaryObjectiveVariableDefined);
        assert(dualAuxiliaryObjectiveVariableIndex >= 0);
        return dualAuxiliaryObjectiveVariableIndex;
    };

    virtual void setDualAuxiliaryObjectiveVariableIndex(int index)
    {
        dualAuxiliaryObjectiveVariableIndex = index;
        dualAuxiliaryObjectiveVariableDefined = true;
    };

    virtual inline std::string getConstraintIdentifier(E_HyperplaneSource source)
    {
        std::string identifier = "";

        switch(source)
        {
        case E_HyperplaneSource::MIPOptimalRootsearch:
            identifier = "H_RS_OPT";
            break;
        case E_HyperplaneSource::MIPSolutionPoolRootsearch:
            identifier = "H_RS_POOL";
            break;
        case E_HyperplaneSource::LPRelaxedRootsearch:
            identifier = "H_RS_REL";
            break;
        case E_HyperplaneSource::MIPOptimalSolutionPoint:
            identifier = "H_SP_OPT";
            break;
        case E_HyperplaneSource::MIPSolutionPoolSolutionPoint:
            identifier = "H_SP_POOL";
            break;
        case E_HyperplaneSource::LPRelaxedSolutionPoint:
            identifier = "H_SP_REL";
            break;
        case E_HyperplaneSource::LPFixedIntegers:
            identifier = "H_FIX";
            break;
        case E_HyperplaneSource::PrimalSolutionSearch:
            identifier = "H_PRIM";
            break;
        case E_HyperplaneSource::InteriorPointSearch:
            identifier = "H_IP";
            break;
        case E_HyperplaneSource::MIPCallbackRelaxed:
            identifier = "H_CB_R";
            break;
        case E_HyperplaneSource::ObjectiveRootsearch:
            identifier = "H_RS_OBJ";
            break;
        case E_HyperplaneSource::ObjectiveCuttingPlane:
            identifier = "H_CP_OBJ";
            break;
        case E_HyperplaneSource::External:
            identifier = "H_EXT";
            break;
        case E_HyperplaneSource::FixedIntegerNLPSolution:
            identifier = "H_NLP";
            break;
        case E_HyperplaneSource::FeasibilitySubproblem:
            identifier = "H_FSP";
            break;
        default:
            break;
        }

        return (identifier);
    }

    std::vector<int> integerCuts; // Contains the constraint indexes that are integerCuts
    std::vector<bool> allowRepairOfConstraint; // Whether to allow the added cuts to be relaxed

    // A cut of a nonconvex constraint, sum(elements) <= upper bound, which may be relaxed or removed
    struct RepairableCut
    {
        int constraintIndex;
        std::map<int, double> elements;
        int sourceConstraintIndex; // -1 for the objective function
        bool isRemoved = false;
    };

    std::vector<RepairableCut> repairableCuts;

    int prevSolutionLimit = 1;

    bool discreteVariablesActivated;
    bool cachedSolutionHasChanged;
    bool modelUpdated = true;

    bool isVariablesFixed = false;
    bool alreadyInitialized = false;

    std::vector<SolutionPoint> lastSolutions;

    std::unique_ptr<IRelaxationStrategy> relaxationStrategy;

    EnvironmentPtr env;
};
} // namespace SHOT
