/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once
#include "Environment.h"
#include "Structs.h"

#include <functional>
#include <map>
#include <optional>
#include <utility>

namespace SHOT
{
class Variable;

// A convex constraint or objective function whose nonlinear part is in variables that a binary variable switches off,
// i.e., fixes to an off value, through linear constraints with two variables, e.g., x <= u*b with x >= 0, or through
// linear equalities in such variables. Its cuts can then be strengthened to perspective cuts, which are the usual cuts
// when the binary is on and the constraint in the off point when it is off.
struct PerspectiveSwitch
{
    std::shared_ptr<Variable> binary;

    // Whether the variables are switched off when the binary is one instead of zero
    bool isOffWhenOne = false;

    // The variables of the nonlinear part, their off values, and their bounds implied by the linear constraints when
    // the binary is on
    std::vector<std::shared_ptr<Variable>> variables;
    std::vector<double> offValues;
    std::vector<std::pair<double, double>> onBounds;

    // The variables that are only in the linear part and that the binary also switches off, and their off values
    std::vector<std::shared_ptr<Variable>> linearVariables;
    std::vector<double> linearOffValues;

    // Whether all the variables of the constraint except the binary are switched off, so that the constraint value in
    // the off point is a constant. If it is negative, the constraint is not binding there, and the cut can use zero
    // instead, which gives the cut of the perspective of the constraint with the binary on, as in a hull reformulation.
    bool areAllVariablesSwitched = false;
};

class DualSolver
{
public:
    DualSolver(EnvironmentPtr envPtr);

    ~DualSolver() { dualSolutionCandidates.clear(); }

    MIPSolverPtr MIPSolver;
    std::vector<DualSolution> dualSolutionCandidates;

    void addDualSolutionCandidate(DualSolution solution);
    void checkDualSolutionCandidates();

    // Reports a dual bound that is not valid for the problem, the first time at warning level
    void warnAboutInvalidDualBound(double dualBound, double primalBound, double tolerance);

    void addHyperplane(HyperplanePtr hyperplane);
    void addGeneratedHyperplane(const HyperplanePtr hyperplane);
    bool hasHyperplaneBeenAdded(const VectorDouble& generatedPoint, int constraintIndex);

    // The same with the hashes of the point, which take time linear in the number of variables to calculate, and are
    // therefore calculated once when the same point is checked for many constraints
    std::pair<double, double> calculateHashes(const VectorDouble& point);
    bool hasHyperplaneBeenAdded(const std::pair<double, double>& hashes, int constraintIndex);

    // Whether a hyperplane for the same constraint or objective function has been generated in the same point, which
    // is always false for an external hyperplane and in the single-tree strategy
    bool hasHyperplaneBeenAdded(const HyperplanePtr& hyperplane);

    // Where to generate the hyperplane for the constraint, which is the given point unless the constraint is not
    // finite there: x^2/s is infinite where s is zero, although it is convex, and neither its value nor its
    // gradient can be used. The point is then moved toward one where the constraint is finite, which a convex
    // constraint allows, since its linearization is valid wherever it is defined. Returns nothing when there is
    // no such point.
    std::optional<VectorDouble> getHyperplaneGenerationPoint(
        const VectorDouble& point, const NumericConstraintPtr& constraint);

    // The same for a cut of the objective function, e.g. a sum of 1/|x_i - x_j|, which is infinite where two points
    // coincide. Without it, no cut is added in such a point, and the dual problem stops changing.
    std::optional<VectorDouble> getObjectiveHyperplaneGenerationPoint(const VectorDouble& point);

    void addIntegerCut(IntegerCut integerCut);
    void addGeneratedIntegerCut(IntegerCut integerCut);

    // Writes an integer cut to the cut log in the debug mode. The status is added, or not created if the MIP solver
    // interface did not create it, e.g., for nonbinary variables in the single-tree strategy.
    void recordIntegerCut(const IntegerCut& integerCut, const std::string& status);
    bool hasIntegerCutBeenAdded(const IntegerCut& integerCut);

    std::vector<GeneratedHyperplanePtr> generatedHyperplanes;
    std::vector<HyperplanePtr> hyperplaneWaitingList;

    std::vector<IntegerCut> generatedIntegerCuts;
    std::vector<IntegerCut> integerCutWaitingList;

    std::vector<std::shared_ptr<InteriorPoint>> interiorPointCandidates;
    std::vector<std::shared_ptr<InteriorPoint>> interiorPts;

    double cutOffToUse = SHOT_DBL_INF;
    bool useCutOff = false;

    // The cutoff, in the original problem's sense, last given to the MIP solver, which keeps it until it is set again
    std::optional<double> cutOffInMIPSolver;

    bool isSingleTree = false;

    // Whether the dual problem contains the whole reformulated problem instead of only being a relaxation of it. What
    // is added to it while solving, e.g. the cutoff constraint and integer cuts, only restricts it, so the problem is
    // unbounded if the dual problem is.
    bool isDualProblemExact();

    // Whether the MIP solver has added a variable for the objective function that is not in the reformulated problem,
    // so that a point of the reformulated problem needs its value appended. With an epigraph constraint, the
    // reformulated problem has the objective variable itself, and its value is already in the point.
    bool hasObjectiveVariableOnlyInMIPSolver();

    // A primal solution is a point of the original problem. Returns it with the values of the variables that the MIP
    // solver has in addition, i.e. the auxiliary variables of the reformulated problem and the objective variable,
    // so that it can be used with the variable indices of the MIP solver, e.g. those of the terms of a hyperplane.
    VectorDouble getAugmentedPrimalSolutionPoint(const PrimalSolution& solution);

    // The cuts of nonconvex constraints may cut off feasible solutions. A cut that a known primal solution violates is
    // relaxed so that the solution fulfills it, and returns how many cuts were relaxed
    int relaxCutsViolatedByPrimalSolutions();

    // Removes the cuts of nonconvex constraints, so that the dual problem only consists of valid constraints and the
    // cuts are generated anew, and returns how many source constraints the cuts were of
    int removeCutsOfNonconvexConstraints();

    // The number of cuts of nonconvex constraints in the dual problem, also those relaxed by a repair, which the
    // infeasibility repair can still remove, or -1 when there is no MIP solver or in the single-tree strategy, where
    // the cuts are not kept
    int getNumberOfCutsOfNonconvexConstraints();

    // Removes the bounds that have replaced missing bounds of the variables when the problem was read, in the problem,
    // the reformulated problem and the MIP solver. The dual bounds found so far may be too strong since they are
    // bounds for the problem with the artificial bounds, so they are reset.
    void removeArtificialBounds(const std::vector<std::shared_ptr<Variable>>& variables);

    // The variables found at artificial bounds in a callback, where the bounds cannot be changed. The MIP solver is
    // then interrupted, and the bounds are removed before solving again.
    std::vector<std::shared_ptr<Variable>> variablesAtArtificialBounds;

    // Whether artificial bounds have been removed. The dual problem can then have solutions with huge values, for which
    // the MIP solvers can wrongly report that it is infeasible with the cutoff.
    bool hasRemovedArtificialBounds = false;

    // The perspective switches of the convex nonlinear constraints of the reformulated problem by constraint index,
    // and of the objective function by the index -1
    std::map<int, PerspectiveSwitch> perspectiveSwitches;

    // Finds the constraints of the reformulated problem with perspective switches, and returns how many there are
    int detectPerspectiveSwitches();

private:
    EnvironmentPtr env;

    // The hashes of the generated hyperplanes for each constraint index, where -1 is used for the objective
    // function. Two hashes are kept for each point, so that two different points are only taken for the same one
    // when both of them match.
    std::map<int, std::multimap<double, double>> generatedHyperplaneHashes;

    // Counts hyperplanes generated again for a point they have already been generated in, to detect that the dual
    // problem is not making progress
    int numberOfRepeatedHyperplanes = 0;
    bool repeatedHyperplaneWarningShown = false;

    // The number of cuts of nonconvex constraints that all the primal solutions in checkedPrimalSolutionHashes have
    // been checked against in relaxCutsViolatedByPrimalSolutions()
    size_t numberOfCheckedRepairableCuts = 0;
    std::vector<double> checkedPrimalSolutionHashes;

    // A dual bound that passes the primal bound by more than the tolerance is not valid for the problem, which is
    // worth a warning, but only the first time since the cause is the same for the following ones
    bool invalidDualBoundWarningShown = false;

    std::pair<double, double> calculateHyperplaneHashes(NumericHyperplanePtr hyperplane);

    // The largest magnitude of the hyperplane in the point, and its value in the point to cut off, which is
    // positive when that point is cut off. The terms are the ones the hyperplane is built from, so that a point
    // accepted here is not rejected by MIPSolverBase::createHyperplane.
    std::optional<std::pair<double, double>> evaluateHyperplaneTerms(
        const HyperplanePtr& hyperplane, const VectorDouble& pointToCutOff);

    // Moves the point toward the finite point candidates until the hyperplane created in it is finite. A hyperplane
    // already generated in a trial point is skipped if the constraint index is given.
    std::optional<VectorDouble> findHyperplaneGenerationPoint(const VectorDouble& point,
        const std::function<HyperplanePtr(const VectorDouble&)>& createHyperplane, std::optional<int> constraintIndex);

    // The points to move toward, the ones deepest inside the constraints first
    std::vector<VectorDouble> getFinitePointCandidates();

    // Whether the hyperplane is in the list of generated ones, regardless of the solution strategy used
    bool isHyperplaneInGeneratedList(const std::pair<double, double>& hashes, int constraintIndex);
};

} // namespace SHOT