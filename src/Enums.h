/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

namespace SHOT
{

enum class E_AuxiliaryVariableType
{
    None,
    NonlinearObjectiveFunction, // From epigraph formulation of (nonlinear) objective function
    NonlinearExpressionPartitioning, // From reformulating nonlinear terms as constraints
    MonomialTermsPartitioning, // From reformulating monomial terms as constraints
    SignomialTermsPartitioning, // From reformulating signomial terms as constraints
    SquareTermsPartitioning, // From reformulating sums of square terms
    ContinuousBilinear, // From linearizing a bilinear term x1 * x2 where x1 and x2 are real
    BinaryBilinear, // From linearizing a bilinear term b1 * b2 where b1 and b2 are binary
    BinaryContinuousBilinear, // From linearizing a bilinear term b1 * x2 where b1 is binary and x2 is continuous
    IntegerBilinear, // From linearizing a bilinear term i1 * x2, where i1 is integer and x2 is continuous or discrete
    BinaryMonomial, // Fram linearizing a monomial term b1 * b2 * ... * bn, where bi are binary
    BinaryMonomialFactor, // From linearizing a binary b times a sum of binary products with b factored out
    AbsoluteValue, // From rewriting an absolute value
    AbsoluteValueSign, // The binary that tells the sign of the argument of an absolute value (one if nonnegative)
    EigenvalueDecomposition, // From performing an eigenvalue decomposition on quadratic sums
    LDLDecomposition, // From performing an LDL decomposition on quadratic sums
    IntegerDiscretization, // One-hot binary for an integer value; constant + linearTerms gives the offset from it
    LinearArgument, // From extracting a linear argument of a nonlinear expression to an equality constraint
    QuadraticArgument, // From extracting a quadratic argument of a nonlinear expression to an equality constraint
    Complementarity, // The binary of a complementarity constraint x * y = 0, which is one if x may be nonzero
    ComplementaritySOS1, // Counts complementarity constraints given as special ordered sets, which have no variable
    SpecialOrderedSet1 // The binary of a variable in a SOS1 set, which is one if the variable may be nonzero
};

// The outcome of bound tightening, from least to most significant. Infeasible: a bound would have emptied the domain of
// a variable.
enum class E_BoundTighteningOutcome
{
    Unchanged,
    Reduced,
    Interrupted,
    Infeasible
};

enum class E_PresolveStepType
{
    FeasibilityBased,
    OptimalityBased,
    Callback,
    FoldFixedVariables,
    RedundantConstraints,
    BigM,
    ProportionalVariables,
    Monotonicity,
    Substitution,
    DefinedExpressions,
    InitialPOA,
    Probing
};

// The warnings that are repeated in the solution report, since they can affect the result or the user can act on them
enum class E_WarningType
{
    InvalidDualBound,
    VariablesAtMaximumBounds,
    LargeCutCoefficients,
    MIPSolverReplaced,
    TreeStrategyReplaced,
    SettingsIgnored,
    OptionsUnrecognized
};

enum class E_Convexity
{
    Linear,
    Convex,
    Concave,
    Nonconvex,
    Unknown,
    NotSet
};

enum class E_DualSolutionSource
{
    LPSolution,
    MIPSolutionOptimal,
    ObjectiveConstraint,
    MIPSolverBound,
    ConvexBounding,
    InfeasibleWithCutOff
};

enum class E_HyperplaneSource
{
    Unknown, // The source is not known
    MIPOptimalRootsearch,
    MIPSolutionPoolRootsearch,
    LPRelaxedRootsearch,
    MIPOptimalSolutionPoint,
    MIPSolutionPoolSolutionPoint,
    LPRelaxedSolutionPoint,
    LPFixedIntegers,
    PrimalSolutionSearch,
    InteriorPointSearch,
    MIPCallbackRelaxed,
    ObjectiveRootsearch,
    ObjectiveCuttingPlane,
    External,
    FixedIntegerNLPSolution, // Supporting hyperplane in a feasible solution of the fixed-integer NLP problem
    FeasibilitySubproblem // Cutting plane in the solution of the feasibility subproblem of an infeasible assignment
};

enum class E_IntegerCutSource
{
    None,
    NLPFixedInteger
};

enum class E_IterationLineType
{
    DualSolution,
    DualCallback,
    DualIntegerFixed,
    DualRepair,
    DualReductionCut,
    PrimalNLP,
    BoundTightening
};

enum class E_DualProblemClass
{
    LP,
    QP,
    QCQP,
    MIP,
    MIQP,
    MIQCQP
};

enum class E_LogLevel
{
    Off = 6,
    Critical = 5,
    Error = 4,
    Warning = 3,
    Info = 2,
    Debug = 1,
    Trace = 0
};

enum class E_ModelReturnStatus
{
    NotSet, // No status has been set
    OptimalGlobal,
    // OptimalLocal,
    Unbounded,
    UnboundedNoSolution,
    InfeasibleGlobal,
    InfeasibleLocal,
    FeasibleSolution,
    NoSolutionReturned,
    ErrorUnknown,
    ErrorNoSolution
};

enum class E_Monotonicity
{
    NotSet,
    Unknown,
    Nondecreasing,
    Nonincreasing,
    Constant
};

enum class E_PrimalNLPSource
{
    FirstSolution,
    FeasibleSolution,
    InfeasibleSolution,
    SmallestDeviationSolution,
    FirstSolutionNewDualBound,
    Enumeration,
    StartingPoint, // Given by the modeling system or the user, e.g., the levels of the variables in GAMS
    FeasibilityPump, // An integer assignment from the auxiliary MIP problem of the feasibility pump
    NLPDiving, // The integer assignment at the end of a dive with NLP problems
    FeasibilityRestart, // A new starting point for an assignment that did not improve the primal bound
    RINS, // An integer assignment of the RINS sub-MIP problem
    CenterCut // The integer assignment of the MIP problem of the center-cut heuristic
};

enum class E_PrimalSolutionSource
{
    Rootsearch,
    RootsearchFixedIntegers,
    NLPFixedIntegers,
    NLPRelaxed,
    MIPSolutionPool,
    LPFixedIntegers,
    MIPCallback,
    InteriorPointSearch,
    ConvexBounding,
    ExternalPrimalSolution,
    // Not a source of new solutions: the incumbent is replaced at the end of the solution process by an earlier
    // solution that fulfils the constraints to Termination.ConstraintTolerance, which is given as the source of the
    // change of the primal bound in the bound history, while the solution keeps its own source
    AccurateIncumbent,
    // A fixed-integer NLP problem solved for an integer assignment of the feasibility pump
    FeasibilityPump,
    // A fixed-integer NLP problem solved for the integer assignment of NLP diving
    NLPDiving,
    // A fixed-integer NLP problem solved again from a starting point of the feasibility-directed restarts
    FeasibilityRestart,
    // A fixed-integer NLP problem solved for an integer assignment of RINS
    RINS,
    // A fixed-integer NLP problem solved for the integer assignment of the center-cut heuristic
    CenterCut
};

// What the primal solver did with a solution candidate: the first ones reject it, the others accept it
enum class E_PrimalCandidateOutcome
{
    RejectedByCallback,
    IntegersNotSnappable,
    SpecialOrderedSetsViolated,
    ObjectiveNotFinite,
    LinearConstraintViolated,
    QuadraticConstraintViolated,
    NonlinearConstraintViolated,
    NewIncumbent,
    MoreAccurateIncumbent,
    AddedToPool,
    Duplicate,
    PoolFull
};

// How a bound change in the bound change log of the debug mode was made
enum class E_BoundChangeKind
{
    // By Variable::tightenBounds
    Tightened,
    // A bound that Variable::tightenBounds did not apply, since it empties the domain of the variable
    Contradiction,
    // By Problem::setVariableBounds, which can also loosen a bound
    Set,
    // From another problem, e.g., the bounds of the presolved problem copied to the original one
    Copied
};

enum class E_ProblemConvexity
{
    NotSet,
    Convex,
    Nonconvex
};

enum class E_NLPSolutionStatus
{
    Feasible,
    Optimal,
    Infeasible,
    Unbounded,
    IterationLimit,
    TimeLimit,
    Error
};

enum class E_ProblemSolutionStatus
{
    Feasible,
    Optimal,
    Infeasible,
    Unbounded,
    IterationLimit,
    TimeLimit,
    SolutionLimit,
    Error,
    Numeric,
    CutOff,
    NodeLimit,
    Abort,
    None
};

enum E_SettingType
{
    String,
    Integer,
    Double,
    Enum,
    Boolean
};

// Priority levels for settings. Values are spaced by 10 to allow future levels to be inserted between existing ones.
// Higher numeric value = higher priority (wins over lower when the same setting is written at multiple levels).
enum class E_SettingPriority : int
{
    Default = 0, // Value assigned at creation via createSetting
    RecommendedInternal = 10, // Internally recommended value (e.g. triggered by nonconvex problem detection)
    OptionsFile = 20, // Value read from an .osol or .opt options file
    UserAPI = 30, // Value set via the public C++/Python API or command-line arguments
    SolverInternal = 40, // Value set during the normal solution process inside SHOT
    SolverCompatibility = 50 // Highest: hard override due to subsolver capability or compile-time limitations
};

// Conditions under which a setting has another default value, see Settings::addConditionalValue
enum class E_SettingCondition
{
    // The problem is not convex. The settings in Model.Reformulation use the original problem, since they decide the
    // reformulation, and the other settings use the reformulated problem
    Nonconvex,
    MIPSolverCplex,
    MIPSolverGurobi,
    MIPSolverCbc,
    MIPSolverHighs,
    MIPSolverSCIP,
    Continuous,
    // The MIP solver solves the problem directly, i.e., it is linear, or quadratic with quadratic functions that the
    // MIP solver supports and that the quadratic strategy keeps
    SolvedByMIPSolver
};

enum class E_SolutionStrategy
{
    SingleTree,
    MultiTree,
    NLP,
    MIQP,
    MIQCQP,
    MILP,
    None
};

enum class E_SOSType
{
    One,
    Two
};

enum class E_TerminationReason
{
    ConstraintTolerance,
    ObjectiveStagnation,
    IterationLimit,
    TimeLimit,
    InfeasibleProblem,
    UnboundedProblem,
    Error,
    AbsoluteGap,
    RelativeGap,
    NumericIssues,
    UserAbort,
    NoDualCutsAdded,
    NotTerminated // SHOT has not terminated
};

enum class E_VariableType
{
    None,
    Real,
    Binary,
    Integer,
    Semicontinuous,
    Semiinteger
};

enum class ES_AddPrimalPointAsInteriorPoint
{
    KeepOriginal,
    KeepBoth,
    KeepNew,
    OnlyAverage
};

enum class ES_ESHInteriorPointStrategy
{
    UseInternalStrategy, // Use the internal cutting-plane minimax NLP strategy
    OnlyExternal // Skip internal search; rely entirely on callback
};

enum class ES_HyperplaneCutStrategy
{
    ESH,
    ECP,
    OnlyExternal
};

enum class ES_IpoptSolver
{
    IpoptDefault,
    ma27,
    ma57,
    ma86,
    ma97,
    mumps
};

enum class ES_IpoptHessianApproximation
{
    Exact,
    LimitedMemory,
    Automatic // Limited memory if the exact Hessian is calculated densely, which is expensive for many variables
};

enum class ES_UnoPreset
{
    UnoAuto,
    ipopt,
    filtersqp
};

enum class ES_UnoHessianModel
{
    exact,
    LBFGS,
    LSR1
};

enum class ES_IterationOutputDetail
{
    Full,
    ObjectiveGapUpdates,
    ObjectiveGapUpdatesAndNLPCalls
};

enum class ES_ModelingSystem
{
    OSiL,
    GAMS,
    AMPL,
    API // The problem is built through the API, not read from a file
};

// The presolve reductions that may remove feasible points of the presolved problem
enum class ES_PresolveDualReductions
{
    None, // only reductions that keep the feasible set
    AllOptima, // also reductions that keep every optimal solution
    OneOptimum // also reductions that keep at least one optimal solution
};

// The variables whose bounds optimality-based bound tightening tightens
enum class ES_OptimalityBasedVariableSelection
{
    Nonlinear,
    All
};

enum class ES_ObjectiveRootsearch
{
    Always,
    IfConvex,
    Never
};

enum class ES_RootsearchMethod
{
    BoostTOMS748,
    BoostBisection
};

enum class ES_MIPSolver
{
    Cplex,
    Gurobi,
    Cbc,
    Highs,
    SCIP,
    NotUsed // No MIP solver has been used
};

enum class ES_OutputDirectory
{
    Problem,
    Program
};

enum class ES_PrimalNLPFixedPoint
{
    AllSolutions,
    FirstSolution,
    AllFeasibleSolutions,
    FirstAndFeasibleSolutions, // The first solution and the one with the smallest constraint deviation
    SmallestDeviationSolution
};

enum class ES_PrimalNLPProblemSource
{
    OriginalProblem,
    ReformulatedProblem,
    PresolvedProblem, // The original problem after presolve, without the reformulations
    Both // The original and the reformulated problem
};

enum class ES_FeasibilitySubproblemNorm
{
    L1,
    L2,
    LInfinity
};

enum class ES_PrimalNLPSolver
{
    Ipopt,
    GAMS,
    SHOT,
    Uno,
    Conopt,
    NotUsed // No NLP solver has been used
};

enum class ES_PrimalNLPStrategy
{
    AlwaysUse,
    IterationOrTime,
    IterationOrTimeAndAllFeasibleSolutions
};

enum class ES_ReductionCutStrategy
{
    Fraction,
    GoldenRatio
};

enum class ES_ReformulationBinaryMonomials
{
    None,
    Simple,
    CostaLiberti
};

enum class ES_ReformulateBilinearInteger
{
    No,
    NoIfQuadraticSupport,
    Yes
};

enum class ES_ComplementarityFormulation
{
    None,
    Binary,
    SOS1,
    Automatic
};

enum class ES_ReformulateBilinearInverse
{
    None,
    OneConstraint,
    BothConstraints
};

enum class ES_PartitionNonlinearSums
{
    Always,
    IfConvex,
    Never
};

enum class ES_QuadraticProblemStrategy
{
    Nonlinear,
    QuadraticObjective,
    ConvexQuadraticallyConstrained,
    NonconvexQuadraticallyConstrained
};

enum class ES_ObjectiveEpigraphStrategy
{
    Unchanged, // Perform no epigraph or anti-epigraph reformulation at all; the objective function is kept
               // exactly as given (an already epigraph-shaped objective stays an epigraph-shaped objective, a
               // direct nonlinear/quadratic objective stays direct)
    ObjectiveFunction, // Always represent the objective as a direct objective function, and never introduce an
                       // epigraph auxiliary-variable constraint; presolve substitutes an epigraph-shaped objective
                       // min t s.t. t >= f(x) by min f(x) when t is in no other constraint
    EpigraphConstraint // Always represent a nonlinear or quadratic objective as an epigraph auxiliary-variable
                       // constraint; linear objectives are unaffected
};

enum class ES_QuadraticDecompositionFormulation
{
    CoefficientReformulated,
    CoefficientRemains
};

enum class ES_QuadraticDecomposition
{
    None,
    EigenValueDecomposition,
    LDLDecomposition
};

enum class ES_QuadraticTermsExtractStrategy
{
    DoNotExtract,
    ExtractTermsToSame, // Extract terms at first level of nonlinear expression (at model read) to the same objective or
                        // constraint
    ExtractToEqualityConstraintIfNonconvex, // Extract terms at all levels (at reformulation step) to a new equality
                                            // expression
    ExtractToEqualityConstraintAlways // Extract terms at all levels (at reformulation step) to a new equality
                                      // expression
};

// Which linear arguments of nonlinear expressions are replaced by an auxiliary variable w and the equality constraint
// w = a^T x + b. Each level includes the previous ones.
enum class ES_NonlinearArgumentExtraction
{
    None,
    Arguments, // Arguments with at least two variables, e.g., exp(x1 + x2) and (x1 + x2)^2
    ArgumentsAndProductFactors, // Also factors of products and numerators, e.g., (x1 + x2) * exp(x3)
    AllAffineArguments // Also arguments with one variable, e.g., exp(2 * x1 + 1)
};

enum class ES_TreeStrategy
{
    MultiTree,
    SingleTree
};
} // namespace SHOT
