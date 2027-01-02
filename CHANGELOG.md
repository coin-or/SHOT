# Changelog

User-visible changes to SHOT and SHOTpy. See [CONTRIBUTING.md](CONTRIBUTING.md)
for how to add entries. Changes in versions before 2.0 are described in the
[GitHub releases](https://github.com/coin-or/SHOT/releases).

## Unreleased

### Breaking changes

- In the C++ API, the Eigen matrices of `QuadraticTerms` (`elements`,
  `eigenvalues`, `eigenvectors` and `LDLMatrixL`) are reached through
  `matrixData->` and are declared in `Model/QuadraticTermsMatrixData.h`, and
  `Output.h` no longer includes the logger and sinks of spdlog, so that most
  of SHOT compiles faster. Code that uses them includes these headers itself
  ([#339]).
- `ES_MIPSolver::NotUsed`, and `SHOTpy.MIPSolver.NotUsed`, has the value 5
  instead of 4, which is now `SCIP`. Code that compares the value of the used
  MIP solver with 4 uses the name instead ([#342]).
- The bound tightening settings are in a group `Presolve` of their own instead
  of `Model.BoundTightening`: `Model.BoundTightening.FeasibilityBased.*` is
  `Presolve.FeasibilityBased.*`, with `MaxIterations` renamed to `MaxPasses`,
  and `Model.BoundTightening.InitialPOA.*` is `Presolve.InitialPOA.*`. An old
  name is rejected as an unknown setting, and the message names the new one
  ([#375], [#378]).
- `ES_PrimalNLPProblemSource::Both`, and
  `SHOTpy.PrimalNLPProblemSource.Both`, has the value 3 instead of 2, which is
  now `PresolvedProblem`. An options file or code that sets
  `Primal.FixedInteger.SourceProblem` to 2 for both problems uses 3 instead
  ([#528]).
- SHOT built with Uno requires Uno 3.0 or newer instead of 2.9.3, since the C
  API of Uno has changed. A feasible point is now also used when Uno stops
  since it cannot make further progress ([#534]).

### Added

- The solution report ends with a list of the warnings that can affect the
  result or that the user can act on, e.g., ignored settings, a replaced MIP
  solver, an invalid dual bound or variables at the maximum bounds of SHOT.
  `getWarnings()` of `Solver`, in C++ and SHOTpy, gives them, and they are in
  `summary.json` of the debug directory ([#523]).
- In debug mode, `presolvedproblem.txt` gives the problem after presolve in the
  format of `originalproblem.txt`, with the convexity of each function, so
  that the two can be compared ([#494]).
- When presolve shows that a problem is infeasible, the presolve report gives
  the cause: the technique, and the constraint and the variable of the first
  bound contradiction, e.g., `Feasibility-based: constraint c1 gives x the
  lower bound 3, outside its domain [0, 2].` It is also in
  `getPresolveSummary()` as `firstContradiction`, and in `summary.json` of the
  debug directory ([#491]).
- `Output.SolutionPoint.Path=<file>` writes the primal solution, with a
  variable name and value per line, as `--evaluate-point` and
  `Output.Debug.ReferenceSolution` read it, so that the solution of one run
  can be checked in another. In debug mode it is also written as
  `solution.txt` in the debug directory ([#485]).
- The rows of the infeasibility repair give the number of cuts of nonconvex
  constraints left in the dual problem (`Nonconvex cuts`), and
  `iterations.csv` in the debug directory gives it for every row
  (`nonconvex_cuts`). A stop as infeasible after a row with none shows that
  the dual problem is infeasible without these cuts ([#484]).
- `Output.RunRecord.Path` writes the run record, `summary.json` of the debug
  directory, to a file of its own, also without debug mode, so that
  benchmarks can read the termination reason, the counts and the timers of a
  run without parsing the log. The sections of the logs that only debug mode
  keeps are then `null` ([#477]).
- The solution report and the OSrL file give the primal-dual integral, i.e.,
  the integral of the primal-dual gap over the solution time, and the average
  gap over the run (`PrimalDualIntegral` and `AveragePrimalDualGap`). It
  measures how fast the bounds close, also when the problem is not solved
  ([#439]).
- `getPrimalDualIntegral()`, `getAveragePrimalDualGap()` and
  `getBoundHistory()` of `Solver`, in C++ and SHOTpy, give the primal-dual
  integral and the bounds at each time they changed. Callback contexts give
  the integral so far (`primalDualIntegral` and `averagePrimalDualGap` in
  SHOTpy) ([#444]).
- `Output.BoundHistory.Path=<file>` writes the bounds at each time they
  changed, with the primal-dual gap and integral, as a CSV file; debug runs
  write it to `bounds.csv` ([#444]).
- With a reference of the primal bound, e.g., the optimal or best known
  objective value (`Output.BoundHistory.ReferencePrimalBound`), or the
  objective value of a valid `Output.Debug.ReferenceSolution`, SHOT gives the
  primal integral, the integral of the gap between the primal bound and the
  reference, and with a reference of the dual bound (`ReferenceDualBound`) the
  dual integral. They are in the report, the OSrL file, `bounds.csv`, the run
  record, the API and the callback contexts, and SHOT warns when a bound
  passes a reference ([#470]).
- Callback contexts give the solution time that the primal-dual integral so
  far is over (`getPrimalDualIntegralTime()`, `primalDualIntegralTime` in
  SHOTpy), read once with the integral and the average gap ([#459]).
- `Output.SolveTrace.Path=<file>` writes the primal and global dual bounds over
  the solution time as a GAMS solve trace file, with lines at the start, at
  each change of the primal bound, every `Output.SolveTrace.TimeFrequency`
  seconds and at the end, as the `solvetrace` option of other GAMS solvers.
  The bounds are written to full precision, as in the bound history file
  ([#461], [#468]).
- The bound history gives the source of the solution at each change of the
  primal bound (`primalSource` in `getBoundHistory()` and `bounds.csv`), e.g.,
  to see which part of SHOT improved the primal bound ([#448]). The swap at
  the end to an earlier solution that fulfils the constraints more accurately
  has the source `AccurateIncumbent` instead of that of the solution
  ([#474]).
- `getPrimalDualIntegralTime()` of `Solver`, in C++ and SHOTpy, gives the
  solution time that the primal-dual integral is over, e.g., to plot the gap
  until the end of the solve ([#451]).
- `--evaluate-point=<file>` reports objective values and violations for a named
  text or OSrL point in the original and reformulated models ([#432]).
- Debug runs write flushed phase markers to `phases.log`.
  `Output.Debug.FlushLog` flushes the regular log after each message ([#432]).
- `Output.Debug.RotateDirectory=true` archives the entire existing debug
  directory and creates a fresh directory at the requested path ([#432]).
- Debug runs write a run record to `summary.json`: interface, build (with the
  git hash at configure and build time and the versions of all compiled
  backends) and environment, and for each run its state, phase, times,
  problem, solvers, non-default settings with their sources, and warnings and
  errors ([#440]).
- Each line of `phases.log` starts with the local time and the seconds since
  the log was opened ([#440]).
- Debug runs check every MIP solution against SHOT's own copy of the MIP: the
  bounds, integrality, rows, SOS constraints, integer cuts and the reported
  objective value. Violations give warnings, and the run record in
  `summary.json` has the largest violations ([#443]).
- Debug runs write every fixed-integer NLP call to `primalnlp_summary.csv`:
  the candidate, the problem, the solver and its start, the fixed values,
  the status, objective, largest violation, iterations and time, the retry it
  repeats and whether the solution was accepted. The run record summarizes the
  calls in `nlp_calls` ([#446]).
- Debug runs write every primal solution candidate to `primal_candidates.csv`:
  its source and objective value, the reason for rejecting it with the
  violated constraint, or whether it became the incumbent, went into the
  solution pool or was a duplicate, and the file of a saved solution.
  `primalnlp_summary.csv` gives the candidate of each NLP solution, and the
  run record summarizes the candidates in `primal_candidates` ([#447]).
- The run record in `summary.json` gives the bounds of each run with the
  primal-dual integral and the average gap, the time of the first primal bound
  and the changes of the primal bound by source, also so far for a run that
  has not ended ([#450]).
- Debug runs write every change of a variable bound in the original,
  presolved and reformulated problems to `bounds_changes.csv`: the stage,
  round and technique (the task, e.g., FBBT, OBBT or probing), the old and new
  bounds, whether the bound was tightened, set, copied from another problem or
  not applied since it would empty the domain, and the cause, e.g., the
  constraint or the presolve edit. The run record summarizes the changes in
  `bound_changes` ([#452]).
- Debug runs write every cut given to the dual MIP solver to `cuts.csv`: the
  iteration and task, its name in the LP file or `lazycuts.txt`, its kind
  (e.g., hyperplane, perspective cut or integer cut), source, constraint and
  the constraint value at the generating point, its coefficient range and
  right-hand side, whether it is lazy or global, and whether the solver took
  it. The generating points are written once each to `cutpoints/`, and the run
  record summarizes the cuts in `cuts` ([#453]).
- With a known solution in `Output.Debug.ReferenceSolution`, SHOT checks it
  against each bound change, the reformulated problem, each cut, the dual bound
  and the result, and warns at the first stage that cuts it off, with the
  technique, constraint or cut. `Output.Debug.StopOnReferenceViolation` stops
  SHOT with an error there. The run record has the checks in
  `reference_solution`, and in debug mode `reference_evaluation.csv` has the
  values at the reference and a violated cut names the LP file with it. The
  report of `--evaluate-point` is now written through the log, so it is also in
  the log file, and with `--debug` the whole evaluation is in
  `point_evaluation.csv` ([#460]).
- Debug runs write every row of the iteration table to `iterations.csv`, also
  the rows that the console hides, with exact values. The run record has the
  `result` with the termination reason, gaps, tolerances and counts of the
  solution process, the `presolve` steps, the `reformulation` transformations
  and the `timers`. `scripts/compare_runs.py` compares two debug directories
  and shows the first difference of solver behavior, leaving out the times
  ([#463]).
- Debug runs write the problem after presolve and the reformulated problem as
  `presolvedproblem.osil` and `reformulatedproblem.osil`, which SHOT and other
  solvers, e.g., SCIP, read, so that the optimal values can be compared with
  that of the input file ([#464]).
- In debug runs, `originalproblem.txt` and `reformulatedproblem.txt` give the
  reason for the convexity of each quadratic and nonlinear constraint and of
  the objective function: the check that decided it, e.g., the eigenvalues of
  the quadratic terms or a recognized form such as a perspective, or the
  subexpression where the detection stopped ([#467]).
- The reference solution of `Output.Debug.ReferenceSolution` is also checked
  after presolve has substituted variables, and against the constraints after
  each presolve step, which names the edit that cuts it off. A violation is
  only suspicious if a presolve edit that keeps only some optimal solutions has
  excluded the reference, instead of whenever the problem has dual reductions,
  and a violation in the reformulated problem names the transformations of its
  auxiliary variables ([#469]).
- With `Output.Debug.ReferenceSolutionIsOptimal`, the reference solution is
  optimal, so that a presolve edit that is to keep all optimal solutions and
  excludes it is a violation instead of suspicious. SHOT warns if its primal
  bound shows that the reference is not optimal. `reference_solution` in the
  run record has the reduction class of the presolve edit behind the first
  violation of each stage in `first_violation_class` ([#472]).
- Presolve reduces a copy of the original problem in rounds, up to
  `Presolve.MaxRounds`, while the problem given by the user keeps all its
  constraints and only gets the tightened bounds. After bound tightening, a
  round
  - replaces fixed variables by their values and removes constraints,
    constraint sides and equalities that the variable bounds imply
    (`Presolve.FoldFixedVariables.Use`, `Presolve.RedundantConstraints.Use`;
    [#379], [#387]),
  - probes binary variables that share constraints with variables in
    nonlinear terms: each is fixed to 0 and to 1 and the bounds are propagated,
    which fixes it when one value is infeasible and otherwise tightens the
    bounds to the union of both cases (`Presolve.Probing.Use`; [#423], [#424]),
  - can add linear inequalities from continuous variable bounds that differ
    between the two surviving values of a probed binary variable
    (`Presolve.Probing.MaxConditionalRows`, up to 25 by default and disabled at 0; [#431]),
  - tightens big-M coefficients of binary variables in nonlinear constraints
    (`Presolve.BigM.Use`; [#380]),
  - substitutes variables defined by a linear equality with one other variable
    (`Presolve.ProportionalVariables.Use`; [#381]) or by a nonlinear equality
    (`Presolve.Substitution.Use`; [#383]),
  - replaces an expression defined by an equality, e.g., `t = x*y`, by its
    variable in the other constraints and the objective, except in convex ones
    (`Presolve.DefinedExpressions.Use`, off by default; [#436]),
  - fixes variables at a bound by monotonicity (`Presolve.Monotonicity.Use`;
    [#382]), and a variable in no constraint and not in the objective at 0 or
    the bound nearest to it, also if its bounds are infinite ([#493]).

  Reductions that keep only optimal solutions, instead of every feasible
  point, are limited by `Presolve.DualReductions`. The solution gets values for
  the eliminated variables ([#407]).
- Optimality-based bound tightening solves its LP problems in parallel threads
  with `Presolve.Parallel` and `Presolve.Threads`, each thread with its own
  instance of the MIP solver. The bounds only depend on the number of threads
  ([#385]).
- Feasibility-based bound tightening bounds a square term and a linear term of
  the same variable in a constraint together, as `a*x^2 + b*x`, which gives
  tighter bounds for the other variables of the constraint and for the
  variable itself, also when its values lie in two intervals
  (`Presolve.FeasibilityBased.UseQuadraticGroups`; [#427]).
- A callback at the new location `Presolve` (`PresolveContext`,
  `SHOTpy.CallbackLocation.Presolve`) can reduce the presolved problem in each
  round: tighten bounds, fix variables, remove constraints or their sides, add
  linear constraints and substitute variables. Each action states whether it
  keeps every feasible point or only optimal solutions, which
  `Presolve.DualReductions` has to allow ([#386], [#413]).
- `getPresolvedProblem()` and `getPresolveSummary()`, in C++ and SHOTpy, give
  the problem after presolve and what each presolve step did. Variables and
  constraints can be protected from presolve with `setPresolveProtected()`.
  Callbacks get the values of eliminated variables, and their cuts and bounds
  on them are translated ([#373], [#376], [#377]).
- SHOT as a GAMS solver from the GAMS distribution uses a GAMS/CONOPT license
  for CONOPT, and otherwise the CONOPT license environment variables ([#330]).
- SHOT as a GAMS solver from the GAMS distribution uses a GAMS/GUROBI license
  for GUROBI, and otherwise CPLEX, CBC, or HiGHS as MIP subsolver ([#335]).
- SHOT as a GAMS solver from outside the GAMS distribution uses IPOPT as NLP
  solver ([#335]).
- `SHOT --version` (or `-v`) writes the version of SHOT. The version is also
  given by `Solver::getVersion()` in C++, and by `SHOTpy.__version__` and
  `SHOTpy.getVersion()` in Python ([#336]).
- In SHOTpy, a number can be raised to a variable or an expression, e.g.,
  `2 ** x` ([#337]).
- SHOTpy has the inverse hyperbolic functions `asinh`, `acosh` and `atanh`,
  which SHOT already read from AMPL and OSiL files ([#341]).
- The reformulation replaces linear arguments of nonlinear functions, e.g.,
  `x1 + 2*x2` in `exp(x1 + 2*x2)` and `(x1 + x2)^2`, by an auxiliary variable
  with a linear equality constraint. Equal arguments share the variable, and a
  square of a sum becomes a quadratic term. Which arguments are extracted is
  set by `Model.Reformulation.NonlinearExpressions.ExtractLinearArguments`.
  With a MIP solver given nonconvex quadratic constraints, quadratic arguments
  are extracted to quadratic equality constraints, unless the expression is
  convex or concave
  (`Model.Reformulation.NonlinearExpressions.ExtractQuadraticArguments`)
  ([#346]).
- SCIP can be used as MIP solver, with the CMake option `HAS_SCIP` (off by
  default) and `SCIP_DIR`, and selected with `--mip=scip` or
  `Dual.MIP.Solver=4`. It supports quadratic objective functions and
  constraints, also nonconvex ones, which SCIP solves to global optimality,
  special ordered sets, and semicontinuous and semiinteger variables with
  nonnegative intervals, and is set with the `Subsolver.SCIP` settings for
  the MIP and numerics emphases, heuristics, presolving, restarts and
  symmetry detection. The interface was started by Stefan Vigerske ([#342]).
- In the C++ API, `IMIPSolver::replaceLinearObjective()` replaces the
  objective function of a finalized MIP solver problem with a linear one,
  without rebuilding the problem, in all MIP solver interfaces ([#350]).
- Optimality-based bound tightening of the original problem, turned on with
  `Presolve.OptimalityBased.Use` (on by default for nonconvex
  problems, [#364]): the variables in nonlinear terms are minimized and
  maximized over an LP relaxation with the linear constraints and McCormick
  envelopes of the quadratic constraints, solved by the MIP solver. The
  settings in `Presolve.OptimalityBased` limit the time and the
  variables.
  Each bound is computed from the dual solution of the LP problem
  (Neumaier–Shcherbina), so it stays valid when the LP problem is not solved
  accurately, and envelope rows with large or very different coefficients are
  left out. With SCIP, the LP problems are solved directly by SCIP's LP
  solver, e.g., SoPlex, since SCIP itself gives no reliable dual values. An
  LP problem that the LP solver ends with an error or without a result, e.g.,
  with a singular basis, is solved again from scratch.
  `IMIPSolver::getConstraintDualSolution()` gives the dual values of the
  linear constraints after an LP problem has been solved ([#351], [#353],
  [#358], [#370]).
- The LP relaxation of optimality-based bound tightening also relaxes
  constraints with monomial and signomial terms and nonlinear expressions:
  each product, power, division, `exp`, `log`, `sqrt`, `abs`, `cosh` and
  signed power gets an auxiliary column with McCormick envelopes or tangents
  and secants, recursively, e.g., `x^2*y` as `u*y` with `u = x^2`, and
  `exp(x - y)` with a column for `x - y`. Equal subexpressions share their
  column ([#358]).
- The LP relaxation of optimality-based bound tightening also relaxes `sin`,
  `cos`, `tan`, `asin`, `acos`, `atan`, `sinh`, `tanh` and `erf`, with rows
  `z >= s*x + c` and `z <= s*x + d` whose slopes `s` are those of the tangents
  at the bounds and the midpoint and of the secant. The constants are the
  minimum and maximum of `f(x) - s*x` over the bounds, found at the bounds and
  where `f'(x) = s`, so the rows are valid also where the function is neither
  convex nor concave ([#359]).
- The LP relaxation of optimality-based bound tightening also relaxes odd
  powers, e.g., `x^3`, and signed powers with an exponent above one over
  domains that contain zero, where they are neither convex nor concave, with
  their convex and concave envelopes: the line from a bound that touches the
  function, or the secant, and tangents. Before, such a power only had the
  bounds of its column, e.g., in the signed powers of water network problems
  ([#369]).
- The LP relaxation of optimality-based bound tightening relaxes a positive
  constant to a variable power, `c^y`, as `exp(log(c)*y)`. Another
  subexpression without an envelope, e.g., `x^y`, gets a column bounded by its
  interval enclosure over the bounds of the variables, so the rest of its
  constraint is kept. Before, such constraints were left out ([#359]).
- The LP relaxation of optimality-based bound tightening keeps only the points
  whose objective value is at least as good as a cutoff: the objective value
  of the starting point, if it is feasible, or `Dual.MIP.CutOff.InitialValue`,
  whichever is better. The starting point is the initial values of an AMPL or
  GAMS model, or one given to `Solver::setStartingPoint()` before
  `setProblem()`, which now accepts it and uses it instead of the one of the
  model. The objective function is relaxed as a constraint. This removes
  points that cannot improve on the cutoff, so the bounds hold for every
  solution at least as good. It can be turned off with
  `Presolve.OptimalityBased.UseObjectiveCutoff` ([#362]).
- Optimality-based bound tightening skips the LP problem of a bound when the
  solution of an earlier LP problem is within the minimal improvement of the
  bound, since the LP problem cannot tighten it then (filtering). The points
  are only used while they are within the tightened bounds. It can be turned
  off with `Presolve.OptimalityBased.Filtering` ([#363]).
- Optimality-based bound tightening can be performed in several rounds, each
  with a relaxation whose envelopes are over the bounds tightened by the
  previous round (`Presolve.OptimalityBased.MaxRounds`). A round
  follows one that tightened a bound and was not stopped, e.g., by the time
  limit, which is for all rounds together ([#363]).
- Optimality-based bound tightening can also tighten the auxiliary variables
  of the reformulated problem, e.g., those of extracted arguments of nonlinear
  functions, whose bounds are otherwise only from feasibility-based bound
  tightening. It is turned on with
  `Presolve.OptimalityBased.ReformulatedProblem` (off by default)
  and has its own time limit. Its time is shown separately in the timing
  statistics ([#364]).
- Optimality-based bound tightening of the original problem can be performed
  again during the solution process, with the primal bound as cutoff, when it
  has improved by `Presolve.OptimalityBased.Incumbent.MinImprovement`
  relative to the primal bound since the last time, at most
  `Presolve.OptimalityBased.Incumbent.MaxRuns` times. The tightened
  bounds are propagated to the reformulated problem and given to the dual
  problem in the MIP solver. It is turned on with
  `Presolve.OptimalityBased.Incumbent.Use` (off by default), and it
  is not used with the single-tree strategy. Each run is shown as an `OBBT` row
  in the iteration output ([#365]).
- The reformulation replaces complementarity constraints, `x*y = 0` or a sum
  of products of continuous variables whose bounds make every term have the
  same sign and the constraint force each term to zero, by the disjunction
  `x = 0` or `y = 0`. A pair whose nonzero bounds are finite and at most
  `Model.Reformulation.Complementarity.MaximumBigM` gets a binary variable with
  linear constraints, and other pairs a SOS1 constraint when the MIP solver
  supports it. The formulation is set by
  `Model.Reformulation.Complementarity.Formulation`. The reformulated problem
  is then linear in these constraints, so that MIP solvers without nonconvex
  quadratic constraints solve such problems to global optimality ([#371]).
- The iterations that `Output.Console.Iteration.Detail` does not show are
  written as debug messages, so that a console or file log level of Debug or
  Trace shows all of them, e.g., `--log shot.log Output.File.LogLevel=1` gives
  every iteration in the log file and the usual selection on the console
  ([#399]).
- `SHOTpy.sum(terms)` gives the sum of an iterable of variables, expressions
  and numbers as one sum, e.g., `SHOTpy.sum(SHOTpy.exp(x) for x in variables)`.
  It is faster than adding the terms with `+` ([#405]).
- Cuts of convex nonlinear constraints, and of a minimized convex nonlinear
  objective, whose nonlinear variables are all fixed to a value when a binary
  variable is off, e.g., by `x <= u*b`, are strengthened to perspective cuts.
  With `b = 0` such a cut is no longer weakened by the big-M slack of the
  constraint, so that the dual bound of problems with on/off decisions is
  tighter, e.g., facility location and process synthesis problems written with
  big-M constraints. The setting `Dual.HyperplaneCuts.UsePerspectiveCuts`
  turns this off ([#417]).
- An installed CppAD can be used instead of building the bundled submodule,
  with the CMake option `USE_EXTERNAL_CPPAD` (off by default; by Julien
  Schueller, [#356]).
- SHOT builds with MinGW-w64, natively on Windows (e.g., MSYS2) and as a
  cross-compile from Linux, with the bundled solvers and Cbc, Ipopt and HiGHS
  from the MinGW packages. The CMake option `SHOT_INSTALL_RUNTIME_DLLS` (on
  by default) copies the solver DLLs beside SHOT so running from the build
  tree needs no `PATH` modifications (by Julien Schueller, [#357]).
- `Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset` (2) sets after how
  many repairs of infeasible dual problems without a primal improvement SHOT
  removes the cuts of the nonconvex constraints (`REP-RESET`). SHOT already
  did this after two repairs, but the log and the documentation called it the
  detection of a repair loop, and the solutions were never compared
  ([#479]).
- When a problem has at least `Model.Reformulation.Monomials.FactorMinimumProducts`
  (20,000) distinct products of binary variables, SHOT factors the binary in
  most products out of each sum of them, recursively and separately for the
  positive and negative products, before linearizing them. The MIP problems
  are much smaller, e.g., 4,528 instead of 362,962 variables for hadamard_9,
  and Gurobi solves mbtd in about 80 s instead of finding no bound in 300 s.
  `Model.Reformulation.Monomials.Factor` turns this off ([#496]).
- With a MIP solver without special ordered sets (HiGHS), SOS1 sets are
  replaced with a binary for each variable and a sum of the binaries of at
  most one, if their variables have finite bounds after presolve. Problems
  with SOS1 sets, e.g., the water instances of MINLPLib, stopped with an
  error before. When the MIP solver does not support a problem, the error
  names the MIP solvers that do; the problem is checked after it is
  reformulated, i.e., also after presolve ([#497]).
- `Primal.FeasibilityPump.Use` turns on a nonlinear feasibility pump that looks
  for a first primal solution of a discrete problem when the fixed-integer NLP
  problems give none. It alternates between an NLP problem with integrality
  relaxed and a MIP problem that each minimize the distance to the solution of
  the other, and solves the fixed-integer NLP problem for each integer
  assignment. It needs Ipopt and is off by default ([#498]).
- `Primal.NLPDiving.Use` turns on NLP diving for a first primal solution of a
  discrete problem when the fixed-integer NLP problems give none. It solves the
  NLP problem with integrality relaxed, bounds some of the fractional discrete
  variables toward integers, and repeats this until the solution is integral.
  It needs Ipopt and is off by default ([#499]).
- `Primal.FixedInteger.Restarts.Use` turns on feasibility-directed restarts for
  nonconvex fixed-integer NLP problems in the multi-tree strategy. The NLP
  problem of an integer assignment that did not improve the primal bound is
  solved again from new starting points, which constraint-consensus steps move
  toward the feasible set. `Primal.FixedInteger.Restarts.MaxTimeShare` limits
  their time to a share of the other fixed-integer NLP problems' time. The
  restarts are off by default.
- `Primal.RINS.Use` turns on RINS, which improves the incumbent with a sub-MIP
  problem when the primal bound has stalled. It is off by default ([#508]).
- `Primal.FixedInteger.FeasibilitySubproblem.Use` turns on the feasibility
  subproblem for infeasible fixed-integer NLP problems whose point fulfills the
  linear constraints and violates a convex nonlinear one. It minimizes the
  violation of the nonlinear constraints, with the norm given by
  `Primal.FixedInteger.FeasibilitySubproblem.Norm` and at most
  `Primal.FixedInteger.FeasibilitySubproblem.TimeLimit` seconds, adds cutting
  planes for the violated convex constraints in its solution, which exclude the
  integer assignment, and solves the NLP problem again from the solution if it
  is feasible. It needs Ipopt and is off by default ([#516]).
- `Primal.CenterCut.Use` turns on the center-cut heuristic, which looks for a
  first primal solution: a MIP problem gives the integer assignment of the
  point farthest from the cuts of the dual problem, and the fixed-integer NLP
  problem is solved for it. With `Primal.CenterCut.UseObjectiveTarget`, a
  second center with an objective target between that of the first one and
  the dual bound is tried first. It is called in both the multi-tree and the
  single-tree strategy, and is off by default ([#519]).
- `Primal.FixedInteger.SourceProblem` has a new value for the presolved problem,
  `ES_PrimalNLPProblemSource::PresolvedProblem`: the fixed-integer NLP problems
  then have the reductions of presolve, but not the auxiliary variables of the
  reformulation. These NLP problems have the suffix `-P` in the iteration
  output ([#528]).
- The solution report gives the number of fixed-integer NLP problems solved for
  each problem they were created from, i.e., the original, reformulated or
  presolved problem, with the new primal solutions, the improvements of the
  primal bound and the time. `fixedNLPStatistics` of `SolutionStatistics`, in
  C++ and SHOTpy, gives them, and they are in `summary.json` of the debug
  directory ([#529]).

### Changed

- `SHOT --threads=<n>` also sets `Primal.FixedInteger.NumberOfThreads`, to
  `<n>` when it is more than 1 and to 1 otherwise, as the GAMS interface does.
  Before, it only set `Dual.MIP.NumberOfThreads`. The rule is in
  `Solver::setNumberOfThreads()`, which is also in SHOTpy as
  `Solver.setNumberOfThreads()` ([#489]).
- The convexity detection recognizes the logarithm of a sum of exponentials
  of convex functions with positive factors and positive constants as convex,
  e.g., `log(exp(x) + exp(y))` and `log(1 + exp(x))` (log-sum-exp). Before,
  its convexity was unknown ([#481]).
- The bundled HiGHS is updated to 1.16.1, which fixes MIP presolve and
  solver bugs that could give a wrong infeasible or a suboptimal optimal result.
  Its MIP solver no longer uses the cutoff, which SHOT gives as
  `objective_bound`; its LP solver still does ([#465]).
- Feasibility-based bound tightening stops after a pass that improves no bound
  of a continuous variable by more than 0.1% of its domain
  (`Presolve.FeasibilityBased.MinImprovement.Relative`), instead of tightening
  the same bounds by tiny steps until `MaxPasses`. The improvements of that
  pass are still applied ([#441]).
- Presolve changes a copy of the problem instead of the problem given by the
  user. The `BoundTightening` callback for the original problem gets this
  copy, except when the MIP solver solves the problem directly ([#377]).
- The "Bound tightening" section of the output is a "Presolve" section that
  shows what each technique changed, with a table of the steps at
  `Output.Console.LogLevel=1`, and the problem instance report has a
  **Presolved** column. In the timing report and the times of an OSrL file,
  `bound tightening` is `presolve` (`Presolve`, `PresolveFBBTOriginal`, ...),
  and bound tightening during the solution is `BoundTighteningDuringSolution`
  ([#376], [#391]).
- The output of bound tightening is one line for each method, with the number
  of tightened variables and the number of passes of feasibility-based or LP
  problems of optimality-based bound tightening. The times and the size of the
  relaxation of optimality-based bound tightening are shown on the debug log
  level ([#358]).
- The bounds of optimality-based bound tightening from the dual solution are
  stronger. A rounding error in a dual value can leave a tiny reduced cost on
  a column without the bound it needs, which gave no bound at all, or with a
  huge bound, e.g., `1e50`, which gave a useless one. Dual values below
  `1e-12` times the largest one are set to zero, and the dual value of a row
  with such a column is shifted so that the reduced cost becomes zero or gets
  the sign that uses the other bound of the column ([#359]).
- The LP problems of optimality-based bound tightening are solved with the
  primal simplex by HiGHS, Gurobi and SCIP's LP solver. They only differ in
  the objective function, so the previous basis stays primal feasible, while
  the dual simplex first has to restore dual feasibility, which took most of
  the time, e.g., 155 s instead of 27 s with HiGHS. The dual values of the
  primal simplex are only dual feasible within the tolerance at the end, so
  when the bound from them prevents a tightening that the objective value
  gives, the LP problem is solved again from scratch with the dual simplex.
  `IMIPSolver::solveLPProblemWithDualSimplex()` does this ([#359]).
- With Cbc, the LP problems of optimality-based bound tightening are solved
  by Clp directly, with the primal simplex from the previous basis and the
  dual simplex from scratch as with the other solvers. Cbc solved each of
  them from a copy of the problem without the previous basis, e.g., in 82 s
  instead of 22 s. An optimal solution of the scaled problem that is not
  feasible or optimal in the original one is solved further without scaling
  ([#359]).
- Presolve is faster on large problems: feasibility-based bound tightening
  only uses a constraint again when the bounds of its variables have changed,
  and the reductions are applied with fewer passes over the problem ([#388],
  [#389], [#390], [#392], [#393], [#394], [#412]).
- `Primal.FixedInteger.NumberOfThreads` also limits the threads of the macOS
  Accelerate framework used by the NLP solvers ([#331]).
- SHOT compiles faster: the third-party and standard headers are precompiled
  (CMake option `SHOT_PRECOMPILE_HEADERS`, on by default, except with MSVC),
  ccache also caches files compiled with them, and SHOTpy is linked without
  link-time optimization, so that it is relinked in seconds after a change in
  SHOT ([#339]).
- The convexity detection recognizes a perspective `s * f(x/s)` whose factor
  `s` is a variable, e.g., an auxiliary variable of an extracted argument, and
  a perspective with a constant factor, e.g., `-1.2 * s * log(x/s + 1)`
  ([#346]).
- SHOT terminates with an infeasible problem when bound tightening gives a
  bound that would empty the domain of a variable, e.g., from constraints that
  cannot be satisfied within the variable bounds. This can be turned off with
  `Presolve.TerminateIfInfeasible`. Such a bound, also from a
  `BoundTightening` callback, is not applied; before, one of its sides could
  still be applied ([#348]).
- The reformulation rewrites functions whose argument has a known sign
  within the variable bounds, e.g., after bound tightening: `abs(e)` becomes
  `e` or `-e`, and `signpower(e, p)` becomes `e^p` or `-(-e)^p`, so that,
  e.g., a signed square can be extracted as a quadratic term. The original
  problem keeps its functions. `abs(c*e)` is simplified to `|c|*abs(e)`
  ([#349]).
- A MIP solver instance used for an auxiliary problem, e.g., the minimax
  problem or a convex bounding problem, no longer depends on the state of the
  main solution process: only the main dual MIP solver repairs infeasible or
  unbounded dual problems, updates the iterations and invokes the user's
  `TerminationCheck` callbacks, and the discrete variables of an instance are
  its own ([#350]).
- Feasibility-based bound tightening propagates the bounds of a positive
  constant to a variable power, `c^y`, to its exponent, as for `exp(y)`: e.g.,
  `2^y <= 8` gives `y <= 3`. Before, a power with a variable exponent gave
  no bounds ([#360]).
- With Cbc as MIP solver, `Primal.Tolerance.TrustLinearConstraintValues` is
  turned off as a recommended value, which can be overridden, instead of
  whenever a Cbc instance is created ([#350]).
- SHOT as a GAMS solver also uses the GAMS option `threads` for
  `Primal.FixedInteger.NumberOfThreads` when it gives more than one thread;
  otherwise, the NLP problems are still solved with one thread ([#355]).
- A positive constant to a variable power, `c^y`, is simplified to
  `exp(log(c)*y)`, e.g., `2^(x - y)` to `exp(0.693*x - 0.693*y)`, so that it is
  handled as the exponential function everywhere, e.g., by the relaxations.
  Before, the LP relaxation of optimality-based bound tightening left out its
  constraint ([#361]).
- Presolve substitutes the variable of an epigraph-shaped objective, e.g.,
  `min t` with `t >= f(x)` becomes `min f(x)`, instead of the reformulation,
  when `Model.Reformulation.ObjectiveFunction.EpigraphStrategy` is set to an
  objective function. It is no longer counted in `TotalNumberOfReformulations`
  ([#384]).
- Problems that the MIP solver solves directly, e.g., MILP or MIQCQP problems,
  are also presolved. Before, presolve was skipped for them ([#384], [#407]).
- With several versions of Gurobi installed in the standard locations, CMake
  uses the newest instead of the one whose folder name sorts first, e.g.,
  Gurobi 13.0.1 instead of 10.0.3. `GUROBI_DIR` still selects a version
  ([#428]).
- The removal of the cuts of the nonconvex constraints after a failed
  infeasibility repair is labelled `REP-FRESET` in the iteration table,
  instead of `REP-RESET`. When the repair gives up, the termination reason
  says that no cuts of nonconvex constraints were left to remove ([#479]).

### Fixed

- Root searches in one solver no longer use the constraints that another solver in
  the same process has selected. Solvers running at the same time in different
  threads could otherwise get different cuts in each run, or SHOT could crash
  ([#546]).
- Uno is also used as NLP solver for problems without constraints. Before, it
  could not be initialized for these, and the primal heuristic with fixed
  integer variables was disabled ([#545]).
- Feasible solutions of problems with convex quadratic functions of integer
  variables are no longer cut off when the functions are decomposed into
  squares. The auxiliary variable of a square with a fractional coefficient was
  an integer, and SHOT could then report a wrong solution as optimal
  ([#543]).
- A feasible dual problem with very large variable bounds, e.g., `1e11`, that
  HiGHS reports as infeasible is now solved again with the bounds scaled, but
  not so much that small values are lost in the tolerances. SHOT could otherwise
  report a feasible problem as infeasible ([#544]).
- Cuts generated in points with very large values, e.g., `1e8`, no longer have
  rounding errors in the right-hand side that can cut off feasible solutions.
  SHOT could then report a wrong dual bound and solution as optimal, in
  particular for problems with second-order cones ([#541]).
- The ESH strategy generates a cut for a constraint that is finite in the
  solution point but has an infinite derivative there, e.g., `sqrt(x)` for
  `x = 0`. The dual bound could otherwise stop improving ([#541]).
- HiGHS no longer reports some feasible dual problems as infeasible because bound
  tightening has given a continuous variable a very narrow interval, e.g.,
  `[0, 4e-11]`. This could keep SHOT from finding better solutions. Such
  intervals are now slightly wider in the MIP solver ([#539]).
- With SCIP, problems with a nonlinear objective function whose dual problem is
  unbounded, e.g., convex problems with integer variables without bounds, no
  longer stop with an LP error and without a dual bound ([#537]).
- With CPLEX, convex problems with a nonlinear objective function whose dual
  problem is unbounded, e.g., with integer variables without bounds, no longer
  progress in tiny steps without getting a dual bound. In the single-tree
  strategy, this also applies to linear and quadratic objective functions
  ([#536]).
- The dual bound is no longer invalid when Gurobi is stopped by, e.g., the time
  limit while it solves an LP problem. The value Gurobi reports can be on the
  wrong side of the optimal value if its presolve has replaced the problem by
  its dual, which it can do when there are many more constraints than variables
  ([#535]).
- The ESH method no longer adds the same cut repeatedly without improving the
  dual bound when the interior point is on the boundary of a constraint. With
  Cplex and the single-tree strategy, a small convex problem could then run
  until the time limit ([#531]).
- A concave quadratic function in a maximized objective is now decomposed into
  squares in the same way as the corresponding convex function in a minimized
  one. The problem could otherwise get a weaker reformulation when it was
  written as a maximization ([#533]).
- Solutions of NLP problems are no longer rejected, or accepted with a slightly
  too good objective value, since Ipopt has relaxed the bounds of the fixed
  discrete variables. E.g., with `x <= 10000*b` and `b` fixed to zero, `x` could
  be `1e-4` since `b` was `1e-8` in the solution. If a linear constraint is
  violated with the integer values, the problem is now solved again without
  relaxed bounds ([#526]).
- With HiGHS, small coefficients in a constraint or cut of the dual problem make
  a feasible problem infeasible less often. HiGHS removes a coefficient that is
  about 1e9 times smaller than the largest one, also if the variable has large
  bounds. SHOT now replaces such coefficients, if possible, so that the
  constraint is only relaxed ([#525], [#530]).
- With HiGHS, a small coefficient of a variable with finite bounds is now always
  removed by SHOT and the constraint relaxed accordingly. It was left to HiGHS
  if the constraint became much weaker, and a feasible dual problem could then be
  reported as infeasible, so that the dual bound and solution were wrong
  ([#542]).
- Problems with a nonlinear objective function are no longer reported as
  unbounded only because the dual problem, which is a relaxation, is unbounded.
  This happened mainly with Gurobi, where SHOT stopped in the first iteration
  instead of adding cuts ([#524]).
- Variables in signomial terms of constraints, e.g., `x^0.5*y^0.5`, get the
  bounds that the terms require, e.g., `x >= 0`, also when their given bounds
  allow negative values. Convex problems with such terms could be regarded as
  nonconvex ([#521]).
- NLP problems with functions that are not defined outside the variable bounds,
  e.g., `x^0.8` with `x >= 0`, are solved more reliably with Ipopt. The bounds
  are relaxed slightly in Ipopt, so it could fail since such a function has no
  value just below the bound. The problem is now solved again without relaxed
  bounds ([#520]).
- Problems whose optimal solution is beyond the artificial bounds of an integer
  variable without bounds are solved more reliably. When the artificial bounds
  had been removed, a function, e.g., an exponential one, could be infinite in
  the solutions of the dual problem, so that no cuts were added, and Gurobi,
  Cbc and SCIP could wrongly report the dual problem as infeasible with the
  cutoff, which gave a wrong solution as globally optimal ([#518]).
- The largest value of the objective function within the artificial bounds of
  integer variables is no longer used as a cutoff. It stopped SHOT too early
  when all feasible points were beyond these bounds ([#518]).
- The reformulation no longer uses the artificial bounds of integer variables
  without bounds for the auxiliary variables of partitioned sums, products with
  binary variables, absolute values and logarithms. They remained when SHOT
  removed the artificial bounds, so a wrong solution could be reported as
  globally optimal ([#517]).
- A function that is only convex within the artificial bounds of an integer
  variable without bounds, e.g., `(x + 3e9)^3`, is no longer regarded as
  convex. The artificial bounds are removed if a solution is found at them, so
  the cuts could be invalid, and a wrong solution be reported as globally
  optimal ([#515]).
- The absolute values of two functions that only differ in the exponent of a
  signed power, e.g., `|signpower(x,3) - 2|` and `|signpower(x,2) - 2|`, no
  longer share an auxiliary variable in the reformulated problem, so that SHOT
  finds better solutions of such problems ([#514]).
- A noninteger power of a product with a negative constant, e.g.,
  `(-2*x)^1.5` with `x <= 0`, is no longer split into a power of the constant,
  which is not a number, and a power of the variable. The same applies to a
  product of variables that can be negative, e.g., `(x*y)^1.5` ([#513]).
- Optimality-based bound tightening of a problem with the error function no
  longer cuts off feasible values. It used `erf(x)` in the relaxation, while
  the function in SHOT is the normal distribution function (`errorf` in GAMS),
  so that SHOT could report a wrong optimal value ([#512]).
- The product of an integer variable and a continuous variable with a smaller
  domain is reformulated correctly also when the integer variable is first. The
  continuous variable was discretized instead, so that it could only have some
  of its values, and SHOT could report a worse solution as globally optimal
  ([#511]).
- Bound tightening no longer uses the artificial bounds that an integer
  variable without bounds gets when the problem is read
  (`Model.Variables.Integer.MinimumLowerBound` and `MaximumUpperBound`) to
  tighten the bounds of other variables. SHOT removes the artificial bounds if
  a solution is found at them, but the bounds derived from them remained, and
  a solution cut off by them was missed, so that a worse one could be reported
  as globally optimal ([#510]).
- With CPLEX on problems with a nonconvex quadratic objective function, the
  dual bound is no longer lost when CPLEX proves that the solution it was
  given as a start is optimal. SHOT stopped with an open gap, although the
  optimal solution had been found ([#509]).
- The bounds of a noninteger power whose base is exactly zero, e.g., when
  presolve has fixed the variables in `(x + y)^2.5` to zero, are zero instead
  of a small interval, which stopped debug builds with a failed assertion
  ([#507]).
- With Cbc, a problem where presolve fixes all variables is no longer sometimes
  reported as infeasible. The cutoff constraint then has no variables, and Cbc
  did not accept a rounding error in its right-hand side ([#506]).
- With Gurobi in the multi-tree strategy, the solution of a dual problem that
  was given a partial MIP start (`Dual.MIP.UseDualSolutionStart`) is no longer
  lost, so that it is used for cuts and primal solutions ([#503]).
- With `Dual.ReductionCut.Use=false`, SHOT no longer stops with an error after
  an infeasible dual problem of a nonconvex problem has been repaired in the
  multi-tree strategy ([#502]).
- A problem with several odd powers of variables that are negative, e.g.,
  `-x^3 - y^3 <= 20`, is no longer reported as infeasible. The auxiliary
  variables of partitioned signomial terms got bounds that are only valid for
  nonnegative variables ([#505]).
- Extracting the monomial and signomial terms of a product in `finalize()` is
  no longer quadratic in its number of factors, so that a product of 100000
  variables takes 0.2 s instead of 1.5 s, and 6 s without monomial
  extraction. The terms are not changed ([#495]).
- An OSiL file without an element, attribute or value that SHOT needs, or
  with an index out of range, gives an error that says what is wrong instead
  of crashing SHOT. A file without a header, comments in nonlinear expressions
  and numbers without a value, which OSiL allows, are read ([#488]).
- The problem initialization time no longer continues when a problem file
  cannot be read, e.g., with an unknown variable type in an OSiL file or a
  capability problem in GAMS, and the eigenvalue computation time no longer
  continues when the eigenvalues of quadratic terms cannot be computed
  ([#486]).
- The times of a problem are filled in and its own, also when several problems
  are solved on one solver. Before, the timers of the solution strategies were
  created again each time a strategy was selected, so that the run record gave
  0 for them after the first problem, the NLP strategy did not time its NLP
  problems, the solution time continued after `solveProblem()` returned in the
  C++ and Python API, e.g., in an OSrL file written later, a problem kept the
  problem initialization time of earlier ones, and a problem presolved again
  in `solveProblem()` lost the time before ([#483]).
- Without a primal solution, SHOT no longer stops and reports a nonconvex
  problem as infeasible when the repair of an infeasible dual problem fails or
  reaches `Dual.MIP.InfeasibilityRepair.IterationLimit` after
  `Dual.MIP.InfeasibilityRepair.CutResetLimit` cut removals. It removes the
  cuts of the nonconvex constraints again instead, since they can cut off
  feasible points, and stops as infeasible only when none are left. Before,
  e.g., `chp_shorttermplan2d`, `waternd_fosspoly0` and `waternd_hanoi` with
  Gurobi and `waternd_blacksburg` with HiGHS were reported infeasible
  ([#479]).
- A problem with a function that SHOT does not support, e.g., the gamma
  function in an OSiL file, is refused with an error that names the function,
  instead of only "Error when parsing nonlinear expressions" ([#476]).
- The console header gives the git hash of the sources that were built.
  Before, it gave the hash when CMake last configured, which is older after
  later commits ([#473]).
- The convexity detection no longer takes some nonconvex functions as convex
  or concave: the cosine of a convex or concave argument, whose rules had the
  convexity of the argument swapped, the arccosine, likewise, the sine where
  it is not monotone on the bounds of its argument, and the square root of a
  function of a square, e.g., `sqrt(log(x^2))`, which was taken as a norm. It
  also recognizes the tangent, arcsine and arccosine of a linear argument, and
  a norm with a constant, e.g., `sqrt(x^2 + 1)`, and gives a tangent whose
  bounds reach a pole no convexity. No MINLPLib instance had the wrong
  classifications ([#471]).
- A power is evaluated correctly for a large base: an exponent tolerance
  relative to the base gave one, or the base itself, for bases from about
  1e10, e.g., 1 for `x^0.5` at `x = 1e12`, while the gradient was right. A
  product of exponentials and powers with a variable exponent, e.g.,
  `exp(x)*y^x`, is no longer taken as convex ([#475]).
- With HiGHS, the repair of an infeasible dual problem uses the best
  relaxation found when it reaches its time limit, and solves the relaxation
  again without presolve when presolve gives no solution. Before, the repair
  failed in both cases, e.g., when the problem had many integer cuts, so that
  SHOT removed the cuts of the nonconvex constraints instead ([#466]).
- A fixed-integer NLP problem that ends in local infeasibility from the
  continuous values of the MIP solution is solved again from the values of
  the discrete variables only, as after other NLP solver failures. Which of
  the two the NLP solver reports can depend on the platform, so that before,
  SHOT sometimes found no primal solution on Windows ([#458]).
- When the repair of an infeasible dual problem of a nonconvex problem fails,
  e.g., since the MIP solver does not solve the relaxation within
  `Dual.MIP.InfeasibilityRepair.TimeLimit`, SHOT removes the cuts of the
  nonconvex constraints and goes on, as when the repair loops, instead of
  stopping with an infeasible dual problem. Without a primal solution, the
  dual problem is not solved again with the same cutoff first. The number of
  these cut resets is in the solution statistics (`NumberOfCutResetsPerformed`
  in the OSrL file) ([#455]).
- A problem set on a solver that has solved another problem is solved from the
  start. Before, it kept the primal solutions, bounds, iterations and cuts of
  the earlier problem, and a second solve could loop in the interior point
  search ([#457]).
- With CPLEX and Gurobi, an integer cut excludes a value at the lower bound of
  an integer variable also when that bound is not zero. Before, the cut did
  not exclude the value for a positive lower bound, and excluded other values
  for a negative one ([#442]).
- In a build without the AMPL interface, writing the AMPL .sol result, e.g.,
  with `getResultsSol()` in SHOTpy, no longer fails with an unknown setting
  `ModelingSystem.AMPL.OptionsHeader` ([#438]).
- When Gurobi stops with a sub-optimal result, e.g., when its barrier stalls
  on a convex quadratically constrained problem, the problem is solved again
  with `NumericFocus` 3, as after numerical trouble. Before, the result had no
  dual bound, and SHOT stopped with the optimal solution but without proving
  it ([#429]).
- With CPLEX, SHOT no longer aborts when presolve reaches the time limit
  before the dual problem is created. The report read the CPLEX version, and
  the solution limit was set, from a CPLEX instance that did not exist yet
  ([#422]).
- A bound of an integer variable that presolve tightened from an artificial
  bound is no longer marked as artificial in the problem given by the user.
  Before, a dual solution at that bound removed the bounds of the variable,
  and, e.g., Cbc then found the dual problem infeasible and returned a worse
  solution ([#422]).
- Integer cuts are no longer created for a general integer variable whose
  bound in the cut is artificial or has been removed. Such a cut has a big-M
  of up to about 1e50, with which Cbc and CPLEX reported the dual problem
  infeasible, the repair failed and the dual bound stayed weak, e.g. -2003
  instead of about -6.73 ([#422]).
- With CPLEX or Gurobi, an unbounded problem whose dual problem is only a
  relaxation, e.g., with a nonconvex quadratic constraint that the MIP solver
  does not get, no longer adds thousands of objective reduction cuts before
  stopping. The point found for the unbounded dual problem lay on the cutoff,
  so each cut improved the primal bound only by 0.1 %. As with HiGHS and Cbc,
  the unbounded objective variables are now temporarily bounded instead
  ([#421]).
- Such a problem could still add up to a thousand objective reduction cuts
  with any MIP solver when the NLP solver did not find a feasible point far
  out. The temporary bounds lay at a fixed distance around the best solution,
  so each iteration improved the primal bound by only that distance. The
  distance now grows by a factor of 100 in each consecutive iteration with an
  unbounded dual problem, up to bounds of 1e15 ([#425]).
- SHOTpy writes its log to Python's `sys.stdout` instead of the C stdout, so
  that it is shown in a Jupyter notebook on Windows, and redirecting
  `sys.stdout` also redirects it. Before, e.g., the reason why `setProblem()`
  returned `False` was not shown in the notebook. Warnings and errors are also
  written to the log file at once, instead of only when the solver is
  destroyed ([#418]).
- Native MSVC builds with Gurobi copy the Gurobi DLL to the build directory,
  so SHOT, SHOTpy and the tests run there without changing `PATH`. Building
  SHOTpy failed since Python does not search `PATH` for the DLLs of an
  extension module ([#414]).
- A solution reported instead of an incumbent that only fulfils the looser
  primal tolerances ([#265]) also has to be integral to
  `Termination.ConstraintTolerance`, unless its integers were rounded. Before,
  a point with a binary variable of, e.g., 1e-6, within
  `Primal.Tolerance.Integer`, could relax a big-M constraint and be reported
  with an objective value better than the optimum ([#380]). Such an
  incumbent is now also replaced, if a solution integral to the tolerance is
  within the gap tolerances of it ([#381]).
- The time of bound tightening in the timing report could be less than the
  time of its own parts, since the first feasibility-based bound tightening
  stopped the timer ([#376]).
- A GAMS NLP solver used for the fixed-integer NLP problems keeps the variable
  bounds from SHOT's bound tightening after the first problem, instead of
  falling back to the bounds of the GAMS model ([#332]).
- A primal solution with an integer or semi-integer variable slightly outside
  its bounds is projected to the nearest integer within the bounds. Before, it
  could be moved one step further, e.g., to -1 for the upper bound 0 or to 3
  for the lower bound 2, and a valid solution was then rejected ([#333]).
- A primal solution with a binary variable slightly outside its bounds is
  projected to its bound. Before, a binary variable fixed to 1 that an NLP
  solver returned slightly below 1 was set to 0, and one fixed to 0 slightly
  above 0 was set to 1. The solution was then rejected, or, when the fixed
  variable only appeared in constraints that had become constant, reported
  with the wrong value ([#352]).
- When SHOT itself solves the fixed-integer NLP problems, e.g., in a build
  without Ipopt, the primal heuristic is no longer disabled with Cbc or HiGHS
  after an objective function was reformulated into a quadratic one ([#343]).
- One of the four McCormick envelope rows added with
  `Model.Reformulation.Bilinear.AddConvexEnvelope` had the wrong sign of its
  right-hand side. When the bounds of the two variables had opposite signs,
  the row cut off feasible solutions, and bound tightening could then remove
  the optimum ([#344]).
- Gurobi could report a bounded problem as unbounded when SHOT solved it again
  after Gurobi reported it as infeasible or unbounded, e.g., the minimax
  problem for finding an interior point, since presolve was still on
  ([#345]).
- A nonlinear objective function whose nonlinear sum was partitioned also kept
  the sum itself when it had monomial or signomial terms, so the partitioned
  terms were counted twice in the reformulated problem ([#346]).
- The OSrL file has the status of a result without a primal solution, e.g.,
  of an infeasible problem, and `numberOfSolutions` is the number of solution
  elements. The status of an infeasible problem, also in the AMPL `.sol` file,
  no longer says that the dual problem is infeasible, since it can also be
  shown by bound tightening ([#348]).
- The square root of a square, `sqrt(e^2)`, was simplified to `e` instead of
  `abs(e)`, which is wrong when `e` can be negative ([#349]).
- The HiGHS callback of an auxiliary instance, e.g., for a convex bounding
  problem, set the interruption flags of the main dual MIP solver instead of
  its own ([#350]).
- When SHOT itself solves the fixed-integer NLP problems, e.g., in a build
  without Ipopt, `Primal.FixedInteger.SourceProblem` set to the original
  problem, or to both problems as by default for nonconvex problems, now uses
  the original problem. Before, the reformulated problem was always used, so
  with both problems each NLP problem was solved twice in the same way. A MIP
  solver supporting nonconvex quadratic constraints, e.g., Gurobi, can then
  solve the bilinear terms of the original problem directly, instead of
  failing on their reformulation ([#366]).
- A product of two linear expressions of which at least one is a sum, e.g.,
  `(x + y)*(z - 1)` in an AMPL or OSiL file or in SHOTpy, is expanded to
  quadratic and linear terms when it is a term of the objective function or a
  constraint, and a product of two equal linear expressions, e.g.,
  `(x - 10)*(x - 10)`, becomes a square. Before, they were nonlinear
  expressions of unknown convexity, so that, e.g., a convex quadratic objective
  function was treated as nonconvex, while the same problem from a GAMS file
  was quadratic. Linear and quadratic terms that cancel are also removed
  ([#372]).
- With `Model.Reformulation.Monomials.Extract` and
  `Model.Reformulation.Signomials.Extract` set to false, products of three
  variables in a constraint that is a sum of terms, e.g.,
  `x*y*z + w*y*z <= 6`, are kept. Before, they were removed, so that the
  constraint became an empty linear constraint ([#395]).
- A problem with Gurobi or CPLEX as MIP solver that is infeasible but has an
  improving ray, e.g., minimizing `y` with `y >= x` and `y <= x - 1`, is
  reported as infeasible. Before, it was reported as unbounded without a
  solution, since these solvers report an improving ray as unbounded also
  when there is no feasible point ([#396]).
- Bound tightening no longer fixes a variable to zero that equals a product
  with an unbounded factor, e.g., `w = -x^2*y` with `x` free and `y >= 0`, and
  so no longer gives an invalid dual bound. The interval product of a zero
  bound and an infinite one was not a number, so that, e.g.,
  `[0, inf] * [0, 1]` gave `[0, 0]` ([#397]).
- A division by an expression whose bounds are, e.g., `[0, inf]` no longer
  makes bound tightening throw an exception ([#397]).
- In SHOTpy, an interval error in the SHOT library raises `IntervalError`
  instead of `RuntimeError: Caught an unknown exception!` ([#397]).
- A point where a constraint is not defined, e.g., at a quotient 0/0, is no
  longer accepted as a primal solution. Before, the constraint was ignored in
  the check of the solution, so that such a point could be reported as optimal
  ([#397]).
- Problems with special ordered sets on continuous variables, e.g., choices of
  pipe diameters, find feasible solutions with the fixed-integer NLP problems.
  Before, the NLP solutions did not fulfill the sets and were rejected, and
  the integer cuts added afterwards could make the problem be reported as
  infeasible ([#398]).
- A convex quadratic objective function that is given directly to the MIP
  solver is given as a weighted sum of squares if its matrix is singular or
  ill-conditioned, e.g., for an expanded sum of squares of linear functions.
  Before, round-off could make the matrix slightly indefinite, and the MIP
  solver stopped with numerical issues. This is set by
  `Model.Reformulation.Quadratics.Decomposition.Objective` and
  `Model.Reformulation.Quadratics.Decomposition.ObjectivePivotRatio` ([#402],
  [#406]).
- The dual problem is solved with the time left also when it is solved again
  after removing artificial bounds, and the repair of an infeasible dual
  problem uses at most the time left, so that SHOT does not run as far past
  `Termination.TimeLimit` ([#403]).
- The times of the primal and dual strategies, root searches and bound
  tightening in the final report are correct. Before, a nested use of a timer
  stopped it, and a task that returned early could leave it running ([#403]).
- With Cbc as MIP solver, variables without a name and variables or
  constraints with the same name are given unique names in the Cbc model.
  Before, Cbc stopped the process with "duplicate name", e.g., for variables
  created with `SHOTpy.Variable('', ...)` ([#404]).
- `Solver::setProblem()`, and `setProblem()` in SHOTpy, finalizes a problem
  that has not been finalized. Before, the solver crashed on such a problem
  ([#404]).
- Long sums and products built one term at a time, e.g., with `+`, `-` or `*`
  in a loop in SHOTpy, no longer crash SHOT. Such an expression nests a sum
  for every term, and the recursive passes over it, e.g., in `finalize()`,
  overflowed the stack from about 8000 terms. Nested sums and products are
  flattened when the expression is added to a constraint or the objective
  function, and when SHOTpy evaluates or prints it, and deleting it no longer
  recurses. Collecting the variables of an expression is no longer quadratic
  in their number, so that `finalize()` of a sum of 100000 terms takes about
  1 s instead of minutes ([#405]).
- The perspective `s*exp(x/s)` of the exponential function with a positive
  linear factor `s`, i.e., the exponential cone `s*exp(x/s) <= t`, is
  classified as convex, like the perspectives of squares and logarithms.
  A perspective written as one product with the linear factor, e.g.,
  `(0.001 + 0.999*b)*exp(x/(0.001 + 0.999*b))` from a hull reformulation, is
  no longer multiplied out when simplified. Before, its terms were not
  recognized as convex, also for squares and logarithms ([#409]).
- A quadratic constraint that is a second-order cone, `sum a_i*x_i^2 <= c*y*z`
  with `y, z >= 0` or `sum a_i*x_i^2 <= c*y^2` with `y >= 0`, is rewritten in
  the reformulated problem as a convex Euclidean norm constraint when it is not
  given to the MIP solver. Before, such a constraint was regarded as
  nonconvex, since its function is not convex, and SHOT with, e.g., HiGHS
  stopped far from the optimum, e.g., for perspective formulations of on/off
  constraints. The setting `Model.Reformulation.Quadratics.SecondOrderCones`
  turns this off ([#408]).
- More convex and concave functions are detected, so that more constraints, and
  sometimes whole problems, are classified as convex. These are divisions by
  a denominator whose bounds reach zero, `(affine)^2/affine`, constants over
  products of powers of nonnegative concave functions, e.g., `c/(x^a*y^b)`,
  `x*log(a + b*x)`, the relative entropy `x*log(x/y)` and `x*log(y/x)`,
  logarithms, geometric means and powers of products of concave functions,
  e.g., `log(x*y)` and `sqrt(x*y)`, and constant elasticity of substitution
  functions `(a*x^-r + b*y^-r)^(-1/r)`. A negative power of a positive convex
  function, e.g., `(1 + z^2)^-1`, is no longer classified as concave, which
  it is not ([#410]).
- The integer and binary variables of a primal solution that are within
  `Primal.Tolerance.Integer` of an integer are set to it. A primal solution from
  a line search that no longer fulfills the constraints with the integer values
  is rejected. Before, a binary variable at, e.g., 1e-6 could allow a
  continuous variable bounded by it to be nonzero, which gave a primal bound
  better than the optimum ([#411]).
- With MSVC, a program that links the installed SHOT through its CMake
  package compiles SHOT's headers. The package now defines `_USE_MATH_DEFINES`
  and sets `/utf-8` for it, which these headers need for `M_PI` and the
  bundled fmt ([#356]).
- With an external HiGHS 1.16.1 or later, the cutoff of a maximization
  problem no longer has the wrong sign in HiGHS's LP solver. HiGHS 1.16.1
  changes the sign of the bound itself, so SHOT's own change cut off the
  optimum, and gave a wrong dual bound and solution ([#356]).
- SHOT's time limits also apply to the NLP problems with Ipopt before 3.14,
  e.g., the package in Ubuntu 24.04. Such an Ipopt has no limit on the
  wall-clock time, so only `Primal.FixedInteger.TimeLimit` applied, and SHOT
  warned about a setting in the Ipopt options file. The limit is now on the CPU
  time with these versions ([#501]).
- Optimality-based bound tightening uses the results of its LP problems with
  Gurobi also when a linear constraint has two finite sides. One such
  constraint was enough for all of them to be discarded without a message
  ([#532]).
- With CPLEX, solving without a time limit no longer keeps an earlier, shorter
  time limit ([#532]).

## 2.0.0 — 2026-11-11

Changes since SHOT 1.1.

### Breaking changes

- macOS ARM64 wheels and standalone packages require macOS 15 or newer
  ([#308]).
- Gurobi builds require version 10.0 or newer ([#299]).
- Settings are updated with `updateSetting("Category.Name", value)` instead
  of `updateSetting(name, category, value)`, and a priority decides which
  source wins when a setting is given more than once ([#187]).
- Several settings were renamed or given new types or bounds, so options
  files using the old names or values give an error ([#204], [#229]); the
  removed settings are listed under Removed. Renamed settings:
  - `Model.Reformulation.ObjectiveFunction.Epigraph.Use` is replaced by
    `Model.Reformulation.ObjectiveFunction.EpigraphStrategy`.
  - `Model.Reformulation.Quadratics.EigenValueDecomposition.Use` and `.Method`
    are replaced by `Model.Reformulation.Quadratics.Decomposition.Method`, and
    `.Formulation` by `Model.Reformulation.Quadratics.Decomposition.Formulation`
    ([#183]).
  - `Dual.ESH.Rootsearch.UniqueConstraints` is now
    `Dual.HyperplaneCuts.UniqueConstraints`.
- The per-event callbacks are replaced by one generic callback, registered
  for a set of locations in the solution process; see
  [docs/Callbacks.md](docs/Callbacks.md) ([#206], [#224]).
- The C++ headers are installed in `include/SHOT` instead of directly in
  `include`, so that headers such as `Solver.h` and `Settings.h` no longer
  clash with other packages. Projects using the CMake target
  `SHOT::SHOTSolver` need no change; include headers as `<SHOT/Solver.h>` or,
  as before, `"Solver.h"`. Projects that do not use the CMake package must add
  `<prefix>/include/SHOT` to their include path ([#241], [#250]).
- C++17 is required ([#217]).
- The results and problems of an environment are only available while its
  solver exists; a problem used afterwards keeps the environment with its
  settings and output. Each solver previously leaked about 0.3 MB, e.g., when
  creating solvers in a loop in SHOTpy ([#258]).

### Added

- SHOTpy, a Python interface for building, solving and inspecting problems,
  including SOS and semicontinuous variables; it requires Python 3.11
  ([#185], [#192], [#208]).
- Wheels for Linux (x86_64 and arm64), macOS and Windows with Cbc, Ipopt and
  HiGHS, which also install the `SHOT` executable for use from AMPL, Pyomo
  and JuMP, and standalone executable archives with SHA-256 checksums for
  Linux x86_64 and ARM64, macOS ARM64 and Windows x64 that need no Python
  ([#221], [#228], [#308]).
- Native Windows builds with MSVC ([#221]) and an installable CMake package
  with the target `SHOT::SHOTSolver` ([#214]).
- HiGHS as MIP solver ([#182], [#191], [#194], [4f096597]), and Uno
  ([#200]) and CONOPT ([#225]) as NLP solvers for the fixed-integer primal
  heuristic.
- Queries of what each MIP solver supports (quadratic objectives and
  constraints, SOS, semicontinuous and semi-integer variables, single-tree
  strategy, variable-bound defaults) without constructing a solver, in C++
  and through SHOTpy's `getMIPSolverCapabilities()` ([#299]).
- Evaluation of gradients, Hessians, interval bounds and interval
  derivatives from C++ and Python ([#216]).
- LDLᵀ reformulation of convex quadratic expressions ([#183], [f4a5daaa]).
- Reformulation of `a*x1*x2 >= c` with positive variables as convex
  constraints (`Model.Reformulation.Bilinear.InverseFormulation`) ([#226]).
- Supporting hyperplanes in feasible fixed-integer NLP solutions
  (`Primal.FixedInteger.CreateSupportingHyperplanes`, on by default) ([#234]).
- Fixed-integer NLP problems are also solved during the search for nonconvex
  continuous problems ([#235]), by default from the best dual solution, with
  at most `Primal.FixedInteger.MaxStartsPerCall` (5) starting points per call
  ([#306]).
- Final polishing of the solution with NLP solves
  (`Primal.PolishSolution.NumberOfPoints`, on by default), shown as
  `NLPFINAL` and skipped for problems without continuous variables ([#204],
  [#318]).
- `Solver::setStartingPoint()` and `getStartingPoint()` in C++ and SHOTpy to
  give a starting point after `setProblem()`. A feasible point is the first
  primal solution and the MIP start of the dual problems ([#246]); from a
  point that is not feasible, an NLP problem with the discrete variables
  fixed is solved, which may repair it
  (`Primal.FixedInteger.UseStartingPoint`, on by default) ([#261], [#262]).
- Starting points from GAMS ([#190]) and AMPL ([1b054e3e]), the
  `shot_options` environment variable in AMPL mode ([#227]), and the `tan`
  function in GAMS ([#189]).
- A `BoundTightening` callback location, where bounds from other techniques
  can tighten the variable bounds after SHOT's bound tightening
  (`Model.BoundTightening.FeasibilityBased.UseAfterCallback` propagates them)
  ([#247]).
- `setFunctionConvexity()` in C++ and SHOTpy, and the `functionConvexity`
  argument in SHOTpy, give the convexity of a constraint or objective
  function instead of detecting it. The solution report, the OSrL results and
  `getUserSpecifiedConvexityDescription()` tell when global optimality
  depends on such functions or on `Model.Convexity.AssumeConvex` ([#256]).
- In the multi-tree strategy for convex problems, the discrete values of the
  previous MIP solution are given to the MIP solver as a partial start
  (`Dual.MIP.UseDualSolutionStart`), which mainly helps HiGHS and Cbc find
  primal solutions ([#248]).
- Systems of equations without an objective, i.e., GAMS CNS models and OSiL
  files without an objective, are solved by minimizing zero. SHOT stopped
  with an error for CNS models and crashed for such OSiL files ([#312]).
- Exit codes in the SHOT executable ([#207]).
- More information in the output: the SHOT version, problem types and
  subsolvers in the AMPL solve message ([d9db1155]); the number of MIP solver
  threads in the options report, with a warning when Cbc has no thread
  support ([66efbd6d]); a warning when a primal bound passes a global dual
  bound ([#236]); clear errors for problems without variables or objective
  ([5a82942f]); and MPS files of the MIP problems in the debug output
  ([64b10f44]).
- Documentation on the website: command-line usage, compilation,
  configuration, modeling and reformulations, understanding the output,
  callbacks, MIP solver capabilities and debugging; a SHOTpy tutorial; a C++
  and Python API reference; and a settings reference that lists the settings
  of all MIP and NLP solvers and of GAMS, also when SHOT is built without
  them, with the recommended values for nonconvex problems ([06f753cd],
  [#206], [#220], [#240], [#242], [#295], [#299]). The C++ API documents, as
  the Python API, that `Solver::getCurrentDualBound()` is not a valid bound
  for nonconvex problems; `Solver::getGlobalDualBound()` is.
- Contribution guidelines (`CONTRIBUTING.md`) and this changelog ([#240]).

### Changed

- The SHOTpy tutorial is a series of four notebooks in `docs/tutorial`, from
  getting started to solver features, Python workflows and advanced modeling,
  with their data files, written by Joakim Blomqvist. The documentation site
  shows each notebook as a page and offers the folder as a download
  ([#323]).
- Equality constraints and ranges are kept as they are in the original
  problem ([#210]).
- Much faster reading, reformulating and solving of large problems, and
  monomial and signomial terms with the same factors are merged ([#204],
  [#212], [#237]).
- Repeated runs with the same settings give the same results, except when
  limited by time ([#204]).
- Quadratic objectives and constraints are passed to the MIP solver whenever
  it supports them, instead of being reformulated or solved with the NLP or
  multi-tree strategy: convex quadratic objectives also when other
  constraints are nonconvex, nonconvex quadratic objectives and constraints
  with Gurobi, nonconvex QP and MIQP and convex maximization QCQP and MIQCQP
  with CPLEX, and the supported quadratic parts of functions with
  higher-degree terms. Gurobi no longer stops with "Objective Q not PSD"
  when the recommended settings are not used. Problems that are MILPs after
  reformulation are solved directly by the MIP solver, unless a
  `HyperplaneSelection` callback is registered ([#287], [#298], [#299],
  [#301], [#302]).
- Bilinear terms with integer variables:
  `Model.Reformulation.Bilinear.IntegerFormulation.MaxDomain` is 250 instead
  of 100, and also applies to bilinear terms extracted to auxiliary
  variables, e.g., with `Model.Reformulation.Quadratics.ExtractStrategy=2`.
  SHOT tells how many such terms are not discretized, and warns when
  bilinear terms get nonconvex auxiliary constraints although
  `Model.Convexity.AssumeConvex` is true ([#282]). The discretization uses
  linear instead of quadratic memory and time ([#297]).
- Repeated Ipopt NLP solves reuse the initialized solver ([#296]).
- The cutoff is given to Cbc as a solver parameter, as for CPLEX and Gurobi
  ([ec55766b]).
- Dual stagnation is again checked as a termination criterion ([cf408fbd]).
- The MIP start includes the values of the reformulation variables
  ([8c4a2bb8]).
- Improved primal reduction cut heuristic ([#178]).
- NLP rows in the iteration table are numbered by the fixed-integer NLP
  problems solved ([#306], [#317]).
- Settings of a MIP or NLP solver or of GAMS that SHOT is not compiled with
  are accepted instead of giving an error, so that the same options files
  work with all builds; a warning tells that they are ignored if they are
  changed from their defaults ([#242]).
- Updated bundled third-party libraries ([#213]); MC++ is pinned to 5.1.0
  and the optional Uno compatibility target is 2.9.3 ([#304]).
- New repository layout ([#220], [#240]).

### Fixed

- Early stops without a primal solution on nonconvex problems, with "no
  additional dual cuts can be added": the infeasibility repair continues when
  there is no primal solution yet, cuts are added for the deviating
  constraints also when the most deviating ones have already been cut in the
  point (`Dual.HyperplaneCuts.MaxConstraintFactor` is now relative to the
  largest deviation not cut yet), and an integer combination with an
  infeasible fixed-integer NLP problem is excluded with an integer cut
  ([#257], [#312]).
- Integer cuts: with Cbc, an integer cut excludes exactly its own
  combination of values, where it could exclude the wrong one or too few
  ([#312]); for convex problems, an integer cut after a fixed-integer NLP
  problem is only added when its solution is optimal and accepted, so that a
  better solution is not excluded ([#285]); and discrete values are rounded
  instead of truncated when checking whether a combination has been tested
  ([#260]).
- Wrong solutions reported as optimal: candidates from MIP solution pools
  and callbacks are checked against the linear constraints also with
  `Primal.Tolerance.TrustLinearConstraintValues` ([#284]); MIP solutions are
  projected onto the variable bounds before nonlinear functions are
  evaluated ([#272]); and a solution that fulfils
  `Termination.ConstraintTolerance` is reported instead of one that only
  fulfils the looser primal tolerances, if it is within the gap tolerances
  ([#265]).
- Wrong dual bounds from badly scaled dual problems: the cuts of the initial
  polyhedral outer approximation and the lazy cuts of the single-tree
  strategy are scaled by their largest coefficient as the other cuts
  ([#268], [#270]), and huge bounds of auxiliary variables (from 1e15) are
  treated as infinite in the MIP problem ([#286]).
- Wrong results from interval arithmetic and convexity detection: the
  interval bounds of `cos`, `sin` and `tan` for arguments with large bounds
  ([#283]), the convexity of `tan` over a pole, and floating-point
  exponents that GCC could round with the integer `abs`, e.g., treating a
  power 1.5 as linear ([#307]).
- The antiepigraph reformulation gives correct objective values for scaled,
  offset and maximized objectives, and is not used when it is not valid for
  the constraint ([#292], [#293]).
- Dual problems wrongly taken as infeasible or failing: Gurobi, CPLEX and Cbc
  solve them again with more robust numerical settings, and artificial
  bounds are removed before infeasibility is accepted ([#288]); infeasibility
  because of the cutoff gives the cutoff as dual bound ([#263]);
  `Dual.MIP.UpdateObjectiveBounds` tightens the objective bounds in the sense
  of the dual problem, where maximization problems were reported infeasible
  ([#269]); and numerical trouble in the relaxation of a problem with
  discrete variables ends only the relaxation ([#271]).
- The ESH method adds a cut for a violated convex constraint also when the
  root search ends on the boundary ([#255]), and with Gurobi, the interior
  point search finds a point also when Gurobi's presolve reports the minimax
  problem as infeasible or unbounded ([#259]).
- Gurobi: a continuous convex problem with quadratic constraints gets a dual
  bound, numerical trouble is retried with `NumericFocus` 3 ([#271]), and
  SHOT no longer crashes in the single-tree strategy after integer cuts of
  nonbinary variables ([#267]) or reads past empty arrays when adding SOS
  or repairing infeasibility ([#307]).
- CPLEX ([#245], [#280]):
  - The MIP start is used in the multi-tree strategy; it was deleted
    whenever cuts were added.
  - The cutoff constraint keeps the objective constant when the cutoff is
    updated, where it could cut off better solutions.
  - Repairing or removing cuts no longer changes other constraints of
    problems with quadratic constraints.
  - SHOT no longer crashes in the single-tree strategy after integer cuts of
    nonbinary variables.
  - Failed and presolve-infeasible dual problems are solved again with
    numerical emphasis or without presolve instead of stopping SHOT.
- Integer variables in bilinear terms: unbounded ones, or ones with only
  artificial bounds, are no longer discretized when the term is extracted to
  an auxiliary variable, which used up all memory ([#282]), and products are
  not linearized when this would need big-M values of 1e15 or more ([#289]).
- Ipopt solves stop when iteration values become NaN or infinite, which
  could stall the linear solver past the time limit ([#294]).
- A GAMS NLP solver licence failure gives one warning and switches to GAMS
  IPOPT ([#291]).
- Time limits and times: the bound tightening, initial outer approximation
  and primal NLP setup in `setProblem()` stop at the time limit ([#251]);
  Cbc's time limit is wall-clock instead of CPU time summed over threads
  ([#311]); HiGHS's applies to each LP solve, not to all together ([#324]);
  and the time report gives the time spent in the MIP solver for relaxed and
  MIP problems ([46affef9], [a49ecf75]).
- Results: the OSrL file has the values with all significant digits instead
  of six decimals ([4b31c007]); the OSrL results and trace file give the NLP
  solver used for the fixed-integer NLP problems ([#252]); the largest linear
  constraint error of a problem without linear constraints is no longer
  undefined, and cuts for nonconvex constraints are no longer postponed or
  added because of values read outside the primal solution ([#260]); and the
  iteration table labels MIQCQP subproblems correctly ([#295]).
- SHOT no longer crashes when reading several monomial or signomial terms in
  the objective with `Model.Reformulation.ObjectiveFunction.EpigraphStrategy=2`
  and `Model.Reformulation.Constraint.PartitionNonlinearTerms=0` ([#281]).
- Models with only SOS constraints and continuous variables use the discrete
  strategy with Cbc, CPLEX rejects negative semicontinuous and semi-integer
  variables it does not support, and the settings of the fallback for an
  unavailable MIP solver are applied before reformulation ([#299]).
- SHOT builds with `CMAKE_BUILD_TYPE=RelWithDebInfo` ([#307]).
- Many fixes for wrong results, invalid dual bounds, crashes and
  non-termination, mainly on nonconvex problems, found by running the
  MINLPLib and MINLPTests instances with several MIP and NLP solvers
  ([#153], [#171], [#204], [#209], [#211], [#215], [#222], [#231], [#239]).
- Fixes in the GAMS and AMPL interfaces ([#150], [#162], [#181], [#196],
  [#198], [#227], [46404779], [801c7809]) and in the Gurobi, Cbc, HiGHS and
  Ipopt interfaces ([#151], [#155], [#170], [#172], [#218], [#232],
  [15695f16], [7f2b2af7], [bca3b691]).

### Removed

- The unused C++ `IMIPSolver::supportsQuadraticObjective()` and
  `supportsQuadraticConstraints()` methods. Use the backend capability records
  or `getMIPSolverCapabilities()` instead ([#299]).
- The legacy Cplex single-tree callback, deprecated by Cplex, and the setting
  `Subsolver.Cplex.UseGenericCallback`; the generic Cplex callback is always
  used ([#233]).
- The per-event callback API (`E_EventType`), replaced by the generic
  callback ([#206]).
- The unfinished presolve in the MIP solver interfaces, with the settings
  `Dual.MIP.Presolve.Frequency`, `Dual.MIP.Presolve.RemoveRedundantConstraints`,
  `Dual.MIP.Presolve.UpdateObtainedBounds` and
  `Primal.FixedInteger.UsePresolveBounds` ([bf3f7447]).
- The settings `Subsolver.Gurobi.PoolSolutions` (use
  `Dual.MIP.SolutionPool.Capacity`), `Subsolver.Ipopt.MaxIterations` (use
  `Primal.FixedInteger.IterationLimit`) and
  `Subsolver.Rootsearch.ActiveConstraintTolerance` ([#229]), and
  `Dual.HyperplaneCuts.SaveHyperplanePoints` ([#204]).
- The Optimization Services modeling system; reading OSiL files is not
  affected ([#204]).
- The unused C++ enums `E_ObjectiveFunctionType`, `E_ProblemType` and
  `ES_RootsearchConstraintStrategy` ([#238]).

[#150]: https://github.com/coin-or/SHOT/pull/150
[#151]: https://github.com/coin-or/SHOT/pull/151
[#153]: https://github.com/coin-or/SHOT/pull/153
[#155]: https://github.com/coin-or/SHOT/pull/155
[#162]: https://github.com/coin-or/SHOT/pull/162
[#170]: https://github.com/coin-or/SHOT/pull/170
[#171]: https://github.com/coin-or/SHOT/pull/171
[#172]: https://github.com/coin-or/SHOT/pull/172
[#178]: https://github.com/coin-or/SHOT/pull/178
[#181]: https://github.com/coin-or/SHOT/pull/181
[#182]: https://github.com/coin-or/SHOT/pull/182
[#183]: https://github.com/coin-or/SHOT/pull/183
[#185]: https://github.com/coin-or/SHOT/pull/185
[#187]: https://github.com/coin-or/SHOT/pull/187
[#189]: https://github.com/coin-or/SHOT/pull/189
[#190]: https://github.com/coin-or/SHOT/pull/190
[#191]: https://github.com/coin-or/SHOT/pull/191
[#192]: https://github.com/coin-or/SHOT/pull/192
[#194]: https://github.com/coin-or/SHOT/pull/194
[#196]: https://github.com/coin-or/SHOT/pull/196
[#198]: https://github.com/coin-or/SHOT/pull/198
[#200]: https://github.com/coin-or/SHOT/pull/200
[#204]: https://github.com/coin-or/SHOT/pull/204
[#206]: https://github.com/coin-or/SHOT/pull/206
[#207]: https://github.com/coin-or/SHOT/pull/207
[#208]: https://github.com/coin-or/SHOT/pull/208
[#209]: https://github.com/coin-or/SHOT/pull/209
[#210]: https://github.com/coin-or/SHOT/pull/210
[#211]: https://github.com/coin-or/SHOT/pull/211
[#212]: https://github.com/coin-or/SHOT/pull/212
[#213]: https://github.com/coin-or/SHOT/pull/213
[#214]: https://github.com/coin-or/SHOT/pull/214
[#215]: https://github.com/coin-or/SHOT/pull/215
[#216]: https://github.com/coin-or/SHOT/pull/216
[#217]: https://github.com/coin-or/SHOT/pull/217
[#218]: https://github.com/coin-or/SHOT/pull/218
[#220]: https://github.com/coin-or/SHOT/pull/220
[#221]: https://github.com/coin-or/SHOT/pull/221
[#222]: https://github.com/coin-or/SHOT/pull/222
[#224]: https://github.com/coin-or/SHOT/pull/224
[#225]: https://github.com/coin-or/SHOT/pull/225
[#226]: https://github.com/coin-or/SHOT/pull/226
[#227]: https://github.com/coin-or/SHOT/pull/227
[#228]: https://github.com/coin-or/SHOT/pull/228
[#229]: https://github.com/coin-or/SHOT/pull/229
[#231]: https://github.com/coin-or/SHOT/pull/231
[#232]: https://github.com/coin-or/SHOT/pull/232
[#233]: https://github.com/coin-or/SHOT/pull/233
[#234]: https://github.com/coin-or/SHOT/pull/234
[#235]: https://github.com/coin-or/SHOT/pull/235
[#236]: https://github.com/coin-or/SHOT/pull/236
[#237]: https://github.com/coin-or/SHOT/pull/237
[#238]: https://github.com/coin-or/SHOT/pull/238
[#239]: https://github.com/coin-or/SHOT/pull/239
[#240]: https://github.com/coin-or/SHOT/pull/240
[#241]: https://github.com/coin-or/SHOT/pull/241
[#242]: https://github.com/coin-or/SHOT/pull/242
[#245]: https://github.com/coin-or/SHOT/pull/245
[#246]: https://github.com/coin-or/SHOT/pull/246
[#247]: https://github.com/coin-or/SHOT/pull/247
[#248]: https://github.com/coin-or/SHOT/pull/248
[#250]: https://github.com/coin-or/SHOT/pull/250
[#251]: https://github.com/coin-or/SHOT/pull/251
[#252]: https://github.com/coin-or/SHOT/pull/252
[#255]: https://github.com/coin-or/SHOT/pull/255
[#256]: https://github.com/coin-or/SHOT/pull/256
[#257]: https://github.com/coin-or/SHOT/pull/257
[#258]: https://github.com/coin-or/SHOT/pull/258
[#259]: https://github.com/coin-or/SHOT/pull/259
[#260]: https://github.com/coin-or/SHOT/pull/260
[#261]: https://github.com/coin-or/SHOT/pull/261
[#262]: https://github.com/coin-or/SHOT/pull/262
[#263]: https://github.com/coin-or/SHOT/pull/263
[#265]: https://github.com/coin-or/SHOT/pull/265
[#267]: https://github.com/coin-or/SHOT/pull/267
[#268]: https://github.com/coin-or/SHOT/pull/268
[#269]: https://github.com/coin-or/SHOT/pull/269
[#270]: https://github.com/coin-or/SHOT/pull/270
[#271]: https://github.com/coin-or/SHOT/pull/271
[#272]: https://github.com/coin-or/SHOT/pull/272
[#280]: https://github.com/coin-or/SHOT/pull/280
[#281]: https://github.com/coin-or/SHOT/pull/281
[#282]: https://github.com/coin-or/SHOT/pull/282
[#283]: https://github.com/coin-or/SHOT/pull/283
[#284]: https://github.com/coin-or/SHOT/pull/284
[#285]: https://github.com/coin-or/SHOT/pull/285
[#286]: https://github.com/coin-or/SHOT/pull/286
[#287]: https://github.com/coin-or/SHOT/pull/287
[#288]: https://github.com/coin-or/SHOT/pull/288
[#289]: https://github.com/coin-or/SHOT/pull/289
[#291]: https://github.com/coin-or/SHOT/pull/291
[#292]: https://github.com/coin-or/SHOT/pull/292
[#293]: https://github.com/coin-or/SHOT/pull/293
[#294]: https://github.com/coin-or/SHOT/pull/294
[#295]: https://github.com/coin-or/SHOT/pull/295
[#296]: https://github.com/coin-or/SHOT/pull/296
[#297]: https://github.com/coin-or/SHOT/pull/297
[#298]: https://github.com/coin-or/SHOT/pull/298
[#299]: https://github.com/coin-or/SHOT/pull/299
[#301]: https://github.com/coin-or/SHOT/pull/301
[#302]: https://github.com/coin-or/SHOT/pull/302
[#304]: https://github.com/coin-or/SHOT/pull/304
[#306]: https://github.com/coin-or/SHOT/pull/306
[#307]: https://github.com/coin-or/SHOT/pull/307
[#308]: https://github.com/coin-or/SHOT/pull/308
[#311]: https://github.com/coin-or/SHOT/pull/311
[#312]: https://github.com/coin-or/SHOT/pull/312
[#317]: https://github.com/coin-or/SHOT/pull/317
[#318]: https://github.com/coin-or/SHOT/pull/318
[#323]: https://github.com/coin-or/SHOT/pull/323
[#324]: https://github.com/coin-or/SHOT/pull/324
[#325]: https://github.com/coin-or/SHOT/pull/325
[#330]: https://github.com/coin-or/SHOT/pull/330
[#331]: https://github.com/coin-or/SHOT/pull/331
[#332]: https://github.com/coin-or/SHOT/pull/332
[#333]: https://github.com/coin-or/SHOT/pull/333
[#336]: https://github.com/coin-or/SHOT/pull/336
[#337]: https://github.com/coin-or/SHOT/pull/337
[#339]: https://github.com/coin-or/SHOT/pull/339
[#341]: https://github.com/coin-or/SHOT/pull/341
[#342]: https://github.com/coin-or/SHOT/pull/342
[#343]: https://github.com/coin-or/SHOT/pull/343
[#344]: https://github.com/coin-or/SHOT/pull/344
[#345]: https://github.com/coin-or/SHOT/pull/345
[#346]: https://github.com/coin-or/SHOT/pull/346
[#348]: https://github.com/coin-or/SHOT/pull/348
[#349]: https://github.com/coin-or/SHOT/pull/349
[#350]: https://github.com/coin-or/SHOT/pull/350
[#351]: https://github.com/coin-or/SHOT/pull/351
[#352]: https://github.com/coin-or/SHOT/pull/352
[#353]: https://github.com/coin-or/SHOT/pull/353
[#355]: https://github.com/coin-or/SHOT/pull/355
[#356]: https://github.com/coin-or/SHOT/pull/356
[#357]: https://github.com/coin-or/SHOT/pull/357
[#358]: https://github.com/coin-or/SHOT/pull/358
[#359]: https://github.com/coin-or/SHOT/pull/359
[#360]: https://github.com/coin-or/SHOT/pull/360
[#361]: https://github.com/coin-or/SHOT/pull/361
[#362]: https://github.com/coin-or/SHOT/pull/362
[#363]: https://github.com/coin-or/SHOT/pull/363
[#364]: https://github.com/coin-or/SHOT/pull/364
[#365]: https://github.com/coin-or/SHOT/pull/365
[#366]: https://github.com/coin-or/SHOT/pull/366
[#369]: https://github.com/coin-or/SHOT/pull/369
[#370]: https://github.com/coin-or/SHOT/pull/370
[#371]: https://github.com/coin-or/SHOT/pull/371
[#372]: https://github.com/coin-or/SHOT/pull/372
[#373]: https://github.com/coin-or/SHOT/pull/373
[#375]: https://github.com/coin-or/SHOT/pull/375
[#376]: https://github.com/coin-or/SHOT/pull/376
[#377]: https://github.com/coin-or/SHOT/pull/377
[#378]: https://github.com/coin-or/SHOT/pull/378
[#379]: https://github.com/coin-or/SHOT/pull/379
[#380]: https://github.com/coin-or/SHOT/pull/380
[#381]: https://github.com/coin-or/SHOT/pull/381
[#382]: https://github.com/coin-or/SHOT/pull/382
[#383]: https://github.com/coin-or/SHOT/pull/383
[#384]: https://github.com/coin-or/SHOT/pull/384
[#385]: https://github.com/coin-or/SHOT/pull/385
[#386]: https://github.com/coin-or/SHOT/pull/386
[#387]: https://github.com/coin-or/SHOT/pull/387
[#388]: https://github.com/coin-or/SHOT/pull/388
[#389]: https://github.com/coin-or/SHOT/pull/389
[#390]: https://github.com/coin-or/SHOT/pull/390
[#391]: https://github.com/coin-or/SHOT/pull/391
[#392]: https://github.com/coin-or/SHOT/pull/392
[#393]: https://github.com/coin-or/SHOT/pull/393
[#394]: https://github.com/coin-or/SHOT/pull/394
[#395]: https://github.com/coin-or/SHOT/pull/395
[#396]: https://github.com/coin-or/SHOT/pull/396
[#397]: https://github.com/coin-or/SHOT/pull/397
[#398]: https://github.com/coin-or/SHOT/pull/398
[#399]: https://github.com/coin-or/SHOT/pull/399
[#402]: https://github.com/coin-or/SHOT/pull/402
[#403]: https://github.com/coin-or/SHOT/pull/403
[#404]: https://github.com/coin-or/SHOT/pull/404
[#405]: https://github.com/coin-or/SHOT/pull/405
[#406]: https://github.com/coin-or/SHOT/pull/406
[#407]: https://github.com/coin-or/SHOT/pull/407
[#408]: https://github.com/coin-or/SHOT/pull/408
[#409]: https://github.com/coin-or/SHOT/pull/409
[#410]: https://github.com/coin-or/SHOT/pull/410
[#411]: https://github.com/coin-or/SHOT/pull/411
[#412]: https://github.com/coin-or/SHOT/pull/412
[#413]: https://github.com/coin-or/SHOT/pull/413
[#414]: https://github.com/coin-or/SHOT/pull/414
[#417]: https://github.com/coin-or/SHOT/pull/417
[#418]: https://github.com/coin-or/SHOT/pull/418
[#421]: https://github.com/coin-or/SHOT/pull/421
[#422]: https://github.com/coin-or/SHOT/pull/422
[#423]: https://github.com/coin-or/SHOT/pull/423
[#424]: https://github.com/coin-or/SHOT/pull/424
[#425]: https://github.com/coin-or/SHOT/pull/425
[#427]: https://github.com/coin-or/SHOT/pull/427
[#428]: https://github.com/coin-or/SHOT/pull/428
[#429]: https://github.com/coin-or/SHOT/pull/429
[#431]: https://github.com/coin-or/SHOT/pull/431
[#432]: https://github.com/coin-or/SHOT/pull/432
[#438]: https://github.com/coin-or/SHOT/pull/438
[#436]: https://github.com/coin-or/SHOT/pull/436
[#439]: https://github.com/coin-or/SHOT/pull/439
[#440]: https://github.com/coin-or/SHOT/pull/440
[#441]: https://github.com/coin-or/SHOT/pull/441
[#442]: https://github.com/coin-or/SHOT/pull/442
[#443]: https://github.com/coin-or/SHOT/pull/443
[#444]: https://github.com/coin-or/SHOT/pull/444
[#446]: https://github.com/coin-or/SHOT/pull/446
[#447]: https://github.com/coin-or/SHOT/pull/447
[#448]: https://github.com/coin-or/SHOT/pull/448
[#450]: https://github.com/coin-or/SHOT/pull/450
[#451]: https://github.com/coin-or/SHOT/pull/451
[#452]: https://github.com/coin-or/SHOT/pull/452
[#453]: https://github.com/coin-or/SHOT/pull/453
[#455]: https://github.com/coin-or/SHOT/pull/455
[#457]: https://github.com/coin-or/SHOT/pull/457
[#458]: https://github.com/coin-or/SHOT/pull/458
[#459]: https://github.com/coin-or/SHOT/pull/459
[#460]: https://github.com/coin-or/SHOT/pull/460
[#461]: https://github.com/coin-or/SHOT/pull/461
[#463]: https://github.com/coin-or/SHOT/pull/463
[#464]: https://github.com/coin-or/SHOT/pull/464
[#465]: https://github.com/coin-or/SHOT/pull/465
[#466]: https://github.com/coin-or/SHOT/pull/466
[#467]: https://github.com/coin-or/SHOT/pull/467
[#468]: https://github.com/coin-or/SHOT/pull/468
[#469]: https://github.com/coin-or/SHOT/pull/469
[#470]: https://github.com/coin-or/SHOT/pull/470
[#471]: https://github.com/coin-or/SHOT/pull/471
[#472]: https://github.com/coin-or/SHOT/pull/472
[#473]: https://github.com/coin-or/SHOT/pull/473
[#474]: https://github.com/coin-or/SHOT/pull/474
[#475]: https://github.com/coin-or/SHOT/pull/475
[#476]: https://github.com/coin-or/SHOT/pull/476
[#477]: https://github.com/coin-or/SHOT/pull/477
[#479]: https://github.com/coin-or/SHOT/pull/479
[#481]: https://github.com/coin-or/SHOT/pull/481
[#483]: https://github.com/coin-or/SHOT/pull/483
[#484]: https://github.com/coin-or/SHOT/pull/484
[#485]: https://github.com/coin-or/SHOT/pull/485
[#486]: https://github.com/coin-or/SHOT/pull/486
[#488]: https://github.com/coin-or/SHOT/pull/488
[#489]: https://github.com/coin-or/SHOT/pull/489
[#491]: https://github.com/coin-or/SHOT/pull/491
[#493]: https://github.com/coin-or/SHOT/pull/493
[#494]: https://github.com/coin-or/SHOT/pull/494
[#495]: https://github.com/coin-or/SHOT/pull/495
[#496]: https://github.com/coin-or/SHOT/pull/496
[#497]: https://github.com/coin-or/SHOT/pull/497
[#498]: https://github.com/coin-or/SHOT/pull/498
[#499]: https://github.com/coin-or/SHOT/pull/499
[#501]: https://github.com/coin-or/SHOT/pull/501
[#502]: https://github.com/coin-or/SHOT/pull/502  
[#503]: https://github.com/coin-or/SHOT/pull/503
[#505]: https://github.com/coin-or/SHOT/pull/505
[#506]: https://github.com/coin-or/SHOT/pull/506
[#507]: https://github.com/coin-or/SHOT/pull/507
[#508]: https://github.com/coin-or/SHOT/pull/508
[#509]: https://github.com/coin-or/SHOT/pull/509
[#510]: https://github.com/coin-or/SHOT/pull/510
[#511]: https://github.com/coin-or/SHOT/pull/511
[#512]: https://github.com/coin-or/SHOT/pull/512
[#513]: https://github.com/coin-or/SHOT/pull/513
[#514]: https://github.com/coin-or/SHOT/pull/514
[#515]: https://github.com/coin-or/SHOT/pull/515
[#516]: https://github.com/coin-or/SHOT/pull/516
[#517]: https://github.com/coin-or/SHOT/pull/517
[#518]: https://github.com/coin-or/SHOT/pull/518
[#519]: https://github.com/coin-or/SHOT/pull/519
[#520]: https://github.com/coin-or/SHOT/pull/520
[#521]: https://github.com/coin-or/SHOT/pull/521
[#523]: https://github.com/coin-or/SHOT/pull/523
[#524]: https://github.com/coin-or/SHOT/pull/524
[#525]: https://github.com/coin-or/SHOT/pull/525
[#526]: https://github.com/coin-or/SHOT/pull/526
[#528]: https://github.com/coin-or/SHOT/pull/528
[#529]: https://github.com/coin-or/SHOT/pull/529
[#530]: https://github.com/coin-or/SHOT/pull/530
[#531]: https://github.com/coin-or/SHOT/pull/531
[#532]: https://github.com/coin-or/SHOT/pull/532
[#533]: https://github.com/coin-or/SHOT/pull/533
[#534]: https://github.com/coin-or/SHOT/pull/534
[#535]: https://github.com/coin-or/SHOT/pull/535
[#536]: https://github.com/coin-or/SHOT/pull/536
[#537]: https://github.com/coin-or/SHOT/pull/537
[#539]: https://github.com/coin-or/SHOT/pull/539
[#541]: https://github.com/coin-or/SHOT/pull/541
[#542]: https://github.com/coin-or/SHOT/pull/542
[#543]: https://github.com/coin-or/SHOT/pull/543
[#544]: https://github.com/coin-or/SHOT/pull/544
[#545]: https://github.com/coin-or/SHOT/pull/545
[#546]: https://github.com/coin-or/SHOT/pull/546
[06f753cd]: https://github.com/coin-or/SHOT/commit/06f753cd
[15695f16]: https://github.com/coin-or/SHOT/commit/15695f16
[1b054e3e]: https://github.com/coin-or/SHOT/commit/1b054e3e
[46404779]: https://github.com/coin-or/SHOT/commit/46404779
[46affef9]: https://github.com/coin-or/SHOT/commit/46affef9
[4b31c007]: https://github.com/coin-or/SHOT/commit/4b31c007
[4f096597]: https://github.com/coin-or/SHOT/commit/4f096597
[5a82942f]: https://github.com/coin-or/SHOT/commit/5a82942f
[64b10f44]: https://github.com/coin-or/SHOT/commit/64b10f44
[66efbd6d]: https://github.com/coin-or/SHOT/commit/66efbd6d
[7f2b2af7]: https://github.com/coin-or/SHOT/commit/7f2b2af7
[801c7809]: https://github.com/coin-or/SHOT/commit/801c7809
[8c4a2bb8]: https://github.com/coin-or/SHOT/commit/8c4a2bb8
[a49ecf75]: https://github.com/coin-or/SHOT/commit/a49ecf75
[bca3b691]: https://github.com/coin-or/SHOT/commit/bca3b691
[bf3f7447]: https://github.com/coin-or/SHOT/commit/bf3f7447
[cf408fbd]: https://github.com/coin-or/SHOT/commit/cf408fbd
[d9db1155]: https://github.com/coin-or/SHOT/commit/d9db1155
[ec55766b]: https://github.com/coin-or/SHOT/commit/ec55766b
[f4a5daaa]: https://github.com/coin-or/SHOT/commit/f4a5daaa
