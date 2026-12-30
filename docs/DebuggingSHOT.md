# Debugging SHOT

Use this guide to investigate wrong bounds, missing solutions, unexpected
reformulations, and slow convergence using intermediate models and solution
points. For the normal terminal report, start with
[Understanding SHOT output](UnderstandingOutput.md).

For CLI syntax, see [command-line usage](CommandLineUsage.md). For settings,
see [configuration](Configuration.md), the generated
[reference](reference/settings.md), or `./SHOT --docs` for your executable.

## Enabling debug mode

```bash
./SHOT problemfile.osil --debug=<directory>
```

- `--debug` alone enables debug mode but leaves the output path unset, in
  which case SHOT auto-creates a temp directory (`SHOT_debug_<random-hex>`
  under the OS temp dir) and prints it to the console/log as
  `Debug directory: <path>`. Pass `--debug=<directory>` to choose the base
  directory.
- Equivalent settings (settable via an options file passed with `--opt`, or
  inline as `Key=value` arguments): `Output.Debug.Enable=true` and
  `Output.Debug.Path=<directory>`.
- Set `Output.Debug.RotateDirectory=true` to rename an existing debug directory
  to the first free `<directory>.oldN` and create a fresh directory at the
  original path. Rotation moves the entire directory, including any files you
  put there. SHOT refuses to rotate a directory that contains the working
  directory, the problem file, the point file or the log file, and stops with an
  error. By default, SHOT writes directly to the requested directory.
- SHOT copies the original input problem file into the debug directory
  verbatim (e.g. `myproblem.osil`) — that's just a copy for reference, not a
  generated artifact.
- A tight `--timelimit=<seconds>` (or a small problem) keeps the number of
  iteration files manageable when you only need a few iterations to
  reproduce an issue. `Termination.IterationLimit=<n>` (default 200000)
  caps the number of dual/MIP iterations directly and is often more useful
  than a time limit when you want a deterministic, reproducible number of
  debug files regardless of machine speed.
- Full CLI syntax and switches (including which problem file formats a
  given build supports) are documented in
  [docs/CommandLineUsage.md](CommandLineUsage.md).

## Evaluate a point

```bash
./SHOT problem.osil --evaluate-point=point.txt
./SHOT problem.osil --evaluate-point=solution.osrl
```

SHOT reads and reformulates the model, reports the point, and exits before the
main solve. The report is written to the console and the log file at the info
level, with the shortest representation of each value that reads back as the
same number and a missing bound as `inf`. The value, bounds and violation of
each numeric constraint are listed at the debug level, e.g., with
`Output.Console.LogLevel=1`. In a text file, give one `variable_name value` pair per line.
Use double quotes around names containing spaces. In an OSrL file, SHOT reads
the first solution with numeric primal values and matches them by variable name.
Every original variable needs one finite value.

The report gives the objective and lists the violations above the configured
`Primal.Tolerance.*` thresholds in decreasing order, including bounds, integrality, semi-variable
domains and SOS restrictions. The original model is checked against its input
bounds, and violations of its current tightened bounds are reported separately.
The reformulated check computes auxiliary values and reports selector ties.
A variable that presolve has eliminated by substitution keeps its value, since
it is an unused variable of the reformulated problem. If presolve applied dual
reductions, which keep only some optimal
solutions, the report says so: a feasible point can then violate the
reformulated problem, so rerun with `Presolve.DualReductions=0` to check
feasibility only. A successfully evaluated point can be infeasible and still produce
exit status 0. An unreadable or invalid point file produces exit status 2.

With `--debug`, the whole evaluation is also written to `point_evaluation.csv`,
one row for each objective, variable, constraint and other restriction of the
original problem, with both its input and current bounds, and of the
reformulated problem, not only the violations. Filter it by `problem`, `kind`
or `violation` rather than reading the report at the debug level.

## Check a known solution

```bash
./SHOT problem.osil Output.Debug.ReferenceSolution=solution.osrl
./SHOT problem.osil Output.Debug.ReferenceSolution=point.txt Output.Debug.StopOnReferenceViolation=true
```

With a known solution as the reference, SHOT reports the first stage of the
solution process that cuts it off, which otherwise is found by turning
features off one at a time. A solution of SHOT itself is written in this
format with `Output.SolutionPoint.Path=<file>`, or as `solution.txt` in the
debug directory; solve with tight `Primal.Tolerance.*` settings to get a
reference that does not use the tolerances to be better than the optimum. The file is read as for `--evaluate-point`, and
the reference is first evaluated in the original problem with its input
bounds. If it cannot be read, is incomplete or is infeasible beyond the
`Primal.Tolerance.*` tolerances, SHOT says so once and checks nothing else.
Debug mode is not needed. Otherwise these stages are checked:

- `bounds`: each change of a variable bound in the original, presolved and
  reformulated problems (the changes of `bounds_changes.csv`), with the stage,
  technique and cause of the first bound that excludes the reference. The trial
  boxes of probing are not checked, nor are the bounds of optimality-based bound
  tightening with an objective cutoff when the reference is worse than the
  cutoff;
- `presolve`: the constraints of the presolved problem after each presolve
  step that applies edits, and each affine substitution at the reference. A
  constraint that the reference violates after the step, but not before, names
  the step and, for a constraint that an edit changed or added, the edit with
  its reason and reduction class;
- `reformulation`: the reference with the values of the auxiliary variables
  calculated from their definitions, in the reformulated problem with its
  current bounds. A violated constraint names the transformations of the
  auxiliary variables in it, and a violated bound of an auxiliary variable the
  transformation that introduced it, e.g., `square terms partitioning`. Bounds
  are compared relative to the value, as for the bound changes;
- `cuts`: each cut given to the dual MIP solver, also the lazy ones, with its
  name and line in `cuts.csv` and, in debug mode, the first
  `dualiter{N}_problem.lp` with the cut as a row, where it can be evaluated at
  the reference. The cuts of nonconvex constraints are only counted, since
  they can cut off feasible points;
- `dual bound`: each global dual bound, which is not better than the objective
  value of the reference;
- `termination`: a problem reported as infeasible, or a result reported as
  optimal whose primal bound is worse than the reference by more than the
  objective gap.

The first violation of each stage is a warning. A violation of at most 1e-6
above the tolerance is suspicious, since a reference from another solver has
errors of its own, and is only shown at the info level. So is a violation by a
presolve edit whose reduction class only keeps some optimal solutions
(`all optima` or `one optimum`, e.g., a dual reduction or a fixing that keeps
one optimum), since it can exclude a feasible reference that is not the
optimum SHOT keeps, and every violation after such an edit has excluded the
reference, since the bounds and constraints that follow can depend on it. An
edit that keeps every feasible point (`equivalent`) that excludes a reference
no such edit has excluded is a violation, also in a problem with dual
reductions. With `Output.Debug.ReferenceSolutionIsOptimal=true`, the reference
is an optimal solution, so that an `all optima` edit that excludes it is a
violation too, while `one optimum` and `cutoff` edits stay suspicious. When
SHOT terminates, a primal bound better than the reference by more than the
objective gap shows that the reference is not optimal: SHOT warns that the
violations of the `all optima` edits may be correct. With
`Output.Debug.StopOnReferenceViolation=true`, the first
violation that is not suspicious stops SHOT with an error that names the stage
and the reason, e.g., for the test runner or `git bisect`. A variable that
presolve has substituted keeps its value in the reference, so the
reformulated problem, the cuts and the dual bound are also checked after
substitutions. The checks of
each stage are in `reference_solution` in the run record. In debug mode,
`reference_evaluation.csv` has the reference as `point_evaluation.csv` has an
evaluated point: every objective, variable, constraint and violated
restriction of the original problem with its input bounds, the variables with
the bounds after presolve (`current bounds`), and the reformulated problem
with the auxiliary variables, or an `inconclusive` line with the reason. For an
infeasible reference, it has the original problem only.

## Make the console output verbose while debugging

SHOT's console/log output is itself a primary debugging tool, complementary
to the debug directory — it shows what the solver is doing iteration by
iteration without needing to open individual files. When debugging, it's
usually worth turning up verbosity on top of `--debug`:

- `Output.Console.Iteration.Detail=0` — always set this to `0` (`Full`) when
  debugging. The default (`1`, "on objective gap update") prints bound
  updates, selected exceptional events, and periodic progress after more than
  100 suppressed calls or two seconds. It can hide intervening iterations.
  `0` prints all progress rows to both console and file log. The rows hidden
  by the other values are written as debug messages, so a console or file log
  level of Debug or Trace also shows all of them.
- `Output.Console.DualSolver.Show=true` — also prints the underlying MIP
  solver's own output (its log lines, e.g. B&C node counts/gaps) inline in
  the console, not just SHOT's summary line. Useful when the MIP solver
  itself is slow or behaving unexpectedly. (Setting this to `true`
  automatically forces `Output.Console.Iteration.Detail` to `Full` as well,
  since SHOT does this internally.) There's an analogous
  `Output.Console.PrimalSolver.Show=true` for showing the primal/NLP
  solver's own output.
- `Output.Console.LogLevel` / `Output.File.LogLevel` — control how much is
  logged to the console vs. the `SHOT.log` file, independently. Values (use
  the integer on the command line): `0`/Trace, `1`/Debug, `2`/Info
  (default), `3`/Warning, `4`/Error, `5`/Critical, `6`/Off. Lower
  numbers are more verbose. Set `Output.Console.LogLevel=0` (or `=1`) to
  see SHOT's internal trace/debug log messages (e.g.
  `env->output->outputDebug(...)` calls throughout the source, such as
  "Using single-tree solution strategy.") in addition to the normal
  iteration output. Since the log file is separate from the console, you
  can keep the console at a normal level and set only
  `Output.File.LogLevel=1` to get a detailed trace in `SHOT.log` without
  flooding the terminal. Set `Output.Debug.FlushLog=true` to flush after every
  log message while diagnosing a crash inside a phase.

Example for a maximally verbose debugging run:

```bash
./SHOT problemfile --debug=<directory> \
  Output.Console.Iteration.Detail=0 \
  Output.Console.DualSolver.Show=true \
  Output.Console.LogLevel=1 \
  Termination.IterationLimit=50
```

## Solution strategies

SHOT picks one of a small number of **solution strategies** — each a
different sequence of tasks — based on the (reformulated) problem's
detected type and settings. This matters for debugging because it
determines which debug files you should expect to see at all:

- **Direct MILP strategy** — used for complete MILP models, including linear
  reformulations of nonlinear models. Solves the model directly with the
  selected MIP backend, without an initial LP relaxation or SHOT's single-tree
  callbacks. A registered `HyperplaneSelection` callback instead selects the
  tree strategy so that user cuts can be added.
- **MIQCQP strategy** — used for convex QP/MIQP/QCQP/MIQCQP problems supported by CPLEX or Gurobi
  and for nonconvex QP/MIQP problems with CPLEX when quadratic objectives
  are enabled. Nonconvex quadratic problems also use this strategy with
  Gurobi when
  `Model.Reformulation.Quadratics.Strategy=3` (recommended for nonconvex
  problems with Gurobi). The reformulated model must still contain quadratic
  terms and have no general nonlinear terms.
  Solves directly via the MIP solver plus primal heuristics; no
  outer-approximation cutting-plane loop, so no `dualiter{N}_mostdev.txt`-
  style constraint-deviation files (there's nothing nonlinear to cut
  against).
- **NLP strategy** — used for convex, purely continuous (non-discrete) LP/NLP
  problems. Solves continuous dual problems and can use NLP primal heuristics;
  inspect the dual problem files and any NLP solve output/log.
- **Multi-tree strategy** — the classical SHOT algorithm for general convex
  MINLP models and MILPs with user cut callbacks: repeatedly solves a MIP
  relaxation, potentially stopping at a solution limit, adds
  supporting-hyperplane/ECP cuts, and resolves. This generates the full
  `dualiter{N}_*` sequence described below.
- **Single-tree strategy** — solves one branch-and-cut MIP tree, adding
  cuts via callbacks during the search rather than resolving from scratch
  each iteration (requires solver callback support — currently only CPLEX
  and Gurobi; Cbc, HiGHS and SCIP are always forced to multi-tree, regardless of
  `Dual.TreeStrategy`). Selected via the `Dual.TreeStrategy` setting
  (`0`=multi-tree, `1`=single-tree) when the problem is discrete and
  convex; still produces `dualiter{N}_*` files, but "iteration" here
  corresponds to callback invocations within the single tree rather than
  separate resolves.

The **Options** section reports the selected dual strategy at normal Info
verbosity. Check it first if the debug directory does not contain the files
you expected. Debug logging adds details about strategy selection.

## Iteration numbering

Debug filenames use dual-iteration and primal-search counters. These need not
match the number of printed rows or accepted primal solutions. For the terminal
row counters and original/reformulated constraint indices, see
[the output guide](UnderstandingOutput.md#main-iteration-columns).

## Read the run record first

`summary.json` in the debug directory tells how SHOT was run and how far each
run came. SHOT writes it when the debug directory is set up and rewrites it
after reading, presolve, reformulation, at the start of the solve and when a
run ends. It replaces the file in one step, so the file is never partly
written. With `Output.RunRecord.Path=<file>`, SHOT also writes the record to
that file, and does so without debug mode too, e.g., for benchmarks; the
sections of the logs that only debug mode keeps (`cuts`, `nlp_calls`,
`primal_candidates`, `bound_changes`, `iteration_rows`, `mip_solution_check`)
and `debug` are then `null`.

- `process`: interface (`command line`, `AMPL (ASL)`, `Python`, `C++ API`,
  `SHOT NLP solver`), command line, working directory, process id, start time
  and the options files read.
- `build`: version, git hash at configure time and at build time, build type,
  compiler, operating system, architecture and the compiled backends. The hash
  at configure time is the one in the console output; after later commits
  without a new configure, only the hash at build time is that of the built
  sources. Each backend has its version, `null` when it is not known (GAMS,
  whose version depends on the GAMS system, and AMPL, whose reader is part of
  SHOT). Ipopt also lists the linear solvers linked into it and those it can
  load from a library at runtime, such as HSL; whether that library is found
  shows only when Ipopt uses the solver. Both lists are `null` before Ipopt
  3.14.
- `environment`: `OPENBLAS_NUM_THREADS`, `OMP_NUM_THREADS`, `MKL_NUM_THREADS`,
  the number of hardware threads and `Dual.MIP.NumberOfThreads`.
- `runs`: one entry per run. A run starts when a problem is set, and again when
  a solved problem is solved once more. Each run has:
  - `state`: `running`, `finished`, `failed`, `exception` or `superseded` (a
    new problem was set before the run ended), `phase` (`starting`,
    `problem read`, `presolved`, `reformulated`, `problem set`, `solving`) and
    the start and end times;
  - `termination` and `exception` texts;
  - `bounds`: the final primal, global dual and current dual bounds (null when
    missing), the primal-dual integral with the average gap and the time it is
    over, whether the integral is reliable (neither a primal bound nor the
    reference of the primal bound passed the global dual bound), the references
    of the primal and dual bounds with the primal and dual integrals and their
    average gaps (null without a reference), the number of bound changes in
    `bounds.csv`, the time of the
    first primal bound and the number of changes of the primal bound by the
    source of the solution. A run that has not ended has the bounds so far;
  - `result`: the termination reason (`NotTerminated` while the run goes on)
    and the model status (`null` until then), whether the dual bound is
    global, the absolute and relative gaps with their tolerances, the largest
    constraint error of the incumbent with `Termination.ConstraintTolerance`,
    the time and iteration limits, and the counts of the solution process: the
    iterations, the primal solutions found and in the pool, the dual problems
    of each type, the fixed-integer NLP problems, in total and for each
    problem they were created from (`fixed_nlp_sources`, with the numbers of
    NLP problems, those with a solution, new primal solutions and improvements of
    the primal bound, and the time in the NLP solver), the explored and open nodes,
    the hyperplanes from convex and nonconvex constraints and the integer cuts,
    the repairs, cut resets and reduction cuts, the iterations and time of the
    last bound updates and the stagnation counters, and the exhaustive search of
    the discrete combinations, if it was run;
  - `problem`: file, size, 64-bit FNV-1a hash of the file, name, and the type,
    convexity and size of the original and reformulated problems;
  - `solvers`: the MIP solver with its version and the NLP solver used;
  - `settings`: every setting that is not at its default, with its value,
    default and `source` (`recommended`, `options file`, `command line`, `API`,
    `SHOT` or `compatibility`). When several sources set it, `sources` lists
    the value from each, e.g., a recommended value overridden on the command
    line;
  - `messages`: the numbers of warnings and errors, with the first five of each,
    and the warnings of the solution report (`reported_warnings`);
  - `presolve`: for the original and the reformulated problem, whether
    presolve was performed, its outcome, rounds, totals of the reductions,
    objective bounds and time, the first bound contradiction
    (`first_contradiction`, with its technique, constraint, variable, bounds
    and reason), and each step with its round, counts, stop reason and time,
    as in the presolve table of the console;
  - `reformulation`: the number of transformations of each kind, as in the
    solution report;
  - `iteration_rows`: the rows of `iterations.csv` in the run, the hidden ones
    and the number of each kind;
  - `mip_solution_check`: the result of [the check of the MIP
    solutions](#check-the-mip-solutions);
  - `nlp_calls`: the fixed-integer NLP calls of the run (see
    `primalnlp_summary.csv`): their number, the retries, the accepted
    solutions, the number of calls with each status, the total time and
    iterations, and the slowest call;
  - `primal_candidates`: the primal solution candidates of the run (see
    `primal_candidates.csv`): their number, the accepted ones, those
    projected onto the bounds and those rounded, the number with each
    outcome, and the candidates and accepted ones from each source;
  - `bound_changes`: the variable bound changes of the run (see
    `bounds_changes.csv`): their number, the temporary ones that were only
    counted, and the number of each kind, in each problem and from each
    technique (the stage outside a task);
  - `cuts`: the cuts of the run (see `cuts.csv`): their number, the lazy
    ones, the generating points written, the number of each kind and with
    each status, and the cut with the largest ratio of the largest to the
    smallest absolute coefficient;
  - `reference_solution`: the checks of `Output.Debug.ReferenceSolution` (see
    [Check a known solution](#check-a-known-solution)): the file, its status
    (`valid`, `invalid` or `unreadable`) and objective value, whether it is
    given as optimal (`optimal`) and why the primal bound shows that it is not
    (`optimality_disproof`), whether it was lifted to the reformulated
    problem, the error if a violation stopped SHOT, and for each stage the
    checks, the violations, the suspicious violations, the skipped checks, the
    largest violation, the first one, and the reduction class of the presolve
    edit behind it (`first_violation_class`, e.g., `equivalent`; for a
    violation that no single edit of a presolve step made, the weakest class
    of the step's edits); `null` without a reference;
  - `timers`: the time of every timer of the solution report, in seconds;
  - `debug`: the directory, the archive after rotation and whether `phases.log`
    and `Output.Debug.FlushLog` are active.

To find where two runs diverge, e.g., on two branches or with two settings,
compare their debug directories:

```bash
python3 scripts/compare_runs.py <first directory> <second directory>
```

It lists the differences between the last runs in `summary.json` and the
first differing row of each CSV file both directories have, in the order of
the solution process: `bounds_changes.csv`, `iterations.csv`, `cuts.csv`,
`primal_candidates.csv`, `primalnlp_summary.csv` and `bounds.csv`. Times, the
`printed` column of `iterations.csv` (which depends on the time since the last
printed row) and the parts of the run record that describe how SHOT was run
(settings, solvers, messages, start and end times, files) are left out, so the
first difference shown is one of solver behavior. `--include-times` and
`--include-record` compare them too, `--run N` compares run `N` of both
directories, `--tolerance` compares numbers with a relative tolerance and
`--all` lists all differences of `summary.json`. The exit status is 0 if the
runs agree and 1 if they differ. Use `Dual.MIP.NumberOfThreads=1`, and avoid
time limits and the time frequency of the fixed-integer NLP calls
(`Primal.FixedInteger.Frequency.Time`), which make runs differ by their speed.

A run whose state is still `running` after SHOT has stopped ended in a crash
or a hang; the last line of `phases.log` shows where. A file older than the
run's `started` time is from an earlier run in a reused directory. At most the
last 100 ended runs are kept. The host name, the user name and other
environment variables are not written.

## Check the MIP solutions

In debug mode, SHOT keeps its own copy of the MIP that it gives the MIP
solver: the variables with their types and bounds, the objective, the rows,
the SOS constraints and the integer cuts, with every later change, such as
cuts, bound changes, the cutoff and the rows relaxed by the infeasibility
repair. After each solve of the dual problem in an iteration, every solution
the MIP solver returns is checked against this copy and not against the
solver's own model, so that errors in passing the model to the solver are
found as well:

- the bounds, and for semicontinuous and semi-integer variables whether they
  are zero or within their bounds, with `Primal.Tolerance.LinearConstraint`;
- the integrality of the discrete variables, with `Primal.Tolerance.Integer`,
  unless the discrete variables are relaxed;
- the rows, with `Primal.Tolerance.LinearConstraint`, at the point projected
  onto the bounds, as SHOT uses it. A violation is relative to the bound if
  the bound is larger than one in magnitude;
- the SOS constraints, and whether the point has the values an integer cut
  excludes, unless the infeasibility repair has relaxed the cut;
- the objective value reported by the solver against the objective at the
  point, with `Dual.MIP.OptimalityTolerance` relative to the objective.

A solution with violations gives a warning that names the solution, the
iteration, the violated rows, bounds and variables with the largest
violations, and the two objective values; after ten warnings, the others are
written at Debug level. Each check also writes one line at Debug level with
the largest violations, also those within the tolerances. A solver may return
only the values of the problem's variables, such as HiGHS in its callback:
rows, SOS constraints and objectives with other variables are then not
checked, and the line gives their numbers. The run record has the number of
checked solutions, the number with violations, the largest violations and the
first five warnings.

The check covers the dual problems of the iterations, not the problems of the
interior point search, the convex bounding and OBBT, which are solved through
their own paths.

## Debug file reference

When SHOT reuses a debug directory, files from earlier runs can remain if the
current run does not write them. Compare their times with `started` in
`summary.json`, or enable directory rotation for a fresh set of debug files.

Every LP model dump listed below also has an MPS counterpart with the same
basename (for example, `dualiter0_problem.lp` and `dualiter0_problem.mps`).
This applies to Cbc, CPLEX, Gurobi, HiGHS, and SCIP, including interior-point,
convex-bounding, and infeasibility-repair models. Cbc may append `.gz` to
its MPS files when its COIN-OR libraries support compression.

### Whole-problem dumps (written once per run)

| File | Contents | Use it to check |
|---|---|---|
| `<inputname>.osil`/`.gms`/`.nl` | Verbatim copy of the input file | You're debugging the run you think you are |
| `originalproblem.txt` | SHOT's parsed view of the **original** problem: objective, constraints (each tagged with detected curvature, e.g. `[L-convex]`, `[Q-convex]`, `[NL-convex]`), then variables with type/bounds. Below each quadratic or nonlinear constraint and the objective function, a `convexity:` line gives the reason for the tag: the convexity of each part of the function (quadratic, monomial and signomial terms, nonlinear expression) with the check that decided it, e.g., the extreme eigenvalues of the quadratic terms, the rule at the root of a convex expression (`exponential of a linear argument`, or a recognized form such as `perspective` or `Euclidean norm`), or, for a nonconvex or unknown expression, the subexpression where the detection stopped with the convexities and bounds of its children. A constraint whose function is convex but that has a lower bound says so, and a convexity specified with `setFunctionConvexity()` or `Model.Convexity.AssumeConvex` is named | Whether SHOT parsed/classified the model as you intended, and why a function you expect to be convex is not detected as convex |
| `presolvedproblem.txt` | The problem **after** presolve, in the format of `originalproblem.txt` with the same `convexity:` lines. A variable that presolve has eliminated by substitution is still listed, but no constraint or the objective uses it. With every presolve technique off, it is the same as `originalproblem.txt` | Which bounds, constraints and coefficients presolve changed, and whether a function has another convexity after presolve: compare against `originalproblem.txt` |
| `reformulatedproblem.txt` | The problem **after** reformulation (convexification of bilinear/signomial terms, epigraph splitting, auxiliary variables like `s_sq_q_evd_*`), with the same `convexity:` lines | What SHOT is actually solving as the dual problem — compare against `originalproblem.txt` when reformulation looks wrong |
| `presolvedproblem.osil` / `reformulatedproblem.osil` | The problem after presolve and the reformulated problem after its own presolve, i.e., the problems SHOT solves, as OSiL files that SHOT and, e.g., SCIP read. The names of the variables and constraints are kept, and the reformulated problem has its auxiliary variables. A maximized objective function is minimized with the opposite sign in the reformulated problem, so its optimal value has the opposite sign. A problem with a construct OSiL cannot express, e.g., a coefficient that is not finite, is not written, and a warning names the construct | Whether presolve or a reformulation kept the optimum: solve the files with SHOT or another solver and compare the optimal values with that of the input file |
| `sparsitypattern_jacobian.txt` / `_ref.txt` | Per-constraint list of variables in its gradient (non-`_ref` = original, `_ref` = reformulated) | Whether a variable you expect in a constraint is actually there |
| `sparsitypattern_jacobian_objective.txt` / `_ref.txt` | Objective gradient variables | Which variables SHOT includes in the objective gradient |
| `sparsitypattern_hessianoflagrangian.txt` / `_ref.txt` | Variable-pairs present in the Lagrangian Hessian | Second-order structure / convexity investigations |
| `summary.json` | The run record: interface, build, environment, and for each run its state, phase, times, bounds with the primal-dual integral, result with the termination values and counts, problem, solvers, non-default settings with their sources, messages, presolve and reformulation summaries, the summaries of the other files, and the timers | How SHOT was run and how far it came; see [the run record](#read-the-run-record-first) |
| `phases.log` | Model preparation, presolve rounds, reformulation and task entries, flushed after each line. Each line starts with the local time (as in `summary.json`) and the seconds since the log was opened, and the phase starts at the same column on every line | The last phase SHOT entered before a crash or hang, how long each phase took, and how long SHOT has been in the last one (compare with the file's modification time) |
| `usedsettings.opt` | Every effective setting for this run, in `.opt` format | The run actually used the settings you think it did (defaults + overrides all resolved) |
| `iterations.csv` | One line per row of the iteration table, also the rows that the console hides at `Output.Console.Iteration.Detail` and those of the interior point search, flushed after each: `run`, `row` (from one in each run), SHOT `iteration`, `number` (the first column of the console, e.g., the number of the NLP problem for its rows), `type` (e.g., `MILP-O`, `NLP`), `kind` (`dual solution`, `dual callback`, `dual integer fixed`, `dual repair`, `dual reduction cut`, `primal NLP`, `bound tightening` or `interior point`), whether it was `printed` in the console, `time`, `cuts_added` and `cuts_total` (the relaxed constraints of a repair, the tightened variables of bound tightening), `dual_bound`, `primal_bound` (the cutoff of a reduction cut), `absolute_gap`, `relative_gap`, whether the dual bound is `global`, the `objective` of the solution of the iteration with its `max_constraint` and `max_constraint_error`, the `explored_nodes` and `open_nodes`, and `nonconvex_cuts`, the number of cuts of nonconvex constraints in the dual problem after the row, which the infeasibility repair can remove (empty in the single-tree strategy and for the interior point search). Values are exact, a missing bound is `inf` or `-inf`, and values that do not apply are empty; the interior point search gives the values of its minimax problem | The whole iteration table without rerunning at a higher detail, and the first iteration where two runs differ (`scripts/compare_runs.py`) |
| `bounds.csv` | The primal, global dual and current dual bound at each time one of them changed, with the iteration, the primal-dual gap from then on, the primal-dual integral up to then and, where the primal bound changed, the source of the solution (e.g., `NLPFixedIntegers`, or `AccurateIncumbent` when an incumbent that does not fulfil the constraints to `Termination.ConstraintTolerance` is replaced at the end by an earlier solution that does), and the gaps to the references of the primal and dual bounds from then on with their integrals up to then (empty without a reference, see `Output.BoundHistory.ReferencePrimalBound`); the last row is at the end of the solution process. Also written to `Output.BoundHistory.Path` without debug mode | Where the bounds stalled, or went back, e.g., when a repair made the dual bound non-global; which part of SHOT found the solutions that improved the primal bound |
| `solution.txt` | The primal solution at the end, as a point file: comment lines with the problem, the objective value and the termination, then one `variable_name value` line per variable of the original problem (only a comment if there is no primal solution). Also written to `Output.SolutionPoint.Path` without debug mode | Evaluate the solution with `--evaluate-point`, or use it as `Output.Debug.ReferenceSolution` in a later run, e.g., to find which change cuts off the solution of an earlier version |
| `bounds_changes.csv` | One line per change of a **variable** bound in the original, presolved or reformulated problem, flushed after each: `run`, `change` (from one in each run), `problem`, `stage` (`setup`, `presolve` or `solve`), `round` (the last OBBT or presolve round started), `technique` (the task that made it, e.g., `FBBT`, `OBBT`, `OBBTFBBT`, `Probing`, `Monotonicity`, `PerformIncumbentOBBT`; empty outside a task), `variable`, `old_lb`, `old_ub`, `new_lb`, `new_ub` (exact values), `kind` and `cause`. The kind is `tightened` by bound tightening, `contradiction` for a bound that would empty the domain and was not applied (as new bounds), `set` through the problem, which can also loosen a bound, or `copied` from another problem. The cause is the constraint for feasibility-based bound tightening, the side of the relaxation for OBBT, the reason and reduction class of a presolve edit, and the source problem of a copy. Changes below 1e-9 relative to the bound are left out, and the bounds that probing sets in its trial boxes are only counted. Building a problem, e.g., reading it or reformulating it, is not a change | Which technique, constraint or presolve edit gave a variable a wrong bound, and whether a bound only holds for some optimal solutions (`one optimum`, `all optima`, `cutoff`) |
| `point_evaluation.csv` | Written with `--evaluate-point`: one line per item of the evaluated point, with the columns `problem` (`original` or `reformulated`), `kind` (`objective`, `variable`, `current bounds` for the variables of the original problem with its tightened bounds, `integrality`, `constraint`, and, only if violated, `semivariable domain`, `SOS1` or `SOS2` with the number of the set as name; `inconclusive` when the point cannot be lifted to the reformulated problem, with the reason as name), `name`, `value`, `lower`, `upper` (exact values, `inf` for a missing bound, empty if not applicable) and `violation` (zero if satisfied, not scaled by the tolerances) | The value of every constraint and variable at a known solution, e.g., sorted by violation, and which bounds tightened during presolve exclude it |
| `reference_evaluation.csv` | Written with `Output.Debug.ReferenceSolution`, with the columns of `point_evaluation.csv`: the reference in the original problem with its input bounds and, if it is feasible, the variables with the bounds after presolve and the reformulated problem | The value of every constraint and auxiliary variable at the reference, e.g., to evaluate a cut that cuts it off, and which bound after presolve excludes it |
| `cuts.csv` + `cutpoints/{N}.txt` | One line per cut given to the dual MIP solver, or one that could not be given to it, flushed after each: `run`, `cut` (from one in each run), SHOT `iteration`, `task` (e.g., `AddHPs`, or `SolveIter` for a lazy cut of the single-tree strategy), `name` (the row in `dualiter{N}_problem.lp`, or the lazy constraint in `lazycuts.txt` with Gurobi; empty for the lazy cuts of Cplex and for integer cuts), `kind` (`hyperplane`, `objective hyperplane`, `perspective cut`, `objective perspective cut`, `external` or `integer cut`), `source` (e.g., `LP relaxed root search`, `MIP optimal solution point`, `fixed integer NLP solution`), whether it is `lazy`, the `constraint` of a hyperplane and its `constraint_value` (the normalized value, about zero for a supporting hyperplane, positive for a cutting plane and zero or slightly negative for a nearly active constraint in a fixed-integer NLP solution) at the generating `point`, the number of `terms`, the smallest and largest absolute coefficient (`min_coefficient`, `max_coefficient`) and the `rhs` of the cut as given to the solver, i.e., after scaling, whether it is `global` (valid for the whole problem, which a cut of a nonconvex constraint is not) and the `status`: `added`, `rejected by the solver`, `not finite` (a NaN or infinite coefficient, shown in the line), `no terms` or, for an integer cut, `not created` (e.g., for nonbinary variables in single-tree). The generating point is written once to `cutpoints/{N}.txt`, with a variable name and value per line, and cuts from the same point have the same number; the point of an integer cut has only its discrete variables. The cuts that convex bounding copies to its own MIP problem are not written | Which cut cut off a known solution (evaluate the cuts named in the LP file at it), from which point and constraint a cut came, where the coefficients of the cuts grow large, and which cuts the solver did not take |

### Dual (MIP / outer-approximation) iterations — one set per iteration `N`

| File | Contents | Use it to check |
|---|---|---|
| `dualiter{N}_problem.lp` | The polyhedral MIP relaxation solved at iteration N, in LP format | What cuts/constraints the MIP solver actually saw |
| `dualiter{N}_mipstart.txt` / `_mipstart_dual.txt` | Warm-start point given to the MIP solver (`varname\tvalue` lines) | Whether a bad warm start is causing solver trouble |
| `dualiter{N}_solpt_{k}.txt` | The k-th solution in the MIP solution pool at iteration N | Alternative solutions the MIP considered |
| `dualiter{N}_solinfo_{k}.txt` | Two lines: objective value and max constraint deviation `[index]: value` for pool solution k | Quickly compare pool solutions without re-parsing full points |
| `dualiter{N}_mostdev.txt` | Single line: the most-violated nonlinear constraint at this iteration's solution, `[index]: value` | **The single most useful file for slow/stalled convergence** — read it across increasing N; a constraint index that never stops appearing is where SHOT is struggling to cut off the relaxation |

Example `dualiter5_mostdev.txt`:
```bash
most dev. constraint ([index]: value)	[40]: 3.469446951953614e-18
```
(here the deviation is ~0, i.e. essentially converged at this constraint).

### Interior-point search (runs once, before the main loop, to seed ESH)

| File | Contents | Use it to check |
|---|---|---|
| `minimax{i}.lp` | LP subproblem at inner iteration i of the interior-point cutting-plane/minimax search | Interior-point search not converging |
| `minimax{i}_solpt.txt` | Solution point of that LP | Where the search is heading |
| `interiorpoint_notused_{i}.txt` | A candidate interior point that was **rejected** (max nonlinear deviation ≥ 0, i.e. not strictly interior) | Why SHOT couldn't find a valid interior point (common cause of a stuck/failed run on nonconvex or numerically hard feasible regions) |
| `interiorpoint_{i}.txt` | An **accepted** interior point (only appears if one was found) | The point used to seed ESH supporting-hyperplane cuts |

### Primal (feasible-solution) search

| File | Contents | Use it to check |
|---|---|---|
| `primalnlp{N}_warmstart_{k}.txt` | Continuous warm-start point (`varname\tvalue`) given to the fixed-integer NLP solve, candidate k, triggered around dual iteration N | What starting point the NLP heuristic was given |
| `primalnlp_summary.csv` | One line per fixed-integer NLP solve, flushed after each: `run`, `call`, SHOT `iteration`, `candidate` of `candidates` in the iteration, `source` of the candidate (e.g., `SOLPT`, `NEWDB`, `START`, `FINAL`), `problem` (original, reformulated or presolved), `solver`, `start` (`candidate` when the continuous variables start from the candidate, `discrete` when only the fixed variables have a starting point, `feasibility subproblem` when it starts from the solution of the feasibility subproblem, see `Primal.FixedInteger.FeasibilitySubproblem.Use`, `solution` when a solution that violates a linear constraint with the integer values of the fixed variables is solved again without the relaxed bounds of the NLP solver), `fixed_variables` and `fixed_values_hash` (equal for the same fixed values), `status`, `objective`, `max_violation` with its constraint, `iterations` of the NLP solver, `time` (s), `retry_of` (the call that a retry repeats), whether the solution was `accepted` as a primal solution and its `primal_candidate` in `primal_candidates.csv`. Unknown values are empty; GAMS gives no iteration count. The calls of all runs written to the directory are in the file | Which NLP calls failed or were slow, which retries were made, whether the same integer combination was solved again, and why a candidate gave no primal solution |
| `primal_candidates.csv` | One line per point given to the primal solver, flushed after each: `run`, `candidate` (from one in each run), SHOT `iteration`, `source` (e.g., `line search`, `NLP fixed`, `MIP solution pool`, `MIP callback`, `external`), the `objective` value at the checked point, whether it was `accepted`, the `outcome` with its `detail`, whether it was `projected` onto the variable bounds or `rounded` to integers, the `max_integer_error` before rounding and the `solution_file` of a saved solution. A rejected candidate has the outcome `rejected by callback`, `integers not snappable` (a line-search point whose constraints are violated with the discrete variables at the integers within the tolerance), `special ordered sets violated`, `objective not finite`, or `linear`, `quadratic` or `nonlinear constraint violated`, with the most violated constraint, its violation and the tolerance as detail. An accepted one is a `new incumbent`, a `more accurate incumbent` (same objective value, smaller constraint error), `added to pool`, `pool full` (not better than the solutions in the full pool, see `Output.SaveNumberOfSolutions`) or a `duplicate`, with the earlier incumbent's objective value as detail. Points outside the bounds are projected onto them rather than rejected | Why a point, e.g., an optimal NLP solution, gave no primal solution, and from which source the solutions come |
| `primal_solpt{N}.txt` | The N-th primal-feasible solution SHOT found overall (source, iteration found, objective value, largest constraint errors, then the full solution point) | Tracing where/how each improving feasible solution was found |

### Conditional / backend-specific files (not always present)

These exist in the source but only fire for specific solver backends or
algorithm branches, so don't be surprised if they're missing from a given
run:

- `minimax{i}_lsearchsolpt.txt` — minimax line-search point.
- `dualiter{N}_unbounded.lp` — unbounded relaxation saved by Cbc.
- `lp0.lp` — full MIP rebuild when the multi-tree strategy reinitializes.
- `dualiter{N}_infeasrelaxweights.txt`, `_infeasrelax.lp`, `_repaired.lp` —
  MIP-solver-backend-specific infeasibility-repair diagnostics; not every
  MIP solver backend implements this.
- `convexbounding_problem{N}.lp` — convex-only bounding MIP for nonconvex
  problems.
- `interiorpointnlp{i}.txt`, `interiorpoint_provided{i}.txt`,
  `interiorpoint_provided_notused_{i}.txt` — variants of the interior-point
  search, including user/callback-provided candidates.
- `primalnlp{N}_{k}.txt` + matching `.osrl` — the fixed-integer NLP
  subproblem itself and its solver options (only written by NLP backends
  that support dumping their problem).
- `lazycuts.txt` and `singletree_problem_with_lazycuts.lp` — single-tree
  strategy with Gurobi only. The cuts added as lazy constraints in the
  callback are not part of `dualiter{N}_problem.lp`; `lazycuts.txt` lists each
  one in LP syntax as it is added (`LAZY{i}_HP` hyperplanes, `_IC` integer
  cuts, `_DB` external dual bounds), and after the tree search the model is
  written once more with all of them as ordinary constraints. Solving that
  file with `gurobi_cl` shows whether the cuts themselves cut off a known
  solution, or whether a wrong bound only arises in the callback.

## A practical debugging workflow

1. Reproduce with `./SHOT problemfile --debug=<dir>`, adding the console
   verbosity settings from “Make the console output verbose while debugging” (at minimum
   `Output.Console.Iteration.Detail=0`) and either `--timelimit=<n>` or
   `Termination.IterationLimit=<n>` if you only need to see the first
   several iterations. Note which solution strategy was selected (section
   3) so you know which debug files to expect.
2. **Model looks wrong / unexpected reformulation** → compare
   `originalproblem.txt` against `reformulatedproblem.txt`; check the
   curvature tags and look for unexpected auxiliary variables. To see
   whether presolve or the reformulation changed the optimal value, solve
   `presolvedproblem.osil` and `reformulatedproblem.osil` with another
   solver, e.g., `scip -c "read <dir>/reformulatedproblem.osil opt quit"`,
   and compare with the optimal value of the input file. The `convexity:`
   line below a constraint names the subexpression where the convexity
   detection stopped, e.g., a product that no rule covers, or the bound that
   makes a constraint with a convex function nonconvex.
3. **Dual bound not improving / stalling** → read `dualiter{N}_mostdev.txt`
   for increasing `N`; if the same constraint index keeps showing up, open
   the matching `dualiter{N}_problem.lp` to see the relaxation SHOT is
   actually cutting against.
4. **Wrong dual bound or a known solution cut off** → rerun with the known
   solution as `Output.Debug.ReferenceSolution` (see [Check a known
   solution](#check-a-known-solution)), which names the first bound, cut or
   dual bound that excludes it. By hand, look up the variables
   of the known solution in `bounds_changes.csv`; the first line whose new
   bounds exclude the known value names the technique, round and cause, e.g.,
   a constraint of feasibility-based bound tightening or a presolve edit that
   only keeps one optimum. If no bound excludes it, evaluate the cuts in
   `dualiter{N}_problem.lp` (or `lazycuts.txt`) at the solution; the line of
   the first violated cut in `cuts.csv` gives its constraint, source and
   generating point, and whether it is `global`.
5. **No primal (feasible) solution found** → check
   `interiorpoint_notused_*.txt` first (a bad/rejected interior point often
   means ESH cuts never got seeded properly), then look for
   `primalnlp{N}_warmstart_{k}.txt` / `primal_solpt{N}.txt` to see what the
   NLP heuristic was given and whether it ever produced a candidate, and
   `primal_candidates.csv` for why the candidates were rejected.
6. **"Is this the run I think it is?"** → check `usedsettings.opt` for the
   actual effective settings.
7. For the full, always-current settings reference (not just debug-related
   settings), run `./SHOT --docs`, which writes `options.md` to the current
   directory from the live source of truth — prefer that over guessing
   setting names from this doc.

## Developer debugging

For reproducing regressions with the C++ and Python test suites, task-graph and
exception-handling pitfalls, and detailed investigations of bounds and
reformulations, see [Developer debugging](DeveloperDebugging.md).
