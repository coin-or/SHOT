# Understanding SHOT output

SHOT reports how it prepares the model, improves objective bounds, searches for
feasible solutions, and finally terminates. This guide explains the normal
terminal output, also saved in `SHOT.log` by the command-line program. The same
reporting is used by SHOTpy and C++; modeling systems may surround it with their
own output.

For running the executable and choosing result files, see
[command-line usage](CommandLineUsage.md). For the meaning of model statuses and
safe result retrieval, see [solver results](concepts.md). For intermediate models
and diagnostic files, see [debugging SHOT](DebuggingSHOT.md).

## The parts of a solve

Sections can be absent when the selected solution strategy does not need them.
Read the selected strategy in the **Options** section before comparing logs.

| Section | What it tells you |
| --- | --- |
| Header | SHOT version, Git revision, and build date. Record these when reporting a problem. |
| Modeling system | Input interface and, for file input, the problem filename. |
| Presolve | Changes to the original and reformulated problems, techniques that found no change, and reasons a technique stopped early. See [the presolve section](#presolve-section). |
| Problem instance | Classification, objective direction and type, constraint and variable counts, and transformations. **Presolved** shows the model after SHOT's presolve. **Reformulated** shows the model after reformulation and its presolve. |
| Options | Non-default settings and their sources, dual strategy, cut algorithm, MIP solver and threads, and primal NLP solver. The selected primal solver can still be reported as unused if no NLP call is needed. |
| Interior point search | An auxiliary search for a point strictly inside the nonlinear constraints, used to generate ESH hyperplanes. Its objective and iteration counter belong to that auxiliary problem. |
| Main iteration step | Progress of dual subproblems, primal NLP searches, and, where applicable, callbacks, repairs, and reduction cuts. |
| Solution report | Why SHOT stopped, what was established about the original model, globally valid bounds and gaps, criteria, counts, and timings. |
| Result paths | Where the executable wrote the solution and log. |

SHOT introduces auxiliary variables and linking constraints when partitioning
nonlinear expressions and reformulating individual terms, in both the objective
and constraints. These transformations explain increases in model size and can
also make a nonlinear objective linear in the auxiliary variables. The
transformation breakdown shows which reformulations were used. See
[modeling and reformulation](Modeling.md) for examples.

The source tags in **Non-default options** explain why an effective value differs
from its default. For example, `[solver (compatibility)]` beside
`Dual.TreeStrategy = 0` means that backend capabilities required multi-tree.
See [configuration and precedence](Configuration.md#which-setting-value-wins).

## Presolve section

Presolve tightens the variable bounds of the original problem before it is
reformulated, reduces a copy of it in rounds, and then tightens the bounds of
the reformulated problem. The default report groups repeated steps by technique.
For example:

```text
 Original problem:                  0.01 s
  - Feasibility-based:              4 variables tightened
  - Optimality-based:               1 variable tightened
  - Redundant constraints:          1 constraint removed
  - Constraints:                    9 -> 8
  - Objective bounds:               [0.674022, 9.2495e+06]
  - No change:                      Proportional variables, Substitution, Fixed-variable folding, Big-M coefficients
                                    Monotonicity

 Reformulated problem:              0.00 s
  - No change:                      Feasibility-based
```

**No change** lists techniques that ran and produced no change across their
steps. **Stopped early** gives the reason a technique stopped and any changes
it made still appear in its result row. A proof of infeasibility appears first,
followed by its **Cause**: the technique, and the constraint and the variable
of the first bound that would have emptied the domain of a variable, or the
constraint that presolve left without variables and that cannot be fulfilled,
e.g.:

```text
  - Infeasible:                     Presolve proved the problem infeasible.
  - Cause:                          Feasibility-based: constraint c1 gives x the lower bound 3, outside its domain [0, 2].
```

A reduction also gives the reason of its edit, e.g., `(fix z1 to 0, since
probing shows that 1 is infeasible)`. The cause is also given when SHOT
continues after a bound contradiction, e.g., with
`Presolve.TerminateIfInfeasible=false`. Check it with
`Output.Debug.ReferenceSolution` if the problem should be feasible. The
original problem's time includes making the presolve copy.

A variable tightened more than once in one step counts once. When several
steps of one technique tighten bounds, the report gives the number of variable
tightenings across those steps. The objective interval is shown in the original
objective's direction and repeated only if the reformulated problem improves a
bound. The interval can be available before SHOT has found a feasible solution.

Set `Output.Console.LogLevel=1` for the detailed step table, or
`Output.File.LogLevel=1` to write the details to the log file. In that table:

- **Feasibility-based** rows (`Presolve.FeasibilityBased`) propagate the bounds through
  the constraints; **Work** is the number of passes over the constraints.
- **Optimality-based** rows (`Presolve.OptimalityBased`) minimize and maximize variables
  over an LP relaxation; **Work** is the number of LP problems. A further
  round, with envelopes over the tightened bounds, follows a round that
  tightened a bound, up to `Presolve.OptimalityBased.MaxRounds`. With
  `Presolve.Parallel`, the LP problems are solved in parallel threads, and
  **Time (s)** is the wall time.
- A **Callback** row shows the bounds given by a `BoundTightening` callback.
- An **Initial outer approximation** row (`Presolve.InitialPOA.Use`), only
  in the table of the reformulated problem and before its bound tightening,
  counts the linear constraints added as cuts for the convex nonlinear
  constraints. The cuts are used by the bound tightening that follows and
  are part of the dual problem. A note gives the number of problems that
  minimize or maximize a variable, solved for constraints without cuts.
- The reductions follow, in rounds that are repeated while a round changes
  the problem, up to `Presolve.MaxRounds`. They change a copy of the
  original problem, the presolved problem, and the problem given by the user
  keeps all its constraints. A **Fixed variables folded** row
  (`Presolve.FoldFixedVariables`) counts the variables with equal bounds that
  were replaced by their values in the nonlinear terms, e.g., `x*y` with
  `x = 2` becomes `2*y`. A **Proportional variables** row
  (`Presolve.ProportionalVariables`) counts the variables substituted by a
  linear equality with one other variable, e.g., `x = 2*y + 1`, and its
  tightened column the variables whose bounds the substituted variable
  tightened. A **Redundant constraints** row
  (`Presolve.RedundantConstraints`) counts the constraints, and the sides of
  constraints, that the variable bounds imply and that were removed. A
  **Big-M coefficients** row (`Presolve.BigM`) counts the coefficients of
  binary variables tightened in one-sided nonlinear constraints, e.g.,
  `g + 8*z <= 10` with `g <= 6` becomes `g + 4*z <= 6`, and its tightened
  column the binary variables fixed since one of their values leaves no room
  for `g`. A **Monotonicity** row (`Presolve.Monotonicity`) counts the
  variables fixed at a bound since moving them there keeps every constraint
  fulfilled and does not make the objective worse; these fixings, and the
  bounds tightened after them, are not used in the problem given by the user.
  A **Substitution** row (`Presolve.Substitution`) counts the continuous
  variables defined by a nonlinear equality, e.g., `t = x^2 + y^2`, that were
  replaced by their definition in the other constraints and the objective,
  together with the removed equality. A **Defined expressions** row
  (`Presolve.DefinedExpressions`, off by default) counts the occurrences of an expression
  defined by an equality, e.g., `t = x*y`, that were replaced by its variable
  in the other constraints and the objective; the equality is kept. Convex
  constraints and objectives, and quadratic terms in a convex or concave
  quadratic form, are not changed. A **Presolve callback** row shows the
  actions of a `Presolve` callback: the variables whose bounds it tightened
  and, as **Work**, the constraints and sides it removed and the constraints
  it added.
  From the second round, feasibility-based bound tightening is also part of a
  round.
  Later reduction rounds are numbered, e.g., `Redundant constraints, round 2`.
  Their rows appear when a step changes the problem, encounters a contradiction,
  or stops early.
- A note under a row gives the objective cutoff of optimality-based bound
  tightening, the number of bounds that would have emptied the domains of
  variables, or why the step stopped early, e.g., `stopped: time limit`.

`Solver::getPresolveSummary()`, and `getPresolveSummary()` in
SHOTpy, give the same steps. The time of presolve is `presolve` in the timing
report and `presolveTime` in the solution statistics; bound tightening during
the main iterations is reported as `bound tightening during the solution`.

## Interior-point table

The cutting-plane minimax search can print a table like this:

```text
    Iteration     │  Time  │    Cuts     │     Objective value     │  Objective diff.
     #: type      │  tot.  │   + | tot.  │    problem | line srch  │    abs. | rel.
     1: LP           0.05                      -1e+12 | -1e+12          inf. | inf.
     2: LP           0.05      2 | 2         -5.49861 | 0.467842     6.0e+00 | 1.1e+00
     3: LP           0.05      2 | 4         -1.36005 | -0.0102125   1.3e+00 | 9.9e-01

 Valid interior point with constraint deviation -0.010 found.
```

The table has two header rows: the first names column groups and the second
names the columns within each group. Under **Objective value**, `problem` is
the LP approximation's objective value and `line srch` is the auxiliary
objective value at the point obtained by a line search.

The auxiliary objective measures the maximum nonlinear constraint deviation.
A negative deviation supplies an interior point for the nonlinear constraints.
This point need not satisfy integrality and does not by itself establish a
primal bound for the MINLP.

Under **Objective diff.**, `abs.` is the absolute difference between the two
auxiliary objective values and `rel.` divides it by `1e-10 + abs(problem)`.
These differences are not the original model's optimality gap. The first row
has no line search and no calculated objective difference.
Very loose early LP values, such as `-1e+12`, concern this auxiliary relaxation.
The main iteration counter starts separately afterwards.

## Main iteration columns

For minimization, the main header is:

```text
    Iteration     │  Time  │  Dual cuts  │     Objective value     │   Objective gap   │     Current solution
     #: type      │  tot.  │   + | tot.  │       dual | primal     │    abs. | rel.    │    obj.fn. | max.err.
```

| Column | Interpretation |
| --- | --- |
| `#: type` | Outer SHOT iteration for dual solves, followed by the row label. NLP rows show the cumulative number of fixed-integer NLP problems solved instead. Repairs, reduction-cut updates, bound tightening and callbacks use their operation-specific counters. |
| `Time: tot.` | Cumulative elapsed seconds, including preparation, rather than the duration of this row. |
| `Dual cuts: + / tot.` | Number of hyperplanes added and accumulated total for the associated dual iteration. Blank when the added count is zero. NLP rows can repeat the dual iteration's counts; do not add the counts across printed rows. |
| `Objective value: dual` | Bound from the current dual problem. It is distinct from the objective of that problem's returned solution. See the global-bound caveat below. |
| `Objective value: primal` | Best accepted feasible objective for the original model (the incumbent). For minimization it is an upper bound; for maximization it is a lower bound. |
| `Objective gap: abs. / rel.` | Distance between the relevant dual bound and incumbent. `rel.` is a fraction: `1e-3` is 0.1%, not 0.001%. |
| `Current solution: obj.fn.` | Objective of the point associated with this row. A relaxation point can violate the original nonlinear model and need not improve the incumbent. |
| `Current solution: max.err.` | Constraint index followed by its signed deviation at that point, for example `10: 5.92e-01`. Positive means violation; zero or negative means the checked constraint is satisfied. This column alone does not check all primal acceptance requirements. |

For maximization, the bound columns are ordered **primal | dual**, so the lower
bound remains on the left and the upper bound on the right.

Constraint indices are zero-based. Dual and callback rows refer to the
reformulated problem; NLP rows refer to the original or reformulated problem
identified by their `O` or `R` suffix. Compare with the matching problem dump
when using debug mode. For a constraint `L <= f(x) <= U`, the signed deviation
is `max(L - f(x), f(x) - U)`; despite its internal name, it is not divided by
the constraint magnitude. If no nonlinear constraints remain in the reformulated
problem, the report prints `0` in the error column instead of an indexed value.

An infinite primal bound and gap normally mean no feasible solution has been
accepted yet. A blank current objective with `inf.` in the error column means
that the row has no reported objective/point, for example after an unsuccessful
NLP call. It does not prove that the original model is infeasible.

### A worked main-iteration example

These selected rows come from `test/data/synthes1.osil`, run from the repository
with HiGHS and Ipopt:

```bash
./build/SHOT test/data/synthes1.osil --mip=highs --nlp=ipopt --threads=1 \
  Output.Console.Iteration.Detail=0
```

Times, iteration paths, and last digits can change with the build and subsolvers.

```text
     1: LP-O         0.05                    -37.8684 | inf.            inf. | inf.        -37.8684 | 11: 2.11e+01
     6: MILP-SL1     0.17      2 | 12        0.716245 | 14.9066      1.4e+01 | 9.5e-01      7.92975 | 10: 5.92e-01
     1: NLPSOLPT-R   0.19      2 | 12        0.716245 | 10           9.3e+00 | 9.3e-01           10 | 1: 9.61e-09
     2: NLPFEASP-R   0.19      2 | 12        0.716245 | 6.00976      5.3e+00 | 8.8e-01      6.00976 | 1: 9.94e-09
    10: MILP-O       0.47                     6.00976 | 6.00976      0.0e+00 | 0.0e+00      6.00976 | 3: 9.87e-11
```

1. `LP-O` solves a continuous relaxation optimally. Its nonlinear constraint
   deviation is large and no feasible MINLP solution has been accepted.
2. `MILP-SL1` reaches the MIP solution limit of one. The dual bound is
   `0.716245`; the current MIP point has objective `7.92975` and violates a
   nonlinear constraint. A different, accepted point supplies the incumbent
   `14.9066`. A solution limit is an intentional way of limiting early MIP work.
3. `NLPSOLPT-R` fixes integers from the first MIP solution and solves an NLP on
   the reformulated model. It improves the incumbent to `10`. Its row number `1`
   counts the NLP problems solved, not the outer iteration `6`.
4. `NLPFEASP-R` uses another solution-pool candidate and improves the incumbent
   again, to about `6.00976`.
5. `MILP-O` closes the gap. The final solution report confirms global optimality
   within tolerances. Rounded iteration values are not a substitute for that
   report: here the final reported absolute gap was about `2.68e-7`.

### Dual subproblem labels

The prefix describes the subproblem: `LP`, `QP`, `QCQP`, `MILP`, `MIQP`, or
`MIQCQP` (mixed-integer quadratically constrained quadratic programming).
Continuous relaxation rows can therefore appear during the solution of an
integer model.

| Suffix | Subproblem outcome |
| --- | --- |
| `-O` | Optimal solution of this subproblem. This does not alone prove optimality of the original MINLP. |
| `-F` | Feasible subproblem solution returned without an optimality proof. |
| `-SL<n>` | Solution limit reached; the number is the limit used. Limits above 100 are printed without the number. |
| `-TL` | Time limit reached. |
| `-IL` | Iteration limit reached. |
| `-NL` | Node limit reached. |
| `-I` | Subproblem reported infeasible; interpret the final original-model status separately. |
| `-U` | Subproblem reported unbounded; an early relaxation can be unbounded even if the original model is bounded. |
| `-N` | Numerical issue. |
| `-E` | Solver error. |
| `-A` | Solve aborted. |

### Fixed-integer NLP labels

These rows report primal searches with discrete variables fixed. Their labels
describe the source of the starting candidate, rather than the NLP termination
status. The final `-O` means **original problem**, `-R` means **reformulated
problem** and `-P` means **presolved problem**, as selected with
`Primal.FixedInteger.SourceProblem`; the `O` here has a different meaning from a
dual row's optimal suffix.

| Label before `-O`, `-R` or `-P` | Candidate source |
| --- | --- |
| `NLPSOLPT` | First MIP solution point. |
| `NLPFEASP` | A feasible candidate from the dual solution pool. |
| `NLPPOOL` | Another dual solution-pool point that violates the nonlinear constraints. |
| `NLPSMDEV` | MIP candidate with the smallest nonlinear constraint deviation. |
| `NLPNEWDB` | First dual solution associated with a dual-bound update. |
| `NLPENUM` | Enumeration of discrete variable assignments. |
| `NLPSTART` | Given starting point. |
| `NLPPUMP` | Integer assignment of the feasibility pump. |
| `NLPDIVE` | Integer assignment at the end of a dive with NLP problems. |
| `NLPRSTRT` | Feasibility-directed restart of an assignment that did not improve the primal bound. |
| `NLPRINS` | Integer assignment of the RINS sub-MIP problem. |
| `NLPCCUT` | Integer assignment of the MIP problem of the center-cut heuristic. |
| `NLPFINAL` | Final polishing after the search, from a dual solution or the incumbent. It is skipped when the problem has no continuous variables. |

The number at the start of an NLP row is the cumulative number of fixed-integer
NLP problems solved. With `Output.Console.LogLevel=1` (Debug), a separate
message before each row also identifies the outer SHOT iteration and the
starting point's position in the current batch, for example:

```text
        NLP solve #3 (SHOT iteration 2), start 2/5: dual pool point violating the nonlinear constraints (original problem).
```

The candidate-source label describes the point before the NLP solve. An
`NLPPOOL` solve can therefore return a feasible, locally optimal solution.

For nonconvex continuous problems, the recommended `Primal.FixedInteger.Source=1`
selects only the best dual solution as a starting point. `Source=0` selects all
pool points, subject to `Primal.FixedInteger.MaxStartsPerCall` (default five;
zero means unlimited). The iteration/time frequencies control when a batch
starts; the start limit controls its size. Both selected NLP formulations use
the same starts, so selecting both can solve twice as many NLPs. Model starting
points, final polishing and exhaustive integer enumeration have their own
controls and are not limited by this setting.

With `Primal.FixedInteger.Restarts.Use=true`, a batch in the multi-tree strategy
is followed by `NLPRSTRT` rows when its fixed-integer NLP problems can be
nonconvex and an integer assignment did not improve the primal bound. The NLP
problem of that assignment is solved again from new starting points: the batch
starts, the points where the NLP solver stopped, other dual solutions and given
starting points with the same assignment, and perturbations of them, moved
toward the feasible set by constraint-consensus steps
(`Primal.FixedInteger.Restarts.ConsensusSteps`) and ranked by their scaled
constraint violation. `Primal.FixedInteger.Restarts.MaxStartsPerCall` limits the
restarts of a batch, and `MaxStartsPerAssignment` those of an assignment during
the whole solution process. `MaxTimeShare` limits the total time of the restarts,
including creating their starting points, to a share of the time of the other
fixed-integer NLP problems (default 0.25). The restarts add no cuts, and they do
not change the call frequency of the fixed-integer NLP problems.

An NLP call need not find or improve a primal solution. Check whether the primal
bound changes, and enable `Output.Console.PrimalSolver.Show=true` or debug logging
when you need details of an NLP failure.

### Single-tree callback rows

`CB` and `CB (th: ...)` report progress from MIP solver callbacks in the
single-tree strategy, supported by CPLEX and Gurobi. The optional `th` identifies
the callback thread. For example, a label `12: CB` refers to a callback-related
iteration inside one branch-and-cut search, rather than the twelfth independent
MIP solve. Several events can share an iteration number. Cuts are added during
that tree and returned MIP points still need the nonlinear feasibility checks.

For example, a single-tree run of the same model produced these selected rows:

```text
    17: CB           0.04      3 | 48         5.84339 | 7.09273      1.2e+00 | 1.8e-01      5.86587 | 3: 7.54e-02
    20: CB           0.04      3 | 54         5.84339 | 6.00974      1.7e-01 | 2.8e-02      6.00974 | 11: 1.39e-05
    21: MILP-O       0.05                     6.00974 | 6.00974      0.0e+00 | 0.0e+00      6.00974 | 0: 0.00e+00
```

The callback rows show progress inside the tree, including an improved
incumbent. The final `MILP-O` row reports the completed MIP solve. Default
filtering can omit callback rows between the ones shown.

### Repair and reduction-cut rows

These rows replace the usual bound and gap fields with a description of the
action. Their counters are separate from dual iterations.

| Label | Action |
| --- | --- |
| `REP-SUCC` | Infeasibility repair succeeded in relaxing the dual problem. It does not mean a feasible original-model solution was found. |
| `REP-F-<n>` | Infeasibility repair failed; the suffix counts main repair attempts. |
| `REP-RESET` | The cuts of the nonconvex constraints were removed, so that they are generated anew, instead of repairing again. This happens after `Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset` repairs (2) without primal improvement. |
| `REP-FRESET` | Infeasibility repair failed, and the cuts of the nonconvex constraints were removed instead. Together with `REP-RESET`, at most `Dual.MIP.InfeasibilityRepair.CutResetLimit` times (3) without primal improvement, except without a primal solution (see below). |
| `REP-LOOP` | An objective reduction cut was added instead of repairing again, since the cuts were already removed `CutResetLimit` times without primal improvement, or there were none. |
| `REDCUT-<n>` | Objective cutoff was tightened in an attempt to find an improved primal solution. The suffix counts successive updates without improvement. |

`Relaxed constraints` is the repair count; `Obj.cut` is the objective cutoff.
A repair row also shows `Nonconvex cuts`, the number of cuts of nonconvex
constraints left in the dual problem after it, also those that a repair
relaxed, which a later repair can still remove. It is 0 after `REP-RESET` and
`REP-FRESET`, and a stop as infeasible after a row with 0 shows that the dual
problem is infeasible without these cuts. The row also shows `Total primal
improvements after repair / reduction cut`, the number of primal improvements
associated with those strategies.

Without a primal solution, no objective reduction cut can be added, so the
repairs go on after `CutResetLimit` resets. The cuts of the nonconvex
constraints, which can cut off feasible points, are then still removed after
a failed repair (`REP-FRESET`) or after
`Dual.MIP.InfeasibilityRepair.IterationLimit` repairs (100, `REP-RESET`),
instead of stopping with the problem reported as infeasible. SHOT therefore
only stops as infeasible when the dual problem is infeasible without these
cuts, and the termination reason then says so, e.g., `Terminated since the
dual problem is infeasible and its repair failed, with no cuts of nonconvex
constraints to remove`.

### Bound tightening rows

With `Presolve.OptimalityBased.Incumbent.Use=true`, an `OBBT` row
reports optimality-based bound tightening of the original problem performed
again during the main iterations, after the primal bound has improved. The
number is the count of these runs. The bound and gap columns are as in an NLP
row, and the last column gives the number of variables of the original problem
that it tightened and the number of variables whose bounds were then tightened
in the dual problem, e.g., `33 vars | 127 in dual`. The second
number includes auxiliary variables of the reformulated problem. With
`Output.Console.LogLevel=1` (Debug), the details of the tightening are shown
before the row. Its time is `bound tightening during the solution` in the timing
report, and not part of `presolve`.

```text
     6: NLPFEASP-R   2.51                           0 | 19.4567      1.9e+01 | 1.0e+00      19.4567 | 204: 1.00e-08
     1: OBBT         2.54                           0 | 19.4567      1.9e+01 | 1.0e+00      33 vars | 127 in dual
     2: MIQCQP-O     2.56     80 | 80         3.45787 | 19.4567      1.6e+01 | 8.2e-01      3.45788 | 216: 6.39e-01
```

## Bounds, gaps, and the asterisk

With primal bound `p` and dual bound `d`, SHOT calculates:

```text
absolute gap = abs(d - p)
relative gap = abs(d - p) / (1e-10 + abs(p))
```

If either bound is unavailable, the gap is infinite. A primal objective near
zero makes the relative gap sensitive, so also consider the absolute tolerance.
Meeting either objective-gap tolerance is sufficient for gap termination.

For nonconvex problems, cuts or repairs can make the current dual problem cease
to be a globally valid relaxation. SHOT marks the displayed current dual bound
with `*`. Its proximity to the incumbent then does not prove global optimality.
For example, a schematic display `5* | 10` can coexist with a final globally
valid interval `[0, 10]`: the working bound `5` is not the certificate.

Ordinary dual-solve rows use the **current** bound for their gaps. NLP and
callback rows use the **global** bound for their gaps, although their displayed
dual-value column still shows the current bound. The **Solution report** and
the public objective-gap getters use the global bound. Consequently, when `*`
is present, recalculating a row's gap from its displayed bound columns may not
reproduce the printed gap. Use `getGlobalDualBound()` when reporting a valid
bound programmatically.

If convexity is asserted by the user, the report describes that assumption;
any optimality guarantee depends on its correctness. See
[user-specified convexity](concepts.md#convexity-specified-by-the-user).

## Reading the solution report

Read both the termination reason and the model-status sentence. For example,
`Terminated since absolute gap met requirements` together with `Globally optimal
primal solution found` is different from reaching a time limit with a feasible
solution. A limit can also be reached without finding any primal solution.

The objective interval is `[dual, primal]` for minimization and `[primal, dual]`
for maximization. The report uses the globally valid dual bound. The **Fulfilled**
and **Unfulfilled termination criteria** list shows the tested values and
tolerances; it is not a requirement that all criteria be fulfilled. In
particular, time and iteration limits are alternative stopping conditions.

The primal-dual integral measures how fast the bounds closed over the run. With
primal bound `p` and global dual bound `d`, the primal-dual gap is

```text
gap = 0                                   if p = d
gap = 1                                   if p or d is infinite, or p * d < 0
gap = abs(p - d) / max(abs(p), abs(d))    otherwise
```

so it is between 0 and 1, and it is 1 until both bounds are known. The integral
of this gap over the solution time, in seconds, is printed together with the
average gap, the integral divided by the solution time. For example, `12.3 s /
20.5 %` after 60 s means that the gap was 20.5 % on average. Two runs that
reach the same final gap, or the time limit, can then be compared by how early
their bounds came. The integral is over the globally valid dual bound, so for a
nonconvex problem without one it equals the solution time. If a primal bound has
passed the dual bound, which shows that the dual bound was not valid, the report
says that the integral is not reliable. The OSrL file has the same values as
`PrimalDualIntegral` and `AveragePrimalDualGap`.

With a reference value of the primal bound, e.g., the optimal or best known
objective value from a library, set as
`Output.BoundHistory.ReferencePrimalBound=<value>`, the report also gives the
primal integral: the integral of the same gap function between the primal bound
and the reference, the standard measure for primal heuristics. Without it, the
objective value of a valid `Output.Debug.ReferenceSolution` is the reference.
`Output.BoundHistory.ReferenceDualBound=<value>` gives the dual integral of the
global dual bound in the same way; a best known objective value is not the
optimal value unless a dual bound meets it, so it is only given as the dual
reference when it is. A bound that is better than its reference has the gap 0,
and SHOT warns, since the reference was then not optimal, or the dual bound not
valid. A global dual bound past the reference of the primal bound, which is the
objective value of a feasible solution, makes the primal-dual and dual
integrals not reliable. The OSrL file has the values as `PrimalIntegral`,
`AveragePrimalGap`, `DualIntegral` and `AverageDualGap`, only when the
reference is given. With
`Output.BoundHistory.Path=<file>`, or in debug mode as `bounds.csv`, SHOT
writes the bounds at each time they changed, with the gap, the integral, the
source of each solution that improved the primal bound and, with the references,
the gaps to them and their integrals, as a CSV file,
e.g., to plot the gap over time. With `Output.SolveTrace.Path=<file>`, SHOT
writes the primal and global dual bounds as a GAMS
[solve trace](https://www.gams.com/latest/docs/UG_SolverUsage.html), as the
other GAMS solvers do with their `solvetrace` option: a line at the start, at
each change of the primal bound, every
`Output.SolveTrace.TimeFrequency` seconds (5 by default) and at the end, e.g.,
for PAVER, which computes the primal, dual and primal-dual integrals from it.
The bounds are written to full precision, as in the CSV file, so that each
change of the primal bound has its own value.
In GAMS, set the two settings in the options file `shot.opt`.

Counts distinguish dual solves, interior-point LPs, fixed-integer NLPs, and
accepted primal solutions. These need not equal the number of printed rows.
The line `Fixed primal NLP problems solved` is followed by the number for each
problem they were created from (see `Primal.FixedInteger.SourceProblem`), e.g.:

```text
 Fixed primal NLP problems solved:               12
 - original problem:                             7 (new primal solutions: 4, improvements: 2, time: 0.05 s)
 - reformulated problem:                         5 (new primal solutions: 1, improvements: 0, time: 0.04 s)
```

A solution that was already known is not a new primal solution, and the
improvements are those of the new solutions that improved the primal bound, also
if only by a small amount. When two problems are used, the original problem is
usually solved first for the same integer assignment, so its solution is counted
first if both give the same one. The numbers include the NLP problems of the
other primal strategies, e.g., the feasibility pump, whose solutions have their
own lines in the list of primal solutions. The time is that of the NLP solver.

Timing categories include subcategories and can overlap, so do not sum every
printed timing to reconstruct the total.

The report ends with a list of warnings, if there are any that can affect the
result or that you can act on, e.g.:

```text
 Warnings:
  - Settings were ignored, since SHOT has not been compiled with the solvers they are for: Subsolver.Uno.Preset
```

Warnings of the same type are merged, with the first five variables, settings or
options they are about. `Solver::getWarnings()`, and `getWarnings()` in SHOTpy,
give all of them. Other warnings are only written to the log where they occur.

The warning about a solution at maximum variable bounds means SHOT's artificial
bound limits may affect the answer. Check actual model bounds before treating
that point as an optimum of the intended model.

A successful process exit (`0`) means the executable completed the run; inspect
the model status and solution availability before using variable values. See
[results and termination](concepts.md#model-status-and-termination).

## Choosing output detail

`Output.Console.Iteration.Detail` controls which progress rows are generated:

| Value | Rows shown |
| --- | --- |
| `0` | All progress rows. |
| `1` (default) | Bound updates, plus the first iteration, selected exceptional events, and periodic progress after more than 100 suppressed calls or more than two seconds. |
| `2` | The default selection plus all primal NLP calls. |

The selected rows are Info messages. The other rows are written as Debug
messages, so a console or file log level of `1` (Debug) or `0` (Trace) shows
all rows. For example, `--log shot.log Output.File.LogLevel=1` gives the
complete iteration history in the log file and the usual selection on the
console.

Logging severity is independent: `Output.Console.LogLevel` and
`Output.File.LogLevel` accept integers `0` (Trace), `1` (Debug), `2` (Info,
default), `3` (Warning), `4` (Error), `5` (Critical), and `6` (Off). Normal tables
are Info messages. Trace messages compiled out of Release builds cannot be
enabled by changing the setting.

`Output.Console.DualSolver.Show=true` enables MIP solver output and forces full
iteration detail. `Output.Console.PrimalSolver.Show=true` enables NLP solver
output. These backend logs have their own tables and status conventions; lines
routed through SHOT's output stream are prefixed with `|`.

See [configuration recipes](Configuration.md#output-and-diagnostics) for commands
that combine these controls.
