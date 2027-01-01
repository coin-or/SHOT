# Developer debugging

This guide covers regression reproduction and internal solver investigations.
Start with [Debugging SHOT](DebuggingSHOT.md) to enable diagnostics and locate
[intermediate models and points](DebuggingSHOT.md#debug-file-reference).
For normal progress rows and status interpretation, see
[Understanding SHOT output](UnderstandingOutput.md).
For backend feature discovery and strategy compatibility checks, see
[MIP solver capabilities](MIPSolverCapabilities.md).

## Why the output looks the way it does

SHOT's solver loop is task-based: a `TaskHandler` runs a sequence of task
objects (each a `run()` implementation) against a shared `Environment`
(`env`) that holds the problem, settings, subsolvers, and results. The dual
strategy (polyhedral outer approximation: add cuts → solve MIP → check gap →
loop) and the primal strategy (heuristics: MIP solution pool, fixed-integer
NLP solves) are separate task sequences that both run every iteration and
both write their own tagged files into the debug directory. This is why you
see two parallel numbering schemes — `dualiter{N}_*` for the outer
approximation loop and `primal*`/`primalnlp{N}_*` for primal heuristics —
rather than one single "iteration" concept. `N` is the dual/MIP iteration
counter; it does not necessarily line up 1:1 with how many primal solutions
were found.

## Automated tests as a debugging aid

SHOT has a C++ test suite (optional at build time: configure with
`-DCOMPILE_TESTS=on`) that can help pin down when/where a regression was
introduced, or reproduce a failure in isolation instead of debugging a full
`./SHOT` run.

- **How it's built**: `test/CMakeLists.txt` compiles every `*Test.cpp` file
  under `test/` (e.g. `ModelTest.cpp`, `SettingsTest.cpp`, `SolverTest.cpp`,
  `InstanceTest.cpp`, `FullInstanceTest.cpp` (the opt-in counterpart of
  `InstanceTest.cpp`, sharing its implementation via `InstanceTestCommon.h`),
  plus `CbcTest.cpp`/`CplexTest.cpp`/`GurobiTest.cpp`/
  `HighsTest.cpp`/`IpoptTest.cpp`/`GAMSTest.cpp` for whichever
  subsolvers were compiled in) into a single `test_runner` executable
  (CMake's `create_test_sourcelist` mechanism). Each file defines an
  `int <Name>Test(int argc, char* argv[])` entry point that dispatches to
  individual test cases by a numeric "part" (`argv[1]`); the list of parts
  per test group is in `test/CMakeLists.txt` (e.g. `Model` has parts 1–49,
  `Solver` 1–25, `Settings` 1–9). `EqualityConstraintTest.cpp` has the tests
  of how equality constraints and ranges are kept in the original problem
  and rewritten in the reformulated one (see "Equality constraints and
  ranges" in “Lessons from real debugging sessions”).
- **Running the full suite**: `ctest --output-on-failure` from the build
  directory (this is what CI does). If you're on a build configured before
  this doc's revision that fixed `test/CMakeLists.txt`'s `add_test()` call
  (it used to reference an always-unset `TEST_PATH` variable and resolve to
  the literal, nonexistent path `/test_runner`, since generator expressions
  are silently ignored by CMake's legacy positional `add_test(<name>
  <command>)` form), re-run `cmake .` in your build directory to regenerate
  `CTestTestfile.cmake` before trying `ctest` again.
- **Running/debugging one test directly** (most useful when actually
  debugging): from the build directory,

  ```bash
  ./test/test_runner <Name>test <part>
  ```

  e.g. `./test/test_runner Modeltest 6` or `./test/test_runner Solvertest 9`
  (name casing matters: capitalized group name + lowercase `test`, no
  space). This prints that one test's full, unfiltered stdout — much
  easier to read than a `ctest` run, and a good target to run under a
  debugger or with extra print statements.
- **Tests run with every compiled MIP solver**: the default MIP solver is
  the first one compiled in (Gurobi, Cplex, HiGHS, SCIP, Cbc), so a test that
  does not select one would otherwise only be run with that solver, e.g.,
  only with Gurobi locally but with HiGHS in CI. The tests listed in
  `SHOT_TEST_MIP_SOLVER_TESTS` in `test/CMakeLists.txt` are therefore
  registered once for every compiled MIP solver, as `<test>_<solver>` (e.g.
  `Solver_5_Highs`), with the solver in the environment variable
  `SHOT_TEST_MIP_SOLVER`. Tests create their solvers with
  `createTestSolver()` or call `applyTestMIPSolver()` from
  `test/TestSolverCommon.h`, which set `Dual.MIP.Solver` from the variable;
  a test that sets the MIP solver itself afterwards overrides it. Add a new
  test that solves without selecting a MIP solver to the list. To run one
  combination directly: `SHOT_TEST_MIP_SOLVER=Cbc ./test/test_runner
  Solvertest 5`. `MIPSolverTest.cpp` has the tests that were earlier copied
  into each backend file (solving and checking the bounds, the termination
  and dual bound callbacks, integer cuts); the backend files keep the tests
  of their own interface. `SHOT_TEST_MIP_SOLVER_EXCLUDED` lists the
  combinations that are not run, with the reason.
- **`InstanceTest` — the most directly useful one for solver-behavior
  regressions**: solves a batch of real problem instances (currently
  sourced from MINLPTests.jl, listed in
  `test/data/instances/<group>/instances.json` with each entry's expected
  `objective` value or `"status": "infeasible"`) and checks the result
  against a tolerance, printing `[PASS]`/`[WARN]`/`[SKIP]` per instance and
  a summary with lists of warned/failed instances. The numeric part
  selects the MIP+NLP solver combination (`1`=HiGHS+Ipopt, `2`=Gurobi+Ipopt,
  `3`=Cplex+Ipopt, `4`=Cbc+Ipopt, `5`=HiGHS+SHOT-as-NLP,
  `6`=Gurobi+SHOT-as-NLP, `7`=Cplex+SHOT-as-NLP, `8`=Cbc+SHOT-as-NLP,
  `12`=SCIP+Ipopt, `13`=SCIP+SHOT-as-NLP — this
  is a fixed, hand-registered list in a `switch` statement, not every
  theoretically valid pairing; see “If this doc is stale” below). Add `-v` for verbose
  per-instance solver output:

  ```bash
  ./test/test_runner Instancetest 1 -v
  ```

  If an instance that used to `[PASS]` now regresses, that's a concrete,
  minimal repro: rerun the same file directly,
  `./SHOT test/data/instances/<group>/<file> --debug=<dir>
  Output.Console.Iteration.Detail=0`, and work through the debugging
  workflow in “A practical debugging workflow” above.
- **`InstanceTest` only fails on wrong results for strict instances**:
  otherwise only a crash fails it. A missing primal solution or an objective
  outside the `[dual, primal]` range only warns, and a solve that ends with a
  poor primal solution and no dual bound still passes. When a small instance
  exposes a solver bug, add it with `"strict": true` in `instances.json`
  (e.g. in `test/data/instances/ampl_mp/`, which is in the core set): it then
  fails the test unless the primal bound is the objective and the dual bound
  is valid, for every registered solver combination. Check that the instance
  fails without the fix, and that it is solved with all combinations.
- **Core vs. full instance tests**: the `test/data/instances/` subfolders are
  split into two CTest groups (see `kCoreInstanceFolders` in
  `test/InstanceTestCommon.h`). **Core** (`Instance_1`..`Instance_6`) scans
  only `minlp_tests_jl`, `MINLP-convex-small`, `ampl_mp` and `presolve` —
  small, fast, and always run, including under a bare `ctest` (which is what
  CI does). `presolve` has one instance for each presolve reduction that
  applies with the default settings; when adding a reduction, add a small
  instance where it applies there, with `"strict": true`. An instance in a
  core folder with `"full": true` belongs to the full set instead, e.g., one
  that reaches the 10 s time limit with some solver combination: such a
  solve can only warn, so it costs time without testing more. **Full**
  (`FullInstance_1`..`FullInstance_6`) scans every other
  `test/data/instances/` subfolder (currently `MINLP-convex`,
  `MINLP-nonconvex`, `MIQCQP-convex`) and the instances marked as full, using the identical solver-combination
  matrix and numeric part mapping as `Instance`, but is registered
  `DISABLED` by default so it never runs as part of a normal/CI `ctest`
  invocation. To run the full set on demand, from the build directory:

  ```bash
  cmake . -DENABLE_FULL_INSTANCE_TESTS=ON
  cmake --build . -j <N>                      # relinks test_runner
  ctest -R FullInstance --output-on-failure
  ```

  `ctest -N` shows `FullInstance_*` as `Not Run (Disabled)` when the option
  is off, and as normal runnable tests once it's on. Turn it back off the
  same way (`-DENABLE_FULL_INSTANCE_TESTS=OFF`, reconfigure) so subsequent
  plain `ctest` runs stay fast. To iterate on a single full-set combination
  directly, bypassing CTest and the cache option entirely:

  ```bash
  ./test/test_runner FullInstancetest 1 -v
  ```

- **Known optima as references: `Solver_89`**: `test/data/references/` has
  an optimal solution of some `test/data` instances, one `variable value`
  pair per line. `Solver_89` solves each instance with it as
  `Output.Debug.ReferenceSolution`, given as optimal, with every compiled MIP
  solver, and fails if a bound, presolve step, reformulation, cut, dual bound
  or the termination cuts it off. Take a reference from a solve with tight
  primal tolerances, e.g., `Primal.Tolerance.LinearConstraint=1e-10` and
  `Primal.Tolerance.NonlinearConstraint=1e-10` (or `1e-8` if SHOT then finds
  no primal solution), and compare its objective
  with the known optimum: a solution within the default tolerances can be
  better than the optimum, so that a valid dual bound passes it.
- **Checking a reformulation at points: `CheckAuxiliaryVariableValues()`**
  in `test/SolverTest.cpp`. It takes the original problem, the reformulated
  problem from `setProblem()` and a list of points of the original problem.
  For each point it calculates the values of the auxiliary variables with
  `Problem::augmentAuxiliaryVariableValues()`, i.e., as for MIP starts and
  primal solutions, and checks that
  1. every constraint added by the reformulation holds at the calculated
     values, and
  2. every original constraint has the same value (`normalizedValue`) as
     the constraints with its name in the reformulated problem.

  This needs no solve, and catches lost or wrongly signed terms and
  constants, wrong coefficients, and auxiliary variables without a correct
  definition of their value, e.g. binaries of a linearization whose value is
  always zero. Partitioned terms (`w >= f(x)`) are calculated with equality,
  so they hold too. SolverTest 21–24 use it for binary monomials, binary
  products, shared partitioned terms and quadratic decompositions: build a
  small model with several terms of each kind that share variables (a single
  term hides errors in sharing or ordering of auxiliary variables), choose
  points at the bounds and in the interior (all combinations of the
  binaries), and call it for each relevant setting. Check that the test
  fails without the fix.
- **Python tests of reformulations and bound tightening**:
  `test/python/test_reformulation.py` and `test_bound_tightening.py` solve
  small models and compare with known or brute-forced optima, and count the
  auxiliary variables of `solver.getReformulatedProblem()` by name prefix
  (e.g. `s_pnl_`, `s_monb`, `q_ldl_`).
- **CTest runs copies of the Python tests and data**: `test/CMakeLists.txt`
  copies `test/python/` and `test/data/` into the build directory when CMake
  configures, so after editing a test file, `ctest` runs the old copy until
  `cmake .` is run again. Running `pytest` on the source file directly, with
  `SHOTPY_BUILD_DIR=<build dir>`, uses the current file and the given module.
- **Python API tests** (`test/python/*.py`, run via `pytest`) only register
  if Python bindings are built (`-DHAS_PYTHON=on`, target `SHOTpy`) and
  `pytest` is importable; they cover the Python/SHOTpy binding surface
  (modeling, constraints, callbacks, gradients/Hessians) rather than the
  core solve algorithm, so they're more useful for API-layer bugs than
  solver-behavior ones. `Python_test_tutorial` runs the cells of the SHOTpy
  tutorial notebooks in `docs/tutorial` and also needs `numpy`,
  `matplotlib`, `ipython` and `pandas`, the `test-requires` of the wheels in
  `pyproject.toml`; a notebook whose `%pip install` packages are missing is
  skipped.

## Lessons from real debugging sessions

These are specific, non-obvious traps encountered while actually chasing bugs
in this codebase — add to this list as you find more.

### Build hygiene

- Rebuild every binary that exercises your change, not just `SHOT`.
  `test_runner` statically links `libSHOTTasks.a`, `libSHOTDualStrategy.a`,
  etc.; `make SHOT` alone does not relink it. A fix that "doesn't seem to
  work" under `test_runner` may just be stale object code — after any
  `src/` edit, run the default `make -j` target, or explicitly
  `make SHOT test_runner`, rather than building only the one target you
  think you need.

- A copy of `build/SHOT` or `build/SHOTpy*.so` is not a baseline to compare
  a change against. Both load `libSHOTSolver.dylib` from the build directory
  through their rpath, so after the next build the copy runs the new code,
  or a mix of old and new code that crashes when the layout of a class has
  changed. For a baseline, build the reference commit in a separate
  directory (`git archive <commit> | tar -x -C <dir>`, link the submodule
  directories in `ThirdParty/`, and configure with the options in
  `build/CMakeCache.txt`).

### Settings pitfalls

- An unrecognized `Key=Value` CLI argument (a typo, or a missing prefix
  like `Dual.`) is ignored with a warning; the intended setting keeps its
  effective value. An unknown setting in an options file stops the run, and
  the C++ and Python APIs throw an exception. Don't trust that a flag "took"
  just because the run didn't error; confirm via the console header
  (`Running HiGHS 1.15.1...`, `Dual strategy: ... solver: HiGHS`) or
  `usedsettings.opt` that the solver/setting you intended is actually the
  one in effect.

- `createSetting(name, "", description)` does **not** create a string
  setting. A string literal is a `const char*`, and converting that to
  `bool` is a standard conversion while converting it to `std::string` is
  a user-defined one, so overload resolution picks the `bool` overload
  and silently creates a boolean setting. Reading it back with
  `getSetting<std::string>` then fails with "Setting ... not found",
  which reads like a missing `createSetting` call rather than a wrong
  one. Write `std::string()` for an empty default, as
  `Output.GAMS.AlternateSolutionsFile` does.

### Reproducing a bug found via the C++ test suite

- If a failure was first found through `ModelTest`/the C++ `Problem` API
  (not a `.gms`/`.osil`/`.nl` file), **reproduce it the same way** — don't
  hand-write an equivalent input file and assume it produces the identical
  `Problem` structure. A file reader's default bound handling, presolve, or
  field population can differ from the C++ API in ways that change the
  numeric outcome, even when every explicit setting matches.
- The fastest way to get an isolated, debuggable repro of a C++-API-found bug
  is a tiny standalone `.cpp` file that builds the `Problem` exactly as the
  test does and links against `libSHOTSolver.dylib`/`libSHOTTasks.a`/etc. —
  get the exact compile/link flags by touching `src/SHOT.cpp` and running
  `make VERBOSE=1 SHOT`, then reuse those flags for the new file. `Output.Debug.Enable=true`
  / `Output.Debug.Path=<dir>` work as `solver->updateSetting(...)` calls in
  such a program exactly like the CLI flags, so you get the full debug-file
  dump (“Debug file reference”) without touching the CLI at all.

### Tests that fail only in some Windows CI runs

- The Ipopt package for Windows contains Intel MKL, linked into `ipopt-3.dll`
  and `coinmumps-3.dll` and not exported, so `Primal.FixedInteger.NumberOfThreads`
  does not limit it. With another number of threads or another processor,
  MKL rounds differently, and on a badly scaled problem Ipopt can then return
  another status for the same NLP problem, so that SHOT continues on another
  path. `test/CMakeLists.txt` therefore runs the C++ tests on Windows with
  `MKL_CBWR=COMPATIBLE`, `MKL_NUM_THREADS=1` and `OMP_NUM_THREADS=1`.
- To find where two runs part, compare their debug logs line by line after
  removing the times: the first line that differs shows the solver that gave
  another result. Tests can write such a log to `build/Testing/Temporary/`,
  which the dependency workflow uploads.
- To reproduce another processor's path, run with `MKL_CBWR` set to
  `COMPATIBLE`, `SSE4_2`, `AVX2` or `AVX512`. A test that passes with each of
  them does not depend on the processor of the runner.
- Limit an NLP problem in a test by `Primal.FixedInteger.IterationLimit`
  rather than by time: Ipopt gets the time left as `max_wall_time` and the
  per-problem limit as `max_cpu_time` (before Ipopt 3.14, e.g., in Ubuntu
  24.04, the smallest one of them as `max_cpu_time`), so the status it stops
  with depends on the load of the runner.

### CppAD / numerical domain errors

- A crash mentioning CppAD and "nan" (`forward.hpp`, `subgraph_reverse.hpp`)
  is usually evaluating a nonlinear expression outside its domain (division
  by a variable that is zero, the gradient of a Euclidean-norm term at the
  origin, log of a negative number, etc.) — not a logic bug in SHOT's own
  code. Before patching individual call sites, check `ADFun::check_for_nan()`:
  the assertion that throws is wrapped in `#ifndef NDEBUG`, so it is
  compiled out entirely in release builds, which already rely on NaN
  flowing through silently to the several existing downstream NaN checks
  (`NLPSolverCuttingPlaneMinimax.cpp`, `MIPSolverBase::createHyperplaneTerms`).
  Calling `ADFunctions.check_for_nan(false)` once, in `Problem.cpp` right
  after `Dependent()`, is usually the correct, general fix — not scattered
  try/catch at every call site.

### Exception-handling pitfalls specific to this codebase

- Grep for `throw new` before assuming a `catch(const std::exception&)`
  will actually catch a thrown `SHOT::Exception` subclass. Some throw sites
  throw a heap-allocated *pointer* (`throw new X(...)`) instead of the
  exception object — a pointer never matches `catch(const std::exception&)`,
  so the exception propagates uncaught no matter how much catching you add
  upstream. Fix the throw site itself (`throw X(...)`, no `new`) before
  wrapping callers in try/catch.
- A `false`/silent-failure return from a `bool`-returning setup function
  (`setProblem()`, `createProblem()`, `selectStrategy()`) is very often
  ignored by its caller several layers up (e.g. `TaskCreateMIPProblem::run()`
  never checks `createProblem()`'s return value). `Solver::selectStrategy()`
  itself has an internal try/catch that swallows initialization exceptions
  and returns `false` rather than propagating them. So when a crash or
  assert happens deep inside a *second* use of an object (e.g. `solveProblem()`
  called well after construction, on an already-"successfully constructed"
  solver), don't assume construction actually succeeded just because nothing
  threw — walk backward through the chain of `bool` returns to find where a
  failure was silently dropped.

### Task-graph state (`SolutionStrategyMultiTree` and friends)

- `TaskHandler` is a flat, mutable "next task" pointer — any task can call
  `setNextTask()`, and fields like `Results::terminationReason` are not
  exclusively a "we've decided to stop" signal: some tasks (e.g.
  `TaskCheckPrimalStagnation`) reuse it as an internal marker for their own
  retry logic while redirecting elsewhere in the loop, not to
  `FinalizeSolution`. Before gating a task on a shared/global field like
  `terminationReason` or `isTerminated()`, grep every place that sets *and*
  reads it, not just the one call site of the bug you're chasing — an
  overly broad guard can silently break a legitimate internal loop instead
  of the one you meant to fix. If a task class is reused in two different
  structural roles (e.g. main-loop vs. `FinalizeSolution`-embedded),
  consider a constructor flag to scope the fix to the role that's actually
  broken, the way `TaskAddPrimalReductionCut`'s `isFinalAttempt` does.

### Nested/recursive solves (`NLPSolverSHOT`, `TaskPresolveInitialPOA`)

- Some code paths construct an entire second `Solver` internally
  (`NLPSolverSHOT` for the SHOT-as-NLP primal heuristic,
  `TaskPresolveInitialPOA`'s `POASolver`). These deliberately call
  `Problem::createCopy(..., copyAuxiliary=false)` and pass the *same*
  problem object as both `problem` and `reformulatedProblem` to
  `setProblem()`, which skips `TaskReformulateProblem` — this is
  intentional, not an oversight: reformulating would construct entirely
  new `Variable` objects, breaking the later `setVariableBounds()` /
  `fixVariables()` calls these classes rely on to mutate the *same*
  variables the nested solver actually solves against. "Just let it
  reformulate" looks like the natural fix for a nested-solve bug but
  silently breaks correctness (bounds mutated on a now-disconnected copy)
  instead of crashing, which is a worse failure mode. Grep for
  `setVariableBounds`/`fixVariables` calls on the same member before
  changing how a nested solve is initialized.

### False convergence (0 gap, wrong answer) vs. stalling

- A run that terminates with "globally optimal, gap 0" is not proof the
  answer is right — cross-check the reported objective against an
  independently hand-computed (or closed-form) optimum for small repro
  problems. This is the way to catch a bug that produces a plausible-looking,
  confidently-reported wrong number rather than an obvious crash or stall.
- When the reported value is wrong but the gap is 0, suspect an **invalid
  bound on a reformulated/auxiliary variable**, not just wrong constraint
  coefficients — check the `variables:` section of `reformulatedproblem.txt`
  and the `Bounds` section of `dualiter{N}_problem.lp`, not just the
  constraint rows. A too-tight box bound on an auxiliary variable silently
  removes the true optimum from the feasible region and produces a
  confident-but-wrong "optimal" report, since nothing about the *solve*
  itself looks wrong.
- Bounds derived from interval arithmetic (`getBounds()` and similar) are
  *expected* to be loose/conservative — a loose bound isn't itself a red
  flag. What's suspicious is a bound that's tighter than the true achievable
  range; check that the printed bound is a valid superset of the
  closed-form range, not that it's tight.

### "The dual problem is infeasible" on a feasible problem

- First make sure the problem really is feasible. Some MINLPLib instances,
  e.g. `ball_mk*`, are infeasible by construction, and on a nonconvex problem
  the cuts may cut away the feasible region, which SHOT reports as
  `InfeasibleLocal` ("globality could not be verified"). If a global solver
  (e.g. BARON through GAMS) finds a feasible point, or SHOT does with some
  settings, the infeasibility is wrong.
- If the first dual problem is already infeasible, before any cut, suspect
  the bound tightening: rerun with
  `Presolve.FeasibilityBased.Use=false`, and with
  `Presolve.FeasibilityBased.UseNonlinear=false` to see if the
  nonlinear constraints are the cause.
- To find the invalid bound, take a feasible point (`primal_solpt*.txt` from a
  run without the bound tightening) and compare it with the bounds in the
  `variables:` section of `originalproblem.txt` from a run with it, which is
  written after the bound tightening. The first tightening that excludes the
  point is the one to look at; `Output.Console.LogLevel=1` (debug) prints
  every tightened bound, but not the constraint, so a breakpoint in
  `Variable::tightenBounds` with a condition on the variable name and a
  backtrace is the quickest way to find the constraint and the bound.
- Rounding errors in interval arithmetic matter most for discrete variables:
  their tightened bounds are rounded to integers, so a lower bound of `1e-8`,
  e.g. the square root of a lower bound of `1e-16` of `sqr(b)` in
  `sqr(b)/(c - x + d*b)`, would make a binary one. The bounds are therefore
  only rounded past an integer by more than `1e-5`. This made
  `routingdelay_proj` infeasible.
- Look for `Removing the artificial bounds of variable` in the debug log.
  Artificial bounds (e.g. `[-1000,1000]` for an unbounded integer variable
  from AMPL) are removed when a dual solution is at one. An integer cut for
  such a variable would then have a big-M of about `1e50` (rows `IC*_2`/`IC*_3`
  in `dualiter*_problem.lp`), with which Cbc and CPLEX reported the dual
  problem infeasible, so `MIPSolverBase::canCreateIntegerCut` skips the cut
  when a variable that is not at a bound has bounds beyond
  `Model.Variables.Integer.MinimumLowerBound`/`MaximumUpperBound` (debug
  message `Integer cut not added: ... no usable big-M`). A cut that would
  use an artificial bound, i.e., with a general integer variable at one or
  between bounds of which one is artificial, is skipped as well (`it would
  use an artificial bound`): rows created with it would still exclude the
  values past the bound after it is removed. A bound that
  presolve has tightened from the constraints is no longer artificial, but
  until a fix in `Problem::copyTightenedBoundsTo` the flag was kept in the
  original problem, so the bounds were removed at a valid bound. This gave
  `Solver_43` with Cbc a wrong primal bound.
  Do not derive bounds of other variables from an artificial bound, since they
  remain when it is removed: `ScopedArtificialBoundRelaxation` makes the
  artificial bounds infinite during feasibility-based bound tightening, when
  the convexity of the functions is determined in `Problem::updateProperties`,
  while `TaskReformulateProblem` creates the reformulated problem, and when the
  cutoff is calculated from the bounds of the objective function.
  After the removal, the solutions of the dual problem can have values of up to
  `1e20`. If a function is infinite there, the cut is generated closer to a
  finite point (`DualSolver::findHyperplaneGenerationPoint`), since the same
  solution is otherwise repeated (`No point found where a hyperplane can be
  generated`). The MIP solvers can also report such a problem as infeasible
  although it is not. To check this, solve the last `dualiter*_problem.lp` with
  another solver or with `NumericFocus=3`. After a
  removal, the solvers are therefore used differently: Gurobi's status `CUTOFF`
  is confirmed (`mustInfeasibilityBeConfirmed`), an infeasibility from Cbc is
  confirmed without the argument `-cutoff`, since Clp's dual objective value is
  wrong if an objective coefficient is smaller than the dual tolerance, and
  SCIP's `numerics/epsilon` is smaller, since SCIP removes the coefficients
  below it. HiGHS removes coefficients below `small_matrix_value`, `1e-9` by
  default. It compares this value with the coefficients after the row has been
  scaled so that the largest one is about 1, also without presolve, and does
  not consider the bounds of the variable. The term `0.002 y` was therefore
  removed from a cut with the coefficient `1.75e8` although `y` was about
  `1e10`, and HiGHS reported a feasible problem as infeasible. The LP relaxation
  is not affected, so an infeasible MIP problem with a feasible relaxation and
  coefficients of very different magnitudes is a sign of this. The smallest
  value allowed, `1e-12`, does not help in general: feasible problems can still
  be reported as infeasible, and HiGHS also uses it as a tolerance in its MIP
  solver, which makes it more sensitive to rounding errors in the cuts.
  `MIPSolverHighs::replaceSmallCoefficients()` therefore
  replaces the small coefficients so that the row is only relaxed. This is
  always done for a variable with finite bounds, also if the row becomes much
  weaker. The coefficients of a free variable, and in an equality those of a
  variable without one of its bounds, are not changed, so HiGHS can still remove
  them. HiGHS can also report a feasible
  problem with integer values of about `1e10` as infeasible, and this value
  does not help then.
- **Very large finite bounds, e.g., `1e11`, can make HiGHS report a feasible MIP
  problem as infeasible, also without small coefficients.** Two
  equalities with coefficients between 0.17 and 1 and one unused binary variable
  are enough. HiGHS solves the same problem as an LP problem, so test with the
  discrete variables and not only the relaxation. `MIPSolverHighs` therefore
  solves such a problem again with `user_bound_scale`. The values in the MIP
  callbacks of HiGHS are then scaled, but not those of the final solution. The
  scaling must not be too strong: when an interval of length one became smaller
  than the feasibility tolerance, HiGHS reported the problem as infeasible again.
- **A continuous variable with a very narrow interval, e.g., `[0, 4e-11]` from
  bound tightening, can make HiGHS report a feasible problem as infeasible.**
  With a MIP start, HiGHS instead returns the start as the optimal solution
  without a dual bound, and SHOT can then stop with a wrong optimum. An interval
  as narrow as the feasibility tolerance (1e-6) can have the same effect, also
  without presolve. Such intervals are therefore widened to 1e-5 in the MIP
  solver (`MIPSolverBase::widenNarrowInterval`). They are not widened in the
  bound tightening itself, where this changed how rounding errors spread through
  equality constraints, so that a feasible problem was reported as infeasible.
- `REP-F-*` lines in the iteration table are failed repairs. To see whether
  the cuts or something else make the dual problem infeasible, take the
  infeasible `dualiter*_problem.lp` and solve it without the rows whose names
  start with `H_` (the hyperplane cuts), e.g., with gurobipy, and compute an
  IIS. On `crudeoil_li06` with HiGHS, the conditional probing rows (#431)
  only changed the search path: the problem without them was still
  infeasible, without the cuts it was feasible. HiGHS's feasibility
  relaxation, a MIP problem, found no solution within the 10 s repair time
  limit (Gurobi needed 4.7 s), so every repair failed and SHOT stopped
  without a primal solution. A failed repair now removes the cuts of the
  nonconvex constraints (`REP-FRESET`), within
  `Dual.MIP.InfeasibilityRepair.CutResetLimit`. The relaxation of the
  continuous problem instead of the MIP problem does not help: once the LP
  relaxation is feasible, it relaxes nothing.
- The cuts of the nonconvex constraints are also removed after
  `Dual.MIP.InfeasibilityRepair.RepairsBeforeCutReset` (2) repairs without a
  primal improvement, so that every third infeasible dual problem gives a
  `REP-RESET` instead of a repair. This used to be a loop detection: the
  solution points of the current iteration were compared with those of the
  last feasible one. An infeasible iteration has none, so it always found a
  loop. With the comparison done right, on 24 nonconvex instances with HiGHS
  and Gurobi, the last dual solution never repeated a solution from before
  the previous repair: at least one binary variable always differed. The
  repairs go on with new solutions and cuts, not the same ones. Without the
  resets, SHOT found no primal solution in 60 s on `crudeoil_li01` and
  `multiplants_stg1` with HiGHS and `waternd_shamir` with both. `ex1252`
  ended with a worse one, and `batch_nc`, `blend029` and `eniplac` stopped
  much later with the same one. So the count is the rule, not a stand-in for
  a loop check.
- Without a primal solution, the counters never restart, and after
  `CutResetLimit` resets no objective reduction cut (`REP-LOOP`) can be added,
  so the repairs go on. SHOT used to stop when one of them failed or
  `IterationLimit` repairs were reached, and reported the problem as
  infeasible, although the dual problem still contained cuts of the nonconvex
  constraints. In 60 s runs, this happened to the feasible
  `chp_shorttermplan2d`, `waternd_fosspoly0` and `waternd_hanoi` with Gurobi
  and `waternd_blacksburg` with HiGHS, and with other values of
  `RepairsBeforeCutReset` to `watersbp` and `waternd_shamir`. The cuts are now
  removed again in that case (`REP-FRESET`, or `REP-RESET` after
  `IterationLimit` repairs), and SHOT only stops as infeasible when there are
  none left (`... with no cuts of nonconvex constraints to remove`). The four
  instances then run until the time limit, or until no more cuts are added,
  still without a primal solution. The infeasible `gastrans582_freezing27`
  stops as before, after 16 s with Gurobi, since its dual problem has no such
  cuts.

### Unbounded initial relaxations and square bounds

- A bounded quadratic feasible region can have an unbounded first LP relaxation
  when the MIP solver does not handle quadratics itself (Cbc, HiGHS). For
  `x^2/9 + y^2 <= 1` with free `x` and `y`, check the bound tightening output:
  it should give `x in [-3,3]` and `y in [-1,1]`. Inverting a square must keep
  both signs when the variable's domain contains zero.
- Interval bound propagation happily turns the `1e50` sentinel of an unbounded
  variable into finite-looking bounds, e.g. `x in [-1e25,1e25]` from
  `x^2 + z <= 1` with free `z`. Such a bound is useless, and it hides that the
  variable is unbounded from `Variable::isUnbounded()`, so the unbounded dual
  problem handling below skips it. Look for bounds of magnitude `1e20`–`1e50`
  in the bound tightening output.
- When the dual problem is unbounded, the Cbc and HiGHS backends temporarily
  bound the unbounded objective variables
  (`MIPSolverBase::getTemporaryBoundsForUnboundedVariable`) and solve again to
  get a point to generate cuts in. Run with
  `Presolve.FeasibilityBased.Use=false` to exercise this path, and
  look for `dualiter*_unbounded.lp` in the debug directory (Cbc). LP solvers
  treat values from `1e20` as infinite, so larger temporary bounds do not help,
  and cuts for square terms generated at points far away are badly scaled.
- Changing bounds or costs discards the solution in Gurobi and HiGHS, so the
  temporary changes are only undone at the start of the next solve. The
  objective value of that solve is not a dual bound; it is ignored since
  `hasInfeasibilityRepairBeenPerformed` is set.
- A cut for a nonconvex constraint can cut away the whole domain, after which
  the infeasibility repair admits the same point again and SHOT terminates
  since no additional cuts can be added. That does not mean the problem is
  infeasible. The final polish (`Primal.PolishSolution`) then still solves an
  NLP problem from the last dual solution, also without a primal solution;
  check `primalnlp*_warmstart_*` in the debug directory to see that it ran.

### Large dense quadratics (thousands of variables, millions of terms)

- A run that never leaves `TaskReformulateProblem` (no "Interior point search"
  section printed) is usually quadratic-time work over the terms, not a
  stuck solver. Use `sample <pid> 10` on macOS: in a Release build the hot
  loop is often inlined, so read the return address in the leaf frame with
  `lldb -b -o 'disassemble -n <function>'` to see which call it follows.

### `--convex` on instances that are not convex

- `Model.Convexity.AssumeConvex` makes SHOT generate cuts for every
  constraint, so an instance that is only nearly convex can give a dual bound
  that is worse than the optimum, with no other sign of trouble. Before
  debugging such a result, compute the eigenvalues of the quadratic
  constraints from `originalproblem.txt` (e.g. with numpy) and compare the
  smallest one with `Model.Convexity.Quadratics.EigenValueTolerance`, or rerun
  without `--convex` and see whether SHOT reports nonconvex constraints.
- To find where an invalid dual bound comes from, take a known optimal
  solution (e.g. `primal_solpt{N}.txt` from a run with another solver
  combination), add rows fixing the original variables to it before the
  `bounds` section of each `dualiter{N}_problem.lp`, and solve them with
  `build/bin/highs --model_file <file>`. If every problem stays feasible with
  an objective at least as good as the optimum, no cut is invalid, and the
  MIP solver's own solve is wrong: solve the unchanged file standalone, then
  add the MIP start (`dualiter{N}_mipstart.txt`, via `--read_solution_file`)
  and the options SHOT sets in `initializeSolverSettings()` one at a time.
- A nonconvex constraint does not by itself explain an invalid dual bound: it
  can be redundant, and its cuts can still be valid for the feasible set (e.g.
  `-(mu^T x)^2 <= z` next to `(mu^T x)^2 <= z`). Remove the constraint from a
  copy of the model and rerun before blaming it.

### Convex sets with nonconvex functions

- A constraint can describe a convex set although its function is not
  convex, e.g. the rotated second-order cone `x^2 - y*z <= 0` with
  `y, z >= 0`, whose function has the Hessian eigenvalues 2, 1 and -1. Do not
  mark such a constraint as convex in `properties.convexity`. ESH, ECP, the
  polyhedral outer approximation of the bound tightening, the interior-point
  LP and `DualSolver` take gradient cuts of the function of every constraint
  marked convex, and these cuts are only valid at points on the boundary:
  at `x = 1, y = z = 0` the cut is `2x <= 1`, which cuts off the feasible
  point `x = y = z = 1`. Rewrite the constraint in the reformulated problem
  instead, with a function that is convex, as
  `TaskReformulateProblem::reformulateSecondOrderCone` does with a Euclidean
  norm, so that the original problem stays nonconvex and the cuts come from
  the convex function.

### Equality constraints and ranges

- A constraint with both bounds, `L <= f(x) <= U`, is one constraint in the
  original problem (`originalproblem.txt`), whatever its class. Only a
  constraint with just a lower bound is rewritten there, as `-f(x) <= -L`.
  The NLP solvers called for the original problem therefore get an equality
  constraint as one row with equal bounds. The default of
  `Primal.FixedInteger.SourceProblem` is the reformulated problem, where
  they get the two inequality constraints instead: with equality
  constraints, Ipopt found much worse local solutions for, e.g., pooling
  problems (and better ones for a few others, so the setting is worth
  trying when the primal solutions are poor). For nonconvex problems, the
  recommended value solves the NLP problem on both. NLP solvers in GAMS
  always use the original problem.
- In the reformulated problem (`reformulatedproblem.txt`) a nonlinear
  constraint with both bounds is two constraints: `<name>` is `f(x) <= U`
  and `<name>_rf` is `-f(x) <= -L`. The `_rf` constraints come after the
  other constraints from the original problem, in the same order, and the
  ones of the auxiliary equality constraints (`s_blcc_*_rf`) are last. The number of
  constraints and their indexes thus differ between the two problems; match
  constraints by name, never by index. Linear constraints keep both bounds,
  and so do quadratic ones when the MIP solver gets nonconvex quadratic
  constraints (Gurobi with `Model.Reformulation.Quadratics.Strategy` 3).
- Since `<name>_rf` has the negated terms of `<name>`, the two sides of one
  constraint reach the reformulation as sums of opposite sign. A
  reformulation that shares auxiliary variables between equal sums, keyed by
  their terms and coefficients, only shares them between the two sides if
  it normalizes the sign first; otherwise it creates every auxiliary
  variable twice (the factored binary monomials do this: the first
  coefficient of a plan is made positive). Tests that compare the
  reformulated with the original problem must also count `<name>_rf` as an
  original constraint, and compare the larger normalized value of the two
  sides with that of the original constraint (`CheckAuxiliaryVariableValues`
  in `test/SolverTest.cpp`); matched by name only, the lower side looks like
  a violated auxiliary constraint.
- The constraint is rewritten **before** its terms are partitioned, in
  `TaskReformulateProblem::reformulateConstraints()`. An auxiliary variable
  `w` from a partitioning is only bounded from one direction, by
  `g(x) - w <= 0`, which is a valid reformulation of `... + g(x) <= U` but
  not of `L <= ... + g(x)`: there `w` can take any value up to its upper
  bound, and the lower bound no longer restricts `x`. Symptoms are a dual
  solution point that fulfills the reformulated problem but violates an
  equality constraint of the original one by a lot, in every iteration, and
  no primal solution. `reformulateConstraint()` asserts that a constraint
  reaching the partitioning has no lower bound, and a debug build checks
  after the reformulation that no nonlinear constraint has one. For the same
  reason a square with a negative coefficient does not get a `s_sq_*`
  variable.
- A hyperplane is generated for the side of the constraint that is violated
  in the point (`MIPSolverBase::createHyperplaneTerms()`,
  `TaskSelectHyperplanesESH`), which is decided by the exact test
  `f(x) >= L`. This is only safe for constraints with one bound: for an
  equality constraint with a convex function, a point from the root search
  with `f(x)` marginally below `U` gives the cut for `L <= f(x)`, which cuts
  off feasible points. Do not pass a constraint of the original problem
  with both bounds as the source of a hyperplane; the initial outer
  approximation (`TaskPresolveInitialPOA::createPOA()`) uses the
  constraints of the convex relaxation, which has the convex side only.
- An NLP problem for the original problem can have as many equality
  constraints as free variables, e.g. with complementarity constraints or
  after the integer variables are fixed. Ipopt solves it as a system of
  equations and ends with `FEASIBLE_POINT_FOUND` instead of `SUCCESS`. Any
  status that `solveProblemInstance()` maps to a feasible or optimal
  solution must also store the point in
  `IpoptProblem::finalize_solution()`; otherwise an empty point becomes a
  primal candidate (assertion on `point.size()` in
  `ObjectiveFunction.cpp`).
- `properties.functionConvexity` is the convexity of `f`, and
  `properties.convexity` that of the constraint. A convex function in an
  equality constraint gives `functionConvexity == Convex` and
  `convexity == Nonconvex`. `Problem::createCopy()` with `convexityRelaxed`
  uses the former to keep `f(x) <= U` (convex `f`) or `L <= f(x)` (concave
  `f`) of a nonconvex constraint.
- `Problem::add(NumericConstraintPtr)` chooses the list (linear, quadratic or
  nonlinear) from the properties of the constraint, which are not set for a
  constraint that was just created. A `NonlinearConstraint` with only
  quadratic terms added through a `NumericConstraintPtr` ends up among the
  quadratic constraints and is given to the MIP solver ("Quadratic
  constraints not yet implemented in HiGHS interface"). Add it through its
  own pointer type, or set the classification first.

### Cuts that are invalid by a rounding error

On small service system design problems with cones for `y >= x/(1 - x)`, where
`y` has no upper bound, the dual bound was sometimes more than twice the optimal
value. Some cuts had been generated in points where `y` was between `1e6` and
`1e12`. The right-hand side of such a cut is a small difference of terms of that
size, so it was between -1e-10 and -6e-5 instead of 0. The cut is then not
fulfilled when its other variables are zero, and even the smallest of these
errors could make presolve in the MIP solver fix variables incorrectly.

- `Output.Debug.ReferenceSolution` does not report the smallest violations. If
  only the dual bound is reported, look for cuts with very small negative
  right-hand sides in `dualiter<N>_problem.lp`, set these to zero and solve the
  problem again with the MIP solver.
- Different optimal values with different random seeds or MIP solvers are a sign
  of this, and not necessarily of an error in the MIP solver.

### A feasible dual problem that is infeasible only in one MIP solver

If the dual bound is wrong with one MIP solver but valid with another, and
`Output.Debug.ReferenceSolution` reports only the dual bound, the error can be in
how the MIP solver handles the problem, and not in a cut or bound from SHOT. One
cause was HiGHS removing small coefficients without relaxing the rows.

- Solve the exported `dualiter<N>_problem.mps` with another MIP solver, and with
  the variables fixed to the reference, before looking for an invalid cut or
  bound.
- If the problem is valid, remove rows of one kind at a time, and then halves of
  the remaining rows, as long as the result is still wrong. This takes seconds,
  since a falsely infeasible problem is usually solved in the root node.

### Invalid single-tree bounds that are not caused by invalid cuts

On sssd15-08 (convex), Gurobi single-tree with ESH and
`Subsolver.Gurobi.NumericFocus=1` ends "optimal" at 568530 (optimum
562618). Checking every cut against a near-optimal feasible point showed
none that cuts it off, and solving `singletree_problem_with_lazycuts.lp`
offline gave valid bounds with NumericFocus 0 and 1 (562601 and 561881). So
the wrong bound only arises when the same cuts are added as lazy constraints
in Gurobi's tree search. The model is badly scaled (cut coefficients from
3e-13 to 9e4, a cutoff right-hand side of 7.5e55), and NumericFocus alone
shifts the optimum of the same model by 0.13 %. When a single-tree bound is
invalid, first rule out the cuts this way, before looking for a bug in the
cut generation.

### Verification discipline

- `InstanceTest`'s solver combinations are a fixed, hand-registered list in
  a `switch` (`test/InstanceTest.cpp`) — not every theoretically valid
  `Dual.MIP.Solver` × `Primal.FixedInteger.Solver` pairing is actually
  tested. "All instance tests pass" only means the *registered* combos
  pass; check the switch statement before trusting that a specific pairing
  has ever been exercised. Adding an untested combo is a cheap, high-yield
  way to find real bugs.
- A fix that stops a crash is not the same as a fix that makes the instance
  solve correctly — check both separately. `[WARN] no primal solution`, or
  an objective far from the instance's expected value in `instances.json`,
  after a crash fix usually means there's a second, often pre-existing,
  issue; don't conflate "no longer crashes" with "now works."
- Any change to shared, widely-reused numerical machinery (the
  interior-point/cutting-plane search in `NLPSolverCuttingPlaneMinimax.cpp`,
  the CppAD tape, anything touched by many call paths) needs a full
  `InstanceTest` regression sweep across *all* registered combos, not just
  the instance you're fixing — its blast radius is the whole suite. A
  targeted change that "fixes" one instance can silently break others.
- SHOT routes the same logical problem through materially different code
  paths depending on `Dual.MIP.Solver`'s capabilities (native quadratics
  support, single-tree callback support, etc. — see “Solution strategies”). A bug
  confined to one path is completely invisible if you only ever test with
  the default solver. When a fix "doesn't seem to help," or a suspected bug
  "won't reproduce," try it under each of Cbc/HiGHS/Gurobi/Cplex (whichever
  are compiled in) before concluding either way.
- If the problem has a quadratic part and the bug is suspected to be
  related to it, also try toggling `Model.Reformulation.Quadratics.Strategy`
  between letting Gurobi/Cplex handle the quadratic terms natively and
  forcing them through the generic nonlinear/hyperplane-cut path — a bug
  specific to native quadratic handling will only show up in one of the two
  configurations, and testing only the default for a given solver can miss it
  entirely.
- A change that is only meant to be faster or tidier can be *proved* to leave
  behaviour alone instead of argued about, using the whole-problem dumps as an
  oracle. Dump `reformulatedproblem.txt` for a set of instances and, since the
  reformulation has several branches, once per setting that selects them
  (`Model.Reformulation.Quadratics.Decomposition.Method` 0/1/2 and
  `Model.Reformulation.Constraint.PartitionNonlinearTerms`). Then put the one
  changed file back with `git show HEAD:<file> > <file>`, rebuild, dump into a
  second directory, restore your version, and `diff -rq` the two trees.
  `Termination.TimeLimit=1` is enough, since the dumps are written before the
  solve. Checksum the file after restoring it, so you know your version came
  back.
- Before making a per-element operation more expensive, grep for callers inside
  a loop. `LinearObjectiveFunction::add(term)` was changed to merge duplicates,
  for consistency with `LinearConstraint::add(term)`, which turned the loop in
  `ModelingSystemGAMS::copyQuadraticTerms` over every quadratic term of the
  objective into quadratic-time work. The term containers in `src/Model/Terms.h`
  search all existing terms on a single `add`, so one call costs the size of the
  container.
- A model property that is wrong but only sometimes is often a cached value that
  nobody invalidated. `Terms` caches `convexity` and `monotonicity`, and the
  quadratic terms also cache a gradient structure and Hessian; `add()` resets
  them, the inherited `push_back` does not. When a convexity or a bound looks
  right on a fresh problem and wrong after a reformulation, look for a
  `push_back` on a term container that should have been an `add` or should have
  been followed by `invalidateProperties()`.
- To reproduce what a MIP solver did, solve `dualiter{N}_problem.mps` from
  the debug directory, not the `.lp` file: the LP format rounds the
  coefficients, which can be enough to change the result. In one case,
  Gurobi 10.0.3 ended with a sub-optimal barrier result on the `.mps` file,
  as in SHOT, but solved the `.lp` file to optimality. Also compare the
  solver version: 11.0.1 and 13.0.1 solved the same `.mps` file.

### Fast, targeted crash diagnosis

- Reach for `lldb -b -s <script>` early, not after several rounds of
  `fprintf`/rebuild. A batch script with
  `breakpoint set --func-regex <ExceptionClassName>` (for an uncaught
  exception) or `breakpoint set --file X.cpp --line N` (for a specific
  `assert`), followed by `run ...` and `bt`, gets a definitive, full-frame
  stack trace in one pass — far faster than iterating on print statements
  across multiple rebuild cycles. Note macOS has no `timeout` shell
  command; use the Bash tool's own timeout parameter, `lldb -b` batch mode
  (which exits on its own), or background the process and poll instead.

### Debug vs. Release builds change which crashes you can even see

- Bundled third-party solver libraries often carry their own internal
  consistency `assert()`s that are compiled out under `NDEBUG` in a Release
  build. Check `CMAKE_BUILD_TYPE` in `CMakeCache.txt` before concluding a fix
  "still doesn't work" — if a fix resolves a crash on some instances but a
  different instance now aborts inside a dependency's own assert, rebuild a
  Release configuration and re-run the same failing case there before
  treating it as a blocking regression (note a fresh CMake configure may
  default to a different generator, e.g. Makefiles instead of Ninja — check
  `CMAKE_GENERATOR` in the new cache). The underlying data-quality issue is
  usually still worth fixing regardless, since a Release build wouldn't
  crash but could still silently produce a worse or wrong result — but it
  changes how urgently the assert failure needs to block shipping.

## If this doc is stale

File names and which task writes them are derived from the source and can
drift as SHOT evolves. If a described file is missing or looks different,
search `src/` with `rg` for `Output.Debug.Enable` to find all debug-output call sites,
or specifically for `Utilities::writeStringToFile` and
`Utilities::saveVariablePointVectorToFile` calls (the two generic writers
most debug files go through) to see current behavior.
