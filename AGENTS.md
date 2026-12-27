# SHOT

SHOT is an open-source MINLP solver written in C++ (COIN-OR project). See
`README.md` and `docs/` for additional documentation.

## Building SHOT

SHOT compiles on Linux and macOS, and natively on Windows x64 with MSVC or
MinGW-w64.
WSL remains an alternative on Windows. For cloning/submodules, dependency installation
(Cbc/Ipopt/HiGHS/GAMS/CPLEX/Gurobi), CMake options, and building, see
[docs/CompilationInstructions.md](docs/CompilationInstructions.md).

## Running SHOT

```bash
./SHOT problemfile [ARGUMENTS] [OPTIONS]
```

For the full set of command-line switches (including which problem file
formats a given build supports), see
[docs/CommandLineUsage.md](docs/CommandLineUsage.md).

## Callbacks

SHOT calls user callbacks (C++ and Python) at locations in the solution
process given by `E_CallbackLocation`. Each location has its own context class
in `src/Callback.h`. For the locations, the rules for actions, termination and
failures, and the checklist for adding a location, see
[docs/Callbacks.md](docs/Callbacks.md).

## Debugging SHOT

To debug solver behavior (wrong bounds, missing solutions, unexpected
reformulations, stalled convergence), run with the built-in debug-output
mechanism and verbose console logging:

```bash
./SHOT problemfile --debug=<directory> Output.Console.Iteration.Detail=0
```

This writes per-iteration intermediate problems and solution points to
`<directory>`. With a known solution, add `--evaluate-point=<solution>` to
get the value and violation of every variable and constraint in
`point_evaluation.csv`, or `Output.Debug.ReferenceSolution=<solution>` to
find the first bound, reformulation, cut or dual bound that cuts it off; read
these files rather than the console report. For the debug file reference, the solution strategies and a
step-by-step debugging workflow, see
[docs/DebuggingSHOT.md](docs/DebuggingSHOT.md). For developer notes — how
to use the automated test suite (`test_runner`, `InstanceTest`) to
reproduce/isolate a regression, and lessons from earlier debugging sessions
(settings pitfalls, false convergence, infeasible dual problems, equality
constraints, invalid single-tree bounds, crash diagnosis) — see
[docs/DeveloperDebugging.md](docs/DeveloperDebugging.md); add new lessons
there. [docs/UnderstandingOutput.md](docs/UnderstandingOutput.md) explains
the iteration columns, labels, bounds and gaps in the console output.

## Code and tests

- Use the pinned tools through `scripts/format.py --apply` and `--check`;
  installation and file scope are documented in `CONTRIBUTING.md`.
- Match the surrounding spacing between logical blocks as well as
  `.clang-format` and `.cmake-format`. Add a blank line before an `if`
  statement when other code precedes it in the same block; no extra blank
  line is needed when it starts the block. Put `else if` and `else` on their
  own lines after the preceding branch. Separate a completed control-flow
  block from a following `return` with a blank line.
- Do not use raw pointers. Use the shared pointers of the model
  (`VariablePtr`, `NumericConstraintPtr`, ...), also in casts
  (`std::static_pointer_cast`, `std::dynamic_pointer_cast`) and as keys of
  maps and sets.
- Do not name test instances (MINLPLib, QPLIB, ...) in code comments;
  describe the case in general terms, e.g., "a square of a variable with a
  negative lower bound". Instance names belong in commit messages, PRs,
  docs and tests.
- Settings names are case-sensitive. An unknown setting is an exception
  in the C++ and Python API, an error that stops SHOT in an options file,
  and a warning on the command line. Keep this rather than matching names
  case-insensitively or having the API return a status.
- Define public settings in `src/SolverSettings.cpp`, in every build, also
  for backends that are not compiled in; `verifySettings()` warns when these
  are set to another value than the default. Register recommended values,
  e.g., for nonconvex problems, with `Settings::addConditionalValue()` beside
  the setting.
- Create solvers in tests with `createTestSolver()` from
  `test/TestSolverCommon.h`. A test that solves without selecting a MIP
  solver goes into `SHOT_TEST_MIP_SOLVER_TESTS` in `test/CMakeLists.txt`, so
  that it is run with every compiled MIP solver (see
  [docs/DeveloperDebugging.md](docs/DeveloperDebugging.md)).
- When testing a reformulation, use at least two terms of the reformulated
  kind that share variables, so that merging terms and sharing auxiliary
  variables are tested too.
- Test parts are numbered in the `switch` of each test file and in
  `test/CMakeLists.txt`, so parallel branches often take the same number.
  Before opening a PR, rebase on master, renumber a new part after the
  last one there, and check `git merge-tree --write-tree origin/master HEAD`
  for conflicts.
- Before pushing, build with `-DSHOT_WARNINGS_AS_ERRORS=ON`, as the CI does
  (see the strict development build in
  [docs/CompilationInstructions.md](docs/CompilationInstructions.md)). The
  default build does not stop on warnings, so, e.g., a `break` lost when
  resolving a rebase conflict passes all local tests and fails only in the
  CI. Leave `SHOT_EXTRA_WARNINGS` off for this check; master does not build
  without warnings with it.

## Benchmarking

Compare performance on a Release build with `Dual.MIP.NumberOfThreads=1`
and `OPENBLAS_NUM_THREADS=1` (Ipopt's and MUMPS's OpenBLAS otherwise uses
all cores), and run the instances one at a time. Runs limited by time are
not reproducible; compare with the same limits, solver versions and
hardware.

## Contributing

Follow [CONTRIBUTING.md](CONTRIBUTING.md) for branch names, PR titles and
validation. Ask for explicit approval before each commit or amend. An
instruction to implement a change is not approval to merge, push tags or
publish packages.
