# Callbacks

SHOT calls user callbacks at a number of locations in the solution process. A callback is a single function
`void(CallbackContext&)` in C++, or `fn(ctx)` in Python, registered for one or several locations. The context tells
the callback where it is called, holds the state of the solver, and has the actions available at that location.

## Registering a callback

C++:

```cpp
#include "Solver.h"

auto solver = std::make_unique<SHOT::Solver>();

// One callback for two locations
int handle = solver->registerCallback(
    E_CallbackLocation::PrimalCandidateCheck | E_CallbackLocation::TerminationCheck,
    [](CallbackContext& context)
    {
        if(auto candidate = context.as<PrimalCandidateCheckContext>(); candidate && candidate->getObjectiveValue() > 5.0)
            candidate->rejectCandidate();

        if(context.getElapsedTime() > 60.0)
            context.terminate();
    });

// A callback for the location of a context class
solver->registerCallback<NewPrimalSolutionContext>(
    [](NewPrimalSolutionContext& solution) { std::cout << solution.getObjectiveValue() << '\n'; });

solver->removeCallback(handle);
```

Python:

```python
L = SHOTpy.CallbackLocation

def callback(ctx):
    if isinstance(ctx, SHOTpy.PrimalCandidateCheckContext) and ctx.objectiveValue > 5.0:
        ctx.rejectCandidate()
    if ctx.elapsedTime > 60.0:
        ctx.terminate()

handle = solver.registerCallback(L.PrimalCandidateCheck | L.TerminationCheck, callback)
solver.removeCallback(handle)
```

In Python, the locations can also be given as a list, e.g., `[L.PrimalCandidateCheck, L.TerminationCheck]`. The
callback receives the context class of the location, and its return value is ignored.

- Callbacks can be registered before or after `setProblem()`, but not while `solveProblem()` runs: registering or
  removing a callback then throws (`RuntimeError` in Python).
- Register callbacks before `setProblem()` to observe starting-point candidates and solutions accepted during model loading.
- Several callbacks can be registered for the same location. They are called in the order they were registered.

## Locations

| Location | Context class | Where it is called | Strategies | Points | Actions |
|---|---|---|---|---|---|
| `InteriorPointSearch` | `InteriorPointSearchContext` | `TaskFindInteriorPoint`, after checking existing points or completing the internal search (including failure to find a point), or instead of it with `Dual.ESH.InteriorPoint.Strategy` = OnlyExternal | Multi-tree, single-tree, NLP; ESH cut strategy and nonlinear constraints only | `getInteriorPoints()`: reformulated | `setInteriorPoints(points)` |
| `DualBoundUpdate` | `DualBoundUpdateContext` | `TaskUpdateExternalDualBound`, before the first dual problem and once per iteration; before and after the direct MILP/MIQCQP solve; the CPLEX and Gurobi single-tree callbacks | Multi-tree, single-tree, NLP, direct MILP/MIQCQP | – | `setDualBound(value)` |
| `PrimalCandidateSearch` | `PrimalCandidateSearchContext` | `TaskSelectPrimalCandidatesFromExternalSource`, before the first dual solve, once per iteration and when the solution is finalized; before and after the direct MILP/MIQCQP solve; the CPLEX and Gurobi single-tree callbacks | Multi-tree, single-tree, NLP, direct MILP/MIQCQP | – | `addPrimalSolution(point)` |
| `PrimalCandidateCheck` | `PrimalCandidateCheckContext` | `PrimalSolver::checkPrimalSolutionCandidates`, for each candidate before it is checked | All | `getPoint()`: original | `rejectCandidate()` |
| `NewPrimalSolution` | `NewPrimalSolutionContext` | `Results::addPrimalSolution`, after a solution has been stored | All | `getPoint()`: original | – |
| `BoundsUpdated` | `BoundsUpdatedContext` | After a primal, current dual, or global dual bound changes during the solve | All | – | – |
| `TerminationCheck` | `TerminationCheckContext` | `TaskCheckUserTermination`, once per iteration; the termination checks inside the MIP solvers (Cbc, CPLEX, Gurobi, HiGHS, SCIP) and the single-tree callbacks | All | – | – |
| `HyperplaneSelection` | `HyperplaneSelectionContext` | `TaskSelectHyperplanesExternal`, before the first dual solve and before gap checks for multi-tree MILPs; after SHOT selects its own hyperplanes for other iterative models; the single-tree callbacks | Multi-tree, single-tree, NLP | `getSolutionPoints()`: reformulated | `addHyperplane(hyperplane)` |
| `BoundTightening` | `BoundTighteningContext` | `TaskBoundTighteningCallback` in the presolve (`PresolveStrategy`) in `setProblem()`, after the bound tightening of the original problem and again after that of the reformulated problem | All | – | `setVariableBounds(index, lower, upper)`, `setVariableBounds(lowers, uppers)` |
| `Presolve` | `PresolveContext` | `TaskPresolveCallback` in each round of the presolve reductions of the original problem in `setProblem()`, after SHOT's own reductions | All | – | `setVariableBounds(index, lower, upper, guarantee)`, `fixVariable(index, value, guarantee)`, `removeConstraint(index)`, `removeConstraintSide(index, side)`, `addLinearConstraint(indexes, coefficients, lower, upper, guarantee)`, `substituteVariable(index, representative, factor, offset)` |

`BoundTightening` is called twice in `setProblem()`, so the callback must be registered before it: first for the
original problem, then for the reformulated problem, which is created from the bounds of the original problem. For
each problem, SHOT first performs its own bound tightening, if `Presolve.FeasibilityBased.Use` (and, for
the original problem, `Presolve.OptimalityBased.Use`, and for the reformulated problem,
`Presolve.InitialPOA.Use`) is on. `getProblem()` is the problem whose bounds can
be tightened, in the first call the presolved problem (see `getPresolvedProblem()` below) and `isReformulatedProblem()` tells which it is; `getReformulatedProblem()` is empty (`None` in Python) in
the call for the original problem. `getVariableLowerBounds()` and `getVariableUpperBounds()` are SHOT's bounds of the
variables of the problem at that point, i.e., those of the model if bound tightening is disabled, with infinite values
for missing bounds. Bounds from another technique can thus be used together with or instead of SHOT's.

The proposed bounds are intersected with SHOT's bounds, so a bound is never loosened, and an infinite value keeps a
bound. The bounds of binary and integer variables are rounded inward. A proposed bound that would empty the domain of a
variable is not applied, and SHOT terminates with an infeasible problem, unless
`Presolve.TerminateIfInfeasible` is off or there are artificial bounds. A bound of an original variable given for the
reformulated problem is also a bound in the original problem, as for SHOT's own bound tightening. After the callbacks,
the objective bounds over the new variable bounds give a dual bound and a MIP cutoff. With
`Presolve.FeasibilityBased.UseAfterCallback` (off by default), SHOT's bound tightening is performed again
to propagate the new bounds. The user is responsible for the validity of the bounds: bounds that cut off the optimal
solution give a wrong solution and wrong dual bounds. A failing callback makes `setProblem()` throw the exception;
`terminate()` stops `solveProblem()` at its first termination check.

`InteriorPointSearch` receives an empty `getInteriorPoints()` when neither the existing points nor the internal search
produced a usable point. A callback can supply replacement points at that stage; SHOT validates them before deciding
whether the interior-point search failed.

Linear mixed-integer problems, including linear reformulations of nonlinear models, are solved directly by the
MIP backend. Registering a `HyperplaneSelection` callback, even after `setProblem()`, instead selects
`Dual.TreeStrategy`: multi-tree for Cbc, HiGHS and SCIP, and the requested multi-tree or single-tree strategy for
CPLEX and Gurobi. Continuous linear problems use the continuous (NLP) strategy. The direct MIQCQP strategy is
reserved for quadratic problems supported by the MIP solver, e.g., CPLEX, Gurobi or SCIP, and enabled by
`Model.Reformulation.Quadratics.Strategy`; `HyperplaneSelection` is unavailable in that direct strategy.
Removing the last `HyperplaneSelection` callback before `solveProblem()` restores direct MILP solving.

For reformulated MILPs, multi-tree invokes `HyperplaneSelection` after the initial `PrimalCandidateSearch`, with
an empty solution-point list, and after each iteration's primal reviews, using that iteration's solution points.
SHOT adds the returned cuts before checking the objective gap, so a rejected seed can be excluded before the first
solve and a closed gap does not skip the callback. Nonlinear multi-tree models retain cut selection after SHOT's
own hyperplane generation. The initial call is specific to multi-tree MILPs.

For direct MILP/MIQCQP, `DualBoundUpdate` changes SHOT's bound and gap calculations. It does not pass the bound
to the MIP backend as a bound for its internal search.

`DualBoundUpdate` always uses the **original problem's objective direction and objective values**, even when SHOT
reformulates a maximization objective as a minimization problem internally. For minimization, supply a valid lower
bound; a larger value tightens it. For maximization, supply a valid upper bound; a smaller value tightens it. Do not
negate the value to match the reformulated MIP objective. SHOT ignores a proposed bound that does not improve its
current dual bound. The user is responsible for the validity of a proposed bound.

`BoundsUpdated` reports changes to SHOT's recorded bounds, including an externally supplied dual bound, a primal
solution that improves the incumbent, and a dual bound reset when an artificial bound or primal reduction cut
invalidates it. The context's `getPreviousPrimalBound()`, `getPreviousDualBound()` and
`getPreviousGlobalDualBound()` give the values before the update; the inherited bound getters give the values after it.
`isPrimalBoundChanged()`, `isDualBoundChanged()` and `isGlobalDualBoundChanged()` identify the changed values. One
primal update can also cap a dual bound, and that produces one callback with both changes. Unchanged or rejected
updates and bound initialization during `setProblem()` produce no event. The bound history of
`Solver::getBoundHistory()` also has the bounds from before the first iteration, starting with the missing bounds of
`setProblem()`, so it has more entries than there are `BoundsUpdated` callbacks. Backend MIP bound changes are reported
when SHOT receives and records them. A missing previous bound is infinite, as in
the common context getters. The callback runs before `NewPrimalSolution` for an improving primal solution. It is a
notification: only the common `terminate()` action is available.

The points are in the variables of the original problem ("original") or of the reformulated problem ("reformulated").
The reformulated problem has the variables of the original problem first, followed by the auxiliary variables of the
reformulations. Use `getOriginalProblem()` and `getReformulatedProblem()` to evaluate the values, gradients and Hessians
of their functions at the points; a Hessian only has its upper triangle. The functions and their gradients and Hessians
can also be bounded over a box of variable bounds with interval arithmetic. A point of the reformulated problem can also
be used for the functions of the original problem. The problems must not be modified.

## Presolve

Presolve changes the presolved problem, a copy of the original problem, which is then reformulated.
`getOriginalProblem()` is always the problem as it was given, with all its constraints. Presolve can replace a variable
by an affine function of another variable, `x_k = a * x_j + b`, or by its definition in a nonlinear equality
`d * x_k + h(y) = c`, i.e., `x_k = (c - h(y)) / d`, or, for a variable of the objective, in a one-sided constraint with
the side `c`, e.g., `min t` with `t >= f(x)`; the eliminated variable keeps its index, but no constraint or
objective uses it, so it is an unused column of the reformulated and the dual problem. Then:

- The points SHOT gives in the reformulated problem, e.g., by `HyperplaneSelection`, `InteriorPointSearch` and the
  candidates of the primal solutions, have the value `a * x_j + b` or `(c - h(y)) / d` for `x_k`. Points from a
  callback, e.g., from `addPrimalSolution()`, are used as given and checked in the original problem.
- A hyperplane from `HyperplaneSelection` on `x_k` is translated to one on `x_j`, which is still linear.
- A bound on `x_k` from `BoundTightening` for the reformulated problem is translated to one on `x_j`.
- A hyperplane or bound on a variable defined by a nonlinear equality could not be translated, so presolve does not
  substitute such variables when a `BoundTightening` or `HyperplaneSelection` callback is active.

The `Presolve` location lets a callback reduce the presolved problem itself, e.g., with reductions from knowledge of the
model that SHOT cannot find. It is called in each round of the reductions, after SHOT's own reductions, with
`getProblem()` the presolved problem and `getRound()` the round, from 1, also when the MIP solver solves the problem
directly. It is not called when SHOT is given the reformulated problem, since presolve is then not performed. If a
`HyperplaneSelection` callback is registered after `setProblem()`, `solveProblem()` can presolve the problem again,
and the `Presolve` callbacks are then called again. The actions are recorded as presolve
edits and applied after the callbacks have returned, with the same checks as SHOT's own reductions, so an action on a
protected variable or constraint, or on a variable that presolve has eliminated, is not applied. An applied action
counts as a change, so another round follows, up to `Presolve.MaxRounds`; a callback that only acts once checks the
round.

- `setVariableBounds()` is as in `BoundTightening`, with a guarantee as below. Bounds with the guarantee `Equivalent`
  also hold in the original problem, unless they are given after an action with another guarantee.
- `fixVariable()`, `removeConstraint()`, `removeConstraintSide()` and `substituteVariable()` use the indexes of
  `getProblem()`. The indexes of the constraints change between rounds, while those of the variables do not. A
  substituted variable gets its value from its representative in the solution.
- `addLinearConstraint()` adds a constraint to the presolved problem only. An infinite value is a missing side.
- The guarantee, `E_PresolveReductionClass` (`SHOTpy.PresolveReductionClass`), says which solutions an action keeps:
  `Equivalent` every feasible point, `AllOptima` every optimal solution, e.g., a fixing that makes every other value
  worse, and `OneOptimum` at least one optimal solution, e.g., a symmetry-breaking constraint. An action with another
  guarantee than `Equivalent` is only applied if `Presolve.DualReductions` allows it, and neither are the actions given
  after it, which can depend on it. The bounds tightened after it do not go to the original problem, also `Equivalent`
  bounds of a callback given after it in the same call or in a later round, since the problem the callback sees can
  depend on it. `Equivalent` bounds given before it in the call are applied first.
- If the starting point is feasible in the original problem and an `Equivalent` bound, fixing or linear constraint cuts
  it off, the action does not keep every feasible point. SHOT then warns and applies no action of the `Presolve`
  callbacks in the round.

The user is responsible for the validity of the actions, as for the bounds of `BoundTightening`: e.g., removing a
constraint that is not implied by the others gives wrong solutions. Invalid input, e.g., an index out of range, a
fixing outside the bounds or of a semicontinuous or semi-integer variable, or a fixing that differs from one made before
in the round, e.g., by another callback that chose another optimal solution, throws `std::invalid_argument`
(`ValueError` in Python), and a failing callback makes `setProblem()` throw.

To keep a variable in the problem, e.g., one whose value a callback uses in the reformulated problem, protect it before
`setProblem()` with `Problem::setVariablePresolveProtected(index)` or `Variable::setPresolveProtected()`
(`problem.setVariablePresolveProtected(index)` in Python). Presolve never eliminates a protected variable, but still
tightens its bounds. `NumericConstraint::setPresolveProtected()` protects a constraint: presolve never removes it or one
of its sides, or changes its terms.

## Information available everywhere

All contexts derive from `CallbackContext`, which has:

- `getLocation()`, `isMinimization()`, `getIterationNumber()`, `getElapsedTime()`
- `getDualBound()`: the current dual bound, which the termination criteria use
- `getGlobalDualBound()`: the dual bound valid for the whole problem
- `getPrimalBound()`, `getRelativeGap()`, `getAbsoluteGap()` (the gaps use the current dual bound)
- `getPrimalDualIntegral()`, `getAveragePrimalDualGap()`, `getPrimalDualIntegralTime()`: the integral of the gap
  between the primal and the global dual bound over the solution time so far, that integral divided by the time, and
  the time (see [the solution report](UnderstandingOutput.md#reading-the-solution-report))
- `getPrimalIntegral()`, `getAveragePrimalGap()`, `getDualIntegral()`, `getAverageDualGap()`: the integrals of the
  gap between the primal bound and `Output.BoundHistory.ReferencePrimalBound`, and between the global dual bound and
  `Output.BoundHistory.ReferenceDualBound`, so far, over the same time, and their averages; empty (`None` in Python)
  without the reference
- `getSolutionStatistics()`: a copy of the statistics
- `getOriginalProblem()`, `getPresolvedProblem()`, `getReformulatedProblem()`: the presolved problem is the one that is
  reformulated, and empty (`None` in Python) when presolve is skipped since a reformulated problem is given. It is a
  copy of the original problem, which presolve changes, also when the MIP solver solves the problem directly; the
  bounds presolve tightens are also bounds of the original problem
- `hasPrimalSolution()`, `getPrimalSolution()`: the best solution, in the variables of the original problem
- `isTerminationPending()`: termination was requested before SHOT reached the location, e.g., by a callback at
  another location, so SHOT is stopping; it stays true while the solution is finalized
- `isFinalizing()`: SHOT is finalizing the solution, for any termination reason; the primal strategies still run, so,
  e.g., `PrimalCandidateSearch`, `PrimalCandidateCheck` and `NewPrimalSolution` are still reached
- `isTerminationRequested()`: `terminate()` has been called in this context, by this or an earlier callback at the
  same location

In Python these are properties without the `get`, e.g., `ctx.dualBound`, and `ctx.primalSolution` is `None` when
there is no primal solution.

The values are a snapshot taken when SHOT reaches the location, so every callback at the same location sees the same
values. Values that are not available yet are infinite:

- The dual bound is `-inf` (minimization) or `+inf` (maximization) before the first dual problem has been solved.
- The primal bound is `+inf` (minimization) or `-inf` (maximization) before a primal solution has been found.
- The gaps are `+inf` while either bound is missing.
- The iteration number is 0 before the first iteration.

## Actions

The actions are recorded on the context and applied by SHOT after all callbacks at the location have returned. A
callback never sees what another callback did through the state of the solver, e.g., the dual bound after
`setDualBound()`.

| Action | Input | With several callbacks |
|---|---|---|
| `terminate()` (all contexts) | – | any |
| `rejectCandidate()` | – | any |
| `setDualBound(value)` | finite | the tightest value is proposed; SHOT uses it only if it is better than its own dual bound |
| `addPrimalSolution(point)` | the original or reformulated number of variables, all values finite | appended |
| `addHyperplane(hyperplane)` | as many indexes as coefficients, at least one; indexes of variables in the reformulated problem, or of the auxiliary objective variable of the dual problem; finite coefficients and right-hand side | appended |
| `setInteriorPoints(points)` | at least one point, each with the original or reformulated number of variables and finite values | the last call is used; not calling it keeps the current points |
| `setVariableBounds(index, lower, upper)`, `setVariableBounds(lowers, uppers)` | an index of a variable in `getProblem()`, or a bound for each of its variables; no NaN, `lower <= upper`, and the bounds must intersect SHOT's bounds and those proposed before, also after rounding | intersected |
| `fixVariable(index, value, guarantee)`, `removeConstraint(index)`, `removeConstraintSide(index, side)`, `addLinearConstraint(indexes, coefficients, lower, upper, guarantee)`, `substituteVariable(index, representative, factor, offset)` (`Presolve`) | indexes of variables that presolve has not eliminated and of constraints in `getProblem()`; a finite value within the bounds, an integer for a discrete variable; at least one term, as many indexes as coefficients, finite coefficients, and at least one finite side; a finite nonzero factor and finite offset; not the guarantee `Cutoff`, also for `setVariableBounds()` | appended, first the `Equivalent` bounds given before an action with another guarantee |

An action with invalid input throws `std::invalid_argument` (`ValueError` in Python). If the callback does not catch
it, it is a callback failure (see below).

Actions and getters that don't belong to a location don't exist on its context class. In C++, `context.as<T>()`
returns `nullptr` if the callback is called at another location.

## Termination

`terminate()` requests SHOT to terminate. It takes effect at the next termination check point:

- `TaskCheckUserTermination` in the iteration of every strategy
- a check before the first dual problem is solved, for termination requested at `InteriorPointSearch` or at the first
  `DualBoundUpdate`
- the termination checks inside the MIP solvers, which interrupt them

The other actions of the callbacks that request termination are still applied. So, for example, adding a primal
solution and terminating in the same call works.

Until SHOT stops, callbacks at other locations are still called, e.g., `NewPrimalSolution` for the remaining candidates
of the iteration, the callbacks of other threads of the MIP solver, and the callbacks during finalization. They see
`isTerminationPending()` as true and can skip expensive work. `TerminationCheck` is not called once termination has
been requested.

A termination criterion that is checked earlier in the iteration takes precedence. If a gap, iteration limit or time
limit is met in the same iteration, that is the reported termination reason. `UserAbort` is reported only when the
request is what stops SHOT.

## Callback failures

If a callback throws, SHOT does the following:

1. It stores the exception and does not call the remaining callbacks at the location.
2. It discards the actions of all callbacks at the location, including a termination request.
3. It calls no callback again during the solve.
4. It terminates with reason `Error`.

`Solver::solveProblem()` then rethrows the exception after the solution has been finalized. A failure at
`BoundTightening` is rethrown by `Solver::setProblem()` instead, which then does not complete. In Python, the original
exception is raised by `solveProblem()`, with its traceback. The GAMS interface reports it as a solver error.

## Context lifetime

A context can only be used while the callback it was given to runs. After that, every getter and action throws
`CallbackContextExpired` (`SHOTpy.CallbackContextExpired`, a `RuntimeError`). The exceptions are `getLocation()` and
`isValid()`. Copy what you want to keep: the Python properties return copies.

## Threads

The callbacks are called one at a time, also when the MIP solver reaches a location from several threads (CPLEX
single-tree). In Python, `solveProblem()` releases the GIL, and the callback takes it, so a callback can be called from
a thread of the MIP solver. A callback must not call methods of the `Solver` that is solving.

## Adding a location

1. Add a bit to `E_CallbackLocation` in `src/Callback.h`, and extend `AllCallbackLocations` and
   `getCallbackLocationName()`.
2. Add a context class that derives from `CallbackContext`, with `static constexpr E_CallbackLocation Location`, getters
   for the data of the location, and actions that call `checkValid()` and validate their input. Override
   `discardActions()` and `releaseData()` if the class records actions or holds data.
3. Call it where SHOT reaches the location. Build the context only when `env->callbacks->isActive(location)` is true:
   ```cpp
   auto context = std::make_shared<XContext>(env, data);
   env->callbacks->invoke(*context);
   // apply the actions of the context
   context->invalidate();
   ```
4. Bind the enum value and the class in `src/SHOTpy.cpp`: `py::class_<XContext, CallbackContext, std::shared_ptr<XContext>>`,
   with getters that return copies.
5. Add a row to the table above, and tests in `test/SolverTest.cpp` and `test/python/test_callbacks.py`.

If the location is reached during `setProblem()`, release the GIL in the Python binding of `setProblem()` as well.
