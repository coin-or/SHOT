"""
Tests of the feasibility-based bound tightening SHOT does before solving a problem.
"""

import math

import pytest


def make_solver():
    import SHOTpy

    solver = SHOTpy.Solver()
    solver.updateSetting("Output.Console.LogLevel", 6)
    solver.updateSetting("Dual.MIP.NumberOfThreads", 1)
    return solver


class TestDiscreteVariableBounds:
    """The bounds of discrete variables are rounded to integers after they have been tightened."""

    def make_problem(self, solver):
        """b1 and b2 can be zero, but the interval arithmetic through b^2/(c - x + d*b) gives them tiny positive lower
        bounds, as in the constraints of routingdelay_proj in MINLPLib."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 30.0)
        b1 = problem.addVariable("b1", SHOTpy.VariableType.Binary)
        b2 = problem.addVariable("b2", SHOTpy.VariableType.Binary)

        # b1 is in both constraints, and x in all terms
        problem.setObjective(x + b1 + b2)
        problem.addConstraint(SHOTpy.square(b1) / (33.7026 - x + 5.2974 * b1) - 0.122521 * b1 <= 0, "c1")
        problem.addConstraint(
            SHOTpy.square(b2) / (34.4395 - x + 4.5605 * b2)
            + SHOTpy.square(b1) / (65.4828 - x + 4.7172 * b1)
            - 0.15 * b2
            <= 0,
            "c2",
        )
        problem.finalize()
        return problem

    def test_rounding_errors_do_not_fix_binaries(self):
        """A lower bound of about 1e-8 from rounding errors was rounded up to one, which removed the optimum."""
        solver = make_solver()
        problem = self.make_problem(solver)

        assert solver.setProblem(problem)
        assert problem.getVariableLowerBound(1) == 0.0
        assert problem.getVariableLowerBound(2) == 0.0

        assert solver.solveProblem()

        # All variables zero fulfill the constraints, since b^2 / (c - x + d*b) is zero for b = 0
        assert solver.getPrimalBound() == pytest.approx(0.0, abs=1e-6)
        point = list(solver.getPrimalSolution().point)
        for name in ("c1", "c2"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6

    def test_integer_bounds_are_still_tightened(self):
        """A bound that differs from an integer by more than the tolerance is still rounded."""
        import SHOTpy

        solver = make_solver()
        problem = SHOTpy.Problem(solver)
        i1 = problem.addVariable("i1", SHOTpy.VariableType.Integer, -10.0, 10.0)
        i2 = problem.addVariable("i2", SHOTpy.VariableType.Integer, -10.0, 10.0)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.1, 5.0)

        # 2*i1 >= 3 gives i1 >= 1.5, i.e., i1 >= 2, and i1 + 3*i2 <= 4.5 then gives i2 <= 0.8333, i.e., i2 <= 0; the
        # nonlinear term is there since the bounds of a linear problem are not tightened
        problem.setObjective(i1 - i2 + SHOTpy.exp(x))
        problem.addConstraint(2 * i1 >= 3, "c1")
        problem.addConstraint(i1 + 3 * i2 <= 4.5, "c2")
        problem.finalize()

        assert solver.setProblem(problem)
        assert problem.getVariableLowerBound(0) == 2.0
        assert problem.getVariableUpperBound(1) == 0.0


class TestFixedVariablesInObjective:
    """A variable fixed by the bound tightening is removed from the objective function as a constant."""

    def make_problem(self, solver, quadratic, epigraph=False):
        """ex1222 in MINLPLib: x2 <= -1 - 1.1*b3 and x2 >= -exp(x1 - 0.2) fix b3 to one through x1 <= 1.2*b3."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x1 = problem.addVariable("x1", SHOTpy.VariableType.Real, 0.0, 10.0)
        x2 = problem.addVariable("x2", SHOTpy.VariableType.Real, -2.22554, -1.0)
        b3 = problem.addVariable("b3", SHOTpy.VariableType.Binary)
        b4 = problem.addVariable("b4", SHOTpy.VariableType.Binary)

        # b4 is fixed to one by c4, so that both a negative and a positive coefficient of a fixed variable are in
        # the objective function
        objective = (5 * x1 * x1 - 5 * x1 if quadratic else x1) - 0.7 * b3 + 0.4 * b4 + 2.05

        if epigraph:
            # The objective as an epigraph constraint, which the reformulation turns into an objective function
            t = problem.addVariable("t", SHOTpy.VariableType.Real, -100.0, 100.0)
            problem.setObjective(t)
            problem.addConstraint(objective - t <= 0, "epigraph")
        else:
            problem.setObjective(objective)

        problem.addConstraint(-x2 - SHOTpy.exp(x1 - 0.2) <= 0, "e1")
        problem.addConstraint(x2 + 1.1 * b3 <= -1, "e2")
        problem.addConstraint(x1 - 1.2 * b3 <= 0, "e3")
        problem.addConstraint(b4 >= 0.5, "c4")
        problem.finalize()
        return problem

    @pytest.mark.parametrize("epigraph", [False, True], ids=["objective", "epigraph"])
    @pytest.mark.parametrize("quadratic", [True, False], ids=["quadratic", "linear"])
    def test_optimal_value(self, quadratic, epigraph):
        """The constant of the fixed variables was lost, so that, e.g., ex1222 was solved to 1.35 instead of 1.0765,
        which was reported as globally optimal."""
        import math

        solver = make_solver()
        if epigraph:
            solver.updateSetting("Model.Reformulation.ObjectiveFunction.EpigraphStrategy", 1)
        problem = self.make_problem(solver, quadratic, epigraph)

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        # b3 = b4 = 1 and x1 >= 0.2 + ln(2.1), where both objective functions are increasing in x1
        x1 = 0.2 + math.log(2.1)
        expected = (5 * x1 * x1 - 5 * x1 if quadratic else x1) - 0.7 + 0.4 + 2.05

        assert solver.getPrimalBound() == pytest.approx(expected, abs=1e-4)
        assert solver.getCurrentDualBound() <= expected + 1e-4
        assert solver.getCurrentDualBound() >= expected - 1e-2


class TestTimeLimit:
    """The bound tightening is performed when the problem is set, and stops at the time limit of the solver."""

    def test_no_tightening_after_time_limit(self):
        """Setting a large problem could run far over the time limit before the solution started."""
        import SHOTpy

        solver = make_solver()
        solver.updateSetting("Termination.TimeLimit", 0.0)
        problem = SHOTpy.Problem(solver)
        i1 = problem.addVariable("i1", SHOTpy.VariableType.Integer, -10.0, 10.0)
        i2 = problem.addVariable("i2", SHOTpy.VariableType.Integer, -10.0, 10.0)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.1, 5.0)

        # The bounds of i1 and i2 are tightened without a time limit, see test_integer_bounds_are_still_tightened
        problem.setObjective(i1 - i2 + SHOTpy.exp(x))
        problem.addConstraint(2 * i1 >= 3, "c1")
        problem.addConstraint(i1 + 3 * i2 <= 4.5, "c2")
        problem.finalize()

        assert solver.setProblem(problem)
        assert problem.getVariableLowerBound(0) == -10.0
        assert problem.getVariableUpperBound(1) == 10.0

        solver.solveProblem()
        assert solver.getTerminationReason() == SHOTpy.TerminationReason.TimeLimit


class TestInfeasibility:
    """Bound tightening that would empty the domain of a variable shows that the problem is infeasible."""

    def make_problem(self, solver):
        """x + y >= 5 cannot be fulfilled with x and y in [0, 2]; the nonlinear constraint is there since the bounds
        of a linear problem are not tightened."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 2.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 2.0)
        problem.setObjective(x)
        problem.addConstraint(x + y >= 5, "c1")
        problem.addConstraint(SHOTpy.exp(x) <= 100, "c2")
        problem.finalize()
        return problem

    def test_terminates_as_infeasible(self):
        import SHOTpy

        solver = make_solver()
        problem = self.make_problem(solver)

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        assert solver.getTerminationReason() == SHOTpy.TerminationReason.InfeasibleProblem
        assert solver.getModelReturnStatus() == SHOTpy.ModelReturnStatus.InfeasibleGlobal
        assert solver.getSolutionStatistics().numberOfIterations == 0
        assert not solver.hasPrimalSolution()

        # The bounds that would have emptied the domains are not applied
        assert problem.getVariableUpperBound(0) == 2.0
        assert problem.getVariableUpperBound(1) == 2.0

        # The result files are written without iterations or a primal solution
        assert '<status type="infeasible"' in solver.getResultsOSrL()
        assert "No solution found since the problem is infeasible" in solver.getResultsSol()

    def test_continues_when_turned_off(self):
        solver = make_solver()
        solver.updateSetting("Presolve.TerminateIfInfeasible", False)
        solver.updateSetting("Termination.IterationLimit", 5)
        problem = self.make_problem(solver)

        assert solver.setProblem(problem)
        solver.solveProblem()

        assert solver.getSolutionStatistics().numberOfIterations > 0
        assert not solver.hasPrimalSolution()


class TestPresolveSummary:
    """getPresolveSummary() shows the steps of presolve on the original and the reformulated problem."""

    def test_first_contradiction(self):
        """x + y >= 5 with x and y in [0, 2] gives x a lower bound of 3, which is the first contradiction, also in the
        summary of a problem that is infeasible."""
        import SHOTpy

        solver = make_solver()
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 2.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 2.0)
        problem.setObjective(x + y)
        problem.addConstraint(x + y >= 5, "c1")
        problem.addConstraint(x - y <= 1, "c2")
        problem.finalize()

        assert solver.setProblem(problem)
        original = solver.getPresolveSummary().originalProblem
        assert original.outcome == SHOTpy.BoundTighteningOutcome.Infeasible

        contradiction = original.firstContradiction
        assert contradiction is not None
        assert contradiction.technique == "Feasibility-based"
        assert contradiction.constraint == "c1"
        assert contradiction.variable == "x"
        assert contradiction.lowerBound == pytest.approx(3.0)
        assert contradiction.domainLowerBound == 0.0
        assert contradiction.domainUpperBound == 2.0
        assert contradiction.reason == ""

    def make_problem(self, solver):
        """2*i1 >= 3 gives i1 >= 2, and i1 + 3*i2 <= 4.5 then gives i2 <= 0. i2 is also in the nonlinear constraint,
        so that the problem is not solved by the MIP solver alone and its bounds are tightened."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        i1 = problem.addVariable("i1", SHOTpy.VariableType.Integer, -10.0, 10.0)
        i2 = problem.addVariable("i2", SHOTpy.VariableType.Integer, -10.0, 10.0)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.1, 5.0)

        problem.setObjective(i1 - i2 + SHOTpy.exp(x))
        problem.addConstraint(2 * i1 >= 3, "c1")
        problem.addConstraint(i1 + 3 * i2 <= 4.5, "c2")
        problem.addConstraint(SHOTpy.exp(x) + SHOTpy.square(i2) - x * i1 <= 20, "c3")
        problem.finalize()
        return problem

    def test_summary_of_bound_tightening(self):
        """Feasibility-based bound tightening tightens i1 and i2 in the original problem, followed by the rounds of
        optimality-based bound tightening."""
        import SHOTpy

        solver = make_solver()
        solver.updateSetting("Presolve.OptimalityBased.Use", True)
        solver.updateSetting("Presolve.OptimalityBased.MaxRounds", 2)

        summary = solver.getPresolveSummary()
        assert not summary.originalProblem.isPerformed
        assert not summary.reformulatedProblem.isPerformed

        assert solver.setProblem(self.make_problem(solver))
        summary = solver.getPresolveSummary()

        original = summary.originalProblem
        assert original.isPerformed
        assert original.steps[0].type == SHOTpy.PresolveStepType.FeasibilityBased
        assert original.steps[0].description == "Feasibility-based"
        assert original.steps[0].numberOfTightenedVariables >= 2
        assert original.steps[0].numberOfPasses >= 1
        assert original.steps[1].type == SHOTpy.PresolveStepType.OptimalityBased
        assert original.steps[1].numberOfPasses >= 1
        assert original.numberOfTightenedVariables == sum(S.numberOfTightenedVariables for S in original.steps)
        assert original.numberOfContradictions == 0
        assert original.firstContradiction is None
        assert original.outcome == SHOTpy.BoundTighteningOutcome.Reduced
        assert original.objectiveLowerBound is not None and original.objectiveUpperBound is not None
        assert original.objectiveLowerBound <= original.objectiveUpperBound

        reformulated = summary.reformulatedProblem
        assert reformulated.isPerformed
        assert reformulated.steps[0].type == SHOTpy.PresolveStepType.FeasibilityBased

        # The time of presolve is that of both problems, and the steps are part of it
        presolveTime = solver.getSolutionStatistics().presolveTime
        assert presolveTime == pytest.approx(original.time + reformulated.time, abs=1e-6)
        assert 0.0 <= summary.copyTime <= original.time
        assert sum(S.time for S in original.steps) <= original.time + 1e-6

    @pytest.mark.parametrize("level", [2, 1])
    def test_console_report(self, level, capfd):
        import SHOTpy

        solver = make_solver()
        solver.updateSetting("Output.Console.LogLevel", level)
        solver.updateSetting("Presolve.OptimalityBased.Use", True)
        solver.updateSetting("Presolve.OptimalityBased.TimeLimit", 0.0)
        solver.updateLogLevels()

        assert solver.setProblem(self.make_problem(solver))
        output = capfd.readouterr().out
        lines = iter(output.splitlines())
        header = next(line for line in lines if line.startswith(" Original problem:"))
        assert header[:36] == " Original problem:".ljust(36)
        assert header[36].isdigit()

        results = {}
        for line in lines:
            if not line.strip():
                break
            label, value = line[:36].rstrip(), line[36:]
            assert value and value == value.lstrip()
            assert "│" not in line and "|" not in line
            if label:
                assert label.startswith("  - ") and label.endswith(":")
                name = label[4:-1]
                results[name] = value
            else:
                results[name] += " " + value

        tightened = [
            step.numberOfTightenedVariables
            for step in solver.getPresolveSummary().originalProblem.steps
            if step.type == SHOTpy.PresolveStepType.FeasibilityBased and step.numberOfTightenedVariables
        ]
        assert len(tightened) > 1
        assert results["Feasibility-based"] == f"{sum(tightened)} variable tightenings across {len(tightened)} steps"
        assert results["Stopped early"] == "Optimality-based (time limit)"
        assert "Optimality-based" not in results["No change"]
        detail_header = f"{' Original problem:':36}{'Variables tightened':21}{'Work':21}Time (s)"
        assert (detail_header in output) == (level == 1)

    def test_summary_of_reductions(self, capfd):
        """The reductions fold the variable f, which bound tightening fixes, in two nonlinear constraints and remove two
        redundant constraints in the presolved problem."""
        import SHOTpy

        solver = make_solver()
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 2.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 3.0)
        f = problem.addVariable("f", SHOTpy.VariableType.Real, 0.0, 2.0)

        # Bound tightening fixes f = 2, since a variable fixed by its bounds is already replaced when the problem is
        # finalized
        problem.setObjective(-x - y)
        problem.addConstraint(f >= 2, "fix")
        problem.addConstraint(x * f * y + y <= 4, "n1")
        problem.addConstraint(f * SHOTpy.exp(x) + y <= 10, "n2")
        problem.addConstraint(x * x + y * y <= 100, "r1")
        problem.addConstraint(x * y + x * x <= 50, "r2")
        problem.finalize()

        assert solver.setProblem(problem)
        original = solver.getPresolveSummary().originalProblem

        assert original.numberOfRounds >= 1
        assert original.numberOfFoldedVariables == 1
        assert original.numberOfRemovedConstraints == 2
        assert original.numberOfRemovedConstraintSides == 0

        types = [S.type for S in original.steps]
        assert SHOTpy.PresolveStepType.FoldFixedVariables in types
        assert SHOTpy.PresolveStepType.RedundantConstraints in types
        assert all(S.round >= 1 for S in original.steps if S.type == SHOTpy.PresolveStepType.RedundantConstraints)

        # The reductions are not performed on the reformulated problem
        assert solver.getPresolveSummary().reformulatedProblem.numberOfRounds == 0

        solver.updateSetting("Output.Console.LogLevel", 2)
        solver.updateLogLevels()
        solver.outputProblemInstanceReport()
        report = capfd.readouterr().out.splitlines()
        header = next(line for line in report if "Original" in line and "Presolved" in line)
        assert header.split() == ["Original", "Presolved", "Reformulated"]
        first = header.index("Original")
        second = header.index("Presolved")
        third = header.index("Reformulated")
        constraints = next(line for line in report if line.startswith(" Number of constraints:"))
        assert constraints[first:second].strip() == "5"
        assert constraints[second:third].strip() == "3"

        assert solver.solveProblem()

    def test_summary_of_big_m(self):
        """Big-M tightening tightens the coefficients of the binary variables z1 and z2 in two nonlinear constraints that
        share x, y and z1."""
        import SHOTpy

        solver = make_solver()

        # Otherwise, z1 is fixed to 0, since the objective and both constraints increase with it
        solver.updateSetting("Presolve.Monotonicity.Use", False)
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 2.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 2.0)
        z1 = problem.addVariable("z1", SHOTpy.VariableType.Binary, 0.0, 1.0)
        z2 = problem.addVariable("z2", SHOTpy.VariableType.Binary, 0.0, 1.0)

        # With x^2 + y^2 <= 8 and x * y + 5 * z1 <= 9, these become x^2 + y^2 + 6 * z1 <= 8 and
        # x * y + 5 * z1 - 6 * z2 <= 3
        problem.setObjective(-x - y + z1 + 0.5 * z2)
        problem.addConstraint(x * x + y * y + 8 * z1 <= 10, "c1")
        problem.addConstraint(x * y + 5 * z1 - 20 * z2 <= 3, "c2")
        problem.finalize()

        assert solver.setProblem(problem)
        original = solver.getPresolveSummary().originalProblem

        assert original.numberOfTightenedCoefficients == 2
        steps = [S for S in original.steps if S.type == SHOTpy.PresolveStepType.BigM]
        assert sum(S.numberOfTightenedCoefficients for S in steps) == 2

        assert solver.solveProblem()
        assert abs(solver.getPrimalSolution().objValue - (-3.5)) < 1e-4

    def test_summary_of_proportional_variables(self):
        """Two linear equalities x = 2y + 1 and z = y, which share y, substitute x and z in the nonlinear terms of a
        constraint, one of them in each round."""
        import SHOTpy

        solver = make_solver()
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 4.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 4.0)
        z = problem.addVariable("z", SHOTpy.VariableType.Real, 0.0, 4.0)

        # With the substitutions, x * z + y * z <= 8 becomes 3y^2 + y <= 8
        problem.setObjective(-x - y - z)
        problem.addConstraint(x - 2 * y == 1, "e1")
        problem.addConstraint(z - y == 0, "e2")
        problem.addConstraint(x * z + y * z <= 8, "n1")
        problem.finalize()

        assert solver.setProblem(problem)
        original = solver.getPresolveSummary().originalProblem

        assert original.numberOfSubstitutedVariables == 2
        steps = [S for S in original.steps if S.type == SHOTpy.PresolveStepType.ProportionalVariables]
        assert [S.numberOfSubstitutedVariables for S in steps] == [1, 1]

        assert solver.solveProblem()
        solution = solver.getPrimalSolution()
        y = (math.sqrt(97.0) - 1.0) / 6.0
        assert abs(solution.objValue + 4.0 * y + 1.0) < 1e-4
        assert abs(solution.point[0] - 2.0 * solution.point[1] - 1.0) < 1e-6
        assert abs(solution.point[2] - solution.point[1]) < 1e-6

    def test_summary_of_monotonicity(self):
        """x * y + x * w <= 4 is nondecreasing in x, which the objective min x - y - w strictly improves towards its
        lower bound, so x is fixed to 1 in the presolved problem, but not in the problem given by the user. y and w,
        which share x, would improve the objective upwards, where the constraint is not fulfilled, and are kept."""
        import SHOTpy

        solver = make_solver()
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 1.0, 3.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 5.0)
        w = problem.addVariable("w", SHOTpy.VariableType.Real, 0.0, 2.0)

        problem.setObjective(x - y - w)
        problem.addConstraint(x * y + x * w <= 4, "n1")
        problem.finalize()

        assert solver.setProblem(problem)
        original = solver.getPresolveSummary().originalProblem

        steps = [S for S in original.steps if S.type == SHOTpy.PresolveStepType.Monotonicity]
        assert sum(S.numberOfTightenedVariables for S in steps) == 1

        presolved = solver.getPresolvedProblem()
        assert presolved.getVariableLowerBound(0) == presolved.getVariableUpperBound(0) == 1.0
        assert presolved.getVariableUpperBound(1) > presolved.getVariableLowerBound(1)
        assert presolved.getVariableUpperBound(2) > presolved.getVariableLowerBound(2)
        assert problem.getVariableUpperBound(0) == 3.0

        assert solver.solveProblem()
        solution = solver.getPrimalSolution()
        assert abs(solution.objValue + 3.0) < 1e-6
        assert abs(solution.point[0] - 1.0) < 1e-6

    def test_summary_of_substitution(self):
        """t1 = x^2 + y^2 and t2 = (x + y)^2, which share x and y, are substituted in the objective and in t2 <= 1 of
        the presolved problem, which then has no equalities and is convex. The problem given by the user keeps them, and
        the solution has the values of t1 and t2 from x and y. A solution of the dual problem that fulfils the
        equalities but not t2 <= 1 is not taken as optimal."""
        import SHOTpy

        solver = make_solver()
        solver.updateSetting("Model.Reformulation.Quadratics.Strategy", 0)
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, -2.0, 2.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, -2.0, 2.0)
        t1 = problem.addVariable("t1", SHOTpy.VariableType.Real, -1e20, 1e20)
        t2 = problem.addVariable("t2", SHOTpy.VariableType.Real, -1e20, 1e20)

        problem.setObjective(t1 - x)
        problem.addConstraint(t1 - x * x - y * y == 0, "d1")
        problem.addConstraint(t2 - x * x - 2 * x * y - y * y == 0, "d2")
        problem.addConstraint(t2 <= 1, "c1")
        problem.finalize()

        assert solver.setProblem(problem)
        original = solver.getPresolveSummary().originalProblem

        steps = [S for S in original.steps if S.type == SHOTpy.PresolveStepType.Substitution]
        assert sum(S.numberOfSubstitutedVariables for S in steps) == 2
        assert original.numberOfSubstitutedVariables == 2

        assert solver.solveProblem()
        solution = solver.getPrimalSolution()
        assert abs(solution.objValue + 0.25) < 1e-3
        px, py, pt1, pt2 = solution.point[:4]
        assert abs(pt1 - (px * px + py * py)) < 1e-6
        assert abs(pt2 - (px + py) ** 2) < 1e-6

    def test_summary_is_reset(self):
        """The summary of an earlier problem is not shown when presolve is skipped since a reformulated problem is
        given."""
        solver = make_solver()

        assert solver.setProblem(self.make_problem(solver))
        assert solver.getPresolveSummary().originalProblem.isPerformed

        problem = self.make_problem(solver)
        assert solver.setProblem(problem, problem)
        summary = solver.getPresolveSummary()
        assert not summary.originalProblem.isPerformed
        assert not summary.reformulatedProblem.isPerformed
        assert summary.originalProblem.steps == []

    def test_summary_of_callback(self):
        """A bound from a callback is a step of its own."""
        import SHOTpy

        solver = make_solver()

        def callback(ctx):
            if not ctx.isReformulatedProblem:
                ctx.setVariableBounds(2, float("-inf"), 4.0)

        solver.registerCallback(SHOTpy.CallbackLocation.BoundTightening, callback)
        assert solver.setProblem(self.make_problem(solver))

        steps = solver.getPresolveSummary().originalProblem.steps
        callbackSteps = [S for S in steps if S.type == SHOTpy.PresolveStepType.Callback]
        assert len(callbackSteps) == 1
        assert callbackSteps[0].description == "Callback"
        assert callbackSteps[0].numberOfTightenedVariables == 1


class TestPresolveProtection:
    """Variables and constraints the user protects stay in the presolved problem, which is a copy of the problem."""

    def test_protection_is_kept_in_the_presolved_problem(self):
        import SHOTpy

        solver = make_solver()
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.1, 5.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 5.0)
        i = problem.addVariable("i", SHOTpy.VariableType.Integer, 0.0, 10.0)

        # x and y are in both nonlinear constraints
        problem.setObjective(x + y + i)
        problem.addConstraint(SHOTpy.exp(x) + x * y >= 2, "c1")
        problem.addConstraint(SHOTpy.square(x) + SHOTpy.square(y) - i <= 20, "c2")
        problem.finalize()

        problem.setVariablePresolveProtected(1)
        problem.getConstraint("c2").setPresolveProtected()
        problem.getVariable(2).setPresolveProtected(False)

        with pytest.raises(IndexError):
            problem.setVariablePresolveProtected(3)

        assert solver.setProblem(problem)
        presolved = solver.getPresolvedProblem()

        # The presolved problem is a copy, with the same protection
        assert presolved is not None
        assert presolved.getVariable(1) is not problem.getVariable(1)
        assert [V.properties.isPresolveProtected for V in presolved.allVariables] == [False, True, False]
        assert presolved.getConstraint("c2").properties.isPresolveProtected
        assert not presolved.getConstraint("c1").properties.isPresolveProtected
