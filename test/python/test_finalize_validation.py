"""
Tests for Problem.finalize() validation in the Python API.

Verifies that finalize() raises RuntimeError when:
- No objective function has been set
- No variables have been added
And that calling finalize() twice warns but does not raise.
"""

import math

import pytest
import SHOTpy
from conftest import SHOTContext


class TestFinalizeNoObjective:
    """finalize() must raise RuntimeError when no objective function is set."""

    def test_raises_runtime_error(self):
        ctx = SHOTContext()
        var_x = SHOTpy.Variable("x", SHOTpy.VariableType.Real, 0.0, 100.0)
        ctx.problem.addVariable(var_x)

        # No objective set
        with pytest.raises(RuntimeError, match="objective"):
            ctx.problem.finalize()

    def test_no_raise_when_objective_present(self):
        ctx = SHOTContext()
        var_x = SHOTpy.Variable("x", SHOTpy.VariableType.Real, 0.0, 100.0)
        ctx.problem.addVariable(var_x)

        obj = SHOTpy.LinearObjectiveFunction(SHOTpy.ObjectiveDirection.Minimize)
        obj.add(SHOTpy.LinearTerm(1.0, var_x))
        ctx.problem.setObjective(obj)

        # Should not raise
        ctx.problem.finalize()


class TestFinalizeNoVariables:
    """finalize() must raise RuntimeError when no variables have been added."""

    def test_raises_runtime_error(self):
        ctx = SHOTContext()

        obj = SHOTpy.LinearObjectiveFunction(SHOTpy.ObjectiveDirection.Minimize)
        ctx.problem.setObjective(obj)

        # No variables added
        with pytest.raises(RuntimeError, match="variables"):
            ctx.problem.finalize()

    def test_no_raise_when_variables_present(self):
        ctx = SHOTContext()
        var_x = SHOTpy.Variable("x", SHOTpy.VariableType.Real, 0.0, 100.0)
        ctx.problem.addVariable(var_x)

        obj = SHOTpy.LinearObjectiveFunction(SHOTpy.ObjectiveDirection.Minimize)
        obj.add(SHOTpy.LinearTerm(1.0, var_x))
        ctx.problem.setObjective(obj)

        # Should not raise
        ctx.problem.finalize()


class TestFinalizeCalledTwice:
    """Calling finalize() a second time should warn but not raise."""

    def test_second_call_does_not_raise(self):
        ctx = SHOTContext()
        var_x = SHOTpy.Variable("x", SHOTpy.VariableType.Real, 0.0, 100.0)
        ctx.problem.addVariable(var_x)

        obj = SHOTpy.LinearObjectiveFunction(SHOTpy.ObjectiveDirection.Minimize)
        obj.add(SHOTpy.LinearTerm(1.0, var_x))
        ctx.problem.setObjective(obj)

        ctx.problem.finalize()

        # Second call must not raise
        ctx.problem.finalize()

    def test_properties_unchanged_after_second_call(self):
        ctx = SHOTContext()
        var_x = SHOTpy.Variable("x", SHOTpy.VariableType.Real, 0.0, 100.0)
        var_y = SHOTpy.Variable("y", SHOTpy.VariableType.Integer, 0.0, 1.0)
        ctx.problem.addVariable(var_x)
        ctx.problem.addVariable(var_y)

        obj = SHOTpy.LinearObjectiveFunction(SHOTpy.ObjectiveDirection.Minimize)
        obj.add(SHOTpy.LinearTerm(1.0, var_x))
        obj.add(SHOTpy.LinearTerm(1.0, var_y))
        ctx.problem.setObjective(obj)

        ctx.problem.finalize()
        num_vars_first = ctx.problem.properties.numberOfVariables

        ctx.problem.finalize()
        num_vars_second = ctx.problem.properties.numberOfVariables

        assert num_vars_first == num_vars_second


class TestSetProblemFinalizes:
    """setProblem() finalizes a problem that has not been finalized; without that, the number of variables in its
    properties was zero, and the solver crashed when it checked the first primal solution."""

    def test_solves_problem_that_is_not_finalized(self):
        ctx = SHOTContext()
        x = ctx.problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 4.0)
        y = ctx.problem.addVariable("y", SHOTpy.VariableType.Integer, 0.0, 4.0)
        ctx.problem.setObjective((x - 1.5) ** 2 + SHOTpy.exp(0.5 * y) - y, SHOTpy.ObjectiveDirection.Minimize)
        ctx.problem.addConstraint(x + y >= 2.0, "c")

        assert ctx.solver.setProblem(ctx.problem)
        assert ctx.problem.isFinalized
        assert ctx.problem.properties.numberOfVariables == 2

        assert ctx.solver.solveProblem()
        assert ctx.solver.getModelReturnStatus() == SHOTpy.ModelReturnStatus.OptimalGlobal
        assert ctx.solver.getPrimalBound() == pytest.approx(math.exp(0.5) - 1.0, abs=1e-4)

    def test_raises_for_variable_not_in_problem(self):
        ctx = SHOTContext()
        x = ctx.problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 4.0)
        y = SHOTpy.Variable("y", SHOTpy.VariableType.Real, 0.0, 4.0)

        # A term added to the objective function after it has been set is checked only when the problem is finalized
        obj = SHOTpy.LinearObjectiveFunction(SHOTpy.ObjectiveDirection.Minimize)
        obj.add(SHOTpy.LinearTerm(1.0, x))
        ctx.problem.setObjective(obj)
        obj.add(SHOTpy.LinearTerm(1.0, y))

        with pytest.raises(ValueError):
            ctx.solver.setProblem(ctx.problem)
