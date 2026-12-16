"""
Tests of long sums and products built term by term.

The operators +, - and * nest a new sum or product for every term, so a sum built in a loop is as deep as its number
of terms. Passing such an expression to a recursive function overflowed the stack, so SHOT flattens nested sums and
products when they are added to a problem, without changing the expressions the user keeps.
"""

import math

import pytest


def add_variables(problem, count, lower=0.0, upper=1.0):
    import SHOTpy

    return [problem.addVariable(f"x{i}", SHOTpy.VariableType.Real, lower, upper) for i in range(count)]


class TestLongSums:
    def test_objective_built_with_plus_is_finalized(self, problem):
        import SHOTpy

        count = 50000
        x = add_variables(problem, count)

        objective = SHOTpy.exp(x[0])
        for variable in x[1:]:
            objective = objective + SHOTpy.exp(variable)

        problem.setObjective(objective, SHOTpy.ObjectiveDirection.Minimize)
        problem.finalize()

        point = [0.5] * count
        assert problem.objectiveFunction.calculateValue(point) == pytest.approx(count * math.exp(0.5))

    def test_constraint_built_with_minus_is_finalized(self, problem):
        import SHOTpy

        count = 50000
        x = add_variables(problem, count)

        # A nested sum inside a logarithm and terms with negations
        expression = 1.0 + SHOTpy.exp(x[0])
        for variable in x[1:]:
            expression = expression - SHOTpy.exp(variable) / count

        problem.addConstraint(SHOTpy.log(expression) <= 5.0, "c")
        problem.setObjective(x[0], SHOTpy.ObjectiveDirection.Minimize)
        problem.finalize()

        point = [0.5] * count
        expected = math.log(1.0 + math.exp(0.5) - (count - 1) * math.exp(0.5) / count)
        assert problem.numericConstraints[0].calculateFunctionValue(point) == pytest.approx(expected)

    def test_product_built_with_times_is_finalized(self, problem):
        import SHOTpy

        count = 10000
        x = add_variables(problem, count, 0.5, 2.0)

        product = x[0] * x[1]
        for variable in x[2:]:
            product = product * variable

        # A nonlinear constraint f >= L is stored as -f <= -L
        problem.addConstraint(product >= 0.1, "c")
        problem.setObjective(SHOTpy.sum(x), SHOTpy.ObjectiveDirection.Minimize)
        problem.finalize()

        assert problem.numericConstraints[0].calculateFunctionValue([1.0] * count) == pytest.approx(-1.0)

    def test_unfinalized_sum_is_printed_evaluated_and_deleted(self, problem):
        import SHOTpy

        count = 200000
        x = add_variables(problem, count)

        expression = SHOTpy.exp(x[0])
        for variable in x[1:]:
            expression = expression + variable

        assert repr(expression).startswith("<Expression: (exp(x0)+x1+x2+")
        assert expression.calculate([1.0] * count) == pytest.approx(math.e + count - 1)
        assert expression.getConvexity() == SHOTpy.Convexity.Convex

        # Destroying the nested sums recursively overflowed the stack
        del expression

    def test_shared_sum_is_not_changed(self, problem):
        import SHOTpy

        x = add_variables(problem, 6, 0.0, 2.0)

        inner = x[0] + SHOTpy.exp(x[1])
        shared = inner + SHOTpy.square(x[2]) - x[3]

        problem.addConstraint(shared + SHOTpy.exp(x[4]) <= 20.0, "c1")
        problem.addConstraint(SHOTpy.log(shared + 5.0) <= 3.0, "c2")
        problem.setObjective(shared + x[5] * x[5], SHOTpy.ObjectiveDirection.Minimize)

        innerRepr = repr(inner)
        sharedRepr = repr(shared)

        problem.finalize()

        point = [0.3, 0.7, 1.1, 1.3, 0.2, 0.9]
        sharedValue = point[0] + math.exp(point[1]) + point[2] ** 2 - point[3]

        assert repr(inner) == innerRepr
        assert repr(shared) == sharedRepr
        assert inner.calculate(point) == pytest.approx(point[0] + math.exp(point[1]))
        assert shared.calculate(point) == pytest.approx(sharedValue)

        c1, c2 = problem.numericConstraints
        assert c1.calculateFunctionValue(point) == pytest.approx(sharedValue + math.exp(point[4]))
        assert c2.calculateFunctionValue(point) == pytest.approx(math.log(sharedValue + 5.0))
        assert problem.objectiveFunction.calculateValue(point) == pytest.approx(sharedValue + point[5] ** 2)


class TestSum:
    def test_sum_equals_sum_built_with_plus(self, problem):
        import SHOTpy

        x = add_variables(problem, 4)
        terms = [SHOTpy.exp(x[0]), x[1], 2.5, SHOTpy.square(x[2]) * x[3], -1]

        expected = terms[0]
        for term in terms[1:]:
            expected = expected + term

        result = SHOTpy.sum(term for term in terms)

        assert result.getType() == SHOTpy.ExpressionType.Sum
        point = [0.2, 0.4, 0.6, 0.8]
        assert result.calculate(point) == pytest.approx(expected.calculate(point))

    def test_sum_of_no_terms_is_zero(self, problem):
        import SHOTpy

        add_variables(problem, 1)

        assert SHOTpy.sum([]).calculate([0.5]) == 0.0
        assert SHOTpy.sum([1, 2.5]).calculate([0.5]) == 3.5

    def test_sum_of_other_objects_raises_type_error(self, problem):
        import SHOTpy

        x = add_variables(problem, 1)

        with pytest.raises(TypeError, match="The terms of sum must be"):
            SHOTpy.sum([x[0], "x"])

    def test_problems_built_with_sum_and_plus_have_the_same_optimum(self):
        import SHOTpy

        # min sum exp(x_i) - 2 x_i over [0, 2], with the optimum x_i = log(2)
        count = 20
        bounds = []

        for useSum in (True, False):
            solver = SHOTpy.Solver()
            solver.updateSetting("Output.Console.LogLevel", 6)
            solver.updateSetting("Dual.MIP.NumberOfThreads", 1)
            problem = SHOTpy.Problem(solver.getEnvironment())
            x = add_variables(problem, count, 0.0, 2.0)

            terms = [SHOTpy.exp(variable) - 2.0 * variable for variable in x]

            if useSum:
                objective = SHOTpy.sum(terms)
            else:
                objective = terms[0]
                for term in terms[1:]:
                    objective = objective + term

            problem.setObjective(objective, SHOTpy.ObjectiveDirection.Minimize)
            problem.finalize()
            solver.setProblem(problem)

            assert solver.solveProblem()
            bounds.append(solver.getPrimalBound())

        assert bounds[0] == pytest.approx(count * (2.0 - 2.0 * math.log(2.0)), rel=1e-4)
        assert bounds[1] == pytest.approx(bounds[0], rel=1e-6)
