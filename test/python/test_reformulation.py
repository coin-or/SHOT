"""
Tests of the reformulations SHOT does before solving a problem.

Every model contains several terms of the reformulated kind, sharing variables and spread over more than one
constraint, since a single term hides errors in how the auxiliary variables are created and reused.
"""

import itertools

import pytest


def make_solver(settings):
    import SHOTpy

    solver = SHOTpy.Solver()
    solver.updateSetting("Output.Console.LogLevel", 6)
    solver.updateSetting("Dual.MIP.NumberOfThreads", 1)
    for name, value in settings.items():
        solver.updateSetting(name, value)
    return solver


def auxiliary_variable_names(solver):
    return [V.name for V in solver.getReformulatedProblem().allVariables if V.properties.isAuxiliary]


MONOMIAL_FORMULATIONS = {"Simple": 1, "CostaLiberti": 2}
PARTITIONING_STRATEGIES = {"Always": 0, "IfConvex": 1, "Never": 2}


class TestBinaryMonomials:
    """Binary monomials are linearized, while the continuous monomials in the same constraints remain."""

    # (coefficient, binary indexes) and (coefficient, continuous indexes) for the two constraints, and their bounds;
    # the continuous variables are in [0, 1], so their monomials are nonnegative
    UNIT_COEFFICIENTS = (
        ([(1.0, (0, 1, 2))], [(1.0, (0, 1, 2)), (1.0, (3, 4, 5))], 0.5),
        ([(1.0, (1, 2, 3))], [(1.0, (1, 2, 3)), (2.0, (0, 4, 5))], 0.5),
    )

    MIXED_COEFFICIENTS = (
        ([(2.0, (0, 1, 2))], [(1.0, (0, 1, 2)), (1.0, (3, 4, 5))], 1.5),
        ([(1.5, (1, 2, 3)), (-0.5, (0, 1, 3))], [(2.0, (0, 4, 5)), (1.0, (1, 2, 3))], 1.2),
    )

    def make_problem(self, solver, constraints):
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        b = [problem.addVariable(f"b{i}", SHOTpy.VariableType.Binary) for i in range(1, 5)]
        x = [problem.addVariable(f"x{i}", SHOTpy.VariableType.Real, 0.0, 1.0) for i in range(1, 7)]

        problem.setObjective(-(b[0] + b[1] + b[2] + b[3]))

        for number, (binaryMonomials, continuousMonomials, bound) in enumerate(constraints, start=1):
            expression = 0.0
            for coefficient, indexes in binaryMonomials:
                expression = expression + coefficient * b[indexes[0]] * b[indexes[1]] * b[indexes[2]]
            for coefficient, indexes in continuousMonomials:
                expression = expression + coefficient * x[indexes[0]] * x[indexes[1]] * x[indexes[2]]
            problem.addConstraint(expression <= bound, f"c{number}")

        problem.finalize()
        return problem

    def optimal_value(self, constraints):
        """The continuous monomials are nonnegative, so they are zero in an optimal solution."""
        best = 0.0
        for binaries in itertools.product((0, 1), repeat=4):
            feasible = all(
                sum(c * binaries[i] * binaries[j] * binaries[k] for c, (i, j, k) in binaryMonomials) <= bound
                for binaryMonomials, _, bound in constraints
            )
            if feasible:
                best = min(best, -sum(binaries))
        return best

    @pytest.mark.parametrize("formulation", MONOMIAL_FORMULATIONS.values(), ids=MONOMIAL_FORMULATIONS.keys())
    @pytest.mark.parametrize("partitioning", PARTITIONING_STRATEGIES.values(), ids=PARTITIONING_STRATEGIES.keys())
    @pytest.mark.parametrize("constraints", [UNIT_COEFFICIENTS, MIXED_COEFFICIENTS], ids=["unit", "mixed"])
    def test_optimal_value(self, formulation, partitioning, constraints):
        """With partitioning always, the binary monomials of a constraint with several continuous ones were lost."""
        solver = make_solver(
            {
                "Model.Reformulation.Monomials.Formulation": formulation,
                "Model.Reformulation.Constraint.PartitionNonlinearTerms": partitioning,
            }
        )
        problem = self.make_problem(solver, constraints)

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        expected = self.optimal_value(constraints)
        assert solver.getPrimalBound() == pytest.approx(expected, abs=1e-6)
        assert solver.getCurrentDualBound() >= expected - 1e-6

        point = list(solver.getPrimalSolution().point)
        for name in ("c1", "c2"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6

    def test_all_binaries_one_is_infeasible(self):
        """b1*b2*b3 + x1*x2*x3 + x4*x5*x6 <= 0.5 cannot hold with all binaries one, whatever the continuous ones."""
        solver = make_solver({"Model.Reformulation.Constraint.PartitionNonlinearTerms": 0})
        problem = self.make_problem(solver, self.UNIT_COEFFICIENTS)
        point = [1.0] * 4 + [0.0] * 6

        assert problem.getConstraint("c1").calculateNumericValue(point).error > 0.0

        assert solver.setProblem(problem)
        assert solver.solveProblem()
        assert solver.getCurrentDualBound() > -4.0 + 1e-6

    @pytest.mark.parametrize("partitioning", PARTITIONING_STRATEGIES.values(), ids=PARTITIONING_STRATEGIES.keys())
    def test_auxiliary_variables(self, partitioning):
        """Each binary monomial gets one product variable, or one product variable and a weight for each vertex."""
        for formulation, expected in (
            (1, {"s_monb": 3, "s_monw": 0, "s_monlam": 0}),
            (2, {"s_monb": 0, "s_monw": 3, "s_monlam": 3 * 8}),
        ):
            solver = make_solver(
                {
                    "Model.Reformulation.Monomials.Formulation": formulation,
                    "Model.Reformulation.Constraint.PartitionNonlinearTerms": partitioning,
                }
            )
            problem = self.make_problem(solver, self.MIXED_COEFFICIENTS)
            assert solver.setProblem(problem)

            names = auxiliary_variable_names(solver)
            for prefix, count in expected.items():
                assert sum(1 for name in names if name.startswith(prefix)) == count, (formulation, prefix, names)


class TestBinaryProducts:
    """Products of a binary variable and a bounded variable are linearized exactly."""

    # Bounds with L < -U, L > 0 and U < 0, so that both bounds of each factor matter
    INTEGER_BOUNDS = {"i1": (-2, 3), "i2": (-3, -1), "i3": (1, 4)}
    CONTINUOUS_BOUNDS = {"x1": (-10.0, 1.0), "x2": (2.0, 5.0), "x3": (-4.0, -1.0)}

    # Without monotonicity, which would fix variables of the products where the objective is monotone in them
    SETTINGS = {
        "Model.Reformulation.Quadratics.Strategy": 0,
        "Model.Reformulation.Bilinear.IntegerFormulation": 2,
        "Presolve.Monotonicity.Use": False,
    }

    @staticmethod
    def objective(b1, b2, i1, i2, i3, x1, x2, x3):
        return (
            x1
            - 3 * b1 * x1
            + 2 * b2 * x1
            - b1 * x2
            + 1.5 * b2 * x3
            + x3
            + i1 * b1
            - 2 * b2 * i1
            + b1 * i2
            + 0.5 * i1 * i3
        )

    @staticmethod
    def constraints(b1, b2, i1, i2, i3):
        return {"c1": b1 * i1 + b1 * i2 + b2 * i1 >= -3, "c2": i1 * b2 - b2 * i3 + i1 * i3 <= 4}

    def make_problem(self, solver):
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        b1 = problem.addVariable("b1", SHOTpy.VariableType.Binary)
        b2 = problem.addVariable("b2", SHOTpy.VariableType.Binary)
        i1, i2, i3 = (
            problem.addVariable(name, SHOTpy.VariableType.Integer, *bounds)
            for name, bounds in self.INTEGER_BOUNDS.items()
        )
        x1, x2, x3 = (
            problem.addVariable(name, SHOTpy.VariableType.Real, *bounds)
            for name, bounds in self.CONTINUOUS_BOUNDS.items()
        )

        # The same products appear in both operand orders, e.g., i1*b2 and b2*i1, and i1 is in several products
        problem.setObjective(self.objective(b1, b2, i1, i2, i3, x1, x2, x3))
        for name, constraint in self.constraints(b1, b2, i1, i2, i3).items():
            problem.addConstraint(constraint, name)

        problem.finalize()
        return problem

    def optimal_value(self):
        """The continuous variables are only in the objective, which is linear in them when the others are fixed."""
        integerRanges = [range(lower, upper + 1) for lower, upper in self.INTEGER_BOUNDS.values()]
        best = float("inf")

        for b1, b2 in itertools.product((0, 1), repeat=2):
            for i1, i2, i3 in itertools.product(*integerRanges):
                if not all(self.constraints(b1, b2, i1, i2, i3).values()):
                    continue
                for x in itertools.product(*self.CONTINUOUS_BOUNDS.values()):
                    best = min(best, self.objective(b1, b2, i1, i2, i3, *x))

        return best

    def test_optimal_value(self):
        """With L < -U, a constraint of the linearization of b*x cut off x < -U when b = 0."""
        solver = make_solver(self.SETTINGS)
        problem = self.make_problem(solver)

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        expected = self.optimal_value()
        assert solver.getPrimalBound() == pytest.approx(expected, abs=1e-6)
        assert solver.getCurrentDualBound() >= expected - 1e-6

        point = list(solver.getPrimalSolution().point)
        for name in ("c1", "c2"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6

    def test_auxiliary_variables(self):
        """A binary times an integer needs no binaries encoding the integer, or the binary itself."""
        solver = make_solver(self.SETTINGS)
        problem = self.make_problem(solver)
        assert solver.setProblem(problem)

        names = auxiliary_variable_names(solver)

        # b1*x1, b2*x1, b1*x2, b2*x3, b1*i1, b2*i1, b1*i2, b2*i3 and i1*i3, with each product once
        assert sum(1 for name in names if name.startswith("s_bl_")) == 9, names

        # Only i1*i3 is discretized, using the variable with the smaller domain, i3 in [1, 4]
        assert sum(1 for name in names if name.startswith("s_bli")) == 4, names


class TestFixedVariablesInQuadraticTerms:
    """Quadratic terms with a fixed variable are linear or constant, and get no auxiliary variables."""

    # The quadratic terms are handled as nonlinear, and either partitioned with the bilinear terms extracted, or the
    # convex ones decomposed
    VARIANTS = {
        "Partitioned": {
            "Model.Reformulation.Quadratics.Strategy": 0,
            "Model.Reformulation.Constraint.PartitionQuadraticTerms": 0,
            "Model.Reformulation.ObjectiveFunction.PartitionQuadraticTerms": 0,
            "Model.Reformulation.Quadratics.ExtractStrategy": 2,
        },
        "EigenValueDecomposition": {
            "Model.Reformulation.Quadratics.Strategy": 0,
            "Model.Reformulation.Quadratics.Decomposition.Method": 1,
        },
        "LDLDecomposition": {
            "Model.Reformulation.Quadratics.Strategy": 0,
            "Model.Reformulation.Quadratics.Decomposition.Method": 2,
        },
    }

    def make_problem(self, solver, fixed, maximize):
        """The variable x is fixed to 2 by a constraint, or replaced by the constant 2.

        A variable with equal bounds is replaced by its value already when the model is created, so here x is only
        fixed by the bound tightening done before the reformulation.
        """
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 5.0) if fixed else 2.0
        y = problem.addVariable("y", SHOTpy.VariableType.Real, -1.0, 3.0)
        z = problem.addVariable("z", SHOTpy.VariableType.Real, 0.0, 2.0)
        b = problem.addVariable("b", SHOTpy.VariableType.Binary)

        direction = SHOTpy.ObjectiveDirection.Maximize if maximize else SHOTpy.ObjectiveDirection.Minimize
        sign = -1.0 if maximize else 1.0
        problem.setObjective(sign * (0.5 * x * x + x * y - 2 * x * z + y * z + y * y) + b, direction)

        # The terms with x share y and z with the terms without x, and the last constraint is convex, so that it is
        # decomposed when a decomposition is used
        problem.addConstraint(x * x + x * y + y * z + b <= 6, "c1")
        problem.addConstraint(x * z - y * y + y * z >= -3 + b, "c2")
        problem.addConstraint(x * x + y * y + z * z + x * y + y * z <= 10, "c3")
        if fixed:
            problem.addConstraint(x == 2, "fix")
        problem.finalize()
        return problem

    def solve(self, fixed, maximize, settings):
        solver = make_solver(settings)
        problem = self.make_problem(solver, fixed, maximize)
        assert solver.setProblem(problem)
        names = auxiliary_variable_names(solver)
        assert solver.solveProblem()
        return solver, problem, names

    @pytest.mark.parametrize("settings", VARIANTS.values(), ids=VARIANTS.keys())
    @pytest.mark.parametrize("maximize", [False, True], ids=["min", "max"])
    def test_same_as_constant(self, maximize, settings):
        """A fixed x gave auxiliary variables for x^2 and x*y, which the same model with the constant 2 has not."""
        solver, problem, names = self.solve(True, maximize, settings)
        constantSolver, _, constantNames = self.solve(False, maximize, settings)

        # The terms without x still get their auxiliary variables
        assert len(constantNames) > 0

        assert not any(name == "s_sq_x" or name.startswith("s_bl_x_") or name.endswith("_x") for name in names), names
        assert len(names) == len(constantNames), (names, constantNames)
        assert sorted(name for name in names if not name[-1].isdigit()) == sorted(
            name for name in constantNames if not name[-1].isdigit()
        )

        assert solver.getPrimalBound() == pytest.approx(constantSolver.getPrimalBound(), abs=1e-5)

        point = list(solver.getPrimalSolution().point)
        assert point[0] == 2.0
        for name in ("c1", "c2", "c3"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6
        assert problem.objectiveFunction.calculateValue(point) == pytest.approx(solver.getPrimalBound(), abs=1e-6)


class TestAbsoluteValues:
    """An absolute value |f(x)| gets an auxiliary variable w with f(x) <= w and -f(x) <= w."""

    def make_problem(self, solver, shift):
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, -3.0, 3.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, -3.0, 3.0)
        z = problem.addVariable("z", SHOTpy.VariableType.Real, -6.0, 3.0)

        # |x - 1| is in two constraints, and |y - 1 - shift| differs from |y - 1| only by the small shift
        problem.setObjective(x + y + z)
        problem.addConstraint(SHOTpy.abs(x - 1) + SHOTpy.abs(y - 1 - shift) <= 2, "c1")
        problem.addConstraint(SHOTpy.abs(x - 1) - y <= 1, "c2")
        problem.addConstraint(SHOTpy.abs(z + 2) + SHOTpy.abs(y - 1) <= 3, "c3")
        problem.finalize()
        return problem

    def test_constants(self):
        """The constant inside the absolute value was lost if negative, and given the wrong sign if positive."""
        solver = make_solver({})
        problem = self.make_problem(solver, 0.0)

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        # c1 gives x + y >= 0 and c3 gives z >= -5 + |y - 1|, so the optimum is at x = -1, y = 1, z = -5, where c2
        # holds with equality
        assert solver.getPrimalBound() == pytest.approx(-5.0, abs=1e-5)
        assert solver.getCurrentDualBound() >= -5.0 - 1e-5

        point = list(solver.getPrimalSolution().point)
        for name in ("c1", "c2", "c3"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6

    def test_auxiliary_variables(self):
        """Equal absolute values share their auxiliary variable, but constants differing in the 7th digit do not."""
        for shift, expected in ((0.0, 3), (1e-7, 4)):
            solver = make_solver({})
            problem = self.make_problem(solver, shift)
            assert solver.setProblem(problem)

            names = auxiliary_variable_names(solver)
            assert sum(1 for name in names if name.startswith("s_abs_")) == expected, (shift, names)


class TestMinimumAndMaximum:
    """min and max are given by absolute values, max(a, b) = (a + b + |a - b|)/2, with more arguments taken pairwise."""

    def make_problem(self, solver, as_list):
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, -2.0, 2.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, -2.0, 2.0)

        # max(x, y, 1 - x) <= 1.5 and min(x, y) >= -1 are convex, and max(x, y) - min(x, y) = |x - y| is maximized,
        # so the optimum is 2.5 in (1.5, -1)
        if as_list:
            maximum3 = SHOTpy.max([x, y, 1 - x])
            maximum2, minimum2 = SHOTpy.max([x, y]), SHOTpy.min([x, y])
        else:
            maximum3 = SHOTpy.max(x, y, 1 - x)
            maximum2, minimum2 = SHOTpy.max(x, y), SHOTpy.min(x, y)

        problem.setObjective(maximum2 - minimum2, SHOTpy.ObjectiveDirection.Maximize)
        problem.addConstraint(maximum3 <= 1.5, "c1")
        problem.addConstraint(minimum2 >= -1, "c2")
        problem.finalize()
        return problem, x, y

    @pytest.mark.parametrize("as_list", [False, True])
    def test_solve(self, as_list):
        solver = make_solver({})
        problem, x, y = self.make_problem(solver, as_list)

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        # The primal solution can be from the MIP solver, where a binary variable of an absolute value within its
        # integrality tolerance changes the objective value by more than 1e-5
        assert solver.getPrimalBound() == pytest.approx(2.5, abs=1e-4)
        assert solver.getCurrentDualBound() == pytest.approx(2.5, abs=1e-4)

        point = list(solver.getPrimalSolution().point)
        assert point[x.index] == pytest.approx(1.5, abs=1e-4)
        assert point[y.index] == pytest.approx(-1.0, abs=1e-4)

        # Every pair shares the absolute value |x - y|, which is maximized and needs a binary; the outer absolute
        # value in c1 is in a convex position
        names = auxiliary_variable_names(solver)
        assert sum(1 for name in names if name.startswith("s_absb_")) == 1, names

    def test_values(self):
        import SHOTpy

        solver = SHOTpy.Solver()
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, -5.0, 5.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, -5.0, 5.0)

        problem.setObjective(x)
        problem.addConstraint(SHOTpy.max(x, y, 0.5) <= 100, "a")
        problem.addConstraint(SHOTpy.min(x, 2 * y, -1) <= 100, "b")
        problem.addConstraint(SHOTpy.max(x) <= 100, "c")
        problem.finalize()

        for point in ([1.0, -2.0], [-3.0, 0.5], [2.0, 2.0]):
            expected = {"a": max(point[0], point[1], 0.5), "b": min(point[0], 2 * point[1], -1), "c": point[0]}

            for name, value in expected.items():
                assert problem.getConstraint(name).calculateFunctionValue(point) == pytest.approx(value), name

    def test_wrong_arguments(self):
        import SHOTpy

        with pytest.raises(ValueError):
            SHOTpy.max()

        with pytest.raises(TypeError):
            SHOTpy.min(1.0, "x")


class TestSharedAuxiliaryVariables:
    """Equal partitioned terms share their auxiliary variable."""

    ALWAYS = {
        "Model.Reformulation.Constraint.PartitionNonlinearTerms": 0,
        "Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms": 0,
    }
    NEVER = {
        "Model.Reformulation.Constraint.PartitionNonlinearTerms": 2,
        "Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms": 2,
    }

    def make_convex_problem(self, solver, perturbed=False):
        """exp(x), exp(y) and the signomial x^-1*y^-0.5 are in two constraints or the objective each."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.1, 3.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.1, 3.0)
        z = problem.addVariable("z", SHOTpy.VariableType.Real, 0.1, 3.0)

        # Perturbed, the constant in the exponential and the power of the signomial differ in the second constraint
        a = 1.0000001 if perturbed else 1.0
        p = -1.0000001 if perturbed else -1.0

        problem.setObjective(x + 2 * y + z + SHOTpy.exp(0.5 * z) + SHOTpy.exp(y))
        problem.addConstraint(SHOTpy.exp(x) + SHOTpy.exp(y) <= 10, "c1")
        problem.addConstraint(SHOTpy.exp(a * x) + 2 * SHOTpy.exp(z) <= 15, "c2")
        problem.addConstraint(3 * x**-1 * y**-0.5 + x**-1 * z**-2 <= 20, "c3")
        problem.addConstraint(y**-0.5 * x**p + 0.5 * z**-2 * x**-1 <= 12, "c4")
        problem.finalize()
        return problem

    def count(self, names, prefix):
        return sum(1 for name in names if name.startswith(prefix))

    def test_auxiliary_variables(self):
        """exp(x) in c1 and c2 needs one auxiliary variable, and so do 3*x^-1*y^-0.5 and y^-0.5*x^-1."""
        solver = make_solver(self.ALWAYS)
        problem = self.make_convex_problem(solver)
        assert solver.setProblem(problem)

        names = auxiliary_variable_names(solver)

        # exp(x), exp(y), 2*exp(z) and exp(0.5*z), where exp(y) is in both c1 and the objective; a constant factor
        # stays in the term, so that 2*exp(x) would need another auxiliary variable
        assert self.count(names, "s_pnl_") == 4, names
        assert self.count(names, "s_psig_") == 2, names

    def test_distinct_constants_and_powers(self):
        """Terms differing only in a constant or a power in the 7th digit do not share their auxiliary variable."""
        solver = make_solver(self.ALWAYS)
        problem = self.make_convex_problem(solver, perturbed=True)
        assert solver.setProblem(problem)

        names = auxiliary_variable_names(solver)
        assert self.count(names, "s_pnl_") == 5, names
        assert self.count(names, "s_psig_") == 3, names

    @pytest.mark.parametrize("perturbed", [False, True], ids=["shared", "perturbed"])
    def test_optimal_value(self, perturbed):
        """The problem is convex, so partitioning, with shared auxiliary variables or not, gives the same optimum."""
        results = []
        for settings in (self.ALWAYS, self.NEVER):
            solver = make_solver(settings)
            # Compare formulations at a common accuracy, tighter than the
            # default relative gap and the 1e-3 comparison below.
            solver.updateSetting("Termination.ObjectiveGap.Absolute", 1e-6)
            solver.updateSetting("Termination.ObjectiveGap.Relative", 0.0)
            solver.updateSetting("Primal.Tolerance.NonlinearConstraint", 1e-8)
            problem = self.make_convex_problem(solver, perturbed)
            assert solver.setProblem(problem)
            assert solver.solveProblem()

            point = list(solver.getPrimalSolution().point)
            for name in ("c1", "c2", "c3", "c4"):
                assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6
            results.append(solver.getPrimalBound())

        # Each primal bound is within the relative objective gap tolerance, 1e-3 by default, of the optimum
        assert results[0] == pytest.approx(results[1], rel=2e-3)

    def test_opposite_signs_are_not_shared(self):
        """exp(x) <= ... needs w >= exp(x), while exp(x) >= ... needs w >= -exp(x), so they cannot be shared."""
        import SHOTpy

        solver = make_solver(self.ALWAYS)
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 2.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.0, 2.0)

        problem.setObjective(x + y)
        problem.addConstraint(SHOTpy.exp(x) + SHOTpy.exp(y) <= 10, "c1")
        problem.addConstraint(SHOTpy.exp(x) + SHOTpy.exp(y) >= 4, "c2")
        problem.finalize()
        assert solver.setProblem(problem)

        names = auxiliary_variable_names(solver)
        assert self.count(names, "s_pnl_") == 4, names

        assert solver.solveProblem()
        point = list(solver.getPrimalSolution().point)
        # The solution may come from an NLP problem, and a nonlinear constraint is accepted within
        # Primal.Tolerance.NonlinearConstraint
        for name in ("c1", "c2"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-5

    def test_continuous_monomials(self):
        """Monomials of the same variables and sign share their auxiliary variable, also with other coefficients."""
        import SHOTpy

        solver = make_solver(self.ALWAYS)
        # The feasibility assertion below is tighter than the default 1e-5.
        solver.updateSetting("Primal.Tolerance.NonlinearConstraint", 1e-8)
        problem = SHOTpy.Problem(solver)
        x, y, z, u = (problem.addVariable(name, SHOTpy.VariableType.Real, 0.5, 2.0) for name in "xyzu")

        problem.setObjective(-x - y - z - u)
        problem.addConstraint(x * y * z + 2 * y * z * u <= 6, "c1")
        problem.addConstraint(3 * z * y * x + x * z * u <= 9, "c2")
        problem.addConstraint(-x * y * z + x * z * u <= 1, "c3")
        problem.finalize()
        assert solver.setProblem(problem)

        # x*y*z, which 3*x*y*z shares, -x*y*z, y*z*u, and x*z*u, which is in both c2 and c3
        names = auxiliary_variable_names(solver)
        assert self.count(names, "s_pmon_") == 4, names

        assert solver.solveProblem()
        point = list(solver.getPrimalSolution().point)
        for name in ("c1", "c2", "c3"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-5

    @pytest.mark.parametrize("formulation", MONOMIAL_FORMULATIONS.values(), ids=MONOMIAL_FORMULATIONS.keys())
    def test_binary_monomials(self, formulation):
        """b1*b2*b3 in two constraints and the objective, written in different orders, is linearized once."""
        import SHOTpy

        solver = make_solver({"Model.Reformulation.Monomials.Formulation": formulation})
        problem = SHOTpy.Problem(solver)
        b = [problem.addVariable(f"b{i}", SHOTpy.VariableType.Binary) for i in range(1, 5)]

        problem.setObjective(-(b[0] + b[1] + b[2] + b[3]) + 0.5 * b[2] * b[0] * b[1])
        problem.addConstraint(2 * b[0] * b[1] * b[2] + b[1] * b[2] * b[3] <= 1.5, "c1")
        problem.addConstraint(b[3] * b[1] * b[2] - 0.5 * b[1] * b[0] * b[2] <= 0.5, "c2")
        problem.finalize()
        assert solver.setProblem(problem)

        names = auxiliary_variable_names(solver)
        products = self.count(names, "s_monb") if formulation == 1 else self.count(names, "s_monw")
        assert products == 2, names

        assert solver.solveProblem()

        # b1*b2*b3 = 0 by c1 and b2*b3*b4 = 0 by c2, so at most three binaries are one
        assert solver.getPrimalBound() == pytest.approx(-3.0, abs=1e-6)
        assert solver.getCurrentDualBound() >= -3.0 - 1e-6


class TestSignomialLogTransformations:
    """A single signomial in a constraint is written with logarithms, which must give the same feasible set."""

    def make_problem(self, solver):
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.2, 4.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.01, 4.0)
        z = problem.addVariable("z", SHOTpy.VariableType.Real, 0.2, 4.0)
        w = problem.addVariable("w", SHOTpy.VariableType.Real, 0.1, 10.0)

        problem.setObjective(x + y + z + w)

        # -2*x^1.5*y^0.5 <= -0.6, with a constant, is x^1.5*y^0.5 >= 0.3; |d| < 1 matters since log(d*c) was used
        # instead of log(d/c)
        problem.addConstraint(-2 * x**1.5 * y**0.5 + 1 <= 0.4, "c1")

        # 3*x^-1*z^-0.5 <= 2*w, where log(3) and log(2) were left out and the logarithms had an upper bound of 0
        problem.addConstraint(3 * x**-1 * z**-0.5 - 2 * w <= 0, "c2")
        problem.finalize()
        return problem

    @staticmethod
    def optimal_value():
        """For given x and z, the least y and w are given by the constraints, so a grid over x and z is enough."""
        best = float("inf")
        steps = 600
        for i in range(steps + 1):
            x = 0.2 + 3.8 * i / steps
            y = min(4.0, max(0.01, (0.3 / x**1.5) ** 2))
            if x**1.5 * y**0.5 < 0.3 - 1e-12:
                continue
            for j in range(steps + 1):
                z = 0.2 + 3.8 * j / steps
                w = max(0.1, 1.5 / (x * z**0.5))
                if w <= 10.0:
                    best = min(best, x + y + z + w)
        return best

    @pytest.mark.parametrize("partitioning", PARTITIONING_STRATEGIES.values(), ids=PARTITIONING_STRATEGIES.keys())
    def test_optimal_value(self, partitioning):
        solver = make_solver({"Model.Reformulation.Constraint.PartitionNonlinearTerms": partitioning})
        problem = self.make_problem(solver)

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        # The grid gives an upper bound on the optimum, close to it
        expected = self.optimal_value()
        assert solver.getPrimalBound() == pytest.approx(expected, rel=2e-3)
        assert solver.getCurrentDualBound() <= expected + 1e-6

        point = list(solver.getPrimalSolution().point)
        for name in ("c1", "c2"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6


class TestMaximizedNonlinearObjective:
    """A maximized objective is minimized with its terms negated, also its monomials and signomials."""

    @pytest.mark.parametrize("partitioning", PARTITIONING_STRATEGIES.values(), ids=PARTITIONING_STRATEGIES.keys())
    def test_monomials_and_signomials(self, partitioning):
        """The monomials and signomials were not negated, which made the problem seem infeasible."""
        import SHOTpy

        solver = make_solver({"Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms": partitioning})
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.1, 3.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.1, 3.0)

        def objective(x, y):
            return x**0.5 * y**0.5 + 0.1 * x * y * x + 0.2 * x**0.3 * y**0.7

        problem.setObjective(objective(x, y), SHOTpy.ObjectiveDirection.Maximize)
        problem.addConstraint(x + y <= 2, "c")
        problem.finalize()

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        # The objective increases in both variables, so the optimum is on x + y = 2
        expected = max(objective(0.1 + 1.8 * i / 20000, 1.9 - 1.8 * i / 20000) for i in range(20001))
        # The bounds are within the default relative gap of the optimum
        assert solver.getPrimalBound() == pytest.approx(expected, rel=1e-3)
        assert solver.getCurrentDualBound() >= expected * (1.0 - 1e-3)

        point = list(solver.getPrimalSolution().point)
        assert problem.objectiveFunction.calculateValue(point) == pytest.approx(solver.getPrimalBound(), abs=1e-6)


class TestQuadraticDecompositions:
    """The convex quadratic terms are decomposed into squares of linear combinations of the variables."""

    def make_problem(self, solver):
        """x3, x4 and b are separate from the other variables of c1, and x3 and x4 are in both constraints."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x1, x2, x3, x4, x5 = (
            problem.addVariable(name, SHOTpy.VariableType.Real, -2.0, 3.0) for name in ("x1", "x2", "x3", "x4", "x5")
        )
        b = problem.addVariable("b", SHOTpy.VariableType.Binary)

        problem.setObjective(-x1 - x2 - x3 - x4 - x5 - 2 * b)
        problem.addConstraint(x1 * x1 + x2 * x2 + x1 * x2 + 2 * x3 * x3 + x4 * x4 + 3 * b * b <= 10, "c1")
        problem.addConstraint(x3 * x3 + x5 * x5 + x3 * x5 + 0.5 * x4 * x4 - x1 <= 4, "c2")
        problem.finalize()
        return problem

    def solve(self, method, formulation):
        import SHOTpy

        solver = make_solver(
            {
                "Model.Reformulation.Quadratics.Strategy": 0,
                "Model.Reformulation.Quadratics.Decomposition.Method": method,
                "Model.Reformulation.Quadratics.Decomposition.Formulation": formulation,
            }
        )
        problem = self.make_problem(solver)
        assert solver.setProblem(problem)
        names = auxiliary_variable_names(solver)
        assert solver.solveProblem()

        # Ipopt refines the solution point, otherwise it is only accurate to the tolerance for accepting it
        tolerance = 1e-6 if SHOTpy.HAS_IPOPT else solver.getDoubleSetting("Primal.Tolerance.NonlinearConstraint")

        point = list(solver.getPrimalSolution().point)
        for name in ("c1", "c2"):
            assert problem.getConstraint(name).calculateNumericValue(point).error <= tolerance

        return solver, names

    @pytest.mark.parametrize("formulation", [0, 1], ids=["CoefficientReformulated", "CoefficientRemains"])
    @pytest.mark.parametrize("method", [1, 2], ids=["EigenValueDecomposition", "LDLDecomposition"])
    def test_single_variable_components(self, method, formulation):
        """A component with one variable is a square term of the variable, without a variable for the component."""
        reference, _ = self.solve(0, formulation)
        solver, names = self.solve(method, formulation)

        # The problem is convex, so the decompositions give the same optimum as no decomposition
        assert solver.getPrimalBound() == pytest.approx(reference.getPrimalBound(), rel=1e-3)

        # x4 is separate in both constraints, and x3 in c1, so their squares have their own auxiliary variables
        components = [name for name in names if name.startswith("q_evd_") or name.startswith("q_ldl_")]
        assert "s_sq_x4" in names and "s_sq_x3" in names, names
        assert len(components) <= 4, names

        # x4 has squares with different coefficients in c1 and c2, whose variables must have unique names, since
        # e.g. CPLEX does not accept a duplicate name
        allNames = [V.name for V in solver.getReformulatedProblem().allVariables]
        assert len(allNames) == len(set(allNames)), allNames


class TestIntegerProducts:
    """Products of integer variables are linearized when the MIP solver is not given quadratic terms."""

    BOUNDS = {"i1": (-2, 3), "i2": (0, 4), "i3": (1, 3)}

    @staticmethod
    def objective(i1, i2, i3):
        return i1 * i2 - i2 * i3 + i1

    @staticmethod
    def constraints(i1, i2, i3):
        return {"c1": i1 * i3 + i2 >= 1, "c2": i1 * i2 + i2 * i3 <= 9}

    @pytest.mark.parametrize("mipSolver", ["Cbc", "Highs"])
    def test_optimal_value(self, mipSolver):
        """With HiGHS, the products were not linearized, unlike with Cbc."""
        import SHOTpy

        if not getattr(SHOTpy, "HAS_" + mipSolver.upper()):
            pytest.skip(f"SHOT is built without {mipSolver}")

        solver = make_solver({"Dual.MIP.Solver": {"Cbc": 2, "Highs": 3}[mipSolver]})
        problem = SHOTpy.Problem(solver)
        i1, i2, i3 = (
            problem.addVariable(name, SHOTpy.VariableType.Integer, *bounds) for name, bounds in self.BOUNDS.items()
        )

        # The products share their variables, and i1*i2 is in the objective and a constraint
        problem.setObjective(self.objective(i1, i2, i3))
        for name, constraint in self.constraints(i1, i2, i3).items():
            problem.addConstraint(constraint, name)
        problem.finalize()

        assert solver.setProblem(problem)

        names = auxiliary_variable_names(solver)
        assert sum(1 for name in names if name.startswith("s_bl_")) == 3, names

        assert solver.solveProblem()

        ranges = [range(lower, upper + 1) for lower, upper in self.BOUNDS.values()]
        expected = min(
            self.objective(*point) for point in itertools.product(*ranges) if all(self.constraints(*point).values())
        )

        assert solver.getPrimalBound() == pytest.approx(expected, abs=1e-6)
        assert solver.getCurrentDualBound() >= expected - 1e-6


class TestArgumentExtraction:
    """Linear and quadratic arguments of nonlinear expressions are replaced by shared auxiliary variables."""

    LEVELS = {"None": 0, "Arguments": 1, "ProductFactors": 2, "AllAffine": 3}
    MIP_SOLVERS = {"Gurobi": 1, "Highs": 3, "Scip": 4}

    # The MIP solvers that are given nonconvex quadratic constraints
    NONCONVEX_QUADRATIC_SOLVERS = ("Gurobi", "Scip")

    def make_solver(self, level, mipSolver="Highs", settings=None):
        import SHOTpy

        if not getattr(SHOTpy, "HAS_" + mipSolver.upper()):
            pytest.skip(f"SHOT is built without {mipSolver}")

        return make_solver(
            {
                "Model.Reformulation.NonlinearExpressions.ExtractLinearArguments": level,
                "Dual.MIP.Solver": self.MIP_SOLVERS[mipSolver],
                **(settings or {}),
            }
        )

    def make_convex_problem(self, solver):
        """A maximized objective with squares of sums, and x1 + 2*x2 in log and exp in two constraints."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x1, x2, x3 = (problem.addVariable(name, SHOTpy.VariableType.Real, 0.1, 2.0) for name in ("x1", "x2", "x3"))

        problem.setObjective(
            -((x1 + x2) ** 2) - (x2 - x3) ** 2 - x3 - SHOTpy.exp(x1 + x3), SHOTpy.ObjectiveDirection.Maximize
        )
        problem.addConstraint(SHOTpy.log(x1 + 2 * x2) + SHOTpy.log(2 * x3 + 1) >= 1.5, "c1")
        problem.addConstraint(SHOTpy.exp(x1 + 2 * x2) + SHOTpy.exp(x1 + x3) <= 30, "c2")
        problem.finalize()
        return problem

    def make_quadratic_problem(self, solver):
        """x1*x2 + x3^2 is the argument of two exponentials, once with the linear term x2."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x1, x2, x3 = (problem.addVariable(name, SHOTpy.VariableType.Real, 0.1, 2.0) for name in ("x1", "x2", "x3"))

        problem.setObjective(x1 + x2 + x3)
        problem.addConstraint(SHOTpy.exp(x1 * x2 + x3**2) + SHOTpy.exp(x1 * x2 + x3**2 + x2) >= 20, "c1")
        problem.addConstraint(x1 * x3 + x2 <= 5, "c2")
        problem.finalize()
        return problem

    def count_arguments(self, solver):
        return sum(1 for name in auxiliary_variable_names(solver) if name.startswith("s_arg_"))

    @pytest.mark.parametrize("level", LEVELS.values(), ids=LEVELS.keys())
    def test_auxiliary_variables(self, level):
        """x1 + 2*x2 needs one auxiliary variable; 2*x3 + 1 is extracted only with all affine arguments."""
        solver = self.make_solver(level)
        assert solver.setProblem(self.make_convex_problem(solver))

        # x1 + x2, x2 - x3, x1 + x3, x1 + 2*x2 and, with all affine arguments, 2*x3 + 1
        assert self.count_arguments(solver) == {0: 0, 1: 4, 2: 4, 3: 5}[level], auxiliary_variable_names(solver)

    @pytest.mark.parametrize("mipSolver", MIP_SOLVERS.keys())
    @pytest.mark.parametrize("level", LEVELS.values(), ids=LEVELS.keys())
    def test_optimal_value(self, level, mipSolver):
        """The problem is convex, so the optimum does not depend on the extraction or on the sign reversal."""
        values = []

        for extraction in (0, level):
            solver = self.make_solver(
                extraction,
                mipSolver,
                {"Termination.ObjectiveGap.Absolute": 1e-6, "Termination.ObjectiveGap.Relative": 0.0},
            )
            problem = self.make_convex_problem(solver)
            assert solver.setProblem(problem)
            assert solver.solveProblem()

            # The solution is accepted within the tolerance for nonlinear constraints
            tolerance = solver.getDoubleSetting("Primal.Tolerance.NonlinearConstraint")
            point = list(solver.getPrimalSolution().point)
            for name in ("c1", "c2"):
                assert problem.getConstraint(name).calculateNumericValue(point).error <= tolerance
            values.append(solver.getPrimalBound())

        assert values[0] == pytest.approx(values[1], abs=1e-4)

    @pytest.mark.parametrize("mipSolver", MIP_SOLVERS.keys())
    def test_quadratic_arguments(self, mipSolver):
        """The quadratic arguments are extracted only if the MIP solver is given nonconvex quadratic constraints."""
        solver = self.make_solver(3, mipSolver, {"Model.Reformulation.Quadratics.Strategy": 3})
        assert solver.setProblem(self.make_quadratic_problem(solver))

        reformulated = solver.getReformulatedProblem()
        quadratic = [C.name for C in reformulated.quadraticConstraints if C.name.startswith("s_arg_")]

        # x1*x2 + x3^2 and x1*x2 + x3^2 + x2 with Gurobi and SCIP, and none with HiGHS
        assert len(quadratic) == (2 if mipSolver in self.NONCONVEX_QUADRATIC_SOLVERS else 0), str(reformulated)

        solver = self.make_solver(
            3,
            mipSolver,
            {
                "Model.Reformulation.Quadratics.Strategy": 3,
                "Model.Reformulation.NonlinearExpressions.ExtractQuadraticArguments": False,
            },
        )
        assert solver.setProblem(self.make_quadratic_problem(solver))
        assert not any(C.name.startswith("s_arg_") for C in solver.getReformulatedProblem().quadraticConstraints)

    @pytest.mark.parametrize("level", LEVELS.values(), ids=LEVELS.keys())
    def test_convexity_kept(self, level):
        """x1/(1 + x1) is concave, but x1/w with w = 1 + x1 is not, so an argument whose variables are also in another
        operand is not extracted. The arguments of log and exp are, and the problem stays convex."""
        import SHOTpy

        solver = self.make_solver(level)
        problem = SHOTpy.Problem(solver)
        x1, x2, x3 = (problem.addVariable(name, SHOTpy.VariableType.Real, 0.1, 2.0) for name in ("x1", "x2", "x3"))

        problem.setObjective(x1 + x2 + x3)
        problem.addConstraint(x1 / (1 + x1) + x2 / (1 + x2) >= 0.5, "c1")
        problem.addConstraint(SHOTpy.log(x1 + x2 + 1) >= 0.5, "c2")
        problem.addConstraint(SHOTpy.exp(x1 + 2 * x2) <= 30, "c3")
        problem.finalize()
        assert solver.setProblem(problem)

        reformulated = solver.getReformulatedProblem()
        assert reformulated.properties.convexity == SHOTpy.ProblemConvexity.Convex, str(reformulated)

        # x1 + x2 + 1 and x1 + 2*x2, but not 1 + x1 and 1 + x2
        assert self.count_arguments(solver) == (0 if level == 0 else 2), auxiliary_variable_names(solver)

    def make_norm_problem(self, solver):
        """Two convex norms of sums sharing variables, whose quadratic arguments must not be extracted."""
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x, y, z = (problem.addVariable(name, SHOTpy.VariableType.Real, 0.1, 2.0) for name in ("x", "y", "z"))

        problem.setObjective(SHOTpy.sqrt((x + y) ** 2 + (y + z) ** 2) + SHOTpy.sqrt((x - z) ** 2 + y**2))
        problem.addConstraint(x + y + z >= 1, "c")
        problem.finalize()
        return problem

    @pytest.mark.parametrize("mipSolver", NONCONVEX_QUADRATIC_SOLVERS)
    @pytest.mark.parametrize("level", LEVELS.values(), ids=LEVELS.keys())
    def test_convex_quadratic_arguments(self, level, mipSolver):
        """A quadratic equality constraint is nonconvex, so the quadratic argument of a convex expression was made
        nonconvex by its extraction, and the problem was no longer solved to global optimality."""
        import SHOTpy

        values = []

        for extraction in (0, level):
            # The objective values are compared with a smaller tolerance than the default objective gap
            solver = self.make_solver(
                extraction,
                mipSolver,
                {
                    "Model.Reformulation.Quadratics.Strategy": 3,
                    "Termination.ObjectiveGap.Absolute": 1e-6,
                    "Termination.ObjectiveGap.Relative": 0.0,
                },
            )
            assert solver.setProblem(self.make_norm_problem(solver))

            reformulated = solver.getReformulatedProblem()
            assert not any(C.name.startswith("s_arg_") for C in reformulated.quadraticConstraints), str(reformulated)

            assert solver.solveProblem()
            assert solver.getModelReturnStatus() == SHOTpy.ModelReturnStatus.OptimalGlobal
            values.append(solver.getPrimalBound())

        assert values[0] == pytest.approx(values[1], abs=1e-4)


class TestPartitionedNonlinearObjective:
    """The partitioned terms of a nonlinear objective function are not also kept in its nonlinear expression."""

    @pytest.mark.parametrize("level", [0, 1])
    def test_monomial_and_partitioned_sum(self, level):
        """With a monomial term, the partitioned sum exp(x1) + exp(x1 + x2) was also kept in the objective function,
        so that it was counted twice."""
        import SHOTpy

        solver = make_solver(
            {
                "Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms": 0,
                "Model.Reformulation.NonlinearExpressions.ExtractLinearArguments": level,
            }
        )
        problem = SHOTpy.Problem(solver)
        x1, x2, x3 = (problem.addVariable(name, SHOTpy.VariableType.Real, 0.5, 2.0) for name in ("x1", "x2", "x3"))

        problem.setObjective(x1 * x2 * x3 + SHOTpy.exp(x1) + SHOTpy.exp(x1 + x2) - x3)
        problem.addConstraint(x1 + x2 + x3 >= 2, "c")
        problem.finalize()
        assert solver.setProblem(problem)

        reformulated = str(solver.getReformulatedProblem())
        objective = reformulated.split("subject to:")[0]

        assert sum(1 for name in auxiliary_variable_names(solver) if name.startswith("s_pnl_")) == 2, reformulated
        assert "exp" not in objective, reformulated
        assert "x1*x2*x3" in objective, reformulated


class TestTerminationWithPrimalSolution:
    """A dual problem that becomes infeasible after a primal solution has been found does not make it infeasible."""

    def test_not_infeasible(self):
        """With partitioning always, the cuts of the nonconvex terms made the dual problem infeasible, which was
        reported as an infeasible problem although the optimum had been found."""
        import SHOTpy

        solver = make_solver({"Model.Reformulation.ObjectiveFunction.PartitionNonlinearTerms": 0})
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.1, 3.0)
        y = problem.addVariable("y", SHOTpy.VariableType.Real, 0.1, 3.0)

        # The signomial and the monomial share both variables
        problem.setObjective(x**0.5 * y**0.5 + 0.1 * x * y * x, SHOTpy.ObjectiveDirection.Maximize)
        problem.addConstraint(x + y <= 2, "c")
        problem.finalize()

        assert solver.setProblem(problem)
        assert solver.solveProblem()

        assert solver.getPrimalBound() == pytest.approx(1.1041, abs=1e-3)
        assert solver.getTerminationReason() != SHOTpy.TerminationReason.InfeasibleProblem
        assert solver.getModelReturnStatus() == SHOTpy.ModelReturnStatus.FeasibleSolution


class TestProductsOfThreeVariablesWithoutExtraction:
    """Products of three variables stay nonlinear when monomials and signomials are not extracted."""

    EXTRACTION = {"Extracted": True, "NotExtracted": False}

    def make_problem(self, solver):
        import SHOTpy

        problem = SHOTpy.Problem(solver)
        x = [problem.addVariable(f"x{i}", SHOTpy.VariableType.Real, 1.0, 2.0) for i in range(4)]

        problem.setObjective(-(x[0] + x[1] + x[2] + x[3]))

        # Sums of products of three variables, which share variables with each other and with the bilinear term
        problem.addConstraint(x[0] * x[1] * x[3] + x[2] * x[3] * x[1] <= 6, "c1")
        problem.addConstraint(x[0] * x[2] * x[3] + 2 * x[1] * x[2] - x[0] <= 7, "c2")
        problem.finalize()
        return problem

    @pytest.mark.parametrize("extract", EXTRACTION.values(), ids=EXTRACTION.keys())
    def test_terms_kept(self, extract):
        """With the sums of the constraints, the products were replaced by zero, which gave empty linear constraints."""
        import SHOTpy

        solver = make_solver(
            {
                "Model.Reformulation.Monomials.Extract": extract,
                "Model.Reformulation.Signomials.Extract": extract,
            }
        )
        problem = self.make_problem(solver)

        point = [1.0, 1.25, 1.5, 1.5]
        c1 = problem.getConstraint("c1")
        c2 = problem.getConstraint("c2")

        assert isinstance(c1, SHOTpy.NonlinearConstraint), c1
        assert isinstance(c2, SHOTpy.NonlinearConstraint), c2
        assert c1.calculateNumericValue(point).functionValue == pytest.approx(1.875 + 2.8125)
        assert c2.calculateNumericValue(point).functionValue == pytest.approx(2.25 + 3.75 - 1.0)

    def test_optimal_value(self):
        """The optimal value does not depend on whether the products are extracted."""
        values = []

        for extract in self.EXTRACTION.values():
            solver = make_solver(
                {
                    "Model.Reformulation.Monomials.Extract": extract,
                    "Model.Reformulation.Signomials.Extract": extract,
                }
            )
            problem = self.make_problem(solver)
            assert solver.setProblem(problem)
            assert solver.solveProblem()

            point = list(solver.getPrimalSolution().point)
            for name in ("c1", "c2"):
                assert problem.getConstraint(name).calculateNumericValue(point).error <= 1e-6
            values.append(solver.getPrimalBound())

        assert values[0] == pytest.approx(values[1], abs=1e-4)
