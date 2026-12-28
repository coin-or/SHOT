"""
Tests of where SHOTpy writes its log.
"""

import contextlib
import io

import SHOTpy


class TestOutput:
    """Tests of the console output and the log file."""

    def test_output_is_written_to_sys_stdout(self, capsys):
        """The log is written to sys.stdout, where e.g. a Jupyter kernel on Windows shows it, so that the reason why
        setProblem() returns False is shown."""
        solver = SHOTpy.Solver()

        assert not solver.setProblem("missing_problem.osil")
        assert 'Problem file "missing_problem.osil" does not exist.' in capsys.readouterr().out

    def test_output_follows_redirected_sys_stdout(self):
        """sys.stdout is looked up for each message, so redirecting it also redirects the log."""
        solver = SHOTpy.Solver()
        output = io.StringIO()

        with contextlib.redirect_stdout(output):
            assert not solver.setProblem("missing_problem.osil")

        assert "does not exist" in output.getvalue()

    def test_log_file_has_error_when_call_returns(self, tmp_path):
        """Errors are flushed to the log file at once, not only when the solver is destroyed."""
        solver = SHOTpy.Solver()
        logFile = tmp_path / "shot.log"

        solver.setLogFile(str(logFile))

        assert not solver.setProblem(str(tmp_path / "missing_problem.osil"))
        assert "does not exist" in logFile.read_text()

    def test_solve_writes_to_sys_stdout(self, capsys):
        """The log of solveProblem(), which releases the GIL, is also written to sys.stdout."""
        solver = SHOTpy.Solver()
        problem = SHOTpy.Problem(solver)
        x = problem.addVariable("x", SHOTpy.VariableType.Real, 0.0, 5.0)
        b = problem.addVariable("b", SHOTpy.VariableType.Binary)
        problem.setObjective(-x - b)
        problem.addConstraint(SHOTpy.exp(x) + b <= 5, "c")
        problem.finalize()

        assert solver.setProblem(problem)
        capsys.readouterr()

        assert solver.solveProblem()
        assert "Iteration" in capsys.readouterr().out

    def test_solution_report_ends_with_warnings(self, capsys):
        """The solution report lists each warning once, with the first of the variables it is about, and has no list
        without warnings."""
        for upperBound, hasWarning in [(10, True), (9, False)]:
            solver = SHOTpy.Solver()
            solver.updateSetting("Model.Variables.Integer.MaximumUpperBound", 10.0)
            problem = SHOTpy.Problem(solver)
            variables = [problem.addVariable(f"i{k}", SHOTpy.VariableType.Integer, 0, upperBound) for k in range(7)]
            problem.setObjective(-SHOTpy.sum(variables))
            problem.addConstraint(SHOTpy.exp(0.1 * variables[0]) + SHOTpy.exp(0.1 * variables[1]) <= 100, "c")
            problem.finalize()

            assert solver.setProblem(problem)
            assert solver.solveProblem()
            capsys.readouterr()
            solver.outputSolutionReport()
            report = capsys.readouterr().out

            if hasWarning:
                (warning,) = solver.getWarnings()
                assert warning.type == SHOTpy.WarningType.VariablesAtMaximumBounds
                assert warning.details == [f"i{k}" for k in range(7)]
                assert report.count(" Warnings:") == 1
                assert f"{warning.description}: i0, i1, i2, i3, i4 and 2 more" in report

            else:
                assert solver.getWarnings() == []
                assert " Warnings:" not in report
