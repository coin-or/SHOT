/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Model/Constraints.h"

#include <fstream>
#include <optional>

namespace SHOT
{

struct PointViolation
{
    std::string type;
    std::string name;
    double amount;
};

struct PointEvaluation
{
    double objectiveValue;
    NumericConstraintValues constraintValues;
    std::vector<PointViolation> violations;
};

VectorDouble readPoint(const ProblemPtr& problem, const std::string& filename);
PointEvaluation evaluatePoint(const ProblemPtr& problem, const VectorDouble& point, double linearTolerance,
    double nonlinearTolerance, double integerTolerance,
    const std::vector<std::pair<double, double>>& variableBounds = { });
// The point of the original problem with the values of the auxiliary variables of the reformulated problem, calculated
// from their definitions; a variable eliminated by presolve keeps its value. Empty if the point cannot be lifted, e.g.,
// if an auxiliary variable cannot be calculated, with the reason. The notes are, e.g., the choices made at selector
// ties.
std::optional<VectorDouble> liftPointToReformulatedProblem(
    const EnvironmentPtr& env, const VectorDouble& originalPoint, std::string& reason, VectorString& notes);
// A table of evaluated points in the debug directory, with the columns problem, kind, name, value, lower, upper and
// violation, and one line per objective, variable, constraint and other restriction, flushed after each problem. A
// missing bound is inf, and values that do not apply are empty. Nothing is written without a debug directory.
class PointEvaluationFile
{
public:
    // Opens the file of the name in Output.Debug.Path and writes the header, if debug output is enabled
    PointEvaluationFile(const EnvironmentPtr& env, const std::string& filename);

    inline bool isOpen() const { return (file.is_open()); }

    // A single line, e.g., for an evaluation that is inconclusive, with the reason as name
    void addLine(const std::string& problemName, const std::string& kind, const std::string& name,
        const std::optional<double>& value, const std::optional<double>& lowerBound,
        const std::optional<double>& upperBound, double violation);

    // The variables of the problem at the point, with the bounds given or else those of the problem
    void addVariables(const std::string& problemName, const std::string& kind, const ProblemPtr& problem,
        const VectorDouble& point, const std::vector<std::pair<double, double>>& variableBounds);

    // The objective, variables, integrality, constraints and the violated semicontinuous domains and special ordered
    // sets of the problem at the point, with the bounds of the variables given or else those of the problem
    void addEvaluation(const std::string& problemName, const ProblemPtr& problem, const VectorDouble& point,
        const PointEvaluation& evaluation, const std::vector<std::pair<double, double>>& variableBounds);

private:
    void write(const std::string& problemName, const std::string& kind, const std::string& name,
        const std::optional<double>& value, const std::optional<double>& lowerBound,
        const std::optional<double>& upperBound, double violation);

    std::ofstream file;
};

// Writes the evaluation of the point in the file, in the original and reformulated problems, to the log at the info
// level and to point_evaluation.csv in the debug directory, as for --evaluate-point
void reportPointEvaluation(const EnvironmentPtr& env, const std::string& filename);

} // namespace SHOT
