/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Model/Constraints.h"

#include <iosfwd>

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
void reportPointEvaluation(const EnvironmentPtr& env, const std::string& filename, std::ostream& stream);

} // namespace SHOT
