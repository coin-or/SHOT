/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Environment.h"

#include <string>

namespace SHOT
{

// The problem as an OSiL document, which SHOT and, e.g., SCIP read: the variables with their types and bounds, the
// objective function, the constraints with their linear, quadratic, monomial and signomial terms and nonlinear
// expressions, and the special ordered sets. The names of the variables and constraints are kept, and the constant of
// a constraint is moved to its bounds. A missing bound is written as missing. Throws std::runtime_error that names the
// construct and where it is, e.g., a nonfinite coefficient, rather than writing a different problem.
std::string getProblemAsOSiL(const ProblemPtr& problem);

// Writes the problem to the file in the debug directory, and warns if it cannot be written
void writeDebugProblemOSiL(const EnvironmentPtr& env, const ProblemPtr& problem, const std::string& filename);

} // namespace SHOT
