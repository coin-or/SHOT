/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Enums.h"
#include "../Environment.h"
#include "../Structs.h"

namespace SHOT
{

// A new instance of the adapter of the MIP solver, e.g., for an auxiliary problem beside the dual problem, or nullptr
// if the solver is not compiled in. The problem is not initialized
MIPSolverPtr createMIPSolver(EnvironmentPtr env, ES_MIPSolver solver);

} // namespace SHOT
