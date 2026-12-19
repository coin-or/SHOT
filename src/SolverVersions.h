/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <optional>
#include <string>
#include <vector>

// The versions of the compiled MIP and NLP solvers, without creating a solver. Each is defined beside the solver
// interface, which includes the solver's headers, so that other files do not need them.
namespace SHOT::SolverVersions
{
#ifdef HAS_CBC
std::string getCbcVersion();
#endif
#ifdef HAS_CPLEX
std::string getCplexVersion();
#endif
#ifdef HAS_GUROBI
std::string getGurobiVersion();
#endif
#ifdef HAS_HIGHS
std::string getHighsVersion();
#endif
#ifdef HAS_SCIP
std::string getSCIPVersion();
#endif
#ifdef HAS_IPOPT
std::string getIpoptVersion();
// The values of Ipopt's option linear_solver that are linked into Ipopt, or with linkedOnly false, also those that
// Ipopt can load from a library at runtime, such as HSL; whether that library exists is not checked. No value before
// Ipopt 3.14, which cannot tell.
std::optional<std::vector<std::string>> getIpoptLinearSolvers(bool linkedOnly);
#endif
#ifdef HAS_UNO
std::string getUnoVersion();
#endif
#ifdef HAS_CONOPT
// Empty if the CONOPT library cannot be loaded
std::string getConoptVersion();
#endif
} // namespace SHOT::SolverVersions
