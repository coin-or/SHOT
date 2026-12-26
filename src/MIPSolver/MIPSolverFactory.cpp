/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "MIPSolverFactory.h"

#include "IMIPSolver.h"

#ifdef HAS_CPLEX
#include "MIPSolverCplex.h"
#endif

#ifdef HAS_GUROBI
#include "MIPSolverGurobi.h"
#endif

#ifdef HAS_CBC
#include "MIPSolverCbc.h"
#endif

#ifdef HAS_HIGHS
#include "MIPSolverHighs.h"
#endif

#ifdef HAS_SCIP
#include "MIPSolverSCIP.h"
#endif

namespace SHOT
{

MIPSolverPtr createMIPSolver(EnvironmentPtr env, ES_MIPSolver solver)
{
    switch(solver)
    {
#ifdef HAS_CPLEX
    case ES_MIPSolver::Cplex:
        return (std::make_shared<MIPSolverCplex>(env));
#endif
#ifdef HAS_GUROBI
    case ES_MIPSolver::Gurobi:
        return (std::make_shared<MIPSolverGurobi>(env));
#endif
#ifdef HAS_CBC
    case ES_MIPSolver::Cbc:
        return (std::make_shared<MIPSolverCbc>(env));
#endif
#ifdef HAS_HIGHS
    case ES_MIPSolver::Highs:
        return (std::make_shared<MIPSolverHighs>(env));
#endif
#ifdef HAS_SCIP
    case ES_MIPSolver::SCIP:
        return (std::make_shared<MIPSolverSCIP>(env));
#endif
    default:
        return (nullptr);
    }
}

} // namespace SHOT
