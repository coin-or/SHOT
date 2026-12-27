/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "NLPSolverIpoptRelaxed.h"

#include "../Settings.h"

#include "../Model/Problem.h"

namespace SHOT
{

NLPSolverIpoptRelaxed::NLPSolverIpoptRelaxed(EnvironmentPtr envPtr, ProblemPtr source) : INLPSolver(envPtr)
{
    sourceProblem = source;

    for(auto& V : sourceProblem->allVariables)
        originalVariableType.push_back(V->properties.type);

    updateSettings();

    ipoptProblem = new IpoptProblem(env, sourceProblem);
    ipoptApplication = new Ipopt::IpoptApplication(false);

    // Holding the journal by its own type keeps GCC from warning about reading outside the object in an inlined
    // destructor of another journal class, which it assumes as a possible type of an Ipopt::Journal
    Ipopt::SmartPtr<IpoptJournal> jrnl = new IpoptJournal(envPtr, "console", Ipopt::J_ALL);
    jrnl->SetPrintLevel(Ipopt::J_DBG, Ipopt::J_NONE);
    if(!ipoptApplication->Jnlst()->AddJournal(Ipopt::GetRawPtr(jrnl)))
        envPtr->output->outputError("        Failed to register IpoptJournal for IPOPT output.");

    setInitialSettings();

    ipoptProblem->lowerBounds = sourceProblem->getVariableLowerBounds();
    ipoptProblem->upperBounds = sourceProblem->getVariableUpperBounds();

    // From Ipopt 3.13, the options file has already been read in setInitialSettings(), and the options in it must still
    // be changeable when Ipopt reads it again here, see applyOptionsFile()
#if defined(IPOPT_VERSION_MAJOR) && (IPOPT_VERSION_MAJOR > 3 || (IPOPT_VERSION_MAJOR == 3 && IPOPT_VERSION_MINOR >= 13))
    Ipopt::ApplicationReturnStatus ipoptStatus = ipoptApplication->Initialize(true);
#else
    Ipopt::ApplicationReturnStatus ipoptStatus = ipoptApplication->Initialize();
#endif

    if(ipoptStatus != Ipopt::Solve_Succeeded)
    {
        env->output->outputError(" Error when initializing Ipopt.");
    }
}

void NLPSolverIpoptRelaxed::setSolverSpecificInitialSettings()
{
    ipoptApplication->Options()->SetNumericValue(
        "constr_viol_tol", env->settings->getSetting<double>("Subsolver.Ipopt.ConstraintViolationTolerance") + 1e-12);

    ipoptApplication->Options()->SetNumericValue(
        "tol", env->settings->getSetting<double>("Subsolver.Ipopt.RelativeConvergenceTolerance") + 1e-12);

    // Without an iteration limit, Ipopt's own default is used
    if(int iterationLimit = env->settings->getSetting<int>("Primal.FixedInteger.IterationLimit"); iterationLimit > 0)
        ipoptApplication->Options()->SetIntegerValue("max_iter", iterationLimit);

    CPUTimeLimit = env->settings->getSetting<double>("Primal.FixedInteger.TimeLimit");
    ipoptApplication->Options()->SetNumericValue("max_cpu_time", CPUTimeLimit);
}

VectorDouble NLPSolverIpoptRelaxed::getSolution() { return (NLPSolverIpoptBase::getSolution()); }
} // namespace SHOT