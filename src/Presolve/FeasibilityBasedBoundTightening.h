/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Structs.h"

#include <string>

namespace SHOT
{

class Problem;

// Feasibility-based bound tightening of a problem: passes over its constraints, each propagating the bounds of the
// variables through one constraint with Problem::doFBBTOnConstraint(), until a pass tightens no bound or only tightens
// bounds of continuous variables by less than Presolve.FeasibilityBased.MinImprovement.Relative of their width, the
// maximal number of passes in Presolve.FeasibilityBased.MaxPasses is reached, or the time limit has passed. The
// propagation through the terms and expressions is part of the model, and the passes, the settings, the time limit and
// the result are here. Artificial bounds of integer variables are regarded as infinite.
class DllExport FeasibilityBasedBoundTightening
{
public:
    // The time is counted in the given timer, or in the presolve timer of the problem if none is given. The bounds of
    // the original variables tightened in a reformulated problem are also copied to the original problem. The result
    // is shown on the debug log; the presolve report shows it on the info log.
    static BoundTighteningResult run(ProblemPtr problem, const std::string& timer = "");
};

} // namespace SHOT
