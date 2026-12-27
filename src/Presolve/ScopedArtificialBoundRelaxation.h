/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Structs.h"

#include "../Model/Variables.h"

#include <memory>
#include <vector>

namespace SHOT
{

class Problem;
using ProblemPtr = std::shared_ptr<Problem>;

// Makes the artificial bounds of the integer variables of a problem infinite while bounds are derived from the bounds
// of its variables. An artificial bound is removed if a dual solution is found at it, and a bound derived from it would
// then remain although it is not valid. The artificial bounds are given back by restore(), or when the object is
// destroyed, except where a tighter bound has been found, which is valid since no artificial bound was used for it.
class DllExport ScopedArtificialBoundRelaxation
{
public:
    explicit ScopedArtificialBoundRelaxation(ProblemPtr problem);
    ~ScopedArtificialBoundRelaxation();

    ScopedArtificialBoundRelaxation(const ScopedArtificialBoundRelaxation&) = delete;
    ScopedArtificialBoundRelaxation& operator=(const ScopedArtificialBoundRelaxation&) = delete;

    void restore();

private:
    struct RelaxedVariable
    {
        VariablePtr variable;
        double lowerBound;
        double upperBound;
        VariableProperties properties;
        bool isLowerBoundRelaxed;
        bool isUpperBoundRelaxed;
    };

    ProblemPtr problem;
    std::vector<RelaxedVariable> relaxedVariables;
};

} // namespace SHOT
