/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include <cstddef>
#include <vector>

#include "../Structs.h"

namespace SHOT
{

// The positions where an assignment differs from the incumbent, in increasing order. Of more than maxFree, those that
// differ most often are kept
VectorInteger selectRINSFreeVariables(
    const VectorDouble& incumbent, const std::vector<VectorDouble>& assignments, size_t maxFree);

// Whether the assignment agrees with the incumbent outside the free positions, which are in increasing order
bool isInRINSNeighborhood(
    const VectorDouble& assignment, const VectorDouble& incumbent, const VectorInteger& freeVariables);

} // namespace SHOT
