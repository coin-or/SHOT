/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#include "RINSNeighborhood.h"

#include <algorithm>
#include <cassert>

namespace SHOT
{

VectorInteger selectRINSFreeVariables(
    const VectorDouble& incumbent, const std::vector<VectorDouble>& assignments, size_t maxFree)
{
    std::vector<int> counts(incumbent.size(), 0);

    for(auto& A : assignments)
    {
        assert(A.size() == incumbent.size());

        for(size_t k = 0; k < incumbent.size(); k++)
        {
            if(A[k] != incumbent[k])
                counts[k]++;
        }
    }

    VectorInteger freeVariables;

    for(size_t k = 0; k < incumbent.size(); k++)
    {
        if(counts[k] > 0)
            freeVariables.push_back(static_cast<int>(k));
    }

    if(freeVariables.size() > maxFree)
    {
        std::stable_sort(
            freeVariables.begin(), freeVariables.end(), [&](int a, int b) { return (counts[a] > counts[b]); });
        freeVariables.resize(maxFree);
        std::sort(freeVariables.begin(), freeVariables.end());
    }

    return (freeVariables);
}

bool isInRINSNeighborhood(
    const VectorDouble& assignment, const VectorDouble& incumbent, const VectorInteger& freeVariables)
{
    size_t next = 0;

    for(size_t k = 0; k < incumbent.size(); k++)
    {
        if(next < freeVariables.size() && freeVariables[next] == static_cast<int>(k))
        {
            next++;
            continue;
        }

        if(assignment[k] != incumbent[k])
            return (false);
    }

    return (true);
}

} // namespace SHOT
