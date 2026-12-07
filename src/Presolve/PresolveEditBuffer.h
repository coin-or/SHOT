/**
   The Supporting Hyperplane Optimization Toolkit (SHOT).

   @author Andreas Lundell, Åbo Akademi University

   @section LICENSE
   This software is licensed under the Eclipse Public License 2.0.
   Please see the README and LICENSE files for more information.
*/

#pragma once

#include "../Model/PresolveEdit.h"

#include <cstddef>
#include <memory>
#include <optional>

namespace SHOT
{

// What a presolve task has found, before it is applied. A task that computes edits only reads the problem and writes
// its edits and its step in the report here; TaskPresolveApplyEdits then applies them to the problem and records the
// step. A rejected change is then only an edit that is not applied.
struct PresolveEditBuffer
{
    PresolveEdits edits;

    // The step of the task in the presolve report, whose number of tightened variables the apply task sets
    PresolveStep step;
    bool hasStep = false;

    // The state of the problem when the task started, which the apply task compares in debug builds to check that the
    // task has not changed the problem itself
    std::optional<size_t> problemState;

    void clear()
    {
        edits.clear();
        step = PresolveStep();
        hasStep = false;
        problemState.reset();
    }
};

using PresolveEditBufferPtr = std::shared_ptr<PresolveEditBuffer>;

} // namespace SHOT
