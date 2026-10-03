#pragma once

#include <families/fixed_wheel/models/diff/solver/contracts/result/inverse.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/result/forward.hpp>

namespace lunokhod::fixed_wheel::diff {

struct SolveResult {
    // Requested motion -> ideal wheel velocities.
    InverseResult inverse_;

    // Measured wheel velocities -> inferred body motion.
    ForwardResult forward_;
};

}  // namespace lunokhod::fixed_wheel::diff
