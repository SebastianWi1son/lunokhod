#pragma once

#include "diff/result/inverse.hpp"
#include "diff/result/forward.hpp"

namespace lunokhod::diff {

struct SolveResult {
    // Requested motion -> ideal wheel velocities.
    InverseResult inverse_;

    // Measured wheel velocities -> inferred body motion.
    ForwardResult forward_;
};

}  // namespace lunokhod::diff
