#pragma once

#include "mecanum/inverse_result.hpp"
#include "mecanum/forward_result.hpp"

namespace lunokhod::mecanum {

struct SolveResult {
    // Requested motion -> ideal wheel velocities.
    InverseResult inverse_;

    // Measured wheel velocities -> inferred body motion.
    ForwardResult forward_;
};

} // namespace lunokhod::mecanum