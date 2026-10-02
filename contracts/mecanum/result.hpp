#pragma once

#include "mecanum/result/inverse.hpp"
#include "mecanum/result/forward.hpp"

namespace lunokhod::mecanum {

struct SolveResult {
    // Requested motion -> ideal wheel velocities.
    InverseResult inverse_;

    // Measured wheel velocities -> inferred body motion.
    ForwardResult forward_;
};

} // namespace lunokhod::mecanum
