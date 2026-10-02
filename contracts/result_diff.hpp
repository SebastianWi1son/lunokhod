#pragma once

#include "result_inverse_diff.hpp"
#include "result_forward_diff.hpp"

namespace lunokhod {

struct DiffSolveResult {
    // Requested motion -> ideal wheel velocities.
    DiffInverseResult inverse_;

    // Measured wheel velocities -> inferred body motion.
    DiffForwardResult forward_;
};

}  // namespace lunokhod