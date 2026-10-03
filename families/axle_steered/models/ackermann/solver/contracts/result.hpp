#pragma once

#include <families/axle_steered/models/ackermann/solver/contracts/result/inverse.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/result/forward.hpp>

namespace lunokhod::axle_steered::ackermann {

struct SolveResult {
    InverseResult inverse_;
    ForwardResult forward_;
};

} // namespace lunokhod::axle_steered::ackermann
