#pragma once

#include <common/positive_lengths_status.hpp>

namespace lunokhod::axle_steered::ackermann {

// Describes dimension validity only, not request reachability.
using GeometryStatus = PositiveLengthsStatus;

enum class ToleranceStatus { valid, non_finite, negative };

} // namespace lunokhod::axle_steered::ackermann
