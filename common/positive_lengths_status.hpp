#pragma once

namespace lunokhod {

enum class PositiveLengthsStatus {
    // Finite and strictly positive lengths only, not full model validity.
    valid,
    non_finite,
    non_positive,
};

} // namespace lunokhod
