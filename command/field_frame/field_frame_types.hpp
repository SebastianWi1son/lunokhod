#pragma once

#include <optional>

#include <common/twist_finite_status.hpp>
#include <common/types.hpp>

namespace lunokhod::field_frame {

enum class HeadingStatus {
    valid,
    non_finite,
};

struct ToBodyResult {
    // Both input facts are always reported; one failure does not hide the other.
    TwistFiniteStatus field_status_ = TwistFiniteStatus::valid;
    HeadingStatus heading_status_ = HeadingStatus::valid;

    // Absent unless both inputs are valid: the rotation was not attempted.
    std::optional<TwistFiniteStatus> output_status_;

    // Present only when the rotated request is finite.
    // Body frame: +x forward, +y left, +wz counterclockwise; same units as the field request.
    std::optional<Twist> body_;
};

}  // namespace lunokhod::field_frame
