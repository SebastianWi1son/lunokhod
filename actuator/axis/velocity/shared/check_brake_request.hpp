#pragma once

#include <actuator/axis/velocity/shared/brake_request.hpp>

#include <cmath>
#include <cstdint>
#include <limits>

namespace lunokhod::actuator::velocity::check {

inline BrakeRequestStatus check_effort_limit(float limit_effort) {
    if (!std::isfinite(limit_effort)) { return BrakeRequestStatus::limit_effort_non_finite; }
    if (limit_effort <= 0.0f) { return BrakeRequestStatus::limit_effort_non_positive; }
    constexpr float max_effort = static_cast<float>(std::numeric_limits<std::int16_t>::max());
    if (limit_effort > max_effort) { return BrakeRequestStatus::limit_effort_out_of_range; }
    return BrakeRequestStatus::valid;
}

inline BrakeRequestStatus check_brake_request(const ImmediateBrakeRequest& request) {
    return check_effort_limit(request.limit_effort_);
}

inline BrakeRequestStatus check_brake_request(const PlannedBrakeRequest& request) {
    const auto effort_status = check_effort_limit(request.limit_effort_);

    if (effort_status != BrakeRequestStatus::valid) { return effort_status; }
    if (!std::isfinite(request.max_deceleration_)) { return BrakeRequestStatus::deceleration_non_finite; }
    if (request.max_deceleration_ <= 0.0f) { return BrakeRequestStatus::deceleration_non_positive; }
    if (!std::isfinite(request.max_jerk_)) { return BrakeRequestStatus::jerk_non_finite; }
    if (request.max_jerk_ <= 0.0f) { return BrakeRequestStatus::jerk_non_positive; }

    return BrakeRequestStatus::valid;
}

inline BrakeRequestStatus check_brake_request(
    const BrakeReferenceRequest& request) {
    const auto status = check_effort_limit(request.limit_effort_);
    if (status != BrakeRequestStatus::valid) {
        return status;
    }
    if (!std::isfinite(request.speed_reference_)) {
        return BrakeRequestStatus::speed_reference_non_finite;
    }
    return BrakeRequestStatus::valid;
}

}  // namespace lunokhod::actuator::velocity::check
