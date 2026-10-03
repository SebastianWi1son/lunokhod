#pragma once

#include <cmath>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_input.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/forward_numerics_status.hpp>

namespace lunokhod::axle_steered::ackermann::check {

// Requires finite measurements and valid geometry.
// Matches the float intermediates used by Kinematics::forward_kinematics().
inline ForwardNumericsStatus check_forward_numerics(const ForwardInput& measured,
                                                   const Geometry& geometry) {
    const float left = geometry.wheel_radius_ * measured.drive_rl_;
    const float right = geometry.wheel_radius_ * measured.drive_rr_;
    if (!std::isfinite(left)) { return ForwardNumericsStatus::drive_rl_velocity_non_finite; }
    if (!std::isfinite(right)) { return ForwardNumericsStatus::drive_rr_velocity_non_finite; }
    if (measured.drive_rl_ != 0 && left == 0) { return ForwardNumericsStatus::drive_rl_velocity_underflow; }
    if (measured.drive_rr_ != 0 && right == 0) { return ForwardNumericsStatus::drive_rr_velocity_underflow; }
    const float sum = left + right;
    if (!std::isfinite(sum)) { return ForwardNumericsStatus::velocity_sum_non_finite; }
    if (sum != 0 && sum * 0.5f == 0) { return ForwardNumericsStatus::speed_underflow; }
    const float difference = right - left;
    if (!std::isfinite(difference)) { return ForwardNumericsStatus::velocity_difference_non_finite; }
    if (difference != 0 && difference / geometry.rear_track_width_ == 0) { return ForwardNumericsStatus::yaw_rate_underflow; }
    return ForwardNumericsStatus::valid;
}

} // namespace lunokhod::axle_steered::ackermann::check
