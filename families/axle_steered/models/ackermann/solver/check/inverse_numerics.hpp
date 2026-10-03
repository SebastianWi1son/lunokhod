#pragma once

#include <cmath>
#include <families/axle_steered/shared/request.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/inverse_numerics_status.hpp>

namespace lunokhod::axle_steered::ackermann::check {

// Requires finite input, valid geometry and the ordinary steering domain.
// Matches the float intermediates used by Kinematics::inverse_kinematics().
inline InverseNumericsStatus check_inverse_numerics(
    const CurvatureRequest& request, const Geometry& geometry) {
    const float half_front = geometry.front_track_width_ * 0.5f;
    const float half_rear = geometry.rear_track_width_ * 0.5f;
    if (half_front <= 0) { return InverseNumericsStatus::front_half_track_non_positive; }
    if (half_rear <= 0) { return InverseNumericsStatus::rear_half_track_non_positive; }
    const float front = request.curvature_ * half_front;
    const float rear = request.curvature_ * half_rear;
    if (!std::isfinite(front)) { return InverseNumericsStatus::front_offset_non_finite; }
    if (!std::isfinite(rear)) { return InverseNumericsStatus::rear_offset_non_finite; }
    const float numerator = geometry.wheelbase_ * request.curvature_;
    if (!std::isfinite(numerator)) { return InverseNumericsStatus::steering_numerator_non_finite; }
    if (request.curvature_ != 0 && numerator == 0) { return InverseNumericsStatus::steering_numerator_underflow; }
    const float left = 1.0f - front;
    const float right = 1.0f + front;
    if (left <= 0) { return InverseNumericsStatus::steer_fl_denominator_non_positive; }
    if (right <= 0) { return InverseNumericsStatus::steer_fr_denominator_non_positive; }
    const float angle_left = std::atan2(numerator, left);
    const float angle_right = std::atan2(numerator, right);
    const double half_pi = std::acos(-1.0) * 0.5;
    if (std::abs(double(angle_left)) >= half_pi || (request.curvature_ != 0 && angle_left == 0)) {
        return InverseNumericsStatus::steer_fl_not_representable;
    }
    if (std::abs(double(angle_right)) >= half_pi || (request.curvature_ != 0 && angle_right == 0)) {
        return InverseNumericsStatus::steer_fr_not_representable;
    }
    const float factor_left = 1.0f - rear;
    const float factor_right = 1.0f + rear;
    const float drive_left = request.speed_ * factor_left;
    const float drive_right = request.speed_ * factor_right;
    if (!std::isfinite(drive_left)) { return InverseNumericsStatus::drive_rl_numerator_non_finite; }
    if (!std::isfinite(drive_right)) { return InverseNumericsStatus::drive_rr_numerator_non_finite; }
    // A truly stationary wheel is valid; rounding a nonzero target to zero is not.
    const double exact_rear = double(request.curvature_) * double(geometry.rear_track_width_) * 0.5;
    if (request.speed_ != 0 && factor_left == 0 && exact_rear != 1) {
        return InverseNumericsStatus::drive_rl_factor_not_representable;
    }
    if (request.speed_ != 0 && factor_right == 0 && exact_rear != -1) {
        return InverseNumericsStatus::drive_rr_factor_not_representable;
    }
    if (request.speed_ != 0 && factor_left != 0 && drive_left == 0) { return InverseNumericsStatus::drive_rl_numerator_underflow; }
    if (request.speed_ != 0 && factor_right != 0 && drive_right == 0) { return InverseNumericsStatus::drive_rr_numerator_underflow; }
    if (drive_left != 0 && drive_left / geometry.wheel_radius_ == 0) { return InverseNumericsStatus::drive_rl_target_underflow; }
    if (drive_right != 0 && drive_right / geometry.wheel_radius_ == 0) { return InverseNumericsStatus::drive_rr_target_underflow; }
    return InverseNumericsStatus::valid;
}

} // namespace lunokhod::axle_steered::ackermann::check
