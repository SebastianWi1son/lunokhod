#pragma once

#include <common/check_pos_axis_feedback.hpp>
#include <common/check_vel_axis_feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/forward.hpp>
#include <cmath>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_input.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <common/check_twist_finite.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_output.hpp>

namespace lunokhod::axle_steered::ackermann::check {

// Classify every axis, including axes after a missing or non-finite measurement.
inline FeedbackReport check_feedback(const AckermannFeedback& feedback) {
    return {
        lunokhod::check::check_pos_axis_feedback(feedback.steer_fl_),
        lunokhod::check::check_pos_axis_feedback(feedback.steer_fr_),
        lunokhod::check::check_vel_axis_feedback(feedback.drive_rl_),
        lunokhod::check::check_vel_axis_feedback(feedback.drive_rr_),
    };
}

// Requires finite measurements and valid geometry; no wrapping or clamping.
inline SteeringFeedbackDomainStatus check_steering_feedback_angle(
    float angle, double y, const Geometry& geometry) {
    if (std::abs(double(angle)) >= std::acos(-1.0) * 0.5) {
        return SteeringFeedbackDomainStatus::angle_outside_domain;
    }
    const double sine = std::sin(double(angle));
    const double denominator = double(geometry.wheelbase_) * std::cos(double(angle)) + y * sine;
    // Positive denominator selects the branch continuous from straight ahead.
    if (denominator <= 0) { return SteeringFeedbackDomainStatus::curvature_outside_domain; }
    const double curvature = sine / denominator;
    return std::abs(curvature) * double(geometry.front_track_width_) * 0.5 < 1
        ? SteeringFeedbackDomainStatus::within_domain
        : SteeringFeedbackDomainStatus::curvature_outside_domain;
}

inline SteeringFeedbackDomainReport check_steering_feedback_domain(
    const ForwardInput& measured, const Geometry& geometry) {
    const double half_track = double(geometry.front_track_width_) * 0.5;
    return {
        check_steering_feedback_angle(measured.steer_fl_, half_track, geometry),
        check_steering_feedback_angle(measured.steer_fr_, -half_track, geometry),
    };
}

inline ForwardOutputStatus check_forward_output(const ForwardOutput& output) {
    switch (lunokhod::check::check_twist_finite(output.twist_)) {
        case TwistFiniteStatus::vx_non_finite: return ForwardOutputStatus::vx_non_finite;
        case TwistFiniteStatus::vy_non_finite: return ForwardOutputStatus::vy_non_finite;
        case TwistFiniteStatus::wz_non_finite: return ForwardOutputStatus::wz_non_finite;
        case TwistFiniteStatus::valid: break;
    }
    if (!std::isfinite(output.steer_fl_)) { return ForwardOutputStatus::steer_fl_non_finite; }
    if (!std::isfinite(output.steer_fr_)) { return ForwardOutputStatus::steer_fr_non_finite; }
    return ForwardOutputStatus::finite;
}

} // namespace lunokhod::axle_steered::ackermann::check
