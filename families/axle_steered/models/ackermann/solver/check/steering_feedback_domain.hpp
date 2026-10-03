#pragma once

#include <cmath>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_input.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/steering_feedback_domain.hpp>

namespace lunokhod::axle_steered::ackermann::check {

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

} // namespace lunokhod::axle_steered::ackermann::check
