#pragma once

#include <cmath>
#include <families/axle_steered/shared/request.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/inverse.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/inverse_output.hpp>

namespace lunokhod::axle_steered::ackermann::check {

// Requires a finite request and geometry that passed check_geometry().
inline SteeringDomainStatus check_steering_domain(
    const CurvatureRequest& request,
    const Geometry& geometry) {
    // Widen before multiplication to avoid float product overflow.
    const double curvature = static_cast<double>(request.curvature_);
    const double half_front_track =
        static_cast<double>(geometry.front_track_width_) * 0.5;
    const double curvature_extent =
        std::abs(curvature) * half_front_track;

    return curvature_extent < 1.0
        ? SteeringDomainStatus::within_domain
        : SteeringDomainStatus::outside_domain;
}

// Reports the first non-finite field in declaration order.
inline InverseOutputStatus check_inverse_output(
    const InverseOutput& output) {
    if (!std::isfinite(output.steer_fl_)) { return InverseOutputStatus::steer_fl_non_finite; }
    if (!std::isfinite(output.steer_fr_)) { return InverseOutputStatus::steer_fr_non_finite; }
    if (!std::isfinite(output.drive_rl_)) {
        return InverseOutputStatus::drive_rl_non_finite;
    }
    if (!std::isfinite(output.drive_rr_)) {
        return InverseOutputStatus::drive_rr_non_finite;
    }
    return InverseOutputStatus::finite;
}

} // namespace lunokhod::axle_steered::ackermann::check
