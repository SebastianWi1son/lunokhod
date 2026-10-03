#pragma once

#include <algorithm>
#include <cmath>
#include <families/axle_steered/models/ackermann/kinematics/contracts/geometry.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_input.hpp>
#include <families/axle_steered/models/ackermann/kinematics/contracts/forward_output.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/consistency_tolerance.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/report/consistency.hpp>

namespace lunokhod::axle_steered::ackermann::check {

// Requires finite input/output, valid geometry/tolerances and supported steering.
inline ConsistencyReport check_consistency(const ForwardInput& measured,
                                          const ForwardOutput& candidate,
                                          const Geometry& geometry,
                                          const ConsistencyTolerance& tolerance) {
    const double half_track = double(geometry.front_track_width_) * 0.5;
    const double length = geometry.wheelbase_;
    const double sine_fl = std::sin(double(measured.steer_fl_));
    const double cosine_fl = std::cos(double(measured.steer_fl_));
    const double sine_fr = std::sin(double(measured.steer_fr_));
    const double cosine_fr = std::cos(double(measured.steer_fr_));
    const double curvature_fl = sine_fl / (length * cosine_fl + half_track * sine_fl);
    const double curvature_fr = sine_fr / (length * cosine_fr - half_track * sine_fr);
    const double qx_fl = double(candidate.twist_.vx_) - double(candidate.twist_.wz_) * half_track;
    const double qx_fr = double(candidate.twist_.vx_) + double(candidate.twist_.wz_) * half_track;
    const double qy = double(candidate.twist_.wz_) * length;
    const double residual_fl = -sine_fl * qx_fl + cosine_fl * qy;
    const double residual_fr = -sine_fr * qx_fr + cosine_fr * qy;
    const double curvature_limit = double(tolerance.curvature_absolute_)
        + double(tolerance.curvature_relative_) * std::max(std::abs(curvature_fl), std::abs(curvature_fr));
    const double limit_fl = double(tolerance.lateral_velocity_absolute_)
        + double(tolerance.lateral_velocity_relative_) * std::hypot(qx_fl, qy);
    const double limit_fr = double(tolerance.lateral_velocity_absolute_)
        + double(tolerance.lateral_velocity_relative_) * std::hypot(qx_fr, qy);
    return {curvature_fl, curvature_fr, residual_fl, residual_fr,
        std::abs(curvature_fl - curvature_fr) <= curvature_limit,
        std::abs(residual_fl) <= limit_fl, std::abs(residual_fr) <= limit_fr};
}

} // namespace lunokhod::axle_steered::ackermann::check
