#pragma once

#include "request.hpp"
#include "mecanum/result/inverse.hpp"
#include "mecanum/geometry.hpp"
#include "mecanum/kinematic.hpp"

#include "mecanum/check/request.hpp"
#include "mecanum/check/inverse_numerics.hpp"
#include "mecanum/check/inverse_output.hpp"

namespace lunokhod::mecanum::solve {

// Geometry, cached status, and kinematic object must describe the same configuration.
inline InverseResult solve_inverse(
    const TwistRequest& request,
    const Geometry& geometry,
    GeometryStatus geometry_status,
    const kinematics::MecanumKinematic& kinematic) {
    InverseResult result;
    result.request_status_ = check::check_request(request);
    if (*result.request_status_ != RequestStatus::compatible) { return result; }

    result.geometry_status_ = geometry_status;
    if (*result.geometry_status_ != GeometryStatus::valid) { return result; }

    result.numerics_status_ = check::check_inverse_numerics(geometry);
    if (*result.numerics_status_ != InverseNumericsStatus::valid) { return result; }

    const WheelSpeeds ws = kinematic.inverse_kinematics(request.twist_);
    result.output_status_ = check::check_inverse_output(ws);
    if (*result.output_status_ != InverseOutputStatus::valid) { return result; }

    result.wheel_speeds_ = ws;
    return result;
}

} // namespace lunokhod::mecanum::solve
