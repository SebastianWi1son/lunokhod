#pragma once

#include "request.hpp"
#include "mecanum/inverse_result.hpp"
#include "kinematic/kinematic_mecanum.hpp"

#include "check_request.hpp"
#include "check_geometry.hpp"
#include "check_inverse_numerics.hpp"
#include "check_inverse_output.hpp"

namespace lunokhod::mecanum::detail {


inline InverseResult solve_inverse(const TwistRequest& request, const Geometry& geometry) {
    InverseResult result;
    result.request_status_ = check_request(request);
    if (*result.request_status_ != RequestStatus::compatible) { return result; }

    result.geometry_status_ = check_geometry(geometry);
    if (*result.geometry_status_ != GeometryStatus::valid) { return result; }

    result.numerics_status_ = check_inverse_numerics(geometry);
    if (*result.numerics_status_ != InverseNumericsStatus::valid) { return result; }

    const kinematics::MecanumKinematic kinematic(geometry.half_wheelbase_,
                                                 geometry.half_track_width_,
                                                 geometry.wheel_radius_);
    const WheelSpeeds ws = kinematic.inverse_kinematics(request.twist_);

    result.output_status_ = check_inverse_output(ws);
    if (*result.output_status_ != InverseOutputStatus::valid) { return result; }

    result.wheel_speeds_ = ws;
    return result;
}


}