#pragma once

#include "request.hpp"
#include "check_geometry_diff.hpp"
#include "result_inverse_diff.hpp"
#include "kinematic_diff.hpp"

#include "request_diff.hpp"
#include "check_geometry_diff.hpp"
#include "check_inverse_numerics_diff.hpp"
#include "check_inverse_output_diff.hpp"

namespace lunokhod::detail {


inline DiffInverseResult solve_inverse_diff(const TwistRequest& request,
                                            const DiffGeometry& geometry) {

    DiffInverseResult result;

    result.request_status_ = check_request_diff(request);
    if (*result.request_status_ != DiffRequestStatus::compatible) { return result; }

    result.geometry_status_ = check_geometry_diff(geometry);
    if (*result.geometry_status_ != DiffGeometryStatus::valid) { return result; }

    result.numerics_status_ = check_inverse_numerics_diff(geometry);
    if (*result.numerics_status_ != DiffInverseNumericsStatus::valid) { return result; }

    const kinematics::DiffKinematic kinematic(geometry.track_width_, geometry.wheel_radius_);
    const WheelSpeeds ws = kinematic.inverse_kinematics(request.twist_);

    result.output_status_ = check_inverse_output_diff(ws);
    if (*result.output_status_ != DiffInverseOutputStatus::valid) { return result; }

    result.wheel_speeds_ = ws;
    return result;
}





}