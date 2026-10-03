#pragma once

#include <common/twist_request.hpp>
#include <families/fixed_wheel/models/diff/solver/contracts/result/inverse.hpp>
#include <families/fixed_wheel/models/diff/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/diff/kinematics/kinematics.hpp>

#include <families/fixed_wheel/models/diff/solver/check/request.hpp>
#include <families/fixed_wheel/models/diff/solver/check/inverse_numerics.hpp>
#include <families/fixed_wheel/models/diff/solver/check/inverse_output.hpp>

namespace lunokhod::fixed_wheel::diff::solve {

// Geometry, cached status, and kinematics object must describe the same configuration.
inline InverseResult solve_inverse(const TwistRequest& request,
                                   const Geometry& geometry,
                                   GeometryStatus geometry_status,
                                   const Kinematics& kinematics) {
    InverseResult result;

    result.request_status_ = check::check_request(request);
    if (*result.request_status_ != RequestStatus::compatible) { return result; }

    result.geometry_status_ = geometry_status;
    if (*result.geometry_status_ != GeometryStatus::valid) { return result; }

    result.numerics_status_ = check::check_inverse_numerics(geometry);
    if (*result.numerics_status_ != InverseNumericsStatus::valid) { return result; }

    const WheelSpeeds ws = kinematics.inverse_kinematics(request.twist_);
    result.output_status_ = check::check_inverse_output(ws);
    if (*result.output_status_ != InverseOutputStatus::valid) { return result; }

    result.wheel_speeds_ = ws;
    return result;
}

} // namespace lunokhod::fixed_wheel::diff::solve
