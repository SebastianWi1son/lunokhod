#pragma once

#include <families/fixed_wheel/models/omni/kinematics/kinematics.hpp>
#include <families/fixed_wheel/models/omni/solver/contracts/result.hpp>
#include <families/fixed_wheel/models/omni/solver/check/inverse.hpp>
#include <families/fixed_wheel/models/omni/solver/check/inverse_numerics.hpp>

namespace lunokhod::fixed_wheel::omni::solve {

// Geometry, cached status and kinematics must describe the same configuration.
template<std::size_t N>
inline InverseResult solve_inverse(const TwistRequest& request,
                                   const Geometry& geometry,
                                   GeometryStatus geometry_status,
                                   const omni::Kinematics<N>& kinematics) {
    InverseResult result;
    result.request_status_ = check::check_request(request);
    if (*result.request_status_ != RequestStatus::compatible) { return result; }
    result.geometry_status_ = geometry_status;
    if (geometry_status != GeometryStatus::valid) { return result; }
    result.numerics_status_ = check::check_inverse_numerics<N>(geometry);
    if (*result.numerics_status_ != InverseNumericsStatus::valid) { return result; }
    const WheelSpeeds speeds = kinematics.inverse_kinematics(request.twist_);
    result.output_report_ = check::check_inverse_output<N>(speeds);
    if (result.output_report_->status_ != InverseOutputStatus::valid) { return result; }
    result.wheel_speeds_ = speeds;
    return result;
}

} // namespace lunokhod::fixed_wheel::omni::solve
