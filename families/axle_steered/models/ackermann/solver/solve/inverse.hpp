#pragma once

#include <families/axle_steered/shared/check_request_finite.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/result/inverse.hpp>
#include <families/axle_steered/models/ackermann/kinematics/kinematics.hpp>
#include <families/axle_steered/models/ackermann/solver/check/steering_domain.hpp>
#include <families/axle_steered/models/ackermann/solver/check/inverse_numerics.hpp>
#include <families/axle_steered/models/ackermann/solver/check/inverse_output.hpp>

namespace lunokhod::axle_steered::ackermann::solve {

// Geometry, cached status and algorithm must describe the same configuration.
inline InverseResult solve_inverse(const CurvatureRequest& request,
                                   const Geometry& geometry,
                                   GeometryStatus geometry_status,
                                   const Kinematics& kinematics) {
    InverseResult result;
    result.request_status_ = axle_steered::check::check_request_finite(request);
    if (*result.request_status_ != RequestFiniteStatus::finite) { return result; }
    result.geometry_status_ = geometry_status;
    if (geometry_status != GeometryStatus::valid) { return result; }
    result.steering_status_ = check::check_steering_domain(request, geometry);
    if (*result.steering_status_ != SteeringDomainStatus::within_domain) { return result; }
    result.numerics_status_ = check::check_inverse_numerics(request, geometry);
    if (*result.numerics_status_ != InverseNumericsStatus::valid) { return result; }
    const auto output = kinematics.inverse_kinematics(request);
    result.output_status_ = check::check_inverse_output(output);
    if (*result.output_status_ == InverseOutputStatus::finite) { result.output_ = output; }
    return result;
}

} // namespace lunokhod::axle_steered::ackermann::solve
