#pragma once

#include <families/axle_steered/models/ackermann/solver/contracts/feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/contracts/result/forward.hpp>
#include <families/axle_steered/models/ackermann/kinematics/kinematics.hpp>
#include <families/axle_steered/models/ackermann/solver/check/feedback.hpp>
#include <families/axle_steered/models/ackermann/solver/check/steering_feedback_domain.hpp>
#include <families/axle_steered/models/ackermann/solver/check/forward_numerics.hpp>
#include <families/axle_steered/models/ackermann/solver/check/forward_output.hpp>
#include <families/axle_steered/models/ackermann/solver/check/consistency.hpp>

namespace lunokhod::axle_steered::ackermann::solve {

// Geometry, tolerances, cached statuses and algorithm must agree.
inline ForwardResult solve_forward(const AckermannFeedback& feedback,
                                   const Geometry& geometry,
                                   GeometryStatus geometry_status,
                                   const ConsistencyTolerance& tolerance,
                                   ToleranceStatus tolerance_status,
                                   const Kinematics& kinematics) {
    ForwardResult result;
    result.feedback_report_ = check::check_feedback(feedback);
    if (!result.feedback_report_->complete()) { return result; }
    result.geometry_status_ = geometry_status;
    if (geometry_status != GeometryStatus::valid) { return result; }
    result.tolerance_status_ = tolerance_status;
    if (tolerance_status != ToleranceStatus::valid) { return result; }
    const ForwardInput measured{feedback.steer_fl_.position_, feedback.steer_fr_.position_,
        feedback.drive_rl_.velocity_, feedback.drive_rr_.velocity_};
    result.steering_report_ = check::check_steering_feedback_domain(measured, geometry);
    if (!result.steering_report_->within_domain()) { return result; }
    result.numerics_status_ = check::check_forward_numerics(measured, geometry);
    if (*result.numerics_status_ != ForwardNumericsStatus::valid) { return result; }
    const auto candidate = kinematics.forward_kinematics(measured);
    result.output_status_ = check::check_forward_output(candidate);
    if (*result.output_status_ != ForwardOutputStatus::finite) { return result; }
    result.consistency_report_ = check::check_consistency(measured, candidate, geometry, tolerance);
    if (result.consistency_report_->within_tolerance()) { result.output_ = candidate; }
    return result;
}


} // namespace lunokhod::axle_steered::ackermann::solve
