#pragma once

#include <families/fixed_wheel/shared/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/solver/contracts/result/forward.hpp>
#include <families/fixed_wheel/models/mecanum/kinematics/contracts/geometry.hpp>
#include <families/fixed_wheel/models/mecanum/kinematics/kinematics.hpp>
#include <families/fixed_wheel/shared/wheel_speeds.hpp>

#include <families/fixed_wheel/models/mecanum/solver/check/feedback.hpp>
#include <families/fixed_wheel/models/mecanum/solver/check/forward_numerics.hpp>
#include <families/fixed_wheel/models/mecanum/solver/check/forward_output.hpp>

namespace lunokhod::fixed_wheel::mecanum::solve {

// Geometry, cached status, and kinematics object must describe the same configuration.
inline ForwardResult solve_forward(
    const FixedWheelFeedback<4>& feedback,
    const Geometry& geometry,
    GeometryStatus geometry_status,
    const fixed_wheel::mecanum::Kinematics& kinematics) {
    ForwardResult result;
    const FeedbackReport report = check::check_feedback(feedback);
    result.feedback_report_ = report;

    if (report.front_left_ != WheelFeedbackStatus::finite_measurement
        || report.front_right_ != WheelFeedbackStatus::finite_measurement
        || report.rear_left_ != WheelFeedbackStatus::finite_measurement
        || report.rear_right_ != WheelFeedbackStatus::finite_measurement) {
        return result;
    }

    result.geometry_status_ = geometry_status;
    if (*result.geometry_status_ != GeometryStatus::valid) { return result; }

    result.numerics_status_ = check::check_forward_numerics(geometry);
    if (*result.numerics_status_ != ForwardNumericsStatus::valid) { return result; }

    const WheelSpeeds measured = fixed_wheel::feedback::copy_wheel_speeds(feedback);

    const Twist observed = kinematics.forward_kinematics(measured);
    result.output_status_ = check::check_forward_output(observed);
    if (*result.output_status_ != ForwardOutputStatus::valid) { return result; }

    result.twist_ = observed;
    return result;
}

} // namespace lunokhod::fixed_wheel::mecanum::solve
