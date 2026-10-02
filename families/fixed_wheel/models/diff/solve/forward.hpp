#pragma once

#include <families/fixed_wheel/contracts/feedback.hpp>
#include <families/fixed_wheel/models/diff/contracts/result/forward.hpp>
#include <families/fixed_wheel/models/diff/kinematic.hpp>
#include <families/fixed_wheel/feedback/wheel_speeds.hpp>

#include <families/fixed_wheel/models/diff/check/feedback.hpp>
#include <families/fixed_wheel/models/diff/check/forward_output.hpp>

namespace lunokhod::fixed_wheel::diff::solve {

// Geometry, cached status, and kinematic object must describe the same configuration.
inline ForwardResult solve_forward(const FixedWheelFeedback<2>& feedback,
                                   GeometryStatus geometry_status,
                                   const Kinematic& kinematic) {
    ForwardResult result;
    const FeedbackReport report = check::check_feedback(feedback);
    result.feedback_report_ = report;

    if (report.left_ != WheelFeedbackStatus::finite_measurement
        || report.right_ != WheelFeedbackStatus::finite_measurement) {
        return result;
    }

    result.geometry_status_ = geometry_status;
    if (*result.geometry_status_ != GeometryStatus::valid) { return result; }

    const WheelSpeeds measured = fixed_wheel::feedback::copy_wheel_speeds(feedback);

    const Twist observed = kinematic.forward_kinematics(measured);
    result.output_status_ = check::check_forward_output(observed);
    if (*result.output_status_ != ForwardOutputStatus::valid) { return result; }

    result.twist_ = observed;
    return result;
}

} // namespace lunokhod::fixed_wheel::diff::solve
