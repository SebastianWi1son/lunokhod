#pragma once

#include "feedback/feedback_fixed_wheel.hpp"
#include "mecanum/result/forward.hpp"
#include "mecanum/geometry.hpp"
#include "mecanum/kinematic.hpp"

#include "mecanum/check/feedback.hpp"
#include "mecanum/check/forward_numerics.hpp"
#include "mecanum/check/forward_output.hpp"

namespace lunokhod::mecanum::solve {

// Geometry, cached status, and kinematic object must describe the same configuration.
inline ForwardResult solve_forward(
    const FixedWheelFeedback<4>& feedback,
    const Geometry& geometry,
    GeometryStatus geometry_status,
    const kinematics::MecanumKinematic& kinematic) {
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

    WheelSpeeds measured{};
    measured.count_ = 4;
    measured.values_[0] = feedback.wheel_[0].velocity_;
    measured.values_[1] = feedback.wheel_[1].velocity_;
    measured.values_[2] = feedback.wheel_[2].velocity_;
    measured.values_[3] = feedback.wheel_[3].velocity_;

    const Twist observed = kinematic.forward_kinematics(measured);
    result.output_status_ = check::check_forward_output(observed);
    if (*result.output_status_ != ForwardOutputStatus::valid) { return result; }

    result.twist_ = observed;
    return result;
}

} // namespace lunokhod::mecanum::solve
