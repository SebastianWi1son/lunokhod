#pragma once

#include "feedback_fixed_wheel.hpp"
#include "diff/geometry.hpp"
#include "diff/forward_result.hpp"
#include "diff/kinematic.hpp"

#include "check_feedback.hpp"
#include "check_geometry.hpp"
#include "check_forward_output.hpp"

namespace lunokhod::diff::detail {


inline ForwardResult solve_forward(const FixedWheelFeedback<2>& feedback,
                                            const Geometry& geometry) {

    ForwardResult result;
    // ----- check -----
    const FeedbackReport report = check_feedback(feedback);
    result.feedback_report_ = report;
    // --- is wheel value finite check ---
    if (report.left_ != WheelFeedbackStatus::finite_measurement
        || report.right_ != WheelFeedbackStatus::finite_measurement) {
        return result;
    }
    // --- is geometry check ---
    result.geometry_status_ = check_geometry(geometry);
    if (*result.geometry_status_ != GeometryStatus::valid) { return result; }

    WheelSpeeds measured{};
    measured.count_ = 2;
    measured.values_[0] = feedback.wheel_[0].velocity_;
    measured.values_[1] = feedback.wheel_[1].velocity_;

    // --- kinematic ---
    const Kinematic kinematic(geometry.track_width_, geometry.wheel_radius_);

    // --- twist feedback output check ---
    const Twist observed = kinematic.forward_kinematics(measured);
    result.output_status_ = check_forward_output(observed);
    if (*result.output_status_ != ForwardOutputStatus::valid) { return result; }

    result.twist_ = observed;
    return result;
}


}
