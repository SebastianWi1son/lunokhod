#pragma once

#include "feedback_fixed_wheel.hpp"
#include "geometry_diff.hpp"
#include "result_forward_diff.hpp"
#include "kinematic_diff.hpp"

#include "check_feedback_diff.hpp"
#include "check_geometry_diff.hpp"
#include "check_forward_output_diff.hpp"

namespace lunokhod::detail {


inline DiffForwardResult solve_forward_diff(const FixedWheelFeedback<2>& feedback,
                                            const DiffGeometry& geometry) {

    DiffForwardResult result;
    // ----- check -----
    const DiffFeedbackReport report = check_feedback_diff(feedback);
    result.feedback_report_ = report;
    // --- is wheel value finite check ---
    if (report.left_ != DiffWheelFeedbackStatus::finite_measurement
        || report.right_ != DiffWheelFeedbackStatus::finite_measurement) {
        return result;
    }
    // --- is geometry check ---
    result.geometry_status_ = check_geometry_diff(geometry);
    if (*result.geometry_status_ != DiffGeometryStatus::valid) { return result; }

    WheelSpeeds measured{};
    measured.count_ = 2;
    measured.values_[0] = feedback.wheel_[0].velocity_;
    measured.values_[1] = feedback.wheel_[1].velocity_;

    // --- kinematic ---
    const kinematics::DiffKinematic kinematic(geometry.track_width_, geometry.wheel_radius_);

    // --- twist feedback output check ---
    const Twist observed = kinematic.forward_kinematics(measured);
    result.output_status_ = check_forward_output_diff(observed);
    if (*result.output_status_ != DiffForwardOutputStatus::valid) { return result; }

    result.twist_ = observed;
    return result;
}


}
