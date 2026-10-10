#pragma once

#include <actuator/wheel/braking/brake_execution_report.hpp>
#include <actuator/wheel/braking/brake_playback.hpp>
#include <actuator/wheel/shared/check_brake_request.hpp>
#include <actuator/wheel/wheel.hpp>

#include <cmath>

namespace lunokhod::wheel {

// The caller has accepted the plan, including its target issue.
// A positive scale converts rad/s to Wheel speed units without reversing direction.
inline BrakeExecutionReport execute_brake(
    BrakePlayback& playback, Wheel& wheel, float dt, float wheel_speed_per_rad_s) {
    BrakeExecutionReport report;
    const auto request = playback.request();
    if (!request) {
        report.status_ = BrakeExecutionStatus::request_unavailable;
        return report;
    }

    report.request_status_ = check::check_brake_request(*request);
    if (*report.request_status_ != BrakeRequestStatus::valid) {
        report.status_ = BrakeExecutionStatus::request_rejected;
        return report;
    }
    if (!std::isfinite(wheel_speed_per_rad_s) || wheel_speed_per_rad_s <= 0.0f) {
        report.status_ = BrakeExecutionStatus::speed_scale_rejected;
        return report;
    }

    auto candidate = playback;
    report.reference_ = candidate.advance(dt);
    if (report.reference_.status_ != BrakeReferenceStatus::ready
        || !report.reference_.reference_) {
        report.status_ = BrakeExecutionStatus::reference_failed;
        return report;
    }

    const float angular_speed = report.reference_.reference_->value_;
    const float speed = angular_speed * wheel_speed_per_rad_s;
    if (!std::isfinite(speed) || (angular_speed != 0.0f && speed == 0.0f)) {
        report.status_ = BrakeExecutionStatus::reference_conversion_failed;
        return report;
    }

    report.tracking_status_ = wheel.track_brake({speed, request->limit_effort_});
    if (*report.tracking_status_ != BrakeRequestStatus::valid) {
        report.status_ = BrakeExecutionStatus::request_rejected;
        return report;
    }

    report.wheel_report_ = wheel.update(dt);
    if (report.wheel_report_->status_ != UpdateStatus::completed) {
        // Accepted requests and mode-entry resets are not rolled back.
        report.status_ = BrakeExecutionStatus::wheel_failed;
        return report;
    }

    playback = candidate;
    // Reference progress committed and output callback invoked, not physical stopping.
    report.status_ = BrakeExecutionStatus::completed;
    return report;
}

}  // namespace lunokhod::wheel
