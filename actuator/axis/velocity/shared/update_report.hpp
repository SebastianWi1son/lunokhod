#pragma once

#include <actuator/axis/velocity/shared/output_mode.hpp>

#include <pid/solver/contracts/result.hpp>
#include <signal/shared/error.hpp>

#include <optional>

namespace lunokhod::actuator::velocity {

enum class UpdateStatus {
    not_updated,
    completed,
    invalid_dt,
    measurement_unavailable,
    output_unavailable,
    measurement_non_finite,
    planning_failed,
    pid_failed,
    effort_non_finite,
    effort_out_of_range,
};

struct UpdateReport {
    UpdateStatus status_ = UpdateStatus::not_updated;
    OutputMode mode_ = OutputMode::speed_control;

    // Selects a held active-brake branch; this is not a stopping observation.
    bool braking_ = false;

    // Raw value read in this tick, including rejected NaN/Inf; absent if not read.
    std::optional<float> measured_speed_;

    ctl::signal::SignalError planning_error_ =
        ctl::signal::SignalError::none;
    ctl::pid::Error pid_error_ = ctl::pid::Error::none;

    // Present only when this tick has a valid reference passed to PID.
    // Same units as VelocityAxisController speed commands and measurements, not an output acknowledgement.
    std::optional<float> speed_reference_;

    // Present only after a successful PID calculation in this tick.
    std::optional<ctl::pid::Status> pid_status_;

    bool brake_effort_limited_ = false;

    // Callback invocation does not acknowledge physical actuation.
    bool output_callback_called_ = false;
    // Separate from effort output; neither callback acknowledges hardware.
    bool coast_callback_called_ = false;
};

}  // namespace lunokhod::actuator::velocity
