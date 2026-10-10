#include <actuator/axis/velocity/velocity_axis_controller.hpp>
#include <actuator/axis/velocity/shared/check_brake_request.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace lunokhod::actuator::velocity {

VelocityAxisController::VelocityAxisController(uint8_t motor_id,
    const SmoothPlannerConfig &sp_cfg,
    const ctl::pid::Config &pid,
    MeasureSpeedFn measure_speed,
    SetEffortFn    set_effort,
    SetCoastFn     set_coast)

    : motor_id_(motor_id), speed_cmd_(0.0f), speed_cur_(0.0f), effort_(0),
      planner_(sp_cfg.max_rate_, sp_cfg.Tf_), pid_(pid),
      measure_speed_(measure_speed), set_effort_(set_effort), set_coast_(set_coast) {}


void VelocityAxisController::set_cmd(float speed_cmd) {
    // Speed commands cannot implicitly release a held brake or coast mode.
    if (brake_request_ || coasting_) {
        return;
    }

    speed_cmd_ = speed_cmd;
}

BrakeRequestStatus VelocityAxisController::brake(const ImmediateBrakeRequest& request) {
    return hold_brake(
        BrakeReferenceRequest{0.0f, request.limit_effort_}, true);
}

BrakeRequestStatus VelocityAxisController::track_brake(const BrakeReferenceRequest& request) {
    return hold_brake(request, false);
}

BrakeRequestStatus VelocityAxisController::hold_brake(const BrakeReferenceRequest& request,
                                    bool immediate) {
    const auto status = check::check_brake_request(request);
    if (status != BrakeRequestStatus::valid) {
        return status;
    }

    const bool entering = !brake_request_
        || brake_request_->immediate_ != immediate;

    if (entering) {
        // Entry or an explicit mode switch discards previous control history.
        speed_cmd_ = 0.0f;
        planner_.reset();
        pid_.reset();
    }

    // Updating a held request must not reset control history every tick.
    if (entering
        || brake_request_->limit_effort_ != request.limit_effort_) {
        // Feedback for the previous bound does not describe the new bound.
        brake_limit_pos_ = false;
        brake_limit_neg_ = false;
    }
    brake_request_ = HeldBrakeRequest{
        request.speed_reference_, request.limit_effort_, immediate
    };
    coasting_ = false;
    return BrakeRequestStatus::valid;
}

void VelocityAxisController::release_brake() {
    if (!brake_request_) {
        return;
    }

    brake_request_.reset();
    brake_limit_pos_ = false;
    brake_limit_neg_ = false;

    // Resume normal control from zero, never from a stale motion command.
    speed_cmd_ = 0.0f;
    planner_.reset();
    pid_.reset();
}

bool VelocityAxisController::has_brake_request() const {
    return brake_request_.has_value();
}

CoastRequestStatus VelocityAxisController::coast() {
    if (!set_coast_) {
        return CoastRequestStatus::output_unavailable;
    }
    if (!coasting_) {
        brake_request_.reset();
        brake_limit_pos_ = false;
        brake_limit_neg_ = false;
        speed_cmd_ = 0.0f;
        planner_.reset();
        pid_.reset();
        coasting_ = true;
    }
    return CoastRequestStatus::accepted;
}

void VelocityAxisController::release_coast() {
    if (!coasting_) {
        return;
    }
    coasting_ = false;
    speed_cmd_ = 0.0f;
    planner_.reset();
    pid_.reset();
}

OutputMode VelocityAxisController::mode() const {
    if (coasting_) {
        return OutputMode::coast;
    }
    if (!brake_request_) {
        return OutputMode::speed_control;
    }
    return brake_request_->immediate_
        ? OutputMode::immediate_brake : OutputMode::brake_reference;
}

UpdateReport VelocityAxisController::update(float dt) {
    UpdateReport report;
    report.mode_ = mode();
    report.braking_ = brake_request_.has_value();

    // Reject periods that PID would replace, keeping one dt for the whole tick.
    if (!std::isfinite(dt) || dt < 1e-9f || dt > 0.5f) {
        report.status_ = UpdateStatus::invalid_dt;
        return report;
    }
    if (coasting_) {
        // Coasting does not depend on a speed measurement or PID result.
        set_coast_(motor_id_);
        report.coast_callback_called_ = true;
        report.status_ = UpdateStatus::completed;
        return report;
    }
    if (!measure_speed_) {
        report.status_ = UpdateStatus::measurement_unavailable;
        return report;
    }
    if (!set_effort_) {
        report.status_ = UpdateStatus::output_unavailable;
        return report;
    }

    speed_cur_ = measure_speed_(motor_id_, dt);
    report.measured_speed_ = speed_cur_;
    if (!std::isfinite(speed_cur_)) {
        report.status_ = UpdateStatus::measurement_non_finite;
        return report;
    }

    // Commit control history only when this tick can issue a valid effort.
    auto planner_candidate = planner_;
    auto pid_candidate = pid_;
    float reference = 0.0f;

    if (report.braking_) {
        reference = brake_request_->speed_reference_;
    } else {
        const auto planned = planner_candidate.solve(speed_cmd_, dt);
        report.planning_error_ = planned.error_;

        if (planned.error_ != ctl::signal::SignalError::none) {
            report.status_ = UpdateStatus::planning_failed;
            return report;
        }

        reference = planned.value_;
    }

    report.speed_reference_ = reference;

    ctl::pid::Ports ports;
    if (report.braking_) {
        ports.limit_pos_ = brake_limit_pos_;
        ports.limit_neg_ = brake_limit_neg_;
    }

    const auto solved = pid_candidate.solve(reference, speed_cur_, dt, &ports);
    report.pid_error_ = solved.error_;

    if (solved.error_ != ctl::pid::Error::none) {
        report.status_ = UpdateStatus::pid_failed;
        return report;
    }

    report.pid_status_ = pid_candidate.status();

    float output = solved.value_;
    if (!std::isfinite(output)) {
        report.status_ = UpdateStatus::effort_non_finite;
        return report;
    }

    bool next_limit_pos = false;
    bool next_limit_neg = false;
    if (report.braking_) {
        const float limit = brake_request_->limit_effort_;
        const float limited = std::clamp(output, -limit, limit);

        report.brake_effort_limited_ = limited != output;
        // Reaching the bound leaves no headroom in that output direction.
        next_limit_pos = limited >= limit;
        next_limit_neg = limited <= -limit;
        output = limited;
    }

    constexpr float min_effort =
        static_cast<float>(std::numeric_limits<int16_t>::min());
    constexpr float max_effort =
        static_cast<float>(std::numeric_limits<int16_t>::max());

    if (output < min_effort || output > max_effort) {
        report.status_ = UpdateStatus::effort_out_of_range;
        return report;
    }

    planner_ = planner_candidate;
    pid_ = pid_candidate;
    brake_limit_pos_ = next_limit_pos;
    brake_limit_neg_ = next_limit_neg;

    effort_ = static_cast<int16_t>(output);
    set_effort_(motor_id_, effort_);

    report.output_callback_called_ = true;
    report.status_ = UpdateStatus::completed;
    return report;
}

void VelocityAxisController::stop() {
    // Keep the brake held, but never resume a previous nonzero reference.
    if (brake_request_) {
        brake_request_->speed_reference_ = 0.0f;
    }
    brake_limit_pos_ = false;
    brake_limit_neg_ = false;
    speed_cmd_ = 0.0f;
    pid_.reset();
    planner_.reset();
    if (coasting_) {
        // Keep the explicit output mode; zero effort is not a coast command.
        set_coast_(motor_id_);
        return;
    }
    effort_ = static_cast<int16_t>(0);
    if (set_effort_) { set_effort_(motor_id_, effort_); }
}

float   VelocityAxisController::get_speed() const { return speed_cur_; }
int16_t VelocityAxisController::effort()    const { return effort_; }

}  // namespace lunokhod::actuator::velocity
