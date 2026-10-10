#include <actuator/axis/velocity/braking/execute_brake.hpp>
#include <actuator/observation/standstill.hpp>

using namespace lunokhod::actuator::velocity;
using namespace lunokhod::actuator::observation;

static float measured = 4.0f;
static bool driver_coasting = false;
static float measure(uint8_t, float) { return measured; }
static void effort(uint8_t, int16_t) { driver_coasting = false; }
static void coast_output(uint8_t) { driver_coasting = true; }

int main() {
    VelocityAxisController axis(0, {}, ctl::pid::Config{}.kp(100.0f).out_range(1000.0f),
                measure, effort, coast_output);
    const auto plan = plan_brake({2.0f, 4.0f, 30.0f}, 4.0f, 0.0f);
    if (plan.status_ != BrakePlanStatus::ready
        || plan.target_issue_ != ctl::planning::trapezoid::TargetIssue::none) {
        return 1;
    }

    BrakePlayback playback;
    if (playback.start(plan).status_ != BrakeReferenceStatus::ready) {
        return 2;
    }
    StandstillMonitor monitor({0.1f, 0.25f});
    BrakeExecutionReport execution;
    for (int tick = 0; tick < 10; ++tick) {
        execution = execute_brake(playback, axis, 0.25f, 1.0f);
        if (execution.status_ != BrakeExecutionStatus::completed
            || monitor.observe(execution.axis_report_->measured_speed_, 0.25f)
                   .duration_condition_met_) {
            return 3;
        }
    }
    // The reference is finished, while measured speed is still four.
    if (!execution.reference_.profile_finished_ || measured != 4.0f) {
        return 4;
    }

    if (axis.brake({30.0f}) != BrakeRequestStatus::valid
        || axis.update(0.25f).mode_ != OutputMode::immediate_brake) {
        return 5;
    }
    if (axis.coast() != CoastRequestStatus::accepted) {
        return 6;
    }
    const auto coast_report = axis.update(0.25f);
    if (!driver_coasting || !coast_report.coast_callback_called_
        || coast_report.output_callback_called_ || coast_report.measured_speed_
        || monitor.observe(coast_report.measured_speed_, 0.25f).status_
               != StandstillStatus::measurement_unavailable) {
        return 7;
    }

    axis.release_coast();
    measured = 0.0f;
    if (monitor.observe(axis.update(0.25f).measured_speed_, 0.25f)
            .duration_condition_met_) {
        return 8;
    }
    return !monitor.observe(axis.update(0.25f).measured_speed_, 0.25f)
                .duration_condition_met_ || driver_coasting;
}
