#pragma once

#include <actuator/observation/standstill_types.hpp>

#include <cmath>

namespace lunokhod::actuator::observation {

class StandstillMonitor {
public:
    explicit StandstillMonitor(StandstillConfig config) : config_(config) {}

    // dt is the interval from the previous observation.
    // The caller supplies a fresh sample; this does not prove continuous physical rest.
    StandstillReport observe(std::optional<float> measured_speed, float dt) {
        StandstillReport report;
        report.measured_speed_ = measured_speed;

        if (!std::isfinite(config_.speed_tolerance_)
            || config_.speed_tolerance_ < 0.0f
            || !std::isfinite(config_.minimum_duration_)
            || config_.minimum_duration_ < 0.0f) {
            reset();
            report.status_ = StandstillStatus::configuration_rejected;
            return report;
        }
        if (!std::isfinite(dt) || dt <= 0.0f) {
            reset();
            report.status_ = StandstillStatus::dt_rejected;
            return report;
        }
        if (!measured_speed) {
            reset();
            report.status_ = StandstillStatus::measurement_unavailable;
            return report;
        }
        if (!std::isfinite(*measured_speed)) {
            reset();
            report.status_ = StandstillStatus::measurement_non_finite;
            return report;
        }

        report.speed_condition_met_ =
            std::fabs(*measured_speed) <= config_.speed_tolerance_;
        if (!report.speed_condition_met_) {
            reset();
        } else {
            if (previous_in_band_ && duration_ < config_.minimum_duration_) {
                const float remaining = config_.minimum_duration_ - duration_;
                if (dt >= remaining) {
                    duration_ = config_.minimum_duration_;
                } else {
                    const float next = duration_ + dt;
                    if (!std::isfinite(next) || next <= duration_) {
                        reset();
                        report.status_ = StandstillStatus::duration_unrepresentable;
                        return report;
                    }
                    duration_ = next;
                }
            }
            // The first sample establishes an anchor; it earns no earlier time.
            previous_in_band_ = true;
        }

        report.credited_duration_ = duration_;
        report.duration_condition_met_ = report.speed_condition_met_
            && duration_ >= config_.minimum_duration_;
        report.status_ = StandstillStatus::observed;
        return report;
    }

    void reset() {
        previous_in_band_ = false;
        duration_ = 0.0f;
    }

private:
    StandstillConfig config_;
    bool previous_in_band_ = false;
    float duration_ = 0.0f;
};

}  // namespace lunokhod::actuator::observation
