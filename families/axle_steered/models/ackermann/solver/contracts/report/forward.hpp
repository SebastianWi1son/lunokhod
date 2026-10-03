#pragma once

#include <common/pos_axis_feedback_status.hpp>
#include <common/vel_axis_feedback_status.hpp>

namespace lunokhod::axle_steered::ackermann {

struct FeedbackReport {
    PosAxisFeedbackStatus steer_fl_ = PosAxisFeedbackStatus::not_checked;
    PosAxisFeedbackStatus steer_fr_ = PosAxisFeedbackStatus::not_checked;
    VelAxisFeedbackStatus drive_rl_ = VelAxisFeedbackStatus::not_checked;
    VelAxisFeedbackStatus drive_rr_ = VelAxisFeedbackStatus::not_checked;

    bool complete() const {
        return steer_fl_ == PosAxisFeedbackStatus::finite_measurement
            && steer_fr_ == PosAxisFeedbackStatus::finite_measurement
            && drive_rl_ == VelAxisFeedbackStatus::finite_measurement
            && drive_rr_ == VelAxisFeedbackStatus::finite_measurement;
    }
};

enum class SteeringFeedbackDomainStatus {
    not_checked,
    within_domain,
    angle_outside_domain,
    curvature_outside_domain,
};

struct SteeringFeedbackDomainReport {
    SteeringFeedbackDomainStatus steer_fl_ = SteeringFeedbackDomainStatus::not_checked;
    SteeringFeedbackDomainStatus steer_fr_ = SteeringFeedbackDomainStatus::not_checked;

    bool within_domain() const {
        return steer_fl_ == SteeringFeedbackDomainStatus::within_domain
            && steer_fr_ == SteeringFeedbackDomainStatus::within_domain;
    }
};

enum class ForwardNumericsStatus {
    valid,
    drive_rl_velocity_non_finite,
    drive_rr_velocity_non_finite,
    drive_rl_velocity_underflow,
    drive_rr_velocity_underflow,
    velocity_sum_non_finite,
    speed_underflow,
    velocity_difference_non_finite,
    yaw_rate_underflow,
};

enum class ForwardOutputStatus {
    finite,
    vx_non_finite,
    vy_non_finite,
    wz_non_finite,
    steer_fl_non_finite,
    steer_fr_non_finite,
};

// Values and comparisons under the supplied model/tolerances, not sensor trust.
struct ConsistencyReport {
    double curvature_fl_;       // 1/m, independently inferred from each front wheel.
    double curvature_fr_;       // 1/m
    double lateral_velocity_fl_; // m/s, signed wheel-point no-side-slip residual.
    double lateral_velocity_fr_; // m/s
    bool steering_within_tolerance_;
    bool rolling_fl_within_tolerance_;
    bool rolling_fr_within_tolerance_;

    bool within_tolerance() const {
        return steering_within_tolerance_
            && rolling_fl_within_tolerance_ && rolling_fr_within_tolerance_;
    }
};

} // namespace lunokhod::axle_steered::ackermann
