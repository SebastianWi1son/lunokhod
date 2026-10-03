#pragma once

namespace lunokhod::axle_steered::ackermann {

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

} // namespace lunokhod::axle_steered::ackermann
