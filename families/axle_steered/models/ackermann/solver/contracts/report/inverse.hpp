#pragma once



namespace lunokhod::axle_steered::ackermann {

// Ordinary same-direction steering branch, continuous from straight ahead.
// Both front wheel angles remain strictly within (-pi/2, pi/2).
// This status does not describe actuator limits.
enum class SteeringDomainStatus {
    within_domain,
    outside_domain,
};

enum class InverseNumericsStatus {
    valid,
    front_half_track_non_positive,
    rear_half_track_non_positive,
    front_offset_non_finite,
    rear_offset_non_finite,
    steering_numerator_non_finite,
    steering_numerator_underflow,
    steer_fl_denominator_non_positive,
    steer_fr_denominator_non_positive,
    steer_fl_not_representable,
    steer_fr_not_representable,
    drive_rl_numerator_non_finite,
    drive_rr_numerator_non_finite,
    drive_rl_factor_not_representable,
    drive_rr_factor_not_representable,
    drive_rl_numerator_underflow,
    drive_rr_numerator_underflow,
    drive_rl_target_underflow,
    drive_rr_target_underflow,
};

// Describes numerical finiteness only, not mechanical reachability.
enum class InverseOutputStatus {
    finite,
    steer_fl_non_finite,
    steer_fr_non_finite,
    drive_rl_non_finite,
    drive_rr_non_finite,
};

} // namespace lunokhod::axle_steered::ackermann
