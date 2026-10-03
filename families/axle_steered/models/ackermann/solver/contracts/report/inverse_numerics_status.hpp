#pragma once

namespace lunokhod::axle_steered::ackermann {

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

} // namespace lunokhod::axle_steered::ackermann
