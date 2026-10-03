#pragma once



namespace lunokhod::fixed_wheel::mecanum {

enum class RequestStatus {
    compatible,
    non_finite,
};

enum class InverseNumericsStatus {
    valid,
    half_spacing_sum_non_finite,
    linear_coefficient_non_finite,
    linear_coefficient_non_positive,
    angular_coefficient_non_finite,
    angular_coefficient_non_positive,
};

enum class InverseOutputStatus {
    valid,
    unexpected_wheel_count,
    front_left_non_finite,
    front_right_non_finite,
    rear_left_non_finite,
    rear_right_non_finite,
};

} // namespace lunokhod::fixed_wheel::mecanum
