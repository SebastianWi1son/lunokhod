#pragma once

namespace lunokhod::fixed_wheel::mecanum {


enum class InverseNumericsStatus {
    valid,
    half_spacing_sum_non_finite,
    linear_coefficient_non_finite,
    linear_coefficient_non_positive,
    angular_coefficient_non_finite,
    angular_coefficient_non_positive,
};


}
