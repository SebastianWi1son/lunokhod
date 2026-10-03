#pragma once

namespace lunokhod::fixed_wheel::diff {


enum class InverseNumericsStatus {
    valid,
    diameter_non_finite,
    linear_coefficient_non_finite,
    linear_coefficient_non_positive,
    angular_coefficient_non_finite,
    angular_coefficient_non_positive,
};


}
