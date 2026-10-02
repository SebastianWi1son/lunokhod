#pragma once

namespace lunokhod {


enum class DiffInverseNumericsStatus {
    valid,
    diameter_non_finite,
    linear_coefficient_non_finite,
    linear_coefficient_non_positive,
    angular_coefficient_non_finite,
    angular_coefficient_non_positive,
};


}